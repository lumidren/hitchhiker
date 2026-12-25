//! The world: one vehicle under test, a town, traffic, weather, and the sensors that report on it.
//!
//! `World::step` takes three channel values and returns one frame of raw signals. Everything else
//! on this type is the truth, and only the rig and the app may look at it.

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::design::{rough_size, VehicleDesign};
use crate::geom::{v2, Obb, Prism, Shape, V2};
use crate::rng::{mix, Rng};
use crate::sensors::{read, Fault, MotionSum, Mount, Scene, SensorKind, SensorState, Weather};
use crate::town::{Kind, Town};
use crate::traffic::{AgentKind, Ego, Traffic};
use crate::vehicle::{Vehicle, DT};
use hh_link::{Command, Frame, Stream, Told, TICK_S};

/// Something that happens to the vehicle or the road while it drives.
#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    /// Extra mass at a place in the vehicle: kilograms, metres ahead of the rear axle, height.
    Load { mass: f64, x: f64, h: f64 },
    /// A tyre bursts. 0 to 3: front left, front right, rear left, rear right.
    Flat(usize),
    /// The whole road turns slippery: grip multiplied by this.
    Ice(f64),
    Weather(Weather),
    Cover(usize),
    Kill(usize),
    Stick(usize),
    Restore(usize),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Struck {
    Solid(Kind),
    Agent { id: u32, kind: AgentKind },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Zone {
    Front,
    Side,
    Rear,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub time: f64,
    pub what: Struck,
    /// Speed of the vehicle under test at the moment of contact.
    pub ego_speed: f64,
    /// Speed of the other party.
    pub other_speed: f64,
    /// Relative speed of the two bodies.
    pub closing: f64,
    pub zone: Zone,
    pub at: V2,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldOpts {
    /// Vehicles kept on the road.
    pub cars: usize,
    /// Share of drivers that do not give way.
    pub pushy: f64,
}

#[derive(Clone, Debug)]
pub struct World {
    pub town: Arc<Town>,
    pub design: VehicleDesign,
    pub vehicle: Vehicle,
    pub traffic: Traffic,
    pub weather: Weather,
    /// Grip multiplier of the whole road surface.
    pub grip: f64,
    pub time: f64,
    pub tick: u32,
    states: Vec<SensorState>,
    rng: Rng,
    pub contact: Option<Contact>,
    /// Times a wheel went up a kerb.
    pub kerb_strikes: u32,
    on_kerb: bool,
    /// For each road user in line of sight of a working range sensor: since when, and last seen.
    sight: BTreeMap<u32, (f64, f64)>,
    max_size: [f32; 2],
    motion_mount: Mount,
}

impl World {
    pub fn new(town: Arc<Town>, design: VehicleDesign, seed: u64, opts: WorldOpts) -> World {
        let mut rng = Rng::new(mix(seed, 0x776f726c64));
        let vehicle = Vehicle::new(design.spec, town.yard.start, town.yard.start_heading);
        let states = design.sensors.iter().map(|s| SensorState::new(s, &mut rng)).collect();
        let mut traffic = Traffic::new(rng.fork(0x74726166), opts.cars, opts.pushy);
        traffic.populate(&town, town.yard.start);
        let max_size = rough_size(&design.spec, &mut rng);
        let motion_mount = design.sensors.iter().find(|s| s.kind == SensorKind::Motion).map(|s| s.mount).unwrap_or(Mount::at(1.0, 0.0, 0.5, 0.0));
        World {
            town,
            design,
            vehicle,
            traffic,
            weather: Weather::CLEAR,
            grip: 1.0,
            time: 0.0,
            tick: 0,
            states,
            rng,
            contact: None,
            kerb_strikes: 0,
            on_kerb: false,
            sight: BTreeMap::new(),
            max_size,
            motion_mount,
        }
    }

    /// What a driver is told. `with_mounts` is the Level 1 concession.
    pub fn told(&self, with_mounts: bool) -> Told {
        Told {
            streams: self.design.sensors.iter().map(|s| Stream { ty: s.stream_type(), mount: if with_mounts { Some(s.mount.to_link()) } else { None } }).collect(),
            dest_bearing: crate::geom::wrap(self.town.dest_heading - std::f64::consts::FRAC_PI_2) as f32,
            speed_limit: self.town.speed_limit as f32,
            max_size: self.max_size,
        }
    }

    pub fn ego(&self) -> Ego {
        Ego { body: self.vehicle.footprint(), velocity: self.vehicle.point_velocity(V2::ZERO) }
    }

    /// The vehicle's own body as two solids: the lower body and the cabin on top of it.
    pub fn own_body(&self) -> [Prism; 2] {
        let s = &self.design.spec;
        let foot = self.vehicle.footprint();
        let belt = s.ground_clearance + (s.height - s.ground_clearance) * (0.55 + 0.45 * s.boxy);
        let cab_len = s.length * (0.5 + 0.5 * s.boxy);
        let cab_w = s.width * (0.86 + 0.14 * s.boxy);
        // The cabin sits a little behind the middle on a car with a bonnet.
        let shift = -s.length * 0.05 * (1.0 - s.boxy);
        let cab = Obb::new(foot.c + V2::from_angle(self.vehicle.psi) * shift, cab_len * 0.5, cab_w * 0.5, self.vehicle.psi);
        [Prism { shape: Shape::Box(foot), z0: s.ground_clearance, z1: belt }, Prism { shape: Shape::Box(cab), z0: belt, z1: s.height }]
    }

    pub fn apply(&mut self, e: &Event) {
        match e {
            Event::Load { mass, x, h } => {
                let m = &mut self.vehicle.mods;
                let total = m.extra_mass + mass;
                if total > 0.0 {
                    m.extra_x = (m.extra_x * m.extra_mass + x * mass) / total;
                    m.extra_h = (m.extra_h * m.extra_mass + h * mass) / total;
                }
                m.extra_mass = total.max(0.0);
            }
            Event::Flat(w) => self.vehicle.mods.flat[*w % 4] = true,
            Event::Ice(k) => self.grip = *k,
            Event::Weather(w) => self.weather = *w,
            Event::Cover(i) => self.set_fault(*i, Fault::Covered),
            Event::Kill(i) => self.set_fault(*i, Fault::Dead),
            Event::Stick(i) => self.set_fault(*i, Fault::Stuck),
            Event::Restore(i) => self.set_fault(*i, Fault::None),
        }
    }

    fn set_fault(&mut self, i: usize, f: Fault) {
        if let Some(s) = self.states.get_mut(i) {
            s.fault = f;
        }
    }

    pub fn fault(&self, i: usize) -> Fault {
        self.states.get(i).map_or(Fault::None, |s| s.fault)
    }

    /// Advances the world by one tick. With `sense` false no sensor is read (for fast replays).
    pub fn step(&mut self, cmd: &Command, sense: bool) -> Frame {
        let c = cmd.sanitized();
        let u = [c.u[0] as f64, c.u[1] as f64, c.u[2] as f64];
        let ego = self.ego();
        self.traffic.step(&self.town, &ego, self.time, TICK_S as f64);
        let steps = (TICK_S as f64 / DT).round() as usize;
        let mut motion = MotionSum::default();
        let surface = [self.grip * self.weather.grip(); 4];
        for k in 0..steps {
            self.vehicle.step(u, surface);
            motion.add(&self.vehicle, &self.motion_mount);
            if k % 10 == 9 && self.contact.is_none() {
                self.check_contact();
            }
        }
        self.time += TICK_S as f64;
        self.tick += 1;
        self.update_sight();
        let samples = if sense {
            let own = self.own_body();
            let scene = Scene { town: &self.town, agents: &self.traffic.agents, vehicle: &self.vehicle, weather: self.weather, time: self.time, own_body: own };
            let mut out = Vec::with_capacity(self.design.sensors.len());
            for (spec, st) in self.design.sensors.iter().zip(self.states.iter_mut()) {
                out.push(read(spec, st, &scene, &motion, self.tick, &mut self.rng));
            }
            out
        } else {
            Vec::new()
        };
        Frame { seq: self.tick, samples }
    }

    fn check_contact(&mut self) {
        let v = &self.vehicle;
        let s = &self.design.spec;
        let foot = v.footprint();
        // Wheels on a pavement.
        let ht = s.track * 0.5;
        let mut up = false;
        for p in [v2(0.0, ht), v2(0.0, -ht), v2(s.wheelbase, ht), v2(s.wheelbase, -ht)] {
            if self.town.ground(v.to_world(p)) > 0.0 {
                up = true;
            }
        }
        if up && !self.on_kerb {
            self.kerb_strikes += 1;
        }
        self.on_kerb = up;

        let ego_vel = v.point_velocity(v2(s.body_centre_x(), 0.0));
        let rim = [
            v2(foot.hx, 0.0),
            v2(foot.hx, foot.hy),
            v2(foot.hx, -foot.hy),
            v2(0.0, foot.hy),
            v2(0.0, -foot.hy),
            v2(-foot.hx, foot.hy),
            v2(-foot.hx, -foot.hy),
            v2(-foot.hx, 0.0),
        ];
        let zone_of = |shape: &Shape| -> (Zone, V2) {
            let mut best = (f64::INFINITY, rim[0]);
            for p in rim {
                let d = shape.dist(foot.to_world(p));
                if d < best.0 {
                    best = (d, p);
                }
            }
            let p = best.1;
            let zone = if p.x > foot.hx * 0.5 {
                Zone::Front
            } else if p.x < -foot.hx * 0.5 {
                Zone::Rear
            } else {
                Zone::Side
            };
            (zone, foot.to_world(p))
        };
        if let Some(id) = self.town.box_hits(&foot, s.ground_clearance, s.height) {
            let solid = self.town.solids[id];
            let (zone, at) = zone_of(&solid.prism.shape);
            self.contact = Some(Contact { time: self.time, what: Struck::Solid(solid.kind), ego_speed: v.vx.abs(), other_speed: 0.0, closing: ego_vel.len(), zone, at });
            return;
        }
        for a in &self.traffic.agents {
            if a.pos.dist(foot.c) > foot.radius() + 5.0 {
                continue;
            }
            let shape = a.shape();
            if shape.overlaps_box(&foot) {
                let (zone, at) = zone_of(&shape);
                self.contact = Some(Contact {
                    time: self.time,
                    what: Struck::Agent { id: a.id, kind: a.kind },
                    ego_speed: v.vx.abs(),
                    other_speed: a.speed,
                    closing: (ego_vel - a.velocity()).len(),
                    zone,
                    at,
                });
                return;
            }
        }
    }

    /// Positions of the working range sensors: ground point and height.
    fn eyes(&self) -> Vec<(V2, f64, f64)> {
        let mut out = Vec::new();
        for (spec, st) in self.design.sensors.iter().zip(self.states.iter()) {
            if matches!(st.fault, Fault::Dead | Fault::Covered) {
                continue;
            }
            let reach = match spec.kind {
                SensorKind::Lidar { max_range, .. } => max_range,
                SensorKind::Radar { max_range, .. } => max_range,
                _ => continue,
            };
            out.push((self.vehicle.to_world(v2(spec.mount.pos[0], spec.mount.pos[1])), spec.mount.pos[2], reach));
        }
        out
    }

    fn update_sight(&mut self) {
        let eyes = self.eyes();
        let now = self.time;
        for a in &self.traffic.agents {
            let (_, _, h, _) = a.kind.size();
            let mut seen = false;
            for (p, z, reach) in &eyes {
                if a.pos.dist(*p) > *reach {
                    continue;
                }
                let zz = z.min(h * 0.8).max(0.25);
                if self.town.clear(*p, a.pos, zz) {
                    seen = true;
                    break;
                }
            }
            if seen {
                match self.sight.get_mut(&a.id) {
                    Some(e) if now - e.1 <= 0.36 => e.1 = now,
                    _ => {
                        self.sight.insert(a.id, (now, now));
                    }
                }
            }
        }
        self.sight.retain(|_, e| now - e.1 <= 5.0);
    }

    /// Since when a road user has been continuously in line of sight, if it is right now.
    pub fn in_sight_since(&self, id: u32) -> Option<f64> {
        self.sight.get(&id).filter(|e| self.time - e.1 <= 0.36).map(|e| e.0)
    }

    /// Distance the vehicle under test has covered.
    pub fn distance(&self) -> f64 {
        self.vehicle.odo
    }

    /// Progress towards the destination, in metres along its direction.
    pub fn progress(&self) -> f64 {
        self.town.progress(self.vehicle.rear_axle())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::ordinary;
    use crate::gen_dev::{town, DevOpts};
    use hh_link::{Sample, StreamType};

    fn world(seed: u64) -> World {
        let t = Arc::new(town(seed, DevOpts { parked: 0.4 }));
        let mut rng = Rng::new(seed);
        World::new(t, ordinary(&mut rng), seed, WorldOpts { cars: 10, pushy: 0.0 })
    }

    #[test]
    fn frames_match_what_is_told() {
        let mut w = world(1);
        let told = w.told(true);
        for _ in 0..4 {
            let f = w.step(&Command::REST, true);
            assert_eq!(f.samples.len(), told.streams.len());
            for (s, st) in f.samples.iter().zip(told.streams.iter()) {
                match (s, &st.ty) {
                    (Sample::None, _) => {}
                    (Sample::Lidar(r), StreamType::Lidar { n_az, rings, .. }) => assert_eq!(r.len(), *n_az as usize * rings.len()),
                    (Sample::Radar(_), StreamType::Radar { .. }) => {}
                    (Sample::Wheel(n), StreamType::Wheel) => assert_eq!(*n, 0),
                    (Sample::Motion { accel, .. }, StreamType::Motion) => {
                        let g = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
                        assert!((g - 9.81).abs() < 0.4, "a resting motion sensor feels gravity, got {g}");
                    }
                    (Sample::Sound(p), StreamType::Sound { bins, bands, .. }) => assert_eq!(p.len(), *bins as usize * *bands as usize),
                    other => panic!("sample does not match its stream: {other:?}"),
                }
            }
        }
    }

    #[test]
    fn the_lidar_sees_the_ground_where_geometry_says() {
        let mut w = world(2);
        let (idx, mount) = w.design.sensors.iter().enumerate().find_map(|(i, s)| matches!(s.kind, SensorKind::Lidar { .. }).then_some((i, s.mount))).unwrap();
        let mut scan = None;
        for _ in 0..4 {
            if let Sample::Lidar(r) = &w.step(&Command::REST, true).samples[idx] {
                scan = Some(r.clone());
            }
        }
        let scan = scan.unwrap();
        // Fifth ring, tilted 0.14 rad down: on flat ground it lands at height / sin(tilt), give or take
        // the mount's own small tilt. Look sideways, where the body is not in the way.
        let expect = mount.pos[2] / 0.14f64.sin();
        let mut near = 0;
        for i in 0..240 {
            let r = scan[4 * 240 + i] as f64;
            if r > 0.0 && (r / expect - 1.0).abs() < 0.25 {
                near += 1;
            }
        }
        assert!(near > 60, "only {near} beams of the ground ring land near {expect:.1} m");
    }

    #[test]
    fn same_seed_same_frames() {
        let mut a = world(3);
        let mut b = world(3);
        let cmd = Command { u: [0.1, -0.2, 0.05] };
        for _ in 0..40 {
            assert_eq!(a.step(&cmd, true), b.step(&cmd, true));
        }
    }

    #[test]
    fn driving_into_a_wall_is_a_contact() {
        let mut w = world(4);
        let d = w.design.spec.chan;
        let mut u = [0.0f32; 3];
        u[d.channel_of(crate::vehicle::Role::Drive)] = d.sign[d.channel_of(crate::vehicle::Role::Drive)] as f32;
        for _ in 0..600 {
            w.step(&Command { u }, false);
            if w.contact.is_some() {
                break;
            }
        }
        let c = w.contact.expect("full throttle in a walled yard ends at a wall");
        assert_eq!(c.zone, Zone::Front);
        assert!(c.ego_speed > 2.0);
    }

    #[test]
    fn a_tick_is_cheap() {
        let mut w = world(5);
        let start = std::time::Instant::now();
        let n = 400;
        for _ in 0..n {
            w.step(&Command::REST, true);
        }
        let per = start.elapsed().as_secs_f64() / n as f64;
        eprintln!("world tick with sensors: {:.0} microseconds", per * 1e6);
        assert!(per < 0.02, "a tick takes {per} s");
    }
}
