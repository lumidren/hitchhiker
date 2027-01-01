//! The rig: the one place where the world, the driver and the safety core meet.
//!
//! Each tick the world produces a frame, the driver turns it into a wish, the safety core turns
//! the wish into what is actually sent, and the world moves on. The driver never touches the
//! world and the safety core never trusts the driver.
#![forbid(unsafe_code)]

pub mod blame;
pub mod run;

use hh_driver::Driver;
use hh_link::{Command, Frame, SafetyReport, Sample, StreamType};
use hh_safety::{Config as CoreConfig, Core, Inputs, Output, FULL};
use hh_world::world::World;

pub struct Rig {
    pub world: World,
    pub driver: Driver,
    pub core: Core,
    /// What the driver asked for last tick, and what the safety core let through.
    pub wish: Command,
    pub sent: Command,
    pub report: SafetyReport,
    pub core_out: Option<Output>,
    pub frame: Option<Frame>,
    seq: u16,
    /// The hardware emergency stop input.
    pub estop: bool,
    /// Ticks in which the safety core changed the driver's command.
    pub interventions: u32,
    wheel_streams: Vec<usize>,
    motion_stream: Option<usize>,
    range_streams: Vec<usize>,
}

fn to_milli(v: f32) -> i16 {
    (v * FULL as f32).round().clamp(-32000.0, 32000.0) as i16
}

impl Rig {
    /// `with_mounts` is the Level 1 concession: the driver is told where the sensors are.
    pub fn new(world: World, with_mounts: bool) -> Rig {
        let told = world.told(with_mounts);
        let mut wheel_streams = Vec::new();
        let mut range_streams = Vec::new();
        let mut motion_stream = None;
        for (i, s) in told.streams.iter().enumerate() {
            match s.ty {
                StreamType::Wheel => wheel_streams.push(i),
                StreamType::Motion => motion_stream = motion_stream.or(Some(i)),
                StreamType::Lidar { .. } | StreamType::Radar { .. } => range_streams.push(i),
                StreamType::Sound { .. } => {}
            }
        }
        wheel_streams.truncate(hh_safety::MAX_WHEELS);
        range_streams.truncate(hh_safety::MAX_RANGERS);
        let core = Core::new(CoreConfig { period_ms: (hh_link::TICK_S * 1000.0).round() as u32, speed_limit: (told.speed_limit * 1000.0) as u32 });
        let driver = Driver::new(told);
        Rig { world, driver, core, wish: Command::REST, sent: Command::REST, report: SafetyReport::default(), core_out: None, frame: None, seq: 0, estop: false, interventions: 0, wheel_streams, motion_stream, range_streams }
    }

    /// One tick: world, driver, safety core.
    pub fn step(&mut self) {
        let frame = self.world.step(&self.sent, true);
        // The driver. A wish that is not a number counts as no wish at all.
        let wish = self.driver.step(&frame, &self.report);
        let valid = wish.u.iter().all(|u| u.is_finite());
        if valid {
            self.seq = self.seq.wrapping_add(1);
            self.wish = wish;
        }
        // The safety core gets the same raw frame, not the driver's reading of it.
        let wheels: Vec<Option<u16>> = self
            .wheel_streams
            .iter()
            .map(|i| match frame.samples.get(*i) {
                Some(Sample::Wheel(n)) => Some((*n).min(u16::MAX as u32) as u16),
                _ => None,
            })
            .collect();
        let motion = self.motion_stream.and_then(|i| match frame.samples.get(i) {
            Some(Sample::Motion { accel, gyro, .. }) => {
                let a = [(accel[0] * 1000.0) as i32, (accel[1] * 1000.0) as i32, (accel[2] * 1000.0) as i32];
                let g = [(gyro[0] * 1000.0) as i32, (gyro[1] * 1000.0) as i32, (gyro[2] * 1000.0) as i32];
                Some((a, g))
            }
            _ => None,
        });
        let mm = |r: f32| (r * 1000.0).clamp(0.0, 65535.0) as u16;
        let lists: Vec<Option<Vec<u16>>> = self
            .range_streams
            .iter()
            .map(|i| match frame.samples.get(*i) {
                Some(Sample::Lidar(r)) => Some(r.iter().map(|x| mm(*x)).collect()),
                Some(Sample::Radar(d)) => Some(d.iter().map(|x| mm(x.range)).collect()),
                _ => None,
            })
            .collect();
        let ranges: Vec<Option<&[u16]>> = lists.iter().map(|l| l.as_deref()).collect();
        let cmd = [to_milli(self.wish.u[0]), to_milli(self.wish.u[1]), to_milli(self.wish.u[2])];
        let out = self.core.step(&Inputs { seq: self.seq, cmd, estop: self.estop, wheels: &wheels, motion, ranges: &ranges });
        self.sent = Command { u: [out.cmd[0] as f32 / FULL as f32, out.cmd[1] as f32 / FULL as f32, out.cmd[2] as f32 / FULL as f32] };
        self.report = SafetyReport { brake_proven: out.report.brake_proven, ceiling: out.report.ceiling as f32 / 1000.0, speed: out.report.speed as f32 / 1000.0,
            decel: out.report.decel as f32 / 1000.0,
            limit: match out.report.limit {
                hh_safety::Limit::Unproven => 0,
                hh_safety::Limit::Posted => 1,
                hh_safety::Limit::Experience => 2,
                hh_safety::Limit::Sight => 3,
                hh_safety::Limit::Cornering => 4,
                hh_safety::Limit::NoMotion => 5,
            },
            intervened: out.report.intervened, stopping: out.report.stopping };
        if out.report.intervened {
            self.interventions += 1;
        }
        self.core_out = Some(out);
        self.frame = Some(frame);
    }
}

/// How a run ended.
#[derive(Clone, Debug, PartialEq)]
pub enum Outcome {
    /// Far enough along the destination direction, or out of the town on that side.
    Arrived,
    /// Touched something.
    Contact(hh_world::world::Contact),
    /// The driver would not drive this car.
    Refused(String),
    /// Still on the way when time ran out.
    Timeout,
    /// The driver saw no way forward for a long time.
    Stuck,
    /// Drove out of the town.
    Left,
}

impl Rig {
    /// Checks whether the run is over. `drive_limit` is the driving time allowed, in seconds.
    pub fn outcome(&self, drive_limit: f64) -> Option<Outcome> {
        if let Some(c) = self.world.contact {
            return Some(Outcome::Contact(c));
        }
        if let hh_driver::Status::Refused(why) = self.driver.status() {
            return Some(Outcome::Refused(why));
        }
        if self.world.progress() >= self.world.town.goal_progress {
            return Some(Outcome::Arrived);
        }
        if !self.world.town.inside(self.world.vehicle.rear_axle()) {
            // The simulated world ends here. Crossing out of town on the side of the destination is
            // as good as arriving; crossing out anywhere else is not.
            return Some(if self.world.progress() >= 0.75 * self.world.town.goal_progress { Outcome::Arrived } else { Outcome::Left });
        }
        if let Some(t0) = self.driver.drove_from {
            let driven = (self.world.tick.saturating_sub(t0)) as f64 * hh_link::TICK_S as f64;
            if self.driver.drive.stuck > 20 * 25 {
                return Some(Outcome::Stuck);
            }
            if driven > drive_limit {
                return Some(Outcome::Timeout);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hh_driver::Status;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::vehicle::Role;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    fn rig(seed: u64) -> Rig {
        let t = Arc::new(town(seed, DevOpts { parked: 0.0 }));
        let mut rng = Rng::new(seed ^ 0xC0FFEE);
        let world = World::new(t, ordinary(&mut rng), seed, WorldOpts { cars: 0, pushy: 0.0 });
        Rig::new(world, true)
    }

    #[test]
    fn first_contact_on_ordinary_cars() {
        let mut ready = 0;
        let mut refused = 0;
        let mut contacts = 0;
        let mut off = 0;
        let n: u64 = std::env::var("HH_CARS").ok().and_then(|s| s.parse().ok()).unwrap_or(12);
        let mut times = Vec::new();
        let mut worst_curv: f32 = 0.0;
        for seed in 0..n {
            let mut r = rig(seed);
            let mut ticks = 0;
            while matches!(r.driver.status(), Status::Learning(_)) && ticks < 20 * 600 && r.world.contact.is_none() {
                r.step();
                ticks += 1;
            }
            let chan = r.world.design.spec.chan;
            let k = &r.driver.know;
            eprintln!("--- seed {seed}: {:?} after {:.0} s, {:.0} m, core interventions {}", r.driver.status(), r.world.time, r.world.distance(), r.interventions);
            for note in &r.driver.contact.notes {
                eprintln!("   [{:>6.1}s] {}", note.tick as f32 * 0.05, note.text);
            }
            if let Some(c) = r.world.contact {
                eprintln!("   CONTACT: {c:?}\n   phase {} v {:.2} pose {:?}", r.driver.contact.phase_name(), r.driver.odo.v, r.driver.odo.pose);
                contacts += 1;
                continue;
            }
            match r.driver.status() {
                Status::Driving => {
                    ready += 1;
                    let d = k.drive.unwrap();
                    let b = k.brake.unwrap();
                    let s = k.steer.unwrap();
                    assert_eq!(chan.role[d.ch], Role::Drive, "seed {seed}");
                    assert_eq!(chan.role[b.ch], Role::Brake, "seed {seed}");
                    assert_eq!(chan.role[s.ch], Role::Steer, "seed {seed}");
                    assert_eq!(d.sign as f64, chan.sign[d.ch], "seed {seed}: drive polarity");
                    assert_eq!(b.sign as f64, chan.sign[b.ch], "seed {seed}: brake polarity");
                    assert_eq!(s.sign as f64, chan.sign[s.ch], "seed {seed}: steering polarity");
                    let spec = &r.world.design.spec;
                    let true_max = (spec.steer.max_angle.tan() / spec.wheelbase) as f32;
                    eprintln!("   tightest curvature: believed {:.3}, true {:.3}", k.curvature_max, true_max);
                    let err = (k.curvature_max / true_max - 1.0).abs();
                    if err > 0.10 {
                        off += 1;
                        eprintln!("   NOTE seed {seed}: tightest turn off by {:.0} % with {} steering levels measured", err * 100.0, k.curvature.tried());
                    }
                    worst_curv = worst_curv.max(err);
                    times.push(r.world.time);
                }
                Status::Refused(_) => refused += 1,
                Status::Learning(_) => panic!("seed {seed}: still learning after ten minutes"),
            }
        }
        times.sort_by(|a, b| a.partial_cmp(b).unwrap());
        eprintln!("tightest turn off by more than a tenth: {off}");
        assert!(off * 10 <= n, "too many cars with a badly measured turning circle: {off} of {n}");
        assert!(worst_curv < 0.3, "worst turning circle error {worst_curv}");
        eprintln!("ready {ready}, refused {refused}, contacts {contacts} of {n}; learning time median {:.0} s, longest {:.0} s; worst curvature error {:.1} %", times.get(times.len() / 2).copied().unwrap_or(0.0), times.last().copied().unwrap_or(0.0), worst_curv * 100.0);
        assert_eq!(contacts, 0, "first contact must never touch anything");
        assert!(ready as u64 * 100 >= n * 92, "ordinary cars should be learnable: {ready} of {n}");
    }
}

#[cfg(test)]
mod trace {
    use super::*;
    use hh_driver::Status;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    /// Prints one line per second of a first contact. Run with `--ignored --nocapture`, seed in HH_SEED.
    #[test]
    #[ignore]
    fn trace_first_contact() {
        let seed: u64 = std::env::var("HH_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
        let from: f64 = std::env::var("HH_FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0);
        let t = Arc::new(town(seed, DevOpts { parked: 0.0 }));
        let mut rng = Rng::new(seed ^ 0xC0FFEE);
        let world = World::new(t.clone(), ordinary(&mut rng), seed, WorldOpts { cars: 0, pushy: 0.0 });
        let mut r = Rig::new(world, true);
        let y = &t.yard;
        eprintln!("yard half {:.1} x {:.1}, gate at {:?} dir {:.2}, start {:?} heading {:.2}", y.area.hx, y.area.hy, y.area.to_local(y.gate), y.gate_dir, y.area.to_local(y.start), y.start_heading);
        let mut k = 0;
        while matches!(r.driver.status(), Status::Learning(_)) && k < 20 * 500 && r.world.contact.is_none() {
            r.step();
            k += 1;
            if k % 20 == 0 && r.world.time >= from {
                let v = &r.world.vehicle;
                let p = y.area.to_local(v.rear_axle());
                let o = &r.driver.odo;
                eprintln!(
                    "t={:>5.0} true ({:>6.1},{:>6.1}) psi {:>5.2} v {:>5.2} | odo ({:>6.1},{:>6.1}) th {:>5.2} v {:>5.2} dir {:>2.0} | sent {:?} | {}",
                    r.world.time,
                    p.x,
                    p.y,
                    hh_world::geom::wrap(v.psi),
                    v.vx,
                    o.pose.p.x,
                    o.pose.p.y,
                    o.pose.th,
                    o.v,
                    o.dir,
                    r.sent.u.map(|u| (u * 100.0).round() / 100.0),
                    r.driver.contact.phase_name()
                );
            }
        }
        for note in &r.driver.contact.notes {
            eprintln!("   [{:>6.1}s] {}", note.tick as f32 * 0.05, note.text);
        }
        eprintln!("end: {:?} contact {:?}", r.driver.status(), r.world.contact);
        let spec = &r.world.design.spec;
        let k = &r.driver.know;
        eprintln!("spec: L {:.2} T {:.2} steer max {:.3} curve {:.2} rate {:.2} lag {:.2} delay {:.2} offset {:.4}; wheels {:?}", spec.wheelbase, spec.track, spec.steer.max_angle, spec.steer.curve, spec.steer.rate, spec.steer.lag, spec.steer.delay, spec.steer.offset, r.driver.senses.wheels.iter().map(|w| (w.pos, w.scale)).collect::<Vec<_>>());
        for (i, u) in k.curvature.levels.iter().enumerate() {
            let d = spec.steer.max_angle * (u.signum() as f64) * (u.abs() as f64).powf(spec.steer.curve) + spec.steer.offset;
            eprintln!("  steer {:>5.2}: believed {:>7.4} (n {:.0})  true {:>7.4}", u, k.curvature.value[i], k.curvature.n[i], d.tan() / spec.wheelbase);
        }
        eprintln!("  true wheel scale {:.4} m/tick", std::f64::consts::TAU * spec.wheel_radius / 48.0);
    }
}
