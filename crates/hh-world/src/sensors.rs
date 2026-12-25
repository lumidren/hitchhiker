//! Raw sensors. Lidar ranges from ray casts against solids of real height, radar detections with
//! clutter, echoes off walls and under parked vehicles, wheel ticks, a motion sensor that feels
//! the body lean, and a microphone pair that hears around corners.
//!
//! Nothing here produces an object list. A detection does not say what it is.

use crate::geom::{seg_seg, v2, Obb, Prism, Shape, V2};
use crate::rng::Rng;
use crate::town::{Kind, Town};
use crate::traffic::Agent;
use crate::vehicle::{Vehicle, G};
use hh_link::{RadarDet, Sample, StreamType};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    pub pos: [f64; 3],
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl Mount {
    pub fn at(x: f64, y: f64, z: f64, yaw: f64) -> Mount {
        Mount { pos: [x, y, z], yaw, pitch: 0.0, roll: 0.0 }
    }
    pub fn to_link(&self) -> hh_link::Mount {
        hh_link::Mount { pos: [self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32], yaw: self.yaw as f32, pitch: self.pitch as f32, roll: self.roll as f32 }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum SensorKind {
    Lidar { az0: f64, az_step: f64, n_az: usize, rings: Vec<f64>, max_range: f64 },
    Radar { half_fov: f64, max_range: f64 },
    /// `wheel` is 0 to 3: front left, front right, rear left, rear right.
    Wheel { wheel: usize, ticks_per_rev: f64 },
    Motion,
    Sound { baseline: f64 },
}

pub const SOUND_BINS: usize = 7;
pub const SOUND_BANDS: usize = 2;

#[derive(Clone, Debug, PartialEq)]
pub struct SensorSpec {
    pub kind: SensorKind,
    pub mount: Mount,
}

impl SensorSpec {
    pub fn stream_type(&self) -> StreamType {
        match &self.kind {
            SensorKind::Lidar { az0, az_step, n_az, rings, max_range } => StreamType::Lidar {
                az0: *az0 as f32,
                az_step: *az_step as f32,
                n_az: *n_az as u16,
                rings: rings.iter().map(|r| *r as f32).collect(),
                max_range: *max_range as f32,
            },
            SensorKind::Radar { half_fov, max_range } => StreamType::Radar { half_fov: *half_fov as f32, max_range: *max_range as f32 },
            SensorKind::Wheel { .. } => StreamType::Wheel,
            SensorKind::Motion => StreamType::Motion,
            SensorKind::Sound { baseline } => StreamType::Sound { bins: SOUND_BINS as u8, bands: SOUND_BANDS as u8, baseline: *baseline as f32 },
        }
    }

    pub fn name(&self) -> &'static str {
        match self.kind {
            SensorKind::Lidar { .. } => "lidar",
            SensorKind::Radar { .. } => "radar",
            SensorKind::Wheel { .. } => "wheel",
            SensorKind::Motion => "motion",
            SensorKind::Sound { .. } => "sound",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    None,
    /// Sends nothing.
    Dead,
    /// Something is over it: a lidar sees only the cover, a radar or microphone sees almost nothing.
    Covered,
    /// Keeps sending the last thing it saw.
    Stuck,
}

type M3 = [[f64; 3]; 3];

fn mul(a: &M3, b: &M3) -> M3 {
    let mut m = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    m
}

fn apply(m: &M3, v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

fn apply_t(m: &M3, v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

fn rz(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}
/// Positive angle tilts the x axis down.
fn ry(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}
fn rx(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

/// Sensor axes expressed in the vehicle frame.
pub fn mount_matrix(m: &Mount) -> M3 {
    mul(&rz(m.yaw), &mul(&ry(m.pitch), &rx(m.roll)))
}

/// The leaning body's axes expressed in a level frame that shares its heading.
fn tilt_matrix(v: &Vehicle) -> M3 {
    mul(&ry(-v.pitch), &rx(v.roll))
}

/// Where a mounted sensor is in the world right now: ground position, height, and its axes.
fn pose(v: &Vehicle, m: &Mount) -> (V2, f64, M3) {
    let lr = v.eff().lr;
    let tilt = tilt_matrix(v);
    let rel = apply(&tilt, [m.pos[0] - lr, m.pos[1], m.pos[2]]);
    let ground = v.rear_axle() + v2(rel[0] + lr, rel[1]).rot(v.psi);
    let axes = mul(&rz(v.psi), &mul(&tilt, &mount_matrix(m)));
    (ground, rel[2], axes)
}

/// What the weather does to sensors and tyres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Weather {
    /// 0 dry to 1 downpour.
    pub rain: f64,
    /// 0 clear to 1 thick fog.
    pub fog: f64,
}

impl Weather {
    pub const CLEAR: Weather = Weather { rain: 0.0, fog: 0.0 };
    pub fn grip(&self) -> f64 {
        1.0 - 0.3 * self.rain
    }
    fn lidar_reach(&self) -> f64 {
        (1.0 - 0.35 * self.rain) * (1.0 - 0.75 * self.fog)
    }
}

/// Per-sensor memory: biases, tick remainders, the last output.
#[derive(Clone, Debug)]
pub struct SensorState {
    pub fault: Fault,
    last: Sample,
    ticks_seen: f64,
    accel_bias: [f64; 3],
    gyro_bias: [f64; 3],
    hard_iron: [f64; 3],
    dirs: Vec<[f64; 3]>,
}

impl SensorState {
    pub fn new(spec: &SensorSpec, rng: &mut Rng) -> SensorState {
        let mut dirs = Vec::new();
        if let SensorKind::Lidar { az0, az_step, n_az, rings, .. } = &spec.kind {
            for e in rings {
                for i in 0..*n_az {
                    let a = az0 + az_step * i as f64;
                    dirs.push([e.cos() * a.cos(), e.cos() * a.sin(), e.sin()]);
                }
            }
        }
        SensorState {
            fault: Fault::None,
            last: Sample::None,
            ticks_seen: 0.0,
            accel_bias: [rng.gauss(0.0, 0.04), rng.gauss(0.0, 0.04), rng.gauss(0.0, 0.04)],
            gyro_bias: [rng.gauss(0.0, 0.006), rng.gauss(0.0, 0.006), rng.gauss(0.0, 0.006)],
            hard_iron: [rng.gauss(0.0, 0.04), rng.gauss(0.0, 0.04), rng.gauss(0.0, 0.04)],
            dirs,
        }
    }
}

/// What the motion sensor felt during one tick, summed over the physics steps.
#[derive(Clone, Copy, Debug, Default)]
pub struct MotionSum {
    force: [f64; 3],
    rate: [f64; 3],
    n: f64,
}

impl MotionSum {
    /// Adds one physics step. `m` is the motion sensor's mount.
    pub fn add(&mut self, v: &Vehicle, m: &Mount) {
        let lr = v.eff().lr;
        let px = m.pos[0] - lr;
        let py = m.pos[1];
        // Acceleration of the sensor's point in the body frame, then the part of gravity the lean lets in.
        let ax = v.ax - v.rdot * py - v.r * v.r * px;
        let ay = v.ay + v.rdot * px - v.r * v.r * py;
        self.force[0] += ax + G * v.pitch.sin();
        self.force[1] += ay + G * v.roll.sin();
        self.force[2] += G * v.pitch.cos() * v.roll.cos();
        self.rate[0] += v.roll_rate;
        self.rate[1] += -v.pitch_rate;
        self.rate[2] += v.r;
        self.n += 1.0;
    }
}

/// Everything a sensor reading needs to know about the moment.
pub struct Scene<'a> {
    pub town: &'a Town,
    pub agents: &'a [Agent],
    pub vehicle: &'a Vehicle,
    pub weather: Weather,
    pub time: f64,
    /// The vehicle's own bodywork: a sensor cannot see through it.
    pub own_body: [Prism; 2],
}

/// Field at the simulated location: north is +y, and it dips into the ground.
const FIELD: [f64; 3] = [0.0, 0.25, -0.40];

pub fn read(spec: &SensorSpec, st: &mut SensorState, sc: &Scene, motion: &MotionSum, tick: u32, rng: &mut Rng) -> Sample {
    if st.fault == Fault::Dead {
        return Sample::None;
    }
    if st.fault == Fault::Stuck {
        return st.last.clone();
    }
    let out = match &spec.kind {
        SensorKind::Lidar { n_az, rings, max_range, .. } => {
            if tick % 2 != 0 {
                return Sample::None;
            }
            lidar(spec, st, sc, *n_az * rings.len(), *max_range, rng)
        }
        SensorKind::Radar { half_fov, max_range } => radar(spec, st, sc, *half_fov, *max_range, rng),
        SensorKind::Wheel { wheel, ticks_per_rev } => {
            let total = sc.vehicle.wheel_turn[*wheel] * ticks_per_rev / std::f64::consts::TAU;
            let whole = total.floor();
            let mut n = (whole - st.ticks_seen).max(0.0);
            st.ticks_seen = whole;
            // A tick is missed now and then.
            if n > 0.0 && rng.chance(0.002) {
                n -= 1.0;
            }
            Sample::Wheel(n as u32)
        }
        SensorKind::Motion => {
            let n = motion.n.max(1.0);
            let v = sc.vehicle;
            let shake = 0.035 + 0.004 * v.vx.abs() + if v.mods.flat.iter().any(|f| *f) { 0.03 * v.vx.abs() } else { 0.0 };
            let body_force = [motion.force[0] / n, motion.force[1] / n, motion.force[2] / n];
            let body_rate = [motion.rate[0] / n, motion.rate[1] / n, motion.rate[2] / n];
            let m = mount_matrix(&spec.mount);
            let f = apply_t(&m, body_force);
            let w = apply_t(&m, body_rate);
            // The field as the leaning, turned body sees it, plus what the body's own iron adds.
            let level = apply_t(&rz(v.psi), FIELD);
            let body_field = apply_t(&tilt_matrix(v), level);
            let b = apply_t(&m, [body_field[0] + st.hard_iron[0], body_field[1] + st.hard_iron[1], body_field[2] + st.hard_iron[2]]);
            let mut accel = [0.0f32; 3];
            let mut gyro = [0.0f32; 3];
            let mut mag = [0.0f32; 3];
            for k in 0..3 {
                accel[k] = (f[k] + st.accel_bias[k] + rng.gauss(0.0, shake)) as f32;
                gyro[k] = (w[k] + st.gyro_bias[k] + rng.gauss(0.0, 0.002 + 0.0002 * v.vx.abs())) as f32;
                mag[k] = (b[k] + rng.gauss(0.0, 0.004)) as f32;
            }
            Sample::Motion { accel, gyro, mag }
        }
        SensorKind::Sound { baseline } => {
            if tick % 2 != 0 {
                return Sample::None;
            }
            sound(spec, st, sc, *baseline, rng)
        }
    };
    st.last = out.clone();
    out
}

fn agent_prism(a: &Agent) -> Prism {
    let (_, _, h, clear) = a.kind.size();
    Prism { shape: a.shape(), z0: clear, z1: h }
}

fn lidar(spec: &SensorSpec, st: &SensorState, sc: &Scene, beams: usize, max_range: f64, rng: &mut Rng) -> Sample {
    let mut out = vec![0.0f32; beams];
    if st.fault == Fault::Covered {
        // The cover is a few centimetres in front of the window.
        for r in &mut out {
            *r = rng.range(0.04, 0.09) as f32;
        }
        return Sample::Lidar(out);
    }
    let (o, oz, axes) = pose(sc.vehicle, &spec.mount);
    let reach = max_range * sc.weather.lidar_reach();
    let near: Vec<Prism> = sc.agents.iter().filter(|a| a.pos.dist(o) < reach + 6.0).map(agent_prism).collect();
    let drop = 0.01 + 0.06 * sc.weather.rain + 0.05 * sc.weather.fog;
    for (k, dir) in st.dirs.iter().enumerate() {
        let w = apply(&axes, *dir);
        let hl = w[0].hypot(w[1]);
        let mut best = f64::INFINITY;
        let mut on_ground = false;
        if hl < 1e-6 {
            if w[2] < 0.0 {
                best = oz;
                on_ground = true;
            }
        } else {
            let d = v2(w[0] / hl, w[1] / hl);
            let tz = w[2] / hl;
            let max_h = reach * hl;
            let mut s_best = f64::INFINITY;
            if tz < 0.0 {
                s_best = -oz / tz;
                on_ground = true;
            }
            if let Some((s, id)) = sc.town.cast(o, d, oz, tz, max_h.min(s_best)) {
                if s < s_best {
                    s_best = s;
                    // Landing on top of a pavement is still ground as far as reflectivity goes.
                    let solid = &sc.town.solids[id];
                    on_ground = solid.kind == Kind::Slab && (oz + tz * s - solid.prism.z1).abs() < 1e-6;
                }
            }
            for p in &near {
                if let Some(s) = p.hit(o, d, oz, tz) {
                    if s < s_best {
                        s_best = s;
                        on_ground = false;
                    }
                }
            }
            // The vehicle's own body. A sensor sits on the skin, so a beam that only clips a
            // corner's worth of bodywork is leaving, not looking through.
            for p in &sc.own_body {
                if let Some((s_in, s_out)) = p.shape.ray(o, d) {
                    if s_out - s_in > 0.35 {
                        if let Some(s) = p.hit(o, d, oz, tz) {
                            if s < s_best {
                                s_best = s.max(0.05);
                                on_ground = false;
                            }
                        }
                    }
                }
            }
            if s_best <= max_h {
                best = s_best / hl;
            }
        }
        if !best.is_finite() || best > reach {
            continue;
        }
        // Flat ground far away sends little light back.
        let keep = if on_ground { (1.25 - best / 28.0).clamp(0.05, 1.0) } else { 1.0 };
        if rng.chance(drop) || !rng.chance(keep) {
            continue;
        }
        let mut r = best + rng.gauss(0.0, 0.02 + 0.0008 * best);
        // Rain puts drops in the beam.
        if sc.weather.rain > 0.0 && rng.chance(0.02 * sc.weather.rain) {
            r = rng.range(0.5, best.max(0.6));
        }
        out[k] = r.max(0.03) as f32;
    }
    Sample::Lidar(out)
}

fn detect_chance(snr: f64) -> f64 {
    1.0 / (1.0 + (-(snr - 10.0) / 1.5).exp())
}

/// Radar cross-section in decibels relative to a car-sized reflector at the reference used below.
fn rcs(kind: crate::traffic::AgentKind) -> f64 {
    use crate::traffic::AgentKind::*;
    match kind {
        Car => 10.0,
        Van => 13.0,
        Truck => 18.0,
        Cyclist => 0.0,
        Adult => -3.0,
        Child => -8.0,
    }
}

fn radar(spec: &SensorSpec, st: &SensorState, sc: &Scene, half_fov: f64, max_range: f64, rng: &mut Rng) -> Sample {
    let mut dets: Vec<RadarDet> = Vec::new();
    let v = sc.vehicle;
    let (o, oz, axes) = pose(v, &spec.mount);
    let axis = axes[1][0].atan2(axes[0][0]);
    let vs = v.point_velocity(v2(spec.mount.pos[0], spec.mount.pos[1]));
    let muffle = if st.fault == Fault::Covered { -30.0 } else { 0.0 } - 4.0 * sc.weather.rain;
    let z = oz.clamp(0.3, 1.2);
    let push = |range: f64, bearing_world: f64, rate: f64, snr: f64, rng: &mut Rng, dets: &mut Vec<RadarDet>| {
        let snr = snr + muffle + rng.gauss(0.0, 2.5);
        if range > max_range || range < 0.4 || !rng.chance(detect_chance(snr)) {
            return;
        }
        let b = crate::geom::wrap(bearing_world - axis);
        if b.abs() > half_fov {
            return;
        }
        let blur = 0.02 + 0.03 * (-(snr - 10.0) / 10.0).exp().min(3.0);
        dets.push(RadarDet {
            range: (range + rng.gauss(0.0, 0.15)) as f32,
            bearing: (b + rng.gauss(0.0, blur)) as f32,
            speed: (rate + rng.gauss(0.0, 0.10)) as f32,
            snr: snr as f32,
        });
    };

    // The stationary world: walls, posts, parked vehicles.
    let rays = 48;
    for k in 0..rays {
        let b = -half_fov + 2.0 * half_fov * (k as f64 + rng.unit()) / rays as f64;
        let d = V2::from_angle(axis + b);
        if let Some((s, id)) = sc.town.cast(o, d, z, 0.0, max_range) {
            let kind = sc.town.solids[id].kind;
            let strength = match kind {
                Kind::Building | Kind::Wall => 6.0,
                Kind::Parked => 10.0,
                Kind::Pole => 2.0,
                Kind::Slab => -20.0,
            };
            push(s, axis + b, -vs.dot(d), 30.0 + strength - 40.0 * (s / 10.0).log10(), rng, &mut dets);
        }
    }

    // Walls close enough to act as mirrors: (face start, face end, outward normal).
    let mut mirrors: Vec<(V2, V2, V2)> = Vec::new();
    for s in &sc.town.solids {
        if s.kind != Kind::Building {
            continue;
        }
        if let Shape::Box(b) = s.prism.shape {
            if b.c.dist(o) > 55.0 + b.radius() {
                continue;
            }
            let c = b.corners();
            for i in 0..4 {
                let a = c[i];
                let e = c[(i + 1) % 4];
                if a.dist(e) < 4.0 {
                    continue;
                }
                let n = ((a + e) * 0.5 - b.c).norm();
                if (o - a).dot(n) > 0.2 {
                    mirrors.push((a, e, n));
                }
            }
        }
    }

    // Road users.
    for a in sc.agents {
        let to = a.pos - o;
        let dist = to.len();
        if dist > max_range * 1.6 || dist < 0.3 {
            continue;
        }
        let (_, _, h, _) = a.kind.size();
        let az = (h * 0.5).min(z);
        let vel = a.velocity();
        let base = 28.0 + rcs(a.kind);
        // Direct, or through the gap under parked vehicles.
        let mut under = 0;
        let mut walled = false;
        let dir = to * (1.0 / dist);
        sc.town.index.walk(o, dir, dist, |ids, _| {
            for id in ids {
                let s = &sc.town.solids[*id as usize];
                if s.kind == Kind::Slab {
                    continue;
                }
                let solid = Prism { z0: 0.0, ..s.prism };
                if solid.blocks(o, a.pos, az.max(0.3)) {
                    if s.kind == Kind::Parked {
                        under += 1;
                    } else {
                        walled = true;
                        return false;
                    }
                }
            }
            true
        });
        if !walled {
            // Each parked vehicle in the way is counted once per cell it spans; cap it.
            let loss = 14.0 * (under.min(2)) as f64;
            let near_side = a.pos - dir * (a.kind.size().1 * 0.6);
            let r = near_side.dist(o);
            let rate = (vel - vs).dot(dir);
            push(r, dir.angle(), rate, base - loss - 40.0 * (r / 10.0).log10(), rng, &mut dets);
            if a.kind.is_motor() && under == 0 {
                // A vehicle is more than one reflector.
                let side = a.pos + V2::from_angle(a.heading) * rng.range(-1.5, 1.5);
                let d2 = (side - o).norm();
                push(side.dist(o), d2.angle(), (vel - vs).dot(d2), base - 4.0 - 40.0 * (dist / 10.0).log10(), rng, &mut dets);
            }
            continue;
        }
        // Hidden behind a building: try one bounce off each mirror.
        let mut best: Option<(f64, f64, f64, f64)> = None;
        for (m0, m1, n) in &mirrors {
            if (a.pos - *m0).dot(*n) <= 0.2 {
                continue;
            }
            let image = a.pos - *n * (2.0 * (a.pos - *m0).dot(*n));
            let Some(t) = seg_seg(o, image, *m0, *m1) else { continue };
            let q = o.lerp(image, t) + *n * 0.12;
            if !sc.town.clear(o, q, z) || !sc.town.clear(q, a.pos, az.max(0.3)) {
                continue;
            }
            let path = o.dist(image);
            let image_vel = vel - *n * (2.0 * vel.dot(*n));
            let u = (image - o).norm();
            let rate = (image_vel - vs).dot(u);
            let snr = base - 8.0 - 40.0 * (path / 10.0).log10();
            if best.map_or(true, |b| snr > b.3) {
                best = Some((path, u.angle(), rate, snr));
            }
        }
        if let Some((path, bearing, rate, snr)) = best {
            push(path, bearing, rate, snr, rng, &mut dets);
        }
    }

    // False alarms.
    for _ in 0..rng.poisson(1.2) {
        let b = rng.range(-half_fov, half_fov);
        dets.push(RadarDet { range: rng.range(1.0, max_range) as f32, bearing: b as f32, speed: rng.range(-12.0, 12.0) as f32, snr: rng.range(8.0, 13.0) as f32 });
    }
    dets.sort_by(|a, b| a.range.partial_cmp(&b.range).unwrap_or(std::cmp::Ordering::Equal));
    dets.truncate(64);
    Sample::Radar(dets)
}

fn sound(spec: &SensorSpec, st: &SensorState, sc: &Scene, _baseline: f64, rng: &mut Rng) -> Sample {
    let v = sc.vehicle;
    let (o, _, axes) = pose(v, &spec.mount);
    let axis = axes[1][0].atan2(axes[0][0]);
    let ear = 1.2;
    // Power per band and arrival bin. Bin 0 is fully to the pair's right, the last fully to its left.
    let mut power = [[0.0f64; SOUND_BINS]; SOUND_BANDS];
    // Corners sound can bend around, seen from here.
    let mut corners: Vec<V2> = Vec::new();
    for s in &sc.town.solids {
        if s.kind != Kind::Building {
            continue;
        }
        if let Shape::Box(b) = s.prism.shape {
            if b.c.dist(o) > 38.0 + b.radius() {
                continue;
            }
            for c in b.grown(0.35).corners() {
                if c.dist(o) < 45.0 && sc.town.clear(o, c, ear) {
                    corners.push(c);
                }
            }
        }
    }
    for a in sc.agents {
        if !a.kind.is_motor() {
            continue;
        }
        let dist = a.pos.dist(o);
        if dist > 110.0 || dist < 0.5 {
            continue;
        }
        let level = a.sound();
        // (path length, arrival direction, extra loss low band, extra loss high band)
        let mut best: Option<(f64, f64, f64, f64)> = None;
        if sc.town.clear(o, a.pos, ear) {
            best = Some((dist, (a.pos - o).angle(), 0.0, 0.0));
        } else if dist < 85.0 {
            for c in &corners {
                if !sc.town.clear(*c, a.pos, ear) {
                    continue;
                }
                let d1 = (*c - a.pos).norm();
                let d2 = (o - *c).norm();
                let bend = d1.cross(d2).atan2(d1.dot(d2)).abs() / std::f64::consts::FRAC_PI_2;
                let path = c.dist(a.pos) + c.dist(o);
                let lo = 6.0 + 6.0 * bend;
                let hi = 10.0 + 14.0 * bend;
                let better = best.map_or(true, |b| path + 3.0 * lo < b.0 + 3.0 * b.2);
                if better {
                    best = Some((path, (*c - o).angle(), lo, hi));
                }
            }
        }
        let Some((path, from, lo, hi)) = best else { continue };
        let spread = -20.0 * (path / 10.0).log10();
        let rel = crate::geom::wrap(from - axis);
        // A pair cannot tell front from back: only the sine of the angle shows.
        let x = rel.sin();
        let bin = (((x + 1.0) * 0.5) * (SOUND_BINS as f64 - 1.0)).round() as usize;
        for (band, loss, tilt) in [(0usize, lo, 0.0), (1usize, hi, -4.0)] {
            let p = 10f64.powf((level + spread - loss + tilt) / 10.0);
            power[band][bin] += 0.6 * p;
            if bin > 0 {
                power[band][bin - 1] += 0.2 * p;
            }
            if bin + 1 < SOUND_BINS {
                power[band][bin + 1] += 0.2 * p;
            }
        }
    }
    // The car's own noise and the wind, the same in every bin.
    let own = 10f64.powf((40.0 + 30.0 * (v.vx.abs().max(1.0) / 10.0).log10()) / 10.0) + 10f64.powf((34.0 + 8.0 * sc.weather.rain) / 10.0);
    let muffle = if st.fault == Fault::Covered { 0.01 } else { 1.0 };
    let mut out = Vec::with_capacity(SOUND_BANDS * SOUND_BINS);
    for band in power.iter() {
        for p in band.iter() {
            let total = (p * muffle + own) * rng.range(0.8, 1.25);
            out.push((10.0 * total.log10()) as f32);
        }
    }
    Sample::Sound(out)
}

/// A footprint with heights, for vehicles standing at the kerb.
pub fn parked_prism(at: V2, heading: f64, kind: crate::traffic::AgentKind) -> Prism {
    let (hl, hw, h, clear) = kind.size();
    Prism { shape: Shape::Box(Obb::new(at, hl, hw, heading)), z0: clear, z1: h }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mount_pitch_points_the_beam_down() {
        let m = Mount { pos: [0.0, 0.0, 1.0], yaw: 0.0, pitch: 0.2, roll: 0.0 };
        let d = apply(&mount_matrix(&m), [1.0, 0.0, 0.0]);
        assert!(d[2] < -0.19 && d[0] > 0.97);
    }

    #[test]
    fn yaw_then_pitch() {
        let m = Mount { pos: [0.0; 3], yaw: std::f64::consts::FRAC_PI_2, pitch: 0.1, roll: 0.0 };
        let d = apply(&mount_matrix(&m), [1.0, 0.0, 0.0]);
        // The sensor looks left and slightly down.
        assert!(d[1] > 0.99 && d[2] < -0.09 && d[0].abs() < 1e-9);
    }

    #[test]
    fn matrices_invert_by_transpose() {
        let m = mount_matrix(&Mount { pos: [0.0; 3], yaw: 0.7, pitch: -0.2, roll: 0.4 });
        let v = [0.3, -1.2, 2.0];
        let back = apply_t(&m, apply(&m, v));
        for k in 0..3 {
            assert!((back[k] - v[k]).abs() < 1e-12);
        }
    }
}
