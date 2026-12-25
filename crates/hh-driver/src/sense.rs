//! Turning raw streams into something to reason with: where each lidar echo is relative to the
//! vehicle and how high above the road, how the vehicle is accelerating and turning, how many
//! ticks each wheel sensor counted.
//!
//! Everything here works in the vehicle's own frame: x along the direction it calls forward,
//! y to its left, z up, origin on the ground under its kinematic centre.

use crate::math::*;
use hh_link::{Frame, Mount, Sample, StreamType, Told};
use std::collections::BTreeMap;

/// Which stream is what.
#[derive(Clone, Debug, Default)]
pub struct Streams {
    pub lidars: Vec<usize>,
    pub radars: Vec<usize>,
    pub wheels: Vec<usize>,
    pub motion: Option<usize>,
    pub sounds: Vec<usize>,
}

impl Streams {
    pub fn of(told: &Told) -> Streams {
        let mut s = Streams::default();
        for (i, st) in told.streams.iter().enumerate() {
            match st.ty {
                StreamType::Lidar { .. } => s.lidars.push(i),
                StreamType::Radar { .. } => s.radars.push(i),
                StreamType::Wheel => s.wheels.push(i),
                StreamType::Motion => {
                    if s.motion.is_none() {
                        s.motion = Some(i)
                    }
                }
                StreamType::Sound { .. } => s.sounds.push(i),
            }
        }
        s
    }
}

/// Where the driver believes a sensor is, and how sure it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountBelief {
    /// Sensor axes in the vehicle frame.
    pub rot: M3,
    pub pos: V3,
    /// One standard deviation of the position, metres, per axis. Large means unknown.
    pub pos_sd: V3,
    /// One standard deviation of the heading about the vertical, radians.
    pub yaw_sd: f32,
}

impl MountBelief {
    pub fn told(m: &Mount) -> MountBelief {
        MountBelief { rot: M3::from_ypr(m.yaw, m.pitch, m.roll), pos: m.pos, pos_sd: [0.02; 3], yaw_sd: 0.005 }
    }
    pub fn unknown(max_len: f32, max_wid: f32) -> MountBelief {
        MountBelief { rot: M3::ID, pos: [0.0; 3], pos_sd: [max_len, max_wid, 2.0], yaw_sd: PI }
    }
    pub fn yaw(&self) -> f32 {
        self.rot.0[1][0].atan2(self.rot.0[0][0])
    }
    pub fn known(&self) -> bool {
        self.yaw_sd < 0.1 && self.pos_sd[0] < 0.5 && self.pos_sd[1] < 0.5
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// At road level.
    Road,
    /// A step up of a hand's width or two: a kerb or the top of a pavement.
    Kerb,
    /// Anything a car should not touch.
    Thing,
    /// Too far to say how high it is.
    Far,
}

/// One lidar echo in the vehicle frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Echo {
    pub p: V2,
    /// Height above the road surface.
    pub h: f32,
    pub class: Class,
    /// Beam index within its lidar.
    pub beam: u32,
    /// Which lidar it came from.
    pub src: u8,
}

/// The plane of the road as seen from the leaning vehicle: height = a + b*x + c*y in vehicle coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Plane {
    pub a: f32,
    pub b: f32,
    pub c: f32,
}

impl Plane {
    pub fn at(&self, p: V2) -> f32 {
        self.a + self.b * p.x + self.c * p.y
    }
}

/// How the road plane moves with acceleration: the body leans, and everything bolted to it with it.
#[derive(Clone, Debug, Default)]
pub struct Lean {
    /// The plane with no acceleration.
    pub rest: Plane,
    /// Pitch of the plane per unit of forward acceleration, and roll per unit sideways.
    pub b_per_ax: f32,
    pub c_per_ay: f32,
    fit_b: Line,
    fit_c: Line,
    /// Slow correction of the resting plane, for loads that change the stance.
    pub drift: Plane,
    /// The plane measured on the latest scan, if the road under the car could be seen.
    pub seen: Option<Plane>,
    /// The plane in use for reading the latest scan.
    pub now: Plane,
    /// How far the measured plane has recently been from what the model says: height and pitch.
    pub miss: (f32, f32),
    /// How far the body leans right now, as pitch and roll of the road plane away from its resting
    /// place. The rate sensor carries the fast part, the acceleration model or a measured plane the
    /// slow part.
    pub tilt: (f32, f32),
    /// True once the rate sensor has been heard from: the tilt is then being followed.
    pub tracked: bool,
    /// Height of the plane at the vehicle's origin per unit of pitch: the body turns about a point
    /// some way ahead of the origin, not about the origin.
    pub a_per_b: f32,
    fit_a: Line,
}

impl Lean {
    pub fn plane(&self, ax: f32, ay: f32) -> Plane {
        Plane { a: self.rest.a + self.drift.a + self.a_per_b * self.b_per_ax * ax, b: self.rest.b + self.drift.b + self.b_per_ax * ax, c: self.rest.c + self.drift.c + self.c_per_ay * ay }
    }

    /// One frame of the rate sensor: `wx` is the roll rate (left side rising), `wy` the pitch rate
    /// (nose dropping), both in the vehicle frame. A nose that drops makes the road ahead rise.
    pub fn advance(&mut self, wx: f32, wy: f32, ax: f32, ay: f32, dt: f32) {
        self.tracked = true;
        self.tilt.0 += wy * dt;
        self.tilt.1 -= wx * dt;
        // What the suspension settles at for this acceleration, as far as that has been learned.
        // Without it the rate sensor's small offset would add up for ever.
        let k = dt / 1.2;
        self.tilt.0 += k * (self.b_per_ax * ax - self.tilt.0);
        self.tilt.1 += k * (self.c_per_ay * ay - self.tilt.1);
        self.tilt.0 = self.tilt.0.clamp(-0.15, 0.15);
        self.tilt.1 = self.tilt.1.clamp(-0.15, 0.15);
    }

    /// The road plane as the lean now stands.
    pub fn plane_tracked(&self) -> Plane {
        Plane { a: self.rest.a + self.drift.a + self.a_per_b * self.tilt.0, b: self.rest.b + self.drift.b + self.tilt.0, c: self.rest.c + self.drift.c + self.tilt.1 }
    }

    /// Pulls the followed tilt towards a plane that was measured. `roll` says the measurement
    /// includes roll.
    pub fn correct(&mut self, seen: &Plane, gain: f32, roll: bool) {
        self.tilt.0 += gain * (seen.b - self.rest.b - self.drift.b - self.tilt.0);
        if roll {
            self.tilt.1 += gain * (seen.c - self.rest.c - self.drift.c - self.tilt.1);
        }
    }

    /// Learns from a plane measured on ground known to be flat, together with the acceleration at the time.
    pub fn learn(&mut self, measured: Plane, ax: f32, ay: f32) {
        self.fit_b.add(ax, measured.b);
        self.fit_c.add(ay, measured.c);
        self.fit_a.add(measured.b, measured.a);
        if self.fit_a.spread_x() > 0.004 {
            if let Some((_, k)) = self.fit_a.fit() {
                self.a_per_b = k.clamp(-6.0, 6.0);
            }
        }
        if self.fit_b.spread_x() > 0.25 {
            if let Some((_, k)) = self.fit_b.fit() {
                self.b_per_ax = k.clamp(-0.03, 0.03);
            }
        }
        if self.fit_c.spread_x() > 0.25 {
            if let Some((_, k)) = self.fit_c.fit() {
                self.c_per_ay = k.clamp(-0.03, 0.03);
            }
        }
    }
}

/// A cell of space, in a sensor's own frame, that has returned echoes of the vehicle itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OwnCell {
    /// Times an echo was found here at clearly different places along the way.
    pub votes: u8,
    /// Odometer reading at the last vote, and at the last time anything was seen here.
    voted_at: f32,
    seen_at: f32,
    /// Marked at rest, before the vehicle had moved: believed until the vehicle moves on without it.
    seeded: bool,
    /// Heading of the vehicle at the first vote.
    heading0: f32,
    /// The vehicle has turned between votes. A wall beside a car that drives straight also keeps
    /// its place in the sensor's frame; only the car's own body keeps it through a turn.
    turned: bool,
}

const OWN_CELL: f32 = 0.4;

fn own_key(p: V3) -> Option<u32> {
    let mut key = 0u32;
    for v in p {
        let i = (v / OWN_CELL).floor() + 64.0;
        if !(0.0..128.0).contains(&i) {
            return None;
        }
        key = key * 128 + i as u32;
    }
    Some(key)
}

/// One lidar: its beams, where it is believed to sit, which beams look at the vehicle's own body.
#[derive(Clone, Debug)]
pub struct Lidar {
    pub stream: usize,
    pub n_az: usize,
    pub rings: usize,
    pub az0: f32,
    pub az_step: f32,
    pub elev: Vec<f32>,
    pub dirs: Vec<V3>,
    pub max_range: f32,
    pub mount: MountBelief,
    /// Range of each beam while the vehicle stood still at the start. Zero if there was no echo.
    pub rest: Vec<f32>,
    rest_n: Vec<u16>,
    /// Places in the sensor's own frame where an echo is the vehicle's own bodywork.
    pub own: BTreeMap<u32, OwnCell>,
    /// Ticks since the last scan arrived.
    pub silent: u32,
    /// Share of beams with an echo in the last scan.
    pub fill: f32,
    pub scans: u32,
    /// Level ring (the one nearest to horizontal in the vehicle frame).
    pub level_ring: usize,
}

impl Lidar {
    pub fn new(stream: usize, ty: &StreamType, mount: MountBelief) -> Option<Lidar> {
        let StreamType::Lidar { az0, az_step, n_az, rings, max_range } = ty else { return None };
        let mut dirs = Vec::with_capacity(*n_az as usize * rings.len());
        for e in rings {
            for i in 0..*n_az {
                let a = az0 + az_step * i as f32;
                dirs.push([e.cos() * a.cos(), e.cos() * a.sin(), e.sin()]);
            }
        }
        let n = dirs.len();
        let mut l = Lidar {
            stream,
            n_az: *n_az as usize,
            rings: rings.len(),
            az0: *az0,
            az_step: *az_step,
            elev: rings.clone(),
            dirs,
            max_range: *max_range,
            mount,
            rest: vec![0.0; n],
            rest_n: vec![0; n],
            own: BTreeMap::new(),
            silent: 0,
            fill: 0.0,
            scans: 0,
            level_ring: 0,
        };
        l.pick_level_ring();
        Some(l)
    }

    /// The ring whose beams are, on average, closest to level in the vehicle frame.
    pub fn pick_level_ring(&mut self) {
        let mut best = (f32::INFINITY, 0);
        for ring in 0..self.rings {
            let mut worst: f32 = 0.0;
            for i in (0..self.n_az).step_by(8) {
                let d = self.mount.rot.apply(self.dirs[ring * self.n_az + i]);
                worst = worst.max(d[2].abs());
            }
            if worst < best.0 {
                best = (worst, ring);
            }
        }
        self.level_ring = best.1;
    }

    /// Direction of a beam in the vehicle frame.
    pub fn dir(&self, beam: usize) -> V3 {
        self.mount.rot.apply(self.dirs[beam])
    }

    /// Records a scan taken while standing still: the baseline for telling the own body apart.
    pub fn note_rest(&mut self, ranges: &[f32]) {
        for (k, r) in ranges.iter().enumerate().take(self.rest.len()) {
            if *r > 0.0 {
                let n = self.rest_n[k] as f32;
                self.rest[k] = (self.rest[k] * n + r) / (n + 1.0);
                self.rest_n[k] = self.rest_n[k].saturating_add(1);
            }
        }
    }

    fn seed(&mut self, beam: usize) {
        let r = self.rest[beam];
        let d = self.dirs[beam];
        if let Some(key) = own_key([r * d[0], r * d[1], r * d[2]]) {
            self.own.insert(key, OwnCell { votes: 1, voted_at: 0.0, seen_at: 0.0, seeded: true, heading0: 0.0, turned: false });
        }
    }

    /// Before the vehicle has moved, an echo closer than this is taken to be its own body.
    pub fn mark_suspects(&mut self, reach: f32) {
        self.own.clear();
        for k in 0..self.rest.len() {
            if self.rest_n[k] >= 3 && self.rest[k] < reach {
                self.seed(k);
            }
        }
    }

    /// With the mount known: an echo at rest that lies inside the largest body the car could have is
    /// taken to be the car. `x0..x1` and `half` describe that body in the vehicle frame.
    pub fn mark_suspects_in(&mut self, x0: f32, x1: f32, half: f32) {
        self.own.clear();
        for k in 0..self.rest.len() {
            if self.rest_n[k] < 3 {
                continue;
            }
            let r = self.rest[k];
            let d = self.mount.rot.apply(self.dirs[k]);
            let x = self.mount.pos[0] + r * d[0];
            let y = self.mount.pos[1] + r * d[1];
            let z = self.mount.pos[2] + r * d[2];
            if x > x0 - 0.2 && x < x1 + 0.2 && y.abs() < half + 0.2 && z > 0.1 {
                self.seed(k);
            }
        }
    }

    /// While the vehicle moves through a place where nothing else moves: an echo that keeps coming
    /// from the same spot in the sensor's own frame is the vehicle. `travelled` is the odometer and
    /// `heading` the direction the vehicle faces. With the mount known, only spots inside the largest
    /// body the car could have (`body`: rear, front, half width) are candidates. Without it, only
    /// spots within `reach` of the sensor, and they must keep their place through a turn.
    pub fn learn_own(&mut self, ranges: &[f32], travelled: f32, heading: f32, body: Option<(f32, f32, f32)>, reach: f32) {
        let known = self.mount.known();
        for k in 0..self.dirs.len().min(ranges.len()) {
            let r = ranges[k];
            if r <= 0.0 || r > reach {
                continue;
            }
            let d = self.dirs[k];
            let p = [r * d[0], r * d[1], r * d[2]];
            if let (true, Some((x0, x1, half))) = (known, body) {
                let q = self.mount.rot.apply(p);
                let (x, y, z) = (self.mount.pos[0] + q[0], self.mount.pos[1] + q[1], self.mount.pos[2] + q[2]);
                if x < x0 - 0.2 || x > x1 + 0.2 || y.abs() > half + 0.2 || z < 0.1 {
                    continue;
                }
            }
            let Some(key) = own_key(p) else { continue };
            let c = self.own.entry(key).or_insert(OwnCell { votes: 0, voted_at: travelled - 1.0, seen_at: travelled, seeded: false, heading0: heading, turned: known });
            c.seen_at = travelled;
            if wrap(heading - c.heading0).abs() > 0.35 {
                c.turned = true;
            }
            if travelled - c.voted_at >= 0.5 {
                c.votes = c.votes.saturating_add(1);
                c.voted_at = travelled;
            }
        }
        // A cell marked at rest that the vehicle has left behind was something else.
        self.own.retain(|_, c| !(c.seeded && c.votes < 2 && travelled - c.seen_at > 4.0) && !(c.votes < 2 && !c.seeded && travelled - c.seen_at > 3.0));
    }

    /// True if an echo at this point of the sensor's own frame is the vehicle's body: its cell, or
    /// one right next to it, has been confirmed, or was marked at rest and not yet disproved.
    pub fn is_own(&self, beam: usize, range: f32) -> bool {
        if self.own.is_empty() {
            return false;
        }
        let d = self.dirs[beam];
        let p = [range * d[0], range * d[1], range * d[2]];
        for dx in [-1.0f32, 0.0, 1.0] {
            for dy in [-1.0f32, 0.0, 1.0] {
                for dz in [-1.0f32, 0.0, 1.0] {
                    // Only the six face neighbours and the cell itself.
                    if dx.abs() + dy.abs() + dz.abs() > 1.0 {
                        continue;
                    }
                    let q = [p[0] + dx * OWN_CELL * 0.75, p[1] + dy * OWN_CELL * 0.75, p[2] + dz * OWN_CELL * 0.75];
                    if let Some(c) = own_key(q).and_then(|k| self.own.get(&k)) {
                        if c.votes >= 2 && c.turned || c.seeded {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// Number of cells known to hold the vehicle's own body.
    pub fn own_cells(&self) -> usize {
        self.own.values().filter(|c| c.votes >= 2 && c.turned || c.seeded).count()
    }

    /// Turns a scan into echoes in the vehicle frame, classed by height above the road plane.
    pub fn echoes(&self, ranges: &[f32], road: &Plane, src: u8, out: &mut Vec<Echo>) {
        let n = self.dirs.len().min(ranges.len());
        for k in 0..n {
            let r = ranges[k];
            if r <= 0.0 || self.is_own(k, r) {
                continue;
            }
            let d = self.mount.rot.apply(self.dirs[k]);
            let p = v2(self.mount.pos[0] + r * d[0], self.mount.pos[1] + r * d[1]);
            let z = self.mount.pos[2] + r * d[2];
            let h = z - road.at(p);
            let flat = (r * r - (r * d[2]) * (r * d[2])).max(0.0).sqrt();
            // Height is only as good as the lean estimate, and that error grows with distance: a
            // tenth of a degree is 4 cm at 24 m. What cannot be told apart is left unclassed.
            let class = if h > 0.30 + 0.004 * flat {
                Class::Thing
            } else if flat > 24.0 {
                Class::Far
            } else if h > 0.075 + 0.0015 * flat {
                Class::Kerb
            } else if h < 0.075 - 0.0025 * flat {
                Class::Road
            } else {
                Class::Far
            };
            out.push(Echo { p, h, class, beam: k as u32, src });
        }
    }

    /// Fits the road plane to the echoes that are plausibly ground, within `reach` metres.
    /// Returns `None` if there are too few.
    pub fn fit_ground(&self, ranges: &[f32], near: &Plane, reach: f32) -> Option<Plane> {
        // Least squares on z = a + b x + c y over echoes within 0.2 m of the expected plane.
        let mut m = [[0.0f32; 3]; 3];
        let mut rhs = [0.0f32; 3];
        let mut n = 0;
        for k in 0..self.dirs.len().min(ranges.len()) {
            let r = ranges[k];
            if r <= 0.0 || self.is_own(k, r) {
                continue;
            }
            let d = self.mount.rot.apply(self.dirs[k]);
            if d[2] > -0.03 {
                continue;
            }
            let x = self.mount.pos[0] + r * d[0];
            let y = self.mount.pos[1] + r * d[1];
            if x.hypot(y) > reach {
                continue;
            }
            let z = self.mount.pos[2] + r * d[2];
            if (z - near.at(v2(x, y))).abs() > 0.2 {
                continue;
            }
            let row = [1.0, x, y];
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += row[i] * row[j];
                }
                rhs[i] += row[i] * z;
            }
            n += 1;
        }
        if n < 40 {
            return None;
        }
        let s = solve(m, rhs)?;
        Some(Plane { a: s[0], b: s[1], c: s[2] })
    }

    /// Fits the height and pitch of the road plane to the echoes in the strip the vehicle drives on,
    /// ahead and behind. The road is the lowest surface there is, so echoes that sit above the fit are
    /// dropped (a pavement, a thing) and the fit repeated. Roll is taken from `prior`.
    /// Returns the plane and how many echoes carried it.
    /// Echoes in the strip the vehicle drives on that could be ground: (x, y, z) in the vehicle frame.
    pub fn strip_points(&self, ranges: &[f32], prior: &Plane) -> Vec<(f32, f32, f32)> {
        let mut pts = Vec::new();
        for k in 0..self.dirs.len().min(ranges.len()) {
            let r = ranges[k];
            if r <= 0.0 || self.is_own(k, r) {
                continue;
            }
            let d = self.mount.rot.apply(self.dirs[k]);
            if d[2] > -0.03 {
                continue;
            }
            let x = self.mount.pos[0] + r * d[0];
            let y = self.mount.pos[1] + r * d[1];
            if y.abs() > 4.0 || x.abs() < 2.5 || x.abs() > 16.0 {
                continue;
            }
            let z = self.mount.pos[2] + r * d[2];
            if (z - prior.at(v2(x, y))).abs() > 0.3 {
                continue;
            }
            pts.push((x, y, z));
        }
        pts
    }

    /// Returns the plane, how many echoes carried it, and whether they lay on both sides of the
    /// vehicle: only then is the pitch a measurement and not the prior handed back.
    pub fn fit_strip(&self, ranges: &[f32], prior: &Plane) -> Option<(Plane, usize, bool)> {
        let pts: Vec<(f32, f32)> = self.strip_points(ranges, prior).into_iter().map(|(x, y, z)| (x, z - prior.c * y)).collect();
        let (mut a, mut b) = (prior.a, prior.b);
        let mut used = 0;
        let mut both = false;
        for above in [0.06f32, 0.045, 0.035] {
            let mut line = Line::default();
            let (mut ahead, mut behind) = (0u32, 0u32);
            let mut sum = 0.0;
            for (x, z) in &pts {
                let res = z - (a + b * x);
                if res < above && res > -0.08 {
                    line.add(*x, *z);
                    sum += res;
                    if *x > 0.0 {
                        ahead += 1;
                    } else {
                        behind += 1;
                    }
                }
            }
            if line.n < 20.0 {
                continue;
            }
            if ahead >= 8 && behind >= 8 {
                if let Some((a1, b1)) = line.fit() {
                    a = a1;
                    b = b1;
                    both = true;
                }
            } else {
                // Echoes on one side only say how high the road is there, not how it slopes.
                a += sum / line.n;
            }
            used = line.n as usize;
        }
        if used == 0 {
            return None;
        }
        Some((Plane { a, b, c: prior.c }, used, both))
    }

    /// Index of the level-ring beam nearest to a direction in the vehicle frame.
    pub fn level_beam_towards(&self, heading: f32) -> usize {
        self.beam_towards(self.level_ring, heading)
    }

    /// Index of the beam of a ring nearest to a direction in the vehicle frame.
    pub fn beam_towards(&self, ring: usize, heading: f32) -> usize {
        let yaw = self.mount.yaw();
        let a = wrap(heading - yaw - self.az0);
        let a = if a < 0.0 { a + TAU } else { a };
        let i = ((a / self.az_step).round() as usize) % self.n_az.max(1);
        ring * self.n_az + i
    }

    /// Height above the vehicle's ground point of what a beam hit, and the cosine of the beam's tilt.
    pub fn hit_height(&self, beam: usize, range: f32) -> (f32, f32) {
        let d = self.mount.rot.apply(self.dirs[beam]);
        (self.mount.pos[2] + range * d[2], (1.0 - d[2] * d[2]).max(0.0).sqrt())
    }
}

/// The motion sensor.
#[derive(Clone, Debug)]
pub struct Motion {
    pub stream: usize,
    /// Sensor axes in the vehicle frame.
    pub rot: M3,
    pub rot_known: bool,
    /// Mean specific force and rotation rate at rest, in the sensor frame.
    pub g_sensor: V3,
    pub w_bias: V3,
    pub accel_sd: f32,
    pub gyro_sd: f32,
    rest_acc: [Stat; 3],
    rest_gyr: [Stat; 3],
    rest_mag: [Stat; 3],
    /// Offsets of the horizontal axes in the vehicle frame at rest (bias plus stance).
    pub off: V2,
    /// Latest values in the vehicle frame: forward and leftward acceleration, yaw rate (left positive).
    pub ax: f32,
    pub ay: f32,
    pub wz: f32,
    /// Roll rate (left side rising) and pitch rate (nose dropping) in the vehicle frame.
    pub wx: f32,
    pub wy: f32,
    /// The same accelerations after a short low-pass, to follow what the suspension has caught up with.
    pub ax_slow: f32,
    pub ay_slow: f32,
    /// Horizontal magnetic field in the vehicle frame.
    pub mag: V2,
    pub mag_rest: V3,
    pub silent: u32,
    pub fresh: bool,
    /// Raw sample, sensor frame, gravity at rest removed.
    pub raw_acc: V3,
    pub raw_gyr: V3,
}

impl Motion {
    pub fn new(stream: usize, rot: Option<M3>) -> Motion {
        Motion {
            stream,
            rot: rot.unwrap_or(M3::ID),
            rot_known: rot.is_some(),
            g_sensor: [0.0, 0.0, 9.81],
            w_bias: [0.0; 3],
            accel_sd: 0.05,
            gyro_sd: 0.003,
            rest_acc: [Stat::default(); 3],
            rest_gyr: [Stat::default(); 3],
            rest_mag: [Stat::default(); 3],
            off: V2::ZERO,
            ax: 0.0,
            ay: 0.0,
            wz: 0.0,
            wx: 0.0,
            wy: 0.0,
            ax_slow: 0.0,
            ay_slow: 0.0,
            mag: V2::ZERO,
            mag_rest: [0.0; 3],
            silent: 0,
            fresh: false,
            raw_acc: [0.0; 3],
            raw_gyr: [0.0; 3],
        }
    }

    /// Takes in a sample taken while the vehicle is known to stand still.
    pub fn note_rest(&mut self, accel: V3, gyro: V3, mag: V3) {
        for k in 0..3 {
            self.rest_acc[k].add(accel[k]);
            self.rest_gyr[k].add(gyro[k]);
            self.rest_mag[k].add(mag[k]);
        }
    }

    /// Fixes gravity, the gyro offset and the noise levels from what was collected at rest.
    pub fn settle(&mut self) {
        if self.rest_acc[0].n < 5.0 {
            return;
        }
        self.g_sensor = [self.rest_acc[0].mean(), self.rest_acc[1].mean(), self.rest_acc[2].mean()];
        self.w_bias = [self.rest_gyr[0].mean(), self.rest_gyr[1].mean(), self.rest_gyr[2].mean()];
        self.mag_rest = [self.rest_mag[0].mean(), self.rest_mag[1].mean(), self.rest_mag[2].mean()];
        self.accel_sd = (self.rest_acc[0].sd() + self.rest_acc[1].sd() + self.rest_acc[2].sd()) / 3.0;
        self.gyro_sd = (self.rest_gyr[0].sd() + self.rest_gyr[1].sd() + self.rest_gyr[2].sd()) / 3.0;
        if self.rot_known {
            let g = self.rot.apply(self.g_sensor);
            self.off = v2(g[0], g[1]);
        }
    }

    /// The direction "up" in the sensor frame.
    pub fn up_sensor(&self) -> V3 {
        norm3(self.g_sensor)
    }

    /// Sets the sensor's attitude from "up" (gravity at rest) and the direction that forward
    /// acceleration was felt in, both in the sensor frame.
    pub fn set_from_up_and_forward(&mut self, forward_sensor: V3) {
        let up = self.up_sensor();
        // Remove any vertical part of the forward direction, then complete the frame.
        let f = sub3(forward_sensor, scale3(up, dot3(forward_sensor, up)));
        if len3(f) < 1e-3 {
            return;
        }
        let x = norm3(f);
        let y = cross3(up, x);
        // Rows of the rotation are the vehicle axes written in sensor coordinates.
        self.rot = M3([x, y, up]);
        self.rot_known = true;
        let g = self.rot.apply(self.g_sensor);
        self.off = v2(g[0], g[1]);
    }

    pub fn take(&mut self, accel: V3, gyro: V3, mag: V3) {
        self.silent = 0;
        self.fresh = true;
        self.raw_acc = sub3(accel, self.g_sensor);
        self.raw_gyr = sub3(gyro, self.w_bias);
        let a = self.rot.apply(accel);
        let w = self.rot.apply(self.raw_gyr);
        self.ax = a[0] - self.off.x;
        self.ay = a[1] - self.off.y;
        self.wz = w[2];
        self.wx = w[0];
        self.wy = w[1];
        self.ax_slow += (self.ax - self.ax_slow) * 0.3;
        self.ay_slow += (self.ay - self.ay_slow) * 0.3;
        let b = self.rot.apply(mag);
        self.mag = v2(b[0], b[1]);
    }

    pub fn miss(&mut self) {
        self.silent += 1;
        self.fresh = false;
    }

    pub fn alive(&self) -> bool {
        self.silent < 6
    }
}

/// One wheel sensor.
#[derive(Clone, Debug)]
pub struct Wheel {
    pub stream: usize,
    /// Ticks in each of the last eight frames.
    pub hist: [u32; 8],
    at: usize,
    pub total: u64,
    /// Metres per tick, and how sure.
    pub scale: f32,
    pub scale_sd: f32,
    /// Where the wheel is, if known.
    pub pos: Option<V2>,
    pub silent: u32,
    /// Scale measurements in a row that disagreed with the scale in use.
    pub odd: u32,
}

impl Wheel {
    pub fn new(stream: usize, pos: Option<V2>) -> Wheel {
        Wheel { stream, hist: [0; 8], at: 0, total: 0, scale: 0.0, scale_sd: f32::INFINITY, pos, silent: 0, odd: 0 }
    }
    pub fn take(&mut self, n: u32) {
        self.at = (self.at + 1) % 8;
        self.hist[self.at] = n;
        self.total += n as u64;
        self.silent = 0;
    }
    pub fn miss(&mut self) {
        self.at = (self.at + 1) % 8;
        self.hist[self.at] = 0;
        self.silent += 1;
    }
    pub fn now(&self) -> u32 {
        self.hist[self.at]
    }
    /// Ticks per second over the last `frames` frames.
    pub fn rate(&self, frames: usize) -> f32 {
        let frames = frames.clamp(1, 8);
        let mut n = 0;
        for k in 0..frames {
            n += self.hist[(self.at + 8 - k) % 8];
        }
        n as f32 / (frames as f32 * hh_link::TICK_S)
    }
    pub fn alive(&self) -> bool {
        self.silent < 4
    }
}

/// Everything sensed, updated once per frame.
#[derive(Clone, Debug)]
pub struct Senses {
    pub ix: Streams,
    pub lidars: Vec<Lidar>,
    /// Where each radar is believed to be, in the order of `ix.radars`.
    pub radar_mounts: Vec<MountBelief>,
    pub wheels: Vec<Wheel>,
    pub motion: Option<Motion>,
    pub lean: Lean,
    /// Echoes of the latest scans, all lidars together, vehicle frame.
    pub echoes: Vec<Echo>,
    /// True on a frame in which at least one lidar delivered a scan.
    pub new_scan: bool,
    pub tick: u32,
}

impl Senses {
    pub fn new(told: &Told) -> Senses {
        let ix = Streams::of(told);
        let unknown = MountBelief::unknown(told.max_size[0], told.max_size[1]);
        let belief = |i: usize| told.streams[i].mount.as_ref().map(MountBelief::told).unwrap_or(unknown);
        let lidars = ix.lidars.iter().filter_map(|i| Lidar::new(*i, &told.streams[*i].ty, belief(*i))).collect();
        let wheels = ix.wheels.iter().map(|i| Wheel::new(*i, told.streams[*i].mount.as_ref().map(|m| v2(m.pos[0], m.pos[1])))).collect();
        let motion = ix.motion.map(|i| Motion::new(i, told.streams[i].mount.as_ref().map(|m| M3::from_ypr(m.yaw, m.pitch, m.roll))));
        let radar_mounts = ix.radars.iter().map(|i| belief(*i)).collect();
        Senses { ix, lidars, radar_mounts, wheels, motion, lean: Lean::default(), echoes: Vec::new(), new_scan: false, tick: 0 }
    }

    /// Takes in one frame. `at_rest` says the vehicle is known to stand still. `learn_body` says it
    /// is moving through a place where nothing else moves, with `travelled` its odometer reading.
    pub fn take(&mut self, frame: &Frame, at_rest: bool, learn_body: Option<(f32, f32)>, body: Option<(f32, f32, f32)>, body_reach: f32) {
        self.tick = frame.seq;
        for w in &mut self.wheels {
            match frame.samples.get(w.stream) {
                Some(Sample::Wheel(n)) => w.take(*n),
                _ => w.miss(),
            }
        }
        if let Some(m) = &mut self.motion {
            match frame.samples.get(m.stream) {
                Some(Sample::Motion { accel, gyro, mag }) => {
                    if at_rest {
                        m.note_rest(*accel, *gyro, *mag);
                    }
                    m.take(*accel, *gyro, *mag);
                }
                _ => m.miss(),
            }
        }
        self.new_scan = false;
        let (ax, ay) = self.motion.as_ref().map_or((0.0, 0.0), |m| (m.ax_slow, m.ay_slow));
        // The lean of the body, followed by the rate sensor when there is one that can be trusted.
        let rates = self.motion.as_ref().filter(|m| m.fresh && m.rot_known).map(|m| (m.wx, m.wy));
        let road = match rates {
            Some((wx, wy)) => {
                if at_rest {
                    // Standing still the body does not lean.
                    self.lean.tilt = (0.0, 0.0);
                    self.lean.tracked = true;
                } else {
                    self.lean.advance(wx, wy, ax, ay, hh_link::TICK_S);
                }
                self.lean.plane_tracked()
            }
            None => {
                self.lean.tracked = false;
                self.lean.plane(ax, ay)
            }
        };
        for l in &mut self.lidars {
            l.silent += 1;
            if let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) {
                l.silent = 0;
                l.scans += 1;
                l.fill = r.iter().filter(|x| **x > 0.0).count() as f32 / r.len().max(1) as f32;
                if at_rest {
                    l.note_rest(r);
                }
                if let Some((travelled, heading)) = learn_body {
                    l.learn_own(r, travelled, heading, body, body_reach);
                }
                self.new_scan = true;
            }
        }
        if self.new_scan {
            // Where is the road right now? The model says roughly; the echoes under the car's own
            // path say exactly, when there are enough of them.
            let mut seen: Option<(Plane, usize, bool)> = None;
            for l in &self.lidars {
                if !l.mount.known() {
                    continue;
                }
                if let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) {
                    if let Some((p, n, both)) = l.fit_strip(r, &road) {
                        if seen.map_or(true, |(_, m, _)| n > m) {
                            seen = Some((p, n, both));
                        }
                    }
                }
            }
            self.lean.seen = seen.map(|(p, _, _)| p);
            if self.lean.tracked {
                // The followed lean is the reading. What the echoes say moves it a little, and only
                // when they agree with it to within what it can be wrong by.
                self.lean.now = road;
                if let Some((p, _, both)) = seen {
                    let da = p.a - road.a;
                    let db = p.b - road.b;
                    if da.abs() < 0.05 && db.abs() < 0.006 {
                        self.lean.miss.0 += 0.3 * (da - self.lean.miss.0);
                        if both {
                            self.lean.correct(&p, 0.25, false);
                        }
                    }
                }
                self.lean.now.a += self.lean.miss.0;
                self.lean.miss.0 *= 0.97;
            } else {
                // No rate sensor. When the road under the car cannot be seen this scan, assume the
                // model is off by as much as it was a moment ago: the suspension does not jump.
                match seen {
                    Some((p, _, true)) => {
                        self.lean.miss.0 += 0.6 * (p.a - road.a - self.lean.miss.0);
                        self.lean.miss.1 += 0.6 * (p.b - road.b - self.lean.miss.1);
                        self.lean.now = p;
                    }
                    _ => {
                        self.lean.miss.0 *= 0.8;
                        self.lean.miss.1 *= 0.8;
                        self.lean.now = Plane { a: road.a + self.lean.miss.0, b: road.b + self.lean.miss.1, c: road.c };
                    }
                }
            }
            let now = self.lean.now;
            self.echoes.clear();
            for (li, l) in self.lidars.iter().enumerate() {
                if let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) {
                    let first = self.echoes.len();
                    l.echoes(r, &now, li as u8, &mut self.echoes);
                    // A kerb is a line. A lone echo a hand's width up, with road either side of it in
                    // the same ring, is noise.
                    let n = self.echoes.len();
                    for k in first..n {
                        if self.echoes[k].class != Class::Kerb {
                            continue;
                        }
                        let beam = self.echoes[k].beam;
                        let raised = |e: &Echo| e.class != Class::Road && e.class != Class::Far;
                        let before = k > first && self.echoes[k - 1].beam + 1 == beam && raised(&self.echoes[k - 1]);
                        let after = k + 1 < n && self.echoes[k + 1].beam == beam + 1 && raised(&self.echoes[k + 1]);
                        if !before && !after {
                            self.echoes[k].class = Class::Far;
                        }
                    }
                }
            }
        }
    }

    /// Radars whose place in the car is known: stream number and mount.
    pub fn radars(&self) -> impl Iterator<Item = (usize, &MountBelief)> {
        self.ix.radars.iter().copied().zip(self.radar_mounts.iter()).filter(|(_, m)| m.known())
    }

    /// Largest number of ticks any wheel counted this frame.
    pub fn ticks_now(&self) -> u32 {
        self.wheels.iter().map(|w| w.now()).max().unwrap_or(0)
    }

    pub fn wheels_alive(&self) -> usize {
        self.wheels.iter().filter(|w| w.alive()).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attitude_from_up_and_forward() {
        // A sensor yawed 40 degrees and pitched a little: build the truth, then recover it.
        let truth = M3::from_ypr(0.7, 0.05, -0.03);
        let mut m = Motion::new(0, None);
        // At rest the sensor feels +g along the vehicle's up axis.
        let g_sensor = truth.apply_t([0.0, 0.0, 9.81]);
        for _ in 0..10 {
            m.note_rest(g_sensor, [0.0; 3], [0.0; 3]);
        }
        m.settle();
        let fwd_sensor = truth.apply_t([1.0, 0.0, 0.0]);
        m.set_from_up_and_forward(fwd_sensor);
        for (v, want) in [([1.0, 0.0, 0.0], [1.0, 0.0, 0.0]), ([0.0, 1.0, 0.0], [0.0, 1.0, 0.0])] {
            let got = m.rot.apply(truth.apply_t(v));
            for k in 0..3 {
                assert!((got[k] - want[k]).abs() < 1e-4, "{got:?} vs {want:?}");
            }
        }
        m.take(truth.apply_t([1.5, -0.4, 9.81]), [0.0; 3], [0.0; 3]);
        assert!((m.ax - 1.5).abs() < 1e-3 && (m.ay + 0.4).abs() < 1e-3);
    }

    #[test]
    fn level_beam_lookup() {
        let ty = StreamType::Lidar { az0: -PI, az_step: TAU / 240.0, n_az: 240, rings: vec![0.0, -0.1], max_range: 50.0 };
        let mount = MountBelief { rot: M3::from_ypr(0.3, 0.0, 0.0), pos: [1.0, 0.0, 1.8], pos_sd: [0.0; 3], yaw_sd: 0.0 };
        let l = Lidar::new(0, &ty, mount).unwrap();
        assert_eq!(l.level_ring, 0);
        let b = l.level_beam_towards(0.0);
        let d = l.dir(b);
        assert!(d[0] > 0.999 && d[1].abs() < 0.02, "{d:?}");
        let d = l.dir(l.level_beam_towards(PI / 2.0));
        assert!(d[1] > 0.999);
    }

    #[test]
    fn echoes_are_classed_by_height() {
        let ty = StreamType::Lidar { az0: 0.0, az_step: 0.1, n_az: 1, rings: vec![-0.14], max_range: 50.0 };
        let mount = MountBelief { rot: M3::ID, pos: [0.0, 0.0, 1.6], pos_sd: [0.0; 3], yaw_sd: 0.0 };
        let l = Lidar::new(0, &ty, mount).unwrap();
        let ground = 1.6 / 0.14f32.sin();
        let mut out = Vec::new();
        l.echoes(&[ground], &Plane::default(), 0, &mut out);
        assert_eq!(out[0].class, Class::Road);
        // A pavement 12 cm up is hit sooner.
        out.clear();
        l.echoes(&[ground - 0.12 / 0.14f32.sin()], &Plane::default(), 0, &mut out);
        assert_eq!(out[0].class, Class::Kerb);
        out.clear();
        l.echoes(&[4.0], &Plane::default(), 0, &mut out);
        assert_eq!(out[0].class, Class::Thing);
    }
}
