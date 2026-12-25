//! Where the vehicle is relative to where it started, how fast it is going and which way.
//!
//! Speed comes from wheel ticks once a wheel has a scale, and from integrated acceleration before
//! that and in between ticks. Heading comes from the gyro. Wheel sensors do not say which way a
//! wheel turns, so the direction of travel is taken from the acceleration at the moment motion begins.

use crate::math::*;
use crate::sense::Senses;
use hh_link::TICK_S;

#[derive(Clone, Debug)]
pub struct Odo {
    /// Signed speed of the kinematic centre along the vehicle's x axis, m/s.
    pub v: f32,
    /// Yaw rate, rad/s, left positive.
    pub w: f32,
    /// Pose in the frame the vehicle started in.
    pub pose: Pose,
    /// Distance covered, metres.
    pub dist: f32,
    /// Frames since a wheel last ticked.
    pub quiet: u32,
    /// Speed integrated from acceleration since the vehicle last stood still.
    pub v_inertial: f32,
    /// Frames since the vehicle last stood still.
    pub hop_age: u32,
    /// Distance and ticks of the current hop, for scaling the wheels without a range sensor.
    pub hop_dist: f32,
    hop_ticks: Vec<u64>,
    /// +1 forward, -1 backward, 0 standing.
    pub dir: f32,
    /// Speed from ticks alone (unsigned), if any wheel has a scale.
    pub v_ticks: Option<f32>,
    /// Acceleration from the change of speed, smoothed.
    pub a: f32,
    v_prev: f32,
}

impl Odo {
    pub fn new(wheels: usize) -> Odo {
        Odo { v: 0.0, w: 0.0, pose: Pose::default(), dist: 0.0, quiet: 0, v_inertial: 0.0, hop_age: 0, hop_dist: 0.0, hop_ticks: vec![0; wheels], dir: 0.0, v_ticks: None, a: 0.0, v_prev: 0.0 }
    }

    pub fn standing(&self) -> bool {
        self.quiet >= 8
    }

    /// Speed of the kinematic centre from one wheel's tick rate, allowing for where the wheel is.
    fn centre_speed(rate: f32, scale: f32, pos: Option<V2>, w: f32) -> f32 {
        let vw = rate * scale;
        match pos {
            Some(p) => {
                // The wheel moves with (v - w*y, w*x); undo that.
                let along = (vw * vw - (w * p.x) * (w * p.x)).max(0.0).sqrt();
                along + w * p.y
            }
            None => vw,
        }
    }

    /// Advances by one frame. `commanded` says a channel is being pushed, so the vehicle may be
    /// about to move even though no wheel has ticked yet. `drive_hint` is which way the drive is
    /// being pushed, if that is known: +1 forward, -1 backward, 0 not known or not pushed.
    pub fn update(&mut self, s: &mut Senses, commanded: bool, drive_hint: f32) {
        let dt = TICK_S;
        let ticks = s.ticks_now();
        self.quiet = if ticks == 0 { self.quiet.saturating_add(1) } else { 0 };
        let (ax, wz, alive) = match &s.motion {
            Some(m) if m.alive() && m.rot_known => (m.ax, m.wz, true),
            Some(m) if m.alive() => {
                // Attitude not known yet: the gyro still gives the size of the rotation about "up".
                (0.0, dot3(m.raw_gyr, m.up_sensor()), false)
            }
            _ => (0.0, 0.0, false),
        };
        self.w = wz;

        if self.quiet == 8 {
            // The wheels have just stopped. Close the hop: a scale for any wheel without a better one.
            if self.hop_age > 6 && self.hop_dist > 0.3 {
                for (i, w) in s.wheels.iter_mut().enumerate() {
                    let n = self.hop_ticks.get(i).copied().unwrap_or(0);
                    if n >= 8 && w.scale_sd > 0.12 * w.scale.max(1e-6) && self.hop_age < 200 {
                        let k = self.hop_dist / n as f32;
                        w.scale = if w.scale == 0.0 { k } else { 0.7 * w.scale + 0.3 * k };
                        w.scale_sd = 0.15 * w.scale;
                    }
                }
            }
            self.v = 0.0;
            self.v_inertial = 0.0;
            self.hop_age = 0;
            self.hop_dist = 0.0;
            self.dir = 0.0;
            for n in &mut self.hop_ticks {
                *n = 0;
            }
            self.a = 0.0;
            self.v_prev = 0.0;
        }
        if self.standing() {
            // Standing. A push shows in the accelerometer before the first tick; anything smaller is
            // noise and must not add up while the car waits.
            if alive && ax.abs() > 0.15 && commanded {
                self.v_inertial += ax * dt;
            } else {
                self.v_inertial *= 0.85;
            }
            self.v = if self.v_inertial.abs() > 0.1 { self.v_inertial } else { 0.0 };
            self.v_ticks = Some(0.0).filter(|_| s.wheels.iter().any(|w| w.scale > 0.0));
            self.pose.th = wrap(self.pose.th + if self.v != 0.0 { self.w * dt } else { 0.0 });
            self.pose.p = self.pose.p + V2::from_angle(self.pose.th) * (self.v * dt);
            self.hop_dist += self.v.abs() * dt;
            if self.v != 0.0 {
                self.hop_age += 1;
            }
            return;
        }
        self.hop_age += 1;
        if alive {
            self.v_inertial += ax * dt;
        }
        for (i, w) in s.wheels.iter().enumerate() {
            if let Some(n) = self.hop_ticks.get_mut(i) {
                *n += w.now() as u64;
            }
        }
        // Direction: decided when motion begins, from which way the car was pushed.
        if self.dir == 0.0 {
            self.dir = if self.v_inertial.abs() > 0.12 {
                self.v_inertial.signum()
            } else if drive_hint != 0.0 {
                drive_hint
            } else if self.v_inertial.abs() > 0.03 {
                self.v_inertial.signum()
            } else {
                0.0
            };
        }
        // Tick speed: the median over wheels that have a scale.
        let mut vs: Vec<f32> = s.wheels.iter().filter(|w| w.alive() && w.scale > 0.0).map(|w| Odo::centre_speed(w.rate(4), w.scale, w.pos, self.w * self.dir)).collect();
        self.v_ticks = if vs.is_empty() { None } else { Some(median(&mut vs)) };
        match self.v_ticks {
            Some(vt) => {
                // Predict with the accelerometer, correct with the wheels.
                let pred = self.v + if alive { ax * dt } else { 0.0 };
                // Only near zero can the car change direction without the wheels saying so. There the
                // accelerometer decides which way it is going.
                if alive && vt < 0.5 && pred.abs() < 0.6 && pred.abs() > 0.08 {
                    self.dir = pred.signum();
                }
                let dir = if self.dir == 0.0 { 1.0 } else { self.dir };
                self.v = pred + 0.25 * (vt * dir - pred);
            }
            None => {
                self.v = self.v_inertial;
            }
        }
        self.hop_dist += self.v.abs() * dt;
        self.pose.th = wrap(self.pose.th + self.w * dt);
        self.pose.p = self.pose.p + V2::from_angle(self.pose.th) * (self.v * dt);
        self.dist += self.v.abs() * dt;
        let a_now = (self.v - self.v_prev) / dt;
        self.a += (a_now - self.a) * 0.35;
        self.v_prev = self.v;
    }
}
