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
    /// Frames in a row in which the wheels and the accelerometer disagreed: wheels locked or spinning.
    pub slip: u32,
    was_standing: bool,
    launch: u32,
    /// Slow copies of tick speed and forward acceleration, and how well their changes agree.
    vt_slow: f32,
    ax_slow: f32,
    agree: f32,
    /// Times the direction of travel had to be turned round because the two did not agree.
    pub flips: u32,
}

impl Odo {
    pub fn new(wheels: usize) -> Odo {
        Odo { v: 0.0, w: 0.0, pose: Pose::default(), dist: 0.0, quiet: 0, v_inertial: 0.0, hop_age: 0, hop_dist: 0.0, hop_ticks: vec![0; wheels], dir: 0.0, v_ticks: None, a: 0.0, v_prev: 0.0, slip: 0, was_standing: true, launch: 0, vt_slow: 0.0, ax_slow: 0.0, agree: 0.0, flips: 0 }
    }

    /// Standing: no wheel has ticked for a while, and the car is not sliding on locked wheels.
    pub fn standing(&self) -> bool {
        self.quiet >= 8 && self.v.abs() < 0.5 && self.slip == 0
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

    /// Advances by one frame. `commanded` says the drive is being pushed, or, while it is not yet
    /// known which channel that is, that any channel is: the vehicle may be about to move even
    /// though no wheel has ticked yet. A brake never sets a standing car moving, so it must not
    /// count. `drive_hint` is which way the drive is being pushed, if that is known: +1 forward,
    /// -1 backward, 0 not known or not pushed.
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

        // Wheels that stop turning while the accelerometer still feels hard braking are locked, not
        // stopped. Carry the speed on from acceleration alone until the two agree again.
        let sliding = alive && self.quiet > 0 && self.v.abs() > 0.5 && ax * self.v.signum() < -1.0;
        if sliding {
            self.slip += 1;
            self.v += ax * dt;
            if self.v.abs() < 0.3 {
                self.v = 0.0;
                self.slip = 0;
            }
            self.pose.th = wrap(self.pose.th + self.w * dt);
            self.pose.p = self.pose.p + V2::from_angle(self.pose.th) * (self.v * dt);
            self.dist += self.v.abs() * dt;
            self.hop_dist += self.v.abs() * dt;
            self.hop_age += 1;
            self.a += (ax - self.a) * 0.35;
            self.v_prev = self.v;
            self.was_standing = false;
            return;
        }
        if self.quiet >= 8 && self.slip > 0 {
            // The slide is over.
            self.slip = 0;
            self.v = 0.0;
        }
        let now_standing = self.standing() || (self.quiet >= 8 && self.launch == 0 && self.v.abs() < 0.5);
        if now_standing && !self.was_standing {
            // The car has just come to rest. Close the hop: a scale for any wheel without a better one.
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
            self.vt_slow = 0.0;
            self.ax_slow = 0.0;
            self.agree = 0.0;
        }
        self.was_standing = now_standing;
        if self.quiet >= 8 {
            // No ticks. A push shows in the accelerometer before the first tick; anything smaller is
            // noise and must not add up while the car waits.
            if alive && ax.abs() > 0.15 && commanded {
                self.v_inertial = (self.v_inertial + ax * dt).clamp(-1.0, 1.0);
                self.launch += 1;
            } else {
                self.v_inertial *= 0.85;
                self.launch = 0;
            }
            // A push that has gone on for two seconds without a single tick moved nothing.
            if self.launch > 40 {
                self.v_inertial = 0.0;
                self.launch = 0;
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
        self.launch = 0;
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
                // The wheels say how fast, the accelerometer says which way. Speeding up forwards is
                // felt as a push forwards. If the wheels speed up while the push is the other way, the
                // car is not going where it was thought to be going.
                if alive {
                    self.vt_slow += 0.25 * (vt - self.vt_slow);
                    self.ax_slow += 0.25 * (ax - self.ax_slow);
                    let speeding = (vt - self.vt_slow) / 0.15;
                    self.agree += 0.12 * (speeding * self.ax_slow - self.agree);
                    if self.dir != 0.0 && vt > 0.4 && self.agree * self.dir < -0.12 {
                        self.dir = -self.dir;
                        self.agree = 0.0;
                        self.flips += 1;
                        self.v = vt * self.dir;
                        self.v_inertial = self.v;
                    }
                }
                let dir = if self.dir == 0.0 { 1.0 } else { self.dir };
                let pred = self.v + if alive { ax * dt } else { 0.0 };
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

#[cfg(test)]
mod tests {
    use super::*;
    use hh_link::{Mount, Stream, StreamType, Told};

    /// A bare car: one wheel sensor with a known scale, one motion sensor, both at known places.
    fn senses() -> Senses {
        let mount = |x: f32| Some(Mount { pos: [x, 0.0, 0.5], yaw: 0.0, pitch: 0.0, roll: 0.0 });
        let told = Told {
            streams: vec![Stream { ty: StreamType::Wheel, mount: mount(0.0) }, Stream { ty: StreamType::Motion, mount: mount(1.0) }],
            dest_bearing: 0.0,
            speed_limit: 10.0,
            max_size: [5.0, 2.0],
        };
        let mut s = Senses::new(&told);
        s.wheels[0].scale = 0.04;
        s.wheels[0].scale_sd = 0.0004;
        s
    }

    struct Sim {
        s: Senses,
        o: Odo,
        x: f32,
        v: f32,
    }

    impl Sim {
        fn new() -> Sim {
            Sim { s: senses(), o: Odo::new(1), x: 0.0, v: 0.0 }
        }
        /// One frame of a car that moves with acceleration `a`. `felt` is what the accelerometer
        /// reads on top of it.
        fn frame(&mut self, a: f32, felt: f32, commanded: bool, hint: f32) {
            let before = (self.x.abs() / 0.04).floor();
            let v1 = self.v + a * TICK_S;
            self.x += 0.5 * (self.v + v1) * TICK_S;
            self.v = v1;
            let ticks = ((self.x.abs() / 0.04).floor() - before).abs() as u32;
            self.s.wheels[0].take(ticks);
            self.s.motion.as_mut().unwrap().take([a + felt, 0.0, 9.81], [0.0; 3], [0.2, 0.0, 0.0]);
            self.o.update(&mut self.s, commanded, hint);
        }
    }

    #[test]
    fn a_held_brake_does_not_make_a_standing_car_reverse() {
        let mut m = Sim::new();
        // The nose is still coming back up: the accelerometer feels a push backwards that moves nothing.
        for _ in 0..60 {
            m.frame(0.0, -1.5, false, 0.0);
        }
        assert_eq!(m.o.v, 0.0);
        // Then the car pulls away forwards.
        for _ in 0..60 {
            m.frame(1.5, 0.0, true, 1.0);
        }
        assert!(m.o.v > 3.8, "believed {:.2}, true {:.2}", m.o.v, m.v);
        assert_eq!(m.o.flips, 0);
    }

    #[test]
    fn a_wrong_direction_is_noticed_and_put_right() {
        let mut m = Sim::new();
        for _ in 0..12 {
            m.frame(1.5, 0.0, true, 1.0);
        }
        // Force the mistake.
        m.o.dir = -1.0;
        m.o.v = -m.o.v.abs();
        for _ in 0..24 {
            m.frame(1.5, 0.0, true, 1.0);
        }
        assert_eq!(m.o.flips, 1);
        assert!((m.o.v - m.v).abs() < 0.3, "believed {:.2}, true {:.2}", m.o.v, m.v);
    }

    #[test]
    fn reversing_is_read_as_reversing() {
        let mut m = Sim::new();
        for _ in 0..40 {
            m.frame(-1.0, 0.0, true, -1.0);
        }
        assert!((m.o.v - m.v).abs() < 0.3, "believed {:.2}, true {:.2}", m.o.v, m.v);
        assert_eq!(m.o.flips, 0);
    }
}
