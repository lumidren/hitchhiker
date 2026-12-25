//! What HITCHHIKER knows about the car it is in. Everything here starts empty.
//!
//! There is no constructor that fills this with a car. The only way a number gets in is by being
//! measured, with one exception that exists for the comparison drivers and is named for it.

use crate::math::Curve;

/// A control channel and the polarity that makes its role positive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chan {
    pub ch: usize,
    pub sign: f32,
}

/// A response curve learned at fixed command levels. Levels that have not been tried are filled in
/// from the ones that have, by a rule the owner chooses.
#[derive(Clone, Debug, PartialEq)]
pub struct Table {
    pub levels: Vec<f32>,
    pub value: Vec<f32>,
    pub n: Vec<f32>,
}

impl Table {
    pub fn new(levels: &[f32]) -> Table {
        Table { levels: levels.to_vec(), value: vec![0.0; levels.len()], n: vec![0.0; levels.len()] }
    }

    /// Adds a measurement taken at command `u`, if `u` is close to one of the levels.
    pub fn learn(&mut self, u: f32, v: f32, weight: f32) -> bool {
        for i in 0..self.levels.len() {
            if (u - self.levels[i]).abs() < 0.06 {
                // Old measurements fade, so that a changed car shows.
                let n = self.n[i].min(12.0);
                self.value[i] = (self.value[i] * n + v * weight) / (n + weight);
                self.n[i] = n + weight;
                return true;
            }
        }
        false
    }

    pub fn tried(&self) -> usize {
        self.n.iter().filter(|n| **n > 0.0).count()
    }

    /// Highest level that has been measured.
    pub fn top_tried(&self) -> Option<usize> {
        (0..self.levels.len()).rev().find(|i| self.n[*i] > 0.0)
    }

    /// The curve through the measured levels. Unmeasured levels inside the measured span are
    /// interpolated. Beyond it, `beyond` decides: `true` extends the last slope, `false` holds flat.
    pub fn curve(&self, beyond: bool) -> Curve {
        let known: Vec<usize> = (0..self.levels.len()).filter(|i| self.n[*i] > 0.0).collect();
        if known.is_empty() {
            return Curve::default();
        }
        let mut ys = vec![0.0f32; self.levels.len()];
        for (i, y) in ys.iter_mut().enumerate() {
            let x = self.levels[i];
            let lo = known.iter().rev().find(|k| self.levels[**k] <= x);
            let hi = known.iter().find(|k| self.levels[**k] >= x);
            *y = match (lo, hi) {
                (Some(a), Some(b)) if a == b => self.value[*a],
                (Some(a), Some(b)) => {
                    let t = (x - self.levels[*a]) / (self.levels[*b] - self.levels[*a]);
                    self.value[*a] + t * (self.value[*b] - self.value[*a])
                }
                (Some(a), None) | (None, Some(a)) => {
                    // Outside the measured span.
                    let edge = *a;
                    let inner = if lo.is_some() { known.iter().rev().nth(1) } else { known.get(1) };
                    match (beyond, inner) {
                        (true, Some(i2)) => {
                            let slope = (self.value[edge] - self.value[*i2]) / (self.levels[edge] - self.levels[*i2]);
                            self.value[edge] + slope * (x - self.levels[edge])
                        }
                        (true, None) if self.levels[edge].abs() > 1e-6 => self.value[edge] * x / self.levels[edge],
                        _ => self.value[edge],
                    }
                }
                (None, None) => 0.0,
            };
        }
        let mut c = Curve::new(self.levels.clone(), ys);
        c.make_monotone();
        c
    }
}

/// The body as far as it can be known: a box around the kinematic centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// Furthest the body can reach ahead of the kinematic centre, and behind it (negative).
    pub front: f32,
    pub rear: f32,
    pub half_width: f32,
    /// The same three, for the smallest body that fits what has been located. The truth lies between.
    pub front_min: f32,
    pub rear_min: f32,
    pub half_min: f32,
}

impl Body {
    /// Nothing located yet: the body could be anywhere within the told size around the centre.
    pub fn fog(max_len: f32, max_wid: f32) -> Body {
        Body { front: max_len, rear: -max_len, half_width: max_wid * 0.5, front_min: 0.0, rear_min: 0.0, half_min: 0.0 }
    }
    pub fn length(&self) -> f32 {
        self.front - self.rear
    }
    /// How much of the outline is still fog: 1 nothing located, 0 pinned down.
    pub fn fog_share(&self, max_len: f32) -> f32 {
        let slack = (self.front - self.front_min) + (self.rear_min - self.rear);
        (slack / (2.0 * max_len).max(0.1)).clamp(0.0, 1.0)
    }
}

pub const STEER_LEVELS: [f32; 9] = [-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0];
pub const PEDAL_LEVELS: [f32; 7] = [0.0, 0.15, 0.3, 0.5, 0.7, 0.85, 1.0];

#[derive(Clone, Debug, PartialEq)]
pub struct Knowledge {
    /// Positive steers left when moving forward.
    pub steer: Option<Chan>,
    /// Positive drives forward.
    pub drive: Option<Chan>,
    pub brake: Option<Chan>,

    /// Path curvature (1/m) at low speed against steering command.
    pub curvature: Table,
    /// Dead time plus lag of the steering, seconds, and its spread.
    pub steer_dead: f32,
    pub steer_dead_sd: f32,
    /// How curvature per command falls with speed: k = k0 / (1 + understeer * v²).
    pub understeer: f32,

    /// Acceleration (m/s²) at low speed against drive command, after drag.
    pub accel: Table,
    pub drive_dead: f32,
    /// Deceleration (m/s²) against brake command, drag included.
    pub decel: Table,
    pub brake_dead: f32,
    pub brake_dead_sd: f32,
    /// Deceleration with nothing pushed, and how much it grows per (m/s)².
    pub coast: f32,
    pub drag: f32,

    /// The strongest deceleration actually achieved, and the highest speed stopped from.
    pub decel_proven: f32,
    pub braked_from: f32,
    /// Brake command at which the wheels were seen to lock, if they were.
    pub lock_at: Option<f32>,
    /// The largest acceleration of any kind achieved without slip, and when (odometer, metres).
    pub grip_proven: f32,
    pub grip_proven_at: f32,
    /// Sideways acceleration that has been used without the car running wide.
    pub lateral_proven: f32,

    pub body: Body,
    /// Tightest turn measured, as a curvature.
    pub curvature_max: f32,
}

impl Knowledge {
    /// Knowing nothing. This is the only way HITCHHIKER starts.
    pub fn blank(max_len: f32, max_wid: f32) -> Knowledge {
        Knowledge {
            steer: None,
            drive: None,
            brake: None,
            curvature: Table::new(&STEER_LEVELS),
            steer_dead: 0.3,
            steer_dead_sd: 0.2,
            understeer: 0.0,
            accel: Table::new(&PEDAL_LEVELS),
            drive_dead: 0.3,
            decel: Table::new(&PEDAL_LEVELS),
            brake_dead: 0.3,
            brake_dead_sd: 0.2,
            coast: 0.2,
            drag: 0.0,
            decel_proven: 0.0,
            braked_from: 0.0,
            lock_at: None,
            grip_proven: 0.0,
            grip_proven_at: 0.0,
            lateral_proven: 0.0,
            body: Body::fog(max_len, max_wid),
            curvature_max: 0.0,
        }
    }

    pub fn channels_known(&self) -> bool {
        self.steer.is_some() && self.drive.is_some() && self.brake.is_some()
    }

    /// Curvature the steering gives for a command at a speed.
    pub fn curvature_for(&self, u: f32, v: f32) -> f32 {
        self.curvature.curve(true).at(u) / (1.0 + self.understeer * v * v)
    }

    /// Steering command for a wanted curvature at a speed.
    pub fn steer_for(&self, k: f32, v: f32) -> f32 {
        let c = self.curvature.curve(true);
        if c.is_empty() {
            return 0.0;
        }
        c.inverse(k * (1.0 + self.understeer * v * v)).clamp(-1.0, 1.0)
    }

    /// Tightest curvature available either way at a speed.
    pub fn curvature_limit(&self, v: f32) -> f32 {
        let c = self.curvature.curve(true);
        if c.is_empty() {
            return 0.0;
        }
        c.at(1.0).min(-c.at(-1.0)).max(0.0) / (1.0 + self.understeer * v * v)
    }

    /// Drive command for a wanted acceleration at a speed.
    pub fn drive_for(&self, a: f32, v: f32) -> f32 {
        let c = self.accel.curve(true);
        if c.is_empty() {
            return 0.0;
        }
        c.inverse(a + self.drag * v * v).clamp(0.0, 1.0)
    }

    /// Brake command for a wanted deceleration (positive number).
    pub fn brake_for(&self, d: f32) -> f32 {
        let c = self.decel.curve(false);
        if c.is_empty() {
            return 1.0;
        }
        let top = self.lock_at.unwrap_or(1.0);
        c.inverse(d).clamp(0.0, top)
    }

    /// Deceleration a brake command is expected to give. Never more than has been seen.
    pub fn decel_for(&self, u: f32) -> f32 {
        self.decel.curve(false).at(u)
    }

    /// The deceleration to count on in an emergency: what has actually been achieved, with a margin.
    pub fn decel_sure(&self) -> f32 {
        self.decel_proven * 0.85
    }

    /// Distance needed to stop from `v` with the brake that has been proven, dead time included.
    pub fn stop_distance(&self, v: f32) -> f32 {
        let a = self.decel_sure().max(0.3);
        v * (self.brake_dead + self.brake_dead_sd) + v * v / (2.0 * a)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_blank_mind_knows_no_car() {
        let k = Knowledge::blank(6.0, 2.5);
        assert!(!k.channels_known());
        assert_eq!(k.curvature.tried(), 0);
        assert_eq!(k.decel_proven, 0.0);
        assert_eq!(k.steer_for(0.1, 3.0), 0.0);
        assert_eq!(k.brake_for(2.0), 1.0, "with no brake curve the only safe answer is all of it");
        assert_eq!(k.body.length(), 12.0);
    }

    #[test]
    fn tables_fill_in_between_and_do_not_invent_braking() {
        let mut t = Table::new(&PEDAL_LEVELS);
        t.learn(0.3, 2.0, 1.0);
        t.learn(0.5, 3.6, 1.0);
        let flat = t.curve(false);
        assert!((flat.at(0.4) - 2.8).abs() < 1e-4);
        assert!((flat.at(1.0) - 3.6).abs() < 1e-4, "beyond what was tried, braking is held flat");
        let ext = t.curve(true);
        assert!(ext.at(1.0) > 6.0, "acceleration may be extrapolated");
        assert!(flat.at(0.0) <= 2.0);
    }

    #[test]
    fn steering_inverse_round_trip() {
        let mut k = Knowledge::blank(6.0, 2.5);
        for (u, c) in [(-1.0, -0.21), (-0.5, -0.1), (0.0, 0.002), (0.5, 0.1), (1.0, 0.2)] {
            k.curvature.learn(u, c, 1.0);
        }
        for want in [-0.15f32, -0.05, 0.0, 0.07, 0.19] {
            let u = k.steer_for(want, 0.0);
            assert!((k.curvature_for(u, 0.0) - want).abs() < 2e-3, "{want} -> {u}");
        }
        assert!((k.curvature_limit(0.0) - 0.2).abs() < 1e-4);
        k.understeer = 0.005;
        assert!(k.steer_for(0.07, 10.0) > k.steer_for(0.07, 0.0));
    }
}
