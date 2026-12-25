//! Things that are measured all the time, not once: the car and the road are allowed to change.

use crate::math::*;
use crate::odom::Odo;
use crate::sense::Senses;
use hh_link::{Frame, Sample};

/// Measures how far a wheel tick is, on every straight stretch, against whatever stands ahead or
/// behind. A beam that looks along the direction of travel closes on what it sees by exactly the
/// distance travelled, whatever that thing is and however it is turned.
#[derive(Clone, Debug, Default)]
pub struct ScaleWatch {
    active: bool,
    ticks0: Vec<u64>,
    heading0: f32,
    dir: f32,
    /// Per lidar: range against ticks for the beam ahead and the beam behind.
    lines: Vec<(Line, Line)>,
    /// Windows that agreed with the scale in use, and windows that did not.
    pub agreed: u32,
    pub disagreed: u32,
    /// The last measurement: metres per tick of the fastest-counting wheel, and the metres it was taken over.
    pub last: Option<(f32, f32)>,
}

impl ScaleWatch {
    fn start(&mut self, s: &Senses, o: &Odo) {
        self.active = true;
        self.ticks0 = s.wheels.iter().map(|w| w.total).collect();
        self.heading0 = o.pose.th;
        self.dir = o.dir;
        self.lines = s.lidars.iter().map(|_| (Line::default(), Line::default())).collect();
    }

    /// One frame. Returns true when wheel scales were updated.
    pub fn step(&mut self, s: &mut Senses, o: &Odo, frame: &Frame) -> bool {
        let straight = o.w.abs() < 0.035 && o.v.abs() > 0.5 && o.dir != 0.0;
        if !self.active {
            if straight {
                self.start(s, o);
            }
            return false;
        }
        let ticks: u64 = s.wheels.iter().zip(self.ticks0.iter()).map(|(w, t0)| w.total.saturating_sub(*t0)).max().unwrap_or(0);
        let still_straight = straight && wrap(o.pose.th - self.heading0).abs() < 0.04 && o.dir == self.dir;
        if still_straight && s.new_scan {
            for (li, l) in s.lidars.iter().enumerate() {
                if !l.mount.known() {
                    continue;
                }
                let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) else { continue };
                // Any ring will do, as long as its beam lands on something that stands up: range
                // then changes by the distance travelled over the cosine of the tilt.
                for (heading, back) in [(0.0, false), (PI, true)] {
                    for ring in 0..l.rings {
                        let beam = l.beam_towards(ring, heading);
                        let range = r[beam];
                        if range < 1.5 || l.is_own(beam, range) {
                            continue;
                        }
                        let (h, flat) = l.hit_height(beam, range);
                        if h > 0.5 && flat > 0.9 {
                            let line = if back { &mut self.lines[li].1 } else { &mut self.lines[li].0 };
                            line.add(ticks as f32, range * flat);
                            break;
                        }
                    }
                }
            }
        }
        // A window ends when the car stops going straight, or is long enough.
        let long_enough = ticks >= 400;
        if still_straight && !long_enough {
            return false;
        }
        self.active = false;
        if ticks < 30 {
            return false;
        }
        // Metres per tick of the fastest-counting wheel, from every beam that gave a clean line.
        let mut ks = Vec::new();
        for (f, b) in &self.lines {
            // Going forward the beam ahead closes and the beam behind opens. Backwards, the reverse.
            for (line, sign) in [(f, -self.dir), (b, self.dir)] {
                if let Some((_, slope)) = line.fit() {
                    if line.n >= 10.0 && line.rms() < 0.09 && slope * sign > 0.0 {
                        ks.push(slope * sign);
                    }
                }
            }
        }
        if ks.is_empty() {
            return false;
        }
        let kref = median(&mut ks);
        let spread = ks.iter().map(|x| (x - kref).abs()).fold(0.0f32, f32::max);
        let metres = kref * ticks as f32;
        if metres < 1.5 {
            return false;
        }
        self.last = Some((kref, metres));
        let mut changed = false;
        for (w, t0) in s.wheels.iter_mut().zip(self.ticks0.iter()) {
            let n = w.total.saturating_sub(*t0);
            if n < 30 {
                continue;
            }
            // Each wheel covered the same straight distance.
            let k = kref * ticks as f32 / n as f32;
            let sd = (spread + 0.6 / n as f32 * k).max(0.004 * k);
            if w.scale <= 0.0 || w.scale_sd > 0.05 * w.scale {
                // Nothing better known: take it.
                w.scale = k;
                w.scale_sd = sd;
                changed = true;
            } else if (k / w.scale - 1.0).abs() < 0.06 {
                // Agrees with what is in use: refine.
                w.scale += 0.3 * (k - w.scale);
                w.scale_sd = w.scale_sd.min(sd).max(0.003 * w.scale);
                w.odd = 0;
                self.agreed += 1;
                changed = true;
            } else {
                // Disagrees. Once is a fluke. Three times running, the wheel has changed.
                w.odd += 1;
                self.disagreed += 1;
                if w.odd >= 3 {
                    w.scale = k;
                    w.scale_sd = sd;
                    w.odd = 0;
                    changed = true;
                }
            }
        }
        changed
    }
}

/// Finds north with a compass that sits in a steel body.
///
/// The body's own iron adds a fixed pull to every reading, so a compass read at one heading can be
/// tens of degrees out. As the car turns, the readings trace a circle whose centre is that pull.
/// Fit the circle, take the centre away, and what is left points north.
#[derive(Clone, Debug)]
pub struct Compass {
    /// Mean horizontal field per slice of heading, in the vehicle frame.
    bins: [(f32, f32, f32); Compass::BINS],
    /// The body's own pull, once it has been found.
    pub offset: Option<V2>,
    /// Direction of north in the frame the car keeps its position in.
    pub north: Option<f32>,
    /// How far the readings sit from the fitted circle, as a share of its radius.
    pub misfit: f32,
}

impl Default for Compass {
    fn default() -> Compass {
        Compass { bins: [(0.0, 0.0, 0.0); Compass::BINS], offset: None, north: None, misfit: 1.0 }
    }
}

impl Compass {
    const BINS: usize = 24;

    /// One reading: the car's heading in its own frame and the horizontal field in the vehicle frame.
    pub fn add(&mut self, heading: f32, field: V2) {
        let a = wrap(heading) + PI;
        let i = ((a / TAU * Self::BINS as f32) as usize).min(Self::BINS - 1);
        let b = &mut self.bins[i];
        // A running mean that goes on listening: iron can move.
        let n = (b.2 + 1.0).min(200.0);
        b.0 += (field.x - b.0) / n;
        b.1 += (field.y - b.1) / n;
        b.2 = n;
    }

    /// How many slices of heading have been visited.
    pub fn coverage(&self) -> usize {
        self.bins.iter().filter(|b| b.2 >= 5.0).count()
    }

    /// Fits the circle and, with it, north. Needs readings from well over half the compass.
    pub fn solve(&mut self) -> bool {
        let pts: Vec<(usize, V2)> = self.bins.iter().enumerate().filter(|(_, b)| b.2 >= 5.0).map(|(i, b)| (i, v2(b.0, b.1))).collect();
        if pts.len() < 14 {
            return false;
        }
        // x² + y² + d x + e y + f = 0, least squares.
        let mut m = [[0.0f32; 3]; 3];
        let mut rhs = [0.0f32; 3];
        for (_, p) in &pts {
            let row = [p.x, p.y, 1.0];
            let z = -(p.x * p.x + p.y * p.y);
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += row[i] * row[j];
                }
                rhs[i] += row[i] * z;
            }
        }
        let Some(sol) = solve(m, rhs) else { return false };
        let c = v2(-sol[0] * 0.5, -sol[1] * 0.5);
        let r2 = c.len2() - sol[2];
        if r2 <= 1e-6 {
            return false;
        }
        let r = r2.sqrt();
        let misfit = pts.iter().map(|(_, p)| (p.dist(c) - r).abs()).fold(0.0f32, f32::max) / r;
        if misfit > 0.25 {
            return false;
        }
        // Each slice says where north is: its heading plus the bearing of the corrected field.
        let (mut sx, mut sy) = (0.0f32, 0.0f32);
        for (i, p) in &pts {
            let heading = (*i as f32 + 0.5) / Self::BINS as f32 * TAU - PI;
            let north = heading + (*p - c).angle();
            sx += north.cos();
            sy += north.sin();
        }
        self.offset = Some(c);
        self.north = Some(sy.atan2(sx));
        self.misfit = misfit;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_compass_finds_north_through_the_cars_own_iron() {
        // North is at 0.7 rad in the car's frame. The body adds a pull half as strong as the field.
        let north = 0.7f32;
        let pull = v2(0.11, -0.06);
        let mut c = Compass::default();
        for k in 0..2000 {
            let heading = k as f32 * 0.011 - 2.0;
            // The field as the turned car sees it.
            let seen = V2::from_angle(north - heading) * 0.25 + pull;
            c.add(heading, seen);
        }
        assert!(c.solve());
        assert!(wrap(c.north.unwrap() - north).abs() < 0.02, "north {:?}", c.north);
        assert!(c.offset.unwrap().dist(pull) < 0.01);
        // One heading alone would have been far out.
        let naive = (V2::from_angle(north) * 0.25 + pull).angle();
        assert!(wrap(naive - north).abs() > 0.2);
    }

    #[test]
    fn the_compass_does_not_guess_from_a_narrow_arc() {
        let mut c = Compass::default();
        for k in 0..500 {
            let heading = k as f32 * 0.002;
            c.add(heading, V2::from_angle(0.3 - heading) * 0.25 + v2(0.1, 0.0));
        }
        assert!(!c.solve());
    }
}
