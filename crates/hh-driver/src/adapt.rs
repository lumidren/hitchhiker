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
