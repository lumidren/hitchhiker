//! The hidden world: what the sensors cannot see from here, and what could come out of it.
//!
//! Nothing in here is evidence that something is there. It is the absence of evidence that nothing
//! is, and the car has to be able to live with either.

use crate::futures::Mover;
use crate::grid::{Grid, Ground};
use crate::math::*;
use crate::route::Route;
use crate::sense::{Class, Echo};

const BINS: usize = 240;
/// How far a view is taken to reach where no echo came back.
const FAR: f32 = 45.0;
/// Ids of hidden traffic start here, clear of anything that has been seen.
pub const HIDDEN_ID: u32 = 1 << 30;

/// How far the car can see in each direction from its highest lidar.
#[derive(Clone, Debug)]
pub struct View {
    eye: V2,
    reach: Vec<f32>,
}

impl Default for View {
    fn default() -> View {
        View { eye: V2::ZERO, reach: vec![FAR; BINS] }
    }
}

impl View {
    fn bin(a: f32) -> usize {
        (((wrap(a) + PI) / TAU * BINS as f32) as usize).min(BINS - 1)
    }

    /// Redraws the view from one scan. `eye` is the sensor's place in the car, `src` its number.
    pub fn take(&mut self, echoes: &[Echo], pose: &Pose, eye: V2, src: u8) {
        self.eye = pose.outward(eye);
        self.reach.iter_mut().for_each(|r| *r = FAR);
        for e in echoes {
            // What is knee-high hides nobody who matters at this distance.
            if e.src != src || e.class != Class::Thing || e.h < 0.8 {
                continue;
            }
            let d = pose.outward(e.p) - self.eye;
            let i = Self::bin(d.angle());
            self.reach[i] = self.reach[i].min(d.len());
        }
    }

    /// True if the car can see this place right now.
    pub fn sees(&self, p: V2) -> bool {
        let d = p - self.eye;
        let i = Self::bin(d.angle());
        let r = d.len();
        // The bins either side have a say: a beam that slips through a gap is not a view.
        let near = self.reach[i].min(self.reach[(i + 1) % BINS].max(self.reach[(i + BINS - 1) % BINS]));
        // Along a wall seen at a shallow angle the range changes a lot within one bin.
        r < near + 0.4 + 0.06 * r
    }
}

/// Traffic that may be coming out of side roads the car cannot see into. For each opening beside
/// the route the view into it is followed until it is blocked, and a vehicle is assumed to stand
/// just there, coming at `speed`. Priority runs to the right, so from the left it is taken slower.
pub fn traffic(view: &View, g: &Grid, route: &Route, from: f32, to: f32, speed: f32) -> Vec<Mover> {
    let mut out: Vec<Mover> = Vec::new();
    for (side, share) in [(-1.0f32, 1.0f32), (1.0, 0.6)] {
        let mut run: Vec<(f32, V2, V2)> = Vec::new();
        let mut s = from;
        loop {
            let end = s > to.min(route.len());
            let (p, h) = route.at(s);
            let u = V2::from_angle(h).perp() * side;
            // Follow the opening outwards.
            let mut open = None;
            if !end {
                let mut d = 1.5;
                while d < 40.0 {
                    let q = p + u * d;
                    if g.ground(q) == Ground::Blocked || g.cell_of(q).is_none() {
                        break;
                    }
                    // Hidden here and further in, not just the foot of a wall.
                    let q2 = p + u * (d + 1.6);
                    let clear = |x: V2| g.clearance_thing(x) > 1.2;
                    if !view.sees(q) && !view.sees(q2) && clear(q) && clear(q2) {
                        open = Some(d);
                        break;
                    }
                    d += 0.4;
                }
            }
            match open {
                // Closer than this it is not a side road but the shadow of something parked.
                Some(d) if d > 5.0 => {
                    run.push((d, p + u * d, -u));
                }
                _ => {
                    // An opening has to be wide enough to drive out of.
                    if run.len() >= 3 {
                        // A car drives down the road, not along its corner: take the nearer third.
                        run.sort_by(|a, b| a.0.total_cmp(&b.0));
                        let (d, q, dir) = run[run.len() / 3];
                        let v = speed * share;
                        if d / v.max(0.5) < 5.0 && out.len() < 6 {
                            out.push(Mover { id: HIDDEN_ID + out.len() as u32, p: q, v: dir * v, hl: 2.2, hw: 0.9, hidden: true });
                        }
                    }
                    run.clear();
                }
            }
            if end {
                break;
            }
            s += 1.0;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thing(x: f32, y: f32) -> Echo {
        Echo { p: v2(x, y), h: 2.0, class: Class::Thing, beam: 0, src: 0 }
    }

    /// A street along x with buildings on the right that leave a side road between x = 14 and 21.
    /// Echoes are those a sensor at `eye` would get: the nearest face in each direction.
    fn crossing(eye: V2) -> Vec<Echo> {
        let boxes = [(v2(-30.0, -40.0), v2(14.0, -5.0)), (v2(21.0, -40.0), v2(60.0, -5.0))];
        (0..1440)
            .filter_map(|k| {
                let d = V2::from_angle(k as f32 * TAU / 1440.0);
                let mut best = f32::INFINITY;
                for (lo, hi) in boxes {
                    let (mut t0, mut t1) = (0.0f32, f32::INFINITY);
                    for (o, dd, l, h) in [(eye.x, d.x, lo.x, hi.x), (eye.y, d.y, lo.y, hi.y)] {
                        let (a, b) = ((l - o) / dd, (h - o) / dd);
                        t0 = t0.max(a.min(b));
                        t1 = t1.min(a.max(b));
                    }
                    if t0 < t1 {
                        best = best.min(t0);
                    }
                }
                (best < 60.0).then(|| thing(eye.x + d.x * best, eye.y + d.y * best))
            })
            .collect()
    }

    fn depth_on_the_right(eye: V2) -> (f32, Vec<Mover>) {
        let e = crossing(eye);
        let pose = Pose { p: eye, th: 0.0 };
        let local: Vec<Echo> = e.iter().map(|x| Echo { p: pose.inward(x.p), ..*x }).collect();
        let mut g = Grid::new(V2::ZERO);
        for t in 1..4 {
            g.take(&local, &pose, &[V2::ZERO], t);
        }
        g.measure();
        let mut v = View::default();
        v.take(&local, &pose, V2::ZERO, 0);
        let m: Vec<Mover> = traffic(&v, &g, &straight(), 0.0, 35.0, 11.0).into_iter().filter(|m| m.p.y < 0.0).collect();
        (m.iter().map(|m| -m.p.y).fold(40.0f32, f32::min), m)
    }

    fn straight() -> Route {
        Route { pts: (0..40).map(|i| v2(i as f32, 0.0)).collect(), ..Route::default() }
    }

    #[test]
    fn a_blind_side_road_may_hold_a_car() {
        let (_, right) = depth_on_the_right(V2::ZERO);
        // Far off, where beams graze the wall, it is full of holes. The opening close by is the point.
        let right: Vec<Mover> = right.into_iter().filter(|m| m.p.x < 28.0).collect();
        assert_eq!(right.len(), 1, "{right:?}");
        assert!(right[0].p.x > 13.0 && right[0].p.x < 22.5 && right[0].v.y > 10.0, "{right:?}");
    }

    #[test]
    fn at_the_corner_the_car_sees_further_in_and_fears_less() {
        let (far, _) = depth_on_the_right(V2::ZERO);
        let (near, _) = depth_on_the_right(v2(13.0, 0.0));
        assert!(near > far + 1.0, "near {near} far {far}");
    }
}
