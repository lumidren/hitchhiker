//! The local picture: a square of ground around the car, redrawn from echoes ten times a second.
//!
//! This is not a map. It starts empty at every power-on, it slides along with the car, and what
//! falls off its edge is forgotten. It records four things per cell: evidence of something that
//! stands up, evidence of a kerb, evidence of road surface, and when the cell was last seen empty.

use crate::math::*;
use crate::sense::{Class, Echo};
use std::collections::{BTreeMap, BTreeSet};

pub const CELL: f32 = 0.4;
pub const SIZE: usize = 180;
const HALF: f32 = SIZE as f32 * CELL * 0.5;
/// A beam lower than this would have hit a parked car's bonnet or a small child.
const LOW: f32 = 0.85;
/// Distances are stored in tenths of a metre and stop counting here.
const FAR: u8 = 80;

#[derive(Clone, Debug)]
pub struct Grid {
    /// Frame coordinates of the corner of cell (0, 0).
    origin: V2,
    thing: Vec<u8>,
    kerb: Vec<u8>,
    road: Vec<u8>,
    /// Tick at which a beam last passed through the cell without hitting anything. Zero is never.
    seen: Vec<u32>,
    /// Tick at which a beam last passed through low enough that anything standing there would have
    /// stopped it.
    low: Vec<u32>,
    /// Height of each lidar above the road. Set by whoever knows the mounts; 0.5 m if not given.
    pub heights: Vec<f32>,
    /// Distance to the nearest blocked cell, tenths of a metre.
    dist: Vec<u8>,
    /// Distance to the nearest cell that holds something standing up, kerbs not counted.
    dist_thing: Vec<u8>,
    /// Patches of ground that were seen and have since slid off the picture. What was on them is
    /// forgotten; only that they have been looked at is kept, and only for this trip.
    looked: BTreeSet<(i32, i32)>,
    /// Counted operations of the last update.
    pub ops: u32,
}

/// Echoes close to the car, kept as points. The grid is made of squares the width of a forearm; a
/// car that creeps past something with a hand's width to spare needs better than that.
#[derive(Clone, Debug, Default)]
pub struct Near {
    pts: BTreeMap<(i32, i32), (V2, bool, u32)>,
}

impl Near {
    const REACH: f32 = 9.0;

    /// Takes in a scan. Call after the grid has taken it in: a point goes when the grid has seen
    /// its place empty.
    pub fn take(&mut self, echoes: &[Echo], pose: &Pose, g: &Grid, tick: u32) {
        for e in echoes {
            if e.p.len() < Self::REACH && matches!(e.class, Class::Thing | Class::Kerb) {
                let p = pose.outward(e.p);
                let key = ((p.x * 5.0).floor() as i32, (p.y * 5.0).floor() as i32);
                self.pts.insert(key, (p, e.class == Class::Thing, tick));
            }
        }
        self.pts.retain(|_, (p, _, t)| p.dist(pose.p) < Self::REACH + 2.0 && tick.saturating_sub(*t) < 400 && g.at(*p).map_or(false, |i| g.blocked_cell(i)));
    }

    /// What is remembered, as echoes in the vehicle frame. Close to the car a roof lidar looks over
    /// the top of low things: a crate seen from six metres is out of sight at two, and still there.
    pub fn echoes(&self, pose: &Pose) -> impl Iterator<Item = Echo> + '_ {
        let pose = *pose;
        self.pts.values().map(move |(p, stands, _)| Echo { p: pose.inward(*p), h: if *stands { 0.5 } else { 0.12 }, class: if *stands { Class::Thing } else { Class::Kerb }, beam: u32::MAX, src: u8::MAX })
    }

    pub fn len(&self) -> usize {
        self.pts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    /// Smallest gap at a pose between the bodywork and anything that stands up, and between the
    /// strip the wheels run in and any kerb.
    pub fn gaps(&self, pose: &Pose, front: f32, rear: f32, half: f32, wheel: f32) -> (f32, f32) {
        let (c, s) = (pose.th.cos(), pose.th.sin());
        let (mut thing, mut kerb) = (f32::INFINITY, f32::INFINITY);
        for (p, stands, _) in self.pts.values() {
            let d = *p - pose.p;
            let (x, y) = (c * d.x + s * d.y, c * d.y - s * d.x);
            if *stands {
                thing = thing.min((x - x.clamp(rear, front)).hypot((y.abs() - half).max(0.0)));
            } else {
                // The overhangs pass over a kerb. The wheels do not.
                kerb = kerb.min((x - x.clamp(-0.4, (front - 0.5).max(0.0))).hypot((y.abs() - wheel).max(0.0)));
            }
        }
        (thing, kerb)
    }
}

/// Size of a remembered patch, metres.
const PATCH: f32 = 2.4;

fn patch(p: V2) -> (i32, i32) {
    ((p.x / PATCH).floor() as i32, (p.y / PATCH).floor() as i32)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ground {
    /// Never observed.
    Unknown,
    /// A beam passed through, nothing known about the surface.
    Empty,
    Road,
    Blocked,
}

impl Grid {
    pub fn new(centre: V2) -> Grid {
        let n = SIZE * SIZE;
        Grid { origin: centre - v2(HALF, HALF), thing: vec![0; n], kerb: vec![0; n], road: vec![0; n], seen: vec![0; n], low: vec![0; n], heights: Vec::new(), dist: vec![FAR; n], dist_thing: vec![FAR; n], looked: BTreeSet::new(), ops: 0 }
    }

    pub fn cell_of(&self, p: V2) -> Option<(usize, usize)> {
        let x = ((p.x - self.origin.x) / CELL).floor();
        let y = ((p.y - self.origin.y) / CELL).floor();
        if x < 0.0 || y < 0.0 || x >= SIZE as f32 || y >= SIZE as f32 {
            return None;
        }
        Some((x as usize, y as usize))
    }

    pub fn centre_of(&self, ix: usize, iy: usize) -> V2 {
        self.origin + v2((ix as f32 + 0.5) * CELL, (iy as f32 + 0.5) * CELL)
    }

    fn at(&self, p: V2) -> Option<usize> {
        self.cell_of(p).map(|(x, y)| y * SIZE + x)
    }

    pub fn blocked_cell(&self, i: usize) -> bool {
        self.thing[i] >= 4 || self.kerb[i] >= 3
    }

    pub fn ground(&self, p: V2) -> Ground {
        match self.at(p) {
            None => Ground::Unknown,
            Some(i) => self.ground_cell(i),
        }
    }

    pub fn ground_cell(&self, i: usize) -> Ground {
        if self.blocked_cell(i) {
            Ground::Blocked
        } else if self.road[i] >= 1 {
            Ground::Road
        } else if self.seen[i] > 0 {
            Ground::Empty
        } else {
            Ground::Unknown
        }
    }

    /// Distance from a point to the nearest blocked cell, metres. Points off the grid count as far.
    pub fn clearance(&self, p: V2) -> f32 {
        match self.at(p) {
            Some(i) => self.dist[i] as f32 * 0.1,
            None => FAR as f32 * 0.1,
        }
    }

    pub fn clearance_cell(&self, i: usize) -> f32 {
        self.dist[i] as f32 * 0.1
    }

    /// Distance from a point to the nearest thing that stands up. A kerb is not one.
    pub fn clearance_thing(&self, p: V2) -> f32 {
        match self.at(p) {
            Some(i) => self.dist_thing[i] as f32 * 0.1,
            None => FAR as f32 * 0.1,
        }
    }

    pub fn clearance_thing_cell(&self, i: usize) -> f32 {
        self.dist_thing[i] as f32 * 0.1
    }

    pub fn thing_cell(&self, i: usize) -> bool {
        self.thing[i] >= 4
    }

    /// True if road surface has been seen at this point or right next to it.
    pub fn road_near(&self, p: V2) -> bool {
        let Some((x, y)) = self.cell_of(p) else { return false };
        for dy in -1i32..=1 {
            for dx in -1i32..=1 {
                let (nx, ny) = (x as i32 + dx, y as i32 + dy);
                if nx >= 0 && ny >= 0 && (nx as usize) < SIZE && (ny as usize) < SIZE && self.road[ny as usize * SIZE + nx as usize] >= 1 {
                    return true;
                }
            }
        }
        false
    }

    /// Tick at which a low beam last went through the cell under a point. Zero is never.
    pub fn last_low(&self, p: V2) -> u32 {
        self.at(p).map_or(0, |i| self.low[i])
    }

    /// Tick at which the cell under a point was last seen empty. Zero is never.
    pub fn last_seen(&self, p: V2) -> u32 {
        self.at(p).map_or(0, |i| self.seen[i])
    }

    /// True if this place has been looked at on this trip, on the picture or since slid off it.
    pub fn looked_at(&self, p: V2) -> bool {
        match self.at(p) {
            Some(i) => self.seen[i] > 0 || self.blocked_cell(i),
            None => self.looked.contains(&patch(p)),
        }
    }

    /// Keeps the car near the middle of the grid by sliding the grid under it.
    pub fn follow(&mut self, car: V2) {
        let mid = self.origin + v2(HALF, HALF);
        let d = car - mid;
        if d.x.abs() < 14.0 && d.y.abs() < 14.0 {
            return;
        }
        // Slide by whole cells.
        let sx = (d.x / CELL).round() as i64;
        let sy = (d.y / CELL).round() as i64;
        let n = SIZE as i64;
        // Remember that the ground about to fall off the edge has been looked at.
        for y in 0..n {
            for x in 0..n {
                let (nx, ny) = (x - sx, y - sy);
                if (nx < 0 || ny < 0 || nx >= n || ny >= n) && self.looked.len() < 30_000 {
                    let i = (y * n + x) as usize;
                    if self.seen[i] > 0 || self.blocked_cell(i) {
                        self.looked.insert(patch(self.centre_of(x as usize, y as usize)));
                    }
                }
            }
        }
        let shift = |src: &Vec<u8>, fill: u8| -> Vec<u8> {
            let mut out = vec![fill; src.len()];
            for y in 0..n {
                let oy = y + sy;
                if oy < 0 || oy >= n {
                    continue;
                }
                for x in 0..n {
                    let ox = x + sx;
                    if ox >= 0 && ox < n {
                        out[(y * n + x) as usize] = src[(oy * n + ox) as usize];
                    }
                }
            }
            out
        };
        self.thing = shift(&self.thing, 0);
        self.kerb = shift(&self.kerb, 0);
        self.road = shift(&self.road, 0);
        self.dist = shift(&self.dist, FAR);
        self.dist_thing = shift(&self.dist_thing, FAR);
        for field in [&mut self.seen, &mut self.low] {
            let mut out = vec![0u32; field.len()];
            for y in 0..n {
                let oy = y + sy;
                if oy < 0 || oy >= n {
                    continue;
                }
                for x in 0..n {
                    let ox = x + sx;
                    if ox >= 0 && ox < n {
                        out[(y * n + x) as usize] = field[(oy * n + ox) as usize];
                    }
                }
            }
            *field = out;
        }
        self.origin = self.origin + v2(sx as f32 * CELL, sy as f32 * CELL);
    }

    /// Takes in the echoes of one scan. `pose` is where the car was when the scan was taken,
    /// `eyes` where each lidar sits in the car.
    pub fn take(&mut self, echoes: &[Echo], pose: &Pose, eyes: &[V2], tick: u32) {
        let mut ops = 0u32;
        for e in echoes {
            let from = pose.outward(eyes.get(e.src as usize).copied().unwrap_or(V2::ZERO));
            let p = pose.outward(e.p);
            // Everything between the sensor and what the beam hit has been looked over. Where the
            // beam was also low, nothing can be standing there.
            let z0 = self.heights.get(e.src as usize).copied().unwrap_or(0.5);
            let thing = e.class == Class::Thing;
            let d = p - from;
            let len = d.len();
            let steps = (len / CELL) as usize;
            if steps > 1 {
                let step = d * (1.0 / steps as f32);
                let mut q = from;
                for k in 1..steps {
                    q = q + step;
                    let z = z0 + (e.h - z0) * k as f32 / steps as f32;
                    if !thing && z > LOW {
                        continue;
                    }
                    if let Some(i) = self.at(q) {
                        self.seen[i] = tick;
                        if z <= LOW {
                            self.low[i] = tick;
                            self.thing[i] = self.thing[i].saturating_sub(1);
                        }
                    }
                }
                ops += steps as u32 * 8;
            }
            let Some(i) = self.at(p) else { continue };
            ops += 8;
            match e.class {
                Class::Thing => self.thing[i] = (self.thing[i] + 3).min(12),
                Class::Kerb => self.kerb[i] = (self.kerb[i] + 3).min(8),
                Class::Road => {
                    self.road[i] = (self.road[i] + 1).min(8);
                    self.kerb[i] = self.kerb[i].saturating_sub(2);
                    self.seen[i] = tick;
                }
                Class::Far => {
                    self.seen[i] = tick;
                }
            }
        }
        self.ops = ops;
    }

    /// Recomputes the distance of every cell to the nearest blocked one, and to the nearest thing.
    /// Two sweeps each.
    pub fn measure(&mut self) {
        let n = SIZE;
        for i in 0..n * n {
            let thing = self.thing[i] >= 4;
            self.dist_thing[i] = if thing { 0 } else { FAR };
            self.dist[i] = if thing || self.kerb[i] >= 3 { 0 } else { FAR };
        }
        sweep(&mut self.dist);
        sweep(&mut self.dist_thing);
        self.ops += (n * n * 24) as u32;
    }

    /// Free length of a straight probe from `p` along unit direction `d`, up to `max`.
    pub fn probe(&self, p: V2, d: V2, max: f32) -> f32 {
        self.probe_kind(p, d, max).0
    }

    /// The same, and whether what ended it stands up (true) or is a kerb.
    pub fn probe_kind(&self, p: V2, d: V2, max: f32) -> (f32, bool) {
        let mut s = 0.0;
        while s < max {
            match self.at(p + d * s) {
                Some(i) if self.blocked_cell(i) => return (s, self.thing[i] >= 4),
                _ => {}
            }
            s += CELL;
        }
        (max, false)
    }

    /// A coarse picture for display: one byte per cell, 0 unknown, 1 empty, 2 road, 3 kerb, 4 thing.
    pub fn picture(&self, step: usize) -> (V2, usize, Vec<u8>) {
        let n = SIZE / step;
        let mut out = Vec::with_capacity(n * n);
        for y in 0..n {
            for x in 0..n {
                let i = (y * step) * SIZE + x * step;
                out.push(if self.thing[i] >= 4 {
                    4
                } else if self.kerb[i] >= 3 {
                    3
                } else if self.road[i] >= 1 {
                    2
                } else if self.seen[i] > 0 {
                    1
                } else {
                    0
                });
            }
        }
        (self.origin, n, out)
    }
}

/// Chamfer distance over the grid: straight step 0.4 m, diagonal 0.57 m, in tenths.
fn sweep(dist: &mut [u8]) {
    let n = SIZE;
    let (a, b) = (4u8, 6u8);
    for y in 0..n {
        for x in 0..n {
            let i = y * n + x;
            let mut d = dist[i];
            if d == 0 {
                continue;
            }
            if x > 0 {
                d = d.min(dist[i - 1].saturating_add(a));
            }
            if y > 0 {
                d = d.min(dist[i - n].saturating_add(a));
                if x > 0 {
                    d = d.min(dist[i - n - 1].saturating_add(b));
                }
                if x + 1 < n {
                    d = d.min(dist[i - n + 1].saturating_add(b));
                }
            }
            dist[i] = d.min(FAR);
        }
    }
    for y in (0..n).rev() {
        for x in (0..n).rev() {
            let i = y * n + x;
            let mut d = dist[i];
            if d == 0 {
                continue;
            }
            if x + 1 < n {
                d = d.min(dist[i + 1].saturating_add(a));
            }
            if y + 1 < n {
                d = d.min(dist[i + n].saturating_add(a));
                if x + 1 < n {
                    d = d.min(dist[i + n + 1].saturating_add(b));
                }
                if x > 0 {
                    d = d.min(dist[i + n - 1].saturating_add(b));
                }
            }
            dist[i] = d.min(FAR);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn echo(x: f32, y: f32, class: Class) -> Echo {
        Echo { p: v2(x, y), h: 1.0, class, beam: 0, src: 0 }
    }

    #[test]
    fn what_slides_off_is_forgotten_but_known_to_have_been_looked_at() {
        let mut g = Grid::new(V2::ZERO);
        g.take(&[echo(-30.0, 0.0, Class::Thing)], &Pose::default(), &[V2::ZERO], 5);
        g.take(&[echo(-30.0, 0.0, Class::Thing)], &Pose::default(), &[V2::ZERO], 6);
        g.measure();
        assert_eq!(g.ground(v2(-30.0, 0.0)), Ground::Blocked);
        g.follow(v2(30.0, 0.0));
        assert_eq!(g.ground(v2(-30.0, 0.0)), Ground::Unknown, "what stood there is forgotten");
        assert!(g.looked_at(v2(-30.0, 0.0)) && g.looked_at(v2(-20.0, 0.0)));
        assert!(!g.looked_at(v2(-20.0, 20.0)) && !g.looked_at(v2(60.0, 0.0)));
    }

    #[test]
    fn a_wall_blocks_and_the_way_to_it_is_seen() {
        let mut g = Grid::new(V2::ZERO);
        let pose = Pose::default();
        let wall: Vec<Echo> = (-20..=20).map(|k| echo(10.0, k as f32 * 0.2, Class::Thing)).collect();
        for t in 1..4 {
            g.take(&wall, &pose, &[V2::ZERO], t);
        }
        g.measure();
        assert_eq!(g.ground(v2(10.1, 0.0)), Ground::Blocked);
        assert_eq!(g.ground(v2(5.0, 0.0)), Ground::Empty);
        assert_eq!(g.ground(v2(15.0, 0.0)), Ground::Unknown);
        let c = g.clearance(v2(7.0, 0.0));
        assert!((c - 3.0).abs() < 0.5, "clearance {c}");
        assert!((g.probe(V2::ZERO, v2(1.0, 0.0), 30.0) - 10.0).abs() < 0.5);
    }

    #[test]
    fn something_that_leaves_is_forgotten() {
        let mut g = Grid::new(V2::ZERO);
        let pose = Pose::default();
        let near = vec![echo(6.0, 0.0, Class::Thing)];
        for t in 1..3 {
            g.take(&near, &pose, &[V2::ZERO], t);
        }
        assert_eq!(g.ground(v2(6.1, 0.1)), Ground::Blocked);
        // Now the beam goes on to a wall behind where the thing was.
        let far = vec![echo(14.0, 0.0, Class::Thing)];
        for t in 3..12 {
            g.take(&far, &pose, &[V2::ZERO], t);
        }
        assert_ne!(g.ground(v2(6.1, 0.1)), Ground::Blocked);
    }

    #[test]
    fn the_grid_slides_with_the_car_and_keeps_what_it_saw() {
        let mut g = Grid::new(V2::ZERO);
        let pose = Pose::default();
        let post = vec![echo(20.0, 3.0, Class::Thing)];
        for t in 1..4 {
            g.take(&post, &pose, &[V2::ZERO], t);
        }
        g.follow(v2(18.0, 0.0));
        assert_eq!(g.ground(v2(20.1, 3.1)), Ground::Blocked);
        assert!(g.cell_of(v2(18.0 + 30.0, 0.0)).is_some());
        assert!(g.cell_of(v2(-30.0, 0.0)).is_none(), "what is far behind has fallen off");
    }

    #[test]
    fn a_kerb_blocks_until_road_is_seen_there() {
        let mut g = Grid::new(V2::ZERO);
        let pose = Pose::default();
        let k = vec![echo(5.0, 3.0, Class::Kerb)];
        g.take(&k, &pose, &[V2::ZERO], 1);
        assert_eq!(g.ground(v2(5.1, 3.1)), Ground::Blocked);
        // Road seen there again and again wears the kerb away.
        let r = vec![echo(5.0, 3.0, Class::Road)];
        for t in 3..8 {
            g.take(&r, &pose, &[V2::ZERO], t);
        }
        assert_eq!(g.ground(v2(5.1, 3.1)), Ground::Road);
    }
}
