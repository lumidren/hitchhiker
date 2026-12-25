//! Things that move. Echoes that stand up where the ground was seen empty a moment ago are grouped
//! into blobs, and blobs are followed from scan to scan to get a velocity.
//!
//! No blob is ever told what it is. Size and speed are all there is to go on.

use crate::grid::{Grid, Ground};
use crate::math::*;
use crate::sense::{Class, Echo};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq)]
pub struct Track {
    pub id: u32,
    pub p: V2,
    pub v: V2,
    /// Radius of the circle that covers what was seen of it.
    pub r: f32,
    /// Scans it has been followed for, and the tick it was last seen.
    pub age: u32,
    pub seen: u32,
    /// Scans in a row in which it was clearly moving.
    pub fast: u32,
    /// Where it was first seen.
    born: V2,
    /// True once the place it was first seen at has been seen empty again.
    vacated: bool,
}

impl Track {
    /// Followed long enough, and moved far enough, to be believed.
    ///
    /// A wall that comes into view bit by bit also seems to move: the newly seen end of it runs
    /// along the wall as fast as the view opens up. Two things tell it from a road user. Its middle
    /// never shifts by more than its own size. And it never leaves anything behind: where a real
    /// mover was, there is nothing now.
    pub fn moving(&self) -> bool {
        let gone = self.p.dist(self.born);
        // The speed claimed must be the speed shown: distance covered over the time followed.
        let shown = gone / (self.age.max(1) as f32 * 0.1);
        self.fast >= 3 && self.age >= 4 && self.vacated && gone > (1.25 * self.r).max(1.2) && shown > 0.4 * self.v.len()
    }
}

#[derive(Clone, Debug, Default)]
pub struct Tracker {
    pub tracks: Vec<Track>,
    next: u32,
    /// Counted operations of the last update.
    pub ops: u32,
}

struct Blob {
    p: V2,
    r: f32,
    n: u32,
}

impl Tracker {
    /// Takes in one scan. Call before the scan is added to the grid, so that the grid still shows
    /// what the ground looked like a moment ago. `dt` is the time since the previous scan.
    pub fn update(&mut self, echoes: &[Echo], pose: &Pose, grid: &Grid, tick: u32, dt: f32) {
        let mut ops = 0u32;
        // Predict every track forward, and look at where each one started.
        for t in &mut self.tracks {
            t.p = t.p + t.v * dt;
            if !t.vacated && t.p.dist(t.born) > t.r + 0.8 {
                t.vacated = grid.ground(t.born) != Ground::Blocked && grid.last_seen(t.born) + 20 > tick;
            }
        }
        // Echoes that stand up where there was nothing, or close to something already being followed.
        let mut cells: BTreeMap<(i32, i32), (V2, u32, V2, V2)> = BTreeMap::new();
        for e in echoes {
            if e.class != Class::Thing || e.p.len() > 42.0 {
                continue;
            }
            let p = pose.outward(e.p);
            let fresh = grid.ground(p) != Ground::Blocked;
            let followed = !fresh && self.tracks.iter().any(|t| t.fast >= 1 && t.p.dist(p) < t.r + 1.2);
            ops += 10 + self.tracks.len() as u32 * 4;
            if !fresh && !followed {
                continue;
            }
            let key = ((p.x / 1.0).floor() as i32, (p.y / 1.0).floor() as i32);
            let c = cells.entry(key).or_insert((V2::ZERO, 0, p, p));
            c.0 = c.0 + p;
            c.1 += 1;
            c.2 = v2(c.2.x.min(p.x), c.2.y.min(p.y));
            c.3 = v2(c.3.x.max(p.x), c.3.y.max(p.y));
        }
        // Join neighbouring cells into blobs.
        let keys: Vec<(i32, i32)> = cells.keys().copied().collect();
        let mut label: BTreeMap<(i32, i32), usize> = BTreeMap::new();
        let mut blobs: Vec<(V2, u32, V2, V2)> = Vec::new();
        for k in &keys {
            if label.contains_key(k) {
                continue;
            }
            let id = blobs.len();
            let mut stack = vec![*k];
            let mut acc = (V2::ZERO, 0u32, v2(f32::INFINITY, f32::INFINITY), v2(f32::NEG_INFINITY, f32::NEG_INFINITY));
            label.insert(*k, id);
            while let Some(c) = stack.pop() {
                let cell = cells[&c];
                acc.0 = acc.0 + cell.0;
                acc.1 += cell.1;
                acc.2 = v2(acc.2.x.min(cell.2.x), acc.2.y.min(cell.2.y));
                acc.3 = v2(acc.3.x.max(cell.3.x), acc.3.y.max(cell.3.y));
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        let n = (c.0 + dx, c.1 + dy);
                        if cells.contains_key(&n) && !label.contains_key(&n) {
                            label.insert(n, id);
                            stack.push(n);
                        }
                    }
                }
                ops += 30;
            }
            blobs.push(acc);
        }
        let blobs: Vec<Blob> = blobs
            .into_iter()
            .filter(|b| b.1 >= 2)
            .map(|b| {
                let size = b.3 - b.2;
                Blob { p: (b.2 + b.3) * 0.5, r: (size.len() * 0.5).max(0.3), n: b.1 }
            })
            // A wall that has just come into view is not a road user.
            .filter(|b| b.r < 4.5)
            .collect();

        // Match blobs to tracks, nearest first.
        let mut used = vec![false; blobs.len()];
        for t in &mut self.tracks {
            let gate = 1.8 + t.v.len() * dt * 1.5 + t.r * 0.5;
            let mut best: Option<(f32, usize)> = None;
            for (i, b) in blobs.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let d = b.p.dist(t.p);
                if d < gate && best.map_or(true, |x| d < x.0) {
                    best = Some((d, i));
                }
            }
            ops += blobs.len() as u32 * 8;
            if let Some((_, i)) = best {
                used[i] = true;
                let b = &blobs[i];
                let res = b.p - t.p;
                t.p = t.p + res * 0.6;
                t.v = t.v + res * (0.25 / dt.max(0.05));
                // A blob that changes size is mostly showing a different side of itself.
                t.r = 0.7 * t.r + 0.3 * b.r;
                t.age += 1;
                t.seen = tick;
                t.fast = if t.v.len() > 0.7 { t.fast + 1 } else { 0 };
                let _ = b.n;
            }
        }
        for (i, b) in blobs.iter().enumerate() {
            if !used[i] {
                self.next += 1;
                self.tracks.push(Track { id: self.next, p: b.p, v: V2::ZERO, r: b.r, age: 0, seen: tick, fast: 0, born: b.p, vacated: false });
            }
        }
        // What has not been seen for most of a second is let go.
        self.tracks.retain(|t| tick.saturating_sub(t.seen) <= 14);
        self.ops = ops;
    }

    pub fn movers(&self) -> impl Iterator<Item = &Track> {
        self.tracks.iter().filter(|t| t.moving())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blob_at(p: V2) -> Vec<Echo> {
        (0..6).map(|i| Echo { p: p + v2(0.2 * (i % 3) as f32, 0.3 * (i / 3) as f32), h: 1.0, class: Class::Thing, beam: 0, src: 0 }).collect()
    }

    /// A wall far behind everything, so that beams pass through the space in front of it.
    fn backdrop() -> Vec<Echo> {
        (0..120).map(|i| Echo { p: v2(34.0, -15.0 + 0.25 * i as f32), h: 2.0, class: Class::Thing, beam: 0, src: 0 }).collect()
    }

    #[test]
    fn a_blob_that_moves_gets_a_velocity() {
        let mut grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        for k in 0..14u32 {
            let p = v2(20.0 - 0.6 * k as f32, 4.0);
            let mut scan = blob_at(p);
            scan.extend(backdrop());
            let tick = 1000 + k * 2;
            tr.update(&scan, &pose, &grid, tick, 0.1);
            grid.take(&scan, &pose, &[V2::ZERO], tick);
            grid.measure();
        }
        let m: Vec<&Track> = tr.movers().collect();
        assert_eq!(m.len(), 1, "tracks {:?}", tr.tracks);
        assert!((m[0].v.x + 6.0).abs() < 1.0 && m[0].v.y.abs() < 0.5, "velocity {:?}", m[0].v);
    }

    #[test]
    fn a_wall_that_comes_into_view_bit_by_bit_is_not_a_mover() {
        let mut grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        // Each scan shows one more metre of a long wall. Its newly seen end runs along at 10 m/s.
        for k in 0..20u32 {
            let seen_to = 8.0 + k as f32;
            let scan: Vec<Echo> = (0..((seen_to - 8.0) / 0.25) as usize + 4).map(|i| Echo { p: v2(8.0 + 0.25 * i as f32, 6.0), h: 2.0, class: Class::Thing, beam: 0, src: 0 }).collect();
            let tick = 1000 + k * 2;
            tr.update(&scan, &pose, &grid, tick, 0.1);
            grid.take(&scan, &pose, &[V2::ZERO], tick);
            grid.measure();
            assert_eq!(tr.movers().count(), 0, "scan {k}: {:?}", tr.tracks);
        }
    }

    #[test]
    fn a_blob_that_stays_is_not_a_mover() {
        let grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        for k in 0..12 {
            tr.update(&blob_at(v2(10.0, -3.0)), &pose, &grid, k * 2, 0.1);
        }
        assert_eq!(tr.movers().count(), 0);
    }

    #[test]
    fn the_car_moving_does_not_make_the_world_move() {
        let grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        // A post at a fixed place, seen from a car that drives past it.
        for k in 0..12 {
            let pose = Pose { p: v2(0.8 * k as f32, 0.0), th: 0.0 };
            let post = pose.inward(v2(15.0, 3.0));
            tr.update(&blob_at(post), &pose, &grid, k * 2, 0.1);
        }
        assert_eq!(tr.movers().count(), 0);
    }

    #[test]
    fn what_is_gone_is_let_go() {
        let grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        tr.update(&blob_at(v2(10.0, 0.0)), &pose, &grid, 0, 0.1);
        assert_eq!(tr.tracks.len(), 1);
        for k in 1..12 {
            tr.update(&[], &pose, &grid, k * 2, 0.1);
        }
        assert!(tr.tracks.is_empty());
    }
}
