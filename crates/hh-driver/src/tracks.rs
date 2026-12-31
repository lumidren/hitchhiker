//! Things that move. Echoes that stand up where a low beam found nothing a moment ago are grouped
//! into blobs, and blobs are followed from scan to scan to get a velocity. Where the radar covers
//! them, its range rate says at once whether a blob moves.
//!
//! No blob is ever told what it is. Size and speed are all there is to go on.

use crate::grid::{Grid, Ground};
use crate::math::*;
use crate::sense::{Class, Echo};
use std::collections::BTreeMap;

/// A radar detection: where it seems to be, the direction it was seen in, and how fast it moves
/// along that direction once the car's own motion is taken out. Zero is the standing world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Doppler {
    pub p: V2,
    pub u: V2,
    pub speed: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Track {
    pub id: u32,
    pub p: V2,
    pub v: V2,
    /// Radius of the circle that covers what was seen of it.
    pub r: f32,
    /// Half its length along the way it goes, and half its width, at the most seen so far.
    pub hl: f32,
    pub hw: f32,
    /// Scans it has been followed for, and the tick it was last seen.
    pub age: u32,
    pub seen: u32,
    /// Scans in a row in which it was clearly moving, and times the radar agreed.
    pub fast: u32,
    pub doppler: u32,
    /// Times the radar saw something standing still where this was supposed to be moving.
    pub still: u32,
    /// Once believed to be a road user, it stays one, also while it waits.
    pub known: bool,
    /// Where it was first seen, and whether that place has been seen empty since.
    born: V2,
    vacated: bool,
}

impl Track {
    /// Followed long enough, and moved far enough, to be believed.
    ///
    /// A wall that comes into view bit by bit also seems to move: the newly seen end of it runs
    /// along the wall as fast as the view opens up. Two things tell it from a road user. Its middle
    /// never shifts by more than its own size. And it never leaves anything behind: where a real
    /// mover was, there is nothing now.
    fn convincing(&self) -> bool {
        if self.still > self.doppler {
            return false;
        }
        if self.doppler >= 2 && self.age >= 1 {
            return true;
        }
        let gone = self.p.dist(self.born);
        // The speed claimed must be the speed shown: distance covered over the time followed.
        let shown = gone / (self.age.max(1) as f32 * 0.1);
        self.fast >= 3 && self.age >= 4 && self.vacated && gone > (1.1 * self.r).max(1.0) && shown > 0.4 * self.v.len()
    }

    pub fn moving(&self) -> bool {
        self.known && self.v.len() > 0.4 && self.v.len() < 30.0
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
    pts: Vec<V2>,
}

impl Tracker {
    /// Takes in one scan. Call before the scan is added to the grid, so that the grid still shows
    /// what the ground looked like a moment ago. `dt` is the time since the previous scan.
    pub fn update(&mut self, echoes: &[Echo], radar: &[Doppler], pose: &Pose, grid: &Grid, tick: u32, dt: f32) {
        let mut ops = 0u32;
        // Predict every track forward, and look at where each one started.
        for t in &mut self.tracks {
            t.p = t.p + t.v * dt;
            if !t.vacated && t.p.dist(t.born) > t.r + 0.6 {
                t.vacated = grid.ground(t.born) != Ground::Blocked && grid.last_low(t.born) + 20 > tick;
            }
        }
        // Echoes that stand up where there was nothing, or close to something already being followed.
        let mut cells: BTreeMap<(i32, i32), Vec<V2>> = BTreeMap::new();
        for e in echoes {
            if e.class != Class::Thing || e.p.len() > 45.0 {
                continue;
            }
            let p = pose.outward(e.p);
            let low = grid.last_low(p);
            let fresh = grid.ground(p) != Ground::Blocked && low > 0 && low + 40 > tick;
            let followed = !fresh && self.tracks.iter().any(|t| (t.known || t.fast >= 1) && t.p.dist(p) < t.r.min(4.0) + 1.0);
            ops += 10 + self.tracks.len() as u32 * 4;
            if fresh || followed {
                cells.entry(((p.x / 1.0).floor() as i32, (p.y / 1.0).floor() as i32)).or_default().push(p);
            }
        }
        // Join neighbouring cells into blobs.
        let keys: Vec<(i32, i32)> = cells.keys().copied().collect();
        let mut taken: BTreeMap<(i32, i32), bool> = BTreeMap::new();
        let mut blobs: Vec<Blob> = Vec::new();
        for k in &keys {
            if taken.contains_key(k) {
                continue;
            }
            let mut stack = vec![*k];
            taken.insert(*k, true);
            let mut pts = Vec::new();
            while let Some(c) = stack.pop() {
                pts.extend_from_slice(&cells[&c]);
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        let n = (c.0 + dx, c.1 + dy);
                        if cells.contains_key(&n) && !taken.contains_key(&n) {
                            taken.insert(n, true);
                            stack.push(n);
                        }
                    }
                }
                ops += 30;
            }
            let (lo, hi) = pts.iter().fold((v2(f32::INFINITY, f32::INFINITY), v2(f32::NEG_INFINITY, f32::NEG_INFINITY)), |(a, b), p| (v2(a.x.min(p.x), a.y.min(p.y)), v2(b.x.max(p.x), b.y.max(p.y))));
            let r = ((hi - lo).len() * 0.5).max(0.3);
            // Two echoes at least, and not something the size of a house.
            if pts.len() >= 2 && r < 4.8 {
                blobs.push(Blob { p: (lo + hi) * 0.5, r, pts });
            }
        }

        // Match blobs to tracks, nearest first.
        let mut used = vec![false; blobs.len()];
        for t in &mut self.tracks {
            let gate = 1.6 + t.v.len() * dt * 1.0 + t.r * 0.5 + if t.age < 2 { 0.8 } else { 0.0 };
            let mut best: Option<(f32, usize)> = None;
            for (i, b) in blobs.iter().enumerate() {
                let d = b.p.dist(t.p);
                if !used[i] && d < gate && best.map_or(true, |x| d < x.0) {
                    best = Some((d, i));
                }
            }
            ops += blobs.len() as u32 * 8;
            let Some((_, i)) = best else { continue };
            used[i] = true;
            let b = &blobs[i];
            let res = b.p - t.p;
            // The first scans say most about the speed.
            let gain = (0.9 / (t.age as f32 + 1.0)).max(0.25);
            t.p = t.p + res * 0.6;
            t.v = t.v + res * (gain / dt.max(0.05));
            for d in radar {
                ops += 6;
                if d.speed.abs() > 1.0 {
                    if d.p.dist(b.p) < b.r + 1.8 {
                        t.v = t.v + d.u * (0.5 * (d.speed - t.v.dot(d.u)));
                        t.doppler += 1;
                    }
                } else if t.v.dot(d.u).abs() > 2.0 && d.p.dist(b.p) < b.r + 0.6 {
                    // The radar has an echo from this very place, and it stands still.
                    t.still += 1;
                }
            }
            // A blob that changes size is mostly showing a different side of itself.
            t.r = 0.7 * t.r + 0.3 * b.r;
            if t.v.len() > 1.0 {
                let u = t.v.norm();
                let n = u.perp();
                let span = |a: V2| b.pts.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| (lo.min(p.dot(a)), hi.max(p.dot(a))));
                let (l, w) = (span(u), span(n));
                t.hl = ((l.1 - l.0) * 0.5).max(t.hl * 0.98).clamp(0.3, 5.0);
                t.hw = ((w.1 - w.0) * 0.5).max(t.hw * 0.98).clamp(0.3, 1.4);
                ops += b.pts.len() as u32 * 8;
            }
            t.age += 1;
            t.seen = tick;
            t.fast = if t.v.len() > 0.7 { t.fast + 1 } else { 0 };
            t.known |= t.convincing();
            if t.still > t.doppler + 2 {
                t.known = false;
            }
        }
        for (i, b) in blobs.iter().enumerate() {
            if !used[i] {
                self.next += 1;
                let mut t = Track { id: self.next, p: b.p, v: V2::ZERO, r: b.r, hl: b.r.min(2.5), hw: b.r.min(1.0), age: 0, seen: tick, fast: 0, doppler: 0, still: 0, known: false, born: b.p, vacated: false };
                if let Some(d) = radar.iter().find(|d| d.speed.abs() > 1.0 && d.p.dist(b.p) < b.r + 1.8) {
                    t.v = d.u * d.speed;
                    t.doppler = 1;
                }
                self.tracks.push(t);
            }
        }
        // What has not been seen for most of a second is let go.
        self.tracks.retain(|t| tick.saturating_sub(t.seen) <= if t.known { 14 } else { 5 });
        self.ops = ops;
    }

    pub fn movers(&self) -> impl Iterator<Item = &Track> {
        self.tracks.iter().filter(|t| t.moving())
    }

    /// True if a point belongs to something that is moving now.
    pub fn owns(&self, p: V2) -> bool {
        self.tracks.iter().any(|t| t.known && t.v.len() > 0.8 && t.p.dist(p) < t.r.min(4.0) + 0.6)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blob_at(p: V2) -> Vec<Echo> {
        (0..6).map(|i| Echo { p: p + v2(0.2 * (i % 3) as f32, 0.3 * (i / 3) as f32), h: 1.0, class: Class::Thing, beam: 0, src: 0 }).collect()
    }

    /// Something low far behind everything, so that low beams pass through the space in front of it.
    fn backdrop() -> Vec<Echo> {
        (0..120).map(|i| Echo { p: v2(34.0, -15.0 + 0.25 * i as f32), h: 0.5, class: Class::Thing, beam: 0, src: 0 }).collect()
    }

    #[test]
    fn a_blob_that_moves_gets_a_velocity() {
        let mut grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        for k in 0..16u32 {
            let p = v2(20.0 - 0.6 * k as f32, 4.0);
            // The first scans only show the empty road.
            let mut scan = if k < 2 { vec![] } else { blob_at(p) };
            scan.extend(backdrop());
            let tick = 1000 + k * 2;
            tr.update(&scan, &[], &pose, &grid, tick, 0.1);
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
            tr.update(&scan, &[], &pose, &grid, tick, 0.1);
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
            tr.update(&blob_at(v2(10.0, -3.0)), &[], &pose, &grid, k * 2, 0.1);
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
            tr.update(&blob_at(post), &[], &pose, &grid, k * 2, 0.1);
        }
        assert_eq!(tr.movers().count(), 0);
    }

    #[test]
    fn what_is_gone_is_let_go() {
        let mut grid = Grid::new(V2::ZERO);
        grid.take(&backdrop(), &Pose::default(), &[V2::ZERO], 998);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        tr.update(&blob_at(v2(10.0, 0.0)), &[], &pose, &grid, 1000, 0.1);
        assert_eq!(tr.tracks.len(), 1);
        for k in 1..12 {
            tr.update(&[], &[], &pose, &grid, 1000 + k * 2, 0.1);
        }
        assert!(tr.tracks.is_empty());
    }

    #[test]
    fn the_radar_settles_it_in_two_scans() {
        let mut grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        let pose = Pose::default();
        for k in 0..6u32 {
            let p = v2(24.0 - 1.2 * k as f32, 0.0);
            let mut scan = blob_at(p);
            scan.extend(backdrop());
            let tick = 1000 + k * 2;
            // The first scans only show the empty road.
            let scan = if k < 3 { backdrop() } else { scan };
            let radar = if k < 3 { vec![] } else { vec![Doppler { p, u: v2(1.0, 0.0), speed: -12.0 }] };
            tr.update(&scan, &radar, &pose, &grid, tick, 0.1);
            grid.take(&scan, &pose, &[V2::ZERO], tick);
            grid.measure();
        }
        let m: Vec<&Track> = tr.movers().collect();
        assert_eq!(m.len(), 1, "tracks {:?}", tr.tracks);
        assert!((m[0].v.x + 12.0).abs() < 1.5, "velocity {:?}", m[0].v);
    }
}
