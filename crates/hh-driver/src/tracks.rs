//! Things that move. Echoes that stand up where a low beam found nothing a moment ago are grouped
//! into blobs, and blobs are followed from scan to scan to get a velocity. Where the radar covers
//! them, its range rate says at once whether a blob moves.
//!
//! No blob is ever told what it is. Size and speed are all there is to go on.

use crate::belief;
use crate::grid::{Grid, Ground};
use crate::math::*;
use crate::sense::{Class, Echo};
use std::collections::{BTreeMap, BTreeSet};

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
    /// Scans in which the radar saw something standing still where this was supposed to be moving,
    /// and nothing that moves.
    pub still: u32,
    /// Scans in which the way it came from was empty behind it, and in which something stood there.
    pub trail_empty: u32,
    pub trail_full: u32,
    /// The same further back than any car is long.
    pub far_empty: u32,
    pub far_full: u32,
    /// Scans in which it moved into what had long been solid.
    pub leads: u32,
    /// How far off the prediction it turns up, metres, smoothed.
    pub jitter: f32,
    /// Logarithm of the odds that this is a road user, as last weighed.
    pub score: f32,
    /// The way it was last seen going, and for how many scans it has been standing since.
    pub dir: V2,
    pub rest: u32,
    /// Once believed to be a road user, it stays one, also while it waits.
    pub known: bool,
    /// Where it was first seen, and whether that place has been seen empty since.
    pub born: V2,
    vacated: bool,
}

impl Track {
    /// What is known about this track that may tell a road user from the rest.
    pub fn features(&self, top: f32, from: V2) -> [f32; FEATURES] {
        let age = self.age as f32;
        let gone = self.p.dist(self.born);
        let v = self.v.len();
        let share = |a: u32, b: u32| (a as f32 - b as f32) / (a + b + 2) as f32;
        [
            1.0,
            (age / 10.0).min(3.0),
            (1.0 + gone).ln(),
            (gone / (age * 0.1 * v + 0.3)).min(1.2),
            share(self.trail_empty, self.trail_full),
            share(self.far_empty, self.far_full),
            self.doppler as f32 / (age + 2.0),
            (self.doppler as f32 / 5.0).min(1.0),
            self.still as f32 / (age + 2.0),
            self.vacated as u8 as f32,
            self.leads as f32 / (age + 2.0),
            (v / top - 1.0).clamp(0.0, 2.0),
            (self.r / 5.0).min(1.0),
            self.hw / 1.4,
            (self.p.dist(from) / 40.0).min(1.2),
            (v / top).min(1.5),
            self.jitter.min(2.0),
        ]
    }

    /// Weighs all that is known about it. A wrong belief does not last, and a right one is not lost to
    /// one bad scan: it takes more to drop a belief than not to take it up.
    fn weigh(&mut self, top: f32, from: V2) {
        if self.v.len() < 0.7 || self.age < 2 {
            return;
        }
        self.score = belief::score(&self.features(top, from));
        if self.score > BELIEVE {
            self.known = true;
        } else if self.score < DOUBT {
            self.known = false;
        }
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
    /// The speed limit, if one was told. Nobody drives much faster.
    pub top: f32,
}

/// More than the length of a car, metres.
const BEHIND: f32 = 5.0;

/// How many numbers the verdict on a track rests on.
pub const FEATURES: usize = 17;

/// Odds, as logarithms, at which something is taken for a road user and at which no longer.
const BELIEVE: f32 = 0.5;
const DOUBT: f32 = -1.5;

struct Blob {
    p: V2,
    r: f32,
    pts: Vec<V2>,
    /// Known from the radar alone.
    soft: bool,
}

impl Tracker {
    /// Takes in one scan. Call before the scan is added to the grid, so that the grid still shows
    /// what the ground looked like a moment ago. `dt` is the time since the previous scan.
    pub fn update(&mut self, echoes: &[Echo], radar: &[Doppler], pose: &Pose, grid: &Grid, tick: u32, dt: f32) {
        let top = if self.top > 0.0 { self.top } else { 14.0 };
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
            // Far off, few beams reach the road, and there is no telling what was empty before. A radar
            // echo that moves says so by itself.
            let vouched = !fresh && !followed && grid.ground(p) != Ground::Blocked && radar.iter().any(|d| d.speed.abs() > 1.5 && d.p.dist(p) < 2.0);
            ops += 10 + self.tracks.len() as u32 * 4 + radar.len() as u32 * 2;
            if fresh || followed || vouched {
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
                blobs.push(Blob { p: (lo + hi) * 0.5, r, pts, soft: false });
            }
        }
        // What only the radar sees. It knows the speed well and the direction badly.
        for d in radar.iter().filter(|d| d.speed.abs() > 1.5 && grid.ground(d.p) != Ground::Blocked) {
            ops += blobs.len() as u32 * 4;
            if !blobs.iter().any(|b| b.p.dist(d.p) < b.r + 2.5) {
                blobs.push(Blob { p: d.p, r: 0.9, pts: vec![d.p], soft: true });
            }
        }

        // Where anything stands in this scan, to look at what a track leaves behind.
        let spot = |p: V2| ((p.x / 0.6).floor() as i32, (p.y / 0.6).floor() as i32);
        let stands: BTreeSet<(i32, i32)> = echoes.iter().filter(|e| e.class == Class::Thing && e.p.len() < 50.0).map(|e| spot(pose.outward(e.p))).collect();
        ops += echoes.len() as u32;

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
            let (trust, gain) = if b.soft { (0.3, gain * 0.1) } else { (0.6, gain) };
            t.p = t.p + res * trust;
            t.v = t.v + res * (gain / dt.max(0.05));
            // One vote a scan. Next to a moving car there is often a wall that echoes too, several
            // times over, so standing echoes only count when nothing there moves.
            let (mut moves, mut rests) = (false, false);
            for d in radar {
                ops += 6;
                if d.speed.abs() > 1.0 {
                    if d.p.dist(b.p) < b.r + 1.8 {
                        t.v = t.v + d.u * (0.5 * (d.speed - t.v.dot(d.u)));
                        moves = true;
                    }
                } else if t.v.dot(d.u).abs() > 2.0 && d.p.dist(b.p) < b.r.min(1.5) + 0.4 {
                    rests = true;
                }
            }
            t.doppler += moves as u32;
            t.still += (rests && !moves) as u32;
            // Look back along the way it came.
            let way = t.p - t.born;
            if way.len() > t.r + 2.2 {
                let (x, y) = spot(t.p - way.norm() * (t.r + 1.6));
                let full = (-1..=1).any(|i| (-1..=1).any(|j| stands.contains(&(x + i, y + j))));
                t.trail_full += full as u32;
                t.trail_empty += !full as u32;
                if way.len() > t.r + BEHIND + 0.6 {
                    let (x, y) = spot(t.p - way.norm() * (t.r + BEHIND));
                    let full = (-1..=1).any(|i| (-1..=1).any(|j| stands.contains(&(x + i, y + j))));
                    t.far_full += full as u32;
                    t.far_empty += !full as u32;
                }
                ops += 30;
            }
            t.jitter += 0.2 * (res.len() - t.jitter);
            // A blob that changes size is mostly showing a different side of itself.
            t.r = 0.7 * t.r + 0.3 * b.r;
            if t.v.len() > 1.0 {
                let u = t.v.norm();
                t.dir = u;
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
            let front = t.p + t.v.norm() * (t.r.min(2.5) + 0.4);
            t.leads += (grid.ground(front) == Ground::Blocked && grid.last_low(front) + 40 < tick) as u32;
            t.weigh(top, pose.p);
            ops += belief::OPS;
            // What has stood for two seconds is in the grid by now, as an obstacle like any other.
            t.rest = if t.v.len() < 0.5 { t.rest + 1 } else { 0 };
            if t.rest > 20 {
                t.known = false;
                (t.doppler, t.still, t.trail_empty, t.trail_full, t.score) = (0, 0, 0, 0, 0.0);
                (t.born, t.vacated) = (t.p, false);
            }
        }
        for (i, b) in blobs.iter().enumerate() {
            if !used[i] {
                self.next += 1;
                let mut t = Track { id: self.next, p: b.p, v: V2::ZERO, r: b.r, hl: b.r.min(2.5), hw: b.r.min(1.0), age: 0, seen: tick, fast: 0, doppler: 0, still: 0, trail_empty: 0, trail_full: 0, far_empty: 0, far_full: 0, leads: 0, jitter: 0.5, score: 0.0, dir: V2::ZERO, rest: 0, known: false, born: b.p, vacated: false };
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

    /// Every road user being followed, also those that stand and wait.
    pub fn users(&self) -> impl Iterator<Item = &Track> {
        self.tracks.iter().filter(|t| t.known && t.v.len() < 30.0)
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

    /// The place where it was first seen stays out of sight of every low beam, as it does behind
    /// another car. What gives it away is that nothing stands behind it.
    #[test]
    fn a_mover_is_believed_without_a_look_at_where_it_started() {
        let grid = {
            let mut g = Grid::new(V2::ZERO);
            g.take(&backdrop(), &Pose::default(), &[V2::ZERO], 998);
            g.measure();
            g
        };
        let mut tr = Tracker::default();
        for k in 0..16u32 {
            // The grid is never told anything new.
            tr.update(&blob_at(v2(24.0 - 0.7 * k as f32, 3.0)), &[], &Pose::default(), &grid, 1000 + k * 2, 0.1);
        }
        assert_eq!(tr.movers().count(), 1, "{:?}", tr.tracks);
    }

    /// Too far off for any beam to have shown the road there, and seen by the radar alone.
    #[test]
    fn a_far_car_is_believed_on_the_word_of_the_radar() {
        let grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        for k in 0..5u32 {
            let p = v2(44.0 - 1.0 * k as f32, if k % 2 == 0 { 0.8 } else { -0.8 });
            tr.update(&[], &[Doppler { p, u: v2(1.0, 0.0), speed: -10.0 }], &Pose::default(), &grid, 1000 + k * 2, 0.1);
        }
        let m: Vec<&Track> = tr.movers().collect();
        assert_eq!(m.len(), 1, "{:?}", tr.tracks);
        assert!((m[0].v.x + 10.0).abs() < 1.0 && m[0].v.y.abs() < 1.5, "{:?}", m[0].v);
    }

    /// False radar echoes come from anywhere, at any speed.
    #[test]
    fn scattered_radar_echoes_are_not_a_road_user() {
        let grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        for k in 0..40u32 {
            let a = k as f32 * 2.4;
            let u = V2::from_angle(a);
            tr.update(&[], &[Doppler { p: u * (5.0 + (k * 7 % 30) as f32), u, speed: 3.0 + (k % 9) as f32 }], &Pose::default(), &grid, 1000 + k * 2, 0.1);
            assert_eq!(tr.movers().count(), 0, "scan {k}: {:?}", tr.tracks);
        }
    }

    /// A wall beside a moving car echoes more often than the car does. That is no reason to doubt it.
    #[test]
    fn a_wall_next_to_it_does_not_outvote_a_moving_car() {
        let mut grid = Grid::new(V2::ZERO);
        let mut tr = Tracker::default();
        for k in 0..12u32 {
            let p = v2(24.0 - 1.0 * k as f32, 0.0);
            let mut scan = if k < 2 { vec![] } else { blob_at(p) };
            scan.extend(backdrop());
            let wall = |y: f32| Doppler { p: p + v2(0.3, y), u: v2(1.0, 0.0), speed: 0.1 };
            let mut radar = vec![wall(0.8), wall(1.0), wall(1.2), wall(-0.9)];
            radar.push(Doppler { p, u: v2(1.0, 0.0), speed: -10.0 });
            tr.update(&scan, &radar, &Pose::default(), &grid, 1000 + k * 2, 0.1);
            grid.take(&scan, &Pose::default(), &[V2::ZERO], 1000 + k * 2);
            grid.measure();
        }
        assert_eq!(tr.movers().count(), 1, "{:?}", tr.tracks);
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
