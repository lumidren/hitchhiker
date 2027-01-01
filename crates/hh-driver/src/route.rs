//! Where to go next, with no map: search the free space the sensors have shown, pick the place
//! that makes the most progress along the destination direction, and lay a path to it that keeps
//! to the right-hand side of whatever corridor it runs through.

use crate::grid::{Grid, Ground, CELL, SIZE};
use crate::math::*;
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

/// The search works on cells twice as coarse as the grid.
const N: usize = SIZE / 2;
const STEP: f32 = CELL * 2.0;

#[derive(Clone, Debug, Default)]
pub struct Route {
    /// Points one metre apart, starting near the car.
    pub pts: Vec<V2>,
    pub goal: V2,
    /// Counted operations of the search that produced it.
    pub ops: u32,
    /// True if the search found nowhere to go.
    pub stuck: bool,
    /// The place the car is making for: the goal itself, or an open end beyond the picture.
    pub aim: V2,
    /// Reachable places at the edge of what has been seen, for showing.
    pub edges: Vec<V2>,
}

impl Route {
    /// Position at distance `s` along the route, and the heading there.
    pub fn at(&self, s: f32) -> (V2, f32) {
        if self.pts.len() < 2 {
            return (self.pts.first().copied().unwrap_or(V2::ZERO), 0.0);
        }
        let i = (s.max(0.0) as usize).min(self.pts.len() - 2);
        let t = (s - i as f32).clamp(0.0, 1.0);
        let a = self.pts[i];
        let b = self.pts[i + 1];
        (a.lerp(b, t), (b - a).angle())
    }

    pub fn len(&self) -> f32 {
        self.pts.len().saturating_sub(1) as f32
    }

    pub fn is_empty(&self) -> bool {
        self.pts.len() < 2
    }

    /// Distance along the route of the point nearest to `p`, and the signed offset of `p` from it
    /// (left positive).
    pub fn project(&self, p: V2) -> (f32, f32) {
        let mut best = (0.0f32, f32::INFINITY, 0.0f32);
        for i in 0..self.pts.len().saturating_sub(1) {
            let a = self.pts[i];
            let ab = self.pts[i + 1] - a;
            let t = ((p - a).dot(ab) / ab.len2().max(1e-6)).clamp(0.0, 1.0);
            let q = a + ab * t;
            let d = p.dist(q);
            if d < best.1 {
                best = (i as f32 + t, d, ab.cross(p - a).signum() * d);
            }
        }
        (best.0, best.2)
    }
}

impl Route {
    /// Like `project`, but looks only a few metres either side of where the last answer was.
    pub fn project_near(&self, p: V2, s_hint: f32) -> f32 {
        let n = self.pts.len().saturating_sub(1);
        if n == 0 {
            return 0.0;
        }
        let i0 = (s_hint.max(0.0) as usize).min(n - 1);
        let mut best = (s_hint, f32::INFINITY);
        for i in i0.saturating_sub(1)..(i0 + 4).min(n) {
            let a = self.pts[i];
            let ab = self.pts[i + 1] - a;
            let t = ((p - a).dot(ab) / ab.len2().max(1e-6)).clamp(0.0, 1.0);
            let d = p.dist(a + ab * t);
            if d < best.1 {
                best = (i as f32 + t, d);
            }
        }
        best.0
    }

    /// Puts what is still ahead on this route in front of a newer one that starts at `join`.
    pub fn stitch(&self, from: f32, join: f32, newer: Route) -> Route {
        let mut pts = Vec::new();
        let mut s = from.max(0.0);
        while s < join {
            pts.push(self.at(s).0);
            s += 1.0;
        }
        pts.extend(newer.pts.iter().copied());
        Route { pts: resample(&pts, 1.0), ..newer }
    }
}

/// Breadcrumbs: how often the car has passed each patch of ground on this trip. Empty at every
/// start. It is what makes a car that has tried one corner of a yard try another.
#[derive(Clone, Debug, Default)]
pub struct Crumbs {
    seen: BTreeMap<(i32, i32), u16>,
    at: Option<(i32, i32)>,
}

impl Crumbs {
    const PATCH: f32 = 5.0;

    fn key(p: V2) -> (i32, i32) {
        ((p.x / Self::PATCH).floor() as i32, (p.y / Self::PATCH).floor() as i32)
    }

    /// Notes where the car is. A patch counts once each time it is entered.
    pub fn drop_at(&mut self, p: V2) {
        let k = Self::key(p);
        if self.at != Some(k) {
            self.at = Some(k);
            if self.seen.len() < 4096 {
                *self.seen.entry(k).or_default() += 1;
            }
        }
    }

    /// Passes through the patch around a point and, at half weight, those next to it.
    pub fn around(&self, p: V2) -> f32 {
        let (x, y) = Self::key(p);
        let mut n = 0.0;
        for dy in -1..=1 {
            for dx in -1..=1 {
                if let Some(c) = self.seen.get(&(x + dx, y + dy)) {
                    n += *c as f32 * if dx == 0 && dy == 0 { 1.0 } else { 0.35 };
                }
            }
        }
        n
    }
}

/// Open ends: places at the edge of what had been seen when the car last saw them, where the way
/// went on and the car did not. When every way it can see is used up, it goes back to one of these.
#[derive(Clone, Debug, Default)]
pub struct Ends {
    pub at: Vec<V2>,
}

impl Ends {
    /// Takes in the edges found on the picture as it is now.
    pub fn update(&mut self, g: &Grid, edges: &[V2]) {
        // On the picture, what is no longer an edge has been looked into.
        self.at.retain(|e| {
            let inside = [(2.0, 0.0), (-2.0, 0.0), (0.0, 2.0), (0.0, -2.0)].iter().all(|(dx, dy)| g.cell_of(*e + v2(*dx, *dy)).is_some());
            !inside || edges.iter().any(|q| q.dist(*e) < 4.0)
        });
        for q in edges {
            if self.at.len() < 96 && !self.at.iter().any(|e| e.dist(*q) < 6.0) {
                self.at.push(*q);
            }
        }
    }
}

/// What the route search needs to know.
pub struct Ask<'a> {
    pub grid: &'a Grid,
    pub pose: Pose,
    /// Half the width the car needs beside things that stand up, margins included.
    pub half: f32,
    /// Half the width it needs beside a kerb: the wheels, not the bodywork.
    pub wheel: f32,
    /// How far the body reaches ahead of the kinematic centre.
    pub front: f32,
    /// Unit vector of the destination direction, and a point on the line the car set out along.
    pub dest: V2,
    pub line: V2,
    /// The goal chosen last time, to stop the choice from flickering.
    pub prev_goal: Option<V2>,
    /// Tightest curvature the steering can give. Zero if not known.
    pub curv_max: f32,
    /// Where the car has already been on this trip, and the ways it has seen and not taken.
    pub crumbs: &'a Crumbs,
    pub ends: &'a [V2],
}

fn coarse_of(grid: &Grid, p: V2) -> Option<(usize, usize)> {
    grid.cell_of(p).map(|(x, y)| (x / 2, y / 2))
}

fn centre(grid: &Grid, cx: usize, cy: usize) -> V2 {
    grid.centre_of(cx * 2, cy * 2) + v2(CELL * 0.5, CELL * 0.5)
}

pub fn plan(q: &Ask) -> Route {
    let g = q.grid;
    let mut ops = 0u32;
    // Cost of standing in each coarse cell. Zero means it cannot be entered. `known` marks cells
    // whose ground has been seen to be road.
    let mut cost = vec![0u16; N * N];
    let mut known = vec![false; N * N];
    for cy in 0..N {
        for cx in 0..N {
            let i0 = (cy * 2) * SIZE + cx * 2;
            let four = [i0, i0 + 1, i0 + SIZE, i0 + SIZE + 1];
            let c = four.iter().map(|i| g.clearance_cell(*i)).fold(f32::INFINITY, f32::min);
            let ct = four.iter().map(|i| g.clearance_thing_cell(*i)).fold(f32::INFINITY, f32::min);
            // Too narrow for the bodywork or the wheels, margins gone: no way. Narrower than one
            // would like: a way, but a dear one.
            if c < q.wheel - 0.1 || ct < q.half - 0.1 {
                continue;
            }
            let squeeze = c < q.wheel + 0.25 || ct < q.half + 0.25;
            // What has never been looked at is not a way. It may be the inside of a building.
            let mut road = false;
            let mut seen = false;
            for i in four {
                match g.ground_cell(i) {
                    Ground::Road => {
                        road = true;
                        seen = true;
                    }
                    Ground::Empty => seen = true,
                    _ => {}
                }
            }
            if !seen {
                continue;
            }
            // Staying well clear of things is cheaper than squeezing past them, and ground that has
            // been seen to be road is cheaper than ground a beam merely passed over.
            let tight = ((3.0 - c) / 3.0).max(0.0);
            cost[cy * N + cx] = (10.0 + 40.0 * tight * tight + if road { 0.0 } else { 25.0 } + if squeeze { 90.0 } else { 0.0 }) as u16;
            known[cy * N + cx] = road;
        }
    }
    ops += (N * N * 30) as u32;

    let fwd = V2::from_angle(q.pose.th);
    let left = fwd.perp();
    let start_p = q.pose.p + fwd * (q.front * 0.5);
    let Some((sx, sy)) = coarse_of(g, start_p) else {
        return Route { stuck: true, ops, ..Route::default() };
    };
    // The car is where it is: the cells under and just ahead of it can be left, whatever they hold.
    for dy in -2i32..=2 {
        for dx in -2i32..=2 {
            let (x, y) = (sx as i32 + dx, sy as i32 + dy);
            if x >= 0 && y >= 0 && (x as usize) < N && (y as usize) < N && cost[y as usize * N + x as usize] == 0 {
                cost[y as usize * N + x as usize] = 60;
            }
        }
    }
    // A car cannot turn on the spot. The two circles it would trace at full lock, left and right,
    // bound what it can reach directly: nothing inside them.
    let radius = if q.curv_max > 0.02 { (1.05 / q.curv_max).min(25.0) } else { 0.0 };
    let turn_l = q.pose.p + left * radius;
    let turn_r = q.pose.p - left * radius;

    // Shortest paths outwards from just ahead of the car. Not behind it: the car does not reverse.
    let mut best = vec![u32::MAX; N * N];
    let mut from = vec![u32::MAX; N * N];
    let mut heap: BinaryHeap<Reverse<(u32, u32)>> = BinaryHeap::new();
    let s = sy * N + sx;
    best[s] = 0;
    heap.push(Reverse((0, s as u32)));
    let reach = (45.0 / STEP * 10.0) as u32 * 5;
    let dirs: [(i32, i32, u32); 8] = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)];
    while let Some(Reverse((d, i))) = heap.pop() {
        let i = i as usize;
        if d > best[i] || d > reach {
            continue;
        }
        let (x, y) = ((i % N) as i32, (i / N) as i32);
        for (dx, dy, w) in dirs {
            let (nx, ny) = (x + dx, y + dy);
            if nx < 0 || ny < 0 || nx as usize >= N || ny as usize >= N {
                continue;
            }
            let j = ny as usize * N + nx as usize;
            if cost[j] == 0 {
                continue;
            }
            let c = centre(g, nx as usize, ny as usize);
            // Behind the car, close by, is not a way out.
            let rel = c - q.pose.p;
            if rel.dot(fwd) < -1.0 && rel.len() < 7.0 {
                continue;
            }
            if radius > 0.0 && (c.dist(turn_l) < radius - 0.6 || c.dist(turn_r) < radius - 0.6) {
                continue;
            }
            let nd = d + w * cost[j] as u32 / 10;
            if nd < best[j] {
                best[j] = nd;
                from[j] = i as u32;
                heap.push(Reverse((nd, j as u32)));
            }
            ops += 16;
        }
        ops += 20;
    }

    // Choose where to head. The edge of what has been seen is where the way goes on: a place in the
    // middle of a known yard leads nowhere, however well it lies towards the destination. Among
    // edges, as much progress as possible, not far off the line the car set out along, and not
    // where it has been before.
    let is_edge = |i: usize| -> bool {
        let (x, y) = (i % N, i / N);
        if x < 2 || y < 2 || x + 2 >= N || y + 2 >= N {
            // The edge of the picture is only an edge if the car has not looked beyond it before.
            let p = centre(g, x, y);
            // Only straight out over that edge: beside the place there may be a wall, and what is
            // behind a wall is not a way on.
            return [(3.2, 0.0), (-3.2, 0.0), (0.0, 3.2), (0.0, -3.2)].iter().any(|(dx, dy)| {
                let out = p + v2(*dx, *dy);
                g.cell_of(out).is_none() && !g.looked_at(out)
            });
        }
        for (dx, dy, _) in dirs {
            let (nx, ny) = ((x as i32 + dx) as usize, (y as i32 + dy) as usize);
            let i0 = (ny * 2) * SIZE + nx * 2;
            if [i0, i0 + 1, i0 + SIZE, i0 + SIZE + 1].iter().all(|k| g.ground_cell(*k) == Ground::Unknown) {
                return true;
            }
        }
        false
    };
    // How good a place is to be at, however one gets there.
    let place = |p: V2| -> f32 {
        let rel = p - q.line;
        // The far side of where it set out is the wrong way. A little of it may be needed to get round
        // a block. A lot of it leads out of the town.
        let wrong = (-35.0 - rel.dot(q.dest)).max(0.0);
        rel.dot(q.dest) - 1.5 * wrong - 0.6 * rel.cross(q.dest).abs() - (7.0 * q.crumbs.around(p)).min(60.0)
    };
    // Any way on is better than none, however far off the destination it lies.
    const EDGE: f32 = 1000.0;
    let score = |i: usize| -> f32 {
        let p = centre(g, i % N, i / N);
        let way = best[i] as f32 / 10.0 * STEP;
        let edge = if is_edge(i) { EDGE } else { 0.0 };
        let road = if known[i] { 6.0 } else { 0.0 };
        place(p) - 0.15 * (way - p.dist(start_p)).max(0.0) + edge + road
    };
    let mut goal: Option<(f32, usize)> = None;
    let mut far: Option<(u32, usize)> = None;
    for i in 0..N * N {
        let d = best[i];
        if d == u32::MAX {
            continue;
        }
        if far.map_or(true, |f| d > f.0) {
            far = Some((d, i));
        }
        let dist = centre(g, i % N, i / N).dist(start_p);
        // A goal must be some way off, or the route to it is too short to drive along.
        if dist < 8.0 || (dist < 14.0 && !is_edge(i)) {
            continue;
        }
        let sc = score(i);
        if goal.map_or(true, |b| sc > b.0) {
            goal = Some((sc, i));
        }
    }
    ops += (N * N * 24) as u32;
    // Stay with the previous goal. A car that keeps changing its mind goes nowhere, and swings the
    // wheel from side to side doing it. The goal is given up when it has been reached, when it turns
    // out not to be a way on, or when something very much better has come into view.
    if let (Some((sc, _)), Some(prev)) = (goal, q.prev_goal) {
        if let Some((px, py)) = coarse_of(g, prev) {
            let mut keep: Option<(f32, usize)> = None;
            for dy in -5i32..=5 {
                for dx in -5i32..=5 {
                    let (x, y) = (px as i32 + dx, py as i32 + dy);
                    if x < 0 || y < 0 || x as usize >= N || y as usize >= N {
                        continue;
                    }
                    let j = y as usize * N + x as usize;
                    let c = centre(g, x as usize, y as usize);
                    if best[j] == u32::MAX || c.dist(start_p) < 9.0 {
                        continue;
                    }
                    let s2 = score(j) - c.dist(prev);
                    if keep.map_or(true, |k| s2 > k.0) {
                        keep = Some((s2, j));
                    }
                }
            }
            if let Some((ks, kj)) = keep {
                if ks > sc - 40.0 {
                    goal = Some((ks + 25.0, kj));
                }
            }
        }
    }
    // An open end that has slid off the picture may be better than anything on it.
    let mut via: Option<(f32, V2)> = None;
    for e in q.ends {
        if g.cell_of(*e).is_some() {
            continue;
        }
        let mine = q.prev_goal.map_or(false, |p| p.dist(*e) < 6.0);
        let sc = place(*e) + EDGE - 0.15 * e.dist(start_p) - 5.0 + if mine { 40.0 } else { 0.0 };
        if via.map_or(true, |v| sc > v.0) {
            via = Some((sc, *e));
        }
    }
    let mut aim: Option<V2> = None;
    if let Some((ve, e)) = via {
        if goal.map_or(true, |(sc, _)| ve > sc + 3.0) {
            // Head for the place on the picture from which the rest of the way is shortest.
            let mut near: Option<(f32, usize)> = None;
            for i in 0..N * N {
                if best[i] == u32::MAX {
                    continue;
                }
                let p = centre(g, i % N, i / N);
                if p.dist(start_p) < 8.0 {
                    continue;
                }
                let total = best[i] as f32 / 10.0 * STEP + 1.6 * p.dist(e);
                if near.map_or(true, |n| total < n.0) {
                    near = Some((total, i));
                }
            }
            if let Some((_, i)) = near {
                aim = Some(e);
                goal = Some((ve, i));
            }
        }
        ops += (N * N * 8) as u32;
    }
    let target = match (goal, far) {
        (Some((_, i)), _) => i,
        (None, Some((d, i))) if d as f32 / 10.0 * STEP > 3.0 => i,
        _ => return Route { stuck: true, ops, ..Route::default() },
    };

    // Walk back from the goal to the car.
    let mut cells = vec![target];
    let mut i = target;
    while from[i] != u32::MAX && cells.len() < 400 {
        i = from[i] as usize;
        cells.push(i);
    }
    cells.reverse();
    let mut raw: Vec<V2> = vec![q.pose.p + fwd * 0.5];
    raw.extend(cells.iter().map(|c| centre(g, c % N, c / N)));
    // Smooth the staircase the cells make, then space the points one metre apart.
    for _ in 0..3 {
        let mut next = raw.clone();
        for k in 1..raw.len() - 1 {
            next[k] = (raw[k - 1] + raw[k] * 2.0 + raw[k + 1]) * 0.25;
        }
        raw = next;
    }
    let mut pts = resample(&raw, 1.0);
    ops += pts.len() as u32 * 40;

    // Keep to the right of whatever corridor this is.
    let n = pts.len();
    let mut shift = vec![0.0f32; n];
    // The right-hand normal at each point, from the path as it is before anything is moved.
    let rights: Vec<V2> = (0..n).map(|k| -(pts[(k + 1).min(n - 1)] - pts[k.saturating_sub(1)]).norm().perp()).collect();
    // Where the right-hand and left-hand edges are, and whether the right one stands up. An edge
    // counts for some way before and after it: a gap between two parked cars is not a lane.
    let raw: Vec<(f32, bool, f32)> = (0..n)
        .map(|k| {
            let (dr, upright) = g.probe_kind(pts[k], rights[k], 7.0);
            (dr, upright, g.probe(pts[k], -rights[k], 7.0))
        })
        .collect();
    ops += n as u32 * 80;
    let mut wants: Vec<Option<f32>> = vec![None; n];
    for k in 0..n {
        let near = |r: usize| k.saturating_sub(r)..(k + r + 1).min(n);
        // Only along a stretch that runs the same way: round a corner the edges are other edges.
        let along = |j: usize| rights[j].dot(rights[k]) > 0.96;
        let (mut dr, mut upright) = (7.0f32, false);
        for j in near(9).filter(|j| along(*j)) {
            if raw[j].0 < dr {
                (dr, upright) = (raw[j].0, raw[j].1);
            }
        }
        let dl = near(4).filter(|j| along(*j)).map(|j| raw[j].2).fold(7.0f32, f32::min);
        let want = if upright { q.half + 0.75 } else { q.wheel + 0.8 };
        wants[k] = if dr < 7.0 && dl < 7.0 {
            Some(if dr + dl >= 4.0 * q.half + 1.0 {
                // Room for two: take the right-hand half.
                dr - want
            } else {
                // Room for one: take the middle.
                (raw[k].0.min(7.0) - dl) * 0.5
            })
        } else if dr < 7.0 {
            Some((dr - want).max(-1.0))
        } else {
            None
        };
    }
    // Across an opening there is no edge to go by. Carry the line across from one side to the other.
    let mut last: Option<usize> = None;
    for k in 0..n {
        if let Some(w) = wants[k] {
            shift[k] = w;
            if let Some(l) = last {
                for j in l + 1..k {
                    let t = (j - l) as f32 / (k - l) as f32;
                    // Only as far as the line means anything there: a turn starts it afresh.
                    shift[j] = if rights[l].dot(rights[k]) > 0.96 { shift[l] * (1.0 - t) + w * t } else { shift[l] * (1.0 - 2.0 * t).max(0.0) + w * (2.0 * t - 1.0).max(0.0) };
                }
            } else {
                for j in 0..k {
                    shift[j] = w * (1.0 - (k - j) as f32 / 8.0).max(0.0);
                }
            }
            last = Some(k);
        }
    }
    if let Some(l) = last {
        for j in l + 1..n {
            shift[j] = shift[l] * (1.0 - (j - l) as f32 / 8.0).max(0.0);
        }
    }
    // A sideways move takes room: smooth it along the route.
    for _ in 0..2 {
        let old = shift.clone();
        for k in 0..n {
            let lo = k.saturating_sub(3);
            let hi = (k + 3).min(n - 1);
            shift[k] = old[lo..=hi].iter().sum::<f32>() / (hi - lo + 1) as f32;
        }
    }
    for k in 0..n {
        // Leave the first metres alone: the car is already there.
        let ease = ((k as f32 - 2.0) / 5.0).clamp(0.0, 1.0);
        pts[k] = pts[k] + rights[k] * (shift[k] * ease);
    }
    let pts = resample(&pts, 1.0);
    let goal = *pts.last().unwrap_or(&q.pose.p);
    let edges = (0..N * N).filter(|i| best[*i] != u32::MAX && is_edge(*i)).map(|i| centre(g, i % N, i / N)).collect();
    let aim = aim.unwrap_or(centre(g, target % N, target / N));
    Route { pts, goal, ops, stuck: false, aim, edges }
}

/// Points at equal spacing along a polyline.
pub fn resample(pts: &[V2], step: f32) -> Vec<V2> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    let mut carry = 0.0;
    for w in pts.windows(2) {
        let d = w[1] - w[0];
        let len = d.len();
        if len < 1e-6 {
            continue;
        }
        let mut s = step - carry;
        while s <= len {
            out.push(w[0] + d * (s / len));
            s += step;
        }
        carry = len - (s - step);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sense::{Class, Echo};

    fn wall(g: &mut Grid, a: V2, b: V2) {
        let n = (a.dist(b) / 0.2) as usize;
        let pts: Vec<Echo> = (0..=n).map(|k| Echo { p: a.lerp(b, k as f32 / n as f32), h: 1.5, class: Class::Thing, beam: 0, src: 0 }).collect();
        // Each wall point is seen from just in front of it, so that no ray runs along the wall.
        for e in &pts {
            let eye = e.p + (b - a).norm().perp() * 0.9;
            let eye = if eye.len() < e.p.len() { eye } else { e.p - (b - a).norm().perp() * 0.9 };
            for t in 1..4 {
                g.take(std::slice::from_ref(e), &Pose::default(), &[eye], t);
            }
        }
    }

    fn open(g: &mut Grid, x0: f32, x1: f32, y0: f32, y1: f32) {
        let mut pts = Vec::new();
        let mut x = x0;
        while x <= x1 {
            let mut y = y0;
            while y <= y1 {
                pts.push(Echo { p: v2(x, y), h: 0.0, class: Class::Road, beam: 0, src: 0 });
                y += 0.4;
            }
            x += 0.4;
        }
        g.take(&pts, &Pose::default(), &[V2::ZERO], 1);
    }

    #[test]
    fn follows_a_corridor_on_its_right_side() {
        let mut g = Grid::new(V2::ZERO);
        open(&mut g, -5.0, 34.0, -4.0, 4.0);
        wall(&mut g, v2(-6.0, 4.4), v2(34.0, 4.4));
        wall(&mut g, v2(-6.0, -4.4), v2(34.0, -4.4));
        g.measure();
        let r = plan(&Ask { grid: &g, pose: Pose::default(), half: 1.0, wheel: 1.0, front: 3.5, dest: v2(1.0, 0.0), line: V2::ZERO, prev_goal: None, curv_max: 0.0, crumbs: &Crumbs::default(), ends: &[] });
        assert!(!r.stuck && r.len() > 15.0, "route {} m", r.len());
        // Well along the corridor the route runs in the right-hand half, clear of the wall.
        let (p, h) = r.at(18.0);
        assert!(p.y < -1.0 && p.y > -3.2, "route at {p:?}: {:?}", r.pts);
        assert!(h.abs() < 0.2);
    }

    #[test]
    fn turns_where_the_destination_is() {
        // A T-junction: the corridor ends in a wall and opens to both sides. Destination is to the left.
        let mut g = Grid::new(V2::ZERO);
        open(&mut g, -5.0, 20.0, -4.0, 4.0);
        open(&mut g, 12.0, 20.0, -30.0, 30.0);
        wall(&mut g, v2(-6.0, 4.4), v2(11.6, 4.4));
        wall(&mut g, v2(-6.0, -4.4), v2(11.6, -4.4));
        wall(&mut g, v2(11.6, 4.4), v2(11.6, 32.0));
        wall(&mut g, v2(11.6, -4.4), v2(11.6, -32.0));
        wall(&mut g, v2(20.4, -32.0), v2(20.4, 32.0));
        g.measure();
        let ask = |dest: V2| plan(&Ask { grid: &g, pose: Pose::default(), half: 1.0, wheel: 1.0, front: 3.5, dest, line: V2::ZERO, prev_goal: None, curv_max: 0.0, crumbs: &Crumbs::default(), ends: &[] });
        let left = ask(v2(0.0, 1.0));
        assert!(left.goal.y > 12.0, "goal {:?}", left.goal);
        let right = ask(v2(0.0, -1.0));
        assert!(right.goal.y < -12.0, "goal {:?}", right.goal);
    }

    #[test]
    fn boxed_in_is_stuck() {
        let mut g = Grid::new(V2::ZERO);
        open(&mut g, -3.0, 6.0, -3.0, 3.0);
        wall(&mut g, v2(-4.0, 3.4), v2(7.0, 3.4));
        wall(&mut g, v2(-4.0, -3.4), v2(7.0, -3.4));
        wall(&mut g, v2(7.0, -3.4), v2(7.0, 3.4));
        wall(&mut g, v2(-4.0, -3.4), v2(-4.0, 3.4));
        g.measure();
        let r = plan(&Ask { grid: &g, pose: Pose::default(), half: 1.0, wheel: 1.0, front: 3.5, dest: v2(1.0, 0.0), line: V2::ZERO, prev_goal: None, curv_max: 0.0, crumbs: &Crumbs::default(), ends: &[] });
        assert!(r.stuck || r.len() < 6.0);
    }

    #[test]
    fn it_leaves_a_yard_by_its_gate_even_if_that_is_the_wrong_way() {
        // Walls all round, one gap to the left. The destination is to the right.
        let mut g = Grid::new(V2::ZERO);
        open(&mut g, -14.0, 14.0, -12.0, 12.0);
        // A view through the gate: a strip of road beyond it.
        open(&mut g, -22.0, -14.0, -2.5, 2.5);
        for (a, b) in [(v2(-14.4, 12.4), v2(14.4, 12.4)), (v2(-14.4, -12.4), v2(14.4, -12.4)), (v2(14.4, -12.4), v2(14.4, 12.4)), (v2(-14.4, -12.4), v2(-14.4, -4.0)), (v2(-14.4, 4.0), v2(-14.4, 12.4))] {
            wall(&mut g, a, b);
        }
        g.measure();
        let r = plan(&Ask { grid: &g, pose: Pose { p: v2(0.0, 0.0), th: 1.57 }, half: 1.0, wheel: 1.0, front: 3.0, dest: v2(1.0, 0.0), line: V2::ZERO, prev_goal: None, curv_max: 0.0, crumbs: &Crumbs::default(), ends: &[] });
        assert!(!r.stuck && r.goal.x < -12.0, "goal {:?}", r.goal);
    }

    #[test]
    fn an_open_end_off_the_picture_is_remembered_and_gone_back_to() {
        // A closed yard with nothing left to see on the picture.
        let mut g = Grid::new(V2::ZERO);
        open(&mut g, -14.0, 14.0, -12.0, 12.0);
        for (a, b) in [(v2(-14.4, 12.4), v2(14.4, 12.4)), (v2(-14.4, -12.4), v2(14.4, -12.4)), (v2(14.4, -12.4), v2(14.4, 12.4)), (v2(-14.4, -12.4), v2(-14.4, 12.4))] {
            wall(&mut g, a, b);
        }
        g.measure();
        let ask = |ends: &[V2]| plan(&Ask { grid: &g, pose: Pose { p: V2::ZERO, th: 0.0 }, half: 1.0, wheel: 1.0, front: 3.0, dest: v2(1.0, 0.0), line: V2::ZERO, prev_goal: None, curv_max: 0.0, crumbs: &Crumbs::default(), ends });
        assert!(ask(&[]).goal.x > 0.0);
        let back = ask(&[v2(-10.0, 60.0)]);
        assert!(back.goal.y > 6.0 && back.goal.x < 4.0, "goal {:?}", back.goal);
        // An end that is on the picture and no longer an edge is dropped. One off it is kept.
        let mut ends = Ends { at: vec![v2(2.0, 2.0), v2(-10.0, 60.0)] };
        ends.update(&g, &[]);
        assert_eq!(ends.at, vec![v2(-10.0, 60.0)]);
    }

    #[test]
    fn crumbs_count_passes_not_time() {
        let mut c = Crumbs::default();
        for _ in 0..100 {
            c.drop_at(v2(1.0, 1.0));
        }
        assert_eq!(c.around(v2(1.0, 1.0)), 1.0);
        c.drop_at(v2(8.0, 1.0));
        c.drop_at(v2(1.0, 1.0));
        assert!((c.around(v2(1.0, 1.0)) - 2.35).abs() < 1e-3);
        assert_eq!(c.around(v2(60.0, 60.0)), 0.0);
    }

    #[test]
    fn resample_spaces_points_evenly() {
        let r = resample(&[v2(0.0, 0.0), v2(3.5, 0.0), v2(3.5, 2.0)], 1.0);
        for w in r.windows(2) {
            assert!((w[0].dist(w[1]) - 1.0).abs() < 0.3);
        }
        assert!(r.len() >= 5);
    }
}
