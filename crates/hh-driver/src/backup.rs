//! Backing out. When the way ahead is closed and waiting will not open it, the car reverses a few
//! metres, slowly, over ground it has seen, to a place it can drive on from.

use crate::futures::Outline;
use crate::grid::{Grid, Ground, Near};
use crate::math::*;

/// Speed to back up at, m/s.
pub const SPEED: f32 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    /// Curvature to hold on the way back.
    pub curv: f32,
    /// How far to go.
    pub dist: f32,
    /// How much further along the wanted direction the car can then drive, metres.
    pub gain: f32,
}

/// Room around the whole outline at a pose: to anything blocked, and to what stands up.
fn room(grid: &Grid, pose: &Pose, x0: f32, x1: f32) -> (f32, f32) {
    let n = (((x1 - x0) / 1.0).ceil() as usize).max(1);
    let dir = V2::from_angle(pose.th);
    let mut any = f32::INFINITY;
    let mut thing = f32::INFINITY;
    for i in 0..=n {
        let p = pose.p + dir * (x0 + (x1 - x0) * i as f32 / n as f32);
        any = any.min(grid.clearance(p));
        thing = thing.min(grid.clearance_thing(p));
    }
    (any, thing)
}

fn step(pose: &Pose, curv: f32, ds: f32) -> Pose {
    let th = pose.th + curv * ds;
    Pose { p: pose.p + V2::from_angle(pose.th + 0.5 * curv * ds) * ds, th: wrap(th) }
}

const CORNER: f32 = 0.3;

/// How good a pose is to drive on from: how far the best forward arc gets, and how much of that is
/// progress along `toward`.
fn ahead(grid: &Grid, body: &Outline, pose: &Pose, curv_max: f32, toward: V2) -> f32 {
    let mut best = 0.0f32;
    for k in [-1.0f32, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0] {
        let mut q = *pose;
        let mut s = 0.0;
        while s < 14.0 {
            let next = step(&q, k * curv_max, 0.5);
            let (any, thing) = room(grid, &next, 0.0, body.front);
            if any < body.wheel + CORNER || thing < body.half + CORNER {
                break;
            }
            q = next;
            s += 0.5;
        }
        // Where the car has got to, and which way it then points.
        let far = (q.p - pose.p).dot(toward) + 3.0 * V2::from_angle(q.th).dot(toward);
        best = best.max(s + 0.4 * far);
    }
    best
}

/// How far back the way is still open along an arc, looking at most `far` metres, going by the
/// exact points close by.
pub fn open(near: &Near, pose: &Pose, body: &Outline, curv: f32, far: f32) -> f32 {
    let mut q = *pose;
    // It may be standing close to something already. Then it must not get any closer.
    let need = 0.25f32.min(near.gaps(pose, body.front, body.rear, body.half, body.wheel).0 - 0.03);
    let mut s = 0.0;
    while s < far {
        q = step(&q, curv, -0.25);
        if near.gaps(&q, body.front, body.rear, body.half, body.wheel).0 < need {
            return s;
        }
        s += 0.25;
    }
    f32::INFINITY
}

/// Looks for a way back that opens a way forward. `toward` is the direction the car wants to make
/// progress in, `busy` the places of things that move.
pub fn plan(grid: &Grid, near: &Near, pose: &Pose, body: &Outline, curv_max: f32, toward: V2, busy: &[V2]) -> Option<Plan> {
    if busy.iter().any(|p| p.dist(pose.p) < 9.0 && pose.inward(*p).x < 1.0) {
        // Something is moving behind or beside the car. Not now.
        return None;
    }
    let here = ahead(grid, body, pose, curv_max, toward);
    let (any0, thing0) = room(grid, pose, body.rear, body.front);
    let need_any = (body.wheel + CORNER).min(any0 - 0.05).max(0.0);
    let need_thing = (body.half + CORNER).min(thing0 - 0.05).max(0.0);
    let mut best: Option<Plan> = None;
    for k in [0.0f32, 0.5, -0.5, 1.0, -1.0] {
        let curv = k * curv_max;
        let mut q = *pose;
        let mut s = 0.0f32;
        while s < 8.0 {
            q = step(&q, curv, -0.25);
            s += 0.25;
            let (any, thing) = room(grid, &q, body.rear, body.front);
            if any < need_any || thing < need_thing {
                // The squares say no. Ask the points themselves.
                let (t, k) = near.gaps(&q, body.front, body.rear, body.half, body.wheel);
                if near.is_empty() || t < 0.25 || k < 0.12 {
                    break;
                }
            }
            // Only over ground that has been looked at.
            let tail = q.outward(v2(body.rear - 0.3, 0.0));
            if grid.ground(tail) == Ground::Unknown {
                break;
            }
            if s >= 1.0 && (s * 4.0).round() as i32 % 4 == 0 {
                let gain = ahead(grid, body, &q, curv_max, toward) - here - 0.4 * s;
                if gain > 1.0 && best.map_or(true, |b| gain > b.gain) {
                    best = Some(Plan { curv, dist: s, gain });
                }
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sense::{Class, Echo};

    fn body() -> Outline {
        Outline { front: 3.5, rear: -1.0, half: 1.0, wheel: 0.9 }
    }

    fn yard(walls: &[(V2, V2)]) -> Grid {
        let mut g = Grid::new(V2::ZERO);
        let mut pts = Vec::new();
        for i in -60..60 {
            for j in -60..60 {
                pts.push(Echo { p: v2(i as f32 * 0.39, j as f32 * 0.39), h: 0.0, class: Class::Road, beam: 0, src: 0 });
            }
        }
        g.take(&pts, &Pose::default(), &[V2::ZERO], 1);
        for (a, b) in walls {
            let n = (a.dist(*b) / 0.2) as usize;
            let line: Vec<Echo> = (0..=n).map(|k| Echo { p: a.lerp(*b, k as f32 / n as f32), h: 1.0, class: Class::Thing, beam: 0, src: 0 }).collect();
            for e in &line {
                for t in 2..5 {
                    g.take(std::slice::from_ref(e), &Pose::default(), &[e.p], t);
                }
            }
        }
        g.measure();
        g
    }

    #[test]
    fn nose_against_a_wall_it_backs_off() {
        let g = yard(&[(v2(4.6, -9.0), v2(4.6, 9.0))]);
        let p = plan(&g, &Near::default(), &Pose::default(), &body(), 0.18, v2(0.0, 1.0), &[]).expect("a way back");
        assert!(p.dist >= 1.0 && p.dist <= 8.0, "{p:?}");
    }

    #[test]
    fn with_a_clear_road_ahead_it_does_not() {
        let g = yard(&[]);
        assert_eq!(plan(&g, &Near::default(), &Pose::default(), &body(), 0.18, v2(1.0, 0.0), &[]), None);
    }

    #[test]
    fn it_does_not_back_into_anything() {
        // A wall ahead and a wall two metres behind the tail.
        let g = yard(&[(v2(4.6, -9.0), v2(4.6, 9.0)), (v2(-3.2, -9.0), v2(-3.2, 9.0))]);
        if let Some(p) = plan(&g, &Near::default(), &Pose::default(), &body(), 0.18, v2(0.0, 1.0), &[]) {
            assert!(p.dist < 2.0, "{p:?}");
        }
        // Someone is walking behind the car.
        let g = yard(&[(v2(4.6, -9.0), v2(4.6, 9.0))]);
        assert_eq!(plan(&g, &Near::default(), &Pose::default(), &body(), 0.18, v2(0.0, 1.0), &[v2(-4.0, 1.0)]), None);
    }
}
