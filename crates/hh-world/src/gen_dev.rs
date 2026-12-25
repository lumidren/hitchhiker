//! The development town generator: a perturbed street grid.
//!
//! Streets run north-south and east-west at uneven spacing. Each block carries a pavement and a
//! ring of buildings with gaps. One block is the walled yard. This generator is the only one the
//! driver is developed against. The sealed test uses a different one.

use crate::geom::{v2, Obb, V2};
use crate::rng::{mix, Rng};
use crate::town::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DevOpts {
    /// Share of parking slots that hold a vehicle, 0 to 1. Zero also removes the parking strips.
    pub parked: f64,
}

const PARK_W: f64 = 2.3;
const EXT: f64 = 30.0;

struct Streets {
    xs: Vec<f64>,
    ys: Vec<f64>,
    hw_w: Vec<f64>,
    hw_e: Vec<f64>,
    hw_s: Vec<f64>,
    hw_n: Vec<f64>,
}

fn bezier(p0: V2, d0: V2, p3: V2, d3: V2, n: usize) -> Vec<V2> {
    let reach = p0.dist(p3) * 0.45;
    let p1 = p0 + d0 * reach;
    let p2 = p3 - d3 * reach;
    (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let a = (1.0 - t).powi(3);
            let b = 3.0 * (1.0 - t).powi(2) * t;
            let c = 3.0 * (1.0 - t) * t * t;
            let d = t.powi(3);
            p0 * a + p1 * b + p2 * c + p3 * d
        })
        .collect()
}

fn row(rng: &mut Rng, solids: &mut Vec<Solid>, from: V2, to: V2, depth: f64, inward: V2) {
    let along = (to - from).norm();
    let total = from.dist(to);
    let mut at = 0.0;
    // An open corner now and then: the junction can be seen across.
    if rng.chance(0.25) {
        at += rng.range(7.0, 13.0);
    }
    while total - at > 6.0 {
        if rng.chance(0.3) {
            at += rng.range(2.0, 6.0);
        }
        let w = rng.range(9.0, 24.0).min(total - at);
        if w < 5.0 {
            break;
        }
        let d = depth * rng.range(0.75, 1.0);
        let a = from + along * at;
        let b = from + along * (at + w);
        let mid = (a + b) * 0.5 + inward * (d * 0.5);
        let obb = Obb::new(mid, w * 0.5, d * 0.5, along.angle());
        solids.push(solid_box(obb, 0.0, rng.range(5.0, 16.0), Kind::Building));
        at += w;
    }
}

fn buildings(rng: &mut Rng, solids: &mut Vec<Solid>, x0: f64, y0: f64, x1: f64, y1: f64, sw: f64) {
    let (ix0, iy0, ix1, iy1) = (x0 + sw, y0 + sw, x1 - sw, y1 - sw);
    let w = ix1 - ix0;
    let h = iy1 - iy0;
    if w < 6.0 || h < 6.0 {
        return;
    }
    let depth = rng.range(9.0, 14.0).min(w.min(h) * 0.5 - 0.5);
    if depth < 4.0 {
        let obb = Obb::new(v2((ix0 + ix1) * 0.5, (iy0 + iy1) * 0.5), w * 0.5, h * 0.5, 0.0);
        solids.push(solid_box(obb, 0.0, rng.range(5.0, 12.0), Kind::Building));
        return;
    }
    // South and north rows run the whole width. West and east rows fit between them.
    row(rng, solids, v2(ix0, iy0), v2(ix1, iy0), depth, v2(0.0, 1.0));
    row(rng, solids, v2(ix1, iy1), v2(ix0, iy1), depth, v2(0.0, -1.0));
    let gap = 1.0;
    if h - 2.0 * depth - 2.0 * gap > 6.0 {
        row(rng, solids, v2(ix0, iy1 - depth - gap), v2(ix0, iy0 + depth + gap), depth, v2(1.0, 0.0));
        row(rng, solids, v2(ix1, iy0 + depth + gap), v2(ix1, iy1 - depth - gap), depth, v2(-1.0, 0.0));
    }
}

/// Builds the yard inside a block. Returns the yard and pushes its walls, posts and pavement.
fn yard(rng: &mut Rng, solids: &mut Vec<Solid>, x0: f64, y0: f64, x1: f64, y1: f64, sw: f64) -> Yard {
    let t = sw + 0.5;
    let wall = 0.3;
    let gate_w = 9.0;
    let side = rng.below(4);
    // Inner faces of the walls.
    let (ax, ay, bx, by) = (x0 + t + wall, y0 + t + wall, x1 - t - wall, y1 - t - wall);
    let area = Obb::new(v2((ax + bx) * 0.5, (ay + by) * 0.5), (bx - ax) * 0.5, (by - ay) * 0.5, 0.0);
    // Each side: start corner, end corner (outer face line of the wall), outward normal.
    let sides = [
        (v2(x0 + t, y0 + t), v2(x1 - t, y0 + t), v2(0.0, -1.0)), // south
        (v2(x1 - t, y0 + t), v2(x1 - t, y1 - t), v2(1.0, 0.0)),  // east
        (v2(x1 - t, y1 - t), v2(x0 + t, y1 - t), v2(0.0, 1.0)),  // north
        (v2(x0 + t, y1 - t), v2(x0 + t, y0 + t), v2(-1.0, 0.0)), // west
    ];
    let mut gate = V2::ZERO;
    let mut gate_dir = 0.0;
    for (k, (a, b, out)) in sides.iter().enumerate() {
        let along = (*b - *a).norm();
        let len = a.dist(*b);
        let inner = *out * -1.0;
        // The wall sits just inside the line, the pavement strip just outside.
        let wall_line = |p: V2, q: V2, solids: &mut Vec<Solid>| {
            let mid = (p + q) * 0.5 + inner * (wall * 0.5);
            solids.push(solid_box(Obb::new(mid, p.dist(q) * 0.5 + wall * 0.5, wall * 0.5, along.angle()), 0.0, 2.4, Kind::Wall));
        };
        let strip = |p: V2, q: V2, solids: &mut Vec<Solid>| {
            let mid = (p + q) * 0.5 + *out * (t * 0.5);
            solids.push(solid_box(Obb::new(mid, p.dist(q) * 0.5, t * 0.5, along.angle()), 0.0, KERB, Kind::Slab));
        };
        // Pavement strips run past the corners so that the corners are filled.
        let a_ext = *a - along * t;
        let b_ext = *b + along * t;
        if k == side {
            let centre = len * rng.range(0.35, 0.65);
            let g0 = *a + along * (centre - gate_w * 0.5);
            let g1 = *a + along * (centre + gate_w * 0.5);
            wall_line(*a, g0, solids);
            wall_line(g1, *b, solids);
            strip(a_ext, g0, solids);
            strip(g1, b_ext, solids);
            gate = (g0 + g1) * 0.5;
            gate_dir = out.angle();
            // Gate posts make the opening easy to see.
            solids.push(solid_pole(g0, 0.18, 2.6));
            solids.push(solid_pole(g1, 0.18, 2.6));
        } else {
            wall_line(*a, *b, solids);
            strip(a_ext, b_ext, solids);
        }
    }
    // A few posts and crates near the walls: something for a range sensor to hold on to.
    let n = 4 + rng.below(4);
    for _ in 0..n {
        let edge = rng.below(4);
        let u = rng.range(0.1, 0.9);
        let inset = rng.range(1.2, 3.0);
        let p = match edge {
            0 => v2(ax + (bx - ax) * u, ay + inset),
            1 => v2(bx - inset, ay + (by - ay) * u),
            2 => v2(ax + (bx - ax) * u, by - inset),
            _ => v2(ax + inset, ay + (by - ay) * u),
        };
        // Keep the gate approach free.
        if p.dist(gate) < gate_w {
            continue;
        }
        if rng.chance(0.6) {
            solids.push(solid_pole(p, rng.range(0.08, 0.2), rng.range(1.6, 3.0)));
        } else {
            let s = rng.range(0.5, 1.0);
            solids.push(solid_box(Obb::new(p, s, s * rng.range(0.6, 1.0), rng.range(0.0, 3.14)), 0.0, rng.range(0.8, 1.6), Kind::Wall));
        }
    }
    let start = area.c + v2(rng.range(-0.15, 0.15) * area.hx, rng.range(-0.15, 0.15) * area.hy);
    Yard { area, gate, gate_dir, gate_width: gate_w, start, start_heading: rng.range(-3.14, 3.14) }
}

pub fn town(seed: u64, opts: DevOpts) -> Town {
    let mut rng = Rng::new(mix(seed, 0x646576_746f776e));
    let nx = 3 + rng.below(2);
    let ny = 3 + rng.below(2);
    let lane_w = rng.range(3.3, 3.7);
    let sw = rng.range(2.2, 3.2);
    let mut xs = vec![0.0];
    for _ in 1..nx {
        let last = *xs.last().unwrap();
        xs.push(last + rng.range(64.0, 96.0));
    }
    let mut ys = vec![0.0];
    for _ in 1..ny {
        let last = *ys.last().unwrap();
        ys.push(last + rng.range(64.0, 96.0));
    }
    let park = |rng: &mut Rng| if opts.parked > 0.0 && rng.chance(0.5) { lane_w + PARK_W } else { lane_w };
    let st = Streets {
        hw_w: (0..nx).map(|_| park(&mut rng)).collect(),
        hw_e: (0..nx).map(|_| park(&mut rng)).collect(),
        hw_s: (0..ny).map(|_| park(&mut rng)).collect(),
        hw_n: (0..ny).map(|_| park(&mut rng)).collect(),
        xs,
        ys,
    };
    let bounds = (st.xs[0] - EXT, st.ys[0] - EXT, st.xs[nx - 1] + EXT, st.ys[ny - 1] + EXT);

    // Block intervals between the streets, including the outer ring.
    let mut bx = Vec::new();
    for k in 0..=nx {
        let lo = if k == 0 { bounds.0 } else { st.xs[k - 1] + st.hw_e[k - 1] };
        let hi = if k == nx { bounds.2 } else { st.xs[k] - st.hw_w[k] };
        bx.push((lo, hi));
    }
    let mut by = Vec::new();
    for k in 0..=ny {
        let lo = if k == 0 { bounds.1 } else { st.ys[k - 1] + st.hw_n[k - 1] };
        let hi = if k == ny { bounds.3 } else { st.ys[k] - st.hw_s[k] };
        by.push((lo, hi));
    }

    let yard_kx = 1 + rng.below(nx - 1);
    let yard_ky = 1 + rng.below(ny - 1);
    let mut solids = Vec::new();
    let mut blocks = Vec::new();
    let mut walks = Vec::new();
    let mut the_yard = None;
    for ky in 0..=ny {
        for kx in 0..=nx {
            let (x0, x1) = bx[kx];
            let (y0, y1) = by[ky];
            let area = Obb::new(v2((x0 + x1) * 0.5, (y0 + y1) * 0.5), (x1 - x0) * 0.5, (y1 - y0) * 0.5, 0.0);
            let is_yard = kx == yard_kx && ky == yard_ky;
            blocks.push(Block { area, yard: is_yard });
            let inset = sw * 0.5;
            walks.push(Walk { pts: vec![v2(x0 + inset, y0 + inset), v2(x1 - inset, y0 + inset), v2(x1 - inset, y1 - inset), v2(x0 + inset, y1 - inset)] });
            let mut block_rng = rng.fork((ky * 64 + kx) as u64);
            if is_yard {
                the_yard = Some(yard(&mut block_rng, &mut solids, x0, y0, x1, y1, sw));
            } else {
                solids.push(solid_box(area, 0.0, KERB, Kind::Slab));
                buildings(&mut block_rng, &mut solids, x0, y0, x1, y1, sw);
            }
        }
    }
    let yard = the_yard.expect("one block is the yard");

    // Street furniture: lamp posts on the pavement, away from the corners.
    let mut furniture = rng.fork(0x706f6c65);
    for kx in 0..=nx {
        for ky in 0..=ny {
            if kx == yard_kx && ky == yard_ky {
                continue;
            }
            let (x0, x1) = bx[kx];
            let (y0, y1) = by[ky];
            for side in 0..4 {
                let (a, b, inward) = match side {
                    0 => (v2(x0, y0), v2(x1, y0), v2(0.0, 1.0)),
                    1 => (v2(x1, y0), v2(x1, y1), v2(-1.0, 0.0)),
                    2 => (v2(x1, y1), v2(x0, y1), v2(0.0, -1.0)),
                    _ => (v2(x0, y1), v2(x0, y0), v2(1.0, 0.0)),
                };
                let len = a.dist(b);
                let along = (b - a).norm();
                let mut at = furniture.range(9.0, 25.0);
                while at < len - 9.0 {
                    let p = a + along * at + inward * 0.6;
                    if p.x > bounds.0 + 1.0 && p.x < bounds.2 - 1.0 && p.y > bounds.1 + 1.0 && p.y < bounds.3 - 1.0 {
                        solids.push(solid_pole(p, furniture.range(0.08, 0.22), furniture.range(3.0, 6.0)));
                    }
                    at += furniture.range(22.0, 45.0);
                }
            }
        }
    }

    // Junctions. Arms: 0 east, 1 north, 2 west, 3 south.
    let half = lane_w * 0.5;
    let mut junctions = Vec::new();
    let jid = |i: usize, j: usize| j * nx + i;
    for j in 0..ny {
        for i in 0..nx {
            let c = v2(st.xs[i] + (st.hw_e[i] - st.hw_w[i]) * 0.5, st.ys[j] + (st.hw_n[j] - st.hw_s[j]) * 0.5);
            let area = Obb::new(c, (st.hw_e[i] + st.hw_w[i]) * 0.5, (st.hw_n[j] + st.hw_s[j]) * 0.5, 0.0);
            let pi = std::f64::consts::PI;
            junctions.push(Junction { centre: v2(st.xs[i], st.ys[j]), area, arm_dir: vec![0.0, pi * 0.5, pi, -pi * 0.5] });
        }
    }
    // Where lanes enter and leave junction (i, j) on each arm.
    let enter = |i: usize, j: usize, arm: usize| -> V2 {
        match arm {
            0 => v2(st.xs[i] + st.hw_e[i], st.ys[j] + half), // from the east, heading west
            1 => v2(st.xs[i] - half, st.ys[j] + st.hw_n[j]), // from the north, heading south
            2 => v2(st.xs[i] - st.hw_w[i], st.ys[j] - half), // from the west, heading east
            _ => v2(st.xs[i] + half, st.ys[j] - st.hw_s[j]), // from the south, heading north
        }
    };
    let leave = |i: usize, j: usize, arm: usize| -> V2 {
        match arm {
            0 => v2(st.xs[i] + st.hw_e[i], st.ys[j] - half), // to the east
            1 => v2(st.xs[i] + half, st.ys[j] + st.hw_n[j]), // to the north
            2 => v2(st.xs[i] - st.hw_w[i], st.ys[j] + half), // to the west
            _ => v2(st.xs[i] - half, st.ys[j] - st.hw_s[j]), // to the south
        }
    };
    let arm_vec = [v2(1.0, 0.0), v2(0.0, 1.0), v2(-1.0, 0.0), v2(0.0, -1.0)];

    let mut lanes: Vec<Lane> = Vec::new();
    // arriving[junction][arm] = street lane that arrives on that arm; leaving likewise.
    let mut arriving = vec![[usize::MAX; 4]; nx * ny];
    let mut leaving = vec![[usize::MAX; 4]; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            for arm in 0..4 {
                // Neighbour junction along this arm, if there is one.
                let (ni, nj) = match arm {
                    0 => (i as i64 + 1, j as i64),
                    1 => (i as i64, j as i64 + 1),
                    2 => (i as i64 - 1, j as i64),
                    _ => (i as i64, j as i64 - 1),
                };
                let inside = ni >= 0 && nj >= 0 && (ni as usize) < nx && (nj as usize) < ny;
                // The lane that leaves this junction along this arm.
                let from = leave(i, j, arm);
                let (to, into) = if inside {
                    let back = (arm + 2) % 4;
                    (enter(ni as usize, nj as usize, back), Some((jid(ni as usize, nj as usize), back)))
                } else {
                    let edge = match arm {
                        0 => v2(bounds.2, from.y),
                        1 => v2(from.x, bounds.3),
                        2 => v2(bounds.0, from.y),
                        _ => v2(from.x, bounds.1),
                    };
                    (edge, None)
                };
                let mut lane = Lane::new(vec![from, to], LaneKind::Street);
                lane.into = into;
                leaving[jid(i, j)][arm] = lanes.len();
                if let Some((nj_id, back)) = into {
                    arriving[nj_id][back] = lanes.len();
                }
                lanes.push(lane);
                // At the edge of the world a lane also comes in.
                if !inside {
                    let to = enter(i, j, arm);
                    let from = match arm {
                        0 => v2(bounds.2, to.y),
                        1 => v2(to.x, bounds.3),
                        2 => v2(bounds.0, to.y),
                        _ => v2(to.x, bounds.1),
                    };
                    let mut lane = Lane::new(vec![from, to], LaneKind::Street);
                    lane.into = Some((jid(i, j), arm));
                    lane.source = true;
                    arriving[jid(i, j)][arm] = lanes.len();
                    lanes.push(lane);
                }
            }
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let id = jid(i, j);
            for from_arm in 0..4 {
                for to_arm in 0..4 {
                    if from_arm == to_arm {
                        continue;
                    }
                    let p0 = enter(i, j, from_arm);
                    let d0 = arm_vec[from_arm] * -1.0;
                    let p3 = leave(i, j, to_arm);
                    let d3 = arm_vec[to_arm];
                    let cross = d0.cross(d3);
                    let turn = if cross > 0.5 {
                        Turn::Left
                    } else if cross < -0.5 {
                        Turn::Right
                    } else {
                        Turn::Straight
                    };
                    let pts = if turn == Turn::Straight { vec![p0, p3] } else { bezier(p0, d0, p3, d3, 8) };
                    let mut lane = Lane::new(pts, LaneKind::Link { junction: id, from_arm, to_arm, turn });
                    lane.next.push(leaving[id][to_arm]);
                    let link = lanes.len();
                    lanes.push(lane);
                    lanes[arriving[id][from_arm]].next.push(link);
                }
            }
        }
    }

    // Parking slots along the widened street sides.
    let mut slots = Vec::new();
    let mut park_rng = rng.fork(0x7061726b);
    if opts.parked > 0.0 {
        let slot = 6.2;
        let add = |a: V2, b: V2, heading: f64, slots: &mut Vec<ParkSlot>| {
            let len = a.dist(b);
            let along = (b - a).norm();
            let mut at = 9.0;
            while at + slot < len - 9.0 {
                let p = a + along * (at + slot * 0.5);
                if p.dist(yard.gate) > 12.0 {
                    slots.push(ParkSlot { at: p, heading, kind: crate::traffic::AgentKind::Car });
                }
                at += slot;
            }
        };
        let pi = std::f64::consts::PI;
        for i in 0..nx {
            for k in 0..=ny {
                let (y0, y1) = by[k];
                if st.hw_e[i] > lane_w + 0.1 {
                    let x = st.xs[i] + lane_w + PARK_W * 0.5 - 0.1;
                    add(v2(x, y0), v2(x, y1), pi * 0.5, &mut slots);
                }
                if st.hw_w[i] > lane_w + 0.1 {
                    let x = st.xs[i] - lane_w - PARK_W * 0.5 + 0.1;
                    add(v2(x, y1), v2(x, y0), -pi * 0.5, &mut slots);
                }
            }
        }
        for j in 0..ny {
            for k in 0..=nx {
                let (x0, x1) = bx[k];
                if st.hw_s[j] > lane_w + 0.1 {
                    let y = st.ys[j] - lane_w - PARK_W * 0.5 + 0.1;
                    add(v2(x0, y), v2(x1, y), 0.0, &mut slots);
                }
                if st.hw_n[j] > lane_w + 0.1 {
                    let y = st.ys[j] + lane_w + PARK_W * 0.5 - 0.1;
                    add(v2(x1, y), v2(x0, y), pi, &mut slots);
                }
            }
        }
        // Keep only the share that is occupied, and stand a vehicle in each.
        slots.retain(|_| park_rng.chance(opts.parked));
        for s in &mut slots {
            let r = park_rng.unit();
            s.kind = if r < 0.62 {
                crate::traffic::AgentKind::Car
            } else if r < 0.92 {
                crate::traffic::AgentKind::Van
            } else {
                crate::traffic::AgentKind::Truck
            };
            let at = s.at + V2::from_angle(s.heading) * park_rng.range(-0.6, 0.6);
            s.at = at;
            solids.push(Solid { prism: crate::sensors::parked_prism(at, s.heading, s.kind), kind: Kind::Parked });
        }
    }

    // Destination: across the town from the yard, with some scatter.
    let centre = v2((bounds.0 + bounds.2) * 0.5, (bounds.1 + bounds.3) * 0.5);
    let away = centre - yard.start;
    let base = if away.len() > 5.0 { away.angle() } else { rng.range(-3.14, 3.14) };
    let dest_heading = base + rng.range(-0.5, 0.5);
    let dir = V2::from_angle(dest_heading);
    let mut far: f64 = 0.0;
    for j in &junctions {
        far = far.max((j.centre - yard.start).dot(dir));
    }
    let goal_progress = (far - 8.0).max(40.0);

    let index = Index::build(&solids, bounds, 5.0);
    Town {
        solids,
        index,
        lanes,
        junctions,
        blocks,
        slots,
        walks,
        yard,
        bounds,
        speed_limit: rng.range(8.5, 13.9),
        lane_width: lane_w,
        dest_heading,
        goal_progress,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn towns_are_repeatable_and_differ() {
        let a = town(1, DevOpts { parked: 0.5 });
        let b = town(1, DevOpts { parked: 0.5 });
        let c = town(2, DevOpts { parked: 0.5 });
        assert_eq!(a.solids.len(), b.solids.len());
        assert_eq!(a.yard, b.yard);
        assert!(a.yard != c.yard);
    }

    #[test]
    fn every_lane_leads_somewhere_or_leaves_the_world() {
        for seed in 0..20 {
            let t = town(seed, DevOpts { parked: 0.4 });
            for (id, lane) in t.lanes.iter().enumerate() {
                assert!(lane.len() > 1.0, "lane {id} of town {seed} is too short");
                match lane.kind {
                    LaneKind::Street => {
                        if lane.into.is_some() {
                            assert_eq!(lane.next.len(), 3, "street lane {id} should offer three turns");
                        } else {
                            assert!(lane.next.is_empty());
                        }
                    }
                    LaneKind::Link { .. } => assert_eq!(lane.next.len(), 1),
                }
                for n in &lane.next {
                    let gap = lane.pts.last().unwrap().dist(t.lanes[*n].pts[0]);
                    assert!(gap < 1e-6, "lane {id} does not meet lane {n}: {gap}");
                }
            }
        }
    }

    #[test]
    fn lanes_stay_on_the_road() {
        for seed in 0..20 {
            let t = town(seed, DevOpts { parked: 0.4 });
            for lane in &t.lanes {
                let mut s = 0.0;
                while s < lane.len() {
                    let (p, _) = lane.at(s);
                    if t.inside(p) {
                        assert_eq!(t.ground(p), 0.0, "lane point on a pavement in town {seed} at {p:?}");
                    }
                    s += 2.0;
                }
            }
        }
    }

    #[test]
    fn the_yard_is_open_and_has_a_gate_to_the_road() {
        for seed in 0..30 {
            let t = town(seed, DevOpts { parked: 0.4 });
            let y = &t.yard;
            assert!(y.area.hx > 18.0 && y.area.hy > 18.0, "yard too small in town {seed}");
            assert_eq!(t.ground(y.start), 0.0);
            // From the gate outwards the ground is road all the way to the street.
            let out = V2::from_angle(y.gate_dir);
            for k in 0..14 {
                let p = y.gate + out * (k as f64 * 0.5);
                assert_eq!(t.ground(p), 0.0, "driveway blocked in town {seed}");
            }
            // The start has room around it.
            let foot = Obb::new(y.start, 6.0, 6.0, 0.0);
            assert!(t.box_hits(&foot, 0.0, 3.0).is_none(), "start is cramped in town {seed}");
        }
    }

    #[test]
    fn rays_find_walls() {
        let t = town(3, DevOpts { parked: 0.0 });
        let y = &t.yard;
        let mut hits = 0;
        for k in 0..36 {
            let d = V2::from_angle(k as f64 * 0.1745);
            let hit = t.cast(y.start, d, 1.0, 0.0, 200.0);
            if let Some((s, _)) = hit {
                assert!(s > 3.0 && s < 200.0);
                hits += 1;
            }
        }
        assert!(hits >= 33, "level beams from inside the yard must hit its walls: {hits} of 36");
    }
}
