//! Watching one run closely: what the driver believed next to what was true.

use crate::Args;
use hh_driver::math as dm;
use hh_rig::run::RunSpec;
use hh_rig::Rig;
use hh_world::geom::{wrap, V2};

/// Turns points of the driver's own frame into town coordinates, using the true pose.
pub fn to_town(r: &Rig) -> impl Fn(dm::V2) -> V2 {
    let o = r.driver.odo.pose;
    let base = r.world.vehicle.rear_axle();
    let rot = wrap(r.world.vehicle.psi - o.th as f64);
    move |q| {
        let d = q - o.p;
        base + V2 { x: d.x as f64, y: d.y as f64 }.rot(rot)
    }
}

fn line(r: &Rig) {
    let v = &r.world.vehicle;
    let p = v.rear_axle();
    let d = &r.driver.drive;
    let place = to_town(r);
    let aim = place(d.route.aim);
    let why = d.log.last().map(|w| hh_driver::drive::say(&w.reason)).unwrap_or_default();
    let core = r.core_out.as_ref().map(|o| format!("{} {:?} {:?}", o.report.ceiling, o.report.limit, o.report.why)).unwrap_or_default();
    let phase = if r.driver.drove_from.is_none() { r.driver.contact.phase_name() } else { String::new() };
    println!(
        "t={:>6.1} ({:>6.1},{:>6.1}) psi {:>5.2} v {:>5.2} a {:>5.2} | odo {:>5.2} prog {:>4.0} aim ({:.0},{:.0}) route {:>2.0} acc {:>5.2} off {:>4.1} jam {} | {} | {}{}",
        r.world.time,
        p.x,
        p.y,
        wrap(v.psi),
        v.vx,
        v.ax,
        r.driver.odo.v,
        r.world.progress(),
        aim.x,
        aim.y,
        d.route.len(),
        d.decision.as_ref().map_or(0.0, |x| x.accel),
        d.decision.as_ref().map_or(0.0, |x| x.offset),
        d.jam,
        core,
        phase,
        why
    );
}

/// The road user closest to the car: where it really is, and what the tracker makes of it.
fn nearest(r: &Rig) {
    let (p, psi) = (r.world.vehicle.footprint().c, r.world.vehicle.psi);
    let Some(a) = r.world.traffic.agents.iter().min_by(|a, b| a.pos.dist(p).total_cmp(&b.pos.dist(p))) else { return };
    let q = (a.pos - r.world.vehicle.rear_axle()).rot(-psi);
    let o = &r.driver.odo.pose;
    let here = o.outward(dm::v2(q.x as f32, q.y as f32));
    let best = r.driver.drive.tracker.tracks.iter().min_by(|a, b| a.p.dist(here).total_cmp(&b.p.dist(here))).filter(|t| t.p.dist(here) < 4.0);
    let believed = best.map_or("not followed".to_string(), |t| {
        let u = t.v.rot(-o.th);
        format!("track {} v ({:.1},{:.1}) r {:.1} age {} fast {} radar +{} -{} known {} score {:.1} gone {:.1} seen {} ago", t.id, u.x, u.y, t.r, t.age, t.fast, t.doppler, t.still, t.known, t.score, t.p.dist(t.born), r.world.tick - t.seen)
    });
    let v = hh_world::geom::V2::from_angle(a.heading - psi) * a.speed;
    println!("    nearest: {:?} {} at ({:.1},{:.1}) v ({:.1},{:.1}) | {believed}", a.kind, a.id, q.x, q.y, v.x, v.y);
}

/// The echoes closest to the car's nose, and what the driver made of them.
fn nose(r: &Rig) {
    let b = r.driver.know.body;
    let mut e: Vec<_> = r.driver.senses.echoes.iter().filter(|e| e.class != hh_driver::sense::Class::Road && e.p.x > 0.5 && e.p.x < b.front + 4.0 && e.p.y.abs() < 2.5).collect();
    e.sort_by(|a, c| (a.p.x + a.p.y.abs()).total_cmp(&(c.p.x + c.p.y.abs())));
    let list: Vec<String> = e.iter().take(6).map(|e| format!("({:.1},{:.1} h {:.2} {:?})", e.p.x, e.p.y, e.h, e.class)).collect();
    let masked: usize = r.driver.senses.lidars.iter().map(|l| l.own_cells()).sum();
    println!("    near the nose: {} | {} own cells", list.join(" "), masked);
}

fn picture(r: &Rig, half_w: i32, half_h: i32) {
    let d = &r.driver.drive;
    let (origin, n, pic) = d.grid.picture(2);
    let o = &r.driver.odo.pose;
    let cell = hh_driver::grid::CELL * 2.0;
    let at = |p: dm::V2| (((p.x - origin.x) / cell).floor() as i32, ((p.y - origin.y) / cell).floor() as i32);
    let (cx, cy) = at(o.p);
    let mut marks = std::collections::BTreeMap::new();
    // True road users, turned into the driver's frame.
    let base = r.world.vehicle.rear_axle();
    let rot = wrap(o.th as f64 - r.world.vehicle.psi);
    for a in &r.world.traffic.agents {
        let q = (a.pos - base).rot(rot);
        marks.insert(at(o.p + dm::v2(q.x as f32, q.y as f32)), '@');
    }
    for e in &d.route.edges {
        marks.insert(at(*e), 'E');
    }
    for p in &d.route.pts {
        marks.insert(at(*p), 'o');
    }
    for t in d.tracker.movers() {
        marks.insert(at(t.p), 'M');
    }
    marks.insert(at(o.p + dm::V2::from_angle(o.th) * r.driver.know.body.front), 'N');
    marks.insert((cx, cy), 'C');
    println!("picture at t={:.1}, {cell} m a character, heading {:.2}. C car N nose o route E edge M believed mover @ true road user", r.world.time, o.th);
    for y in (cy - half_h..=cy + half_h).rev() {
        let row: String = (cx - half_w..=cx + half_w)
            .map(|x| {
                if let Some(m) = marks.get(&(x, y)) {
                    return *m;
                }
                if x < 0 || y < 0 || x >= n as i32 || y >= n as i32 {
                    return '?';
                }
                [' ', ',', '.', 'k', '#'][pic[y as usize * n + x as usize].min(4) as usize]
            })
            .collect();
        println!("|{row}|");
    }
}

fn detail(r: &Rig) {
    let d = &r.driver.drive;
    println!("body {:?}", r.driver.know.body);
    if let Some(x) = &d.decision {
        println!("decision: tried {} safe {} accel {:.2} offset {:.1} {:?}", x.tried, x.safe, x.accel, x.offset, x.reason);
        for f in &x.fan {
            println!("  fan {:>5.2} free {:>5.1} safe {} chosen {} cost {:.1}", f.offset, f.free, f.safe, f.chosen, f.cost);
        }
    }
    let k = &r.driver.know;
    let wheel = (k.body.half_min + 0.12).min(k.body.half_width);
    let body = hh_driver::futures::Outline { front: k.body.front, rear: k.body.rear, half: k.body.half_width, wheel };
    let busy: Vec<_> = d.tracker.movers().map(|t| t.p).collect();
    println!("back-up plan towards the destination: {:?}", hh_driver::backup::plan(&d.grid, &d.near, &r.driver.odo.pose, &body, k.curvature_max, d.dest, &busy));
    for t in d.tracker.movers() {
        let q = r.driver.odo.pose.inward(t.p);
        println!("  mover {} at ({:.1},{:.1}) speed {:.1} r {:.1} age {}", t.id, q.x, q.y, t.v.len(), t.r, t.age);
    }
    let (p, psi) = (r.world.vehicle.rear_axle(), r.world.vehicle.psi);
    for a in r.world.traffic.agents.iter().filter(|a| a.pos.dist(p) < 30.0) {
        let q = (a.pos - p).rot(-psi);
        println!("  true {} {:?} at ({:.1},{:.1}) speed {:.1} heading {:.2} off ours", a.id, a.kind, q.x, q.y, a.speed, wrap(a.heading - psi));
    }
}

pub fn trace(a: &Args) {
    let spec: RunSpec = crate::spec(a, a.num("--seed", 0));
    let from: f64 = a.num("--from", 0.0);
    let to: f64 = a.num("--to", 1e9);
    let every: u32 = a.num("--every", 20);
    let last: f64 = a.num("--last", 0.0);
    let mut r = spec.rig();
    let t = &r.world.town;
    println!("town {:?} goal {:.0} heading {:.2} limit {:.1}; gate ({:.0},{:.0}) dir {:.2}", t.bounds, t.goal_progress, t.dest_heading, t.speed_limit, t.yard.gate.x, t.yard.gate.y, t.yard.gate_dir);
    let mut out = None;
    // `--last S` keeps the final seconds only: the run is done once to find its end.
    let mut start = from;
    if last > 0.0 {
        let mut q = spec.rig();
        while q.outcome(spec.limit).is_none() && q.world.time < 600.0 + spec.limit {
            q.step();
        }
        start = q.world.time - last;
    }
    while out.is_none() && r.world.time < to && r.world.time < 600.0 + spec.limit {
        r.step();
        out = r.outcome(spec.limit);
        if r.world.time >= start && r.world.tick % every == 0 {
            line(&r);
            if spec.cars > 0 {
                nearest(&r);
            }
            if a.text("--nose").is_some() {
                nose(&r);
            }
        }
    }
    line(&r);
    println!("outcome {out:?}");
    detail(&r);
    picture(&r, a.num("--w", 45), a.num("--h", 24));
}

/// Room between a place and the nearest standing thing in the driver's grid.
fn d_near(r: &Rig, p: dm::V2) -> f32 {
    r.driver.drive.grid.clearance_thing(p)
}

/// Over whole runs: how many of the things taken for road users are real, on what evidence the
/// others were believed, and how many real ones close by were missed.
pub fn belief(a: &Args) {
    use std::collections::{BTreeMap, BTreeSet};
    let (from, runs): (u64, u64) = (a.num("--from", 0), a.num("--runs", 20));
    let next = std::sync::atomic::AtomicU64::new(from);
    let total = std::sync::Mutex::new(([0u64; 6], BTreeMap::<String, u64>::new()));
    std::thread::scope(|s| {
        for _ in 0..a.num("--threads", 4usize) {
            s.spawn(|| loop {
                let seed = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if seed >= from + runs {
                    break;
                }
                let spec = crate::spec(a, seed);
                let mut r = spec.rig();
                let mut n = [0u64; 6];
                let mut why: BTreeMap<String, u64> = BTreeMap::new();
                let mut counted = BTreeSet::new();
                while r.outcome(spec.limit).is_none() && r.world.time < 600.0 + spec.limit {
                    r.step();
                    if r.driver.drove_from.is_none() || r.world.tick % 10 != 0 {
                        continue;
                    }
                    let place = to_town(&r);
                    let near = |p: V2| r.world.traffic.agents.iter().map(|g| g.pos.dist(p)).fold(f64::INFINITY, f64::min);
                    if a.text("--dump").is_some() {
                        // One line per thing followed: what it is, whether it is believed, and what is known.
                        for t in r.driver.drive.tracker.tracks.iter().filter(|t| t.age >= 2 && t.v.len() > 0.7 && t.seen + 2 > r.world.tick) {
                            let p = place(t.p);
                            let here = r.driver.odo.pose;
                            if t.p.dist(here.p) > 42.0 {
                                continue;
                            }
                            // Real: a road user is there and goes about that way.
                            let turn = r.world.vehicle.psi - here.th as f64;
                            let v = hh_world::geom::v2(t.v.x as f64, t.v.y as f64).rot(turn);
                            let gap = |g: &hh_world::traffic::Agent| g.pos.dist(p);
                            let g = r.world.traffic.agents.iter().min_by(|a, b| gap(a).total_cmp(&gap(b)));
                            let real = g.is_some_and(|g| gap(g) < 4.0 && (g.velocity() - v).len() < 2.5 + 0.35 * g.speed);
                            let close = g.is_some_and(|g| gap(g) < 4.0);
                            let f: Vec<String> = t.features(r.driver.told.speed_limit, here.p).iter().map(|x| format!("{x:.3}")).collect();
                            println!("D {seed} {} {} {} {:.1} {}", real as u8, close as u8, t.known as u8, t.score, f.join(" "));
                        }
                    }
                    for t in r.driver.drive.tracker.users() {
                        let real = near(place(t.p)) < 4.5;
                        let moving = t.moving();
                        n[if real { 0 } else { 1 }] += moving as u64;
                        n[if real { 2 } else { 3 }] += !moving as u64;
                        if a.text("--list").is_some() && t.age > 4 && counted.insert(t.id + (real as u32) * 1_000_000) {
                            let (e, q) = (r.driver.odo.pose, r.driver.odo.pose.inward(t.p));
                            let (u, n) = (t.v.rot(-e.th), d_near(&r, t.p));
                            println!("{} v {:.1} along {:.1} across {:.1} ego {:.1} turn {:.2} at {:.0},{:.0} r {:.1} hl {:.1} hw {:.1} age {} low {n:.1} radar {} {} trail {} {} score {:.1}", if real { "REAL" } else { "none" }, t.v.len(), u.x, u.y, r.driver.odo.v, r.driver.odo.w, q.x, q.y, t.r, t.hl, t.hw, t.age, t.doppler, t.still, t.trail_empty, t.trail_full, t.score);
                        }
                        if !real && counted.insert(t.id) {
                            let e = if t.doppler >= 2 && t.doppler >= t.still { "radar" } else if t.trail_empty >= 3 { "empty trail" } else { "place seen empty" };
                            *why.entry(format!("{e}, {}", if moving { "moving" } else { "standing" })).or_default() += 1;
                        }
                    }
                    // Moving, within 25 m, and in plain view of the highest lidar.
                    let me = r.world.vehicle.rear_axle();
                    for g in r.world.traffic.agents.iter().filter(|g| g.speed > 1.5 && g.pos.dist(me) < 25.0) {
                        let q = (g.pos - me).rot(-r.world.vehicle.psi);
                        let here = r.driver.odo.pose.outward(dm::v2(q.x as f32, q.y as f32));
                        if r.driver.drive.view.sees(here) {
                            let known = r.driver.drive.tracker.users().any(|t| t.p.dist(here) < 4.5);
                            n[if known { 4 } else { 5 }] += 1;
                        }
                    }
                }
                let mut t = total.lock().unwrap();
                for i in 0..6 {
                    t.0[i] += n[i];
                }
                for (k, v) in why {
                    *t.1.entry(k).or_default() += v;
                }
            });
        }
    });
    let (n, why) = total.into_inner().unwrap();
    println!("taken for moving: {} real, {} not | taken for standing road users: {} real, {} not", n[0], n[1], n[2], n[3]);
    println!("real, moving, in view within 25 m: {} known, {} missed ({:.0} %)", n[4], n[5], 100.0 * n[5] as f64 / (n[4] + n[5]).max(1) as f64);
    println!("phantoms by what made them believed: {why:?}");
}
