//! Watching one run closely: what the driver believed next to what was true.

use crate::Args;
use hh_driver::math as dm;
use hh_rig::run::RunSpec;
use hh_rig::Rig;
use hh_world::geom::{wrap, V2};

/// Turns points of the driver's own frame into town coordinates, using the true pose.
fn to_town(r: &Rig) -> impl Fn(dm::V2) -> V2 {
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
