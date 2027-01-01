//! Writes one run to a file, for drawing: the town, the way the car took, what it said while it
//! learned, and one moment of thought in full.

use crate::trace::to_town;
use crate::Args;
use hh_driver::math as dm;
use hh_driver::sense::Class;
use hh_rig::run::{kind, run, RunSpec};
use hh_rig::Rig;
use hh_world::geom::{Shape, V2};
use hh_world::town::Kind;
use std::io::Write;

fn pt(p: V2) -> String {
    format!("[{:.2},{:.2}]", p.x, p.y)
}

fn list<T>(items: impl IntoIterator<Item = T>, f: impl Fn(T) -> String) -> String {
    format!("[{}]", items.into_iter().map(f).collect::<Vec<_>>().join(","))
}

fn text(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

fn town(r: &Rig) -> String {
    let t = &r.world.town;
    let solids = list(&t.solids, |s| {
        let k = match s.kind {
            Kind::Building => "building",
            Kind::Wall => "wall",
            Kind::Parked => "parked",
            Kind::Pole => "pole",
            Kind::Slab => "slab",
        };
        match &s.prism.shape {
            Shape::Box(b) => format!("{{\"k\":\"{k}\",\"z\":{:.1},\"p\":{}}}", s.prism.z1, list(b.corners(), pt)),
            Shape::Disc { c, r } => format!("{{\"k\":\"{k}\",\"z\":{:.1},\"c\":{},\"r\":{:.2}}}", s.prism.z1, pt(*c), r),
        }
    });
    format!(
        "{{\"bounds\":[{:.1},{:.1},{:.1},{:.1}],\"gate\":{},\"start\":{},\"dest\":{:.4},\"goal\":{:.1},\"limit\":{:.2},\"solids\":{solids}}}",
        t.bounds.0,
        t.bounds.1,
        t.bounds.2,
        t.bounds.3,
        pt(t.yard.gate),
        pt(t.yard.start),
        t.dest_heading,
        t.goal_progress,
        t.speed_limit
    )
}

/// One moment: what the sensors returned, what the driver made of it, what it considered, and
/// what was really there.
fn moment(r: &Rig) -> String {
    let d = &r.driver.drive;
    let place = to_town(r);
    let here = |p: dm::V2| pt(place(p));
    let pose = r.driver.odo.pose;
    let echoes = list(r.driver.senses.echoes.iter().filter(|e| e.class != Class::Far), |e| {
        let p = place(pose.outward(e.p));
        let c = match e.class {
            Class::Road => 0,
            Class::Kerb => 1,
            _ => 2,
        };
        format!("[{:.1},{:.1},{c}]", p.x, p.y)
    });
    let x = d.decision.as_ref().unwrap();
    let fan = list(&x.fan, |f| format!("{{\"offset\":{:.2},\"safe\":{},\"chosen\":{},\"free\":{:.1},\"p\":{}}}", f.offset, f.safe, f.chosen, f.free, list(f.pts.iter().copied(), here)));
    let body = r.driver.know.body;
    format!(
        "{{\"t\":{:.2},\"v\":{:.2},\"reason\":{},\"tried\":{},\"safe\":{},\"worlds\":{},\"ops\":{},\"ego\":{},\"believed_body\":[{:.2},{:.2},{:.2}],\"rear\":{},\"psi\":{:.4},\"echoes\":{echoes},\"fan\":{fan},\"route\":{},\"movers\":{},\"hidden\":{},\"agents\":{}}}",
        r.world.time,
        r.world.vehicle.vx,
        text(&hh_driver::drive::say(&x.reason)),
        x.tried,
        x.safe,
        x.worlds,
        x.ops.used,
        list(r.world.vehicle.footprint().corners(), pt),
        body.front,
        body.rear,
        body.half_width,
        pt(r.world.vehicle.rear_axle()),
        r.world.vehicle.psi,
        list(d.route.pts.iter().copied(), here),
        list(d.tracker.movers(), |t| format!("{{\"p\":{},\"to\":{}}}", here(t.p), here(t.p + t.v))),
        list(&d.unseen, |m| format!("{{\"p\":{},\"to\":{}}}", here(m.p), here(m.p + m.v))),
        list(&r.world.traffic.agents, |a| match a.shape() {
            Shape::Box(b) => list(b.corners(), pt),
            Shape::Disc { c, .. } => list([c], pt),
        })
    )
}

/// How much there is to see in a moment: options thrown out and kept, real traffic near by.
fn interest(r: &Rig) -> f64 {
    let d = &r.driver.drive;
    let Some(x) = &d.decision else { return 0.0 };
    let kept = x.fan.iter().filter(|f| f.safe).count();
    let out = x.fan.len() - kept;
    if kept < 2 || out < 2 || r.world.vehicle.vx < 2.5 || !r.driver.senses.new_scan {
        return 0.0;
    }
    // Real road users on the move, in front and in the picture, that the driver has also noticed.
    let place = to_town(r);
    let (me, psi) = (r.world.vehicle.rear_axle(), r.world.vehicle.psi);
    let noticed = r
        .world
        .traffic
        .agents
        .iter()
        .filter(|a| {
            let q = (a.pos - me).rot(-psi);
            a.speed > 2.0 && q.x > 4.0 && q.x < 36.0 && q.y.abs() < 18.0 && d.tracker.movers().any(|t| place(t.p).dist(a.pos) < 3.0)
        })
        .count();
    if noticed == 0 {
        return 0.0;
    }
    noticed as f64 * 4.0 + kept.min(out) as f64 + r.world.vehicle.vx * 0.5
}

pub fn record(a: &Args) -> std::io::Result<()> {
    let spec: RunSpec = crate::spec(a, a.num("--seed", 0));
    let at: f64 = a.num("--at", -1.0);
    let mut r = spec.rig();
    let mut way = Vec::new();
    let mut best = (0.0, String::new());
    let mut out = None;
    while out.is_none() && r.world.time < 600.0 + spec.limit {
        r.step();
        out = r.outcome(spec.limit);
        let driving = r.driver.drove_from.is_some();
        if r.world.tick % 4 == 0 {
            let v = &r.world.vehicle;
            let p = v.rear_axle();
            let why = if driving { r.driver.drive.log.last().map_or("none", |w| kind(&w.reason)) } else { "learn" };
            way.push(format!(
                "[{:.2},{:.2},{:.2},{:.3},{:.2},\"{why}\",{:.2},{:.2},{:.2}]",
                r.world.time, p.x, p.y, v.psi, v.vx, r.sent.u[0], r.sent.u[1], r.sent.u[2]
            ));
        }
        if driving {
            let worth = if at > 0.0 { if r.driver.senses.new_scan && r.world.time >= at && best.0 == 0.0 { 1.0 } else { 0.0 } } else { interest(&r) };
            if worth > best.0 {
                best = (worth, moment(&r));
            }
        }
    }
    let k = &r.driver.know;
    let s = &r.world.design.spec;
    let role = |c: Option<hh_driver::know::Chan>| c.map_or("null".into(), |c| format!("[{},{}]", c.ch, c.sign));
    let notes = list(&r.driver.contact.notes, |n| format!("[{:.1},{}]", n.tick as f64 * 0.05, text(&n.text)));
    let result = run(&spec);
    let json = format!(
        "{{\n\"made_by\":\"hh-bench record --seed {} --cars {} --parked {}\",\n\"simulated\":true,\n\"result\":{},\n\"town\":{},\n\"way_columns\":[\"t\",\"x\",\"y\",\"heading\",\"speed\",\"why\",\"wire0\",\"wire1\",\"wire2\"],\n\"way\":[{}],\n\"notes\":{notes},\n\"wires\":{{\"steer\":{},\"drive\":{},\"brake\":{}}},\n\"learned\":{{\"turn_radius\":{:.2},\"true_turn_radius\":{:.2},\"brake\":{:.2},\"brake_delay\":{:.3},\"steer_delay\":{:.3}}},\n\"moment\":{}\n}}\n",
        spec.seed,
        spec.cars,
        spec.parked,
        result.json(),
        town(&r),
        way.join(","),
        role(k.steer),
        role(k.drive),
        role(k.brake),
        1.0 / k.curvature_max.max(1e-3),
        s.wheelbase / s.steer.max_angle.tan(),
        k.decel_proven,
        k.brake_dead,
        k.steer_dead,
        if best.1.is_empty() { "null" } else { &best.1 }
    );
    match a.text("--out") {
        Some(p) => {
            if let Some(dir) = std::path::Path::new(p).parent() {
                std::fs::create_dir_all(dir)?;
            }
            std::fs::write(p, json)
        }
        None => std::io::stdout().write_all(json.as_bytes()),
    }
}
