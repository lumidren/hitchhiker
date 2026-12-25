//! The rig: the one place where the world, the driver and the safety core meet.
//!
//! Each tick the world produces a frame, the driver turns it into a wish, the safety core turns
//! the wish into what is actually sent, and the world moves on. The driver never touches the
//! world and the safety core never trusts the driver.
#![forbid(unsafe_code)]

use hh_driver::Driver;
use hh_link::{Command, Frame, SafetyReport, Sample, StreamType};
use hh_safety::{Config as CoreConfig, Core, Inputs, Output, FULL};
use hh_world::world::World;

pub struct Rig {
    pub world: World,
    pub driver: Driver,
    pub core: Core,
    /// What the driver asked for last tick, and what the safety core let through.
    pub wish: Command,
    pub sent: Command,
    pub report: SafetyReport,
    pub core_out: Option<Output>,
    pub frame: Option<Frame>,
    seq: u16,
    /// The hardware emergency stop input.
    pub estop: bool,
    /// Ticks in which the safety core changed the driver's command.
    pub interventions: u32,
    wheel_streams: Vec<usize>,
    motion_stream: Option<usize>,
    range_streams: Vec<usize>,
}

fn to_milli(v: f32) -> i16 {
    (v * FULL as f32).round().clamp(-32000.0, 32000.0) as i16
}

impl Rig {
    /// `with_mounts` is the Level 1 concession: the driver is told where the sensors are.
    pub fn new(world: World, with_mounts: bool) -> Rig {
        let told = world.told(with_mounts);
        let mut wheel_streams = Vec::new();
        let mut range_streams = Vec::new();
        let mut motion_stream = None;
        for (i, s) in told.streams.iter().enumerate() {
            match s.ty {
                StreamType::Wheel => wheel_streams.push(i),
                StreamType::Motion => motion_stream = motion_stream.or(Some(i)),
                StreamType::Lidar { .. } | StreamType::Radar { .. } => range_streams.push(i),
                StreamType::Sound { .. } => {}
            }
        }
        wheel_streams.truncate(hh_safety::MAX_WHEELS);
        range_streams.truncate(hh_safety::MAX_RANGERS);
        let core = Core::new(CoreConfig { period_ms: (hh_link::TICK_S * 1000.0).round() as u32, speed_limit: (told.speed_limit * 1000.0) as u32 });
        let driver = Driver::new(told);
        Rig { world, driver, core, wish: Command::REST, sent: Command::REST, report: SafetyReport::default(), core_out: None, frame: None, seq: 0, estop: false, interventions: 0, wheel_streams, motion_stream, range_streams }
    }

    /// One tick: world, driver, safety core.
    pub fn step(&mut self) {
        let frame = self.world.step(&self.sent, true);
        // The driver. A wish that is not a number counts as no wish at all.
        let wish = self.driver.step(&frame, &self.report);
        let valid = wish.u.iter().all(|u| u.is_finite());
        if valid {
            self.seq = self.seq.wrapping_add(1);
            self.wish = wish;
        }
        // The safety core gets the same raw frame, not the driver's reading of it.
        let wheels: Vec<Option<u16>> = self
            .wheel_streams
            .iter()
            .map(|i| match frame.samples.get(*i) {
                Some(Sample::Wheel(n)) => Some((*n).min(u16::MAX as u32) as u16),
                _ => None,
            })
            .collect();
        let motion = self.motion_stream.and_then(|i| match frame.samples.get(i) {
            Some(Sample::Motion { accel, gyro, .. }) => {
                let a = [(accel[0] * 1000.0) as i32, (accel[1] * 1000.0) as i32, (accel[2] * 1000.0) as i32];
                let g = [(gyro[0] * 1000.0) as i32, (gyro[1] * 1000.0) as i32, (gyro[2] * 1000.0) as i32];
                Some((a, g))
            }
            _ => None,
        });
        let mm = |r: f32| (r * 1000.0).clamp(0.0, 65535.0) as u16;
        let lists: Vec<Option<Vec<u16>>> = self
            .range_streams
            .iter()
            .map(|i| match frame.samples.get(*i) {
                Some(Sample::Lidar(r)) => Some(r.iter().map(|x| mm(*x)).collect()),
                Some(Sample::Radar(d)) => Some(d.iter().map(|x| mm(x.range)).collect()),
                _ => None,
            })
            .collect();
        let ranges: Vec<Option<&[u16]>> = lists.iter().map(|l| l.as_deref()).collect();
        let cmd = [to_milli(self.wish.u[0]), to_milli(self.wish.u[1]), to_milli(self.wish.u[2])];
        let out = self.core.step(&Inputs { seq: self.seq, cmd, estop: self.estop, wheels: &wheels, motion, ranges: &ranges });
        self.sent = Command { u: [out.cmd[0] as f32 / FULL as f32, out.cmd[1] as f32 / FULL as f32, out.cmd[2] as f32 / FULL as f32] };
        self.report = SafetyReport { brake_proven: out.report.brake_proven, ceiling: out.report.ceiling as f32 / 1000.0, speed: out.report.speed as f32 / 1000.0,
            decel: out.report.decel as f32 / 1000.0,
            limit: match out.report.limit {
                hh_safety::Limit::Unproven => 0,
                hh_safety::Limit::Posted => 1,
                hh_safety::Limit::Experience => 2,
                hh_safety::Limit::Sight => 3,
                hh_safety::Limit::Cornering => 4,
                hh_safety::Limit::NoMotion => 5,
            },
            intervened: out.report.intervened, stopping: out.report.stopping };
        if out.report.intervened {
            self.interventions += 1;
        }
        self.core_out = Some(out);
        self.frame = Some(frame);
    }
}

/// How a run ended.
#[derive(Clone, Debug, PartialEq)]
pub enum Outcome {
    /// Far enough along the destination direction.
    Arrived,
    /// Touched something.
    Contact(hh_world::world::Contact),
    /// The driver would not drive this car.
    Refused(String),
    /// Still on the way when time ran out.
    Timeout,
    /// The driver saw no way forward for a long time.
    Stuck,
    /// Drove out of the town.
    Left,
}

impl Rig {
    /// Checks whether the run is over. `drive_limit` is the driving time allowed, in seconds.
    pub fn outcome(&self, drive_limit: f64) -> Option<Outcome> {
        if let Some(c) = self.world.contact {
            return Some(Outcome::Contact(c));
        }
        if let hh_driver::Status::Refused(why) = self.driver.status() {
            return Some(Outcome::Refused(why));
        }
        if self.world.progress() >= self.world.town.goal_progress {
            return Some(Outcome::Arrived);
        }
        if !self.world.town.inside(self.world.vehicle.rear_axle()) {
            return Some(Outcome::Left);
        }
        if let Some(t0) = self.driver.drove_from {
            let driven = (self.world.tick.saturating_sub(t0)) as f64 * hh_link::TICK_S as f64;
            if self.driver.drive.stuck > 20 * 25 {
                return Some(Outcome::Stuck);
            }
            if driven > drive_limit {
                return Some(Outcome::Timeout);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hh_driver::Status;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::vehicle::Role;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    fn rig(seed: u64) -> Rig {
        let t = Arc::new(town(seed, DevOpts { parked: 0.0 }));
        let mut rng = Rng::new(seed ^ 0xC0FFEE);
        let world = World::new(t, ordinary(&mut rng), seed, WorldOpts { cars: 0, pushy: 0.0 });
        Rig::new(world, true)
    }

    #[test]
    fn first_contact_on_ordinary_cars() {
        let mut ready = 0;
        let mut refused = 0;
        let mut contacts = 0;
        let mut off = 0;
        let n: u64 = std::env::var("HH_CARS").ok().and_then(|s| s.parse().ok()).unwrap_or(12);
        let mut times = Vec::new();
        let mut worst_curv: f32 = 0.0;
        for seed in 0..n {
            let mut r = rig(seed);
            let mut ticks = 0;
            while matches!(r.driver.status(), Status::Learning(_)) && ticks < 20 * 600 && r.world.contact.is_none() {
                r.step();
                ticks += 1;
            }
            let chan = r.world.design.spec.chan;
            let k = &r.driver.know;
            eprintln!("--- seed {seed}: {:?} after {:.0} s, {:.0} m, core interventions {}", r.driver.status(), r.world.time, r.world.distance(), r.interventions);
            for note in &r.driver.contact.notes {
                eprintln!("   [{:>6.1}s] {}", note.tick as f32 * 0.05, note.text);
            }
            if let Some(c) = r.world.contact {
                eprintln!("   CONTACT: {c:?}\n   phase {} v {:.2} pose {:?}", r.driver.contact.phase_name(), r.driver.odo.v, r.driver.odo.pose);
                contacts += 1;
                continue;
            }
            match r.driver.status() {
                Status::Driving => {
                    ready += 1;
                    let d = k.drive.unwrap();
                    let b = k.brake.unwrap();
                    let s = k.steer.unwrap();
                    assert_eq!(chan.role[d.ch], Role::Drive, "seed {seed}");
                    assert_eq!(chan.role[b.ch], Role::Brake, "seed {seed}");
                    assert_eq!(chan.role[s.ch], Role::Steer, "seed {seed}");
                    assert_eq!(d.sign as f64, chan.sign[d.ch], "seed {seed}: drive polarity");
                    assert_eq!(b.sign as f64, chan.sign[b.ch], "seed {seed}: brake polarity");
                    assert_eq!(s.sign as f64, chan.sign[s.ch], "seed {seed}: steering polarity");
                    let spec = &r.world.design.spec;
                    let true_max = (spec.steer.max_angle.tan() / spec.wheelbase) as f32;
                    eprintln!("   tightest curvature: believed {:.3}, true {:.3}", k.curvature_max, true_max);
                    let err = (k.curvature_max / true_max - 1.0).abs();
                    if err > 0.10 {
                        off += 1;
                        eprintln!("   NOTE seed {seed}: tightest turn off by {:.0} % with {} steering levels measured", err * 100.0, k.curvature.tried());
                    }
                    worst_curv = worst_curv.max(err);
                    times.push(r.world.time);
                }
                Status::Refused(_) => refused += 1,
                Status::Learning(_) => panic!("seed {seed}: still learning after ten minutes"),
            }
        }
        times.sort_by(|a, b| a.partial_cmp(b).unwrap());
        eprintln!("tightest turn off by more than a tenth: {off}");
        assert!(off * 10 <= n, "too many cars with a badly measured turning circle: {off} of {n}");
        assert!(worst_curv < 0.3, "worst turning circle error {worst_curv}");
        eprintln!("ready {ready}, refused {refused}, contacts {contacts} of {n}; learning time median {:.0} s, longest {:.0} s; worst curvature error {:.1} %", times.get(times.len() / 2).copied().unwrap_or(0.0), times.last().copied().unwrap_or(0.0), worst_curv * 100.0);
        assert_eq!(contacts, 0, "first contact must never touch anything");
        assert!(ready as u64 * 100 >= n * 92, "ordinary cars should be learnable: {ready} of {n}");
    }
}

#[cfg(test)]
mod trace {
    use super::*;
    use hh_driver::Status;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    /// Prints one line per second of a first contact. Run with `--ignored --nocapture`, seed in HH_SEED.
    #[test]
    #[ignore]
    fn trace_first_contact() {
        let seed: u64 = std::env::var("HH_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
        let from: f64 = std::env::var("HH_FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0);
        let t = Arc::new(town(seed, DevOpts { parked: 0.0 }));
        let mut rng = Rng::new(seed ^ 0xC0FFEE);
        let world = World::new(t.clone(), ordinary(&mut rng), seed, WorldOpts { cars: 0, pushy: 0.0 });
        let mut r = Rig::new(world, true);
        let y = &t.yard;
        eprintln!("yard half {:.1} x {:.1}, gate at {:?} dir {:.2}, start {:?} heading {:.2}", y.area.hx, y.area.hy, y.area.to_local(y.gate), y.gate_dir, y.area.to_local(y.start), y.start_heading);
        let mut k = 0;
        while matches!(r.driver.status(), Status::Learning(_)) && k < 20 * 500 && r.world.contact.is_none() {
            r.step();
            k += 1;
            if k % 20 == 0 && r.world.time >= from {
                let v = &r.world.vehicle;
                let p = y.area.to_local(v.rear_axle());
                let o = &r.driver.odo;
                eprintln!(
                    "t={:>5.0} true ({:>6.1},{:>6.1}) psi {:>5.2} v {:>5.2} | odo ({:>6.1},{:>6.1}) th {:>5.2} v {:>5.2} dir {:>2.0} | sent {:?} | {}",
                    r.world.time,
                    p.x,
                    p.y,
                    hh_world::geom::wrap(v.psi),
                    v.vx,
                    o.pose.p.x,
                    o.pose.p.y,
                    o.pose.th,
                    o.v,
                    o.dir,
                    r.sent.u.map(|u| (u * 100.0).round() / 100.0),
                    r.driver.contact.phase_name()
                );
            }
        }
        for note in &r.driver.contact.notes {
            eprintln!("   [{:>6.1}s] {}", note.tick as f32 * 0.05, note.text);
        }
        eprintln!("end: {:?} contact {:?}", r.driver.status(), r.world.contact);
        let spec = &r.world.design.spec;
        let k = &r.driver.know;
        eprintln!("spec: L {:.2} T {:.2} steer max {:.3} curve {:.2} rate {:.2} lag {:.2} delay {:.2} offset {:.4}; wheels {:?}", spec.wheelbase, spec.track, spec.steer.max_angle, spec.steer.curve, spec.steer.rate, spec.steer.lag, spec.steer.delay, spec.steer.offset, r.driver.senses.wheels.iter().map(|w| (w.pos, w.scale)).collect::<Vec<_>>());
        for (i, u) in k.curvature.levels.iter().enumerate() {
            let d = spec.steer.max_angle * (u.signum() as f64) * (u.abs() as f64).powf(spec.steer.curve) + spec.steer.offset;
            eprintln!("  steer {:>5.2}: believed {:>7.4} (n {:.0})  true {:>7.4}", u, k.curvature.value[i], k.curvature.n[i], d.tan() / spec.wheelbase);
        }
        eprintln!("  true wheel scale {:.4} m/tick", std::f64::consts::TAU * spec.wheel_radius / 48.0);
    }
}

#[cfg(test)]
mod trace_drive {
    use super::*;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    /// Prints one line per second of the drive after first contact. `--ignored --nocapture`, HH_SEED, HH_CARS_ON_ROAD.
    #[test]
    #[ignore]
    fn trace_drive() {
        let seed: u64 = std::env::var("HH_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
        let cars: usize = std::env::var("HH_TRAFFIC").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
        let every: u32 = std::env::var("HH_EVERY").ok().and_then(|s| s.parse().ok()).unwrap_or(20);
        let from: f64 = std::env::var("HH_FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0);
        let to: f64 = std::env::var("HH_TO").ok().and_then(|s| s.parse().ok()).unwrap_or(1e9);
        let stop_at: f64 = std::env::var("HH_STOP").ok().and_then(|s| s.parse().ok()).unwrap_or(1e9);
        let t = Arc::new(town(seed, DevOpts { parked: 0.0 }));
        let mut rng = Rng::new(seed ^ 0xC0FFEE);
        let world = World::new(t.clone(), ordinary(&mut rng), seed, WorldOpts { cars, pushy: 0.0 });
        let mut r = Rig::new(world, true);
        eprintln!("town bounds {:?} goal progress {:.0} dest heading {:.2} limit {:.1} m/s; yard gate {:?} dir {:.2}", t.bounds, t.goal_progress, t.dest_heading, t.speed_limit, t.yard.gate, t.yard.gate_dir);
        let mut out = None;
        let mut k = 0u32;
        let audit = std::env::var("HH_AUDIT").is_ok();
        let mut false_total = (0u32, 0u32, 0u32, 0u32);
        let mut plane_err = (0.0f32, 0.0f32, 0.0f64, 0.0f64);
        while out.is_none() && k < 20 * 900 && r.world.time < stop_at {
            r.step();
            k += 1;
            out = r.outcome(300.0);
            // Echoes the driver calls kerb or thing where the town has nothing at all.
            if r.driver.senses.new_scan && r.driver.drove_from.is_some() {
                let v = &r.world.vehicle;
                let (base, psi) = (v.rear_axle(), v.psi);
                let (mut kf, mut kt, mut tf, mut tt) = (0, 0, 0, 0);
                let mut worst = (0.0f32, hh_driver::math::V2::ZERO);
                for e in &r.driver.senses.echoes {
                    let kerb = e.class == hh_driver::sense::Class::Kerb;
                    let thing = e.class == hh_driver::sense::Class::Thing;
                    if !kerb && !thing {
                        continue;
                    }
                    let w = base + hh_world::geom::V2 { x: e.p.x as f64, y: e.p.y as f64 }.rot(psi);
                    let mut raised = false;
                    for a in 0..9 {
                        let off = if a == 8 { hh_world::geom::V2 { x: 0.0, y: 0.0 } } else { hh_world::geom::V2::from_angle(a as f64 * std::f64::consts::FRAC_PI_4) * 0.45 };
                        raised |= r.world.town.ground(w + off) > 0.0;
                    }
                    let empty = !raised && r.world.town.box_hits(&hh_world::geom::Obb::new(w, 0.6, 0.6, 0.0), 0.0, 4.0).is_none();
                    if kerb {
                        kt += 1;
                        kf += empty as u32;
                    } else {
                        tt += 1;
                        tf += empty as u32;
                    }
                    if empty && e.h > worst.0 {
                        worst = (e.h, e.p);
                    }
                }
                false_total = (false_total.0 + kf, false_total.1 + kt, false_total.2 + tf, false_total.3 + tt);
                {
                    // The plane in use against the true lean: pitch and roll errors, in milliradians.
                    let l = &r.driver.senses.lean;
                    let eb = (l.now.b + v.pitch as f32).abs() * 1000.0;
                    let ec = (l.now.c + v.roll as f32).abs() * 1000.0;
                    plane_err.0 = plane_err.0.max(eb);
                    plane_err.1 = plane_err.1.max(ec);
                    plane_err.2 += eb as f64;
                    plane_err.3 += 1.0;
                }
                if audit && r.world.time >= from && r.world.time <= to {
                    // Where the strip points sit against the true plane, by distance along the car.
                    let l = &r.driver.senses.lean;
                    let m = r.driver.senses.motion.as_ref().unwrap();
                    let prior = l.plane(m.ax_slow, m.ay_slow);
                    if let (Some(lid), Some(fr)) = (r.driver.senses.lidars.first(), r.frame.as_ref()) {
                        if let Some(Sample::Lidar(rg)) = fr.samples.get(lid.stream) {
                            let pts = lid.strip_points(rg, &prior);
                            let mut line = format!("   strip t={:.2} prior a {:.3} b {:.4} c {:.4} | now a {:.3} b {:.4} | n {}:", r.world.time, prior.a, prior.b, prior.c, l.now.a, l.now.b, pts.len());
                            for x0 in [-16.0f32, -12.0, -8.0, -4.0, 2.0, 4.0, 8.0, 12.0] {
                                let x1 = if x0 == -4.0 { -2.0 } else { x0 + 4.0 - if x0 == 2.0 { 2.0 } else { 0.0 } };
                                let mut res: Vec<f32> = pts.iter().filter(|p| p.0 >= x0 && p.0 < x1).map(|p| p.2 - prior.at(hh_driver::math::v2(p.0, p.1))).collect();
                                res.sort_by(|a, b| a.partial_cmp(b).unwrap());
                                if res.is_empty() {
                                    line += &format!(" [{x0:.0}: -]");
                                } else {
                                    line += &format!(" [{x0:.0}: {} {:.2}/{:.2}/{:.2}]", res.len(), res[0], res[res.len() / 2], res[res.len() - 1]);
                                }
                            }
                            eprintln!("{line}");
                        }
                    }
                }
                if audit && (kf + tf) > 0 && r.world.time >= from && r.world.time <= to {
                    let m = r.driver.senses.motion.as_ref().unwrap();
                    let l = &r.driver.senses.lean;
                    eprintln!("   audit t={:.1}: false kerb {kf}/{kt}, false thing {tf}/{tt}; worst h {:.2} at ({:.1},{:.1}); ax {:.2} ay {:.2}; plane now a {:.3} b {:.4} c {:.4} seen {}; true pitch {:.4} roll {:.4}", r.world.time, worst.0, worst.1.x, worst.1.y, m.ax_slow, m.ay_slow, l.now.a, l.now.b, l.now.c, l.seen.is_some(), v.pitch, v.roll);
                }
            }
            if r.driver.drove_from.is_some() && k % every == 0 && r.world.time >= from && r.world.time <= to {
                let v = &r.world.vehicle;
                let p = v.rear_axle();
                let d = &r.driver.drive;
                let why = d.decision.as_ref().map(|x| hh_driver::drive::say(&x.reason)).unwrap_or_default();
                let core = r.core_out.as_ref().map(|o| (o.report.ceiling, o.report.limit, o.report.why));
                if std::env::var("HH_GOAL").is_ok() {
                    // Where the route is heading, in town coordinates, and how far off the driver's idea
                    // of the destination direction is.
                    let o = &r.driver.odo;
                    let rot = hh_world::geom::wrap(v.psi - o.pose.th as f64);
                    let to_town = |q: hh_driver::math::V2| {
                        let rel = q - o.pose.p;
                        p + hh_world::geom::V2 { x: rel.x as f64, y: rel.y as f64 }.rot(rot)
                    };
                    let g = to_town(d.route.goal);
                    let mid = to_town(d.route.at(d.route.len() * 0.5).0);
                    let dest_err = hh_world::geom::wrap(d.dest.angle() as f64 + rot - t.dest_heading);
                    eprintln!("   goal ({:.0},{:.0}) via ({:.0},{:.0}); destination direction off by {:.2} rad; heading drift {:.2} rad", g.x, g.y, mid.x, mid.y, dest_err, rot);
                }
                eprintln!(
                    "t={:>5.0} at ({:>6.1},{:>6.1}) psi {:>5.2} v {:>5.2} prog {:>5.0} | odo v {:>5.2} route {:>4.0} m ops {:>6} | sent {:?} | core {:?} | {}",
                    r.world.time,
                    p.x,
                    p.y,
                    hh_world::geom::wrap(v.psi),
                    v.vx,
                    r.world.progress(),
                    r.driver.odo.v,
                    d.route.len(),
                    d.decision.as_ref().map_or(0, |x| x.ops.used),
                    r.sent.u.map(|u| (u * 100.0).round() / 100.0),
                    core,
                    why
                );
            }
        }
        for note in r.driver.contact.notes.iter().rev().take(2) {
            eprintln!("   [{:>6.1}s] {}", note.tick as f32 * 0.05, note.text);
        }
        eprintln!("outcome {:?} after {:.0} s, kerb strikes {}, interventions {}, ops peak {}, starved {} of {}", out, r.world.time, r.world.kerb_strikes, r.interventions, r.driver.drive.ops_peak, r.driver.drive.starved, r.driver.drive.decisions);
        {
            let l = &r.driver.senses.lean;
            let sp = &r.world.design.spec;
            eprintln!("false echoes while driving: kerb {} of {}, thing {} of {}; lean model pitch/ax {:.4} (true {:.4}) roll/ay {:.4} (true {:.4}) a/b {:.2}", false_total.0, false_total.1, false_total.2, false_total.3, l.b_per_ax, sp.susp.pitch_per_acc, l.c_per_ay, sp.susp.roll_per_acc, l.a_per_b);
            eprintln!("road plane against the true lean: worst pitch error {:.1} mrad, worst roll error {:.1} mrad, mean pitch error {:.2} mrad", plane_err.0, plane_err.1, plane_err.2 / plane_err.3.max(1.0));
        }
        if let Some(d) = &r.driver.drive.decision {
            eprintln!("last decision: tried {} safe {} accel {:.2} reason {:?}; core decel {:.2}; body {:?}", d.tried, d.safe, d.accel, d.reason, r.report.decel, r.driver.know.body);
            for f in &d.fan {
                eprintln!("   fan offset {:>5.2} free {:>5.1} safe {} chosen {} cost {:.1}", f.offset, f.free, f.safe, f.chosen, f.cost);
            }
            let o = &r.driver.odo;
            let g = &r.driver.drive.grid;
            for dx in [-1.0f32, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0] {
                let row: Vec<String> = [-2.5f32, -1.5, -0.8, 0.0, 0.8, 1.5, 2.5].iter().map(|dy| format!("{:.1}", g.clearance(o.pose.outward(hh_driver::math::v2(dx, *dy))))).collect();
                eprintln!("   clearance at x={dx:>4.1}: {row:?}");
            }
            eprintln!("   movers: {:?}", r.driver.drive.tracker.movers().map(|t| (t.id, r.driver.odo.pose.inward(t.p), t.v, t.r, t.age)).collect::<Vec<_>>());
        }
        // The local picture around the car, as the driver holds it. North of the frame is up.
        {
            let (origin, n, pic) = r.driver.drive.grid.picture(2);
            let o = &r.driver.odo;
            let cell = hh_driver::grid::CELL * 2.0;
            let cx = ((o.pose.p.x - origin.x) / cell) as i32;
            let cy = ((o.pose.p.y - origin.y) / cell) as i32;
            let route: Vec<(i32, i32)> = r.driver.drive.route.pts.iter().map(|p| (((p.x - origin.x) / cell) as i32, ((p.y - origin.y) / cell) as i32)).collect();
            let nose = o.pose.p + hh_driver::math::V2::from_angle(o.pose.th) * 3.0;
            let (nx, ny) = (((nose.x - origin.x) / cell) as i32, ((nose.y - origin.y) / cell) as i32);
            eprintln!("   picture ({} m per character), car C heading {:.2}, nose N, route o:", cell, o.pose.th);
            for y in (cy - 22..=cy + 22).rev() {
                let mut line = String::new();
                for x in cx - 30..=cx + 30 {
                    let ch = if (x, y) == (cx, cy) {
                        'C'
                    } else if (x, y) == (nx, ny) {
                        'N'
                    } else if route.contains(&(x, y)) {
                        'o'
                    } else if x < 0 || y < 0 || x >= n as i32 || y >= n as i32 {
                        '?'
                    } else {
                        match pic[y as usize * n + x as usize] {
                            0 => ' ',
                            1 => ',',
                            2 => '.',
                            3 => 'k',
                            _ => '#',
                        }
                    };
                    line.push(ch);
                }
                eprintln!("   |{line}|");
            }
        }
        for w in r.driver.drive.log.iter().take(60) {
            eprintln!("   why [{:>6.1}s] v {:>4.1} a {:>5.2}: {}", w.tick as f32 * 0.05, w.speed, w.accel, hh_driver::drive::say(&w.reason));
        }
    }
}

#[cfg(test)]
mod batch {
    use super::*;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    /// Whole runs, one line each: first contact, then the drive. `--ignored --nocapture`,
    /// HH_FROM_SEED, HH_RUNS, HH_TRAFFIC, HH_PARKED.
    #[test]
    #[ignore]
    fn drive_batch() {
        let first: u64 = std::env::var("HH_FROM_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
        let runs: u64 = std::env::var("HH_RUNS").ok().and_then(|s| s.parse().ok()).unwrap_or(8);
        let cars: usize = std::env::var("HH_TRAFFIC").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
        let parked: f64 = std::env::var("HH_PARKED").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0);
        let mut tally: std::collections::BTreeMap<String, u32> = Default::default();
        for seed in first..first + runs {
            let t = Arc::new(town(seed, DevOpts { parked }));
            let mut rng = Rng::new(seed ^ 0xC0FFEE);
            let world = World::new(t.clone(), ordinary(&mut rng), seed, WorldOpts { cars, pushy: 0.0 });
            let mut r = Rig::new(world, true);
            let mut out = None;
            let mut k = 0u32;
            let mut top: f64 = 0.0;
            while out.is_none() && k < 20 * 1200 {
                r.step();
                k += 1;
                out = r.outcome(420.0);
                if r.driver.drove_from.is_some() {
                    top = top.max(r.world.vehicle.vx);
                }
            }
            let out = out.unwrap_or(Outcome::Timeout);
            let name = match &out {
                Outcome::Arrived => "arrived",
                Outcome::Contact(_) => "contact",
                Outcome::Refused(_) => "refused",
                Outcome::Timeout => "timeout",
                Outcome::Stuck => "stuck",
                Outcome::Left => "left",
            };
            *tally.entry(name.to_string()).or_default() += 1;
            let drove = r.driver.drove_from.map_or(0.0, |t0| (r.world.tick - t0) as f64 * 0.05);
            let p = r.world.vehicle.rear_axle();
            let why = r.driver.drive.decision.as_ref().map(|d| hh_driver::drive::say(&d.reason)).unwrap_or_default();
            eprintln!(
                "seed {seed:>3}: {name:<8} progress {:>4.0} of {:>4.0}, drove {:>4.0} s, top {:>4.1} of {:>4.1} m/s, kerb strikes {}, core cut in {:>4}, backed up {}, flips {}, at ({:.0},{:.0}) | {} {}",
                r.world.progress(),
                t.goal_progress,
                drove,
                top,
                t.speed_limit,
                r.world.kerb_strikes,
                r.interventions,
                r.driver.drive.backups,
                r.driver.odo.flips,
                p.x,
                p.y,
                why,
                match &out {
                    Outcome::Contact(c) => format!("{c:?}"),
                    Outcome::Refused(w) => w.clone(),
                    _ => String::new(),
                }
            );
        }
        eprintln!("tally: {tally:?}");
    }
}
