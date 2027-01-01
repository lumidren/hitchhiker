//! Driving: the loop that keeps the local picture, picks where to head, asks the futures engine
//! what to do, and turns the answer into steering, drive and brake.

use crate::backup;
use crate::contact::Act;
use crate::futures::{self, Cap, Decision, Ghost, Limits, Mover, Outline, Reason, Want};
use crate::grid::{Grid, Near};
use crate::know::Knowledge;
use crate::math::*;
use crate::odom::Odo;
use crate::route::{self, Crumbs, Ends, Route};
use crate::hidden::{self, View};
use crate::sense::{Class, Senses};
use crate::tracks::{Doppler, Tracker};
use hh_link::{Frame, SafetyReport, Sample, Told, TICK_S};

/// Speed for edging out where the view is blocked, m/s.
const CRAWL: f32 = 1.2;

/// One entry of the log of decisions: when, why, how fast.
#[derive(Clone, Debug, PartialEq)]
pub struct Why {
    pub tick: u32,
    pub reason: Reason,
    pub speed: f32,
    pub accel: f32,
    /// Options tried and options that kept an escape.
    pub tried: u32,
    pub safe: u32,
}

#[derive(Clone, Debug)]
pub struct Drive {
    pub grid: Grid,
    pub near: Near,
    pub tracker: Tracker,
    pub view: View,
    /// Traffic assumed to be coming where the car cannot see.
    pub unseen: Vec<Mover>,
    /// Ticks spent waiting for something nobody has seen.
    held: u32,
    /// Ticks left of edging out past a blind corner.
    crawl: u32,
    pub route: Route,
    pub crumbs: Crumbs,
    pub ends: Ends,
    pub decision: Option<Decision>,
    pub ghosts: Vec<Ghost>,
    /// Direction of the destination in the frame the car started in, and where the car set out from.
    pub dest: V2,
    pub line: V2,
    last: Option<(f32, f32)>,
    route_tick: u32,
    v_ref: f32,
    /// Curvature last asked for.
    curv_cmd: f32,
    braking: bool,
    /// How much higher the safety core reads the speed than the driver does.
    core_ratio: f32,
    /// Every change of reason, oldest first.
    pub log: Vec<Why>,
    /// Ticks spent with nowhere to go.
    pub stuck: u32,
    /// The most operations a decision has used, and how many decisions ran out of budget.
    pub ops_peak: u32,
    pub starved: u32,
    pub decisions: u32,
    /// Counted operations of perception per scan, at its worst.
    pub see_ops_peak: u32,
    /// Ticks spent standing with nothing moving in the way, and where a back-up began.
    pub jam: u32,
    backing: Option<(backup::Plan, f32)>,
    /// Times the car has had to back up.
    pub backups: u32,
}

impl Drive {
    pub fn new(dest_heading: f32) -> Drive {
        Drive {
            grid: Grid::new(V2::ZERO),
            near: Near::default(),
            tracker: Tracker::default(),
            view: View::default(),
            unseen: Vec::new(),
            held: 0,
            crawl: 0,
            route: Route::default(),
            crumbs: Crumbs::default(),
            ends: Ends::default(),
            decision: None,
            ghosts: Vec::new(),
            dest: V2::from_angle(dest_heading),
            line: V2::ZERO,
            last: None,
            route_tick: 0,
            v_ref: 0.0,
            curv_cmd: 0.0,
            braking: false,
            core_ratio: 1.1,
            log: Vec::new(),
            stuck: 0,
            ops_peak: 0,
            starved: 0,
            decisions: 0,
            see_ops_peak: 0,
            jam: 0,
            backing: None,
            backups: 0,
        }
    }

    /// Keeps the local picture up to date. Runs every frame, also while the car is being met.
    pub fn see(&mut self, s: &Senses, o: &Odo, frame: &Frame, tick: u32) {
        if !s.new_scan {
            return;
        }
        self.grid.follow(o.pose.p);
        let eyes: Vec<V2> = s.lidars.iter().map(|l| v2(l.mount.pos[0], l.mount.pos[1])).collect();
        self.grid.heights = s.lidars.iter().map(|l| l.mount.pos[2]).collect();
        let moving = self.radar(s, o, frame);
        self.tracker.update(&s.echoes, &moving, &o.pose, &self.grid, tick, 2.0 * TICK_S);
        // What moves is followed as a mover. It must not also be drawn as a wall.
        let mut echoes = s.echoes.clone();
        for e in echoes.iter_mut().filter(|e| e.class == Class::Thing) {
            if self.tracker.owns(o.pose.outward(e.p)) {
                e.class = Class::Far;
            }
        }
        self.grid.take(&echoes, &o.pose, &eyes, tick);
        self.grid.measure();
        self.near.take(&echoes, &o.pose, &self.grid, tick);
        // The highest lidar has the best view.
        if let Some(top) = (0..s.lidars.len()).filter(|i| s.lidars[*i].silent < 6).max_by(|a, b| self.grid.heights[*a].total_cmp(&self.grid.heights[*b])) {
            self.view.take(&s.echoes, &o.pose, eyes[top], top as u8);
        }
        self.see_ops_peak = self.see_ops_peak.max(self.grid.ops + self.tracker.ops);
    }

    /// Radar echoes with the car's own motion taken out of their range rate.
    fn radar(&self, s: &Senses, o: &Odo, frame: &Frame) -> Vec<Doppler> {
        let mut out = Vec::new();
        for (i, m) in s.radars() {
            let Some(Sample::Radar(dets)) = frame.samples.get(i) else { continue };
            let at = v2(m.pos[0], m.pos[1]);
            // Velocity of the sensor itself, vehicle frame.
            let vs = v2(o.v - o.w * at.y, o.w * at.x);
            for d in dets {
                let u = V2::from_angle(m.yaw() + d.bearing);
                let speed = d.speed + vs.dot(u);
                if d.snr > 8.0 {
                    out.push(Doppler { p: o.pose.outward(at + u * d.range), u: u.rot(o.pose.th), speed });
                }
            }
        }
        out
    }

    fn limits(&mut self, k: &Knowledge, o: &Odo, safety: &SafetyReport, told: &Told) -> Limits {
        // The safety core cuts in on its own reading of the speed, which runs high. Stay under it.
        if o.v > 2.0 && safety.speed > 1.0 {
            self.core_ratio += 0.05 * ((safety.speed / o.v).clamp(0.9, 1.4) - self.core_ratio);
        }
        let core = safety.ceiling * 0.94 / self.core_ratio.max(1.0);
        let mut v_cap = told.speed_limit;
        let mut cap = Cap::Posted;
        if core < v_cap {
            v_cap = core;
            cap = match safety.limit {
                3 => Cap::Sight(safety.ceiling),
                5 => Cap::Degraded,
                _ => Cap::Proven(k.braked_from),
            };
        }
        let d_sure = k.decel_sure().max(0.5);
        // Sideways grip has the same tyres under it as braking. Use no more than has been shown, and
        // stay inside what the safety core allows by its own, more cautious, numbers.
        let lat = (0.45 * d_sure).min(2.5).min(0.55 * safety.decel / (self.core_ratio * self.core_ratio).max(1.0)).max(0.4);
        let top_accel = k.accel.curve(true).at(1.0).max(0.3);
        let dead = k.brake_dead + 0.08;
        Limits {
            v_cap: v_cap.max(0.0),
            cap,
            a_go: (0.7 * top_accel).min(1.6),
            d_ease: (0.3 * d_sure).min(1.6),
            d_firm: (0.55 * d_sure).min(3.2),
            d_sure,
            dead,
            dead_worst: dead + 2.0 * k.brake_dead_sd + 0.1,
            lat,
            curv_max: k.curvature_max,
        }
    }

    /// Looks again at where to head. The first metres of the old route are kept as long as they are
    /// still good, and the search starts from their far end: a route that starts afresh at the car
    /// twice a second makes a car wander.
    fn replan(&mut self, k: &Knowledge, o: &Odo, body: &Outline, tick: u32) {
        let (half, wheel) = (body.half + 0.25, body.wheel + 0.25);
        let (s0, off) = if self.route.is_empty() { (0.0, 0.0) } else { self.route.project(o.pose.p) };
        let short = self.route.is_empty() || self.route.len() - s0 < 14.0;
        if tick.saturating_sub(self.route_tick) < if short { 4 } else { 10 } {
            return;
        }
        self.route_tick = tick;
        let prev = if self.route.is_empty() { None } else { Some(self.route.aim) };
        let ask = |pose: Pose, front: f32, d: &Drive| route::plan(&route::Ask { grid: &d.grid, pose, half, wheel, front, dest: d.dest, line: d.line, prev_goal: prev, curv_max: k.curvature_max, crumbs: &d.crumbs, ends: &d.ends.at });
        // How much of the old route is still good.
        let keep = 4.0 + 1.3 * o.v.max(0.0);
        let mut good = !self.route.is_empty() && off.abs() < 1.2 && self.route.len() - s0 > keep + 2.0;
        if good {
            let mut s = s0;
            while s < s0 + keep + body.front {
                let (p, _) = self.route.at(s);
                if self.grid.clearance(p) < wheel || self.grid.clearance_thing(p) < half {
                    good = false;
                    break;
                }
                s += 0.8;
            }
            let (_, h) = self.route.at(s0);
            good &= wrap(h - o.pose.th).abs() < 0.6;
        }
        let mut r = Route { stuck: true, ..Route::default() };
        if good {
            let (p, h) = self.route.at(s0 + keep);
            let tail = ask(Pose { p, th: h }, 1.0, self);
            if !tail.stuck && !tail.is_empty() {
                r = self.route.stitch(s0 - 1.0, s0 + keep, tail);
            }
        }
        if r.stuck {
            r = ask(o.pose, body.front, self);
        }
        if r.stuck && o.v < 0.3 {
            // Nothing with the margins one would like. Standing still, look for a way that is merely
            // wide enough. The futures engine measures the gap itself before the car moves.
            r = route::plan(&route::Ask { grid: &self.grid, pose: o.pose, half: half - 0.3, wheel: wheel - 0.3, front: body.front, dest: self.dest, line: self.line, prev_goal: prev, curv_max: 0.0, crumbs: &self.crumbs, ends: &self.ends.at });
        }
        if !r.stuck && !r.is_empty() {
            self.ends.update(&self.grid, &r.edges);
            self.route = r;
        } else if short {
            self.route = Route { stuck: true, ..Route::default() };
        }
    }

    /// Backs up along a planned arc. Returns `None` once done.
    fn back_up(&mut self, k: &Knowledge, o: &Odo, body: &Outline) -> Option<Act> {
        let (p, from) = self.backing?;
        let gone = o.dist - from;
        let busy = self.tracker.movers().any(|t| t.p.dist(o.pose.p) < 7.0 && o.pose.inward(t.p).x < 1.0);
        // Somebody may have pulled up behind since the plan was made.
        let left = (p.dist - gone).min(backup::open(&self.near, &o.pose, body, p.curv, 3.0));
        // The brake takes a moment: stop asking for speed a little early.
        if left < o.v.abs() * (k.drive_dead + 0.2) || busy {
            if o.v.abs() < 0.15 {
                self.backing = None;
                self.jam = 0;
                self.route = Route::default();
                self.route_tick = 0;
                self.last = None;
                return None;
            }
            return Some(Act::Roles { steer: k.steer_for(p.curv, 0.0), drive: 0.0, brake: k.brake_for(1.5) });
        }
        let want = 0.9 * (backup::SPEED - o.v.abs());
        let drive = if want > -k.coast { -k.drive_for(want, 0.0) } else { 0.0 };
        Some(Act::Roles { steer: k.steer_for(p.curv, 0.0), drive, brake: 0.0 })
    }

    /// One frame of driving.
    pub fn step(&mut self, _s: &Senses, k: &Knowledge, o: &Odo, safety: &SafetyReport, told: &Told, tick: u32) -> Act {
        // The wheels are where their sensors are, plus a tyre. If no wheel has been located the
        // whole believed width has to stay off the kerb.
        let wheel = if k.body.half_min > 0.3 { (k.body.half_min + 0.12).min(k.body.half_width) } else { k.body.half_width };
        let body = Outline { front: k.body.front, rear: k.body.rear, half: k.body.half_width, wheel };

        if let Some((p, _)) = self.backing {
            self.note(tick, Reason::Backing(p.dist), o.v, 0.0, 0, 0);
            if let Some(act) = self.back_up(k, o, &body) {
                return act;
            }
        }
        // Driving forwards, the car must not be going backwards. If it seems to be, whatever the
        // reason, stop and look again.
        if o.v < -0.3 {
            self.note(tick, Reason::WrongWay, o.v, 0.0, 0, 0);
            return Act::Roles { steer: 0.0, drive: 0.0, brake: k.brake_for(3.0).max(0.4) };
        }

        self.crumbs.drop_at(o.pose.p);
        self.replan(k, o, &body, tick);

        // Standing with nothing moving in the way for a while: waiting will not help.
        let waiting = !self.route.is_empty()
            && match self.decision.as_ref().map(|d| d.reason) {
                // Giving way to something that stands itself leads nowhere.
                Some(Reason::Yield { id, .. }) => self.tracker.movers().any(|t| t.id == id),
                Some(Reason::Hidden { .. }) => true,
                _ => false,
            };
        if o.v.abs() < 0.2 && !waiting {
            self.jam += 1;
        } else if o.v > 0.6 {
            self.jam = 0;
        }
        if self.jam >= 40 && self.jam % 20 == 0 && o.v.abs() < 0.1 {
            let toward = if self.route.is_empty() { self.dest } else { (self.route.at(12.0).0 - o.pose.p).norm() };
            let busy: Vec<V2> = self.tracker.movers().map(|t| t.p).collect();
            if let Some(p) = backup::plan(&self.grid, &self.near, &o.pose, &body, k.curvature_max, toward, &busy) {
                self.backing = Some((p, o.dist));
                self.backups += 1;
                return Act::Roles { steer: k.steer_for(p.curv, 0.0), drive: 0.0, brake: 0.3 };
            }
        }

        if self.route.is_empty() {
            self.stuck += 1;
            self.note(tick, Reason::Stuck, o.v, 0.0, 0, 0);
            return Act::Roles { steer: 0.0, drive: 0.0, brake: if o.v > 0.3 { k.brake_for(2.5) } else { 0.3 } };
        }
        if o.v > 0.6 {
            self.stuck = 0;
        }

        // Decide ten times a second.
        if tick % 2 == 0 || self.decision.is_none() {
            let mut lim = self.limits(k, o, safety, told);
            let mut movers: Vec<Mover> = self
                .tracker
                .users()
                // One that stands keeps its outline: a hint of speed along the way it was going.
                .map(|t| Mover { id: t.id, p: t.p, v: if t.moving() { t.v } else { t.dir * 0.21 }, hl: t.hl, hw: t.hw, hidden: false })
                .collect();
            // Nearest first, so that a budget that runs short is spent on what matters.
            movers.sort_by(|a, b| a.p.dist(o.pose.p).total_cmp(&b.p.dist(o.pose.p)));
            movers.truncate(8);
            // Traffic nobody has seen. Waiting at a blind corner does not open the view. After a few
            // seconds in which nothing came the car edges out at a crawl, as a person does, so that
            // it can see and be seen.
            let held = matches!(self.decision.as_ref().map(|d| d.reason), Some(Reason::Hidden { .. })) && o.v < 0.5;
            self.held = if held { self.held + 2 } else { self.held.saturating_sub(1) };
            if self.held > 80 {
                self.held = 0;
                self.crawl = 80;
            }
            self.crawl = self.crawl.saturating_sub(2);
            let (s0, _) = self.route.project(o.pose.p);
            self.unseen = if self.crawl > 0 { Vec::new() } else { hidden::traffic(&self.view, &self.grid, &self.route, s0 + body.front, s0 + 12.0 + 3.0 * o.v.max(0.0), told.speed_limit) };
            movers.extend(self.unseen.iter().copied());
            if self.crawl > 0 && lim.v_cap > CRAWL {
                lim.v_cap = CRAWL;
                lim.cap = Cap::Blind;
            }
            let curv_now = if o.v > 0.7 { o.w / o.v } else { self.curv_cmd };
            let d = futures::decide(&Want { route: &self.route, pose: o.pose, v: o.v.max(0.0), a_now: o.a, grid: &self.grid, near: &self.near, movers: &movers, ghosts: &self.ghosts, lim, body, last: self.last, curv_now, steer_dead: k.steer_dead });
            self.last = Some((d.offset, d.accel));
            self.ops_peak = self.ops_peak.max(d.ops.used);
            self.decisions += 1;
            if d.ops.starved {
                self.starved += 1;
            }
            self.v_ref = o.v.max(0.0);
            self.note(tick, d.reason, o.v, d.accel, d.tried, d.safe);
            self.decision = Some(d);
        }
        let d = self.decision.as_ref().unwrap();

        // Steering: the rule the futures were played with, from where the car will be when the
        // steering has answered.
        let ahead = Pose { p: o.pose.p + V2::from_angle(o.pose.th + 0.5 * o.w * k.steer_dead) * (o.v * k.steer_dead), th: wrap(o.pose.th + o.w * k.steer_dead) };
        let (s0, _) = self.route.project(ahead.p);
        let (curv, _) = futures::pursue(&self.route, d.offset, &ahead, o.v, k.curvature_max, s0);
        self.curv_cmd = curv;
        let steer = k.steer_for(curv, o.v);

        // Pedals: follow the speed the chosen acceleration implies.
        self.v_ref = (self.v_ref + d.accel * TICK_S).max(0.0);
        let want = d.accel + 0.9 * (self.v_ref - o.v);
        let emergency = matches!(d.reason, Reason::NoEscape(_));
        let coasting = -(k.coast + k.drag * o.v * o.v);
        // Switch between pedals with a little slack, so that they do not chatter.
        if emergency || want < coasting - if self.braking { 0.05 } else { 0.35 } {
            self.braking = true;
        } else if want > coasting + 0.1 {
            self.braking = false;
        }
        if o.v < 0.25 && d.accel <= 0.05 {
            // Standing, and meant to: hold the car.
            return Act::Roles { steer, drive: 0.0, brake: 0.3 };
        }
        if emergency {
            return Act::Roles { steer, drive: 0.0, brake: k.brake_for(100.0) };
        }
        if self.braking {
            Act::Roles { steer, drive: 0.0, brake: k.brake_for(-want) }
        } else {
            Act::Roles { steer, drive: k.drive_for(want, o.v), brake: 0.0 }
        }
    }

    fn note(&mut self, tick: u32, reason: Reason, speed: f32, accel: f32, tried: u32, safe: u32) {
        let same = self.log.last().map_or(false, |w| std::mem::discriminant(&w.reason) == std::mem::discriminant(&reason));
        if !same {
            if self.log.len() >= 4000 {
                self.log.remove(0);
            }
            self.log.push(Why { tick, reason, speed, accel, tried, safe });
        }
    }
}

fn whereabouts(bearing: f32) -> &'static str {
    let deg = bearing.to_degrees();
    if deg.abs() < 20.0 {
        "ahead"
    } else if deg.abs() > 150.0 {
        "behind"
    } else if deg > 0.0 {
        if deg < 70.0 {
            "ahead on the left"
        } else {
            "on the left"
        }
    } else if deg > -70.0 {
        "ahead on the right"
    } else {
        "on the right"
    }
}

/// The reason for a decision, in plain words.
pub fn say(r: &Reason) -> String {
    let kmh = |v: f32| (v * 3.6).round();
    match r {
        Reason::Cruise => "Cruising: nothing in the way.".into(),
        Reason::Accelerate => "Speeding up: the road ahead is clear.".into(),
        Reason::Capped(Cap::Posted) => "Holding the speed limit.".into(),
        Reason::Capped(Cap::Proven(v)) => format!("Holding back: I have only proven my brake from {} km/h.", kmh(*v)),
        Reason::Capped(Cap::Sight(v)) => format!("Holding {} km/h: that is what I can stop from within what my sensors show.", kmh(*v)),
        Reason::Capped(Cap::Grip) => "Holding back: I have no recent proof of grip here.".into(),
        Reason::Capped(Cap::Blind) => "Edging out slowly: I cannot see into the side road.".into(),
        Reason::Capped(Cap::Degraded) => "Holding back: I have lost sensors.".into(),
        Reason::Bend(v) => format!("Slowing for the bend: {} km/h is what my proven grip allows.", kmh(*v)),
        Reason::RoadEnds(d) => format!("Slowing: the clear road ends in {d:.0} m."),
        Reason::Tight(v) => format!("Passing close to something: {} km/h is what the gap allows.", kmh(*v)),
        Reason::Unsure(d) => format!("Holding back: I can only tell road from pavement for the next {d:.0} m."),
        Reason::Yield { bearing, dist, .. } => format!("Giving way: something moving {}, {dist:.0} m off.", whereabouts(*bearing)),
        Reason::Hidden { kind, bearing, dist, .. } => {
            let what = match kind {
                0 => "a person",
                1 => "a cyclist",
                _ => "a vehicle",
            };
            format!("Slowing: possible {what} in the blind spot {}, {dist:.0} m off.", whereabouts(*bearing))
        }
        Reason::Around(o) => format!("Moving {} to pass something.", if *o > 0.0 { "left" } else { "right" }),
        Reason::NoEscape(b) => match b {
            futures::Block::Road(d) => format!("Braking hard: I could not have stopped before what is {d:.0} m ahead."),
            futures::Block::Mover(_) => "Braking hard: something moving has left me no room to stop.".into(),
            futures::Block::Ghost(_) => "Braking hard: I am too fast for a blind spot.".into(),
            futures::Block::None => "Braking hard: no option keeps a safe stop.".into(),
        },
        Reason::Stuck => "Stopped: I see no way forward.".into(),
        Reason::Backing(d) => format!("Backing up {d:.0} m: there is no way forward from here."),
        Reason::WrongWay => "Stopping: I seem to be rolling backwards.".into(),
        Reason::Standing => "Standing.".into(),
    }
}
