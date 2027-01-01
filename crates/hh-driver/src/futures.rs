//! The futures engine.
//!
//! Before each decision it lays out a fan of paths, tries several ways of using the pedals on
//! each, and plays every combination forward through a handful of possible worlds: the car
//! answering late or braking worse than believed, other road users carrying on or stopping dead,
//! something coming out of a blind spot.
//!
//! Progress and comfort are only compared among options that keep an escape: after the next
//! step, a full stop must still be possible without touching anything, in every world tried.
//!
//! The engine counts its own arithmetic and stops expanding when a fixed budget is spent.
//! `docs/budget.md` says where the budget comes from.

use crate::grid::{Grid, Near};
use crate::math::*;
use crate::route::Route;

/// Counted operations allowed per decision.
pub const BUDGET: u32 = 600_000;
/// Spacing of path points, metres.
const DS: f32 = 0.5;
/// Time step of the rollouts and how far they look, seconds.
const DT: f32 = 0.25;
const HORIZON: f32 = 5.0;
/// Time between decisions.
pub const DECIDE_S: f32 = 0.1;

#[derive(Clone, Copy, Debug, Default)]
pub struct Ops {
    pub used: u32,
    /// True if the budget ran out before everything was tried.
    pub starved: bool,
}

impl Ops {
    fn spend(&mut self, n: u32) {
        self.used = self.used.saturating_add(n);
    }
    fn can(&mut self, n: u32) -> bool {
        if self.used.saturating_add(n) > BUDGET {
            self.starved = true;
            false
        } else {
            true
        }
    }
}

/// What sets the top speed right now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cap {
    /// The told speed limit.
    Posted,
    /// The safety core's ceiling: braking has only been proven from so fast.
    Proven(f32),
    /// The safety core's ceiling: the sensors can only be shown to see so far.
    Sight(f32),
    /// Grip that has not been confirmed lately.
    Grip,
    /// Edging out past a blind corner.
    Blind,
    /// Sensors lost.
    Degraded,
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub v_cap: f32,
    pub cap: Cap,
    /// Acceleration to ask for when there is room.
    pub a_go: f32,
    pub d_ease: f32,
    pub d_firm: f32,
    /// Deceleration that has actually been achieved, with a margin: the emergency stop.
    pub d_sure: f32,
    /// Time before a change of pedal takes effect: believed, and as bad as it might be.
    pub dead: f32,
    pub dead_worst: f32,
    /// Sideways acceleration to allow.
    pub lat: f32,
    /// Tightest curvature the steering can give.
    pub curv_max: f32,
}

/// The car's outline for checking: ahead of and behind the kinematic centre, and half its width.
#[derive(Clone, Copy, Debug)]
pub struct Outline {
    pub front: f32,
    pub rear: f32,
    pub half: f32,
    /// Half the width over the outside of the wheels. A kerb matters to the wheels, not to the
    /// bodywork that hangs over it.
    pub wheel: f32,
}

/// Something seen moving.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mover {
    pub id: u32,
    pub p: V2,
    pub v: V2,
    /// Half its length along the way it is going, and half its width.
    pub hl: f32,
    pub hw: f32,
    /// True if nobody has seen it: traffic that may be coming where the view is blocked.
    pub hidden: bool,
}

/// Something that might come out of a blind spot: where from, and how fast it is assumed to move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ghost {
    pub id: u32,
    pub p: V2,
    pub speed: f32,
    pub r: f32,
    /// 0 a person, 1 a cyclist, 2 a vehicle.
    pub kind: u8,
    /// How strongly this possibility is held, 0 to 1.
    pub caution: f32,
}

/// Why an option was thrown out, or why the car is doing what it does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Block {
    None,
    /// Something solid, or the end of what has been seen, this many metres along.
    Road(f32),
    Mover(u32),
    Ghost(u32),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reason {
    /// Nothing in the way.
    Cruise,
    Accelerate,
    /// Held back by the top speed, and what sets it.
    Capped(Cap),
    /// Slowing for a bend: the speed it allows.
    Bend(f32),
    /// Slowing because the clear road ends, in so many metres.
    RoadEnds(f32),
    /// Slowing to pass close to something: the speed the gap allows.
    Tight(f32),
    /// Holding back because the ground has only been confirmed as road this far ahead.
    Unsure(f32),
    /// Giving way to, or keeping clear of, something that moves. Its bearing in the car's frame.
    Yield { id: u32, bearing: f32, dist: f32 },
    /// Keeping a stop possible in front of something that might come out of a blind spot.
    Hidden { id: u32, kind: u8, bearing: f32, dist: f32 },
    /// Going round something: positive is to the left.
    Around(f32),
    /// No option keeps an escape. Stopping as hard as has been proven.
    NoEscape(Block),
    /// Nowhere to go.
    Stuck,
    /// Backing up to get out of a corner, so many metres.
    Backing(f32),
    /// The car seems to be rolling the wrong way.
    WrongWay,
    /// Standing.
    Standing,
}

/// One path of the fan, for showing.
#[derive(Clone, Debug)]
pub struct FanPath {
    pub pts: Vec<V2>,
    pub offset: f32,
    /// Metres of it that are free.
    pub free: f32,
    /// At least one way of driving it keeps an escape.
    pub safe: bool,
    pub chosen: bool,
    pub cost: f32,
}

#[derive(Clone, Debug)]
pub struct Decision {
    /// Points of the chosen path, half a metre apart, from the car onwards.
    pub path: Vec<V2>,
    /// Acceleration to ask for until the next decision.
    pub accel: f32,
    /// Sideways offset from the route that the chosen path settles on.
    pub offset: f32,
    pub reason: Reason,
    pub fan: Vec<FanPath>,
    pub ops: Ops,
    /// Options tried, and how many of them kept an escape.
    pub tried: u32,
    pub safe: u32,
    /// Worlds each option was played through.
    pub worlds: u32,
}

pub struct Want<'a> {
    pub route: &'a Route,
    pub pose: Pose,
    pub v: f32,
    /// Acceleration acting right now.
    pub a_now: f32,
    pub grid: &'a Grid,
    /// Exact points close by, for creeping past things.
    pub near: &'a Near,
    pub movers: &'a [Mover],
    pub ghosts: &'a [Ghost],
    pub lim: Limits,
    pub body: Outline,
    /// Offset and commanded acceleration of the previous decision.
    pub last: Option<(f32, f32)>,
    /// Curvature the car is following right now, and how long the steering takes to answer.
    pub curv_now: f32,
    pub steer_dead: f32,
}

/// How far ahead the steering aims at a speed.
pub fn look_ahead(v: f32) -> f32 {
    (1.8 + 0.5 * v).clamp(2.5, 9.0)
}

/// The steering rule: aim at a point on the route, `offset` metres to its left, some way ahead.
/// The same rule steers the car and predicts where it will go, so what is predicted is this driver
/// in this car. Returns the curvature to ask for and where along the route the car is.
pub fn pursue(route: &Route, offset: f32, pose: &Pose, v: f32, curv_max: f32, s_hint: f32) -> (f32, f32) {
    let s = route.project_near(pose.p, s_hint);
    let ahead = (s + look_ahead(v)).min(route.len());
    let (q, h) = route.at(ahead);
    let aim = q + V2::from_angle(h).perp() * offset;
    let local = pose.inward(aim);
    let curv = 2.0 * local.y / local.len2().max(1.0);
    (curv.clamp(-curv_max, curv_max), s)
}

struct Path {
    pts: Vec<V2>,
    head: Vec<f32>,
    curv: Vec<f32>,
    offset: f32,
    /// Index of the first point the car cannot occupy.
    free: usize,
    /// Index up to which the ground under the path has been seen to be road.
    road: usize,
    /// Smallest room to spare beside the car over the first stretch.
    clear: f32,
    /// Speed the room beside the car allows at each point.
    tight: Vec<f32>,
    /// Speed the car may have at each point.
    env: Vec<f32>,
    /// What sets the envelope at its tightest point ahead.
    env_why: Reason,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Profile {
    Go,
    Hold,
    Ease,
    Firm,
}

const PROFILES: [Profile; 4] = [Profile::Go, Profile::Hold, Profile::Ease, Profile::Firm];

/// Lays the path the car will really take if it steers for a line `offset` metres to the left of
/// the route: the steering rule, played forward through what has been learned of this car's
/// steering. A path the car cannot follow is never drawn, because this is the car following it.
fn lay(w: &Want, offset: f32, ops: &mut Ops) -> Option<Path> {
    let route = w.route;
    let (s0, _) = route.project(w.pose.p);
    let length = (w.v * 3.2 + 9.0).clamp(12.0, 45.0).min(route.len() - s0);
    if length < 3.0 {
        return None;
    }
    let n = (length / DS) as usize + 1;
    let v = w.v.max(1.5);
    // The steering answers late and then moves at its own pace. Half of the measured answer time is
    // taken as nothing happening, and swinging from straight to full lock as taking one and a half.
    let hold = 0.5 * w.steer_dead * v;
    let slew_time = 1.5 * w.steer_dead + 0.1;
    let curv_max = if w.lim.curv_max > 0.0 { w.lim.curv_max } else { 0.2 };
    let mut pose = w.pose;
    let mut k = w.curv_now.clamp(-curv_max, curv_max);
    let mut s = s0;
    let mut pts = Vec::with_capacity(n);
    let mut head = Vec::with_capacity(n);
    let mut curv = Vec::with_capacity(n);
    let slew = curv_max * DS / (v * slew_time);
    for i in 0..n {
        pts.push(pose.p);
        head.push(pose.th);
        curv.push(k);
        let (want, at) = pursue(route, offset, &pose, v, curv_max, s);
        s = at;
        if i as f32 * DS >= hold {
            k += (want - k).clamp(-slew, slew);
        }
        let mid = pose.th + 0.5 * k * DS;
        pose.p = pose.p + V2::from_angle(mid) * DS;
        pose.th = wrap(pose.th + k * DS);
    }
    ops.spend(60 + n as u32 * 85);
    Some(Path { pts, head, curv, offset, free: n, road: n, clear: 8.0, tight: Vec::new(), env: Vec::new(), env_why: Reason::Cruise })
}

/// A blocked cell is a square: its corner is this much nearer than its centre.
const CORNER: f32 = 0.3;

/// Marks how far along the path the car stays clear of everything solid, and how fast the room
/// beside it lets it go.
///
/// The bodywork must clear what stands up. The wheels must clear kerbs. Only the part of the car
/// from the kinematic centre forwards is checked: what is behind it follows through space the
/// front has already passed. And the car is where it is: if it is already closer to something than
/// it should be, a path is not thrown out for starting there, only for getting closer still.
fn check_static(p: &mut Path, grid: &Grid, near: Option<&Near>, body: &Outline, ops: &mut Ops) {
    let hard_thing = body.half + CORNER;
    let hard_kerb = body.wheel + CORNER;
    let r = body.half + 0.2;
    let span = body.front;
    let k = ((span / (1.2 * r)).ceil() as usize).clamp(2, 5);
    let n = p.pts.len();
    p.free = n;
    p.tight = vec![f32::INFINITY; n];
    // Room around the car at a point of the path: to anything blocked, and to what stands up.
    let room = |i: usize| -> (f32, f32) {
        let dir = V2::from_angle(p.head[i]);
        let at = p.pts[i];
        let mut any = f32::INFINITY;
        let mut thing = f32::INFINITY;
        for j in 0..k {
            let c = at + dir * ((span - r * 0.6).max(0.0) * j as f32 / (k - 1) as f32);
            any = any.min(grid.clearance(c));
            thing = thing.min(grid.clearance_thing(c));
        }
        (any, thing)
    };
    let (now_any, now_thing) = room(0);
    let need_thing = hard_thing.min(now_thing - 0.1).max(0.0);
    let need_kerb = hard_kerb.min(now_any - 0.1).max(0.0);
    for i in 0..n {
        let (any, thing) = room(i);
        ops.spend(k as u32 * 30 + 24);
        if any < need_kerb || thing < need_thing {
            // The squares say no. Going slowly, close by, ask the points themselves.
            let fits = match near {
                Some(n) if (i as f32) * DS < 7.0 && ops.can(n.len() as u32 * 16) => {
                    ops.spend(n.len() as u32 * 16);
                    let (t, k) = n.gaps(&Pose { p: p.pts[i], th: p.head[i] }, body.front, 0.0, body.half, body.wheel);
                    t > 0.25 && k > 0.12
                }
                _ => false,
            };
            if !fits {
                p.free = i;
                break;
            }
            p.tight[i] = 0.9;
            p.clear = p.clear.min(0.2);
            continue;
        }
        // Little room means little speed: 35 cm to spare beside the bodywork is worth 18 km/h.
        p.tight[i] = ((thing - hard_thing) / 0.07).min((any - hard_kerb) / 0.02).max(1.2);
        if (i as f32) * DS < 15.0 {
            p.clear = p.clear.min((thing - body.half).min(any - body.wheel));
        }
    }
    // How far ahead has the ground under this path been seen to be road? Ground rings sweep the
    // road in stripes, so a few metres between sightings are allowed.
    let mut last = 0usize;
    p.road = p.free;
    for i in 0..p.free {
        let nose = p.pts[i] + V2::from_angle(p.head[i]) * body.front;
        if grid.road_near(nose) {
            last = i;
        } else if (i - last) as f32 * DS > 4.0 {
            p.road = last;
            break;
        }
        ops.spend(40);
    }
}

/// The speed the car may have at each point of the path: within the top speed, slow enough for
/// each bend and each tight gap, and able to stop before the clear part ends.
fn envelope(p: &mut Path, lim: &Limits, ops: &mut Ops) {
    let n = p.pts.len();
    let mut env = vec![lim.v_cap; n];
    let mut why = vec![Reason::Capped(lim.cap); n];
    for i in 0..n {
        let k = p.curv[i].abs();
        if k > 1e-3 {
            let vb = (lim.lat / k).sqrt();
            if vb < env[i] {
                env[i] = vb;
                why[i] = Reason::Bend(vb);
            }
        }
        if p.tight[i] < env[i] {
            env[i] = p.tight[i];
            why[i] = Reason::Tight(p.tight[i]);
        }
    }
    // Stop a little short of where the outline would touch, or where the path runs out. The end of
    // the plan is not a wall: `Cruise` marks it.
    let blocked = p.free < n;
    let stop = if blocked { p.free.saturating_sub(3) } else { n - 1 };
    for i in stop..n {
        env[i] = 0.0;
        why[i] = if blocked { Reason::RoadEnds(p.free as f32 * DS) } else { Reason::Cruise };
    }
    // Slow down in time: gently for what is solid or tight, more firmly for the mere end of the plan.
    for i in (0..n - 1).rev() {
        let d = if matches!(why[i + 1], Reason::Cruise) { lim.d_firm } else { lim.d_ease };
        let reach = (env[i + 1] * env[i + 1] + 2.0 * d * DS).sqrt();
        if reach < env[i] {
            env[i] = reach;
            why[i] = why[i + 1];
        }
    }
    // Beyond where the ground has been seen to be road there may be a kerb and a pavement. The car
    // must be able to stop before it gets there, with the brake it has proven.
    if p.road + 4 < stop {
        let d = 0.8 * lim.d_sure;
        let edge = Reason::Unsure((p.road as f32) * DS);
        let mut cap = 0.0f32;
        for i in (0..=p.road).rev() {
            if cap < env[i] {
                env[i] = cap;
                why[i] = edge;
            }
            cap = (cap * cap + 2.0 * d * DS).sqrt();
        }
        for i in p.road + 1..n {
            env[i] = 0.0;
            why[i] = edge;
        }
    }
    ops.spend(n as u32 * 18);
    // What will hold the car back first, within the distance it covers in the next seconds.
    p.env_why = Reason::Cruise;
    let mut tight = f32::INFINITY;
    for i in 0..n.min(40) {
        if env[i] < tight - 0.05 && env[i] < lim.v_cap - 0.1 {
            tight = env[i];
            p.env_why = why[i];
        }
    }
    if matches!(p.env_why, Reason::Cruise) {
        p.env_why = Reason::Capped(lim.cap);
    }
    p.env = env;
}

fn env_at(p: &Path, s: f32) -> f32 {
    let i = ((s / DS) as usize).min(p.env.len().saturating_sub(1));
    p.env[i]
}

fn pose_at(p: &Path, s: f32) -> (V2, f32) {
    let x = (s / DS).max(0.0);
    let i = (x as usize).min(p.pts.len() - 2);
    let t = (x - i as f32).clamp(0.0, 1.0);
    (p.pts[i].lerp(p.pts[i + 1], t), p.head[i])
}

/// Where a mover is after `t` seconds if it carries on (`mode` 0) or brakes to a stop (`mode` 1).
fn mover_at(m: &Mover, mode: u8, t: f32) -> V2 {
    if mode == 0 {
        return m.p + m.v * t;
    }
    let sp = m.v.len();
    if sp < 0.05 {
        return m.p;
    }
    let ts = sp / 4.0;
    let tt = t.min(ts);
    m.p + m.v * (1.0 / sp) * (sp * tt - 2.0 * tt * tt)
}

/// Smallest gap between the car's outline at a pose and a disc.
fn gap(c: V2, h: f32, body: &Outline, q: V2, r: f32) -> f32 {
    let local = (q - c).rot(-h);
    let dx = (local.x - local.x.clamp(body.rear, body.front)).abs();
    let dy = (local.y.abs() - body.half).max(0.0);
    dx.hypot(dy) - r
}

/// Smallest gap between the car's outline and a mover that has got to `q`: the mover is a row of
/// discs along the way it is going.
fn gap_to(c: V2, h: f32, body: &Outline, m: &Mover, q: V2) -> f32 {
    let far = q.dist(c) - (body.front.max(-body.rear) + body.half + m.hl + m.hw);
    if far > 1.5 {
        return far;
    }
    let u = if m.v.len2() > 0.04 { m.v.norm() } else { V2::from_angle(h) };
    let reach = (m.hl - m.hw).max(0.0);
    let mut g = gap(c, h, body, q, m.hw);
    if reach > 0.3 {
        g = g.min(gap(c, h, body, q + u * reach, m.hw)).min(gap(c, h, body, q - u * reach, m.hw));
    }
    g
}

/// The acceleration a profile asks for, given where the car is on the path.
fn ask(profile: Profile, p: &Path, s: f32, v: f32, lim: &Limits) -> f32 {
    // Look ahead by the dead time: the pedal that is pushed now acts later.
    let target = env_at(p, s + v * lim.dead);
    let track = ((target - v) * 1.2).clamp(-lim.d_firm, lim.a_go);
    match profile {
        Profile::Go => track,
        Profile::Hold => track.min(0.0),
        Profile::Ease => track.min(-lim.d_ease),
        Profile::Firm => track.min(-lim.d_firm),
    }
}

struct Played {
    progress: f32,
    /// Chance-weighted contact, and the mover it was with.
    hit: f32,
    hit_with: u32,
    /// Closeness that is not contact but is not comfortable.
    close: f32,
    effort: f32,
    first: f32,
}

/// Plays one profile forward through the worlds of the movers.
fn play(profile: Profile, p: &Path, w: &Want, ops: &mut Ops) -> Played {
    let lim = &w.lim;
    let mut s = 0.0f32;
    let mut v = w.v;
    let mut a = w.a_now;
    let mut out = Played { progress: 0.0, hit: 0.0, hit_with: 0, close: 0.0, effort: 0.0, first: ask(profile, p, 0.0, w.v, lim) };
    let steps = (HORIZON / DT) as usize;
    let lag = (DT / lim.dead.max(DT)).min(1.0);
    for k in 1..=steps {
        let cmd = ask(profile, p, s, v, lim);
        a += (cmd - a) * lag;
        v = (v + a * DT).max(0.0);
        s += v * DT;
        // Progress and effort are judged over the first half of the look-ahead. The second half is
        // there to see trouble coming, and it runs into the end of the plan, which is not a wall.
        if k <= steps / 2 {
            out.effort += cmd * cmd * DT;
            out.progress = s;
        }
        let (c, h) = pose_at(p, s);
        let t = k as f32 * DT;
        for m in w.movers {
            // Most road users carry on. Some stop dead. Hidden ones are only a possibility.
            let worlds: &[(u8, f32)] = if m.hidden { &[(0, 0.15)] } else { &[(0, 0.8), (1, 0.2)] };
            for (mode, weight) in worlds.iter().copied() {
                let g = gap_to(c, h, &w.body, m, mover_at(m, mode, t));
                if g < 0.3 && v > 0.3 {
                    let add = weight * (1.0 + v);
                    if add > out.hit {
                        out.hit_with = m.id;
                    }
                    out.hit += add;
                } else if g < 1.2 {
                    out.close += weight * (1.2 - g) * DT;
                }
            }
        }
        ops.spend(26 + w.movers.len() as u32 * 60);
    }
    out
}

/// Can the car still stop without touching anything if, after one more step of this profile, it
/// brakes as hard as it has proven it can? The car is taken to answer as late and brake as weakly
/// as it might. Other road users are tried both carrying on and stopping dead. Whatever might be
/// in a blind spot is taken to come out now, at the speed its caution sets.
fn escape(first: f32, p: &Path, w: &Want, ops: &mut Ops) -> Block {
    let lim = &w.lim;
    let dt = 0.2;
    let mut s = 0.0f32;
    let mut v = w.v;
    let mut a = w.a_now;
    let lag = (dt / lim.dead_worst.max(dt)).min(1.0);
    let brake = -lim.d_sure;
    let free = p.free as f32 * DS;
    let mut t = 0.0;
    let mut k = 0;
    while v > 0.25 && k < 40 {
        // One decision step of the profile, then the stop.
        let cmd = if t < DECIDE_S { first } else { brake };
        a += (cmd - a) * lag;
        v = (v + a * dt).max(0.0);
        s += v * dt;
        t += dt;
        k += 1;
        if s > free - 1.0 && p.free < p.pts.len() {
            ops.spend(k * 20);
            return Block::Road(free);
        }
        if s >= (p.pts.len() - 1) as f32 * DS {
            // Ran off the end of the plan without stopping.
            ops.spend(k * 20);
            return Block::Road(s);
        }
        if v <= 0.25 {
            break;
        }
        let (c, h) = pose_at(p, s);
        for m in w.movers {
            for mode in 0..if m.hidden { 1 } else { 2u8 } {
                if gap_to(c, h, &w.body, m, mover_at(m, mode, t)) < 0.25 {
                    ops.spend(k * (30 + w.movers.len() as u32 * 60));
                    return Block::Mover(m.id);
                }
            }
        }
        for g in w.ghosts {
            // Only what the front of the car would run into counts. A person who walks into the
            // side of a passing car cannot be braked for.
            let reach = g.r + g.speed * t;
            let nose = Outline { front: w.body.front, rear: w.body.front - 1.0, half: w.body.half, wheel: w.body.wheel };
            if gap(c, h, &nose, g.p, reach) < 0.0 {
                ops.spend(k * (30 + w.movers.len() as u32 * 60 + w.ghosts.len() as u32 * 30));
                return Block::Ghost(g.id);
            }
        }
    }
    ops.spend(k * (30 + w.movers.len() as u32 * 60 + w.ghosts.len() as u32 * 30));
    // Having stopped is not the same as being safe. Nobody may be about to drive through the place
    // where the car then stands, or it has only parked itself in front of them. Where it is in the
    // way already, stopping further on makes nothing worse.
    let (c, h) = pose_at(p, s);
    for m in w.movers.iter().filter(|m| !m.hidden && m.v.len2() > 1.5 * 1.5) {
        ops.spend(AFTER * 60);
        let through = |c: V2, h: f32, from: f32| (0..AFTER).any(|i| gap_to(c, h, &w.body, m, m.p + m.v * (from + i as f32 * DT)) < 0.25);
        if through(c, h, t) && !through(w.pose.p, w.pose.th, 0.0) {
            return Block::Mover(m.id);
        }
    }
    Block::None
}

/// Steps of `DT` for which the place where the car would stop is watched after it has stopped.
const AFTER: u32 = 12;

/// The other way out: driving on. True if carrying on with this profile clears everything that
/// moves, whatever it does, for as far ahead as is looked. Crossing in front of someone is safe in
/// either of two ways, stopping short or being gone, and only one of them has to work.
fn clears(profile: Profile, p: &Path, w: &Want, ops: &mut Ops) -> bool {
    let lim = &w.lim;
    let (mut s, mut v, mut a) = (0.0f32, w.v, w.a_now);
    let lag = (DT / lim.dead_worst.max(DT)).min(1.0);
    let steps = (HORIZON / DT) as usize;
    let free = p.free as f32 * DS;
    ops.spend(steps as u32 * (26 + w.movers.len() as u32 * 60));
    for k in 1..=steps {
        let cmd = ask(profile, p, s, v, lim);
        // Pulling away may turn out weaker than believed.
        a += (cmd.min(cmd * 0.8) - a) * lag;
        v = (v + a * DT).max(0.0);
        s += v * DT;
        if p.free < p.pts.len() && s > free - 1.0 {
            return false;
        }
        let (c, h) = pose_at(p, s);
        let t = k as f32 * DT;
        for m in w.movers {
            for mode in 0..if m.hidden { 1 } else { 2u8 } {
                if gap_to(c, h, &w.body, m, mover_at(m, mode, t)) < 0.6 {
                    return false;
                }
            }
        }
    }
    true
}

fn describe(block: Block, w: &Want) -> Reason {
    match block {
        Block::None => Reason::Cruise,
        Block::Road(d) => Reason::RoadEnds(d),
        Block::Mover(id) => match w.movers.iter().find(|m| m.id == id) {
            Some(m) => {
                let rel = w.pose.inward(m.p);
                if m.hidden {
                    Reason::Hidden { id, kind: 2, bearing: rel.angle(), dist: rel.len() }
                } else {
                    Reason::Yield { id, bearing: rel.angle(), dist: rel.len() }
                }
            }
            None => Reason::Cruise,
        },
        Block::Ghost(id) => match w.ghosts.iter().find(|g| g.id == id) {
            Some(g) => {
                let rel = w.pose.inward(g.p);
                Reason::Hidden { id, kind: g.kind, bearing: rel.angle(), dist: rel.len() }
            }
            None => Reason::Cruise,
        },
    }
}

/// One decision.
pub fn decide(w: &Want) -> Decision {
    let mut ops = Ops::default();
    let lim = &w.lim;
    let prev_offset = w.last.map_or(0.0, |l| l.0);
    let prev_accel = w.last.map_or(0.0, |l| l.1);
    // The fan: on the route, then to either side, wider to the left where there may be room to pass.
    let mut offsets = vec![0.0f32, -0.7, 0.7, 1.4, -1.4, 2.2, 3.1, -2.2];
    if !offsets.iter().any(|o| (o - prev_offset).abs() < 0.2) {
        offsets.insert(1, prev_offset);
    }
    let mut paths: Vec<Path> = Vec::new();
    for off in offsets {
        // A path costs at most this much to lay, check and bound.
        if !ops.can(30_000) {
            break;
        }
        if let Some(mut p) = lay(w, off, &mut ops) {
            if p.pts.len() < 4 {
                continue;
            }
            check_static(&mut p, w.grid, if w.v < 1.6 { Some(w.near) } else { None }, &w.body, &mut ops);
            envelope(&mut p, lim, &mut ops);
            paths.push(p);
        }
    }
    if paths.is_empty() {
        return Decision { path: Vec::new(), accel: -lim.d_sure, offset: 0.0, reason: Reason::Stuck, fan: Vec::new(), ops, tried: 0, safe: 0, worlds: 0 };
    }

    // Try every way of driving every path.
    // The stop played in `escape` takes at most this many steps.
    let stop_steps = ((((w.v + 1.0) / lim.d_sure.max(0.5) + lim.dead_worst) / 0.2) as u32 + 4).min(40);
    let per_option = (HORIZON / DT) as u32 * (26 + w.movers.len() as u32 * 60) + stop_steps * (30 + w.movers.len() as u32 * 60 + w.ghosts.len() as u32 * 30) + w.movers.len() as u32 * AFTER * 60;
    let mut best: Option<(f32, usize, Profile, f32)> = None;
    let mut tried = 0u32;
    let mut safe = 0u32;
    let mut path_safe = vec![false; paths.len()];
    let mut path_cost = vec![f32::INFINITY; paths.len()];
    // Why the keenest option on the route itself was thrown out, if it was.
    let mut held_by = Block::None;
    let mut risk_with: Option<u32> = None;
    for (pi, p) in paths.iter().enumerate() {
        for profile in PROFILES {
            // Braking hard is the same everywhere. It is tried where the car is going already.
            if profile == Profile::Firm && pi > 1 {
                continue;
            }
            if !ops.can(per_option) {
                break;
            }
            tried += 1;
            let played = play(profile, p, w, &mut ops);
            let mut block = escape(played.first, p, w, &mut ops);
            if matches!(block, Block::Mover(_)) && profile == Profile::Go && w.v > 0.5 && w.ghosts.is_empty() && ops.can(per_option) && clears(profile, p, w, &mut ops) {
                block = Block::None;
            }
            if block != Block::None {
                if pi == 0 && profile == Profile::Go {
                    held_by = block;
                }
                continue;
            }
            safe += 1;
            path_safe[pi] = true;
            let turn = p.curv.iter().take(20).fold(0.0f32, |m, c| m.max(c.abs()));
            let cost = -played.progress + 0.5 * p.offset * p.offset + 0.1 * played.effort + 0.15 * (played.first - prev_accel).powi(2) + 1.5 * (p.offset - prev_offset).abs() + 2.0 / (p.clear.max(0.0) + 0.5)
                + 6.0 * turn
                + 60.0 * played.hit
                + 8.0 * played.close;
            if pi == 0 && profile == Profile::Go && played.hit > 0.05 {
                risk_with = Some(played.hit_with);
            }
            path_cost[pi] = path_cost[pi].min(cost);
            if best.map_or(true, |b| cost < b.0) {
                best = Some((cost, pi, profile, played.first));
            }
        }
    }

    let fan = |chosen: Option<usize>| -> Vec<FanPath> {
        paths
            .iter()
            .enumerate()
            .map(|(i, p)| FanPath { pts: p.pts.iter().step_by(4).copied().collect(), offset: p.offset, free: p.free as f32 * DS, safe: path_safe[i], chosen: chosen == Some(i), cost: path_cost[i] })
            .collect()
    };
    let worlds = 2 * (1 + w.movers.len() as u32) + w.ghosts.len() as u32;

    let Some((_, pi, profile, first)) = best else {
        // Nothing keeps an escape. Stop as hard as has been proven, on the path with the most room.
        let pi = (0..paths.len()).max_by_key(|i| paths[*i].free).unwrap_or(0);
        let why = if w.v < 0.3 { Reason::Standing } else { Reason::NoEscape(held_by) };
        let reason = if w.v < 0.3 && held_by != Block::None { describe(held_by, w) } else { why };
        return Decision { path: paths[pi].pts.clone(), accel: -lim.d_sure, offset: paths[pi].offset, reason, fan: fan(Some(pi)), ops, tried, safe, worlds };
    };

    // Say why, in terms of what held the car back from the keenest option.
    let p = &paths[pi];
    let reason = if pi != 0 && !path_safe[0] {
        if held_by != Block::None && !matches!(held_by, Block::Road(_)) {
            describe(held_by, w)
        } else {
            Reason::Around(p.offset)
        }
    } else if profile != Profile::Go {
        match (held_by, risk_with) {
            (Block::None, Some(id)) => describe(Block::Mover(id), w),
            (Block::None, None) => p.env_why,
            (b, _) => describe(b, w),
        }
    } else if first > 0.3 {
        Reason::Accelerate
    } else if w.v >= env_at(p, w.v * lim.dead) - 0.4 {
        p.env_why
    } else if w.v < 0.2 && first <= 0.0 {
        if matches!(p.env_why, Reason::RoadEnds(_)) {
            p.env_why
        } else {
            Reason::Standing
        }
    } else {
        Reason::Cruise
    };
    Decision { path: p.pts.clone(), accel: first, offset: p.offset, reason, fan: fan(Some(pi)), ops, tried, safe, worlds }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sense::{Class, Echo};

    fn limits() -> Limits {
        Limits { v_cap: 12.0, cap: Cap::Posted, a_go: 1.5, d_ease: 1.5, d_firm: 3.0, d_sure: 6.5, dead: 0.3, dead_worst: 0.45, lat: 2.5, curv_max: 0.2 }
    }

    fn body() -> Outline {
        Outline { front: 3.6, rear: -1.0, half: 1.0, wheel: 0.9 }
    }

    fn straight_route(len: usize) -> Route {
        Route { pts: (0..=len).map(|i| v2(i as f32, 0.0)).collect(), goal: v2(len as f32, 0.0), ..Route::default() }
    }

    /// A grid in which a strip around the x axis has been seen to be road.
    fn road_grid(to: f32) -> Grid {
        let mut g = Grid::new(v2(20.0, 0.0));
        let mut pts = Vec::new();
        let mut x = -4.0;
        while x <= to {
            let mut y = -6.0;
            while y <= 6.0 {
                pts.push(Echo { p: v2(x, y), h: 0.0, class: Class::Road, beam: 0, src: 0 });
                y += 0.19;
            }
            x += 0.19;
        }
        g.take(&pts, &Pose::default(), &[V2::ZERO], 1);
        g.measure();
        g
    }

    fn thing(g: &mut Grid, x: f32, y: f32) {
        let pts: Vec<Echo> = (-2..=2).flat_map(|i| (-2..=2).map(move |j| Echo { p: v2(x + i as f32 * 0.3, y + j as f32 * 0.3), h: 1.0, class: Class::Thing, beam: 0, src: 0 })).collect();
        for t in 2..5 {
            g.take(&pts, &Pose::default(), &[v2(x - 3.0, y)], t);
        }
        g.measure();
    }

    #[test]
    fn open_road_means_go() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        let d = decide(&Want { route: &r, pose: Pose::default(), v: 6.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &[], ghosts: &[], lim: limits(), body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(d.accel > 0.5, "accel {} reason {:?}", d.accel, d.reason);
        assert_eq!(d.reason, Reason::Accelerate);
        assert!(d.offset.abs() < 0.1);
        assert!(d.ops.used <= BUDGET && !d.ops.starved);
        assert!(d.safe > 0);
    }

    #[test]
    fn something_solid_ahead_means_stop_in_time_or_go_round() {
        let mut g = road_grid(60.0);
        thing(&mut g, 22.0, 0.0);
        let r = straight_route(50);
        // Rolled forward decision by decision, the car must never reach the thing.
        let mut pose = Pose::default();
        let mut v = 9.0f32;
        let mut a = 0.0f32;
        let mut last = None;
        let mut passed = false;
        for _ in 0..200 {
            let d = decide(&Want { route: &r, pose, v, a_now: a, grid: &g, near: &Near::default(), movers: &[], ghosts: &[], lim: limits(), body: body(), last, curv_now: 0.0, steer_dead: 0.2 });
            last = Some((d.offset, d.accel));
            // A plain car: the asked acceleration arrives after a lag, and it steers along the path.
            a += (d.accel - a) * (DECIDE_S / 0.3);
            v = (v + a * DECIDE_S).max(0.0);
            if d.path.len() > 3 {
                let aim = d.path[(2.0 + v * 0.6) as usize * 2 % d.path.len()];
                let want = (aim - pose.p).angle();
                pose.th += wrap(want - pose.th).clamp(-0.03, 0.03);
            }
            pose.p = pose.p + V2::from_angle(pose.th) * (v * DECIDE_S);
            let nose = pose.p + V2::from_angle(pose.th) * 3.6;
            assert!(!(nose.x > 21.0 && nose.x < 23.0 && pose.p.y.abs() < 1.3), "drove into it at {pose:?}");
            if pose.p.x > 27.0 {
                passed = true;
                break;
            }
            if v == 0.0 {
                break;
            }
        }
        assert!(passed || v == 0.0);
    }

    #[test]
    fn a_crossing_mover_is_given_way_to() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        // Coming from the right on a course that crosses 18 m ahead in two seconds.
        let m = [Mover { id: 7, p: v2(18.0, -14.0), v: v2(0.0, 7.0), hl: 2.2, hw: 0.9, hidden: false }];
        let d = decide(&Want { route: &r, pose: Pose::default(), v: 9.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &m, ghosts: &[], lim: limits(), body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(d.accel < 0.0, "accel {} reason {:?}", d.accel, d.reason);
        assert!(matches!(d.reason, Reason::Yield { id: 7, .. }), "reason {:?}", d.reason);
    }

    #[test]
    fn oncoming_traffic_in_its_own_lane_is_not_given_way_to() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        let m = [Mover { id: 3, p: v2(30.0, 3.4), v: v2(-9.0, 0.0), hl: 2.2, hw: 0.9, hidden: false }];
        let d = decide(&Want { route: &r, pose: Pose::default(), v: 7.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &m, ghosts: &[], lim: limits(), body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(d.accel > 0.3 && d.offset.abs() < 1.0, "accel {} offset {} reason {:?}", d.accel, d.offset, d.reason);
    }

    /// A car comes along a road that crosses this one. Stopping on that road is not giving way.
    #[test]
    fn it_does_not_stop_in_somebody_elses_lane() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        // Played forward from many starting moments. The other one never brakes.
        for start in 0..14 {
            let mut other = Mover { id: 1, p: v2(9.0, 12.0 + 2.0 * start as f32), v: v2(0.0, -9.0), hl: 2.2, hw: 0.9, hidden: false };
            let (mut pose, mut v, mut a, mut last) = (Pose::default(), 2.5f32, 0.0f32, None);
            for step in 0..60 {
                let d = decide(&Want { route: &r, pose, v, a_now: a, grid: &g, near: &Near::default(), movers: &[other], ghosts: &[], lim: limits(), body: body(), last, curv_now: 0.0, steer_dead: 0.2 });
                last = Some((d.offset, d.accel));
                a += (d.accel - a) * 0.35;
                v = (v + a * DECIDE_S).max(0.0);
                pose.p = pose.p + v2(v * DECIDE_S, 0.0);
                other.p = other.p + other.v * DECIDE_S;
                let g = gap_to(pose.p, pose.th, &body(), &other, other.p);
                assert!(g > 0.0, "start {start} step {step}: touched at speed {v}, {:?}", d.reason);
            }
            assert!(pose.p.x > 5.0, "start {start}: it never went on");
        }
    }

    #[test]
    fn a_blind_spot_close_to_the_path_slows_the_car() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        let lim = limits();
        let none = decide(&Want { route: &r, pose: Pose::default(), v: 9.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &[], ghosts: &[], lim, body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        // Something could step out 12 m ahead, 2.2 m to the right of the path, at a brisk walk.
        let ghost = [Ghost { id: 1, p: v2(12.0, -2.2), speed: 2.3, r: 0.3, kind: 0, caution: 0.35 }];
        let with = decide(&Want { route: &r, pose: Pose::default(), v: 9.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &[], ghosts: &ghost, lim, body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(with.accel < none.accel - 0.5 || with.offset > 0.5, "without {} with {} offset {}", none.accel, with.accel, with.offset);
        // The same blind spot assumed to hide a sprinter slows it more, or pushes it further away.
        let fast = [Ghost { id: 1, p: v2(12.0, -2.2), speed: 4.0, r: 0.3, kind: 0, caution: 1.0 }];
        let worst = decide(&Want { route: &r, pose: Pose::default(), v: 9.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &[], ghosts: &fast, lim, body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(worst.accel <= with.accel + 1e-3 || worst.offset > with.offset);
    }

    #[test]
    fn the_budget_holds_however_much_is_going_on() {
        let g = road_grid(60.0);
        let r = straight_route(50);
        let movers: Vec<Mover> = (0..40).map(|i| Mover { id: i, p: v2(10.0 + i as f32, 8.0 + (i % 5) as f32), v: v2(-3.0, -1.0), hl: 1.0, hw: 1.0, hidden: false }).collect();
        let ghosts: Vec<Ghost> = (0..40).map(|i| Ghost { id: i, p: v2(5.0 + i as f32, -4.0), speed: 2.0, r: 0.3, kind: 0, caution: 0.3 }).collect();
        let d = decide(&Want { route: &r, pose: Pose::default(), v: 8.0, a_now: 0.0, grid: &g, near: &Near::default(), movers: &movers, ghosts: &ghosts, lim: limits(), body: body(), last: None, curv_now: 0.0, steer_dead: 0.2 });
        assert!(d.ops.used <= BUDGET, "used {}", d.ops.used);
        assert!(d.ops.starved, "with this much going on the engine has to cut its search short");
        assert!(!d.path.is_empty());
    }
}
