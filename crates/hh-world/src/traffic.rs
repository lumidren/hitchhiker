//! Other road users. Cars follow lanes with a car-following law and give way to the right at
//! junctions. Some of them do not.

use crate::geom::{Obb, Shape, V2};
use crate::rng::Rng;
use crate::town::{LaneKind, Town, Turn};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AgentKind {
    Car,
    Van,
    Truck,
    Cyclist,
    Adult,
    Child,
}

impl AgentKind {
    /// Half length, half width, height, ground clearance.
    pub fn size(self) -> (f64, f64, f64, f64) {
        match self {
            AgentKind::Car => (2.2, 0.9, 1.45, 0.2),
            AgentKind::Van => (2.65, 1.0, 2.3, 0.25),
            AgentKind::Truck => (3.75, 1.2, 3.2, 0.4),
            AgentKind::Cyclist => (0.9, 0.3, 1.7, 0.0),
            AgentKind::Adult => (0.28, 0.28, 1.75, 0.0),
            AgentKind::Child => (0.2, 0.2, 1.1, 0.0),
        }
    }
    pub fn is_person(self) -> bool {
        matches!(self, AgentKind::Adult | AgentKind::Child)
    }
    pub fn is_motor(self) -> bool {
        matches!(self, AgentKind::Car | AgentKind::Van | AgentKind::Truck)
    }
    pub fn name(self) -> &'static str {
        match self {
            AgentKind::Car => "car",
            AgentKind::Van => "van",
            AgentKind::Truck => "truck",
            AgentKind::Cyclist => "cyclist",
            AgentKind::Adult => "pedestrian",
            AgentKind::Child => "child",
        }
    }
}

/// How a person on foot is behaving.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Foot {
    /// Walking along a pavement path: path id, next corner, direction of travel around it.
    Walking { walk: usize, to: usize, dir: i8 },
    /// Standing still until a moment comes.
    Waiting { until: f64, then_cross_to: V2 },
    /// Crossing the road towards a point.
    Crossing { to: V2 },
    /// Standing out of sight, about to run.
    Lurking { cross_to: V2, trigger_tta: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Agent {
    pub id: u32,
    pub kind: AgentKind,
    pub pos: V2,
    pub heading: f64,
    pub speed: f64,
    // Lane followers.
    pub lane: usize,
    pub s: f64,
    /// The link chosen for the next junction.
    pub choice: Option<usize>,
    pub v0: f64,
    pub accel: f64,
    pub headway: f64,
    /// Sideways offset from the lane centre (cyclists keep right).
    pub offset: f64,
    /// Does not give way at junctions.
    pub pushy: bool,
    /// Seconds before something new in its path is noticed.
    pub reaction: f64,
    noticed: Option<f64>,
    waited: f64,
    /// Seconds spent stopped behind or facing the vehicle under test.
    held_up: f64,
    /// Seconds without moving at all.
    still: f64,
    // People.
    pub foot: Option<Foot>,
    /// Loudness of the engine and tyres, decibels at ten metres at 10 m/s. People are silent.
    pub loud: f64,
    /// When this road user began a move that breaks the rules, if it did.
    pub broke_rule_at: Option<f64>,
    pub gone: bool,
}

impl Agent {
    pub fn shape(&self) -> Shape {
        let (hl, hw, _, _) = self.kind.size();
        if self.kind.is_person() {
            Shape::Disc { c: self.pos, r: hl }
        } else {
            Shape::Box(Obb::new(self.pos, hl, hw, self.heading))
        }
    }

    pub fn velocity(&self) -> V2 {
        V2::from_angle(self.heading) * self.speed
    }

    /// Sound level in decibels at ten metres, right now.
    pub fn sound(&self) -> f64 {
        if !self.kind.is_motor() {
            return -60.0;
        }
        self.loud + 30.0 * (self.speed.max(1.0) / 10.0).log10()
    }
}

/// What other road users need to know about the vehicle under test.
#[derive(Clone, Copy, Debug)]
pub struct Ego {
    pub body: Obb,
    pub velocity: V2,
}

#[derive(Clone, Debug)]
pub struct Traffic {
    pub agents: Vec<Agent>,
    next_id: u32,
    rng: Rng,
    /// Vehicles to keep on the road.
    pub target_cars: usize,
    pub pushy_share: f64,
    spawn_wait: f64,
    /// Seconds other drivers have spent stopped because of the vehicle under test, all together.
    pub held_up_by_ego: f64,
}

fn idm(v: f64, v0: f64, gap: f64, dv: f64, a: f64, t: f64) -> f64 {
    let b = 2.5;
    let s0 = 2.0;
    let s_star = s0 + (v * t + v * dv / (2.0 * (a * b).sqrt())).max(0.0);
    let free = 1.0 - (v / v0.max(0.1)).powi(4);
    let inter = if gap.is_finite() { (s_star / gap.max(0.1)).powi(2) } else { 0.0 };
    (a * (free - inter)).max(-8.0)
}

impl Traffic {
    pub fn new(rng: Rng, target_cars: usize, pushy_share: f64) -> Traffic {
        Traffic { agents: Vec::new(), next_id: 1, rng, target_cars, pushy_share, spawn_wait: 0.0, held_up_by_ego: 0.0 }
    }

    fn new_car(&mut self, town: &Town, lane: usize, s: f64) -> Agent {
        let r = self.rng.unit();
        let kind = if r < 0.72 {
            AgentKind::Car
        } else if r < 0.92 {
            AgentKind::Van
        } else {
            AgentKind::Truck
        };
        let (pos, heading) = town.lanes[lane].at(s);
        let v0 = town.speed_limit * self.rng.range(0.8, 1.08);
        let quiet = self.rng.chance(0.2);
        let id = self.next_id;
        self.next_id += 1;
        Agent {
            id,
            kind,
            pos,
            heading,
            speed: v0 * 0.8,
            lane,
            s,
            choice: None,
            v0,
            accel: self.rng.range(1.2, 2.2),
            headway: self.rng.range(1.0, 1.8),
            offset: 0.0,
            pushy: self.rng.chance(self.pushy_share),
            reaction: if self.rng.chance(0.15) { self.rng.range(0.8, 1.6) } else { self.rng.range(0.2, 0.5) },
            noticed: None,
            waited: 0.0,
            held_up: 0.0,
            still: 0.0,
            foot: None,
            loud: if quiet { self.rng.range(50.0, 56.0) } else { self.rng.range(62.0, 72.0) },
            broke_rule_at: None,
            gone: false,
        }
    }

    /// Fills the streets before the run starts.
    pub fn populate(&mut self, town: &Town, keep_clear: V2) {
        let streets: Vec<usize> = (0..town.lanes.len()).filter(|i| town.lanes[*i].kind == LaneKind::Street && town.lanes[*i].len() > 30.0).collect();
        let mut tries = 0;
        while self.agents.iter().filter(|a| a.kind.is_motor()).count() < self.target_cars && tries < 400 {
            tries += 1;
            let lane = streets[self.rng.below(streets.len())];
            let s = self.rng.range(6.0, town.lanes[lane].len() - 12.0);
            let (p, _) = town.lanes[lane].at(s);
            if p.dist(keep_clear) < 25.0 || self.agents.iter().any(|a| a.pos.dist(p) < 14.0) {
                continue;
            }
            let car = self.new_car(town, lane, s);
            self.agents.push(car);
        }
    }

    fn spawn(&mut self, town: &Town, ego: &Ego) {
        let sources: Vec<usize> = (0..town.lanes.len()).filter(|i| town.lanes[*i].source).collect();
        if sources.is_empty() {
            return;
        }
        let lane = sources[self.rng.below(sources.len())];
        let (p, _) = town.lanes[lane].at(1.0);
        if self.agents.iter().any(|a| a.pos.dist(p) < 18.0) || ego.body.c.dist(p) < 40.0 {
            return;
        }
        let car = self.new_car(town, lane, 1.0);
        self.agents.push(car);
    }

    /// Advances every road user by `dt` seconds.
    pub fn step(&mut self, town: &Town, ego: &Ego, now: f64, dt: f64) {
        // Keep the number of vehicles up.
        self.spawn_wait -= dt;
        if self.spawn_wait <= 0.0 && self.agents.iter().filter(|a| a.kind.is_motor() && !a.gone).count() < self.target_cars {
            self.spawn(town, ego);
            self.spawn_wait = self.rng.range(1.0, 4.0);
        }
        let snapshot: Vec<(u32, V2, f64, f64, usize, f64, AgentKind)> =
            self.agents.iter().map(|a| (a.id, a.pos, a.heading, a.speed, a.lane, a.s, a.kind)).collect();
        for i in 0..self.agents.len() {
            if self.agents[i].gone || self.agents[i].foot.is_some() {
                continue;
            }
            self.step_lane_follower(i, town, ego, &snapshot, now, dt);
        }
        self.agents.retain(|a| !a.gone);
    }

    fn step_lane_follower(&mut self, i: usize, town: &Town, ego: &Ego, others: &[(u32, V2, f64, f64, usize, f64, AgentKind)], now: f64, dt: f64) {
        let me = self.agents[i].clone();
        let lane = &town.lanes[me.lane];
        let (hl, hw, _, _) = me.kind.size();
        let to_end = lane.len() - me.s;

        // Choose the way through the next junction early.
        if self.agents[i].choice.is_none() && !lane.next.is_empty() {
            let pick = if lane.next.len() == 1 {
                lane.next[0]
            } else {
                // Straight on is the most common choice.
                let r = self.rng.unit();
                let want = if r < 0.5 {
                    Turn::Straight
                } else if r < 0.75 {
                    Turn::Right
                } else {
                    Turn::Left
                };
                *lane.next.iter().find(|n| matches!(town.lanes[**n].kind, LaneKind::Link { turn, .. } if turn == want)).unwrap_or(&lane.next[0])
            };
            self.agents[i].choice = Some(pick);
        }
        let choice = self.agents[i].choice;

        // The path ahead: the rest of this lane, then the chosen lane, then the one after it.
        let mut path: Vec<(usize, f64, f64)> = vec![(me.lane, me.s, 0.0)];
        let mut ahead = to_end;
        let mut nxt = choice;
        for _ in 0..2 {
            if let Some(n) = nxt {
                path.push((n, 0.0, ahead));
                ahead += town.lanes[n].len();
                nxt = town.lanes[n].next.first().copied();
            }
        }

        // Nearest thing in the way: gap in metres and its speed along the path.
        let mut gap = f64::INFINITY;
        let mut lead_speed = 0.0;
        let look = 12.0 + me.speed * 5.0;
        for o in others {
            if o.0 == me.id {
                continue;
            }
            if o.1.dist(me.pos) > look + 10.0 {
                continue;
            }
            let (ohl, ohw, _, _) = o.6.size();
            for (pl, from, base) in &path {
                let l = &town.lanes[*pl];
                let (s, d) = l.project(o.1);
                if d < hw + ohw + 0.3 && s > *from + 0.01 {
                    let g = base + (s - from) - hl - ohl;
                    if g < gap {
                        gap = g;
                        let (_, lh) = l.at(s);
                        lead_speed = (o.3 * (o.2 - lh).cos()).max(0.0);
                    }
                }
            }
        }
        // The vehicle under test is in the way if its body reaches into the path.
        let mut ego_gap = f64::INFINITY;
        if ego.body.c.dist(me.pos) < look + 12.0 {
            let pts = ego.body.corners();
            for (pl, from, base) in &path {
                let l = &town.lanes[*pl];
                for p in pts.iter().chain(std::iter::once(&ego.body.c)) {
                    let (s, d) = l.project(*p);
                    // One that has moved over goes by its own outline only, below.
                    if me.held_up <= 4.0 && me.offset > -0.05 && d < hw + 0.3 && s > *from + 0.01 {
                        ego_gap = ego_gap.min(base + (s - from) - hl);
                    }
                }
            }
        }
        // And it is in the way if this vehicle's own body, moved on along its path, would touch it.
        // Held up for a while, the driver moves over to the right and squeezes by. A car only moves
        // sideways by rolling forwards.
        let aside = if me.kind.is_motor() && me.held_up > 4.0 { -(town.lane_width * 0.5 - hw - 0.15).max(0.0) } else if me.kind.is_motor() { 0.0 } else { me.offset };
        if ego.body.c.dist(me.pos) < 14.0 + me.speed {
            let mut d = 0.0;
            while d < ego_gap.min(hl + 3.0 + me.speed * 1.5) {
                if let Some((pl, from, base)) = path.iter().rev().find(|(_, _, base)| d >= *base) {
                    let (p, h) = town.lanes[*pl].at(from + (d - base));
                    let off = me.offset + (aside - me.offset).clamp(-0.3 * d, 0.3 * d);
                    if Obb::new(p + V2::from_angle(h).perp() * off, hl + 0.3, hw + 0.12, h).overlaps(&ego.body) {
                        ego_gap = ego_gap.min(d);
                        break;
                    }
                }
                d += 0.4;
            }
        }
        if ego_gap.is_finite() {
            // Something new in the path takes a moment to register.
            let since = *self.agents[i].noticed.get_or_insert(now);
            if now - since >= me.reaction && ego_gap < gap {
                gap = ego_gap;
                let (_, lh) = lane.at(me.s);
                lead_speed = ego.velocity.dot(V2::from_angle(lh)).max(0.0);
            }
        } else if ego.body.c.dist(me.pos) > 25.0 {
            // A vehicle that is close by has been noticed, also while it is not in the way.
            self.agents[i].noticed = None;
        }

        // Held up by the vehicle under test for a while: move over to the right and squeeze by.
        if ego_gap < 5.0 && me.speed < 0.3 {
            self.agents[i].held_up += dt;
        } else if !ego_gap.is_finite() && me.speed > 1.0 {
            self.agents[i].held_up = 0.0;
        }
        // Giving way at the junction ahead.
        let mut stop_line = f64::INFINITY;
        if let (Some((jn, arm)), Some(link)) = (lane.into, choice) {
            if to_end < 30.0 + me.speed * 3.0 {
                let j = &town.junctions[jn];
                let turn = match town.lanes[link].kind {
                    LaneKind::Link { turn, .. } => turn,
                    _ => Turn::Straight,
                };
                let right = (arm + 1) % 4;
                let opposite = (arm + 2) % 4;
                let mut must_wait = false;
                let mut blocker_moving = false;
                let mut consider = |pos: V2, vel: V2, same_path: bool| {
                    if same_path {
                        return;
                    }
                    let rel = pos - j.centre;
                    if j.area.contains(pos) {
                        // Already in the junction: wait for it whoever it is.
                        must_wait = true;
                        blocker_moving |= vel.len() > 0.5;
                        return;
                    }
                    let dist = j.area.dist(pos);
                    let closing = -vel.dot(rel.norm());
                    if dist > 45.0 || closing < 0.3 {
                        return;
                    }
                    let eta = dist / closing.max(1.0);
                    if eta > 4.5 {
                        return;
                    }
                    // Which arm is it on?
                    let mut on = 0;
                    let mut best = f64::NEG_INFINITY;
                    for (k, a) in j.arm_dir.iter().enumerate() {
                        let d = rel.dot(V2::from_angle(*a));
                        if d > best {
                            best = d;
                            on = k;
                        }
                    }
                    if on == right || (turn == Turn::Left && on == opposite) {
                        must_wait = true;
                        blocker_moving |= vel.len() > 0.5;
                    }
                };
                for o in others {
                    if o.0 == me.id || !(o.6.is_motor() || o.6 == AgentKind::Cyclist) {
                        continue;
                    }
                    // Vehicles ahead of this one on the same path are handled by car-following.
                    let same = path.iter().any(|(pl, from, _)| *pl == o.4 && (*pl != me.lane || o.5 > *from));
                    consider(o.1, V2::from_angle(o.2) * o.3, same);
                }
                consider(ego.body.c, ego.velocity, ego_gap.is_finite());
                if must_wait && !me.pushy {
                    // A stand-off ends when the one with priority is not moving either.
                    let patience = 2.5 + (me.id % 5) as f64 * 0.6;
                    if blocker_moving || self.agents[i].waited < patience {
                        stop_line = to_end - 0.5;
                    }
                } else if must_wait && me.pushy && self.agents[i].broke_rule_at.is_none() && to_end < 12.0 {
                    self.agents[i].broke_rule_at = Some(now);
                }
            }
        }
        if stop_line.is_finite() && me.speed < 0.3 {
            self.agents[i].waited += dt;
        } else if !stop_line.is_finite() {
            self.agents[i].waited = 0.0;
        }

        // Turning needs a lower speed.
        let mut v0 = me.v0;
        if let Some(link) = choice {
            if matches!(town.lanes[link].kind, LaneKind::Link { turn, .. } if turn != Turn::Straight) && to_end < 22.0 {
                v0 = v0.min(4.5);
            }
        }
        if matches!(lane.kind, LaneKind::Link { turn, .. } if turn != Turn::Straight) {
            v0 = v0.min(4.5);
        }

        // Past a vehicle that stands or creeps close beside the path, people go slowly.
        if aside != 0.0 || me.offset.abs() > 0.1 && me.kind.is_motor() {
            v0 = v0.min(1.8);
        }
        let mut acc = idm(me.speed, v0, gap, me.speed - lead_speed, me.accel, me.headway);
        if stop_line.is_finite() {
            acc = acc.min(idm(me.speed, v0, stop_line.max(0.05), me.speed, me.accel, 0.6));
        }
        // Someone who has not moved for a long time gives up and turns round. Without this a small
        // town locks up for good, which says nothing about anybody's driving.
        let still = if me.speed < 0.2 { self.agents[i].still + dt } else { 0.0 };
        self.agents[i].still = still;
        if ego_gap < 6.0 && me.speed < 0.3 {
            self.held_up_by_ego += dt;
        }
        if still > 45.0 {
            self.agents[i].gone = true;
            return;
        }
        let a = &mut self.agents[i];
        a.speed = (a.speed + acc * dt).max(0.0);
        a.s += a.speed * dt;
        if a.kind.is_motor() {
            let reach = 0.3 * a.speed * dt;
            a.offset += (aside - a.offset).clamp(-reach, reach);
        }
        // Move on to the next lane.
        let mut lane_id = a.lane;
        while a.s >= town.lanes[lane_id].len() {
            let over = a.s - town.lanes[lane_id].len();
            let next = a.choice.or_else(|| town.lanes[lane_id].next.first().copied());
            match next {
                Some(n) => {
                    lane_id = n;
                    a.s = over;
                    a.choice = None;
                }
                None => {
                    a.gone = true;
                    break;
                }
            }
        }
        a.lane = lane_id;
        if !a.gone {
            let (p, h) = town.lanes[lane_id].at(a.s);
            a.pos = p + V2::from_angle(h).perp() * a.offset;
            a.heading = h;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gen_dev::{town, DevOpts};
    use crate::geom::v2;

    fn far_ego() -> Ego {
        Ego { body: Obb::new(v2(-9000.0, -9000.0), 2.2, 0.9, 0.0), velocity: V2::ZERO }
    }

    #[test]
    fn traffic_flows_without_crashing_into_itself() {
        for seed in 0..6 {
            let t = town(seed, DevOpts { parked: 0.0 });
            let mut tr = Traffic::new(Rng::new(seed), 14, 0.0);
            tr.populate(&t, v2(-9000.0, -9000.0));
            assert!(tr.agents.len() >= 8);
            let ego = far_ego();
            let mut moved = 0.0;
            let mut worst_overlap = 0;
            for k in 0..(120.0 / 0.05) as usize {
                tr.step(&t, &ego, k as f64 * 0.05, 0.05);
                moved += tr.agents.iter().map(|a| a.speed * 0.05).sum::<f64>();
                for a in 0..tr.agents.len() {
                    for b in a + 1..tr.agents.len() {
                        if let (Shape::Box(x), Shape::Box(y)) = (tr.agents[a].shape(), tr.agents[b].shape()) {
                            if x.overlaps(&y) {
                                worst_overlap += 1;
                            }
                        }
                    }
                }
            }
            assert!(moved > 3000.0, "traffic is stuck in town {seed}: {moved} m in two minutes");
            assert!(worst_overlap < 40, "law-abiding traffic collided {worst_overlap} tick-pairs in town {seed}");
        }
    }

    #[test]
    fn a_turning_car_does_not_swing_into_a_standing_one() {
        // A vehicle stands beside the path of a turning car, its corner just inside the swept width.
        let mut touched = 0;
        for seed in 0..8 {
            let t = town(seed, DevOpts { parked: 0.0 });
            let link = (0..t.lanes.len()).find(|i| matches!(t.lanes[*i].kind, LaneKind::Link { turn: Turn::Left, .. })).unwrap();
            let into = (0..t.lanes.len()).find(|i| t.lanes[*i].next.contains(&link) && t.lanes[*i].len() > 30.0);
            let Some(into) = into else { continue };
            let mut tr = Traffic::new(Rng::new(seed), 0, 0.0);
            let mut car = tr.new_car(&t, into, t.lanes[into].len() - 25.0);
            car.choice = Some(link);
            tr.agents.push(car);
            let (p, h) = t.lanes[link].at(t.lanes[link].len() * 0.6);
            let ego = Ego { body: Obb::new(p + V2::from_angle(h).perp() * 1.95, 2.2, 0.9, h + 0.5), velocity: V2::ZERO };
            for k in 0..500 {
                tr.step(&t, &ego, k as f64 * 0.05, 0.05);
                if let Some(Shape::Box(b)) = tr.agents.first().map(|a| a.shape()) {
                    touched += b.overlaps(&ego.body) as u32;
                }
            }
        }
        assert_eq!(touched, 0);
    }

    #[test]
    fn a_car_stops_behind_a_stopped_vehicle() {
        let t = town(4, DevOpts { parked: 0.0 });
        let mut tr = Traffic::new(Rng::new(5), 0, 0.0);
        let lane = (0..t.lanes.len()).find(|i| t.lanes[*i].kind == LaneKind::Street && t.lanes[*i].len() > 50.0).unwrap();
        let car = tr.new_car(&t, lane, 2.0);
        tr.agents.push(car);
        let (p, h) = t.lanes[lane].at(40.0);
        let ego = Ego { body: Obb::new(p, 2.2, 0.9, h), velocity: V2::ZERO };
        for k in 0..400 {
            tr.step(&t, &ego, k as f64 * 0.05, 0.05);
        }
        let a = &tr.agents[0];
        assert!(a.speed < 0.2, "should have stopped, speed {}", a.speed);
        let gap = a.pos.dist(p) - 2.2 - a.kind.size().0;
        assert!(gap > 0.5 && gap < 6.0, "gap {gap}");
    }
}
