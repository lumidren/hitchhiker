//! Whose contact was it? Decided by running the world again, not by opinion (decision D12).
//!
//! The last seconds of a run are kept. After a contact the world is taken back to the first moment
//! at which something could have been done: the other road user was in line of sight of a working
//! sensor, or began to break a rule, whichever came later, plus one sensor cycle. From there the
//! car brakes as hard as it physically can, which is more than the driver knows about it.

use hh_link::{Command, CHANNELS};
use hh_world::vehicle::Role;
use hh_world::world::{Contact, Struck, World};
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blame {
    /// The car had been standing for half a second or more. Somebody drove into it.
    HitWhileStanding,
    /// The other one broke a rule in plain view, or would have hit a car that had stopped perfectly.
    Other,
    /// It came out of a blind spot, and at this speed not even perfect braking would have helped.
    /// Counted against the driver: too fast for that blind spot.
    TooFastForBlindSpot,
    /// Perfect braking from first sight would have avoided it. Counted against the driver.
    Avoidable,
    /// It drove into something that does not move. Counted against the driver.
    Solid,
}

impl Blame {
    pub fn own(self) -> bool {
        matches!(self, Blame::TooFastForBlindSpot | Blame::Avoidable | Blame::Solid)
    }
    pub fn name(self) -> &'static str {
        match self {
            Blame::HitWhileStanding => "hit while standing",
            Blame::Other => "other road user",
            Blame::TooFastForBlindSpot => "too fast for blind spot",
            Blame::Avoidable => "avoidable",
            Blame::Solid => "solid thing",
        }
    }
}

/// The last seconds of a run, ten moments a second.
#[derive(Default)]
pub struct Tape {
    moments: VecDeque<(World, Command)>,
}

const KEEP: usize = 120;

impl Tape {
    pub fn record(&mut self, w: &World, sent: &Command) {
        if w.tick % 2 == 0 && w.contact.is_none() {
            if self.moments.len() == KEEP {
                self.moments.pop_front();
            }
            self.moments.push_back((w.clone(), *sent));
        }
    }

    pub fn blame(&self, end: &World, c: &Contact) -> Blame {
        let Struck::Agent { id, .. } = c.what else { return Blame::Solid };
        let moved = self.moments.iter().rev().find(|(w, _)| w.vehicle.vx.abs() > 0.15).map_or(0.0, |(w, _)| w.time);
        if c.ego_speed.abs() < 0.15 && c.time - moved >= 0.5 {
            return Blame::HitWhileStanding;
        }
        let seen = end.in_sight_since(id).unwrap_or(c.time);
        let broke = end.traffic.agents.iter().find(|a| a.id == id).and_then(|a| a.broke_rule_at);
        let from = broke.map_or(seen, |b| b.max(seen)) + 0.05;
        let Some((start, sent)) = self.moments.iter().find(|(w, _)| w.time >= from).or(self.moments.back()) else { return Blame::Avoidable };
        let mut w = start.clone();
        let map = w.vehicle.spec.chan;
        let (steer, brake) = (map.channel_of(Role::Steer), map.channel_of(Role::Brake));
        let mut u = [0.0; CHANNELS];
        u[steer] = sent.u[steer];
        u[brake] = map.sign[brake] as f32;
        while w.time < c.time + 3.0 {
            w.step(&Command { u }, false);
            if let Some(hit) = w.contact {
                let rule_first = broke.is_some_and(|b| b > seen);
                return if hit.ego_speed.abs() < 0.15 || rule_first { Blame::Other } else { Blame::TooFastForBlindSpot };
            }
        }
        Blame::Avoidable
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hh_world::design::ordinary;
    use hh_world::gen_dev::{town, DevOpts};
    use hh_world::rng::Rng;
    use hh_world::town::LaneKind;
    use hh_world::world::WorldOpts;
    use std::sync::Arc;

    /// A car at `ego_v` in the middle of a long street and one other car `gap` metres ahead of its
    /// rear axle in the same lane (behind it if negative) that never notices anybody.
    fn staged(ego_v: f64, gap: f64, other_v: f64) -> World {
        let town = Arc::new(town(3, DevOpts { parked: 0.0 }));
        let mut w = World::new(town.clone(), ordinary(&mut Rng::new(5)), 3, WorldOpts { cars: 1, pushy: 0.0 });
        let lane = (0..town.lanes.len()).filter(|i| town.lanes[*i].kind == LaneKind::Street).max_by(|a, b| town.lanes[*a].len().total_cmp(&town.lanes[*b].len())).unwrap();
        let s = town.lanes[lane].len() * 0.45;
        let (p, h) = town.lanes[lane].at(s);
        (w.vehicle.pos, w.vehicle.psi, w.vehicle.vx) = (p, h, ego_v);
        // The wheels turn with the road, or it would start with a skid.
        w.vehicle.omega = [ego_v / w.vehicle.spec.wheel_radius; 4];
        let a = &mut w.traffic.agents[0];
        (a.lane, a.s, a.choice, a.speed, a.v0, a.reaction) = (lane, s + gap, None, other_v, other_v.max(0.01), 1e9);
        (a.pos, a.heading) = town.lanes[lane].at(s + gap);
        w
    }

    /// Lets it roll, hands off, until they touch. `at` is called before every step.
    fn roll(mut w: World, mut at: impl FnMut(&mut World)) -> Blame {
        let mut tape = Tape::default();
        for _ in 0..400 {
            at(&mut w);
            w.step(&Command::REST, false);
            tape.record(&w, &Command::REST);
            if let Some(c) = w.contact {
                assert!(matches!(c.what, Struck::Agent { .. }), "{c:?}");
                return tape.blame(&w, &c);
            }
        }
        panic!("they never touched");
    }

    #[test]
    fn run_into_while_standing_is_not_its_fault() {
        assert_eq!(roll(staged(0.0, -25.0, 8.0), |_| ()), Blame::HitWhileStanding);
    }

    #[test]
    fn driving_into_a_car_in_plain_view_is_avoidable() {
        assert_eq!(roll(staged(9.0, 40.0, 0.0), |_| ()), Blame::Avoidable);
    }

    #[test]
    fn what_shows_up_too_close_to_stop_for_means_too_fast() {
        // It is not in the world until the car is almost there, so nobody could have seen it.
        let mut w = staged(9.0, 30.0, 0.0);
        w.traffic.target_cars = 0;
        let hidden = w.traffic.agents.pop().unwrap();
        let mut hidden = Some(hidden);
        let blame = roll(w, |w| {
            if hidden.as_ref().is_some_and(|a| a.pos.dist(w.vehicle.footprint().c) < 7.5) {
                w.traffic.agents.extend(hidden.take());
            }
        });
        assert_eq!(blame, Blame::TooFastForBlindSpot);
        assert!(blame.own());
    }

    #[test]
    fn a_rule_broken_in_plain_view_at_the_last_moment_is_the_others() {
        let blame = roll(staged(9.0, 30.0, 0.0), |w| {
            let (c, now) = (w.vehicle.footprint().c, w.time);
            let a = &mut w.traffic.agents[0];
            if a.broke_rule_at.is_none() && a.pos.dist(c) < 7.5 {
                a.broke_rule_at = Some(now);
            }
        });
        assert_eq!(blame, Blame::Other);
        assert!(!blame.own());
    }
}
