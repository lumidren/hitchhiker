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
