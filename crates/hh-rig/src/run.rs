//! One whole run, from meeting the car to the end, and what it is scored on.

use crate::blame::{Blame, Tape};
use crate::{Outcome, Rig};
use hh_driver::futures::{Block, Reason};
use hh_link::TICK_S;
use hh_world::design::ordinary;
use hh_world::gen_dev::{town, DevOpts};
use hh_world::rng::Rng;
use hh_world::world::{Struck, World, WorldOpts};
use std::collections::BTreeMap;
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunSpec {
    pub seed: u64,
    /// Vehicles kept on the road, and the share of drivers that do not give way.
    pub cars: usize,
    pub pushy: f64,
    /// Share of parking slots that are taken.
    pub parked: f64,
    /// Driving time allowed, seconds.
    pub limit: f64,
}

impl RunSpec {
    pub fn rig(&self) -> Rig {
        let t = Arc::new(town(self.seed, DevOpts { parked: self.parked }));
        let mut rng = Rng::new(self.seed ^ 0xC0FFEE);
        let world = World::new(t, ordinary(&mut rng), self.seed, WorldOpts { cars: self.cars, pushy: self.pushy });
        Rig::new(world, true)
    }
}

#[derive(Clone, Debug)]
pub struct RunResult {
    pub seed: u64,
    pub outcome: Outcome,
    pub progress: f64,
    pub goal: f64,
    /// Time and distance spent meeting the car, then driving.
    pub learn_s: f64,
    pub learn_m: f64,
    pub drive_s: f64,
    pub drive_m: f64,
    pub top: f64,
    pub limit: f64,
    pub kerb_strikes: u32,
    pub interventions: u32,
    pub backups: u32,
    pub flips: u32,
    /// Times the car braked harder than 3.5 m/s² while driving.
    pub hard_brakes: u32,
    /// Seconds other drivers spent stopped because of this car, all together.
    pub held_up_others: f64,
    pub ops_peak: u32,
    pub starved: u32,
    pub decisions: u32,
    /// Seconds of driving spent under each kind of reason, and what set off each hard brake.
    pub spent: BTreeMap<&'static str, f64>,
    pub braked_for: BTreeMap<&'static str, u32>,
    /// The last reason given.
    pub why: String,
    /// After a contact: whose it was.
    pub blame: Option<Blame>,
}

/// The kind of a reason, for counting.
pub fn kind(r: &Reason) -> &'static str {
    match r {
        Reason::Cruise => "cruise",
        Reason::Accelerate => "accelerate",
        Reason::Capped(_) => "capped",
        Reason::Bend(_) => "bend",
        Reason::RoadEnds(_) => "road_ends",
        Reason::Tight(_) => "tight",
        Reason::Unsure(_) => "unsure",
        Reason::Yield { .. } => "yield",
        Reason::Hidden { .. } => "hidden",
        Reason::Around(_) => "around",
        Reason::NoEscape(Block::Road(_)) => "no_escape_road",
        Reason::NoEscape(Block::Mover(_)) => "no_escape_mover",
        Reason::NoEscape(Block::Ghost(_)) => "no_escape_hidden",
        Reason::NoEscape(Block::None) => "no_escape",
        Reason::Stuck => "stuck",
        Reason::Backing(_) => "backing",
        Reason::WrongWay => "wrong_way",
        Reason::Standing => "standing",
    }
}

fn counts<T: std::fmt::Display>(m: &BTreeMap<&'static str, T>, digits: usize) -> String {
    let items: Vec<String> = m.iter().map(|(k, v)| format!("\"{k}\":{v:.digits$}")).collect();
    format!("{{{}}}", items.join(","))
}

pub fn run(spec: &RunSpec) -> RunResult {
    let mut r = spec.rig();
    let (mut learn_s, mut learn_m, mut top) = (0.0, 0.0, 0.0f64);
    let mut hard_brakes = 0;
    let mut braking = false;
    let mut spent = BTreeMap::new();
    let mut braked_for = BTreeMap::new();
    let mut began = false;
    let mut out = None;
    let mut tape = Tape::default();
    // First contact has its own limit: ten minutes, then it counts as a timeout.
    let last = ((600.0 + spec.limit) / TICK_S as f64) as u32;
    while out.is_none() && r.world.tick < last {
        r.step();
        tape.record(&r.world, &r.sent);
        out = r.outcome(spec.limit);
        if r.driver.drove_from.is_none() {
            if r.world.time > 600.0 {
                break;
            }
            learn_s = r.world.time;
            learn_m = r.world.distance();
        } else {
            began = true;
            let v = &r.world.vehicle;
            top = top.max(v.vx);
            let hard = v.ax < -3.5 && v.vx > 0.5;
            let why = r.driver.drive.log.last().map_or("none", |w| kind(&w.reason));
            *spent.entry(why).or_insert(0.0) += TICK_S as f64;
            if hard && !braking {
                hard_brakes += 1;
                *braked_for.entry(why).or_insert(0u32) += 1;
            }
            braking = hard || (braking && v.ax < -1.5);
        }
    }
    let blame = match &out {
        Some(Outcome::Contact(c)) => Some(tape.blame(&r.world, c)),
        _ => None,
    };
    RunResult {
        blame,
        seed: spec.seed,
        outcome: out.unwrap_or(Outcome::Timeout),
        progress: r.world.progress(),
        goal: r.world.town.goal_progress,
        learn_s,
        learn_m,
        drive_s: if began { r.world.time - learn_s } else { 0.0 },
        drive_m: r.world.distance() - learn_m,
        top,
        limit: r.world.town.speed_limit,
        kerb_strikes: r.world.kerb_strikes,
        interventions: r.interventions,
        backups: r.driver.drive.backups,
        flips: r.driver.odo.flips,
        hard_brakes,
        held_up_others: r.world.traffic.held_up_by_ego,
        ops_peak: r.driver.drive.ops_peak,
        starved: r.driver.drive.starved,
        decisions: r.driver.drive.decisions,
        spent,
        braked_for,
        why: r.driver.drive.decision.as_ref().map(|d| hh_driver::drive::say(&d.reason)).unwrap_or_default(),
    }
}

fn text(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 32 => out.push(' '),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

impl RunResult {
    /// The outcome in one word.
    pub fn name(&self) -> &'static str {
        match self.outcome {
            Outcome::Arrived => "arrived",
            Outcome::Contact(_) => "contact",
            Outcome::Refused(_) => "refused",
            Outcome::Timeout => "timeout",
            Outcome::Stuck => "stuck",
            Outcome::Left => "left",
        }
    }

    /// One line of JSON.
    pub fn json(&self) -> String {
        let extra = match &self.outcome {
            Outcome::Contact(c) => {
                let what = match c.what {
                    Struck::Solid(k) => format!("{k:?}"),
                    Struck::Agent { kind, .. } => format!("{kind:?}"),
                };
                format!(
                    ",\"contact\":{{\"time\":{:.2},\"what\":{},\"moving\":{},\"ego_speed\":{:.2},\"other_speed\":{:.2},\"closing\":{:.2},\"zone\":\"{:?}\",\"blame\":\"{}\"}}",
                    c.time,
                    text(&what),
                    matches!(c.what, Struck::Agent { .. }),
                    c.ego_speed,
                    c.other_speed,
                    c.closing,
                    c.zone,
                    self.blame.map_or("", Blame::name)
                )
            }
            Outcome::Refused(w) => format!(",\"refused\":{}", text(w)),
            _ => String::new(),
        };
        format!(
            "{{\"seed\":{},\"outcome\":\"{}\",\"progress\":{:.1},\"goal\":{:.1},\"learn_s\":{:.1},\"learn_m\":{:.1},\"drive_s\":{:.1},\"drive_m\":{:.1},\"top\":{:.2},\"limit\":{:.2},\"kerb_strikes\":{},\"interventions\":{},\"backups\":{},\"flips\":{},\"hard_brakes\":{},\"held_up_others\":{:.1},\"ops_peak\":{},\"starved\":{},\"decisions\":{},\"spent\":{},\"braked_for\":{},\"why\":{}{}}}",
            self.seed,
            self.name(),
            self.progress,
            self.goal,
            self.learn_s,
            self.learn_m,
            self.drive_s,
            self.drive_m,
            self.top,
            self.limit,
            self.kerb_strikes,
            self.interventions,
            self.backups,
            self.flips,
            self.hard_brakes,
            self.held_up_others,
            self.ops_peak,
            self.starved,
            self.decisions,
            counts(&self.spent, 1),
            counts(&self.braked_for, 0),
            text(&self.why),
            extra
        )
    }
}
