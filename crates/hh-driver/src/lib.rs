//! HITCHHIKER: a driver that gets into a car it has never met.
//!
//! This crate sees `hh_link` and nothing else. It cannot name a type of the simulated world,
//! because it does not depend on it. It contains no table of cars and no map.
#![forbid(unsafe_code)]

pub mod adapt;
pub mod contact;
pub mod know;
pub mod math;
pub mod odom;
pub mod sense;

use contact::{Act, Contact, Step};
use hh_link::{Command, Frame, SafetyReport, Sample, Told};
use know::Knowledge;
use odom::Odo;
use sense::{Plane, Senses};

/// What the driver is doing, for the outside.
#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    /// Meeting the car: which of the five steps.
    Learning(Step),
    /// Learned enough to drive.
    Ready,
    /// Will not drive this car, and why.
    Refused(String),
}

#[derive(Clone, Debug)]
pub struct Driver {
    pub told: Told,
    pub senses: Senses,
    pub know: Knowledge,
    pub odo: Odo,
    pub contact: Contact,
    pub scale: adapt::ScaleWatch,
    last: [f32; 3],
    /// Which way the drive was last pushed, once the drive is known: +1 forward, -1 backward.
    drive_hint: f32,
}

impl Driver {
    /// The only way to make one: from what a driver may be told.
    pub fn new(told: Told) -> Driver {
        let senses = Senses::new(&told);
        let know = Knowledge::blank(told.max_size[0], told.max_size[1]);
        let odo = Odo::new(senses.wheels.len());
        Driver { told, senses, know, odo, contact: Contact::new(0), scale: adapt::ScaleWatch::default(), last: [0.0; 3], drive_hint: 0.0 }
    }

    pub fn status(&self) -> Status {
        if let Some(r) = self.contact.refused() {
            return Status::Refused(r.text());
        }
        if self.contact.done() {
            return Status::Ready;
        }
        Status::Learning(self.contact.step_number())
    }

    fn raw(&self, act: Act) -> [f32; 3] {
        match act {
            Act::Raw(u) => u,
            Act::Roles { steer, drive, brake } => {
                let mut u = [0.0f32; 3];
                if let Some(c) = self.know.steer {
                    u[c.ch] = c.sign * steer.clamp(-1.0, 1.0);
                }
                if let Some(c) = self.know.drive {
                    u[c.ch] = c.sign * drive.clamp(-1.0, 1.0);
                }
                if let Some(c) = self.know.brake {
                    u[c.ch] = c.sign * brake.clamp(0.0, 1.0);
                }
                u
            }
        }
    }

    /// One frame in, one command out.
    pub fn step(&mut self, frame: &Frame, safety: &SafetyReport) -> Command {
        let commanded = self.last.iter().any(|u| u.abs() > 0.02);
        // In the yard nothing else moves, so whatever keeps its place relative to a sensor while the
        // car moves is the car.
        let learn_body = if !self.contact.done() && !self.contact.at_rest() && self.odo.v.abs() > 0.2 { Some((self.odo.dist, self.odo.pose.th)) } else { None };
        let b = self.know.body;
        self.senses.take(frame, self.contact.at_rest(), learn_body, Some((b.rear, b.front, b.half_width)), self.told.max_size[0]);
        self.odo.update(&mut self.senses, commanded, self.drive_hint);
        // How far a wheel tick is: measured again on every straight stretch.
        self.scale.step(&mut self.senses, &self.odo, frame);

        // Learn how the body leans when it accelerates and turns: the road plane it sees, against what
        // it feels. In the yard the whole ground is flat, so roll can be learned there too.
        if self.senses.new_scan && self.know.channels_known() {
            if let (Some(m), Some(seen)) = (&self.senses.motion, self.senses.lean.seen) {
                let (ax, ay) = (m.ax_slow, m.ay_slow);
                let mut plane = seen;
                if !self.contact.done() {
                    let near = self.senses.lean.plane(ax, ay);
                    for l in &self.senses.lidars {
                        if !l.mount.known() {
                            continue;
                        }
                        if let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) {
                            if let Some(full) = l.fit_ground(r, &Plane { a: seen.a, b: seen.b, c: near.c }, 12.0) {
                                plane.c = full.c;
                            }
                            break;
                        }
                    }
                    self.senses.lean.learn(plane, ax, ay);
                } else {
                    // On the road only the stance is followed, slowly: a load changes it.
                    let model = self.senses.lean.plane(ax, ay);
                    let d = &mut self.senses.lean.drift;
                    d.a += 0.02 * (seen.a - model.a);
                    d.b += 0.02 * (seen.b - model.b);
                }
            }
        }

        let act = self.contact.step(&mut self.senses, &mut self.know, &self.odo, safety, &self.told, frame);
        let u = self.raw(act);
        self.last = u;
        self.drive_hint = match self.know.drive {
            Some(c) if u[c.ch].abs() > 0.05 => (u[c.ch] * c.sign).signum(),
            _ => 0.0,
        };
        Command { u }.sanitized()
    }
}
