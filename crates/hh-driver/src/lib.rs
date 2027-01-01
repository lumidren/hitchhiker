//! HITCHHIKER: a driver that gets into a car it has never met.
//!
//! This crate sees `hh_link` and nothing else. It cannot name a type of the simulated world,
//! because it does not depend on it. It contains no table of cars and no map.
#![forbid(unsafe_code)]

pub mod adapt;
pub mod backup;
pub mod belief;
pub mod contact;
pub mod drive;
pub mod futures;
pub mod grid;
pub mod hidden;
pub mod know;
pub mod math;
pub mod odom;
pub mod route;
pub mod sense;
pub mod tracks;

use contact::{Act, Contact, Step};
use drive::Drive;
use hh_link::{Command, Frame, SafetyReport, Sample, Told};
use know::Knowledge;
use math::wrap;
use odom::Odo;
use sense::{Plane, Senses};

/// What the driver is doing, for the outside.
#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    /// Meeting the car: which of the five steps.
    Learning(Step),
    /// Driving towards the destination direction.
    Driving,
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
    pub compass: adapt::Compass,
    pub drive: Drive,
    last: [f32; 3],
    /// Which way the drive was last pushed, once the drive is known: +1 forward, -1 backward.
    drive_hint: f32,
    north_set: bool,
    /// Tick at which driving began.
    pub drove_from: Option<u32>,
}

impl Driver {
    /// The only way to make one: from what a driver may be told.
    pub fn new(told: Told) -> Driver {
        let senses = Senses::new(&told);
        let know = Knowledge::blank(told.max_size[0], told.max_size[1]);
        let odo = Odo::new(senses.wheels.len());
        Driver { told, senses, know, odo, contact: Contact::new(0), scale: adapt::ScaleWatch::default(), compass: adapt::Compass::default(), drive: Drive::new(0.0), last: [0.0; 3], drive_hint: 0.0, north_set: false, drove_from: None }
    }

    pub fn status(&self) -> Status {
        if let Some(r) = self.contact.refused() {
            return Status::Refused(r.text());
        }
        if self.contact.done() {
            return Status::Driving;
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
        let tick = frame.seq;
        // Once it is known which channel drives, only that one can set a standing car moving.
        let commanded = match self.know.drive {
            Some(c) => self.last[c.ch].abs() > 0.05,
            None => self.last.iter().any(|u| u.abs() > 0.02),
        };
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
                if !self.contact.done() {
                    let near = self.senses.lean.plane(ax, ay);
                    for l in &self.senses.lidars {
                        if !l.mount.known() {
                            continue;
                        }
                        if let Some(Sample::Lidar(r)) = frame.samples.get(l.stream) {
                            if let Some(full) = l.fit_ground(r, &Plane { a: seen.a, b: seen.b, c: near.c }, 12.0) {
                                // Flat ground all round: what is measured here is the lean itself.
                                self.senses.lean.correct(&full, 0.3, true);
                                self.senses.lean.learn(full, ax, ay);
                            }
                            break;
                        }
                    }
                } else {
                    // On the road only the stance is followed, slowly: a load changes it.
                    let model = if self.senses.lean.tracked { self.senses.lean.plane_tracked() } else { self.senses.lean.plane(ax, ay) };
                    if (seen.a - model.a).abs() < 0.05 && (seen.b - model.b).abs() < 0.006 {
                        let d = &mut self.senses.lean.drift;
                        d.a += 0.02 * (seen.a - model.a);
                        d.b += 0.02 * (seen.b - model.b);
                    }
                }
            }
        }

        // Which way is the destination? The compass says where north is: roughly from one reading
        // at rest, properly once the car has turned enough for its own iron to show.
        if let Some(m) = &self.senses.motion {
            if m.rot_known && m.fresh {
                if !self.north_set && !self.contact.at_rest() {
                    let field = m.rot.apply(m.mag_rest);
                    let north = field[1].atan2(field[0]);
                    self.drive.dest = math::V2::from_angle(wrap(north + self.told.dest_bearing));
                    self.north_set = true;
                }
                // Readings taken while the body leans mix in the downward part of the field.
                if self.odo.v.abs() > 0.3 && m.ax_slow.abs() < 1.5 && m.ay_slow.abs() < 1.5 {
                    self.compass.add(self.odo.pose.th, m.mag);
                    if tick % 40 == 0 && self.compass.solve() {
                        if let Some(north) = self.compass.north {
                            self.drive.dest = math::V2::from_angle(wrap(north + self.told.dest_bearing));
                        }
                    }
                }
            }
        }

        // The local picture is kept from the first moment, so that it is there when driving starts.
        if !self.contact.at_rest() {
            self.drive.tracker.top = self.told.speed_limit;
            self.drive.see(&self.senses, &self.odo, frame, tick);
            if self.senses.new_scan && !self.contact.done() {
                // First contact judges by echoes. Let it also have those the sensor has lost sight of.
                self.senses.echoes.extend(self.drive.near.echoes(&self.odo.pose));
            }
        }

        let act = if self.contact.done() {
            if self.drove_from.is_none() {
                self.drove_from = Some(tick);
            }
            self.drive.step(&self.senses, &self.know, &self.odo, safety, &self.told, tick)
        } else {
            self.contact.step(&mut self.senses, &mut self.know, &self.odo, safety, &self.told, frame)
        };
        let u = self.raw(act);
        self.last = u;
        self.drive_hint = match self.know.drive {
            Some(c) if u[c.ch].abs() > 0.05 => (u[c.ch] * c.sign).signum(),
            _ => 0.0,
        };
        Command { u }.sanitized()
    }
}
