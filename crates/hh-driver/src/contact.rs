//! First contact: meeting a car.
//!
//! The order is fixed and no step is skipped:
//!
//! 1. Stand still. Check the signals, their noise, which way gravity points.
//! 2. Tiny pulses at walking speed. Find which channel drives, which brakes, which steers,
//!    and their polarity. Prove the brake before going any faster.
//! 3. Gentle curves. Learn the metric scale, how the car turns and how long the steering takes.
//! 4. Progressive braking. Learn what the brake does at each level and from each speed.
//! 5. Unlock speed only as far as braking has been proven.
//!
//! If a step cannot be completed the car is refused, with the reason in plain words.

use crate::know::{Body, Chan, Knowledge};
use crate::math::*;
use crate::odom::Odo;
use crate::sense::{Class, Echo, Plane, Senses};
use hh_link::{Frame, SafetyReport, Told, TICK_S};

/// What first contact wants done this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Act {
    /// Raw channel values: used while the channels are still being told apart.
    Raw([f32; 3]),
    /// Commands by role, once the roles are known.
    Roles { steer: f32, drive: f32, brake: f32 },
}

impl Act {
    pub const REST: Act = Act::Raw([0.0; 3]);
    fn brake(level: f32) -> Act {
        Act::Roles { steer: 0.0, drive: 0.0, brake: level }
    }
}

/// Why a car was refused.
#[derive(Clone, Debug, PartialEq)]
pub enum Refusal {
    NoWheelSignal,
    NoMotionSensor,
    Blind,
    CannotSeeGround,
    NoRoom,
    NothingMoves,
    NoBrake,
    BrakeNotConfirmed,
    WeakBrake(f32),
    NothingSteers,
    TurnsTooWide(f32),
    NoScale,
    TookTooLong,
}

impl Refusal {
    pub fn text(&self) -> String {
        match self {
            Refusal::NoWheelSignal => "No wheel signal. I cannot measure speed, so I cannot prove the brake.".into(),
            Refusal::NoMotionSensor => "No motion sensor. I cannot feel which way the car moves.".into(),
            Refusal::Blind => "No working range sensor. I would be driving blind.".into(),
            Refusal::CannotSeeGround => "No sensor of mine reaches the ground. I cannot tell road from pavement.".into(),
            Refusal::NoRoom => "Not enough clear space around me for a safe first movement.".into(),
            Refusal::NothingMoves => "No channel moves the car, at any level I am willing to try.".into(),
            Refusal::NoBrake => "I found no channel that slows the car down. I will not drive a car I cannot stop.".into(),
            Refusal::BrakeNotConfirmed => "The safety core did not confirm the brake I found. Without that I stay at walking speed, so I stop here.".into(),
            Refusal::WeakBrake(a) => format!("The brake only manages {a:.1} m/s² at full. That is not enough to drive among people."),
            Refusal::NothingSteers => "No channel turns the car.".into(),
            Refusal::TurnsTooWide(r) => format!("The tightest turn I can make has a radius of {r:.0} m. That does not fit a street corner."),
            Refusal::NoScale => "I could not work out how far a wheel tick is.".into(),
            Refusal::TookTooLong => "I could not finish learning this car in the space and time I had.".into(),
        }
    }
}

/// The five steps, as a number for the outside.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Standing = 1,
    Pulses = 2,
    Curves = 3,
    Braking = 4,
    Unlocked = 5,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    pub tick: u32,
    pub step: Step,
    pub text: String,
}

const DRIVE_LEVELS: [f32; 5] = [0.15, 0.3, 0.5, 0.7, 0.85];
const TEST_LEVELS: [f32; 3] = [0.3, 0.5, 0.85];
/// Steering levels of the curve test, growing, for one side. The other side mirrors it.
const CURVE_PLAN: [(f32, u32); 4] = [(0.25, 30), (0.5, 30), (0.75, 30), (1.0, 40)];
/// Brake runs: speed to reach, drive level on the way, brake level to stop with.
const BRAKE_PLAN: [(f32, f32, f32); 6] = [(2.2, 0.3, 0.3), (3.5, 0.5, 0.5), (5.0, 0.7, 0.7), (6.5, 0.85, 0.85), (8.0, 1.0, 1.0), (8.0, 1.0, 1.0)];

/// True for an echo that something outside the car could have made: not road, and not inside the
/// largest body the car could have.
fn solid(e: &Echo, b: &Body) -> bool {
    matches!(e.class, Class::Thing | Class::Kerb) && !(e.p.x > b.rear - 0.1 && e.p.x < b.front + 0.1 && e.p.y.abs() < b.half_width + 0.1)
}

/// Free distance from the kinematic centre along a heading in the vehicle frame, in a corridor of
/// the given half width.
pub fn corridor(echoes: &[Echo], b: &Body, heading: f32, half: f32, reach: f32) -> f32 {
    let d = V2::from_angle(heading);
    let mut free = reach;
    for e in echoes {
        if !solid(e, b) {
            continue;
        }
        let along = e.p.dot(d);
        if along > 0.0 && along < free && e.p.cross(d).abs() < half {
            free = along;
        }
    }
    free
}

/// Distance from the kinematic centre to the nearest thing that is not road and not the car.
pub fn nearest(echoes: &[Echo], b: &Body) -> f32 {
    let mut best = f32::INFINITY;
    for e in echoes {
        if solid(e, b) {
            best = best.min(e.p.len());
        }
    }
    best
}

/// Room to move forward and backward: free distance beyond the ends of the body.
fn room(echoes: &[Echo], b: &Body) -> (f32, f32) {
    let half = b.half_width + 0.5;
    (corridor(echoes, b, 0.0, half, 60.0) - b.front, corridor(echoes, b, PI, half, 60.0) + b.rear)
}

/// True if something that is not road is inside the space the car would sweep before it could stop.
/// `turn` is the direction it is turning: positive left.
fn too_close(echoes: &[Echo], b: &Body, v: f32, turn: f32, stop: f32) -> bool {
    for e in echoes {
        if !solid(e, b) {
            continue;
        }
        let (along, side) = if v >= 0.0 { (e.p.x - b.front, e.p.y) } else { (b.rear - e.p.x, -e.p.y) };
        if along < -1.0 || along > stop + 1.0 {
            continue;
        }
        // The swept space widens on the side the car is turning to.
        let inside = side * turn > 0.0;
        let widen = if inside { 0.6 * along.max(0.0) * turn.abs().min(1.0) } else { 0.0 };
        if side.abs() < b.half_width + 0.5 + widen {
            return true;
        }
    }
    false
}

/// One hop: roll, coast, try something, come to rest.
#[derive(Clone, Copy, Debug)]
struct Hop {
    dir: f32,
    drive_level: f32,
    v_target: f32,
    /// Channel and value to try while rolling.
    test: Option<(usize, f32)>,
    /// The brake, if known, to end the hop with.
    brake: Option<Chan>,
    st: HopSt,
    n: u32,
    coast: Stat,
    test_dec: Stat,
    test_w: Stat,
    test_v: Stat,
    onset: u32,
    v_test0: f32,
    /// The safety core stepped in during the test: the measurement is worthless.
    spoiled: bool,
    /// Speed by the safety core's reading when the push ended, and the highest it reached after.
    v_release: f32,
    v_top: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HopSt {
    Settle,
    Go,
    Coast,
    Test,
    End,
    Done,
}

impl Hop {
    fn new(dir: f32, drive_level: f32, v_target: f32, test: Option<(usize, f32)>, brake: Option<Chan>) -> Hop {
        Hop { dir, drive_level, v_target, test, brake, st: HopSt::Settle, n: 0, coast: Stat::default(), test_dec: Stat::default(), test_w: Stat::default(), test_v: Stat::default(), onset: 0, v_test0: 0.0, spoiled: false, v_release: 0.0, v_top: 0.0 }
    }

    /// Advances the hop. `drive` is the drive channel with the polarity that goes forward.
    fn step(&mut self, drive: Chan, o: &Odo, ax: f32, safety: &SafetyReport) -> [f32; 3] {
        let mut u = [0.0f32; 3];
        let v = o.v;
        // Deceleration along the direction of travel.
        let dec = -ax * if v >= 0.0 { 1.0 } else { -1.0 };
        self.n += 1;
        match self.st {
            HopSt::Settle => {
                if o.standing() && self.n >= 10 {
                    self.st = HopSt::Go;
                    self.n = 0;
                }
            }
            HopSt::Go => {
                u[drive.ch] = drive.sign * self.dir * self.drive_level;
                // The safety core's own speed reads high, and it is the one that counts.
                if v.abs() >= self.v_target || safety.speed >= self.v_target + 0.25 || self.n > 70 {
                    self.st = HopSt::Coast;
                    self.n = 0;
                    self.v_release = safety.speed.max(v.abs());
                    self.v_top = self.v_release;
                }
            }
            HopSt::Coast => {
                self.v_top = self.v_top.max(safety.speed).max(v.abs());
                if safety.intervened {
                    self.spoiled = true;
                }
                // Let the drive die away before trying anything.
                if self.n >= 8 {
                    self.st = if self.test.is_some() { HopSt::Test } else { HopSt::End };
                    self.n = 0;
                    self.v_test0 = v.abs();
                }
            }
            HopSt::Test => {
                let (ch, val) = self.test.unwrap();
                u[ch] = val;
                if safety.intervened || safety.stopping {
                    self.spoiled = true;
                }
                if self.onset == 0 && dec > 0.5 {
                    self.onset = self.n;
                }
                if self.n > 2 && v.abs() > 0.2 {
                    self.test_dec.add(dec);
                    self.test_w.add(o.w);
                    self.test_v.add(v);
                }
                if self.n >= 14 {
                    self.st = HopSt::End;
                    self.n = 0;
                }
            }
            HopSt::End => {
                match self.brake {
                    Some(b) if self.n > 12 || self.test.map_or(false, |t| t.0 == b.ch) => u[b.ch] = b.sign * 0.35,
                    _ => {
                        // Rolling with nothing pushed: this is what drag alone does.
                        if self.n >= 8 && v.abs() > 0.25 {
                            self.coast.add(dec);
                        }
                    }
                }
                if o.standing() && self.n >= 6 || self.n > 500 {
                    self.st = HopSt::Done;
                }
            }
            HopSt::Done => {}
        }
        u
    }

    fn done(&self) -> bool {
        self.st == HopSt::Done
    }

    fn curvature(&self) -> f32 {
        if self.test_v.n < 2.0 || self.test_v.mean().abs() < 0.2 {
            return 0.0;
        }
        self.test_w.mean() / self.test_v.mean()
    }
}

/// Going somewhere inside the yard: to a point, then to a heading, at a careful speed.
#[derive(Clone, Copy, Debug)]
struct Move {
    target: Option<V2>,
    heading: Option<f32>,
    n: u32,
    /// Frames left of backing away from something.
    backing: u32,
    trips: u32,
    then: After,
    /// Survey the space before setting off.
    look: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum After {
    Curves(usize),
    Run(usize),
}

#[derive(Clone, Debug)]
struct Curves {
    side: usize,
    seg: usize,
    n: u32,
    k_prev: f32,
    stat: Stat,
    samples: Vec<f32>,
}

#[derive(Clone, Debug)]
struct Run {
    run: usize,
    st: u8,
    n: u32,
    heading: f32,
    v0: f32,
    dec: Stat,
    acc: Line,
    coast: Stat,
    vi: f32,
    locked: u32,
    dist0: f32,
}

impl Run {
    fn new(run: usize, heading: f32, dist: f32) -> Run {
        Run { run, st: 0, n: 0, heading, v0: 0.0, dec: Stat::default(), acc: Line::default(), coast: Stat::default(), vi: 0.0, locked: 0, dist0: dist }
    }
}

#[derive(Clone, Debug)]
enum Phase {
    Stand { n: u32 },
    FindDrive { level: usize, cand: usize, n: u32, pushing: bool, moved: [Option<f32>; 2], accel: Line, ticks0: u64 },
    FindBrake { level: usize, cand: usize, hop: Hop, seen: [(f32, f32); 4], redo: u32 },
    ProveBrake { i: usize, hop: Hop },
    Scale { st: u8, n: u32, w: Stat, start: f32 },
    Move(Move),
    Curves(Curves),
    Run(Run),
    Done,
    Refused(Refusal),
}

/// What a frame of first contact works with.
struct Ctx<'a> {
    s: &'a mut Senses,
    k: &'a mut Knowledge,
    o: &'a Odo,
    safety: &'a SafetyReport,
    told: &'a Told,
    tick: u32,
    ax: f32,
}

#[derive(Clone, Debug)]
pub struct Contact {
    phase: Phase,
    pub notes: Vec<Note>,
    pub started: u32,
    /// Level and acceleration at which the drive first answered.
    first_drive: (f32, f32),
    /// Curvature per unit of steering command, roughly, from the first pulses.
    rough_curv: f32,
    steer_ch: usize,
    dir_next: f32,
    /// How much the speed runs on after a push ends, at most, by the safety core's reading.
    overshoot: f32,
    coasts: Vec<f32>,
    dead: Vec<f32>,
    /// The middle of the open space and the direction of its longest run, in the odometry frame.
    centre: V2,
    axis: f32,
    half_len: f32,
    surveyed: bool,
    surveys: u32,
    curve_tries: [u32; 2],
    runs_tried: u32,
    turned_for: Option<usize>,
    confirmed: bool,
    confirm_level: f32,
    pub distance_at_ready: f32,
}

impl Contact {
    pub fn new(tick: u32) -> Contact {
        Contact {
            phase: Phase::Stand { n: 0 },
            notes: Vec::new(),
            started: tick,
            first_drive: (0.0, 0.0),
            rough_curv: 0.0,
            steer_ch: 0,
            dir_next: 1.0,
            overshoot: 0.0,
            coasts: Vec::new(),
            dead: Vec::new(),
            centre: V2::ZERO,
            axis: 0.0,
            half_len: 0.0,
            surveyed: false,
            surveys: 0,
            curve_tries: [0; 2],
            runs_tried: 0,
            turned_for: None,
            confirmed: false,
            confirm_level: 0.0,
            distance_at_ready: 0.0,
        }
    }

    pub fn step_number(&self) -> Step {
        match &self.phase {
            Phase::Stand { .. } => Step::Standing,
            Phase::FindDrive { .. } | Phase::FindBrake { .. } | Phase::ProveBrake { .. } => Step::Pulses,
            Phase::Scale { .. } | Phase::Curves(_) => Step::Curves,
            Phase::Move(m) => match m.then {
                After::Curves(_) => Step::Curves,
                After::Run(_) => Step::Braking,
            },
            Phase::Run(_) => Step::Braking,
            Phase::Done | Phase::Refused(_) => Step::Unlocked,
        }
    }

    pub fn done(&self) -> bool {
        matches!(self.phase, Phase::Done)
    }

    /// A short name of where first contact is, for logs.
    pub fn phase_name(&self) -> String {
        match &self.phase {
            Phase::Stand { n } => format!("stand {n}"),
            Phase::FindDrive { level, cand, .. } => format!("find-drive level {level} candidate {cand}"),
            Phase::FindBrake { level, cand, hop, .. } => format!("find-brake level {level} candidate {cand} hop {:?}", hop.st),
            Phase::ProveBrake { i, hop } => format!("prove-brake {i} hop {:?}", hop.st),
            Phase::Scale { st, n, .. } => format!("scale state {st} frame {n}"),
            Phase::Move(m) => format!("move to {:?} heading {:?} then {:?}, frame {} backing {} trips {}", m.target, m.heading, m.then, m.n, m.backing, m.trips),
            Phase::Curves(c) => format!("curves side {} segment {} frame {}", c.side, c.seg, c.n),
            Phase::Run(r) => format!("brake run {} state {} frame {}", r.run, r.st, r.n),
            Phase::Done => "done".into(),
            Phase::Refused(_) => "refused".into(),
        }
    }

    pub fn refused(&self) -> Option<&Refusal> {
        match &self.phase {
            Phase::Refused(r) => Some(r),
            _ => None,
        }
    }

    /// True while the car must be treated as standing still for calibration.
    pub fn at_rest(&self) -> bool {
        matches!(self.phase, Phase::Stand { .. })
    }

    fn note(&mut self, tick: u32, step: Step, text: String) {
        self.notes.push(Note { tick, step, text });
    }

    fn refuse(&mut self, tick: u32, step: Step, r: Refusal) -> (Phase, Act) {
        self.note(tick, step, format!("Refusing. {}", r.text()));
        (Phase::Refused(r), Act::REST)
    }

    /// One frame of first contact.
    pub fn step(&mut self, s: &mut Senses, k: &mut Knowledge, o: &Odo, safety: &SafetyReport, told: &Told, frame: &Frame) -> Act {
        let tick = frame.seq;
        let ax = s.motion.as_ref().map_or(0.0, |m| m.ax);
        let step = self.step_number();
        let phase = std::mem::replace(&mut self.phase, Phase::Done);
        if tick.saturating_sub(self.started) > 20 * 60 * 8 && !matches!(phase, Phase::Done | Phase::Refused(_)) {
            let (p, a) = self.refuse(tick, step, Refusal::TookTooLong);
            self.phase = p;
            return a;
        }
        let mut c = Ctx { s, k, o, safety, told, tick, ax };
        let (next, act) = match phase {
            Phase::Stand { n } => self.stand(n, &mut c),
            Phase::FindDrive { level, cand, n, pushing, moved, accel, ticks0 } => self.find_drive(level, cand, n, pushing, moved, accel, ticks0, &mut c),
            Phase::FindBrake { level, cand, hop, seen, redo } => self.find_brake(level, cand, hop, seen, redo, &mut c),
            Phase::ProveBrake { i, hop } => self.prove_brake(i, hop, &mut c),
            Phase::Scale { st, n, w, start } => self.scale(st, n, w, start, &mut c),
            Phase::Move(m) => self.moving(m, &mut c),
            Phase::Curves(cv) => self.curves(cv, &mut c),
            Phase::Run(r) => self.run(r, &mut c),
            Phase::Done => (Phase::Done, Act::brake(0.3)),
            Phase::Refused(r) => {
                let act = if c.k.brake.is_some() { Act::brake(0.5) } else { Act::REST };
                (Phase::Refused(r), act)
            }
        };
        self.phase = next;
        act
    }

    // ----------------------------------------------------------------------------------------- 1

    fn stand(&mut self, n: u32, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Standing;
        if n < 60 || (n > 60 && n < 66) {
            return (Phase::Stand { n: n + 1 }, Act::REST);
        }
        if n >= 66 {
            let near = nearest(&c.s.echoes, &c.k.body);
            let own: usize = c.s.lidars.iter().map(|l| l.own_cells()).sum();
            self.note(c.tick, step, format!("{own} patches of what I see are probably my own body. The nearest thing that is not me is {near:.1} m away."));
            let (f, b) = room_both(c);
            if f.max(b) < 6.0 {
                return self.refuse(c.tick, step, Refusal::NoRoom);
            }
            return (Phase::FindDrive { level: 0, cand: 0, n: 0, pushing: false, moved: [None, None], accel: Line::default(), ticks0: 0 }, Act::REST);
        }
        // What is alive?
        if c.s.wheels.is_empty() || c.s.wheels_alive() == 0 {
            return self.refuse(c.tick, step, Refusal::NoWheelSignal);
        }
        let Some(m) = c.s.motion.as_mut() else {
            return self.refuse(c.tick, step, Refusal::NoMotionSensor);
        };
        if !m.alive() {
            return self.refuse(c.tick, step, Refusal::NoMotionSensor);
        }
        m.settle();
        let g = len3(m.g_sensor);
        let (acc_sd, gyro_sd) = (m.accel_sd, m.gyro_sd);
        let seeing = c.s.lidars.iter().filter(|l| l.silent < 6 && l.fill > 0.05).count();
        if seeing == 0 {
            return self.refuse(c.tick, step, Refusal::Blind);
        }
        // The body, as far as located things pin it down.
        c.k.body = body_from_told(c.told);
        // Echoes inside the largest body the car could have are taken to be the car itself, until
        // it moves and shows otherwise.
        let b = c.k.body;
        for l in &mut c.s.lidars {
            if l.mount.known() {
                l.mark_suspects_in(b.rear, b.front, b.half_width);
            } else {
                l.mark_suspects(c.told.max_size[0] * 0.75);
            }
        }
        // The road plane as seen from the standing car.
        let mut plane = None;
        for l in &c.s.lidars {
            if !l.mount.known() {
                continue;
            }
            let rest = l.rest.clone();
            if let Some(p) = l.fit_ground(&rest, &Plane::default(), 12.0).and_then(|p| l.fit_ground(&rest, &p, 12.0)) {
                plane = Some(p);
                break;
            }
        }
        match plane {
            Some(p) => c.s.lean.rest = p,
            None => return self.refuse(c.tick, step, Refusal::CannotSeeGround),
        }
        self.note(c.tick, step, format!("Standing still. Gravity reads {g:.2} m/s², noise {acc_sd:.3} m/s² and {gyro_sd:.4} rad/s. {} wheel signals quiet, {} lidar seeing.", c.s.wheels_alive(), seeing));
        // The next scans are read with the car's own body masked and the road plane known.
        (Phase::Stand { n: n + 1 }, Act::REST)
    }

    // ----------------------------------------------------------------------------------------- 2

    #[allow(clippy::too_many_arguments)]
    fn find_drive(&mut self, level: usize, cand: usize, n: u32, pushing: bool, mut moved: [Option<f32>; 2], mut accel: Line, ticks0: u64, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Pulses;
        let ch = cand / 2;
        let sign = if cand % 2 == 0 { 1.0 } else { -1.0 };
        let total: u64 = c.s.wheels.iter().map(|w| w.total).max().unwrap_or(0);
        let o = c.o;
        if !pushing {
            // Wait for rest between pulses.
            if o.standing() && n >= 12 {
                let (f, b) = room_both(c);
                if f.min(b) < 3.0 {
                    return self.refuse(c.tick, step, Refusal::NoRoom);
                }
                return (Phase::FindDrive { level, cand, n: 0, pushing: true, moved, accel: Line::default(), ticks0: total }, Act::REST);
            }
            return (Phase::FindDrive { level, cand, n: n + 1, pushing, moved, accel, ticks0 }, Act::REST);
        }
        let mut u = [0.0f32; 3];
        u[ch] = sign * DRIVE_LEVELS[level];
        if o.v.abs() > 0.15 {
            accel.add(n as f32 * TICK_S, o.v.abs());
        }
        let has_moved = o.v.abs() > 0.45 || total.saturating_sub(ticks0) >= 4 || c.safety.speed > 0.7;
        if !has_moved && n < 26 {
            return (Phase::FindDrive { level, cand, n: n + 1, pushing, moved, accel, ticks0 }, Act::Raw(u));
        }
        // The pulse is over. What did it do?
        if has_moved {
            moved[cand % 2] = Some(o.v);
            let a = accel.fit().map_or(0.3, |(_, b)| b).clamp(0.05, 6.0);
            if self.first_drive.0 == 0.0 {
                self.first_drive = (DRIVE_LEVELS[level], a);
            }
            c.k.accel.learn(DRIVE_LEVELS[level], a, 1.0);
        }
        if cand % 2 == 0 {
            // Try the other polarity of this channel next.
            return (Phase::FindDrive { level, cand: cand + 1, n: 0, pushing: false, moved, accel, ticks0 }, Act::REST);
        }
        match moved {
            [Some(a), Some(b)] if a * b < 0.0 => {
                let fwd = if a > 0.0 { 1.0 } else { -1.0 };
                c.k.drive = Some(Chan { ch, sign: fwd });
                self.note(c.tick, step, format!("Channel {} moves the car. {} is forward. It answered at {:.0} % with {:.1} m/s².", ch, if fwd > 0.0 { "Positive" } else { "Negative" }, self.first_drive.0 * 100.0, self.first_drive.1));
                self.start_brake_search(0, c)
            }
            [Some(_), None] | [None, Some(_)] => {
                // One polarity moved it. Give both a stronger push before deciding.
                if level + 1 < DRIVE_LEVELS.len() {
                    (Phase::FindDrive { level: level + 1, cand: cand - 1, n: 0, pushing: false, moved: [None, None], accel, ticks0 }, Act::REST)
                } else {
                    self.refuse(c.tick, step, Refusal::NothingMoves)
                }
            }
            // Both polarities pushed it the same way: not something to drive.
            [Some(_), Some(_)] => self.refuse(c.tick, step, Refusal::NothingMoves),
            [None, None] => {
                if cand + 1 < 6 {
                    (Phase::FindDrive { level, cand: cand + 1, n: 0, pushing: false, moved: [None, None], accel, ticks0 }, Act::REST)
                } else if level + 1 < DRIVE_LEVELS.len() {
                    (Phase::FindDrive { level: level + 1, cand: 0, n: 0, pushing: false, moved: [None, None], accel, ticks0 }, Act::REST)
                } else {
                    self.refuse(c.tick, step, Refusal::NothingMoves)
                }
            }
        }
    }

    /// Drive level that should give about 0.8 m/s², from what the first pulses showed.
    fn hop_level(&self) -> f32 {
        let (lvl, a) = self.first_drive;
        (lvl * 0.8 / a.max(0.1)).clamp(lvl.min(0.85), 0.85).max(0.15)
    }

    fn candidates(k: &Knowledge) -> [(usize, f32); 4] {
        let d = k.drive.map_or(0, |c| c.ch);
        let others: Vec<usize> = (0..3).filter(|c| *c != d).collect();
        [(others[0], 1.0), (others[0], -1.0), (others[1], 1.0), (others[1], -1.0)]
    }

    /// Speed at which to end a push so that the car, running on, stays under walking speed by the
    /// safety core's reading.
    fn release_at(&self, wanted: f32) -> f32 {
        wanted.min(1.15 - self.overshoot).max(0.3)
    }

    fn note_hop(&mut self, hop: &Hop) {
        if hop.v_release > 0.0 {
            self.overshoot = self.overshoot.max(hop.v_top - hop.v_release).min(1.0);
        }
    }

    /// Which way to hop: where there is room, alternating when there is room both ways.
    fn pick_dir(&mut self, c: &Ctx, need: f32) -> Option<f32> {
        let (f, b) = room_both(c);
        let d = if f >= need + 5.0 && b >= need + 5.0 {
            self.dir_next
        } else if f >= b {
            1.0
        } else {
            -1.0
        };
        if (if d > 0.0 { f } else { b }) < need {
            return None;
        }
        self.dir_next = -d;
        Some(d)
    }

    fn coast_now(&self) -> f32 {
        if self.coasts.is_empty() {
            return 0.3;
        }
        let mut v = self.coasts.clone();
        median(&mut v).clamp(0.02, 1.5)
    }

    fn start_brake_search(&mut self, level: usize, c: &mut Ctx) -> (Phase, Act) {
        let (ch, sign) = Contact::candidates(c.k)[0];
        let Some(dir) = self.pick_dir(c, 5.5) else { return self.refuse(c.tick, Step::Pulses, Refusal::NoRoom) };
        let hop = Hop::new(dir, self.hop_level(), self.release_at(0.8), Some((ch, sign * TEST_LEVELS[level])), None);
        (Phase::FindBrake { level, cand: 0, hop, seen: [(0.0, 0.0); 4], redo: 0 }, Act::REST)
    }

    fn find_brake(&mut self, level: usize, cand: usize, mut hop: Hop, mut seen: [(f32, f32); 4], redo: u32, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Pulses;
        let drive = c.k.drive.unwrap();
        let u = hop.step(drive, c.o, c.ax, c.safety);
        if !hop.done() {
            return (Phase::FindBrake { level, cand, hop, seen, redo }, Act::Raw(u));
        }
        self.note_hop(&hop);
        if hop.coast.n >= 4.0 {
            self.coasts.push(hop.coast.mean());
            c.k.coast = self.coast_now();
        }
        let cands = Contact::candidates(c.k);
        if hop.spoiled && redo < 2 {
            // The safety core cut in. Try the same thing again, slower.
            let Some(dir) = self.pick_dir(c, 5.5) else { return self.refuse(c.tick, step, Refusal::NoRoom) };
            let (ch, sign) = cands[cand];
            let again = Hop::new(dir, self.hop_level(), self.release_at(hop.v_target - 0.1), Some((ch, sign * TEST_LEVELS[level])), None);
            return (Phase::FindBrake { level, cand, hop: again, seen, redo: redo + 1 }, Act::REST);
        }
        seen[cand] = (hop.test_dec.mean(), hop.curvature());
        if cand + 1 < 4 {
            let (ch, sign) = cands[cand + 1];
            let Some(dir) = self.pick_dir(c, 5.5) else { return self.refuse(c.tick, step, Refusal::NoRoom) };
            let next = Hop::new(dir, self.hop_level(), self.release_at(0.8), Some((ch, sign * TEST_LEVELS[level])), None);
            return (Phase::FindBrake { level, cand: cand + 1, hop: next, seen, redo: 0 }, Act::REST);
        }
        // All four tried at this level. A brake slows the car much more than drag does.
        let coast = self.coast_now();
        let mut best: Option<usize> = None;
        for i in 0..4 {
            let dec = seen[i].0;
            if dec >= 0.8 && dec >= 2.0 * coast + 0.3 && best.map_or(true, |b| dec > seen[b].0) {
                best = Some(i);
            }
        }
        let Some(b) = best else {
            if level + 1 < TEST_LEVELS.len() {
                return self.start_brake_search(level + 1, c);
            }
            return self.refuse(c.tick, step, Refusal::NoBrake);
        };
        let (bch, bsign) = cands[b];
        let brake = Chan { ch: bch, sign: bsign };
        c.k.brake = Some(brake);
        c.k.decel.learn(0.0, coast, 1.0);
        c.k.accel.learn(0.0, -coast, 1.0);
        c.k.decel.learn(TEST_LEVELS[level], seen[b].0, 1.0);
        self.note(c.tick, step, format!("Channel {}, {}, brakes: {:.1} m/s² at {:.0} %, against {:.2} m/s² when coasting.", bch, if bsign > 0.0 { "positive" } else { "negative" }, seen[b].0, TEST_LEVELS[level] * 100.0, coast));
        // The remaining channel has to be the steering.
        let sch = (0..3).find(|x| *x != bch && *x != drive.ch).unwrap();
        self.steer_ch = sch;
        let mut plus = 0.0;
        let mut minus = 0.0;
        for i in 0..4 {
            if cands[i].0 == sch {
                if cands[i].1 > 0.0 {
                    plus = seen[i].1;
                } else {
                    minus = seen[i].1;
                }
            }
        }
        let gain = (plus - minus) * 0.5 / TEST_LEVELS[level];
        if gain.abs() >= 0.01 && plus * minus <= 0.0 {
            c.k.steer = Some(Chan { ch: sch, sign: gain.signum() });
            self.rough_curv = gain.abs();
            self.note(c.tick, step, format!("Channel {} steers. {} turns left. Roughly {:.0} m radius at full.", sch, if gain > 0.0 { "Positive" } else { "Negative" }, 1.0 / gain.abs().max(1e-3)));
        }
        let Some(dir) = self.pick_dir(c, 4.0) else { return self.refuse(c.tick, step, Refusal::NoRoom) };
        let hop = Hop::new(dir, self.hop_level(), self.release_at(0.9), Some((bch, bsign * 0.3)), Some(brake));
        (Phase::ProveBrake { i: 0, hop }, Act::REST)
    }

    fn prove_brake(&mut self, i: usize, mut hop: Hop, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Pulses;
        let drive = c.k.drive.unwrap();
        let brake = c.k.brake.unwrap();
        let u = hop.step(drive, c.o, c.ax, c.safety);
        if !hop.done() {
            return (Phase::ProveBrake { i, hop }, Act::Raw(u));
        }
        self.note_hop(&hop);
        let tested = hop.test.unwrap_or((brake.ch, 0.3));
        if tested.0 == brake.ch && hop.test_dec.n >= 2.0 && !hop.spoiled {
            let d = hop.test_dec.mean();
            let level = tested.1.abs();
            c.k.decel.learn(level, d, 1.0);
            c.k.decel_proven = c.k.decel_proven.max(d);
            c.k.grip_proven = c.k.grip_proven.max(d);
            c.k.braked_from = c.k.braked_from.max(hop.v_test0);
            if hop.onset > 0 {
                let dead = hop.onset as f32 * TICK_S;
                c.k.brake_dead = if c.k.brake_dead_sd > 0.15 { dead } else { 0.6 * c.k.brake_dead + 0.4 * dead };
                c.k.brake_dead_sd = 0.08;
            }
        }
        if tested.0 == self.steer_ch && c.k.steer.is_none() && !hop.spoiled {
            // The hop just finished was a harder steering try.
            let cv = hop.curvature();
            if cv.abs() > 0.008 {
                let gain = cv / tested.1;
                c.k.steer = Some(Chan { ch: self.steer_ch, sign: gain.signum() });
                self.rough_curv = gain.abs();
                self.note(c.tick, step, format!("Channel {} steers, once pushed harder. {} turns left. Roughly {:.0} m radius at full.", self.steer_ch, if gain > 0.0 { "Positive" } else { "Negative" }, 1.0 / gain.abs().max(1e-3)));
            }
        }
        if i >= 12 {
            return if c.k.steer.is_none() { self.refuse(c.tick, step, Refusal::NothingSteers) } else { self.refuse(c.tick, step, Refusal::BrakeNotConfirmed) };
        }
        let Some(dir) = self.pick_dir(c, 4.0) else { return self.refuse(c.tick, step, Refusal::NoRoom) };
        let levels = [0.3, 0.5, 0.5, 0.7];
        if c.k.steer.is_none() && i >= 1 {
            let val = if i % 2 == 0 { 0.7 } else { -0.7 };
            let next = Hop::new(dir, self.hop_level(), self.release_at(0.8), Some((self.steer_ch, val)), Some(brake));
            return (Phase::ProveBrake { i: i + 1, hop: next }, Act::REST);
        }
        if i + 1 < levels.len() || !c.safety.brake_proven {
            let lvl = levels[(i + 1).min(levels.len() - 1)];
            let next = Hop::new(dir, self.hop_level(), self.release_at(0.9), Some((brake.ch, brake.sign * lvl)), Some(brake));
            return (Phase::ProveBrake { i: i + 1, hop: next }, Act::REST);
        }
        self.note(c.tick, step, format!("Brake proven, up to {:.1} m/s². It bites after {:.2} s. The safety core agrees.", c.k.decel_proven, c.k.brake_dead));
        (Phase::Scale { st: 0, n: 0, w: Stat::default(), start: c.o.dist }, Act::brake(0.3))
    }

    // ----------------------------------------------------------------------------------------- 3

    /// Steering command for a wanted curvature, with whatever is known so far.
    fn steer_cmd(&self, k: &Knowledge, curv: f32, v: f32) -> f32 {
        if k.curvature.tried() >= 3 {
            k.steer_for(curv, v)
        } else {
            (curv / self.rough_curv.max(0.02)).clamp(-0.8, 0.8)
        }
    }

    /// Speed control with what is known so far. Forward only.
    fn hold_speed(k: &Knowledge, o: &Odo, safety: &SafetyReport, target: f32, steer: f32) -> Act {
        let v = o.v;
        // Stay inside what the safety core allows, by its own reading of the speed.
        let target = target.min((safety.ceiling * 0.9 - (safety.speed - v).max(0.0)).max(0.4));
        let err = target - v;
        if err > -0.3 {
            let a = (1.5 * err).clamp(-0.3, 1.2);
            let floor = if err > 0.3 && v < 0.3 { 0.15 } else { 0.0 };
            Act::Roles { steer, drive: k.drive_for(a, v).max(floor), brake: 0.0 }
        } else {
            let d = (-1.5 * err).clamp(0.4, 2.5);
            Act::Roles { steer, drive: 0.0, brake: k.brake_for(d).max(0.15) }
        }
    }

    fn scale(&mut self, st: u8, n: u32, mut w: Stat, start: f32, c: &mut Ctx) -> (Phase, Act) {
        // A straight run. While it lasts, the scale watch measures how far a wheel tick is against
        // whatever stands ahead or behind.
        let (f, _) = room_both(c);
        let want = 7.0f32.min(f - 3.0);
        let o = c.o;
        match st {
            0 => {
                if !o.standing() || n < 14 {
                    let n = if o.standing() { n + 1 } else { 0 };
                    return (Phase::Scale { st, n, w, start }, Act::brake(0.3));
                }
                if want < 2.0 {
                    // No room ahead for a straight run here. There will be straight runs later.
                    return self.finish_scale(w, c);
                }
                (Phase::Scale { st: 1, n: 0, w, start: o.dist }, Act::REST)
            }
            1 => {
                let gone = o.dist - start;
                if o.v > 0.5 && o.w.abs() < 0.04 {
                    w.add(o.w / o.v);
                }
                if gone >= want || f < 2.5 || n > 400 {
                    return (Phase::Scale { st: 2, n: 0, w, start }, Act::brake(0.35));
                }
                (Phase::Scale { st, n: n + 1, w, start }, Contact::hold_speed(c.k, o, c.safety, 1.1, 0.0))
            }
            _ => {
                if o.standing() && n > 8 {
                    return self.finish_scale(w, c);
                }
                (Phase::Scale { st, n: n + 1, w, start }, Act::brake(0.35))
            }
        }
    }

    fn finish_scale(&mut self, w: Stat, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Curves;
        let exact: Vec<f32> = c.s.wheels.iter().filter(|w| w.scale > 0.0 && w.scale_sd < 0.05 * w.scale).map(|w| w.scale).collect();
        if !exact.is_empty() {
            let mean = exact.iter().sum::<f32>() / exact.len() as f32;
            self.note(c.tick, step, format!("A wheel tick is {:.1} mm, measured against what stands around me.", mean * 1000.0));
        } else if c.s.wheels.iter().any(|w| w.scale > 0.0) {
            self.note(c.tick, step, "Nothing ahead or behind to measure against yet. For now a wheel tick is scaled from acceleration alone, good to about a tenth.".into());
        } else {
            return self.refuse(c.tick, step, Refusal::NoScale);
        }
        if w.n >= 10.0 {
            c.k.curvature.learn(0.0, w.mean(), 2.0);
        }
        if c.k.steer.is_none() {
            return self.refuse(c.tick, step, Refusal::NothingSteers);
        }
        self.go_to_centre(After::Curves(0), c)
    }

    /// Finds the middle of the open space and the direction of its longest straight run.
    fn survey(&mut self, c: &Ctx) {
        let things: Vec<V2> = c.s.echoes.iter().filter(|e| solid(e, &c.k.body)).map(|e| e.p).collect();
        if things.len() < 8 {
            self.centre = c.o.pose.p;
            self.axis = c.o.pose.th;
            return;
        }
        // How far the view reaches in each direction.
        // A direction with no echo at all is not known to be free: it may simply be out of range.
        let bins = 72;
        let mut reach = vec![f32::INFINITY; bins];
        for p in &things {
            let b = (((p.angle() + PI) / TAU * bins as f32) as usize).min(bins - 1);
            reach[b] = reach[b].min(p.len());
        }
        for r in &mut reach {
            if !r.is_finite() {
                *r = 0.0;
            }
        }
        let mut best = (0.0f32, V2::ZERO);
        let mut gx = -32.5;
        while gx <= 32.5 {
            let mut gy = -32.5;
            while gy <= 32.5 {
                let p = v2(gx, gy);
                let b = (((p.angle() + PI) / TAU * bins as f32) as usize).min(bins - 1);
                if p.len() < reach[b] - 1.5 {
                    let mut clear = f32::INFINITY;
                    for t in things.iter().step_by(2) {
                        clear = clear.min(t.dist(p));
                    }
                    if clear > best.0 {
                        best = (clear, p);
                    }
                }
                gy += 2.5;
            }
            gx += 2.5;
        }
        // Longest straight line through that point.
        let mut axis = (0.0f32, 0.0f32);
        for i in 0..36 {
            let h = i as f32 * PI / 36.0;
            let d = V2::from_angle(h);
            let (mut fwd, mut back) = (60.0f32, 60.0f32);
            for t in &things {
                let r = *t - best.1;
                if r.cross(d).abs() < 2.0 {
                    let a = r.dot(d);
                    if a > 0.0 {
                        fwd = fwd.min(a);
                    } else {
                        back = back.min(-a);
                    }
                }
            }
            // Balanced about the middle: a line that escapes through an opening on one side is no
            // longer than its short side.
            let len = 2.0 * fwd.min(back);
            if len > axis.0 {
                axis = (len, h);
            }
        }
        self.centre = c.o.pose.outward(best.1);
        self.axis = wrap(c.o.pose.th + axis.1);
        self.half_len = axis.0 * 0.5;
        self.surveyed = true;
        self.note(c.tick, Step::Curves, format!("The open space around me is about {:.0} m long and {:.0} m clear all round at its middle, which is {:.0} m from here.", axis.0, best.0, best.1.len()));
    }

    fn go_to_centre(&mut self, then: After, _c: &mut Ctx) -> (Phase, Act) {
        // The first two times, look around first, once the car has settled on its springs: from
        // nearer the middle more of the far side is in range.
        let look = self.surveys < 2;
        (Phase::Move(Move { target: Some(self.centre), heading: Some(self.axis), n: 0, backing: 0, trips: 0, then, look }), Act::brake(0.3))
    }

    fn after_move(&mut self, then: After, c: &mut Ctx) -> (Phase, Act) {
        match then {
            After::Curves(side) => (Phase::Curves(Curves { side, seg: 0, n: 0, k_prev: 0.0, stat: Stat::default(), samples: Vec::new() }), Act::REST),
            After::Run(run) => (Phase::Run(Run::new(run, c.o.pose.th, c.o.dist)), Act::brake(0.3)),
        }
    }

    fn moving(&mut self, mut m: Move, c: &mut Ctx) -> (Phase, Act) {
        let o = c.o;
        if m.look || (m.target.is_some() && m.n < 2 && !o.standing()) {
            // Stand for most of a second, then look.
            m.n = if o.standing() { m.n + 1 } else { 0 };
            if m.n < 16 && m.look {
                return (Phase::Move(m), Act::brake(0.3));
            }
            if m.look {
                self.surveys += 1;
                self.survey(c);
                m.look = false;
                m.target = Some(self.centre);
            }
            // Face along the long direction, whichever way is nearer.
            if m.heading.is_some() && m.target.is_some() {
                m.heading = Some(if wrap(self.axis - o.pose.th).abs() <= PI / 2.0 { self.axis } else { wrap(self.axis + PI) });
            }
            m.n = 2;
        }
        m.n += 1;
        if m.n > 20 * 90 || m.trips > 8 {
            // Good enough: carry on from wherever this is.
            if !o.standing() {
                return (Phase::Move(m), Act::brake(0.4));
            }
            return self.after_move(m.then, c);
        }
        let b = c.k.body;
        if m.backing > 0 {
            // Backing straight away from whatever was in the way.
            let (_, behind) = room_both(c);
            m.backing -= 1;
            if behind < 2.0 || m.backing <= 1 {
                // Stand before going forward again.
                m.backing = if o.standing() { 0 } else { 1 };
                return (Phase::Move(m), Act::brake(0.4));
            }
            let drive = if o.v > -0.8 { -self.hop_level() } else { 0.0 };
            return (Phase::Move(m), Act::Roles { steer: 0.0, drive, brake: 0.0 });
        }
        // Where to steer.
        let (want_curv, arrived) = match (m.target, m.heading) {
            (Some(t), _) => {
                let d = o.pose.inward(t);
                // A point inside the turning circle cannot be reached by turning harder. Near enough,
                // or abeam and close, is good enough.
                let abeam = d.x.abs() < 2.0 && d.len() < 12.0;
                let bearing = d.angle();
                if d.len() < 5.0 || abeam {
                    m.target = None;
                    (0.0, false)
                } else if bearing.abs() > 1.0 {
                    // Well off to one side or behind: turn towards it as hard as is sensible.
                    (bearing.signum(), false)
                } else {
                    (2.0 * bearing.sin() / d.len().max(4.0), false)
                }
            }
            (None, Some(h)) => {
                let err = wrap(h - o.pose.th);
                (0.5 * err, err.abs() < 0.07 && o.w.abs() < 0.08)
            }
            (None, None) => (0.0, true),
        };
        if arrived {
            if !o.standing() {
                return (Phase::Move(m), Act::brake(0.4));
            }
            return self.after_move(m.then, c);
        }
        let cap = if c.k.curvature_max > 0.0 { c.k.curvature_max * 0.9 } else { self.rough_curv * 0.8 };
        let curv = want_curv.clamp(-cap, cap);
        let stop = o.v.abs() * (c.k.brake_dead + 0.3) + o.v * o.v / (2.0 * c.k.decel_sure().max(0.8)) + 1.2;
        let turn = (curv / cap.max(0.01)).clamp(-1.0, 1.0);
        if o.v.abs() > 0.05 && too_close(&c.s.echoes, &b, o.v, turn, stop) || o.standing() && too_close(&c.s.echoes, &b, 0.5, turn, 1.5) {
            if !o.standing() {
                return (Phase::Move(m), Act::brake(0.6));
            }
            // Stopped in front of something: back off and try again.
            m.trips += 1;
            let (_, behind) = room_both(c);
            if behind > 3.5 {
                m.backing = 70;
            }
            return (Phase::Move(m), Act::brake(0.3));
        }
        let steer = self.steer_cmd(c.k, curv, o.v);
        (Phase::Move(m), Contact::hold_speed(c.k, o, c.safety, 1.5, steer))
    }

    fn curves(&mut self, mut cv: Curves, c: &mut Ctx) -> (Phase, Act) {
        let o = c.o;
        let b = c.k.body;
        let side = if cv.side == 0 { 1.0 } else { -1.0 };
        if cv.seg >= CURVE_PLAN.len() {
            // This side is done. Stop, then do the other side from the middle, or sum up.
            if !o.standing() {
                return (Phase::Curves(cv), Act::brake(0.4));
            }
            let side_levels = (0..4).filter(|i| c.k.curvature.n[if cv.side == 0 { 5 + i } else { 3 - i }] > 0.0).count();
            self.curve_tries[cv.side] += 1;
            if side_levels < 3 && self.curve_tries[cv.side] < 3 {
                return self.go_to_centre(After::Curves(cv.side), c);
            }
            if cv.side == 0 {
                return self.go_to_centre(After::Curves(1), c);
            }
            return self.finish_curves(c);
        }
        let (level, frames) = CURVE_PLAN[cv.seg];
        let u = level * side;
        let curv = if o.v > 0.4 { o.w / o.v } else { 0.0 };
        if o.v > 0.6 {
            cv.samples.push(curv);
            if cv.n >= 18 {
                cv.stat.add(curv);
            }
        }
        let stop = o.v.abs() * (c.k.brake_dead + 0.3) + o.v * o.v / (2.0 * c.k.decel_sure().max(0.8)) + 1.2;
        let blocked = too_close(&c.s.echoes, &b, o.v.max(0.3), side, stop);
        if cv.n + 1 >= frames || blocked {
            if cv.n + 1 >= frames && cv.stat.n >= 6.0 {
                let kss = cv.stat.mean();
                c.k.curvature.learn(u, kss, 1.0);
                // Time lost before the steering answered: the area between the step and the response.
                let step = kss - cv.k_prev;
                if step.abs() > 0.015 {
                    let mut area = 0.0;
                    for x in cv.samples.iter().take(24) {
                        area += (1.0 - ((x - cv.k_prev) / step).clamp(-0.5, 1.5)) * TICK_S;
                    }
                    self.dead.push(area.clamp(0.0, 1.5));
                }
                cv.k_prev = kss;
            }
            cv.seg = if blocked { CURVE_PLAN.len() } else { cv.seg + 1 };
            cv.n = 0;
            cv.stat = Stat::default();
            cv.samples.clear();
            return (Phase::Curves(cv), Contact::hold_speed(c.k, o, c.safety, 1.3, u));
        }
        cv.n += 1;
        (Phase::Curves(cv), Contact::hold_speed(c.k, o, c.safety, 1.3, u))
    }

    fn finish_curves(&mut self, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Curves;
        if !self.dead.is_empty() {
            let mut d = self.dead.clone();
            let m = median(&mut d).clamp(0.05, 1.2);
            c.k.steer_dead = m;
            c.k.steer_dead_sd = (self.dead.iter().map(|x| (x - m).abs()).sum::<f32>() / self.dead.len() as f32).max(0.03);
        }
        let curve = c.k.curvature.curve(true);
        c.k.curvature_max = if curve.is_empty() { 0.0 } else { curve.at(1.0).min(-curve.at(-1.0)).max(0.0) };
        if c.k.curvature_max < 1e-3 {
            return self.refuse(c.tick, step, Refusal::NothingSteers);
        }
        if c.k.curvature.tried() < 5 {
            // The steering works, but there was never room to measure it properly.
            return self.refuse(c.tick, step, Refusal::NoRoom);
        }
        let radius = 1.0 / c.k.curvature_max;
        self.note(
            c.tick,
            step,
            format!("Steering measured at {} levels. Tightest turn {:.1} m radius. It answers after {:.2} s. With the wheel straight it drifts {:.1} m off in 100 m.", c.k.curvature.tried(), radius, c.k.steer_dead, (curve.at(0.0) * 5000.0).abs()),
        );
        if radius > 15.0 {
            return self.refuse(c.tick, step, Refusal::TurnsTooWide(radius));
        }
        self.go_to_centre(After::Run(0), c)
    }

    // ----------------------------------------------------------------------------------------- 4

    fn run(&mut self, mut r: Run, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Braking;
        let o = c.o;
        if r.run >= BRAKE_PLAN.len() || self.runs_tried > 12 {
            return self.finish(c);
        }
        let (vt, ld, lb) = BRAKE_PLAN[r.run];
        // After a lock-up the last run is repeated one level down.
        let lb = if self.confirmed { self.confirm_level } else { lb };
        let vt = vt.min(c.told.speed_limit * 0.95).min(c.safety.ceiling * 0.85);
        let a_est = c.k.accel.curve(true).at(ld).max(0.4);
        let d_est = c.k.decel.curve(false).at(lb).max(c.k.decel_proven * 0.5).max(0.8);
        let dead = c.k.brake_dead + 0.6;
        let need = |v: f32| v * v / (2.0 * a_est) + v * dead + v * v / (2.0 * d_est) + 5.0;
        let (ahead, _) = room_both(c);
        // Stay inside the stretch that was surveyed: what lies beyond an opening is not the yard.
        let along = (o.pose.p - self.centre).dot(V2::from_angle(o.pose.th));
        let ahead = if self.surveyed { ahead.min(self.half_len - along - c.k.body.front - 1.0) } else { ahead };
        let steer = {
            let err = wrap(r.heading - o.pose.th);
            c.k.steer_for((0.6 * err - 0.3 * o.w).clamp(-0.1, 0.1), o.v)
        };
        match r.st {
            // Standing, facing down the run. How fast can this one be?
            0 => {
                if !o.standing() || r.n < 12 {
                    r.n = if o.standing() { r.n + 1 } else { 0 };
                    return (Phase::Run(r), Act::brake(0.4));
                }
                self.runs_tried += 1;
                let mut v = vt;
                while v > 1.2 && need(v) > ahead {
                    v -= 0.25;
                }
                if need(v) > ahead || (v < c.k.braked_from + 0.4 && v < vt - 0.1) {
                    // No room this way for anything new. Turn round once, then accept what there is.
                    if self.turned_for != Some(r.run) {
                        self.turned_for = Some(r.run);
                        let back = wrap(o.pose.th + PI);
                        return (Phase::Move(Move { target: None, heading: Some(back), n: 0, backing: 0, trips: 0, then: After::Run(r.run), look: false }), Act::REST);
                    }
                    self.note(c.tick, step, format!("There is no room here to test braking from more than {:.1} m/s. The rest I learn on the road.", c.k.braked_from));
                    return self.finish(c);
                }
                r.v0 = v;
                r.st = 1;
                r.n = 0;
                r.heading = o.pose.th;
                r.dist0 = o.dist;
                (Phase::Run(r), Act::REST)
            }
            // Accelerate at the test level.
            1 => {
                let stop = o.v * (c.k.brake_dead + 0.4) + o.v * o.v / (2.0 * c.k.decel_sure().max(0.5)) + 3.0;
                if o.v > 0.6 {
                    r.acc.add(r.n as f32 * TICK_S, o.v);
                }
                r.n += 1;
                if o.v >= r.v0 || ahead < stop || r.n > 500 || c.safety.intervened && o.v > 1.0 {
                    r.st = 2;
                    r.n = 0;
                    r.v0 = o.v;
                    return (Phase::Run(r), Act::Roles { steer, drive: 0.0, brake: 0.0 });
                }
                (Phase::Run(r), Act::Roles { steer, drive: ld, brake: 0.0 })
            }
            // Coast for a moment: this is what drag does at this speed.
            2 => {
                r.n += 1;
                if r.n >= 5 {
                    r.coast.add(-c.ax);
                }
                if r.n >= 10 {
                    r.st = 3;
                    r.n = 0;
                    r.v0 = o.v;
                    r.vi = o.v;
                    r.dist0 = o.dist;
                }
                (Phase::Run(r), Act::Roles { steer, drive: 0.0, brake: 0.0 })
            }
            // Brake at the test level until stopped.
            _ => {
                r.n += 1;
                // Speed carried forward from acceleration alone, to notice wheels that have stopped
                // turning while the car has not.
                r.vi = (r.vi + c.ax * TICK_S).max(0.0);
                if let Some(vt) = o.v_ticks {
                    if r.vi > 1.5 && vt < 0.6 * r.vi {
                        r.locked += 1;
                    }
                }
                if r.vi > 0.8 && r.n > 2 {
                    r.dec.add(-c.ax);
                }
                // If the stop is going to be longer than the room there is, use everything.
                let left = r.vi * r.vi / (2.0 * r.dec.mean().max(0.5));
                let level = if ahead < left + 1.5 { 1.0 } else { lb };
                let act = Act::Roles { steer, drive: 0.0, brake: level };
                if !(o.standing() && r.vi < 0.6) && r.n < 500 {
                    return (Phase::Run(r), act);
                }
                // Stopped. What was learned?
                let top = r.dec.mean();
                let took = r.n as f32 * TICK_S;
                // Dead time: how much longer the stop took than braking at the full rate from the
                // first moment would have.
                let dead_seen = (took - r.v0 / top.max(0.3)).clamp(0.0, 1.2);
                let k = &mut *c.k;
                if r.dec.n >= 4.0 && top > 0.3 && level == lb {
                    k.decel.learn(lb, top, 1.0);
                    k.brake_dead = 0.6 * k.brake_dead + 0.4 * dead_seen.max(0.05);
                    k.decel_proven = k.decel_proven.max(top);
                    k.braked_from = k.braked_from.max(r.v0);
                    k.grip_proven = k.grip_proven.max(top);
                    k.grip_proven_at = o.dist;
                }
                if let Some((_, a)) = r.acc.fit() {
                    if r.acc.n >= 6.0 {
                        k.accel.learn(ld, a.clamp(0.05, 8.0), 1.0);
                    }
                }
                if r.coast.n >= 3.0 && r.v0 > 2.0 {
                    let extra = (r.coast.mean() - k.coast).max(0.0);
                    k.drag = 0.5 * k.drag + 0.5 * (extra / (r.v0 * r.v0)).clamp(0.0, 0.02);
                }
                if r.locked >= 3 && k.lock_at.is_none() && !self.confirmed {
                    k.lock_at = Some((lb - 0.15).max(0.3));
                    self.note(c.tick, step, format!("At {:.0} % brake the wheels stopped turning before the car did. I will stay below that.", lb * 100.0));
                }
                self.note(c.tick, step, format!("Braked from {:.1} m/s at {:.0} %: {:.1} m/s², {:.1} m to stop.", r.v0, lb * 100.0, top, o.dist - r.dist0));
                // With locked wheels there is nothing to learn from pushing harder. One more stop at
                // the strongest level that does not lock, so that it has been shown twice.
                let next = match c.k.lock_at {
                    Some(_) if !self.confirmed => {
                        self.confirmed = true;
                        self.confirm_level = (lb - 0.15).max(0.3);
                        r.run
                    }
                    Some(_) => BRAKE_PLAN.len(),
                    None => r.run + 1,
                };
                if next >= BRAKE_PLAN.len() {
                    return self.finish(c);
                }
                // Turn round and use the whole length for the next one.
                let back = wrap(r.heading + PI);
                (Phase::Move(Move { target: None, heading: Some(back), n: 0, backing: 0, trips: 0, then: After::Run(next), look: false }), Act::brake(0.3))
            }
        }
    }

    // ----------------------------------------------------------------------------------------- 5

    fn finish(&mut self, c: &mut Ctx) -> (Phase, Act) {
        let step = Step::Unlocked;
        if !c.o.standing() {
            return (Phase::Run(Run::new(BRAKE_PLAN.len(), 0.0, 0.0)), Act::brake(0.4));
        }
        if c.k.decel_proven < 1.2 {
            return self.refuse(c.tick, step, Refusal::WeakBrake(c.k.decel_proven));
        }
        let v = (2.0 * c.k.braked_from).min(c.told.speed_limit);
        self.distance_at_ready = c.o.dist;
        self.note(
            c.tick,
            step,
            format!(
                "Ready. I have stopped from {:.1} m/s at {:.1} m/s², so I allow myself {:.1} m/s for now. Learning took {:.0} m and {:.0} s.",
                c.k.braked_from,
                c.k.decel_proven,
                v,
                c.o.dist,
                c.tick.saturating_sub(self.started) as f32 * TICK_S
            ),
        );
        (Phase::Done, Act::brake(0.3))
    }
}

fn room_both(c: &Ctx) -> (f32, f32) {
    room(&c.s.echoes, &c.k.body)
}

/// The body as far as the told mounts pin it down. With no mounts told it stays fog.
pub fn body_from_told(told: &Told) -> Body {
    use hh_link::StreamType;
    let mut b = Body::fog(told.max_size[0], told.max_size[1]);
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    let mut wide: f32 = 0.0;
    let mut nose = f32::INFINITY;
    let mut tail = f32::NEG_INFINITY;
    for st in &told.streams {
        let Some(m) = &st.mount else { continue };
        lo = lo.min(m.pos[0]);
        hi = hi.max(m.pos[0]);
        wide = wide.max(m.pos[1].abs());
        // A radar that looks ahead has no bodywork in front of it, or it would see nothing else.
        if let StreamType::Radar { .. } = st.ty {
            if m.yaw.abs() < 1.0 {
                nose = nose.min(m.pos[0] + 0.15);
            } else if m.yaw.abs() > PI - 1.0 {
                tail = tail.max(m.pos[0] - 0.15);
            }
        }
    }
    if !lo.is_finite() {
        return b;
    }
    // The kinematic centre itself is part of the car.
    lo = lo.min(0.0);
    hi = hi.max(0.0);
    b.front_min = hi;
    b.rear_min = lo;
    b.half_min = wide;
    b.front = (lo + told.max_size[0]).min(nose).max(hi);
    b.rear = (hi - told.max_size[0]).max(tail).min(lo);
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    fn e(x: f32, y: f32, c: Class) -> Echo {
        Echo { p: v2(x, y), h: 1.0, class: c, beam: 0, src: 0 }
    }

    #[test]
    fn corridor_measures_free_length() {
        let echoes = vec![e(10.0, 0.5, Class::Thing), e(4.0, 3.0, Class::Thing), e(6.0, 0.0, Class::Road), e(-7.0, 0.2, Class::Kerb), e(2.0, 0.0, Class::Far)];
        let b = Body { front: 3.5, rear: -1.0, half_width: 1.0, front_min: 3.0, rear_min: 0.0, half_min: 0.8 };
        assert!((corridor(&echoes, &b, 0.0, 1.0, 60.0) - 10.0).abs() < 1e-4);
        assert!((corridor(&echoes, &b, PI, 1.0, 60.0) - 7.0).abs() < 1e-4);
        assert_eq!(corridor(&echoes, &b, PI / 2.0, 0.5, 60.0), 60.0);
        assert!((nearest(&echoes, &b) - 5.0).abs() < 1e-4);
        // An echo inside the car's own outline is not an obstacle.
        let inside = vec![e(0.8, 0.8, Class::Thing)];
        assert_eq!(corridor(&inside, &b, 0.0, 1.5, 60.0), 60.0);
    }

    #[test]
    fn the_guard_looks_where_the_car_is_going() {
        let b = Body { front: 3.5, rear: -1.0, half_width: 1.0, front_min: 3.0, rear_min: 0.0, half_min: 0.8 };
        let ahead = vec![e(5.0, 0.3, Class::Thing)];
        assert!(too_close(&ahead, &b, 1.0, 0.0, 2.0));
        assert!(!too_close(&ahead, &b, -1.0, 0.0, 2.0), "going backwards, a thing ahead is no threat");
        let left = vec![e(5.5, 2.2, Class::Thing)];
        assert!(!too_close(&left, &b, 1.0, 0.0, 2.5));
        assert!(too_close(&left, &b, 1.0, 1.0, 2.5), "turning left sweeps the left side");
        assert!(!too_close(&left, &b, 1.0, -1.0, 2.5));
        let behind = vec![e(-2.0, 0.0, Class::Thing)];
        assert!(too_close(&behind, &b, -1.0, 0.0, 1.5));
    }

    #[test]
    fn a_car_with_no_located_sensor_stays_fog() {
        let told = Told { streams: vec![], dest_bearing: 0.0, speed_limit: 10.0, max_size: [6.0, 2.5] };
        let b = body_from_told(&told);
        assert_eq!(b.front, 6.0);
        assert_eq!(b.rear, -6.0);
        assert!((b.fog_share(6.0) - 1.0).abs() < 1e-6);
    }
}
