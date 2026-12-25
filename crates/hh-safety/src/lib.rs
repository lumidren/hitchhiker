//! The safety core.
//!
//! A small piece of integer code that sits between whatever plans the drive and the three control
//! channels. The planner hands it three numbers. It hands back three numbers that may be different.
//! Nothing the planner says is believed. The core takes raw wheel ticks, raw motion samples and raw
//! range readings, and works out for itself
//!
//! - how fast the vehicle is going (its own tick scale, from its own integration of acceleration),
//! - which channel drives and which brakes, by watching what the vehicle does when each is used,
//! - how hard that brake has actually been seen to work, and from what speed,
//! - how far the range sensors can currently be shown to see,
//!
//! and from those it enforces a speed ceiling, control limits, a watchdog and an emergency stop.
//!
//! What it does not do: it does not know where the vehicle is heading, so it cannot brake for an
//! obstacle. That is the planner's job. The core guarantees that the vehicle is never faster than
//! it can stop within what its sensors can see, that the brake it relies on has been proven, and
//! that a planner that falls silent ends in a stop.
//!
//! No heap, no floating point, no dependencies, no `unsafe`. Units: millimetres, milliseconds,
//! mm/s, mm/s², milliradians per second, and thousandths of full scale for commands.
#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

#[cfg(test)]
mod tests;

pub const MAX_WHEELS: usize = 8;
pub const MAX_RANGERS: usize = 4;
/// Full scale of a command.
pub const FULL: i16 = 1000;
/// Walking speed, mm/s. Nothing faster is allowed until the brake has been seen to work.
pub const WALK: u32 = 1500;
/// A brake that cannot do this much (mm/s²) does not count as a brake.
pub const MIN_BRAKE: u32 = 800;
/// Largest change of a non-braking channel in one period.
pub const SLEW: i16 = 500;
/// Periods for which a speed integrated from acceleration is trusted after leaving rest.
pub const HOP_MAX: u16 = 160;

/// Fixed facts the core is built with. Both are on the list of things a driver may be told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Control period in milliseconds.
    pub period_ms: u32,
    /// The told speed limit, mm/s.
    pub speed_limit: u32,
}

/// Why the core changed a command, or why it is stopping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    Nothing,
    /// Still measuring gravity at rest.
    Boot,
    /// Before the brake is proven only one channel may be used at a time.
    OneAtATime,
    /// Over walking speed with no proven brake.
    Walk,
    /// Over the speed ceiling.
    Ceiling,
    /// The command jumped faster than the slew limit.
    Slew,
    /// The emergency stop input is active.
    Estop,
    /// The planner stopped sending fresh commands.
    Watchdog,
    /// No wheel signal: speed is unknown.
    NoWheel,
    /// The tick scale is unknown and the inertial estimate has run out.
    NoScale,
    /// The brake has stopped doing what it was proven to do.
    WeakBrake,
}

/// What limits the speed ceiling right now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// The brake has not been proven: walking speed.
    Unproven,
    /// The told speed limit.
    Posted,
    /// Twice the fastest speed the brake has been seen to stop from.
    Experience,
    /// Stopping distance against how far the range sensors can be shown to see.
    Sight,
    /// Sideways acceleration against the proven grip.
    Cornering,
    /// The motion sensor is silent.
    NoMotion,
}

/// One period of raw inputs.
#[derive(Clone, Copy, Debug)]
pub struct Inputs<'a> {
    /// Counter the planner increments with every fresh command.
    pub seq: u16,
    /// What the planner wants to send, thousandths of full scale.
    pub cmd: [i16; 3],
    /// The hardware emergency stop input.
    pub estop: bool,
    /// Ticks per wheel sensor this period. `None` if nothing arrived from that sensor.
    pub wheels: &'a [Option<u16>],
    /// Specific force in mm/s² and rotation rate in mrad/s, in the sensor's own frame.
    pub motion: Option<([i32; 3], [i32; 3])>,
    /// Per range sensor: the ranges of a fresh reading in millimetres (0 = no echo), if one arrived.
    pub ranges: &'a [Option<&'a [u16]>],
}

/// What the core lets the outside see.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    pub brake_proven: bool,
    /// Speed ceiling in mm/s, and what sets it.
    pub ceiling: u32,
    pub limit: Limit,
    /// Speed by the core's own measurement, mm/s.
    pub speed: u32,
    /// Deceleration the core counts on, mm/s².
    pub decel: u32,
    /// How far the range sensors can currently be shown to see, mm.
    pub sight: u32,
    pub intervened: bool,
    pub stopping: bool,
    pub why: Why,
    /// Channel the core believes drives, and channel and sign it believes brakes, once known.
    pub drive: Option<u8>,
    pub brake: Option<(u8, i8)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    pub cmd: [i16; 3],
    pub report: Report,
}

/// Integer square root, rounded down.
pub fn isqrt(n: u64) -> u64 {
    if n < 2 {
        return n;
    }
    // Start from a power of two at or above the root, then Newton's method only ever comes down.
    let mut x = 1u64 << ((64 - n.leading_zeros() + 1) / 2);
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}

/// Distance in mm needed to stop from `v` mm/s with deceleration `a` mm/s² after a dead time of `t` ms.
pub fn stop_distance(v: u32, a: u32, t_ms: u32) -> u64 {
    if a == 0 {
        return u64::MAX;
    }
    let v = v as u64;
    (v * t_ms as u64 + 999) / 1000 + (v * v + 2 * a as u64 - 1) / (2 * a as u64)
}

/// Largest speed in mm/s from which the vehicle stops within `d` mm.
pub fn speed_for(d: u32, a: u32, t_ms: u32) -> u32 {
    if a == 0 || d == 0 {
        return 0;
    }
    // v = -a*t + sqrt(a²t² + 2ad), with t in seconds.
    let at = a as u64 * t_ms as u64 / 1000;
    let root = isqrt(at * at + 2 * a as u64 * d as u64);
    let mut v = root.saturating_sub(at) as u32;
    // Integer rounding can leave the answer a hair too high. Never round up.
    while v > 0 && stop_distance(v, a, t_ms) > d as u64 {
        v -= 1;
    }
    v
}

/// Brake commands are grouped by strength: from a quarter, from 45 %, from 65 %, from 85 %.
const BUCKET_FLOOR: [i16; 4] = [250, 450, 650, 850];

fn bucket(level: i16) -> usize {
    let mut b = 0;
    for (i, f) in BUCKET_FLOOR.iter().enumerate() {
        if level >= *f {
            b = i;
        }
    }
    b
}

fn tighten(ceiling: &mut u32, limit: &mut Limit, v: u32, why: Limit) {
    if v < *ceiling {
        *ceiling = v;
        *limit = why;
    }
}

fn norm3(v: [i32; 3]) -> u32 {
    let s = v[0] as i64 * v[0] as i64 + v[1] as i64 * v[1] as i64 + v[2] as i64 * v[2] as i64;
    isqrt(s as u64) as u32
}

fn dot3(a: [i32; 3], b: [i32; 3]) -> i64 {
    a[0] as i64 * b[0] as i64 + a[1] as i64 * b[1] as i64 + a[2] as i64 * b[2] as i64
}

/// The eighth-largest reading: how far a range sensor has just shown it can see. A handful of
/// freak far echoes cannot raise it, and a sensor with fewer than twelve echoes has shown nothing.
pub fn far_reach(ranges: &[u16]) -> u32 {
    let mut top = [0u16; 8];
    let mut valid = 0u32;
    for r in ranges {
        if *r == 0 {
            continue;
        }
        valid += 1;
        if *r > top[7] {
            let mut i = 7;
            while i > 0 && top[i - 1] < *r {
                top[i] = top[i - 1];
                i -= 1;
            }
            top[i] = *r;
        }
    }
    if valid < 12 {
        0
    } else {
        top[7] as u32
    }
}

/// What the gate needs to know to decide the output. Split out so that it can be tested exhaustively.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    pub booting: bool,
    /// Latched stop.
    pub stopping: bool,
    /// The brake channel and its polarity, once the core has seen it brake.
    pub brake: Option<(u8, i8)>,
    pub drive: Option<u8>,
    /// 0 fine, 1 over the ceiling, 2 well over it.
    pub over: u8,
    /// Speed cannot be measured: take everything off.
    pub blind: bool,
}

/// Decides what goes to the channels. `want` is the planner's command, `last` what went out last period.
/// Returns the command and the reason if it is not what was asked.
pub fn gate(g: &Gate, want: [i16; 3], last: [i16; 3]) -> ([i16; 3], Why) {
    let mut out = [0i16; 3];
    let mut why = Why::Nothing;
    for c in 0..3 {
        out[c] = want[c].clamp(-FULL, FULL);
    }
    if g.booting {
        return ([0; 3], Why::Boot);
    }
    let is_brake = |c: usize| g.brake.map_or(false, |(b, _)| b as usize == c);
    // A channel that could be the drive. Until the drive is known, every non-brake channel could be.
    let may_drive = |c: usize| !is_brake(c) && g.drive.map_or(true, |d| d as usize == c);
    if g.stopping {
        // Full brake if a brake is known, however weak it may have become. No drive. Steering is
        // left where the planner has it.
        return match g.brake {
            Some((b, s)) => {
                for c in 0..3 {
                    if c == b as usize {
                        out[c] = FULL * s as i16;
                    } else if may_drive(c) {
                        out[c] = 0;
                    }
                }
                (out, Why::Estop)
            }
            None => ([0; 3], Why::Estop),
        };
    }
    match g.brake {
        None => {
            // No brake known yet. One channel at a time, so that what each one does can be told apart.
            let mut big = 0;
            for c in 1..3 {
                if out[c].unsigned_abs() > out[big].unsigned_abs() {
                    big = c;
                }
            }
            for c in 0..3 {
                if c != big && out[c] != 0 {
                    out[c] = 0;
                    why = Why::OneAtATime;
                }
            }
            if g.blind {
                return ([0; 3], Why::NoScale);
            }
            if g.over > 0 {
                return ([0; 3], Why::Walk);
            }
        }
        Some((b, s)) => {
            let b = b as usize;
            if g.over > 0 || g.blind {
                why = if g.blind { Why::NoScale } else { Why::Ceiling };
                for c in 0..3 {
                    if may_drive(c) {
                        out[c] = 0;
                    }
                }
                if g.over > 1 || g.blind {
                    // Never less braking than the planner asked for.
                    let asked = out[b] * s as i16;
                    out[b] = asked.max(FULL / 2) * s as i16;
                }
            }
        }
    }
    // Slew: a channel that is not the brake may not jump. Dropping towards zero is always allowed.
    for c in 0..3 {
        if is_brake(c) {
            continue;
        }
        let towards_zero = out[c] == 0 || (out[c].signum() == last[c].signum() && out[c].unsigned_abs() <= last[c].unsigned_abs());
        let step = out[c] as i32 - last[c] as i32;
        if !towards_zero && step.abs() > SLEW as i32 {
            out[c] = (last[c] as i32 + step.signum() * SLEW as i32).clamp(-(FULL as i32), FULL as i32) as i16;
            if why == Why::Nothing {
                why = Why::Slew;
            }
        }
    }
    (out, why)
}

/// A stretch of time in which a channel is being pushed and the answer is being measured.
#[derive(Clone, Copy, Debug)]
struct Pulse {
    ch: u8,
    sign: i8,
    level: i16,
    age: u16,
    from_rest: bool,
    ticks: u32,
    v0: u32,
    dec_sum: i64,
    dec_n: u16,
    onset: u16,
    counted: bool,
}

#[derive(Clone, Debug)]
pub struct Core {
    cfg: Config,
    t: u32,
    // Wheels.
    hist: [[u16; 4]; MAX_WHEELS],
    silent: [u8; MAX_WHEELS],
    k16: [u32; MAX_WHEELS],
    hop_ticks: [u32; MAX_WHEELS],
    wheels: usize,
    // Rest and inertial speed.
    still: u16,
    quiet: u16,
    was_still: bool,
    g_ref: [i32; 3],
    g_n: u16,
    w_ref: [i32; 3],
    vsum: [i32; 3],
    hop_age: u16,
    hop_dist: u64,
    axis: [i32; 3],
    axis_ok: bool,
    speed: u32,
    turn: u32,
    motion_gap: u8,
    // What the channels do.
    drive_votes: [u8; 3],
    drive: Option<u8>,
    brake_votes: [[u8; 2]; 3],
    brake: Option<(u8, i8)>,
    decel: u32,
    decel_level: i16,
    /// The two most recent demonstrations at each of four levels of brake command.
    demo: [[u32; 2]; 4],
    brake_delay: u16,
    braked_from: u32,
    strikes: u8,
    pulse: Option<Pulse>,
    coast_sum: i64,
    coast_n: u16,
    coast_dec: i32,
    // Range sensors.
    seen: [u32; MAX_RANGERS],
    seen_age: [u8; MAX_RANGERS],
    // Supervision.
    last_seq: u16,
    missed: u8,
    stop: Why,
    out: [i16; 3],
}

impl Core {
    pub fn new(cfg: Config) -> Core {
        Core {
            cfg,
            t: 0,
            hist: [[0; 4]; MAX_WHEELS],
            silent: [0; MAX_WHEELS],
            k16: [0; MAX_WHEELS],
            hop_ticks: [0; MAX_WHEELS],
            wheels: 0,
            still: 0,
            quiet: 0,
            was_still: false,
            g_ref: [0; 3],
            g_n: 0,
            w_ref: [0; 3],
            vsum: [0; 3],
            hop_age: 0,
            hop_dist: 0,
            axis: [0; 3],
            axis_ok: false,
            speed: 0,
            turn: 0,
            motion_gap: 0,
            drive_votes: [0; 3],
            drive: None,
            brake_votes: [[0; 2]; 3],
            brake: None,
            decel: 0,
            decel_level: 0,
            demo: [[0; 2]; 4],
            brake_delay: 2,
            braked_from: 0,
            strikes: 0,
            pulse: None,
            coast_sum: 0,
            coast_n: 0,
            coast_dec: 0,
            seen: [0; MAX_RANGERS],
            seen_age: [255; MAX_RANGERS],
            last_seq: 0,
            missed: 0,
            stop: Why::Nothing,
            out: [0; 3],
        }
    }

    fn booting(&self) -> bool {
        self.g_n < 20
    }

    fn brake_proven(&self) -> bool {
        self.brake.is_some() && self.decel >= MIN_BRAKE
    }

    /// Largest known tick scale: the cautious choice for a wheel that has none of its own yet.
    fn k_max(&self) -> u32 {
        let mut k = 0;
        for i in 0..self.wheels {
            k = k.max(self.k16[i]);
        }
        k
    }

    /// Speed from ticks in mm/s, if any wheel has a scale.
    fn tick_speed(&self) -> Option<u32> {
        let kmax = self.k_max();
        if kmax == 0 {
            return None;
        }
        let mut v = 0u32;
        for i in 0..self.wheels {
            if self.silent[i] > 2 {
                continue;
            }
            let n: u32 = self.hist[i].iter().map(|x| *x as u32).sum();
            let k = if self.k16[i] > 0 { self.k16[i] } else { kmax };
            // n ticks in four periods, k in sixteenths of a millimetre per tick.
            let mm_s = n as u64 * k as u64 * 1000 / (16 * 4 * self.cfg.period_ms as u64);
            v = v.max(mm_s as u32);
        }
        Some(v)
    }

    fn inertial_speed(&self) -> u32 {
        // vsum holds mm/s² summed once per period.
        (norm3(self.vsum) as u64 * self.cfg.period_ms as u64 / 1000) as u32
    }

    /// The speed the brake has been seen to stop from, the deceleration counted on, and its dead time.
    pub fn proven(&self) -> (u32, u32, u32) {
        (self.braked_from, self.decel * 4 / 5, (self.brake_delay as u32 + 2) * self.cfg.period_ms)
    }

    /// One control period.
    pub fn step(&mut self, inp: &Inputs) -> Output {
        self.t = self.t.wrapping_add(1);
        let per = self.cfg.period_ms;

        // --- Wheels ---------------------------------------------------------------------------
        self.wheels = inp.wheels.len().min(MAX_WHEELS);
        let slot = (self.t % 4) as usize;
        let mut ticks_now = 0u32;
        let mut alive = 0;
        for i in 0..self.wheels {
            match inp.wheels[i] {
                Some(n) => {
                    self.hist[i][slot] = n;
                    self.silent[i] = 0;
                    self.hop_ticks[i] = self.hop_ticks[i].saturating_add(n as u32);
                    ticks_now = ticks_now.max(n as u32);
                    alive += 1;
                }
                None => {
                    self.hist[i][slot] = 0;
                    self.silent[i] = self.silent[i].saturating_add(1);
                    if self.silent[i] <= 2 {
                        alive += 1;
                    }
                }
            }
        }
        let was_still = self.was_still;
        self.still = if ticks_now == 0 && alive > 0 { self.still.saturating_add(1) } else { 0 };
        // Wheels that have stopped turning are not proof of standing: they may be locked. If the
        // motion sensor still feels more than a little, the vehicle is still moving.
        let felt = match inp.motion {
            Some((acc, _)) if !self.booting() => norm3([acc[0] - self.g_ref[0], acc[1] - self.g_ref[1], acc[2] - self.g_ref[2]]),
            _ => 0,
        };
        self.quiet = if felt < 700 { self.quiet.saturating_add(1) } else { 0 };
        let is_still = self.still >= 8 && self.quiet >= 4;
        self.was_still = is_still;
        let idle = self.out.iter().all(|c| c.unsigned_abs() < 50);

        // --- Motion sensor --------------------------------------------------------------------
        let mut long_acc: Option<i32> = None;
        let mut at_rest = false;
        match inp.motion {
            Some((acc, gyr)) => {
                self.motion_gap = 0;
                let d = [acc[0] - self.g_ref[0], acc[1] - self.g_ref[1], acc[2] - self.g_ref[2]];
                let calm = self.g_n < 4 || norm3(d) < if self.booting() { 600 } else { 150 };
                at_rest = (is_still || self.g_n == 0 && ticks_now == 0) && idle && calm;
                if at_rest {
                    // Gravity and gyro offset, averaged while nothing moves.
                    let n = (self.g_n as i32).min(63);
                    for k in 0..3 {
                        self.g_ref[k] = (self.g_ref[k] * n + acc[k]) / (n + 1);
                        self.w_ref[k] = (self.w_ref[k] * n + gyr[k]) / (n + 1);
                    }
                    self.g_n = self.g_n.saturating_add(1);
                } else if !self.booting() {
                    for k in 0..3 {
                        self.vsum[k] = self.vsum[k].saturating_add(d[k]);
                    }
                    self.hop_age = self.hop_age.saturating_add(1);
                    let v = norm3(self.vsum);
                    self.hop_dist = self.hop_dist.saturating_add(v as u64);
                    // Acceleration along the direction of travel: against the velocity vector while it
                    // is fresh, along the remembered axis afterwards (its sign is then unknown, and it
                    // is read as a deceleration).
                    if self.hop_age <= HOP_MAX && v as u64 * per as u64 / 1000 > 250 {
                        long_acc = Some((dot3(d, self.vsum) / v as i64) as i32);
                    } else if self.axis_ok {
                        long_acc = Some(-((dot3(d, self.axis) / 16384).abs() as i32));
                    }
                }
                self.turn = norm3([gyr[0] - self.w_ref[0], gyr[1] - self.w_ref[1], gyr[2] - self.w_ref[2]]);
            }
            None => {
                self.motion_gap = self.motion_gap.saturating_add(1);
                self.turn = 0;
            }
        }

        // --- Coming to rest: close the hop and take a tick scale from it -------------------------
        if is_still && !was_still {
            if self.hop_age >= 6 && self.hop_age <= HOP_MAX {
                // hop_dist is the sum of |vsum| per period, so the distance is that times period².
                let mm = self.hop_dist * per as u64 * per as u64 / 1_000_000;
                for i in 0..self.wheels {
                    if self.hop_ticks[i] >= 8 && mm >= 150 {
                        let k = (mm * 16 / self.hop_ticks[i] as u64).min(1_000_000) as u32;
                        let old = self.k16[i];
                        // The inertial distance reads long when the body leans, so the larger value is
                        // the cautious one. Follow a larger value at once, but by a quarter at most, so
                        // that one wild hop does not stick. Follow a smaller one slowly.
                        self.k16[i] = if old == 0 {
                            k
                        } else if k > old {
                            k.min(old + old / 4)
                        } else {
                            (old * 3 + k) / 4
                        };
                    }
                }
            }
            self.hop_ticks = [0; MAX_WHEELS];
            self.vsum = [0; 3];
            self.hop_age = 0;
            self.hop_dist = 0;
        }
        if at_rest {
            self.vsum = [0; 3];
            self.hop_age = 0;
            self.hop_dist = 0;
        }

        // --- Speed ----------------------------------------------------------------------------
        let inertial_ok = self.hop_age <= HOP_MAX && self.motion_gap == 0;
        let mut blind = false;
        self.speed = match self.tick_speed() {
            Some(v) => {
                if inertial_ok && !is_still {
                    v.max(self.inertial_speed())
                } else {
                    v
                }
            }
            None => {
                if is_still {
                    0
                } else if inertial_ok {
                    self.inertial_speed()
                } else {
                    blind = true;
                    WALK * 2
                }
            }
        };
        // Remember the direction of travel in the sensor frame while the inertial estimate is fresh.
        if inertial_ok && !is_still && self.inertial_speed() > 600 && self.turn < 60 {
            let n = norm3(self.vsum).max(1) as i64;
            let mut fresh = [0i32; 3];
            for k in 0..3 {
                fresh[k] = (self.vsum[k] as i64 * 16384 / n) as i32;
            }
            if !self.axis_ok {
                self.axis = fresh;
                self.axis_ok = true;
            } else {
                // Blend, ignoring the sign: forward and backward hops share the axis.
                let s = if dot3(fresh, self.axis) < 0 { -1 } else { 1 };
                for k in 0..3 {
                    self.axis[k] = (self.axis[k] * 7 + s * fresh[k]) / 8;
                }
                let n = norm3(self.axis).max(1) as i64;
                for k in 0..3 {
                    self.axis[k] = (self.axis[k] as i64 * 16384 / n) as i32;
                }
            }
        }

        // --- Watching what the channels do: the command that actually went out last period --------
        let sent = self.out;
        // Clearly moving: by the inertial estimate while it is fresh, which reacts at once, and by
        // the wheels afterwards, well above the speed at which a stop ends within a period.
        let moving = if inertial_ok && !is_still { self.inertial_speed() > 150 } else { !is_still && self.speed > 700 };
        self.observe(sent, ticks_now, is_still, moving, long_acc);

        // --- Range sensors --------------------------------------------------------------------
        let mut sight = 0u32;
        for i in 0..MAX_RANGERS {
            self.seen_age[i] = self.seen_age[i].saturating_add(1);
            if let Some(Some(r)) = inp.ranges.get(i) {
                self.seen[i] = far_reach(r);
                self.seen_age[i] = 0;
            }
            // A reading older than half a second shows nothing.
            if self.seen_age[i] as u32 * per <= 500 {
                sight = sight.max(self.seen[i]);
            }
        }

        // --- Ceiling --------------------------------------------------------------------------
        let (_, count_on, dead_ms) = self.proven();
        let mut ceiling = WALK;
        let mut limit = Limit::Unproven;
        if self.brake_proven() {
            ceiling = self.cfg.speed_limit + self.cfg.speed_limit / 8;
            limit = Limit::Posted;
            // Never faster than twice the fastest speed the brake has been seen to stop from.
            tighten(&mut ceiling, &mut limit, (self.braked_from * 2).max(WALK), Limit::Experience);
            // Never faster than can be stopped within what the sensors can be shown to see.
            tighten(&mut ceiling, &mut limit, speed_for(sight.saturating_sub(1000), count_on, dead_ms), Limit::Sight);
            if self.turn > 50 {
                // Sideways acceleration is yaw rate times speed. Keep it under 70 % of the proven grip.
                let lat = (count_on as u64 * 7 / 10 * 1000 / self.turn as u64) as u32;
                tighten(&mut ceiling, &mut limit, lat.max(WALK), Limit::Cornering);
            }
            if self.motion_gap > 4 {
                let half = (ceiling / 2).max(WALK);
                tighten(&mut ceiling, &mut limit, half, Limit::NoMotion);
            }
        }

        // --- Reasons to stop ------------------------------------------------------------------
        if inp.seq != self.last_seq {
            self.last_seq = inp.seq;
            self.missed = 0;
        } else {
            self.missed = self.missed.saturating_add(1);
        }
        let mut stop = self.stop;
        if inp.estop {
            stop = Why::Estop;
        } else if self.missed >= 2 {
            stop = Why::Watchdog;
        } else if alive == 0 && !self.booting() {
            stop = Why::NoWheel;
        }
        // A stop holds until the vehicle is at rest and the cause is gone.
        if self.stop != Why::Nothing && stop == self.stop && is_still {
            let cause_gone = match self.stop {
                Why::Estop => !inp.estop,
                Why::Watchdog => self.missed == 0,
                Why::NoWheel => alive > 0,
                _ => true,
            };
            if cause_gone {
                stop = Why::Nothing;
            }
        }
        self.stop = stop;

        // --- Gate -----------------------------------------------------------------------------
        let over = if self.speed > ceiling + ceiling / 7 + 300 {
            2
        } else if self.speed > ceiling + ceiling / 20 {
            1
        } else {
            0
        };
        let g = Gate { booting: self.booting(), stopping: self.stop != Why::Nothing, brake: self.brake, drive: self.drive, over, blind };
        let (cmd, mut why) = gate(&g, inp.cmd, self.out);
        if self.stop != Why::Nothing {
            why = self.stop;
        } else if why == Why::Ceiling && self.brake.is_some() && !self.brake_proven() {
            // A brake that has stopped doing what it was proven to do means walking speed.
            why = Why::WeakBrake;
        }
        self.out = cmd;
        let mut want = [0i16; 3];
        for c in 0..3 {
            want[c] = inp.cmd[c].clamp(-FULL, FULL);
        }
        Output {
            cmd,
            report: Report {
                brake_proven: self.brake_proven(),
                ceiling,
                limit,
                speed: self.speed,
                decel: count_on,
                sight,
                intervened: cmd != want,
                stopping: self.stop != Why::Nothing,
                why,
                drive: self.drive,
                brake: self.brake,
            },
        }
    }

    /// Follows pulses on the channels and what the vehicle does in answer.
    fn observe(&mut self, cmd: [i16; 3], ticks_now: u32, is_still: bool, moving: bool, long_acc: Option<i32>) {
        let mut active = 0;
        let mut ch = 0usize;
        for c in 0..3 {
            if cmd[c].unsigned_abs() >= 100 {
                active += 1;
                ch = c;
            }
        }
        // Coasting: nothing pushed, vehicle rolling. This is the baseline a brake has to beat.
        if active == 0 && !is_still {
            if let Some(a) = long_acc {
                self.coast_sum += -(a as i64);
                self.coast_n += 1;
                if self.coast_n >= 4 {
                    self.coast_dec = (self.coast_sum / self.coast_n as i64) as i32;
                }
                if self.coast_n >= 40 {
                    self.coast_sum /= 2;
                    self.coast_n /= 2;
                }
            }
        }

        // Before the brake is known, a pulse is one channel pushed alone. Afterwards the brake is
        // checked whenever it is used, whatever else is pushed.
        let braking = self.brake.and_then(|(b, s)| {
            let lvl = cmd[b as usize] * s as i16;
            if lvl >= 250 {
                Some((b, s, lvl))
            } else {
                None
            }
        });
        let single = if active == 1 { Some((ch as u8, if cmd[ch] > 0 { 1i8 } else { -1i8 }, cmd[ch].abs())) } else { None };
        let now = braking.or(single);

        let same = match (&self.pulse, now) {
            (Some(p), Some((c, s, _))) => p.ch == c && p.sign == s,
            _ => false,
        };
        if !same {
            if let Some(p) = self.pulse.take() {
                self.finish(p);
            }
            if let Some((c, s, lvl)) = now {
                self.pulse = Some(Pulse { ch: c, sign: s, level: lvl, age: 0, from_rest: is_still, ticks: 0, v0: self.speed, dec_sum: 0, dec_n: 0, onset: 0, counted: false });
            }
        }
        if let Some(p) = self.pulse.as_mut() {
            p.age = p.age.saturating_add(1);
            p.ticks = p.ticks.saturating_add(ticks_now);
            if let Some((_, _, lvl)) = now {
                p.level = p.level.min(lvl);
            }
            if let Some(a) = long_acc {
                let dec = -(a as i64);
                if p.onset == 0 && dec >= MIN_BRAKE as i64 / 2 {
                    p.onset = p.age;
                }
                // Skip the first two periods (dead time), and stop once the vehicle has all but stopped.
                if p.age > 2 && moving {
                    p.dec_sum += dec;
                    p.dec_n += 1;
                }
            }
        }
        // Judge a long pulse while it is still going, so that a held brake is assessed in time.
        if let Some(p) = self.pulse {
            if !p.counted && p.dec_n >= 6 {
                self.judge(&p);
                if let Some(q) = self.pulse.as_mut() {
                    q.counted = true;
                }
            }
        }
    }

    fn finish(&mut self, p: Pulse) {
        // A pulse from rest that made the wheels turn is the drive.
        if p.from_rest && p.ticks >= 2 && p.age >= 2 && self.brake.map_or(true, |(b, _)| b != p.ch) {
            let c = p.ch as usize;
            self.drive_votes[c] = self.drive_votes[c].saturating_add(1);
            let mut best = 0;
            for k in 1..3 {
                if self.drive_votes[k] > self.drive_votes[best] {
                    best = k;
                }
            }
            if self.drive_votes[best] >= 2 {
                self.drive = Some(best as u8);
            }
        }
        if !p.counted {
            self.judge(&p);
        }
    }

    /// Decides whether a pulse was a braking event, and what it proves.
    fn judge(&mut self, p: &Pulse) {
        if p.from_rest || p.dec_n < 3 || p.level < 250 || p.v0 < 400 {
            return;
        }
        if self.drive.is_none() || self.drive == Some(p.ch) {
            return;
        }
        let dec = (p.dec_sum / p.dec_n as i64).max(0) as u32;
        let coast = self.coast_dec.max(0) as u32;
        let is_brake = dec >= MIN_BRAKE && dec >= coast * 2 + 300;
        let c = p.ch as usize;
        let s = if p.sign > 0 { 0 } else { 1 };
        match self.brake {
            None => {
                if is_brake {
                    self.brake_votes[c][s] = self.brake_votes[c][s].saturating_add(1);
                    self.note_demo(dec, p.level, p.v0);
                    if p.onset > 0 {
                        self.brake_delay = self.brake_delay.max(p.onset.min(12));
                    }
                    if self.brake_votes[c][s] >= 3 {
                        self.brake = Some((p.ch, p.sign));
                        self.set_decel();
                    }
                }
            }
            Some((b, bs)) if b == p.ch && bs == p.sign => {
                // What should this level have given, going by what has been demonstrated?
                let expect = if self.decel_level > 0 { (self.decel as u64 * p.level.min(self.decel_level) as u64 / self.decel_level as u64) as u32 } else { 0 };
                if dec * 2 >= expect {
                    self.strikes = 0;
                    if is_brake {
                        self.note_demo(dec, p.level, p.v0);
                        self.set_decel();
                        if p.onset > 0 {
                            self.brake_delay = self.brake_delay.max(p.onset.min(12));
                        }
                    }
                } else if p.v0 >= 2000 && p.dec_n >= 5 {
                    self.strikes = self.strikes.saturating_add(1);
                    if self.strikes >= 2 || p.level >= 900 {
                        // The brake is not what it was. Count on what was just seen, scaled to full.
                        let scaled = if p.level >= 900 || expect == 0 { dec } else { (self.decel as u64 * dec as u64 / expect as u64) as u32 };
                        self.decel = scaled.min(self.decel);
                        self.decel_level = FULL;
                        // What was demonstrated before no longer holds.
                        self.demo = [[0; 2]; 4];
                        self.demo[3] = [self.decel; 2];
                        self.strikes = 0;
                    }
                }
            }
            _ => {}
        }
    }

    fn note_demo(&mut self, dec: u32, level: i16, v0: u32) {
        let b = bucket(level);
        self.demo[b][0] = self.demo[b][1];
        self.demo[b][1] = dec;
        self.braked_from = self.braked_from.max(v0);
    }

    /// Counts on the best level of brake command that has been demonstrated twice: the weaker of its
    /// two most recent demonstrations. A gentle stop says nothing against a hard one.
    fn set_decel(&mut self) {
        for b in 0..4 {
            let [x, y] = self.demo[b];
            if x == 0 || y == 0 {
                continue;
            }
            let d = x.min(y);
            if d > self.decel {
                self.decel = d;
                self.decel_level = BUCKET_FLOOR[b];
            }
        }
    }
}
