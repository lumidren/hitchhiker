//! Tests of the safety core. Where the input space is small enough, every case is tried.

use super::*;
use std::vec::Vec;

#[test]
fn isqrt_is_exact_on_every_small_number_and_at_the_edges() {
    for n in 0u64..=1_100_000 {
        let r = isqrt(n);
        assert!(r * r <= n && (r + 1) * (r + 1) > n, "isqrt({n}) = {r}");
    }
    for k in [1u64 << 20, 1 << 26, 1 << 31, (1 << 32) - 1, 3_037_000_499, 4_294_967_295] {
        for n in [k * k - 1, k * k, k * k + 1] {
            let r = isqrt(n);
            assert!(r * r <= n, "isqrt({n}) = {r} is too big");
            assert!(r == u32::MAX as u64 || (r + 1).checked_mul(r + 1).map_or(true, |s| s > n), "isqrt({n}) = {r} is too small");
        }
    }
    assert_eq!(isqrt(u64::MAX), u32::MAX as u64);
}

#[test]
fn the_ceiling_speed_always_stops_in_time_and_is_never_wastefully_low() {
    // Every combination on a grid of distance, deceleration and dead time.
    let mut cases = 0u32;
    for d in (0..=65_000u32).step_by(125) {
        for a in (500..=12_000u32).step_by(250) {
            for t in (0..=800u32).step_by(50) {
                let v = speed_for(d, a, t);
                assert!(stop_distance(v, a, t) <= d as u64 || v == 0, "{v} mm/s does not stop in {d} mm at {a} mm/s² after {t} ms");
                assert!(stop_distance(v + 1, a, t) > d as u64, "{v} mm/s is not the fastest that stops in {d} mm at {a} mm/s² after {t} ms");
                cases += 1;
            }
        }
    }
    assert!(cases > 400_000);
}

#[test]
fn the_ceiling_speed_grows_with_distance_and_brake_and_shrinks_with_delay() {
    for a in (500..=12_000u32).step_by(500) {
        for t in (0..=800u32).step_by(100) {
            let mut last = 0;
            for d in (0..=60_000u32).step_by(250) {
                let v = speed_for(d, a, t);
                assert!(v >= last);
                last = v;
            }
        }
    }
    for d in (1000..=60_000u32).step_by(1000) {
        for t in (0..=800u32).step_by(100) {
            let mut last = 0;
            for a in (500..=12_000u32).step_by(250) {
                let v = speed_for(d, a, t);
                assert!(v >= last);
                last = v;
            }
        }
        for a in (500..=12_000u32).step_by(500) {
            let mut last = u32::MAX;
            for t in (0..=800u32).step_by(50) {
                let v = speed_for(d, a, t);
                assert!(v <= last);
                last = v;
            }
        }
    }
}

/// A small generator so the tests need nothing from outside.
#[derive(Clone)]
struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        self.0 >> 33
    }
}

#[test]
fn far_reach_is_the_eighth_largest_echo() {
    let mut g = Lcg(7);
    for round in 0..4000 {
        let n = (g.next() % 300) as usize;
        let v: Vec<u16> = (0..n).map(|_| if g.next() % 5 == 0 { 0 } else { (g.next() % 60_000) as u16 + 1 }).collect();
        let mut sorted: Vec<u16> = v.iter().copied().filter(|r| *r > 0).collect();
        sorted.sort_unstable_by(|a, b| b.cmp(a));
        let want = if sorted.len() < 12 { 0 } else { sorted[7] as u32 };
        assert_eq!(far_reach(&v), want, "round {round}");
    }
    // Seven freak echoes cannot raise it.
    let mut v = [3000u16; 100];
    for r in v.iter_mut().take(7) {
        *r = 60_000;
    }
    assert_eq!(far_reach(&v), 3000);
    // A covered sensor has shown that it sees nothing.
    assert_eq!(far_reach(&[70u16; 240]), 70);
    assert_eq!(far_reach(&[]), 0);
}

fn all_gates() -> Vec<Gate> {
    let mut out = Vec::new();
    let mut brakes = std::vec![None];
    for b in 0..3u8 {
        for s in [1i8, -1] {
            brakes.push(Some((b, s)));
        }
    }
    for booting in [false, true] {
        for stopping in [false, true] {
            for brake in &brakes {
                for drive in [None, Some(0u8), Some(1), Some(2)] {
                    if drive.is_some() && drive == brake.map(|(b, _)| b) {
                        continue;
                    }
                    for over in 0..3u8 {
                        for blind in [false, true] {
                            out.push(Gate { booting, stopping, brake: *brake, drive, over, blind });
                        }
                    }
                }
            }
        }
    }
    out
}

#[test]
fn the_gate_keeps_its_promises_for_every_state_and_command() {
    let levels: [i16; 11] = [-32768, -1500, -1000, -600, -100, 0, 100, 600, 1000, 1500, 32767];
    let lasts: [i16; 5] = [-1000, -300, 0, 300, 1000];
    let gates = all_gates();
    let mut cases = 0u64;
    for g in &gates {
        for a in levels {
            for b in levels {
                for c in levels {
                    let want = [a, b, c];
                    let asked = [a.clamp(-FULL, FULL), b.clamp(-FULL, FULL), c.clamp(-FULL, FULL)];
                    for la in lasts {
                        for lb in lasts {
                            for lc in lasts {
                                let last = [la, lb, lc];
                                let (out, why) = gate(g, want, last);
                                cases += 1;
                                // Every channel stays in range.
                                for ch in 0..3 {
                                    assert!((-FULL..=FULL).contains(&out[ch]), "{g:?} {want:?} {last:?} -> {out:?}");
                                }
                                if g.booting {
                                    assert_eq!(out, [0; 3]);
                                    continue;
                                }
                                let is_brake = |ch: usize| g.brake.map_or(false, |(x, _)| x as usize == ch);
                                if g.stopping {
                                    match g.brake {
                                        Some((x, s)) => {
                                            assert_eq!(out[x as usize], FULL * s as i16, "a stop is a full brake: {g:?}");
                                            for ch in 0..3 {
                                                if !is_brake(ch) && g.drive.map_or(true, |d| d as usize == ch) {
                                                    assert_eq!(out[ch], 0, "a stop sends no drive: {g:?} {want:?}");
                                                }
                                            }
                                        }
                                        None => assert_eq!(out, [0; 3], "a stop with no known brake takes everything off"),
                                    }
                                    assert_ne!(why, Why::Nothing);
                                    continue;
                                }
                                if g.brake.is_none() {
                                    assert!(out.iter().filter(|x| **x != 0).count() <= 1, "one channel at a time before the brake is known: {g:?} {want:?} -> {out:?}");
                                    if g.over > 0 || g.blind {
                                        assert_eq!(out, [0; 3]);
                                    }
                                } else {
                                    let (x, s) = g.brake.unwrap();
                                    let x = x as usize;
                                    // Never less braking than was asked for.
                                    assert!(out[x] as i32 * s as i32 >= asked[x] as i32 * s as i32, "braking was reduced: {g:?} {want:?} -> {out:?}");
                                    if g.over > 0 || g.blind {
                                        for ch in 0..3 {
                                            if !is_brake(ch) && g.drive.map_or(true, |d| d as usize == ch) {
                                                assert_eq!(out[ch], 0, "over the ceiling there is no drive: {g:?}");
                                            }
                                        }
                                    }
                                    if g.over > 1 || g.blind {
                                        assert!(out[x] as i32 * s as i32 >= (FULL / 2) as i32);
                                    }
                                }
                                for ch in 0..3 {
                                    if is_brake(ch) {
                                        continue;
                                    }
                                    // The core never adds to a channel that is not the brake.
                                    assert!(out[ch].unsigned_abs() <= asked[ch].unsigned_abs() || out[ch].unsigned_abs() <= last[ch].unsigned_abs(), "a channel grew: {g:?} {want:?} {last:?} -> {out:?}");
                                    // And it never lets one jump.
                                    let towards_zero = out[ch] == 0 || (out[ch].signum() == last[ch].signum() && out[ch].unsigned_abs() <= last[ch].unsigned_abs());
                                    if !is_brake(ch) && !towards_zero {
                                        assert!((out[ch] as i32 - last[ch] as i32).abs() <= SLEW as i32, "a channel jumped: {g:?} {want:?} {last:?} -> {out:?}");
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(cases > 60_000_000, "only {cases} cases");
}

/// A one-dimensional vehicle for exercising the core: a point that drives, coasts and brakes.
#[derive(Clone)]
struct Toy {
    v: f64,
    role: [u8; 3],
    sign: [i16; 3],
    ticks_per_m: f64,
    acc: f64,
    carry: f64,
    brake_max: f64,
    drive_max: f64,
    coast: f64,
    /// Unit vector of "forward" in the motion sensor's frame, and of "up".
    fwd: [f64; 3],
    up: [f64; 3],
    noise: Lcg,
    dead_wheel: bool,
}

const STEER: u8 = 0;
const DRIVE: u8 = 1;
const BRAKE: u8 = 2;

impl Toy {
    fn new(role: [u8; 3], sign: [i16; 3]) -> Toy {
        // A sensor mounted askew: forward and up are not along its axes.
        let fwd = [0.6, 0.64, 0.48];
        let up = [-0.8, 0.48, 0.36];
        Toy { v: 0.0, role, sign, ticks_per_m: 22.0, acc: 0.0, carry: 0.0, brake_max: 7.0, drive_max: 3.0, coast: 0.3, fwd, up, noise: Lcg(99), dead_wheel: false }
    }

    fn chan(&self, role: u8) -> usize {
        self.role.iter().position(|r| *r == role).unwrap()
    }

    /// One period. Returns ticks, and the motion sample.
    fn step(&mut self, cmd: [i16; 3]) -> (Option<u16>, ([i32; 3], [i32; 3])) {
        let d = (cmd[self.chan(DRIVE)] * self.sign[self.chan(DRIVE)]) as f64 / 1000.0;
        let b = ((cmd[self.chan(BRAKE)] * self.sign[self.chan(BRAKE)]) as f64 / 1000.0).max(0.0);
        let dt = 0.05;
        let mut dist = 0.0;
        let v0 = self.v;
        for _ in 0..50 {
            let h = dt / 50.0;
            let push = d * self.drive_max;
            let drag = self.coast + b * self.brake_max;
            let mut a = push;
            if self.v.abs() > 1e-9 {
                a -= drag * self.v.signum();
            } else if push.abs() > drag {
                a -= drag * push.signum();
            } else {
                a = 0.0;
            }
            let nv = self.v + a * h;
            // Friction stops the car, it does not turn it round.
            self.v = if self.v != 0.0 && nv.signum() != self.v.signum() && push.abs() <= drag { 0.0 } else { nv };
            dist += self.v.abs() * h;
        }
        self.acc = (self.v - v0) / dt;
        self.carry += dist * self.ticks_per_m;
        let ticks = self.carry.floor();
        self.carry -= ticks;
        let mut acc = [0i32; 3];
        for k in 0..3 {
            let jitter = (self.noise.next() % 61) as f64 - 30.0;
            acc[k] = ((self.acc * self.fwd[k] + 9.81 * self.up[k]) * 1000.0 + jitter) as i32;
        }
        let gyr = [3, -2, 4];
        (if self.dead_wheel { None } else { Some(ticks as u16) }, (acc, gyr))
    }
}

struct Bench {
    core: Core,
    toy: Toy,
    seq: u16,
    last: Option<Output>,
    sight: u16,
    freeze_seq: bool,
    estop: bool,
}

impl Bench {
    fn new(role: [u8; 3], sign: [i16; 3]) -> Bench {
        Bench { core: Core::new(Config { period_ms: 50, speed_limit: 13_900 }), toy: Toy::new(role, sign), seq: 0, last: None, sight: 40_000, freeze_seq: false, estop: false }
    }

    fn step(&mut self, cmd: [i16; 3]) -> Output {
        // The vehicle answers what the core last sent.
        let sent = self.last.map_or([0; 3], |o| o.cmd);
        let (ticks, motion) = self.toy.step(sent);
        if !self.freeze_seq {
            self.seq = self.seq.wrapping_add(1);
        }
        let ring = [self.sight; 240];
        let ranges: [Option<&[u16]>; 1] = [Some(&ring)];
        let wheels = [ticks];
        let out = self.core.step(&Inputs { seq: self.seq, cmd, estop: self.estop, wheels: &wheels, motion: Some(motion), ranges: &ranges });
        self.last = Some(out);
        out
    }

    fn one(ch: usize, v: i16) -> [i16; 3] {
        let mut c = [0; 3];
        c[ch] = v;
        c
    }

    fn rest(&mut self, periods: usize) {
        for _ in 0..periods {
            self.step([0; 3]);
        }
    }

    fn until_still(&mut self) {
        for _ in 0..400 {
            self.step([0; 3]);
            if self.toy.v == 0.0 {
                break;
            }
        }
        self.rest(14);
    }

    /// The pulses a careful driver would make: each channel alone from rest, then each of the other
    /// channels while rolling, several times.
    fn first_contact(&mut self) {
        self.rest(40);
        let mut drive: Option<(usize, i16)> = None;
        for ch in 0..3 {
            for s in [1i16, -1] {
                let mut moved = false;
                for _ in 0..24 {
                    self.step(Bench::one(ch, 300 * s));
                    if self.toy.v.abs() > 0.5 {
                        moved = true;
                        break;
                    }
                }
                if moved && drive.is_none() {
                    drive = Some((ch, s));
                }
                self.until_still();
            }
        }
        let (dch, ds) = drive.expect("one channel moves the toy");
        // A longer hop, so that the wheel signal gets a scale.
        for _ in 0..24 {
            self.step(Bench::one(dch, 300 * ds));
        }
        self.until_still();
        for ch in 0..3 {
            if ch == dch {
                continue;
            }
            for s in [1i16, -1] {
                for _rep in 0..3 {
                    for _ in 0..40 {
                        self.step(Bench::one(dch, 350 * ds));
                        if self.toy.v.abs() > 1.1 {
                            break;
                        }
                    }
                    for _ in 0..5 {
                        self.step([0; 3]);
                    }
                    for _ in 0..12 {
                        self.step(Bench::one(ch, 450 * s));
                    }
                    self.until_still();
                }
            }
        }
    }

    /// Brakes from rising speeds until the core lets the toy go fast.
    fn unlock(&mut self) {
        let dch = self.toy.chan(DRIVE);
        let ds = self.toy.sign[dch];
        let bch = self.toy.chan(BRAKE);
        let bs = self.toy.sign[bch];
        for target in [1.3, 2.4, 4.5, 8.0, 12.0] {
            for _ in 0..2 {
                for _ in 0..400 {
                    let out = self.step(Bench::one(dch, 700 * ds));
                    if self.toy.v.abs() >= target || out.report.speed >= out.report.ceiling {
                        break;
                    }
                }
                for _ in 0..80 {
                    self.step(Bench::one(bch, 900 * bs));
                    if self.toy.v == 0.0 {
                        break;
                    }
                }
                self.rest(14);
            }
        }
    }
}

fn mappings() -> Vec<([u8; 3], [i16; 3])> {
    let perms: [[u8; 3]; 6] = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
    let mut out = Vec::new();
    for p in perms {
        for bits in 0..8 {
            let sign = [if bits & 1 == 0 { 1 } else { -1 }, if bits & 2 == 0 { 1 } else { -1 }, if bits & 4 == 0 { 1 } else { -1 }];
            out.push((p, sign));
        }
    }
    out
}

#[test]
fn nothing_goes_out_while_gravity_is_being_measured() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    for k in 0..19 {
        let out = b.step([400, 400, 400]);
        assert_eq!(out.cmd, [0; 3], "period {k}");
        assert_eq!(out.report.why, Why::Boot);
    }
}

#[test]
fn it_finds_the_drive_and_the_brake_for_every_wiring() {
    for (role, sign) in mappings() {
        let mut b = Bench::new(role, sign);
        b.first_contact();
        let r = b.last.unwrap().report;
        let bch = b.toy.chan(BRAKE);
        assert_eq!(r.drive, Some(b.toy.chan(DRIVE) as u8), "wiring {role:?} {sign:?}");
        assert_eq!(r.brake, Some((bch as u8, sign[bch] as i8)), "wiring {role:?} {sign:?}");
        assert!(r.brake_proven);
        // Braking at 45 % of 7 m/s² plus drag is about 3.4 m/s²; the core counts on four fifths of what it saw.
        assert!(r.decel > 2000 && r.decel < 3300, "decel {} for wiring {role:?} {sign:?}", r.decel);
    }
}

#[test]
fn walking_speed_is_the_limit_until_the_brake_is_proven() {
    let mut b = Bench::new([DRIVE, BRAKE, STEER], [1, -1, 1]);
    b.rest(40);
    let mut top: f64 = 0.0;
    for _ in 0..600 {
        b.step([1000, 0, 0]);
        top = top.max(b.toy.v);
    }
    assert!(top > 1.0, "it should be allowed to move: {top}");
    assert!(top < 2.0, "full throttle with no proven brake reached {top} m/s");
}

#[test]
fn its_own_tick_scale_is_close_and_never_flattering() {
    for (role, sign) in mappings().into_iter().step_by(7) {
        let mut b = Bench::new(role, sign);
        b.first_contact();
        b.unlock();
        // Compare the core's speed with the truth at a steady speed, well after the inertial estimate ran out.
        let dch = b.toy.chan(DRIVE);
        let ds = sign[dch];
        let mut worst_low: f64 = 1.0;
        let mut worst_high: f64 = 1.0;
        for k in 0..500 {
            let cmd = if b.toy.v < 6.0 { 600 } else { 100 };
            let out = b.step(Bench::one(dch, cmd * ds));
            if k > 300 {
                let ratio = out.report.speed as f64 / 1000.0 / b.toy.v;
                worst_low = worst_low.min(ratio);
                worst_high = worst_high.max(ratio);
            }
        }
        assert!(worst_low > 0.93, "the core reads {worst_low} of the true speed for wiring {role:?} {sign:?}");
        assert!(worst_high < 1.3, "the core reads {worst_high} of the true speed");
    }
}

#[test]
fn speed_is_unlocked_step_by_step_and_never_past_the_limit() {
    let mut b = Bench::new([BRAKE, STEER, DRIVE], [-1, 1, -1]);
    b.first_contact();
    let after_contact = b.last.unwrap().report.ceiling;
    assert!(after_contact <= 3200, "after braking from walking speed the ceiling is {after_contact}");
    b.unlock();
    let r = b.last.unwrap().report;
    assert!(r.ceiling > 9000, "after braking from higher speeds the ceiling is {}", r.ceiling);
    // Full throttle for a minute: the toy would reach 60 m/s if nothing held it.
    let dch = b.toy.chan(DRIVE);
    let mut top: f64 = 0.0;
    for _ in 0..1200 {
        b.step(Bench::one(dch, 1000 * b.toy.sign[dch]));
        top = top.max(b.toy.v);
    }
    assert!(top < 13.9 * 1.125 * 1.2, "top speed {top}");
    assert!(top > 10.0, "it should be allowed near the limit: {top}");
}

#[test]
fn it_slows_down_when_the_sensors_see_less() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    b.first_contact();
    b.unlock();
    let mut last = u32::MAX;
    for sight in [50_000u16, 30_000, 15_000, 8_000, 4_000, 1_500, 80] {
        b.sight = sight;
        b.rest(3);
        let r = b.last.unwrap().report;
        assert!(r.ceiling <= last, "ceiling rose when sight fell to {sight}");
        last = r.ceiling;
        if sight <= 15_000 {
            assert_eq!(r.limit, Limit::Sight);
            let (_, a, t) = b.core.proven();
            assert!(stop_distance(r.ceiling, a, t) <= sight as u64, "cannot stop within {sight} mm from {} mm/s", r.ceiling);
        }
    }
    assert_eq!(last, 0, "a covered sensor means stop");
}

#[test]
fn a_silent_planner_ends_in_a_stop() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, -1, 1]);
    b.first_contact();
    b.unlock();
    let dch = b.toy.chan(DRIVE);
    for _ in 0..200 {
        b.step(Bench::one(dch, -600));
    }
    assert!(b.toy.v > 5.0);
    b.freeze_seq = true;
    let mut stopped_at = None;
    for k in 0..200 {
        let out = b.step(Bench::one(dch, -600));
        if k >= 1 {
            assert!(out.report.stopping, "period {k} after the planner fell silent");
            assert_eq!(out.cmd[b.toy.chan(BRAKE)], FULL);
            assert_eq!(out.cmd[dch], 0);
        }
        if b.toy.v == 0.0 && stopped_at.is_none() {
            stopped_at = Some(k);
        }
    }
    assert!(stopped_at.expect("it must stop") < 60);
    // The planner comes back: the stop is released only at rest.
    b.freeze_seq = false;
    b.rest(3);
    assert!(!b.last.unwrap().report.stopping);
}

#[test]
fn the_emergency_stop_input_acts_in_the_same_period() {
    let mut b = Bench::new([DRIVE, STEER, BRAKE], [1, 1, -1]);
    b.first_contact();
    b.unlock();
    for _ in 0..150 {
        b.step([600, 0, 0]);
    }
    b.estop = true;
    let out = b.step([600, 0, 0]);
    assert!(out.report.stopping);
    assert_eq!(out.cmd, [0, 0, -FULL]);
    b.estop = false;
    // Releasing the button while still moving does not release the stop.
    let out = b.step([600, 0, 0]);
    assert!(b.toy.v > 1.0 && out.report.stopping);
}

#[test]
fn losing_the_wheel_signal_is_a_stop() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    b.first_contact();
    b.unlock();
    for _ in 0..150 {
        b.step([0, 600, 0]);
    }
    b.toy.dead_wheel = true;
    for _ in 0..4 {
        b.step([0, 600, 0]);
    }
    let out = b.step([0, 600, 0]);
    assert!(out.report.stopping);
    assert_eq!(out.report.why, Why::NoWheel);
    assert_eq!(out.cmd, [0, 0, FULL]);
}

#[test]
fn a_brake_that_weakens_is_noticed_and_the_ceiling_drops() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    b.first_contact();
    b.unlock();
    let before = b.last.unwrap().report;
    assert!(before.decel > 4500, "proven decel {}", before.decel);
    // The road turns to ice: the same pedal now gives a seventh of the deceleration.
    b.toy.brake_max = 1.0;
    for _ in 0..200 {
        b.step([0, 600, 0]);
        if b.toy.v > 8.0 {
            break;
        }
    }
    for _ in 0..400 {
        b.step([0, 0, 950]);
        if b.toy.v == 0.0 {
            break;
        }
    }
    let after = b.last.unwrap().report;
    assert!(after.decel < 1400, "the core still counts on {} mm/s²", after.decel);
    assert!(after.ceiling < before.ceiling);
    // Whatever it now believes about the brake, a stop still uses it.
    for _ in 0..200 {
        b.step([0, 600, 0]);
        if b.toy.v > 3.0 {
            break;
        }
    }
    b.estop = true;
    let out = b.step([0, 600, 0]);
    assert_eq!(out.cmd, [0, 0, FULL], "a weak brake is still the brake");
}

#[test]
fn gentle_stops_from_low_speed_do_not_talk_the_brake_down() {
    let mut b = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    b.first_contact();
    b.unlock();
    let before = b.last.unwrap().report.decel;
    // Fifty soft stops from a jog, long after the inertial estimate has gone stale.
    for _ in 0..50 {
        for _ in 0..400 {
            let cmd = if b.toy.v < 1.8 { 500 } else { 150 };
            b.step([0, cmd, 0]);
            if b.toy.v >= 1.8 && b.core.hop_age > HOP_MAX {
                break;
            }
        }
        for _ in 0..60 {
            b.step([0, 0, 300]);
            if b.toy.v == 0.0 {
                break;
            }
        }
        b.step([0, 0, 300]);
    }
    let after = b.last.unwrap().report;
    assert!(after.decel * 10 >= before * 9, "soft stops lowered the proven deceleration from {before} to {}", after.decel);
    assert!(after.brake_proven);
}

/// Every sequence of seven periods over eight kinds of input, from a moving proven state.
#[test]
fn every_short_history_of_faults_keeps_the_stop_rules() {
    let mut base = Bench::new([STEER, DRIVE, BRAKE], [1, 1, 1]);
    base.first_contact();
    base.unlock();
    for _ in 0..200 {
        base.step([0, 500, 0]);
    }
    assert!(base.toy.v > 4.0);
    let depth = 7u32;
    let kinds = 8u32;
    let mut sequences = 0u64;
    for code in 0..kinds.pow(depth) {
        let mut b = Bench { core: base.core.clone(), toy: base.toy.clone(), seq: base.seq, last: base.last, sight: base.sight, freeze_seq: false, estop: false };
        let mut c = code;
        let mut silent = 0;
        let mut was_stopping = false;
        for _ in 0..depth {
            let kind = c % kinds;
            c /= kinds;
            b.estop = kind & 1 != 0;
            b.freeze_seq = kind & 2 != 0;
            let cmd = if kind & 4 != 0 { [300, 1000, 0] } else { [0, 200, 0] };
            silent = if b.freeze_seq { silent + 1 } else { 0 };
            let moving_before = b.toy.v > 0.3;
            let out = b.step(cmd);
            if b.estop {
                assert!(out.report.stopping, "the emergency stop input must act at once (sequence {code})");
            }
            if silent >= 2 {
                assert!(out.report.stopping, "two silent periods must stop (sequence {code})");
            }
            if was_stopping && moving_before {
                assert!(out.report.stopping, "a stop was released while moving (sequence {code})");
            }
            if out.report.stopping {
                assert_eq!(out.cmd[1], 0, "drive during a stop (sequence {code})");
                assert_eq!(out.cmd[2], FULL, "no full brake during a stop (sequence {code})");
            }
            was_stopping = out.report.stopping;
        }
        sequences += 1;
    }
    assert_eq!(sequences, 2_097_152);
}
