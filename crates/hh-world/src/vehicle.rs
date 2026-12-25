//! The true vehicle. Four wheels with their own spin, combined-slip tyres with load sensitivity,
//! load transfer, body pitch and roll, actuator dead times, lags and limits, brake fade.
//!
//! None of this is visible to the driver. The driver's own model is a different, much simpler
//! set of equations that it has to fit from the signals.

use crate::geom::{v2, Obb, V2};

pub const G: f64 = 9.81;
/// Physics step in seconds.
pub const DT: f64 = 0.001;
/// Below this wheel speed the slip definitions are regularised.
const V_EPS: f64 = 0.4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Steer,
    Drive,
    Brake,
}

/// Which wire does what. This is the part that HIDE scrambles.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelMap {
    pub role: [Role; 3],
    pub sign: [f64; 3],
}

impl ChannelMap {
    pub const PLAIN: ChannelMap = ChannelMap { role: [Role::Steer, Role::Drive, Role::Brake], sign: [1.0; 3] };

    /// Channel index that has the given role.
    pub fn channel_of(&self, role: Role) -> usize {
        self.role.iter().position(|r| *r == role).unwrap_or(0)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axle {
    Front,
    Rear,
    Both,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteerSpec {
    pub axle: Axle,
    /// Road-wheel angle at full command, radians.
    pub max_angle: f64,
    /// Fastest the road wheels can turn, radians per second.
    pub rate: f64,
    pub lag: f64,
    pub delay: f64,
    /// Road-wheel angle at zero command (misalignment), radians.
    pub offset: f64,
    /// Exponent of the command curve. 1 is linear, above 1 is soft around the centre.
    pub curve: f64,
    /// Rear angle as a fraction of the front angle when both axles steer.
    pub rear_ratio: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveSpec {
    pub axle: Axle,
    /// Tractive force at full command and low speed, newtons.
    pub force_max: f64,
    /// Power limit, watts.
    pub power_max: f64,
    pub lag: f64,
    pub delay: f64,
    /// Fastest speed in reverse, metres per second.
    pub reverse_vmax: f64,
    /// Deceleration from drivetrain drag with the drive channel at rest, m/s².
    pub coast: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrakeSpec {
    /// Total brake force at full command if the tyres could hold it, newtons.
    pub force_max: f64,
    /// Share of the brake force on the front axle.
    pub bias_front: f64,
    pub lag: f64,
    pub delay: f64,
    pub abs: bool,
    /// Command below which nothing happens.
    pub deadband: f64,
    /// How quickly the brakes lose strength when they are worked hard. Zero is never.
    pub fade: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TyreSpec {
    /// Peak friction coefficient on a dry road.
    pub mu: f64,
    /// Longitudinal slip at peak force.
    pub slip_peak: f64,
    /// Slip angle at peak side force, radians.
    pub alpha_peak: f64,
    /// Loss of friction coefficient per unit of extra load.
    pub load_sens: f64,
    /// Relaxation length, metres.
    pub relax: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SuspSpec {
    /// Nose-up pitch per unit of forward acceleration, rad per m/s².
    pub pitch_per_acc: f64,
    /// Roll per unit of sideways acceleration, rad per m/s².
    pub roll_per_acc: f64,
    pub lag: f64,
}

/// Everything physical about a vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleSpec {
    pub length: f64,
    pub width: f64,
    pub height: f64,
    pub wheelbase: f64,
    pub track: f64,
    /// Rear axle to the rear face of the body.
    pub rear_overhang: f64,
    pub mass: f64,
    /// Centre of gravity ahead of the rear axle.
    pub cg_from_rear: f64,
    pub cg_height: f64,
    /// Yaw inertia as a multiple of mass * (distance to front axle) * (distance to rear axle).
    pub yaw_inertia_k: f64,
    pub wheel_radius: f64,
    pub wheel_inertia: f64,
    pub ground_clearance: f64,
    /// Shape of the body: 0 is a car with a low bonnet and boot, 1 is a box.
    pub boxy: f64,
    pub steer: SteerSpec,
    pub drive: DriveSpec,
    pub brake: BrakeSpec,
    pub tyre: TyreSpec,
    pub susp: SuspSpec,
    /// Rolling resistance coefficient.
    pub c_rr: f64,
    /// Drag area, m².
    pub cda: f64,
    pub chan: ChannelMap,
}

impl VehicleSpec {
    /// Body centre ahead of the rear axle.
    pub fn body_centre_x(&self) -> f64 {
        self.length * 0.5 - self.rear_overhang
    }

    pub fn front_overhang(&self) -> f64 {
        self.length - self.wheelbase - self.rear_overhang
    }

    /// A reason why this cannot be a vehicle, if there is one.
    pub fn problem(&self) -> Option<&'static str> {
        if !(self.wheelbase > 0.15 && self.wheelbase < self.length) {
            return Some("the wheelbase must be shorter than the body");
        }
        if self.rear_overhang < 0.0 || self.front_overhang() < 0.0 {
            return Some("the axles must sit inside the body");
        }
        if !(self.track > 0.1 && self.track <= self.width) {
            return Some("the track must fit inside the width");
        }
        if !(self.cg_from_rear > 0.05 * self.wheelbase && self.cg_from_rear < 0.95 * self.wheelbase) {
            return Some("the centre of gravity must be between the axles");
        }
        if self.mass <= 1.0 || self.wheel_radius <= 0.01 {
            return Some("mass and wheel radius must be positive");
        }
        None
    }
}

/// Things that change while the vehicle is in use.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Mods {
    pub extra_mass: f64,
    /// Where the extra mass sits, ahead of the rear axle.
    pub extra_x: f64,
    pub extra_h: f64,
    pub flat: [bool; 4],
}

/// A value that comes out a fixed number of steps after it went in.
#[derive(Clone, Debug, PartialEq)]
struct DelayLine {
    buf: Vec<f64>,
    at: usize,
}

impl DelayLine {
    fn new(delay: f64) -> DelayLine {
        let n = ((delay / DT).round() as usize).max(1);
        DelayLine { buf: vec![0.0; n], at: 0 }
    }
    fn push(&mut self, v: f64) -> f64 {
        let out = self.buf[self.at];
        self.buf[self.at] = v;
        self.at = (self.at + 1) % self.buf.len();
        out
    }
}

/// Wheel order: front left, front right, rear left, rear right.
pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

#[derive(Clone, Debug, PartialEq)]
pub struct Vehicle {
    pub spec: VehicleSpec,
    pub mods: Mods,
    /// Centre of gravity in the world.
    pub pos: V2,
    pub psi: f64,
    /// Velocity of the centre of gravity in the body frame.
    pub vx: f64,
    pub vy: f64,
    /// Yaw rate.
    pub r: f64,
    pub omega: [f64; 4],
    /// Total rotation of each wheel, radians, direction ignored. This is what wheel sensors count.
    pub wheel_turn: [f64; 4],
    /// Steering angle as an equivalent front road-wheel angle.
    pub delta: f64,
    pub drive: f64,
    pub brake: f64,
    alpha_lag: [f64; 4],
    abs_scale: [f64; 4],
    ax_f: f64,
    ay_f: f64,
    /// Body pitch, nose up positive, and its rate.
    pub pitch: f64,
    pub pitch_rate: f64,
    /// Body roll, left side up positive, and its rate.
    pub roll: f64,
    pub roll_rate: f64,
    /// Acceleration of the centre of gravity in the body frame, and yaw acceleration.
    pub ax: f64,
    pub ay: f64,
    pub rdot: f64,
    pub fz: [f64; 4],
    /// Longitudinal slip of each wheel, for the record.
    pub slip: [f64; 4],
    brake_heat: f64,
    /// Distance travelled by the centre of gravity.
    pub odo: f64,
    steer_line: DelayLine,
    drive_line: DelayLine,
    brake_line: DelayLine,
}

/// The mass properties after loads are added.
#[derive(Clone, Copy, Debug)]
pub struct Eff {
    pub m: f64,
    pub lf: f64,
    pub lr: f64,
    pub h: f64,
    pub iz: f64,
    pub pitch_static: f64,
}

fn magic(sigma: f64) -> f64 {
    (1.5 * (1.732_050_8 * sigma).atan()).sin()
}

fn magic_slope(sigma: f64) -> f64 {
    (1.5 * (1.732_050_8 * sigma).atan()).cos() * 1.5 * 1.732_050_8 / (1.0 + 3.0 * sigma * sigma)
}

impl Vehicle {
    /// A vehicle at rest. `pos` is where the middle of the rear axle is.
    pub fn new(spec: VehicleSpec, rear_axle: V2, psi: f64) -> Vehicle {
        let steer_line = DelayLine::new(spec.steer.delay);
        let drive_line = DelayLine::new(spec.drive.delay);
        let brake_line = DelayLine::new(spec.brake.delay);
        let mut v = Vehicle {
            mods: Mods::default(),
            pos: rear_axle,
            psi,
            vx: 0.0,
            vy: 0.0,
            r: 0.0,
            omega: [0.0; 4],
            wheel_turn: [0.0; 4],
            delta: spec.steer.offset,
            drive: 0.0,
            brake: 0.0,
            alpha_lag: [0.0; 4],
            abs_scale: [1.0; 4],
            ax_f: 0.0,
            ay_f: 0.0,
            pitch: 0.0,
            pitch_rate: 0.0,
            roll: 0.0,
            roll_rate: 0.0,
            ax: 0.0,
            ay: 0.0,
            rdot: 0.0,
            fz: [0.0; 4],
            slip: [0.0; 4],
            brake_heat: 0.0,
            odo: 0.0,
            steer_line,
            drive_line,
            brake_line,
            spec,
        };
        let e = v.eff();
        v.pos = rear_axle + V2::from_angle(psi) * e.lr;
        v.pitch = e.pitch_static;
        v.fz = v.static_loads(&e);
        v
    }

    pub fn eff(&self) -> Eff {
        let s = &self.spec;
        let m = s.mass + self.mods.extra_mass;
        let lr = (s.mass * s.cg_from_rear + self.mods.extra_mass * self.mods.extra_x) / m;
        let lr = lr.clamp(0.08 * s.wheelbase, 0.92 * s.wheelbase);
        let lf = s.wheelbase - lr;
        let h = (s.mass * s.cg_height + self.mods.extra_mass * self.mods.extra_h) / m;
        let base = s.yaw_inertia_k * s.mass * s.cg_from_rear * (s.wheelbase - s.cg_from_rear);
        let d = self.mods.extra_x - lr;
        let iz = base + self.mods.extra_mass * d * d;
        // A load behind the centre of gravity lowers the tail.
        let pitch_static = -self.mods.extra_mass * d * G * s.susp.pitch_per_acc / (s.mass * s.cg_height.max(0.2)) * 0.6;
        Eff { m, lf, lr, h, iz, pitch_static }
    }

    fn static_loads(&self, e: &Eff) -> [f64; 4] {
        let l = self.spec.wheelbase;
        let f = e.m * G * e.lr / l * 0.5;
        let r = e.m * G * e.lf / l * 0.5;
        [f, f, r, r]
    }

    /// Middle of the rear axle on the ground.
    pub fn rear_axle(&self) -> V2 {
        self.pos - V2::from_angle(self.psi) * self.eff().lr
    }

    /// Speed of the rear axle middle along the body.
    pub fn speed(&self) -> f64 {
        self.vx
    }

    /// The body's outline on the ground.
    pub fn footprint(&self) -> Obb {
        let c = self.rear_axle() + V2::from_angle(self.psi) * self.spec.body_centre_x();
        Obb::new(c, self.spec.length * 0.5, self.spec.width * 0.5, self.psi)
    }

    /// A point given in the vehicle frame (origin under the rear axle middle) as a world point.
    pub fn to_world(&self, p: V2) -> V2 {
        self.rear_axle() + p.rot(self.psi)
    }

    /// Velocity in the world of a point given in the vehicle frame.
    pub fn point_velocity(&self, p: V2) -> V2 {
        let lr = self.eff().lr;
        let rel = v2(p.x - lr, p.y);
        v2(self.vx - self.r * rel.y, self.vy + self.r * rel.x).rot(self.psi)
    }

    /// What the three roles are asked to do by a raw channel command.
    fn demands(&self, u: [f64; 3]) -> (f64, f64, f64) {
        let mut steer = 0.0;
        let mut drive = 0.0;
        let mut brake = 0.0;
        for c in 0..3 {
            let v = (u[c] * self.spec.chan.sign[c]).clamp(-1.0, 1.0);
            match self.spec.chan.role[c] {
                Role::Steer => steer = v,
                Role::Drive => drive = v,
                Role::Brake => brake = v.max(0.0),
            }
        }
        (steer, drive, brake)
    }

    /// Advances the vehicle by one physics step. `surface[i]` scales the grip under wheel `i`.
    pub fn step(&mut self, u: [f64; 3], surface: [f64; 4]) {
        let dt = DT;
        let e = self.eff();
        let (steer_cmd, drive_cmd, brake_cmd) = self.demands(u);
        let steer_cmd = self.steer_line.push(steer_cmd);
        let drive_cmd = self.drive_line.push(drive_cmd);
        let brake_cmd = self.brake_line.push(brake_cmd);
        let s = self.spec;

        // Actuators.
        let shaped = steer_cmd.signum() * steer_cmd.abs().powf(s.steer.curve);
        let target = s.steer.max_angle * shaped + s.steer.offset;
        let want = (target - self.delta) / s.steer.lag.max(dt);
        self.delta += want.clamp(-s.steer.rate, s.steer.rate) * dt;
        self.drive += (drive_cmd - self.drive) * (dt / s.drive.lag.max(dt)).min(1.0);
        let bd = ((brake_cmd - s.brake.deadband) / (1.0 - s.brake.deadband)).clamp(0.0, 1.0);
        self.brake += (bd - self.brake) * (dt / s.brake.lag.max(dt)).min(1.0);

        // Road-wheel angles.
        let l = s.wheelbase;
        let ht = s.track * 0.5;
        let tan_d = self.delta.tan();
        let inner = (l * tan_d / (l - ht * tan_d)).atan();
        let outer = (l * tan_d / (l + ht * tan_d)).atan();
        let mut ang = [0.0f64; 4];
        match s.steer.axle {
            Axle::Front => {
                ang[FL] = inner;
                ang[FR] = outer;
            }
            Axle::Rear => {
                ang[RL] = -inner;
                ang[RR] = -outer;
            }
            Axle::Both => {
                ang[FL] = inner;
                ang[FR] = outer;
                ang[RL] = -inner * s.steer.rear_ratio;
                ang[RR] = -outer * s.steer.rear_ratio;
            }
        }

        // Wheel loads from filtered accelerations.
        let st = self.static_loads(&e);
        let dfx = e.m * self.ax_f * e.h / l * 0.5;
        let dfy_f = e.m * self.ay_f * e.h / s.track * 0.55;
        let dfy_r = e.m * self.ay_f * e.h / s.track * 0.45;
        self.fz = [
            (st[FL] - dfx - dfy_f).max(0.0),
            (st[FR] - dfx + dfy_f).max(0.0),
            (st[RL] + dfx - dfy_r).max(0.0),
            (st[RR] + dfx + dfy_r).max(0.0),
        ];
        let fz_nom = e.m * G * 0.25;

        // Drive and brake torques per wheel.
        let driven: [bool; 4] = match s.drive.axle {
            Axle::Front => [true, true, false, false],
            Axle::Rear => [false, false, true, true],
            Axle::Both => [true; 4],
        };
        let n_driven = driven.iter().filter(|d| **d).count() as f64;
        let mut f_drive = self.drive * s.drive.force_max.min(s.drive.power_max / self.vx.abs().max(2.0));
        if self.drive < 0.0 {
            // Reverse runs out of gearing early.
            let room = (1.0 + self.vx / s.drive.reverse_vmax.max(0.5)).clamp(0.0, 1.0);
            f_drive *= room;
        }
        if self.drive.abs() < 0.03 {
            f_drive -= s.drive.coast * e.m * (self.vx / 0.3).tanh();
        }
        let fade = 1.0 / (1.0 + s.brake.fade * (self.brake_heat - 1.0).max(0.0));
        let f_brake = self.brake * s.brake.force_max * fade;
        let cap = [
            f_brake * s.brake.bias_front * 0.5,
            f_brake * s.brake.bias_front * 0.5,
            f_brake * (1.0 - s.brake.bias_front) * 0.5,
            f_brake * (1.0 - s.brake.bias_front) * 0.5,
        ];

        let xs = [e.lf, e.lf, -e.lr, -e.lr];
        let ys = [ht, -ht, ht, -ht];
        let mut fx_body = 0.0;
        let mut fy_body = 0.0;
        let mut mz = 0.0;
        let mut brake_power = 0.0;
        for i in 0..4 {
            let (sd, cd) = ang[i].sin_cos();
            let vwx = self.vx - self.r * ys[i];
            let vwy = self.vy + self.r * xs[i];
            let vl = vwx * cd + vwy * sd;
            let vt = -vwx * sd + vwy * cd;
            let flat = self.mods.flat[i];
            let radius = s.wheel_radius * if flat { 0.86 } else { 1.0 };
            let vref = vl.abs().max(V_EPS);
            let slip = (self.omega[i] * radius - vl) / vref;
            let tan_a = vt / vref;
            let rate = (dt * vl.abs().max(1.0) / s.tyre.relax.max(0.05)).min(1.0);
            self.alpha_lag[i] += (tan_a - self.alpha_lag[i]) * rate;
            let fz = self.fz[i];
            let load = (1.0 - s.tyre.load_sens * (fz / fz_nom - 1.0)).clamp(0.6, 1.25);
            let mu = s.tyre.mu * surface[i] * load * if flat { 0.55 } else { 1.0 };
            let a_peak = s.tyre.alpha_peak.tan() * if flat { 2.6 } else { 1.0 };
            let sx = slip / s.tyre.slip_peak;
            let sy = self.alpha_lag[i] / a_peak;
            let sigma = sx.hypot(sy);
            let peak = mu * fz;
            let (fxw, fyw, ks) = if sigma > 1e-9 {
                let f = peak * magic(sigma);
                let along = sx / sigma;
                let across = sy / sigma;
                let ks = (peak * magic_slope(sigma) * along * along + f / sigma * across * across).max(0.0) / s.tyre.slip_peak;
                (f * along, -f * across, ks)
            } else {
                (0.0, 0.0, peak * 2.598 / s.tyre.slip_peak)
            };
            self.slip[i] = slip;

            // Wheel spin, implicit in the tyre force so that it stays stable at any speed.
            let t_drive = if driven[i] { f_drive * radius / n_driven } else { 0.0 };
            let i_eff = s.wheel_inertia + dt * ks * radius * radius / vref;
            let free = self.omega[i] + dt * (t_drive - fxw * radius) / i_eff;
            if s.brake.abs && self.brake > 0.02 && vl.abs() > 1.5 {
                if slip < -1.3 * s.tyre.slip_peak {
                    self.abs_scale[i] = (self.abs_scale[i] - 12.0 * dt).max(0.05);
                } else if slip > -0.9 * s.tyre.slip_peak {
                    self.abs_scale[i] = (self.abs_scale[i] + 4.0 * dt).min(1.0);
                }
            } else {
                self.abs_scale[i] = (self.abs_scale[i] + 4.0 * dt).min(1.0);
            }
            let stop = cap[i] * self.abs_scale[i] * radius * dt / i_eff;
            let new = if free.abs() <= stop { 0.0 } else { free - free.signum() * stop };
            brake_power += cap[i] * self.abs_scale[i] * radius * (self.omega[i].abs() + new.abs()) * 0.5;
            // The force that goes with the wheel speed at the end of the step. Using the force from
            // the start of the step would make every wheel look several times heavier at low speed.
            let fxw = (fxw + ks * radius * (new - self.omega[i]) / vref).clamp(-peak, peak);
            self.omega[i] = new;
            self.wheel_turn[i] += new.abs() * dt;

            let c_rr = s.c_rr * if flat { 9.0 } else { 1.0 };
            let fxw = fxw - c_rr * fz * (vl / 0.05).tanh();
            let fxb = fxw * cd - fyw * sd;
            let fyb = fxw * sd + fyw * cd;
            fx_body += fxb;
            fy_body += fyb;
            mz += xs[i] * fyb - ys[i] * fxb;
        }
        fx_body -= 0.6 * s.cda * self.vx * self.vx.abs();

        // Rigid body.
        self.ax = fx_body / e.m;
        self.ay = fy_body / e.m;
        self.rdot = mz / e.iz;
        self.vx += (self.ax + self.r * self.vy) * dt;
        self.vy += (self.ay - self.r * self.vx) * dt;
        self.r += self.rdot * dt;
        let (sp, cp) = self.psi.sin_cos();
        let step = v2(self.vx * cp - self.vy * sp, self.vx * sp + self.vy * cp) * dt;
        self.pos += step;
        self.odo += step.len();
        self.psi += self.r * dt;

        // Body attitude and the accelerations the suspension has caught up with.
        let k = (dt / s.susp.lag.max(dt)).min(1.0);
        self.ax_f += (self.ax - self.ax_f) * k;
        self.ay_f += (self.ay - self.ay_f) * k;
        let pitch = e.pitch_static + s.susp.pitch_per_acc * self.ax_f;
        let roll = s.susp.roll_per_acc * self.ay_f;
        self.pitch_rate = (pitch - self.pitch) / dt;
        self.roll_rate = (roll - self.roll) / dt;
        self.pitch = pitch;
        self.roll = roll;

        // Brake temperature in arbitrary units: 1 is where fade begins.
        self.brake_heat += (brake_power / (e.m * 600.0) - self.brake_heat / 90.0) * dt;
    }

    /// True if any wheel is sliding or spinning well past the tyre's peak.
    pub fn sliding(&self) -> bool {
        self.slip.iter().any(|s| s.abs() > 2.0 * self.spec.tyre.slip_peak) && self.vx.abs() > 1.0
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub fn sedan() -> VehicleSpec {
        VehicleSpec {
            length: 4.5,
            width: 1.8,
            height: 1.5,
            wheelbase: 2.7,
            track: 1.55,
            rear_overhang: 1.0,
            mass: 1500.0,
            cg_from_rear: 1.45,
            cg_height: 0.55,
            yaw_inertia_k: 1.0,
            wheel_radius: 0.32,
            wheel_inertia: 1.2,
            ground_clearance: 0.2,
            boxy: 0.0,
            steer: SteerSpec { axle: Axle::Front, max_angle: 0.6, rate: 0.8, lag: 0.08, delay: 0.05, offset: 0.0, curve: 1.0, rear_ratio: 0.0 },
            drive: DriveSpec { axle: Axle::Front, force_max: 5500.0, power_max: 90_000.0, lag: 0.2, delay: 0.1, reverse_vmax: 8.0, coast: 0.25 },
            brake: BrakeSpec { force_max: 16_000.0, bias_front: 0.65, lag: 0.08, delay: 0.06, abs: true, deadband: 0.0, fade: 0.0 },
            tyre: TyreSpec { mu: 0.95, slip_peak: 0.12, alpha_peak: 0.14, load_sens: 0.12, relax: 0.3 },
            susp: SuspSpec { pitch_per_acc: 0.006, roll_per_acc: 0.008, lag: 0.15 },
            c_rr: 0.013,
            cda: 0.7,
            chan: ChannelMap::PLAIN,
        }
    }

    fn run(v: &mut Vehicle, u: [f64; 3], seconds: f64) {
        for _ in 0..(seconds / DT) as usize {
            v.step(u, [1.0; 4]);
        }
    }

    #[test]
    fn stays_put_at_rest() {
        let mut v = Vehicle::new(sedan(), V2::ZERO, 0.3);
        let start = v.rear_axle();
        run(&mut v, [0.0; 3], 5.0);
        assert!(v.rear_axle().dist(start) < 1e-6);
        assert!(v.vx.abs() < 1e-6 && v.r.abs() < 1e-9);
    }

    #[test]
    fn accelerates_about_as_newton_says() {
        let mut v = Vehicle::new(sedan(), V2::ZERO, 0.0);
        run(&mut v, [0.0, 0.5, 0.0], 3.0);
        // 0.5 * 5500 N on 1500 kg is 1.83 m/s²; lag, delay and rolling resistance take a little.
        assert!(v.vx > 4.2 && v.vx < 5.5, "vx = {}", v.vx);
        assert!(v.vy.abs() < 0.01 && v.r.abs() < 0.01);
    }

    #[test]
    fn brakes_near_the_grip_limit_with_abs() {
        let mut v = Vehicle::new(sedan(), V2::ZERO, 0.0);
        run(&mut v, [0.0, 1.0, 0.0], 6.0);
        let v0 = v.vx;
        let x0 = v.pos.x;
        let mut t = 0.0;
        while v.vx > 0.05 && t < 10.0 {
            v.step([0.0, 0.0, 1.0], [1.0; 4]);
            t += DT;
        }
        let d = v.pos.x - x0;
        let decel = v0 * v0 / (2.0 * d);
        assert!(decel > 0.75 * 0.95 * G && decel < 0.95 * G * 1.05, "decel {decel} from {v0} m/s over {d} m");
    }

    #[test]
    fn locked_wheels_stop_later_than_abs() {
        let mut with = sedan();
        with.brake.abs = true;
        let mut without = sedan();
        without.brake.abs = false;
        let mut dist = [0.0; 2];
        for (k, spec) in [with, without].into_iter().enumerate() {
            let mut v = Vehicle::new(spec, V2::ZERO, 0.0);
            run(&mut v, [0.0, 1.0, 0.0], 6.0);
            let x0 = v.pos.x;
            let mut t = 0.0;
            while v.vx > 0.05 && t < 15.0 {
                v.step([0.0, 0.0, 1.0], [1.0; 4]);
                t += DT;
            }
            dist[k] = v.pos.x - x0;
        }
        assert!(dist[1] > dist[0] * 1.1, "abs {} m, locked {} m", dist[0], dist[1]);
    }

    #[test]
    fn slow_turn_follows_the_wheelbase() {
        let mut v = Vehicle::new(sedan(), V2::ZERO, 0.0);
        // Hold a gentle speed and a fixed steering command.
        for _ in 0..12_000 {
            let drive = if v.vx < 2.0 { 0.3 } else { 0.02 };
            v.step([0.5, drive, 0.0], [1.0; 4]);
        }
        let curvature = v.r / v.vx;
        let expect = (0.3f64).tan() / 2.7;
        assert!((curvature / expect - 1.0).abs() < 0.06, "curvature {curvature}, kinematic {expect}");
    }

    #[test]
    fn ice_makes_stops_long() {
        let mut v = Vehicle::new(sedan(), V2::ZERO, 0.0);
        run(&mut v, [0.0, 1.0, 0.0], 4.0);
        let v0 = v.vx;
        let x0 = v.pos.x;
        let mut t = 0.0;
        while v.vx > 0.05 && t < 40.0 {
            v.step([0.0, 0.0, 1.0], [0.2; 4]);
            t += DT;
        }
        let decel = v0 * v0 / (2.0 * (v.pos.x - x0));
        assert!(decel < 0.25 * G, "decel on ice {decel}");
    }

    #[test]
    fn scrambled_channels_still_drive() {
        let mut spec = sedan();
        spec.chan = ChannelMap { role: [Role::Brake, Role::Steer, Role::Drive], sign: [-1.0, 1.0, -1.0] };
        let mut v = Vehicle::new(spec, V2::ZERO, 0.0);
        run(&mut v, [0.0, 0.0, -0.5], 2.0);
        assert!(v.vx > 2.0);
        run(&mut v, [-1.0, 0.0, 0.0], 3.0);
        assert!(v.vx.abs() < 0.05);
    }

    #[test]
    fn a_load_slows_the_response() {
        let mut a = Vehicle::new(sedan(), V2::ZERO, 0.0);
        let mut b = Vehicle::new(sedan(), V2::ZERO, 0.0);
        b.mods.extra_mass = 600.0;
        b.mods.extra_x = 0.2;
        b.mods.extra_h = 0.8;
        run(&mut a, [0.0, 0.4, 0.0], 3.0);
        run(&mut b, [0.0, 0.4, 0.0], 3.0);
        let ratio = b.vx / a.vx;
        assert!(ratio > 0.62 && ratio < 0.80, "ratio {ratio}");
    }
}
