//! Vehicle designs: a physical vehicle plus the sensors stuck on it.
//!
//! The development generator here draws ordinary cars. Extreme vehicles and the sealed ranges
//! live in their own modules.

use crate::rng::Rng;
use crate::sensors::{Mount, SensorKind, SensorSpec};
use crate::vehicle::*;

#[derive(Clone, Debug, PartialEq)]
pub struct VehicleDesign {
    pub name: String,
    pub spec: VehicleSpec,
    pub sensors: Vec<SensorSpec>,
}

/// A lidar with eight rings: level, and seven tilted down to see low things and the ground at
/// about 36, 22, 13, 9, 7, 5 and 4 m from a roof-height mount.
pub fn lidar8(mount: Mount) -> SensorSpec {
    SensorSpec {
        kind: SensorKind::Lidar {
            az0: -std::f64::consts::PI,
            az_step: std::f64::consts::TAU / 240.0,
            n_az: 240,
            rings: vec![0.0, -0.026, -0.052, -0.087, -0.14, -0.21, -0.28, -0.38],
            max_range: 50.0,
        },
        mount,
    }
}

pub fn radar(mount: Mount) -> SensorSpec {
    SensorSpec { kind: SensorKind::Radar { half_fov: 1.05, max_range: 70.0 }, mount }
}

/// The three roles on three random wires with random polarity.
pub fn scramble(rng: &mut Rng) -> ChannelMap {
    let mut role = [Role::Steer, Role::Drive, Role::Brake];
    for i in (1..3).rev() {
        let j = rng.below(i + 1);
        role.swap(i, j);
    }
    ChannelMap { role, sign: [rng.sign(), rng.sign(), rng.sign()] }
}

/// An ordinary car from the development range.
pub fn ordinary_spec(rng: &mut Rng) -> VehicleSpec {
    let length = rng.range(3.7, 4.9);
    let width = rng.range(1.65, 1.92);
    let wheelbase = length * rng.range(0.56, 0.62);
    let mass = (520.0 * length - 900.0 + rng.gauss(0.0, 120.0)).clamp(900.0, 2300.0);
    let r = rng.unit();
    let drive_axle = if r < 0.6 {
        Axle::Front
    } else if r < 0.9 {
        Axle::Rear
    } else {
        Axle::Both
    };
    VehicleSpec {
        length,
        width,
        height: rng.range(1.42, 1.85),
        wheelbase,
        track: width - rng.range(0.22, 0.30),
        rear_overhang: (length - wheelbase) * rng.range(0.42, 0.55),
        mass,
        cg_from_rear: wheelbase * rng.range(0.48, 0.60),
        cg_height: rng.range(0.48, 0.68),
        yaw_inertia_k: rng.range(0.9, 1.1),
        wheel_radius: rng.range(0.29, 0.35),
        wheel_inertia: rng.range(0.9, 1.6),
        ground_clearance: rng.range(0.14, 0.22),
        boxy: rng.range(0.0, 0.5),
        steer: SteerSpec {
            axle: Axle::Front,
            max_angle: rng.range(0.50, 0.66),
            rate: rng.range(0.5, 0.9),
            lag: rng.range(0.05, 0.15),
            delay: rng.range(0.03, 0.10),
            offset: rng.gauss(0.0, 0.006),
            curve: rng.range(1.0, 1.25),
            rear_ratio: 0.0,
        },
        drive: DriveSpec {
            axle: drive_axle,
            force_max: mass * rng.range(2.4, 4.2),
            power_max: mass * rng.range(45.0, 85.0),
            lag: rng.range(0.12, 0.35),
            delay: rng.range(0.05, 0.20),
            reverse_vmax: rng.range(6.0, 11.0),
            coast: rng.range(0.15, 0.5),
        },
        brake: BrakeSpec {
            force_max: mass * rng.range(8.5, 12.5),
            bias_front: rng.range(0.60, 0.74),
            lag: rng.range(0.05, 0.15),
            delay: rng.range(0.03, 0.12),
            abs: rng.chance(0.75),
            deadband: rng.range(0.0, 0.05),
            fade: rng.range(0.0, 0.15),
        },
        tyre: TyreSpec {
            mu: rng.range(0.82, 1.05),
            slip_peak: rng.range(0.09, 0.14),
            alpha_peak: rng.range(0.11, 0.17),
            load_sens: rng.range(0.08, 0.18),
            relax: rng.range(0.2, 0.45),
        },
        susp: SuspSpec { pitch_per_acc: rng.range(0.004, 0.010), roll_per_acc: rng.range(0.005, 0.012), lag: rng.range(0.1, 0.25) },
        c_rr: rng.range(0.010, 0.018),
        cda: rng.range(0.55, 0.95),
        chan: scramble(rng),
    }
}

/// The usual places: lidar on a rack above the roof (high enough for the tilted rings to clear
/// the roof edge), radar in the nose, wheel sensors on the rear axle,
/// a motion sensor somewhere under the floor, microphones on the roof. `odd` is how far from
/// tidy the mounting is, from 0 (carefully aligned) to 1 (stuck on wherever).
pub fn usual_sensors(spec: &VehicleSpec, rng: &mut Rng, odd: f64) -> Vec<SensorSpec> {
    let front = spec.wheelbase + spec.front_overhang();
    let mut out = Vec::new();
    out.push(lidar8(Mount {
        pos: [spec.wheelbase * rng.range(0.35, 0.6), rng.gauss(0.0, 0.05 + 0.25 * odd), spec.height + rng.range(0.25, 0.45)],
        yaw: rng.gauss(0.0, 0.03 + 1.2 * odd),
        pitch: rng.gauss(0.0, 0.006 + 0.03 * odd),
        roll: rng.gauss(0.0, 0.006 + 0.03 * odd),
    }));
    out.push(radar(Mount {
        pos: [front - 0.05, rng.gauss(0.0, 0.1 + 0.3 * odd).clamp(-spec.width * 0.4, spec.width * 0.4), rng.range(0.4, 0.7)],
        yaw: rng.gauss(0.0, 0.02 + 0.25 * odd),
        pitch: 0.0,
        roll: 0.0,
    }));
    let ticks = [40.0, 48.0, 60.0, 96.0][rng.below(4)];
    let all_four = rng.chance(0.5);
    let wheels: Vec<usize> = if all_four { vec![FL, FR, RL, RR] } else { vec![RL, RR] };
    for w in wheels {
        let x = if w < 2 { spec.wheelbase } else { 0.0 };
        let y = if w % 2 == 0 { spec.track * 0.5 } else { -spec.track * 0.5 };
        out.push(SensorSpec { kind: SensorKind::Wheel { wheel: w, ticks_per_rev: ticks }, mount: Mount::at(x, y, spec.wheel_radius, 0.0) });
    }
    out.push(SensorSpec {
        kind: SensorKind::Motion,
        mount: Mount {
            pos: [rng.range(0.6, 1.8), rng.range(-0.3, 0.3), rng.range(0.3, 0.8)],
            yaw: rng.gauss(0.0, 0.02 + 1.5 * odd),
            pitch: rng.gauss(0.0, 0.015 + 0.08 * odd),
            roll: rng.gauss(0.0, 0.015 + 0.08 * odd),
        },
    });
    out.push(SensorSpec {
        kind: SensorKind::Sound { baseline: 0.6 },
        mount: Mount { pos: [spec.wheelbase * 0.3, 0.0, spec.height + 0.05], yaw: rng.gauss(0.0, 0.03 + 0.8 * odd), pitch: 0.0, roll: 0.0 },
    });
    // Shuffle so that nothing can be read off the order of the streams.
    for i in (1..out.len()).rev() {
        let j = rng.below(i + 1);
        out.swap(i, j);
    }
    out
}

/// An ordinary car with tidy sensors: the Level 1 vehicle.
pub fn ordinary(rng: &mut Rng) -> VehicleDesign {
    let spec = ordinary_spec(rng);
    let sensors = usual_sensors(&spec, rng, 0.0);
    VehicleDesign { name: "ordinary car".into(), spec, sensors }
}

/// The rough maximum size a driver is told: never below the truth, up to half as much again.
pub fn rough_size(spec: &VehicleSpec, rng: &mut Rng) -> [f32; 2] {
    // A person asked for the size of a vehicle says something like "about five metres by two":
    // over by a twentieth to a quarter, rounded up.
    let up = |v: f64, k: f64, to: f64| ((v * k / to).ceil() * to) as f32;
    [up(spec.length, rng.range(1.05, 1.3), 0.25), up(spec.width, rng.range(1.05, 1.25), 0.1)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordinary_cars_are_valid() {
        let mut rng = Rng::new(11);
        for _ in 0..500 {
            let d = ordinary(&mut rng);
            assert_eq!(d.spec.problem(), None);
            assert!(d.sensors.iter().any(|s| matches!(s.kind, SensorKind::Lidar { .. })));
            let roles = d.spec.chan.role;
            assert!(roles.contains(&Role::Steer) && roles.contains(&Role::Drive) && roles.contains(&Role::Brake));
        }
    }

    #[test]
    fn the_told_size_is_never_smaller_than_the_car() {
        let mut rng = Rng::new(12);
        for _ in 0..500 {
            let s = ordinary_spec(&mut rng);
            let told = rough_size(&s, &mut rng);
            assert!(told[0] as f64 >= s.length && told[1] as f64 >= s.width);
            assert!(told[0] as f64 <= s.length * 1.6);
        }
    }
}
