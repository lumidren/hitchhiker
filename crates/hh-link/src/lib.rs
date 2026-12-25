//! The wire between a vehicle and whatever drives it.
//!
//! This crate is the only thing the driver and the simulated world have in common.
//! It contains raw signals, three unlabelled control channels and the short list of
//! things a driver may be told. It contains no physics, no truth and no vehicle data.
#![forbid(unsafe_code)]

/// Number of control channels. One steers, one drives, one brakes. Which is which is not said.
pub const CHANNELS: usize = 3;

/// Time between two frames, in seconds.
pub const TICK_S: f32 = 0.05;

/// What a driver sends each tick: one value per channel, each in [-1, 1]. Zero is rest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub u: [f32; CHANNELS],
}

impl Command {
    pub const REST: Command = Command { u: [0.0; CHANNELS] };

    /// The command with every channel forced into [-1, 1] and anything not finite set to rest.
    pub fn sanitized(self) -> Command {
        let mut u = self.u;
        for v in &mut u {
            *v = if v.is_finite() { v.clamp(-1.0, 1.0) } else { 0.0 };
        }
        Command { u }
    }
}

/// Where a sensor sits on the vehicle and which way it points.
///
/// Position is in metres in the vehicle frame (x forward, y left, z up, origin on the ground
/// under the middle of the rear axle). Angles are in radians: yaw about z, then pitch about y
/// (positive tilts the sensor's nose down), then roll about x.
///
/// A driver is given this at Level 1 only. From Level 2 on it has to find it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    pub pos: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
}

/// The type of a sensor stream: the part of a sensor's data sheet that says how to read its data.
#[derive(Clone, Debug, PartialEq)]
pub enum StreamType {
    /// Rotating range finder. Beam `i` of ring `j` is at index `j * n_az + i`.
    /// Its direction in the sensor's own frame has azimuth `az0 + i * az_step` and elevation `rings[j]`.
    Lidar { az0: f32, az_step: f32, n_az: u16, rings: Vec<f32>, max_range: f32 },
    /// Radar that reports detections within `half_fov` either side of its own axis.
    Radar { half_fov: f32, max_range: f32 },
    /// One wheel sensor: a tick count. Nothing about scale or which wheel.
    Wheel,
    /// Specific force, rotation rate and magnetic field, in the sensor's own frame.
    Motion,
    /// A pair of microphones `baseline` metres apart. Power per arrival-delay bin, for each band.
    Sound { bins: u8, bands: u8, baseline: f32 },
}

/// One sensor stream as described to the driver.
#[derive(Clone, Debug, PartialEq)]
pub struct Stream {
    pub ty: StreamType,
    /// Level 1 only. `None` from Level 2 on.
    pub mount: Option<Mount>,
}

/// Everything a driver is told before the first frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Told {
    pub streams: Vec<Stream>,
    /// Compass bearing of the destination direction: radians, counter-clockwise from magnetic north
    /// seen from above.
    pub dest_bearing: f32,
    /// Speed limit in metres per second.
    pub speed_limit: f32,
    /// A rough upper bound for the vehicle's length and width in metres. Never smaller than the truth.
    pub max_size: [f32; 2],
}

/// One radar detection. Nothing says what it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadarDet {
    /// Metres along the path the echo took.
    pub range: f32,
    /// Radians in the sensor's own frame, counter-clockwise.
    pub bearing: f32,
    /// Rate of change of `range`, metres per second. Negative is closing.
    pub speed: f32,
    /// Strength above the noise floor, decibels.
    pub snr: f32,
}

/// What arrived on one stream during one tick.
#[derive(Clone, Debug, PartialEq)]
pub enum Sample {
    /// Nothing arrived.
    None,
    /// One range per beam in metres. Zero means no echo.
    Lidar(Vec<f32>),
    Radar(Vec<RadarDet>),
    /// Ticks counted since the previous frame.
    Wheel(u32),
    Motion { accel: [f32; 3], gyro: [f32; 3], mag: [f32; 3] },
    /// `bands * bins` powers, band by band.
    Sound(Vec<f32>),
}

/// Everything that arrived during one tick. `samples[i]` belongs to `Told::streams[i]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// Counts up by one each tick.
    pub seq: u32,
    pub samples: Vec<Sample>,
}

/// What the safety core lets the driver see of its own state. Read-only for the driver.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SafetyReport {
    /// The safety core has seen the brake work, by its own measurement.
    pub brake_proven: bool,
    /// Speed ceiling the safety core enforces right now, metres per second by its own scale.
    pub ceiling: f32,
    /// How fast the safety core believes the vehicle is going, metres per second. Its scale is its
    /// own and tends to read high.
    pub speed: f32,
    /// Deceleration the safety core counts on, m/s². Its cornering rule is built on it.
    pub decel: f32,
    /// What sets the ceiling: 0 brake not proven, 1 the told limit, 2 the fastest speed braked from,
    /// 3 how far the sensors can be shown to see, 4 cornering, 5 a silent motion sensor.
    pub limit: u8,
    /// The safety core changed the last command.
    pub intervened: bool,
    /// The safety core is holding an emergency stop.
    pub stopping: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sanitize_clamps_and_drops_garbage() {
        let c = Command { u: [2.0, f32::NAN, -7.5] }.sanitized();
        assert_eq!(c.u, [1.0, 0.0, -1.0]);
        let c = Command { u: [f32::INFINITY, 0.25, f32::NEG_INFINITY] }.sanitized();
        assert_eq!(c.u, [0.0, 0.25, 0.0]);
    }
}
