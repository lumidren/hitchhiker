//! Is this a road user? The weights are not set by hand: `hh-bench fit` fits them to what the tracker
//! knew and what was true in development worlds (decision D24). They say nothing about any car this
//! driver may sit in, only about what other road users look like to its sensors.

use crate::tracks::FEATURES;

pub const PAIRS: usize = FEATURES * (FEATURES + 1) / 2;

/// Logarithm of the odds that it is one. Every feature counts alone and together with every other:
/// an empty trail says little about something young and a lot about something old.
pub fn score_with(w: &[f32], x: &[f32; FEATURES]) -> f32 {
    let mut s = 0.0;
    let mut k = 0;
    for i in 0..FEATURES {
        for j in i..FEATURES {
            s += w[k] * x[i] * x[j];
            k += 1;
        }
    }
    s
}

static WEIGHTS: [f32; PAIRS] = include!("belief_weights.txt");

pub fn score(x: &[f32; FEATURES]) -> f32 {
    score_with(&WEIGHTS, x)
}

/// Operations of one score.
pub const OPS: u32 = 3 * PAIRS as u32;
