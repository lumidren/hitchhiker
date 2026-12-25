//! The opponent.
//!
//! A seeded, repeatable world: a vehicle with real mass and tyres, a town, other road users,
//! weather, and sensors that report raw signals with realistic faults. The driver under test
//! never links against this crate. It sees `hh_link::Frame` and nothing else.
#![forbid(unsafe_code)]

pub mod design;
pub mod gen_dev;
pub mod geom;
pub mod rng;
pub mod sensors;
pub mod town;
pub mod traffic;
pub mod vehicle;
pub mod world;
