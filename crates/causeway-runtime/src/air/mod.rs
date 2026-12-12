//! The air layer at run time (round CW8, docs/explanation/techniques.md 3.7.1): the baked 2.5-D flight field
//! ([`field::AirField`]), helicopter planning on altitude bands ([`heli`]), fixed-wing Dubins-airplane trajectories,
//! lanes and loiters ([`plane`], [`dubins3`]), and the links between the air layer and the ground mesh: landing /
//! pickup points and parachute drops ([`links`]).
//!
//! Deterministic like the rest of the run time: integer search costs, fixed tie-breaks, the trigonometry of
//! [`crate::vehicle::fmath`]; x86_64 and i686 give the same plans (goldens).

pub mod dubins3;
pub mod field;
pub mod heli;
pub mod hybrid;
pub mod links;
pub mod plane;

pub use field::AirField;
pub use heli::{
    Exposure, HeliLayer, HeliPlan, HeliPlanner, HeliSpec, MaskedThreats, PreferredHeight, Threat, ThreatSite,
    attack_point,
};
pub use hybrid::{HybridPlanner, HybridSpec, StretchInfo, ThreatZones};
pub use links::{ParachuteLink, PickupPoint, parachute_at, parachute_links, pickup_points};
pub use plane::{PlaneLayer, PlanePath, PlaneSpec};

use std::hash::{BuildHasherDefault, Hasher};

/// Why an air query gave no answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirError {
    /// The `.cwnav` has no air layer.
    NoAirLayer,
    /// The class is not an air class of the file.
    NotAirClass,
    /// The start or the goal is outside the field or above the ceiling.
    OutOfField,
    /// No route within the search's limits.
    NoPath,
}

/// What an air trajectory point is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirPointKind {
    /// In flight.
    Fly,
    /// Rolling on the ground (take-off or landing roll).
    Roll,
    /// Lifting off: the first point in the air after the roll.
    TakeOff,
    /// Hovering over a spot, before the descent.
    Hover,
    /// Touching down.
    Land,
    /// On a lane's climb-out or final approach: near the ground, below the flight floor by design.
    Approach,
    /// On a loiter pattern.
    Loiter,
}

/// A point of an air trajectory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirPoint {
    /// World position.
    pub pos: [f64; 3],
    /// Heading, counter-clockwise from +x.
    pub yaw: f64,
    /// What it is.
    pub kind: AirPointKind,
    /// Time from the start, seconds, at the class's speed.
    pub t: f64,
}

/// FNV-1a for the search maps (never iterated, so any fixed hasher keeps the plans deterministic).
#[derive(Clone, Copy, Debug)]
pub struct Fnv(u64);

impl Default for Fnv {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl Hasher for Fnv {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ b as u64).wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
}

/// A hash map with [`Fnv`].
pub type FnvMap<K, V> = std::collections::HashMap<K, V, BuildHasherDefault<Fnv>>;

/// Plan distance between two points, metres.
pub fn dist2d(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])).sqrt()
}

/// 3-D distance, metres.
pub fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2])).sqrt()
}
