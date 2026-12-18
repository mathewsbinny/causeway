//! A headless stand-in for the game on a causeway level (round SIM-2, feature `sim`): what a twin of a game host
//! (battlefield-opfor's bot host, run offline) drives the real bot code against.
//!
//! - [`Arena`] is the kinematic host CW12's scenarios run on, now public: soldiers kept on the foot mesh, vehicles
//!   and their seats, falls and parachutes ([`FallModel`]), scheduled destruction and damage, all reported to nemesis
//!   through `WorldStepInput` and read back from `WorldStepOutput`.
//! - [`RealLevel`] opens a baked level (`.cwnav` and the `.cwscene` beside it): its classes, soldier and vehicle
//!   spawns, objectives, vehicle sites with their seats and its concealment layer, and refuses a stale bake
//!   ([`stale_bake`]). It builds the bridge ([`crate::CausewayNav`]), the host and the [`LevelTerrain`].
//! - [`LevelTerrain`] is the level as nemesis-sim's `Terrain` (ground height, step height, clear lines,
//!   concealment), so nemesis-sim's own arena and its rules can run on a real level too.
//!
//! Everything here is deterministic (no clocks, no threads, ordered maps) and stays in the bake's frame.

mod host;
mod level;

pub use host::{Arena, Body, ChuteTuning, FallModel, VehicleBody};
pub use level::{LevelClasses, LevelError, LevelPoint, LevelTerrain, RealLevel, VehicleSite, find_levels, stale_bake};

use causeway_runtime::{AgentClassId, World};
use nemesis_proto::Vec3;

/// Spacing of the samples [`line_over_mesh`] takes along a line, metres.
pub const LINE_STEP_M: f32 = 0.5;

/// Whether the line from `from` to `to` stays above the walkable surface of `class`: blocked where a sample of the
/// line lies more than 5 cm under the mesh found within 0.25 m in plan and 2 m in height. It sees hills and floors,
/// not walls (a wall is a hole in the mesh); the fallback for a bake without a tactical layer.
pub fn line_over_mesh(world: &World<'_>, class: AgentClassId, from: Vec3, to: Vec3) -> bool {
    let d = to - from;
    let n = (d.length() / LINE_STEP_M).ceil().max(1.0) as u32;
    for i in 1..n {
        let s = from + d.scale(i as f32 / n as f32);
        if let Ok(g) = world.nearest_in(class, [s.x, s.y, s.z], [0.25, 0.25, 2.0])
            && g.pos[2] > s.z + 0.05
        {
            return false;
        }
    }
    true
}
