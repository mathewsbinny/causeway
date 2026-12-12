//! Ground vehicles (round CW6): heading-aware planning inside the class navmesh's corridor
//! (docs/explanation/techniques.md 3.6).
//!
//! - [`classes`]: the lattice kinds (the user's BF1943 `rsnvhybrid` table: car, tracked, boat) and vehicle specs
//!   with DICE's BFBC2 data where the blueprints have it.
//! - [`prims`]: motion primitives (straight, arcs of the turning radius, forward and reverse, pivots) and the
//!   cells each sweeps.
//! - [`occ`]: the planning window: corridor polygons plus neighbour rings, lattice cells' ground on them.
//! - [`hybrid`]: the lattice hybrid A* (rsnvhybrid's search, integer costs in 1/16 m) with analytic shots,
//!   time-sliced.
//! - [`curves`]: Reeds-Shepp, Dubins and pivot curves; [`fmath`]: deterministic trigonometry for them.
//! - [`speed`]: curvature-, slope- and direction-limited speed profiles with acceleration limits.
//! - [`horizon`]: the receding-horizon planner (CW3 corridor, then a bounded hybrid window).

pub mod classes;
pub mod curves;
pub mod fmath;
pub mod horizon;
pub mod hybrid;
pub mod occ;
pub mod prims;
pub mod speed;

pub use classes::{DriveKind, KindSpec, VehicleSpec};
pub use horizon::{VehiclePlan, VehiclePlanOptions, VehiclePlanner};
pub use hybrid::{HybridParams, HybridResult, HybridSearch, Motion, Pose, Status, TrajPoint};
