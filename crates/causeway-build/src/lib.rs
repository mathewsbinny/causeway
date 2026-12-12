//! causeway's offline baker: reads a `.cwscene`, writes a `.cwnav` (docs/explanation/integration.md 2.5,
//! docs/explanation/techniques.md).
//!
//! The bake driver ([`bake`]), the tile-cache rasterisation ([`raster`]), the ground pipeline after it
//! ([`pipeline`]: filters, compact heightfield, erosion, watershed regions, contours, polygons, detail, BV trees;
//! round CW2), off-mesh links ([`links`]), a navmesh inspector for tests and goldens ([`inspect`]), the synthetic
//! corpus ([`corpus`]; the vehicle scenes of CW6 in [`vcorpus`], the water scenes of CW7 in [`wcorpus`], the
//! steering scenes of CW10 in [`scorpus`]), the water layer's `WATR` data and transition links ([`water`], round
//! CW7) and the golden ratchet ([`golden`]). Vehicle and boat planning itself is in causeway-runtime (`vehicle`,
//! `water`), steering in causeway-steer; the air layer's bake ([`air`]: flight fields, landing spots, lanes, drop
//! zones, the overhang measurement; round CW8) with its test scenes in [`acorpus`]; the multimodal planner's scene
//! (round CW9) in [`mcorpus`].
//!
//! The only external dependency is `rayon`, behind the `parallel` feature; the bytes are the same either way.

pub mod acorpus;
pub mod air;
pub mod bake;
pub mod conc;
pub mod corpus;
pub mod golden;
pub mod inspect;
pub mod links;
pub mod mcorpus;
pub mod pipeline;
pub mod raster;
pub mod rebuild;
pub mod scorpus;
pub mod tactical;
pub mod tcorpus;
pub mod vcorpus;
pub mod water;
pub mod wcorpus;

pub use bake::{BAKER_VERSION, BakeOptions, BakeReport, BakeTimes, bake, bake_states, bake_timed};
pub use rebuild::Rebuilder;
