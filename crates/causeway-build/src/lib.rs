//! causeway's offline baker: reads a `.cwscene`, writes a `.cwnav` (docs/02-integration.md 2.5,
//! docs/03-techniques.md).
//!
//! The bake driver ([`bake`]), the tile-cache rasterisation ([`raster`]), the ground pipeline after it
//! ([`pipeline`]: filters, compact heightfield, erosion, watershed regions, contours, polygons, detail, BV trees;
//! round CW2), off-mesh links ([`links`]), a navmesh inspector for tests and goldens ([`inspect`]), the synthetic
//! corpus ([`corpus`]; the vehicle scenes of CW6 in [`vcorpus`], the water scenes of CW7 in [`wcorpus`]), the
//! water layer's `WATR` data and transition links ([`water`], round CW7) and the golden ratchet ([`golden`]).
//! Vehicle and boat planning itself is in causeway-runtime (`vehicle`, `water`); air is CW8.
//!
//! The only external dependency is `rayon`, behind the `parallel` feature; the bytes are the same either way.

pub mod bake;
pub mod corpus;
pub mod golden;
pub mod inspect;
pub mod links;
pub mod pipeline;
pub mod raster;
pub mod rebuild;
pub mod vcorpus;
pub mod water;
pub mod wcorpus;

pub use bake::{BAKER_VERSION, BakeOptions, BakeReport, bake, bake_states};
pub use rebuild::Rebuilder;
