//! causeway's offline baker: reads a `.cwscene`, writes a `.cwnav` (docs/02-integration.md 2.5,
//! docs/03-techniques.md).
//!
//! Round CW1 holds the bake driver ([`bake`]), the tile-cache rasterisation ([`raster`]), the synthetic corpus
//! ([`corpus`]) and the golden ratchet ([`golden`]). The ground pipeline after rasterisation (filters, compact
//! heightfield, erosion, regions, contours, polygons, detail, BV trees) is round CW2; vehicles, boats and air are
//! CW6-CW8.
//!
//! The only external dependency is `rayon`, behind the `parallel` feature; the bytes are the same either way.

pub mod bake;
pub mod corpus;
pub mod golden;
pub mod raster;

pub use bake::{BAKER_VERSION, BakeOptions, BakeReport, bake};
