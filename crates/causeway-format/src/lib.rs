//! causeway's on-disk formats: the `.cwscene` source scene (what an engine adapter writes) and the `.cwnav`
//! navigation world (what the baker writes and the run time loads). The on-disk spec is docs/reference/file-formats.md.
//!
//! Properties (round CW1, the user's 2026-12-03 refinements):
//!
//! - **Zero-copy loading.** Chunks start at 16-byte boundaries; records are fixed-layout little-endian and read in
//!   place from the caller's bytes (typically a memory-mapped file) through [`le::Records`] views. Bounds and
//!   checksums are validated once, at open ([`nav::NavView::open`], [`scene::SceneView::open`]).
//! - **Per-tile records**, each independently compressed ([`tiles::CODEC_LZ`]) and versioned (payload layout
//!   version + revision + CRC), for streaming, single-tile rebuilds and hot-swapping a re-baked tile.
//! - **Deterministic bytes.** Canonical layout, fixed chunk order, sorted tile directories, no clocks or hash-map
//!   iteration: writing the same data twice gives the same bytes, and write -> read -> write is byte-identical.
//! - **Debug export** to JSON and OBJ ([`debug`]).
//! - **No dependencies**, including compression ([`lz`]) and hashing ([`hash`]); no `unsafe`.
//!
//! Versioning: a file whose major version differs is refused ([`container::FormatError::MajorVersion`]); a newer
//! minor version is read. Unknown chunks are skipped (and kept by [`container::ContainerWriter::from_container`]).

pub mod air;
pub mod brch;
pub mod common;
pub mod conc;
pub mod container;
pub mod debug;
pub mod hash;
pub mod hpa;
pub mod le;
pub mod lz;
pub mod nav;
pub mod ptil;
pub mod scene;
pub mod sect;
pub mod spancodec;
pub mod tact;
pub mod tiles;
pub mod watr;

pub use common::{AgentClass, DestructionGraph, Domain};
pub use container::{ChunkId, Container, ContainerWriter, FormatError};
pub use nav::{NavData, NavView};
pub use scene::{Scene, SceneView};
pub use tiles::{OwnedTileRecord, TileKey};
