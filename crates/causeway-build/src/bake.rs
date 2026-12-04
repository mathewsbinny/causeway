//! The bake: `.cwscene` -> `.cwnav`.
//!
//! Round CW1 bakes the agent classes, the destruction graph, provenance and the tile cache (rasterised spans with
//! part tags, [`crate::raster`]). The navmesh tiles (`TILE`) come with the rest of the ground pipeline in CW2.
//!
//! Deterministic: tiles are processed and written in (ty, tx) order, all inputs are read in file order, no hash
//! maps feed the output, and `META` holds no clocks. The parallel path (feature `parallel`) computes the same tiles
//! on rayon's pool and collects them in the same order, so its bytes equal the single-threaded bake.

use causeway_format::common::Domain;
use causeway_format::hash::{Hash128, hex};
use causeway_format::nav::{CacheTile, NavData};
use causeway_format::scene::SceneView;
use causeway_format::{FormatError, OwnedTileRecord};

use crate::raster::{Grid, Tri, rasterise_tile, scene_tris};

/// The baker's identity, part of every `.cwnav` source hash: bump the algorithm tag when output bytes change.
pub const BAKER_VERSION: &str = concat!("causeway-build ", env!("CARGO_PKG_VERSION"), " raster-1");

/// Bake options.
#[derive(Clone, Copy, Debug)]
pub struct BakeOptions {
    /// Worker threads (1 = single-threaded; more needs the `parallel` feature, else ignored).
    pub threads: usize,
}

impl Default for BakeOptions {
    fn default() -> Self {
        Self { threads: 1 }
    }
}

/// What a bake produced (counts only: deterministic, so goldens can store it).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BakeReport {
    /// Navmesh tiles.
    pub tiles: u32,
    /// Tile-cache tiles.
    pub cache_tiles: u32,
    /// Spans in the tile cache.
    pub spans: u64,
    /// Spans tagged with a destructible part.
    pub tagged_spans: u64,
    /// Later-state spans (inactive until a part changes state).
    pub inactive_spans: u64,
    /// Extra part tags of merged spans.
    pub overflow_tags: u64,
    /// Tile-cache bytes before compression.
    pub cache_raw_bytes: u64,
    /// Tile-cache bytes after compression.
    pub cache_stored_bytes: u64,
}

impl BakeReport {
    /// One line, `key=value` pairs, for goldens and logs.
    pub fn line(&self) -> String {
        format!(
            "tiles={} cache_tiles={} spans={} tagged={} inactive={} overflow={} cache_raw={} cache_stored={}",
            self.tiles,
            self.cache_tiles,
            self.spans,
            self.tagged_spans,
            self.inactive_spans,
            self.overflow_tags,
            self.cache_raw_bytes,
            self.cache_stored_bytes
        )
    }
}

/// The `.cwnav` source hash of a scene file: baker version + the scene bytes (which hold the settings).
pub fn source_hash(scene_bytes: &[u8]) -> [u8; 16] {
    Hash128::new()
        .update(b"causeway-bake\0")
        .update_framed(BAKER_VERSION.as_bytes())
        .update_framed(scene_bytes)
        .finish()
}

fn tile_jobs(g: &Grid, tris: &[Tri]) -> Vec<((i32, i32), Vec<u32>)> {
    if tris.is_empty() {
        return Vec::new();
    }
    let t = g.tile_cells as f32;
    let range = |lo: f32, hi: f32, o: f32| {
        let a = ((((lo - o) / g.cs).floor() - g.border as f32) / t).floor() as i32;
        let b = ((((hi - o) / g.cs).floor() + g.border as f32) / t).floor() as i32;
        (a, b)
    };
    let mut spans = Vec::with_capacity(tris.len());
    let (mut tx0, mut ty0, mut tx1, mut ty1) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
    for tr in tris {
        let xs = tr.v.map(|v| v[0]);
        let ys = tr.v.map(|v| v[1]);
        let (a, b) = range(
            xs.iter().copied().fold(f32::INFINITY, f32::min),
            xs.iter().copied().fold(f32::NEG_INFINITY, f32::max),
            g.origin[0],
        );
        let (c, d) = range(
            ys.iter().copied().fold(f32::INFINITY, f32::min),
            ys.iter().copied().fold(f32::NEG_INFINITY, f32::max),
            g.origin[1],
        );
        tx0 = tx0.min(a);
        tx1 = tx1.max(b);
        ty0 = ty0.min(c);
        ty1 = ty1.max(d);
        spans.push((a, b, c, d));
    }
    let w = (tx1 - tx0 + 1) as usize;
    let h = (ty1 - ty0 + 1) as usize;
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); w * h];
    for (i, &(a, b, c, d)) in spans.iter().enumerate() {
        for ty in c..=d {
            for tx in a..=b {
                buckets[(ty - ty0) as usize * w + (tx - tx0) as usize].push(i as u32);
            }
        }
    }
    buckets
        .into_iter()
        .enumerate()
        .filter(|(_, b)| !b.is_empty())
        .map(|(k, b)| (((k % w) as i32 + tx0, (k / w) as i32 + ty0), b))
        .collect()
}

fn run_tiles(g: &Grid, tris: &[Tri], jobs: &[((i32, i32), Vec<u32>)], threads: usize) -> Vec<Option<CacheTile>> {
    #[cfg(feature = "parallel")]
    if threads > 1 {
        use rayon::prelude::*;
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("rayon pool");
        return pool
            .install(|| jobs.par_iter().map(|((tx, ty), idx)| rasterise_tile(g, *tx, *ty, tris, idx)).collect());
    }
    let _ = threads;
    jobs.iter().map(|((tx, ty), idx)| rasterise_tile(g, *tx, *ty, tris, idx)).collect()
}

/// Bake a scene file into `.cwnav` bytes.
pub fn bake(scene_bytes: &[u8], opts: BakeOptions) -> Result<(Vec<u8>, BakeReport), FormatError> {
    let s = SceneView::open(scene_bytes)?;
    let mut report = BakeReport::default();
    // The rasterisation group: the finest ground class (vehicle layers read it at coarser cells in CW2).
    let ground = s
        .classes
        .iter()
        .filter(|c| matches!(Domain::from_u8(c.domain), Some(Domain::Foot | Domain::GroundVehicle)))
        .min_by_key(|c| (c.cell_mm, c.cell_h_mm, c.id));
    let mut cache: Vec<OwnedTileRecord> = Vec::new();
    if let Some(c) = ground {
        let g = Grid::of(&c);
        let tris = scene_tris(&s, &g);
        let jobs = tile_jobs(&g, &tris);
        for tile in run_tiles(&g, &tris, &jobs, opts.threads).into_iter().flatten() {
            report.spans += tile.spans.len() as u64;
            report.tagged_spans += tile.spans.iter().filter(|x| x.part != u16::MAX).count() as u64;
            report.inactive_spans += tile.spans.iter().filter(|x| x.state != 0).count() as u64;
            report.overflow_tags += tile.overflow.len() as u64;
            let rec = tile.to_record(0);
            report.cache_raw_bytes += rec.raw_len as u64;
            report.cache_stored_bytes += rec.stored.len() as u64;
            cache.push(rec);
        }
    }
    report.cache_tiles = cache.len() as u32;
    let scene_meta = s.meta();
    let mut meta = vec![
        ("baker".to_string(), BAKER_VERSION.to_string()),
        ("scene_hash".to_string(), hex(&causeway_format::hash::hash128(scene_bytes))),
        ("scene_source_hash".to_string(), hex(&s.container.header.source_hash)),
        ("raster_class".to_string(), ground.map(|c| c.name_str()).unwrap_or_default()),
    ];
    if let Some((_, v)) = scene_meta.iter().find(|(k, _)| k == "scene") {
        meta.push(("scene".to_string(), v.clone()));
    }
    meta.push(("report".to_string(), report.line()));
    let nav = NavData {
        source_hash: source_hash(scene_bytes),
        classes: s.classes.to_vec(),
        parts: s.parts.to_owned_graph(),
        tiles: Vec::new(),
        cache,
        meta,
    };
    Ok((nav.to_bytes(), report))
}
