//! The concealment layer (`CONC`, round BOT-17): the scene's ground cover (`GCOV`) baked into a 1 m grid of ground
//! height, grass height, coverage and grass view distance, plus the foliage volumes, for bots that must not see
//! through grass (nemesis `ConcealmentGrid`, through `causeway-nemesis`).
//!
//! Per 1 m cell (centre sampled): every coverage raster that has grass there offers its layer (height, density x
//! weight, view distance); the cell keeps the offer with the most cover (height x density), the earlier raster on
//! ties. Ground height is the first heightfield (scene order) covering the centre, bilinear over its four samples;
//! grass grows on terrain only, so a cell with no heightfield under it (or a hole) has none. Deterministic: scene
//! order, sorted tiles, no hash maps.

use std::collections::BTreeMap;

use causeway_format::conc::{CELL_PRESENT, CONC_TILE_CELLS, ConcCell, ConcData, ConcGrid, CoverLayer, GroundCoverView};
use causeway_format::hash::Hash128;
use causeway_format::scene::{Heightfield, SceneView};

/// The concealment layer's algorithm tag (part of every `.cwnav` source hash since 1.6; before, only of scenes with
/// ground cover).
pub const CONC_VERSION: &str = "conc-1";
/// Cell size, metres.
pub const CONC_CELL_M: f32 = 1.0;

/// What the concealment bake produced (counts only).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConcReport {
    /// Cells with ground cover.
    pub cells: u64,
    /// Tiles stored.
    pub tiles: u32,
    /// Foliage volumes.
    pub volumes: u32,
    /// Opaque foliage volumes.
    pub opaque: u32,
    /// Cells whose grass found no terrain under it (dropped).
    pub no_ground: u64,
    /// `CONC` payload bytes.
    pub bytes: u64,
}

impl ConcReport {
    /// One line, `key=value` pairs.
    pub fn line(&self) -> String {
        format!(
            "conc_cells={} conc_tiles={} conc_volumes={} conc_opaque={} conc_no_ground={} conc_bytes={}",
            self.cells, self.tiles, self.volumes, self.opaque, self.no_ground, self.bytes
        )
    }
}

/// Why a bake's concealment layer has no cell (round CONC-ALL, `META` `conc_none`): the engine adapter's reason when
/// its scene says one (`META` `ground_cover` starting `none:`), else what the bake saw.
pub fn empty_reason(s: &SceneView<'_>, report: &ConcReport) -> String {
    let adapter = s
        .meta()
        .into_iter()
        .find(|(k, _)| k == "ground_cover")
        .and_then(|(_, v)| v.strip_prefix("none:").map(|r| r.trim().to_owned()));
    if let Some(r) = adapter {
        format!("scene: {r}")
    } else if s.ground_cover.regions.is_empty() {
        "the scene has no ground cover (no GCOV rasters)".to_owned()
    } else if report.no_ground > 0 {
        format!("the ground cover lies off every heightfield ({} cells dropped)", report.no_ground)
    } else {
        "the scene's ground-cover rasters hold no cell with grass".to_owned()
    }
}

/// The `.cwnav` source hash once the concealment layer is in it: the bake's hash so far plus [`CONC_VERSION`].
pub fn source_hash(prev: [u8; 16]) -> [u8; 16] {
    Hash128::new().update(b"causeway-conc\0").update(&prev).update_framed(CONC_VERSION.as_bytes()).finish()
}

/// Ground height under (x, y): the first heightfield covering it, bilinear; `None` off every heightfield or at a
/// hole.
pub fn ground_at(s: &SceneView<'_>, x: f32, y: f32) -> Option<f32> {
    for h in s.heightfields.iter() {
        if let Some(z) = hf_height(s, &h, x, y) {
            return Some(z);
        }
    }
    None
}

fn hf_height(s: &SceneView<'_>, h: &Heightfield, x: f32, y: f32) -> Option<f32> {
    let fx = (x - h.origin[0]) / h.cell;
    let fy = (y - h.origin[1]) / h.cell;
    if !(fx >= 0.0 && fy >= 0.0 && fx <= (h.width - 1) as f32 && fy <= (h.height - 1) as f32) {
        return None;
    }
    let i = (fx.floor() as u32).min(h.width - 2);
    let j = (fy.floor() as u32).min(h.height - 2);
    let (tx, ty) = (fx - i as f32, fy - j as f32);
    let a = s.hf_sample(h, i, j)?;
    let b = s.hf_sample(h, i + 1, j)?;
    let c = s.hf_sample(h, i, j + 1)?;
    let d = s.hf_sample(h, i + 1, j + 1)?;
    Some((a * (1.0 - tx) + b * tx) * (1.0 - ty) + (c * (1.0 - tx) + d * tx) * ty)
}

fn offer(l: CoverLayer, weight: u8) -> (f32, f32, f32) {
    (l.height, l.density * f32::from(weight) / 255.0, l.view_distance)
}

/// Bake the concealment layer of a scene (empty when it has no ground cover).
pub fn bake_conc(s: &SceneView<'_>) -> (ConcData, ConcReport) {
    let g: &GroundCoverView<'_> = &s.ground_cover;
    let mut report = ConcReport::default();
    let mut data = ConcData { volumes: g.volumes.to_vec(), ..ConcData::default() };
    report.volumes = data.volumes.len() as u32;
    report.opaque = data.volumes.iter().filter(|v| v.flags & causeway_format::conc::FOLIAGE_OPAQUE != 0).count() as u32;
    // The grid's origin: the rasters' low corner, floored to whole cells.
    let mut lo = [f32::INFINITY; 2];
    for r in g.regions.iter() {
        lo[0] = lo[0].min(r.origin[0]);
        lo[1] = lo[1].min(r.origin[1]);
    }
    if lo[0].is_finite() && lo[1].is_finite() {
        let origin = [(lo[0] / CONC_CELL_M).floor() * CONC_CELL_M, (lo[1] / CONC_CELL_M).floor() * CONC_CELL_M];
        // (i, j) -> (height, density, view distance), the best offer so far.
        let mut best: BTreeMap<(i32, i32), (f32, f32, f32)> = BTreeMap::new();
        for r in g.regions.iter() {
            let x1 = r.origin[0] + r.width as f32 * r.cell;
            let y1 = r.origin[1] + r.height as f32 * r.cell;
            let i0 = ((r.origin[0] - origin[0]) / CONC_CELL_M).floor() as i32;
            let j0 = ((r.origin[1] - origin[1]) / CONC_CELL_M).floor() as i32;
            let i1 = ((x1 - origin[0]) / CONC_CELL_M).ceil() as i32;
            let j1 = ((y1 - origin[1]) / CONC_CELL_M).ceil() as i32;
            for j in j0..j1 {
                for i in i0..i1 {
                    let cx = origin[0] + (i as f32 + 0.5) * CONC_CELL_M;
                    let cy = origin[1] + (j as f32 + 0.5) * CONC_CELL_M;
                    let Some((l, w)) = g.sample(&r, cx, cy) else { continue };
                    let o = offer(l, w);
                    if o.0 <= 0.0 || o.1 <= 0.0 {
                        continue;
                    }
                    match best.get(&(i, j)) {
                        Some(b) if b.0 * b.1 >= o.0 * o.1 => {}
                        _ => {
                            best.insert((i, j), o);
                        }
                    }
                }
            }
        }
        let tc = CONC_TILE_CELLS as i32;
        let mut tiles: BTreeMap<(i32, i32), Vec<ConcCell>> = BTreeMap::new();
        for (&(i, j), &(h, d, vd)) in &best {
            let cx = origin[0] + (i as f32 + 0.5) * CONC_CELL_M;
            let cy = origin[1] + (j as f32 + 0.5) * CONC_CELL_M;
            let Some(z) = ground_at(s, cx, cy) else {
                report.no_ground += 1;
                continue;
            };
            let tile = tiles
                .entry((j.div_euclid(tc), i.div_euclid(tc)))
                .or_insert_with(|| vec![ConcCell::default(); (tc * tc) as usize]);
            tile[(j.rem_euclid(tc) * tc + i.rem_euclid(tc)) as usize] = ConcCell {
                ground_z: z,
                height_cm: (h * 100.0).round().clamp(0.0, 255.0) as u8,
                density: (d * 255.0).round().clamp(0.0, 255.0) as u8,
                view_distance_m: vd.round().clamp(0.0, 255.0) as u8,
                flags: CELL_PRESENT,
            };
            report.cells += 1;
        }
        data.grid = ConcGrid {
            origin,
            cell: CONC_CELL_M,
            tile_cells: CONC_TILE_CELLS,
            cells: report.cells as u32,
            reserved: [0; 3],
        };
        data.tiles = tiles.into_iter().collect();
    }
    if data.tiles.is_empty() && !data.volumes.is_empty() {
        data.grid = ConcGrid { cell: CONC_CELL_M, tile_cells: CONC_TILE_CELLS, ..ConcGrid::default() };
    }
    report.tiles = data.tiles.len() as u32;
    report.bytes = data.encode().len() as u64;
    (data, report)
}

/// A synthetic meadow (tests, benchmarks): 64 m of gently sloping terrain, tall grass (0.75 m) on the west half in
/// a 2 m raster, sparse short grass (0.25 m) on the east half in a 4 m raster with one bare raster cell, one opaque
/// bush and one see-through foliage clump. Not in the golden corpus.
pub fn meadow() -> causeway_format::Scene {
    use causeway_format::conc::{COVER_NONE, CoverRegion, FoliageRec, GroundCoverInput, cover_cell};
    let mut b = crate::corpus::SceneBuilder::new("meadow");
    b.add_heightfield([-32.0, -32.0], 65, 65, 1.0, |x, _| 0.02 * x);
    let mut cells: Vec<u16> = vec![cover_cell(0, 255); 15 * 30];
    let east_first = cells.len() as u32;
    let mut east = vec![cover_cell(1, 255); 8 * 15];
    east[0] = cover_cell(COVER_NONE, 0);
    cells.append(&mut east);
    b.scene.ground_cover = GroundCoverInput {
        layers: vec![
            CoverLayer { height: 0.75, density: 1.0, view_distance: 55.0, reserved: 0 },
            CoverLayer { height: 0.25, density: 0.6, view_distance: 40.0, reserved: 0 },
        ],
        regions: vec![
            CoverRegion { origin: [-30.0, -30.0], cell: 2.0, width: 15, height: 30, cell_first: 0, reserved: [0; 2] },
            CoverRegion {
                origin: [0.0, -30.0],
                cell: 4.0,
                width: 8,
                height: 15,
                cell_first: east_first,
                reserved: [0; 2],
            },
        ],
        cells,
        volumes: vec![
            FoliageRec {
                base: [10.0, 10.0, 0.2],
                radius: 1.2,
                height: 1.6,
                density: 0.0,
                flags: causeway_format::conc::FOLIAGE_OPAQUE,
                reserved: 0,
            },
            FoliageRec { base: [-10.0, 12.0, -0.2], radius: 2.0, height: 2.5, density: 0.9, flags: 0, reserved: 0 },
        ],
    };
    b.scene
}
