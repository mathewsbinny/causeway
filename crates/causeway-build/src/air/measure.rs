//! The measurement docs/explanation/techniques.md (3.7) asks for before any sparse voxel octree: how much flyable space
//! lies *under* solids, which the 2.5-D floor cannot represent (it always routes over them).
//!
//! From the finest ground rasterisation (0.2 m columns on BFBC2 levels; the scene rasterised again, or a
//! `.cwnav`'s tile cache, which since round CW5 holds only the tiles that can change): per column the
//! intact solid spans are merged and the free gaps between them measured. A column **overhangs** when a gap of at
//! least 2 m lies under a solid; it is a **passage** column when the gap fits the air class (its height plus twice
//! its vertical clearance). Columns are gathered into the class's field cells (a cell counts when at least half its
//! columns do); the passage cells are then eroded by the class's horizontal clearance radius: what is left is space
//! an aircraft of the class could actually fly through under something while keeping its clearances. Its
//! connected components (8-neighbour) are counted. The 2.5-D field loses a route only where such a component is the
//! sole way between two places below the ceiling; since the field's ceiling lies above every floor, the 2.5-D
//! planner always has the route over the top, so the cost is at most the climb over the overhang.

use std::collections::BTreeMap;

use causeway_format::nav::{AREA_WATER_SURFACE, CacheTile, NavView, SPAN_INACTIVE};
use causeway_format::scene::SceneView;
use causeway_format::{AgentClass, TileKey};

use super::AirParams;
use crate::bake::{ground_groups, par_map, tile_jobs};
use crate::raster::{Grid, rasterise_tile, scene_tris};

/// The overhang measurement of one air class over a `.cwnav`'s tile cache.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverhangReport {
    /// Cache columns inspected (tile interiors).
    pub columns: u64,
    /// Columns with solid ground or objects.
    pub solid_columns: u64,
    /// Columns with a free gap of at least 2 m under a solid.
    pub overhang_columns: u64,
    /// Columns whose gap fits the class (height + 2 x vertical clearance).
    pub passage_columns: u64,
    /// The gap the class needs, metres.
    pub need_m: f64,
    /// Field cells with any solid column.
    pub cells: u64,
    /// Field cells that overhang (half their columns or more).
    pub overhang_cells: u64,
    /// Field cells that are passages.
    pub passage_cells: u64,
    /// Passage cells left after erosion by the horizontal clearance radius.
    pub usable_cells: u64,
    /// Connected components of the usable cells.
    pub usable_components: u64,
    /// The largest component, cells.
    pub largest_component: u64,
}

impl OverhangReport {
    /// One line, `key=value` pairs.
    pub fn line(&self) -> String {
        format!(
            "columns={} solid_columns={} overhang_columns={} passage_columns={} need_m={:.1} cells={} \
             overhang_cells={} passage_cells={} usable_cells={} usable_components={} largest_component={}",
            self.columns,
            self.solid_columns,
            self.overhang_columns,
            self.passage_columns,
            self.need_m,
            self.cells,
            self.overhang_cells,
            self.passage_cells,
            self.usable_cells,
            self.usable_components,
            self.largest_component
        )
    }
}

/// Per field cell: (solid columns, overhang columns, passage columns).
type CellCounts = (u32, u32, u32);

/// Measure the overhangs of air class `air` against a `.cwnav`'s tile cache. Since round CW5 the cache holds only
/// the tiles that can change (those with destructible parts), so on such files this sees only those; measure a
/// whole level with [`measure_overhangs_scene`].
pub fn measure_overhangs(nav: &NavView<'_>, air: &AgentClass) -> OverhangReport {
    let mut r = OverhangReport::default();
    let Some(p) = AirParams::of(air) else { return r };
    let mut cells: BTreeMap<(i64, i64), CellCounts> = BTreeMap::new();
    let classes = nav.classes.to_vec();
    for rec in nav.cache.iter() {
        let Some(leader) = classes.iter().filter(|c| c.layer == rec.key.layer).min_by_key(|c| c.id) else { continue };
        let Some(Ok(t)) = nav.cache_tile(TileKey { layer: rec.key.layer, tx: rec.key.tx, ty: rec.key.ty }) else {
            continue;
        };
        add_tile(&mut r, &mut cells, leader, &t, air, &p);
    }
    finish(r, cells, air, &p)
}

/// Measure the overhangs of air class `air` over a whole scene: every tile of the finest ground rasterisation group
/// rasterised again exactly as the bake does (the same spans the tile cache held for every tile before round CW5),
/// `threads` at a time, and dropped once counted.
pub fn measure_overhangs_scene(scene: &SceneView<'_>, air: &AgentClass, threads: usize) -> OverhangReport {
    let mut r = OverhangReport::default();
    let Some(p) = AirParams::of(air) else { return r };
    let classes = scene.classes.to_vec();
    let Some((leader, _)) = ground_groups(&classes).into_iter().next() else { return r };
    let g = Grid::of(&leader);
    let tris = scene_tris(scene, &g);
    let jobs = tile_jobs(&g, &tris);
    let mut cells: BTreeMap<(i64, i64), CellCounts> = BTreeMap::new();
    for chunk in jobs.chunks(threads.max(1) * 4) {
        for t in
            par_map(chunk, threads, |((tx, ty), idx)| rasterise_tile(&g, *tx, *ty, &tris, idx)).into_iter().flatten()
        {
            add_tile(&mut r, &mut cells, &leader, &t, air, &p);
        }
    }
    finish(r, cells, air, &p)
}

/// Count one cache tile's interior columns into the report and the air class's field cells.
fn add_tile(
    r: &mut OverhangReport,
    cells: &mut BTreeMap<(i64, i64), CellCounts>,
    leader: &AgentClass,
    t: &CacheTile,
    air: &AgentClass,
    p: &AirParams,
) {
    let need_mm = air.height_mm as u64 + 2 * p.clear_v_mm as u64;
    r.need_m = need_mm as f64 / 1000.0;
    let air_cell = air.cell_mm as i64;
    let h = t.header;
    let (cs, ch) = (leader.cell_mm as i64, leader.cell_h_mm as u64);
    let n = leader.tile_cells as i64;
    let b = h.border as i64;
    let gap2 = 2000u64.div_ceil(ch.max(1));
    let gap_need = need_mm.div_ceil(ch.max(1));
    let mut local: BTreeMap<(i64, i64), CellCounts> = BTreeMap::new();
    let mut merged: Vec<(u64, u64)> = Vec::new();
    for y in b..b + n {
        for x in b..b + n {
            r.columns += 1;
            let c = (y * h.width as i64 + x) as usize;
            let (a, e) = (t.columns[c] as usize, t.columns[c + 1] as usize);
            merged.clear();
            for s in &t.spans[a..e] {
                if s.area & SPAN_INACTIVE != 0 || s.area & 0x7F == AREA_WATER_SURFACE {
                    continue;
                }
                let (lo, hi) = (s.smin as u64, s.smax as u64);
                match merged.last_mut() {
                    Some(m) if lo <= m.1 => m.1 = m.1.max(hi),
                    _ => merged.push((lo, hi)),
                }
            }
            if merged.is_empty() {
                continue;
            }
            r.solid_columns += 1;
            let best_gap = merged.windows(2).map(|w| w[1].0.saturating_sub(w[0].1)).max().unwrap_or(0);
            let wx = leader.origin_mm[0] as i64 + (h.tx as i64 * n + x - b) * cs;
            let wy = leader.origin_mm[1] as i64 + (h.ty as i64 * n + y - b) * cs;
            let key = (
                (wx - air.origin_mm[0] as i64).div_euclid(air_cell),
                (wy - air.origin_mm[1] as i64).div_euclid(air_cell),
            );
            let e = local.entry(key).or_default();
            e.0 += 1;
            if best_gap >= gap2 {
                r.overhang_columns += 1;
                e.1 += 1;
            }
            if best_gap >= gap_need {
                r.passage_columns += 1;
                e.2 += 1;
            }
        }
    }
    for (k, v) in local {
        let e = cells.entry(k).or_default();
        e.0 += v.0;
        e.1 += v.1;
        e.2 += v.2;
    }
}

/// Classify the field cells, erode the passages by the clearance radius and count the components.
fn finish(
    mut r: OverhangReport,
    cells: BTreeMap<(i64, i64), CellCounts>,
    air: &AgentClass,
    p: &AirParams,
) -> OverhangReport {
    let air_cell = air.cell_mm as i64;
    r.cells = cells.len() as u64;
    let mut passage: Vec<(i64, i64)> = Vec::new();
    for (&k, &(solid, over, pass)) in &cells {
        if 2 * over >= solid && over > 0 {
            r.overhang_cells += 1;
        }
        if 2 * pass >= solid && pass > 0 {
            r.passage_cells += 1;
            passage.push(k);
        }
    }
    if passage.is_empty() {
        return r;
    }
    // Erode by the clearance radius on a dense grid over the passage cells' bounds.
    let (x0, x1) = (passage.iter().map(|k| k.0).min().unwrap_or(0), passage.iter().map(|k| k.0).max().unwrap_or(0));
    let (y0, y1) = (passage.iter().map(|k| k.1).min().unwrap_or(0), passage.iter().map(|k| k.1).max().unwrap_or(0));
    let (w, hh) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
    let mut mask = vec![false; w * hh];
    for k in &passage {
        mask[(k.1 - y0) as usize * w + (k.0 - x0) as usize] = true;
    }
    let rc = (p.clear_r_mm as i64) / air_cell;
    let r2 = (p.clear_r_mm as i64 / air_cell.max(1)).pow(2);
    let mut usable = vec![false; w * hh];
    for y in 0..hh as i64 {
        for x in 0..w as i64 {
            if !mask[y as usize * w + x as usize] {
                continue;
            }
            let mut ok = true;
            'disc: for dy in -rc..=rc {
                for dx in -rc..=rc {
                    if dx * dx + dy * dy > r2 {
                        continue;
                    }
                    let (xx, yy) = (x + dx, y + dy);
                    if xx < 0 || yy < 0 || xx >= w as i64 || yy >= hh as i64 || !mask[yy as usize * w + xx as usize] {
                        ok = false;
                        break 'disc;
                    }
                }
            }
            usable[y as usize * w + x as usize] = ok;
        }
    }
    r.usable_cells = usable.iter().filter(|&&u| u).count() as u64;
    let mut seen = vec![false; w * hh];
    for start in 0..w * hh {
        if !usable[start] || seen[start] {
            continue;
        }
        r.usable_components += 1;
        let mut stack = vec![start];
        seen[start] = true;
        let mut size = 0u64;
        while let Some(i) = stack.pop() {
            size += 1;
            let (x, y) = ((i % w) as i64, (i / w) as i64);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let (xx, yy) = (x + dx, y + dy);
                    if xx < 0 || yy < 0 || xx >= w as i64 || yy >= hh as i64 {
                        continue;
                    }
                    let j = yy as usize * w + xx as usize;
                    if usable[j] && !seen[j] {
                        seen[j] = true;
                        stack.push(j);
                    }
                }
            }
        }
        r.largest_component = r.largest_component.max(size);
    }
    r
}
