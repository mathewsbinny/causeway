//! Span fields: the active solid spans (and water markers) of one tile window in one class's grid, read from the
//! tile cache. This is the pipeline's only input, so a bake and a run-time rebuild (round CW5) that read the same
//! cache tiles with the same part states produce the same tile.

use std::collections::BTreeMap;

use causeway_format::common::NONE_U16;
use causeway_format::nav::{
    AREA_GROUND, AREA_NULL, AREA_SHALLOW, AREA_WALK_ONLY, AREA_WATER_BLOCKER, AREA_WATER_SURFACE, CacheTile,
};

use super::params::{ClassParams, WaterParams};

/// A solid span (or a water marker) of a field column, in cell heights above the field's `origin_z`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FieldSpan {
    /// Bottom.
    pub smin: i32,
    /// Top.
    pub smax: i32,
    /// Bottom in the rasterising class's cell heights above `origin_z * sub` (round CW7; `smin` for a class that
    /// rasterises itself).
    pub bot_f: i32,
    /// Top in the rasterising class's cell heights above `origin_z * sub` (round CW7): the climb test and the
    /// water layer use it, so a coarse class sees the fine heights (`smax` for a class that rasterises itself).
    pub top_f: i32,
    /// Area id (no inactive flag).
    pub area: u8,
    /// Destructible part, or `0xFFFF` for static.
    pub part: u16,
}

/// The spans of one tile window: `n x n` columns (tile plus border), row-major, x fastest.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SpanField {
    /// Columns per side, border included.
    pub n: i32,
    /// Border cells on each side.
    pub border: i32,
    /// Tile column.
    pub tx: i32,
    /// Tile row.
    pub ty: i32,
    /// Z of span height 0, in cell heights above the class origin.
    pub origin_z: i32,
    /// `n * n + 1` prefix indices into `spans`.
    pub cols: Vec<u32>,
    /// Spans, column by column (any order within a column).
    pub spans: Vec<FieldSpan>,
}

impl SpanField {
    /// The spans of column index `c`.
    pub fn column(&self, c: usize) -> &[FieldSpan] {
        &self.spans[self.cols[c] as usize..self.cols[c + 1] as usize]
    }
}

/// The current state of every destructible part (index = part index); parts past the end are intact.
#[derive(Clone, Copy, Debug, Default)]
pub struct PartStates<'a>(pub &'a [u8]);

impl PartStates<'_> {
    /// The state of a part (static geometry is always state 0).
    pub fn state(&self, part: u16) -> u8 {
        if part == NONE_U16 { 0 } else { self.0.get(part as usize).copied().unwrap_or(0) }
    }
}

/// The area a class reads a cache span as; `None`: the class ignores the span (water blockers for ground classes).
fn block_area(p: &ClassParams, area: u8) -> Option<u8> {
    if area == AREA_WATER_BLOCKER {
        return p.water.is_some().then_some(AREA_WATER_BLOCKER);
    }
    Some(if !p.foot && area == AREA_WALK_ONLY { AREA_NULL } else { area })
}

/// The field of a class that rasterises itself: one cache tile, same grid.
pub fn from_cache(p: &ClassParams, t: &CacheTile, states: PartStates<'_>) -> SpanField {
    let h = t.header;
    let n = h.width as i32;
    let mut f = SpanField {
        n,
        border: h.border as i32,
        tx: h.tx,
        ty: h.ty,
        origin_z: h.origin_z,
        cols: Vec::with_capacity(t.columns.len()),
        spans: Vec::with_capacity(t.spans.len()),
    };
    f.cols.push(0);
    for c in 0..(n * n) as usize {
        let (a, b) = (t.columns[c] as usize, t.columns[c + 1] as usize);
        for s in &t.spans[a..b] {
            if states.state(s.part) == s.state
                && let Some(area) = block_area(p, s.area & 0x7F)
            {
                let (smin, smax) = (s.smin as i32, s.smax as i32);
                f.spans.push(FieldSpan { smin, smax, bot_f: smin, top_f: smax, area, part: s.part });
            }
        }
        f.cols.push(f.spans.len() as u32);
    }
    f
}

/// A coarse field from spans in fine cell heights above the class origin (`raw`: bottom, top, area, part; `cols`:
/// prefix indices): heights re-quantised outward to the class's cells (bottoms down, tops up, so obstacles only
/// grow), based on the lowest bottom; the fine heights are kept beside them.
#[allow(clippy::too_many_arguments)]
fn quantise(
    p: &ClassParams,
    n: i32,
    border: i32,
    tx: i32,
    ty: i32,
    cols: Vec<u32>,
    raw: &[(i64, i64, u8, u16)],
) -> SpanField {
    let sub = p.sub.max(1) as i64;
    let origin_z = raw.iter().map(|r| r.0.div_euclid(sub)).min().unwrap_or(0);
    let base = origin_z * sub;
    let spans = raw
        .iter()
        .map(|&(lo, hi, area, part)| {
            let smin = (lo.div_euclid(sub) - origin_z) as i32;
            // Tops round up, floors and water markers alike, so depths compare like with like.
            let smax = (-(-hi).div_euclid(sub) - origin_z) as i32;
            FieldSpan {
                smin,
                smax: smax.max(smin + 1),
                bot_f: (lo - base) as i32,
                top_f: (hi - base) as i32,
                area,
                part,
            }
        })
        .collect();
    SpanField { n, border, tx, ty, origin_z: origin_z as i32, cols, spans }
}

/// The water layer of a boat class (round CW7, docs/explanation/techniques.md 3.6.2) from its span field: a column is
/// navigable when it has a water surface (the highest marker, `W`) and no solid crosses the waterline band
/// `(W - draft, W + above)` (terrain or a floor shallower than the draft, piles, hulls, a pier deck or a bridge lower
/// than the band, water blockers); a solid above the band (a bridge with clearance) does not matter. A navigable
/// column gets one floor at the surface, [`AREA_SHALLOW`] where the water is less than `shallow` deep, else
/// [`AREA_GROUND`]; the pipeline then erodes the floors by the class radius (the shore buffer) and builds polygons
/// as for any class. Everything is in fine cell heights, so the draft and the band are exact to the rasterisation.
pub fn water(w: &WaterParams, f: SpanField) -> SpanField {
    let nn = (f.n * f.n) as usize;
    let mut cols = Vec::with_capacity(nn + 1);
    let mut spans = Vec::new();
    cols.push(0);
    for c in 0..nn {
        let col = f.column(c);
        let surface = col
            .iter()
            .filter(|s| s.area == AREA_WATER_SURFACE)
            .max_by_key(|s| (s.top_f, s.smax))
            .map(|s| (s.top_f, s.smax));
        if let Some((wf, wc)) = surface {
            let (lo, hi) = (wf - w.draft_f, wf + w.above_f);
            let solids = col.iter().filter(|s| s.area != AREA_WATER_SURFACE);
            let blocked = solids.clone().any(|s| s.bot_f < hi && s.top_f > lo);
            if !blocked {
                let bottom = solids.filter(|s| s.top_f <= lo).map(|s| s.top_f).max();
                let shallow = bottom.is_some_and(|b| wf - b < w.shallow_f);
                spans.push(FieldSpan {
                    smin: wc - 1,
                    smax: wc,
                    bot_f: wf,
                    top_f: wf,
                    area: if shallow { AREA_SHALLOW } else { AREA_GROUND },
                    part: NONE_U16,
                });
            }
        }
        cols.push(spans.len() as u32);
    }
    SpanField { cols, spans, ..f }
}

/// How a coarser class reads a finer class's tile cache.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FineGrid {
    /// Fine cell size, mm.
    pub cell_mm: u32,
    /// Fine cell height, mm.
    pub cell_h_mm: u32,
    /// Fine tile size, cells.
    pub tile: i32,
}

/// The field of a coarser class (cell a whole multiple of the fine cell, same origin) built from the fine cache
/// tiles: each coarse column is the union of its `k x k` fine columns (the fine tiles' interiors), heights
/// re-quantised outward (bottoms down, tops up), so obstacles only grow. `fine` maps (tx, ty) to the cache tile.
pub fn downsample(
    p: &ClassParams,
    fg: FineGrid,
    fine: &BTreeMap<(i32, i32), &CacheTile>,
    tx: i32,
    ty: i32,
    states: PartStates<'_>,
) -> SpanField {
    let k = (p.cell_mm / fg.cell_mm.max(1)) as i32;
    let n = p.window();
    let (cx0, cy0) = (tx * p.tile - p.border, ty * p.tile - p.border);
    // Gather (bottom, top, area, part) per coarse column, in fine cell heights above the class origin.
    let mut cols: Vec<u32> = Vec::with_capacity((n * n) as usize + 1);
    let mut raw: Vec<(i64, i64, u8, u16)> = Vec::new();
    cols.push(0);
    for cy in 0..n {
        for cx in 0..n {
            for fy in 0..k {
                for fx in 0..k {
                    let gx = (cx0 + cx) * k + fx;
                    let gy = (cy0 + cy) * k + fy;
                    let (ftx, fty) = (gx.div_euclid(fg.tile), gy.div_euclid(fg.tile));
                    let Some(t) = fine.get(&(ftx, fty)) else { continue };
                    let h = t.header;
                    let fb = h.border as i32;
                    let lx = gx - ftx * fg.tile + fb;
                    let ly = gy - fty * fg.tile + fb;
                    let c = (ly * h.width as i32 + lx) as usize;
                    let (a, b) = (t.columns[c] as usize, t.columns[c + 1] as usize);
                    for s in &t.spans[a..b] {
                        if states.state(s.part) != s.state {
                            continue;
                        }
                        let Some(area) = block_area(p, s.area & 0x7F) else { continue };
                        let lo = h.origin_z as i64 + s.smin as i64;
                        let hi = h.origin_z as i64 + s.smax as i64;
                        raw.push((lo, hi, area, s.part));
                    }
                }
            }
            cols.push(raw.len() as u32);
        }
    }
    quantise(p, n, p.border, tx, ty, cols, &raw)
}

/// Whether a cache tile has a water surface marker.
pub fn has_water(t: &CacheTile) -> bool {
    t.spans.iter().any(|s| s.area & 0x7F == AREA_WATER_SURFACE)
}

/// Whether a cache tile has any span of a destructible part (any state).
pub fn has_parts(t: &CacheTile) -> bool {
    t.spans.iter().any(|s| s.part != NONE_U16)
}

/// The *coarse cache tile* of a coarser class's tile (round CW5): the window [`downsample`] reads, with every span
/// of every state (each keeps its part, state and inactive flag), exact duplicates in a column dropped (the compact
/// stage's column merge is idempotent on them), spans a class ignores left out. Since round CW7 the heights stay in
/// the rasterising class's cell heights (header `height_div` = the class's `sub`), relative to the lowest bottom of
/// any state, so the climb test and the water layer see the fine heights after a rebuild too. [`from_coarse_cache`]
/// with some part states gives exactly [`downsample`] with those states, so a coarse class rebuilds from its own
/// record and the fine tiles under it need not be stored. `None` if the window holds no span.
pub fn coarse_cache(
    p: &ClassParams,
    fg: FineGrid,
    fine: &BTreeMap<(i32, i32), &CacheTile>,
    tx: i32,
    ty: i32,
) -> Option<CacheTile> {
    use causeway_format::nav::{CacheSpan, CacheTileHeader};
    let k = (p.cell_mm / fg.cell_mm.max(1)) as i32;
    let n = p.window();
    let (cx0, cy0) = (tx * p.tile - p.border, ty * p.tile - p.border);
    // (bottom, top) in fine cell heights above the class origin, then part, state, area byte.
    let mut cols: Vec<u32> = Vec::with_capacity((n * n) as usize + 1);
    let mut raw: Vec<(i64, i64, u16, u8, u8)> = Vec::new();
    cols.push(0);
    for cy in 0..n {
        for cx in 0..n {
            let col_start = raw.len();
            for fy in 0..k {
                for fx in 0..k {
                    let gx = (cx0 + cx) * k + fx;
                    let gy = (cy0 + cy) * k + fy;
                    let (ftx, fty) = (gx.div_euclid(fg.tile), gy.div_euclid(fg.tile));
                    let Some(t) = fine.get(&(ftx, fty)) else { continue };
                    let h = t.header;
                    let fb = h.border as i32;
                    let lx = gx - ftx * fg.tile + fb;
                    let ly = gy - fty * fg.tile + fb;
                    let c = (ly * h.width as i32 + lx) as usize;
                    let (a, b) = (t.columns[c] as usize, t.columns[c + 1] as usize);
                    for s in &t.spans[a..b] {
                        if block_area(p, s.area & 0x7F).is_none() {
                            continue;
                        }
                        let lo = h.origin_z as i64 + s.smin as i64;
                        let hi = h.origin_z as i64 + s.smax as i64;
                        let e = (lo, hi, s.part, s.state, s.area);
                        if !raw[col_start..].contains(&e) {
                            raw.push(e);
                        }
                    }
                }
            }
            cols.push(raw.len() as u32);
        }
    }
    if raw.is_empty() {
        return None;
    }
    let origin_z = raw.iter().map(|r| r.0).min().unwrap_or(0);
    let spans = raw
        .iter()
        .map(|&(lo, hi, part, state, area)| CacheSpan {
            smin: (lo - origin_z).min(u16::MAX as i64 - 1) as u16,
            smax: (hi - origin_z).min(u16::MAX as i64) as u16,
            part,
            state,
            area,
        })
        .collect();
    Some(CacheTile {
        header: CacheTileHeader {
            layer: p.layer,
            height_div: if p.sub > 1 { p.sub as u16 } else { 0 },
            tx,
            ty,
            width: n as u16,
            height: n as u16,
            border: p.border as u16,
            origin_z: origin_z as i32,
            ..CacheTileHeader::default()
        },
        columns: cols,
        spans,
        overflow: Vec::new(),
    })
}

/// The field of a coarser class from its coarse cache tile ([`coarse_cache`]) under the given part states: the
/// active spans, re-quantised and based on the lowest active bottom exactly as [`downsample`] does. A record
/// without `height_div` (file 1.2, round CW5) holds coarse heights; its fine heights are taken as the coarse ones.
pub fn from_coarse_cache(p: &ClassParams, t: &CacheTile, states: PartStates<'_>) -> SpanField {
    let h = t.header;
    let n = h.width as i32;
    let mut cols: Vec<u32> = Vec::with_capacity(t.columns.len());
    let div = h.height_div.max(1) as i64;
    let scale = if div > 1 { 1 } else { p.sub.max(1) as i64 };
    let mut raw: Vec<(i64, i64, u8, u16)> = Vec::with_capacity(t.spans.len());
    cols.push(0);
    for c in 0..(n * n) as usize {
        let (a, b) = (t.columns[c] as usize, t.columns[c + 1] as usize);
        for s in &t.spans[a..b] {
            if states.state(s.part) == s.state
                && let Some(area) = block_area(p, s.area & 0x7F)
            {
                let lo = (h.origin_z as i64 + s.smin as i64) * scale;
                let hi = (h.origin_z as i64 + s.smax as i64) * scale;
                raw.push((lo, hi, area, s.part));
            }
        }
        cols.push(raw.len() as u32);
    }
    quantise(p, n, h.border as i32, h.tx, h.ty, cols, &raw)
}
