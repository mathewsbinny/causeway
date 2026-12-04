//! Span fields: the active solid spans (and water markers) of one tile window in one class's grid, read from the
//! tile cache. This is the pipeline's only input, so a bake and a run-time rebuild (round CW5) that read the same
//! cache tiles with the same part states produce the same tile.

use std::collections::BTreeMap;

use causeway_format::common::NONE_U16;
use causeway_format::nav::{AREA_NULL, AREA_WALK_ONLY, CacheTile};

use super::params::ClassParams;

/// A solid span (or a water marker) of a field column, in cell heights above the field's `origin_z`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FieldSpan {
    /// Bottom.
    pub smin: i32,
    /// Top.
    pub smax: i32,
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

fn block_area(p: &ClassParams, area: u8) -> u8 {
    if !p.foot && area == AREA_WALK_ONLY { AREA_NULL } else { area }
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
            if states.state(s.part) == s.state {
                let area = s.area & 0x7F;
                f.spans.push(FieldSpan {
                    smin: s.smin as i32,
                    smax: s.smax as i32,
                    area: block_area(p, area),
                    part: s.part,
                });
            }
        }
        f.cols.push(f.spans.len() as u32);
    }
    f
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
    let (fch, cch) = (fg.cell_h_mm as i64, p.cell_h_mm as i64);
    // Gather (bottom mm, top mm, area, part) per coarse column.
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
                        let lo = (h.origin_z as i64 + s.smin as i64) * fch;
                        let hi = (h.origin_z as i64 + s.smax as i64) * fch;
                        raw.push((lo, hi, block_area(p, s.area & 0x7F), s.part));
                    }
                }
            }
            cols.push(raw.len() as u32);
        }
    }
    let origin_z = raw.iter().map(|r| r.0.div_euclid(cch)).min().unwrap_or(0) as i32;
    let spans = raw
        .iter()
        .map(|&(lo, hi, area, part)| {
            let smin = (lo.div_euclid(cch) - origin_z as i64) as i32;
            // Tops round up, floors and water markers alike, so depths compare like with like.
            let smax = (-(-hi).div_euclid(cch) - origin_z as i64) as i32;
            FieldSpan { smin, smax: smax.max(smin + 1), area, part }
        })
        .collect();
    SpanField { n, border: p.border, tx, ty, origin_z, cols, spans }
}
