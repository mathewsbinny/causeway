//! The visibility field (docs/explanation/techniques.md 3.10.2): the tactical class's rasterised spans regrouped into
//! 0.6 m columns of 3 x 3 sub-cells, each column a short list of part-tagged solid intervals with the mask of
//! sub-cells that hold them. Spans of one source (part, state) in the nine sub-cells merge when they overlap and
//! their tops lie within 0.3 m (terrain on a slope, a wall's length), so a column holds a few intervals, and a ray
//! that crosses only some sub-cells is tested against those only (exact at 0.2 m in plan). Every state's spans are
//! kept (the run time picks the active ones); water markers are not solid.

use std::collections::BTreeMap;

use causeway_format::common::AgentClass;
use causeway_format::nav::{AREA_WATER_SURFACE, CacheTile};
use causeway_format::tact::{VisBlock, VisIval};

use crate::bake::par_map;

/// Sub-cells per column side.
pub const SUB: i32 = 3;
/// Columns per block side.
pub const BLOCK: i32 = 32;
/// Tops within this many cell heights merge (0.3 m at 0.1 m cells).
const MERGE_TOP: i32 = 3;

/// The decoded field of a bake, blocks on a dense grid.
#[derive(Clone, Debug, Default)]
pub struct Field {
    /// Lowest block column.
    pub bx0: i32,
    /// Lowest block row.
    pub by0: i32,
    /// Blocks per row.
    pub bw: i32,
    /// Block rows.
    pub bh: i32,
    /// Index into `blocks` per grid cell (`u32::MAX`: none).
    pub index: Vec<u32>,
    /// The blocks, sorted by (by, bx).
    pub blocks: Vec<VisBlock>,
    /// Sub-cell size, metres.
    pub sub_m: f64,
    /// Height unit, metres.
    pub ch: f64,
    /// Origin, metres.
    pub origin: [f64; 3],
}

impl Field {
    /// The intervals of column (cx, cy).
    #[inline]
    pub fn column(&self, cx: i64, cy: i64) -> &[VisIval] {
        let (bx, by) = (cx.div_euclid(BLOCK as i64) as i32 - self.bx0, cy.div_euclid(BLOCK as i64) as i32 - self.by0);
        if bx < 0 || by < 0 || bx >= self.bw || by >= self.bh {
            return &[];
        }
        let i = self.index[(by * self.bw + bx) as usize];
        if i == u32::MAX {
            return &[];
        }
        let b = &self.blocks[i as usize];
        b.column(cx.rem_euclid(BLOCK as i64) as usize, cy.rem_euclid(BLOCK as i64) as usize)
    }

    /// Heap bytes (approximate).
    pub fn heap_bytes(&self) -> usize {
        self.index.len() * 4
            + self.blocks.iter().map(|b| b.cols.len() * 4 + b.ivals.len() * size_of::<VisIval>()).sum::<usize>()
    }
}

/// One block's columns from the fine cache tiles.
fn build_block(class: &AgentClass, fine: &BTreeMap<(i32, i32), &CacheTile>, bx: i32, by: i32) -> Option<VisBlock> {
    let tile = class.tile_cells as i32;
    let n = BLOCK as usize;
    let mut cols = Vec::with_capacity(n * n + 1);
    let mut ivals: Vec<VisIval> = Vec::new();
    cols.push(0u32);
    let mut raw: Vec<(u16, u8, i32, i32, u16)> = Vec::new();
    for ly in 0..BLOCK {
        for lx in 0..BLOCK {
            let (cx, cy) = (bx * BLOCK + lx, by * BLOCK + ly);
            raw.clear();
            for sy in 0..SUB {
                for sx in 0..SUB {
                    let (gx, gy) = (cx * SUB + sx, cy * SUB + sy);
                    let (tx, ty) = (gx.div_euclid(tile), gy.div_euclid(tile));
                    let Some(t) = fine.get(&(tx, ty)) else { continue };
                    let h = t.header;
                    let b = h.border as i32;
                    let (x, y) = (gx - tx * tile + b, gy - ty * tile + b);
                    let c = (y * h.width as i32 + x) as usize;
                    let (a, e) = (t.columns[c] as usize, t.columns[c + 1] as usize);
                    let bit = 1u16 << (sy * SUB + sx);
                    for s in &t.spans[a..e] {
                        if s.area & 0x7F == AREA_WATER_SURFACE {
                            continue;
                        }
                        raw.push((s.part, s.state, h.origin_z + s.smax as i32, h.origin_z + s.smin as i32, bit));
                    }
                }
            }
            raw.sort_unstable();
            let start = ivals.len();
            for &(part, state, hi, lo, bit) in raw.iter() {
                let hit = ivals[start..].iter_mut().find(|v| {
                    v.part == part && v.state == state && (v.hi - hi).abs() <= MERGE_TOP && lo <= v.hi && v.lo <= hi
                });
                match hit {
                    Some(v) => {
                        v.lo = v.lo.min(lo);
                        v.hi = v.hi.max(hi);
                        v.mask |= bit;
                    }
                    None => ivals.push(VisIval { lo, hi, mask: bit, part, state }),
                }
            }
            ivals[start..].sort_unstable_by_key(|v| (v.lo, v.hi, v.part, v.state, v.mask));
            cols.push(ivals.len() as u32);
        }
    }
    (!ivals.is_empty()).then_some(VisBlock { bx, by, n: BLOCK as u16, cols, ivals })
}

/// The field of a bake from the tactical class's fine cache tiles (all of them, keyed by (tx, ty)).
pub fn build(class: &AgentClass, fine: &BTreeMap<(i32, i32), &CacheTile>, threads: usize) -> Field {
    let tile = class.tile_cells as i32;
    let span = SUB * BLOCK;
    let (mut x0, mut y0, mut x1, mut y1) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
    for &(tx, ty) in fine.keys() {
        x0 = x0.min((tx * tile).div_euclid(span));
        y0 = y0.min((ty * tile).div_euclid(span));
        x1 = x1.max(((tx + 1) * tile - 1).div_euclid(span));
        y1 = y1.max(((ty + 1) * tile - 1).div_euclid(span));
    }
    let sub_m = class.cell_mm as f64 / 1000.0;
    let field = Field {
        sub_m,
        ch: class.cell_h_mm as f64 / 1000.0,
        origin: class.origin_mm.map(|v| v as f64 / 1000.0),
        ..Field::default()
    };
    if x0 > x1 {
        return field;
    }
    let mut jobs = Vec::new();
    for by in y0..=y1 {
        for bx in x0..=x1 {
            // Only blocks over a rasterised tile.
            let (gx0, gy0) = (bx * span, by * span);
            let touches = (gy0.div_euclid(tile)..=(gy0 + span - 1).div_euclid(tile)).any(|ty| {
                (gx0.div_euclid(tile)..=(gx0 + span - 1).div_euclid(tile)).any(|tx| fine.contains_key(&(tx, ty)))
            });
            if touches {
                jobs.push((bx, by));
            }
        }
    }
    let blocks: Vec<VisBlock> =
        par_map(&jobs, threads, |&(bx, by)| build_block(class, fine, bx, by)).into_iter().flatten().collect();
    let (bw, bh) = (x1 - x0 + 1, y1 - y0 + 1);
    let mut index = vec![u32::MAX; (bw * bh) as usize];
    for (i, b) in blocks.iter().enumerate() {
        index[((b.by - y0) * bw + (b.bx - x0)) as usize] = i as u32;
    }
    Field { bx0: x0, by0: y0, bw, bh, index, blocks, ..field }
}
