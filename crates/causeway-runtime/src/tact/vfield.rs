//! The visibility field at run time: exact line-of-sight rays through the part-tagged solid columns of `TACT`
//! (docs/explanation/techniques.md 3.10.2).
//!
//! The field is a grid of 0.6 m columns, each split into 3 x 3 sub-cells of the tactical class's 0.2 m cell; a
//! column holds solid intervals (bottom, top in the class's cell heights) with the mask of sub-cells that hold
//! them and the (part, state) that shows them. A ray walks the sub-cells it crosses in plan ([`Dda`], Amanatides
//! and Woo's traversal) and is blocked by the first active interval of a crossed sub-cell whose height range
//! meets the ray's height range inside that sub-cell: exact at the sub-cell resolution. Blocks of 32 x 32 columns
//! are decoded on demand and kept in a small least-recently-used cache (the field stays compressed in the file).
//!
//! Deterministic: `f64` with `+ - * /` only.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use causeway_format::common::NONE_U16;
use causeway_format::tact::{TactParams, VisBlock, VisIval, decode_block};
use causeway_format::tiles::TileSet;
use causeway_format::{TileKey, tact::TACT};

use crate::geom::P3;

/// A sub-cell visited by a ray: (x, y) in sub-cells, and the ray parameter range [t0, t1] inside it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Visit {
    /// Sub-cell column.
    pub gx: i64,
    /// Sub-cell row.
    pub gy: i64,
    /// Entry parameter (0 at the start).
    pub t0: f64,
    /// Exit parameter (1 at the end).
    pub t1: f64,
}

/// Grid traversal of a plan segment (Amanatides and Woo): every cell the segment crosses, in order, with the
/// parameter range inside it. Coordinates are in cells (cell (i, j) covers [i, i + 1) x [j, j + 1)).
#[derive(Clone, Debug)]
pub struct Dda {
    g: [i64; 2],
    step: [i64; 2],
    t_max: [f64; 2],
    t_delta: [f64; 2],
    t: f64,
    t_end: f64,
    done: bool,
}

impl Dda {
    /// Traverse from `a` to `b` (cell units), up to parameter `t_end` (1 = the whole segment).
    pub fn new(a: [f64; 2], b: [f64; 2], t_end: f64) -> Self {
        let mut g = [0i64; 2];
        let mut step = [0i64; 2];
        let mut t_max = [f64::INFINITY; 2];
        let mut t_delta = [f64::INFINITY; 2];
        for k in 0..2 {
            g[k] = a[k].floor() as i64;
            let d = b[k] - a[k];
            if d > 0.0 {
                step[k] = 1;
                t_delta[k] = 1.0 / d;
                t_max[k] = ((g[k] + 1) as f64 - a[k]) / d;
            } else if d < 0.0 {
                step[k] = -1;
                t_delta[k] = -1.0 / d;
                t_max[k] = (g[k] as f64 - a[k]) / d;
            }
        }
        Self { g, step, t_max, t_delta, t: 0.0, t_end, done: false }
    }
}

impl Iterator for Dda {
    type Item = Visit;
    fn next(&mut self) -> Option<Visit> {
        if self.done {
            return None;
        }
        let k = if self.t_max[0] <= self.t_max[1] { 0 } else { 1 };
        let t1 = self.t_max[k].min(self.t_end);
        let v = Visit { gx: self.g[0], gy: self.g[1], t0: self.t, t1 };
        if self.t_max[k] >= self.t_end {
            self.done = true;
        } else {
            self.g[k] += self.step[k];
            self.t = self.t_max[k];
            self.t_max[k] += self.t_delta[k];
        }
        Some(v)
    }
}

/// Whether an interval is solid under the given part states.
#[inline]
pub fn active(v: &VisIval, state_of: &dyn Fn(u16) -> u8) -> bool {
    if v.part == NONE_U16 { v.state == 0 } else { state_of(v.part) == v.state }
}

/// The visibility field of a `TACT` chunk with a decoded-block cache.
#[derive(Debug)]
pub struct VisField<'a> {
    params: TactParams,
    blocks: TileSet<'a>,
    lru: Mutex<Lru>,
}

/// A cached block with its last use (`None`: the block is absent).
type Cached = (u64, Option<Arc<VisBlock>>);

#[derive(Debug, Default)]
struct Lru {
    cap: usize,
    tick: u64,
    map: BTreeMap<(i32, i32), Cached>,
}

/// Decoded blocks kept by default (32 x 32 columns each, a few kilobytes).
pub const DEFAULT_CACHE_BLOCKS: usize = 256;

impl<'a> VisField<'a> {
    /// Over a `TACT` chunk's settings and blocks.
    pub fn new(params: TactParams, blocks: TileSet<'a>) -> Self {
        Self { params, blocks, lru: Mutex::new(Lru { cap: DEFAULT_CACHE_BLOCKS, ..Lru::default() }) }
    }

    /// Set the decoded-block cache size (at least 1).
    pub fn set_cache_blocks(&self, n: usize) {
        if let Ok(mut l) = self.lru.lock() {
            l.cap = n.max(1);
        }
    }

    /// Blocks in the decoded cache now.
    pub fn cached_blocks(&self) -> usize {
        self.lru.lock().map(|l| l.map.len()).unwrap_or(0)
    }

    /// The settings.
    pub fn params(&self) -> &TactParams {
        &self.params
    }

    /// The decoded block (bx, by), if the field has one.
    pub fn block(&self, bx: i32, by: i32) -> Option<Arc<VisBlock>> {
        let mut l = self.lru.lock().ok()?;
        l.tick += 1;
        let tick = l.tick;
        if let Some(e) = l.map.get_mut(&(bx, by)) {
            e.0 = tick;
            return e.1.clone();
        }
        let b = self
            .blocks
            .get(TileKey { layer: 0, tx: bx, ty: by })
            .and_then(|r| r.raw(TACT).ok().and_then(|raw| decode_block(&raw).ok()))
            .map(Arc::new);
        if l.map.len() >= l.cap {
            let oldest = l.map.iter().min_by_key(|(k, v)| (v.0, **k)).map(|(k, _)| *k);
            if let Some(k) = oldest {
                l.map.remove(&k);
            }
        }
        l.map.insert((bx, by), (tick, b.clone()));
        b
    }

    /// Sub-cell size, metres.
    pub fn sub_m(&self) -> f64 {
        self.params.cell_mm as f64 / 1000.0 / self.params.sub as f64
    }

    /// Line of sight between two points (Z up, metres) under the given part states: no active solid interval
    /// meets the segment (the first and last 5 cm excluded, so points on a surface count as seen).
    pub fn visible(&self, from: P3, to: P3, state_of: &dyn Fn(u16) -> u8) -> bool {
        self.first_hit(from, to, state_of).is_none()
    }

    /// Where a ray is first blocked: the parameter (0..1) and the blocking interval's part (`0xFFFF` static).
    pub fn first_hit(&self, from: P3, to: P3, state_of: &dyn Fn(u16) -> u8) -> Option<(f64, u16)> {
        let p = &self.params;
        let sub = p.sub as i64;
        let blk = p.block as i64;
        let s = self.sub_m();
        let ch = p.cell_h_mm as f64 / 1000.0;
        let o = [p.origin_mm[0] as f64 / 1000.0, p.origin_mm[1] as f64 / 1000.0, p.origin_mm[2] as f64 / 1000.0];
        let a = [(from[0] - o[0]) / s, (from[1] - o[1]) / s];
        let b = [(to[0] - o[0]) / s, (to[1] - o[1]) / s];
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        let eps = if len > 0.0 { (0.05 / len).min(0.5) } else { 0.5 };
        let mut cur: Option<((i32, i32), Arc<VisBlock>)> = None;
        for v in Dda::new(a, b, 1.0) {
            let (t0, t1) = (v.t0.max(eps), v.t1.min(1.0 - eps));
            if t1 < t0 {
                continue;
            }
            let (cx, cy) = (v.gx.div_euclid(sub), v.gy.div_euclid(sub));
            let bit = 1u16 << (v.gy.rem_euclid(sub) * sub + v.gx.rem_euclid(sub));
            let bk = (cx.div_euclid(blk) as i32, cy.div_euclid(blk) as i32);
            if cur.as_ref().is_none_or(|c| c.0 != bk) {
                match self.block(bk.0, bk.1) {
                    Some(b) => cur = Some((bk, b)),
                    None => {
                        cur = None;
                        continue;
                    }
                }
            }
            let Some((_, block)) = cur.as_ref() else { continue };
            let col = block.column(cx.rem_euclid(blk) as usize, cy.rem_euclid(blk) as usize);
            let (za, zb) = (from[2] + dz * t0 - o[2], from[2] + dz * t1 - o[2]);
            let (zlo, zhi) = if za <= zb { (za, zb) } else { (zb, za) };
            for iv in col {
                if iv.mask & bit == 0 || !active(iv, state_of) {
                    continue;
                }
                if (iv.lo as f64) * ch <= zhi && (iv.hi as f64) * ch >= zlo {
                    return Some((t0, iv.part));
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dda_visits_cells_in_order() {
        let v: Vec<(i64, i64)> = Dda::new([0.5, 0.5], [2.5, 1.5], 1.0).map(|v| (v.gx, v.gy)).collect();
        assert_eq!(v.first(), Some(&(0, 0)));
        assert_eq!(v.last(), Some(&(2, 1)));
        assert!(v.len() >= 3 && v.len() <= 4);
        let w: Vec<Visit> = Dda::new([1.5, 1.5], [1.5, -1.5], 1.0).collect();
        assert_eq!(w.iter().map(|v| v.gy).collect::<Vec<_>>(), vec![1, 0, -1, -2]);
        assert!((w[0].t1 - 1.0 / 6.0).abs() < 1e-12 && w[3].t1 == 1.0);
        let one: Vec<Visit> = Dda::new([0.2, 0.2], [0.2, 0.2], 1.0).collect();
        assert_eq!(one.len(), 1);
    }
}
