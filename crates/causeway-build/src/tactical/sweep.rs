//! The bake's visibility sweep (docs/explanation/techniques.md 3.10.2): from one observer, the line of sight to every
//! target within range, at three eye heights at once.
//!
//! Targets are binned by direction onto the rays to a square ring of `8 R` cells around the observer (no
//! trigonometry: the ray to ring cell (i, j) is the vector (i, j)). Each ray is marched once through the
//! visibility field's 0.6 m columns ([`causeway_runtime::tact::vfield::Dda`]); every active interval of a crossed
//! column blocks the range of slopes (dz / plan distance) it subtends from each eye over the column's distance
//! range: a *shadow*, kept as disjoint slope segments tagged static, one part, or several parts. A column's lowest
//! static interval (the ground) blocks every slope below its top, so terrain builds one horizon segment; once every
//! eye's horizon is above the steepest remaining target on the ray, the march stops. A target is evaluated when the
//! march reaches its exact stretch (3 m for cluster pairs, 1.5 m for exposure points): its slope against the shadow
//! (the shared ray, close to its own direction), then an exact march of the stretch along its true direction
//! through the 0.2 m sub-cells, where the occluders that matter for a target in cover (the wall it stands behind)
//! are. A target blocked only by one destructible part (intact state) is reported with that part: destroying it
//! opens the line.
//!
//! Deterministic: `f64` with `+ - * /` and `sqrt` only, fixed orders.

use causeway_format::common::NONE_U16;
use causeway_format::tact::VisIval;
use causeway_runtime::tact::vfield::Dda;

use super::field::{Field, SUB};

/// The exact final stretch before each target, metres.
pub const EXACT: f64 = 3.0;
/// Space left free in front of a target, metres (it stands there).
const TARGET_GAP: f64 = 0.3;

/// What blocks a slope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// Nothing: visible.
    Clear,
    /// One destructible part's solid only.
    Part(u16),
    /// Static solid or several parts.
    Solid,
}

const MULTI: u32 = u32::MAX;
const STATIC: u32 = u32::MAX - 1;

/// Blocked slope segments, disjoint and sorted, tagged [`STATIC`], [`MULTI`] or a part.
#[derive(Clone, Debug, Default)]
struct Shadow {
    seg: Vec<(f64, f64, u32)>,
    tmp: Vec<(f64, f64, u32)>,
}

impl Shadow {
    fn clear(&mut self) {
        self.seg.clear();
    }

    /// The upper end of the segment that starts below every slope (the ground horizon), if solid.
    #[inline]
    fn horizon(&self) -> f64 {
        match self.seg.first() {
            Some(&(lo, hi, t)) if lo == f64::NEG_INFINITY && t == STATIC => hi,
            _ => f64::NEG_INFINITY,
        }
    }

    fn add(&mut self, lo: f64, hi: f64, tag: u32) {
        if hi < lo {
            return;
        }
        // Fast path: inside the static ground segment.
        if let Some(&(l0, h0, t0)) = self.seg.first()
            && t0 == STATIC
            && l0 <= lo
            && hi <= h0
        {
            return;
        }
        let mut out = std::mem::take(&mut self.tmp);
        out.clear();
        let mut cur = lo;
        let combine = |a: u32, b: u32| {
            if a == STATIC || b == STATIC {
                STATIC
            } else if a == b {
                a
            } else {
                MULTI
            }
        };
        for &(a, b, t) in &self.seg {
            if b < cur || a > hi {
                // Disjoint (before or after the new range's remaining part).
                if a > hi && cur <= hi {
                    out.push((cur, hi, tag));
                    cur = f64::INFINITY;
                }
                out.push((a, b, t));
                continue;
            }
            // Overlap: the new range's part before this segment, the overlap, this segment's rest.
            if cur < a {
                out.push((cur, a, tag));
            }
            if a < cur {
                out.push((a, cur, t));
            }
            let o_lo = a.max(cur);
            let o_hi = b.min(hi);
            out.push((o_lo, o_hi, combine(t, tag)));
            if b > hi {
                out.push((hi, b, t));
                cur = f64::INFINITY;
            } else {
                cur = b;
            }
        }
        if cur <= hi {
            out.push((cur, hi, tag));
        }
        // Merge touching segments of the same tag.
        self.seg.clear();
        for &s in &out {
            if s.1 < s.0 {
                continue;
            }
            match self.seg.last_mut() {
                Some(l) if l.2 == s.2 && l.1 >= s.0 => l.1 = l.1.max(s.1),
                _ => self.seg.push(s),
            }
        }
        self.tmp = out;
    }

    fn test(&self, s: f64) -> Block {
        let i = self.seg.partition_point(|x| x.0 <= s);
        match i.checked_sub(1).map(|j| self.seg[j]) {
            Some((_, b, t)) if s <= b => match t {
                STATIC | MULTI => Block::Solid,
                p => Block::Part(p as u16),
            },
            _ => Block::Clear,
        }
    }
}

/// A sweep target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// Position on the ground.
    pub pos: [f64; 3],
    /// Target heights above `pos` per check.
    pub heights: [f64; 3],
    /// Eye (posture index) for each check: cluster pairs use eye k against height k; point exposure uses the
    /// standing eye (0) against three body heights.
    pub eyes: [u8; 3],
    /// Length of the exact final stretch, metres (at most [`EXACT`]).
    pub exact: f64,
}

/// The result of one target: per check, what blocks it.
pub type Hit = [Block; 3];

/// Reusable buffers of a sweep.
#[derive(Debug, Default)]
pub struct Sweeper {
    bins: Vec<Vec<(f64, f64, u32)>>,
    suf: Vec<[f64; 3]>,
    shadow: [Shadow; 3],
    exact: Vec<(f64, f64, VisIval)>,
}

/// The ring index of a direction (dx, dy) on the square ring of radius `r` (cells (i, j) with max(|i|, |j|) = r,
/// counter-clockwise from (r, -r + 1)), and the ring cell.
fn ring_cell(dx: f64, dy: f64, r: i64) -> (usize, i64, i64) {
    let m = dx.abs().max(dy.abs());
    let (mut i, mut j) = ((dx * r as f64 / m).round() as i64, (dy * r as f64 / m).round() as i64);
    i = i.clamp(-r, r);
    j = j.clamp(-r, r);
    let idx = if i == r && j > -r {
        (j + r - 1) as usize // right side, going up: j = -r+1 ..= r
    } else if j == r && i < r {
        (2 * r + (r - 1 - i)) as usize // top side, going left: i = r-1 ..= -r
    } else if i == -r && j < r {
        (4 * r + (r - 1 - j)) as usize // left side, going down: j = r-1 ..= -r
    } else {
        (6 * r + (i + r - 1).max(0)) as usize // bottom side, going right: i = -r+1 ..= r (j = -r)
    };
    let idx = idx.min((8 * r - 1) as usize);
    (idx, i, j)
}

#[inline]
fn active(v: &VisIval, states: &[u8]) -> bool {
    if v.part == NONE_U16 { v.state == 0 } else { states.get(v.part as usize).copied().unwrap_or(0) == v.state }
}

#[inline]
fn tag(v: &VisIval) -> u32 {
    if v.part == NONE_U16 { STATIC } else { v.part as u32 }
}

impl Sweeper {
    /// Sweep from an observer standing at `obs` with absolute eye heights `eye` (metres) to `targets` (all within
    /// range), under part `states`. `ring` is the square ring's radius. Results in target order.
    #[allow(clippy::too_many_arguments)]
    pub fn sweep(
        &mut self,
        f: &Field,
        obs: [f64; 3],
        eye: [f64; 3],
        targets: &[Target],
        ring: i64,
        states: &[u8],
        out: &mut Vec<Hit>,
    ) {
        out.clear();
        out.resize(targets.len(), [Block::Clear; 3]);
        let nb = (8 * ring) as usize;
        if self.bins.len() != nb {
            self.bins = vec![Vec::new(); nb];
        }
        for b in &mut self.bins {
            b.clear();
        }
        for (k, t) in targets.iter().enumerate() {
            let (dx, dy) = (t.pos[0] - obs[0], t.pos[1] - obs[1]);
            let d = (dx * dx + dy * dy).sqrt();
            if d < 1e-3 {
                continue;
            }
            let (bin, _, _) = ring_cell(dx, dy, ring);
            self.bins[bin].push((d - t.exact.min(EXACT), d, k as u32));
        }
        let s = f.sub_m;
        let a = [(obs[0] - f.origin[0]) / s, (obs[1] - f.origin[1]) / s];
        let own = [a[0].floor() as i64, a[1].floor() as i64];
        let own_col = (own[0].div_euclid(SUB as i64), own[1].div_euclid(SUB as i64));
        let ez: [f64; 3] = [eye[0] - f.origin[2], eye[1] - f.origin[2], eye[2] - f.origin[2]];
        let ch = f.ch;
        // Rays in ring order: bin index -> ring cell.
        for bin in 0..nb {
            if self.bins[bin].is_empty() {
                continue;
            }
            let mut list = std::mem::take(&mut self.bins[bin]);
            list.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.2.cmp(&y.2)));
            // Per eye, the steepest check of the targets from each list position on: once every eye's ground
            // horizon is above it, nothing further on the ray can be seen.
            self.suf.clear();
            self.suf.resize(list.len() + 1, [f64::NEG_INFINITY; 3]);
            for i in (0..list.len()).rev() {
                let (_, d, k) = list[i];
                let t = &targets[k as usize];
                let mut m = self.suf[i + 1];
                for c in 0..3 {
                    let e = t.eyes[c].min(2) as usize;
                    m[e] = m[e].max((t.pos[2] + t.heights[c] - f.origin[2] - ez[e]) / d);
                }
                self.suf[i] = m;
            }
            let (ri, rj) = ring_xy(bin, ring);
            let norm = ((ri * ri + rj * rj) as f64).sqrt();
            let (ux, uy) = (ri as f64 / norm, rj as f64 / norm);
            let march = list.last().map_or(0.0, |x| x.0).max(0.0);
            for sh in &mut self.shadow {
                sh.clear();
                // Nothing steeper than 50:1 below the eye is a target: seeds the ground segment the fast path
                // tests against.
                sh.seg.push((f64::NEG_INFINITY, -50.0, STATIC));
            }
            let mut next = 0usize;
            if march > 0.0 {
                // The shared ray, column by column (0.6 m): every active interval of a crossed column blocks the
                // slopes it subtends over the column's distance range. The lowest interval of a column (the ground)
                // blocks everything below its top: rays under it are underground.
                let cs = s * SUB as f64;
                let ac = [a[0] / SUB as f64, a[1] / SUB as f64];
                let len_cols = march / cs;
                let bc = [ac[0] + ux * len_cols, ac[1] + uy * len_cols];
                for vis in Dda::new(ac, bc, 1.0) {
                    let c = (vis.gx, vis.gy);
                    let (e0, e1) = (vis.t0 * march, vis.t1 * march);
                    // Evaluate the targets whose exact stretch starts before this column.
                    while next < list.len() && list[next].0 <= e0 {
                        let (_, d, k) = list[next];
                        out[k as usize] = self.eval(f, obs, ez, &targets[k as usize], d, states);
                        next += 1;
                    }
                    if next >= list.len() || (0..3).all(|e| self.shadow[e].horizon() >= self.suf[next][e]) {
                        break;
                    }
                    if c == own_col {
                        continue;
                    }
                    let d0 = e0.max(0.1);
                    let d1 = e1.max(d0);
                    let mut first = true;
                    for v in f.column(c.0, c.1) {
                        if !active(v, states) {
                            continue;
                        }
                        let (lo, hi) = (v.lo as f64 * ch, v.hi as f64 * ch);
                        let t = tag(v);
                        let ground = first && t == STATIC;
                        first = false;
                        for (e, sh) in self.shadow.iter_mut().enumerate() {
                            let (l, h) = (lo - ez[e], hi - ez[e]);
                            let smax = if h > 0.0 { h / d0 } else { h / d1 };
                            if smax <= sh.horizon() {
                                continue;
                            }
                            let smin = if ground && l < 0.0 {
                                f64::NEG_INFINITY
                            } else if l > 0.0 {
                                l / d1
                            } else {
                                l / d0
                            };
                            sh.add(smin, smax, t);
                        }
                    }
                }
            }
            while next < list.len() {
                let (_, d, k) = list[next];
                out[k as usize] = self.eval(f, obs, ez, &targets[k as usize], d, states);
                next += 1;
            }
            list.clear();
            self.bins[bin] = list;
        }
    }

    /// One target: the shadow's verdict, then the exact last stretch along its true direction.
    fn eval(&mut self, f: &Field, obs: [f64; 3], ez: [f64; 3], t: &Target, d: f64, states: &[u8]) -> Hit {
        let s = f.sub_m;
        let mut hit = [Block::Clear; 3];
        let slopes: [f64; 3] = core::array::from_fn(|k| {
            let e = t.eyes[k].min(2) as usize;
            (t.pos[2] + t.heights[k] - f.origin[2] - ez[e]) / d
        });
        for k in 0..3 {
            hit[k] = self.shadow[t.eyes[k].min(2) as usize].test(slopes[k]);
        }
        if hit.iter().all(|h| *h == Block::Solid) {
            return hit;
        }
        // The exact stretch: from max(0, d - exact) to d - TARGET_GAP along the true direction.
        let (d0, d1) = ((d - t.exact.min(EXACT)).max(0.0), d - TARGET_GAP);
        if d1 <= d0 {
            return hit;
        }
        let (ux, uy) = ((t.pos[0] - obs[0]) / d, (t.pos[1] - obs[1]) / d);
        let a = [(obs[0] + ux * d0 - f.origin[0]) / s, (obs[1] + uy * d0 - f.origin[1]) / s];
        let b = [(obs[0] + ux * d1 - f.origin[0]) / s, (obs[1] + uy * d1 - f.origin[1]) / s];
        let own = [((obs[0] - f.origin[0]) / s).floor() as i64, ((obs[1] - f.origin[1]) / s).floor() as i64];
        self.exact.clear();
        let len = d1 - d0;
        // The heights the checks' rays span over the stretch: intervals outside cannot block.
        let (mut zl, mut zh) = (f64::INFINITY, f64::NEG_INFINITY);
        for (k, &sl) in slopes.iter().enumerate() {
            if hit[k] == Block::Solid {
                continue;
            }
            let e = ez[t.eyes[k].min(2) as usize];
            for z in [e + sl * d0, e + sl * d1] {
                zl = zl.min(z);
                zh = zh.max(z);
            }
        }
        for v in Dda::new(a, b, 1.0) {
            if [v.gx, v.gy] == own {
                continue;
            }
            let (cx, cy) = (v.gx.div_euclid(SUB as i64), v.gy.div_euclid(SUB as i64));
            let bit = 1u16 << (v.gy.rem_euclid(SUB as i64) * SUB as i64 + v.gx.rem_euclid(SUB as i64));
            let (e0, e1) = ((d0 + v.t0 * len).max(0.1), (d0 + v.t1 * len).max(0.1));
            for iv in f.column(cx, cy) {
                if iv.mask & bit != 0
                    && (iv.lo as f64) * f.ch <= zh
                    && (iv.hi as f64) * f.ch >= zl
                    && active(iv, states)
                {
                    self.exact.push((e0, e1, *iv));
                }
            }
        }
        let ch = f.ch;
        for k in 0..3 {
            if hit[k] == Block::Solid {
                continue;
            }
            let e = ez[t.eyes[k].min(2) as usize];
            let sl = slopes[k];
            for &(e0, e1, iv) in &self.exact {
                let (za, zb) = (e + sl * e0, e + sl * e1);
                let (zl, zh) = if za <= zb { (za, zb) } else { (zb, za) };
                if (iv.lo as f64) * ch <= zh && (iv.hi as f64) * ch >= zl {
                    hit[k] = match (hit[k], iv.part) {
                        (_, NONE_U16) => Block::Solid,
                        (Block::Clear, p) => Block::Part(p),
                        (Block::Part(q), p) if q == p => Block::Part(p),
                        _ => Block::Solid,
                    };
                    if hit[k] == Block::Solid {
                        break;
                    }
                }
            }
        }
        hit
    }
}

/// The ring cell of a bin (the inverse of [`ring_cell`]'s index).
fn ring_xy(idx: usize, r: i64) -> (i64, i64) {
    let i = idx as i64;
    if i < 2 * r {
        (r, -r + 1 + i)
    } else if i < 4 * r {
        (r - 1 - (i - 2 * r), r)
    } else if i < 6 * r {
        (-r, r - 1 - (i - 4 * r))
    } else {
        (-r + 1 + (i - 6 * r), -r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_round_trip() {
        for r in [1i64, 4, 47] {
            for idx in 0..(8 * r) as usize {
                let (i, j) = ring_xy(idx, r);
                assert_eq!(i.abs().max(j.abs()), r);
                assert_eq!(ring_cell(i as f64, j as f64, r).0, idx, "r {r} idx {idx} ({i}, {j})");
            }
        }
    }

    #[test]
    fn shadow_tags() {
        let mut s = Shadow::default();
        s.add(f64::NEG_INFINITY, -0.1, STATIC);
        s.add(0.1, 0.3, 7);
        assert_eq!(s.test(-0.5), Block::Solid);
        assert_eq!(s.test(0.0), Block::Clear);
        assert_eq!(s.test(0.2), Block::Part(7));
        s.add(0.25, 0.5, 9);
        assert_eq!(s.test(0.2), Block::Part(7));
        assert_eq!(s.test(0.27), Block::Solid);
        assert_eq!(s.test(0.4), Block::Part(9));
        s.add(-0.2, 0.05, STATIC);
        assert_eq!(s.test(0.0), Block::Solid);
        assert_eq!(s.horizon(), 0.05);
        assert_eq!(s.test(0.07), Block::Clear);
    }
}
