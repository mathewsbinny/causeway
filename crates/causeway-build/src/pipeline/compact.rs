//! Walkable filters, the compact heightfield and erosion (docs/explanation/techniques.md 3.2 steps 2-3).
//!
//! Per column the active solid spans are merged (overlapping or touching spans join; the higher top decides the
//! area and the part, tops within a step keep the more walkable area). Each solid's top is a candidate floor up to
//! the next solid's bottom. Filters, Recast's rules: low-hanging obstacles within a step of a walkable floor become
//! walkable; ledges (a drop of more than a step to any neighbour) and steep spots (reachable neighbours spread more
//! than a step) are not; clearance gives the posture (stand / crouch / prone) or removes the floor; water deeper than
//! the class's wading depth removes it and shallower water marks it [`AREA_SHALLOW`]. The walkable floors become
//! the compact heightfield with 4-neighbour connections (step- and clearance-limited), then the class's gradient
//! slope check (coarse classes), then erosion by the class radius (Recast's chamfer distance, 2 per cell, 3
//! diagonal). Everything is integer arithmetic.

use causeway_format::nav::{AREA_NULL, AREA_SHALLOW, AREA_WATER_SURFACE, POLY_CROUCH, POLY_PRONE, POLY_STAND};

use super::field::SpanField;
use super::params::ClassParams;

/// "No neighbour" in [`CSpan::con`].
pub const NOT_CONNECTED: u32 = u32::MAX;
/// Grid offsets per direction: 0 = -x, 1 = +y, 2 = +x, 3 = -y (the `.cwnav` portal sides).
pub const DX: [i32; 4] = [-1, 0, 1, 0];
/// See [`DX`].
pub const DY: [i32; 4] = [0, 1, 0, -1];
const TOP: i32 = 1 << 24;

/// A walkable floor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CSpan {
    /// Floor height, cell heights above the field's `origin_z`.
    pub y: i32,
    /// Floor height in the rasterising class's cell heights above `origin_z * sub` (the climb test's height).
    pub yf: i32,
    /// Clearance above the floor, cell heights (capped).
    pub h: i32,
    /// Area id ([`AREA_NULL`] once filtered or eroded away).
    pub area: u8,
    /// Posture flag (`POLY_STAND` / `POLY_CROUCH` / `POLY_PRONE`).
    pub flags: u8,
    /// Part that carries the floor.
    pub part: u16,
    /// Neighbour span index per direction, or [`NOT_CONNECTED`].
    pub con: [u32; 4],
}

/// The compact heightfield of one tile window.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Compact {
    /// Columns per side, border included.
    pub n: i32,
    /// Border cells.
    pub border: i32,
    /// Tile column.
    pub tx: i32,
    /// Tile row.
    pub ty: i32,
    /// Z of height 0, in cell heights above the class origin.
    pub origin_z: i32,
    /// `n * n + 1` prefix indices into `spans`.
    pub cells: Vec<u32>,
    /// Floors.
    pub spans: Vec<CSpan>,
}

impl Compact {
    /// Span index range of column (x, y).
    pub fn col(&self, x: i32, y: i32) -> core::ops::Range<usize> {
        let c = (y * self.n + x) as usize;
        self.cells[c] as usize..self.cells[c + 1] as usize
    }

    /// The region key of a span: 0 = not walkable, else area | posture << 8 | part << 16.
    pub fn key(&self, i: usize) -> u32 {
        let s = &self.spans[i];
        if s.area == AREA_NULL { 0 } else { s.area as u32 | (s.flags as u32) << 8 | (s.part as u32) << 16 }
    }

    /// The neighbour of span `i` in direction `d`, if connected.
    pub fn nei(&self, i: usize, d: usize) -> Option<usize> {
        let c = self.spans[i].con[d];
        (c != NOT_CONNECTED).then_some(c as usize)
    }

    /// The walkable floor of column (x, y) nearest to height `z` within `tol` cell heights.
    pub fn floor_near(&self, x: i32, y: i32, z: i32, tol: i32) -> Option<usize> {
        if x < 0 || y < 0 || x >= self.n || y >= self.n {
            return None;
        }
        self.col(x, y)
            .filter(|&i| self.spans[i].area != AREA_NULL && (self.spans[i].y - z).abs() <= tol)
            .min_by_key(|&i| ((self.spans[i].y - z).abs(), i))
    }
}

#[derive(Clone, Copy, Debug)]
struct Solid {
    smin: i32,
    smax: i32,
    bot_f: i32,
    top_f: i32,
    area: u8,
    part: u16,
}

fn merge_column(p: &ClassParams, spans: &[super::field::FieldSpan], out: &mut Vec<Solid>, water: &mut Vec<i32>) {
    let mut v: Vec<Solid> = Vec::with_capacity(spans.len());
    for s in spans {
        if s.area == AREA_WATER_SURFACE {
            water.push(s.smax);
        } else {
            v.push(Solid { smin: s.smin, smax: s.smax, bot_f: s.bot_f, top_f: s.top_f, area: s.area, part: s.part });
        }
    }
    v.sort_unstable_by_key(|s| (s.smin, s.smax, s.part, s.area, s.top_f, s.bot_f));
    for s in v {
        if let Some(last) = out.last_mut()
            && s.smin <= last.smax
        {
            let (top_area, top_part) = match s.smax.cmp(&last.smax) {
                core::cmp::Ordering::Greater => (s.area, s.part),
                core::cmp::Ordering::Less => (last.area, last.part),
                core::cmp::Ordering::Equal => (s.area.max(last.area), s.part.min(last.part)),
            };
            last.area = if (s.top_f - last.top_f).abs() <= p.climb_f { s.area.max(last.area) } else { top_area };
            last.part = top_part;
            last.smax = last.smax.max(s.smax);
            last.top_f = last.top_f.max(s.top_f);
            last.bot_f = last.bot_f.min(s.bot_f);
            continue;
        }
        out.push(s);
    }
}

/// Filters, compact heightfield, slope check and erosion of one field.
pub fn build(p: &ClassParams, f: &SpanField) -> Compact {
    let n = f.n;
    let nn = (n * n) as usize;
    let min_h = p.min_height();
    // 1. Merged solids and water levels per column.
    let mut scols: Vec<u32> = Vec::with_capacity(nn + 1);
    let mut solids: Vec<Solid> = Vec::new();
    let mut wcols: Vec<u32> = Vec::with_capacity(nn + 1);
    let mut waters: Vec<i32> = Vec::new();
    scols.push(0);
    wcols.push(0);
    let mut col_buf = Vec::new();
    for c in 0..nn {
        col_buf.clear();
        merge_column(p, f.column(c), &mut col_buf, &mut waters);
        // 2. Low-hanging obstacles: a non-walkable top within a step above a walkable one becomes walkable.
        let mut prev: Option<(bool, u8, i32)> = None;
        for s in col_buf.iter_mut() {
            let walkable = s.area != AREA_NULL;
            if let Some((pw, pa, ptop)) = prev
                && !walkable
                && pw
                && (s.top_f - ptop).abs() <= p.climb_f
            {
                s.area = pa;
            }
            prev = Some((walkable, s.area, s.top_f));
        }
        solids.extend_from_slice(&col_buf);
        scols.push(solids.len() as u32);
        wcols.push(waters.len() as u32);
    }
    let scol = |x: i32, y: i32| -> &[Solid] {
        let c = (y * n + x) as usize;
        &solids[scols[c] as usize..scols[c + 1] as usize]
    };
    // 3. Ledges, steep spots, clearance, water: the floors that survive, per column.
    let mut cells: Vec<u32> = Vec::with_capacity(nn + 1);
    let mut spans: Vec<CSpan> = Vec::new();
    cells.push(0);
    for y in 0..n {
        for x in 0..n {
            let col = scol(x, y);
            let c = (y * n + x) as usize;
            let wat = &waters[wcols[c] as usize..wcols[c + 1] as usize];
            for (j, s) in col.iter().enumerate() {
                if s.area == AREA_NULL {
                    continue;
                }
                let bot = s.smax;
                let botf = s.top_f;
                let top = col.get(j + 1).map_or(TOP, |t| t.smin);
                let clear = top - bot;
                let flags = if clear >= p.stand {
                    POLY_STAND as u8
                } else if p.crouch > 0 && clear >= p.crouch {
                    POLY_CROUCH as u8
                } else if p.prone > 0 && clear >= p.prone {
                    POLY_PRONE as u8
                } else {
                    continue;
                };
                // Ledge and steepness (Recast's rcFilterLedgeSpans), on the fine heights. The water layer has no
                // ledges: its edge is the shore, eroded by the class radius.
                let mut minh = TOP;
                let (mut asmin, mut asmax) = (botf, botf);
                for d in 0..4 {
                    if p.water.is_some() {
                        break;
                    }
                    let (nx, ny) = (x + DX[d], y + DY[d]);
                    if nx < 0 || ny < 0 || nx >= n || ny >= n {
                        minh = minh.min(-p.climb_f - botf);
                        continue;
                    }
                    let ncol = scol(nx, ny);
                    let nbot = -p.climb;
                    let ntop = ncol.first().map_or(TOP, |t| t.smin);
                    if top.min(ntop) - bot.max(nbot) > min_h {
                        minh = minh.min(-p.climb_f - botf);
                    }
                    for (k, ns) in ncol.iter().enumerate() {
                        let nbot = ns.smax;
                        let ntop = ncol.get(k + 1).map_or(TOP, |t| t.smin);
                        if top.min(ntop) - bot.max(nbot) > min_h {
                            let dz = ns.top_f - botf;
                            minh = minh.min(dz);
                            if dz.abs() <= p.climb_f {
                                asmin = asmin.min(ns.top_f);
                                asmax = asmax.max(ns.top_f);
                            }
                        }
                    }
                }
                // The spread test is a slope proxy; classes with the gradient slope check use that instead (with a
                // one-cell step any slope would trip it).
                let steep = p.slope_tan_milli.is_none() && p.water.is_none() && asmax - asmin > p.climb_f;
                if minh < -p.climb_f || steep {
                    continue;
                }
                // Water depth: the highest surface in the open space above the floor.
                let mut area = s.area;
                if let Some(w) = wat.iter().copied().filter(|&w| w > bot && w <= top).max() {
                    let depth = w - bot;
                    if depth > p.wade {
                        continue;
                    }
                    area = AREA_SHALLOW;
                }
                spans.push(CSpan {
                    y: bot,
                    yf: botf,
                    h: clear.min(0xFFFF),
                    area,
                    flags,
                    part: s.part,
                    con: [NOT_CONNECTED; 4],
                });
            }
            cells.push(spans.len() as u32);
        }
    }
    let mut ch = Compact { n, border: f.border, tx: f.tx, ty: f.ty, origin_z: f.origin_z, cells, spans };
    // 4. Connections.
    for y in 0..n {
        for x in 0..n {
            for i in ch.col(x, y) {
                let s = ch.spans[i];
                for d in 0..4 {
                    let (nx, ny) = (x + DX[d], y + DY[d]);
                    if nx < 0 || ny < 0 || nx >= n || ny >= n {
                        continue;
                    }
                    for k in ch.col(nx, ny) {
                        let o = &ch.spans[k];
                        let bot = s.y.max(o.y);
                        let top = (s.y + s.h).min(o.y + o.h);
                        if top - bot >= min_h && (o.yf - s.yf).abs() <= p.climb_f {
                            ch.spans[i].con[d] = k as u32;
                            break;
                        }
                    }
                }
            }
        }
    }
    // 5. Slope on the heightfield gradient (classes reading a finer rasterisation).
    if p.slope_tan_milli.is_some() {
        let steep: Vec<usize> = (0..ch.spans.len()).filter(|&i| steep(p, &ch, i)).collect();
        for i in steep {
            ch.spans[i].area = AREA_NULL;
        }
    }
    erode(p, &mut ch);
    ch
}

/// Whether span `i` is too steep for the class on the heightfield gradient (classes reading a finer rasterisation;
/// false for the others). The connections it reads survive erosion, so the jump links ask it of eroded floors too.
pub fn steep(p: &ClassParams, ch: &Compact, i: usize) -> bool {
    let Some(tan) = p.slope_tan_milli else { return false };
    let s = ch.spans[i];
    for (dn, dp) in [(0usize, 2usize), (3, 1)] {
        let (a, b) = (ch.nei(i, dn), ch.nei(i, dp));
        let (dz, dist) = match (a, b) {
            (Some(a), Some(b)) => ((ch.spans[b].yf - ch.spans[a].yf).abs(), 2),
            (Some(o), None) | (None, Some(o)) => ((ch.spans[o].yf - s.yf).abs(), 1),
            (None, None) => continue,
        };
        if dz as i64 * p.fine_h_mm as i64 * 1000 > dist as i64 * p.cell_mm as i64 * tan {
            return true;
        }
    }
    false
}

/// Chamfer distance to the nearest non-walkable or unconnected edge, 2 per cell and 3 per diagonal; `boundary`
/// decides which spans start at 0.
pub fn chamfer(ch: &Compact, boundary: impl Fn(usize) -> bool) -> Vec<u16> {
    let n = ch.n;
    let mut dist = vec![u16::MAX; ch.spans.len()];
    for (i, d) in dist.iter_mut().enumerate() {
        if boundary(i) {
            *d = 0;
        }
    }
    let relax = |dist: &mut Vec<u16>, i: usize, d0: usize, d1: usize| {
        if let Some(a) = ch.nei(i, d0) {
            let nd = dist[a].saturating_add(2);
            if nd < dist[i] {
                dist[i] = nd;
            }
            if let Some(b) = ch.nei(a, d1) {
                let nd = dist[b].saturating_add(3);
                if nd < dist[i] {
                    dist[i] = nd;
                }
            }
        }
    };
    for y in 0..n {
        for x in 0..n {
            for i in ch.col(x, y) {
                relax(&mut dist, i, 0, 3);
                relax(&mut dist, i, 3, 2);
            }
        }
    }
    for y in (0..n).rev() {
        for x in (0..n).rev() {
            for i in ch.col(x, y) {
                relax(&mut dist, i, 2, 1);
                relax(&mut dist, i, 1, 0);
            }
        }
    }
    dist
}

fn erode(p: &ClassParams, ch: &mut Compact) {
    if p.erode_thr == 0 {
        return;
    }
    let dist = chamfer(ch, |i| {
        let s = &ch.spans[i];
        s.area == AREA_NULL || (0..4).any(|d| ch.nei(i, d).is_none_or(|k| ch.spans[k].area == AREA_NULL))
    });
    let thr = p.erode_thr;
    for (s, d) in ch.spans.iter_mut().zip(dist) {
        if d < thr {
            s.area = AREA_NULL;
        }
    }
}
