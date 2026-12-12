//! Rasterisation into the tile cache: the first stage of the ground pipeline (docs/explanation/techniques.md 3.2 step
//! 1, 3.4). The later stages ([`crate::pipeline`]) read only the cache tiles this writes.
//!
//! Per tile (with a border of `ceil(r / cs) + 3` cells), every solid triangle is clipped to each cell it covers;
//! the clipped polygon's height range becomes a span tagged with the destructible part and state that produced it.
//! Spans merge (Recast's rule: overlapping spans join; the top decides the area) only within one **source**: the
//! same part and state, static with static, water with water. Spans of different parts stay separate in a column
//! (since CW2), so a run-time rebuild that switches a part off removes exactly that part's solid and nothing
//! below or beside it; the pipeline merges the active spans of every source per column. Later-state spans (a
//! damaged wall, a ruin) are flagged inactive. Water surfaces are stored as marker spans
//! ([`AREA_WATER_SURFACE`]), never solid. Heightfield cells are solid from the bottom of the tile to the surface.

use causeway_format::common::{AgentClass, NONE_U16, NONE_U32};
use causeway_format::nav::{CacheSpan, CacheTile, CacheTileHeader, SPAN_INACTIVE, SpanPart};
use causeway_format::scene::{PieceKind, SceneView};

pub use causeway_format::nav::{AREA_GROUND, AREA_NULL, AREA_WALK_ONLY, AREA_WATER_BLOCKER, AREA_WATER_SURFACE};

/// The grid of one rasterisation group (the finest class's cell settings).
#[derive(Clone, Copy, Debug)]
pub struct Grid {
    /// Cell size, metres.
    pub cs: f32,
    /// Cell height, metres.
    pub ch: f32,
    /// World origin, metres.
    pub origin: [f32; 3],
    /// Tile size in cells.
    pub tile_cells: i32,
    /// Border cells around each tile.
    pub border: i32,
    /// Cosine of the maximum walkable slope.
    pub walk_cos: f32,
    /// Spans whose tops are within this many cells merge their areas.
    pub merge_cells: i32,
    /// Layer id written into the cache tiles.
    pub layer: u16,
}

impl Grid {
    /// The grid of a class.
    pub fn of(c: &AgentClass) -> Self {
        let cs = c.cell_mm as f32 / 1000.0;
        let ch = c.cell_h_mm as f32 / 1000.0;
        let border = c.radius_mm.div_ceil(c.cell_mm.max(1)) as i32 + 3;
        let slope = (c.slope_cdeg as f64 / 100.0).to_radians();
        Self {
            cs,
            ch,
            origin: c.origin_mm.map(|v| v as f32 / 1000.0),
            tile_cells: c.tile_cells as i32,
            border,
            walk_cos: det_cos(slope) as f32,
            merge_cells: ((c.step_mm / c.cell_h_mm.max(1)) as i32).max(1),
            layer: c.layer,
        }
    }
}

/// Cosine by its Taylor series in f64: only `+`, `*` and `/`, which IEEE 754 rounds the same everywhere, unlike
/// the C library's `cos` (x86_64 and i686 builds must bake identical bytes). Accurate to 1e-15 on [0, pi].
pub fn det_cos(x: f64) -> f64 {
    let x2 = x * x;
    let (mut term, mut sum) = (1.0f64, 1.0f64);
    for k in 1..=14 {
        term *= -x2 / ((2 * k - 1) as f64 * (2 * k) as f64);
        sum += term;
    }
    sum
}

/// A triangle ready to rasterise.
#[derive(Clone, Copy, Debug)]
pub struct Tri {
    /// Corners, world metres.
    pub v: [[f32; 3]; 3],
    /// Part index or [`NONE_U16`].
    pub part: u16,
    /// Part state.
    pub state: u8,
    /// Area id.
    pub area: u8,
    /// Solid from the tile bottom up (terrain).
    pub solid_below: bool,
    /// The piece it belongs to ([`NONE_U32`] for terrain and water): a piece's surfaces are filled per column.
    pub piece: u32,
    /// Facing: 1 up, -1 down, 0 vertical (sign of the normal's z).
    pub facing: i8,
}

/// Every rasterisable triangle of a scene, in a fixed order: pieces in file order, water surfaces, heightfields.
pub fn scene_tris(s: &SceneView<'_>, g: &Grid) -> Vec<Tri> {
    let mut out = Vec::new();
    let area_of = |v: &[[f32; 3]; 3], walk: u8| -> u8 {
        let e1 = [v[1][0] - v[0][0], v[1][1] - v[0][1], v[1][2] - v[0][2]];
        let e2 = [v[2][0] - v[0][0], v[2][1] - v[0][1], v[2][2] - v[0][2]];
        let n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len > 0.0 && n[2] / len >= g.walk_cos { walk } else { AREA_NULL }
    };
    let facing = |v: &[[f32; 3]; 3]| -> i8 {
        let nz = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1]) - (v[1][1] - v[0][1]) * (v[2][0] - v[0][0]);
        if nz > 0.0 {
            1
        } else if nz < 0.0 {
            -1
        } else {
            0
        }
    };
    for (pi, p) in s.pieces.iter().enumerate() {
        let Some(kind) = PieceKind::from_u8(p.kind) else { continue };
        let walk = match kind {
            PieceKind::Static | PieceKind::Destructible => AREA_GROUND,
            PieceKind::WalkOnly => AREA_WALK_ONLY,
            PieceKind::NoNav | PieceKind::Ladder => AREA_NULL,
            // Solid for boats only (round CW7): its own area id, never merged with other solids.
            PieceKind::WaterBlocker => AREA_WATER_BLOCKER,
        };
        let part = if p.part == NONE_U32 { NONE_U16 } else { p.part as u16 };
        for t in p.tri_first..p.tri_first + p.tri_count {
            let Some(t) = s.tris.get(t as usize) else { continue };
            let v = t.map(|i| s.verts.get(i as usize).unwrap_or([0.0; 3]));
            out.push(Tri {
                v,
                part,
                state: p.state,
                area: if walk == AREA_WATER_BLOCKER { walk } else { area_of(&v, walk) },
                solid_below: false,
                piece: pi as u32,
                facing: facing(&v),
            });
        }
    }
    for w in s.water.iter() {
        for t in w.tri_first..w.tri_first + w.tri_count {
            let Some(t) = s.tris.get(t as usize) else { continue };
            let v = t.map(|i| s.verts.get(i as usize).unwrap_or([0.0; 3]));
            out.push(Tri {
                v,
                part: NONE_U16,
                state: 0,
                area: AREA_WATER_SURFACE,
                solid_below: false,
                piece: NONE_U32,
                facing: 0,
            });
        }
    }
    for h in s.heightfields.iter() {
        for j in 0..h.height - 1 {
            for i in 0..h.width - 1 {
                let p = |a: u32, b: u32| {
                    s.hf_sample(&h, a, b).map(|z| [h.origin[0] + a as f32 * h.cell, h.origin[1] + b as f32 * h.cell, z])
                };
                let (Some(a), Some(b), Some(c), Some(d)) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)) else {
                    continue;
                };
                for v in [[a, b, c], [a, c, d]] {
                    out.push(Tri {
                        v,
                        part: NONE_U16,
                        state: 0,
                        area: area_of(&v, AREA_GROUND),
                        solid_below: true,
                        piece: NONE_U32,
                        facing: 1,
                    });
                }
            }
        }
    }
    out
}

/// Split a convex polygon by the line `coord[axis] = at` into the parts below and above.
fn divide(poly: &[[f32; 3]], at: f32, axis: usize, below: &mut Vec<[f32; 3]>, above: &mut Vec<[f32; 3]>) {
    below.clear();
    above.clear();
    let n = poly.len();
    for i in 0..n {
        let a = poly[(i + n - 1) % n];
        let b = poly[i];
        let da = at - a[axis];
        let db = at - b[axis];
        if (da >= 0.0) != (db >= 0.0) {
            let s = da / (da - db);
            let p = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s];
            below.push(p);
            above.push(p);
        }
        if db > 0.0 {
            below.push(b);
        } else if db < 0.0 {
            above.push(b);
        } else {
            below.push(b);
            above.push(b);
        }
    }
}

#[derive(Clone, Debug)]
struct RawSpan {
    smin: i32,
    smax: i32,
    area: u8,
    part: u16,
    state: u8,
    extra: Vec<(u16, u8)>,
}

/// The tile's cell window: first cell (x, y) including the border, and the window size.
pub fn tile_window(g: &Grid, tx: i32, ty: i32) -> (i32, i32, i32) {
    (tx * g.tile_cells - g.border, ty * g.tile_cells - g.border, g.tile_cells + 2 * g.border)
}

fn add_span(col: &mut Vec<RawSpan>, mut s: RawSpan, merge_cells: i32) {
    let mut i = 0;
    while i < col.len() {
        let c = &col[i];
        // One source per merged span: the same (part, state), water markers only with water markers, water
        // blockers only with water blockers (round CW7).
        let group = |a: u8| match a {
            AREA_WATER_SURFACE => 1,
            AREA_WATER_BLOCKER => 2,
            _ => 0,
        };
        let same_group = c.state == s.state && c.part == s.part && group(c.area) == group(s.area);
        if !same_group || c.smin > s.smax || c.smax < s.smin {
            i += 1;
            continue;
        }
        let c = col.remove(i);
        let top_from_c = c.smax > s.smax || (c.smax == s.smax && c.part < s.part);
        let (top, other) = if top_from_c { (&c, &s) } else { (&s, &c) };
        let area = if (c.smax - s.smax).abs() <= merge_cells { c.area.max(s.area) } else { top.area };
        let mut extra: Vec<(u16, u8)> = top.extra.iter().chain(&other.extra).copied().collect();
        extra.push((other.part, other.state));
        let (part, state) = (top.part, top.state);
        extra.retain(|&(p, st)| p != NONE_U16 && (p, st) != (part, state));
        extra.sort_unstable();
        extra.dedup();
        s = RawSpan { smin: c.smin.min(s.smin), smax: c.smax.max(s.smax), area, part, state, extra };
    }
    let at = col.iter().position(|c| (c.smin, c.smax, c.state) > (s.smin, s.smax, s.state)).unwrap_or(col.len());
    col.insert(at, s);
}

/// Fill one piece's surface spans per column (closed collision hulls are solid inside): a down-facing surface
/// opens the solid, the next up-facing surface above closes it with its own top and area; vertical surfaces and
/// unmatched surfaces stay as they are. Then add the spans to the columns.
fn flush_piece(pending: &mut Vec<(usize, RawSpan, i8)>, cols: &mut [Vec<RawSpan>], merge_cells: i32) {
    pending.sort_by_key(|(c, s, f)| (*c, s.smin, s.smax, *f));
    let mut k = 0;
    while k < pending.len() {
        let c = pending[k].0;
        let mut e = k;
        while e < pending.len() && pending[e].0 == c {
            e += 1;
        }
        let mut open: Option<RawSpan> = None;
        for (_, s, f) in pending[k..e].iter().cloned() {
            match (f, &mut open) {
                (-1, None) => open = Some(s),
                (1, Some(o)) => {
                    let filled = RawSpan { smin: o.smin.min(s.smin), smax: s.smax.max(o.smax), ..s };
                    open = None;
                    add_span(&mut cols[c], filled, merge_cells);
                }
                (-1, Some(o)) => {
                    // A second bottom before a top: the lower one stays a plain surface, the higher one opens.
                    let first = core::mem::replace(o, s);
                    add_span(&mut cols[c], first, merge_cells);
                }
                _ => add_span(&mut cols[c], s, merge_cells),
            }
        }
        if let Some(o) = open {
            add_span(&mut cols[c], o, merge_cells);
        }
        k = e;
    }
    pending.clear();
}

/// Rasterise the triangles `idx` of `tris` into one cache tile; `None` when the tile gets no span.
pub fn rasterise_tile(g: &Grid, tx: i32, ty: i32, tris: &[Tri], idx: &[u32]) -> Option<CacheTile> {
    if idx.is_empty() {
        return None;
    }
    let (cx0, cy0, n) = tile_window(g, tx, ty);
    let x0 = g.origin[0] + cx0 as f32 * g.cs;
    let y0 = g.origin[1] + cy0 as f32 * g.cs;
    let x1 = x0 + n as f32 * g.cs;
    let y1 = y0 + n as f32 * g.cs;
    // Tile floor: one cell below the lowest corner of any triangle it rasterises.
    let zmin = idx.iter().flat_map(|&i| tris[i as usize].v.iter().map(|v| v[2])).fold(f32::INFINITY, f32::min);
    let origin_z = ((zmin - g.origin[2]) / g.ch).floor() as i32 - 1;
    let oz = g.origin[2] + origin_z as f32 * g.ch;
    let mut cols: Vec<Vec<RawSpan>> = vec![Vec::new(); (n * n) as usize];
    let (mut row, mut rest, mut cell, mut rest2, mut tmp) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    // Surfaces of the current piece, per column: (column, span, facing); filled and added when the piece ends.
    let mut pending: Vec<(usize, RawSpan, i8)> = Vec::new();
    let mut cur_piece = NONE_U32;
    for &ti in idx {
        let t = &tris[ti as usize];
        if t.piece != cur_piece {
            flush_piece(&mut pending, &mut cols, g.merge_cells);
            cur_piece = t.piece;
        }
        let bx0 = t.v.iter().map(|v| v[0]).fold(f32::INFINITY, f32::min);
        let bx1 = t.v.iter().map(|v| v[0]).fold(f32::NEG_INFINITY, f32::max);
        let by0 = t.v.iter().map(|v| v[1]).fold(f32::INFINITY, f32::min);
        let by1 = t.v.iter().map(|v| v[1]).fold(f32::NEG_INFINITY, f32::max);
        if bx1 < x0 || bx0 > x1 || by1 < y0 || by0 > y1 {
            continue;
        }
        let ya = (((by0 - y0) / g.cs).floor() as i32).clamp(0, n - 1);
        let yb = (((by1 - y0) / g.cs).floor() as i32).clamp(0, n - 1);
        rest.clear();
        rest.extend_from_slice(&t.v);
        if by0 < y0 {
            // Drop the part before the window so it does not land in row 0.
            divide(&rest, y0, 1, &mut tmp, &mut row);
            core::mem::swap(&mut rest, &mut row);
        }
        for y in ya..=yb {
            let cy = y0 + (y + 1) as f32 * g.cs;
            divide(&rest, cy, 1, &mut row, &mut tmp);
            core::mem::swap(&mut rest, &mut tmp);
            if row.len() < 3 {
                continue;
            }
            let rx0 = row.iter().map(|v| v[0]).fold(f32::INFINITY, f32::min);
            let rx1 = row.iter().map(|v| v[0]).fold(f32::NEG_INFINITY, f32::max);
            let xa = (((rx0 - x0) / g.cs).floor() as i32).clamp(0, n - 1);
            let xb = (((rx1 - x0) / g.cs).floor() as i32).clamp(0, n - 1);
            rest2.clear();
            rest2.extend_from_slice(&row);
            if rx0 < x0 {
                divide(&rest2, x0, 0, &mut tmp, &mut cell);
                core::mem::swap(&mut rest2, &mut cell);
            }
            for x in xa..=xb {
                let cx = x0 + (x + 1) as f32 * g.cs;
                divide(&rest2, cx, 0, &mut cell, &mut tmp);
                core::mem::swap(&mut rest2, &mut tmp);
                if cell.len() < 3 {
                    continue;
                }
                let lo = cell.iter().map(|v| v[2]).fold(f32::INFINITY, f32::min);
                let hi = cell.iter().map(|v| v[2]).fold(f32::NEG_INFINITY, f32::max);
                let smin = if t.solid_below { 0 } else { ((lo - oz) / g.ch).floor() as i32 };
                let smax = (((hi - oz) / g.ch).ceil() as i32).max(smin + 1);
                let smin = smin.clamp(0, 0xFFFE);
                let smax = smax.clamp(smin + 1, 0xFFFF);
                let s = RawSpan { smin, smax, area: t.area, part: t.part, state: t.state, extra: Vec::new() };
                if t.piece == NONE_U32 {
                    add_span(&mut cols[(y * n + x) as usize], s, g.merge_cells);
                } else {
                    pending.push(((y * n + x) as usize, s, t.facing));
                }
            }
        }
    }
    flush_piece(&mut pending, &mut cols, g.merge_cells);
    let mut tile = CacheTile {
        header: CacheTileHeader {
            layer: g.layer,
            tx,
            ty,
            width: n as u16,
            height: n as u16,
            border: g.border as u16,
            origin_z,
            ..CacheTileHeader::default()
        },
        columns: Vec::with_capacity(cols.len() + 1),
        spans: Vec::new(),
        overflow: Vec::new(),
    };
    tile.columns.push(0);
    for col in &cols {
        for s in col {
            let si = tile.spans.len() as u32;
            for &(part, state) in &s.extra {
                tile.overflow.push(SpanPart { span: si, part, state, reserved: 0 });
            }
            let inactive = if s.state != 0 { SPAN_INACTIVE } else { 0 };
            tile.spans.push(CacheSpan {
                smin: s.smin as u16,
                smax: s.smax as u16,
                part: s.part,
                state: s.state,
                area: s.area | inactive,
            });
        }
        tile.columns.push(tile.spans.len() as u32);
    }
    (!tile.spans.is_empty()).then_some(tile)
}
