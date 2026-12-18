//! Off-mesh links (docs/explanation/techniques.md 3.2 step 6, 3.4).
//!
//! - **Authored** links from the scene's `LINK` records (ladders, jumps, drops, doors) go to foot classes, stored in
//!   the tile that holds their start `a`; ends in that tile's cells (they may lie outside it).
//! - **Breach** links: for each destructible part that is not a ruin, the bake places an inactive `Breach` link
//!   across the part's thin axis when both ends stand on the intact mesh (within a step of the part's base), the
//!   part's own footprint is not walkable while intact, and after destroying it (every non-ruin part at its last
//!   state: rubble shows) the ground from end to end is walkable. The part must be at least 1 m wide and wide
//!   enough for the class (2 r). `reference` is the part index; the link lives in the tile holding the part's
//!   centre. The planner may route through it when the agent can destroy the part; a rebuild after the part is
//!   destroyed makes it real ground.
//! - **Jump** links (round BOT-PERF-2): for a foot class with a jump, straight over a low obstacle from one walkable
//!   region of the tile to another ([`jumps`]); baked like authored links, so a rebuild keeps them.

use std::collections::BTreeMap;

use causeway_format::brch::BreachRecord;
use causeway_format::common::NONE_U16;
use causeway_format::nav::{LINK_BIDIR, LINK_INACTIVE, LinkKind, OffMeshLink};
use causeway_format::scene::{PieceKind, SceneView};

use crate::pipeline::compact::Compact;
use crate::pipeline::field::SpanField;
use crate::pipeline::params::ClassParams;

/// Global cell of a world coordinate along axis 0 / 1 (floor).
pub fn cell_of(p: &ClassParams, v: f32, axis: usize) -> i32 {
    ((v as f64 * 1000.0 - p.origin_mm[axis] as f64) / p.cell_mm as f64).floor() as i32
}

/// Nearest cell corner of a world coordinate along axis 0 / 1.
pub fn corner_of(p: &ClassParams, v: f32, axis: usize) -> i32 {
    ((v as f64 * 1000.0 - p.origin_mm[axis] as f64) / p.cell_mm as f64).round() as i32
}

/// Height in cell heights above the class origin (nearest).
pub fn height_of(p: &ClassParams, z: f32) -> i32 {
    ((z as f64 * 1000.0 - p.origin_mm[2] as f64) / p.cell_h_mm as f64).round() as i32
}

/// The tile holding a world point.
pub fn tile_of(p: &ClassParams, x: f32, y: f32) -> (i32, i32) {
    (cell_of(p, x, 0).div_euclid(p.tile), cell_of(p, y, 1).div_euclid(p.tile))
}

/// Whether a class uses an authored link kind.
pub fn class_uses(p: &ClassParams, kind: LinkKind) -> bool {
    p.foot && matches!(kind, LinkKind::Ladder | LinkKind::JumpUp | LinkKind::Drop | LinkKind::Door)
}

/// The tiles that hold authored links of a class.
pub fn authored_tiles(p: &ClassParams, s: &SceneView<'_>) -> Vec<(i32, i32)> {
    s.links
        .iter()
        .filter(|l| LinkKind::from_u8(l.kind).is_some_and(|k| class_uses(p, k)))
        .map(|l| tile_of(p, l.a[0], l.a[1]))
        .collect()
}

/// The authored links of tile (tx, ty), ends in tile cells relative to `origin_z`.
pub fn authored(p: &ClassParams, s: &SceneView<'_>, tx: i32, ty: i32, origin_z: i32) -> Vec<OffMeshLink> {
    let mut out = Vec::new();
    for l in s.links.iter() {
        let Some(kind) = LinkKind::from_u8(l.kind) else { continue };
        if !class_uses(p, kind) || tile_of(p, l.a[0], l.a[1]) != (tx, ty) {
            continue;
        }
        let end = |v: [f32; 3]| {
            [corner_of(p, v[0], 0) - tx * p.tile, corner_of(p, v[1], 1) - ty * p.tile, height_of(p, v[2]) - origin_z]
        };
        let radius = ((l.width as f64 * 500.0) / p.cell_mm as f64).round().clamp(1.0, 65535.0) as u16;
        out.push(OffMeshLink {
            a: end(l.a),
            b: end(l.b),
            radius,
            kind: kind as u8,
            flags: l.flags & LINK_BIDIR,
            reference: l.id,
        });
    }
    out
}

/// A destructible part that might open a passage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BreachCandidate {
    /// Part index.
    pub part: u16,
    /// Centre of the intact pieces' footprint, metres.
    pub center: [f32; 2],
    /// The thin axis (0 = x, 1 = y): the link crosses along it.
    pub axis: usize,
    /// Half the thickness along the thin axis, metres.
    pub half_thick: f32,
    /// Extent along the long axis, metres.
    pub long: f32,
    /// Bottom of the intact pieces, metres.
    pub zmin: f32,
}

impl BreachCandidate {
    /// As a `BRCH` record.
    pub fn to_record(&self) -> BreachRecord {
        BreachRecord {
            part: self.part as u32,
            axis: self.axis as u8,
            center: self.center,
            half_thick: self.half_thick,
            long: self.long,
            zmin: self.zmin,
            ..BreachRecord::default()
        }
    }

    /// From a `BRCH` record.
    pub fn from_record(r: &BreachRecord) -> Self {
        Self {
            part: r.part as u16,
            center: r.center,
            axis: r.axis as usize,
            half_thick: r.half_thick,
            long: r.long,
            zmin: r.zmin,
        }
    }
}

/// The breach candidates of a scene, in part order.
pub fn breach_candidates(s: &SceneView<'_>) -> Vec<BreachCandidate> {
    let g = &s.parts;
    let mut ruin = vec![false; g.parts.len()];
    for o in g.objects.iter() {
        if o.ruin_part != NONE_U16 {
            let r = (o.part_first + o.ruin_part as u32) as usize;
            if let Some(x) = ruin.get_mut(r) {
                *x = true;
            }
        }
    }
    let mut lo = vec![[f32::INFINITY; 3]; g.parts.len()];
    let mut hi = vec![[f32::NEG_INFINITY; 3]; g.parts.len()];
    for pc in s.pieces.iter() {
        if pc.kind != PieceKind::Destructible as u8 || pc.state != 0 || pc.part as usize >= g.parts.len() {
            continue;
        }
        let k = pc.part as usize;
        for t in pc.tri_first..pc.tri_first + pc.tri_count {
            let Some(t) = s.tris.get(t as usize) else { continue };
            for &vi in &t {
                let v = s.verts.get(vi as usize).unwrap_or([0.0; 3]);
                for a in 0..3 {
                    lo[k][a] = lo[k][a].min(v[a]);
                    hi[k][a] = hi[k][a].max(v[a]);
                }
            }
        }
    }
    let mut out = Vec::new();
    for k in 0..g.parts.len() {
        if ruin[k] || lo[k][0] > hi[k][0] {
            continue;
        }
        let (ex, ey) = (hi[k][0] - lo[k][0], hi[k][1] - lo[k][1]);
        let axis = if ex <= ey { 0 } else { 1 };
        out.push(BreachCandidate {
            part: k as u16,
            center: [(lo[k][0] + hi[k][0]) * 0.5, (lo[k][1] + hi[k][1]) * 0.5],
            axis,
            half_thick: ex.min(ey) * 0.5,
            long: ex.max(ey),
            zmin: lo[k][2],
        });
    }
    out
}

/// The part states that open every breach at once: each non-ruin part at its last state, ruins intact.
pub fn breach_states(s: &SceneView<'_>) -> Vec<u8> {
    let g = &s.parts;
    let mut st: Vec<u8> = g.parts.iter().map(|p| p.state_count.saturating_sub(1).min(255) as u8).collect();
    for o in g.objects.iter() {
        if o.ruin_part != NONE_U16
            && let Some(x) = st.get_mut((o.part_first + o.ruin_part as u32) as usize)
        {
            *x = 0;
        }
    }
    st
}

/// The breach links of one tile: `intact` and `open` are the tile's compact heightfields with the intact and the
/// breach states; `radius_mm` is the class radius.
pub fn breach(
    p: &ClassParams,
    radius_mm: u32,
    cands: &[BreachCandidate],
    intact: &Compact,
    open: &Compact,
) -> Vec<OffMeshLink> {
    let mut out = Vec::new();
    let (tx, ty) = (intact.tx, intact.ty);
    let fx0 = tx * p.tile - p.border;
    let fy0 = ty * p.tile - p.border;
    let cs_m = p.cell_mm as f32 / 1000.0;
    for c in cands {
        if tile_of(p, c.center[0], c.center[1]) != (tx, ty) {
            continue;
        }
        if (c.long * 1000.0) < (2 * radius_mm).max(1000) as f32 {
            continue;
        }
        let off = c.half_thick + radius_mm as f32 / 1000.0 + 2.0 * cs_m;
        let mut a = c.center;
        let mut b = c.center;
        a[c.axis] -= off;
        b[c.axis] += off;
        let fc = |v: [f32; 2]| (cell_of(p, v[0], 0) - fx0, cell_of(p, v[1], 1) - fy0);
        let base = |ch: &Compact| height_of(p, c.zmin) - ch.origin_z;
        let (zi, zo) = (base(intact), base(open));
        let tol = p.climb;
        let (ax, ay) = fc(a);
        let (bx, by) = fc(b);
        let (cx, cy) = fc(c.center);
        let (Some(ia), Some(ib)) = (intact.floor_near(ax, ay, zi, tol), intact.floor_near(bx, by, zi, tol)) else {
            continue;
        };
        if intact.floor_near(cx, cy, zi, tol).is_some() {
            continue;
        }
        // Walk a -> b through the opened field: every column has a floor within a step of the previous one.
        let (mut x, mut y) = (ax, ay);
        let mut z = match open.floor_near(ax, ay, zo, tol) {
            Some(i) => open.spans[i].y,
            None => continue,
        };
        let mut ok = true;
        while (x, y) != (bx, by) {
            if c.axis == 0 {
                x += (bx - x).signum();
            } else {
                y += (by - y).signum();
            }
            match open.floor_near(x, y, z, tol) {
                Some(i) => z = open.spans[i].y,
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            continue;
        }
        let end = |fx: i32, fy: i32, i: usize| [fx - p.border, fy - p.border, intact.spans[i].y];
        out.push(OffMeshLink {
            a: end(ax, ay, ia),
            b: end(bx, by, ib),
            radius: (c.long * 0.5 / cs_m).round().clamp(1.0, 65535.0) as u16,
            kind: LinkKind::Breach as u8,
            flags: LINK_BIDIR | LINK_INACTIVE,
            reference: c.part as u32,
        });
    }
    out
}

/// The thickest obstacle a jump link crosses, mm (a sandbag wall, a low wall, a crate).
pub const JUMP_MAX_THICK_MM: u32 = 1200;

/// A column and span of a tile's compact heightfield: (x, y, span).
type Cell = (i32, i32, usize);

/// Jump links over low obstacles (round BOT-PERF-2): for a foot class with a jump (`jump_mm` > 0), from the edge of
/// one walkable region of the tile window straight across (along x or y) to another region the tile's flood fill
/// does not join it to, when each column between holds a solid top the class can get over (its highest top no
/// higher above the take-off floor than the jump plus the class's step, no lower than a step below it, with crouch
/// clearance above it; one of them higher than a step: an obstacle, not a gap) and the landing is walkable within
/// that height of the take-off. The crossing spans at most the class's diameter plus [`JUMP_MAX_THICK_MM`]. One link
/// per pair of regions (the thinnest crossing, then the first in scan order), both ways, `JumpUp`, `reference`
/// `u32::MAX`; it lives in the tile holding its take-off. `ch` is the tile's compact heightfield and `f` the span
/// field it was built from (border included): the compact one keeps walkable floors only, the obstacle's top is
/// in the field.
pub fn jumps(
    p: &ClassParams,
    (jump_mm, radius_mm, step_mm): (u32, u32, u32),
    ch: &Compact,
    f: &SpanField,
) -> Vec<OffMeshLink> {
    use crate::pipeline::compact::{DX, DY};
    use causeway_format::nav::{AREA_NULL, AREA_WATER_SURFACE};
    if jump_mm == 0 || !p.foot || ch.n == 0 || f.n != ch.n {
        return Vec::new();
    }
    let clear = ((jump_mm + step_mm) / p.cell_h_mm) as i32;
    let pass_h = if p.crouch > 0 { p.crouch } else { p.stand };
    // the class's diameter (both sides' erosion) and the obstacle, plus a cell each side for rounding
    let reach = (2 * radius_mm + JUMP_MAX_THICK_MM).div_ceil(p.cell_mm) as i32 + 2;
    let walk = |i: usize| ch.spans[i].area != AREA_NULL;
    // regions: walkable spans joined through their connections
    let mut comp = vec![u32::MAX; ch.spans.len()];
    let mut next = 0u32;
    for s0 in 0..ch.spans.len() {
        if comp[s0] != u32::MAX || !walk(s0) {
            continue;
        }
        comp[s0] = next;
        let mut stack = vec![s0];
        while let Some(i) = stack.pop() {
            for d in 0..4 {
                if let Some(j) = ch.nei(i, d)
                    && walk(j)
                    && comp[j] == u32::MAX
                {
                    comp[j] = next;
                    stack.push(j);
                }
            }
        }
        next += 1;
    }
    // regions too small to keep (the mesh drops them: a wall's top, a post) neither take off nor land
    let mut size = vec![0i32; next as usize];
    for &c in comp.iter().filter(|&&c| c != u32::MAX) {
        size[c as usize] += 1;
    }
    let kept = |i: usize| comp[i] != u32::MAX && size[comp[i] as usize] >= p.min_region.max(1);
    // (region pair) -> (columns crossed, take-off column and span, landing column and span)
    let mut best: BTreeMap<(u32, u32), (i32, Cell, Cell)> = BTreeMap::new();
    let (lo, hi) = (p.border, ch.n - p.border);
    for y in lo..hi {
        for x in lo..hi {
            for i in ch.col(x, y) {
                if !kept(i) {
                    continue;
                }
                let z = ch.spans[i].y;
                for d in 0..4 {
                    if ch.nei(i, d).is_some_and(walk) {
                        continue; // not the region's edge this way
                    }
                    let mut obstacle = false;
                    for k in 1..=reach {
                        let (cx, cy) = (x + DX[d] * k, y + DY[d] * k);
                        if cx < 0 || cy < 0 || cx >= ch.n || cy >= ch.n {
                            break;
                        }
                        // a landing: walkable, in another region, within the jump's height of the take-off
                        if k >= 2
                            && let Some(j) = ch.col(cx, cy).filter(|&j| kept(j) && comp[j] != comp[i]).find(|&j| {
                                let dz = ch.spans[j].y - z;
                                dz <= clear && dz >= -clear
                            })
                            && obstacle
                        {
                            let key = (comp[i].min(comp[j]), comp[i].max(comp[j]));
                            let cand = (k, (x, y, i), (cx, cy, j));
                            if best.get(&key).is_none_or(|b| k < b.0) {
                                best.insert(key, cand);
                            }
                            break;
                        }
                        // else a column to get over: its highest solid top within the jump's reach, room above it
                        let col = f.column((cy * f.n + cx) as usize);
                        let solid = || col.iter().filter(|s| s.area != AREA_WATER_SURFACE);
                        let top = solid().map(|s| s.smax).filter(|&t| t - z <= clear).max();
                        let Some(top) = top.filter(|&t| t - z >= -p.climb) else { break };
                        if solid().any(|s| s.smax > top && s.smin < top + pass_h) {
                            break;
                        }
                        obstacle |= top - z > p.climb;
                    }
                }
            }
        }
    }
    let end = |(fx, fy, i): (i32, i32, usize)| [fx - p.border, fy - p.border, ch.spans[i].y];
    best.into_values()
        .map(|(_, a, b)| OffMeshLink {
            a: end(a),
            b: end(b),
            radius: 1,
            kind: LinkKind::JumpUp as u8,
            flags: LINK_BIDIR,
            reference: u32::MAX,
        })
        .collect()
}
