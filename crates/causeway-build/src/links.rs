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
use causeway_format::nav::{LINK_BIDIR, LINK_INACTIVE, LINK_REF_GENERATED, LinkKind, OffMeshLink};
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

/// The furthest a jump link drops from the obstacle's top to the landing, mm. BFBC2's soldier physics at hand
/// (`DefaultSoldierPhysics`: `JumpHeight` 0.95 m, `StepHeight` 0.3 m) gives no fall-damage height; 2 m is well
/// inside what a soldier drops off without harm and keeps a link from leaving a bot on a ledge it cannot leave.
pub const JUMP_MAX_DROP_MM: u32 = 2000;

/// A floor cell of a tile window: (x, y, floor height), window cells.
type Cell = (i32, i32, i32);

/// A crossing on offer: (one way only, columns crossed), start, end.
type Crossing = ((bool, i32), Cell, Cell);

/// Jump links over low obstacles (round BOT-PERF-2): for a foot class with a jump (`jump_mm` > 0, BFBC2's
/// `JumpHeight`), from the edge of one walkable region of the tile window straight across (along x or y) to another
/// region the tile's flood fill does not join it to, over columns that each hold a solid top (none lower than a step
/// below the lower floor: no gap; one higher than a step above it: a wall or a ledge) with a standing soldier's
/// height free above it. The crossing spans at most the class's diameter plus [`JUMP_MAX_THICK_MM`].
///
/// Each direction is judged on its own (review BP2 B1): going from floor `a` to floor `b`, the highest top is at
/// most the jump above `a` (BFBC2 has no vault: the jump alone clears it), `b` is at most the jump above `a`, and the
/// drop from the highest top to `b` is at most [`JUMP_MAX_DROP_MM`]. Both floors have standing room (one jumps from
/// standing). A crossing legal both ways is one `LINK_BIDIR` link; legal one way only, a one-way link from the
/// side it can be jumped from. One link per region pair and direction, the thinnest crossing first (a two-way
/// crossing before one-way ones), kind `JumpUp`, `reference` [`LINK_REF_GENERATED`]; it lives in the tile holding
/// its start. `ch` is the tile's compact heightfield and `f` the span field it was built from (border included):
/// the compact one keeps walkable floors only, the obstacle's top is in the field.
///
/// A crossing over the tile's edge lands in the border, where the compact field's floor is eroded from the window's
/// edge: there the landing is read from the span field, a floor the class's radius past the obstacle (or at the
/// window's last column; its end snaps onto the far tile's mesh when the link resolves). A one-way crossing is kept
/// by the tile holding its start, a two-way one by the tile on the low side of the edge (its landing past the high
/// edge). Such crossings are found while the obstacle ends inside the border.
pub fn jumps(
    p: &ClassParams,
    (jump_mm, radius_mm, step_mm): (u32, u32, u32),
    ch: &Compact,
    f: &SpanField,
) -> Vec<OffMeshLink> {
    use crate::pipeline::compact::{DX, DY};
    use causeway_format::nav::{AREA_NULL, AREA_WATER_SURFACE};
    let _ = step_mm; // the class's step is `p.climb`
    if jump_mm == 0 || !p.foot || ch.n == 0 || f.n != ch.n {
        return Vec::new();
    }
    // rounded up, as the class's step is (CW14): the field's tops are rounded up to the cell height
    let jump = jump_mm.div_ceil(p.cell_h_mm) as i32;
    let drop = (JUMP_MAX_DROP_MM / p.cell_h_mm) as i32;
    let stand = p.stand;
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
    // the window's outermost ring (or past it)
    let rim = |x: i32, y: i32| x <= 0 || y <= 0 || x >= ch.n - 1 || y >= ch.n - 1;
    // border landings (review BP3 NIT4): floors joined through their connections whatever erosion left of them
    // (it eats the window's edge), standing room and not steep; a stretch that reaches the window's outermost ring
    // goes on past it, else it is kept when it holds the smallest region (the far tile's own count, before its
    // erosion: a speck under it is dropped there)
    let mut wcomp = vec![u32::MAX; ch.spans.len()];
    let mut wide_ok: Vec<bool> = Vec::new();
    {
        let col_of: Vec<(i32, i32)> = {
            let mut v = vec![(0, 0); ch.spans.len()];
            for y in 0..ch.n {
                for x in 0..ch.n {
                    for i in ch.col(x, y) {
                        v[i] = (x, y);
                    }
                }
            }
            v
        };
        let floor = |i: usize| ch.spans[i].h >= stand && !crate::pipeline::compact::steep(p, ch, i);
        for s0 in 0..ch.spans.len() {
            if wcomp[s0] != u32::MAX || !floor(s0) {
                continue;
            }
            let id = wide_ok.len() as u32;
            wcomp[s0] = id;
            let (mut count, mut open) = (0i32, false);
            let mut stack = vec![s0];
            while let Some(i) = stack.pop() {
                count += 1;
                let (x, y) = col_of[i];
                open |= rim(x, y);
                for d in 0..4 {
                    if let Some(j) = ch.nei(i, d)
                        && wcomp[j] == u32::MAX
                        && floor(j)
                    {
                        wcomp[j] = id;
                        stack.push(j);
                    }
                }
            }
            wide_ok.push(open || count >= p.min_region.max(1));
        }
    }
    let wide = |i: usize| wcomp[i] != u32::MAX && wide_ok[wcomp[i] as usize];
    // one way legal from floor `za` to floor `zb` over tops up to `tmax`
    let legal = |za: i32, zb: i32, tmax: i32| tmax - za <= jump && zb - za <= jump && tmax - zb <= drop;
    // (from region, to region) -> the best crossing (two-way before one-way, then the shortest)
    // the region key of a landing in the border, by direction (no region of the window reaches it)
    const OUTSIDE: u32 = u32::MAX - 1;
    let mut best: BTreeMap<(u32, u32), Crossing> = BTreeMap::new();
    let (lo, hi) = (p.border, ch.n - p.border);
    let inside = |(fx, fy, _): Cell| (lo..hi).contains(&fx) && (lo..hi).contains(&fy);
    // a crossing over a tile edge is found from both tiles (review BP2 N1): a one-way link is kept only by the tile
    // holding its start, a two-way one only by the tile on the low side of the edge (its far end past the high edge)
    let ahead = |(fx, fy, _): Cell| fx >= hi || fy >= hi;
    let mut offer = |from: u32, to: u32, rank: (bool, i32), a: Cell, b: Cell| {
        let ours = if rank.0 { inside(a) } else { (inside(a) && (inside(b) || ahead(b))) || (inside(b) && ahead(a)) };
        if ours && best.get(&(from, to)).is_none_or(|o| rank < o.0) {
            best.insert((from, to), (rank, a, b));
        }
    };
    // a crossing from floor `a` (region `ra`) to floor `b` (region `rb`) over tops up to `tmax`, `k` columns long
    let mut cross = |ra: u32, rb: u32, a: Cell, b: Cell, tmax: i32, k: i32| {
        let (fwd, back) = (legal(a.2, b.2, tmax), legal(b.2, a.2, tmax));
        if fwd {
            offer(ra, rb, (!back, k), a, b);
        }
        if back {
            offer(rb, ra, (!fwd, k), b, a);
        }
    };
    for y in lo..hi {
        for x in lo..hi {
            for i in ch.col(x, y) {
                if !kept(i) || ch.spans[i].h < stand {
                    continue;
                }
                let z = ch.spans[i].y;
                for d in 0..4 {
                    if ch.nei(i, d).is_some_and(walk) {
                        continue; // not the region's edge this way
                    }
                    // the crossed columns' highest and lowest tops; in the border, the run of floor columns (count,
                    // height) past the obstacle
                    let (mut tmax, mut tmin) = (i32::MIN, i32::MAX);
                    let (mut run, mut run_z) = (0i32, i32::MIN);
                    for k in 1..=reach {
                        let (cx, cy) = (x + DX[d] * k, y + DY[d] * k);
                        if cx < 0 || cy < 0 || cx >= ch.n || cy >= ch.n {
                            break;
                        }
                        // a landing: walkable with standing room, in another region, over an obstacle
                        if k >= 2
                            && let Some(j) = ch.col(cx, cy).filter(|&j| kept(j) && comp[j] != comp[i]).find(|&j| {
                                let zb = ch.spans[j].y;
                                ch.spans[j].h >= stand && (legal(z, zb, tmax) || legal(zb, z, tmax))
                            })
                        {
                            let zb = ch.spans[j].y;
                            // no gap below the lower floor, and something to get over (or onto) above it
                            if tmin >= z.min(zb) - p.climb && tmax > z.min(zb) + p.climb {
                                cross(comp[i], comp[j], (x, y, z), (cx, cy, zb), tmax, k);
                            }
                            break;
                        }
                        // else a column to get over: its highest solid top within the jump's reach of the take-off
                        // (or the drop below it), standing room above it
                        let col = f.column((cy * f.n + cx) as usize);
                        let solid = || col.iter().filter(|s| s.area != AREA_WATER_SURFACE);
                        let top = solid().map(|s| s.smax).filter(|&t| t - z <= jump).max();
                        let Some(top) = top.filter(|&t| z - t <= drop) else { break };
                        if solid().any(|s| s.smax > top && s.smin < top + stand) {
                            break;
                        }
                        // a landing in the border: walkable floor columns, the class's radius past the obstacle,
                        // each a floor the compact heightfield keeps (no ledge, not steep, standing room; erosion
                        // aside: it eats the window's edge) on a stretch of floor the far tile keeps (review BP3
                        // NIT4: not a speck under the smallest region). The window's outermost ring is never one:
                        // every floor there reads as a ledge, so nothing says the far tile keeps it.
                        let floor = !rim(cx, cy)
                            && ch.col(cx, cy).any(|j| {
                                let s = &ch.spans[j];
                                s.y == top && s.h >= stand && !crate::pipeline::compact::steep(p, ch, j) && wide(j)
                            });
                        if !inside((cx, cy, 0)) && k >= 2 && tmax > top + p.climb && floor {
                            if run > 0 && (top - run_z).abs() <= p.climb {
                                run += 1;
                            } else {
                                (run, run_z) = (1, top);
                            }
                            let zb = top;
                            // or the window's last column short of its outermost ring (the floor goes on past it)
                            let last = k == reach || rim(cx + DX[d], cy + DY[d]);
                            if (run > p.radius || last)
                                && tmin >= z.min(zb) - p.climb
                                && tmax > z.min(zb) + p.climb
                                && (legal(z, zb, tmax) || legal(zb, z, tmax))
                            {
                                // the far tile's floor begins the class's radius past the obstacle: the end
                                // goes there, past the window when it ends first
                                let on = (p.radius + 1 - run).max(0);
                                let b = (cx + DX[d] * on, cy + DY[d] * on, zb);
                                cross(comp[i], OUTSIDE - d as u32, (x, y, z), b, tmax, k);
                                break;
                            }
                            continue;
                        }
                        run = 0;
                        tmax = tmax.max(top);
                        tmin = tmin.min(top);
                    }
                }
            }
        }
    }
    let end = |(fx, fy, fz): Cell| [fx - p.border, fy - p.border, fz];
    let mut out = Vec::new();
    let mut two_way_done = std::collections::BTreeSet::new();
    for (&(from, to), &((one_way, _), a, b)) in &best {
        // a two-way crossing: once per region pair, starting inside the tile
        if !one_way && !two_way_done.insert((from.min(to), from.max(to))) {
            continue;
        }
        let (a, b) = if inside(a) { (a, b) } else { (b, a) };
        out.push(OffMeshLink {
            a: end(a),
            b: end(b),
            radius: 1,
            kind: LinkKind::JumpUp as u8,
            flags: if one_way { 0 } else { LINK_BIDIR },
            reference: LINK_REF_GENERATED,
        });
    }
    out
}
