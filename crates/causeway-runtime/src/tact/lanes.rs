//! Lanes and chokes (docs/explanation/techniques.md 3.10.1, round CW11).
//!
//! **Lanes**: k distinct corridors between two points for one class, by the penalty method over the HPA abstract
//! graph: find the cheapest abstract route, refine it to polygons and a straight path, then raise the cost of
//! every entrance it crosses (and, less, of the entrances within `spread_m` of it) and search again. A route is
//! kept when its overlap with every kept lane (the share of its length, away from both ends, within `near_m` of
//! a kept lane) stays at or below `overlap_max_pm` and its unpenalised cost within `stretch_max_pm` of the best.
//! The baker stores the lanes of every spawn group -> objective pair in `TACT`; the run time can compute new ones
//! after destruction with the same function.
//!
//! **Chokes**: narrow wall-to-wall portals of the navmesh (both portal ends on a boundary edge, and the mesh
//! absent 1.5 m and 3 m beyond each end, so a gap between two trees in a field is not one), plus door, ladder and
//! breach links: where a crowd must queue or spread over other lanes (round CW10's single-door jam).
//!
//! Deterministic: integer costs, (cost, vertex) ordered open lists, fixed iteration orders.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use causeway_format::common::NONE_U16;
use causeway_format::nav::LinkKind;
use causeway_format::tact::{CHOKE_BREACH, CHOKE_DOOR, CHOKE_LADDER, CHOKE_PORTAL};

use crate::cost::{AreaCosts, CostModel};
use crate::geom::{P3, dist, lerp, mm, seg_t_xy};
use crate::hpa::{side_gid, tile_key};
use crate::mesh::{ClassMesh, FWD, NONE};
use crate::query::{Candidate, NodePool, PolySearch, Pulled, Tiles, candidates, corridor, poly_rec, straight};
use crate::{AgentClassId, PolyRef, QueryError, Vec3, World, to32, to64};

/// Lane search settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneOptions {
    /// Lanes wanted.
    pub k: usize,
    /// Abstract searches at most.
    pub max_tries: usize,
    /// A route overlapping a kept lane by more than this (per mille of its length) is dropped.
    pub overlap_max_pm: u32,
    /// Routes costing more than this (per mille of the best) end the search.
    pub stretch_max_pm: u32,
    /// Overlap distance, metres (plan).
    pub near_m: f64,
    /// Length near both ends left out of the overlap, metres.
    pub end_skip_m: f64,
    /// Penalty per mille added to each entrance a route crosses.
    pub penalty_pm: u32,
    /// Penalty per mille added to entrances within `spread_m` of a route.
    pub spread_pm: u32,
    /// Spread distance, metres.
    pub spread_m: f64,
}

impl Default for LaneOptions {
    fn default() -> Self {
        Self {
            k: 4,
            max_tries: 10,
            overlap_max_pm: 500,
            stretch_max_pm: 2000,
            near_m: 12.0,
            end_skip_m: 40.0,
            penalty_pm: 1500,
            spread_pm: 750,
            spread_m: 20.0,
        }
    }
}

/// One lane.
#[derive(Clone, Debug, PartialEq)]
pub struct LanePath {
    /// Straight path: points and whether an off-mesh link starts there.
    pub points: Vec<(Vec3, bool)>,
    /// Polygon corridor.
    pub corridor: Vec<PolyRef>,
    /// Cost under the class's default costs (millimetre-equivalents).
    pub cost: u64,
    /// Straight-path length, metres.
    pub length: f64,
    /// Largest overlap with a better lane, per mille.
    pub overlap_pm: u32,
    /// Cost over the best lane's, per mille.
    pub stretch_pm: u32,
    /// Destructible parts carrying the corridor's floors, sorted.
    pub parts: Vec<u32>,
}

fn pick(w: &World<'_>, ci: usize, s: &[Candidate], g: &[Candidate]) -> Option<(Candidate, Candidate)> {
    let isl = &w.meshes[ci].island;
    let mut best: Option<(f64, Candidate, Candidate)> = None;
    for a in s {
        for b in g {
            if isl.get(a.gid as usize) == isl.get(b.gid as usize) {
                let d = a.d2 + b.d2;
                if best.is_none_or(|x| d < x.0) {
                    best = Some((d, *a, *b));
                }
            }
        }
    }
    best.map(|(_, a, b)| (a, b))
}

fn end_cost(w: &World<'_>, m: &ClassMesh<'_>, pool: &NodePool, costs: &AreaCosts, gid: u32, pos: P3) -> Option<u64> {
    let (q, _, _) = poly_rec(w, m, gid)?;
    let f = costs.poly(q.area, q.flags, q.part)?;
    Some(pool.g[gid as usize] + mm(dist(pool.pos[gid as usize], pos)) * f as u64 / 1000)
}

/// Sample a polyline every `step` metres: (point, arc length).
fn samples(pts: &[P3], step: f64) -> Vec<(P3, f64)> {
    let mut out = Vec::new();
    let mut s = 0.0;
    let mut next = 0.0;
    for w in pts.windows(2) {
        let l = dist(w[0], w[1]);
        while next <= s + l {
            let t = if l > 0.0 { (next - s) / l } else { 0.0 };
            out.push((lerp(w[0], w[1], t), next));
            next += step;
        }
        s += l;
    }
    out
}

fn near_polyline(p: P3, pts: &[P3], r: f64) -> bool {
    pts.windows(2).any(|w| {
        let t = seg_t_xy(p, w[0], w[1]);
        let c = lerp(w[0], w[1], t);
        let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
        dx * dx + dy * dy <= r * r && (p[2] - c[2]).abs() <= 4.0
    })
}

/// Overlap of `cand` with `kept`, per mille of `cand`'s samples away from the ends.
fn overlap_pm(cand: &[P3], kept: &[P3], o: &LaneOptions) -> u32 {
    let sm = samples(cand, 4.0);
    let total = sm.last().map_or(0.0, |s| s.1);
    let mid: Vec<P3> = sm.iter().filter(|s| s.1 >= o.end_skip_m && s.1 <= total - o.end_skip_m).map(|s| s.0).collect();
    if mid.is_empty() {
        return 1000;
    }
    let hit = mid.iter().filter(|&&p| near_polyline(p, kept, o.near_m)).count();
    (hit * 1000 / mid.len()) as u32
}

struct Refined {
    lane: LanePath,
    pts: Vec<P3>,
}

#[allow(clippy::too_many_arguments)]
fn refine(
    w: &World<'_>,
    ci: usize,
    pool: &mut NodePool,
    costs: &AreaCosts,
    start: (u32, P3),
    goal: (u32, P3),
    tiles: Option<&BTreeSet<(i32, i32)>>,
) -> Option<Refined> {
    let m = &w.meshes[ci];
    let allow = match tiles {
        Some(t) => {
            let mut a = vec![false; m.slots.len()];
            for k in t {
                if let Some(&si) = m.by_tile.get(k) {
                    a[si as usize] = true;
                }
            }
            Tiles::Set(a)
        }
        None => Tiles::All,
    };
    let mut s = PolySearch::new(pool, m, ci, start.0, start.1, Some(goal), allow, false, costs);
    let mut budget = u64::MAX;
    s.run(w, pool, costs, &mut budget);
    if !s.found {
        return None;
    }
    let cost = s.best.1;
    let corr = corridor(pool, goal.0);
    let mut points = vec![(to32(start.1), false)];
    let mut pts = vec![start.1];
    for p in straight(m, &corr, start.1, goal.1) {
        let (q, link) = match p {
            Pulled::Corner(q) | Pulled::LinkEnd(q, _) => (q, false),
            Pulled::LinkStart(q, _) => (q, true),
        };
        if pts.last().is_some_and(|l| dist(*l, q) < 1e-6) {
            if link && let Some(l) = points.last_mut() {
                l.1 = true;
            }
            continue;
        }
        points.push((to32(q), link));
        pts.push(q);
    }
    let length = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
    let mut parts: BTreeSet<u32> = BTreeSet::new();
    for st in &corr {
        if let Some((p, _, _)) = poly_rec(w, m, st.gid)
            && p.part != NONE_U16
        {
            parts.insert(p.part as u32);
        }
    }
    let corridor = corr.iter().map(|s| PolyRef { class: ci as u16, id: s.gid }).collect();
    Some(Refined {
        lane: LanePath {
            points,
            corridor,
            cost,
            length,
            overlap_pm: 0,
            stretch_pm: 1000,
            parts: parts.into_iter().collect(),
        },
        pts,
    })
}

/// Up to `o.k` distinct lanes from `from` to `to` for `class` (snapped as the planner snaps: 4 m in plan, 2 m in
/// height, the nearest pair on one island). Start and goal within one tile of each other give one lane.
pub fn lanes(
    w: &World<'_>,
    class: AgentClassId,
    from: Vec3,
    to: Vec3,
    o: &LaneOptions,
) -> Result<Vec<LanePath>, QueryError> {
    let ci = w.class_index(class)?;
    let m = &w.meshes[ci];
    let costs = AreaCosts::for_class(&m.class);
    let (mut cs, mut cg) = (Vec::new(), Vec::new());
    candidates(w, ci, to64(from), [4.0, 4.0, 2.0], &mut cs);
    candidates(w, ci, to64(to), [4.0, 4.0, 2.0], &mut cg);
    cs.truncate(16);
    cg.truncate(16);
    if cs.is_empty() || cg.is_empty() {
        return Err(QueryError::OffMesh);
    }
    let (a, b) = pick(w, ci, &cs, &cg).ok_or(QueryError::NoPath)?;
    let (start, goal) = ((a.gid, a.point), (b.gid, b.point));
    let mut pool = NodePool::default();
    let (ts, tg) = (tile_key(m, start.0), tile_key(m, goal.0));
    let far = (ts.0 - tg.0).abs() > 1 || (ts.1 - tg.1).abs() > 1;
    let Some(g) = w.hpa_of(ci).filter(|_| far) else {
        return refine(w, ci, &mut pool, &costs, start, goal, None).map(|r| vec![r.lane]).ok_or(QueryError::NoPath);
    };
    // The start's tile: costs to its abstract vertices; the goal's tile: costs from its vertices.
    let mut start_edges: Vec<(u32, u64)> = Vec::new();
    let mut goal_cost: BTreeMap<u32, u64> = BTreeMap::new();
    for (tile, gid, pos, rev) in [(ts, start.0, start.1, false), (tg, goal.0, goal.1, true)] {
        let si = m.by_tile[&tile];
        let mut s = PolySearch::new(&mut pool, m, ci, gid, pos, None, Tiles::One(si), rev, &costs);
        let mut budget = u64::MAX;
        s.run(w, &mut pool, &costs, &mut budget);
        for &v in g.tile_verts.get(&tile).map(Vec::as_slice).unwrap_or(&[]) {
            let e = &g.ents[(v / 2) as usize];
            if let Some(vg) = side_gid(m, e.side(v % 2))
                && pool.seen(vg)
                && let Some(c) = end_cost(w, m, &pool, &costs, vg, e.pos(v % 2))
            {
                if rev {
                    goal_cost.insert(v, c);
                } else {
                    start_edges.push((v, c));
                }
            }
        }
    }
    let nv = g.vertex_count();
    let mut pen = vec![0u32; g.ents.len()];
    let h_factor = costs.min_factor() as u64;
    let mut kept: Vec<Refined> = Vec::new();
    let mut best_cost: Option<u64> = None;
    let mut seen_routes: BTreeSet<Vec<u32>> = BTreeSet::new();
    const GOAL: u32 = u32::MAX;
    for _ in 0..o.max_tries {
        if kept.len() >= o.k {
            break;
        }
        // A* on the abstract graph with penalised costs; G is the virtual goal.
        let mut gc = vec![u64::MAX; nv];
        let mut parent = vec![NONE; nv];
        let mut open: BinaryHeap<Reverse<(u64, u64, u32)>> = BinaryHeap::new();
        let h = |v: u32| mm(dist(g.ents[(v / 2) as usize].pos(v % 2), goal.1)) * h_factor / 1000;
        let pf = |v: u32, c: u64| c * (1000 + pen[(v / 2) as usize] as u64) / 1000;
        for &(v, c) in &start_edges {
            let c = pf(v, c);
            if c < gc[v as usize] {
                gc[v as usize] = c;
                parent[v as usize] = NONE;
                open.push(Reverse((c + h(v), c, v)));
            }
        }
        let mut goal_g = u64::MAX;
        let mut goal_from = NONE;
        while let Some(Reverse((_, gv, v))) = open.pop() {
            if v == GOAL {
                break;
            }
            if gv != gc[v as usize] {
                continue;
            }
            if let Some(&c) = goal_cost.get(&v)
                && gv + c < goal_g
            {
                goal_g = gv + c;
                goal_from = v;
                open.push(Reverse((goal_g, goal_g, GOAL)));
            }
            let mut push = |u: u32, c: u64, open: &mut BinaryHeap<Reverse<(u64, u64, u32)>>| {
                let ng = gv + c;
                if ng < gc[u as usize] {
                    gc[u as usize] = ng;
                    parent[u as usize] = v;
                    open.push(Reverse((ng + h(u), ng, u)));
                }
            };
            if let Some(c) = g.crossing(w, v) {
                push(v ^ 1, c, &mut open);
            }
            for &(_, u, c) in g.adj(v) {
                push(u, pf(u, c as u64), &mut open);
            }
        }
        if goal_from == NONE {
            break;
        }
        let mut route = Vec::new();
        let mut at = goal_from;
        while at != NONE {
            route.push(at);
            at = parent[at as usize];
        }
        route.reverse();
        // Penalise what the route used, whatever happens to it.
        let mut bump: BTreeMap<usize, u32> = BTreeMap::new();
        for &v in &route {
            let e = (v / 2) as usize;
            *bump.entry(e).or_default() = o.penalty_pm;
            let p = g.ents[e].pos(v % 2);
            let t = g.ents[e].side(v % 2);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    for &u in g.tile_verts.get(&(t.0 + dx, t.1 + dy)).map(Vec::as_slice).unwrap_or(&[]) {
                        let q = g.ents[(u / 2) as usize].pos(u % 2);
                        let (ddx, ddy) = (p[0] - q[0], p[1] - q[1]);
                        if ddx * ddx + ddy * ddy <= o.spread_m * o.spread_m {
                            let x = bump.entry((u / 2) as usize).or_default();
                            *x = (*x).max(o.spread_pm);
                        }
                    }
                }
            }
        }
        for (e, b) in bump {
            pen[e] = pen[e].saturating_add(b);
        }
        let ents: Vec<u32> = route.iter().map(|v| v / 2).collect();
        if !seen_routes.insert(ents) {
            continue;
        }
        let mut tiles: BTreeSet<(i32, i32)> = [ts, tg].into_iter().collect();
        for &v in &route {
            let sd = g.ents[(v / 2) as usize].side(v % 2);
            tiles.insert((sd.0, sd.1));
        }
        let Some(mut r) = refine(w, ci, &mut pool, &costs, start, goal, Some(&tiles)) else { continue };
        let best = *best_cost.get_or_insert(r.lane.cost);
        r.lane.stretch_pm = (r.lane.cost.saturating_mul(1000) / best.max(1)).min(u32::MAX as u64) as u32;
        if r.lane.stretch_pm > o.stretch_max_pm {
            break;
        }
        let ov = kept.iter().map(|k| overlap_pm(&r.pts, &k.pts, o)).max().unwrap_or(0);
        if !kept.is_empty() && ov > o.overlap_max_pm {
            continue;
        }
        r.lane.overlap_pm = ov;
        kept.push(r);
    }
    if kept.is_empty() {
        return refine(w, ci, &mut pool, &costs, start, goal, None).map(|r| vec![r.lane]).ok_or(QueryError::NoPath);
    }
    Ok(kept.into_iter().map(|r| r.lane).collect())
}

/// A choke point found on a class's navmesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChokeInfo {
    /// Centre.
    pub pos: P3,
    /// Unit crossing direction in plan.
    pub dir: [f64; 2],
    /// Half the portal segment in plan (zero for links).
    pub half: [f64; 2],
    /// Free width, metres.
    pub width: f64,
    /// `CHOKE_*`.
    pub kind: u8,
    /// Floor part (portals) or breach part, `0xFFFF` none.
    pub part: u16,
    /// Link reference.
    pub reference: u32,
    /// The polygons on both sides (links: start and end).
    pub polys: [PolyRef; 2],
}

fn wall_segments(w: &World<'_>, m: &ClassMesh<'_>, si: u32) -> Vec<(P3, P3)> {
    let s = &m.slots[si as usize];
    let mut out = Vec::new();
    for gid in s.poly_base..s.poly_base + s.poly_count {
        let Some((poly, t, _)) = poly_rec(w, m, gid) else { continue };
        let g = m.poly_geo(&t, &poly);
        let (_, conns) = m.conns_of(gid);
        for e in 0..g.n {
            let (a, b) = (g.v[e], g.v[(e + 1) % g.n]);
            let mut cover: Vec<(f64, f64)> = conns
                .iter()
                .filter(|k| !k.is_link() && k.edge as usize == e)
                .map(|k| {
                    let (t0, t1) = (seg_t_xy(k.right, a, b), seg_t_xy(k.left, a, b));
                    (t0.min(t1), t0.max(t1))
                })
                .collect();
            cover.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.total_cmp(&y.1)));
            let mut from = 0.0f64;
            for (c0, c1) in cover {
                if c0 > from + 1e-6 {
                    out.push((lerp(a, b, from), lerp(a, b, c0)));
                }
                from = from.max(c1);
            }
            if from < 1.0 - 1e-6 {
                out.push((lerp(a, b, from), lerp(a, b, 1.0)));
            }
        }
    }
    out
}

fn on_wall(p: P3, segs: &[(P3, P3)]) -> bool {
    segs.iter().any(|&(a, b)| {
        let t = seg_t_xy(p, a, b);
        let c = lerp(a, b, t);
        let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
        dx * dx + dy * dy <= 0.06 * 0.06 && (p[2] - c[2]).abs() <= 1.0
    })
}

/// The chokes of a class's navmesh: wall-to-wall portals of at most `max_width` metres of free width (portal
/// length + 2 x the class radius) with no mesh 1.5 m and 3 m beyond both ends, merged when within 3 m of each
/// other (the narrowest kept), then every door, ladder and breach link. Sorted by tile (ty, tx), then in
/// discovery order.
pub fn chokes(w: &World<'_>, class: AgentClassId, max_width: f64) -> Result<Vec<ChokeInfo>, QueryError> {
    let ci = w.class_index(class)?;
    let m = &w.meshes[ci];
    let r = m.class.radius_mm as f64 / 1000.0;
    let mut keys: Vec<(i32, i32)> = m.by_tile.keys().copied().collect();
    keys.sort_by_key(|&(x, y)| (y, x));
    let mut walls: BTreeMap<(i32, i32), Vec<(P3, P3)>> = BTreeMap::new();
    let mut walls_of = |t: (i32, i32)| -> Vec<(P3, P3)> {
        walls
            .entry(t)
            .or_insert_with(|| m.by_tile.get(&t).map(|&si| wall_segments(w, m, si)).unwrap_or_default())
            .clone()
    };
    let mut cand = Vec::new();
    let mut buf = Vec::new();
    let off_mesh = |p: P3, buf: &mut Vec<Candidate>| {
        candidates(w, ci, p, [0.3, 0.3, 1.5], buf);
        buf.is_empty()
    };
    for &(tx, ty) in &keys {
        let si = m.by_tile[&(tx, ty)];
        let s = &m.slots[si as usize];
        let mut near: Vec<(P3, P3)> = Vec::new();
        for dy in -1..=1 {
            for dx in -1..=1 {
                near.extend(walls_of((tx + dx, ty + dy)));
            }
        }
        for gid in s.poly_base..s.poly_base + s.poly_count {
            let (_, conns) = m.conns_of(gid);
            for c in conns {
                // Each portal once: from its lower polygon id.
                if c.is_link() || c.dir & FWD == 0 || c.to <= gid {
                    continue;
                }
                let (pa, pb) = (c.right, c.left);
                let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
                let len = (dx * dx + dy * dy).sqrt();
                let width = len + 2.0 * r;
                if width > max_width || len < 1e-3 {
                    continue;
                }
                if !on_wall(pa, &near) || !on_wall(pb, &near) {
                    continue;
                }
                let (ux, uy) = (dx / len, dy / len);
                let beyond = |p: P3, sgn: f64, d: f64| [p[0] + sgn * ux * d, p[1] + sgn * uy * d, p[2]];
                if ![1.5, 3.0]
                    .iter()
                    .all(|&d| off_mesh(beyond(pa, -1.0, d), &mut buf) && off_mesh(beyond(pb, 1.0, d), &mut buf))
                {
                    continue;
                }
                let part = poly_rec(w, m, gid).map_or(NONE_U16, |(p, _, _)| p.part);
                cand.push(ChokeInfo {
                    pos: lerp(pa, pb, 0.5),
                    dir: [uy, -ux],
                    half: [dx / 2.0, dy / 2.0],
                    width,
                    kind: CHOKE_PORTAL,
                    part,
                    reference: 0,
                    polys: [PolyRef { class: ci as u16, id: gid }, PolyRef { class: ci as u16, id: c.to }],
                });
            }
        }
    }
    // Merge chokes within 3 m (union-find, the narrowest of each group kept, ties by order).
    let n = cand.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for i in 0..n {
        for j in i + 1..n {
            let (a, b) = (cand[i].pos, cand[j].pos);
            let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
            if dx * dx + dy * dy <= 9.0 && (a[2] - b[2]).abs() <= 1.5 {
                let (ra, rb) = (find(&mut parent, i), find(&mut parent, j));
                if ra != rb {
                    parent[ra.max(rb)] = ra.min(rb);
                }
            }
        }
    }
    let mut best: BTreeMap<usize, usize> = BTreeMap::new();
    for i in 0..n {
        let root = find(&mut parent, i);
        let e = best.entry(root).or_insert(i);
        if cand[i].width < cand[*e].width {
            *e = i;
        }
    }
    let mut out: Vec<ChokeInfo> = best.values().map(|&i| cand[i]).collect();
    // Links: doors, ladders and breaches (each once, from the slot that owns it).
    for &(tx, ty) in &keys {
        let s = &m.slots[m.by_tile[&(tx, ty)] as usize];
        for le in &s.links {
            let kind = match LinkKind::from_u8(le.rec.kind) {
                Some(LinkKind::Door) => CHOKE_DOOR,
                Some(LinkKind::Ladder) => CHOKE_LADDER,
                Some(LinkKind::Breach) => CHOKE_BREACH,
                _ => continue,
            };
            let width = 2.0 * le.rec.radius as f64 * m.geo.cs();
            let (dx, dy) = (le.b[0] - le.a[0], le.b[1] - le.a[1]);
            let l = (dx * dx + dy * dy).sqrt();
            let dir = if l > 1e-6 { [dx / l, dy / l] } else { [1.0, 0.0] };
            out.push(ChokeInfo {
                pos: lerp(le.a, le.b, 0.5),
                dir,
                half: [0.0, 0.0],
                width,
                kind,
                part: if kind == CHOKE_BREACH { le.rec.reference.min(NONE_U16 as u32) as u16 } else { NONE_U16 },
                reference: le.rec.reference,
                polys: [
                    PolyRef { class: ci as u16, id: le.a_gid },
                    PolyRef { class: ci as u16, id: if le.b_gid == NONE { le.a_gid } else { le.b_gid } },
                ],
            });
        }
    }
    Ok(out)
}
