//! Polygon-level queries: nearest polygon through the BV trees, a resumable A* / Dijkstra over polygons and
//! off-mesh links, the funnel (string pulling) and the surface raycast.
//!
//! Searches are deterministic: integer costs (millimetres x per-mille factors), the open list ordered by
//! (f, g, polygon id), connections visited in their stored order. A search's state lives in a [`NodePool`]
//! (dense per class, reset in O(1) by a generation counter) and its own open list, so it can run in budgeted
//! steps.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use causeway_format::nav::{LinkKind, NavTileView, Poly};

use crate::World;
use crate::cost::CostModel;
use crate::geom::{P3, clip_segment_poly, cross_xy, dist, lerp, mm, seg_t_xy};
use crate::mesh::{BACK, ClassMesh, Conn, FWD, NONE, PolyGeo, closest_point};

/// Search state per polygon id, reused across searches.
#[derive(Clone, Debug, Default)]
pub struct NodePool {
    generation: u32,
    stamp: Vec<u32>,
    pub(crate) g: Vec<u64>,
    pub(crate) parent: Vec<u32>,
    pub(crate) via: Vec<u32>,
    pub(crate) pos: Vec<P3>,
    closed: Vec<bool>,
}

impl NodePool {
    /// Start a new search over `n` polygon ids.
    pub fn reset(&mut self, n: usize) {
        if self.stamp.len() < n {
            self.stamp.resize(n, 0);
            self.g.resize(n, 0);
            self.parent.resize(n, NONE);
            self.via.resize(n, NONE);
            self.pos.resize(n, [0.0; 3]);
            self.closed.resize(n, false);
        }
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.stamp.iter_mut().for_each(|s| *s = 0);
            self.generation = 1;
        }
    }
    /// Whether a polygon was reached by the current search.
    #[inline]
    pub fn seen(&self, i: u32) -> bool {
        self.stamp.get(i as usize) == Some(&self.generation)
    }
    #[inline]
    fn open_node(&mut self, i: u32, g: u64, parent: u32, via: u32, pos: P3) {
        let k = i as usize;
        self.stamp[k] = self.generation;
        self.g[k] = g;
        self.parent[k] = parent;
        self.via[k] = via;
        self.pos[k] = pos;
        self.closed[k] = false;
    }
    /// Bytes held (for budgets).
    pub fn bytes(&self) -> usize {
        self.stamp.len() * (4 + 8 + 4 + 4 + 24 + 1)
    }
}

/// One step of a corridor: a polygon and the connection (index into the previous polygon's slot's connections)
/// that entered it (`NONE` for the first).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Polygon id.
    pub gid: u32,
    /// Entering connection.
    pub via: u32,
}

/// The polygon record of a polygon id.
#[inline]
pub(crate) fn poly_rec<'w, 'a: 'w>(
    w: &'w World<'a>,
    m: &ClassMesh<'a>,
    gid: u32,
) -> Option<(Poly, NavTileView<'w>, usize)> {
    let si = m.slot_of(gid);
    let s = m.slots.get(si as usize)?;
    let t = w.store().view(s);
    let i = (gid - s.poly_base) as usize;
    t.polys.get(i).map(|p| (p, t, i))
}

/// Which tiles (slots) a search may enter.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Tiles {
    /// Every tile.
    All,
    /// One slot.
    One(u32),
    /// The slots marked true (indexed by slot).
    Set(Vec<bool>),
}

impl Tiles {
    #[inline]
    fn allows(&self, m: &ClassMesh<'_>, gid: u32) -> bool {
        match self {
            Tiles::All => true,
            Tiles::One(t) => m.is_in(*t, gid),
            Tiles::Set(v) => v.get(m.slot_of(gid) as usize).copied().unwrap_or(false),
        }
    }
}

/// A resumable A* (with a goal) or Dijkstra (without) over one class's polygons.
#[derive(Clone, Debug)]
pub struct PolySearch {
    class: usize,
    open: BinaryHeap<Reverse<(u64, u64, u32)>>,
    goal: Option<(u32, P3)>,
    tiles: Tiles,
    reverse: bool,
    h_factor: u64,
    /// Closest polygon to the goal reached so far: (heuristic, g, id).
    pub best: (u64, u64, u32),
    /// The goal was reached.
    pub found: bool,
    /// Nothing left to search (or the goal was reached).
    pub finished: bool,
    /// Polygons expanded.
    pub expanded: u64,
}

impl PolySearch {
    /// Start a search from polygon `start` at `pos`. With `goal` it is an A* that stops there; without, a Dijkstra
    /// that runs until the open list is empty. `tiles` restricts the tiles it may enter; `reverse` follows connections
    /// backwards (costs of the reverse moves, for searches from a goal).
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        pool: &mut NodePool,
        m: &ClassMesh<'_>,
        class: usize,
        start: u32,
        pos: P3,
        goal: Option<(u32, P3)>,
        tiles: Tiles,
        reverse: bool,
        cost: &dyn CostModel,
    ) -> Self {
        pool.reset(m.poly_total as usize);
        let h_factor = cost.min_factor() as u64;
        let h = goal.map_or(0, |(_, gp)| mm(dist(pos, gp)) * h_factor / 1000);
        let mut s = Self {
            class,
            open: BinaryHeap::new(),
            goal,
            tiles,
            reverse,
            h_factor,
            best: (h, 0, start),
            found: false,
            finished: false,
            expanded: 0,
        };
        let mut g0 = 0;
        if let Some((gg, gp)) = goal
            && gg == start
        {
            g0 = mm(dist(pos, gp));
        }
        pool.open_node(start, g0, NONE, NONE, pos);
        s.open.push(Reverse((g0 + h, g0, start)));
        s
    }

    /// Expand up to `budget` polygons (the budget is decreased by the work done).
    pub fn run(&mut self, w: &World<'_>, pool: &mut NodePool, cost: &dyn CostModel, budget: &mut u64) {
        let m = &w.meshes[self.class];
        let dir = if self.reverse { BACK } else { FWD };
        while *budget > 0 {
            let Some(Reverse((_f, g, gid))) = self.open.pop() else {
                self.finished = true;
                return;
            };
            let k = gid as usize;
            if pool.closed[k] || pool.g[k] != g {
                continue;
            }
            pool.closed[k] = true;
            *budget -= 1;
            self.expanded += 1;
            if self.goal.is_some_and(|(gg, _)| gg == gid) {
                self.found = true;
                self.finished = true;
                self.best = (0, g, gid);
                return;
            }
            let Some((p, _, _)) = poly_rec(w, m, gid) else { continue };
            let pref = crate::PolyRef { class: self.class as u16, id: gid };
            let Some(f_from) = cost.poly_at(pref, p.area, p.flags, p.part) else { continue };
            let pos = pool.pos[k];
            let (si, conns) = m.conns_of(gid);
            let c0 = m.slots[si as usize].conn_first[(gid - m.slots[si as usize].poly_base) as usize];
            for (ci, c) in conns.iter().enumerate() {
                if c.dir & dir == 0 {
                    continue;
                }
                if !self.tiles.allows(m, c.to) {
                    continue;
                }
                let mut extra = 0u64;
                let (entry, npos) = if c.is_link() {
                    let Some(le) = m.link_of(c) else { continue };
                    if !w.link_usable(le) {
                        continue;
                    }
                    let kind = LinkKind::from_u8(le.rec.kind).unwrap_or(LinkKind::JumpUp);
                    let Some(lc) = cost.link(kind, le.rec.reference, mm(dist(c.left, c.target))) else { continue };
                    extra = lc;
                    (c.left, c.target)
                } else {
                    (c.target, c.target)
                };
                let Some((q, _, _)) = poly_rec(w, m, c.to) else { continue };
                let qref = crate::PolyRef { class: self.class as u16, id: c.to };
                let Some(f_to) = cost.poly_at(qref, q.area, q.flags, q.part) else { continue };
                let mut ng = g + mm(dist(pos, entry)) * f_from as u64 / 1000 + extra;
                if let Some((gg, gp)) = self.goal
                    && gg == c.to
                {
                    ng += mm(dist(npos, gp)) * f_to as u64 / 1000;
                }
                if pool.seen(c.to) && ng >= pool.g[c.to as usize] {
                    continue;
                }
                pool.open_node(c.to, ng, gid, c0 + ci as u32, npos);
                let h = self.goal.map_or(0, |(_, gp)| mm(dist(npos, gp)) * self.h_factor / 1000);
                if self.goal.is_some() && (h, ng, c.to) < self.best {
                    self.best = (h, ng, c.to);
                }
                self.open.push(Reverse((ng + h, ng, c.to)));
            }
        }
    }
}

/// The corridor from the search's start to `end` (following parents).
pub fn corridor(pool: &NodePool, end: u32) -> Vec<Step> {
    let mut out = Vec::new();
    let mut at = end;
    let mut guard = pool.parent.len() + 1;
    while at != NONE && guard > 0 {
        out.push(Step { gid: at, via: pool.via[at as usize] });
        at = pool.parent[at as usize];
        guard -= 1;
    }
    out.reverse();
    out
}

/// A candidate of a nearest-polygon query.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Candidate {
    /// Squared distance (plan squared + height squared) from the query point to `point`.
    pub d2: f64,
    /// Polygon id.
    pub gid: u32,
    /// The closest point on the polygon.
    pub point: P3,
}

/// Every polygon of class `ci` whose closest point lies within `ext` (x, y half-extents in plan as a radius,
/// z half-extent in height) of `p`, nearest first (ties by id). Uses the tiles' BV trees.
pub fn candidates(w: &World<'_>, ci: usize, p: P3, ext: [f64; 3], out: &mut Vec<Candidate>) {
    out.clear();
    let m = &w.meshes[ci];
    let g = m.geo;
    let (tx0, ty0) = g.tile_of(p[0] - ext[0], p[1] - ext[1]);
    let (tx1, ty1) = g.tile_of(p[0] + ext[0], p[1] + ext[1]);
    let st = w.store();
    for ty in ty0..=ty1 {
        for tx in tx0..=tx1 {
            let Some(&si) = m.by_tile.get(&(tx, ty)) else { continue };
            let s = &m.slots[si as usize];
            let t = st.view(s);
            let h = t.header;
            let cell = |v: f64, o: i64, c: i64, base: i64| ((v * 1000.0 - o as f64) / c as f64).floor() as i64 - base;
            let qmin = [
                cell(p[0] - ext[0], g.origin_mm[0], g.cell_mm, tx as i64 * g.tile),
                cell(p[1] - ext[1], g.origin_mm[1], g.cell_mm, ty as i64 * g.tile),
                cell(p[2] - ext[2], g.origin_mm[2], g.cell_h_mm, h.origin_z as i64),
            ];
            let qmax = [
                cell(p[0] + ext[0], g.origin_mm[0], g.cell_mm, tx as i64 * g.tile) + 1,
                cell(p[1] + ext[1], g.origin_mm[1], g.cell_mm, ty as i64 * g.tile) + 1,
                cell(p[2] + ext[2], g.origin_mm[2], g.cell_h_mm, h.origin_z as i64) + 1,
            ];
            let mut test = |pi: usize| {
                let Some(poly) = t.polys.get(pi) else { return };
                let pg = m.poly_geo(&t, &poly);
                let (cp, _) = closest_point(m, &t, pi, &pg, p);
                let dxy2 = (cp[0] - p[0]).powi(2) + (cp[1] - p[1]).powi(2);
                let dz = (cp[2] - p[2]).abs();
                if dxy2 <= ext[0] * ext[0] + 1e-9 && dz <= ext[2] + 1e-9 {
                    out.push(Candidate { d2: dxy2 + dz * dz, gid: s.poly_base + pi as u32, point: cp });
                }
            };
            let n = t.bv_nodes.len();
            if n == 0 {
                for pi in 0..t.polys.len() {
                    test(pi);
                }
                continue;
            }
            let mut i = 0usize;
            while i < n {
                let Some(node) = t.bv_nodes.get(i) else { break };
                let overlap = (0..3).all(|k| (node.min[k] as i64) <= qmax[k] && (node.max[k] as i64) >= qmin[k]);
                let leaf = node.index >= 0;
                if leaf && overlap {
                    test(node.index as usize);
                }
                if overlap || leaf {
                    i += 1;
                } else {
                    i += (-node.index).max(1) as usize;
                }
            }
        }
    }
    out.sort_by(|a, b| a.d2.total_cmp(&b.d2).then(a.gid.cmp(&b.gid)));
}

/// A point of a straight path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pulled {
    /// A corner (or the end of a segment).
    Corner(P3),
    /// Start of an off-mesh link traversal, the link's connection.
    LinkStart(P3, Conn),
    /// End of an off-mesh link traversal.
    LinkEnd(P3, Conn),
}

fn same(a: P3, b: P3) -> bool {
    (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9
}

/// The simple stupid funnel over portals (left, right as seen walking the corridor); the last portal should be
/// the end point twice. Returns the corners after `start`, the end point last.
pub fn string_pull(start: P3, portals: &[(P3, P3)], out: &mut Vec<P3>) {
    let (mut apex, mut left, mut right) = (start, start, start);
    // Portal indices + 1 (0 = the start point).
    let (mut left_i, mut right_i) = (0usize, 0usize);
    let mut i = 0usize;
    let mut guard = portals.len() * portals.len() + 16;
    while i < portals.len() && guard > 0 {
        guard -= 1;
        let (l, r) = portals[i];
        if cross_xy(apex, right, r) >= 0.0 {
            if same(apex, right) || same(r, left) || cross_xy(apex, left, r) < 0.0 {
                right = r;
                right_i = i + 1;
            } else {
                out.push(left);
                apex = left;
                (right, right_i) = (apex, left_i);
                i = left_i;
                continue;
            }
        }
        if cross_xy(apex, left, l) <= 0.0 {
            if same(apex, left) || same(l, right) || cross_xy(apex, right, l) > 0.0 {
                left = l;
                left_i = i + 1;
            } else {
                out.push(right);
                apex = right;
                (left, left_i) = (apex, right_i);
                i = right_i;
                continue;
            }
        }
        i += 1;
    }
    if let Some(&(e, _)) = portals.last() {
        out.push(e);
    }
}

/// The straight path along a corridor from `start` to `end`: corners, and the two ends of every off-mesh link.
pub fn straight(m: &ClassMesh<'_>, corr: &[Step], start: P3, end: P3) -> Vec<Pulled> {
    let mut out = Vec::new();
    let mut portals: Vec<(P3, P3)> = Vec::new();
    let mut seg_start = start;
    let mut pts = Vec::new();
    let mut flush = |seg_start: P3, portals: &mut Vec<(P3, P3)>, out: &mut Vec<Pulled>| {
        pts.clear();
        string_pull(seg_start, portals, &mut pts);
        let mut prev = seg_start;
        for &p in pts.iter() {
            if !(same(p, prev) && (p[2] - prev[2]).abs() < 1e-9) {
                out.push(Pulled::Corner(p));
            }
            prev = p;
        }
        portals.clear();
    };
    for w in corr.windows(2) {
        let si = m.slot_of(w[0].gid);
        let Some(c) = m.slots[si as usize].conns.get(w[1].via as usize).copied() else { continue };
        if c.is_link() {
            portals.push((c.left, c.left));
            flush(seg_start, &mut portals, &mut out);
            // The flush ends at the link start: mark it.
            match out.last_mut() {
                Some(Pulled::Corner(p)) if same(*p, c.left) => {
                    *out.last_mut().expect("last") = Pulled::LinkStart(c.left, c)
                }
                _ => out.push(Pulled::LinkStart(c.left, c)),
            }
            out.push(Pulled::LinkEnd(c.target, c));
            seg_start = c.target;
        } else {
            portals.push((c.left, c.right));
        }
    }
    portals.push((end, end));
    flush(seg_start, &mut portals, &mut out);
    if !matches!(out.last(), Some(Pulled::Corner(p)) if same(*p, end)) {
        out.push(Pulled::Corner(end));
    }
    out
}

/// The result of a surface raycast.
#[derive(Clone, Debug, PartialEq)]
pub struct RayHit {
    /// Fraction of the segment travelled (1.0 = reached the end without a hit).
    pub t: f32,
    /// A wall (or an impassable polygon) stopped the ray.
    pub hit: bool,
    /// The wall's outward normal in plan (zero when nothing was hit).
    pub normal: [f32; 3],
    /// Where the ray stopped, on the surface.
    pub pos: [f32; 3],
    /// Polygons crossed, in order.
    pub polys: Vec<crate::PolyRef>,
}

/// Walk the straight plan segment `from -> to` over the surface starting on polygon `start`.
pub fn raycast(w: &World<'_>, ci: usize, start: u32, from: P3, to: P3, cost: &dyn CostModel) -> RayHit {
    let m = &w.meshes[ci];
    let mut cur = start;
    let mut polys = vec![crate::PolyRef { class: ci as u16, id: start }];
    let end_on = |gid: u32, t: f64| -> [f32; 3] {
        let p = lerp(from, to, t);
        let z = poly_rec(w, m, gid)
            .map(|(poly, tv, pi)| {
                let g = m.poly_geo(&tv, &poly);
                m.poly_height(&tv, pi, &g, p[0], p[1])
            })
            .unwrap_or(p[2]);
        [p[0] as f32, p[1] as f32, z as f32]
    };
    for _ in 0..65536 {
        let Some((poly, tv, _)) = poly_rec(w, m, cur) else { break };
        let g: PolyGeo = m.poly_geo(&tv, &poly);
        let Some((_t0, t1, exit)) = clip_segment_poly(g.verts(), from, to) else {
            return RayHit { t: 0.0, hit: true, normal: [0.0; 3], pos: end_on(cur, 0.0), polys };
        };
        let Some(e) = exit.filter(|_| t1 < 1.0) else {
            return RayHit { t: 1.0, hit: false, normal: [0.0; 3], pos: end_on(cur, 1.0), polys };
        };
        let x = lerp(from, to, t1);
        let (a, b) = (g.v[e], g.v[(e + 1) % g.n]);
        let (_, conns) = m.conns_of(cur);
        let next = conns.iter().find(|c| {
            if c.is_link() || c.edge as usize != e || c.dir & FWD == 0 {
                return false;
            }
            // The exit point must lie on the connection's part of the edge.
            let ts = seg_t_xy(x, c.right, c.left);
            let q = lerp(c.right, c.left, ts);
            let ok = (q[0] - x[0]).abs() < 1e-6 && (q[1] - x[1]).abs() < 1e-6;
            ok && poly_rec(w, m, c.to).is_some_and(|(q, _, _)| cost.poly(q.area, q.flags, q.part).is_some())
        });
        match next {
            Some(c) => {
                cur = c.to;
                polys.push(crate::PolyRef { class: ci as u16, id: cur });
            }
            None => {
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let l = (dx * dx + dy * dy).sqrt().max(1e-12);
                return RayHit {
                    t: t1 as f32,
                    hit: true,
                    normal: [(dy / l) as f32, (-dx / l) as f32, 0.0],
                    pos: end_on(cur, t1),
                    polys,
                };
            }
        }
    }
    RayHit { t: 0.0, hit: true, normal: [0.0; 3], pos: [from[0] as f32, from[1] as f32, from[2] as f32], polys }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::clip_segment_poly;

    #[test]
    fn funnel_turns_around_a_corner() {
        // An L-shaped corridor: east along y = 0..2, then north along x = 8..10. Portals (left, right) walking it.
        let p = |x: f64, y: f64| [x, y, 0.0];
        let portals = [(p(4.0, 2.0), p(4.0, 0.0)), (p(8.0, 2.0), p(10.0, 2.0)), (p(9.0, 9.0), p(9.0, 9.0))];
        let mut out = Vec::new();
        string_pull(p(1.0, 1.0), &portals, &mut out);
        assert_eq!(out, vec![p(8.0, 2.0), p(9.0, 9.0)]);
        // A straight corridor: no corners.
        let portals = [(p(4.0, 2.0), p(4.0, 0.0)), (p(9.0, 1.0), p(9.0, 1.0))];
        out.clear();
        string_pull(p(1.0, 1.0), &portals, &mut out);
        assert_eq!(out, vec![p(9.0, 1.0)]);
    }

    #[test]
    fn segment_clipping_reports_the_exit_edge() {
        let sq = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 2.0, 0.0]];
        let (t0, t1, e) = clip_segment_poly(&sq, [1.0, 1.0, 0.0], [5.0, 1.0, 0.0]).unwrap();
        assert!(t0.abs() < 1e-12 && (t1 - 0.25).abs() < 1e-12 && e == Some(1));
        let (_, t1, e) = clip_segment_poly(&sq, [1.0, 1.0, 0.0], [1.5, 1.5, 0.0]).unwrap();
        assert!((t1 - 1.0).abs() < 1e-12 && e.is_none());
        assert!(clip_segment_poly(&sq, [3.0, 3.0, 0.0], [4.0, 4.0, 0.0]).is_none());
    }
}
