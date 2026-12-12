//! HPA* over tile portals (docs/explanation/techniques.md 3.3) and the time-sliced planner.
//!
//! **The abstract graph** of a class: *entrances* are runs of matched portals on the border between two tiles
//! (clustered where they touch along the border and lie within a step in height, a run longer than half a tile
//! split into equal chunks, one entrance per chunk at its middle) and off-mesh links whose two ends lie in
//! different tiles. Each entrance has two *vertices*, one per side (`2 e` in tile A, `2 e + 1` in tile B);
//! crossing costs 0 for portals and the link's cost for links. *Edges* join the vertices of one tile with the cost
//! of the best path between them inside the tile (one Dijkstra per vertex, the class's default costs, links as
//! they stand). The baker writes it as `HPA0`; the run time loads it and recomputes only the tiles around a
//! swapped tile or a link whose state changed ([`AbstractGraph::recompute`]).
//!
//! **The planner** ([`Planner`]): snap start and goal; if they are within one tile of each other (or there is no
//! abstract graph) a plain A*; else connect the start to its tile's vertices (Dijkstra in the start tile), the goal
//! from its tile's vertices (backward Dijkstra in the goal tile), A* on the abstract graph, then refine with one A*
//! over the polygons of the tiles the abstract route visits (only those tiles are searched at polygon level), and
//! pull the straight path through the corridor. Every phase runs in budgeted steps ([`Planner::step`]): the budget counts polygon and abstract
//! node expansions, so slicing is deterministic.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use causeway_format::FormatError;
use causeway_format::hpa::{
    CROSS_AB, CROSS_BA, ENTRANCE_LINK, ENTRANCE_PORTAL_X, ENTRANCE_PORTAL_Y, Entrance, HPA0, HpaClass, HpaData,
    HpaEdge, HpaView,
};
use causeway_format::nav::{LINK_BIDIR, LinkKind};

use crate::cost::{AreaCosts, CostModel};
use crate::geom::{P3, dist, lerp, mm};
use crate::mesh::{ClassMesh, LINK_REACH, NONE};
use crate::query::{self, Candidate, NodePool, PolySearch, Pulled, Step, Tiles, corridor, poly_rec};
use crate::{AgentClassId, NavPoint, Path, PolyRef, QueryError, Vec3, Waypoint, WaypointKind, World, to32, to64};

/// One entrance (see the module docs); polygons are tile-local indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ent {
    /// `ENTRANCE_PORTAL_X`, `ENTRANCE_PORTAL_Y` or `ENTRANCE_LINK`.
    pub kind: u8,
    /// `CROSS_AB` / `CROSS_BA`.
    pub flags: u8,
    /// Index along the border, or the link index in its owning tile.
    pub ord: u16,
    /// Side A: tile and polygon.
    pub a: (i32, i32, u32),
    /// Side B: tile and polygon.
    pub b: (i32, i32, u32),
    /// Side A point, millimetres.
    pub pos_a: [i32; 3],
    /// Side B point, millimetres.
    pub pos_b: [i32; 3],
    /// Crossing cost A -> B.
    pub cost_ab: u32,
    /// Crossing cost B -> A.
    pub cost_ba: u32,
    /// Links: the owning tile relative to side A's tile.
    pub owner: (i8, i8),
}

type EKey = (i32, i32, u8, i8, i8, u16);

impl Ent {
    fn key(&self) -> EKey {
        (self.a.1, self.a.0, self.kind, self.owner.1, self.owner.0, self.ord)
    }
    pub(crate) fn side(&self, s: u32) -> (i32, i32, u32) {
        if s == 0 { self.a } else { self.b }
    }
    pub(crate) fn pos(&self, s: u32) -> P3 {
        let p = if s == 0 { self.pos_a } else { self.pos_b };
        [p[0] as f64 / 1000.0, p[1] as f64 / 1000.0, p[2] as f64 / 1000.0]
    }
    fn owner_tile(&self) -> (i32, i32) {
        (self.a.0 + self.owner.0 as i32, self.a.1 + self.owner.1 as i32)
    }
}

fn mm3(p: P3) -> [i32; 3] {
    p.map(|v| (v * 1000.0).round() as i32)
}

/// One class's abstract graph.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AbstractGraph {
    /// Class index in the world.
    pub class: usize,
    /// Entrances, sorted by key (side A tile row, column, kind, owner, ord).
    pub ents: Vec<Ent>,
    /// Directed intra-tile edges (from vertex, to vertex, cost), sorted.
    pub edges: Vec<(u32, u32, u32)>,
    adj_first: Vec<u32>,
    pub(crate) tile_verts: BTreeMap<(i32, i32), Vec<u32>>,
}

/// Polygon id of a vertex side, if its tile and polygon exist.
pub(crate) fn side_gid(m: &ClassMesh<'_>, s: (i32, i32, u32)) -> Option<u32> {
    let &si = m.by_tile.get(&(s.0, s.1))?;
    let sl = &m.slots[si as usize];
    (s.2 < sl.poly_count).then_some(sl.poly_base + s.2)
}

fn border_ents(w: &World<'_>, ci: usize, tx: i32, ty: i32, axis: u8) -> Vec<Ent> {
    let m = &w.meshes[ci];
    let (bx, by) = if axis == 0 { (tx + 1, ty) } else { (tx, ty + 1) };
    let (Some(&sa), Some(&sb)) = (m.by_tile.get(&(tx, ty)), m.by_tile.get(&(bx, by))) else { return Vec::new() };
    let along = if axis == 0 { 1 } else { 0 };
    let (slot_a, slot_b) = (&m.slots[sa as usize], &m.slots[sb as usize]);
    // (a local, b local, right, left, lo, hi, z mid)
    let mut items: Vec<(u32, u32, P3, P3, f64, f64, f64)> = Vec::new();
    for i in 0..slot_a.poly_count {
        let (_, conns) = m.conns_of(slot_a.poly_base + i);
        for c in conns {
            if c.is_link() || !m.is_in(sb, c.to) {
                continue;
            }
            let (lo, hi) = (c.right[along].min(c.left[along]), c.right[along].max(c.left[along]));
            items.push((i, c.to - slot_b.poly_base, c.right, c.left, lo, hi, (c.right[2] + c.left[2]) / 2.0));
        }
    }
    if items.is_empty() {
        return Vec::new();
    }
    let cs = m.geo.cs();
    let climb = m.class.step_mm as f64 / 1000.0 + 2.0 * m.geo.ch();
    let n = items.len();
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
            let (x, y) = (&items[i], &items[j]);
            let gap = x.4.max(y.4) - x.5.min(y.5);
            if gap <= cs * 1.01 && (x.6 - y.6).abs() <= climb {
                let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                if ri != rj {
                    parent[ri.max(rj)] = ri.min(rj);
                }
            }
        }
    }
    let mut clusters: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        clusters.entry(r).or_default().push(i);
    }
    let mut cl: Vec<(f64, f64, f64, Vec<usize>)> = clusters
        .into_values()
        .map(|v| {
            let lo = v.iter().map(|&i| items[i].4).fold(f64::INFINITY, f64::min);
            let hi = v.iter().map(|&i| items[i].5).fold(f64::NEG_INFINITY, f64::max);
            let z = v.iter().map(|&i| items[i].6).fold(f64::INFINITY, f64::min);
            (lo, hi, z, v)
        })
        .collect();
    cl.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.2.total_cmp(&b.2)).then(a.3.cmp(&b.3)));
    let max_len = m.geo.tile_m() / 2.0;
    let mut out = Vec::new();
    for (lo, hi, _, members) in cl {
        let len = hi - lo;
        let k = ((len / max_len).ceil() as usize).max(1);
        for j in 0..k {
            let c = lo + (j as f64 + 0.5) * len / k as f64;
            // The member whose span holds c (lowest first), else the nearest.
            let rep = members
                .iter()
                .copied()
                .min_by(|&x, &y| {
                    let d = |i: usize| {
                        let it = &items[i];
                        if c < it.4 {
                            it.4 - c
                        } else if c > it.5 {
                            c - it.5
                        } else {
                            0.0
                        }
                    };
                    d(x).total_cmp(&d(y)).then(items[x].6.total_cmp(&items[y].6)).then(x.cmp(&y))
                })
                .expect("cluster member");
            let it = &items[rep];
            let span = it.3[along] - it.2[along];
            let t = if span.abs() < 1e-12 { 0.5 } else { ((c - it.2[along]) / span).clamp(0.0, 1.0) };
            let p = mm3(lerp(it.2, it.3, t));
            out.push(Ent {
                kind: if axis == 0 { ENTRANCE_PORTAL_X } else { ENTRANCE_PORTAL_Y },
                flags: CROSS_AB | CROSS_BA,
                ord: out.len() as u16,
                a: (tx, ty, it.0),
                b: (bx, by, it.1),
                pos_a: p,
                pos_b: p,
                cost_ab: 0,
                cost_ba: 0,
                owner: (0, 0),
            });
        }
    }
    out
}

fn link_ents(w: &World<'_>, ci: usize, tx: i32, ty: i32) -> Vec<Ent> {
    let m = &w.meshes[ci];
    let Some(&si) = m.by_tile.get(&(tx, ty)) else { return Vec::new() };
    let costs = AreaCosts::for_class(&m.class);
    let mut out = Vec::new();
    for (li, le) in m.slots[si as usize].links.iter().enumerate() {
        if le.a_gid == NONE || le.b_gid == NONE {
            continue;
        }
        let (sa, sb) = (m.slot_of(le.a_gid), m.slot_of(le.b_gid));
        let (ka, kb) = (m.slots[sa as usize].key, m.slots[sb as usize].key);
        if (ka.tx, ka.ty) == (kb.tx, kb.ty) {
            continue;
        }
        let Some(kind) = LinkKind::from_u8(le.rec.kind) else { continue };
        let Some(c) = costs.link(kind, le.rec.reference, mm(dist(le.a, le.b))) else { continue };
        let (ox, oy) = (tx - ka.tx, ty - ka.ty);
        if ox.abs() > LINK_REACH || oy.abs() > LINK_REACH {
            continue;
        }
        let c = c.min(u32::MAX as u64) as u32;
        let bidir = le.rec.flags & LINK_BIDIR != 0;
        out.push(Ent {
            kind: ENTRANCE_LINK,
            flags: CROSS_AB | if bidir { CROSS_BA } else { 0 },
            ord: li as u16,
            a: (ka.tx, ka.ty, le.a_gid - m.slots[sa as usize].poly_base),
            b: (kb.tx, kb.ty, le.b_gid - m.slots[sb as usize].poly_base),
            pos_a: mm3(le.a),
            pos_b: mm3(le.b),
            cost_ab: c,
            cost_ba: if bidir { c } else { 0 },
            owner: (ox as i8, oy as i8),
        });
    }
    out
}

impl AbstractGraph {
    /// Build a class's graph from scratch.
    pub fn build(w: &World<'_>, ci: usize) -> Self {
        let mut g = Self { class: ci, ..Self::default() };
        let tiles: Vec<(i32, i32)> = w.meshes[ci].by_tile.keys().copied().collect();
        g.recompute(w, &tiles);
        g
    }

    /// Recompute the entrances on the borders of `tiles`, of the links owned near them, and the edges of every
    /// tile whose vertices changed.
    pub fn recompute(&mut self, w: &World<'_>, tiles: &[(i32, i32)]) {
        let ci = self.class;
        let m = &w.meshes[ci];
        let dirty: BTreeSet<(i32, i32)> = tiles.iter().copied().collect();
        let mut borders: BTreeSet<(i32, i32, u8)> = BTreeSet::new();
        let mut owners: BTreeSet<(i32, i32)> = BTreeSet::new();
        for &(tx, ty) in &dirty {
            borders.extend([(tx - 1, ty, 0), (tx, ty, 0), (tx, ty - 1, 1), (tx, ty, 1)]);
            for dy in -LINK_REACH..=LINK_REACH {
                for dx in -LINK_REACH..=LINK_REACH {
                    owners.insert((tx + dx, ty + dy));
                }
            }
        }
        let affected = |e: &Ent| {
            if e.kind == ENTRANCE_LINK {
                owners.contains(&e.owner_tile())
            } else {
                borders.contains(&(e.a.0, e.a.1, e.kind))
            }
        };
        let mut edge_tiles: BTreeSet<(i32, i32)> = dirty.clone();
        let old = std::mem::take(&mut self.ents);
        let mut ents: Vec<Ent> = Vec::with_capacity(old.len());
        for e in &old {
            if affected(e) {
                edge_tiles.insert((e.a.0, e.a.1));
                edge_tiles.insert((e.b.0, e.b.1));
            } else {
                ents.push(*e);
            }
        }
        for &(tx, ty, axis) in &borders {
            for e in border_ents(w, ci, tx, ty, axis) {
                edge_tiles.insert((e.a.0, e.a.1));
                edge_tiles.insert((e.b.0, e.b.1));
                ents.push(e);
            }
        }
        for &(tx, ty) in &owners {
            for e in link_ents(w, ci, tx, ty) {
                edge_tiles.insert((e.a.0, e.a.1));
                edge_tiles.insert((e.b.0, e.b.1));
                ents.push(e);
            }
        }
        ents.sort_by_key(|e| e.key());
        ents.dedup_by_key(|e| e.key());
        // Keep the edges of tiles that did not change, renumbered. Old and new entrances are both sorted by key, so
        // one merge maps old indices to new ones (order-preserving: the kept edges stay sorted); a vertex flag
        // marks the vertices of re-searched tiles (round CW5: this was a binary search per edge end and a full
        // re-sort, about 25 ms per swap on MP_005's infantry graph).
        let mut remap = vec![u32::MAX; old.len()];
        let mut j = 0;
        for (i, e) in old.iter().enumerate() {
            let k = e.key();
            while j < ents.len() && ents[j].key() < k {
                j += 1;
            }
            if j < ents.len() && ents[j].key() == k {
                remap[i] = j as u32;
            }
        }
        let skip: Vec<bool> = (0..2 * old.len())
            .map(|v| {
                let t = old[v / 2].side((v % 2) as u32);
                edge_tiles.contains(&(t.0, t.1))
            })
            .collect();
        let mut kept: Vec<(u32, u32, u32)> = Vec::with_capacity(self.edges.len());
        for &(f, t, c) in &self.edges {
            if skip[f as usize] {
                continue;
            }
            let (nf, nt) = (remap[(f / 2) as usize], remap[(t / 2) as usize]);
            if nf != u32::MAX && nt != u32::MAX {
                kept.push((2 * nf + f % 2, 2 * nt + t % 2, c));
            }
        }
        let mut edges: Vec<(u32, u32, u32)> = Vec::new();
        self.ents = ents;
        self.index_tiles();
        let costs = AreaCosts::for_class(&m.class);
        let mut pool = NodePool::default();
        for tile in &edge_tiles {
            let Some(&si) = m.by_tile.get(tile) else { continue };
            let verts: Vec<(u32, u32, P3)> = self
                .tile_verts
                .get(tile)
                .map(|v| {
                    v.iter()
                        .filter_map(|&x| {
                            let e = &self.ents[(x / 2) as usize];
                            side_gid(m, e.side(x % 2)).map(|g| (x, g, e.pos(x % 2)))
                        })
                        .collect()
                })
                .unwrap_or_default();
            for &(v, gid, pos) in &verts {
                let mut s = PolySearch::new(&mut pool, m, ci, gid, pos, None, Tiles::One(si), false, &costs);
                let mut unlimited = u64::MAX;
                s.run(w, &mut pool, &costs, &mut unlimited);
                for &(u, ugid, upos) in &verts {
                    if u == v || !pool.seen(ugid) {
                        continue;
                    }
                    let Some((q, _, _)) = poly_rec(w, m, ugid) else { continue };
                    let Some(f) = costs.poly(q.area, q.flags, q.part) else { continue };
                    let c = pool.g[ugid as usize] + mm(dist(pool.pos[ugid as usize], upos)) * f as u64 / 1000;
                    edges.push((v, u, c.min(u32::MAX as u64) as u32));
                }
            }
        }
        edges.sort_unstable();
        // Merge the (sorted) kept and new edges: the same order a sort of both would give.
        let mut all = Vec::with_capacity(kept.len() + edges.len());
        let (mut a, mut b) = (kept.into_iter().peekable(), edges.into_iter().peekable());
        loop {
            let next = match (a.peek(), b.peek()) {
                (Some(x), Some(y)) => {
                    if x <= y {
                        a.next()
                    } else {
                        b.next()
                    }
                }
                (Some(_), None) => a.next(),
                (None, Some(_)) => b.next(),
                (None, None) => break,
            };
            all.extend(next);
        }
        all.dedup_by_key(|e| (e.0, e.1));
        self.edges = all;
        self.index_adj();
    }

    fn index_tiles(&mut self) {
        // Reuse the per-tile lists (a swap renumbers every vertex but changes few tiles' lists).
        self.tile_verts.values_mut().for_each(Vec::clear);
        for (i, e) in self.ents.iter().enumerate() {
            for s in 0..2u32 {
                let t = e.side(s);
                self.tile_verts.entry((t.0, t.1)).or_default().push(2 * i as u32 + s);
            }
        }
        self.tile_verts.retain(|_, v| !v.is_empty());
    }

    fn index_adj(&mut self) {
        let nv = 2 * self.ents.len();
        let mut first = vec![0u32; nv + 1];
        for &(f, _, _) in &self.edges {
            first[f as usize + 1] += 1;
        }
        for i in 0..nv {
            first[i + 1] += first[i];
        }
        self.adj_first = first;
    }

    /// Approximate heap use, bytes.
    pub fn heap_bytes(&self) -> usize {
        self.ents.capacity() * core::mem::size_of::<Ent>()
            + self.edges.capacity() * 12
            + self.adj_first.capacity() * 4
            + self.tile_verts.values().map(|v| v.capacity() * 4 + 32).sum::<usize>()
    }

    /// Vertices (2 per entrance).
    pub fn vertex_count(&self) -> usize {
        2 * self.ents.len()
    }

    /// Intra-tile edges.
    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    pub(crate) fn adj(&self, v: u32) -> &[(u32, u32, u32)] {
        match (self.adj_first.get(v as usize), self.adj_first.get(v as usize + 1)) {
            (Some(&a), Some(&b)) => &self.edges[a as usize..b as usize],
            _ => &[],
        }
    }

    /// The crossing from vertex v to its partner, if allowed now: its cost.
    pub(crate) fn crossing(&self, w: &World<'_>, v: u32) -> Option<u64> {
        let e = &self.ents[(v / 2) as usize];
        let (bit, c) = if v.is_multiple_of(2) { (CROSS_AB, e.cost_ab) } else { (CROSS_BA, e.cost_ba) };
        if e.flags & bit == 0 {
            return None;
        }
        if e.kind == ENTRANCE_LINK {
            let m = &w.meshes[self.class];
            let &si = m.by_tile.get(&e.owner_tile())?;
            let le = m.slots[si as usize].links.get(e.ord as usize)?;
            if !w.link_usable(le) {
                return None;
            }
        }
        Some(c as u64)
    }

    /// The records of this graph for `HPA0` (class id / layer from the world).
    fn to_records(&self, w: &World<'_>, data: &mut HpaData) {
        let c = &w.meshes[self.class].class;
        data.classes.push(HpaClass {
            class: c.id,
            layer: c.layer,
            entrance_first: data.entrances.len() as u32,
            entrance_count: self.ents.len() as u32,
            edge_first: data.edges.len() as u32,
            edge_count: self.edges.len() as u32,
            reserved: [0; 3],
        });
        for e in &self.ents {
            data.entrances.push(Entrance {
                kind: e.kind,
                flags: e.flags,
                ord: e.ord,
                tx_a: e.a.0,
                ty_a: e.a.1,
                poly_a: e.a.2,
                tx_b: e.b.0,
                ty_b: e.b.1,
                poly_b: e.b.2,
                pos_a: e.pos_a,
                pos_b: e.pos_b,
                cost_ab: e.cost_ab,
                cost_ba: e.cost_ba,
                owner_dx: e.owner.0,
                owner_dy: e.owner.1,
                reserved: 0,
            });
        }
        data.edges.extend(self.edges.iter().map(|&(from, to, cost)| HpaEdge { from, to, cost }));
    }
}

/// The `HPA0` data of a world: every class's graph, built from scratch (the baker's entry point).
pub fn bake(w: &World<'_>) -> HpaData {
    let mut order: Vec<usize> = (0..w.meshes.len()).filter(|&ci| !w.meshes[ci].slots.is_empty()).collect();
    order.sort_by_key(|&ci| w.meshes[ci].class.id);
    let mut data = HpaData::default();
    for ci in order {
        AbstractGraph::build(w, ci).to_records(w, &mut data);
    }
    data
}

/// The `HPA0` data of the graphs a world holds now (after swaps and events).
pub fn current(w: &World<'_>) -> HpaData {
    let mut order: Vec<usize> = (0..w.meshes.len()).filter(|&ci| w.hpa_of(ci).is_some()).collect();
    order.sort_by_key(|&ci| w.meshes[ci].class.id);
    let mut data = HpaData::default();
    for ci in order {
        if let Some(g) = w.hpa_of(ci) {
            g.to_records(w, &mut data);
        }
    }
    data
}

/// Read a file's `HPA0` into per-class graphs, checking every entrance against the tiles.
pub fn from_view(w: &World<'_>, h: &HpaView<'_>) -> Result<Vec<Option<AbstractGraph>>, FormatError> {
    let bad = |what: &str| FormatError::Malformed { id: HPA0, what: what.to_string() };
    let mut out: Vec<Option<AbstractGraph>> = vec![None; w.meshes.len()];
    for k in h.classes.iter() {
        let ci = w
            .meshes
            .iter()
            .position(|m| m.class.id == k.class && m.class.layer == k.layer)
            .ok_or_else(|| bad("class not in CLAS"))?;
        let m = &w.meshes[ci];
        let mut g = AbstractGraph { class: ci, ..AbstractGraph::default() };
        for i in k.entrance_first..k.entrance_first + k.entrance_count {
            let r = h.entrances.get(i as usize).ok_or_else(|| bad("entrance"))?;
            let e = Ent {
                kind: r.kind,
                flags: r.flags,
                ord: r.ord,
                a: (r.tx_a, r.ty_a, r.poly_a),
                b: (r.tx_b, r.ty_b, r.poly_b),
                pos_a: r.pos_a,
                pos_b: r.pos_b,
                cost_ab: r.cost_ab,
                cost_ba: r.cost_ba,
                owner: (r.owner_dx, r.owner_dy),
            };
            if side_gid(m, e.a).is_none() || side_gid(m, e.b).is_none() {
                return Err(bad("entrance names a missing tile or polygon"));
            }
            if g.ents.last().is_some_and(|p| p.key() >= e.key()) {
                return Err(bad("entrances unsorted"));
            }
            g.ents.push(e);
        }
        g.edges = (k.edge_first..k.edge_first + k.edge_count)
            .filter_map(|i| h.edges.get(i as usize))
            .map(|e| (e.from, e.to, e.cost))
            .collect();
        for &(f, t, _) in &g.edges {
            let (a, b) = (g.ents[(f / 2) as usize].side(f % 2), g.ents[(t / 2) as usize].side(t % 2));
            if (a.0, a.1) != (b.0, b.1) {
                return Err(bad("edge joins vertices of different tiles"));
            }
        }
        g.index_tiles();
        g.index_adj();
        out[ci] = Some(g);
    }
    Ok(out)
}

/// Planning options.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanOptions {
    /// Snap extent for start and goal: radius in plan (`[0]`), height (`[2]`). Default 4 m / 2 m.
    pub snap_extent: Vec3,
    /// Snap candidates considered per end (nearest first). Default 16.
    pub candidates: usize,
    /// `Some(false)`: plain A* only; `Some(true)`: HPA* whenever there is an abstract graph; `None` (default):
    /// HPA* when start and goal tiles are more than one tile apart and the abstract graph has fewer vertices than
    /// the class has polygons.
    pub hierarchical: Option<bool>,
    /// When the goal is unreachable: return the path to the polygon nearest to it (marked partial) instead of
    /// [`QueryError::NoPath`]. Default false.
    pub partial: bool,
}

impl Default for PlanOptions {
    fn default() -> Self {
        Self { snap_extent: [4.0, 4.0, 2.0], candidates: 16, hierarchical: None, partial: false }
    }
}

#[derive(Clone, Debug)]
enum Phase {
    Direct,
    StartDij,
    GoalDij,
    Abstract,
    Refine,
}

#[derive(Clone, Debug)]
struct AbsSearch {
    open: BinaryHeap<Reverse<(u64, u64, u32)>>,
    g: Vec<u64>,
    parent: Vec<u32>,
    closed: Vec<bool>,
    found: bool,
    finished: bool,
}

/// A time-sliced path request: create it, then call [`Planner::step`] with a work budget until it returns a
/// result. The world must not change between steps (if it does, the planner starts again from the snap).
#[derive(Clone, Debug)]
pub struct Planner<C: CostModel> {
    class: usize,
    cost: C,
    opts: PlanOptions,
    from: P3,
    to: P3,
    epoch: u64,
    start: (u32, P3),
    goal: (u32, P3),
    pool: NodePool,
    phase: Phase,
    search: Option<PolySearch>,
    start_edges: Vec<(u32, u64)>,
    goal_cost: BTreeMap<u32, u64>,
    direct: Option<u64>,
    abs: Option<AbsSearch>,
    apath: Vec<u32>,
    corr: Vec<Step>,
    /// Tiles the last hierarchical refinement searched.
    pub route_tiles: usize,
    total: u64,
    hier: bool,
    /// Work done so far (expansions).
    pub work: u64,
}

const S_V: u32 = u32::MAX - 1;
const G_V: u32 = u32::MAX - 2;

fn pick(
    w: &World<'_>,
    ci: usize,
    s: &[Candidate],
    g: &[Candidate],
    partial: bool,
) -> Result<(Candidate, Candidate), QueryError> {
    let (Some(&s0), Some(&g0)) = (s.first(), g.first()) else { return Err(QueryError::OffMesh) };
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
    match best {
        Some((_, a, b)) => Ok((a, b)),
        None if partial => Ok((s0, g0)),
        None => Err(QueryError::NoPath),
    }
}

impl<C: CostModel> Planner<C> {
    /// Snap start and goal and prepare the search.
    pub fn new(
        w: &World<'_>,
        class: AgentClassId,
        from: Vec3,
        to: Vec3,
        opts: PlanOptions,
        cost: C,
    ) -> Result<Self, QueryError> {
        let ci = w.class_index(class)?;
        let mut p = Self {
            class: ci,
            cost,
            opts,
            from: to64(from),
            to: to64(to),
            epoch: w.epoch(),
            start: (NONE, [0.0; 3]),
            goal: (NONE, [0.0; 3]),
            pool: NodePool::default(),
            phase: Phase::Direct,
            search: None,
            start_edges: Vec::new(),
            goal_cost: BTreeMap::new(),
            direct: None,
            abs: None,
            apath: Vec::new(),
            corr: Vec::new(),
            route_tiles: 0,
            total: 0,
            hier: false,
            work: 0,
        };
        p.init(w)?;
        Ok(p)
    }

    fn init(&mut self, w: &World<'_>) -> Result<(), QueryError> {
        let ci = self.class;
        let e = self.opts.snap_extent;
        let ext = [e[0] as f64, e[0] as f64, e[2] as f64];
        let (mut cs, mut cg) = (Vec::new(), Vec::new());
        query::candidates(w, ci, self.from, ext, &mut cs);
        query::candidates(w, ci, self.to, ext, &mut cg);
        cs.truncate(self.opts.candidates.max(1));
        cg.truncate(self.opts.candidates.max(1));
        let (a, b) = pick(w, ci, &cs, &cg, self.opts.partial)?;
        self.start = (a.gid, a.point);
        self.goal = (b.gid, b.point);
        self.epoch = w.epoch();
        self.corr.clear();
        self.total = 0;
        self.apath.clear();
        self.start_edges.clear();
        self.goal_cost.clear();
        self.direct = None;
        self.abs = None;
        let m = &w.meshes[ci];
        let tile = |g: u32| {
            let k = m.slots[m.slot_of(g) as usize].key;
            (k.tx, k.ty)
        };
        let (ts, tg) = (tile(a.gid), tile(b.gid));
        let far = (ts.0 - tg.0).abs() > 1 || (ts.1 - tg.1).abs() > 1;
        // Auto: hierarchical for start and goal more than a tile apart, when the abstract graph is coarser than the
        // mesh (fewer vertices than polygons; on open terrain with few large polygons plain A* is cheaper).
        let coarser = w.hpa_of(ci).is_some_and(|g| g.vertex_count() < m.poly_total as usize);
        self.hier = w.hpa_of(ci).is_some() && self.opts.hierarchical.unwrap_or(far && coarser);
        if self.hier {
            let si = m.by_tile[&ts];
            self.search =
                Some(PolySearch::new(&mut self.pool, m, ci, a.gid, a.point, None, Tiles::One(si), false, &self.cost));
            self.phase = Phase::StartDij;
        } else {
            self.start_direct(w);
        }
        Ok(())
    }

    fn start_direct(&mut self, w: &World<'_>) {
        let m = &w.meshes[self.class];
        self.hier = false;
        self.corr.clear();
        self.total = 0;
        self.search = Some(PolySearch::new(
            &mut self.pool,
            m,
            self.class,
            self.start.0,
            self.start.1,
            Some(self.goal),
            Tiles::All,
            false,
            &self.cost,
        ));
        self.phase = Phase::Direct;
    }

    /// Do up to `budget` units of work (polygon or abstract-node expansions). `None`: not finished yet.
    pub fn step(&mut self, w: &World<'_>, budget: u64) -> Option<Result<Path, QueryError>> {
        if w.epoch() != self.epoch
            && let Err(e) = self.init(w)
        {
            return Some(Err(e));
        }
        let mut budget = budget.max(1);
        let ci = self.class;
        let m = &w.meshes[ci];
        loop {
            let before = budget;
            match self.phase {
                Phase::Direct => {
                    let s = self.search.as_mut().expect("search");
                    s.run(w, &mut self.pool, &self.cost, &mut budget);
                    self.work += before - budget;
                    if !s.finished {
                        return None;
                    }
                    if s.found {
                        self.total = s.best.1;
                        self.corr = corridor(&self.pool, self.goal.0);
                        return Some(Ok(self.finish(w, false)));
                    }
                    if self.opts.partial {
                        let (_, g, gid) = s.best;
                        self.total = g;
                        self.corr = corridor(&self.pool, gid);
                        self.goal = (gid, self.pool.pos[gid as usize]);
                        return Some(Ok(self.finish(w, true)));
                    }
                    return Some(Err(QueryError::NoPath));
                }
                Phase::StartDij => {
                    let s = self.search.as_mut().expect("search");
                    s.run(w, &mut self.pool, &self.cost, &mut budget);
                    self.work += before - budget;
                    if !s.finished {
                        return None;
                    }
                    let g = w.hpa_of(ci).expect("abstract graph");
                    let ts = tile_key(m, self.start.0);
                    for &v in g.tile_verts.get(&ts).map(Vec::as_slice).unwrap_or(&[]) {
                        let e = &g.ents[(v / 2) as usize];
                        if let Some(gid) = side_gid(m, e.side(v % 2))
                            && self.pool.seen(gid)
                            && let Some(c) = self.end_cost(w, gid, e.pos(v % 2))
                        {
                            self.start_edges.push((v, c));
                        }
                    }
                    if self.pool.seen(self.goal.0)
                        && let Some(c) = self.end_cost(w, self.goal.0, self.goal.1)
                    {
                        self.direct = Some(c);
                    }
                    let tg = tile_key(m, self.goal.0);
                    let si = m.by_tile[&tg];
                    self.search = Some(PolySearch::new(
                        &mut self.pool,
                        m,
                        ci,
                        self.goal.0,
                        self.goal.1,
                        None,
                        Tiles::One(si),
                        true,
                        &self.cost,
                    ));
                    self.phase = Phase::GoalDij;
                }
                Phase::GoalDij => {
                    let s = self.search.as_mut().expect("search");
                    s.run(w, &mut self.pool, &self.cost, &mut budget);
                    self.work += before - budget;
                    if !s.finished {
                        return None;
                    }
                    let g = w.hpa_of(ci).expect("abstract graph");
                    let tg = tile_key(m, self.goal.0);
                    for &v in g.tile_verts.get(&tg).map(Vec::as_slice).unwrap_or(&[]) {
                        let e = &g.ents[(v / 2) as usize];
                        if let Some(gid) = side_gid(m, e.side(v % 2))
                            && self.pool.seen(gid)
                            && let Some(c) = self.end_cost(w, gid, e.pos(v % 2))
                        {
                            self.goal_cost.insert(v, c);
                        }
                    }
                    let nv = g.vertex_count();
                    let mut a = AbsSearch {
                        open: BinaryHeap::new(),
                        g: vec![u64::MAX; nv + 2],
                        parent: vec![NONE; nv + 2],
                        closed: vec![false; nv + 2],
                        found: false,
                        finished: false,
                    };
                    let si = nv as u32;
                    a.g[si as usize] = 0;
                    a.open.push(Reverse((self.h(self.start.1), 0, S_V)));
                    self.abs = Some(a);
                    self.phase = Phase::Abstract;
                }
                Phase::Abstract => {
                    self.run_abstract(w, &mut budget);
                    self.work += before - budget;
                    let a = self.abs.as_ref().expect("abstract search");
                    if !a.finished {
                        return None;
                    }
                    if !a.found {
                        if self.opts.partial {
                            self.start_direct(w);
                            continue;
                        }
                        return Some(Err(QueryError::NoPath));
                    }
                    // Refine: one A* over the polygons of the tiles the abstract route visits.
                    let g = w.hpa_of(ci).expect("abstract graph");
                    let mut allow = vec![false; m.slots.len()];
                    let mut mark = |t: (i32, i32)| {
                        if let Some(&si) = m.by_tile.get(&t) {
                            allow[si as usize] = true;
                        }
                    };
                    mark(tile_key(m, self.start.0));
                    mark(tile_key(m, self.goal.0));
                    for &v in &self.apath {
                        if v != S_V && v != G_V {
                            let sd = g.ents[(v / 2) as usize].side(v % 2);
                            mark((sd.0, sd.1));
                        }
                    }
                    self.route_tiles = allow.iter().filter(|&&b| b).count();
                    self.search = Some(PolySearch::new(
                        &mut self.pool,
                        m,
                        ci,
                        self.start.0,
                        self.start.1,
                        Some(self.goal),
                        Tiles::Set(allow),
                        false,
                        &self.cost,
                    ));
                    self.phase = Phase::Refine;
                }
                Phase::Refine => {
                    let s = self.search.as_mut().expect("search");
                    s.run(w, &mut self.pool, &self.cost, &mut budget);
                    self.work += before - budget;
                    if !s.finished {
                        return None;
                    }
                    if s.found {
                        self.total = s.best.1;
                        self.corr = corridor(&self.pool, self.goal.0);
                        return Some(Ok(self.finish(w, false)));
                    }
                    // Not within the route's tiles under this cost overlay: a plain A*.
                    self.start_direct(w);
                }
            }
            if budget == 0 {
                return None;
            }
        }
    }

    fn h(&self, p: P3) -> u64 {
        mm(dist(p, self.goal.1)) * self.cost.min_factor() as u64 / 1000
    }

    /// g at a reached polygon plus the walk from its entry point to `pos`.
    fn end_cost(&self, w: &World<'_>, gid: u32, pos: P3) -> Option<u64> {
        let m = &w.meshes[self.class];
        let (q, _, _) = poly_rec(w, m, gid)?;
        let f = self.cost.poly_at(PolyRef { class: self.class as u16, id: gid }, q.area, q.flags, q.part)?;
        Some(self.pool.g[gid as usize] + mm(dist(self.pool.pos[gid as usize], pos)) * f as u64 / 1000)
    }

    fn vpos(&self, g: &AbstractGraph, v: u32) -> P3 {
        match v {
            S_V => self.start.1,
            G_V => self.goal.1,
            _ => g.ents[(v / 2) as usize].pos(v % 2),
        }
    }

    fn run_abstract(&mut self, w: &World<'_>, budget: &mut u64) {
        let g = w.hpa_of(self.class).expect("abstract graph");
        let nv = g.vertex_count();
        let idx = |v: u32| match v {
            S_V => nv,
            G_V => nv + 1,
            _ => v as usize,
        };
        let mut a = self.abs.take().expect("abstract search");
        while *budget > 0 {
            let Some(Reverse((_f, gc, v))) = a.open.pop() else {
                a.finished = true;
                break;
            };
            let k = idx(v);
            if a.closed[k] || a.g[k] != gc {
                continue;
            }
            a.closed[k] = true;
            *budget -= 1;
            if v == G_V {
                a.found = true;
                a.finished = true;
                break;
            }
            let mut next: Vec<(u32, u64)> = Vec::new();
            if v == S_V {
                next.extend(self.start_edges.iter().copied());
                if let Some(d) = self.direct {
                    next.push((G_V, d));
                }
            } else {
                next.extend(g.adj(v).iter().map(|&(_, t, c)| (t, c as u64)));
                if let Some(c) = g.crossing(w, v) {
                    next.push((v ^ 1, c));
                }
                if let Some(&c) = self.goal_cost.get(&v) {
                    next.push((G_V, c));
                }
            }
            for (t, c) in next {
                let ng = gc.saturating_add(c);
                let kt = idx(t);
                if ng < a.g[kt] {
                    a.g[kt] = ng;
                    a.parent[kt] = v;
                    a.closed[kt] = false;
                    a.open.push(Reverse((ng + self.h(self.vpos(g, t)), ng, t)));
                }
            }
        }
        if a.found {
            let mut path = vec![G_V];
            let mut at = G_V;
            while at != S_V {
                at = a.parent[idx(at)];
                path.push(at);
            }
            path.reverse();
            self.apath = path;
        }
        self.abs = Some(a);
    }

    fn finish(&mut self, w: &World<'_>, partial: bool) -> Path {
        path_from(w, self.class, &self.corr, self.start, self.goal, self.total, self.hier, partial)
    }
}

/// A [`Path`] from a polygon corridor: the funnel's waypoints (link ends marked), the corridor, its tiles' stamp.
#[allow(clippy::too_many_arguments)]
pub(crate) fn path_from(
    w: &World<'_>,
    class: usize,
    corr: &[Step],
    start: (u32, P3),
    goal: (u32, P3),
    cost: u64,
    hier: bool,
    partial: bool,
) -> Path {
    {
        let m = &w.meshes[class];
        let ci = class as u16;
        let pulled = query::straight(m, corr, start.1, goal.1);
        let mut points = vec![Waypoint { pos: to32(start.1), kind: WaypointKind::Start }];
        let link_kind = |c: &crate::mesh::Conn| {
            m.link_of(c)
                .map(|le| (LinkKind::from_u8(le.rec.kind).unwrap_or(LinkKind::JumpUp), le.rec.reference))
                .unwrap_or((LinkKind::JumpUp, 0))
        };
        for p in pulled {
            match p {
                Pulled::Corner(q) => points.push(Waypoint { pos: to32(q), kind: WaypointKind::Corner }),
                Pulled::LinkStart(q, c) => {
                    let (kind, reference) = link_kind(&c);
                    points.push(Waypoint { pos: to32(q), kind: WaypointKind::LinkStart { kind, reference } });
                }
                Pulled::LinkEnd(q, c) => {
                    let (kind, reference) = link_kind(&c);
                    points.push(Waypoint { pos: to32(q), kind: WaypointKind::LinkEnd { kind, reference } });
                }
            }
        }
        let n = points.len();
        if let Some(last) = points.last_mut()
            && last.kind == WaypointKind::Corner
            && n > 1
        {
            last.kind = WaypointKind::End;
        }
        let corridor: Vec<PolyRef> = corr.iter().map(|s| PolyRef { class: ci, id: s.gid }).collect();
        let mut keys: Vec<_> = corr.iter().map(|s| m.slots[m.slot_of(s.gid) as usize].key).collect();
        keys.sort();
        keys.dedup();
        let stamp = w.stamp(&keys);
        Path {
            points,
            corridor,
            cost,
            stamp,
            start: NavPoint { pos: to32(start.1), poly: PolyRef { class: ci, id: start.0 } },
            goal: NavPoint { pos: to32(goal.1), poly: PolyRef { class: ci, id: goal.0 } },
            hierarchical: hier,
            partial,
        }
    }
}

pub(crate) fn tile_key(m: &ClassMesh<'_>, gid: u32) -> (i32, i32) {
    let k = m.slots[m.slot_of(gid) as usize].key;
    (k.tx, k.ty)
}
