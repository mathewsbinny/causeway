//! Per-class run-time mesh: tile slots, polygon ids, connections (shared edges, tile portals matched by overlap,
//! off-mesh links snapped to the mesh), islands.
//!
//! A *slot* is one loaded version of one tile. Slots are never reused: a swapped tile gets a new slot (with new
//! polygon ids) and the old one is retired, so a [`crate::PolyRef`] from before the swap is recognisably stale
//! (Detour's salt, by construction). Polygon ids (`gid`) are dense per class: slot `s` owns
//! `poly_base .. poly_base + poly_count`.
//!
//! Connections are owned data computed at load (and per neighbourhood on a swap): the tile bytes stay in place.

use std::collections::BTreeMap;

use causeway_format::common::AgentClass;
use causeway_format::nav::{LinkKind, NEI_NONE, NEI_PORTAL, NavTileView, OffMeshLink, Poly};
use causeway_format::{OwnedTileRecord, TileKey};

use crate::geom::{P3, dist2_xy, inside_xy, lerp, seg_t_xy, tri_height};

/// Connection direction bit: the search may go from this polygon to `to`.
pub const FWD: u8 = 1;
/// Connection direction bit: `to` may reach this polygon (used by backward searches).
pub const BACK: u8 = 2;
/// `Conn::edge` of an off-mesh link connection.
pub const LINK_EDGE: u8 = 0xFF;
/// No polygon.
pub const NONE: u32 = u32::MAX;
/// Off-mesh links reach at most this many tiles from their owning tile (ends farther away are not connected).
pub const LINK_REACH: i32 = 1;

/// Where a class's cells are in the world.
#[derive(Clone, Copy, Debug)]
pub struct Geo {
    /// Cell size, millimetres.
    pub cell_mm: i64,
    /// Cell height, millimetres.
    pub cell_h_mm: i64,
    /// Class origin, millimetres.
    pub origin_mm: [i64; 3],
    /// Cells per tile side.
    pub tile: i64,
}

impl Geo {
    /// Of a class.
    pub fn of(c: &AgentClass) -> Self {
        Self {
            cell_mm: c.cell_mm.max(1) as i64,
            cell_h_mm: c.cell_h_mm.max(1) as i64,
            origin_mm: c.origin_mm.map(|v| v as i64),
            tile: c.tile_cells.max(1) as i64,
        }
    }
    /// Cell size, metres.
    pub fn cs(&self) -> f64 {
        self.cell_mm as f64 / 1000.0
    }
    /// Cell height, metres.
    pub fn ch(&self) -> f64 {
        self.cell_h_mm as f64 / 1000.0
    }
    /// Tile side, metres.
    pub fn tile_m(&self) -> f64 {
        (self.tile * self.cell_mm) as f64 / 1000.0
    }
    /// World point of tile-local cell coordinates (z above the tile's `origin_z`).
    #[inline]
    pub fn world(&self, tx: i32, ty: i32, origin_z: i32, v: [i64; 3]) -> P3 {
        let x = self.origin_mm[0] + (tx as i64 * self.tile + v[0]) * self.cell_mm;
        let y = self.origin_mm[1] + (ty as i64 * self.tile + v[1]) * self.cell_mm;
        let z = self.origin_mm[2] + (origin_z as i64 + v[2]) * self.cell_h_mm;
        [x as f64 / 1000.0, y as f64 / 1000.0, z as f64 / 1000.0]
    }
    /// The tile holding a world point in plan.
    pub fn tile_of(&self, x: f64, y: f64) -> (i32, i32) {
        let t = |v: f64, o: i64| {
            let c = ((v * 1000.0 - o as f64) / self.cell_mm as f64).floor() as i64;
            c.div_euclid(self.tile) as i32
        };
        (t(x, self.origin_mm[0]), t(y, self.origin_mm[1]))
    }
}

/// Where a slot's bytes are.
#[derive(Clone, Copy, Debug)]
pub enum Src<'a> {
    /// In the loaded file, read in place.
    File(NavTileView<'a>),
    /// In the world's swapped-record store.
    Owned(usize),
}

/// A connection from a polygon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Conn {
    /// Target polygon id.
    pub to: u32,
    /// Edge of the source polygon, or [`LINK_EDGE`].
    pub edge: u8,
    /// [`FWD`] / [`BACK`].
    pub dir: u8,
    /// For links: the slot owning the link and the link's index there.
    pub link: (u32, u32),
    /// Portal: right end (seen leaving the source polygon); link: this side's end.
    pub right: P3,
    /// Portal: left end; link: this side's end.
    pub left: P3,
    /// Link: the other side's end (where the traversal lands); portal: the segment midpoint.
    pub target: P3,
}

impl Conn {
    /// Whether this connection is an off-mesh link.
    pub fn is_link(&self) -> bool {
        self.edge == LINK_EDGE
    }
}

/// An off-mesh link resolved onto the mesh.
#[derive(Clone, Copy, Debug)]
pub struct LinkEnds {
    /// The link record.
    pub rec: OffMeshLink,
    /// Polygon at the start (`NONE` if no polygon is near).
    pub a_gid: u32,
    /// Polygon at the end.
    pub b_gid: u32,
    /// Start, snapped onto the mesh.
    pub a: P3,
    /// End, snapped onto the mesh.
    pub b: P3,
}

/// One loaded tile version.
#[derive(Clone, Debug)]
pub struct Slot<'a> {
    /// Tile key.
    pub key: TileKey,
    /// Revision.
    pub revision: u32,
    /// Bytes.
    pub src: Src<'a>,
    /// Still the tile's current version.
    pub live: bool,
    /// First polygon id.
    pub poly_base: u32,
    /// Polygons.
    pub poly_count: u32,
    /// Connections of polygon i: `conns[conn_first[i] .. conn_first[i + 1]]`.
    pub conn_first: Vec<u32>,
    /// Connections.
    pub conns: Vec<Conn>,
    /// This tile's off-mesh links, resolved.
    pub links: Vec<LinkEnds>,
}

/// One class's mesh.
#[derive(Clone, Debug)]
pub struct ClassMesh<'a> {
    /// The class.
    pub class: AgentClass,
    /// Cells.
    pub geo: Geo,
    /// Slots, in creation order.
    pub slots: Vec<Slot<'a>>,
    /// The live slot of each tile.
    pub by_tile: BTreeMap<(i32, i32), u32>,
    /// Polygon ids in use (all slots).
    pub poly_total: u32,
    /// Island id per polygon id (`NONE` for retired slots).
    pub island: Vec<u32>,
    /// Polygons per island, by island id (an island's id is its lowest polygon id).
    pub island_size: Vec<u32>,
}

/// A view with no data (an unreadable swapped record; never expected).
pub fn empty_view<'a>() -> NavTileView<'a> {
    use causeway_format::le::Records;
    NavTileView {
        header: Default::default(),
        verts: Records::empty(),
        polys: Records::empty(),
        detail_meshes: Records::empty(),
        detail_verts: Records::empty(),
        detail_tris: Records::empty(),
        bv_nodes: Records::empty(),
        links: Records::empty(),
    }
}

/// Read access to slot bytes (the world's swapped store).
pub struct Store<'s, 'a> {
    /// Swapped records.
    pub owned: &'s [OwnedTileRecord],
    _a: core::marker::PhantomData<&'a ()>,
}

impl<'s, 'a: 's> Store<'s, 'a> {
    /// Over a swapped-record list.
    pub fn new(owned: &'s [OwnedTileRecord]) -> Self {
        Self { owned, _a: core::marker::PhantomData }
    }
    /// The tile view of a slot.
    #[inline]
    pub fn view(&self, s: &Slot<'a>) -> NavTileView<'s> {
        match s.src {
            Src::File(v) => v,
            Src::Owned(i) => {
                self.owned.get(i).and_then(|r| NavTileView::parse_trusted(&r.stored)).unwrap_or_else(empty_view)
            }
        }
    }
}

/// A polygon's corners in world space (at most 6).
#[derive(Clone, Copy, Debug)]
pub struct PolyGeo {
    /// Corners, counter-clockwise from above.
    pub v: [P3; 6],
    /// Corner count.
    pub n: usize,
}

impl PolyGeo {
    /// The corners as a slice.
    pub fn verts(&self) -> &[P3] {
        &self.v[..self.n]
    }
}

impl<'a> ClassMesh<'a> {
    /// An empty mesh for a class.
    pub fn new(class: AgentClass) -> Self {
        Self {
            class,
            geo: Geo::of(&class),
            slots: Vec::new(),
            by_tile: BTreeMap::new(),
            poly_total: 0,
            island: Vec::new(),
            island_size: Vec::new(),
        }
    }

    /// The slot owning a polygon id.
    #[inline]
    pub fn slot_of(&self, gid: u32) -> u32 {
        // Slots are in poly_base order.
        let i = self.slots.partition_point(|s| s.poly_base <= gid);
        (i as u32).saturating_sub(1)
    }

    /// Whether a polygon id belongs to a live slot.
    pub fn is_live(&self, gid: u32) -> bool {
        if gid >= self.poly_total {
            return false;
        }
        let s = &self.slots[self.slot_of(gid) as usize];
        s.live && gid - s.poly_base < s.poly_count
    }

    /// Add a slot for a tile (the previous live slot of the tile, if any, is retired). Returns the slot index.
    pub fn add_slot(&mut self, key: TileKey, revision: u32, src: Src<'a>, poly_count: u32) -> u32 {
        if let Some(&old) = self.by_tile.get(&(key.tx, key.ty)) {
            self.slots[old as usize].live = false;
            self.slots[old as usize].conns.clear();
            self.slots[old as usize].conn_first.clear();
            self.slots[old as usize].links.clear();
        }
        let si = self.slots.len() as u32;
        self.slots.push(Slot {
            key,
            revision,
            src,
            live: true,
            poly_base: self.poly_total,
            poly_count,
            conn_first: Vec::new(),
            conns: Vec::new(),
            links: Vec::new(),
        });
        self.poly_total += poly_count;
        self.by_tile.insert((key.tx, key.ty), si);
        si
    }

    /// World corners of polygon `p` of a slot.
    pub fn poly_geo(&self, t: &NavTileView<'_>, p: &Poly) -> PolyGeo {
        let h = t.header;
        let mut g = PolyGeo { v: [[0.0; 3]; 6], n: (p.vert_count as usize).min(6) };
        for k in 0..g.n {
            let q = t.verts.get(p.verts[k] as usize).unwrap_or([0; 3]);
            g.v[k] = self.geo.world(h.tx, h.ty, h.origin_z, [q[0] as i64, q[1] as i64, q[2] as i64]);
        }
        g
    }

    /// The height of the polygon's surface at (x, y) from its detail mesh (the fan of its corners if the point is
    /// on none of the detail triangles).
    pub fn poly_height(&self, t: &NavTileView<'_>, pi: usize, g: &PolyGeo, x: f64, y: f64) -> f64 {
        let q = [x, y, 0.0];
        let h = t.header;
        if let Some(dm) = t.detail_meshes.get(pi) {
            let corner = |k: u8| -> P3 {
                if (k as usize) < g.n {
                    g.v[k as usize]
                } else {
                    let d = t.detail_verts.get(dm.vert_base as usize + k as usize - g.n).unwrap_or([0; 3]);
                    self.geo.world(h.tx, h.ty, h.origin_z, [d[0] as i64, d[1] as i64, d[2] as i64])
                }
            };
            for ti in dm.tri_base..dm.tri_base + dm.tri_count as u32 {
                let Some(tr) = t.detail_tris.get(ti as usize) else { continue };
                if let Some(z) = tri_height(corner(tr.v[0]), corner(tr.v[1]), corner(tr.v[2]), q, 1e-9) {
                    return z;
                }
            }
        }
        for k in 1..g.n.saturating_sub(1) {
            if let Some(z) = tri_height(g.v[0], g.v[k], g.v[k + 1], q, 1e-6) {
                return z;
            }
        }
        // Outside the polygon: the height of the nearest boundary point.
        closest_on_boundary(g, q).2
    }
}

/// The nearest point of a polygon's boundary to q in plan: (point, plan distance squared, height there).
pub fn closest_on_boundary(g: &PolyGeo, q: P3) -> (P3, f64, f64) {
    let mut best = (g.v[0], f64::INFINITY, g.v[0][2]);
    for i in 0..g.n {
        let (a, b) = (g.v[i], g.v[(i + 1) % g.n]);
        let t = seg_t_xy(q, a, b);
        let p = lerp(a, b, t);
        let d = dist2_xy(p, q);
        if d < best.1 {
            best = (p, d, p[2]);
        }
    }
    best
}

/// The closest point of a polygon to q: inside in plan -> (x, y, surface height); else the nearest boundary
/// point. Returns (point, whether q is over the polygon).
pub fn closest_point(m: &ClassMesh<'_>, t: &NavTileView<'_>, pi: usize, g: &PolyGeo, q: P3) -> (P3, bool) {
    if inside_xy(g.verts(), q, 1e-9) {
        ([q[0], q[1], m.poly_height(t, pi, g, q[0], q[1])], true)
    } else {
        (closest_on_boundary(g, q).0, false)
    }
}

/// A portal edge: (poly, edge, lo, hi along the border in global cells, a, b world ends).
type SideEdge = (u32, u8, i64, i64, P3, P3);

/// Portal edges of a slot on one side.
fn side_edges(m: &ClassMesh<'_>, t: &NavTileView<'_>, side: u16) -> Vec<SideEdge> {
    let h = t.header;
    let along = if side.is_multiple_of(2) { 1 } else { 0 };
    let base = [h.tx as i64 * m.geo.tile, h.ty as i64 * m.geo.tile];
    let mut out = Vec::new();
    for (pi, p) in t.polys.iter().enumerate() {
        let n = p.vert_count as usize;
        for e in 0..n {
            if p.neis[e] & NEI_PORTAL == 0 || p.neis[e] & 7 != side {
                continue;
            }
            let qa = t.verts.get(p.verts[e] as usize).unwrap_or([0; 3]);
            let qb = t.verts.get(p.verts[(e + 1) % n] as usize).unwrap_or([0; 3]);
            let (la, lb) = (base[along] + qa[along] as i64, base[along] + qb[along] as i64);
            let wa = m.geo.world(h.tx, h.ty, h.origin_z, [qa[0] as i64, qa[1] as i64, qa[2] as i64]);
            let wb = m.geo.world(h.tx, h.ty, h.origin_z, [qb[0] as i64, qb[1] as i64, qb[2] as i64]);
            out.push((pi as u32, e as u8, la.min(lb), la.max(lb), wa, wb));
        }
    }
    out
}

/// The neighbouring tile across a side (0 -x, 1 +y, 2 +x, 3 -y).
pub fn across(tx: i32, ty: i32, side: u16) -> (i32, i32) {
    match side & 3 {
        0 => (tx - 1, ty),
        1 => (tx, ty + 1),
        2 => (tx + 1, ty),
        _ => (tx, ty - 1),
    }
}

/// Resolve the links of a slot onto the mesh (with `nearest`, which must see every live slot).
pub fn resolve_links(
    m: &ClassMesh<'_>,
    st: &Store<'_, '_>,
    si: u32,
    nearest: &dyn Fn(P3, f64, f64) -> Option<(u32, P3)>,
) -> Vec<LinkEnds> {
    let s = &m.slots[si as usize];
    let t = st.view(s);
    let h = t.header;
    let cs = m.geo.cs();
    let tol = 0.5 + 2.0 * m.geo.ch();
    t.links
        .iter()
        .map(|l| {
            let wa = m.geo.world(h.tx, h.ty, h.origin_z, l.a.map(|v| v as i64));
            let wb = m.geo.world(h.tx, h.ty, h.origin_z, l.b.map(|v| v as i64));
            let r = l.radius as f64 * cs + 2.0 * cs;
            let within = |p: P3| {
                let (tx, ty) = m.geo.tile_of(p[0], p[1]);
                (tx - h.tx).abs() <= LINK_REACH && (ty - h.ty).abs() <= LINK_REACH
            };
            let snap = |p: P3| if within(p) { nearest(p, r, tol) } else { None };
            let (ga, pa) = snap(wa).unwrap_or((NONE, wa));
            let (gb, pb) = snap(wb).unwrap_or((NONE, wb));
            LinkEnds { rec: l, a_gid: ga, b_gid: gb, a: pa, b: pb }
        })
        .collect()
}

/// Compute a slot's connections: shared edges, portals matched by overlap with the live neighbour tiles (same
/// grid line, overlapping span, heights within the class's step + 2 cell heights at the overlap's middle, on the
/// corners' straight edges or on the detail surfaces), and
/// the links of nearby slots that start or end in it.
pub fn build_conns(m: &ClassMesh<'_>, st: &Store<'_, '_>, si: u32) -> (Vec<u32>, Vec<Conn>) {
    let s = &m.slots[si as usize];
    let t = st.view(s);
    let h = t.header;
    let climb = m.class.step_mm as f64 / 1000.0 + 2.0 * m.geo.ch();
    let n = s.poly_count as usize;
    let mut per: Vec<Vec<Conn>> = vec![Vec::new(); n];
    // Portal candidates of the four neighbours, by side of this tile.
    let mut nb_edges: [Option<(u32, Vec<SideEdge>)>; 4] = [None, None, None, None];
    for (side, slot) in nb_edges.iter_mut().enumerate() {
        let (nx, ny) = across(h.tx, h.ty, side as u16);
        if let Some(&ns) = m.by_tile.get(&(nx, ny)) {
            let nt = st.view(&m.slots[ns as usize]);
            *slot = Some((ns, side_edges(m, &nt, (side as u16 + 2) % 4)));
        }
    }
    for (pi, p) in t.polys.iter().enumerate() {
        let g = m.poly_geo(&t, &p);
        let nv = g.n;
        for e in 0..nv {
            let nb = p.neis[e];
            let (va, vb) = (g.v[e], g.v[(e + 1) % nv]);
            if nb == NEI_NONE {
                continue;
            }
            if nb & NEI_PORTAL == 0 {
                let to = s.poly_base + (nb - 1) as u32;
                let mid = lerp(va, vb, 0.5);
                per[pi].push(Conn {
                    to,
                    edge: e as u8,
                    dir: FWD | BACK,
                    link: (NONE, NONE),
                    right: va,
                    left: vb,
                    target: mid,
                });
                continue;
            }
            let side = (nb & 3) as usize;
            let Some((ns, cand)) = &nb_edges[side] else { continue };
            let along = if side.is_multiple_of(2) { 1 } else { 0 };
            let base_al = [h.tx as i64 * m.geo.tile, h.ty as i64 * m.geo.tile][along];
            let qa = t.verts.get(p.verts[e] as usize).unwrap_or([0; 3]);
            let qb = t.verts.get(p.verts[(e + 1) % nv] as usize).unwrap_or([0; 3]);
            let (la, lb) = (base_al + qa[along] as i64, base_al + qb[along] as i64);
            let (alo, ahi) = (la.min(lb), la.max(lb));
            let nslot = &m.slots[*ns as usize];
            for &(npi, _ne, blo, bhi, wa, wb) in cand {
                let (lo, hi) = (alo.max(blo), ahi.min(bhi));
                if hi <= lo {
                    continue;
                }
                let mid = (lo + hi) as f64 / 2.0;
                let z_at = |l0: i64, l1: i64, z0: f64, z1: f64| {
                    let d = (l1 - l0) as f64;
                    if d == 0.0 { z0 } else { z0 + (z1 - z0) * (mid - l0 as f64) / d }
                };
                let wl =
                    |w: P3| ((w[along] * 1000.0 - m.geo.origin_mm[along] as f64) / m.geo.cell_mm as f64).round() as i64;
                let za = z_at(la, lb, va[2], vb[2]);
                let zb = z_at(wl(wa), wl(wb), wa[2], wb[2]);
                // Round CW14: the corners' straight line can be metres off the floor on a slope where the two tiles
                // chose different vertices along their border; the detail surfaces (sampled along their edges)
                // follow the floor, so the two sides are compared there too.
                if (za - zb).abs() > climb {
                    let tm = if lb == la { 0.5 } else { (mid - la as f64) / (lb - la) as f64 };
                    let q = lerp(va, vb, tm);
                    let zda = m.poly_height(&t, pi, &g, q[0], q[1]);
                    let nt = st.view(nslot);
                    let zdb = nt.polys.get(npi as usize).map(|np| {
                        let ng = m.poly_geo(&nt, &np);
                        m.poly_height(&nt, npi as usize, &ng, q[0], q[1])
                    });
                    if zdb.is_none_or(|zdb| (zda - zdb).abs() > climb) {
                        continue;
                    }
                }
                // The overlap on this polygon's edge, oriented va -> vb.
                let tt = |l: i64| if lb == la { 0.0 } else { (l - la) as f64 / (lb - la) as f64 };
                let (t0, t1) = {
                    let (x, y) = (tt(lo), tt(hi));
                    (x.min(y), x.max(y))
                };
                let (right, left) = (lerp(va, vb, t0), lerp(va, vb, t1));
                per[pi].push(Conn {
                    to: nslot.poly_base + npi,
                    edge: e as u8,
                    dir: FWD | BACK,
                    link: (NONE, NONE),
                    right,
                    left,
                    target: lerp(right, left, 0.5),
                });
            }
        }
    }
    // Links of this and nearby slots that touch it.
    let reach = LINK_REACH;
    for dy in -reach..=reach {
        for dx in -reach..=reach {
            let Some(&os) = m.by_tile.get(&(h.tx + dx, h.ty + dy)) else { continue };
            for (li, le) in m.slots[os as usize].links.iter().enumerate() {
                if le.a_gid == NONE || le.b_gid == NONE || le.a_gid == le.b_gid {
                    continue;
                }
                let bidir = le.rec.flags & causeway_format::nav::LINK_BIDIR != 0;
                let link = (os, li as u32);
                if m.is_in(si, le.a_gid) {
                    per[(le.a_gid - s.poly_base) as usize].push(Conn {
                        to: le.b_gid,
                        edge: crate::mesh::LINK_EDGE,
                        dir: FWD | if bidir { BACK } else { 0 },
                        link,
                        right: le.a,
                        left: le.a,
                        target: le.b,
                    });
                }
                if m.is_in(si, le.b_gid) {
                    per[(le.b_gid - s.poly_base) as usize].push(Conn {
                        to: le.a_gid,
                        edge: crate::mesh::LINK_EDGE,
                        dir: BACK | if bidir { FWD } else { 0 },
                        link,
                        right: le.b,
                        left: le.b,
                        target: le.a,
                    });
                }
            }
        }
    }
    let mut first = Vec::with_capacity(n + 1);
    let mut conns = Vec::new();
    for v in per {
        first.push(conns.len() as u32);
        conns.extend(v);
    }
    first.push(conns.len() as u32);
    (first, conns)
}

impl ClassMesh<'_> {
    /// Whether polygon id `gid` belongs to slot `si`.
    #[inline]
    pub fn is_in(&self, si: u32, gid: u32) -> bool {
        let s = &self.slots[si as usize];
        gid >= s.poly_base && gid < s.poly_base + s.poly_count
    }

    /// The connections of a polygon.
    #[inline]
    pub fn conns_of(&self, gid: u32) -> (u32, &[Conn]) {
        let si = self.slot_of(gid);
        let s = &self.slots[si as usize];
        let i = (gid - s.poly_base) as usize;
        match (s.conn_first.get(i), s.conn_first.get(i + 1)) {
            (Some(&a), Some(&b)) => (si, &s.conns[a as usize..b as usize]),
            _ => (si, &[]),
        }
    }

    /// The link a connection traverses.
    pub fn link_of(&self, c: &Conn) -> Option<&LinkEnds> {
        self.slots.get(c.link.0 as usize).and_then(|s| s.links.get(c.link.1 as usize))
    }
}

/// Union-find islands over the live polygons, joined by connections (links only when `active` says so).
pub fn islands(m: &ClassMesh<'_>, active: &dyn Fn(&LinkEnds) -> bool) -> Vec<u32> {
    let n = m.poly_total as usize;
    let mut parent: Vec<u32> = (0..n as u32).collect();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    for s in m.slots.iter().filter(|s| s.live) {
        for i in 0..s.poly_count {
            let a = s.poly_base + i;
            let (c0, c1) = (s.conn_first[i as usize] as usize, s.conn_first[i as usize + 1] as usize);
            for c in &s.conns[c0..c1] {
                if c.dir & FWD == 0 {
                    continue;
                }
                if c.is_link() && !m.link_of(c).is_some_and(active) {
                    continue;
                }
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, c.to));
                if ra != rb {
                    let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
                    parent[hi as usize] = lo;
                }
            }
        }
    }
    let mut out = vec![NONE; n];
    for s in m.slots.iter().filter(|s| s.live) {
        for i in 0..s.poly_count {
            let g = s.poly_base + i;
            out[g as usize] = find(&mut parent, g);
        }
    }
    out
}

/// Strongly connected components over the live polygons (round CW-V1-NAV): polygons that reach each other both
/// ways through connections (links only when `active` says so), each labelled with its lowest polygon id ([`NONE`]
/// for retired ids). An island ([`islands`]) joins polygons through one-way links (a drop off a ledge, a crate top
/// one can jump down from but not up onto) as if they ran both ways; a strong component does not, so a goal on a
/// polygon one cannot get onto is told from one in reach. Iterative Tarjan, deterministic (polygons and their
/// connections in id order).
pub fn strong_components(m: &ClassMesh<'_>, active: &dyn Fn(&LinkEnds) -> bool) -> Vec<u32> {
    let n = m.poly_total as usize;
    let mut out = vec![NONE; n];
    // the directed successors of every live polygon, flattened
    let mut first = vec![0u32; n + 1];
    let mut succ: Vec<u32> = Vec::new();
    let mut live = vec![false; n];
    for s in m.slots.iter().filter(|s| s.live) {
        for i in 0..s.poly_count {
            live[(s.poly_base + i) as usize] = true;
        }
    }
    // slots are in poly_base order: polygon ids come in increasing order, retired ranges between them
    let mut g_next = 0usize;
    for s in m.slots.iter().filter(|s| s.live) {
        for i in 0..s.poly_count {
            let g = (s.poly_base + i) as usize;
            while g_next <= g {
                first[g_next] = succ.len() as u32;
                g_next += 1;
            }
            let (c0, c1) = (s.conn_first[i as usize] as usize, s.conn_first[i as usize + 1] as usize);
            for c in &s.conns[c0..c1] {
                if c.dir & FWD == 0 || (c.to as usize) >= n || !live[c.to as usize] {
                    continue;
                }
                if c.is_link() && !m.link_of(c).is_some_and(active) {
                    continue;
                }
                succ.push(c.to);
            }
        }
    }
    while g_next <= n {
        first[g_next] = succ.len() as u32;
        g_next += 1;
    }
    const UNSEEN: u32 = u32::MAX;
    let mut index = vec![UNSEEN; n];
    let mut low = vec![0u32; n];
    let mut on_stack = vec![false; n];
    let mut stack: Vec<u32> = Vec::new();
    let mut next = 0u32;
    // (polygon, next successor position)
    let mut call: Vec<(u32, u32)> = Vec::new();
    for root in 0..n as u32 {
        if !live[root as usize] || index[root as usize] != UNSEEN {
            continue;
        }
        call.push((root, first[root as usize]));
        index[root as usize] = next;
        low[root as usize] = next;
        next += 1;
        stack.push(root);
        on_stack[root as usize] = true;
        while let Some(top) = call.last_mut() {
            let v = top.0;
            let vi = v as usize;
            if top.1 < first[vi + 1] {
                let w = succ[top.1 as usize];
                top.1 += 1;
                let wi = w as usize;
                if index[wi] == UNSEEN {
                    index[wi] = next;
                    low[wi] = next;
                    next += 1;
                    stack.push(w);
                    on_stack[wi] = true;
                    call.push((w, first[wi]));
                } else if on_stack[wi] {
                    low[vi] = low[vi].min(index[wi]);
                }
                continue;
            }
            call.pop();
            if let Some(&(u, _)) = call.last() {
                low[u as usize] = low[u as usize].min(low[vi]);
            }
            if low[vi] == index[vi] {
                let mut members = Vec::new();
                while let Some(w) = stack.pop() {
                    on_stack[w as usize] = false;
                    members.push(w);
                    if w == v {
                        break;
                    }
                }
                let label = members.iter().copied().min().unwrap_or(v);
                for w in members {
                    out[w as usize] = label;
                }
            }
        }
    }
    out
}

/// Whether a link is usable in the given world state (breach links need their part breached; doors need to be
/// open).
pub fn link_active(rec: &OffMeshLink, breached: &dyn Fn(u32) -> bool, closed_door: &dyn Fn(u32) -> bool) -> bool {
    match LinkKind::from_u8(rec.kind) {
        Some(LinkKind::Breach) => breached(rec.reference),
        Some(LinkKind::Door) => !closed_door(rec.reference),
        _ => rec.flags & causeway_format::nav::LINK_INACTIVE == 0,
    }
}
