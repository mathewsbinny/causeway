//! `HPA0`: the abstract graph for hierarchical path planning over tile portals (docs/reference/file-formats.md 6.3.4,
//! docs/explanation/techniques.md 3.3). Built by the baker from the navmesh tiles (`causeway_runtime::hpa`), read by
//! the run time, recomputed there per tile when a tile is swapped or a link changes state.
//!
//! Payload: a 16-byte header (`class_count`, `entrance_count`, `edge_count`, reserved, all u32), then three
//! sections at 16-byte boundaries: [`HpaClass`] per class (sorted by class id), [`Entrance`] records and
//! [`HpaEdge`] records. A class owns the contiguous ranges its record names. Within a class an entrance `e` has
//! two vertices, `2 e` (side A, in tile (tx_a, ty_a)) and `2 e + 1` (side B, in tile (tx_b, ty_b)); edges join two
//! vertices in the same tile with the cost of the best path between them inside that tile, sorted by
//! (from, to). Crossing an entrance (A <-> B) costs the entrance's `cost_ab` / `cost_ba`.

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at};
use crate::sect;

/// `HPA0`: the abstract graph.
pub const HPA0: ChunkId = ChunkId(*b"HPA0");

/// Entrance kind: a run of portals on the border between tile (tx, ty) and (tx + 1, ty).
pub const ENTRANCE_PORTAL_X: u8 = 0;
/// Entrance kind: a run of portals on the border between tile (tx, ty) and (tx, ty + 1).
pub const ENTRANCE_PORTAL_Y: u8 = 1;
/// Entrance kind: an off-mesh link whose ends lie in different tiles (side A = the owning tile, at its start).
pub const ENTRANCE_LINK: u8 = 2;

/// Entrance flag: crossing from side A to side B is allowed.
pub const CROSS_AB: u8 = 1;
/// Entrance flag: crossing from side B to side A is allowed.
pub const CROSS_BA: u8 = 2;

crate::record! {
    /// One class's ranges (32 bytes).
    pub struct HpaClass(32) {
        /// Agent class id.
        class: u16,
        /// Layer.
        layer: u16,
        /// First entrance.
        entrance_first: u32,
        /// Entrances.
        entrance_count: u32,
        /// First edge.
        edge_first: u32,
        /// Edges.
        edge_count: u32,
        /// Reserved, zero.
        reserved: [u32; 3],
    }
}

crate::record! {
    /// An entrance (64 bytes): two sides, each a polygon in a tile, and the point where the abstract path crosses.
    pub struct Entrance(64) {
        /// [`ENTRANCE_PORTAL_X`], [`ENTRANCE_PORTAL_Y`] or [`ENTRANCE_LINK`].
        kind: u8,
        /// [`CROSS_AB`], [`CROSS_BA`].
        flags: u8,
        /// Portal entrances: the run's index along its border; links: the link index in tile A.
        ord: u16,
        /// Side A tile column.
        tx_a: i32,
        /// Side A tile row.
        ty_a: i32,
        /// Side A polygon (index in its tile).
        poly_a: u32,
        /// Side B tile column.
        tx_b: i32,
        /// Side B tile row.
        ty_b: i32,
        /// Side B polygon (index in its tile).
        poly_b: u32,
        /// Side A point, world millimetres.
        pos_a: [i32; 3],
        /// Side B point, world millimetres.
        pos_b: [i32; 3],
        /// Cost of crossing A -> B (cost units: millimetres weighted by the class's default costs).
        cost_ab: u32,
        /// Cost of crossing B -> A.
        cost_ba: u32,
        /// Link entrances: the tile owning the link, relative to side A's tile (column); 0 for portals.
        owner_dx: i8,
        /// Link entrances: the owning tile's row relative to side A's tile; 0 for portals.
        owner_dy: i8,
        /// Reserved, zero.
        reserved: u16,
    }
}

crate::record! {
    /// A directed intra-tile edge between two vertices of one class (12 bytes).
    pub struct HpaEdge(12) {
        /// From vertex (`2 entrance + side`, class-relative).
        from: u32,
        /// To vertex.
        to: u32,
        /// Cost.
        cost: u32,
    }
}

/// The abstract graph (owned), the writer's input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HpaData {
    /// Per class, sorted by class id.
    pub classes: Vec<HpaClass>,
    /// Entrances, class by class.
    pub entrances: Vec<Entrance>,
    /// Edges, class by class.
    pub edges: Vec<HpaEdge>,
}

/// The abstract graph read in place.
#[derive(Clone, Copy, Debug)]
pub struct HpaView<'a> {
    /// Per class.
    pub classes: Records<'a, HpaClass>,
    /// Entrances.
    pub entrances: Records<'a, Entrance>,
    /// Edges.
    pub edges: Records<'a, HpaEdge>,
}

impl HpaData {
    /// Whether there is nothing to write.
    pub fn is_empty(&self) -> bool {
        self.classes.is_empty()
    }

    /// Encode the payload.
    pub fn encode(&self) -> Vec<u8> {
        let mut h = Vec::new();
        for n in [self.classes.len(), self.entrances.len(), self.edges.len(), 0] {
            h.extend_from_slice(&(n as u32).to_le_bytes());
        }
        let enc = |f: &dyn Fn(&mut Vec<u8>)| {
            let mut v = Vec::new();
            f(&mut v);
            v
        };
        let c = enc(&|v| self.classes.iter().for_each(|r| r.push_to(v)));
        let e = enc(&|v| self.entrances.iter().for_each(|r| r.push_to(v)));
        let g = enc(&|v| self.edges.iter().for_each(|r| r.push_to(v)));
        sect::write(&h, &[&c, &e, &g])
    }
}

impl<'a> HpaView<'a> {
    /// Validate an `HPA0` payload: canonical layout, contiguous class ranges, vertex indices in range, edges
    /// sorted, known kinds, reserved fields zero. (Whether entrances name existing polygons is checked by the run
    /// time against the tiles.)
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        let id = c.id;
        let d = c.data;
        let count = |o| get_at::<u32>(d, o).ok_or_else(|| malformed(id, "header truncated"));
        let (nc, ne, ng) = (count(0)?, count(4)?, count(8)?);
        if count(12)? != 0 {
            return Err(malformed(id, "reserved header field"));
        }
        let sizes = [
            sect::bytes_of(nc, HpaClass::SIZE).ok_or_else(|| malformed(id, "counts"))?,
            sect::bytes_of(ne, Entrance::SIZE).ok_or_else(|| malformed(id, "counts"))?,
            sect::bytes_of(ng, HpaEdge::SIZE).ok_or_else(|| malformed(id, "counts"))?,
        ];
        let (o, total) = sect::layout(16, &sizes).ok_or_else(|| malformed(id, "counts"))?;
        if total != d.len() || !sect::padding_is_zero(d, 16, &o, &sizes) {
            return Err(malformed(id, "length or padding is not canonical"));
        }
        let v = Self {
            classes: Records::new(&d[o[0]..], nc as usize).ok_or_else(|| malformed(id, "classes"))?,
            entrances: Records::new(&d[o[1]..], ne as usize).ok_or_else(|| malformed(id, "entrances"))?,
            edges: Records::new(&d[o[2]..], ng as usize).ok_or_else(|| malformed(id, "edges"))?,
        };
        let (mut next_e, mut next_g) = (0u64, 0u64);
        let mut prev_class: Option<u16> = None;
        for k in v.classes.iter() {
            if prev_class.is_some_and(|p| p >= k.class) || k.reserved != [0; 3] {
                return Err(malformed(id, "class records unsorted or reserved field set"));
            }
            prev_class = Some(k.class);
            if k.entrance_first as u64 != next_e || k.edge_first as u64 != next_g {
                return Err(malformed(id, "class ranges are not contiguous"));
            }
            next_e += k.entrance_count as u64;
            next_g += k.edge_count as u64;
            if next_e > ne as u64 || next_g > ng as u64 {
                return Err(malformed(id, "class range out of bounds"));
            }
            let verts = 2 * k.entrance_count as u64;
            let mut prev: Option<(u32, u32)> = None;
            for i in k.edge_first..k.edge_first + k.edge_count {
                let g = v.edges.get(i as usize).ok_or_else(|| malformed(id, "edge"))?;
                if g.from as u64 >= verts || g.to as u64 >= verts || g.from == g.to {
                    return Err(malformed(id, "edge vertex out of range"));
                }
                if prev.is_some_and(|p| p >= (g.from, g.to)) {
                    return Err(malformed(id, "edges unsorted"));
                }
                prev = Some((g.from, g.to));
            }
            for i in k.entrance_first..k.entrance_first + k.entrance_count {
                let e = v.entrances.get(i as usize).ok_or_else(|| malformed(id, "entrance"))?;
                let owner_ok = e.kind == ENTRANCE_LINK || (e.owner_dx, e.owner_dy) == (0, 0);
                if e.kind > ENTRANCE_LINK || e.flags & !(CROSS_AB | CROSS_BA) != 0 || e.reserved != 0 || !owner_ok {
                    return Err(malformed(id, "entrance kind, flags or reserved field"));
                }
            }
        }
        if next_e != ne as u64 || next_g != ng as u64 {
            return Err(malformed(id, "records not owned by any class"));
        }
        Ok(v)
    }

    /// Copy into owned data.
    pub fn to_owned_data(&self) -> HpaData {
        HpaData { classes: self.classes.to_vec(), entrances: self.entrances.to_vec(), edges: self.edges.to_vec() }
    }
}
