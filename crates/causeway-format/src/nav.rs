//! `.cwnav`: the baked navigation world (docs/reference/file-formats.md, section 3).
//!
//! Chunks (canonical order): `CLAS`, `PART`, `TILE`, `TCAC`, `PTIL` and `BRCH` (since 1.2, round CW5), `HPA0`
//! (since 1.1, round CW3), `AIRF` (since 1.3, round CW8: the air layer, written only when the scene has air
//! classes), `WATR` (since 1.4, round CW7: the water layer's description and transitions, written only when the
//! scene has boat classes), `TACT` (since 1.5, round CW11: the tactical layer, written when the scene has a foot
//! class), `CONC` (round BOT-17: the concealment grid; since 1.6, round CONC-ALL, written for every bake, empty with its
//! reason in `META` `conc_none` when the scene has no ground cover, so a file without it is a stale bake), `META`. Readers skip chunks they do not know (the later rounds' `XLNK`); a different file major version
//! is refused. Every chunk after `CLAS` is optional, so a reader takes files with any combination of `AIRF`,
//! `WATR` and `TACT`.
//!
//! `TILE` records hold one navmesh tile per (layer, tx, ty), stored raw so they are read in place from the mapped
//! file. `TCAC` records hold the tile cache (pre-filter spans with part tags; since round CW5 only the tiles that
//! can change, and payload version 2), compressed with `CWLZ1`, decoded only when a tile is rebuilt. `PTIL` lists
//! the cache records of each part.

use crate::air::{AIRF, AirData, AirView};
use crate::brch::{BRCH, BreachRecord};
use crate::common::{
    AgentClass, CLAS, DestructionGraph, DestructionView, META, PART, check_classes, decode_meta, encode_array,
    encode_meta, record_array,
};
use crate::conc::{CONC, ConcData, ConcView};
use crate::container::ChunkId;
use crate::container::{Container, ContainerWriter, FormatError, malformed};
use crate::hpa::{HPA0, HpaData, HpaView};
use crate::le::{Record, Records, push_all};
use crate::ptil::{PTIL, PartTiles, PartTilesView};
use crate::sect;
use crate::tact::{TACT, TactData, TactView};
use crate::tiles::{OwnedTileRecord, TileKey, TileSet, write_tile_set};
use crate::watr::{WATR, WaterData, WaterView};

/// File magic.
pub const MAGIC: [u8; 4] = *b"CWNV";
/// Format major version this crate reads and writes.
pub const MAJOR: u16 = 1;
/// Format minor version this crate writes (1: the `HPA0` abstract graph, round CW3; 2: `PTIL` and cache payload
/// version 2, round CW5; 3: the `AIRF` air layer, round CW8; 4: the `WATR` chunk and coarse cache records in fine
/// heights (`height_div`), round CW7; 5: the `TACT` tactical layer, round CW11; 6: `CONC` in every file, round
/// CONC-ALL: a 1.6 file without it is refused, an older one without it is stale, [`NavView::stale_reason`]). Every
/// file is written at this
/// version (since CW7: coarse cache records changed for every bake with vehicle classes, so ground-only files are not
/// CW5's bytes anyway).
pub const MINOR: u16 = 6;
/// The first minor version whose files always carry `CONC` (round CONC-ALL).
pub const MINOR_CONC_ALWAYS: u16 = 6;
/// `TILE`: navmesh tiles.
pub const TILE: ChunkId = ChunkId(*b"TILE");
/// `TCAC`: the tile cache.
pub const TCAC: ChunkId = ChunkId(*b"TCAC");
/// Payload layout version of [`NavTile`].
pub const NAV_TILE_VERSION: u8 = 1;
/// Payload layout version of [`CacheTile`].
pub const CACHE_TILE_VERSION: u8 = 2;
/// Tile-cache payload version 1 (rounds CW1-CW4: span records as they are), still read.
pub const CACHE_TILE_VERSION_1: u8 = 1;
/// Maximum vertices per polygon.
pub const MAX_POLY_VERTS: usize = 6;
/// Neighbour value: no neighbour (a wall).
pub const NEI_NONE: u16 = 0;
/// Neighbour flag: the edge is a portal to the neighbouring tile; the low 3 bits give the side (0 = -x, 1 = +y,
/// 2 = +x, 3 = -y).
pub const NEI_PORTAL: u16 = 0x8000;

/// Area id: not walkable (too steep, no-nav, ladder geometry).
pub const AREA_NULL: u8 = 0;
/// Area id: walkable ground.
pub const AREA_GROUND: u8 = 1;
/// Area id: walkable by infantry only (vehicle classes treat it as solid).
pub const AREA_WALK_ONLY: u8 = 2;
/// Area id (polygons only): shallow water, deeper than 0 and at most the class's wading / fording depth.
pub const AREA_SHALLOW: u8 = 3;
/// Area id (tile-cache spans only): a water surface marker. Not solid; the pipeline measures water depth from it.
pub const AREA_WATER_SURFACE: u8 = 0x7F;
/// Area id (tile-cache spans only, since round CW7): a water-blocker solid (a boom, a net: `PieceKind::WaterBlocker`).
/// Solid for boat classes only; ground classes ignore it.
pub const AREA_WATER_BLOCKER: u8 = 0x7E;

/// Polygon flag: the clearance fits the class standing (full height).
pub const POLY_STAND: u16 = 1;
/// Polygon flag: the clearance fits crouching, not standing.
pub const POLY_CROUCH: u16 = 2;
/// Polygon flag: the clearance fits lying prone only.
pub const POLY_PRONE: u16 = 4;

/// Detail-triangle flag bit `k` (k = 0..3): edge `v[k] -> v[(k + 1) % 3]` lies on the polygon's boundary.
pub const DETAIL_EDGE_BOUNDARY: u8 = 1;

crate::record! {
    /// Header of a navmesh tile payload (48 bytes). Vertex coordinates are cells from the tile's corner
    /// (x, y in `cell_mm`, z in `cell_h_mm` above `origin_z`).
    pub struct NavTileHeader(48) {
        /// Layer.
        layer: u16,
        /// Agent class id.
        class: u16,
        /// Tile column.
        tx: i32,
        /// Tile row.
        ty: i32,
        /// Z of vertex z = 0, in cell heights above the class origin.
        origin_z: i32,
        /// Vertices.
        vert_count: u32,
        /// Polygons.
        poly_count: u32,
        /// Detail sub-meshes (0 or `poly_count`).
        detail_mesh_count: u32,
        /// Detail vertices.
        detail_vert_count: u32,
        /// Detail triangles.
        detail_tri_count: u32,
        /// BV-tree nodes.
        bv_node_count: u32,
        /// Off-mesh links.
        link_count: u32,
        /// Reserved, zero.
        reserved: u32,
    }
}

crate::record! {
    /// A navmesh polygon (32 bytes).
    pub struct Poly(32) {
        /// Vertex indices (first `vert_count` used, rest zero).
        verts: [u16; 6],
        /// Per edge: [`NEI_NONE`], 1 + neighbour polygon index, or [`NEI_PORTAL`] | side.
        neis: [u16; 6],
        /// Number of vertices (3..=6).
        vert_count: u8,
        /// Area id (cost class).
        area: u8,
        /// Flags (walk, crouch, prone, ...).
        flags: u16,
        /// Destructible part that carries this polygon (index into `PART` parts), or `0xFFFF` for static.
        part: u16,
        /// Reserved, zero.
        reserved: u16,
    }
}

crate::record! {
    /// Detail sub-mesh of one polygon (12 bytes).
    pub struct DetailMesh(12) {
        /// First detail vertex.
        vert_base: u32,
        /// First detail triangle.
        tri_base: u32,
        /// Detail vertices.
        vert_count: u16,
        /// Detail triangles.
        tri_count: u16,
    }
}

crate::record! {
    /// A detail triangle (4 bytes): indices < poly vert count are polygon vertices, the rest detail vertices.
    pub struct DetailTri(4) {
        /// Corner indices.
        v: [u8; 3],
        /// Edge flags.
        flags: u8,
    }
}

crate::record! {
    /// A BV-tree node (16 bytes): bounds in cells; `index` >= 0 is a polygon, < 0 is minus the escape offset.
    pub struct BvNode(16) {
        /// Minimum corner.
        min: [u16; 3],
        /// Maximum corner.
        max: [u16; 3],
        /// Polygon index or negative escape offset.
        index: i32,
    }
}

/// Off-mesh link kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum LinkKind {
    /// Ladder.
    Ladder = 1,
    /// Jump up a ledge.
    JumpUp = 2,
    /// Drop down a ledge.
    Drop = 3,
    /// Through a destructible part once destroyed (starts inactive).
    Breach = 4,
    /// Door.
    Door = 5,
    /// Parachute: from an air class's drop point down onto the ground mesh (round CW8; made at run time by
    /// `causeway_runtime::air`, never stored in a `TILE`).
    Parachute = 6,
}

impl LinkKind {
    /// From the stored byte.
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            1 => Self::Ladder,
            2 => Self::JumpUp,
            3 => Self::Drop,
            4 => Self::Breach,
            5 => Self::Door,
            6 => Self::Parachute,
            _ => return None,
        })
    }
    /// Lower-case name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Ladder => "ladder",
            Self::JumpUp => "jump_up",
            Self::Drop => "drop",
            Self::Breach => "breach",
            Self::Door => "door",
            Self::Parachute => "parachute",
        }
    }
}

/// Link flag: traversable both ways.
pub const LINK_BIDIR: u8 = 1;
/// Link flag: inactive until an event activates it (breach links).
pub const LINK_INACTIVE: u8 = 2;

/// `reference` of a link the baker generated from the geometry (round BOT-PERF-2: jump links), not authored in the
/// scene: a tile rebuild computes these again instead of keeping the baked ones.
pub const LINK_REF_GENERATED: u32 = u32::MAX;

/// Whether a link is a generated jump link ([`LINK_REF_GENERATED`], kind [`LinkKind::JumpUp`]).
pub fn generated_jump(kind: u8, reference: u32) -> bool {
    kind == LinkKind::JumpUp as u8 && reference == LINK_REF_GENERATED
}

crate::record! {
    /// An off-mesh link (32 bytes); ends in tile-local cells (they may lie outside the tile).
    pub struct OffMeshLink(32) {
        /// Start.
        a: [i32; 3],
        /// End.
        b: [i32; 3],
        /// Radius in cells.
        radius: u16,
        /// [`LinkKind`] as a byte.
        kind: u8,
        /// [`LINK_BIDIR`], [`LINK_INACTIVE`].
        flags: u8,
        /// Kind-specific reference (part index for breaches, door / ladder id).
        reference: u32,
    }
}

/// A navmesh tile (owned).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavTile {
    /// Header (counts are recomputed on encode).
    pub header: NavTileHeader,
    /// Vertices.
    pub verts: Vec<[u16; 3]>,
    /// Polygons.
    pub polys: Vec<Poly>,
    /// Detail sub-meshes.
    pub detail_meshes: Vec<DetailMesh>,
    /// Detail vertices.
    pub detail_verts: Vec<[u16; 3]>,
    /// Detail triangles.
    pub detail_tris: Vec<DetailTri>,
    /// BV tree.
    pub bv_nodes: Vec<BvNode>,
    /// Off-mesh links.
    pub links: Vec<OffMeshLink>,
}

/// A navmesh tile read in place.
#[derive(Clone, Copy, Debug)]
pub struct NavTileView<'a> {
    /// Header.
    pub header: NavTileHeader,
    /// Vertices.
    pub verts: Records<'a, [u16; 3]>,
    /// Polygons.
    pub polys: Records<'a, Poly>,
    /// Detail sub-meshes.
    pub detail_meshes: Records<'a, DetailMesh>,
    /// Detail vertices.
    pub detail_verts: Records<'a, [u16; 3]>,
    /// Detail triangles.
    pub detail_tris: Records<'a, DetailTri>,
    /// BV tree.
    pub bv_nodes: Records<'a, BvNode>,
    /// Off-mesh links.
    pub links: Records<'a, OffMeshLink>,
}

fn sec<'a, T: Record + 'a>(id: ChunkId, d: &'a [u8], off: usize, n: u32) -> Result<Records<'a, T>, FormatError> {
    d.get(off..).and_then(|b| Records::new(b, n as usize)).ok_or_else(|| malformed(id, "section out of range"))
}

fn nav_sizes(h: &NavTileHeader) -> Option<[usize; 7]> {
    Some([
        sect::bytes_of(h.vert_count, 6)?,
        sect::bytes_of(h.poly_count, Poly::SIZE)?,
        sect::bytes_of(h.detail_mesh_count, DetailMesh::SIZE)?,
        sect::bytes_of(h.detail_vert_count, 6)?,
        sect::bytes_of(h.detail_tri_count, DetailTri::SIZE)?,
        sect::bytes_of(h.bv_node_count, BvNode::SIZE)?,
        sect::bytes_of(h.link_count, OffMeshLink::SIZE)?,
    ])
}

impl NavTile {
    /// Encode the payload (header counts filled in).
    pub fn encode(&self) -> Vec<u8> {
        let mut h = self.header;
        h.vert_count = self.verts.len() as u32;
        h.poly_count = self.polys.len() as u32;
        h.detail_mesh_count = self.detail_meshes.len() as u32;
        h.detail_vert_count = self.detail_verts.len() as u32;
        h.detail_tri_count = self.detail_tris.len() as u32;
        h.bv_node_count = self.bv_nodes.len() as u32;
        h.link_count = self.links.len() as u32;
        let mut hb = Vec::new();
        h.push_to(&mut hb);
        sect::write(
            &hb,
            &[
                &encode_array(&self.verts),
                &encode_array(&self.polys),
                &encode_array(&self.detail_meshes),
                &encode_array(&self.detail_verts),
                &encode_array(&self.detail_tris),
                &encode_array(&self.bv_nodes),
                &encode_array(&self.links),
            ],
        )
    }

    /// The tile record for this tile (stored raw, readable in place).
    pub fn to_record(&self, revision: u32) -> OwnedTileRecord {
        let key = TileKey { layer: self.header.layer, tx: self.header.tx, ty: self.header.ty };
        OwnedTileRecord::encode(key, NAV_TILE_VERSION, revision, &self.encode(), crate::tiles::CODEC_NONE)
    }
}

impl<'a> NavTileView<'a> {
    /// Validate a navmesh tile payload: canonical size, every index in range.
    pub fn parse(d: &'a [u8]) -> Result<Self, FormatError> {
        let bad = |w: &str| malformed(TILE, w.to_string());
        if d.len() < NavTileHeader::SIZE {
            return Err(bad("tile header truncated"));
        }
        let h = NavTileHeader::read(d);
        if h.reserved != 0 {
            return Err(bad("tile header reserved field"));
        }
        let sizes = nav_sizes(&h).ok_or_else(|| bad("tile counts overflow"))?;
        let (o, total) = sect::layout(NavTileHeader::SIZE, &sizes).ok_or_else(|| bad("tile counts overflow"))?;
        if total != d.len() || !sect::padding_is_zero(d, NavTileHeader::SIZE, &o, &sizes) {
            return Err(bad("tile length or padding is not canonical"));
        }
        let v = Self {
            header: h,
            verts: sec(TILE, d, o[0], h.vert_count)?,
            polys: sec(TILE, d, o[1], h.poly_count)?,
            detail_meshes: sec(TILE, d, o[2], h.detail_mesh_count)?,
            detail_verts: sec(TILE, d, o[3], h.detail_vert_count)?,
            detail_tris: sec(TILE, d, o[4], h.detail_tri_count)?,
            bv_nodes: sec(TILE, d, o[5], h.bv_node_count)?,
            links: sec(TILE, d, o[6], h.link_count)?,
        };
        for p in v.polys.iter() {
            let n = p.vert_count as usize;
            if !(3..=MAX_POLY_VERTS).contains(&n) {
                return Err(bad("polygon vertex count"));
            }
            if p.verts[..n].iter().any(|&i| i as u32 >= h.vert_count) {
                return Err(bad("polygon vertex index"));
            }
            for &e in &p.neis[..n] {
                if e & NEI_PORTAL == 0 && e != NEI_NONE && (e - 1) as u32 >= h.poly_count {
                    return Err(bad("polygon neighbour index"));
                }
            }
            if p.reserved != 0 || p.verts[n..].iter().chain(&p.neis[n..]).any(|&x| x != 0) {
                return Err(bad("polygon unused fields must be zero"));
            }
        }
        if h.detail_mesh_count != 0 && h.detail_mesh_count != h.poly_count {
            return Err(bad("detail mesh count"));
        }
        for (i, m) in v.detail_meshes.iter().enumerate() {
            let pv = v.polys.get(i).map_or(0, |p| p.vert_count as u32);
            if m.vert_base as u64 + m.vert_count as u64 > h.detail_vert_count as u64
                || m.tri_base as u64 + m.tri_count as u64 > h.detail_tri_count as u64
            {
                return Err(bad("detail mesh range"));
            }
            for t in m.tri_base..m.tri_base + m.tri_count as u32 {
                let t = v.detail_tris.get(t as usize).ok_or_else(|| bad("detail tri"))?;
                if t.v.iter().any(|&k| k as u32 >= pv + m.vert_count as u32) {
                    return Err(bad("detail triangle index"));
                }
            }
        }
        let nb = h.bv_node_count as i64;
        for (i, n) in v.bv_nodes.iter().enumerate() {
            let ok = if n.index >= 0 { (n.index as u32) < h.poly_count } else { i as i64 - n.index as i64 <= nb };
            if !ok {
                return Err(bad("BV node index"));
            }
        }
        for l in v.links.iter() {
            if matches!(LinkKind::from_u8(l.kind), None | Some(LinkKind::Parachute))
                || l.flags & !(LINK_BIDIR | LINK_INACTIVE) != 0
            {
                return Err(bad("link kind or flags"));
            }
        }
        Ok(v)
    }

    /// View a payload that was validated before (by [`Self::parse`] or [`check_nav_record`]): only the section
    /// offsets are computed, O(1). Still memory-safe on any input (every record read is bounds-checked); a payload
    /// that was not validated may give wrong indices, never a panic in the view itself.
    pub fn parse_trusted(d: &'a [u8]) -> Option<Self> {
        if d.len() < NavTileHeader::SIZE {
            return None;
        }
        let h = NavTileHeader::read(d);
        let sizes = nav_sizes(&h)?;
        let (o, total) = sect::layout(NavTileHeader::SIZE, &sizes)?;
        if total != d.len() {
            return None;
        }
        Some(Self {
            header: h,
            verts: Records::new(d.get(o[0]..)?, h.vert_count as usize)?,
            polys: Records::new(d.get(o[1]..)?, h.poly_count as usize)?,
            detail_meshes: Records::new(d.get(o[2]..)?, h.detail_mesh_count as usize)?,
            detail_verts: Records::new(d.get(o[3]..)?, h.detail_vert_count as usize)?,
            detail_tris: Records::new(d.get(o[4]..)?, h.detail_tri_count as usize)?,
            bv_nodes: Records::new(d.get(o[5]..)?, h.bv_node_count as usize)?,
            links: Records::new(d.get(o[6]..)?, h.link_count as usize)?,
        })
    }

    /// Copy into an owned tile.
    pub fn to_owned_tile(&self) -> NavTile {
        NavTile {
            header: self.header,
            verts: self.verts.to_vec(),
            polys: self.polys.to_vec(),
            detail_meshes: self.detail_meshes.to_vec(),
            detail_verts: self.detail_verts.to_vec(),
            detail_tris: self.detail_tris.to_vec(),
            bv_nodes: self.bv_nodes.to_vec(),
            links: self.links.to_vec(),
        }
    }
}

crate::record! {
    /// Header of a tile-cache payload (32 bytes). The grid includes a border of `border` cells on each side.
    pub struct CacheTileHeader(32) {
        /// Rasterisation group (classes that share one voxelisation).
        layer: u16,
        /// Height subdivisions (since file 1.4, round CW7): 0 for a record in its own class's cell heights; `k >= 2`
        /// for a coarse record whose heights are in the rasterising class's cell heights, `k` per cell height of the
        /// record's class (the climb test then sees the fine heights).
        height_div: u16,
        /// Tile column.
        tx: i32,
        /// Tile row.
        ty: i32,
        /// Columns, border included.
        width: u16,
        /// Rows, border included.
        height: u16,
        /// Border cells on each side.
        border: u16,
        /// Reserved, zero.
        reserved1: u16,
        /// Z of span height 0, in cell heights above the class origin.
        origin_z: i32,
        /// Spans.
        span_count: u32,
        /// Extra part tags.
        overflow_count: u32,
    }
}

/// Span flag: the span belongs to a later state and starts inactive.
pub const SPAN_INACTIVE: u8 = 0x80;

crate::record! {
    /// A solid span in a cache column (8 bytes), bottom to top within a column.
    pub struct CacheSpan(8) {
        /// Bottom, cell heights above `origin_z`.
        smin: u16,
        /// Top, cell heights above `origin_z`.
        smax: u16,
        /// Destructible part that produced it (index into `PART` parts), or `0xFFFF` for static.
        part: u16,
        /// Part state that shows it (0 = intact).
        state: u8,
        /// Area id in the low 7 bits; [`SPAN_INACTIVE`] on top.
        area: u8,
    }
}

crate::record! {
    /// An extra part tag of a span merged from several parts (8 bytes).
    pub struct SpanPart(8) {
        /// Span index.
        span: u32,
        /// Part index.
        part: u16,
        /// Part state.
        state: u8,
        /// Reserved, zero.
        reserved: u8,
    }
}

/// A tile-cache tile (owned).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CacheTile {
    /// Header (counts recomputed on encode).
    pub header: CacheTileHeader,
    /// `width * height + 1` prefix indices: the spans of column `c` are `spans[columns[c]..columns[c + 1]]`.
    pub columns: Vec<u32>,
    /// Spans.
    pub spans: Vec<CacheSpan>,
    /// Extra part tags, sorted by span.
    pub overflow: Vec<SpanPart>,
}

/// A tile-cache tile viewed over decoded bytes.
#[derive(Clone, Copy, Debug)]
pub struct CacheTileView<'a> {
    /// Header.
    pub header: CacheTileHeader,
    /// Column prefix indices.
    pub columns: Records<'a, u32>,
    /// Spans.
    pub spans: Records<'a, CacheSpan>,
    /// Extra part tags.
    pub overflow: Records<'a, SpanPart>,
}

impl CacheTile {
    /// Encode the payload, version [`CACHE_TILE_VERSION`] ([`crate::spancodec`]; header counts filled in).
    pub fn encode(&self) -> Vec<u8> {
        crate::spancodec::encode(self)
    }

    /// Encode the payload as version 1 (span records as they are; read through [`CacheTileView`]).
    pub fn encode_v1(&self) -> Vec<u8> {
        let mut h = self.header;
        h.span_count = self.spans.len() as u32;
        h.overflow_count = self.overflow.len() as u32;
        let mut hb = Vec::new();
        h.push_to(&mut hb);
        let mut cols = Vec::new();
        push_all(&mut cols, &self.columns);
        sect::write(&hb, &[&cols, &encode_array(&self.spans), &encode_array(&self.overflow)])
    }

    /// The spans of column (x, y), border included.
    pub fn column(&self, x: u16, y: u16) -> impl Iterator<Item = CacheSpan> + '_ {
        let c = y as usize * self.header.width as usize + x as usize;
        let a = self.columns.get(c).copied().unwrap_or(0) as usize;
        let b = self.columns.get(c + 1).copied().unwrap_or(0) as usize;
        self.spans.get(a..b).unwrap_or(&[]).iter().copied()
    }

    /// The tile record for this cache tile (compressed).
    pub fn to_record(&self, revision: u32) -> OwnedTileRecord {
        let key = TileKey { layer: self.header.layer, tx: self.header.tx, ty: self.header.ty };
        OwnedTileRecord::encode(key, CACHE_TILE_VERSION, revision, &self.encode(), crate::tiles::CODEC_LZ)
    }
}

impl<'a> CacheTileView<'a> {
    /// Validate a decoded tile-cache payload.
    pub fn parse(d: &'a [u8]) -> Result<Self, FormatError> {
        let bad = |w: &str| malformed(TCAC, w.to_string());
        if d.len() < CacheTileHeader::SIZE {
            return Err(bad("cache header truncated"));
        }
        let h = CacheTileHeader::read(d);
        if h.height_div == 1 || h.reserved1 != 0 {
            return Err(bad("cache header reserved field"));
        }
        let ncol = h.width as u32 * h.height as u32 + 1;
        let sizes = [
            sect::bytes_of(ncol, 4).ok_or_else(|| bad("cache counts"))?,
            sect::bytes_of(h.span_count, CacheSpan::SIZE).ok_or_else(|| bad("cache counts"))?,
            sect::bytes_of(h.overflow_count, SpanPart::SIZE).ok_or_else(|| bad("cache counts"))?,
        ];
        let (o, total) = sect::layout(CacheTileHeader::SIZE, &sizes).ok_or_else(|| bad("cache counts"))?;
        if total != d.len() || !sect::padding_is_zero(d, CacheTileHeader::SIZE, &o, &sizes) {
            return Err(bad("cache length or padding is not canonical"));
        }
        let v = Self {
            header: h,
            columns: Records::new(&d[o[0]..], ncol as usize).ok_or_else(|| bad("columns"))?,
            spans: Records::new(&d[o[1]..], h.span_count as usize).ok_or_else(|| bad("spans"))?,
            overflow: Records::new(&d[o[2]..], h.overflow_count as usize).ok_or_else(|| bad("overflow"))?,
        };
        let mut prev = 0u32;
        for (i, c) in v.columns.iter().enumerate() {
            if (i == 0 && c != 0) || c < prev || c > h.span_count {
                return Err(bad("column index"));
            }
            prev = c;
        }
        if prev != h.span_count {
            return Err(bad("last column index"));
        }
        let mut prev_span = 0u32;
        for s in v.overflow.iter() {
            if s.span >= h.span_count || s.span < prev_span {
                return Err(bad("overflow span index"));
            }
            prev_span = s.span;
        }
        Ok(v)
    }

    /// The spans of column (x, y), border included.
    pub fn column(&self, x: u16, y: u16) -> impl Iterator<Item = CacheSpan> + '_ {
        let c = y as usize * self.header.width as usize + x as usize;
        let a = self.columns.get(c).unwrap_or(0) as usize;
        let b = self.columns.get(c + 1).unwrap_or(0) as usize;
        (a..b).filter_map(move |i| self.spans.get(i))
    }

    /// Copy into an owned tile.
    pub fn to_owned_tile(&self) -> CacheTile {
        CacheTile {
            header: self.header,
            columns: self.columns.to_vec(),
            spans: self.spans.to_vec(),
            overflow: self.overflow.to_vec(),
        }
    }
}

/// A `.cwnav` file (owned), the writer's input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavData {
    /// Hash of scene + settings + baker version.
    pub source_hash: [u8; 16],
    /// Agent classes.
    pub classes: Vec<AgentClass>,
    /// Destruction graph.
    pub parts: DestructionGraph,
    /// Navmesh tile records.
    pub tiles: Vec<OwnedTileRecord>,
    /// Tile-cache records.
    pub cache: Vec<OwnedTileRecord>,
    /// Part -> cache records (`PTIL`, written when not empty).
    pub part_tiles: PartTiles,
    /// Breach candidates (`BRCH`, written when not empty).
    pub breach: Vec<BreachRecord>,
    /// The abstract graph (`HPA0`, written when not empty).
    pub hpa: HpaData,
    /// The air layer (`AIRF`, written when not empty).
    pub air: AirData,
    /// The water layer's description and transitions (`WATR`, written when not empty).
    pub water: WaterData,
    /// The tactical layer (`TACT`, written when not empty; round CW11).
    pub tact: TactData,
    /// The concealment layer (`CONC`, round BOT-17; written for every file since 1.6, round CONC-ALL: empty when the
    /// scene has no ground cover, with the reason in `META` `conc_none`).
    pub conc: ConcData,
    /// Provenance.
    pub meta: Vec<(String, String)>,
}

impl NavData {
    /// The file bytes, canonical and reproducible.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = ContainerWriter::new(MAGIC, MAJOR, MINOR, self.source_hash);
        w.add(CLAS, 1, 0, encode_array(&self.classes));
        w.add(PART, 1, 0, self.parts.encode());
        w.add(TILE, 1, 0, write_tile_set(&self.tiles));
        w.add(TCAC, 1, 0, write_tile_set(&self.cache));
        if !self.part_tiles.is_empty() {
            w.add(PTIL, 1, 0, self.part_tiles.encode());
        }
        if !self.breach.is_empty() {
            w.add(BRCH, 1, 0, crate::brch::encode(&self.breach));
        }
        if !self.hpa.is_empty() {
            w.add(HPA0, 1, 0, self.hpa.encode());
        }
        if !self.air.is_empty() {
            w.add(AIRF, 1, 0, self.air.encode());
        }
        if !self.water.is_empty() {
            w.add(WATR, 1, 0, self.water.encode());
        }
        if !self.tact.is_empty() {
            w.add(TACT, 1, 0, self.tact.encode());
        }
        w.add(CONC, 1, 0, self.conc.encode());
        w.add(META, 1, 0, encode_meta(&self.meta));
        w.finish()
    }
}

/// A validated `.cwnav` over borrowed (typically memory-mapped) bytes.
#[derive(Clone, Debug)]
pub struct NavView<'a> {
    /// The container.
    pub container: Container<'a>,
    /// Agent classes.
    pub classes: Records<'a, AgentClass>,
    /// Destruction graph.
    pub parts: DestructionView<'a>,
    /// Navmesh tiles.
    pub tiles: TileSet<'a>,
    /// Tile cache.
    pub cache: TileSet<'a>,
    /// The abstract graph, if the file has one.
    pub hpa: Option<HpaView<'a>>,
    /// Part -> cache records, if the file has the index.
    pub part_tiles: Option<PartTilesView<'a>>,
    /// Breach candidates (empty if the file has none).
    pub breach: Records<'a, BreachRecord>,
    /// The air layer, if the file has one.
    pub air: Option<AirView<'a>>,
    /// The water layer's description and transitions, if the file has them.
    pub water: Option<WaterView<'a>>,
    /// The tactical layer, if the file has one (round CW11).
    pub tact: Option<TactView<'a>>,
    /// The concealment layer, if the file has one (round BOT-17).
    pub conc: Option<ConcView<'a>>,
}

impl<'a> NavView<'a> {
    /// Validate a whole file once: container, known chunks' versions and structure, every navmesh tile.
    /// Tile-cache records are checked structurally here and decoded only on use ([`Self::cache_tile`]).
    pub fn open(bytes: &'a [u8]) -> Result<Self, FormatError> {
        let container = Container::parse(bytes, MAGIC, MAJOR)?;
        let ch = container.require(CLAS)?;
        ch.require_major(1)?;
        let classes = record_array::<AgentClass>(ch)?;
        check_classes(CLAS, &classes)?;
        let parts = match container.chunk(PART) {
            Some(c) => {
                c.require_major(1)?;
                DestructionView::parse(c)?
            }
            None => DestructionView::empty(),
        };
        let set = |id| -> Result<TileSet<'a>, FormatError> {
            match container.chunk(id) {
                Some(c) => {
                    c.require_major(1)?;
                    TileSet::parse(c)
                }
                None => Ok(TileSet::empty(id)),
            }
        };
        let tiles = set(TILE)?;
        let cache = set(TCAC)?;
        let hpa = match container.chunk(HPA0) {
            Some(c) => {
                c.require_major(1)?;
                Some(HpaView::parse(c)?)
            }
            None => None,
        };
        let air = match container.chunk(AIRF) {
            Some(c) => {
                c.require_major(1)?;
                Some(AirView::parse(c)?)
            }
            None => None,
        };
        if let Some(m) = container.chunk(META) {
            decode_meta(m)?;
        }
        let part_tiles = match container.chunk(PTIL) {
            Some(c) => {
                c.require_major(1)?;
                Some(PartTilesView::parse(c, parts.parts.len(), cache.len())?)
            }
            None => None,
        };
        let breach = match container.chunk(BRCH) {
            Some(c) => {
                c.require_major(1)?;
                crate::brch::parse(c, parts.parts.len())?
            }
            None => Records::empty(),
        };
        let water = match container.chunk(WATR) {
            Some(c) => {
                c.require_major(1)?;
                let ids: Vec<u16> = classes.iter().map(|c| c.id).collect();
                Some(WaterView::parse(c, &ids)?)
            }
            None => None,
        };
        let tact = match container.chunk(TACT) {
            Some(c) => {
                c.require_major(1)?;
                Some(TactView::parse(c)?)
            }
            None => None,
        };
        let conc = match container.chunk(CONC) {
            Some(c) => Some(ConcView::parse(c)?),
            // since 1.6 every bake writes `CONC` (round CONC-ALL): one without it lost it
            None if container.header.minor >= MINOR_CONC_ALWAYS => return Err(FormatError::MissingChunk { id: CONC }),
            None => None,
        };
        let v = Self { container, classes, parts, tiles, cache, hpa, part_tiles, breach, air, water, tact, conc };
        if let Some(a) = &v.air {
            for k in a.classes.iter() {
                if !v.classes.iter().any(|c| c.id == k.class && c.layer == k.layer && c.domain == k.domain) {
                    return Err(malformed(AIRF, "air class not in CLAS"));
                }
            }
        }
        for r in v.tiles.iter() {
            if r.payload_version != NAV_TILE_VERSION || r.codec != crate::tiles::CODEC_NONE {
                return Err(malformed(TILE, "tile payload version or codec"));
            }
            v.check_tile_key(r.key, &NavTileView::parse(r.stored)?.header)?;
        }
        for r in v.cache.iter() {
            if r.payload_version != CACHE_TILE_VERSION && r.payload_version != CACHE_TILE_VERSION_1 {
                return Err(malformed(TCAC, "cache payload version"));
            }
        }
        Ok(v)
    }

    /// Why this file is a stale bake, if it is (round CONC-ALL): it has no concealment layer (`CONC`), so it was
    /// baked before every bake carried one (`.cwnav` 1.6) and an empty layer cannot be told from a lost one.
    /// causeway-runtime's `World::load` refuses such a file; re-bake it from its scene.
    pub fn stale_reason(&self) -> Option<String> {
        self.conc.is_none().then(|| {
            format!(
                "stale bake: .cwnav {}.{} without the concealment layer (CONC); every bake since {MAJOR}.{MINOR_CONC_ALWAYS} \
                 carries one (empty with a reason when the level has no ground cover); re-bake it",
                self.container.header.major, self.container.header.minor
            )
        })
    }

    fn check_tile_key(&self, key: TileKey, h: &NavTileHeader) -> Result<(), FormatError> {
        if (h.layer, h.tx, h.ty) != (key.layer, key.tx, key.ty) {
            return Err(malformed(TILE, "tile header does not match its directory entry"));
        }
        if !self.classes.iter().any(|c| c.id == h.class && c.layer == h.layer) {
            return Err(malformed(TILE, "tile class / layer not in CLAS"));
        }
        Ok(())
    }

    /// The navmesh tile at a key, read in place (validated at open).
    pub fn tile(&self, key: TileKey) -> Option<NavTileView<'a>> {
        self.tiles.get(key).and_then(|r| NavTileView::parse(r.stored).ok())
    }

    /// Decode the tile-cache record at a key.
    pub fn cache_tile(&self, key: TileKey) -> Option<Result<CacheTile, FormatError>> {
        self.cache.get(key).map(|r| decode_cache_payload(r.payload_version, &r.raw(TCAC)?))
    }

    /// Provenance entries.
    pub fn meta(&self) -> Vec<(String, String)> {
        self.container.chunk(META).and_then(|m| decode_meta(m).ok()).unwrap_or_default()
    }

    /// Copy everything known into an owned [`NavData`] (unknown chunks are dropped).
    pub fn to_owned_data(&self) -> NavData {
        NavData {
            source_hash: self.container.header.source_hash,
            classes: self.classes.to_vec(),
            parts: self.parts.to_owned_graph(),
            tiles: self.tiles.iter().map(|r| r.to_owned_record()).collect(),
            cache: self.cache.iter().map(|r| r.to_owned_record()).collect(),
            part_tiles: self.part_tiles.map(|p| p.to_owned_index()).unwrap_or_default(),
            breach: self.breach.to_vec(),
            hpa: self.hpa.map(|h| h.to_owned_data()).unwrap_or_default(),
            air: self.air.map(|a| a.to_owned_data()).unwrap_or_default(),
            water: self.water.map(|w| w.to_owned_data()).unwrap_or_default(),
            tact: self.tact.map(|t| t.to_owned_data()).unwrap_or_default(),
            conc: self.conc.and_then(|c| c.to_owned_data().ok()).unwrap_or_default(),
            meta: self.meta(),
        }
    }
}

/// Validate decoded version 1 tile-cache bytes and copy them out.
pub fn decode_cache_record(raw: &[u8]) -> Result<CacheTile, FormatError> {
    Ok(CacheTileView::parse(raw)?.to_owned_tile())
}

/// Validate decoded tile-cache bytes of a payload version (1 or 2) and decode them.
pub fn decode_cache_payload(version: u8, raw: &[u8]) -> Result<CacheTile, FormatError> {
    match version {
        CACHE_TILE_VERSION => crate::spancodec::decode(raw),
        CACHE_TILE_VERSION_1 => decode_cache_record(raw),
        _ => Err(malformed(TCAC, "cache payload version")),
    }
}

/// Decode a tile-cache record (decompress, then decode its payload version).
pub fn decode_cache_tile(r: &crate::tiles::TileRecord<'_>) -> Result<CacheTile, FormatError> {
    decode_cache_payload(r.payload_version, &r.raw(TCAC)?)
}

/// Validate a navmesh tile record before swapping it into a running world (CRC, version, layout).
pub fn check_nav_record(r: &OwnedTileRecord) -> Result<(), FormatError> {
    if !r.as_record().verify() {
        return Err(malformed(TILE, "tile record checksum"));
    }
    if r.payload_version != NAV_TILE_VERSION || r.codec != crate::tiles::CODEC_NONE {
        return Err(malformed(TILE, "tile payload version or codec"));
    }
    let h = NavTileView::parse(&r.stored)?.header;
    if (h.layer, h.tx, h.ty) != (r.key.layer, r.key.tx, r.key.ty) {
        return Err(malformed(TILE, "tile header does not match its key"));
    }
    Ok(())
}
