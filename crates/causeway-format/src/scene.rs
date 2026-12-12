//! `.cwscene`: the source scene an engine adapter writes and the baker reads (docs/reference/file-formats.md, section
//! 2).
//!
//! Z-up metres, float coordinates exactly as the adapter wrote them. Chunks (canonical order): `CLAS`, `VERT`,
//! `TRIS`, `PIEC`, `HFLD`, `WATR`, `LINK`, `XSIT`, `SEED`, `PART`, `GCOV` (round BOT-17: ground cover, written only
//! when not empty, [`crate::conc`]), `META`.

use crate::common::{
    AgentClass, CLAS, DestructionGraph, DestructionView, META, NONE_U32, PART, check_classes, decode_meta,
    encode_array, encode_meta, record_array,
};
use crate::conc::{GCOV, GroundCoverInput, GroundCoverView};
use crate::container::{ChunkId, Container, ContainerWriter, FormatError, malformed};
use crate::le::{Record, Records, get_at};
use crate::nav::LinkKind;
use crate::sect;

/// File magic.
pub const MAGIC: [u8; 4] = *b"CWSC";
/// Format major version this crate reads and writes.
pub const MAJOR: u16 = 1;
/// Format minor version this crate writes.
pub const MINOR: u16 = 0;

/// `VERT`: solid and water vertices, `[f32; 3]`.
pub const VERT: ChunkId = ChunkId(*b"VERT");
/// `TRIS`: triangles, `[u32; 3]` indices into `VERT`.
pub const TRIS: ChunkId = ChunkId(*b"TRIS");
/// `PIEC`: pieces (tagged triangle ranges).
pub const PIEC: ChunkId = ChunkId(*b"PIEC");
/// `HFLD`: heightfields.
pub const HFLD: ChunkId = ChunkId(*b"HFLD");
/// `WATR`: water bodies.
pub const WATR: ChunkId = ChunkId(*b"WATR");
/// `LINK`: authored links (ladders, jumps, drops, doors).
pub const LINK: ChunkId = ChunkId(*b"LINK");
/// `XSIT`: transition sites (vehicle spawners, decks, airstrips, helipads, docks).
pub const XSIT: ChunkId = ChunkId(*b"XSIT");
/// `SEED`: spawns and objectives.
pub const SEED: ChunkId = ChunkId(*b"SEED");

/// What a piece is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PieceKind {
    /// Static solid.
    Static = 0,
    /// Shown by one state of a destructible part.
    Destructible = 1,
    /// Walkable for infantry only (vehicles treat it as solid).
    WalkOnly = 2,
    /// Solid that must carry no navmesh (roofs, props flagged by the engine).
    NoNav = 3,
    /// Ladder geometry (climbed through a `LINK`, not walked).
    Ladder = 4,
    /// Blocks boats only (nets, booms).
    WaterBlocker = 5,
}

impl PieceKind {
    /// From the stored byte.
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::Static,
            1 => Self::Destructible,
            2 => Self::WalkOnly,
            3 => Self::NoNav,
            4 => Self::Ladder,
            5 => Self::WaterBlocker,
            _ => return None,
        })
    }
    /// Lower-case name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Static => "static",
            Self::Destructible => "destructible",
            Self::WalkOnly => "walk_only",
            Self::NoNav => "no_nav",
            Self::Ladder => "ladder",
            Self::WaterBlocker => "water_blocker",
        }
    }
}

crate::record! {
    /// A piece: a range of `TRIS` with tags (24 bytes).
    pub struct Piece(24) {
        /// First triangle.
        tri_first: u32,
        /// Triangles.
        tri_count: u32,
        /// [`PieceKind`] as a byte.
        kind: u8,
        /// Engine body class (BFBC2: `b'h'` / `b'c'`; 0 = none).
        body: u8,
        /// Material id (area costs).
        material: u16,
        /// Destructible part (index into `PART` parts), or [`NONE_U32`].
        part: u32,
        /// Part state that shows this piece.
        state: u8,
        /// Flags (reserved, zero).
        flags: u8,
        /// Reserved, zero.
        reserved0: u16,
        /// Reserved, zero.
        reserved1: u32,
    }
}

crate::record! {
    /// A regular heightfield (48 bytes): sample (i, j) is at
    /// `origin + (i * cell, j * cell, sample * scale)`; sample `0xFFFF` is a hole.
    pub struct Heightfield(48) {
        /// World position of sample (0, 0) at sample value 0.
        origin: [f32; 3],
        /// Sample spacing, metres.
        cell: f32,
        /// Metres per sample unit.
        scale: f32,
        /// Samples along x.
        width: u32,
        /// Samples along y.
        height: u32,
        /// First sample in the samples section (row-major, x fastest).
        sample_first: u32,
        /// Material id.
        material: u16,
        /// Flags (reserved, zero).
        flags: u16,
        /// Reserved, zero.
        reserved: [u32; 3],
    }
}

/// Heightfield sample value meaning "no ground here".
pub const HF_HOLE: u16 = 0xFFFF;

/// Water body kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WaterKind {
    /// Sea.
    Sea = 0,
    /// River.
    River = 1,
    /// Pond or lake.
    Pond = 2,
}

crate::record! {
    /// A water body (32 bytes): its surface triangles are a range of `TRIS`.
    pub struct WaterBody(32) {
        /// Body id.
        id: u32,
        /// [`WaterKind`] as a byte.
        kind: u8,
        /// Flags (reserved, zero).
        flags: u8,
        /// Reserved, zero.
        reserved0: u16,
        /// First surface triangle.
        tri_first: u32,
        /// Surface triangles.
        tri_count: u32,
        /// Known depth, mm (0 = from the ground below).
        depth_mm: u32,
        /// Reserved, zero.
        reserved1: [u32; 3],
    }
}

crate::record! {
    /// An authored link (48 bytes): ladders (`a` bottom, `b` top), jumps, drops, doors.
    pub struct SceneLink(48) {
        /// [`LinkKind`] as a byte (not `Breach`: breaches are baked).
        kind: u8,
        /// [`crate::nav::LINK_BIDIR`].
        flags: u8,
        /// Reserved, zero.
        reserved0: u16,
        /// Link id.
        id: u32,
        /// Start.
        a: [f32; 3],
        /// End.
        b: [f32; 3],
        /// Usable width, metres.
        width: f32,
        /// Destructible part the link depends on (index into `PART` parts), or [`NONE_U32`].
        part: u32,
        /// Reserved, zero.
        reserved1: [u32; 2],
    }
}

/// Transition site kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SiteKind {
    /// Vehicle spawner (with seats).
    VehicleSpawner = 0,
    /// Carrier deck (polygon).
    Deck = 1,
    /// Airstrip (polygon + heading).
    Airstrip = 2,
    /// Helipad.
    Helipad = 3,
    /// Dock / pier where boats meet ground.
    Dock = 4,
}

impl SiteKind {
    /// From the stored byte.
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::VehicleSpawner,
            1 => Self::Deck,
            2 => Self::Airstrip,
            3 => Self::Helipad,
            4 => Self::Dock,
            _ => return None,
        })
    }
}

crate::record! {
    /// A transition site (48 bytes).
    pub struct Site(48) {
        /// [`SiteKind`] as a byte.
        kind: u8,
        /// Team (0 = neutral).
        team: u8,
        /// Agent class id of the vehicle (spawners), else 0.
        class: u16,
        /// Site id.
        id: u32,
        /// Pose position.
        pos: [f32; 3],
        /// Heading, radians from +x towards +y.
        yaw: f32,
        /// First polygon point.
        point_first: u32,
        /// Polygon points.
        point_count: u32,
        /// First seat.
        seat_first: u32,
        /// Seats.
        seat_count: u32,
        /// Reserved, zero.
        reserved: [u32; 2],
    }
}

/// Seat flag: the occupant may parachute out.
pub const SEAT_PARACHUTE: u8 = 1;

crate::record! {
    /// A vehicle seat (32 bytes), positions relative to the site pose (yaw applied).
    pub struct Seat(32) {
        /// Seat number.
        seat: u8,
        /// [`SEAT_PARACHUTE`].
        flags: u8,
        /// Reserved, zero.
        reserved: u16,
        /// Entry point.
        entry: [f32; 3],
        /// Entry radius, metres.
        radius: f32,
        /// Exit point.
        exit: [f32; 3],
    }
}

/// Seed kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SeedKind {
    /// Soldier spawn.
    SoldierSpawn = 0,
    /// Vehicle spawn.
    VehicleSpawn = 1,
    /// Objective (flag, M-COM).
    Objective = 2,
}

crate::record! {
    /// A seed point (32 bytes): for island pruning and validation, not for building.
    pub struct Seed(32) {
        /// [`SeedKind`] as a byte.
        kind: u8,
        /// Team (0 = neutral).
        team: u8,
        /// Reserved, zero.
        reserved0: u16,
        /// Seed id.
        id: u32,
        /// Position.
        pos: [f32; 3],
        /// Heading, radians.
        yaw: f32,
        /// Reserved, zero.
        reserved1: [u32; 2],
    }
}

/// A source scene (owned): what an adapter fills and writes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    /// Producer-defined hash of the scene's own inputs.
    pub source_hash: [u8; 16],
    /// Agent classes and bake settings.
    pub classes: Vec<AgentClass>,
    /// Vertices.
    pub verts: Vec<[f32; 3]>,
    /// Triangles.
    pub tris: Vec<[u32; 3]>,
    /// Pieces.
    pub pieces: Vec<Piece>,
    /// Heightfields.
    pub heightfields: Vec<Heightfield>,
    /// Heightfield samples.
    pub samples: Vec<u16>,
    /// Water bodies.
    pub water: Vec<WaterBody>,
    /// Authored links.
    pub links: Vec<SceneLink>,
    /// Transition sites.
    pub sites: Vec<Site>,
    /// Site polygon points.
    pub site_points: Vec<[f32; 3]>,
    /// Seats.
    pub seats: Vec<Seat>,
    /// Seeds.
    pub seeds: Vec<Seed>,
    /// Destruction graph.
    pub parts: DestructionGraph,
    /// Ground cover (`GCOV`, round BOT-17; written when not empty).
    pub ground_cover: GroundCoverInput,
    /// Provenance.
    pub meta: Vec<(String, String)>,
}

fn header16(counts: &[usize]) -> Vec<u8> {
    let mut h = Vec::with_capacity(16);
    for i in 0..4 {
        h.extend_from_slice(&(counts.get(i).copied().unwrap_or(0) as u32).to_le_bytes());
    }
    h
}

impl Scene {
    /// The file bytes, canonical and reproducible.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = ContainerWriter::new(MAGIC, MAJOR, MINOR, self.source_hash);
        w.add(CLAS, 1, 0, encode_array(&self.classes));
        w.add(VERT, 1, 0, encode_array(&self.verts));
        w.add(TRIS, 1, 0, encode_array(&self.tris));
        w.add(PIEC, 1, 0, encode_array(&self.pieces));
        w.add(
            HFLD,
            1,
            0,
            sect::write(
                &header16(&[self.heightfields.len(), self.samples.len()]),
                &[&encode_array(&self.heightfields), &encode_array(&self.samples)],
            ),
        );
        w.add(WATR, 1, 0, encode_array(&self.water));
        w.add(LINK, 1, 0, encode_array(&self.links));
        w.add(
            XSIT,
            1,
            0,
            sect::write(
                &header16(&[self.sites.len(), self.site_points.len(), self.seats.len()]),
                &[&encode_array(&self.sites), &encode_array(&self.site_points), &encode_array(&self.seats)],
            ),
        );
        w.add(SEED, 1, 0, encode_array(&self.seeds));
        w.add(PART, 1, 0, self.parts.encode());
        if !self.ground_cover.is_empty() {
            w.add(GCOV, 1, 0, self.ground_cover.encode());
        }
        w.add(META, 1, 0, encode_meta(&self.meta));
        w.finish()
    }

    /// Read and validate a scene file into owned data.
    pub fn from_bytes(b: &[u8]) -> Result<Self, FormatError> {
        Ok(SceneView::open(b)?.to_owned_scene())
    }
}

/// A validated `.cwscene` read in place.
#[derive(Clone, Debug)]
pub struct SceneView<'a> {
    /// The container.
    pub container: Container<'a>,
    /// Agent classes.
    pub classes: Records<'a, AgentClass>,
    /// Vertices.
    pub verts: Records<'a, [f32; 3]>,
    /// Triangles.
    pub tris: Records<'a, [u32; 3]>,
    /// Pieces.
    pub pieces: Records<'a, Piece>,
    /// Heightfields.
    pub heightfields: Records<'a, Heightfield>,
    /// Heightfield samples.
    pub samples: Records<'a, u16>,
    /// Water bodies.
    pub water: Records<'a, WaterBody>,
    /// Links.
    pub links: Records<'a, SceneLink>,
    /// Sites.
    pub sites: Records<'a, Site>,
    /// Site points.
    pub site_points: Records<'a, [f32; 3]>,
    /// Seats.
    pub seats: Records<'a, Seat>,
    /// Seeds.
    pub seeds: Records<'a, Seed>,
    /// Destruction graph.
    pub parts: DestructionView<'a>,
    /// Ground cover (empty when the scene has none).
    pub ground_cover: GroundCoverView<'a>,
}

fn sectioned<'a>(
    c: Option<&crate::container::Chunk<'a>>,
    id: ChunkId,
    recs: &[usize],
) -> Result<Vec<(&'a [u8], usize)>, FormatError> {
    let Some(c) = c else {
        return Ok(recs.iter().map(|_| (&[][..], 0)).collect());
    };
    c.require_major(1)?;
    let d = c.data;
    let mut counts = Vec::new();
    let mut sizes = Vec::new();
    for (i, &r) in recs.iter().enumerate() {
        let n: u32 = get_at(d, i * 4).ok_or_else(|| malformed(id, "header truncated"))?;
        counts.push(n as usize);
        sizes.push(sect::bytes_of(n, r).ok_or_else(|| malformed(id, "counts"))?);
    }
    if d.len() < 16 || d[recs.len() * 4..16].iter().any(|&b| b != 0) {
        return Err(malformed(id, "header reserved fields"));
    }
    let (offs, total) = sect::layout(16, &sizes).ok_or_else(|| malformed(id, "counts"))?;
    if total != d.len() || !sect::padding_is_zero(d, 16, &offs, &sizes) {
        return Err(malformed(id, "length or padding is not canonical"));
    }
    Ok(offs.iter().zip(counts).map(|(&o, n)| (&d[o..], n)).collect())
}

fn view<'a, T: Record>(s: (&'a [u8], usize), id: ChunkId) -> Result<Records<'a, T>, FormatError> {
    Records::new(s.0, s.1).ok_or_else(|| malformed(id, "section"))
}

fn range_ok(first: u32, count: u32, len: usize) -> bool {
    first as u64 + count as u64 <= len as u64
}

impl<'a> SceneView<'a> {
    /// Validate a scene once (container, chunk versions, every index and range, finite coordinates).
    pub fn open(bytes: &'a [u8]) -> Result<Self, FormatError> {
        let container = Container::parse(bytes, MAGIC, MAJOR)?;
        let arr = |id| -> Result<Option<&crate::container::Chunk<'a>>, FormatError> {
            match container.chunk(id) {
                Some(c) => {
                    c.require_major(1)?;
                    Ok(Some(c))
                }
                None => Ok(None),
            }
        };
        macro_rules! array {
            ($id:expr, $t:ty) => {
                match arr($id)? {
                    Some(c) => record_array::<$t>(c)?,
                    None => Records::empty(),
                }
            };
        }
        let classes = record_array::<AgentClass>(container.require(CLAS)?)?;
        container.require(CLAS)?.require_major(1)?;
        check_classes(CLAS, &classes)?;
        let hf = sectioned(container.chunk(HFLD), HFLD, &[Heightfield::SIZE, 2])?;
        let xs = sectioned(container.chunk(XSIT), XSIT, &[Site::SIZE, 12, Seat::SIZE])?;
        let parts = match arr(PART)? {
            Some(c) => DestructionView::parse(c)?,
            None => DestructionView::empty(),
        };
        let v = Self {
            classes,
            verts: array!(VERT, [f32; 3]),
            tris: array!(TRIS, [u32; 3]),
            pieces: array!(PIEC, Piece),
            heightfields: view(hf[0], HFLD)?,
            samples: view(hf[1], HFLD)?,
            water: array!(WATR, WaterBody),
            links: array!(LINK, SceneLink),
            sites: view(xs[0], XSIT)?,
            site_points: view(xs[1], XSIT)?,
            seats: view(xs[2], XSIT)?,
            seeds: array!(SEED, Seed),
            parts,
            ground_cover: match container.chunk(GCOV) {
                Some(c) => GroundCoverView::parse(c)?,
                None => GroundCoverView::empty(),
            },
            container,
        };
        if let Some(m) = v.container.chunk(META) {
            decode_meta(m)?;
        }
        v.check()?;
        Ok(v)
    }

    fn check(&self) -> Result<(), FormatError> {
        let nv = self.verts.len();
        if self.verts.iter().any(|p| p.iter().any(|c| !c.is_finite())) {
            return Err(malformed(VERT, "non-finite coordinate"));
        }
        if self.tris.iter().any(|t| t.iter().any(|&i| i as usize >= nv)) {
            return Err(malformed(TRIS, "vertex index out of range"));
        }
        let nt = self.tris.len();
        for (i, p) in self.pieces.iter().enumerate() {
            let bad = |w: &str| malformed(PIEC, format!("piece {i}: {w}"));
            if !range_ok(p.tri_first, p.tri_count, nt) {
                return Err(bad("triangles out of range"));
            }
            let kind = PieceKind::from_u8(p.kind).ok_or_else(|| bad("unknown kind"))?;
            if p.flags != 0 || p.reserved0 != 0 || p.reserved1 != 0 {
                return Err(bad("reserved fields"));
            }
            if kind == PieceKind::Destructible {
                let part = self.parts.parts.get(p.part as usize).ok_or_else(|| bad("part out of range"))?;
                if p.state as u16 >= part.state_count {
                    return Err(bad("state out of range"));
                }
            } else if p.part != NONE_U32 {
                return Err(bad("only destructible pieces name a part"));
            }
        }
        for (i, h) in self.heightfields.iter().enumerate() {
            let bad = |w: &str| malformed(HFLD, format!("heightfield {i}: {w}"));
            let n = h.width as u64 * h.height as u64;
            if h.width < 2 || h.height < 2 || h.sample_first as u64 + n > self.samples.len() as u64 {
                return Err(bad("size or samples out of range"));
            }
            if !(h.cell.is_finite() && h.cell > 0.0 && h.scale.is_finite() && h.origin.iter().all(|c| c.is_finite())) {
                return Err(bad("non-finite or non-positive cell / scale / origin"));
            }
        }
        for (i, w) in self.water.iter().enumerate() {
            if !range_ok(w.tri_first, w.tri_count, nt) || w.kind > WaterKind::Pond as u8 {
                return Err(malformed(WATR, format!("water body {i}: triangles or kind")));
            }
        }
        for (i, l) in self.links.iter().enumerate() {
            let kind = LinkKind::from_u8(l.kind);
            let finite = l.a.iter().chain(&l.b).all(|c| c.is_finite()) && l.width.is_finite();
            if kind.is_none() || kind == Some(LinkKind::Breach) || !finite {
                return Err(malformed(LINK, format!("link {i}: kind or coordinates")));
            }
            if l.part != NONE_U32 && l.part as usize >= self.parts.parts.len() {
                return Err(malformed(LINK, format!("link {i}: part out of range")));
            }
        }
        for (i, s) in self.sites.iter().enumerate() {
            if SiteKind::from_u8(s.kind).is_none()
                || !range_ok(s.point_first, s.point_count, self.site_points.len())
                || !range_ok(s.seat_first, s.seat_count, self.seats.len())
            {
                return Err(malformed(XSIT, format!("site {i}: kind or ranges")));
            }
        }
        for (i, s) in self.seeds.iter().enumerate() {
            if s.kind > SeedKind::Objective as u8 || !s.pos.iter().all(|c| c.is_finite()) {
                return Err(malformed(SEED, format!("seed {i}: kind or position")));
            }
        }
        Ok(())
    }

    /// Provenance entries.
    pub fn meta(&self) -> Vec<(String, String)> {
        self.container.chunk(META).and_then(|m| decode_meta(m).ok()).unwrap_or_default()
    }

    /// Copy into an owned [`Scene`] (unknown chunks are dropped).
    pub fn to_owned_scene(&self) -> Scene {
        Scene {
            source_hash: self.container.header.source_hash,
            classes: self.classes.to_vec(),
            verts: self.verts.to_vec(),
            tris: self.tris.to_vec(),
            pieces: self.pieces.to_vec(),
            heightfields: self.heightfields.to_vec(),
            samples: self.samples.to_vec(),
            water: self.water.to_vec(),
            links: self.links.to_vec(),
            sites: self.sites.to_vec(),
            site_points: self.site_points.to_vec(),
            seats: self.seats.to_vec(),
            seeds: self.seeds.to_vec(),
            parts: self.parts.to_owned_graph(),
            ground_cover: self.ground_cover.to_owned_input(),
            meta: self.meta(),
        }
    }

    /// Height of heightfield `h` at sample (i, j), `None` for a hole or out of range.
    pub fn hf_sample(&self, h: &Heightfield, i: u32, j: u32) -> Option<f32> {
        if i >= h.width || j >= h.height {
            return None;
        }
        let s = self.samples.get(h.sample_first as usize + (j as usize * h.width as usize + i as usize))?;
        (s != HF_HOLE).then(|| h.origin[2] + s as f32 * h.scale)
    }
}
