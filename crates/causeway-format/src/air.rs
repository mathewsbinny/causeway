//! `AIRF`: the air layer (docs/reference/file-formats.md 6.3.7, docs/explanation/techniques.md 3.7.1), round CW8.
//!
//! Per air class (rotary or fixed wing) a **2.5-D flight field** on the class's own grid (`cell_mm`, tiles of
//! `tile_cells`): per cell the highest solid top (terrain, collision, water surface) and the **flight floor** (that
//! top grown by the class's horizontal clearance radius, raised by its vertical clearance, never below the sea
//! clearance), plus the class's landing spots, take-off / landing lanes or air-entry points, and parachute drop
//! zones. Baked by `causeway_build::air`, read in place by `causeway_runtime::air`.
//!
//! Payload: a 16-byte header (`class_count`, `spot_count`, `lane_count`, `drop_count`; u32), four record sections
//! at 16-byte boundaries ([`AirClassRec`], [`AirSpot`], [`AirLane`], [`AirDrop`]), then a tile set (the layout of
//! docs/reference/file-formats.md 6.4.0) of field tiles keyed by (class layer, tx, ty), raw, payload version
//! [`AIR_TILE_VERSION`]. A field tile is a 16-byte [`AirTileHeader`] and three sections: `top` (u16 per cell),
//! `floor` (u16 per cell), `flags` (u8 per cell), cells row by row (x fastest). Heights are in `quantum_mm` steps
//! above the class's `origin_mm[2]`; a `top` of 0 means no solid. A tile that is not stored has top 0 and floor
//! `empty_floor` everywhere.

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at, push_all};
use crate::sect;
use crate::tiles::{CODEC_NONE, OwnedTileRecord, TileKey, TileSet, write_tile_set};

/// `AIRF`: the air layer.
pub const AIRF: ChunkId = ChunkId(*b"AIRF");
/// Payload layout version of a field tile.
pub const AIR_TILE_VERSION: u8 = 1;

/// Cell flag: the top is a water surface.
pub const CELL_WATER: u8 = 1;
/// Cell flag: the top is terrain (a heightfield).
pub const CELL_TERRAIN: u8 = 2;

/// Spot kind: a helipad site.
pub const SPOT_HELIPAD: u8 = 0;
/// Spot kind: flat, clear open ground found in the field.
pub const SPOT_OPEN: u8 = 1;
/// Spot kind: a carrier deck site.
pub const SPOT_DECK: u8 = 2;
/// Spot kind: an airstrip site.
pub const SPOT_AIRSTRIP: u8 = 3;

/// Lane kind: a take-off roll (`start` -> `end`, `outer` the climb-out point).
pub const LANE_TAKEOFF: u8 = 0;
/// Lane kind: a landing (`outer` the approach point, `start` the touchdown, `end` the end of the roll-out).
pub const LANE_LANDING: u8 = 1;
/// Lane kind: an air entry (no runway: the aircraft enters in flight at `start`, heading to `end`; `outer` = start).
pub const LANE_AIR_ENTRY: u8 = 2;

/// Lane flag: the roll's centre line (and the climb-out) is clear of obstacles.
pub const LANE_CLEAR: u8 = 1;
/// Lane flag: the ground carries the whole roll up to lift-off.
pub const LANE_CARRIED: u8 = 2;
/// Lane flag: the spawn heading was blocked and the lane was turned, shortened or moved.
pub const LANE_TURNED: u8 = 4;

/// Drop kind: over an objective.
pub const DROP_OBJECTIVE: u8 = 0;
/// Drop kind: over a team's spawn area.
pub const DROP_SPAWN: u8 = 1;

crate::record! {
    /// One air class's field settings (64 bytes).
    pub struct AirClassRec(64) {
        /// Agent class id.
        class: u16,
        /// Layer (the class's `CLAS` layer; field tiles are keyed by it).
        layer: u16,
        /// Domain (3 rotary wing, 4 fixed wing).
        domain: u8,
        /// Reserved, zero.
        flags: u8,
        /// Tile size in cells.
        tile_cells: u16,
        /// Cell size, mm.
        cell_mm: u32,
        /// Height step, mm.
        quantum_mm: u32,
        /// World position of cell (0, 0)'s corner and of height 0, mm.
        origin_mm: [i32; 3],
        /// First tile column.
        tx0: i32,
        /// First tile row.
        ty0: i32,
        /// Tile columns.
        tiles_x: u32,
        /// Tile rows.
        tiles_y: u32,
        /// Horizontal clearance radius the floor is grown by, mm.
        clear_r_mm: u32,
        /// Vertical clearance above the grown top, mm.
        clear_v_mm: u32,
        /// Floor of every cell of a tile that is not stored.
        empty_floor: u16,
        /// Reserved, zero.
        reserved0: u16,
        /// The ceiling (highest altitude flown), world z in mm.
        ceiling_mm: i32,
        /// Reserved, zero.
        reserved1: u32,
    }
}

crate::record! {
    /// A landing / hover spot (32 bytes).
    pub struct AirSpot(32) {
        /// `SPOT_*`.
        kind: u8,
        /// Reserved, zero.
        flags: u8,
        /// Air class.
        class: u16,
        /// Site id (site spots) or the spot's ordinal (open ground).
        id: u32,
        /// Touchdown point (the solid top), world mm.
        pos: [i32; 3],
        /// Clear radius around it, mm.
        radius_mm: u32,
        /// Preferred heading (sites), centidegrees counter-clockwise from +x; 0 for open ground.
        yaw_cdeg: i32,
        /// Reserved, zero.
        reserved: u32,
    }
}

crate::record! {
    /// A take-off / landing lane or an air entry (48 bytes).
    pub struct AirLane(48) {
        /// `LANE_*` kind.
        kind: u8,
        /// `LANE_CLEAR`, `LANE_CARRIED`, `LANE_TURNED`.
        flags: u8,
        /// Team (0 = any).
        team: u8,
        /// Reserved, zero.
        reserved0: u8,
        /// Air class.
        class: u16,
        /// Reserved, zero.
        reserved1: u16,
        /// Site id the lane belongs to (`u32::MAX` for air entries).
        site: u32,
        /// Start, world mm.
        start: [i32; 3],
        /// End, world mm.
        end: [i32; 3],
        /// Climb-out point (take-off), approach point (landing), the start again (air entry), world mm.
        outer: [i32; 3],
    }
}

crate::record! {
    /// A parachute drop zone (32 bytes): air class agents may exit over it and drift down onto the ground.
    pub struct AirDrop(32) {
        /// `DROP_*`.
        kind: u8,
        /// Team (0 = any).
        team: u8,
        /// Air class.
        class: u16,
        /// Seed id it was made from.
        id: u32,
        /// Ground point (the seed), world mm.
        ground: [i32; 3],
        /// Drift radius (where the jumper may land around the ground point), mm.
        radius_mm: u32,
        /// Lowest exit height above the ground point, mm.
        exit_agl_mm: u32,
        /// Reserved, zero.
        reserved: u32,
    }
}

crate::record! {
    /// Header of a field tile (16 bytes).
    pub struct AirTileHeader(16) {
        /// Air class.
        class: u16,
        /// Reserved, zero.
        reserved0: u16,
        /// Tile column.
        tx: i32,
        /// Tile row.
        ty: i32,
        /// Cells per side (the class's `tile_cells`).
        cells: u16,
        /// Reserved, zero.
        reserved1: u16,
    }
}

/// A field tile (owned).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AirTile {
    /// Header.
    pub header: AirTileHeader,
    /// Highest solid per cell (0 = none).
    pub top: Vec<u16>,
    /// Flight floor per cell.
    pub floor: Vec<u16>,
    /// `CELL_*` flags per cell.
    pub flags: Vec<u8>,
}

/// A field tile read in place.
#[derive(Clone, Copy, Debug)]
pub struct AirTileView<'a> {
    /// Header.
    pub header: AirTileHeader,
    /// Highest solid per cell.
    pub top: Records<'a, u16>,
    /// Flight floor per cell.
    pub floor: Records<'a, u16>,
    /// Flags per cell.
    pub flags: Records<'a, u8>,
}

impl AirTile {
    /// Encode the payload.
    pub fn encode(&self) -> Vec<u8> {
        let mut h = Vec::new();
        self.header.push_to(&mut h);
        let (mut t, mut f, mut g) = (Vec::new(), Vec::new(), Vec::new());
        push_all(&mut t, &self.top);
        push_all(&mut f, &self.floor);
        push_all(&mut g, &self.flags);
        sect::write(&h, &[&t, &f, &g])
    }

    /// The tile record (stored raw, readable in place).
    pub fn to_record(&self, layer: u16, revision: u32) -> OwnedTileRecord {
        let key = TileKey { layer, tx: self.header.tx, ty: self.header.ty };
        OwnedTileRecord::encode(key, AIR_TILE_VERSION, revision, &self.encode(), CODEC_NONE)
    }
}

impl<'a> AirTileView<'a> {
    /// Validate a field tile payload: canonical size and padding, reserved fields zero.
    pub fn parse(d: &'a [u8]) -> Result<Self, FormatError> {
        let bad = |w: &str| malformed(AIRF, w.to_string());
        if d.len() < AirTileHeader::SIZE {
            return Err(bad("field tile header truncated"));
        }
        let h = AirTileHeader::read(d);
        if h.reserved0 != 0 || h.reserved1 != 0 || h.cells == 0 {
            return Err(bad("field tile header"));
        }
        let n = h.cells as u32 * h.cells as u32;
        let sizes = [n as usize * 2, n as usize * 2, n as usize];
        let (o, total) = sect::layout(AirTileHeader::SIZE, &sizes).ok_or_else(|| bad("field tile size"))?;
        if total != d.len() || !sect::padding_is_zero(d, AirTileHeader::SIZE, &o, &sizes) {
            return Err(bad("field tile length or padding is not canonical"));
        }
        Ok(Self {
            header: h,
            top: Records::new(&d[o[0]..], n as usize).ok_or_else(|| bad("top"))?,
            floor: Records::new(&d[o[1]..], n as usize).ok_or_else(|| bad("floor"))?,
            flags: Records::new(&d[o[2]..], n as usize).ok_or_else(|| bad("flags"))?,
        })
    }

    /// Copy into an owned tile.
    pub fn to_owned_tile(&self) -> AirTile {
        AirTile { header: self.header, top: self.top.to_vec(), floor: self.floor.to_vec(), flags: self.flags.to_vec() }
    }
}

/// The air layer (owned), the writer's input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AirData {
    /// Per air class, sorted by class id.
    pub classes: Vec<AirClassRec>,
    /// Landing spots, by (class, kind, id).
    pub spots: Vec<AirSpot>,
    /// Lanes and air entries, by (class, kind, site, team).
    pub lanes: Vec<AirLane>,
    /// Parachute drop zones, by (class, kind, id).
    pub drops: Vec<AirDrop>,
    /// Field tiles (records keyed by (class layer, tx, ty)).
    pub tiles: Vec<OwnedTileRecord>,
}

/// The air layer read in place.
#[derive(Clone, Copy, Debug)]
pub struct AirView<'a> {
    /// Per class.
    pub classes: Records<'a, AirClassRec>,
    /// Landing spots.
    pub spots: Records<'a, AirSpot>,
    /// Lanes.
    pub lanes: Records<'a, AirLane>,
    /// Drop zones.
    pub drops: Records<'a, AirDrop>,
    /// Field tiles.
    pub tiles: TileSet<'a>,
}

fn section_bytes<T: Record>(items: &[T]) -> Vec<u8> {
    let mut v = Vec::new();
    push_all(&mut v, items);
    v
}

impl AirData {
    /// Whether there is nothing to write.
    pub fn is_empty(&self) -> bool {
        self.classes.is_empty()
    }

    /// Encode the payload.
    pub fn encode(&self) -> Vec<u8> {
        let mut h = Vec::new();
        for n in [self.classes.len(), self.spots.len(), self.lanes.len(), self.drops.len()] {
            h.extend_from_slice(&(n as u32).to_le_bytes());
        }
        let mut out = sect::write(
            &h,
            &[
                &section_bytes(&self.classes),
                &section_bytes(&self.spots),
                &section_bytes(&self.lanes),
                &section_bytes(&self.drops),
            ],
        );
        out.extend_from_slice(&write_tile_set(&self.tiles));
        out
    }
}

impl<'a> AirView<'a> {
    /// Validate an `AIRF` payload: canonical layout, classes sorted and sane, every spot / lane / drop naming a
    /// class of the chunk, known kinds, reserved fields zero, every field tile valid, keyed by its class's layer,
    /// inside the class's tile range and of its tile size.
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        let id = c.id;
        let d = c.data;
        let bad = |w: &str| malformed(id, w.to_string());
        let count = |o| get_at::<u32>(d, o).ok_or_else(|| bad("header truncated"));
        let (nc, ns, nl, nd) = (count(0)?, count(4)?, count(8)?, count(12)?);
        let sizes = [
            sect::bytes_of(nc, AirClassRec::SIZE).ok_or_else(|| bad("counts"))?,
            sect::bytes_of(ns, AirSpot::SIZE).ok_or_else(|| bad("counts"))?,
            sect::bytes_of(nl, AirLane::SIZE).ok_or_else(|| bad("counts"))?,
            sect::bytes_of(nd, AirDrop::SIZE).ok_or_else(|| bad("counts"))?,
        ];
        let (o, end) = sect::layout(16, &sizes).ok_or_else(|| bad("counts"))?;
        if end > d.len() || !sect::padding_is_zero(&d[..end], 16, &o, &sizes) {
            return Err(bad("length or padding is not canonical"));
        }
        let tiles = TileSet::parse(&Chunk { data: &d[end..], ..*c })?;
        let v = Self {
            classes: Records::new(&d[o[0]..], nc as usize).ok_or_else(|| bad("classes"))?,
            spots: Records::new(&d[o[1]..], ns as usize).ok_or_else(|| bad("spots"))?,
            lanes: Records::new(&d[o[2]..], nl as usize).ok_or_else(|| bad("lanes"))?,
            drops: Records::new(&d[o[3]..], nd as usize).ok_or_else(|| bad("drops"))?,
            tiles,
        };
        let mut prev: Option<u16> = None;
        for k in v.classes.iter() {
            if prev.is_some_and(|p| p >= k.class) {
                return Err(bad("air classes unsorted"));
            }
            prev = Some(k.class);
            if !(3..=4).contains(&k.domain)
                || k.flags != 0
                || k.reserved0 != 0
                || k.reserved1 != 0
                || k.tile_cells == 0
                || k.cell_mm == 0
                || k.quantum_mm == 0
                || k.tiles_x as u64 * k.tiles_y as u64 > 1 << 24
            {
                return Err(bad("air class record"));
            }
        }
        let has = |cl: u16| v.classes.iter().any(|k| k.class == cl);
        for s in v.spots.iter() {
            if !has(s.class) || s.kind > SPOT_AIRSTRIP || s.flags != 0 || s.reserved != 0 {
                return Err(bad("spot record"));
            }
        }
        for l in v.lanes.iter() {
            let flags_ok = l.flags & !(LANE_CLEAR | LANE_CARRIED | LANE_TURNED) == 0;
            if !has(l.class) || l.kind > LANE_AIR_ENTRY || !flags_ok || l.reserved0 != 0 || l.reserved1 != 0 {
                return Err(bad("lane record"));
            }
        }
        for g in v.drops.iter() {
            if !has(g.class) || g.kind > DROP_SPAWN || g.reserved != 0 {
                return Err(bad("drop record"));
            }
        }
        for r in v.tiles.iter() {
            let k = v
                .classes
                .iter()
                .find(|k| k.layer == r.key.layer)
                .ok_or_else(|| bad("field tile of an unknown layer"))?;
            if r.payload_version != AIR_TILE_VERSION || r.codec != CODEC_NONE {
                return Err(bad("field tile payload version or codec"));
            }
            let t = AirTileView::parse(r.stored)?;
            let in_range = r.key.tx >= k.tx0
                && r.key.ty >= k.ty0
                && ((r.key.tx - k.tx0) as u32) < k.tiles_x
                && ((r.key.ty - k.ty0) as u32) < k.tiles_y;
            if (t.header.class, t.header.tx, t.header.ty) != (k.class, r.key.tx, r.key.ty)
                || t.header.cells != k.tile_cells
                || !in_range
            {
                return Err(bad("field tile does not match its key or class"));
            }
        }
        Ok(v)
    }

    /// The class record of an air class.
    pub fn class(&self, class: u16) -> Option<AirClassRec> {
        self.classes.iter().find(|k| k.class == class)
    }

    /// The field tile of a class layer at (tx, ty), read in place (validated at open).
    pub fn tile(&self, layer: u16, tx: i32, ty: i32) -> Option<AirTileView<'a>> {
        self.tiles.get(TileKey { layer, tx, ty }).and_then(|r| AirTileView::parse(r.stored).ok())
    }

    /// Copy into owned data.
    pub fn to_owned_data(&self) -> AirData {
        AirData {
            classes: self.classes.to_vec(),
            spots: self.spots.to_vec(),
            lanes: self.lanes.to_vec(),
            drops: self.drops.to_vec(),
            tiles: self.tiles.iter().map(|r| r.to_owned_record()).collect(),
        }
    }
}
