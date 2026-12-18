//! Chunks shared by `.cwscene` and `.cwnav`: agent classes (`CLAS`), the destruction graph (`PART`) and
//! provenance text (`META`).

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at, name_bytes, name_str, push_all};
use crate::sect;

/// `CLAS`: agent classes and their bake settings.
pub const CLAS: ChunkId = ChunkId(*b"CLAS");
/// `PART`: the destruction graph (objects -> parts -> states).
pub const PART: ChunkId = ChunkId(*b"PART");
/// `META`: provenance text.
pub const META: ChunkId = ChunkId(*b"META");

/// "No index" in a `u32` reference field.
pub const NONE_U32: u32 = u32::MAX;
/// [`AgentClass`] flag: a foot class that can lie prone, so the bake keeps floors whose clearance fits only a prone
/// body (0.6 m) as `POLY_PRONE` areas. Without it such floors are not walkable: the Bad Company games have no prone,
/// and a crawlspace an agent cannot enter must not take a bot's snap (round BOT-PERF-2: MP_012GR objective 0).
pub const CLASS_PRONE: u8 = 1;
/// "No index" in a `u16` reference field.
pub const NONE_U16: u16 = u16::MAX;

/// Locomotion domain of an agent class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Domain {
    /// On foot.
    Foot = 0,
    /// Wheeled or tracked ground vehicle.
    GroundVehicle = 1,
    /// Boat.
    Boat = 2,
    /// Helicopter.
    RotaryWing = 3,
    /// Aeroplane.
    FixedWing = 4,
}

impl Domain {
    /// From the stored byte.
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::Foot,
            1 => Self::GroundVehicle,
            2 => Self::Boat,
            3 => Self::RotaryWing,
            4 => Self::FixedWing,
            _ => return None,
        })
    }
    /// Lower-case name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Foot => "foot",
            Self::GroundVehicle => "ground_vehicle",
            Self::Boat => "boat",
            Self::RotaryWing => "rotary_wing",
            Self::FixedWing => "fixed_wing",
        }
    }
}

crate::record! {
    /// An agent class and its bake settings (80 bytes). Lengths are integer millimetres, angles centidegrees,
    /// so the settings hash and the bake are exact.
    pub struct AgentClass(80) {
        /// Name, zero-padded UTF-8 (`infantry`, `light_vehicle`, ...).
        name: [u8; 16],
        /// Class id (unique in the file).
        id: u16,
        /// [`Domain`] as a byte.
        domain: u8,
        /// Flags: [`CLASS_PRONE`]; other bits reserved, zero.
        flags: u8,
        /// Radius, mm.
        radius_mm: u32,
        /// Standing height, mm.
        height_mm: u32,
        /// Crouch height, mm (0 = none).
        crouch_height_mm: u32,
        /// Maximum step, mm.
        step_mm: u32,
        /// Maximum walkable slope, centidegrees.
        slope_cdeg: u32,
        /// Wading / fording depth or boat draft, mm.
        water_mm: u32,
        /// Minimum turn radius, mm (0 = turns on the spot).
        turn_radius_mm: u32,
        /// Cruise speed, mm/s.
        speed_mmps: u32,
        /// Voxel cell size (x, y), mm.
        cell_mm: u32,
        /// Voxel cell height (z), mm.
        cell_h_mm: u32,
        /// Tile size in cells.
        tile_cells: u16,
        /// The `.cwnav` layer this class bakes into.
        layer: u16,
        /// World position of the grid origin (cell 0, 0, z 0), mm.
        origin_mm: [i32; 3],
        /// Foot classes: how high a jump lifts the feet, mm (BFBC2's soldier `JumpStateData.JumpHeight`, 0.95 m);
        /// the bake places jump links over obstacles up to this plus the step above the floor (round BOT-PERF-2).
        /// 0 = no jumps (files before the round).
        jump_mm: u32,
    }
}

impl AgentClass {
    /// The class name.
    pub fn name_str(&self) -> String {
        name_str(&self.name)
    }
    /// Set the class name (truncated to 16 bytes).
    pub fn with_name(mut self, n: &str) -> Self {
        self.name = name_bytes(n);
        self
    }
}

/// Read a chunk that is a bare array of records (its length must be a multiple of the record size).
pub fn record_array<'a, T: Record>(c: &Chunk<'a>) -> Result<Records<'a, T>, FormatError> {
    if !c.data.len().is_multiple_of(T::SIZE) {
        return Err(malformed(c.id, "length is not a whole number of records"));
    }
    Records::new(c.data, c.data.len() / T::SIZE).ok_or_else(|| malformed(c.id, "records"))
}

/// Encode a bare array of records.
pub fn encode_array<T: Record>(items: &[T]) -> Vec<u8> {
    let mut v = Vec::new();
    push_all(&mut v, items);
    v
}

/// Validate agent classes: unique ids, known domains, non-zero cell sizes.
pub fn check_classes(id: ChunkId, cls: &Records<'_, AgentClass>) -> Result<(), FormatError> {
    let mut seen: Vec<u16> = Vec::new();
    for c in cls.iter() {
        if seen.contains(&c.id) {
            return Err(malformed(id, format!("duplicate class id {}", c.id)));
        }
        seen.push(c.id);
        if Domain::from_u8(c.domain).is_none() {
            return Err(malformed(id, format!("class {} has unknown domain {}", c.id, c.domain)));
        }
        if c.cell_mm == 0 || c.cell_h_mm == 0 || c.tile_cells == 0 {
            return Err(malformed(id, format!("class {} has a zero cell or tile size", c.id)));
        }
    }
    Ok(())
}

crate::record! {
    /// A destructible object instance (16 bytes).
    pub struct DestObject(16) {
        /// The engine's reference for the object (opaque to causeway).
        object_ref: u32,
        /// First part (index into the parts table).
        part_first: u32,
        /// Number of parts.
        part_count: u32,
        /// The part shown when the object collapses (a ruin), relative to `part_first`; [`NONE_U16`] if none.
        ruin_part: u16,
        /// Percentage of parts gone that collapses the object (0 = never).
        collapse_pct: u8,
        /// Reserved, zero.
        reserved: u8,
    }
}

crate::record! {
    /// One part of a destructible object (16 bytes).
    pub struct DestPart(16) {
        /// Owning object (index into the objects table).
        object: u32,
        /// First state (index into the states table).
        state_first: u32,
        /// Number of states (state 0 is intact).
        state_count: u16,
        /// The engine's part number inside its object.
        part_number: u16,
        /// Flags (reserved, zero).
        flags: u32,
    }
}

crate::record! {
    /// One state of a part (16 bytes): the health threshold is data only; the pieces that a state shows point
    /// back to it (scene `PIEC` records).
    pub struct DestState(16) {
        /// Owning part (index into the parts table).
        part: u32,
        /// Health at which the part enters this state, per mille of full health.
        health_permille: u16,
        /// State number inside the part.
        state: u8,
        /// Reserved, zero.
        reserved0: u8,
        /// Reserved, zero.
        reserved1: [u32; 2],
    }
}

/// The destruction graph (owned).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DestructionGraph {
    /// Objects.
    pub objects: Vec<DestObject>,
    /// Parts.
    pub parts: Vec<DestPart>,
    /// States.
    pub states: Vec<DestState>,
}

/// The destruction graph, read in place.
#[derive(Clone, Copy, Debug)]
pub struct DestructionView<'a> {
    /// Objects.
    pub objects: Records<'a, DestObject>,
    /// Parts.
    pub parts: Records<'a, DestPart>,
    /// States.
    pub states: Records<'a, DestState>,
}

impl DestructionGraph {
    /// Encode as a `PART` payload: header (object, part, state counts, reserved) + three sections.
    pub fn encode(&self) -> Vec<u8> {
        let mut h = Vec::new();
        for n in [self.objects.len(), self.parts.len(), self.states.len(), 0] {
            h.extend_from_slice(&(n as u32).to_le_bytes());
        }
        sect::write(&h, &[&encode_array(&self.objects), &encode_array(&self.parts), &encode_array(&self.states)])
    }
}

impl<'a> DestructionView<'a> {
    /// An empty graph.
    pub fn empty() -> Self {
        Self { objects: Records::empty(), parts: Records::empty(), states: Records::empty() }
    }

    /// Validate and view a `PART` payload, including every cross reference.
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        let id = c.id;
        let d = c.data;
        let count = |o| get_at::<u32>(d, o).ok_or_else(|| malformed(id, "header truncated"));
        let (no, np, ns) = (count(0)?, count(4)?, count(8)?);
        if count(12)? != 0 {
            return Err(malformed(id, "reserved header field"));
        }
        let sizes = [
            sect::bytes_of(no, DestObject::SIZE),
            sect::bytes_of(np, DestPart::SIZE),
            sect::bytes_of(ns, DestState::SIZE),
        ];
        let sizes: Vec<usize> =
            sizes.iter().map(|s| s.ok_or_else(|| malformed(id, "counts"))).collect::<Result<_, _>>()?;
        let (offs, total) = sect::layout(16, &sizes).ok_or_else(|| malformed(id, "counts"))?;
        if total != d.len() || !sect::padding_is_zero(d, 16, &offs, &sizes) {
            return Err(malformed(id, "length or padding is not canonical"));
        }
        let v = Self {
            objects: Records::new(&d[offs[0]..], no as usize).ok_or_else(|| malformed(id, "objects"))?,
            parts: Records::new(&d[offs[1]..], np as usize).ok_or_else(|| malformed(id, "parts"))?,
            states: Records::new(&d[offs[2]..], ns as usize).ok_or_else(|| malformed(id, "states"))?,
        };
        for (i, o) in v.objects.iter().enumerate() {
            if (o.part_first as u64 + o.part_count as u64) > np as u64 {
                return Err(malformed(id, format!("object {i} parts out of range")));
            }
            if o.ruin_part != NONE_U16 && o.ruin_part as u32 >= o.part_count {
                return Err(malformed(id, format!("object {i} ruin part out of range")));
            }
            for p in o.part_first..o.part_first + o.part_count {
                if v.parts.get(p as usize).map(|p| p.object) != Some(i as u32) {
                    return Err(malformed(id, format!("part {p} does not point back to object {i}")));
                }
            }
        }
        for (i, p) in v.parts.iter().enumerate() {
            if p.object >= no || (p.state_first as u64 + p.state_count as u64) > ns as u64 || p.state_count == 0 {
                return Err(malformed(id, format!("part {i} references out of range")));
            }
            for s in p.state_first..p.state_first + p.state_count as u32 {
                if v.states.get(s as usize).map(|s| s.part) != Some(i as u32) {
                    return Err(malformed(id, format!("state {s} does not point back to part {i}")));
                }
            }
        }
        Ok(v)
    }

    /// Copy into an owned graph.
    pub fn to_owned_graph(&self) -> DestructionGraph {
        DestructionGraph { objects: self.objects.to_vec(), parts: self.parts.to_vec(), states: self.states.to_vec() }
    }
}

/// Encode `META`: UTF-8 lines `key=value\n` in the given order (writers pass a fixed order; no clocks, so the
/// bytes are reproducible).
pub fn encode_meta(entries: &[(String, String)]) -> Vec<u8> {
    let mut s = String::new();
    for (k, v) in entries {
        assert!(!k.contains(['=', '\n']) && !v.contains('\n'), "META key/value must not contain '=' / newline");
        s.push_str(k);
        s.push('=');
        s.push_str(v);
        s.push('\n');
    }
    s.into_bytes()
}

/// Decode `META`.
pub fn decode_meta(c: &Chunk<'_>) -> Result<Vec<(String, String)>, FormatError> {
    let s = core::str::from_utf8(c.data).map_err(|_| malformed(c.id, "not UTF-8"))?;
    let mut out = Vec::new();
    for line in s.split_terminator('\n') {
        let (k, v) = line.split_once('=').ok_or_else(|| malformed(c.id, "line without '='"))?;
        out.push((k.to_string(), v.to_string()));
    }
    if !s.is_empty() && !s.ends_with('\n') {
        return Err(malformed(c.id, "last line not terminated"));
    }
    Ok(out)
}
