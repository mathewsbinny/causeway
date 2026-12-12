//! `WATR`: the water layer's description and its transitions (docs/reference/file-formats.md 6.3.8, round CW7).
//!
//! The water layer itself is a navmesh: each boat class bakes polygons at the water surface into its own `TILE`
//! layer (navigable where the water is at least the draft deep and no solid crosses the waterline band, eroded by
//! the class radius), so corridors, HPA*, the vehicle planner and run-time rebuilds work on it as on any class.
//! `WATR` adds what the navmesh does not hold: per boat class its water settings, the water bodies' surfaces, and
//! the **transition links** between the water layer and a foot class's navmesh, for the multimodal planner (CW9):
//! beach landing points, dock / pier boarding points and boat spawner seats.
//!
//! Payload: a 16-byte header (`class_count`, `body_count`, `link_count`, reserved; u32 each), then three sections
//! at 16-byte boundaries, padded to 16: [`WaterClass`] (32 B) sorted by class id, [`WaterLevel`] (32 B) in scene
//! order, [`WaterLink`] (48 B) grouped by boat class in class order (each class's range in its record).

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at};
use crate::sect;

/// `WATR`: the water layer.
pub const WATR: ChunkId = ChunkId(*b"WATR");

crate::record! {
    /// A boat class's water-layer settings (32 bytes).
    pub struct WaterClass(32) {
        /// Boat class id.
        class: u16,
        /// Its navmesh layer.
        layer: u16,
        /// Draft: water at least this deep is navigable, mm.
        draft_mm: u32,
        /// Waterline band above the surface, mm: a solid lower than this over the water blocks the hull.
        above_mm: u32,
        /// Water shallower than this is `AREA_SHALLOW`, mm.
        shallow_mm: u32,
        /// Shore buffer (the class radius), mm.
        radius_mm: u32,
        /// First transition link.
        link_first: u32,
        /// Transition links.
        link_count: u32,
        /// Water-layer polygons baked (at bake time).
        polys: u32,
    }
}

crate::record! {
    /// A water body's surface (32 bytes), in the scene's `WATR` order.
    pub struct WaterLevel(32) {
        /// The scene's water body id.
        body: u32,
        /// Kind (0 sea, 1 river, 2 pond).
        kind: u8,
        /// Reserved, zero.
        reserved0: u8,
        /// Reserved, zero.
        reserved1: u16,
        /// Surface height (the highest surface vertex), mm.
        surface_mm: i32,
        /// Plan bounds, low corner, mm.
        min_mm: [i32; 2],
        /// Plan bounds, high corner, mm.
        max_mm: [i32; 2],
        /// Reserved, zero.
        reserved2: u32,
    }
}

/// Transition kind: a beach landing point (the bow over shallow shore, infantry ground at most `beach rise` above
/// the water).
pub const XL_BEACH: u8 = 1;
/// Transition kind: a dock / pier boarding point (a scene dock site's edge).
pub const XL_DOCK: u8 = 2;
/// Transition kind: a boat spawner's seat (the boat's home pose; land = the seat's exit, else its entry, on the foot
/// layer).
pub const XL_SPAWN_SEAT: u8 = 3;

/// Transition flag: a soldier may board here (foot -> boat).
pub const XL_BOARD: u8 = 1;
/// Transition flag: a soldier may get off here (boat -> foot).
pub const XL_ALIGHT: u8 = 2;
/// Transition flag: the land point is on the foot class's largest island (at bake time).
pub const XL_MAIN_ISLAND: u8 = 4;
/// Transition flag: the water point is not on the water layer (a spawner whose pose lies in the shore buffer or
/// off the water: the boat starts there and drives onto the layer).
pub const XL_OFF_LAYER: u8 = 8;

/// "No seat" / "no site".
pub const XL_NONE: u32 = u32::MAX;

crate::record! {
    /// A transition between the water layer and a foot class's navmesh (48 bytes).
    pub struct WaterLink(48) {
        /// [`XL_BEACH`], [`XL_DOCK`] or [`XL_SPAWN_SEAT`].
        kind: u8,
        /// [`XL_BOARD`] | [`XL_ALIGHT`] | [`XL_MAIN_ISLAND`] | [`XL_OFF_LAYER`].
        flags: u8,
        /// Seat number ([`XL_SPAWN_SEAT`]), else 0xFF.
        seat: u8,
        /// Reserved, zero.
        reserved: u8,
        /// Boat class id.
        boat_class: u16,
        /// Foot class id.
        foot_class: u16,
        /// The scene site id (dock, spawner), else [`XL_NONE`].
        site: u32,
        /// Water body index (into the [`WaterLevel`] table).
        body: u32,
        /// Where the boat stops (on the water layer unless [`XL_OFF_LAYER`]), mm.
        water: [i32; 3],
        /// The boat's heading there, milliradians counter-clockwise from +x (bow towards the shore, along the dock,
        /// the spawner's heading).
        yaw_mrad: i32,
        /// The foot class's point (on its navmesh), mm.
        land: [i32; 3],
        /// How near the soldier must be to board (the seat's entry radius), or the bow's reach, mm.
        radius_mm: u32,
    }
}

/// The owned contents of a `WATR` chunk.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WaterData {
    /// Boat classes, sorted by id.
    pub classes: Vec<WaterClass>,
    /// Water bodies, scene order.
    pub bodies: Vec<WaterLevel>,
    /// Transition links, grouped by class.
    pub links: Vec<WaterLink>,
}

impl WaterData {
    /// Whether there is nothing to write.
    pub fn is_empty(&self) -> bool {
        self.classes.is_empty() && self.bodies.is_empty() && self.links.is_empty()
    }

    /// The payload.
    pub fn encode(&self) -> Vec<u8> {
        let mut h = Vec::new();
        for n in [self.classes.len() as u32, self.bodies.len() as u32, self.links.len() as u32, 0] {
            h.extend_from_slice(&n.to_le_bytes());
        }
        let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
        for r in &self.classes {
            r.push_to(&mut a);
        }
        for r in &self.bodies {
            r.push_to(&mut b);
        }
        for r in &self.links {
            r.push_to(&mut c);
        }
        sect::write(&h, &[&a, &b, &c])
    }
}

/// A validated `WATR` chunk, read in place.
#[derive(Clone, Copy, Debug)]
pub struct WaterView<'a> {
    /// Boat classes.
    pub classes: Records<'a, WaterClass>,
    /// Water bodies.
    pub bodies: Records<'a, WaterLevel>,
    /// Transition links.
    pub links: Records<'a, WaterLink>,
}

impl<'a> WaterView<'a> {
    /// Validate a `WATR` chunk: canonical layout, classes sorted and among `class_ids` (the file's `CLAS`), link
    /// ranges contiguous and in class order, links' classes, kinds, flags and bodies valid, reserved fields zero.
    pub fn parse(c: &Chunk<'a>, class_ids: &[u16]) -> Result<Self, FormatError> {
        let (id, d) = (c.id, c.data);
        let count = |o| get_at::<u32>(d, o).ok_or_else(|| malformed(id, "header truncated"));
        let (nc, nb, nl) = (count(0)?, count(4)?, count(8)?);
        if count(12)? != 0 {
            return Err(malformed(id, "reserved header field"));
        }
        let bad = || malformed(id, "counts");
        let sizes = [
            sect::bytes_of(nc, WaterClass::SIZE).ok_or_else(bad)?,
            sect::bytes_of(nb, WaterLevel::SIZE).ok_or_else(bad)?,
            sect::bytes_of(nl, WaterLink::SIZE).ok_or_else(bad)?,
        ];
        let (o, total) = sect::layout(16, &sizes).ok_or_else(bad)?;
        if total != d.len() || !sect::padding_is_zero(d, 16, &o, &sizes) {
            return Err(malformed(id, "length or padding is not canonical"));
        }
        let v = Self {
            classes: Records::new(&d[o[0]..], nc as usize).ok_or_else(bad)?,
            bodies: Records::new(&d[o[1]..], nb as usize).ok_or_else(bad)?,
            links: Records::new(&d[o[2]..], nl as usize).ok_or_else(bad)?,
        };
        let mut next = 0u32;
        let mut prev: Option<u16> = None;
        for wc in v.classes.iter() {
            if prev.is_some_and(|p| p >= wc.class) || !class_ids.contains(&wc.class) {
                return Err(malformed(id, "water class unsorted or not in CLAS"));
            }
            if wc.link_first != next || wc.link_first.checked_add(wc.link_count).is_none_or(|e| e > nl) {
                return Err(malformed(id, "link range"));
            }
            for l in v.links.iter().skip(wc.link_first as usize).take(wc.link_count as usize) {
                if l.boat_class != wc.class {
                    return Err(malformed(id, "link outside its class's range"));
                }
            }
            next = wc.link_first + wc.link_count;
            prev = Some(wc.class);
        }
        if next != nl {
            return Err(malformed(id, "links not covered by the class ranges"));
        }
        for b in v.bodies.iter() {
            if b.kind > 2 || b.reserved0 != 0 || b.reserved1 != 0 || b.reserved2 != 0 {
                return Err(malformed(id, "water body kind or reserved field"));
            }
        }
        for l in v.links.iter() {
            let known_flags = XL_BOARD | XL_ALIGHT | XL_MAIN_ISLAND | XL_OFF_LAYER;
            if !(XL_BEACH..=XL_SPAWN_SEAT).contains(&l.kind)
                || l.flags & !known_flags != 0
                || l.reserved != 0
                || !class_ids.contains(&l.foot_class)
                || l.body >= nb
            {
                return Err(malformed(id, "link kind, flags, class or body"));
            }
        }
        Ok(v)
    }

    /// Copy out.
    pub fn to_owned_data(&self) -> WaterData {
        WaterData { classes: self.classes.to_vec(), bodies: self.bodies.to_vec(), links: self.links.to_vec() }
    }

    /// The water class record of a boat class.
    pub fn class(&self, class: u16) -> Option<WaterClass> {
        self.classes.iter().find(|c| c.class == class)
    }

    /// The transition links of a boat class.
    pub fn links_of(&self, class: u16) -> Vec<WaterLink> {
        match self.class(class) {
            Some(c) => self.links.iter().skip(c.link_first as usize).take(c.link_count as usize).collect(),
            None => Vec::new(),
        }
    }
}
