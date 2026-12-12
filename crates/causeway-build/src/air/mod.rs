//! The air layer bake (round CW8, docs/explanation/techniques.md 3.7.1): per air class (rotary or fixed wing) a 2.5-D
//! flight field ([`field`]), landing spots, take-off / landing lanes or air entries and parachute drop zones
//! ([`sites`]), written as the `.cwnav`'s `AIRF` chunk. [`measure`] counts the overhangs the 2.5-D field cannot
//! represent (the measurement docs/explanation/techniques.md asks for before any sparse voxel octree).
//!
//! Class parameters: the clearances, margins, cruise height and lane rules are [E] estimates or the user's BF1943
//! `airnav1943` values (marked [B]); see [`AirParams`].

pub mod field;
pub mod measure;
pub mod sites;

use causeway_format::air::AirData;
use causeway_format::hash::Hash128;
use causeway_format::scene::SceneView;
use causeway_format::{AgentClass, Domain};

/// The air bake's algorithm tag: joins the `.cwnav` source hash of scenes that have air classes (only those, so
/// the ground-only bakes keep their hashes).
pub const AIR_VERSION: &str = "air-1";

/// The bake parameters of one air class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AirParams {
    /// Rotary or fixed wing.
    pub domain: Domain,
    /// Horizontal clearance radius the floor is grown by, mm: at least the class radius; helicopters 10 m [E],
    /// aeroplanes 25 m [B: airnav1943 `radius`].
    pub clear_r_mm: u32,
    /// Vertical clearance over the grown top, mm: helicopters 5 m [E], aeroplanes 10 m [E].
    pub clear_v_mm: u32,
    /// Air around the scene's bounds, mm: helicopters 300 m, aeroplanes 600 m [B: airnav1943 `MARGIN`].
    pub margin_mm: u32,
    /// Floor over the open sea above its surface, mm: helicopters 5 m [E], aeroplanes 30 m [B: `SEA_CLEAR`].
    pub sea_clear_mm: u32,
    /// The ceiling over the highest floor, mm: helicopters 200 m, aeroplanes 600 m [E] (BFBC2's "too high" limit
    /// is not in the scene).
    pub headroom_mm: u32,
    /// Cruise height over the floor, mm: aeroplanes 60 m [B: `cruise_agl`], helicopters 40 m [E].
    pub cruise_agl_mm: u32,
    /// Landing spots on open ground: clear radius, mm (15 m, docs/explanation/techniques.md 3.7).
    pub land_radius_mm: u32,
    /// Landing spots: the tops within the radius stay within this of the centre's, mm (1 m [E]).
    pub land_flat_mm: u32,
    /// Landing spots: at least this far apart, mm (60 m [E]).
    pub land_spacing_mm: u32,
    /// Parachute drift radius around a drop zone's ground point, mm (30 m [E]).
    pub drop_radius_mm: u32,
    /// Lowest parachute exit height over the ground, mm: helicopters 30 m, aeroplanes 60 m [E].
    pub drop_exit_mm: u32,
}

impl AirParams {
    /// The parameters of an air class (`None` for other domains).
    pub fn of(c: &AgentClass) -> Option<Self> {
        let domain = Domain::from_u8(c.domain)?;
        Some(match domain {
            Domain::RotaryWing => Self {
                domain,
                clear_r_mm: c.radius_mm.max(10_000),
                clear_v_mm: 5_000,
                margin_mm: 300_000,
                sea_clear_mm: 5_000,
                headroom_mm: 200_000,
                cruise_agl_mm: 40_000,
                land_radius_mm: 15_000,
                land_flat_mm: 1_000,
                land_spacing_mm: 60_000,
                drop_radius_mm: 30_000,
                drop_exit_mm: 30_000,
            },
            Domain::FixedWing => Self {
                domain,
                clear_r_mm: c.radius_mm.max(25_000),
                clear_v_mm: 10_000,
                margin_mm: 600_000,
                sea_clear_mm: 30_000,
                headroom_mm: 600_000,
                cruise_agl_mm: 60_000,
                land_radius_mm: 15_000,
                land_flat_mm: 1_000,
                land_spacing_mm: 60_000,
                drop_radius_mm: 30_000,
                drop_exit_mm: 60_000,
            },
            _ => return None,
        })
    }
}

/// What the air bake produced (counts only).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AirReport {
    /// Air classes.
    pub classes: u32,
    /// Field tiles stored.
    pub tiles: u32,
    /// Field cells over all classes' grids.
    pub cells: u64,
    /// Landing spots.
    pub spots: u32,
    /// Lanes and air entries.
    pub lanes: u32,
    /// Parachute drop zones.
    pub drops: u32,
    /// `AIRF` payload bytes.
    pub bytes: u64,
}

impl AirReport {
    /// One line, `key=value` pairs.
    pub fn line(&self) -> String {
        format!(
            "air_classes={} air_tiles={} air_cells={} spots={} lanes={} drops={} airf_bytes={}",
            self.classes, self.tiles, self.cells, self.spots, self.lanes, self.drops, self.bytes
        )
    }
}

/// Whether a class list has an air class.
pub fn has_air(classes: &[AgentClass]) -> bool {
    classes.iter().any(|c| AirParams::of(c).is_some())
}

/// The `.cwnav` source hash of a scene with air classes: the ground bake's tag plus [`AIR_VERSION`].
pub fn source_hash(scene_bytes: &[u8]) -> [u8; 16] {
    Hash128::new()
        .update(b"causeway-bake\0")
        .update_framed(crate::bake::BAKER_VERSION.as_bytes())
        .update_framed(AIR_VERSION.as_bytes())
        .update_framed(scene_bytes)
        .finish()
}

/// Bake the air layer of every air class of a scene (empty when it has none).
pub fn bake_air(s: &SceneView<'_>, threads: usize) -> (AirData, AirReport) {
    let mut data = AirData::default();
    let mut report = AirReport::default();
    let mut classes: Vec<AgentClass> = s.classes.iter().filter(|c| AirParams::of(c).is_some()).collect();
    classes.sort_by_key(|c| c.id);
    if classes.is_empty() {
        return (data, report);
    }
    let tris = field::scene_tris(s);
    let Some(b) = field::bounds(s, &tris) else {
        return (data, report);
    };
    for c in &classes {
        let p = AirParams::of(c).expect("air class");
        let g = field::build(c, &p, s, &tris, &b, threads);
        report.cells += (g.w * g.h) as u64;
        let tiles = g.tiles();
        report.tiles += tiles.len() as u32;
        data.tiles.extend(tiles);
        data.spots.extend(sites::spots(s, c, &p, &g, &b));
        data.lanes.extend(sites::lanes(s, c, &p, &g, &b));
        data.drops.extend(sites::drops(s, c, &p, &g));
        data.classes.push(g.rec);
    }
    report.classes = data.classes.len() as u32;
    report.spots = data.spots.len() as u32;
    report.lanes = data.lanes.len() as u32;
    report.drops = data.drops.len() as u32;
    report.bytes = data.encode().len() as u64;
    (data, report)
}
