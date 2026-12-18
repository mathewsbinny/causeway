//! Per-class pipeline settings in cells, derived from an [`AgentClass`] (docs/explanation/techniques.md 3.1 / 3.2).

use causeway_format::common::{AgentClass, CLASS_PRONE, Domain};

use crate::raster::det_cos;

/// Prone clearance of foot classes, mm (docs/explanation/techniques.md 3.1: 0.6 m [E]). `AgentClass` has no prone
/// height; a foot class with a crouch height and the [`CLASS_PRONE`] flag gets prone areas too.
pub const PRONE_HEIGHT_MM: u32 = 600;
/// Minimum island area of foot classes, mm^2 (docs/explanation/techniques.md 3.2: 8 m^2).
pub const MIN_REGION_FOOT_MM2: u64 = 8_000_000;
/// Minimum island area of vehicle classes, mm^2 (20 m^2).
pub const MIN_REGION_VEHICLE_MM2: u64 = 20_000_000;
/// Regions smaller than this many cells merge into a neighbour (Recast's default 20 x 20).
pub const MERGE_REGION_CELLS: i32 = 400;
/// Maximum contour edge length, mm (12 m).
pub const MAX_EDGE_MM: u32 = 12_000;
/// Maximum contour deviation, tenths of a cell (1.3 cells).
pub const MAX_ERROR_TENTHS: i32 = 13;
/// Detail sample spacing, cells.
pub const DETAIL_STEP: i32 = 6;
/// Detail height error that adds a sample, cell heights.
pub const DETAIL_MAX_ERROR: i64 = 1;

/// A class's pipeline settings, all in cells (x, y: `cell_mm`; z: `cell_h_mm`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClassParams {
    /// Class id.
    pub class: u16,
    /// Layer the tiles go to.
    pub layer: u16,
    /// Cell size, mm.
    pub cell_mm: u32,
    /// Cell height, mm.
    pub cell_h_mm: u32,
    /// Grid origin, mm.
    pub origin_mm: [i32; 3],
    /// Tile size, cells.
    pub tile: i32,
    /// Border cells around a tile (`ceil(r / cs) + 3`).
    pub border: i32,
    /// Standing clearance, cell heights (ceil).
    pub stand: i32,
    /// Crouch clearance, cell heights (0 = none).
    pub crouch: i32,
    /// Prone clearance, cell heights (0 = none).
    pub prone: i32,
    /// Maximum step, cell heights (rounded up for ground classes, CW14; floor for boats).
    pub climb: i32,
    /// Height subdivisions: the class's cell height over the rasterising class's (1 for a class that rasterises
    /// itself). Span tops are also kept in these finer units ([`super::field::FieldSpan::top_f`]).
    pub sub: i32,
    /// Maximum step in the rasterising class's cell heights (rounded up, CW14): the climb test compares the fine tops, so a
    /// coarse class sees the true step within one fine cell height (round CW7; before, tops rounded up to the coarse
    /// cell height made a 0.2 m kerb read 0.4 m for the 0.2 m vehicle cells).
    pub climb_f: i32,
    /// The rasterising class's cell height, mm (`cell_h_mm / sub`).
    pub fine_h_mm: u32,
    /// Boat classes: the water layer's settings (round CW7), `None` for ground classes.
    pub water: Option<WaterParams>,
    /// Erosion radius, cells (ceil).
    pub radius: i32,
    /// Erosion threshold, chamfer units (2 per cell): a floor is kept when its centre is at least the class radius
    /// from the nearest blocked cell, i.e. its chamfer distance from the edge cell (whose centre is half a cell in) is
    /// at least `2 r / cell - 1` (round BOT-PERF-2). Rounding the radius up to whole cells first (Recast's
    /// `2 ceil(r / cell)`) kept centres half a cell further out on top of the rasteriser's own widening of the walls,
    /// and closed a 1.3 m doorway in a diagonal wall to the infantry's 0.4 m radius (MP_012GR objective 3). Foot
    /// classes only; vehicles keep `2 ceil(r / cell)`.
    pub erode_thr: u16,
    /// Wading / fording depth, cell heights (floor).
    pub wade: i32,
    /// Foot class (walk-only areas walkable, postures).
    pub foot: bool,
    /// Maximum slope as tan * 1000, checked on the heightfield's gradient (classes whose cells are coarser than
    /// the rasterising class: their spans' slope flags come from the finer class's limit).
    pub slope_tan_milli: Option<i64>,
    /// Islands smaller than this many cells are dropped.
    pub min_region: i32,
    /// Regions smaller than this many cells merge into a neighbour.
    pub merge_region: i32,
    /// Maximum contour edge length, cells.
    pub max_edge: i32,
}

/// Waterline band above the surface when a boat class has no height, mm (BF1943 seanav's `BAND_ABOVE`, 2 m).
pub const BAND_ABOVE_DEFAULT_MM: u32 = 2000;

/// A boat class's water-layer settings, in the rasterising class's cell heights (docs/explanation/techniques.md 3.6.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WaterParams {
    /// Draft: water at least this deep is navigable (ceil).
    pub draft_f: i32,
    /// Waterline band above the surface: a solid lower than this over the water blocks the hull (ceil).
    pub above_f: i32,
    /// Water shallower than this is [`causeway_format::nav::AREA_SHALLOW`] (slower, costlier): twice the draft.
    pub shallow_f: i32,
}

impl ClassParams {
    /// The settings of a ground or boat class `c` in the rasterisation group led by `leader` (`c` itself when it
    /// rasterises: then no gradient slope check and no height subdivision).
    pub fn of(c: &AgentClass, leader: &AgentClass) -> Self {
        let gradient_slope = c.id != leader.id;
        let cell = c.cell_mm.max(1);
        let ch = c.cell_h_mm.max(1);
        let fch = if gradient_slope { leader.cell_h_mm.max(1) } else { ch };
        let sub = (ch / fch).max(1) as i32;
        let fine_h_mm = ch / sub as u32;
        let foot = Domain::from_u8(c.domain) == Some(Domain::Foot);
        let water = (Domain::from_u8(c.domain) == Some(Domain::Boat)).then(|| {
            let above = if c.height_mm > 0 { c.height_mm } else { BAND_ABOVE_DEFAULT_MM };
            WaterParams {
                draft_f: c.water_mm.div_ceil(fine_h_mm) as i32,
                above_f: above.div_ceil(fine_h_mm) as i32,
                shallow_f: (2 * c.water_mm).div_ceil(fine_h_mm) as i32,
            }
        });
        let ceil_h = |mm: u32| mm.div_ceil(ch) as i32;
        let stand = ceil_h(c.height_mm).max(1);
        let crouch = if foot && c.crouch_height_mm > 0 && c.crouch_height_mm < c.height_mm {
            ceil_h(c.crouch_height_mm)
        } else {
            0
        };
        let prone = if crouch > 0 && c.flags & CLASS_PRONE != 0 && PRONE_HEIGHT_MM < c.crouch_height_mm {
            ceil_h(PRONE_HEIGHT_MM)
        } else {
            0
        };
        let cell_area = cell as u64 * cell as u64;
        let min_area = if foot { MIN_REGION_FOOT_MM2 } else { MIN_REGION_VEHICLE_MM2 };
        // Boats: the water is flat; no slope check, and levels within one cell height connect (a surface's fine
        // heights may differ by a rounding step from column to column).
        let slope_tan_milli = (gradient_slope && water.is_none()).then(|| {
            let cos = det_cos((c.slope_cdeg as f64 / 100.0).to_radians());
            let sin = (1.0 - cos * cos).max(0.0).sqrt();
            (sin / cos.max(1e-9) * 1000.0).round() as i64
        });
        Self {
            class: c.id,
            layer: c.layer,
            cell_mm: cell,
            cell_h_mm: ch,
            origin_mm: c.origin_mm,
            tile: c.tile_cells as i32,
            border: c.radius_mm.div_ceil(cell) as i32 + 3,
            stand,
            crouch,
            prone,
            // Rounded up (round CW14): two surfaces a true step apart can read up to one cell height more once their
            // tops are quantised, so rounding down rejected real steps (DICE's 0.28 m infantry step read 0.2 m, and a
            // 0.28 m door threshold closed a house). Rounding up accepts every step up to the class's and, at worst,
            // one cell height more.
            climb: if water.is_some() { ((c.step_mm / ch) as i32).max(1) } else { c.step_mm.div_ceil(ch) as i32 },
            sub,
            climb_f: if water.is_some() {
                ((c.step_mm / fine_h_mm) as i32).max(sub)
            } else {
                c.step_mm.div_ceil(fine_h_mm) as i32
            },
            fine_h_mm,
            water,
            radius: c.radius_mm.div_ceil(cell) as i32,
            erode_thr: if c.radius_mm == 0 {
                0
            } else if foot {
                // Along a grid axis this keeps centres at least r from the blocked cell only when frac(r / cell) is
                // 0 or over 1/2 (review BP3 NIT1): at cell 300 / r 400 a 1.22 m axis door would open with centres
                // 0.25 m off. Every shipped foot class is 400 / 200. Convex corners keep centres 0.34-0.39 m off at
                // 400 / 200 (the voxelised jamb's whole cell counts as wall); measuring to the true wall needs the
                // obstacle's extent inside each cell (follow-up CW-SUBCELL-1).
                debug_assert!(
                    c.radius_mm.is_multiple_of(cell) || 2 * (c.radius_mm % cell) > cell,
                    "foot class {}: radius {} mm over cell {} mm has a fraction in (0, 1/2]",
                    c.id,
                    c.radius_mm,
                    cell
                );
                ((2 * c.radius_mm).div_ceil(cell).max(2) - 1) as u16
            } else {
                // vehicles keep Recast's whole-cell margin: their coarse cells' extra half cell is steering room
                (2 * c.radius_mm.div_ceil(cell)) as u16
            },
            wade: (c.water_mm / ch) as i32,
            foot,
            slope_tan_milli,
            min_region: min_area.div_ceil(cell_area) as i32,
            merge_region: MERGE_REGION_CELLS,
            max_edge: (MAX_EDGE_MM / cell).max(1) as i32,
        }
    }

    /// The lowest clearance any posture of the class fits.
    pub fn min_height(&self) -> i32 {
        if self.prone > 0 {
            self.prone
        } else if self.crouch > 0 {
            self.crouch
        } else {
            self.stand
        }
    }

    /// Tile window size including the border, cells.
    pub fn window(&self) -> i32 {
        self.tile + 2 * self.border
    }
}
