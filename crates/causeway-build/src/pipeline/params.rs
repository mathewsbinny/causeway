//! Per-class pipeline settings in cells, derived from an [`AgentClass`] (docs/03-techniques.md 3.1 / 3.2).

use causeway_format::common::{AgentClass, Domain};

use crate::raster::det_cos;

/// Prone clearance of foot classes, mm (docs/03-techniques.md 3.1: 0.6 m [E]). `AgentClass` has no prone field;
/// a foot class with a crouch height gets prone areas too.
pub const PRONE_HEIGHT_MM: u32 = 600;
/// Minimum island area of foot classes, mm^2 (docs/03-techniques.md 3.2: 8 m^2).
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
    /// Maximum step, cell heights (floor).
    pub climb: i32,
    /// Erosion radius, cells (ceil).
    pub radius: i32,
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

impl ClassParams {
    /// The settings of a ground class (`gradient_slope`: check the slope on the heightfield, for classes that read
    /// a finer class's rasterisation).
    pub fn of(c: &AgentClass, gradient_slope: bool) -> Self {
        let cell = c.cell_mm.max(1);
        let ch = c.cell_h_mm.max(1);
        let foot = Domain::from_u8(c.domain) == Some(Domain::Foot);
        let ceil_h = |mm: u32| mm.div_ceil(ch) as i32;
        let stand = ceil_h(c.height_mm).max(1);
        let crouch = if foot && c.crouch_height_mm > 0 && c.crouch_height_mm < c.height_mm {
            ceil_h(c.crouch_height_mm)
        } else {
            0
        };
        let prone = if crouch > 0 && PRONE_HEIGHT_MM < c.crouch_height_mm { ceil_h(PRONE_HEIGHT_MM) } else { 0 };
        let cell_area = cell as u64 * cell as u64;
        let min_area = if foot { MIN_REGION_FOOT_MM2 } else { MIN_REGION_VEHICLE_MM2 };
        let slope_tan_milli = gradient_slope.then(|| {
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
            climb: (c.step_mm / ch) as i32,
            radius: c.radius_mm.div_ceil(cell) as i32,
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
