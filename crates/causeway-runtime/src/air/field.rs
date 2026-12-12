//! The flight field of one air class, read in place from the `.cwnav`'s `AIRF` chunk: per cell the highest solid
//! and the flight floor (docs/reference/file-formats.md 6.3.7), plus the class's spots, lanes and drop zones.

use causeway_format::NavView;
use causeway_format::air::{AirClassRec, AirDrop, AirLane, AirSpot, AirTileView};

use super::AirError;

/// One air class's field.
#[derive(Clone, Debug)]
pub struct AirField<'a> {
    /// The class record.
    pub rec: AirClassRec,
    tiles: Vec<Option<AirTileView<'a>>>,
    /// Landing spots of the class.
    pub spots: Vec<AirSpot>,
    /// Lanes and air entries of the class.
    pub lanes: Vec<AirLane>,
    /// Parachute drop zones of the class.
    pub drops: Vec<AirDrop>,
    n: usize,
    cell: f64,
    x0: f64,
    y0: f64,
}

impl<'a> AirField<'a> {
    /// The field of air class `class` in a `.cwnav` (validated at open).
    pub fn new(view: &NavView<'a>, class: u16) -> Result<Self, AirError> {
        let air = view.air.ok_or(AirError::NoAirLayer)?;
        let rec = air.class(class).ok_or(AirError::NotAirClass)?;
        let (tw, th) = (rec.tiles_x as usize, rec.tiles_y as usize);
        let mut tiles = vec![None; tw * th];
        for ty in 0..th {
            for tx in 0..tw {
                tiles[ty * tw + tx] = air.tile(rec.layer, rec.tx0 + tx as i32, rec.ty0 + ty as i32);
            }
        }
        let n = rec.tile_cells as usize;
        let cell = rec.cell_mm as f64 / 1000.0;
        Ok(Self {
            rec,
            tiles,
            spots: air.spots.iter().filter(|s| s.class == class).collect(),
            lanes: air.lanes.iter().filter(|l| l.class == class).collect(),
            drops: air.drops.iter().filter(|d| d.class == class).collect(),
            n,
            cell,
            x0: rec.origin_mm[0] as f64 / 1000.0 + rec.tx0 as f64 * n as f64 * cell,
            y0: rec.origin_mm[1] as f64 / 1000.0 + rec.ty0 as f64 * n as f64 * cell,
        })
    }

    /// Cells across the field.
    pub fn width(&self) -> usize {
        self.rec.tiles_x as usize * self.n
    }

    /// Cells down the field.
    pub fn height(&self) -> usize {
        self.rec.tiles_y as usize * self.n
    }

    /// Cell size, metres.
    pub fn cell(&self) -> f64 {
        self.cell
    }

    /// World (x, y) of the field's corner (cell (0, 0)'s corner).
    pub fn corner(&self) -> (f64, f64) {
        (self.x0, self.y0)
    }

    /// The ceiling, world z.
    pub fn ceiling(&self) -> f64 {
        self.rec.ceiling_mm as f64 / 1000.0
    }

    /// World z of a stored height.
    pub fn z_of(&self, h: u16) -> f64 {
        (self.rec.origin_mm[2] as f64 + h as f64 * self.rec.quantum_mm as f64) / 1000.0
    }

    /// The field cell holding world (x, y), if inside.
    pub fn cell_of(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let gx = ((x - self.x0) / self.cell).floor();
        let gy = ((y - self.y0) / self.cell).floor();
        (gx >= 0.0 && gy >= 0.0 && (gx as usize) < self.width() && (gy as usize) < self.height())
            .then_some((gx as usize, gy as usize))
    }

    /// World (x, y) of a cell's centre.
    pub fn centre(&self, gx: usize, gy: usize) -> (f64, f64) {
        (self.x0 + (gx as f64 + 0.5) * self.cell, self.y0 + (gy as f64 + 0.5) * self.cell)
    }

    fn at(&self, gx: usize, gy: usize) -> Option<(AirTileView<'a>, usize)> {
        let tw = self.rec.tiles_x as usize;
        let t = self.tiles.get((gy / self.n) * tw + gx / self.n).copied().flatten()?;
        Some((t, (gy % self.n) * self.n + gx % self.n))
    }

    /// The stored top of a cell (0 = no solid).
    pub fn top_h(&self, gx: usize, gy: usize) -> u16 {
        self.at(gx, gy).and_then(|(t, k)| t.top.get(k)).unwrap_or(0)
    }

    /// The stored floor of a cell.
    pub fn floor_h(&self, gx: usize, gy: usize) -> u16 {
        self.at(gx, gy).and_then(|(t, k)| t.floor.get(k)).unwrap_or(self.rec.empty_floor)
    }

    /// The cell flags (`CELL_*`).
    pub fn flags(&self, gx: usize, gy: usize) -> u8 {
        self.at(gx, gy).and_then(|(t, k)| t.flags.get(k)).unwrap_or(0)
    }

    /// The flight floor at world (x, y); outside the field `+inf` (not flyable).
    pub fn floor_z(&self, x: f64, y: f64) -> f64 {
        match self.cell_of(x, y) {
            Some((gx, gy)) => self.z_of(self.floor_h(gx, gy)),
            None => f64::INFINITY,
        }
    }

    /// The highest solid at world (x, y), `None` where there is none (or outside the field).
    pub fn top_z(&self, x: f64, y: f64) -> Option<f64> {
        let (gx, gy) = self.cell_of(x, y)?;
        let h = self.top_h(gx, gy);
        (h != 0).then(|| self.z_of(h))
    }

    /// Whether a point may be flown: inside the field, on or above the floor, at or below the ceiling.
    pub fn point_ok(&self, p: [f64; 3]) -> bool {
        p[2] >= self.floor_z(p[0], p[1]) - 1e-6 && p[2] <= self.ceiling() + 1e-6
    }

    /// Whether the straight segment a -> b stays flyable (sampled every half cell, both ends included).
    pub fn segment_clear(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        let d = ((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])).sqrt();
        let steps = ((d / (self.cell * 0.5)).ceil() as usize).max(1);
        (0..=steps).all(|k| {
            let f = k as f64 / steps as f64;
            self.point_ok([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f])
        })
    }

    /// How far a point is below the floor (0 when it is flyable in height).
    pub fn deficit(&self, p: [f64; 3]) -> f64 {
        (self.floor_z(p[0], p[1]) - p[2]).max(0.0)
    }
}
