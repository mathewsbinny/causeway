//! Ground cover and concealment (round BOT-17): the scene's `GCOV` input and the `.cwnav`'s baked `CONC` layer.
//!
//! **`GCOV`** (in `.cwscene`, written only when not empty): what the engine adapter knows about ground cover.
//! - Grass layers ([`CoverLayer`], 16 B): the grass top above the ground, its coverage at full density and the
//!   layer's draw `ViewDistance` (BFBC2: the terrain's undergrowth meshes, `Terrains/<T>/<T>.Visual.res`; height =
//!   mesh height x scale).
//! - Coverage rasters ([`CoverRegion`], 32 B) over the ground: one `u16` per raster cell, low byte the layer index
//!   (`0xFF` = no grass), high byte its weight (0-255). Rasters may overlap; the bake keeps, per 1 m cell, the
//!   layer with the most cover (height x density), earlier regions on ties.
//! - Foliage volumes ([`FoliageRec`], 32 B): vertical cylinders of foliage without collision (an optical density
//!   per metre), or opaque ones ([`FOLIAGE_OPAQUE`]: DICE's AI vision ray stops at every physics material without
//!   the SeeThrough flag, so a bush whose part is not SeeThrough blocks sight completely).
//!
//! Payload: a 16-byte header (`layer_count`, `region_count`, `cell_count`, `volume_count`; u32 each), then four
//! sections at 16-byte boundaries, padded to 16: layers, regions, cells (`u16`), volumes.
//!
//! **`CONC`** (in `.cwnav`; written for every bake since `.cwnav` 1.6, round CONC-ALL, empty with the canonical
//! empty grid frame (origin 0, 1 m cells, no tiles) and its reason in `META` `conc_none` when the scene has no ground
//! cover; written only when not empty before): the concealment grid, 1 m cells in sparse 32 x 32 tiles
//! (Z-up, the scene's frame), and the foliage volumes as given.
//! - Payload: a 16-byte header (`grid_count` = 1, `tile_count`, `volume_count`, `blob_bytes`), then four sections:
//!   [`ConcGrid`] (32 B), [`ConcTile`] (16 B) sorted by (ty, tx), [`FoliageRec`], the tile blob (`u8`).
//! - A tile's payload is [`CONC_TILE_CELLS`]² cells of 8 bytes, row-major (x fastest): ground height (f32,
//!   metres), grass height (u8, cm), coverage (u8, /255), view distance (u8, metres), flags (u8, bit 0 = cell has
//!   ground cover); compressed with `CWLZ1` ([`crate::lz`]).

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at};
use crate::sect;

/// `GCOV`: the scene's ground-cover input.
pub const GCOV: ChunkId = ChunkId(*b"GCOV");
/// `CONC`: the baked concealment layer.
pub const CONC: ChunkId = ChunkId(*b"CONC");
/// Cells per concealment tile side.
pub const CONC_TILE_CELLS: u32 = 32;
/// Bytes per stored cell.
pub const CONC_CELL_BYTES: usize = 8;
/// Raster cell value: no grass.
pub const COVER_NONE: u8 = 0xFF;
/// Foliage flag: blocks sight completely.
pub const FOLIAGE_OPAQUE: u32 = 1;
/// Cell flag: the cell has ground cover.
pub const CELL_PRESENT: u8 = 1;

crate::record! {
    /// A grass layer (16 bytes).
    pub struct CoverLayer(16) {
        /// Grass top above the ground, metres.
        height: f32,
        /// Coverage at full density, `0..=1`.
        density: f32,
        /// The layer's draw `ViewDistance` at scale 1.0, metres (0 = unknown).
        view_distance: f32,
        /// Reserved, zero.
        reserved: u32,
    }
}

crate::record! {
    /// A coverage raster (32 bytes): cell (i, j) covers `origin + [i, i + 1) x cell` by `[j, j + 1) x cell`.
    pub struct CoverRegion(32) {
        /// Plan position of cell (0, 0)'s corner, metres.
        origin: [f32; 2],
        /// Raster cell size, metres.
        cell: f32,
        /// Cells along x.
        width: u32,
        /// Cells along y.
        height: u32,
        /// First cell in the cells section (row-major, x fastest).
        cell_first: u32,
        /// Reserved, zero.
        reserved: [u32; 2],
    }
}

crate::record! {
    /// A foliage volume (32 bytes): a vertical cylinder.
    pub struct FoliageRec(32) {
        /// Centre of the base, metres.
        base: [f32; 3],
        /// Radius, metres.
        radius: f32,
        /// Height above the base, metres.
        height: f32,
        /// Optical density per metre of sight line inside it.
        density: f32,
        /// [`FOLIAGE_OPAQUE`].
        flags: u32,
        /// Reserved, zero.
        reserved: u32,
    }
}

crate::record! {
    /// The concealment grid's frame (32 bytes).
    pub struct ConcGrid(32) {
        /// Plan position of cell (0, 0)'s corner, metres.
        origin: [f32; 2],
        /// Cell size, metres.
        cell: f32,
        /// Cells per tile side ([`CONC_TILE_CELLS`]).
        tile_cells: u32,
        /// Cells with ground cover.
        cells: u32,
        /// Reserved, zero.
        reserved: [u32; 3],
    }
}

crate::record! {
    /// A concealment tile's directory entry (16 bytes).
    pub struct ConcTile(16) {
        /// Tile x.
        tx: i32,
        /// Tile y.
        ty: i32,
        /// Offset of its compressed payload in the blob.
        offset: u32,
        /// Compressed bytes.
        len: u32,
    }
}

/// The scene's ground-cover input (owned).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GroundCoverInput {
    /// Grass layers.
    pub layers: Vec<CoverLayer>,
    /// Coverage rasters.
    pub regions: Vec<CoverRegion>,
    /// Raster cells (`layer | weight << 8`).
    pub cells: Vec<u16>,
    /// Foliage volumes.
    pub volumes: Vec<FoliageRec>,
}

/// A raster cell value: `layer` (or [`COVER_NONE`]) at `weight` (0-255).
pub const fn cover_cell(layer: u8, weight: u8) -> u16 {
    layer as u16 | (weight as u16) << 8
}

fn header16(counts: &[usize]) -> Vec<u8> {
    let mut h = Vec::with_capacity(16);
    for i in 0..4 {
        h.extend_from_slice(&(counts.get(i).copied().unwrap_or(0) as u32).to_le_bytes());
    }
    h
}

fn encode<T: Record>(items: &[T]) -> Vec<u8> {
    crate::common::encode_array(items)
}

/// Read a 16-byte-header sectioned payload with `recs` record sizes (at most 4).
fn sections<'a>(d: &'a [u8], id: ChunkId, recs: &[usize]) -> Result<Vec<(&'a [u8], usize)>, FormatError> {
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

impl GroundCoverInput {
    /// Nothing to bake.
    pub fn is_empty(&self) -> bool {
        self.layers.is_empty() && self.regions.is_empty() && self.cells.is_empty() && self.volumes.is_empty()
    }

    /// The `GCOV` payload.
    pub fn encode(&self) -> Vec<u8> {
        sect::write(
            &header16(&[self.layers.len(), self.regions.len(), self.cells.len(), self.volumes.len()]),
            &[&encode(&self.layers), &encode(&self.regions), &encode(&self.cells), &encode(&self.volumes)],
        )
    }
}

/// The scene's ground-cover input, read in place.
#[derive(Clone, Copy, Debug)]
pub struct GroundCoverView<'a> {
    /// Grass layers.
    pub layers: Records<'a, CoverLayer>,
    /// Coverage rasters.
    pub regions: Records<'a, CoverRegion>,
    /// Raster cells.
    pub cells: Records<'a, u16>,
    /// Foliage volumes.
    pub volumes: Records<'a, FoliageRec>,
}

fn finite_volume(v: &FoliageRec) -> bool {
    v.base.iter().all(|c| c.is_finite())
        && v.radius.is_finite()
        && v.radius > 0.0
        && v.height.is_finite()
        && v.height > 0.0
        && v.density.is_finite()
        && v.density >= 0.0
        && v.flags & !FOLIAGE_OPAQUE == 0
        && v.reserved == 0
}

impl<'a> GroundCoverView<'a> {
    /// None.
    pub fn empty() -> Self {
        Self { layers: Records::empty(), regions: Records::empty(), cells: Records::empty(), volumes: Records::empty() }
    }

    /// Validate a `GCOV` chunk: finite layers, rasters within the cells, layer indices in range, volumes.
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        c.require_major(1)?;
        let s = sections(c.data, GCOV, &[CoverLayer::SIZE, CoverRegion::SIZE, 2, FoliageRec::SIZE])?;
        let v = Self {
            layers: view(s[0], GCOV)?,
            regions: view(s[1], GCOV)?,
            cells: view(s[2], GCOV)?,
            volumes: view(s[3], GCOV)?,
        };
        for (i, l) in v.layers.iter().enumerate() {
            let ok = l.height.is_finite()
                && l.height >= 0.0
                && l.density.is_finite()
                && (0.0..=1.0).contains(&l.density)
                && l.view_distance.is_finite()
                && l.view_distance >= 0.0
                && l.reserved == 0;
            if !ok {
                return Err(malformed(GCOV, format!("layer {i}: height, density or view distance")));
            }
        }
        if v.layers.len() >= COVER_NONE as usize {
            return Err(malformed(GCOV, "too many layers"));
        }
        for (i, r) in v.regions.iter().enumerate() {
            let n = r.width as u64 * r.height as u64;
            let ok = r.origin.iter().all(|c| c.is_finite())
                && r.cell.is_finite()
                && r.cell > 0.0
                && r.cell_first as u64 + n <= v.cells.len() as u64
                && r.reserved == [0; 2];
            if !ok {
                return Err(malformed(GCOV, format!("region {i}: frame or cells out of range")));
            }
        }
        if v.cells.iter().any(|c| {
            let l = (c & 0xFF) as u8;
            l != COVER_NONE && l as usize >= v.layers.len()
        }) {
            return Err(malformed(GCOV, "cell layer out of range"));
        }
        if let Some(i) = v.volumes.iter().position(|x| !finite_volume(&x)) {
            return Err(malformed(GCOV, format!("volume {i}: non-finite or bad size, density or flags")));
        }
        Ok(v)
    }

    /// Copy into owned data.
    pub fn to_owned_input(&self) -> GroundCoverInput {
        GroundCoverInput {
            layers: self.layers.to_vec(),
            regions: self.regions.to_vec(),
            cells: self.cells.to_vec(),
            volumes: self.volumes.to_vec(),
        }
    }

    /// The (layer, weight) of raster `r` at plan point (x, y), if it has grass there.
    pub fn sample(&self, r: &CoverRegion, x: f32, y: f32) -> Option<(CoverLayer, u8)> {
        let i = ((x - r.origin[0]) / r.cell).floor();
        let j = ((y - r.origin[1]) / r.cell).floor();
        if i < 0.0 || j < 0.0 || i >= r.width as f32 || j >= r.height as f32 {
            return None;
        }
        let k = r.cell_first as usize + j as usize * r.width as usize + i as usize;
        let c = self.cells.get(k)?;
        let layer = (c & 0xFF) as u8;
        let weight = (c >> 8) as u8;
        if layer == COVER_NONE || weight == 0 {
            return None;
        }
        Some((self.layers.get(layer as usize)?, weight))
    }
}

/// One baked cell.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConcCell {
    /// Ground height, metres.
    pub ground_z: f32,
    /// Grass top above the ground, cm.
    pub height_cm: u8,
    /// Coverage, /255.
    pub density: u8,
    /// View distance, metres.
    pub view_distance_m: u8,
    /// [`CELL_PRESENT`].
    pub flags: u8,
}

impl ConcCell {
    fn put(&self, b: &mut [u8]) {
        b[0..4].copy_from_slice(&self.ground_z.to_le_bytes());
        b[4] = self.height_cm;
        b[5] = self.density;
        b[6] = self.view_distance_m;
        b[7] = self.flags;
    }

    fn get(b: &[u8]) -> Self {
        Self {
            ground_z: f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            height_cm: b[4],
            density: b[5],
            view_distance_m: b[6],
            flags: b[7],
        }
    }
}

/// The concealment layer (owned), the writer's input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConcData {
    /// The grid frame (meaningless when there are no tiles).
    pub grid: ConcGrid,
    /// Tiles by (ty, tx): their cells, row-major.
    pub tiles: Vec<((i32, i32), Vec<ConcCell>)>,
    /// Foliage volumes.
    pub volumes: Vec<FoliageRec>,
}

/// Cells per tile.
const fn tile_len() -> usize {
    (CONC_TILE_CELLS * CONC_TILE_CELLS) as usize
}

impl ConcData {
    /// Nothing baked.
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty() && self.volumes.is_empty()
    }

    /// The `CONC` payload (tiles must be sorted by (ty, tx), each [`CONC_TILE_CELLS`]² cells).
    pub fn encode(&self) -> Vec<u8> {
        let mut dir = Vec::with_capacity(self.tiles.len());
        let mut blob = Vec::new();
        let mut raw = vec![0u8; tile_len() * CONC_CELL_BYTES];
        for ((ty, tx), cells) in &self.tiles {
            raw.fill(0);
            for (k, c) in cells.iter().enumerate().take(tile_len()) {
                c.put(&mut raw[k * CONC_CELL_BYTES..]);
            }
            let z = crate::lz::compress(&raw);
            dir.push(ConcTile { tx: *tx, ty: *ty, offset: blob.len() as u32, len: z.len() as u32 });
            blob.extend_from_slice(&z);
        }
        // an empty layer (round CONC-ALL: every `.cwnav` since 1.6 has one) gets the canonical empty grid frame
        let grid = if self.tiles.is_empty() {
            ConcGrid { origin: [0.0; 2], cell: 1.0, tile_cells: CONC_TILE_CELLS, cells: 0, reserved: [0; 3] }
        } else {
            self.grid
        };
        sect::write(
            &header16(&[1, dir.len(), self.volumes.len(), blob.len()]),
            &[&encode(&[grid]), &encode(&dir), &encode(&self.volumes), &blob],
        )
    }
}

/// The concealment layer read in place.
#[derive(Clone, Copy, Debug)]
pub struct ConcView<'a> {
    /// The grid frame.
    pub grid: ConcGrid,
    /// The tile directory, sorted by (ty, tx).
    pub tiles: Records<'a, ConcTile>,
    /// Foliage volumes.
    pub volumes: Records<'a, FoliageRec>,
    blob: &'a [u8],
}

impl<'a> ConcView<'a> {
    /// Validate a `CONC` chunk: one grid, a sorted directory within the blob, finite volumes (tiles are
    /// decompressed on use, [`Self::tile`]).
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        c.require_major(1)?;
        let s = sections(c.data, CONC, &[ConcGrid::SIZE, ConcTile::SIZE, FoliageRec::SIZE, 1])?;
        let grids: Records<'a, ConcGrid> = view(s[0], CONC)?;
        let grid = grids.get(0).ok_or_else(|| malformed(CONC, "no grid record"))?;
        if grids.len() != 1
            || !(grid.cell.is_finite() && grid.cell > 0.0)
            || !grid.origin.iter().all(|c| c.is_finite())
            || grid.tile_cells != CONC_TILE_CELLS
            || grid.reserved != [0; 3]
        {
            return Err(malformed(CONC, "grid record"));
        }
        let tiles: Records<'a, ConcTile> = view(s[1], CONC)?;
        let volumes: Records<'a, FoliageRec> = view(s[2], CONC)?;
        let blob = s[3].0.get(..s[3].1).ok_or_else(|| malformed(CONC, "blob"))?;
        let mut prev: Option<(i32, i32)> = None;
        for t in tiles.iter() {
            if prev.is_some_and(|p| p >= (t.ty, t.tx)) {
                return Err(malformed(CONC, "tile directory not sorted by (ty, tx)"));
            }
            prev = Some((t.ty, t.tx));
            if t.offset as u64 + t.len as u64 > blob.len() as u64 {
                return Err(malformed(CONC, "tile out of the blob"));
            }
        }
        if volumes.iter().any(|v| !finite_volume(&v)) {
            return Err(malformed(CONC, "volume"));
        }
        Ok(Self { grid, tiles, volumes, blob })
    }

    /// Decompress tile `i` of the directory.
    pub fn tile(&self, i: usize) -> Result<((i32, i32), Vec<ConcCell>), FormatError> {
        let t = self.tiles.get(i).ok_or_else(|| malformed(CONC, "tile index"))?;
        let z = &self.blob[t.offset as usize..(t.offset + t.len) as usize];
        let raw = crate::lz::decompress(z, tile_len() * CONC_CELL_BYTES)
            .map_err(|e| malformed(CONC, format!("tile ({}, {}): {e}", t.tx, t.ty)))?;
        let cells = raw.as_chunks::<CONC_CELL_BYTES>().0.iter().map(|c| ConcCell::get(c)).collect();
        Ok(((t.ty, t.tx), cells))
    }

    /// Copy everything into owned data (decompresses every tile).
    pub fn to_owned_data(&self) -> Result<ConcData, FormatError> {
        let mut tiles = Vec::with_capacity(self.tiles.len());
        for i in 0..self.tiles.len() {
            tiles.push(self.tile(i)?);
        }
        Ok(ConcData { grid: self.grid, tiles, volumes: self.volumes.to_vec() })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::container::{Container, ContainerWriter};

    fn chunk_round_trip(id: ChunkId, payload: Vec<u8>) -> Vec<u8> {
        let mut w = ContainerWriter::new(*b"TEST", 1, 0, [0; 16]);
        w.add(id, 1, 0, payload);
        w.finish()
    }

    #[test]
    fn gcov_round_trips_and_validates() {
        let input = GroundCoverInput {
            layers: vec![CoverLayer { height: 0.7, density: 0.8, view_distance: 55.0, reserved: 0 }],
            regions: vec![CoverRegion {
                origin: [-4.0, -4.0],
                cell: 4.0,
                width: 2,
                height: 1,
                cell_first: 0,
                reserved: [0; 2],
            }],
            cells: vec![cover_cell(0, 255), cover_cell(COVER_NONE, 0)],
            volumes: vec![FoliageRec {
                base: [1.0, 2.0, 0.0],
                radius: 1.5,
                height: 2.0,
                density: 0.8,
                flags: 0,
                reserved: 0,
            }],
        };
        let bytes = chunk_round_trip(GCOV, input.encode());
        let c = Container::parse(&bytes, *b"TEST", 1);
        assert!(c.is_ok());
        let Ok(c) = c else { return };
        let v = c.chunk(GCOV).map(GroundCoverView::parse);
        let Some(Ok(v)) = v else { panic!("GCOV did not parse") };
        assert_eq!(v.to_owned_input(), input);
        let r = v.regions.get(0).unwrap_or_default();
        assert_eq!(v.sample(&r, -3.0, -3.0).map(|(l, w)| (l.height, w)), Some((0.7, 255)));
        assert!(v.sample(&r, 1.0, -3.0).is_none());
        assert!(v.sample(&r, 9.0, -3.0).is_none());

        // A layer index past the table is refused.
        let mut bad = input.clone();
        bad.cells[1] = cover_cell(3, 9);
        let bytes = chunk_round_trip(GCOV, bad.encode());
        let c = Container::parse(&bytes, *b"TEST", 1);
        let Ok(c) = c else { panic!("container") };
        assert!(c.chunk(GCOV).map(GroundCoverView::parse).is_some_and(|r| r.is_err()));
    }

    #[test]
    fn conc_round_trips() {
        let mut cells = vec![ConcCell::default(); tile_len()];
        cells[5] = ConcCell { ground_z: 12.5, height_cm: 70, density: 200, view_distance_m: 55, flags: CELL_PRESENT };
        let data = ConcData {
            grid: ConcGrid { origin: [-64.0, 0.0], cell: 1.0, tile_cells: CONC_TILE_CELLS, cells: 1, reserved: [0; 3] },
            tiles: vec![((0, -2), cells.clone()), ((0, 1), cells)],
            volumes: vec![],
        };
        let enc = data.encode();
        assert_eq!(enc, data.encode(), "deterministic");
        let bytes = chunk_round_trip(CONC, enc);
        let Ok(c) = Container::parse(&bytes, *b"TEST", 1) else { panic!("container") };
        let Some(Ok(v)) = c.chunk(CONC).map(ConcView::parse) else { panic!("CONC did not parse") };
        assert_eq!(v.to_owned_data().ok(), Some(data));
    }
}
