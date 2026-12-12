//! The ground pipeline after rasterisation (docs/explanation/techniques.md 3.2 steps 2-6): span field -> filters and
//! compact heightfield -> erosion -> distance field and watershed regions -> contours -> polygons -> detail mesh
//! -> BV tree -> a `.cwnav` navmesh tile.
//!
//! [`build_tile`] is a pure function of the class settings and a [`field::SpanField`], and the field is a pure
//! function of the cache tiles and the part states ([`field::from_cache`], [`field::downsample`]). The bake and
//! the run-time rebuild (round CW5) both go through [`tile_from_cache`], so a rebuild from the decoded `TCAC`
//! records with the intact states gives the baked tile's polygons exactly (tests/pipeline.rs checks it).
//! Integer arithmetic after rasterisation (the contour error test and nothing else uses f64, whose `+ - * /`
//! round the same on x86_64 and i686); no hash maps; fixed iteration orders.

pub mod compact;
pub mod contour;
pub mod detail;
pub mod field;
pub mod mesh;
pub mod params;
pub mod region;

use std::collections::BTreeMap;

use causeway_format::nav::{CacheTile, MAX_POLY_VERTS, NavTile, NavTileHeader, Poly};

use compact::Compact;
use field::{FineGrid, PartStates, SpanField};
use params::{ClassParams, MAX_ERROR_TENTHS};

/// Per-tile counters (deterministic).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TileStats {
    /// Walkable floors after erosion.
    pub walkable_spans: u32,
    /// Regions.
    pub regions: u32,
    /// Contours whose triangulation did not complete.
    pub bad_triangulations: u32,
}

/// One tile's build: the navmesh tile (no links yet), its compact heightfield (for link placement) and counters.
#[derive(Clone, Debug)]
pub struct TileBuild {
    /// The tile.
    pub tile: NavTile,
    /// The compact heightfield it was built from.
    pub compact: Compact,
    /// Counters.
    pub stats: TileStats,
}

/// Build one navmesh tile from a span field.
pub fn build_tile(p: &ClassParams, f: &SpanField) -> TileBuild {
    build_tile_from(p, f, compact::build(p, f))
}

/// Build one navmesh tile from a span field and its compact heightfield (which the caller may have edited:
/// round CW5 carves dynamic blockers into it).
pub fn build_tile_from(p: &ClassParams, f: &SpanField, ch: Compact) -> TileBuild {
    let reg = region::build(p, &ch);
    let contours = contour::build(&ch, &reg, MAX_ERROR_TENTHS, p.max_edge);
    let m = mesh::build(&contours, ch.border, p.tile);
    let (detail_meshes, detail_verts, detail_tris) = detail::build(&m, &ch, &reg);
    let mut bounds = Vec::with_capacity(m.polys.len());
    for (pi, poly) in m.polys.iter().enumerate() {
        let mut lo = [u16::MAX; 3];
        let mut hi = [0u16; 3];
        let dm = detail_meshes[pi];
        let dv = &detail_verts[dm.vert_base as usize..dm.vert_base as usize + dm.vert_count as usize];
        for v in poly.verts.iter().map(|&i| &m.verts[i as usize]).chain(dv.iter()) {
            for k in 0..3 {
                lo[k] = lo[k].min(v[k]);
                hi[k] = hi[k].max(v[k]);
            }
        }
        bounds.push((lo, hi));
    }
    let bv_nodes = detail::bv_tree(&bounds);
    let polys = m
        .polys
        .iter()
        .map(|mp| {
            let n = mp.verts.len().min(MAX_POLY_VERTS);
            let mut verts = [0u16; 6];
            let mut neis = [0u16; 6];
            verts[..n].copy_from_slice(&mp.verts[..n]);
            neis[..n].copy_from_slice(&mp.neis[..n]);
            Poly {
                verts,
                neis,
                vert_count: n as u8,
                area: (mp.key & 0xFF) as u8,
                flags: ((mp.key >> 8) & 0xFF) as u16,
                part: (mp.key >> 16) as u16,
                reserved: 0,
            }
        })
        .collect();
    let stats = TileStats {
        walkable_spans: ch.spans.iter().filter(|s| s.area != causeway_format::nav::AREA_NULL).count() as u32,
        regions: reg.iter().filter(|&&r| r & region::BORDER_REG == 0).copied().max().unwrap_or(0) as u32,
        bad_triangulations: m.bad_triangulations,
    };
    let tile = NavTile {
        header: NavTileHeader {
            layer: p.layer,
            class: p.class,
            tx: f.tx,
            ty: f.ty,
            origin_z: f.origin_z,
            ..NavTileHeader::default()
        },
        verts: m.verts,
        polys,
        detail_meshes,
        detail_verts,
        detail_tris,
        bv_nodes,
        links: Vec::new(),
    };
    TileBuild { tile, compact: ch, stats }
}

/// Where a class's spans come from.
#[derive(Clone, Copy, Debug)]
pub enum Source<'a> {
    /// The class rasterises itself: its cache tiles, keyed by (tx, ty).
    Own(&'a BTreeMap<(i32, i32), &'a CacheTile>),
    /// The class reads a finer class's cache tiles.
    Coarse(FineGrid, &'a BTreeMap<(i32, i32), &'a CacheTile>),
    /// A coarser class reads its own coarse cache tiles ([`field::coarse_cache`], round CW5's run-time rebuilds).
    CoarseCache(&'a BTreeMap<(i32, i32), &'a CacheTile>),
}

/// The span field of tile (tx, ty) of a class under the given part states (`None` if there is no data).
/// A boat class's field is its water layer ([`field::water`], round CW7).
pub fn field_of(p: &ClassParams, src: Source<'_>, tx: i32, ty: i32, states: PartStates<'_>) -> Option<SpanField> {
    let f = match src {
        Source::Own(tiles) => tiles.get(&(tx, ty)).map(|t| field::from_cache(p, t, states)),
        Source::Coarse(fg, tiles) => Some(field::downsample(p, fg, tiles, tx, ty, states)),
        Source::CoarseCache(tiles) => tiles.get(&(tx, ty)).map(|t| field::from_coarse_cache(p, t, states)),
    }?;
    Some(match &p.water {
        Some(w) => field::water(w, f),
        None => f,
    })
}

/// Build (or rebuild) tile (tx, ty) of a class from cache tiles under the given part states: the one entry point
/// of the bake and of run-time rebuilds. Links are added by the caller ([`crate::links`]).
pub fn tile_from_cache(
    p: &ClassParams,
    src: Source<'_>,
    tx: i32,
    ty: i32,
    states: PartStates<'_>,
) -> Option<TileBuild> {
    field_of(p, src, tx, ty, states).map(|f| build_tile(p, &f))
}
