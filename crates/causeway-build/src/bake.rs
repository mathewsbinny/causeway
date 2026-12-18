//! The bake: `.cwscene` -> `.cwnav`.
//!
//! Ground classes (foot and ground vehicles) form **rasterisation groups**: the finest class rasterises the scene
//! into the tile cache ([`crate::raster`]); a class whose cell and cell height are whole multiples of the
//! leader's (and whose origin is the same) joins its group and reads the leader's cache tiles at its own coarser
//! cells ([`crate::pipeline::field::downsample`]), so the expensive rasterisation runs once
//! (docs/explanation/techniques.md
//! 3.1). Every class then builds its navmesh tiles with [`crate::pipeline::tile_from_cache`] and gets its links
//! ([`crate::links`]). Boat classes join a group the same way and bake their water layer
//! ([`crate::pipeline::field::water`], round CW7); [`crate::water`] then writes `WATR` (the water settings, bodies
//! and transition links) from the finished world. Air classes get the air layer (`AIRF`, [`crate::air`], round CW8).
//! Every bake gets the concealment layer (`CONC`, [`crate::conc`], round BOT-17), from the scene's ground cover
//! (`GCOV`); empty, with its reason in `META` `conc_none`, when the scene has none (since `.cwnav` 1.6, CONC-ALL).
//!
//! Deterministic: tiles are processed in (ty, tx) order and written sorted by (layer, ty, tx), all inputs are read
//! in file order, no hash maps feed the output, and `META` holds no clocks. The parallel path (feature `parallel`)
//! computes the same tiles on rayon's pool and collects them in the same order, so its bytes equal the
//! single-threaded bake.

use std::collections::{BTreeMap, BTreeSet};

use causeway_format::common::{AgentClass, CLAS, Domain};
use causeway_format::hash::{Hash128, hex};
use causeway_format::nav::{CacheTile, LinkKind, NavData, NavTile, NavTileHeader};
use causeway_format::ptil::PartTiles;
use causeway_format::scene::SceneView;
use causeway_format::tact::CoverPoint;
use causeway_format::{FormatError, OwnedTileRecord};

use crate::links::{self, BreachCandidate};
use crate::pipeline::field::{FineGrid, PartStates, coarse_cache, has_parts, has_water};
use crate::pipeline::params::ClassParams;
use crate::pipeline::{Source, TileStats, field_of, tile_from_cache};
use crate::raster::{Grid, Tri, rasterise_tile, scene_tris};
use crate::tactical;

/// The baker's identity, part of every `.cwnav` source hash: bump the algorithm tag when output bytes change.
pub const BAKER_VERSION: &str =
    concat!("causeway-build ", env!("CARGO_PKG_VERSION"), " navmesh-3 hpa-1 cache-3 water-1 tact-1");

/// Bake options.
#[derive(Clone, Copy, Debug)]
pub struct BakeOptions {
    /// Worker threads (1 = single-threaded; more needs the `parallel` feature, else ignored).
    pub threads: usize,
}

impl Default for BakeOptions {
    fn default() -> Self {
        Self { threads: 1 }
    }
}

/// What a bake produced (counts only: deterministic, so goldens can store it).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BakeReport {
    /// Navmesh tiles (all classes).
    pub tiles: u32,
    /// Navmesh polygons.
    pub polys: u64,
    /// Navmesh vertices.
    pub verts: u64,
    /// Detail triangles.
    pub detail_tris: u64,
    /// Authored off-mesh links.
    pub links: u64,
    /// Breach links.
    pub breach_links: u64,
    /// Contours whose triangulation did not complete (should stay 0).
    pub bad_triangulations: u64,
    /// Tiles rasterised (all ground tiles of the rasterising classes).
    pub raster_tiles: u32,
    /// Spans rasterised.
    pub raster_spans: u64,
    /// Tile-cache tiles stored (round CW5: only tiles with destructible spans, fine and coarse).
    pub cache_tiles: u32,
    /// Spans in the stored tile cache.
    pub spans: u64,
    /// Spans tagged with a destructible part.
    pub tagged_spans: u64,
    /// Later-state spans (inactive until a part changes state).
    pub inactive_spans: u64,
    /// Extra part tags of merged spans.
    pub overflow_tags: u64,
    /// Tile-cache bytes before compression.
    pub cache_raw_bytes: u64,
    /// Tile-cache bytes after compression.
    pub cache_stored_bytes: u64,
    /// Abstract-graph entrances (`HPA0`, all classes).
    pub hpa_entrances: u64,
    /// Abstract-graph intra-tile edges.
    pub hpa_edges: u64,
    /// Beach landing points (`WATR`, round CW7).
    pub beach_links: u32,
    /// Dock boarding points.
    pub dock_links: u32,
    /// Boat spawner seat links.
    pub seat_links: u32,
}

impl BakeReport {
    /// One line, `key=value` pairs, for goldens and logs.
    pub fn line(&self) -> String {
        format!(
            "tiles={} polys={} verts={} detail_tris={} links={} breach={} bad_tri={} raster_tiles={} \
             raster_spans={} cache_tiles={} spans={} tagged={} inactive={} overflow={} cache_raw={} cache_stored={} \
             hpa_entrances={} hpa_edges={} beach={} dock={} seats={}",
            self.tiles,
            self.polys,
            self.verts,
            self.detail_tris,
            self.links,
            self.breach_links,
            self.bad_triangulations,
            self.raster_tiles,
            self.raster_spans,
            self.cache_tiles,
            self.spans,
            self.tagged_spans,
            self.inactive_spans,
            self.overflow_tags,
            self.cache_raw_bytes,
            self.cache_stored_bytes,
            self.hpa_entrances,
            self.hpa_edges,
            self.beach_links,
            self.dock_links,
            self.seat_links
        )
    }
}

/// The `.cwnav` source hash of a scene file: baker version + the scene bytes (which hold the settings).
pub fn source_hash(scene_bytes: &[u8]) -> [u8; 16] {
    Hash128::new()
        .update(b"causeway-bake\0")
        .update_framed(BAKER_VERSION.as_bytes())
        .update_framed(scene_bytes)
        .finish()
}

/// The rasterisation groups of a scene's ground classes: (leader, members incl. the leader), leaders finest
/// first, members in (cell, cell height, id) order.
pub fn ground_groups(classes: &[AgentClass]) -> Vec<(AgentClass, Vec<AgentClass>)> {
    let mut ground: Vec<AgentClass> = classes
        .iter()
        .filter(|c| matches!(Domain::from_u8(c.domain), Some(Domain::Foot | Domain::GroundVehicle | Domain::Boat)))
        .copied()
        .collect();
    ground.sort_by_key(|c| (c.cell_mm, c.cell_h_mm, c.id));
    let mut groups: Vec<(AgentClass, Vec<AgentClass>)> = Vec::new();
    for c in ground {
        let joins = groups.iter_mut().find(|(l, _)| {
            c.cell_mm.is_multiple_of(l.cell_mm.max(1))
                && c.cell_h_mm.is_multiple_of(l.cell_h_mm.max(1))
                && c.origin_mm == l.origin_mm
        });
        match joins {
            Some((_, m)) => m.push(c),
            None => groups.push((c, vec![c])),
        }
    }
    groups
}

pub(crate) fn tile_jobs(g: &Grid, tris: &[Tri]) -> Vec<((i32, i32), Vec<u32>)> {
    if tris.is_empty() {
        return Vec::new();
    }
    let t = g.tile_cells as f32;
    let range = |lo: f32, hi: f32, o: f32| {
        let a = ((((lo - o) / g.cs).floor() - g.border as f32) / t).floor() as i32;
        let b = ((((hi - o) / g.cs).floor() + g.border as f32) / t).floor() as i32;
        (a, b)
    };
    let mut spans = Vec::with_capacity(tris.len());
    let (mut tx0, mut ty0, mut tx1, mut ty1) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
    for tr in tris {
        let xs = tr.v.map(|v| v[0]);
        let ys = tr.v.map(|v| v[1]);
        let (a, b) = range(
            xs.iter().copied().fold(f32::INFINITY, f32::min),
            xs.iter().copied().fold(f32::NEG_INFINITY, f32::max),
            g.origin[0],
        );
        let (c, d) = range(
            ys.iter().copied().fold(f32::INFINITY, f32::min),
            ys.iter().copied().fold(f32::NEG_INFINITY, f32::max),
            g.origin[1],
        );
        tx0 = tx0.min(a);
        tx1 = tx1.max(b);
        ty0 = ty0.min(c);
        ty1 = ty1.max(d);
        spans.push((a, b, c, d));
    }
    let w = (tx1 - tx0 + 1) as usize;
    let h = (ty1 - ty0 + 1) as usize;
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); w * h];
    for (i, &(a, b, c, d)) in spans.iter().enumerate() {
        for ty in c..=d {
            for tx in a..=b {
                buckets[(ty - ty0) as usize * w + (tx - tx0) as usize].push(i as u32);
            }
        }
    }
    buckets
        .into_iter()
        .enumerate()
        .filter(|(_, b)| !b.is_empty())
        .map(|(k, b)| (((k % w) as i32 + tx0, (k / w) as i32 + ty0), b))
        .collect()
}

/// Map `f` over `items` on `threads` workers (rayon with the `parallel` feature), results in item order.
pub(crate) fn par_map<T: Sync, R: Send>(items: &[T], threads: usize, f: impl Fn(&T) -> R + Sync + Send) -> Vec<R> {
    #[cfg(feature = "parallel")]
    if threads > 1 {
        use rayon::prelude::*;
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("rayon pool");
        return pool.install(|| items.par_iter().map(&f).collect());
    }
    let _ = threads;
    items.iter().map(f).collect()
}

/// The tiles (as (ty, tx)) of a coarser class covering the fine cache tiles' interiors.
fn coarse_tiles(
    p: &ClassParams,
    fine_tile: i32,
    k: i32,
    fine: &BTreeMap<(i32, i32), &CacheTile>,
) -> BTreeSet<(i32, i32)> {
    let mut out = BTreeSet::new();
    for &(ftx, fty) in fine.keys() {
        let span = |t: i32| {
            let (a, b) = (t * fine_tile, (t + 1) * fine_tile - 1);
            (a.div_euclid(k).div_euclid(p.tile), b.div_euclid(k).div_euclid(p.tile))
        };
        let ((x0, x1), (y0, y1)) = (span(ftx), span(fty));
        for ty in y0..=y1 {
            for tx in x0..=x1 {
                out.insert((ty, tx));
            }
        }
    }
    out
}

/// Whether the window of coarse tile (tx, ty) covers the interior of any fine tile in `fine`.
fn window_touches(p: &ClassParams, fine_tile: i32, k: i32, tx: i32, ty: i32, fine: &BTreeSet<(i32, i32)>) -> bool {
    let span = |t: i32| {
        let (a, b) = ((t * p.tile - p.border) * k, ((t + 1) * p.tile + p.border) * k - 1);
        (a.div_euclid(fine_tile), b.div_euclid(fine_tile))
    };
    let ((x0, x1), (y0, y1)) = (span(tx), span(ty));
    fine.iter().any(|&(fx, fy)| (x0..=x1).contains(&fx) && (y0..=y1).contains(&fy))
}

/// The parts a cache tile holds spans of, by its key (layer, ty, tx).
type CacheParts = BTreeMap<(u16, i32, i32), BTreeSet<u16>>;

fn count_cache(report: &mut BakeReport, parts: &mut CacheParts, t: &CacheTile) {
    let h = t.header;
    parts.insert((h.layer, h.ty, h.tx), t.spans.iter().map(|x| x.part).filter(|&p| p != u16::MAX).collect());
    report.cache_tiles += 1;
    report.spans += t.spans.len() as u64;
    report.tagged_spans += t.spans.iter().filter(|x| x.part != u16::MAX).count() as u64;
    report.inactive_spans += t.spans.iter().filter(|x| x.state != 0).count() as u64;
    report.overflow_tags += t.overflow.len() as u64;
}

struct ClassJob<'a> {
    class: AgentClass,
    p: ClassParams,
    src: Source<'a>,
    breach: BTreeMap<(i32, i32), Vec<BreachCandidate>>,
}

fn class_tile(
    job: &ClassJob<'_>,
    s: &SceneView<'_>,
    (states, open_states): (&[u8], &[u8]),
    tx: i32,
    ty: i32,
) -> Option<(NavTile, TileStats)> {
    let p = &job.p;
    let built = tile_from_cache(p, job.src, tx, ty, PartStates(states));
    let (mut tile, stats) = match &built {
        Some(b) => (b.tile.clone(), b.stats),
        None => (
            NavTile {
                header: NavTileHeader { layer: p.layer, class: p.class, tx, ty, ..NavTileHeader::default() },
                ..NavTile::default()
            },
            TileStats::default(),
        ),
    };
    tile.links = links::authored(p, s, tx, ty, tile.header.origin_z);
    let c = &job.class;
    if c.jump_mm > 0
        && let Some(b) = &built
        && let Some(f) = field_of(p, job.src, tx, ty, PartStates(states))
    {
        tile.links.extend(links::jumps(p, (c.jump_mm, c.radius_mm, c.step_mm), &b.compact, &f));
    }
    if let (Some(b), Some(cands)) = (&built, job.breach.get(&(tx, ty)))
        && let Some(open) = tile_from_cache(p, job.src, tx, ty, PartStates(open_states))
    {
        tile.links.extend(links::breach(p, job.class.radius_mm, cands, &b.compact, &open.compact));
    }
    (!tile.polys.is_empty() || !tile.links.is_empty()).then_some((tile, stats))
}

/// The class settings and span source of every ground class, for rebuilding tiles from a `.cwnav`'s cache
/// (round CW5's run time and the tests): (class, params, leader class).
pub fn class_plan(classes: &[AgentClass]) -> Vec<(AgentClass, ClassParams, AgentClass)> {
    let mut out = Vec::new();
    for (leader, members) in ground_groups(classes) {
        for c in members {
            out.push((c, ClassParams::of(&c, &leader), leader));
        }
    }
    out
}

/// Bake a scene file into `.cwnav` bytes.
pub fn bake(scene_bytes: &[u8], opts: BakeOptions) -> Result<(Vec<u8>, BakeReport), FormatError> {
    bake_states(scene_bytes, opts, &[])
}

/// Bake a scene with its destructible parts in the given states (index = part index; parts past the end intact):
/// the navmesh tiles show that destruction state (the tile cache, `PTIL` and the breach candidates are the same as
/// an intact bake's). This is the reference a run-time rebuild after the same events must equal (round CW5's
/// destruction gate).
pub fn bake_states(scene_bytes: &[u8], opts: BakeOptions, states: &[u8]) -> Result<(Vec<u8>, BakeReport), FormatError> {
    bake_timed(scene_bytes, opts, states, &mut BakeTimes::default())
}

/// Wall-clock times of a bake's phases, milliseconds (for benchmarks; never part of the output).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BakeTimes {
    /// The whole bake.
    pub total_ms: f64,
    /// The tactical layer's visibility field and cover points (inside the class loop).
    pub tact_prep_ms: f64,
    /// The tactical bake on the finished world (round CW11).
    pub tact_ms: f64,
    /// Its phases ([`tactical::Phases`]).
    pub tact_phases: [f64; 5],
}

/// [`bake_states`], recording phase times in `times`.
pub fn bake_timed(
    scene_bytes: &[u8],
    opts: BakeOptions,
    states: &[u8],
    times: &mut BakeTimes,
) -> Result<(Vec<u8>, BakeReport), FormatError> {
    let t_all = std::time::Instant::now();
    let s = SceneView::open(scene_bytes)?;
    let mut report = BakeReport::default();
    let classes = s.classes.to_vec();
    let groups = ground_groups(&classes);
    let mut layers: Vec<u16> = groups.iter().flat_map(|(_, m)| m.iter().map(|c| c.layer)).collect();
    layers.sort_unstable();
    if layers.windows(2).any(|w| w[0] == w[1]) {
        return Err(FormatError::Malformed { id: CLAS, what: "two ground classes bake into one layer".into() });
    }
    let cands = links::breach_candidates(&s);
    let open_states = links::breach_states(&s);
    let mut cache: Vec<OwnedTileRecord> = Vec::new();
    let mut cache_parts: CacheParts = BTreeMap::new();
    let mut tiles: Vec<OwnedTileRecord> = Vec::new();
    let mut raster_classes: Vec<String> = Vec::new();
    // The tactical layer (round CW11): its class's visibility field and cover points come from the fine cache tiles.
    let tclass = tactical::tactical_class(&classes);
    let mut tfield: Option<tactical::field::Field> = None;
    let mut tcovers: BTreeMap<(i32, i32), Vec<CoverPoint>> = BTreeMap::new();
    for (leader, members) in &groups {
        let g = Grid::of(leader);
        let tris = scene_tris(&s, &g);
        let jobs = tile_jobs(&g, &tris);
        let fine: Vec<CacheTile> =
            par_map(&jobs, opts.threads, |((tx, ty), idx)| rasterise_tile(&g, *tx, *ty, &tris, idx))
                .into_iter()
                .flatten()
                .collect();
        raster_classes.push(leader.name_str());
        report.raster_tiles += fine.len() as u32;
        report.raster_spans += fine.iter().map(|t| t.spans.len() as u64).sum::<u64>();
        // Only tiles that can change are cached (round CW5): those with spans of a destructible part.
        let kept: Vec<&CacheTile> = fine.iter().filter(|t| has_parts(t)).collect();
        for rec in par_map(&kept, opts.threads, |t| t.to_record(0)) {
            cache.push(rec);
        }
        for t in &kept {
            count_cache(&mut report, &mut cache_parts, t);
        }
        let map: BTreeMap<(i32, i32), &CacheTile> = fine.iter().map(|t| ((t.header.tx, t.header.ty), t)).collect();
        let tagged: BTreeSet<(i32, i32)> = kept.iter().map(|t| (t.header.tx, t.header.ty)).collect();
        if tclass.is_some_and(|t| t.id == leader.id) {
            let t0 = std::time::Instant::now();
            tfield = Some(tactical::field::build(leader, &map, opts.threads));
            times.tact_prep_ms += t0.elapsed().as_secs_f64() * 1000.0;
        }
        for c in members {
            let own = c.id == leader.id;
            let p = ClassParams::of(c, leader);
            let (src, mut list): (Source<'_>, BTreeSet<(i32, i32)>) = if own {
                (Source::Own(&map), map.keys().map(|&(tx, ty)| (ty, tx)).collect())
            } else {
                let fg =
                    FineGrid { cell_mm: leader.cell_mm, cell_h_mm: leader.cell_h_mm, tile: leader.tile_cells as i32 };
                let k = (c.cell_mm / leader.cell_mm.max(1)) as i32;
                // A boat class only bakes where there is water (round CW7).
                let list = if p.water.is_some() {
                    let wet: BTreeMap<(i32, i32), &CacheTile> =
                        map.iter().filter(|(_, t)| has_water(t)).map(|(&k, &t)| (k, t)).collect();
                    coarse_tiles(&p, fg.tile, k, &wet)
                } else {
                    coarse_tiles(&p, fg.tile, k, &map)
                };
                // Coarse cache tiles for the coarse tiles over destructible spans (round CW5).
                let near: Vec<(i32, i32)> =
                    list.iter().copied().filter(|&(ty, tx)| window_touches(&p, fg.tile, k, tx, ty, &tagged)).collect();
                let coarse: Vec<CacheTile> =
                    par_map(&near, opts.threads, |&(ty, tx)| coarse_cache(&p, fg, &map, tx, ty).filter(has_parts))
                        .into_iter()
                        .flatten()
                        .collect();
                for (t, rec) in coarse.iter().zip(par_map(&coarse, opts.threads, |t| t.to_record(0))) {
                    count_cache(&mut report, &mut cache_parts, t);
                    cache.push(rec);
                }
                (Source::Coarse(fg, &map), list)
            };
            for (tx, ty) in links::authored_tiles(&p, &s) {
                list.insert((ty, tx));
            }
            let mut breach: BTreeMap<(i32, i32), Vec<BreachCandidate>> = BTreeMap::new();
            // Breach links are for ground classes (a boat crosses no wall).
            for cand in cands.iter().filter(|_| p.water.is_none()) {
                breach.entry(links::tile_of(&p, cand.center[0], cand.center[1])).or_default().push(*cand);
            }
            let job = ClassJob { class: *c, p, src, breach };
            let list: Vec<(i32, i32)> = list.into_iter().collect();
            let built = par_map(&list, opts.threads, |&(ty, tx)| class_tile(&job, &s, (states, &open_states), tx, ty));
            if own && tclass.is_some_and(|t| t.id == c.id) {
                let t0 = std::time::Instant::now();
                let covers = par_map(&built, opts.threads, |b| match b {
                    Some((t, _)) => match map.get(&(t.header.tx, t.header.ty)) {
                        Some(cache) => tactical::tile_covers(c, t, cache, states),
                        None => Vec::new(),
                    },
                    None => Vec::new(),
                });
                for (b, cv) in built.iter().zip(covers) {
                    if let Some((t, _)) = b
                        && !cv.is_empty()
                    {
                        tcovers.insert((t.header.tx, t.header.ty), cv);
                    }
                }
                times.tact_prep_ms += t0.elapsed().as_secs_f64() * 1000.0;
            }
            for (tile, stats) in built.into_iter().flatten() {
                report.tiles += 1;
                report.polys += tile.polys.len() as u64;
                report.verts += tile.verts.len() as u64;
                report.detail_tris += tile.detail_tris.len() as u64;
                report.breach_links += tile.links.iter().filter(|l| l.kind == LinkKind::Breach as u8).count() as u64;
                report.links += tile.links.iter().filter(|l| l.kind != LinkKind::Breach as u8).count() as u64;
                report.bad_triangulations += stats.bad_triangulations as u64;
                tiles.push(tile.to_record(0));
            }
        }
    }
    let key = |r: &OwnedTileRecord| (r.key.layer, r.key.ty, r.key.tx);
    cache.sort_by_key(key);
    // PTIL: each part's cache records, in directory order.
    let mut lists: Vec<Vec<u32>> = vec![Vec::new(); s.parts.parts.len()];
    for (i, parts) in cache_parts.values().enumerate() {
        for &p in parts {
            if let Some(l) = lists.get_mut(p as usize) {
                l.push(i as u32);
            }
        }
    }
    let part_tiles = PartTiles::from_lists(&lists, cache.len() as u32);
    report.cache_raw_bytes = cache.iter().map(|r| r.raw_len as u64).sum();
    report.cache_stored_bytes = cache.iter().map(|r| r.stored.len() as u64).sum();
    tiles.sort_by_key(key);
    let scene_meta = s.meta();
    let mut meta = vec![
        ("baker".to_string(), BAKER_VERSION.to_string()),
        ("scene_hash".to_string(), hex(&causeway_format::hash::hash128(scene_bytes))),
        ("scene_source_hash".to_string(), hex(&s.container.header.source_hash)),
        ("raster_class".to_string(), raster_classes.join(",")),
    ];
    if let Some((_, v)) = scene_meta.iter().find(|(k, _)| k == "scene") {
        meta.push(("scene".to_string(), v.clone()));
    }
    let mut nav = NavData {
        source_hash: source_hash(scene_bytes),
        classes,
        parts: s.parts.to_owned_graph(),
        part_tiles,
        breach: cands.iter().map(BreachCandidate::to_record).collect(),
        tiles,
        cache,
        meta: meta.clone(),
        ..NavData::default()
    };
    // The abstract graph (HPA0) is computed by the run time's own code from the finished tiles.
    let first = nav.to_bytes();
    let world = causeway_runtime::World::load_without_hpa(&first)?;
    nav.hpa = causeway_runtime::hpa::bake(&world);
    // The water layer's description and transitions (WATR, round CW7), from the finished navmeshes.
    let (water, wr) = crate::water::water_data(&s, &world, &nav.classes);
    nav.water = water;
    drop(world);
    report.hpa_entrances = nav.hpa.entrances.len() as u64;
    report.hpa_edges = nav.hpa.edges.len() as u64;
    report.beach_links = wr.beach;
    report.dock_links = wr.dock;
    report.seat_links = wr.seats;
    meta.push(("report".to_string(), report.line()));
    // The air layer (round CW8): only scenes with air classes get it, and only their source hash carries its tag.
    let (air, air_report) = crate::air::bake_air(&s, opts.threads);
    if !air.is_empty() {
        nav.air = air;
        nav.source_hash = crate::air::source_hash(scene_bytes);
        meta.push(("air_report".to_string(), air_report.line()));
    }
    // The tactical layer (TACT) from the world with its abstract graph (lanes plan over it).
    if let (Some(tc), Some(field)) = (tclass, &tfield) {
        let t0 = std::time::Instant::now();
        nav.meta = meta.clone();
        let second = nav.to_bytes();
        let world = causeway_runtime::World::load(&second)?;
        let input = tactical::Input { class: tc, field, covers: &tcovers, states, threads: opts.threads };
        let (tact, trep, ph) = tactical::bake(&world, &s, &input).map_err(|e| FormatError::Malformed {
            id: causeway_format::tact::TACT,
            what: format!("tactical bake: {e:?}"),
        })?;
        drop(world);
        nav.tact = tact;
        times.tact_phases = ph.ms;
        meta.push(("tact_report".to_string(), trep.line()));
        times.tact_ms = t0.elapsed().as_secs_f64() * 1000.0;
    }
    // The concealment layer (CONC, round BOT-17): since `.cwnav` 1.6 (round CONC-ALL) every bake writes it and chains
    // its tag into the source hash; a scene without ground cover gets an empty layer and `conc_none`, the reason, so
    // a missing layer always means a stale bake and never "no grass".
    let (conc, conc_report) = crate::conc::bake_conc(&s);
    let none = conc.tiles.is_empty().then(|| crate::conc::empty_reason(&s, &conc_report));
    nav.conc = conc;
    nav.source_hash = crate::conc::source_hash(nav.source_hash);
    meta.push(("conc_report".to_string(), conc_report.line()));
    if let Some(why) = none {
        meta.push(("conc_none".to_string(), why));
    }
    nav.meta = meta;
    let out = nav.to_bytes();
    times.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
    Ok((out, report))
}
