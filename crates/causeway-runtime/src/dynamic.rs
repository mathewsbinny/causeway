//! The dynamic layer (round CW5, docs/explanation/techniques.md 3.4, docs/explanation/integration.md 2.6): destruction
//! and dynamic blockers change the navmesh at run time.
//!
//! - **Events** ([`crate::NavEvent`]): a part's state, an object's collapse (every part, the ruin included, at
//!   its last state), a blocker added or removed. Objects are found through an index sorted by object reference
//!   (binary search; a part inside its object by its part number, at most the object's part count), part states
//!   are kept per part.
//! - **Invalidation**: a part's tiles are the tile-cache records that hold its spans in any state (`PTIL`, baked
//!   with the cache; computed at load for older files). That includes walls (their spans carry no polygon) and the
//!   vehicle classes' tiles over them (their coarse cache records carry the part too). A blocker invalidates the
//!   cached tiles under it; tiles without a cache record cannot be rebuilt and are reported in
//!   [`crate::Invalidation::uncached`] (steering avoids the blocker there).
//! - **Rebuilds**: queued tiles are rebuilt in (layer, ty, tx) order by a [`TileBuilder`] (causeway-build's
//!   `Rebuilder` runs the bake's own pipeline on the decoded cache record with the current part states and the
//!   blockers; breach links placed from the baked candidates, `BRCH`, as the bake places them), given back their
//!   baked authored links (re-based on the new tile floor) and swapped in with the next revision
//!   ([`World::swap_tile`]: connections, islands, the abstract graph around the tile, an epoch bump so planners
//!   restart). [`World::rebuild`] does this under a budget (tiles and / or time) on the caller's thread;
//!   [`World::next_job`] and [`World::finish_job`] split it for a worker thread (the job owns everything the build
//!   needs).
//! - **Compaction**: every swap retires a slot and its polygon ids. [`World::compact`] renumbers the live
//!   polygons densely and drops retired slots and records; it bumps [`World::generation`], so plans and polygon
//!   references from before are stale (their stamps fail [`World::still_valid`]). [`World::rebuild`] compacts by
//!   itself once retired polygon ids outnumber the live ones (and a class has more than [`COMPACT_MIN`]).
//! - **Craters** do not change BFBC2's collision (docs/07-bfbc2-runtime-events.md 7.2): there is no crater event.

use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

use causeway_format::brch::BreachRecord;
use causeway_format::common::{AgentClass, NONE_U16};
use causeway_format::nav::{CacheTile, LinkKind, NavTile, NavTileHeader, decode_cache_tile};
use causeway_format::ptil::PartTiles;
use causeway_format::{FormatError, TileKey};

use crate::mesh::{ClassMesh, NONE, Src};
use crate::{Invalidation, NavEvent, Vec3, World};

/// Retired polygon ids of a class below which [`World::rebuild`] never compacts.
pub const COMPACT_MIN: u32 = 4096;

/// A dynamic blocker's shape (metres, world frame, Z up).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// An upright cylinder standing on `base`.
    Cylinder {
        /// Centre of the bottom disc.
        base: Vec3,
        /// Radius.
        radius: f32,
        /// Height.
        height: f32,
    },
    /// A box turned about Z: `axis` is the box's local x direction in plan (any length, not zero).
    Box {
        /// Centre.
        centre: Vec3,
        /// Half extents along the local axes (x, y) and Z.
        half: Vec3,
        /// Local x direction in plan.
        axis: [f32; 2],
    },
}

impl Shape {
    /// Plan bounds (min x, min y, max x, max y) grown by `grow` metres.
    pub fn plan_bounds(&self, grow: f64) -> [f64; 4] {
        match *self {
            Shape::Cylinder { base, radius, .. } => {
                let r = radius as f64 + grow;
                [base[0] as f64 - r, base[1] as f64 - r, base[0] as f64 + r, base[1] as f64 + r]
            }
            Shape::Box { centre, half, .. } => {
                // The circumscribed square: cheap and enough for tile selection.
                let r = ((half[0] as f64).powi(2) + (half[1] as f64).powi(2)).sqrt() + grow;
                [centre[0] as f64 - r, centre[1] as f64 - r, centre[0] as f64 + r, centre[1] as f64 + r]
            }
        }
    }

    /// Bottom and top heights.
    pub fn z_range(&self) -> (f64, f64) {
        match *self {
            Shape::Cylinder { base, height, .. } => (base[2] as f64, base[2] as f64 + height as f64),
            Shape::Box { centre, half, .. } => (centre[2] as f64 - half[2] as f64, centre[2] as f64 + half[2] as f64),
        }
    }

    /// Whether plan point (x, y) is inside the shape grown by `grow` metres (a box grows into a larger box).
    pub fn contains_xy(&self, x: f64, y: f64, grow: f64) -> bool {
        match *self {
            Shape::Cylinder { base, radius, .. } => {
                let (dx, dy) = (x - base[0] as f64, y - base[1] as f64);
                let r = radius as f64 + grow;
                dx * dx + dy * dy <= r * r
            }
            Shape::Box { centre, half, axis } => {
                let (ax, ay) = (axis[0] as f64, axis[1] as f64);
                let len = (ax * ax + ay * ay).sqrt();
                if len <= 0.0 {
                    return false;
                }
                let (ux, uy) = (ax / len, ay / len);
                let (dx, dy) = (x - centre[0] as f64, y - centre[1] as f64);
                let (u, v) = (dx * ux + dy * uy, -dx * uy + dy * ux);
                u.abs() <= half[0] as f64 + grow && v.abs() <= half[1] as f64 + grow
            }
        }
    }
}

/// One tile rebuild: everything a builder needs, owned (it may run on another thread).
#[derive(Clone, Debug)]
pub struct RebuildJob {
    /// The tile.
    pub key: TileKey,
    /// The tile's class.
    pub class: AgentClass,
    /// The tile's decoded cache record (same key).
    pub cache: CacheTile,
    /// Every part's state (index = part index).
    pub states: Vec<u8>,
    /// Blockers overlapping the tile window.
    pub blockers: Vec<Shape>,
    /// The breach candidates whose centre lies in the tile (`BRCH`), for its breach links.
    pub breach: Vec<BreachRecord>,
    /// The part states that open every breach (each non-ruin part at its last state, ruins intact); empty when
    /// `breach` is.
    pub open_states: Vec<u8>,
}

/// Builds a navmesh tile for a job: polygons, detail mesh, BV tree and the breach links of the job's candidates
/// (the world adds the baked authored links). `None` when the tile has no navmesh. causeway-build's `Rebuilder` is
/// the implementation.
pub trait TileBuilder {
    /// Build the tile.
    fn build(&self, job: &RebuildJob) -> Option<NavTile>;
}

/// How much [`World::rebuild`] may do in one call.
#[derive(Clone, Copy, Debug)]
pub struct RebuildBudget {
    /// At most this many tiles (at least one is rebuilt when any is queued, so progress is guaranteed).
    pub tiles: u32,
    /// Stop starting new tiles once this much time has passed (checked between tiles).
    pub time: Option<Duration>,
    /// Compact a class once its retired polygon ids outnumber the live ones (and exceed [`COMPACT_MIN`]).
    pub compact: bool,
}

impl Default for RebuildBudget {
    fn default() -> Self {
        Self { tiles: u32::MAX, time: None, compact: true }
    }
}

impl RebuildBudget {
    /// A budget of `n` tiles (deterministic slicing).
    pub fn tiles(n: u32) -> Self {
        Self { tiles: n, ..Self::default() }
    }
    /// A time budget per call.
    pub fn time(d: Duration) -> Self {
        Self { time: Some(d), ..Self::default() }
    }
}

/// What one [`World::rebuild`] call did.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RebuildReport {
    /// Tiles rebuilt and swapped in, in order.
    pub rebuilt: Vec<TileKey>,
    /// Tiles still queued.
    pub pending: usize,
    /// Time spent building tiles (decode + pipeline), microseconds.
    pub build_us: u64,
    /// Time spent swapping them in (connections per tile; the abstract graph and the islands once per call),
    /// microseconds.
    pub swap_us: u64,
    /// Of `swap_us`, the abstract graph's refresh and the islands' (round BOT-PERF-2), microseconds.
    pub hpa_us: u64,
    /// See `hpa_us`.
    pub islands_us: u64,
    /// Classes compacted.
    pub compacted: u32,
}

/// The world's dynamic state.
#[derive(Clone, Debug, Default)]
pub(crate) struct Dynamic {
    /// (object reference, object index), sorted.
    objects: Vec<(u32, u32)>,
    /// State per part.
    states: Vec<u8>,
    /// The states that open every breach.
    open_states: Vec<u8>,
    /// Part -> `TCAC` directory indices.
    part_tiles: PartTiles,
    /// Queued tiles.
    dirty: BTreeSet<TileKey>,
    /// Blockers by id.
    blockers: BTreeMap<u32, Shape>,
    /// Bumped by every compaction.
    generation: u64,
    /// While set (inside [`World::rebuild`]), swaps mark their class's islands and abstract-graph tiles stale
    /// instead of recomputing them; the call recomputes them once at its end.
    pub(crate) defer: bool,
    /// Classes whose islands are stale.
    pub(crate) islands_dirty: BTreeSet<usize>,
    /// Per class, the tiles whose abstract-graph entrances and edges are stale.
    pub(crate) hpa_dirty: BTreeMap<usize, BTreeSet<(i32, i32)>>,
}

impl Dynamic {
    pub(crate) fn new(view: &causeway_format::NavView<'_>) -> Self {
        let g = &view.parts;
        let mut objects: Vec<(u32, u32)> =
            g.objects.iter().enumerate().map(|(i, o)| (o.object_ref, i as u32)).collect();
        objects.sort_unstable();
        let part_tiles = match view.part_tiles {
            Some(p) => p.to_owned_index(),
            None => {
                // Older files: find each part's records by decoding the cache once.
                let mut lists: Vec<Vec<u32>> = vec![Vec::new(); g.parts.len()];
                for (i, r) in view.cache.iter().enumerate() {
                    let Ok(t) = decode_cache_tile(&r) else { continue };
                    let parts: BTreeSet<u16> = t.spans.iter().map(|s| s.part).filter(|&p| p != NONE_U16).collect();
                    for p in parts {
                        if let Some(l) = lists.get_mut(p as usize) {
                            l.push(i as u32);
                        }
                    }
                }
                PartTiles::from_lists(&lists, view.cache.len() as u32)
            }
        };
        // Each non-ruin part at its last state, ruins intact (the baker's rule).
        let mut open_states: Vec<u8> = g.parts.iter().map(|p| p.state_count.saturating_sub(1).min(255) as u8).collect();
        for o in g.objects.iter() {
            if o.ruin_part != NONE_U16
                && let Some(x) = open_states.get_mut((o.part_first + o.ruin_part as u32) as usize)
            {
                *x = 0;
            }
        }
        Self {
            objects,
            states: vec![0; g.parts.len()],
            open_states,
            part_tiles,
            dirty: BTreeSet::new(),
            blockers: BTreeMap::new(),
            generation: 0,
            defer: false,
            islands_dirty: BTreeSet::new(),
            hpa_dirty: BTreeMap::new(),
        }
    }

    fn heap_bytes(&self) -> usize {
        self.objects.capacity() * 8
            + self.states.capacity()
            + (self.part_tiles.first.capacity() + self.part_tiles.entries.capacity()) * 4
            + self.dirty.len() * 32
            + self.blockers.len() * 64
    }
}

impl<'a> World<'a> {
    /// The object index of an object reference (binary search; the first if several share it).
    fn object_of(&self, object: u32) -> Option<u32> {
        let o = &self.dynamic.objects;
        let i = o.partition_point(|&(r, _)| r < object);
        o.get(i).filter(|&&(r, _)| r == object).map(|&(_, oi)| oi)
    }

    /// The part index of (object reference, part number), from `PART`: a binary search over the objects, then the
    /// object's own parts.
    pub fn part_index(&self, object: u32, part: u16) -> Option<u32> {
        let g = &self.view.parts;
        let o = g.objects.get(self.object_of(object)? as usize)?;
        (o.part_first..o.part_first + o.part_count)
            .find(|&i| g.parts.get(i as usize).is_some_and(|p| p.part_number == part))
    }

    /// The parts of an object (part indices).
    pub fn object_parts(&self, object: u32) -> Option<core::ops::Range<u32>> {
        let o = self.view.parts.objects.get(self.object_of(object)? as usize)?;
        Some(o.part_first..o.part_first + o.part_count)
    }

    /// A part's current state (0 = intact).
    pub fn part_state(&self, part: u32) -> u8 {
        self.dynamic.states.get(part as usize).copied().unwrap_or(0)
    }

    /// Every part's state.
    pub fn part_states(&self) -> &[u8] {
        &self.dynamic.states
    }

    /// The tiles holding a part's spans in the tile cache (its rebuild set), sorted.
    pub fn part_tiles(&self, part: u32) -> Vec<TileKey> {
        let pt = &self.dynamic.part_tiles;
        let a = pt.first.get(part as usize).copied().unwrap_or(0) as usize;
        let b = pt.first.get(part as usize + 1).copied().unwrap_or(0) as usize;
        let mut v: Vec<TileKey> =
            pt.entries.get(a..b).unwrap_or(&[]).iter().filter_map(|&i| self.cache_key(i)).collect();
        v.sort();
        v
    }

    fn cache_key(&self, i: u32) -> Option<TileKey> {
        self.view.cache.at(i as usize).map(|r| r.key)
    }

    /// Bumped by every [`Self::compact`]: plans and polygon references from an older generation are stale.
    pub fn generation(&self) -> u64 {
        self.dynamic.generation
    }

    /// Tiles queued for a rebuild.
    pub fn pending_rebuilds(&self) -> usize {
        self.dynamic.dirty.len()
    }

    /// Put tiles back on the rebuild queue (review BP2 S3: jobs a dead worker thread took with it).
    pub fn requeue(&mut self, tiles: &[TileKey]) {
        self.dynamic.dirty.extend(tiles.iter().copied());
    }

    /// The queued tiles, in rebuild order.
    pub fn queued(&self) -> Vec<TileKey> {
        self.dynamic.dirty.iter().copied().collect()
    }

    /// Current blockers.
    pub fn blockers(&self) -> impl Iterator<Item = (u32, Shape)> + '_ {
        self.dynamic.blockers.iter().map(|(&i, &s)| (i, s))
    }

    /// Set a part's state: breach links follow (usable once the state is above 0) and the part's tiles are
    /// queued. Returns the queued tiles (empty if the state did not change).
    fn set_part_state(&mut self, part: u32, state: u8, links: &mut Vec<TileKey>) -> Vec<TileKey> {
        let g = &self.view.parts;
        let Some(p) = g.parts.get(part as usize) else { return Vec::new() };
        let state = state.min(p.state_count.saturating_sub(1).min(255) as u8);
        if self.dynamic.states[part as usize] == state {
            return Vec::new();
        }
        self.dynamic.states[part as usize] = state;
        links.extend(self.set_breached(part, state > 0));
        let tiles = self.part_tiles(part);
        self.dynamic.dirty.extend(tiles.iter().copied());
        tiles
    }

    /// The cached tiles a shape touches (their windows reach a tile's border beyond it, grown by the class
    /// radius), and the navmesh tiles without a cache record it touches, for every class.
    fn blocker_tiles(&self, s: &Shape) -> (Vec<TileKey>, Vec<TileKey>) {
        let (mut cached, mut uncached) = (Vec::new(), Vec::new());
        for m in &self.meshes {
            let c = &m.class;
            let r = c.radius_mm as f64 / 1000.0;
            let border = (c.radius_mm.div_ceil(c.cell_mm.max(1)) + 3) as f64 * m.geo.cs();
            let (near, far) = (s.plan_bounds(r), s.plan_bounds(r + border));
            let (t0, t1) = (m.geo.tile_of(far[0], far[1]), m.geo.tile_of(far[2], far[3]));
            let (n0, n1) = (m.geo.tile_of(near[0], near[1]), m.geo.tile_of(near[2], near[3]));
            for ty in t0.1..=t1.1 {
                for tx in t0.0..=t1.0 {
                    let key = TileKey { layer: c.layer, tx, ty };
                    if self.view.cache.get(key).is_some() {
                        cached.push(key);
                    } else if (n0.0..=n1.0).contains(&tx)
                        && (n0.1..=n1.1).contains(&ty)
                        && m.by_tile.contains_key(&(tx, ty))
                    {
                        uncached.push(key);
                    }
                }
            }
        }
        (cached, uncached)
    }

    /// The dynamic part of [`World::apply`].
    pub(crate) fn apply_dynamic(&mut self, ev: &NavEvent) -> Invalidation {
        let mut inv = Invalidation::default();
        let mut links = Vec::new();
        let mut tiles: Vec<TileKey> = Vec::new();
        match *ev {
            NavEvent::PartState { object, part, state } => {
                if let Some(p) = self.part_index(object, part) {
                    tiles = self.set_part_state(p, state, &mut links);
                }
            }
            NavEvent::ObjectCollapsed { object } => {
                for p in self.object_parts(object).unwrap_or(0..0) {
                    let last = self.view.parts.parts.get(p as usize).map_or(0, |d| d.state_count.saturating_sub(1));
                    tiles.extend(self.set_part_state(p, last.min(255) as u8, &mut links));
                }
            }
            NavEvent::LinkState { link, open } => {
                inv.links = self.set_door(link, open);
                return inv;
            }
            NavEvent::BlockerAdd { id, shape } => {
                let mut touched = Vec::new();
                if let Some(old) = self.dynamic.blockers.insert(id, shape) {
                    touched.push(old);
                }
                touched.push(shape);
                for s in touched {
                    let (c, u) = self.blocker_tiles(&s);
                    tiles.extend(c);
                    inv.uncached.extend(u);
                }
                self.dynamic.dirty.extend(tiles.iter().copied());
            }
            NavEvent::BlockerRemove { id } => {
                if let Some(old) = self.dynamic.blockers.remove(&id) {
                    let (c, u) = self.blocker_tiles(&old);
                    tiles = c;
                    inv.uncached = u;
                    self.dynamic.dirty.extend(tiles.iter().copied());
                }
            }
        }
        tiles.sort();
        tiles.dedup();
        links.sort();
        links.dedup();
        inv.tiles = tiles;
        inv.links = links;
        inv.uncached.sort();
        inv.uncached.dedup();
        inv
    }

    /// Take the next queued tile as a self-contained job (`None` when nothing is queued). The tile leaves the
    /// queue; an event touching it again queues it again. Give the result to [`Self::finish_job`].
    pub fn next_job(&mut self) -> Option<RebuildJob> {
        loop {
            let key = self.dynamic.dirty.pop_first()?;
            let Some(class) = self.meshes.iter().find(|m| m.class.layer == key.layer).map(|m| m.class) else {
                continue;
            };
            let Some(Ok(cache)) = self.view.cache_tile(key) else { continue };
            let (x0, y0, side) = self.window_m(&class, &cache);
            let blockers = self
                .dynamic
                .blockers
                .values()
                .filter(|s| {
                    let b = s.plan_bounds(class.radius_mm as f64 / 1000.0);
                    b[0] <= x0 + side && b[2] >= x0 && b[1] <= y0 + side && b[3] >= y0
                })
                .copied()
                .collect();
            let geo = crate::mesh::Geo::of(&class);
            let breach: Vec<BreachRecord> = self
                .view
                .breach
                .iter()
                .filter(|b| geo.tile_of(b.center[0] as f64, b.center[1] as f64) == (key.tx, key.ty))
                .collect();
            let open_states = if breach.is_empty() { Vec::new() } else { self.dynamic.open_states.clone() };
            return Some(RebuildJob {
                key,
                class,
                cache,
                states: self.dynamic.states.clone(),
                blockers,
                breach,
                open_states,
            });
        }
    }

    /// A cache window's plan origin and side, metres.
    fn window_m(&self, class: &AgentClass, t: &CacheTile) -> (f64, f64, f64) {
        let g = crate::mesh::Geo::of(class);
        let border = t.header.border as i64;
        let x0 = (g.origin_mm[0] + (t.header.tx as i64 * g.tile - border) * g.cell_mm) as f64 / 1000.0;
        let y0 = (g.origin_mm[1] + (t.header.ty as i64 * g.tile - border) * g.cell_mm) as f64 / 1000.0;
        (x0, y0, ((g.tile + 2 * border) * g.cell_mm) as f64 / 1000.0)
    }

    /// Swap a built tile in: the baked authored links go in first (re-based on the new floor), then the build's
    /// breach links, and the record goes in with the next revision. Returns the new revision, or `None` when there
    /// was no tile and the build has none either.
    pub fn finish_job(&mut self, job: &RebuildJob, built: Option<NavTile>) -> Result<Option<u32>, FormatError> {
        let key = job.key;
        let mut tile = built.unwrap_or_else(|| NavTile {
            header: NavTileHeader {
                layer: key.layer,
                class: job.class.id,
                tx: key.tx,
                ty: key.ty,
                ..Default::default()
            },
            ..NavTile::default()
        });
        // the build's own links: breach links, and the jump links computed on the current geometry (review BP2
        // S2: rubble or a wreck on a landing ends a baked jump)
        let breach = core::mem::take(&mut tile.links);
        if let Some(base) = self.view.tile(key) {
            let dz = base.header.origin_z - tile.header.origin_z;
            for l in base.links.iter() {
                if LinkKind::from_u8(l.kind) == Some(LinkKind::Breach)
                    || causeway_format::nav::generated_jump(l.kind, l.reference)
                {
                    continue;
                }
                let mut l = l;
                l.a[2] += dz;
                l.b[2] += dz;
                tile.links.push(l);
            }
        }
        tile.links.extend(breach.iter().filter(|l| causeway_format::nav::generated_jump(l.kind, l.reference)).copied());
        tile.links.extend(breach.into_iter().filter(|l| LinkKind::from_u8(l.kind) == Some(LinkKind::Breach)));
        let current = self.tile_revision(key);
        if current.is_none() && tile.polys.is_empty() && tile.links.is_empty() {
            return Ok(None);
        }
        let rev = current.map_or(1, |r| r + 1);
        self.swap_tile(tile.to_record(rev)).map(Some)
    }

    /// Rebuild queued tiles under a budget with `builder`, in queue order: build, add the baked links, swap.
    pub fn rebuild(&mut self, budget: RebuildBudget, builder: &dyn TileBuilder) -> RebuildReport {
        let start = Instant::now();
        let mut rep = RebuildReport::default();
        let mut done = 0u32;
        // Islands (a union-find over the class) and the abstract graph around the swapped tiles are recomputed once
        // per call, not per swap (a recompute renumbers the class's whole graph; equal to per-swap recomputes).
        self.dynamic.defer = true;
        while done < budget.tiles.max(1) {
            if done > 0 && budget.time.is_some_and(|t| start.elapsed() >= t) {
                break;
            }
            let t0 = Instant::now();
            let Some(job) = self.next_job() else { break };
            let built = builder.build(&job);
            let t1 = Instant::now();
            // A record the world refuses (never expected from the pipeline) leaves the old tile in place.
            if let Ok(Some(_)) = self.finish_job(&job, built) {
                rep.rebuilt.push(job.key);
            }
            done += 1;
            rep.build_us += (t1 - t0).as_micros() as u64;
            rep.swap_us += t1.elapsed().as_micros() as u64;
        }
        self.end_batch(&mut rep, budget.compact);
        rep
    }

    /// Swap in tiles built elsewhere (round BOT-PERF-2: a host's worker thread ran [`TileBuilder::build`] on jobs
    /// from [`Self::next_job`]), in order, as [`Self::rebuild`] does after its builds: each tile's baked links, the
    /// swap, then the islands and the abstract graph once for all of them (and a compaction if `compact` and due).
    /// A job whose tile was queued again meanwhile is swapped all the same; its newer job follows.
    pub fn swap_built(&mut self, done: Vec<(RebuildJob, Option<NavTile>)>, compact: bool) -> RebuildReport {
        let mut rep = RebuildReport::default();
        self.dynamic.defer = true;
        for (job, built) in done {
            let t = Instant::now();
            if let Ok(Some(_)) = self.finish_job(&job, built) {
                rep.rebuilt.push(job.key);
            }
            rep.swap_us += t.elapsed().as_micros() as u64;
        }
        self.end_batch(&mut rep, compact);
        rep
    }

    /// The end of a batch of swaps: the deferred abstract graph and islands, a compaction when due.
    fn end_batch(&mut self, rep: &mut RebuildReport, compact: bool) {
        self.dynamic.defer = false;
        let t = Instant::now();
        for (ci, tiles) in core::mem::take(&mut self.dynamic.hpa_dirty) {
            let tiles: Vec<(i32, i32)> = tiles.into_iter().collect();
            self.refresh_hpa(ci, &tiles);
        }
        rep.hpa_us = t.elapsed().as_micros() as u64;
        for ci in core::mem::take(&mut self.dynamic.islands_dirty) {
            self.refresh_islands(ci);
        }
        rep.islands_us = t.elapsed().as_micros() as u64 - rep.hpa_us;
        rep.swap_us += t.elapsed().as_micros() as u64;
        if compact {
            for ci in 0..self.meshes.len() {
                let (live, dead) = poly_counts(&self.meshes[ci]);
                if dead > live && dead > COMPACT_MIN {
                    self.compact();
                    rep.compacted += 1;
                    break;
                }
            }
        }
        rep.pending = self.dynamic.dirty.len();
    }

    /// Renumber every class's live polygons densely, drop retired slots and swapped records no slot uses. Bumps
    /// [`Self::generation`] and the epoch: polygon references and plans from before are stale.
    pub fn compact(&mut self) {
        let mut keep_owned: Vec<bool> = vec![false; self.owned.len()];
        for m in &self.meshes {
            for s in m.slots.iter().filter(|s| s.live) {
                if let Src::Owned(i) = s.src {
                    keep_owned[i] = true;
                }
            }
        }
        let mut owned_map = vec![usize::MAX; self.owned.len()];
        let mut owned = Vec::new();
        for (i, r) in core::mem::take(&mut self.owned).into_iter().enumerate() {
            if keep_owned[i] {
                owned_map[i] = owned.len();
                owned.push(r);
            }
        }
        self.owned = owned;
        for ci in 0..self.meshes.len() {
            compact_mesh(&mut self.meshes[ci], &owned_map);
            self.refresh_islands(ci);
        }
        self.dynamic.generation += 1;
        self.epoch += 1;
    }

    /// Live and retired polygon ids of a class.
    pub fn poly_ids(&self, class: crate::AgentClassId) -> (u32, u32) {
        self.class_index(class).map_or((0, 0), |ci| poly_counts(&self.meshes[ci]))
    }

    /// Approximate heap use of the world's owned data (bytes): swapped records, slots, connections, links,
    /// islands, abstract graphs, the dynamic state. The file bytes are the caller's.
    pub fn heap_bytes(&self) -> usize {
        use core::mem::size_of;
        let mut n: usize =
            self.owned.iter().map(|r| r.stored.capacity() + size_of::<causeway_format::OwnedTileRecord>()).sum();
        for m in &self.meshes {
            n += m.slots.capacity() * size_of::<crate::mesh::Slot<'_>>()
                + m.island.capacity() * 4
                + m.island_size.capacity() * 4
                + m.by_tile.len() * 24;
            for s in &m.slots {
                n += s.conn_first.capacity() * 4
                    + s.conns.capacity() * size_of::<crate::mesh::Conn>()
                    + s.links.capacity() * size_of::<crate::mesh::LinkEnds>();
            }
        }
        for g in self.hpa.iter().flatten() {
            n += g.heap_bytes();
        }
        n + self.dynamic.heap_bytes()
    }
}

fn poly_counts(m: &ClassMesh<'_>) -> (u32, u32) {
    let live: u32 = m.slots.iter().filter(|s| s.live).map(|s| s.poly_count).sum();
    (live, m.poly_total - live)
}

fn compact_mesh(m: &mut ClassMesh<'_>, owned_map: &[usize]) {
    let old_bases: Vec<u32> = m.slots.iter().map(|s| s.poly_base).collect();
    let n = m.slots.len();
    let mut slot_map = vec![NONE; n];
    let mut new_base = vec![0u32; n];
    let mut next = 0u32;
    let mut slots = Vec::new();
    for (i, mut s) in core::mem::take(&mut m.slots).into_iter().enumerate() {
        if !s.live {
            continue;
        }
        slot_map[i] = slots.len() as u32;
        new_base[i] = next;
        s.poly_base = next;
        next += s.poly_count;
        if let Src::Owned(o) = s.src {
            s.src = Src::Owned(owned_map[o]);
        }
        slots.push(s);
    }
    let remap = |gid: u32| -> u32 {
        if gid == NONE {
            return NONE;
        }
        let si = old_bases.partition_point(|&b| b <= gid).saturating_sub(1);
        if slot_map[si] == NONE { NONE } else { new_base[si] + (gid - old_bases[si]) }
    };
    for s in &mut slots {
        for c in &mut s.conns {
            c.to = remap(c.to);
            if c.is_link() && c.link.0 != NONE {
                c.link.0 = slot_map[c.link.0 as usize];
            }
        }
        for le in &mut s.links {
            le.a_gid = remap(le.a_gid);
            le.b_gid = remap(le.b_gid);
        }
    }
    m.by_tile = slots.iter().enumerate().map(|(i, s)| ((s.key.tx, s.key.ty), i as u32)).collect();
    m.slots = slots;
    m.poly_total = next;
    m.island = Vec::new();
    m.island_size = Vec::new();
}
