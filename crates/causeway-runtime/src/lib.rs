//! causeway's run time: a navigation world loaded in place from `.cwnav` bytes, and its queries.
//!
//! - **Loading** (CW1): the file is validated once, tiles are read in place; re-baked tiles hot-swap in with a
//!   newer revision.
//! - **Mesh access** (CW3, [`mesh`]): per class, tile slots with dense polygon ids, connections (shared edges,
//!   tile portals matched by overlap, off-mesh links snapped onto the mesh), islands.
//! - **Queries** (CW3, [`query`]): nearest polygon through the BV trees with a search extent; A* over polygons and
//!   links (breach links only once their part is breached, doors only while open); the funnel to a straight path
//!   with link waypoints; raycasts along the surface; per-class cost overlays ([`cost`]); version stamps on plans.
//! - **Hierarchy** (CW3, [`hpa`]): HPA* over tile portals from the baked `HPA0` graph, recomputed per tile when a
//!   tile is swapped or a link changes state, and a time-sliced [`hpa::Planner`] (plan in steps under a budget).
//! - **Ground vehicles** (CW6, [`vehicle`]): a lattice hybrid A* (the user's BF1943 `rsnvhybrid`, ported) with
//!   Reeds-Shepp / Dubins / pivot shots inside the corridor, a receding horizon, speed profiles.
//! - **Air** (CW8, [`air`]): the baked 2.5-D flight field, helicopter A* over altitude bands, Dubins-airplane
//!   fixed-wing trajectories with lanes and loiters, parachute links and pickup points onto the ground mesh.
//!
//! - **Steering support** (CW10, [`walls`]): boundary segments near a point (ORCA's static obstacles), polygon
//!   attributes (posture), breach / door state.
//! - **Tactical layer** (CW11, [`tact`]): line of sight through the visibility field, cover points, cluster
//!   visibility and exposure, a danger cost overlay, role-scored vantage points, lanes and chokes.
//!
//! - **Dynamic layer** (CW5, [`dynamic`]): part states, object collapses and blockers queue the tiles whose cache
//!   records they touch; [`World::rebuild`] rebuilds them under a budget with the bake's pipeline (a
//!   [`TileBuilder`]) and swaps them in; [`World::compact`] reclaims retired slots.
//!
//! Start and goal points slightly off the mesh are snapped onto the nearest polygon within the request's extent
//! (4 m in plan, 2 m in height by default), preferring a start / goal pair on the same island, so a bot standing
//! 1-4 m off the mesh still gets a route (NAV-HPD-FIX's finding).
//!
//! The world borrows the file bytes (`World<'a>`): the host memory-maps the `.cwnav` (or reads it into a buffer)
//! and keeps it alive for as long as the world. No dependencies, no `unsafe`; results are identical on x86_64 and
//! i686.

pub mod air;
pub mod cost;
pub mod dynamic;
pub mod geom;
pub mod hpa;
pub mod mesh;
pub mod multimodal;
pub mod query;
pub mod tact;
pub mod vehicle;
pub mod walls;
pub mod water;

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use causeway_format::common::AgentClass;
use causeway_format::le::Records;
use causeway_format::nav::{LinkKind, NavTileView, NavView, OffMeshLink, check_nav_record};
use causeway_format::{FormatError, OwnedTileRecord, TileKey};

pub use cost::{AreaCosts, CostModel};
pub use dynamic::{RebuildBudget, RebuildJob, RebuildReport, Shape, TileBuilder};
pub use hpa::{AbstractGraph, PlanOptions, Planner};
pub use query::RayHit;
pub use walls::{PolyAttrs, WallSegment};

use geom::P3;
use mesh::{ClassMesh, LinkEnds, NONE, Src, Store};

/// A point in the world frame (Z up, metres).
pub type Vec3 = [f32; 3];

/// Agent class id (the `CLAS` id).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentClassId(pub u16);

/// A polygon of one class: the class's index in the world and the polygon id (stale once its tile is swapped).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PolyRef {
    /// Class index (order of `CLAS`).
    pub class: u16,
    /// Polygon id within the class.
    pub id: u32,
}

/// A point on the navmesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavPoint {
    /// Position on the polygon's surface.
    pub pos: Vec3,
    /// The polygon.
    pub poly: PolyRef,
}

/// The tile revisions a plan was made against: a plan stays valid while none of its tiles changed (and the world
/// was not compacted since).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct VersionStamp {
    /// (tile, revision) pairs, sorted by tile.
    pub tiles: Vec<(TileKey, u32)>,
    /// Each tile's link revision ([`World::link_revision`]), in `tiles` order (round BOT-PERF-2: a door or breach
    /// link changing state swaps no tile, yet a plan through it no longer holds).
    pub links: Vec<u32>,
    /// The world's [`World::generation`] when the stamp was taken.
    pub generation: u64,
}

/// Why a query gave no answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueryError {
    /// No class with that id.
    UnknownClass,
    /// No navmesh near the start or the goal (within the request's extent).
    OffMesh,
    /// Start and goal are not connected (for this class, cost overlay and link states).
    NoPath,
    /// A polygon reference is stale (its tile was swapped) or invalid.
    StaleRef,
}

/// What a straight-path point is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaypointKind {
    /// The (snapped) start.
    Start,
    /// A corner of the straight path.
    Corner,
    /// Start of an off-mesh link traversal (ladder bottom, jump take-off, breach entry ...).
    LinkStart {
        /// The link's kind.
        kind: LinkKind,
        /// The link's reference (scene link id, part index for breaches).
        reference: u32,
    },
    /// End of an off-mesh link traversal.
    LinkEnd {
        /// The link's kind.
        kind: LinkKind,
        /// The link's reference.
        reference: u32,
    },
    /// The (snapped) goal.
    End,
}

/// A point of a straight path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waypoint {
    /// Position.
    pub pos: Vec3,
    /// What it is.
    pub kind: WaypointKind,
}

/// A planned path.
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    /// The straight path: start, corners, link ends, goal.
    pub points: Vec<Waypoint>,
    /// The polygon corridor.
    pub corridor: Vec<PolyRef>,
    /// Cost (millimetre-equivalents under the search's cost overlay).
    pub cost: u64,
    /// Revisions of every tile the corridor crosses.
    pub stamp: VersionStamp,
    /// The snapped start.
    pub start: NavPoint,
    /// The snapped goal.
    pub goal: NavPoint,
    /// Whether the plan went through the abstract graph (HPA*).
    pub hierarchical: bool,
    /// The goal was unreachable and the path ends at the reachable polygon nearest to it
    /// ([`PlanOptions::partial`]).
    pub partial: bool,
}

impl Path {
    /// The positions of the straight path.
    pub fn positions(&self) -> Vec<Vec3> {
        self.points.iter().map(|p| p.pos).collect()
    }
    /// The length of the straight path in metres (3-D).
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| geom::dist(to64(w[0].pos), to64(w[1].pos))).sum()
    }
}

/// A world change reported by the host (docs/explanation/integration.md 2.6).
#[derive(Clone, Debug, PartialEq)]
pub enum NavEvent {
    /// A destructible part changed state.
    PartState {
        /// Engine object reference.
        object: u32,
        /// Part number inside the object.
        part: u16,
        /// New state.
        state: u8,
    },
    /// An object collapsed into its ruin.
    ObjectCollapsed {
        /// Engine object reference.
        object: u32,
    },
    /// A door, gate or lift opened or closed.
    LinkState {
        /// Link id.
        link: u32,
        /// Open.
        open: bool,
    },
    /// A dynamic blocker (a wreck, a banger, a parked vehicle) placed or moved (round CW5).
    BlockerAdd {
        /// Host id of the blocker.
        id: u32,
        /// Its shape.
        shape: Shape,
    },
    /// A dynamic blocker removed.
    BlockerRemove {
        /// Host id of the blocker.
        id: u32,
    },
}

/// Tiles affected by an event.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Invalidation {
    /// Tiles queued for a rebuild (round CW5): the tiles whose cache records hold a changed part's spans (walls
    /// included, and the vehicle classes' tiles over them) or lie under a blocker, sorted.
    pub tiles: Vec<TileKey>,
    /// Tiles whose link states changed (their abstract-graph edges were recomputed), sorted.
    pub links: Vec<TileKey>,
    /// Navmesh tiles under a blocker that have no cache record (never rebuilt; steering avoids the blocker), sorted.
    pub uncached: Vec<TileKey>,
}

/// A navigation world over borrowed `.cwnav` bytes.
#[derive(Clone, Debug)]
pub struct World<'a> {
    view: NavView<'a>,
    owned: Vec<OwnedTileRecord>,
    pub(crate) meshes: Vec<ClassMesh<'a>>,
    hpa: Vec<Option<AbstractGraph>>,
    breached: BTreeSet<u32>,
    closed_doors: BTreeSet<u32>,
    epoch: u64,
    /// Round BOT-PERF-2: tiles whose off-mesh links changed state (doors, breaches), by how many times.
    link_rev: BTreeMap<TileKey, u32>,
    dynamic: dynamic::Dynamic,
}

impl<'a> World<'a> {
    /// Validate the file once and build the world: tile data is read in place; connections, islands and the
    /// abstract graph (from `HPA0`, or computed when the file has none) are owned.
    pub fn load(bytes: &'a [u8]) -> Result<Self, FormatError> {
        let mut w = Self::load_without_hpa(bytes)?;
        let n = w.meshes.len();
        let loaded = match w.view.hpa {
            Some(h) => hpa::from_view(&w, &h)?,
            None => vec![None; n],
        };
        for (ci, g) in loaded.into_iter().enumerate() {
            w.hpa[ci] = match g {
                Some(g) => Some(g),
                None if !w.meshes[ci].slots.is_empty() => Some(AbstractGraph::build(&w, ci)),
                None => None,
            };
        }
        Ok(w)
    }

    /// Like [`Self::load`] but ignoring any `HPA0` chunk and computing no abstract graph (plans use plain A*):
    /// what the baker uses to compute `HPA0`.
    ///
    /// Both refuse a stale bake ([`FormatError::Stale`], round CONC-ALL): a file without the concealment layer
    /// (`CONC`, in every bake since `.cwnav` 1.6), whose missing ground cover could not be told from a level without
    /// any ([`NavView::stale_reason`]).
    pub fn load_without_hpa(bytes: &'a [u8]) -> Result<Self, FormatError> {
        let view = NavView::open(bytes)?;
        if let Some(what) = view.stale_reason() {
            return Err(FormatError::Stale { what });
        }
        let mut meshes: Vec<ClassMesh<'a>> = view.classes.iter().map(ClassMesh::new).collect();
        for r in view.tiles.iter() {
            let Some(t) = NavTileView::parse_trusted(r.stored) else { continue };
            if let Some(ci) = meshes.iter().position(|m| m.class.id == t.header.class && m.class.layer == r.key.layer) {
                meshes[ci].add_slot(r.key, r.revision, Src::File(t), t.polys.len() as u32);
            }
        }
        let n = meshes.len();
        let dynamic = dynamic::Dynamic::new(&view);
        let mut w = Self {
            dynamic,
            view,
            owned: Vec::new(),
            meshes,
            hpa: vec![None; n],
            breached: BTreeSet::new(),
            closed_doors: BTreeSet::new(),
            epoch: 0,
            link_rev: BTreeMap::new(),
        };
        for ci in 0..n {
            let all: Vec<u32> = (0..w.meshes[ci].slots.len() as u32).collect();
            w.connect(ci, &all, &all);
        }
        Ok(w)
    }

    pub(crate) fn store(&self) -> Store<'_, 'a> {
        Store::new(&self.owned)
    }

    /// Re-resolve the links of `resolve` slots, then rebuild the connections of `rebuild` slots and the islands.
    fn connect(&mut self, ci: usize, resolve: &[u32], rebuild: &[u32]) {
        for &si in resolve {
            if !self.meshes[ci].slots[si as usize].live {
                continue;
            }
            let links = {
                let buf = RefCell::new(Vec::new());
                let near = |p: P3, r: f64, dz: f64| {
                    let mut b = buf.borrow_mut();
                    query::candidates(self, ci, p, [r, r, dz], &mut b);
                    b.first().map(|c| (c.gid, c.point))
                };
                mesh::resolve_links(&self.meshes[ci], &self.store(), si, &near)
            };
            self.meshes[ci].slots[si as usize].links = links;
        }
        for &si in rebuild {
            if !self.meshes[ci].slots[si as usize].live {
                continue;
            }
            let (first, conns) = mesh::build_conns(&self.meshes[ci], &self.store(), si);
            let s = &mut self.meshes[ci].slots[si as usize];
            s.conn_first = first;
            s.conns = conns;
        }
        if self.dynamic.defer {
            self.dynamic.islands_dirty.insert(ci);
        } else {
            self.refresh_islands(ci);
        }
    }

    fn refresh_islands(&mut self, ci: usize) {
        let isl = {
            let active = |le: &LinkEnds| self.link_usable(le);
            mesh::islands(&self.meshes[ci], &active)
        };
        let mut size = vec![0u32; isl.len()];
        for &i in &isl {
            if let Some(n) = size.get_mut(i as usize) {
                *n += 1;
            }
        }
        self.meshes[ci].island = isl;
        self.meshes[ci].island_size = size;
    }

    /// Whether an off-mesh link may be traversed now (breach links once their part is breached, doors while
    /// open, other links unless baked inactive).
    pub fn link_usable(&self, le: &LinkEnds) -> bool {
        self.link_rec_usable(&le.rec)
    }

    /// Every off-mesh link of a class's live tiles with its ends as resolved (round BOT-PERF-2, a diagnostic): the
    /// record, the start and end (snapped onto the mesh where a polygon was near, else as baked) and each end's
    /// island (`None`: no polygon near, the link is unusable).
    pub fn link_report(&self, class: AgentClassId) -> Vec<(OffMeshLink, [Vec3; 2], [Option<u32>; 2])> {
        let Ok(ci) = self.class_index(class) else { return Vec::new() };
        let m = &self.meshes[ci];
        let island = |g: u32| if g == NONE { None } else { m.island.get(g as usize).copied().filter(|&i| i != NONE) };
        m.slots
            .iter()
            .filter(|s| s.live)
            .flat_map(|s| s.links.iter())
            .map(|l| (l.rec, [to32(l.a), to32(l.b)], [island(l.a_gid), island(l.b_gid)]))
            .collect()
    }

    pub(crate) fn link_rec_usable(&self, rec: &OffMeshLink) -> bool {
        mesh::link_active(rec, &|p| self.breached.contains(&p), &|d| self.closed_doors.contains(&d))
    }

    /// The validated file.
    pub fn file(&self) -> &NavView<'a> {
        &self.view
    }

    /// Agent classes.
    pub fn classes(&self) -> Records<'a, AgentClass> {
        self.view.classes
    }

    /// The class with an id.
    pub fn class(&self, id: AgentClassId) -> Option<AgentClass> {
        self.view.classes.iter().find(|c| c.id == id.0)
    }

    pub(crate) fn class_index(&self, id: AgentClassId) -> Result<usize, QueryError> {
        self.meshes.iter().position(|m| m.class.id == id.0).ok_or(QueryError::UnknownClass)
    }

    /// The abstract graph of a class (if it has tiles).
    pub fn abstract_graph(&self, class: AgentClassId) -> Option<&AbstractGraph> {
        self.class_index(class).ok().and_then(|ci| self.hpa[ci].as_ref())
    }

    pub(crate) fn hpa_of(&self, ci: usize) -> Option<&AbstractGraph> {
        self.hpa.get(ci).and_then(|g| g.as_ref())
    }

    /// A counter bumped by every change of the world (swaps, events): planners restart when it moves.
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// Polygons of a class (ids in use, retired slots included).
    pub fn poly_count(&self, class: AgentClassId) -> usize {
        self.class_index(class).map_or(0, |ci| self.meshes[ci].poly_total as usize)
    }

    /// The navmesh tile at a key: a swapped-in tile if there is one, else the file's, read in place.
    pub fn tile(&self, key: TileKey) -> Option<NavTileView<'_>> {
        let m = self.meshes.iter().find(|m| m.class.layer == key.layer)?;
        let &si = m.by_tile.get(&(key.tx, key.ty))?;
        Some(self.store().view(&m.slots[si as usize]))
    }

    /// The current revision of a tile (`None` if absent).
    pub fn tile_revision(&self, key: TileKey) -> Option<u32> {
        let m = self.meshes.iter().find(|m| m.class.layer == key.layer)?;
        m.by_tile.get(&(key.tx, key.ty)).map(|&si| m.slots[si as usize].revision)
    }

    /// Replace (or add) one navmesh tile with a re-baked record. The record is checked (CRC, layout, key) and its
    /// revision must be newer than the tile's current one. Connections of the tiles around it, islands and the
    /// abstract graph around it are recomputed. Returns the new revision.
    pub fn swap_tile(&mut self, rec: OwnedTileRecord) -> Result<u32, FormatError> {
        check_nav_record(&rec)?;
        let bad = |what: String| FormatError::Malformed { id: causeway_format::nav::TILE, what };
        if let Some(cur) = self.tile_revision(rec.key)
            && rec.revision <= cur
        {
            return Err(bad(format!("swapped tile revision {} is not newer than {cur}", rec.revision)));
        }
        let t = NavTileView::parse(&rec.stored)?;
        let ci = self
            .meshes
            .iter()
            .position(|m| m.class.id == t.header.class && m.class.layer == rec.key.layer)
            .ok_or_else(|| bad("swapped tile's class / layer not in CLAS".into()))?;
        let polys = t.polys.len() as u32;
        let (key, r) = (rec.key, rec.revision);
        // Drop the retired slot's bytes if they were swapped in.
        if let Some(&old) = self.meshes[ci].by_tile.get(&(key.tx, key.ty))
            && let Src::Owned(i) = self.meshes[ci].slots[old as usize].src
        {
            self.owned[i].stored = Vec::new();
        }
        self.owned.push(rec);
        let oi = self.owned.len() - 1;
        self.meshes[ci].add_slot(key, r, Src::Owned(oi), polys);
        let around = |d: i32| -> Vec<u32> {
            let m = &self.meshes[ci];
            let mut v: Vec<u32> = m
                .by_tile
                .iter()
                .filter(|(k, _)| (k.0 - key.tx).abs() <= d && (k.1 - key.ty).abs() <= d)
                .map(|(_, &s)| s)
                .collect();
            v.sort_unstable();
            v
        };
        let (resolve, rebuild) = (around(mesh::LINK_REACH), around(2 * mesh::LINK_REACH));
        self.connect(ci, &resolve, &rebuild);
        self.refresh_hpa(ci, &[(key.tx, key.ty)]);
        self.epoch += 1;
        Ok(r)
    }

    fn refresh_hpa(&mut self, ci: usize, tiles: &[(i32, i32)]) {
        if self.dynamic.defer {
            self.dynamic.hpa_dirty.entry(ci).or_default().extend(tiles.iter().copied());
            return;
        }
        if let Some(mut g) = self.hpa[ci].take() {
            g.recompute(self, tiles);
            self.hpa[ci] = Some(g);
        }
    }

    /// Number of tiles swapped in since loading.
    pub fn swapped_count(&self) -> usize {
        self.owned.len()
    }

    /// The stamp of a set of tiles (their current revisions).
    pub fn stamp(&self, keys: &[TileKey]) -> VersionStamp {
        let mut tiles: Vec<(TileKey, u32)> = keys.iter().map(|&k| (k, self.tile_revision(k).unwrap_or(0))).collect();
        tiles.sort();
        tiles.dedup();
        let links = tiles.iter().map(|&(k, _)| self.link_revision(k)).collect();
        VersionStamp { tiles, links, generation: self.generation() }
    }

    /// Whether none of a stamp's tiles changed since it was taken, their links included (and the world was not
    /// compacted).
    pub fn still_valid(&self, s: &VersionStamp) -> bool {
        s.generation == self.generation()
            && s.tiles.iter().enumerate().all(|(i, &(k, r))| {
                self.tile_revision(k).unwrap_or(0) == r && s.links.get(i).copied().unwrap_or(0) == self.link_revision(k)
            })
    }

    /// Whether none of a stamp's tiles was swapped since it was taken (and the world was not compacted), link state
    /// changes ignored (round MERGE-BP1): the steering followers wait at a closed door or an unbreached part
    /// themselves, so only [`Self::still_valid`]'s planner checks count link changes.
    pub fn tiles_valid(&self, s: &VersionStamp) -> bool {
        s.generation == self.generation() && s.tiles.iter().all(|&(k, r)| self.tile_revision(k).unwrap_or(0) == r)
    }

    /// How many times the off-mesh links of a tile (or links reaching into it) changed state (round BOT-PERF-2):
    /// [`Self::set_door`] and [`Self::set_breached`] move it, a tile swap does not.
    pub fn link_revision(&self, key: TileKey) -> u32 {
        self.link_rev.get(&key).copied().unwrap_or(0)
    }

    /// Whether a polygon reference is still current. A [`World::compact`] renumbers polygons: references from an
    /// older [`World::generation`] must be dropped (this check cannot tell them apart).
    pub fn is_valid(&self, p: PolyRef) -> bool {
        self.meshes.get(p.class as usize).is_some_and(|m| m.is_live(p.id))
    }

    /// The strongly connected components of a class under the current link states (round CW-V1-NAV): by polygon id,
    /// the component's lowest polygon id, or [`mesh::NONE`] for a retired id. Polygons of one component reach each
    /// other both ways; an island ([`World::island`]) also joins polygons only one-way links lead to or from.
    /// Computed on each call (O(polygons + connections)): callers keep it per [`World::generation`].
    pub fn strong_components(&self, class: AgentClassId) -> Vec<u32> {
        let Ok(ci) = self.class_index(class) else { return Vec::new() };
        let active = |le: &LinkEnds| self.link_usable(le);
        mesh::strong_components(&self.meshes[ci], &active)
    }

    /// [`World::nearest_on_island`] over the polygons whose label in `labels` (e.g. [`World::strong_components`]) is
    /// `label`.
    pub fn nearest_labelled(
        &self,
        class: AgentClassId,
        p: Vec3,
        ext: Vec3,
        labels: &[u32],
        label: u32,
        z_weight: f64,
    ) -> Result<NavPoint, QueryError> {
        let ci = self.class_index(class)?;
        let mut c = Vec::new();
        let q = to64(p);
        query::candidates(self, ci, q, [ext[0] as f64, ext[0] as f64, ext[2] as f64], &mut c);
        let score = |c: &query::Candidate| {
            let dz = (c.point[2] - q[2]) * z_weight;
            (c.point[0] - q[0]).powi(2) + (c.point[1] - q[1]).powi(2) + dz * dz
        };
        c.iter()
            .filter(|c| labels.get(c.gid as usize) == Some(&label))
            .min_by(|a, b| score(a).total_cmp(&score(b)).then(a.gid.cmp(&b.gid)))
            .map(|c| NavPoint { pos: to32(c.point), poly: PolyRef { class: ci as u16, id: c.gid } })
            .ok_or(QueryError::OffMesh)
    }

    /// The island (connected component under the current link states) of a polygon.
    pub fn island(&self, p: PolyRef) -> Option<u32> {
        let m = self.meshes.get(p.class as usize)?;
        m.island.get(p.id as usize).copied().filter(|&i| i != NONE)
    }

    /// How many polygons an island of a class has (0 for an unknown island).
    pub fn island_size(&self, class: AgentClassId, island: u32) -> u32 {
        let Ok(ci) = self.class_index(class) else { return 0 };
        self.meshes[ci].island_size.get(island as usize).copied().unwrap_or(0)
    }

    /// The island of a class with the most polygons (the lowest id of the largest ones), if it has any.
    pub fn largest_island(&self, class: AgentClassId) -> Option<u32> {
        let ci = self.class_index(class).ok()?;
        let s = &self.meshes[ci].island_size;
        (0..s.len()).filter(|&i| s[i] > 0).max_by(|&a, &b| s[a].cmp(&s[b]).then(b.cmp(&a))).map(|i| i as u32)
    }

    /// The nearest navmesh point on one island: [`World::nearest_in`] restricted to the island's polygons
    /// (round BOT-PERF-1: a goal that snaps onto an islet next to the island its agent stands on), height counting
    /// `z_weight` times plan distance (round BOT-PERF-2: 1 is plain 3-D distance; more prefers the same floor).
    pub fn nearest_on_island(
        &self,
        class: AgentClassId,
        p: Vec3,
        ext: Vec3,
        island: u32,
        z_weight: f64,
    ) -> Result<NavPoint, QueryError> {
        let ci = self.class_index(class)?;
        let mut c = Vec::new();
        let q = to64(p);
        query::candidates(self, ci, q, [ext[0] as f64, ext[0] as f64, ext[2] as f64], &mut c);
        let isl = &self.meshes[ci].island;
        let score = |c: &query::Candidate| {
            let dz = (c.point[2] - q[2]) * z_weight;
            (c.point[0] - q[0]).powi(2) + (c.point[1] - q[1]).powi(2) + dz * dz
        };
        c.iter()
            .filter(|c| isl.get(c.gid as usize) == Some(&island))
            .min_by(|a, b| score(a).total_cmp(&score(b)).then(a.gid.cmp(&b.gid)))
            .map(|c| NavPoint { pos: to32(c.point), poly: PolyRef { class: ci as u16, id: c.gid } })
            .ok_or(QueryError::OffMesh)
    }

    /// The live polygons of a class, in id order.
    pub fn polys(&self, class: AgentClassId) -> Vec<PolyRef> {
        let Ok(ci) = self.class_index(class) else { return Vec::new() };
        let m = &self.meshes[ci];
        m.slots
            .iter()
            .filter(|s| s.live)
            .flat_map(|s| (s.poly_base..s.poly_base + s.poly_count).map(move |id| PolyRef { class: ci as u16, id }))
            .collect()
    }

    /// A point inside a polygon on its surface (the mean of its corners, height from the detail mesh).
    pub fn poly_center(&self, p: PolyRef) -> Option<Vec3> {
        let m = self.meshes.get(p.class as usize)?;
        if !m.is_live(p.id) {
            return None;
        }
        let (poly, t, i) = query::poly_rec(self, m, p.id)?;
        let g = m.poly_geo(&t, &poly);
        let n = g.n as f64;
        let (x, y) = (g.verts().iter().map(|v| v[0]).sum::<f64>() / n, g.verts().iter().map(|v| v[1]).sum::<f64>() / n);
        Some(to32([x, y, m.poly_height(&t, i, &g, x, y)]))
    }

    /// A polygon's area in plan, square metres (round CW14's botmeasure weighs islands by area).
    pub fn poly_area(&self, p: PolyRef) -> Option<f64> {
        let m = self.meshes.get(p.class as usize)?;
        if !m.is_live(p.id) {
            return None;
        }
        let (poly, t, _) = query::poly_rec(self, m, p.id)?;
        let g = m.poly_geo(&t, &poly);
        let v = g.verts();
        let twice: f64 = (0..v.len())
            .map(|i| {
                let (a, b) = (v[i], v[(i + 1) % v.len()]);
                a[0] * b[1] - b[0] * a[1]
            })
            .sum();
        Some(twice.abs() / 2.0)
    }

    /// The tile key of a polygon.
    pub fn tile_of(&self, p: PolyRef) -> Option<TileKey> {
        let m = self.meshes.get(p.class as usize)?;
        m.is_live(p.id).then(|| m.slots[m.slot_of(p.id) as usize].key)
    }

    /// The nearest navmesh point within `max_dist` metres (in plan and in height) of `p`.
    pub fn nearest(&self, class: AgentClassId, p: Vec3, max_dist: f32) -> Result<NavPoint, QueryError> {
        self.nearest_in(class, p, [max_dist, max_dist, max_dist])
    }

    /// The nearest navmesh point: within `ext[0]` metres in plan and `ext[2]` metres in height (`ext[1]` is
    /// ignored: the plan extent is a radius).
    pub fn nearest_in(&self, class: AgentClassId, p: Vec3, ext: Vec3) -> Result<NavPoint, QueryError> {
        let ci = self.class_index(class)?;
        // a scratch list kept per thread (review BP4 N3: the bots ask this several times per bot per tick)
        thread_local! {
            static SCRATCH: std::cell::RefCell<Vec<query::Candidate>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        let first = |c: &Vec<query::Candidate>| {
            c.first().map(|c| NavPoint { pos: to32(c.point), poly: PolyRef { class: ci as u16, id: c.gid } })
        };
        let ext = [ext[0] as f64, ext[0] as f64, ext[2] as f64];
        SCRATCH
            .with(|s| match s.try_borrow_mut() {
                Ok(mut c) => {
                    query::candidates(self, ci, to64(p), ext, &mut c);
                    first(&c)
                }
                Err(_) => {
                    let mut c = Vec::new();
                    query::candidates(self, ci, to64(p), ext, &mut c);
                    first(&c)
                }
            })
            .ok_or(QueryError::OffMesh)
    }

    /// A path with the class's default costs and default options (HPA* when start and goal are more than a tile
    /// apart, plain A* otherwise).
    pub fn find_path(&self, class: AgentClassId, from: Vec3, to: Vec3) -> Result<Path, QueryError> {
        let ci = self.class_index(class)?;
        let costs = AreaCosts::for_class(&self.meshes[ci].class);
        self.find_path_with(class, from, to, &PlanOptions::default(), costs)
    }

    /// A path with explicit options and costs, planned to completion.
    pub fn find_path_with<C: CostModel>(
        &self,
        class: AgentClassId,
        from: Vec3,
        to: Vec3,
        opts: &PlanOptions,
        cost: C,
    ) -> Result<Path, QueryError> {
        let mut p = Planner::new(self, class, from, to, opts.clone(), cost)?;
        loop {
            if let Some(r) = p.step(self, u64::MAX) {
                return r;
            }
        }
    }

    /// A surface raycast from a navmesh point towards `to` (in plan): where it stops and why.
    pub fn raycast(&self, from: NavPoint, to: Vec3, cost: &dyn CostModel) -> Result<RayHit, QueryError> {
        if !self.is_valid(from.poly) {
            return Err(QueryError::StaleRef);
        }
        Ok(query::raycast(self, from.poly.class as usize, from.poly.id, to64(from.pos), to64(to), cost))
    }

    /// Mark a destructible part (index into `PART` parts) breached or intact: breach links through it become
    /// usable / unusable. Returns the tiles whose links changed.
    pub fn set_breached(&mut self, part: u32, breached: bool) -> Vec<TileKey> {
        let changed = if breached { self.breached.insert(part) } else { self.breached.remove(&part) };
        if !changed {
            return Vec::new();
        }
        self.links_changed(|l| LinkKind::from_u8(l.kind) == Some(LinkKind::Breach) && l.reference == part)
    }

    /// Open or close a door link (by its reference).
    pub fn set_door(&mut self, door: u32, open: bool) -> Vec<TileKey> {
        let changed = if open { self.closed_doors.remove(&door) } else { self.closed_doors.insert(door) };
        if !changed {
            return Vec::new();
        }
        self.links_changed(|l| LinkKind::from_u8(l.kind) == Some(LinkKind::Door) && l.reference == door)
    }

    fn links_changed(&mut self, hit: impl Fn(&OffMeshLink) -> bool) -> Vec<TileKey> {
        let mut out = Vec::new();
        for ci in 0..self.meshes.len() {
            let mut tiles: BTreeSet<(i32, i32)> = BTreeSet::new();
            let m = &self.meshes[ci];
            for s in m.slots.iter().filter(|s| s.live) {
                for le in s.links.iter().filter(|le| hit(&le.rec)) {
                    tiles.insert((s.key.tx, s.key.ty));
                    for g in [le.a_gid, le.b_gid] {
                        if g != NONE {
                            let k = m.slots[m.slot_of(g) as usize].key;
                            tiles.insert((k.tx, k.ty));
                        }
                    }
                }
            }
            if tiles.is_empty() {
                continue;
            }
            let layer = m.class.layer;
            out.extend(tiles.iter().map(|&(tx, ty)| TileKey { layer, tx, ty }));
            self.refresh_islands(ci);
            let t: Vec<(i32, i32)> = tiles.into_iter().collect();
            self.refresh_hpa(ci, &t);
        }
        self.epoch += 1;
        out.sort();
        for &k in &out {
            *self.link_rev.entry(k).or_insert(0) += 1;
        }
        out
    }

    /// Report a world change (docs/explanation/integration.md 2.6): a part's state (breach links of a part above state
    /// 0 become usable), an object's collapse (every part, the ruin included, at its last state), a door, a blocker.
    /// The tiles whose cache records hold the changed parts or lie under the blocker are queued for
    /// [`Self::rebuild`] and returned, with the tiles whose links changed.
    pub fn apply(&mut self, ev: &NavEvent) -> Invalidation {
        self.apply_dynamic(ev)
    }
}

pub(crate) fn to64(p: Vec3) -> P3 {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

pub(crate) fn to32(p: P3) -> Vec3 {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

#[cfg(test)]
mod tests {
    use super::*;
    use causeway_format::NavData;
    use causeway_format::common::Domain;
    use causeway_format::nav::{NavTile, NavTileHeader, Poly};

    fn tile(tx: i32, n: u16) -> NavTile {
        NavTile {
            header: NavTileHeader { layer: 0, class: 0, tx, ty: 0, ..NavTileHeader::default() },
            verts: vec![[0, 0, 0], [n, 0, 0], [n, n, 0]],
            polys: vec![Poly {
                verts: [0, 1, 2, 0, 0, 0],
                vert_count: 3,
                area: 1,
                flags: 1,
                part: 0xFFFF,
                ..Poly::default()
            }],
            ..NavTile::default()
        }
    }

    fn file() -> Vec<u8> {
        let class = AgentClass {
            id: 0,
            domain: Domain::Foot as u8,
            cell_mm: 200,
            cell_h_mm: 100,
            tile_cells: 128,
            speed_mmps: 3500,
            ..AgentClass::default()
        }
        .with_name("infantry");
        NavData {
            classes: vec![class],
            tiles: vec![tile(0, 10).to_record(0), tile(1, 10).to_record(0)],
            ..NavData::default()
        }
        .to_bytes()
    }

    #[test]
    fn load_and_hot_swap() {
        let bytes = file();
        let mut w = World::load(&bytes).unwrap();
        let k = TileKey { layer: 0, tx: 1, ty: 0 };
        assert_eq!(w.tile(k).unwrap().verts.get(1), Some([10, 0, 0]));
        let stamp = w.stamp(&[k, TileKey { layer: 0, tx: 0, ty: 0 }]);
        assert!(w.still_valid(&stamp));
        let old = w.nearest(AgentClassId(0), [26.0, 0.1, 0.0], 0.5).unwrap();
        // Same revision is refused; a newer one goes in and invalidates the stamp and the old polygon refs.
        assert!(w.swap_tile(tile(1, 20).to_record(0)).is_err());
        assert_eq!(w.swap_tile(tile(1, 20).to_record(1)), Ok(1));
        assert_eq!(w.tile(k).unwrap().verts.get(1), Some([20, 0, 0]));
        assert!(!w.still_valid(&stamp));
        assert!(!w.is_valid(old.poly));
        assert!(w.is_valid(w.nearest(AgentClassId(0), [26.0, 0.1, 0.0], 0.5).unwrap().poly));
        // A corrupt record is refused.
        let mut bad = tile(1, 30).to_record(2);
        bad.stored[60] ^= 1;
        assert!(w.swap_tile(bad).is_err());
        assert_eq!(w.find_path(AgentClassId(9), [0.0; 3], [1.0; 3]), Err(QueryError::UnknownClass));
        // Inside one triangle: a two-point path.
        let p = w.find_path(AgentClassId(0), [1.0, 0.2, 0.0], [1.5, 0.5, 0.0]).unwrap();
        assert_eq!(p.points.len(), 2);
        assert_eq!(p.points[0].kind, WaypointKind::Start);
        assert_eq!(p.points[1].kind, WaypointKind::End);
    }
}
