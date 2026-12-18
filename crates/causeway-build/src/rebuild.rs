//! Run-time tile rebuilds (round CW5): the bake's own pipeline behind causeway-runtime's
//! [`TileBuilder`](causeway_runtime::TileBuilder).
//!
//! A rebuild job carries the tile's decoded cache record, the part states and the blockers over the tile. The
//! rasterising class reads its fine record ([`Source::Own`]), a coarser class its coarse record
//! ([`Source::CoarseCache`], equal to the bake's downsampling of the fine tiles under it), so the tile equals what
//! the bake makes for the same part states ([`crate::bake_states`]). Blockers are carved after erosion: a floor
//! whose cell centre lies inside the blocker grown by the class radius, and whose standing space (floor to floor +
//! class height) meets the blocker's height range, stops being walkable.

use std::collections::BTreeMap;

use causeway_format::common::AgentClass;
use causeway_format::nav::{AREA_NULL, CacheTile, NavTile};
use causeway_runtime::{RebuildJob, Shape, TileBuilder};

use causeway_format::brch::BreachRecord;

use crate::bake::class_plan;
use crate::links::{self, BreachCandidate};
use crate::pipeline::compact::{self, Compact};
use crate::pipeline::field::PartStates;
use crate::pipeline::params::ClassParams;
use crate::pipeline::{Source, TileBuild, build_tile_from, field_of};

/// Rebuilds a world's tiles: the class settings of every ground class.
#[derive(Clone, Debug)]
pub struct Rebuilder {
    /// (class, settings, whether the class rasterises itself).
    classes: Vec<(AgentClass, ClassParams, bool)>,
}

impl Rebuilder {
    /// For a world's classes (the `.cwnav`'s `CLAS`).
    pub fn new(classes: &[AgentClass]) -> Self {
        let classes = class_plan(classes).into_iter().map(|(c, p, leader)| (c, p, c.id == leader.id)).collect();
        Self { classes }
    }

    /// Build a tile from a cache record under part states and blockers (`None`: no navmesh there); no links.
    pub fn build_from(&self, class: u16, cache: &CacheTile, states: &[u8], blockers: &[Shape]) -> Option<NavTile> {
        self.build_with(class, cache, states, blockers, &[], &[]).map(|b| b.tile)
    }

    fn build_with(
        &self,
        class: u16,
        cache: &CacheTile,
        states: &[u8],
        blockers: &[Shape],
        breach: &[BreachRecord],
        open_states: &[u8],
    ) -> Option<TileBuild> {
        let &(c, ref p, own) = self.classes.iter().find(|(c, _, _)| c.id == class)?;
        let h = cache.header;
        let map: BTreeMap<(i32, i32), &CacheTile> = [((h.tx, h.ty), cache)].into_iter().collect();
        let src = if own { Source::Own(&map) } else { Source::CoarseCache(&map) };
        let f = field_of(p, src, h.tx, h.ty, PartStates(states))?;
        let mut ch = compact::build(p, &f);
        carve(p, &c, &mut ch, blockers);
        let mut b = build_tile_from(p, &f, ch);
        // Breach links exactly as the bake places them (crate::bake): the tile's compact heightfield under the
        // current states against the one with every breach open.
        if !breach.is_empty()
            && p.water.is_none()
            && let Some(open) = field_of(p, src, h.tx, h.ty, PartStates(open_states))
        {
            let open = compact::build(p, &open);
            let cands: Vec<BreachCandidate> = breach.iter().map(BreachCandidate::from_record).collect();
            b.tile.links = links::breach(p, c.radius_mm, &cands, &b.compact, &open);
        }
        // jump links on the current geometry, as the bake places them (review BP2 S2); before the breach links
        // in the bake's order is irrelevant here: the world keeps them apart
        if c.jump_mm > 0 {
            let jumps = links::jumps(p, (c.jump_mm, c.radius_mm, c.step_mm), &b.compact, &f);
            b.tile.links.splice(0..0, jumps);
        }
        Some(b)
    }
}

impl TileBuilder for Rebuilder {
    fn build(&self, job: &RebuildJob) -> Option<NavTile> {
        let b = self.build_with(job.class.id, &job.cache, &job.states, &job.blockers, &job.breach, &job.open_states)?;
        Some(b.tile)
    }
}

/// Mark the floors under blockers not walkable (after erosion, so the blocker is grown by the class radius).
pub fn carve(p: &ClassParams, class: &AgentClass, ch: &mut Compact, blockers: &[Shape]) {
    if blockers.is_empty() {
        return;
    }
    let grow = class.radius_mm as f64 / 1000.0;
    let height = (p.stand as i64 * p.cell_h_mm as i64) as f64 / 1000.0;
    let (cx0, cy0) = (ch.tx as i64 * p.tile as i64 - p.border as i64, ch.ty as i64 * p.tile as i64 - p.border as i64);
    let cell = p.cell_mm as i64;
    for b in blockers {
        let (z0, z1) = b.z_range();
        let bb = b.plan_bounds(grow);
        for y in 0..ch.n {
            let wy = (p.origin_mm[1] as i64 * 2 + (cy0 + y as i64) * cell * 2 + cell) as f64 / 2000.0;
            if wy < bb[1] || wy > bb[3] {
                continue;
            }
            for x in 0..ch.n {
                let wx = (p.origin_mm[0] as i64 * 2 + (cx0 + x as i64) * cell * 2 + cell) as f64 / 2000.0;
                if wx < bb[0] || wx > bb[2] || !b.contains_xy(wx, wy, grow) {
                    continue;
                }
                for i in ch.col(x, y) {
                    let s = &mut ch.spans[i];
                    let fz = (p.origin_mm[2] as i64 + (ch.origin_z as i64 + s.y as i64) * p.cell_h_mm as i64) as f64
                        / 1000.0;
                    if fz <= z1 && fz + height >= z0 {
                        s.area = AREA_NULL;
                    }
                }
            }
        }
    }
}

/// How a run-time world compares with a fresh bake of the same destruction state ([`compare_world`]).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct WorldDiff {
    /// Navmesh tiles compared (keys in either).
    pub tiles: u32,
    /// Tiles whose polygons, vertices, detail meshes or BV trees differ (absent = empty).
    pub poly_mismatch: Vec<causeway_format::TileKey>,
    /// Tiles whose authored (non-breach) links differ.
    pub link_mismatch: Vec<causeway_format::TileKey>,
    /// Tiles whose breach links differ (the bake recomputes them for the state; a rebuild keeps the baked ones of
    /// intact parts).
    pub breach_mismatch: Vec<causeway_format::TileKey>,
    /// The world's abstract graphs equal the fresh bake's `HPA0`.
    pub hpa_equal: bool,
}

impl WorldDiff {
    /// No polygon or authored-link difference.
    pub fn polygons_identical(&self) -> bool {
        self.poly_mismatch.is_empty() && self.link_mismatch.is_empty()
    }
}

/// Compare every navmesh tile of a world with a fresh bake (the destruction gate of
/// docs/reference/validation-gates.md).
pub fn compare_world(w: &causeway_runtime::World<'_>, fresh: &causeway_format::NavView<'_>) -> WorldDiff {
    use causeway_format::nav::LinkKind;
    use std::collections::BTreeSet;
    let mut keys: BTreeSet<causeway_format::TileKey> = fresh.tiles.iter().map(|r| r.key).collect();
    for c in w.classes().iter() {
        for p in w.polys(causeway_runtime::AgentClassId(c.id)) {
            if let Some(k) = w.tile_of(p) {
                keys.insert(k);
            }
        }
    }
    for r in w.file().tiles.iter() {
        keys.insert(r.key);
    }
    let mut d = WorldDiff { tiles: keys.len() as u32, ..WorldDiff::default() };
    let split = |t: Option<NavTile>| -> (Vec<u8>, Vec<[u8; 32]>, Vec<[u8; 32]>) {
        let Some(mut t) = t.filter(|t| !t.polys.is_empty() || !t.links.is_empty()) else {
            return (Vec::new(), Vec::new(), Vec::new());
        };
        let links = core::mem::take(&mut t.links);
        let enc = |l: &causeway_format::nav::OffMeshLink| {
            let mut v = Vec::new();
            causeway_format::le::Record::push_to(l, &mut v);
            let mut a = [0u8; 32];
            a.copy_from_slice(&v);
            a
        };
        let (mut auth, mut breach) = (Vec::new(), Vec::new());
        for l in &links {
            if LinkKind::from_u8(l.kind) == Some(LinkKind::Breach) { &mut breach } else { &mut auth }.push(enc(l));
        }
        breach.sort_unstable();
        let body = if t.polys.is_empty() { Vec::new() } else { t.encode() };
        (body, auth, breach)
    };
    for k in keys {
        let a = split(w.tile(k).map(|v| v.to_owned_tile()));
        let b = split(fresh.tile(k).map(|v| v.to_owned_tile()));
        if a.0 != b.0 {
            d.poly_mismatch.push(k);
        }
        if a.1 != b.1 {
            d.link_mismatch.push(k);
        }
        if a.2 != b.2 {
            d.breach_mismatch.push(k);
        }
    }
    d.hpa_equal = fresh.hpa.map(|h| h.to_owned_data()).unwrap_or_default() == causeway_runtime::hpa::current(w);
    d
}
