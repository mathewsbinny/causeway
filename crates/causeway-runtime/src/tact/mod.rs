//! The tactical layer at run time (round CW11, docs/explanation/techniques.md 3.10): what the baker stored in `TACT`,
//! read in place, plus the queries nemesis's cover, perch, flank, targeting and support logic asks.
//!
//! - **Line of sight** ([`Tactical::visible`]): exact rays through the part-tagged visibility field
//!   ([`vfield`]) under the world's current part states.
//! - **Cover** ([`Tactical::cover`]): cover points near a place, facing a threat, active under the part states;
//!   tiles rebuilt after destruction get their cover recomputed from the tile cache ([`Tactical::refresh`],
//!   [`cover::extract`], the bake's own function).
//! - **Visibility and exposure**: cluster-pair sets ([`Tactical::cluster_visibility`]; pairs blocked only by a
//!   destroyed part count as visible), exposure per observer point, cluster and position
//!   ([`Tactical::exposure_at`]), and a danger overlay for the planner ([`DangerCost`], CW9's danger term).
//! - **Vantage points** ([`Tactical::vantage_points`]): perches per role (sniper, MG overwatch, AT ambush) with
//!   their scores reweighted by the current front (active objectives, the enemy's lanes).
//! - **Lanes and chokes**: the baked spawn -> objective lanes ([`Tactical::lane`], [`Tactical::lane_open`],
//!   [`LaneCost`] to follow one), new lanes after destruction ([`lanes::lanes`]), and choke points (narrow portals,
//!   doors, ladders, breaches) for queueing and spreading crowds ([`Tactical::chokes`]).
//!
//! Everything is a function of the file and the world's part states; nothing here changes the world.

pub mod cover;
pub mod lanes;
pub mod survey;
pub mod vfield;

use std::collections::{BTreeMap, BTreeSet};

use causeway_format::TileKey;
use causeway_format::common::{AgentClass, NONE_U16};
use causeway_format::le::Records;
use causeway_format::nav::LinkKind;
use causeway_format::tact::{
    COVER_FULL, Choke, Cluster, CoverPoint, Lane, ObsPoint, Perch, SIGHT_LANE, SIGHT_OBJECTIVE, TactView, dyn_entries,
    sight_entries, vis_entries,
};

pub use lanes::{ChokeInfo, LaneOptions, LanePath, chokes, lanes};
pub use vfield::VisField;

use crate::cost::CostModel;
use crate::geom::P3;
use crate::mesh::Geo;
use crate::{AgentClassId, PolyRef, QueryError, Vec3, World, to64};

/// Posture index: standing (eye 1.6 m).
pub const STAND: usize = 0;
/// Posture index: crouched (eye 1.0 m).
pub const CROUCH: usize = 1;
/// Posture index: prone (eye 0.4 m).
pub const PRONE: usize = 2;

/// A cover point as answered by [`Tactical::cover`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cover {
    /// Position on the mesh edge.
    pub pos: Vec3,
    /// Unit direction towards the cover (plan).
    pub dir: [f32; 2],
    /// Cover height above the floor, metres.
    pub height: f32,
    /// `COVER_HALF` / `COVER_FULL`.
    pub kind: u8,
    /// The part whose solid makes the cover's top (`0xFFFF` static): destructible cover is riskier.
    pub part: u16,
    /// Observer clusters that see a body at the cover's posture there.
    pub exposure: u16,
    /// Its tile and index there (stable until the tile is rebuilt).
    pub tile: (i32, i32),
    /// Index within the tile's list.
    pub index: u32,
}

/// A cover request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoverQuery {
    /// Where.
    pub center: Vec3,
    /// Plan radius, metres.
    pub radius: f32,
    /// Height tolerance, metres.
    pub dz: f32,
    /// Keep only cover facing this threat (the cover between the point and it, within 60 degrees).
    pub threat: Option<Vec3>,
    /// Minimum kind (`COVER_HALF` or `COVER_FULL`).
    pub min_kind: u8,
    /// With a threat: also check with an exact ray that the threat's eye (1.6 m) cannot see a body at the cover's
    /// posture height (crouched behind half cover, standing behind full cover).
    pub verify: bool,
}

/// A vantage request.
#[derive(Clone, Debug, PartialEq)]
pub struct VantageQuery {
    /// Only perches within `radius` metres (plan) of this point, if set.
    pub center: Option<Vec3>,
    /// Plan radius, metres.
    pub radius: f32,
    /// `ROLE_SNIPER`, `ROLE_MG`, `ROLE_AT`.
    pub role: u8,
    /// The asking team (lanes of other teams are the enemy's approaches; 0 = every lane).
    pub team: u8,
    /// The front: (objective number, weight per mille), e.g. the current Rush stage's objectives or the contested
    /// flags.
    pub objectives: Vec<(u32, u32)>,
}

/// A scored perch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vantage {
    /// Perch index.
    pub index: u32,
    /// Position.
    pub pos: Vec3,
    /// Score (base 0-1000 plus up to 600 for the front's objectives and 300 for the enemy's lanes).
    pub score: u32,
    /// The part carrying its floor (`0xFFFF` static).
    pub part: u16,
    /// Exposure (crouched).
    pub exposure: u16,
    /// Height advantage, metres.
    pub height: f32,
}

/// A lane as stored.
#[derive(Clone, Debug, PartialEq)]
pub struct LaneRef {
    /// The record.
    pub lane: Lane,
    /// Straight-path points and whether a link starts there.
    pub points: Vec<(Vec3, bool)>,
    /// Parts carrying its floors.
    pub parts: Vec<u32>,
    /// Chokes on it (indices into [`Tactical::chokes`]).
    pub chokes: Vec<u32>,
}

/// The tactical layer of a loaded world.
#[derive(Debug)]
pub struct Tactical<'a> {
    view: TactView<'a>,
    field: VisField<'a>,
    class: AgentClass,
    geo: Geo,
    overrides: BTreeMap<(i32, i32), Vec<CoverPoint>>,
}

fn mm3(p: [i32; 3]) -> P3 {
    [p[0] as f64 / 1000.0, p[1] as f64 / 1000.0, p[2] as f64 / 1000.0]
}

fn v32(p: [i32; 3]) -> Vec3 {
    [p[0] as f32 / 1000.0, p[1] as f32 / 1000.0, p[2] as f32 / 1000.0]
}

impl<'a> Tactical<'a> {
    /// The world's tactical layer (`None` if its file has no `TACT` or the tactical class is missing).
    pub fn load(w: &World<'a>) -> Option<Self> {
        let view = w.file().tact?;
        let class = w.classes().iter().find(|c| c.id == view.params.class && c.layer == view.params.layer)?;
        Some(Self {
            view,
            field: VisField::new(view.params, view.blocks),
            class,
            geo: Geo::of(&class),
            overrides: BTreeMap::new(),
        })
    }

    /// The stored records.
    pub fn view(&self) -> &TactView<'a> {
        &self.view
    }

    /// The visibility field.
    pub fn field(&self) -> &VisField<'a> {
        &self.field
    }

    /// The tactical class.
    pub fn class(&self) -> AgentClassId {
        AgentClassId(self.class.id)
    }

    /// Exact line of sight from `from` to `to` (eye points, metres) under the world's part states.
    pub fn visible(&self, w: &World<'_>, from: Vec3, to: Vec3) -> bool {
        let st = w.part_states();
        let state_of = |p: u16| st.get(p as usize).copied().unwrap_or(0);
        self.field.visible(to64(from), to64(to), &state_of)
    }

    fn tile_at(&self, x: f64, y: f64) -> (i32, i32) {
        self.geo.tile_of(x, y)
    }

    /// The observer point nearest to `p` (3-D, height weighted x4) within 8 m in plan and 3 m in height, searched
    /// in the tile under `p` and its neighbours.
    pub fn nearest_point(&self, p: Vec3) -> Option<u32> {
        let q = to64(p);
        let (tx, ty) = self.tile_at(q[0], q[1]);
        let mut best: Option<(f64, u32)> = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let Some(ti) = self.view.tile_index(tx + dx, ty + dy) else { continue };
                let t = self.view.tiles.get(ti)?;
                for i in t.point_first..t.point_first + t.point_count {
                    let Some(o) = self.view.points.get(i as usize) else { continue };
                    let c = mm3(o.pos);
                    let (ex, ey, ez) = (c[0] - q[0], c[1] - q[1], c[2] - q[2]);
                    if ex * ex + ey * ey > 64.0 || ez.abs() > 3.0 {
                        continue;
                    }
                    let d = ex * ex + ey * ey + 16.0 * ez * ez;
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, i));
                    }
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The observer point at an index.
    pub fn point(&self, i: u32) -> Option<ObsPoint> {
        self.view.points.get(i as usize)
    }

    /// The cluster at an index.
    pub fn cluster(&self, i: u32) -> Option<Cluster> {
        self.view.clusters.get(i as usize)
    }

    /// The cluster of the observer point nearest to `p`.
    pub fn cluster_at(&self, p: Vec3) -> Option<u32> {
        self.nearest_point(p).and_then(|i| self.point(i)).map(|o| o.cluster)
    }

    /// Exposure at a position: the nearest observer point's count of observer clusters that see a body there at
    /// `posture` ([`STAND`], [`CROUCH`], [`PRONE`]).
    pub fn exposure_at(&self, p: Vec3, posture: usize) -> Option<u16> {
        self.nearest_point(p).and_then(|i| self.point(i)).map(|o| o.exposure[posture.min(2)])
    }

    /// The largest exposure per posture (to normalise).
    pub fn exposure_max(&self) -> [u16; 3] {
        self.view.params.exposure_max
    }

    /// The clusters that see cluster `a` (and that it sees), with the posture mask, under the world's part
    /// states: the baked visible pairs plus the pairs blocked only by a part that is no longer intact. Sorted.
    pub fn cluster_visibility(&self, w: &World<'_>, a: u32, out: &mut Vec<(u32, u8)>) {
        out.clear();
        let Some(c) = self.cluster(a) else { return };
        let vis = &self.view.vis[c.vis_off as usize..(c.vis_off + c.vis_len) as usize];
        out.extend(vis_entries(vis));
        let d = &self.view.dyn_vis[c.dyn_off as usize..(c.dyn_off + c.dyn_len) as usize];
        let mut extra: Vec<(u32, u8)> =
            dyn_entries(d).filter(|&(_, _, p)| w.part_state(p) != 0).map(|(t, m, _)| (t, m)).collect();
        if !extra.is_empty() {
            out.append(&mut extra);
            out.sort_unstable();
            let mut merged: Vec<(u32, u8)> = Vec::with_capacity(out.len());
            for &(t, m) in out.iter() {
                match merged.last_mut() {
                    Some(l) if l.0 == t => l.1 |= m,
                    _ => merged.push((t, m)),
                }
            }
            *out = merged;
        }
    }

    /// The posture mask with which clusters `a` and `b` see each other (0: not at all).
    pub fn sees(&self, w: &World<'_>, a: u32, b: u32) -> u8 {
        let mut v = Vec::new();
        self.cluster_visibility(w, a, &mut v);
        v.binary_search_by_key(&b, |e| e.0).map_or(0, |i| v[i].1)
    }

    fn tile_covers(&self, t: (i32, i32)) -> Vec<CoverPoint> {
        if let Some(o) = self.overrides.get(&t) {
            return o.clone();
        }
        let Some(ti) = self.view.tile_index(t.0, t.1) else { return Vec::new() };
        let Some(r) = self.view.tiles.get(ti) else { return Vec::new() };
        (r.cover_first..r.cover_first + r.cover_count).filter_map(|i| self.view.covers.get(i as usize)).collect()
    }

    /// Cover points near a place (see [`CoverQuery`]), nearest first (ties by tile and index). Points whose
    /// providing part changed state are left out; rebuilt tiles answer their recomputed points.
    pub fn cover(&self, w: &World<'_>, q: &CoverQuery, out: &mut Vec<Cover>) {
        out.clear();
        let c = to64(q.center);
        let r = q.radius as f64;
        let (t0, t1) = (self.tile_at(c[0] - r, c[1] - r), self.tile_at(c[0] + r, c[1] + r));
        let mut found: Vec<(u64, Cover)> = Vec::new();
        for ty in t0.1..=t1.1 {
            for tx in t0.0..=t1.0 {
                let rebuilt = self.overrides.contains_key(&(tx, ty));
                for (i, cp) in self.tile_covers((tx, ty)).iter().enumerate() {
                    if cp.kind < q.min_kind {
                        continue;
                    }
                    if !rebuilt && cp.part != NONE_U16 && w.part_state(cp.part as u32) != cp.state {
                        continue;
                    }
                    let p = mm3(cp.pos);
                    let (dx, dy, dz) = (p[0] - c[0], p[1] - c[1], p[2] - c[2]);
                    let d2 = dx * dx + dy * dy;
                    if d2 > r * r || dz.abs() > q.dz as f64 {
                        continue;
                    }
                    let dir = [cp.dir[0] as f64 / 30000.0, cp.dir[1] as f64 / 30000.0];
                    if let Some(th) = q.threat {
                        let th = to64(th);
                        let (ux, uy) = (th[0] - p[0], th[1] - p[1]);
                        let l = (ux * ux + uy * uy).sqrt();
                        if l < 1e-6 || (dir[0] * ux + dir[1] * uy) < 0.5 * l {
                            continue;
                        }
                        if q.verify {
                            let body = if cp.kind == COVER_FULL { 1.6 } else { 1.0 };
                            let eye = [th[0] as f32, th[1] as f32, th[2] as f32 + 1.6];
                            let at = [p[0] as f32, p[1] as f32, (p[2] + body) as f32];
                            if self.visible(w, eye, at) {
                                continue;
                            }
                        }
                    }
                    found.push((
                        (d2 * 1e6) as u64,
                        Cover {
                            pos: v32(cp.pos),
                            dir: [dir[0] as f32, dir[1] as f32],
                            height: cp.height_cm as f32 / 100.0,
                            kind: cp.kind,
                            part: cp.part,
                            exposure: cp.exposure,
                            tile: (tx, ty),
                            index: i as u32,
                        },
                    ));
                }
            }
        }
        found.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.tile.cmp(&b.1.tile)).then(a.1.index.cmp(&b.1.index)));
        out.extend(found.into_iter().map(|f| f.1));
    }

    /// Recompute the cover of rebuilt tiles of the tactical class (pass [`crate::RebuildReport::rebuilt`] after
    /// [`World::rebuild`]): the bake's [`cover::extract`] on the new navmesh tile and the cached spans under the
    /// current part states; cluster and exposure from the nearest observer point. Tiles without a cache record
    /// cannot change and are skipped. Returns the tiles whose cover was recomputed.
    pub fn refresh(&mut self, w: &World<'_>, tiles: &[TileKey]) -> Vec<(i32, i32)> {
        let mut done = Vec::new();
        for k in tiles {
            if k.layer != self.class.layer {
                continue;
            }
            let Some(Ok(cache)) = w.file().cache_tile(*k) else { continue };
            let mut pts = match w.tile(*k) {
                Some(t) => cover::extract(&self.class, &t, &cache, w.part_states()),
                None => Vec::new(),
            };
            for cp in &mut pts {
                if let Some(o) = self.nearest_point(v32(cp.pos)).and_then(|i| self.point(i)) {
                    cp.cluster = o.cluster;
                    cp.exposure = o.exposure[if cp.kind == COVER_FULL { STAND } else { CROUCH }];
                }
            }
            self.overrides.insert((k.tx, k.ty), pts);
            done.push((k.tx, k.ty));
        }
        done
    }

    /// The perches.
    pub fn perches(&self) -> Records<'a, Perch> {
        self.view.perches
    }

    /// Whether a perch can still be used: its floor's part is intact and, if its tile was rebuilt, the mesh is
    /// still under it.
    pub fn perch_valid(&self, w: &World<'_>, i: u32) -> bool {
        let Some(p) = self.view.perches.get(i as usize) else { return false };
        if p.part != NONE_U16 && w.part_state(p.part as u32) != 0 {
            return false;
        }
        let pos = v32(p.pos);
        let (tx, ty) = self.tile_at(pos[0] as f64, pos[1] as f64);
        let key = TileKey { layer: self.class.layer, tx, ty };
        if w.tile_revision(key).unwrap_or(0) == 0 {
            return true;
        }
        w.nearest_in(AgentClassId(self.class.id), pos, [0.6, 0.6, 0.6]).is_ok()
    }

    /// Perches for a role, best first (score, then index): see [`VantageQuery`]. Invalid perches
    /// ([`Self::perch_valid`]) are left out.
    pub fn vantage_points(&self, w: &World<'_>, q: &VantageQuery, out: &mut Vec<Vantage>) {
        out.clear();
        let role = q.role as usize;
        if role >= 3 {
            return;
        }
        let weights: BTreeMap<u32, u32> = q.objectives.iter().copied().collect();
        for (i, p) in self.view.perches.iter().enumerate() {
            if p.roles & (1 << role) == 0 {
                continue;
            }
            let pos = v32(p.pos);
            if let Some(c) = q.center {
                let (dx, dy) = (pos[0] - c[0], pos[1] - c[1]);
                if dx * dx + dy * dy > q.radius * q.radius {
                    continue;
                }
            }
            if !self.perch_valid(w, i as u32) {
                continue;
            }
            let d = &self.view.sights[p.sight_off as usize..(p.sight_off + p.sight_len) as usize];
            let (mut obj, mut lane) = (0u32, 0u32);
            for (r, kind, idx, val) in sight_entries(d) {
                if r as usize != role {
                    continue;
                }
                if kind == SIGHT_OBJECTIVE {
                    if let Some(&wgt) = weights.get(&idx) {
                        obj = obj.max(wgt.min(1000) * val.min(1000) / 1000);
                    }
                } else if kind == SIGHT_LANE
                    && let Some(l) = self.view.lanes.get(idx as usize)
                    && (q.team == 0 || l.team != q.team)
                {
                    lane = lane.max(val.min(1000));
                }
            }
            let score = p.base[role] as u32 + obj * 600 / 1000 + lane * 300 / 1000;
            out.push(Vantage {
                index: i as u32,
                pos,
                score,
                part: p.part,
                exposure: p.exposure,
                height: p.hadv_dm as f32 / 10.0,
            });
        }
        out.sort_by(|a, b| b.score.cmp(&a.score).then(a.index.cmp(&b.index)));
    }

    /// Number of lanes.
    pub fn lane_count(&self) -> usize {
        self.view.lanes.len()
    }

    /// Lane `i` with its points, parts and chokes.
    pub fn lane(&self, i: u32) -> Option<LaneRef> {
        let lane = self.view.lanes.get(i as usize)?;
        let points = (lane.point_first..lane.point_first + lane.point_count)
            .filter_map(|k| self.view.lane_points.get(k as usize))
            .map(|p| (v32(p.pos), p.flags & 1 != 0))
            .collect();
        let refs: Vec<u32> = (lane.ref_first..lane.ref_first + lane.part_count as u32 + lane.choke_count as u32)
            .filter_map(|k| self.view.lane_refs.get(k as usize))
            .collect();
        let np = (lane.part_count as usize).min(refs.len());
        Some(LaneRef { lane, points, parts: refs[..np].to_vec(), chokes: refs[np..].to_vec() })
    }

    /// The lanes of one class from a spawn group to an objective (seed ids), in rank order.
    pub fn lanes_for(&self, class: AgentClassId, spawn: u32, objective: u32) -> Vec<u32> {
        let mut v: Vec<(u8, u32)> = self
            .view
            .lanes
            .iter()
            .enumerate()
            .filter(|(_, l)| l.class == class.0 && l.spawn == spawn && l.objective == objective)
            .map(|(i, l)| (l.rank, i as u32))
            .collect();
        v.sort_unstable();
        v.into_iter().map(|x| x.1).collect()
    }

    /// Whether a lane is still open: every part carrying its floors is intact. (A lane through a destroyed floor
    /// is closed; new routes opened by destruction come from [`lanes::lanes`] on the rebuilt world.)
    pub fn lane_open(&self, w: &World<'_>, i: u32) -> bool {
        self.lane(i).is_some_and(|l| l.parts.iter().all(|&p| w.part_state(p) == 0))
    }

    /// The chokes.
    pub fn chokes(&self) -> Records<'a, Choke> {
        self.view.chokes
    }

    /// Chokes within `radius` metres (plan) of a point, nearest first.
    pub fn chokes_near(&self, p: Vec3, radius: f32) -> Vec<u32> {
        let mut v: Vec<(u64, u32)> = self
            .view
            .chokes
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let q = v32(c.pos);
                let (dx, dy) = ((q[0] - p[0]) as f64, (q[1] - p[1]) as f64);
                let d2 = dx * dx + dy * dy;
                (d2 <= (radius as f64) * (radius as f64)).then_some(((d2 * 1e6) as u64, i as u32))
            })
            .collect();
        v.sort_unstable();
        v.into_iter().map(|x| x.1).collect()
    }
}

/// A cost overlay that makes exposed ground dearer (CW9's danger term): each polygon's factor is the base model's
/// times `1 + weight x exposure / max exposure` at the polygon's centre (the nearest observer point's exposure at
/// one posture). Built for one class; other classes get the base model's costs. Polygons swapped in later get no
/// extra cost until [`DangerCost::refresh`].
#[derive(Clone, Debug)]
pub struct DangerCost<C: CostModel> {
    base: C,
    class: u16,
    weight_pm: u32,
    posture: usize,
    extra: Vec<u16>,
}

impl<C: CostModel> DangerCost<C> {
    /// The overlay for `class` over `base`: `weight_pm` per mille extra at the most exposed ground.
    pub fn new(
        t: &Tactical<'_>,
        w: &World<'_>,
        class: AgentClassId,
        base: C,
        weight_pm: u32,
        posture: usize,
    ) -> Result<Self, QueryError> {
        let ci = w.class_index(class)?;
        let mut d = Self { base, class: ci as u16, weight_pm, posture: posture.min(2), extra: Vec::new() };
        d.refresh(t, w);
        Ok(d)
    }

    /// Compute the extra cost of polygons added since (after rebuilds); retired ids keep theirs.
    pub fn refresh(&mut self, t: &Tactical<'_>, w: &World<'_>) {
        let n = w.meshes[self.class as usize].poly_total as usize;
        let max = t.exposure_max()[self.posture].max(1) as u64;
        while self.extra.len() < n {
            let id = self.extra.len() as u32;
            let e = w
                .poly_center(PolyRef { class: self.class, id })
                .and_then(|c| t.exposure_at(c, self.posture))
                .map_or(0, |x| (self.weight_pm as u64 * x as u64 / max).min(u16::MAX as u64) as u16);
            self.extra.push(e);
        }
    }

    /// The extra factor (per mille) of a polygon.
    pub fn extra(&self, p: PolyRef) -> u32 {
        if p.class != self.class {
            return 0;
        }
        self.extra.get(p.id as usize).copied().unwrap_or(0) as u32
    }
}

impl<C: CostModel> CostModel for DangerCost<C> {
    fn poly(&self, area: u8, flags: u16, part: u16) -> Option<u32> {
        self.base.poly(area, flags, part)
    }
    fn link(&self, kind: LinkKind, reference: u32, len_mm: u64) -> Option<u64> {
        self.base.link(kind, reference, len_mm)
    }
    fn min_factor(&self) -> u32 {
        self.base.min_factor()
    }
    fn poly_at(&self, poly: PolyRef, area: u8, flags: u16, part: u16) -> Option<u32> {
        let f = self.base.poly_at(poly, area, flags, part)?;
        Some(f + (f as u64 * self.extra(poly) as u64 / 1000).min(u32::MAX as u64 / 2) as u32)
    }
}

/// A cost overlay that keeps a search on one lane: polygons of `class` outside the tiles the lane passes cost
/// `off_lane_pm` per mille of the base model's factor.
#[derive(Clone, Debug)]
pub struct LaneCost<C: CostModel> {
    base: C,
    class: u16,
    off_lane_pm: u32,
    inside: Vec<bool>,
}

impl<C: CostModel> LaneCost<C> {
    /// The overlay for following `lane` with `class`.
    pub fn new(
        w: &World<'_>,
        lane: &LaneRef,
        class: AgentClassId,
        base: C,
        off_lane_pm: u32,
    ) -> Result<Self, QueryError> {
        let ci = w.class_index(class)?;
        let m = &w.meshes[ci];
        let mut tiles: BTreeSet<(i32, i32)> = BTreeSet::new();
        for wnd in lane.points.windows(2) {
            let (a, b) = (to64(wnd[0].0), to64(wnd[1].0));
            let l = crate::geom::dist(a, b);
            let n = (l / 5.0).ceil().max(1.0) as usize;
            for k in 0..=n {
                let p = crate::geom::lerp(a, b, k as f64 / n as f64);
                tiles.insert(m.geo.tile_of(p[0], p[1]));
            }
        }
        if let Some(p) = lane.points.first() {
            let p = to64(p.0);
            tiles.insert(m.geo.tile_of(p[0], p[1]));
        }
        let mut inside = vec![false; m.poly_total as usize];
        for s in m.slots.iter().filter(|s| s.live) {
            if tiles.contains(&(s.key.tx, s.key.ty)) {
                for id in s.poly_base..s.poly_base + s.poly_count {
                    inside[id as usize] = true;
                }
            }
        }
        Ok(Self { base, class: ci as u16, off_lane_pm, inside })
    }
}

impl<C: CostModel> CostModel for LaneCost<C> {
    fn poly(&self, area: u8, flags: u16, part: u16) -> Option<u32> {
        self.base.poly(area, flags, part)
    }
    fn link(&self, kind: LinkKind, reference: u32, len_mm: u64) -> Option<u64> {
        self.base.link(kind, reference, len_mm)
    }
    fn min_factor(&self) -> u32 {
        self.base.min_factor()
    }
    fn poly_at(&self, poly: PolyRef, area: u8, flags: u16, part: u16) -> Option<u32> {
        let f = self.base.poly_at(poly, area, flags, part)?;
        if poly.class == self.class && !self.inside.get(poly.id as usize).copied().unwrap_or(true) {
            Some((f as u64 * self.off_lane_pm as u64 / 1000).clamp(1, u32::MAX as u64) as u32)
        } else {
            Some(f)
        }
    }
}
