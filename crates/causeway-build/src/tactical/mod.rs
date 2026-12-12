//! The tactical bake (round CW11, docs/explanation/techniques.md 3.10.2): the `TACT` chunk from the finished world.
//!
//! 1. **Observer points** on the tactical class's mesh ([`causeway_runtime::tact::survey::tile_samples`]: a 6 x 6
//!    grid per tile on every floor, plus the centroids of raised polygons the grid misses), grouped into
//!    **clusters**: one per floor (height gaps over 2 m) of each quarter tile (12.8 m), represented by the point
//!    nearest the floor's mean.
//! 2. **Visibility sweeps** ([`sweep`]) from every cluster's representative, at the three eye heights, to every
//!    representative within 300 m and every observer point within 150 m through the part-tagged visibility field
//!    ([`field`]): pair visibility per posture (both directions must see), the pairs blocked only by one
//!    destructible part, and per observer point the number of clusters that see a body there (exposure).
//! 3. **Cover points** come from the caller (extracted per tile during the bake with the run time's own
//!    [`causeway_runtime::tact::cover::extract`]); here they get their cluster and exposure.
//! 4. **Lanes** for every ground class, spawn group (per team, within 60 m) and objective
//!    ([`causeway_runtime::tact::lanes`]), and **chokes** of the tactical class with the lanes through them.
//! 5. **Perches**: points 2.5 m or more above the ground around them, swept at the crouched eye; per role the
//!    clusters seen in the role's range band, and the base score of docs/explanation/techniques.md 3.10.1 (height,
//! cover, exposure, escape    routes, sightlines).
//!
//! Deterministic: integer counts, fixed orders, `f64` with `+ - * /` and `sqrt` only; the parallel map returns
//! results in input order.

pub mod field;
pub mod sweep;

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use causeway_format::common::{AgentClass, Domain, NONE_U16};
use causeway_format::nav::{CacheTile, NavTile, NavTileView};
use causeway_format::scene::{SceneView, SeedKind};
use causeway_format::tact::{
    CHOKE_PORTAL, CLUSTER_LANE, CLUSTER_OBJECTIVE, CLUSTER_ROAD, COVER_FULL, Choke, Cluster, CoverPoint, Lane,
    LanePoint, ObsPoint, Perch, ROLE_AT, ROLE_MG, ROLE_SNIPER, SIGHT_LANE, SIGHT_OBJECTIVE, TactData, TactParams,
    TactTile, block_record, put_uv,
};
use causeway_runtime::mesh::Geo;
use causeway_runtime::query::NodePool;
use causeway_runtime::tact::{LaneOptions, LanePath, cover, lanes as rlanes, survey};
use causeway_runtime::{AgentClassId, PolyRef, QueryError, World};

use crate::bake::{ground_groups, par_map};
use field::{BLOCK, Field, SUB};
use sweep::{Block, Hit, Sweeper, Target};

/// Visibility range, metres.
pub const RANGE_M: f64 = 300.0;
/// Exposure range, metres: observer clusters within it count towards a point's exposure (a body is rarely
/// engaged from further; the pair sets reach [`RANGE_M`]).
pub const EXPOSURE_RANGE_M: f64 = 150.0;
/// Observer grid samples per tile side.
pub const SAMPLE_DIV: u32 = 6;
/// Eye heights (standing, crouched, prone), metres.
pub const EYES: [f64; 3] = [1.6, 1.0, 0.4];
/// Clusters per tile side.
pub const CLUSTER_DIV: u32 = 2;
/// The sweep's square ring radius (8 x this rays).
pub const RING: i64 = 32;
/// A height gap over this splits floors, metres.
const FLOOR_GAP: f64 = 2.0;
/// Least height advantage of a perch, metres.
const PERCH_MIN_HADV: f64 = 2.5;
/// Perches kept at most.
const PERCH_MAX: usize = 3000;
/// Ground reference radius, metres.
const GROUND_R: f64 = 40.0;
/// Spawns within this of a group's first spawn join it, metres.
const SPAWN_GROUP_M: f64 = 60.0;
/// Clusters within this of an objective belong to it, metres (plan; 10 m in height).
const OBJECTIVE_R: f64 = 30.0;
/// Widest choke portal, metres of free width.
const CHOKE_MAX_W: f64 = 4.0;
/// Range bands per role (sniper, MG overwatch, AT ambush), metres.
const BANDS: [(f64, f64); 3] = [(100.0, 300.0), (20.0, 120.0), (15.0, 150.0)];
/// Least clusters seen in the band per role.
const ROLE_MIN_AREA: [u32; 3] = [3, 3, 2];
/// Least height advantage of a sniper perch, metres.
const SNIPER_MIN_HADV: f64 = 4.0;
/// The exact final stretch for observer-point targets (exposure), metres: the wall a point stands behind is
/// within it (the class radius plus the wall).
const POINT_EXACT: f64 = 1.5;
/// Sweeps per worker per parallel batch.
const BATCH: usize = 64;

/// What the tactical bake produced (counts; deterministic).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TactReport {
    /// Cover points.
    pub covers: u64,
    /// Observer points.
    pub points: u64,
    /// Clusters.
    pub clusters: u64,
    /// Visible cluster pairs (both orders).
    pub vis_pairs: u64,
    /// Pairs blocked only by one part (both orders).
    pub dyn_pairs: u64,
    /// Perches with a role.
    pub perches: u64,
    /// Lanes (all classes).
    pub lanes: u64,
    /// Chokes.
    pub chokes: u64,
    /// Visibility-field blocks.
    pub blocks: u64,
    /// Visibility-field intervals.
    pub field_ivals: u64,
    /// Encoded `TACT` bytes.
    pub bytes: u64,
}

impl TactReport {
    /// One line, `key=value` pairs.
    pub fn line(&self) -> String {
        format!(
            "covers={} points={} clusters={} vis_pairs={} dyn_pairs={} perches={} lanes={} chokes={} blocks={} \
             field_ivals={} bytes={}",
            self.covers,
            self.points,
            self.clusters,
            self.vis_pairs,
            self.dyn_pairs,
            self.perches,
            self.lanes,
            self.chokes,
            self.blocks,
            self.field_ivals,
            self.bytes
        )
    }
}

/// Wall-clock milliseconds of the tactical bake's phases (benchmarks only): observer points and clusters,
/// visibility sweeps, pairs and cover, lanes and chokes, perches.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Phases {
    /// Per phase.
    pub ms: [f64; 5],
}

/// The tactical class of a scene: the finest foot class that leads its rasterisation group (its fine cache tiles
/// are the visibility field's source).
pub fn tactical_class(classes: &[AgentClass]) -> Option<AgentClass> {
    ground_groups(classes).into_iter().map(|(l, _)| l).find(|l| Domain::from_u8(l.domain) == Some(Domain::Foot))
}

/// The cover points of one finished navmesh tile of the tactical class, from its fine cache tile.
pub fn tile_covers(class: &AgentClass, tile: &NavTile, cache: &CacheTile, states: &[u8]) -> Vec<CoverPoint> {
    let bytes = tile.encode();
    match NavTileView::parse(&bytes) {
        Ok(v) => cover::extract(class, &v, cache, states),
        Err(_) => Vec::new(),
    }
}

/// The tactical bake's inputs besides the world.
#[derive(Clone, Copy, Debug)]
pub struct Input<'a> {
    /// The tactical class.
    pub class: AgentClass,
    /// The visibility field.
    pub field: &'a Field,
    /// Cover points per tile (tx, ty) of the tactical class.
    pub covers: &'a BTreeMap<(i32, i32), Vec<CoverPoint>>,
    /// Part states of the bake.
    pub states: &'a [u8],
    /// Worker threads.
    pub threads: usize,
}

type P3 = [f64; 3];

fn mm(p: P3) -> [i32; 3] {
    [(p[0] * 1000.0).round() as i32, (p[1] * 1000.0).round() as i32, (p[2] * 1000.0).round() as i32]
}

fn m3(p: [i32; 3]) -> P3 {
    [p[0] as f64 / 1000.0, p[1] as f64 / 1000.0, p[2] as f64 / 1000.0]
}

fn d2xy(a: P3, b: P3) -> f64 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    dx * dx + dy * dy
}

/// Points and clusters with their tile ranges.
struct Layout {
    tiles: Vec<(i32, i32)>,
    index: BTreeMap<(i32, i32), usize>,
    /// Per tile: (point first, count, cluster first, count).
    ranges: Vec<(u32, u32, u32, u32)>,
    points: Vec<ObsPoint>,
    pt_pos: Vec<P3>,
    pt_part: Vec<u16>,
    clusters: Vec<Cluster>,
    cl_pos: Vec<P3>,
    cl_rep: Vec<u32>,
}

impl Layout {
    /// The tiles within `r` metres (plan) of `c`, in (ty, tx) order.
    fn tiles_near(&self, geo: &Geo, c: P3, r: f64) -> Vec<usize> {
        let (t0, t1) = (geo.tile_of(c[0] - r, c[1] - r), geo.tile_of(c[0] + r, c[1] + r));
        let mut v = Vec::new();
        for ty in t0.1..=t1.1 {
            for tx in t0.0..=t1.0 {
                if let Some(&i) = self.index.get(&(tx, ty)) {
                    v.push(i);
                }
            }
        }
        v
    }

    /// The run time's nearest observer point ([`causeway_runtime::tact::Tactical::nearest_point`]), computed the same
    /// way from the same millimetre positions.
    fn nearest_point(&self, geo: &Geo, p: [f32; 3]) -> Option<u32> {
        let q = [p[0] as f64, p[1] as f64, p[2] as f64];
        let (tx, ty) = geo.tile_of(q[0], q[1]);
        let mut best: Option<(f64, u32)> = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let Some(&ti) = self.index.get(&(tx + dx, ty + dy)) else { continue };
                let (first, count, _, _) = self.ranges[ti];
                for i in first..first + count {
                    let c = m3(self.points[i as usize].pos);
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
}

fn v32(p: [i32; 3]) -> [f32; 3] {
    [p[0] as f32 / 1000.0, p[1] as f32 / 1000.0, p[2] as f32 / 1000.0]
}

fn layout(w: &World<'_>, class: &AgentClass, threads: usize) -> Result<Layout, QueryError> {
    let cid = AgentClassId(class.id);
    let geo = Geo::of(class);
    let tiles = survey::tiles(w, cid)?;
    let samples = par_map(&tiles, threads, |&(tx, ty)| survey::tile_samples(w, cid, tx, ty, SAMPLE_DIV));
    let mut l = Layout {
        tiles: tiles.clone(),
        index: tiles.iter().enumerate().map(|(i, &t)| (t, i)).collect(),
        ranges: Vec::with_capacity(tiles.len()),
        points: Vec::new(),
        pt_pos: Vec::new(),
        pt_part: Vec::new(),
        clusters: Vec::new(),
        cl_pos: Vec::new(),
        cl_rep: Vec::new(),
    };
    let part = geo.tile_m() / CLUSTER_DIV as f64;
    for (ti, (&(tx, ty), s)) in tiles.iter().zip(samples).enumerate() {
        let s = s?;
        let o = geo.world(tx, ty, 0, [0, 0, 0]);
        let (p0, c0) = (l.points.len() as u32, l.clusters.len() as u32);
        let div = CLUSTER_DIV as i64;
        let mut quads: Vec<Vec<usize>> = vec![Vec::new(); (div * div) as usize];
        for (i, smp) in s.iter().enumerate() {
            let qx = (((smp.pos[0] - o[0]) / part).floor() as i64).clamp(0, div - 1);
            let qy = (((smp.pos[1] - o[1]) / part).floor() as i64).clamp(0, div - 1);
            quads[(qy * div + qx) as usize].push(i);
        }
        for q in quads {
            let mut q: Vec<(i32, usize)> = q.into_iter().map(|i| (mm(s[i].pos)[2], i)).collect();
            q.sort_unstable();
            let mut floor = 0u8;
            let mut k = 0;
            while k < q.len() {
                let mut e = k + 1;
                while e < q.len() && (q[e].0 - q[e - 1].0) as f64 <= FLOOR_GAP * 1000.0 {
                    e += 1;
                }
                let first = l.points.len() as u32;
                let ci = l.clusters.len() as u32;
                let mut members: Vec<usize> = q[k..e].iter().map(|x| x.1).collect();
                members.sort_unstable();
                for &i in &members {
                    let smp = &s[i];
                    let pos = mm(smp.pos);
                    l.points.push(ObsPoint {
                        pos,
                        cluster: ci,
                        kind: smp.kind,
                        posture: smp.posture,
                        ..ObsPoint::default()
                    });
                    l.pt_pos.push(m3(pos));
                    l.pt_part.push(smp.part);
                }
                let n = members.len() as f64;
                let pts = &l.pt_pos[first as usize..];
                let mean = [
                    pts.iter().map(|p| p[0]).sum::<f64>() / n,
                    pts.iter().map(|p| p[1]).sum::<f64>() / n,
                    pts.iter().map(|p| p[2]).sum::<f64>() / n,
                ];
                let mut rep = 0usize;
                let mut best = f64::INFINITY;
                for (j, p) in pts.iter().enumerate() {
                    let d = d2xy(*p, mean) + (p[2] - mean[2]) * (p[2] - mean[2]);
                    if d < best {
                        best = d;
                        rep = j;
                    }
                }
                let rp = l.points[first as usize + rep].pos;
                l.clusters.push(Cluster {
                    pos: rp,
                    tile: ti as u32,
                    point_first: first,
                    point_count: members.len().min(u16::MAX as usize) as u16,
                    floor,
                    ..Cluster::default()
                });
                l.cl_pos.push(m3(rp));
                l.cl_rep.push(first + rep as u32);
                floor = floor.saturating_add(1);
                k = e;
            }
        }
        l.ranges.push((p0, l.points.len() as u32 - p0, c0, l.clusters.len() as u32 - c0));
    }
    Ok(l)
}

thread_local! {
    static SWEEPER: RefCell<Sweeper> = RefCell::new(Sweeper::default());
    static POOL: RefCell<NodePool> = RefCell::new(NodePool::default());
}

/// One cluster's sweep: (cluster targets: id, clear mask, part mask, part), (points seen: id, mask).
type ClusterSweep = (Vec<(u32, u8, u8, u16)>, Vec<(u32, u8)>);

fn split_hit(h: &Hit) -> (u8, u8, u16) {
    let (mut clear, mut pm, mut part) = (0u8, 0u8, NONE_U16);
    for (k, b) in h.iter().enumerate() {
        match *b {
            Block::Clear => clear |= 1 << k,
            Block::Part(p) if part == NONE_U16 || part == p => {
                part = p;
                pm |= 1 << k;
            }
            _ => {}
        }
    }
    (clear, pm, part)
}

fn sweep_cluster(l: &Layout, geo: &Geo, inp: &Input<'_>, a: u32) -> ClusterSweep {
    let o = l.cl_pos[a as usize];
    let eye = [o[2] + EYES[0], o[2] + EYES[1], o[2] + EYES[2]];
    let r2 = RANGE_M * RANGE_M;
    let near = l.tiles_near(geo, o, RANGE_M);
    let mut targets: Vec<Target> = Vec::new();
    let mut ids: Vec<u32> = Vec::new();
    for &ti in &near {
        let (_, _, c0, cn) = l.ranges[ti];
        for b in c0..c0 + cn {
            if b != a && d2xy(l.cl_pos[b as usize], o) <= r2 {
                targets.push(Target { pos: l.cl_pos[b as usize], heights: EYES, eyes: [0, 1, 2], exact: sweep::EXACT });
                ids.push(b);
            }
        }
    }
    let nc = targets.len();
    let e2 = EXPOSURE_RANGE_M * EXPOSURE_RANGE_M;
    for ti in l.tiles_near(geo, o, EXPOSURE_RANGE_M) {
        let (p0, pn, _, _) = l.ranges[ti];
        for p in p0..p0 + pn {
            if d2xy(l.pt_pos[p as usize], o) <= e2 {
                targets.push(Target { pos: l.pt_pos[p as usize], heights: EYES, eyes: [0, 0, 0], exact: POINT_EXACT });
                ids.push(p);
            }
        }
    }
    let mut hits = Vec::new();
    SWEEPER.with(|s| s.borrow_mut().sweep(inp.field, o, eye, &targets, RING, inp.states, &mut hits));
    let mut cl = Vec::with_capacity(nc);
    for k in 0..nc {
        let (c, pm, part) = split_hit(&hits[k]);
        if c | pm != 0 {
            cl.push((ids[k], c, pm, part));
        }
    }
    let mut pts = Vec::new();
    for k in nc..targets.len() {
        let (c, _, _) = split_hit(&hits[k]);
        if c != 0 {
            pts.push((ids[k], c));
        }
    }
    (cl, pts)
}

/// Spawn groups: (team, first seed id, position), in seed order.
fn spawn_groups(s: &SceneView<'_>, kind: SeedKind) -> Vec<(u8, u32, P3)> {
    let mut g: Vec<(u8, u32, P3)> = Vec::new();
    for sd in s.seeds.iter().filter(|x| x.kind == kind as u8) {
        let p = [sd.pos[0] as f64, sd.pos[1] as f64, sd.pos[2] as f64];
        if !g.iter().any(|&(t, _, q)| t == sd.team && d2xy(p, q) <= SPAWN_GROUP_M * SPAWN_GROUP_M) {
            g.push((sd.team, sd.id, p));
        }
    }
    g
}

fn bits3(m: u8) -> [bool; 3] {
    [m & 1 != 0, m & 2 != 0, m & 4 != 0]
}

/// Bake the tactical layer of a world.
pub fn bake(w: &World<'_>, s: &SceneView<'_>, inp: &Input<'_>) -> Result<(TactData, TactReport, Phases), QueryError> {
    let mut ph = Phases::default();
    let mut clock = std::time::Instant::now();
    let mut lap = |k: usize, ph: &mut Phases| {
        ph.ms[k] += clock.elapsed().as_secs_f64() * 1000.0;
        clock = std::time::Instant::now();
    };
    let class = inp.class;
    let cid = AgentClassId(class.id);
    let geo = Geo::of(&class);
    let th = inp.threads;
    let mut rep = TactReport::default();
    let mut l = layout(w, &class, th)?;
    let (np, nc) = (l.points.len(), l.clusters.len());
    lap(0, &mut ph);

    // Visibility sweeps from every cluster, in batches (bounded memory), results in cluster order.
    let mut dir: Vec<Vec<(u32, u8, u8, u16)>> = Vec::with_capacity(nc);
    let mut pexp: Vec<[u32; 3]> = vec![[0; 3]; np];
    let ids: Vec<u32> = (0..nc as u32).collect();
    for batch in ids.chunks(BATCH * th.max(1)) {
        for (cl, pts) in par_map(batch, th, |&a| sweep_cluster(&l, &geo, inp, a)) {
            dir.push(cl);
            for (p, m) in pts {
                for (k, on) in bits3(m).into_iter().enumerate() {
                    pexp[p as usize][k] += on as u32;
                }
            }
        }
    }
    lap(1, &mut ph);
    // Pairs: both directions must see; part-blocked pairs need one part.
    let mut vis: Vec<u8> = Vec::new();
    let mut dyn_vis: Vec<u8> = Vec::new();
    let mut cexp: Vec<[u32; 3]> = vec![[0; 3]; nc];
    for a in 0..nc {
        let (vo, dofs) = (vis.len(), dyn_vis.len());
        let (mut pv, mut pd) = (-1i64, -1i64);
        for &(b, ca, pa, parta) in &dir[a] {
            let Ok(j) = dir[b as usize].binary_search_by_key(&(a as u32), |e| e.0) else { continue };
            let (_, cb, pb, partb) = dir[b as usize][j];
            let mask = ca & cb;
            let open = (ca | pa) & (cb | pb) & !mask;
            let (na, nb) = (open & !ca, open & !cb);
            let (dm, part) = if open == 0 || (na != 0 && nb != 0 && parta != partb) {
                (0, NONE_U16)
            } else if na != 0 {
                (open, parta)
            } else {
                (open, partb)
            };
            if mask != 0 {
                put_uv(&mut vis, (((b as i64 - pv - 1) as u64) << 3) | mask as u64);
                pv = b as i64;
                rep.vis_pairs += 1;
                for (k, on) in bits3(mask).into_iter().enumerate() {
                    cexp[a][k] += on as u32;
                }
            }
            if dm != 0 {
                put_uv(&mut dyn_vis, (((b as i64 - pd - 1) as u64) << 3) | dm as u64);
                put_uv(&mut dyn_vis, part as u64 + 1);
                pd = b as i64;
                rep.dyn_pairs += 1;
            }
        }
        let c = &mut l.clusters[a];
        c.vis_off = vo as u32;
        c.vis_len = (vis.len() - vo) as u32;
        c.dyn_off = dofs as u32;
        c.dyn_len = (dyn_vis.len() - dofs) as u32;
        c.exposure = cexp[a].map(|v| v.min(u16::MAX as u32) as u16);
    }
    drop(dir);
    let mut exposure_max = [0u16; 3];
    for (p, e) in l.points.iter_mut().zip(&pexp) {
        p.exposure = e.map(|v| v.min(u16::MAX as u32) as u16);
        for k in 0..3 {
            exposure_max[k] = exposure_max[k].max(p.exposure[k]);
        }
    }

    // Cover points: cluster and exposure from the nearest observer point (as the run time's refresh does).
    let mut tiles: Vec<TactTile> = Vec::with_capacity(l.tiles.len());
    let mut covers: Vec<CoverPoint> = Vec::new();
    for (ti, &(tx, ty)) in l.tiles.iter().enumerate() {
        let first = covers.len() as u32;
        if let Some(cs) = inp.covers.get(&(tx, ty)) {
            for cp in cs {
                let mut cp = *cp;
                if let Some(i) = l.nearest_point(&geo, v32(cp.pos)) {
                    let o = l.points[i as usize];
                    cp.cluster = o.cluster;
                    cp.exposure = o.exposure[if cp.kind == COVER_FULL { 0 } else { 1 }];
                }
                covers.push(cp);
            }
        }
        let (p0, pn, c0, cn) = l.ranges[ti];
        tiles.push(TactTile {
            tx,
            ty,
            cover_first: first,
            cover_count: covers.len() as u32 - first,
            point_first: p0,
            point_count: pn,
            cluster_first: c0,
            cluster_count: cn,
        });
    }
    rep.covers = covers.len() as u64;

    lap(2, &mut ph);
    // Objectives and their clusters.
    let objectives: Vec<(u32, P3)> = s
        .seeds
        .iter()
        .filter(|x| x.kind == SeedKind::Objective as u8)
        .map(|x| (x.id, [x.pos[0] as f64, x.pos[1] as f64, x.pos[2] as f64]))
        .collect();
    let mut obj_clusters: Vec<Vec<u32>> = vec![Vec::new(); objectives.len()];
    for (c, p) in l.cl_pos.iter().enumerate() {
        for (o, &(_, q)) in objectives.iter().enumerate() {
            if d2xy(*p, q) <= OBJECTIVE_R * OBJECTIVE_R && (p[2] - q[2]).abs() <= 10.0 {
                obj_clusters[o].push(c as u32);
                l.clusters[c].flags |= CLUSTER_OBJECTIVE;
            }
        }
    }

    // Lanes for every ground class: spawn group x objective.
    let mut jobs: Vec<(AgentClass, u8, u32, P3, u32, P3)> = Vec::new();
    for c in w.classes().iter() {
        let kind = match Domain::from_u8(c.domain) {
            Some(Domain::Foot) => SeedKind::SoldierSpawn,
            Some(Domain::GroundVehicle) => SeedKind::VehicleSpawn,
            _ => continue,
        };
        if w.poly_count(AgentClassId(c.id)) == 0 {
            continue;
        }
        for &(team, sid, sp) in &spawn_groups(s, kind) {
            for &(oid, op) in &objectives {
                jobs.push((c, team, sid, sp, oid, op));
            }
        }
    }
    let opts = LaneOptions::default();
    let found: Vec<Vec<LanePath>> = par_map(&jobs, th, |&(c, _, _, sp, _, op)| {
        let f = [sp[0] as f32, sp[1] as f32, sp[2] as f32];
        let t = [op[0] as f32, op[1] as f32, op[2] as f32];
        rlanes::lanes(w, AgentClassId(c.id), f, t, &opts).unwrap_or_default()
    });
    let chokes = rlanes::chokes(w, cid, CHOKE_MAX_W)?;
    let mut choke_lanes = vec![0u32; chokes.len()];
    let mut lanes: Vec<Lane> = Vec::new();
    let mut lane_points: Vec<LanePoint> = Vec::new();
    let mut lane_refs: Vec<u32> = Vec::new();
    let mut lane_clusters: Vec<BTreeSet<u32>> = Vec::new();
    for (&(c, team, sid, _, oid, _), paths) in jobs.iter().zip(&found) {
        let vehicle = Domain::from_u8(c.domain) == Some(Domain::GroundVehicle);
        for (rank, p) in paths.iter().enumerate() {
            let pf = lane_points.len() as u32;
            for &(q, link) in &p.points {
                lane_points.push(LanePoint { pos: mm([q[0] as f64, q[1] as f64, q[2] as f64]), flags: link as u32 });
            }
            let rf = lane_refs.len() as u32;
            lane_refs.extend(p.parts.iter().copied());
            let mut through: Vec<u32> = Vec::new();
            if c.id == class.id {
                let corr: BTreeSet<PolyRef> = p.corridor.iter().copied().collect();
                for (ci, ch) in chokes.iter().enumerate() {
                    if corr.contains(&ch.polys[0]) || corr.contains(&ch.polys[1]) {
                        through.push(ci as u32);
                        choke_lanes[ci] += 1;
                    }
                }
            }
            lane_refs.extend(through.iter().copied());
            // Clusters along the lane, every 4 m.
            let mut on: BTreeSet<u32> = BTreeSet::new();
            for wnd in p.points.windows(2) {
                let (a, b) = (wnd[0].0, wnd[1].0);
                let (dx, dy, dz) = ((b[0] - a[0]) as f64, (b[1] - a[1]) as f64, (b[2] - a[2]) as f64);
                let len = (dx * dx + dy * dy + dz * dz).sqrt();
                let n = (len / 4.0).ceil().max(1.0) as usize;
                for k in 0..=n {
                    let t = k as f64 / n as f64;
                    let q =
                        [(a[0] as f64 + dx * t) as f32, (a[1] as f64 + dy * t) as f32, (a[2] as f64 + dz * t) as f32];
                    if let Some(i) = l.nearest_point(&geo, q) {
                        on.insert(l.points[i as usize].cluster);
                    }
                }
            }
            for &cl in &on {
                l.clusters[cl as usize].flags |= if vehicle { CLUSTER_LANE | CLUSTER_ROAD } else { CLUSTER_LANE };
            }
            lane_clusters.push(on);
            lanes.push(Lane {
                class: c.id,
                team,
                rank: rank.min(255) as u8,
                spawn: sid,
                objective: oid,
                point_first: pf,
                point_count: p.points.len() as u32,
                ref_first: rf,
                part_count: p.parts.len().min(u16::MAX as usize) as u16,
                choke_count: through.len().min(u16::MAX as usize) as u16,
                cost_m: (p.cost / 1000).min(u32::MAX as u64) as u32,
                length_dm: (p.length * 10.0).round() as u32,
                overlap_pm: p.overlap_pm.min(u16::MAX as u32) as u16,
                stretch_pm: p.stretch_pm.min(u16::MAX as u32) as u16,
                ..Lane::default()
            });
        }
    }
    rep.lanes = lanes.len() as u64;
    let choke_recs: Vec<Choke> = chokes
        .iter()
        .zip(&choke_lanes)
        .map(|(c, &n)| {
            let pos = mm(c.pos);
            let cluster = l.nearest_point(&geo, v32(pos)).map_or(u32::MAX, |i| l.points[i as usize].cluster);
            Choke {
                pos,
                dir: [(c.dir[0] * 30000.0).round() as i16, (c.dir[1] * 30000.0).round() as i16],
                width_mm: (c.width * 1000.0).round() as u32,
                kind: c.kind,
                part: c.part,
                reference: c.reference,
                cluster,
                lanes: n.min(u16::MAX as u32) as u16,
                capacity: ((c.width / 0.9) as u32).clamp(1, 255) as u8,
                half: if c.kind == CHOKE_PORTAL {
                    [(c.half[0] * 1000.0).round() as i32, (c.half[1] * 1000.0).round() as i32]
                } else {
                    [0, 0]
                },
                ..Choke::default()
            }
        })
        .collect();
    rep.chokes = choke_recs.len() as u64;

    lap(3, &mut ph);
    // Perches.
    let (perches, sights) =
        perches(w, s, &l, &geo, inp, &covers, &tiles, (&obj_clusters, &lane_clusters), exposure_max)?;
    rep.perches = perches.len() as u64;
    lap(4, &mut ph);

    let blocks: Vec<_> = inp.field.blocks.iter().map(block_record).collect();
    rep.blocks = blocks.len() as u64;
    rep.field_ivals = inp.field.blocks.iter().map(|b| b.ivals.len() as u64).sum();
    rep.points = np as u64;
    rep.clusters = nc as u64;
    let params = TactParams {
        class: class.id,
        layer: class.layer,
        cell_mm: class.cell_mm * SUB as u32,
        cell_h_mm: class.cell_h_mm,
        sub: SUB as u8,
        block: BLOCK as u8,
        origin_mm: class.origin_mm,
        range_mm: (RANGE_M * 1000.0) as u32,
        exposure_range_mm: (EXPOSURE_RANGE_M * 1000.0) as u32,
        sample_mm: (geo.tile_m() * 1000.0 / SAMPLE_DIV as f64).round() as u32,
        eye_mm: EYES.map(|e| (e * 1000.0).round() as u16),
        cluster_div: CLUSTER_DIV as u8,
        ring: RING as u8,
        exposure_max,
        ..TactParams::default()
    };
    let data = TactData {
        params,
        tiles,
        covers,
        points: l.points,
        clusters: l.clusters,
        vis,
        dyn_vis,
        perches,
        sights,
        lanes,
        lane_points,
        lane_refs,
        chokes: choke_recs,
        blocks,
    };
    rep.bytes = data.encode().len() as u64;
    Ok((data, rep, ph))
}

/// The perches and their sight stream.
#[allow(clippy::too_many_arguments)]
fn perches(
    w: &World<'_>,
    s: &SceneView<'_>,
    l: &Layout,
    geo: &Geo,
    inp: &Input<'_>,
    covers: &[CoverPoint],
    tiles: &[TactTile],
    (obj_clusters, lane_clusters): (&[Vec<u32>], &[BTreeSet<u32>]),
    exposure_max: [u16; 3],
) -> Result<(Vec<Perch>, Vec<u8>), QueryError> {
    let cid = AgentClassId(inp.class.id);
    let nc = l.clusters.len();
    // Ground reference per cluster: the mean height of the lowest floors' representatives within 40 m.
    let gref: Vec<f64> = (0..nc)
        .map(|c| {
            let p = l.cl_pos[c];
            let (mut sum, mut n) = (0.0, 0u32);
            for ti in l.tiles_near(geo, p, GROUND_R) {
                let (_, _, c0, cn) = l.ranges[ti];
                for b in c0..c0 + cn {
                    if l.clusters[b as usize].floor == 0 && d2xy(l.cl_pos[b as usize], p) <= GROUND_R * GROUND_R {
                        sum += l.cl_pos[b as usize][2];
                        n += 1;
                    }
                }
            }
            if n == 0 { p[2] } else { sum / n as f64 }
        })
        .collect();
    // Islands the soldiers spawn on (perches must be reachable).
    let spawn_islands: BTreeSet<u32> = s
        .seeds
        .iter()
        .filter(|x| x.kind == SeedKind::SoldierSpawn as u8)
        .filter_map(|x| survey::island_at(w, cid, [x.pos[0] as f64, x.pos[1] as f64, x.pos[2] as f64], 4.0, 2.0))
        .collect();
    let mut cand: Vec<(i64, u32)> = Vec::new();
    for c in 0..nc {
        let cl = l.clusters[c];
        let mut here: Vec<(i64, u32)> = Vec::new();
        for p in cl.point_first..cl.point_first + cl.point_count as u32 {
            let h = l.pt_pos[p as usize][2] - gref[c];
            if h >= PERCH_MIN_HADV {
                here.push((-((h * 10.0).round() as i64), p));
            }
        }
        here.sort_unstable();
        cand.extend(here.into_iter().take(2));
    }
    cand.sort_unstable();
    let mut kept: Vec<(u32, i64)> = Vec::new();
    for &(h, p) in &cand {
        if kept.len() >= PERCH_MAX {
            break;
        }
        if !spawn_islands.is_empty() {
            match survey::island_at(w, cid, l.pt_pos[p as usize], 0.5, 1.0) {
                Some(i) if spawn_islands.contains(&i) => {}
                _ => continue,
            }
        }
        kept.push((p, -h));
    }
    kept.sort_unstable();
    let road: Vec<bool> = l.clusters.iter().map(|c| c.flags & CLUSTER_ROAD != 0).collect();
    let any_road = road.iter().any(|&r| r);
    let r2 = RANGE_M * RANGE_M;
    // Per perch: sweep at the crouched eye to the cluster representatives (a crouched body's height).
    let seen: Vec<(Vec<(u32, f64)>, u8)> = par_map(&kept, inp.threads, |&(p, _)| {
        let o = l.pt_pos[p as usize];
        let eye = [o[2] + EYES[0], o[2] + EYES[1], o[2] + EYES[2]];
        let mut targets = Vec::new();
        let mut ids = Vec::new();
        for ti in l.tiles_near(geo, o, RANGE_M) {
            let (_, _, c0, cn) = l.ranges[ti];
            for b in c0..c0 + cn {
                if d2xy(l.cl_pos[b as usize], o) <= r2 {
                    targets.push(Target {
                        pos: l.cl_pos[b as usize],
                        heights: [EYES[1]; 3],
                        eyes: [1; 3],
                        exact: sweep::EXACT,
                    });
                    ids.push(b);
                }
            }
        }
        let mut hits = Vec::new();
        SWEEPER.with(|sw| sw.borrow_mut().sweep(inp.field, o, eye, &targets, RING, inp.states, &mut hits));
        let v = ids
            .iter()
            .zip(&hits)
            .filter(|(_, h)| h[0] == Block::Clear)
            .map(|(&b, _)| (b, d2xy(l.cl_pos[b as usize], o).sqrt()))
            .collect();
        let esc = POOL.with(|pl| survey::escape(w, cid, o, 15.0, 40.0, 600, &mut pl.borrow_mut()).unwrap_or(0));
        (v, esc)
    });
    // Areas per role.
    let areas: Vec<[u32; 3]> = seen
        .iter()
        .map(|(v, _)| {
            let mut a = [0u32; 3];
            for &(b, d) in v {
                for (r, &(lo, hi)) in BANDS.iter().enumerate() {
                    if d < lo || d > hi {
                        continue;
                    }
                    if r == ROLE_AT as usize && any_road && !road[b as usize] {
                        continue;
                    }
                    a[r] += 1;
                }
            }
            a
        })
        .collect();
    let mut norm = [1u32; 3];
    for a in &areas {
        for r in 0..3 {
            norm[r] = norm[r].max(a[r]);
        }
    }
    let mut out = Vec::new();
    let mut sights: Vec<u8> = Vec::new();
    for (k, &(p, hdm)) in kept.iter().enumerate() {
        let pos = l.points[p as usize].pos;
        let o = l.pt_pos[p as usize];
        let (v, esc) = &seen[k];
        let a = areas[k];
        let hadv_dm = hdm.clamp(0, u16::MAX as i64) as u16;
        let mut roles = 0u8;
        if hadv_dm as f64 >= SNIPER_MIN_HADV * 10.0 && a[ROLE_SNIPER as usize] >= ROLE_MIN_AREA[0] {
            roles |= 1 << ROLE_SNIPER;
        }
        if a[ROLE_MG as usize] >= ROLE_MIN_AREA[1] {
            roles |= 1 << ROLE_MG;
        }
        if a[ROLE_AT as usize] >= ROLE_MIN_AREA[2] {
            roles |= 1 << ROLE_AT;
        }
        if roles == 0 {
            continue;
        }
        // Cover within 1.5 m.
        let (tx, ty) = geo.tile_of(o[0], o[1]);
        let mut cov = 0u32;
        for t in tiles.iter().filter(|t| (t.tx - tx).abs() <= 1 && (t.ty - ty).abs() <= 1) {
            for cp in &covers[t.cover_first as usize..(t.cover_first + t.cover_count) as usize] {
                let q = m3(cp.pos);
                if d2xy(q, o) <= 2.25 && (q[2] - o[2]).abs() <= 1.5 {
                    cov += if cp.kind == COVER_FULL { 2 } else { 1 };
                }
            }
        }
        let cover = cov.min(255) as u8;
        let escape = esc.count_ones() as u8;
        let exposure = l.points[p as usize].exposure[1];
        let h_pm = (hadv_dm as u32 * 1000 / 150).min(1000);
        let cov_pm = (cover as u32 * 1000 / 6).min(1000);
        let exp_pm = 1000 - (exposure as u32 * 1000 / exposure_max[1].max(1) as u32).min(1000);
        let esc_pm = escape as u32 * 1000 / 8;
        let base: [u16; 3] = core::array::from_fn(|r| {
            let area_pm = (a[r] * 1000 / norm[r]).min(1000);
            ((300 * h_pm + 200 * cov_pm + 200 * exp_pm + 150 * esc_pm + 150 * area_pm) / 1000) as u16
        });
        // Sights: share (per mille) of each objective's and lane's clusters seen in the role's band.
        let so = sights.len() as u32;
        for (r, &(lo, hi)) in BANDS.iter().enumerate() {
            if roles & (1 << r) == 0 {
                continue;
            }
            let band: BTreeSet<u32> = v.iter().filter(|&&(_, d)| d >= lo && d <= hi).map(|&(b, _)| b).collect();
            for (oi, cl) in obj_clusters.iter().enumerate() {
                let n = cl.iter().filter(|c| band.contains(c)).count() as u32;
                if n > 0 {
                    put_uv(&mut sights, ((oi as u64) << 3) | ((SIGHT_OBJECTIVE as u64) << 2) | r as u64);
                    put_uv(&mut sights, (n * 1000 / cl.len() as u32) as u64);
                }
            }
            for (li, cl) in lane_clusters.iter().enumerate() {
                let n = cl.iter().filter(|c| band.contains(c)).count() as u32;
                if n > 0 {
                    put_uv(&mut sights, ((li as u64) << 3) | ((SIGHT_LANE as u64) << 2) | r as u64);
                    put_uv(&mut sights, (n * 1000 / cl.len() as u32) as u64);
                }
            }
        }
        let c = l.points[p as usize].cluster;
        out.push(Perch {
            pos,
            point: p,
            cluster: c,
            part: l.pt_part[p as usize],
            flags: (l.clusters[c as usize].floor > 0) as u8,
            roles,
            hadv_dm,
            cover,
            escape,
            exposure,
            base,
            sight_off: so,
            sight_len: sights.len() as u32 - so,
            area: a.map(|x| x.min(u16::MAX as u32) as u16),
            ..Perch::default()
        });
    }
    Ok((out, sights))
}
