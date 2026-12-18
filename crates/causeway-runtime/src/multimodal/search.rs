//! The multimodal search (module docs of [`super`]): transition points, (node, mode) A*, legs.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use causeway_format::TileKey;
use causeway_format::air::{LANE_LANDING, LANE_TAKEOFF};
use causeway_format::watr::{XL_ALIGHT, XL_BEACH, XL_BOARD, XL_DOCK};

use super::env::{AirLayer, MmEnv};
use super::refine::LegRefiner;
use super::reserve::{Claim, Reservations};
use super::{
    Action, Agent, Geometry, Leg, Meet, MmError, MmOptions, MmPlan, Mode, PlanRequest, Refine, SeatClaim, SeatRole,
    Start, Vehicle, VehicleKind,
};
use crate::air::{FnvMap, ParachuteLink, parachute_at, parachute_links};
use crate::cost::{AreaCosts, CostModel};
use crate::geom::{P3, dist, mm};
use crate::hpa::{side_gid, tile_key};
use crate::query::{NodePool, PolySearch, Tiles, poly_rec};
use crate::vehicle::VehicleSpec;
use crate::vehicle::fmath::{TWO_PI, sin_cos};
use crate::{AgentClassId, PolyRef, World, to32, water};

/// Polygons of the start island tried when looking for its crossing (a stride over the rest).
const CROSS_SAMPLES: usize = 3000;
/// Exits whose swim line is checked for a third island's ground, nearest first.
const CROSS_LINE_CHECKS: usize = 64;

/// The swim from island `from` to island `to` of a foot class (round FIX-T5-NAV): the pair of polygon centres, one
/// on each, nearest in plan within [`MmOptions::cross_reach`], over a water body of the file's `WATR` whose surface
/// lies below the exit by at most [`MmOptions::cross_drop`] and below the landing by at most
/// [`MmOptions::cross_climb`]. Only out of a smaller island (fewer polygons) into a larger one: nobody plans onto an
/// islet or a deck by swimming. `None` without water, or when no pair qualifies. Deterministic (polygon id order,
/// ties to the first pair).
pub(crate) fn island_crossing(
    world: &World<'_>,
    foot: AgentClassId,
    from: u32,
    to: u32,
    o: &MmOptions,
) -> Option<(P3, P3)> {
    let bodies: Vec<(f64, [f64; 2], [f64; 2])> = water::view(world)?
        .bodies
        .iter()
        .map(|b| {
            let m = |v: i32| v as f64 / 1000.0;
            (m(b.surface_mm), [m(b.min_mm[0]), m(b.min_mm[1])], [m(b.max_mm[0]), m(b.max_mm[1])])
        })
        .collect();
    if bodies.is_empty() {
        return None;
    }
    let polys = world.polys(foot);
    let mut a = Vec::new();
    let mut size: BTreeMap<u32, usize> = BTreeMap::new();
    for &p in &polys {
        if let Some(i) = world.island(p) {
            *size.entry(i).or_default() += 1;
            if i == from {
                a.push(p);
            }
        }
    }
    let nb = size.get(&to).copied().unwrap_or(0);
    if a.is_empty() || a.len() >= nb {
        return None;
    }
    let center = |p: PolyRef| world.poly_center(p).map(|c| [c[0] as f64, c[1] as f64, c[2] as f64]);
    let stride = (a.len() / CROSS_SAMPLES).max(1);
    let ac: Vec<P3> = a.iter().step_by(stride).filter_map(|&p| center(p)).collect();
    let r = o.cross_reach;
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for c in &ac {
        for k in 0..2 {
            lo[k] = lo[k].min(c[k] - r);
            hi[k] = hi[k].max(c[k] + r);
        }
    }
    let bc: Vec<P3> = polys
        .iter()
        .filter(|&&p| world.island(p) == Some(to))
        .filter_map(|&p| center(p))
        .filter(|c| (0..2).all(|k| lo[k] <= c[k] && c[k] <= hi[k]))
        .collect();
    // The surface of the body the swim is in (its plan bounds hold the midpoint; the exit above it, the landing near).
    let surface = |e: P3, l: P3| {
        let mid = [(e[0] + l[0]) / 2.0, (e[1] + l[1]) / 2.0];
        bodies
            .iter()
            .find(|&&(z, bl, bh)| {
                (0..2).all(|k| bl[k] <= mid[k] && mid[k] <= bh[k])
                    && e[2] >= z - 0.5
                    && e[2] - z <= o.cross_drop
                    && l[2] - z <= o.cross_climb
            })
            .map(|b| b.0)
    };
    // A swim crosses no walkable ground of a third island at least as large as the start (a quay, a bank, a street
    // between two rivers; a rock, a buoy or a boat in the water is swum round): samples every 2 m along it, 3 m clear
    // of its ends, find no such foot point at or above the surface.
    let clear = |e: P3, l: P3, z: f64| {
        let len = d2(e, l);
        let n = (len / 2.0) as usize;
        (1..n).all(|k| {
            let s = k as f64 * 2.0;
            if s < 3.0 || len - s < 3.0 {
                return true;
            }
            let t = s / len;
            let q = [e[0] + (l[0] - e[0]) * t, e[1] + (l[1] - e[1]) * t, z + 20.0];
            match world.nearest_in(foot, p32(q), [0.5, 0.5, 21.0]) {
                Ok(np) => match world.island(np.poly) {
                    Some(i) if i != from && i != to && np.pos[2] as f64 >= z - 1.0 => {
                        size.get(&i).copied().unwrap_or(0) < a.len()
                    }
                    _ => true,
                },
                Err(_) => true,
            }
        })
    };
    // Each exit's nearest landing over water, nearest first; the first with a clear line.
    let mut cands: Vec<(f64, usize, P3, P3, f64)> = Vec::new();
    for (i, &e) in ac.iter().enumerate() {
        let mut best: Option<(f64, P3, f64)> = None;
        for &l in &bc {
            let d = d2(e, l);
            if d <= r
                && best.is_none_or(|b| d < b.0)
                && let Some(z) = surface(e, l)
            {
                best = Some((d, l, z));
            }
        }
        if let Some((d, l, z)) = best {
            cands.push((d, i, e, l, z));
        }
    }
    cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    // None clear (a dock or a hull larger than the start lies on every line): the nearest still, a swim round it
    // being better than a stranded agent.
    let (mut e, l) =
        cands.iter().take(CROSS_LINE_CHECKS).find(|c| clear(c.2, c.3, c.4)).or(cands.first()).map(|c| (c.2, c.3))?;
    // From the polygon's centre out to the island's edge towards the landing, in 0.5 m steps on the same island.
    let len = d2(e, l);
    for k in 1..(len / 0.5) as usize {
        let t = (k as f64 * 0.5) / len;
        let q = [e[0] + (l[0] - e[0]) * t, e[1] + (l[1] - e[1]) * t, e[2]];
        match world.nearest_in(foot, p32(q), [0.3, 0.3, 1.0]) {
            Ok(np) if world.island(np.poly) == Some(from) => {}
            _ => {
                // the last step still on the island
                let t = ((k - 1) as f64 * 0.5) / len;
                e = [e[0] + (l[0] - e[0]) * t, e[1] + (l[1] - e[1]) * t, e[2]];
                break;
            }
        }
    }
    Some((e, l))
}

const PT: u32 = 1 << 31;
const NO_KEY: u64 = u64::MAX;
const FOOT: u16 = 0;

/// A navmesh layer the search walks: the foot class or a vehicle class.
#[derive(Clone, Debug)]
struct Layer {
    ci: usize,
    class: AgentClassId,
    layer_id: u16,
    hpa: bool,
    costs: AreaCosts,
}

/// A leg the search went through before the start point (a swim, a fall).
#[derive(Clone, Debug)]
struct PreLeg {
    mode: Mode,
    from: P3,
    to: P3,
    time: u64,
    danger: u64,
    enter: Action,
    exit: Action,
}

/// A transition point.
#[derive(Clone, Debug)]
struct Pt {
    /// Navmesh layer (none: in the air).
    layer: Option<u8>,
    gid: u32,
    pos: P3,
    tile: (i32, i32),
    /// Walked or driven to (needs reverse attachments).
    target: bool,
    goal: bool,
    /// Board point of vehicle `i` (on the foot layer).
    board: Option<u16>,
    /// Vehicle `i`'s own point (its layer, or the air).
    at: Option<u16>,
    /// A stop point: the foot point stepped out to and the exit action (vehicle and seat filled in at use).
    alight: Option<(u32, Action)>,
    fwd: Option<Vec<(u32, u64)>>,
    rev: Option<Vec<(u32, u64)>>,
    /// Start: mode, time, danger, legs before it.
    start: Option<(u16, u64, u64, Vec<PreLeg>)>,
}

impl Pt {
    fn new(layer: Option<u8>, gid: u32, pos: P3, tile: (i32, i32)) -> Self {
        Self {
            layer,
            gid,
            pos,
            tile,
            target: false,
            goal: false,
            board: None,
            at: None,
            alight: None,
            fwd: None,
            rev: None,
            start: None,
        }
    }
}

/// A flight from a vehicle's point to a foot point: land on a spot or a lane, or jump.
#[derive(Clone, Debug)]
struct Hop {
    foot: u32,
    /// Where the aircraft goes: the touchdown point, or the jump's exit point.
    air_end: P3,
    /// Route points of the flight (start, take-off outer point, ..., air_end).
    route: Vec<P3>,
    time: u64,
    fly: u64,
    danger: u64,
    fly_danger: u64,
    exit: Action,
    /// For a jump: the landing point and the fall time.
    fall: Option<(P3, u64)>,
    takeoff: Action,
}

#[derive(Clone, Debug)]
struct Veh {
    v: Vehicle,
    /// Its class's time weight, per mille ([`MmOptions::class_time_permille`]).
    w: u64,
    mode: Mode,
    layer: Option<u8>,
    /// Cruise speed, m/s.
    cruise: f64,
    spec: Option<VehicleSpec>,
    drive_seat: Option<u8>,
    ride_seat: Option<(u8, SeatRole)>,
    /// When a driver is at the controls, host milliseconds (`now` if seated).
    driver_ready: Option<u64>,
    board_pt: Option<u32>,
    at_pt: Option<u32>,
    /// Where it is expected at the agent's arrival.
    pred: P3,
    hops: Vec<Hop>,
    /// The seat the agent already sits in (an in-vehicle start).
    seated: Option<u8>,
}

#[derive(Clone, Copy, Debug)]
enum Via {
    Start,
    Move,
    Trans(u32),
}

#[derive(Clone, Copy, Debug)]
struct Rec {
    g: u64,
    time: u64,
    /// Time weighted by the vehicles' value ([`MmOptions::class_time_permille`]); the cost's time term.
    wt: u64,
    danger: u64,
    parent: u64,
    via: Via,
    closed: bool,
}

#[derive(Clone, Debug)]
struct TransRec {
    action: Action,
    hop: Option<(u16, u32)>,
    seat: Option<(u8, SeatRole)>,
}

/// What a set-up planner's search can still end in (round BOT-PERF-0b): the graph it walks, without the positions
/// and times that only price it. See [`MmPlanner::reach_key`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReachKey {
    epoch: u64,
    max_work: u64,
    words: Vec<u32>,
}

/// How far (tiles, in plan, on the same layer) a changed tile can add or drop an edge of a search that explored the
/// tiles around it (round BOT-PERF-1): a swapped tile is reconnected to the tiles within `mesh::LINK_REACH` of it
/// (portals, off-mesh links), and an abstract vertex lies on the border of two tiles; twice the link reach covers
/// both.
pub const EXPLORED_REACH: i32 = 2 * crate::mesh::LINK_REACH;

/// Whether any `changed` tile lies within [`EXPLORED_REACH`] of an `explored` one on the same layer (`explored`
/// sorted by layer, column, row as [`MmPlanner::explored_tiles`] gives it).
pub fn touches_explored(explored: &[TileKey], changed: &[TileKey]) -> bool {
    let r = EXPLORED_REACH;
    changed.iter().any(|c| {
        (-r..=r).any(|dx| {
            (-r..=r).any(|dy| {
                let k = (c.layer, c.tx + dx, c.ty + dy);
                explored.binary_search_by_key(&k, |e| (e.layer, e.tx, e.ty)).is_ok()
            })
        })
    })
}

/// Which part of two reach keys differs, the first by precedence (round BOT-PERF-1: why a failed plan's memo
/// missed). Classification only: equality is [`ReachKey`]'s `PartialEq`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyDiff {
    /// Equal.
    Same,
    /// The world (epoch, work limit, the layers walked).
    World,
    /// A start point (the agent's own polygon, a swim or crossing start).
    Start,
    /// The goal point.
    Goal,
    /// A vehicle's seats (drive / ride / seated: occupants, others' claims).
    Seats,
    /// Vehicle board, own, stop or flight points (a vehicle moved between polygons, one came or went).
    VehiclePoints,
}

impl ReachKey {
    /// The world epoch the key was taken at.
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// The key as taken at `epoch` (round BOT-PERF-1): for a host that has checked that every tile changed since
    /// this key's epoch lies outside [`EXPLORED_REACH`] of the failed search's [`MmPlanner::explored_tiles`] (and the
    /// world was not compacted). A `NoPath` search closed every node it could reach; those nodes' edges depend only
    /// on their own and nearby tiles, so the search from the same set-up points would close the same nodes and fail
    /// again. Polygon ids outside swapped tiles do not change with a swap, so an equal set-up gives equal words.
    #[must_use]
    pub fn rebased(mut self, epoch: u64) -> Self {
        self.epoch = epoch;
        self
    }

    /// Which part differs from `o` (layout of [`MmPlanner::reach_key`]).
    pub fn diff(&self, o: &ReachKey) -> KeyDiff {
        if self.epoch != o.epoch || self.max_work != o.max_work {
            return KeyDiff::World;
        }
        if self.words == o.words {
            return KeyDiff::Same;
        }
        let (a, b) = (&self.words, &o.words);
        let nl = a.first().copied().unwrap_or(0) as usize;
        let lend = 1 + 3 * nl;
        if a.len() < lend + 2 || b.len() < lend + 2 || a[..lend] != b[..lend] {
            return KeyDiff::World;
        }
        let (pa, pb) = (a[lend] as usize, b[lend] as usize);
        let base = lend + 2;
        let mut worst = KeyDiff::Same;
        let rank = |d: KeyDiff| match d {
            KeyDiff::Same => 0,
            KeyDiff::VehiclePoints => 1,
            KeyDiff::Seats => 2,
            KeyDiff::Goal => 3,
            KeyDiff::Start => 4,
            KeyDiff::World => 5,
        };
        let mut note = |d: KeyDiff| {
            if rank(d) > rank(worst) {
                worst = d;
            }
        };
        if pa != pb || a[lend + 1] != b[lend + 1] {
            note(KeyDiff::VehiclePoints);
        }
        for i in 0..pa.min(pb) {
            let (x, y) = (a.get(base + 7 * i..base + 7 * i + 7), b.get(base + 7 * i..base + 7 * i + 7));
            let (Some(x), Some(y)) = (x, y) else { return KeyDiff::World };
            if x == y {
                continue;
            }
            if x[2] & 2 != 0 || y[2] & 2 != 0 {
                note(KeyDiff::Goal);
            } else if x[6] != u32::MAX || y[6] != u32::MAX {
                note(KeyDiff::Start);
            } else {
                note(KeyDiff::VehiclePoints);
            }
        }
        // vehicles: count, then per vehicle mode, layer, seat flags, own point, board point, hops, hop points
        let (mut ia, mut ib) = (base + 7 * pa, base + 7 * pb);
        let (Some(&va), Some(&vb)) = (a.get(ia), b.get(ib)) else { return KeyDiff::World };
        if va != vb {
            note(KeyDiff::VehiclePoints);
        }
        ia += 1;
        ib += 1;
        for _ in 0..va.min(vb) {
            let (Some(x), Some(y)) = (a.get(ia..ia + 6), b.get(ib..ib + 6)) else { return KeyDiff::World };
            if x[0] != y[0] || x[1] != y[1] || x[2] != y[2] {
                note(KeyDiff::Seats);
            }
            if x[3..] != y[3..] || a.get(ia + 6..ia + 6 + x[5] as usize) != b.get(ib + 6..ib + 6 + y[5] as usize) {
                note(KeyDiff::VehiclePoints);
            }
            ia += 6 + x[5] as usize;
            ib += 6 + y[5] as usize;
        }
        if worst == KeyDiff::Same { KeyDiff::VehiclePoints } else { worst }
    }
}

/// A time-sliced multimodal plan request: create it, then call [`MmPlanner::step`] with a work budget until it returns
/// a plan. The world may change between steps (the search then starts again).
pub struct MmPlanner<'e> {
    env: &'e MmEnv<'e>,
    c: Core,
    phase: PhaseE<'e>,
    /// Work done (search expansions plus attachment polygon expansions).
    pub work: u64,
    /// Search expansions.
    pub expansions: u64,
}

/// A planner's state that borrows nothing (round BOT-PERF-1: [`MmSearch`] keeps it between host ticks).
struct Core {
    req: PlanRequest,
    holders: BTreeMap<(u32, u8), Claim>,
    epoch: u64,
    layers: Vec<Layer>,
    pts: Vec<Pt>,
    by_tile: BTreeMap<(u8, i32, i32), Vec<u32>>,
    vehs: Vec<Veh>,
    goal_pt: u32,
    goal: P3,
    vmax: f64,
    foot_mps: f64,
    recs: FnvMap<u64, Rec>,
    open: BinaryHeap<Reverse<(u64, u64, u64)>>,
    trans: Vec<TransRec>,
    pool: NodePool,
    danger_cache: FnvMap<(u64, u64, u8), u64>,
    error: Option<MmError>,
    /// Round BOT-PERF-2: set-up found no way onto the goal's foot island (no start, vehicle stop or flight end on
    /// it): `NoPath` without a search; its explored tiles are the start islands'.
    cut_off: bool,
}

enum PhaseE<'e> {
    Search,
    Refine(Box<MmPlan>, usize, Option<Box<LegRefiner<'e>>>),
    Done,
}

/// A planner without its environment (round BOT-PERF-1): [`MmPlanner::detach`] keeps a search between host ticks,
/// whose danger model is lent per call; [`MmSearch::attach`] lends the next tick's and the search goes on where it
/// stopped. A leg refinement in progress starts that leg again (a refiner borrows the environment), so a host that
/// slices refinement should let a resumed one ([`MmSearch::refining`]) run to its end. Danger only prices
/// edges, so a search continued under a later tick's danger reaches the same nodes: its `NoPath` is the same, and a
/// plan it finds is a valid one priced partly under each tick's danger.
pub struct MmSearch {
    c: Core,
    refine: Option<(Box<MmPlan>, usize)>,
    done: bool,
    work: u64,
    expansions: u64,
}

impl std::fmt::Debug for MmSearch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MmSearch").field("points", &self.c.pts.len()).field("work", &self.work).finish_non_exhaustive()
    }
}

impl MmSearch {
    /// The planner again, with `env` lent until the next [`MmPlanner::detach`].
    pub fn attach<'e>(self, env: &'e MmEnv<'e>) -> MmPlanner<'e> {
        let phase = match (self.refine, self.done) {
            (_, true) => PhaseE::Done,
            (Some((plan, idx)), false) => PhaseE::Refine(plan, idx, None),
            (None, false) => PhaseE::Search,
        };
        MmPlanner { env, c: self.c, phase, work: self.work, expansions: self.expansions }
    }

    /// The request the search was made for.
    pub fn request(&self) -> &PlanRequest {
        &self.c.req
    }

    /// Work done so far.
    pub fn work(&self) -> u64 {
        self.work
    }

    /// Whether the search found its plan and stopped while refining its legs.
    pub fn refining(&self) -> bool {
        self.refine.is_some()
    }

    /// The world epoch the search runs on (it starts again on a later one).
    pub fn epoch(&self) -> u64 {
        self.c.epoch
    }
}

impl std::fmt::Debug for MmPlanner<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MmPlanner")
            .field("points", &self.c.pts.len())
            .field("vehicles", &self.c.vehs.len())
            .field("work", &self.work)
            .finish_non_exhaustive()
    }
}

fn key(mode: u16, node: u32) -> u64 {
    ((mode as u64) << 32) | node as u64
}

fn split(k: u64) -> (u16, u32) {
    ((k >> 32) as u16, k as u32)
}

fn vert(l: u8, v: u32) -> u32 {
    ((l as u32) << 24) | v
}

fn ms(s: f64) -> u64 {
    if s <= 0.0 { 0 } else { (s * 1000.0).round() as u64 }
}

fn d2(a: P3, b: P3) -> f64 {
    ((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1])).sqrt()
}

fn p32(p: P3) -> [f32; 3] {
    to32(p)
}

/// The time lost to a speed dip at a corner a-b-c for a vehicle cruising at `v` m/s (CW-RE2's r(v) and the lateral
/// limit cap the speed through the corner's largest fillet), seconds.
fn corner_loss(spec: &VehicleSpec, v: f64, a: P3, b: P3, c: P3) -> f64 {
    let (ux, uy) = (b[0] - a[0], b[1] - a[1]);
    let (wx, wy) = (c[0] - b[0], c[1] - b[1]);
    let (lu, lw) = ((ux * ux + uy * uy).sqrt(), (wx * wx + wy * wy).sqrt());
    if lu < 0.5 || lw < 0.5 || v <= 0.0 {
        return 0.0;
    }
    let dot = ux * wx + uy * wy;
    let cr = (ux * wy - uy * wx).abs();
    if cr <= 1e-6 * lu * lw && dot > 0.0 {
        return 0.0;
    }
    let den = lu * lw + dot;
    let vc = if den <= 1e-9 {
        0.0
    } else {
        // tan(deflection / 2) = |u x w| / (|u||w| + u.w); the largest fillet tangent to both halves.
        let r = (lu.min(lw) / 2.0) * den / cr.max(1e-12);
        let lat = (spec.lateral * r).sqrt();
        spec.max_speed_for_curvature(1.0 / r, v).min(lat).min(v)
    };
    let dv = v - vc;
    dv * dv / (2.0 * v) * (1.0 / spec.accel.max(0.1) + 1.0 / spec.decel.max(0.1))
}

impl<'e> MmPlanner<'e> {
    /// Prepare a plan: snap the start and the goal, place the transition points, read the reservations the request's
    /// vehicles hold now (a snapshot: the plan does not change if they change while it runs).
    pub fn new(world: &World<'_>, env: &'e MmEnv<'e>, res: &Reservations, req: PlanRequest) -> Result<Self, MmError> {
        let mut holders = BTreeMap::new();
        for v in &req.vehicles {
            for s in &v.seats {
                if let Some(c) = res.holder(v.id, s.index, req.now_ms) {
                    holders.insert((v.id, s.index), c);
                }
            }
        }
        let mut p = Self {
            env,
            c: Core {
                req,
                holders,
                epoch: world.epoch(),
                layers: Vec::new(),
                pts: Vec::new(),
                by_tile: BTreeMap::new(),
                vehs: Vec::new(),
                goal_pt: 0,
                goal: [0.0; 3],
                vmax: 1.0,
                foot_mps: 1.0,
                recs: FnvMap::default(),
                open: BinaryHeap::new(),
                trans: Vec::new(),
                pool: NodePool::default(),
                danger_cache: FnvMap::default(),
                error: None,
                cut_off: false,
            },
            phase: PhaseE::Search,
            work: 0,
            expansions: 0,
        };
        p.init(world)?;
        Ok(p)
    }

    /// The planner's reachability key, right after [`Self::new`] (round BOT-PERF-0b): two planners with equal keys
    /// on the same world find a plan or end in `NoPath` (or `WorkLimit`) alike, so a host may answer a repeated
    /// `NoPath` from an earlier one without searching again. `None` when this planner's outcome also depends on
    /// times the key leaves out.
    ///
    /// Why the key holds, edge by edge of [`Self::expand`]:
    /// - Set-up (`init`) is the only code that reads the request's positions, vehicles, holders and the goal: it
    ///   snaps them to polygons and turns them into transition points, board, stop and flight points. The key is
    ///   that result: each point's layer, polygon, role (target, goal, start mode, board / own point / stop of which
    ///   vehicle) and each usable vehicle's mode, layer, seats and flights, by polygon. A bot moved a few millimetres
    ///   inside its polygon, or a vehicle nobody of the agent's team may use moving anywhere, gives the same key.
    /// - Walking and driving edges (abstract graph, tile attachments, `end_cost`) exist by polygon and area cost
    ///   (`AreaCosts::poly`), both world data under `World::epoch`; positions only price them.
    /// - Danger and time weights price edges, they never drop one: the search closes every reachable node before it
    ///   reports `NoPath`, and the work that takes does not depend on the order, so `max_work` is keyed too.
    /// - The one edge a time can close is boarding a passenger seat whose driver is not seated yet: it is kept only
    ///   while the wait for the driver's ETA is within `max_wait_s` of the arrival, and the arrival time follows the
    ///   cost order (review BOT-PERF-0 N1). When every such driver is due within `max_wait_s` of now, the wait is
    ///   within it for any arrival (arrival >= now) and the edge is always there; otherwise `None`.
    pub fn reach_key(&self) -> Option<ReachKey> {
        let max_wait = ms(self.opts().max_wait_s);
        let now = self.c.req.now_ms;
        let mut w: Vec<u32> = Vec::with_capacity(8 + 8 * self.c.pts.len() + 8 * self.c.vehs.len());
        let opt = |x: Option<u32>| x.unwrap_or(u32::MAX);
        w.push(self.c.layers.len() as u32);
        for l in &self.c.layers {
            w.extend([l.ci as u32, u32::from(l.class.0), u32::from(l.hpa)]);
        }
        w.extend([self.c.pts.len() as u32, self.c.goal_pt]);
        for p in &self.c.pts {
            let flags = u32::from(p.target) | (u32::from(p.goal) << 1);
            w.extend([
                p.layer.map_or(u32::MAX, u32::from),
                p.gid,
                flags,
                opt(p.board.map(u32::from)),
                opt(p.at.map(u32::from)),
                opt(p.alight.map(|a| a.0)),
                opt(p.start.as_ref().map(|s| u32::from(s.0))),
            ]);
        }
        w.push(self.c.vehs.len() as u32);
        for v in &self.c.vehs {
            let ride = match (v.ride_seat, v.driver_ready) {
                (Some(_), Some(ready)) => {
                    if ready.saturating_sub(now) > max_wait {
                        return None;
                    }
                    1
                }
                _ => 0,
            };
            w.extend([
                v.mode.index() as u32,
                v.layer.map_or(u32::MAX, u32::from),
                u32::from(v.drive_seat.is_some()) | (ride << 1) | (u32::from(v.seated.is_some()) << 2),
                opt(v.at_pt),
                opt(v.board_pt),
                v.hops.len() as u32,
            ]);
            w.extend(v.hops.iter().map(|h| h.foot));
        }
        Some(ReachKey { epoch: self.c.epoch, max_work: self.opts().max_work, words: w })
    }

    /// The navmesh tiles a finished search closed nodes in (round BOT-PERF-1), sorted: each transition point's tile
    /// and both sides' tiles of each abstract vertex, by layer. After a `NoPath` these hold every polygon the search
    /// reached, so a world change whose tiles lie more than [`EXPLORED_REACH`] tiles from all of them cannot add an
    /// edge out of the explored region (see [`ReachKey::rebased`]). `None` when a walked layer has no abstract graph
    /// (its attachments search every tile).
    pub fn explored_tiles(&self, world: &World<'_>) -> Option<Vec<TileKey>> {
        if self.c.cut_off {
            // what the search would have closed: every tile of the start islands (round BOT-PERF-2)
            let layer = self.c.layers.first()?;
            let ci = layer.ci as u16;
            let starts: Vec<u32> = self
                .c
                .pts
                .iter()
                .filter(|p| p.start.is_some())
                .filter_map(|p| world.island(PolyRef { class: ci, id: p.gid }))
                .collect();
            let m = &world.meshes[layer.ci];
            let mut out: Vec<TileKey> = Vec::new();
            for s in m.slots.iter().filter(|s| s.live) {
                if (s.poly_base..s.poly_base + s.poly_count)
                    .any(|id| m.island.get(id as usize).is_some_and(|i| starts.contains(i)))
                {
                    out.push(s.key);
                }
            }
            out.sort_unstable_by_key(|k| (k.layer, k.tx, k.ty));
            out.dedup();
            return Some(out);
        }
        if self.c.layers.iter().any(|l| !l.hpa) {
            return None;
        }
        let mut out: Vec<TileKey> = Vec::new();
        for (&k, r) in &self.c.recs {
            if !r.closed {
                continue;
            }
            let (_, node) = split(k);
            if node & PT != 0 {
                let p = &self.c.pts[(node & !PT) as usize];
                if let Some(l) = p.layer {
                    out.push(TileKey { layer: self.c.layers[l as usize].layer_id, tx: p.tile.0, ty: p.tile.1 });
                }
                continue;
            }
            let l = (node >> 24) as usize;
            let v = node & 0x00FF_FFFF;
            let layer = &self.c.layers[l];
            let g = world.hpa_of(layer.ci)?;
            let e = g.ents.get((v / 2) as usize)?;
            for s in 0..2 {
                let t = e.side(s);
                out.push(TileKey { layer: layer.layer_id, tx: t.0, ty: t.1 });
            }
        }
        out.sort_unstable_by_key(|k| (k.layer, k.tx, k.ty));
        out.dedup();
        Some(out)
    }

    /// The planner without its environment, to go on later ([`MmSearch`]; round BOT-PERF-1).
    pub fn detach(self) -> MmSearch {
        let (refine, done) = match self.phase {
            PhaseE::Search => (None, false),
            PhaseE::Refine(plan, idx, _) => (Some((plan, idx)), false),
            PhaseE::Done => (None, true),
        };
        MmSearch { c: self.c, refine, done, work: self.work, expansions: self.expansions }
    }

    /// The request this planner was made for.
    pub fn request(&self) -> &PlanRequest {
        &self.c.req
    }

    fn opts(&self) -> &MmOptions {
        &self.c.req.options
    }

    fn agent(&self) -> Agent {
        self.c.req.agent
    }

    // ---------------------------------------------------------------- set-up

    fn layer_of(&mut self, world: &World<'_>, class: AgentClassId) -> Option<u8> {
        if let Some(i) = self.c.layers.iter().position(|l| l.class == class) {
            return Some(i as u8);
        }
        let ci = world.class_index(class).ok()?;
        let m = &world.meshes[ci];
        if m.slots.is_empty() {
            return None;
        }
        self.c.layers.push(Layer {
            ci,
            class,
            layer_id: m.class.layer,
            hpa: world.hpa_of(ci).is_some(),
            costs: AreaCosts::for_class(&m.class),
        });
        Some((self.c.layers.len() - 1) as u8)
    }

    /// A point on a layer near `p` within (plan radius, height), as a new transition point.
    fn snap(&mut self, world: &World<'_>, l: u8, p: P3, ext: [f64; 2]) -> Option<u32> {
        let class = self.c.layers[l as usize].class;
        let e = [ext[0] as f32, ext[0] as f32, ext[1] as f32];
        let np = world.nearest_in(class, p32(p), e).ok()?;
        let m = &world.meshes[self.c.layers[l as usize].ci];
        let tile = tile_key(m, np.poly.id);
        let pos = [np.pos[0] as f64, np.pos[1] as f64, np.pos[2] as f64];
        self.c.pts.push(Pt::new(Some(l), np.poly.id, pos, tile));
        Some((self.c.pts.len() - 1) as u32)
    }

    fn air_pt(&mut self, p: P3) -> u32 {
        self.c.pts.push(Pt::new(None, u32::MAX, p, (0, 0)));
        (self.c.pts.len() - 1) as u32
    }

    fn init(&mut self, world: &World<'_>) -> Result<(), MmError> {
        self.c.layers.clear();
        self.c.pts.clear();
        self.c.by_tile.clear();
        self.c.vehs.clear();
        self.c.recs.clear();
        self.c.open.clear();
        self.c.trans.clear();
        self.c.danger_cache.clear();
        self.c.error = None;
        self.c.cut_off = false;
        self.c.epoch = world.epoch();
        let agent = self.agent();
        let foot = self.layer_of(world, agent.foot).ok_or(MmError::UnknownClass)?;
        debug_assert_eq!(foot, 0);
        let foot_class = world.class(agent.foot).ok_or(MmError::UnknownClass)?;
        self.c.foot_mps = foot_class.speed_mmps.max(100) as f64 / 1000.0;
        let o = self.opts().clone();
        // The goal.
        self.c.goal = self.c.req.goal;
        let g = self.snap(world, 0, self.c.goal, o.snap).ok_or(MmError::OffMesh)?;
        self.c.pts[g as usize].goal = true;
        self.c.pts[g as usize].target = true;
        self.c.goal_pt = g;
        // The vehicles.
        let start = self.c.req.start;
        let start_vehicle = match start {
            Start::InVehicle { vehicle, .. } => Some(vehicle),
            _ => None,
        };
        let mut vmax = self.c.foot_mps;
        let vehicles = self.c.req.vehicles.clone();
        for v in &vehicles {
            if !v.alive {
                continue;
            }
            let mode = v.kind.mode();
            if agent.modes & mode.bit() == 0 || (v.team != 0 && v.team != agent.team) {
                continue;
            }
            let layer = match mode {
                Mode::Ground | Mode::Boat => match self.layer_of(world, v.class) {
                    Some(l) => Some(l),
                    None => continue,
                },
                _ => {
                    if self.env.field(v.class).is_none() || self.env.layer(v.class).is_none() {
                        continue;
                    }
                    None
                }
            };
            let seated = if start_vehicle == Some(v.id) {
                match start {
                    Start::InVehicle { seat, .. } => Some(seat),
                    _ => None,
                }
            } else {
                None
            };
            let spec = match v.kind {
                VehicleKind::Ground(s) | VehicleKind::Boat(s) => Some(s),
                _ => None,
            };
            let cruise = v.kind.top_speed() * o.cruise_permille as f64 / 1000.0;
            let may = match mode {
                Mode::Heli | Mode::Plane => agent.may_pilot,
                _ => agent.may_drive,
            };
            let free = |s: u8| {
                let seat = v.seat(s);
                seat.is_some_and(|x| x.occupant.is_none() || x.occupant == Some(agent.id))
                    && self.c.holders.get(&(v.id, s)).is_none_or(|c| c.agent == agent.id)
            };
            let drv = v.driver_seat().map(|s| s.index);
            let drive_seat = drv.filter(|&s| may && free(s));
            // Riding needs a driver: seated (someone else) or holding the driver's seat with an ETA.
            let driver_ready = drv.and_then(|s| {
                let seat = v.seat(s)?;
                match seat.occupant {
                    Some(o) if o != agent.id => Some(self.c.req.now_ms),
                    _ => self.c.holders.get(&(v.id, s)).filter(|c| c.agent != agent.id).map(|c| c.eta_ms),
                }
            });
            let mut ride: Vec<(u8, SeatRole)> = v
                .seats
                .iter()
                .filter(|s| s.role != SeatRole::Driver && free(s.index))
                .map(|s| (s.index, s.role))
                .collect();
            // A gunner's seat first (round BOT-45b: a rider takes the gun, as a player does), then passengers.
            ride.sort_by_key(|&(i, r)| (r != SeatRole::Gunner, i));
            let ride_seat = if driver_ready.is_some() { ride.first().copied() } else { None };
            if seated.is_none() && drive_seat.is_none() && ride_seat.is_none() {
                continue;
            }
            vmax = vmax.max(cruise.max(v.kind.top_speed()));
            // The vehicle's own value (the host's team need, round BOT-45b), else its class's.
            let w = o
                .vehicle_time_permille
                .iter()
                .find(|(id, _)| *id == v.id)
                .map(|&(_, w)| w)
                .or_else(|| o.class_time_permille.iter().find(|(c, _)| *c == v.class).map(|&(_, w)| w))
                .map_or(1000, |w| w.clamp(100, 1000)) as u64;
            self.c.vehs.push(Veh {
                v: v.clone(),
                w,
                mode,
                layer,
                cruise: cruise.max(0.5),
                spec,
                drive_seat,
                ride_seat,
                driver_ready,
                board_pt: None,
                at_pt: None,
                pred: v.pos,
                hops: Vec::new(),
                seated,
            });
        }
        self.c.vmax = vmax;
        // The start.
        self.place_start(world)?;
        // Board points and vehicle points.
        let start_pos = self.start_pos();
        for vi in 0..self.c.vehs.len() {
            self.place_vehicle(world, vi, start_pos);
        }
        // Stop points.
        self.place_stops(world);
        // Flights.
        for vi in 0..self.c.vehs.len() {
            if matches!(self.c.vehs[vi].mode, Mode::Heli | Mode::Plane) && self.c.vehs[vi].at_pt.is_some() {
                self.place_hops(world, vi);
            }
        }
        // Index the targets by tile.
        for (i, p) in self.c.pts.iter().enumerate() {
            if let (Some(l), true) = (p.layer, p.target) {
                self.c.by_tile.entry((l, p.tile.0, p.tile.1)).or_default().push(i as u32);
            }
        }
        // Seed the open list.
        let mut seeds = Vec::new();
        for (i, p) in self.c.pts.iter().enumerate() {
            if let Some((mode, t, d, _)) = &p.start {
                seeds.push((i as u32, *mode, *t, *d));
            }
        }
        if seeds.is_empty() {
            return Err(MmError::OffMesh);
        }
        // Round BOT-PERF-2: the goal is a foot point, and foot nodes are entered only at a start, at a vehicle's
        // stop (its alight point) or at the end of a flight; from there a search walks the foot layer, whose
        // abstract graph never leaves an island (islands follow the same usable links). When none of those entry
        // points lies on the goal's island, the search would close everything it can reach to report NoPath
        // (MP_012GR: up to 700 ms for a goal on an islet): answer NoPath at the first step instead.
        {
            let ci = self.c.layers[0].ci as u16;
            let isl = |gid: u32| world.island(PolyRef { class: ci, id: gid });
            let goal = isl(self.c.pts[self.c.goal_pt as usize].gid);
            let mut entries: Vec<u32> = seeds
                .iter()
                .filter(|&&(_, mode, _, _)| mode == FOOT)
                .map(|&(i, _, _, _)| i)
                .chain(self.c.pts.iter().filter_map(|p| p.alight.map(|a| a.0)))
                .chain(self.c.vehs.iter().flat_map(|v| v.hops.iter().map(|h| h.foot)))
                .collect();
            entries.sort_unstable();
            entries.dedup();
            let cut_off = goal.is_some()
                && entries.iter().all(|&i| {
                    let p = &self.c.pts[i as usize];
                    p.layer == Some(0) && isl(p.gid).is_some_and(|s| Some(s) != goal)
                });
            if cut_off {
                self.c.error = Some(MmError::NoPath);
                self.c.cut_off = true;
                return Ok(());
            }
        }
        for (i, mode, t, d) in seeds {
            let k = key(mode, PT | i);
            let g = self.cost_of(t, d);
            if self.c.recs.get(&k).is_none_or(|r| g < r.g) {
                self.c
                    .recs
                    .insert(k, Rec { g, time: t, wt: t, danger: d, parent: NO_KEY, via: Via::Start, closed: false });
                let h = self.h(self.c.pts[i as usize].pos);
                self.c.open.push(Reverse((g + h, g, k)));
            }
        }
        Ok(())
    }

    fn start_pos(&self) -> P3 {
        match self.c.req.start {
            Start::Foot(p) | Start::Swimming(p) => p,
            Start::InVehicle { vehicle, pos, .. } => {
                self.c.req.vehicles.iter().find(|v| v.id == vehicle).map_or(pos, |v| v.pos)
            }
            Start::Falling { pos, .. } => pos,
        }
    }

    fn mark_start(&mut self, i: u32, mode: u16, t: u64, d: u64, pre: Vec<PreLeg>) {
        self.c.pts[i as usize].start = Some((mode, t, d, pre));
    }

    fn place_start(&mut self, world: &World<'_>) -> Result<(), MmError> {
        let o = self.opts().clone();
        match self.c.req.start {
            Start::Foot(p) => match self.snap(world, 0, p, o.snap) {
                Some(s) => {
                    self.mark_start(s, FOOT, 0, 0, Vec::new());
                    self.place_crossing(world, s);
                }
                // Off the foot mesh (in the water at a hull or a quay, down a bank): swim to a foot point it can climb
                // onto (round FIX-T5-NAV; a snap 4 m up would put it back on the deck above it).
                None if o.cross_reach > 0.0 => self.place_climb_out(world, p)?,
                None => return Err(MmError::OffMesh),
            },
            Start::Swimming(p) => self.place_swim(world, p, Vec::new(), 0, 0)?,
            Start::Falling { pos, parachute } => self.place_fall(world, pos, parachute, None)?,
            Start::InVehicle { vehicle, seat, pos } => {
                let listed = self.c.req.vehicles.iter().find(|v| v.id == vehicle).cloned();
                let usable = self.c.vehs.iter().position(|v| v.v.id == vehicle && v.seated.is_some());
                match (listed, usable) {
                    (Some(_), Some(_)) => {} // placed with the vehicle (place_vehicle)
                    (Some(v), None) => {
                        // Destroyed, or not usable: bail out by its domain.
                        let chute = v.seat(seat).is_none_or(|s| s.parachute);
                        match v.kind.mode() {
                            Mode::Heli | Mode::Plane => self.place_fall(world, v.pos, chute, Some(vehicle))?,
                            Mode::Boat => self.place_swim(world, v.pos, Vec::new(), 0, 0)?,
                            _ => {
                                let s = self.snap(world, 0, v.pos, [8.0, 4.0]).ok_or(MmError::OffMesh)?;
                                let a = Action::Dismount { vehicle, seat };
                                let pre = vec![PreLeg {
                                    mode: Mode::Ground,
                                    from: v.pos,
                                    to: v.pos,
                                    time: ms(o.dismount_s),
                                    danger: 0,
                                    enter: Action::None,
                                    exit: a,
                                }];
                                self.mark_start(s, FOOT, ms(o.dismount_s), 0, pre);
                            }
                        }
                    }
                    (None, _) => {
                        // Not listed: judge by where the agent is.
                        if let Ok(np) = world.nearest_in(self.agent().foot, p32(pos), [3.0, 3.0, 400.0])
                            && pos[2] - (np.pos[2] as f64) > 5.0
                        {
                            self.place_fall(world, pos, true, Some(vehicle))?;
                        } else if let Some(s) = self.snap(world, 0, pos, [8.0, 4.0]) {
                            self.mark_start(s, FOOT, 0, 0, Vec::new());
                        } else {
                            self.place_swim(world, pos, Vec::new(), 0, 0)?;
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Start points reached by swimming from `p`: the nearest foot mesh point and the water layer's beach and dock
    /// land points within reach.
    fn place_swim(&mut self, world: &World<'_>, p: P3, pre: Vec<PreLeg>, t0: u64, d0: u64) -> Result<(), MmError> {
        let reach = self.opts().swim_reach;
        self.place_swim_within(world, p, reach, pre, t0, d0)
    }

    /// [`Self::place_swim`] with the shore looked for within `reach` metres in plan.
    fn place_swim_within(
        &mut self,
        world: &World<'_>,
        p: P3,
        reach: f64,
        pre: Vec<PreLeg>,
        t0: u64,
        d0: u64,
    ) -> Result<(), MmError> {
        let o = self.opts().clone();
        let mut cands: Vec<P3> = Vec::new();
        let r = reach as f32;
        if let Ok(np) = world.nearest_in(self.agent().foot, p32(p), [r, r, 6.0]) {
            cands.push([np.pos[0] as f64, np.pos[1] as f64, np.pos[2] as f64]);
        }
        for c in world.classes().iter() {
            for l in water::links(world, AgentClassId(c.id)) {
                if l.flags & XL_ALIGHT == 0 || (l.kind != XL_BEACH && l.kind != XL_DOCK) {
                    continue;
                }
                let land = water::mm(l.land);
                if d2(land, p) <= reach {
                    cands.push(land);
                }
            }
        }
        let mut any = false;
        for c in cands {
            let Some(s) = self.snap(world, 0, c, [3.0, 3.0]) else { continue };
            let to = self.c.pts[s as usize].pos;
            let t = ms(d2(p, to) / o.swim_speed.max(0.1));
            let d = self.seg_danger(Mode::Swim, p, to, t);
            let mut legs = pre.clone();
            legs.push(PreLeg {
                mode: Mode::Swim,
                from: p,
                to,
                time: t,
                danger: d,
                enter: if pre.is_empty() { Action::None } else { pre[pre.len() - 1].exit },
                exit: Action::Swim,
            });
            self.mark_start(s, FOOT, t0 + t, d0 + d, legs);
            any = true;
        }
        if any { Ok(()) } else { Err(MmError::OffMesh) }
    }

    /// A foot start off the foot mesh (round FIX-T5-NAV): a soldier that dropped off a deck into the sea, or down a
    /// river bank, has no foot point within the start snap (4 m across, 2 m up or down) and none it can climb back
    /// to; it swims (moves straight) to the nearest foot point within [`MmOptions::cross_reach`] at about its own
    /// height, or to a beach or dock landing point, and walks on from there.
    fn place_climb_out(&mut self, world: &World<'_>, p: P3) -> Result<(), MmError> {
        let reach = self.opts().cross_reach;
        self.place_swim_within(world, p, reach, Vec::new(), 0, 0)
    }

    /// Island crossings (round FIX-T5-NAV): a foot start `s` on an island the goal's island cannot be walked to
    /// from (a carrier's flight deck, an islet), when the goal's island is the larger, gets a second start: walk to
    /// the start island's point nearest the goal's island, swim across, walk on (BOT-39's crossing on DICE's
    /// pathdata graph, here on the navmesh). The search takes it when no walk or ride is cheaper.
    fn place_crossing(&mut self, world: &World<'_>, s: u32) {
        let o = self.opts().clone();
        if o.cross_reach <= 0.0 {
            return;
        }
        let ci = self.c.layers[0].ci as u16;
        let from = world.island(PolyRef { class: ci, id: self.c.pts[s as usize].gid });
        let to = world.island(PolyRef { class: ci, id: self.c.pts[self.c.goal_pt as usize].gid });
        let (Some(from), Some(to)) = (from, to) else { return };
        if from == to {
            return;
        }
        let foot = self.agent().foot;
        let found = match self.env.crossings {
            Some(c) => c.get(world, foot, from, to, &o, || island_crossing(world, foot, from, to, &o)),
            None => island_crossing(world, foot, from, to, &o),
        };
        let Some((exit, land)) = found else { return };
        let Some(l) = self.snap(world, 0, land, [3.0, 3.0]) else { return };
        let land = self.c.pts[l as usize].pos;
        let at = self.c.pts[s as usize].pos;
        // The walk to the edge at the foot speed in a straight line (a lower bound: its refined corridor is longer).
        let walk = ms(dist(at, exit) / self.c.foot_mps);
        let swim = ms(d2(exit, land) / o.swim_speed.max(0.1));
        let (dw, ds) = (self.seg_danger(Mode::Foot, at, exit, walk), self.seg_danger(Mode::Swim, exit, land, swim));
        let pre = vec![
            PreLeg {
                mode: Mode::Foot,
                from: at,
                to: exit,
                time: walk,
                danger: dw,
                enter: Action::None,
                exit: Action::Swim,
            },
            PreLeg {
                mode: Mode::Swim,
                from: exit,
                to: land,
                time: swim,
                danger: ds,
                enter: Action::Swim,
                exit: Action::Swim,
            },
        ];
        self.mark_start(l, FOOT, walk + swim, dw + ds, pre);
    }

    /// Start points reached by falling from `p`: a parachute onto the foot mesh (CW8's drift cone), else the ground
    /// below; over water, a splash and a swim.
    fn place_fall(&mut self, world: &World<'_>, p: P3, chute: bool, from: Option<u32>) -> Result<(), MmError> {
        let foot = self.agent().foot;
        let field = self.env.any_field();
        let jump = Action::Parachute { vehicle: from, drop: None };
        if chute
            && let Some(f) = field
            && let Some(l) = parachute_at(world, f, foot, p)
        {
            let to = [l.ground.pos[0] as f64, l.ground.pos[1] as f64, l.ground.pos[2] as f64];
            let s = self.snap(world, 0, to, [1.0, 1.0]).ok_or(MmError::OffMesh)?;
            let t = ms(l.fall_s as f64);
            let d = self.seg_danger(Mode::Parachute, p, to, t);
            let pre = vec![PreLeg { mode: Mode::Parachute, from: p, to, time: t, danger: d, enter: jump, exit: jump }];
            self.mark_start(s, FOOT, t, d, pre);
            return Ok(());
        }
        // The ground below (no parachute, or none possible here).
        if let Ok(np) = world.nearest_in(foot, p32(p), [4.0, 4.0, 1000.0]) {
            let to = [np.pos[0] as f64, np.pos[1] as f64, np.pos[2] as f64];
            let s = self.snap(world, 0, to, [1.0, 1.0]).ok_or(MmError::OffMesh)?;
            let h = (p[2] - to[2]).max(0.0);
            let t = if chute { ms(h / crate::air::links::DESCENT_RATE) } else { ms((2.0 * h / 9.81).sqrt()) };
            let d = self.seg_danger(Mode::Parachute, p, to, t);
            let pre = vec![PreLeg { mode: Mode::Parachute, from: p, to, time: t, danger: d, enter: jump, exit: jump }];
            self.mark_start(s, FOOT, t, d, pre);
            return Ok(());
        }
        // Water below: fall to the surface, swim.
        let z = field.map_or(0.0, |f| f.floor_z(p[0], p[1]).min(p[2]));
        let surf = [p[0], p[1], z.min(p[2])];
        let h = (p[2] - surf[2]).max(0.0);
        let t = if chute { ms(h / crate::air::links::DESCENT_RATE) } else { ms((2.0 * h / 9.81).sqrt()) };
        let pre =
            vec![PreLeg { mode: Mode::Parachute, from: p, to: surf, time: t, danger: 0, enter: jump, exit: jump }];
        self.place_swim(world, surf, pre, t, 0)
    }

    /// Where a vehicle is expected when the agent reaches it (constant velocity, capped), its board point and its
    /// own point.
    fn place_vehicle(&mut self, world: &World<'_>, vi: usize, start: P3) {
        let o = self.opts().clone();
        let v = self.c.vehs[vi].v.clone();
        let seated = self.c.vehs[vi].seated;
        let pred = if seated.is_some() {
            v.pos
        } else {
            let t = (d2(start, v.pos) / self.c.foot_mps).min(o.predict_max_s);
            [v.pos[0] + v.vel[0] * t, v.pos[1] + v.vel[1] * t, v.pos[2] + v.vel[2] * t]
        };
        self.c.vehs[vi].pred = pred;
        // Its own point.
        let at = match self.c.vehs[vi].layer {
            Some(l) => {
                let c = world.class(v.class).map_or(2.0, |c| c.radius_mm as f64 / 1000.0);
                let reach = if self.c.vehs[vi].mode == Mode::Boat { c + 6.0 } else { c + 3.0 };
                self.snap(world, l, pred, [reach, 4.0])
            }
            None => Some(self.air_pt(pred)),
        };
        let Some(at) = at else { return };
        self.c.pts[at as usize].at = Some(vi as u16);
        self.c.vehs[vi].at_pt = Some(at);
        if let Some(seat) = seated {
            let role = v.seat(seat).map_or(SeatRole::Passenger, |s| s.role);
            let mode = if role == SeatRole::Driver { 1 + 2 * vi as u16 } else { 2 + 2 * vi as u16 };
            self.mark_start(at, mode, 0, 0, Vec::new());
            // Getting out where it stands (ground vehicles; boats at beaches and docks only).
            if self.c.vehs[vi].mode == Mode::Ground
                && let Some(f) = self.snap(world, 0, self.c.pts[at as usize].pos, [5.0, 3.0])
            {
                self.c.pts[at as usize].alight = Some((f, Action::Dismount { vehicle: v.id, seat }));
            }
            return;
        }
        // The board point: beside the entry of the seat the agent would take.
        let seat = self.c.vehs[vi].drive_seat.or(self.c.vehs[vi].ride_seat.map(|s| s.0));
        let Some(info) = seat.and_then(|s| v.seat(s)).copied() else { return };
        let entry = v.to_world(pred, info.entry);
        let mut b = self.snap(world, 0, entry, [info.radius.max(0.5) + 1.0, 3.0]);
        if b.is_none() && self.c.vehs[vi].mode == Mode::Boat {
            // A boat off the foot mesh: the nearest boarding link of its class (a dock, a beach, a spawner seat).
            let mut best: Option<(f64, P3)> = None;
            for l in water::links(world, v.class) {
                if l.flags & XL_BOARD == 0 {
                    continue;
                }
                let d = d2(water::mm(l.water), pred);
                if d <= 15.0 && best.is_none_or(|x| d < x.0) {
                    best = Some((d, water::mm(l.land)));
                }
            }
            if let Some((_, land)) = best {
                b = self.snap(world, 0, land, [3.0, 3.0]);
            }
        }
        if let Some(b) = b {
            self.c.pts[b as usize].board = Some(vi as u16);
            self.c.pts[b as usize].target = true;
            self.c.vehs[vi].board_pt = Some(b);
        }
    }

    /// Stop points on the vehicle layers: near the goal (the nearest and two rings) and near the other vehicles'
    /// board points for ground vehicles; the water layer's beach and dock links for boats.
    fn place_stops(&mut self, world: &World<'_>) {
        let o = self.opts().clone();
        let mut done: Vec<u8> = Vec::new();
        for vi in 0..self.c.vehs.len() {
            let (Some(l), mode) = (self.c.vehs[vi].layer, self.c.vehs[vi].mode) else { continue };
            if done.contains(&l) {
                continue;
            }
            done.push(l);
            let class = self.c.layers[l as usize].class;
            if mode == Mode::Boat {
                let radius = world.class(class).map_or(2.0, |c| c.radius_mm as f64 / 1000.0);
                for (li, link) in water::links(world, class).iter().enumerate() {
                    if link.flags & XL_ALIGHT == 0 || (link.kind != XL_BEACH && link.kind != XL_DOCK) {
                        continue;
                    }
                    // Baked against the intact world: re-snapped onto the live layers (a destroyed pier drops out).
                    let Some(wp) = self.snap(world, l, water::mm(link.water), [radius + 2.0, 2.0]) else { continue };
                    let Some(fp) = self.snap(world, 0, water::mm(link.land), [3.0, 3.0]) else {
                        self.c.pts.pop();
                        continue;
                    };
                    let a = if link.kind == XL_BEACH {
                        Action::Beach { vehicle: 0, link: li as u32 }
                    } else {
                        Action::Dock { vehicle: 0, link: li as u32 }
                    };
                    self.c.pts[wp as usize].alight = Some((fp, a));
                    self.c.pts[wp as usize].target = true;
                }
                continue;
            }
            let radius = world.class(class).map_or(1.5, |c| c.radius_mm as f64 / 1000.0);
            let mut probes: Vec<(P3, [f64; 2])> = vec![(self.c.goal, [o.dismount_reach, 10.0])];
            for &r in &o.dismount_radii {
                for k in 0..o.dismount_dirs.max(1) {
                    let (s, c) = sin_cos(TWO_PI * k as f64 / o.dismount_dirs.max(1) as f64);
                    probes.push(([self.c.goal[0] + r * c, self.c.goal[1] + r * s, self.c.goal[2]], [6.0, 8.0]));
                }
            }
            for wj in 0..self.c.vehs.len() {
                if let Some(b) = self.c.vehs[wj].board_pt
                    && self.c.vehs[wj].layer != Some(l)
                {
                    probes.push((self.c.pts[b as usize].pos, [20.0, 6.0]));
                }
            }
            let mut seen: Vec<u32> = Vec::new();
            for (p, ext) in probes {
                let Some(sp) = self.snap(world, l, p, ext) else { continue };
                let gid = self.c.pts[sp as usize].gid;
                if seen.contains(&gid) {
                    self.c.pts.pop();
                    continue;
                }
                let q = self.c.pts[sp as usize].pos;
                let Some(fp) = self.snap(world, 0, q, [radius + 2.5, 3.0]) else {
                    self.c.pts.remove(sp as usize);
                    continue;
                };
                seen.push(gid);
                self.c.pts[sp as usize].alight = Some((fp, Action::Dismount { vehicle: 0, seat: 0 }));
                self.c.pts[sp as usize].target = true;
            }
        }
    }

    /// The flights of an aircraft: to every landing spot (helicopters) or landing lane (aeroplanes) with the foot
    /// mesh beside it, to every drop zone and over the goal with a parachute (when the seat has one).
    fn place_hops(&mut self, world: &World<'_>, vi: usize) {
        let o = self.opts().clone();
        let foot = self.agent().foot;
        let v = self.c.vehs[vi].v.clone();
        let Some(field) = self.env.field(v.class) else { return };
        let Some(layer) = self.env.layer(v.class) else { return };
        let from = self.c.vehs[vi].pred;
        let seat = self.c.vehs[vi].seated.or(self.c.vehs[vi].drive_seat).or(self.c.vehs[vi].ride_seat.map(|s| s.0));
        let chute = seat.and_then(|s| v.seat(s)).is_some_and(|s| s.parachute);
        // In the air: at or above the flight floor (parked aircraft sit under it).
        let airborne = from[2] >= field.floor_z(from[0], from[1]) - 1.0;
        let walk = self.c.foot_mps;
        let mut hops: Vec<(u32, Hop)> = Vec::new();
        let jumps = if chute { parachute_links(world, field, foot) } else { Vec::new() };
        let over_goal = if chute {
            let z = field.floor_z(self.c.goal[0], self.c.goal[1]) + o.jump_agl;
            parachute_at(world, field, foot, [self.c.goal[0], self.c.goal[1], z.min(field.ceiling())])
        } else {
            None
        };
        match layer {
            AirLayer::Heli(_) => {
                let spec = match v.kind {
                    VehicleKind::Heli(s) => s,
                    _ => return,
                };
                let agl = if o.use_danger { 10.0 } else { spec.cruise_m };
                let takeoff = if airborne { 0.0 } else { o.heli_takeoff_s };
                let fly_z = |p: P3| field.floor_z(p[0], p[1]) + agl;
                let fly_time = |a: P3, b: P3| {
                    let dz = (fly_z(b) - fly_z(a)).abs();
                    (d2(a, b) / spec.speed.max(1.0)).max(dz / spec.vrate.max(0.5))
                };
                let a0 = [from[0], from[1], if airborne { from[2] } else { fly_z(from) }];
                for (si, s) in field.spots.iter().enumerate() {
                    let sp = water::mm(s.pos);
                    if d2(sp, from) < 20.0 {
                        continue;
                    }
                    let r = o.pickup_reach as f32;
                    let Ok(np) = world.nearest_in(foot, p32(sp), [r, r, 5.0]) else { continue };
                    let fpos = [np.pos[0] as f64, np.pos[1] as f64, np.pos[2] as f64];
                    let b = [sp[0], sp[1], fly_z(sp)];
                    let f = fly_time(a0, b);
                    let fly = ms(takeoff + f + o.heli_landing_s);
                    let fly_d = self.seg_danger(Mode::Heli, a0, b, ms(f))
                        + self.point_danger(Mode::Heli, b, ms(o.heli_landing_s + takeoff));
                    let wt = ms(o.dismount_s + d2(sp, fpos) / walk);
                    let fp = match self.snap(world, 0, fpos, [1.0, 1.0]) {
                        Some(x) => x,
                        None => continue,
                    };
                    hops.push((
                        fp,
                        Hop {
                            foot: fp,
                            air_end: sp,
                            route: vec![from, a0, b, sp],
                            time: fly + wt,
                            fly,
                            danger: fly_d,
                            fly_danger: fly_d,
                            exit: Action::Land { vehicle: v.id, spot: Some(si as u32), lane: None },
                            fall: None,
                            takeoff: Action::TakeOff { vehicle: v.id, lane: None },
                        },
                    ));
                }
                let jl: Vec<(Option<u32>, ParachuteLink)> =
                    jumps.iter().map(|l| (Some(l.drop), *l)).chain(over_goal.map(|l| (None, l))).collect();
                for (drop, l) in jl {
                    let exit = [l.air[0] as f64, l.air[1] as f64, l.air[2] as f64];
                    let land = [l.ground.pos[0] as f64, l.ground.pos[1] as f64, l.ground.pos[2] as f64];
                    let f = fly_time(a0, exit);
                    let fly = ms(takeoff + f);
                    let fall = ms(l.fall_s as f64);
                    let fly_d = self.seg_danger(Mode::Heli, a0, exit, ms(f));
                    let fall_d = self.seg_danger(Mode::Parachute, exit, land, fall);
                    let Some(fp) = self.snap(world, 0, land, [1.0, 1.0]) else { continue };
                    hops.push((
                        fp,
                        Hop {
                            foot: fp,
                            air_end: exit,
                            route: vec![from, a0, exit],
                            time: fly + fall,
                            fly,
                            danger: fly_d + fall_d,
                            fly_danger: fly_d,
                            exit: Action::Parachute { vehicle: Some(v.id), drop },
                            fall: Some((land, fall)),
                            takeoff: Action::TakeOff { vehicle: v.id, lane: None },
                        },
                    ));
                }
            }
            AirLayer::Plane(pl) => {
                let spec = pl.spec;
                // Take-off: the lane starting nearest the aircraft (within 60 m), unless it is airborne.
                let mut lane: Option<(f64, usize)> = None;
                if !airborne {
                    for (li, ln) in field.lanes.iter().enumerate() {
                        if ln.kind != LANE_TAKEOFF {
                            continue;
                        }
                        let d = d2(water::mm(ln.start), from);
                        if d <= 60.0 && lane.is_none_or(|x| d < x.0) {
                            lane = Some((d, li));
                        }
                    }
                    if lane.is_none() {
                        return;
                    }
                }
                let (t0, out, toff) = match lane {
                    Some((_, li)) => {
                        let ln = &field.lanes[li];
                        let (s, e, out) = (water::mm(ln.start), water::mm(ln.end), water::mm(ln.outer));
                        let t = dist(s, e) / (0.5 * spec.speed) + dist(e, out) / spec.speed;
                        (t, out, Action::TakeOff { vehicle: v.id, lane: Some(li as u32) })
                    }
                    None => (0.0, from, Action::TakeOff { vehicle: v.id, lane: None }),
                };
                let cruise = |p: P3| field.floor_z(p[0], p[1]) + spec.cruise_agl;
                let a0 = [out[0], out[1], out[2].max(cruise(out))];
                for (li, ln) in field.lanes.iter().enumerate() {
                    if ln.kind != LANE_LANDING {
                        continue;
                    }
                    let (s, e, ap) = (water::mm(ln.start), water::mm(ln.end), water::mm(ln.outer));
                    let Some(fp) = self.snap(world, 0, e, [30.0, 5.0]) else { continue };
                    let fpos = self.c.pts[fp as usize].pos;
                    let air =
                        1.15 * dist(a0, ap) / spec.speed + dist(ap, s) / spec.speed + dist(s, e) / (0.5 * spec.speed);
                    let fly = ms(t0 + air);
                    let fly_d = self.seg_danger(Mode::Plane, a0, ap, ms(air));
                    let wt = ms(o.dismount_s + d2(e, fpos) / walk);
                    hops.push((
                        fp,
                        Hop {
                            foot: fp,
                            air_end: e,
                            route: vec![from, out, a0, ap, s, e],
                            time: fly + wt,
                            fly,
                            danger: fly_d,
                            fly_danger: fly_d,
                            exit: Action::Land { vehicle: v.id, spot: None, lane: Some(li as u32) },
                            fall: None,
                            takeoff: toff,
                        },
                    ));
                }
                let jl: Vec<(Option<u32>, ParachuteLink)> =
                    jumps.iter().map(|l| (Some(l.drop), *l)).chain(over_goal.map(|l| (None, l))).collect();
                for (drop, l) in jl {
                    let exit = [
                        l.air[0] as f64,
                        l.air[1] as f64,
                        (l.air[2] as f64).max(cruise([l.air[0] as f64, l.air[1] as f64, 0.0])),
                    ];
                    let land = [l.ground.pos[0] as f64, l.ground.pos[1] as f64, l.ground.pos[2] as f64];
                    let air = 1.15 * dist(a0, exit) / spec.speed;
                    let fly = ms(t0 + air);
                    let fall = ms((exit[2] - land[2]).max(0.0) / crate::air::links::DESCENT_RATE);
                    let fly_d = self.seg_danger(Mode::Plane, a0, exit, ms(air));
                    let fall_d = self.seg_danger(Mode::Parachute, exit, land, fall);
                    let Some(fp) = self.snap(world, 0, land, [1.0, 1.0]) else { continue };
                    hops.push((
                        fp,
                        Hop {
                            foot: fp,
                            air_end: exit,
                            route: vec![from, out, a0, exit],
                            time: fly + fall,
                            fly,
                            danger: fly_d + fall_d,
                            fly_danger: fly_d,
                            exit: Action::Parachute { vehicle: Some(v.id), drop },
                            fall: Some((land, fall)),
                            takeoff: toff,
                        },
                    ));
                }
            }
        }
        self.c.vehs[vi].hops = hops.into_iter().map(|(_, h)| h).collect();
    }

    // ---------------------------------------------------------------- costs

    fn cost_of(&self, time: u64, danger: u64) -> u64 {
        time * self.opts().time_weight as u64 / 1000 + danger
    }

    fn h(&self, p: P3) -> u64 {
        let o = self.opts();
        // The cheapest time per metre: the fastest mode at the smallest weight (admissible).
        let wmin = self.c.vehs.iter().map(|v| v.w).min().unwrap_or(1000).min(1000) as f64 / 1000.0;
        let t = mm(dist(p, self.c.goal)) as f64 / self.c.vmax.max(0.1) * wmin;
        (t * o.time_weight as f64 / 1000.0 * o.heuristic_weight as f64 / 1000.0) as u64
    }

    /// Weighted danger of spending `t` ms on the segment a-b in `mode` (sampled every `danger_step_m`).
    fn seg_danger(&self, mode: Mode, a: P3, b: P3, t: u64) -> u64 {
        let o = self.opts();
        let w = o.danger_weight[mode.index()] as u64;
        if !o.use_danger || w == 0 || t == 0 {
            return 0;
        }
        let n = ((dist(a, b) / o.danger_step_m.max(0.5)).ceil() as usize).max(1);
        let mut sum = 0u64;
        for k in 0..n {
            let u = (k as f64 + 0.5) / n as f64;
            let p = [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u];
            sum += self.env.danger.cost_per_mille(mode, p) as u64;
        }
        t * sum / n as u64 / 1000 * w / 1000
    }

    fn point_danger(&self, mode: Mode, p: P3, t: u64) -> u64 {
        let o = self.opts();
        let w = o.danger_weight[mode.index()] as u64;
        if !o.use_danger || w == 0 || t == 0 {
            return 0;
        }
        t * self.env.danger.cost_per_mille(mode, p) as u64 / 1000 * w / 1000
    }

    fn mode_layer(&self, mode: u16) -> Option<u8> {
        if mode == FOOT { Some(0) } else { self.c.vehs[((mode - 1) / 2) as usize].layer }
    }

    fn mode_kind(&self, mode: u16) -> Mode {
        if mode == FOOT { Mode::Foot } else { self.c.vehs[((mode - 1) / 2) as usize].mode }
    }

    /// Speed of a mode on its layer, m/s (= mm per ms).
    fn mode_speed(&self, mode: u16) -> f64 {
        if mode == FOOT { self.c.foot_mps } else { self.c.vehs[((mode - 1) / 2) as usize].cruise }
    }

    fn node_pos(&self, world: &World<'_>, node: u32) -> P3 {
        if node & PT != 0 {
            return self.c.pts[(node & !PT) as usize].pos;
        }
        let l = (node >> 24) as usize;
        let v = node & 0x00FF_FFFF;
        let g = world.hpa_of(self.c.layers[l].ci).expect("abstract graph");
        g.ents[(v / 2) as usize].pos(v % 2)
    }

    // ---------------------------------------------------------------- attachments

    /// Forward attachments of a point: the abstract vertices of its tile and the targets in it (every target of the
    /// layer when the layer has no abstract graph), with costs from one Dijkstra inside the tile.
    fn ensure_fwd(&mut self, world: &World<'_>, i: u32) {
        if self.c.pts[i as usize].fwd.is_some() {
            return;
        }
        let p = self.c.pts[i as usize].clone();
        let Some(l) = p.layer else {
            self.c.pts[i as usize].fwd = Some(Vec::new());
            return;
        };
        let layer = self.c.layers[l as usize].clone();
        let m = &world.meshes[layer.ci];
        let out = if world.is_valid(crate::PolyRef { class: layer.ci as u16, id: p.gid }) {
            let tiles = if layer.hpa { Tiles::One(m.by_tile[&p.tile]) } else { Tiles::All };
            let mut s = PolySearch::new(&mut self.c.pool, m, layer.ci, p.gid, p.pos, None, tiles, false, &layer.costs);
            let mut b = u64::MAX;
            s.run(world, &mut self.c.pool, &layer.costs, &mut b);
            self.work += s.expanded;
            let mut out = Vec::new();
            if layer.hpa {
                let g = world.hpa_of(layer.ci).expect("abstract graph");
                for &v in g.tile_verts.get(&p.tile).map(Vec::as_slice).unwrap_or(&[]) {
                    let e = &g.ents[(v / 2) as usize];
                    if let Some(gid) = side_gid(m, e.side(v % 2))
                        && let Some(c) = self.end_cost(world, &layer, gid, e.pos(v % 2))
                    {
                        out.push((vert(l, v), c));
                    }
                }
            }
            for (j, q) in self.c.pts.iter().enumerate() {
                if j as u32 == i || q.layer != Some(l) || !q.target || (layer.hpa && q.tile != p.tile) {
                    continue;
                }
                if let Some(c) = self.end_cost(world, &layer, q.gid, q.pos) {
                    out.push((PT | j as u32, c));
                }
            }
            out
        } else {
            Vec::new()
        };
        self.c.pts[i as usize].fwd = Some(out);
    }

    fn end_cost(&self, world: &World<'_>, layer: &Layer, gid: u32, pos: P3) -> Option<u64> {
        if !self.c.pool.seen(gid) {
            return None;
        }
        let m = &world.meshes[layer.ci];
        let (q, _, _) = poly_rec(world, m, gid)?;
        let f = layer.costs.poly(q.area, q.flags, q.part)?;
        Some(self.c.pool.g[gid as usize] + mm(dist(self.c.pool.pos[gid as usize], pos)) * f as u64 / 1000)
    }

    /// Reverse attachments of the targets of one tile: the cost from each of the tile's abstract vertices to them.
    fn ensure_rev(&mut self, world: &World<'_>, l: u8, tile: (i32, i32)) {
        let Some(list) = self.c.by_tile.get(&(l, tile.0, tile.1)).cloned() else { return };
        let layer = self.c.layers[l as usize].clone();
        let m = &world.meshes[layer.ci];
        let Some(g) = world.hpa_of(layer.ci) else { return };
        for i in list {
            if self.c.pts[i as usize].rev.is_some() {
                continue;
            }
            let p = self.c.pts[i as usize].clone();
            let mut out = Vec::new();
            if world.is_valid(crate::PolyRef { class: layer.ci as u16, id: p.gid }) {
                let si = m.by_tile[&p.tile];
                let mut s = PolySearch::new(
                    &mut self.c.pool,
                    m,
                    layer.ci,
                    p.gid,
                    p.pos,
                    None,
                    Tiles::One(si),
                    true,
                    &layer.costs,
                );
                let mut b = u64::MAX;
                s.run(world, &mut self.c.pool, &layer.costs, &mut b);
                self.work += s.expanded;
                for &v in g.tile_verts.get(&p.tile).map(Vec::as_slice).unwrap_or(&[]) {
                    let e = &g.ents[(v / 2) as usize];
                    if let Some(gid) = side_gid(m, e.side(v % 2))
                        && let Some(c) = self.end_cost(world, &layer, gid, e.pos(v % 2))
                    {
                        out.push((v, c));
                    }
                }
            }
            self.c.pts[i as usize].rev = Some(out);
        }
    }

    // ---------------------------------------------------------------- search

    #[allow(clippy::too_many_arguments)]
    fn relax(&mut self, from: u64, rec: Rec, to: u64, (dt, w): (u64, u64), dd: u64, via: Via, pos: P3) {
        let time = rec.time + dt;
        let wt = rec.wt + dt * w / 1000;
        let danger = rec.danger + dd;
        let g = self.cost_of(wt, danger);
        if let Some(r) = self.c.recs.get(&to)
            && (r.closed || g >= r.g)
        {
            return;
        }
        self.c.recs.insert(to, Rec { g, time, wt, danger, parent: from, via, closed: false });
        let h = self.h(pos);
        self.c.open.push(Reverse((g + h, g, to)));
    }

    fn move_cost(&mut self, world: &World<'_>, from: u64, rec: Rec, to_node: u32, cost_mm: u64, pos: P3) {
        let (mode, _) = split(from);
        let to_pos = self.node_pos(world, to_node);
        let speed = self.mode_speed(mode);
        let mut t = (cost_mm as f64 / speed).round() as u64;
        if mode != FOOT
            && let Some(spec) = self.c.vehs[((mode - 1) / 2) as usize].spec
            && rec.parent != NO_KEY
            && split(rec.parent).0 == mode
        {
            let pp = self.node_pos(world, split(rec.parent).1);
            t += ms(corner_loss(&spec, speed, pp, pos, to_pos));
        }
        let kind = self.mode_kind(mode);
        let dk = (from.min(key(mode, to_node)), from.max(key(mode, to_node)), kind as u8);
        let d = match self.c.danger_cache.get(&dk) {
            Some(&d) => d * t / 1000,
            None => {
                // Danger per second of this edge (weighted, per mille), cached.
                let per = self.seg_danger(kind, pos, to_pos, 1_000_000) / 1000;
                self.c.danger_cache.insert(dk, per);
                per * t / 1000
            }
        };
        let w = if mode == FOOT { 1000 } else { self.c.vehs[((mode - 1) / 2) as usize].w };
        self.relax(from, rec, key(mode, to_node), (t, w), d, Via::Move, to_pos);
    }

    /// Adds the edges out of `k`. Contract with [`Self::reach_key`] (round BOT-PERF-0b): whether an edge exists here
    /// may depend only on what set-up recorded in the key (points, their polygons and roles, the usable vehicles'
    /// seats and flights) and on world data under `World::epoch`; positions, times and danger may only price it.
    /// The one exception, the ride wait for a driver's ETA, is handled in `reach_key`. A new gate needs a key word.
    fn expand(&mut self, world: &World<'_>, k: u64, rec: Rec) {
        let (mode, node) = split(k);
        let pos = self.node_pos(world, node);
        let ml = self.mode_layer(mode);
        if node & PT == 0 {
            let l = (node >> 24) as u8;
            let v = node & 0x00FF_FFFF;
            let ci = self.c.layers[l as usize].ci;
            let (succ, tile) = {
                let g = world.hpa_of(ci).expect("abstract graph");
                let mut s: Vec<(u32, u64)> = g.adj(v).iter().map(|&(_, t, c)| (vert(l, t), c as u64)).collect();
                if let Some(c) = g.crossing(world, v) {
                    s.push((vert(l, v ^ 1), c));
                }
                let sd = g.ents[(v / 2) as usize].side(v % 2);
                (s, (sd.0, sd.1))
            };
            for (n, c) in succ {
                self.move_cost(world, k, rec, n, c, pos);
            }
            self.ensure_rev(world, l, tile);
            if let Some(list) = self.c.by_tile.get(&(l, tile.0, tile.1)).cloned() {
                for j in list {
                    let c = self.c.pts[j as usize].rev.as_ref().and_then(|r| r.iter().find(|x| x.0 == v).map(|x| x.1));
                    if let Some(c) = c {
                        self.move_cost(world, k, rec, PT | j, c, pos);
                    }
                }
            }
            return;
        }
        let i = node & !PT;
        let pl = self.c.pts[i as usize].layer;
        if pl.is_some() && pl == ml {
            self.ensure_fwd(world, i);
            let f = self.c.pts[i as usize].fwd.clone().unwrap_or_default();
            for (n, c) in f {
                self.move_cost(world, k, rec, n, c, pos);
            }
        }
        let o = self.opts().clone();
        // Boarding.
        if mode == FOOT
            && let Some(vi) = self.c.pts[i as usize].board
        {
            let vh = self.c.vehs[vi as usize].clone();
            if let Some(at) = vh.at_pt {
                let start_loss = vh.spec.map_or(0.0, |s| vh.cruise / (2.0 * s.accel.max(0.1)));
                let arrive = self.c.req.now_ms + rec.time;
                let mut opts: Vec<(u16, u8, SeatRole, u64)> = Vec::new();
                if let Some(s) = vh.drive_seat {
                    opts.push((1 + 2 * vi, s, SeatRole::Driver, 0));
                }
                if let (Some((s, role)), Some(ready)) = (vh.ride_seat, vh.driver_ready) {
                    let wait = ready.saturating_sub(arrive);
                    if wait <= ms(o.max_wait_s) {
                        opts.push((2 + 2 * vi, s, role, wait));
                    }
                }
                for (m2, seat, role, wait) in opts {
                    let t = wait + ms(o.mount_s + start_loss);
                    let d = self.point_danger(Mode::Foot, pos, wait + ms(o.mount_s));
                    let a = Action::Board { vehicle: vh.v.id, seat, role, wait_s: wait as f64 / 1000.0 };
                    self.c.trans.push(TransRec { action: a, hop: None, seat: Some((seat, role)) });
                    let ti = (self.c.trans.len() - 1) as u32;
                    let to = self.c.pts[at as usize].pos;
                    self.relax(k, rec, key(m2, PT | at), (t, 1000), d, Via::Trans(ti), to);
                }
            }
        }
        if mode != FOOT {
            let vi = ((mode - 1) / 2) as usize;
            let vh = self.c.vehs[vi].clone();
            let seat =
                if mode % 2 == 1 { vh.drive_seat.or(vh.seated) } else { vh.ride_seat.map(|s| s.0).or(vh.seated) };
            // Getting out at a stop point of this vehicle's layer.
            if let Some((fp, a)) = self.c.pts[i as usize].alight
                && pl.is_some()
                && pl == vh.layer
            {
                let stop_loss = vh.spec.map_or(0.0, |s| vh.cruise / (2.0 * s.decel.max(0.1)));
                let t = ms(o.dismount_s + stop_loss);
                let d = self.point_danger(vh.mode, pos, ms(o.dismount_s));
                let a = match a {
                    Action::Dismount { .. } => Action::Dismount { vehicle: vh.v.id, seat: seat.unwrap_or(0) },
                    Action::Beach { link, .. } => Action::Beach { vehicle: vh.v.id, link },
                    Action::Dock { link, .. } => Action::Dock { vehicle: vh.v.id, link },
                    x => x,
                };
                self.c.trans.push(TransRec { action: a, hop: None, seat: None });
                let ti = (self.c.trans.len() - 1) as u32;
                let to = self.c.pts[fp as usize].pos;
                self.relax(k, rec, key(FOOT, PT | fp), (t, 1000), d, Via::Trans(ti), to);
            }
            // Flights.
            if self.c.pts[i as usize].at == Some(vi as u16) {
                for (hi, h) in vh.hops.iter().enumerate() {
                    self.c.trans.push(TransRec { action: h.exit, hop: Some((vi as u16, hi as u32)), seat: None });
                    let ti = (self.c.trans.len() - 1) as u32;
                    let to = self.c.pts[h.foot as usize].pos;
                    self.relax(k, rec, key(FOOT, PT | h.foot), (h.time, 1000), h.danger, Via::Trans(ti), to);
                }
            }
        }
    }

    /// Do up to `budget` units of work (search expansions and attachment polygon expansions; refinement work
    /// after). `None`: not finished.
    pub fn step(&mut self, world: &World<'_>, budget: u64) -> Option<Result<MmPlan, MmError>> {
        if let Some(e) = self.c.error {
            return Some(Err(e));
        }
        if world.epoch() != self.c.epoch {
            self.phase = PhaseE::Search;
            self.work = 0;
            self.expansions = 0;
            if let Err(e) = self.init(world) {
                self.c.error = Some(e);
                return Some(Err(e));
            }
        }
        let mut budget = budget.max(1);
        loop {
            match &mut self.phase {
                PhaseE::Search => {
                    let start = self.work;
                    loop {
                        if self.work - start >= budget {
                            return None;
                        }
                        if self.work >= self.opts().max_work {
                            self.c.error = Some(MmError::WorkLimit);
                            return Some(Err(MmError::WorkLimit));
                        }
                        let Some(Reverse((_f, g, k))) = self.c.open.pop() else {
                            self.c.error = Some(MmError::NoPath);
                            return Some(Err(MmError::NoPath));
                        };
                        let Some(rec) = self.c.recs.get(&k).copied() else { continue };
                        if rec.closed || rec.g != g {
                            continue;
                        }
                        self.c.recs.get_mut(&k).expect("record").closed = true;
                        self.work += 1;
                        self.expansions += 1;
                        let (mode, node) = split(k);
                        if mode == FOOT && node == PT | self.c.goal_pt {
                            let plan = self.build(world, k);
                            let used = self.work - start;
                            budget = budget.saturating_sub(used);
                            let first = match self.opts().refine {
                                Refine::None => plan.legs.len(),
                                _ => 0,
                            };
                            self.phase = PhaseE::Refine(Box::new(plan), first, None);
                            break;
                        }
                        self.expand(world, k, rec);
                    }
                }
                PhaseE::Refine(plan, idx, cur) => {
                    let refine = self.c.req.options.refine;
                    let done_with = |plan: &MmPlan, idx: usize| -> bool {
                        if idx >= plan.legs.len() {
                            return true;
                        }
                        match refine {
                            Refine::None => true,
                            Refine::All => false,
                            // The first leg, and past it while legs are already refined (swims and falls).
                            Refine::First => {
                                idx > 0 && plan.legs[..idx].iter().any(|l| !matches!(l.geometry, Geometry::Points(_)))
                            }
                        }
                    };
                    if done_with(plan, *idx) {
                        let p = (**plan).clone();
                        self.phase = PhaseE::Done;
                        return Some(Ok(p));
                    }
                    if !matches!(plan.legs[*idx].geometry, Geometry::Lazy) {
                        *idx += 1;
                        continue;
                    }
                    if cur.is_none() {
                        *cur = Some(Box::new(LegRefiner::new(
                            world,
                            self.env,
                            &plan.legs[*idx],
                            &self.c.req.options,
                            &self.c.req.vehicles,
                        )));
                    }
                    let r = cur.as_mut().expect("refiner");
                    let before = r.work;
                    let out = r.step(world, budget);
                    let used = r.work - before;
                    self.work += used;
                    budget = budget.saturating_sub(used.max(1));
                    let geo = out?;
                    let leg = &mut plan.legs[*idx];
                    if let Geometry::Foot(p) = &geo {
                        leg.actions = super::refine::actions_of(p);
                    }
                    leg.geometry = geo;
                    *idx += 1;
                    *cur = None;
                    if budget == 0 {
                        return None;
                    }
                }
                PhaseE::Done => return Some(Err(MmError::NoPath)),
            }
        }
    }

    /// Plan to completion.
    pub fn run(&mut self, world: &World<'_>) -> Result<MmPlan, MmError> {
        loop {
            if let Some(r) = self.step(world, u64::MAX / 4) {
                return r;
            }
        }
    }

    // ---------------------------------------------------------------- legs

    #[allow(clippy::too_many_arguments)]
    fn point_leg(mode: Mode, from: P3, to: P3, enter: Action, exit: Action, t0: u64, t1: u64, danger: u64) -> Leg {
        Leg {
            mode,
            class: None,
            vehicle: None,
            seat: None,
            role: None,
            start: from,
            end: to,
            route: vec![from, to],
            tiles: Vec::new(),
            enter,
            exit,
            t_start: t0 as f64 / 1000.0,
            eta: t1 as f64 / 1000.0,
            danger: danger as f64 / 1000.0,
            end_yaw: None,
            geometry: Geometry::Points(vec![from, to]),
            actions: Vec::new(),
        }
    }

    fn build(&self, world: &World<'_>, goal: u64) -> MmPlan {
        let mut chain: Vec<(u64, Rec)> = Vec::new();
        let mut at = goal;
        while at != NO_KEY {
            let r = self.c.recs[&at];
            chain.push((at, r));
            at = r.parent;
        }
        chain.reverse();
        let now = self.c.req.now_ms;
        let mut legs: Vec<Leg> = Vec::new();
        // Legs before the start point (a swim, a fall).
        let (k0, r0) = chain[0];
        let sp = &self.c.pts[(split(k0).1 & !PT) as usize];
        let (mut t_acc, mut d_acc, mut enter) = (0u64, 0u64, Action::None);
        if let Some((_, _, _, pre)) = &sp.start {
            for pl in pre {
                let mut leg =
                    Self::point_leg(pl.mode, pl.from, pl.to, pl.enter, pl.exit, t_acc, t_acc + pl.time, pl.danger);
                if pl.mode == Mode::Foot {
                    // A crossing's walk to its island's edge: refined on the foot mesh like any foot leg.
                    leg.class = Some(self.agent().foot);
                    leg.geometry = Geometry::Lazy;
                }
                legs.push(leg);
                t_acc += pl.time;
                d_acc += pl.danger;
                enter = pl.exit;
            }
        }
        let mut cur = self.open_leg(world, k0, r0, d_acc, enter);
        let mut claims = Vec::new();
        let mut meets = Vec::new();
        for w in chain.windows(2) {
            let ((pk, pr), (ck, cr)) = (w[0], w[1]);
            let Via::Trans(ti) = cr.via else {
                cur.add(self, world, ck, cr);
                continue;
            };
            let tr = &self.c.trans[ti as usize];
            let mut next_d0 = pr.danger;
            if let Some((vi, hi)) = tr.hop {
                // A flight: the leg that held the aircraft's point becomes the flight (and a fall after a jump).
                let h = &self.c.vehs[vi as usize].hops[hi as usize];
                let mut air = cur.finish();
                air.route = h.route.clone();
                air.start = h.route[0];
                air.end = h.air_end;
                air.exit = h.exit;
                air.eta = (pr.time + h.fly) as f64 / 1000.0;
                air.danger = (pr.danger - cur.d0 + h.fly_danger) as f64 / 1000.0;
                air.actions = vec![(0, h.takeoff)];
                air.tiles.clear();
                air.end_yaw = None;
                legs.push(air);
                if let Some((land, fall)) = h.fall {
                    let t = pr.time + h.fly;
                    legs.push(Self::point_leg(
                        Mode::Parachute,
                        h.air_end,
                        land,
                        h.exit,
                        h.exit,
                        t,
                        t + fall,
                        h.danger - h.fly_danger,
                    ));
                }
                next_d0 = pr.danger + h.danger;
            } else {
                cur.leg.exit = tr.action;
                legs.push(cur.finish());
            }
            if let Action::Board { vehicle, seat, wait_s, .. } = tr.action {
                let eta_ms = now + pr.time + ms(wait_s);
                let travel = (pr.time as f64 / 1000.0).max(1.0);
                claims.push(SeatClaim { vehicle, seat, eta_ms, deadline_ms: eta_ms + ms((0.5 * travel).max(10.0)) });
                if let Some(vh) = self.c.vehs.iter().find(|v| v.v.id == vehicle) {
                    meets.push(Meet {
                        vehicle,
                        pos: vh.v.pos,
                        vel: vh.v.vel,
                        plan_ms: now,
                        board_ms: eta_ms,
                        at: self.node_pos(world, split(pk).1),
                    });
                }
            }
            cur = self.open_leg(world, ck, cr, next_d0, tr.action);
            if let Some((s, role)) = tr.seat {
                cur.leg.seat = Some(s);
                cur.leg.role = Some(role);
            }
        }
        legs.push(cur.finish());
        let mut tiles: Vec<TileKey> = legs.iter().flat_map(|l| l.tiles.iter().copied()).collect();
        tiles.sort();
        tiles.dedup();
        let stamp = world.stamp(&tiles);
        let (_, gr) = *chain.last().expect("chain");
        MmPlan {
            legs,
            eta: gr.time as f64 / 1000.0,
            cost: gr.g,
            danger: gr.danger as f64 / 1000.0,
            stamp,
            claims,
            meets,
            work: self.work,
        }
    }

    fn tile_of(&self, world: &World<'_>, node: u32) -> Option<TileKey> {
        if node & PT != 0 {
            let p = &self.c.pts[(node & !PT) as usize];
            let l = p.layer?;
            return Some(TileKey { layer: self.c.layers[l as usize].layer_id, tx: p.tile.0, ty: p.tile.1 });
        }
        let l = (node >> 24) as usize;
        let v = node & 0x00FF_FFFF;
        let g = world.hpa_of(self.c.layers[l].ci)?;
        let sd = g.ents[(v / 2) as usize].side(v % 2);
        Some(TileKey { layer: self.c.layers[l].layer_id, tx: sd.0, ty: sd.1 })
    }

    fn open_leg(&self, world: &World<'_>, k: u64, r: Rec, d0: u64, enter: Action) -> LegBuild {
        let (mode, node) = split(k);
        let pos = self.node_pos(world, node);
        let (m, class, vehicle, seat, role) = if mode == FOOT {
            (Mode::Foot, Some(self.agent().foot), None, None, None)
        } else {
            let vh = &self.c.vehs[((mode - 1) / 2) as usize];
            let seat = vh.seated.or(if mode % 2 == 1 { vh.drive_seat } else { vh.ride_seat.map(|s| s.0) });
            let role = seat.and_then(|s| vh.v.seat(s)).map(|s| s.role);
            (vh.mode, Some(vh.v.class), Some(vh.v.id), seat, role)
        };
        LegBuild {
            leg: Leg {
                mode: m,
                class,
                vehicle,
                seat,
                role,
                start: pos,
                end: pos,
                route: vec![pos],
                tiles: self.tile_of(world, node).into_iter().collect(),
                enter,
                exit: Action::None,
                t_start: r.time as f64 / 1000.0,
                eta: r.time as f64 / 1000.0,
                danger: r.danger.saturating_sub(d0) as f64 / 1000.0,
                end_yaw: None,
                geometry: Geometry::Lazy,
                actions: Vec::new(),
            },
            d0,
        }
    }
}

/// A leg being assembled; `d0` is the danger before its entering transition (the transition's danger is the leg's).
struct LegBuild {
    leg: Leg,
    d0: u64,
}

impl LegBuild {
    fn add(&mut self, p: &MmPlanner<'_>, world: &World<'_>, k: u64, r: Rec) {
        let node = split(k).1;
        self.leg.route.push(p.node_pos(world, node));
        if let Some(t) = p.tile_of(world, node) {
            self.leg.tiles.push(t);
        }
        self.leg.eta = r.time as f64 / 1000.0;
        self.leg.danger = r.danger.saturating_sub(self.d0) as f64 / 1000.0;
    }

    fn finish(&mut self) -> Leg {
        let mut l = self.leg.clone();
        l.end = *l.route.last().expect("route");
        l.tiles.sort();
        l.tiles.dedup();
        if l.route.len() >= 2 && matches!(l.mode, Mode::Ground | Mode::Boat) {
            let n = l.route.len();
            let (a, b) = (l.route[n - 2], l.route[n - 1]);
            if d2(a, b) > 1e-6 {
                l.end_yaw = Some(crate::vehicle::fmath::atan2(b[1] - a[1], b[0] - a[0]));
            }
        }
        l
    }
}
