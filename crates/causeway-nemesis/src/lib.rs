//! The bridge between causeway and the nemesis bot framework (round CW12, docs/explanation/integration.md 2.4).
//!
//! Dependencies run one way (docs/explanation/integration.md 2.1): this crate knows both causeway and nemesis; nemesis
//! never depends on causeway. [`CausewayNav`] implements nemesis-nav's `NavWorld` over a causeway [`World`]:
//!
//! - **Plans** are CW9 multimodal plans ([`MmPlanner`]) turned into nemesis `NavLeg`s. The bridge keeps each plan
//!   (its legs refine later with [`LegRefiner`], from the agent's position when it is off the planned start) and
//!   reserves the seats it boards ([`Reservations`]).
//! - **Costs**: nemesis's `CostOverlay` (threats, death zones, crowding, lanes, jitter) is CW9's [`Danger`] term,
//!   per mode and point, per mille of the time spent there; single-domain paths price it per polygon.
//! - **Vehicles**: the host registers each vehicle entity's causeway description once ([`VehicleTemplate`]:
//!   class, kind, team, seats). Poses come from nemesis's per-tick `observe`, occupancy and destruction from nav
//!   events (`SeatOccupancy`, `VehicleGone`), so replays reproduce them.
//! - **Destruction**: part, collapse, door and blocker events go to [`World::apply`]. With a [`TileBuilder`] the
//!   queued tiles are rebuilt at once (the whole queue, in the world's order) and the tactical layer refreshed;
//!   the bridge's version moves so executors replan. With [`BridgeOptions::rebuild_budget`] set (round CW13: a game
//!   host) the queue is rebuilt a slice per tick instead, in `observe` (nemesis calls it once a tick), or by the
//!   host through [`CausewayNav::rebuild_step`].
//! - **Tactics**: CW11's [`Tactical`] answers cover, lines of sight, exposure, perches (roles sniper / MG / AT,
//!   weighted by the objectives near the front) and lanes.
//!
//! The world borrows `'static` bytes (a host loads the `.cwnav` once per level and keeps it; tests leak it):
//! nemesis's manager holds its navigation world as a `Box<dyn NavWorld>`.
//!
//! - **Concealment** (round BOT-17): [`concealment::concealment_grid`] hands a `.cwnav`'s `CONC` layer (ground cover
//!   and foliage volumes) to nemesis's perception (`TacticalAgentManager::set_concealment`).
//!
//! - **Simulation** (round SIM-2, feature `sim`): `sim` is a headless stand-in for the game on a causeway level
//!   (the kinematic host with seats, vehicles, falls and parachutes; a baked level's loader; the level as
//!   nemesis-sim's `Terrain`), for offline twins of a game host.
//!
//! [`Bridge`] (since CW1) keeps the single-domain `NavBackend` shape for hosts that only need points.

pub mod concealment;
#[cfg(feature = "sim")]
pub mod sim;

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::mpsc;

use causeway_format::TileKey;
use causeway_format::nav::LinkKind;
use causeway_format::tact::{COVER_FULL, COVER_HALF, ROLE_AT, ROLE_MG, ROLE_SNIPER};
use causeway_runtime::multimodal::refine::actions_of;
use causeway_runtime::multimodal::{
    Action, Agent, AirSet, Claim, CrossingCache, Danger, Geometry, KeyDiff, Leg, LegRefiner, MmEnv, MmError, MmOptions,
    MmPlan, MmPlanner, MmSearch, Mode, PlanRequest, ReachKey, Replan, Reservations, SeatInfo, SeatRole as CwSeatRole,
    Start, Vehicle, VehicleKind, touches_explored,
};
use causeway_runtime::tact::{CROUCH, CoverQuery, Tactical, VantageQuery};
use causeway_runtime::{
    AgentClassId, AreaCosts, CostModel, NavEvent as CwEvent, PlanOptions, PolyRef, RebuildBudget, RebuildJob, Shape,
    TileBuilder, WaypointKind, World,
};
use nemesis_nav::{
    CostOverlay, LegMode, LegTransition, LegWaypoint, NavCaps, NavChange, NavCover, NavCoverQuery, NavEvent, NavLane,
    NavLeg, NavPath, NavPerch, NavPlan, NavPlanRequest, NavPosture, NavStart, NavVehicleState, NavWorld, PerchQuery,
    PerchRole, PlanError, PlanId, ReplanReason, SeatRole, WaypointAction,
};
use nemesis_proto::{EntityId, LocomotionDomain, Tick, Vec3 as NVec3};

pub use causeway_runtime::Vec3;

/// How far from a goal off the walkable surface the bridge looks for a walkable point instead: metres in plan
/// (the first value; the second is unused) and in height.
pub const GOAL_REACH: [f32; 3] = [12.0, 12.0, 20.0];

/// How far from a goal on an islet (an island smaller than the agent's own) the bridge looks for a point on the
/// agent's island instead: metres in plan (the first value; the second is unused) and in height (about two storeys:
/// MP_012GR's cut-off objectives are 4-5 m below or above the main island's nearest polygon).
pub const ISLET_REACH: [f32; 3] = [12.0, 12.0, 6.0];

/// How far an objective's goal on an islet may move when the host gave no objectives (round BOT-PERF-2, review BP1
/// S3): BFBC2's M-COM use radius (`UseWithinRadius`, read live on MP_012GR: 2 m), metres from the objective. See
/// [`CausewayNav::set_objectives`] for how a reach bounds the move. Farther, the goal stays (and fails) rather
/// than send bots where they cannot use it.
pub const ISLET_OBJECTIVE_REACH: f32 = 2.0;

/// A goal is an objective's when it lies this close (in plan, metres) to an objective of the tactical layer.
const OBJECTIVE_NEAR: f32 = 3.0;

/// Height counts this many times plan distance when choosing an islet goal's replacement (review BP1 N1: the same
/// floor before the one below).
const ISLET_Z_WEIGHT: f64 = 3.0;

/// A polygon id with no strong component (retired): [`causeway_runtime::mesh::NONE`].
const NO_LABEL: u32 = causeway_runtime::mesh::NONE;

/// The foot class's strong components at one world epoch: (epoch, label by polygon id, size by label, the largest
/// label).
type StrongCache = (u64, Vec<u32>, Vec<u32>, Option<u32>);

fn v3(p: NVec3) -> [f32; 3] {
    [p.x, p.y, p.z]
}

fn v64(p: NVec3) -> [f64; 3] {
    [p.x as f64, p.y as f64, p.z as f64]
}

fn n3(p: [f32; 3]) -> NVec3 {
    NVec3::new(p[0], p[1], p[2])
}

fn n64(p: [f64; 3]) -> NVec3 {
    NVec3::new(p[0] as f32, p[1] as f32, p[2] as f32)
}

/// A nemesis leg mode as causeway's [`Mode`] (the same order and bits).
pub fn mode_of(m: LegMode) -> Mode {
    Mode::ALL[m as usize]
}

/// A causeway [`Mode`] as a nemesis leg mode.
pub fn leg_mode(m: Mode) -> LegMode {
    LegMode::ALL[m.index()]
}

fn seat_role(r: CwSeatRole) -> SeatRole {
    match r {
        CwSeatRole::Driver => SeatRole::Driver,
        CwSeatRole::Gunner => SeatRole::Gunner,
        CwSeatRole::Passenger => SeatRole::Passenger,
    }
}

/// nemesis's cost overlay as CW9's danger term.
struct OverlayDanger<'o>(&'o dyn CostOverlay);

impl Danger for OverlayDanger<'_> {
    fn cost_per_mille(&self, mode: Mode, p: [f64; 3]) -> u32 {
        self.0.cost_per_mille(leg_mode(mode), n64(p))
    }
}

/// A vehicle's causeway description, registered once per vehicle entity.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleTemplate {
    /// The navmesh / water / air class it moves on.
    pub class: AgentClassId,
    /// Kind and dynamics.
    pub kind: VehicleKind,
    /// Team allowed to use it (0: anyone; compared with the requesting faction's id).
    pub team: u8,
    /// Seats (entry and exit points in the vehicle's frame; occupants are tracked from `SeatOccupancy` events).
    pub seats: Vec<SeatInfo>,
}

#[derive(Clone, Debug)]
struct VehicleEntry {
    entity: EntityId,
    template: VehicleTemplate,
    state: Option<NavVehicleState>,
    gone: bool,
}

#[derive(Clone, Debug)]
struct HeldPlan {
    plan: MmPlan,
    agent: u32,
}

/// Bridge settings.
#[derive(Clone, Debug)]
pub struct BridgeOptions {
    /// The foot class agents walk on.
    pub foot: AgentClassId,
    /// The class answering single-domain queries for wheeled, tracked and amphibious domains (none: the foot class).
    pub ground: Option<AgentClassId>,
    /// The class for the naval domain (none: the foot class).
    pub boat: Option<AgentClassId>,
    /// Host ticks per second (reservations and ETAs run in milliseconds).
    pub tick_hz: u32,
    /// Multimodal planner options (CW9).
    pub mm: MmOptions,
    /// A vehicle to board may drift this far from where the plan expects it before a replan, metres.
    pub moved_m: f64,
    /// Answer lane queries (off: nemesis spreads squads by crowding and jitter alone; for comparisons).
    pub lanes: bool,
    /// Rebuild destroyed tiles a slice per tick (`observe`) under this budget, instead of the whole queue in
    /// `apply_event` (none, the default: CW12's behaviour). A game host sets a tile budget (deterministic) so one
    /// collapse never stalls a frame.
    pub rebuild_budget: Option<RebuildBudget>,
    /// Search work (expansions) all plans of one tick may spend together (round BOT-PERF-1; none, the default: every
    /// plan runs to its end in its call). A plan that runs out is kept and answered `PlanError::WorkLimit`; the same
    /// agent asking again (nemesis asks the next tick) goes on with it. A game host sets it so no frame pays for many
    /// long searches at once.
    pub plan_budget: Option<u64>,
    /// Wall time, microseconds, all plans of one tick may spend together, set-ups included (round BOT-PERF-1; none,
    /// the default). As `plan_budget`, a plan that runs out is kept and answered `PlanError::WorkLimit`; the search
    /// is stepped in slices of [`PLAN_SLICE_WORK`] and checked against the clock between them. Search work is not
    /// time: one expansion's danger overlay and transitions cost from microseconds to milliseconds by level, so a
    /// host after a frame-time bound sets this one.
    pub plan_budget_us: Option<u64>,
}

/// An agent that has not asked for its plan for this long (ms) stops holding its place in the budget queue.
const WAIT_FORGET_MS: u64 = 200;

/// Search work between two clock checks under [`BridgeOptions::plan_budget_us`].
pub const PLAN_SLICE_WORK: u64 = 32;

impl Default for BridgeOptions {
    fn default() -> Self {
        Self {
            foot: AgentClassId(0),
            ground: None,
            boat: None,
            tick_hz: 30,
            mm: MmOptions::default(),
            moved_m: 12.0,
            lanes: true,
            rebuild_budget: None,
            plan_budget: None,
            plan_budget_us: None,
        }
    }
}

/// A tile rebuilder on its own thread (round BOT-PERF-2, [`CausewayNav::with_rebuild_worker`]): jobs go out in
/// queue order, built tiles come back in the same order.
struct RebuildWorker {
    jobs: Option<mpsc::Sender<RebuildJob>>,
    built: mpsc::Receiver<(RebuildJob, Option<causeway_format::nav::NavTile>)>,
    /// The tiles sent out and not yet received, in order (re-queued if the thread dies).
    in_flight: std::collections::VecDeque<TileKey>,
    /// Set on drop: the thread stops before its next job instead of building what is still queued.
    cancel: Arc<std::sync::atomic::AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

/// The worker thread's stack (review BP2 N3: an 8 MB reservation is a lot of a 32-bit game's address space; the
/// build's recursion-free passes run on the 1 MB server thread in-line).
const WORKER_STACK: usize = 2 << 20;

impl RebuildWorker {
    fn start(builder: Arc<dyn TileBuilder + Send + Sync>) -> std::io::Result<Self> {
        let (jobs, rx) = mpsc::channel::<RebuildJob>();
        let (tx, built) = mpsc::channel();
        let cancel = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop = Arc::clone(&cancel);
        let thread =
            std::thread::Builder::new().name("causeway-rebuild".into()).stack_size(WORKER_STACK).spawn(move || {
                for job in rx {
                    if stop.load(std::sync::atomic::Ordering::Relaxed) {
                        break;
                    }
                    let tile = builder.build(&job);
                    if tx.send((job, tile)).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self { jobs: Some(jobs), built, in_flight: std::collections::VecDeque::new(), cancel, thread: Some(thread) })
    }
}

impl Drop for RebuildWorker {
    fn drop(&mut self) {
        // review BP2 S4: the thread ends after the job in hand, not after every job still queued (a level change
        // drops the bridge under the host's adapter lock)
        self.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
        self.jobs = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A shared builder run in-line.
struct SharedBuilder(Arc<dyn TileBuilder + Send + Sync>);

impl TileBuilder for SharedBuilder {
    fn build(&self, job: &RebuildJob) -> Option<causeway_format::nav::NavTile> {
        self.0.build(job)
    }
}

/// causeway as a nemesis `NavWorld` (see the crate documentation).
pub struct CausewayNav {
    world: World<'static>,
    air: AirSet<'static>,
    tact: Option<Tactical<'static>>,
    opts: BridgeOptions,
    vehicles: BTreeMap<u32, VehicleEntry>,
    reservations: Reservations,
    plans: BTreeMap<u32, HeldPlan>,
    next_plan: u32,
    now_ms: u64,
    version: u64,
    builder: Option<Box<dyn TileBuilder>>,
    /// Round BOT-PERF-2: tiles built on a worker thread instead ([`Self::with_rebuild_worker`]).
    worker: Option<RebuildWorker>,
    /// The worker's builder, kept to build in-line if its thread dies (review BP2 S3).
    shared: Option<Arc<dyn TileBuilder + Send + Sync>>,
    /// Times a dead worker thread was replaced by in-line builds.
    worker_fallbacks: u64,
    /// (objective seed, lane end) and (spawn seed, lane start) of the tactical layer's lanes.
    objectives: Vec<(u32, [f32; 3])>,
    spawns: Vec<(u32, [f32; 3])>,
    /// The host's objectives and their reach ([`Self::set_objectives`]).
    host_objectives: Vec<([f32; 3], f32)>,
    events_applied: u64,
    tiles_rebuilt: u64,
    plans_made: u64,
    /// Each agent's last plan that failed with `NoPath` or `OffMesh` (round BOT-PERF-0), by agent id: the same
    /// request on the same world fails the same way, so it is answered from here.
    failed: BTreeMap<u32, Failed>,
    failures_reused: u64,
    failures_fresh: u64,
    /// Round BOT-PERF-1: each fresh failure by cause ([`MISS_CAUSES`]).
    miss_causes: [u64; MISS_CAUSES.len()],
    /// Round BOT-PERF-1: remembered `NoPath`s kept over a world change outside their explored tiles.
    failures_kept: u64,
    /// Round BOT-PERF-1: island crossings found, by world epoch, lent to every plan.
    crossings: CrossingCache,
    /// Round BOT-PERF-1 ([`BridgeOptions::plan_budget`]): searches the budget cut short, kept per agent and continued
    /// when the agent asks again.
    pending: BTreeMap<u32, Pending>,
    /// The tick (host milliseconds) the budget's work counts for, and the work spent in it.
    tick_work: (u64, u64),
    /// The tick (its `now_ms`) and the plan time spent in it, microseconds (`plan_budget_us`).
    tick_time: (u64, u64),
    /// Agents waiting for plan budget: since when (ms; the order they are served in) and when they last asked.
    waiting: BTreeMap<u32, (u64, u64)>,
    plans_deferred: u64,
    /// Round BOT-PERF-2 (review BP1 S3): islet redirects, by world generation: (start island, goal polygon) -> the
    /// replacement goal, recorded after a foot plan to the goal itself found no path; checked again on each use
    /// (the goal still on another island than the start's, the replacement still off the goal's), so destruction
    /// elsewhere keeps them.
    islets: (u64, BTreeMap<(u32, u32), [f64; 3]>),
    /// The start and goal `plan_inner` last planned between (after the off-surface snap), and whether its goal was
    /// an islet redirect.
    last_ask: Option<(Start, [f64; 3], bool)>,
    /// Round CW-V1-NAV: the foot class's strong components by world epoch: (epoch, label by polygon id, size by
    /// label, the largest label), computed when an islet check first needs them.
    strong: std::cell::RefCell<StrongCache>,
}

/// What a fresh failure is put down to (round BOT-PERF-1), in [`BridgeCounters::miss_causes`] order:
/// - `first`: the agent had no remembered failure (its first, or the first after a plan);
/// - `world`: the world changed near what the failed search explored (or the failure was not localised);
/// - `start`, `goal`: the start or goal point moved to another polygon (or snap);
/// - `seats`: a usable vehicle's free seats changed (occupants, others' claims);
/// - `vehicles`: a usable vehicle's board, own, stop or flight points moved, or a vehicle came or went;
/// - `unkeyed`: the planner's outcome depends on a time the key leaves out (a ride's driver due late);
/// - `other`: the failure changed kind (`NoPath` / `OffMesh`) or options changed.
pub const MISS_CAUSES: [&str; 8] = ["first", "world", "start", "goal", "seats", "vehicles", "unkeyed", "other"];

const CAUSE_FIRST: usize = 0;
const CAUSE_WORLD: usize = 1;
const CAUSE_START: usize = 2;
const CAUSE_GOAL: usize = 3;
const CAUSE_UNKEYED: usize = 6;
const CAUSE_OTHER: usize = 7;

fn cause_of(d: KeyDiff) -> usize {
    match d {
        KeyDiff::World => CAUSE_WORLD,
        KeyDiff::Start => CAUSE_START,
        KeyDiff::Goal => CAUSE_GOAL,
        KeyDiff::Seats => 4,
        KeyDiff::VehiclePoints | KeyDiff::Same => 5,
    }
}

/// A search cut short by the per-tick budget (round BOT-PERF-1).
struct Pending {
    search: MmSearch,
    /// The set-up's reach key: the agent's next request continues this search when its set-up gives the same.
    key: ReachKey,
    version: u64,
    /// The cause put down if it ends in a failure.
    cause: usize,
    /// The held seats as read at the start (stored with a `NoPath`).
    holders: Vec<(u32, u8, Claim)>,
}

impl std::fmt::Debug for Pending {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Pending").field("search", &self.search).field("version", &self.version).finish_non_exhaustive()
    }
}

/// An agent's last failed plan (rounds BOT-PERF-0, BOT-PERF-0b).
///
/// - `NoPath` is keyed on the set-up planner's [`ReachKey`] (the graph the search walks: start, goal, board and stop
///   points by polygon, the usable vehicles and their seats; see [`MmPlanner::reach_key`] for why it decides the
///   outcome) plus the bridge's version. Round BOT-PERF-0 keyed the raw request (float start and goal, every live
///   vehicle's pose), which a bot's millimetre jitter or any vehicle moving anywhere on the map broke in live play
///   (review BOT-PERF-0 S1); the set-up the key needs is cheap next to the ~110 ms search it saves. The request
///   that failed (or last matched) is kept too: the very same request again (BOT-PERF-0's key: every field, the
///   seats held by others, and the clock while any are held) is answered before the set-up.
/// - `OffMesh` from a start on foot, swimming or falling is decided in the planner's set-up by the goal's snap and
///   the start's own snaps, swims and falls alone: vehicles only add points after those and never fail (an in-vehicle
///   start reads its vehicle, so it is not kept). Its key is the world, the agent, the start, the goal and the
///   options other than the time weights (which only price vehicles). When the goal has no foot point within the
///   planner's snap, set-up fails on the goal before it reads the start, so the start is left out of the key and
///   a bot moving or jittering keeps the answer (MP_005: 21 of 31 bots, BOT-PERF-0b).
#[derive(Clone, Debug)]
///
/// Round BOT-PERF-1: a `NoPath` keeps the tiles its search explored ([`MmPlanner::explored_tiles`]). A world change
/// whose tiles all lie beyond [`causeway_runtime::multimodal::EXPLORED_REACH`] of them keeps it (its key rebased onto
/// the new epoch, [`ReachKey::rebased`]); any other change, a compaction, or a search that was not localised drops
/// it. The raw request is never carried over a change (set-up may read a changed island), only the reach key.
enum Failed {
    NoPath { version: u64, key: ReachKey, raw: Box<RawKey>, explored: Option<Vec<TileKey>>, generation: u64 },
    OffMesh(Box<OffKey>),
}

/// A request as BOT-PERF-0 keyed it: equal in every field on the same world, it fails alike without a set-up.
#[derive(Clone, Debug)]
struct RawKey {
    epoch: u64,
    req: PlanRequest,
    /// The seats held by others as the planner reads them (after the agent's own claims went).
    holders: Vec<(u32, u8, Claim)>,
}

impl RawKey {
    fn matches(&self, epoch: u64, req: &PlanRequest, holders: &[(u32, u8, Claim)]) -> bool {
        let r = &self.req;
        self.epoch == epoch
            && self.holders == holders
            && r.agent == req.agent
            && r.start == req.start
            && r.goal == req.goal
            // the clock only matters through a held seat's ETA
            && (holders.is_empty() || r.now_ms == req.now_ms)
            && r.vehicles == req.vehicles
            && r.options == req.options
    }
}

#[derive(Clone, Debug, PartialEq)]
struct OffKey {
    epoch: u64,
    version: u64,
    agent: Agent,
    /// `None` when the goal itself is off the foot mesh: the planner's set-up fails there before it reads the start.
    start: Option<Start>,
    goal: [f64; 3],
    /// The options with `class_time_permille` and `vehicle_time_permille` emptied.
    options: MmOptions,
}

/// `a` equals `b` but for the time weights (they only price vehicle time, BOT-45 / BOT-45b).
fn options_eq_unweighted(a: &mut MmOptions, b: &MmOptions) -> bool {
    let c = std::mem::take(&mut a.class_time_permille);
    let v = std::mem::take(&mut a.vehicle_time_permille);
    let eq = *a == *b;
    a.class_time_permille = c;
    a.vehicle_time_permille = v;
    eq
}

/// How far an agent's start may have moved for a cut-short search to go on without a new set-up (round BOT-PERF-1).
const RESUME_START_M: f64 = 1.0;

/// Whether a request asks what a cut-short search was set up for (round BOT-PERF-1): the same agent, options and
/// vehicles (by id: a vehicle that moved since is the plan check's business), a goal at most [`RESUME_START_M`] from
/// the search's (a goal that follows a moving soldier or a jittered flag), a foot or swimming start as near, any other
/// start the same.
fn same_ask(a: &PlanRequest, b: &PlanRequest) -> bool {
    let near = |p: [f64; 3], q: [f64; 3]| {
        ((p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1])).sqrt() <= RESUME_START_M
            && (p[2] - q[2]).abs() <= 2.0
    };
    let start = match (a.start, b.start) {
        (Start::Foot(p), Start::Foot(q)) | (Start::Swimming(p), Start::Swimming(q)) => near(p, q),
        (s, t) => s == t,
    };
    start
        && a.agent == b.agent
        && near(a.goal, b.goal)
        && a.options == b.options
        && a.vehicles.len() == b.vehicles.len()
        && a.vehicles.iter().zip(&b.vehicles).all(|(v, w)| v.id == w.id)
}

impl std::fmt::Debug for CausewayNav {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CausewayNav")
            .field("vehicles", &self.vehicles.len())
            .field("plans", &self.plans.len())
            .field("version", &self.version)
            .field("tactical", &self.tact.is_some())
            .field("rebuilds", &self.builder.is_some())
            .finish_non_exhaustive()
    }
}

/// Counters of a bridge's work.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BridgeCounters {
    /// Multimodal plans made.
    pub plans: u64,
    /// Navigation events applied.
    pub events: u64,
    /// Tiles rebuilt after events.
    pub tiles_rebuilt: u64,
    /// The bridge's version (moves with every world change).
    pub version: u64,
    /// Tiles queued for a rebuild (budgeted rebuilds: not yet swapped in).
    pub pending: usize,
    /// Failed plans answered from the agent's earlier identical one, without a search (round BOT-PERF-0b).
    pub failures_reused: u64,
    /// Failed plans that ran their search (round BOT-PERF-0b).
    pub failures_fresh: u64,
    /// The fresh failures by cause, in [`MISS_CAUSES`] order (round BOT-PERF-1).
    pub miss_causes: [u64; 8],
    /// Remembered `NoPath`s kept over a world change outside their explored tiles (round BOT-PERF-1).
    pub failures_kept: u64,
    /// Plans answered `WorkLimit` by the per-tick budget, to go on next tick (round BOT-PERF-1).
    pub plans_deferred: u64,
    /// Island crossings answered from the cache (round BOT-PERF-1).
    pub crossing_hits: u64,
}

impl CausewayNav {
    /// A bridge over a loaded `.cwnav` (the bytes stay borrowed for the bridge's life).
    pub fn new(bytes: &'static [u8], opts: BridgeOptions) -> Result<Self, causeway_format::FormatError> {
        let world = World::load(bytes)?;
        let air = AirSet::load(&world);
        let tact = Tactical::load(&world);
        let mut objectives: Vec<(u32, [f32; 3])> = Vec::new();
        let mut spawns: Vec<(u32, [f32; 3])> = Vec::new();
        if let Some(t) = tact.as_ref() {
            for i in 0..t.lane_count() as u32 {
                if let Some(l) = t.lane(i)
                    && let (Some(first), Some(last)) = (l.points.first(), l.points.last())
                {
                    if !objectives.iter().any(|(o, _)| *o == l.lane.objective) {
                        objectives.push((l.lane.objective, last.0));
                    }
                    if !spawns.iter().any(|(s, _)| *s == l.lane.spawn) {
                        spawns.push((l.lane.spawn, first.0));
                    }
                }
            }
        }
        Ok(Self {
            world,
            air,
            tact,
            opts,
            vehicles: BTreeMap::new(),
            reservations: Reservations::new(),
            plans: BTreeMap::new(),
            next_plan: 1,
            now_ms: 0,
            version: 0,
            builder: None,
            worker: None,
            shared: None,
            worker_fallbacks: 0,
            objectives,
            spawns,
            host_objectives: Vec::new(),
            events_applied: 0,
            tiles_rebuilt: 0,
            plans_made: 0,
            failed: BTreeMap::new(),
            failures_reused: 0,
            failures_fresh: 0,
            miss_causes: [0; MISS_CAUSES.len()],
            failures_kept: 0,
            crossings: CrossingCache::new(),
            pending: BTreeMap::new(),
            tick_work: (u64::MAX, 0),
            tick_time: (u64::MAX, 0),
            waiting: BTreeMap::new(),
            plans_deferred: 0,
            islets: (u64::MAX, BTreeMap::new()),
            last_ask: None,
            strong: std::cell::RefCell::new((u64::MAX, Vec::new(), Vec::new(), None)),
        })
    }

    /// Rebuilds destroyed tiles at once with this builder (the baker's `Rebuilder`, or a host worker's).
    pub fn with_rebuilder(mut self, builder: Box<dyn TileBuilder>) -> Self {
        self.builder = Some(builder);
        self
    }

    /// The level's objectives as the host knows them (round BOT-PERF-2; causeway frame), each with the distance
    /// within which a soldier uses it (a capture area's radius; an M-COM's `UseWithinRadius`, which the game tests
    /// on the soldier's position in 3-D): a goal at one of them on an islet moves only to a point that close in
    /// 3-D, and within [`ISLET_REACH`]. Without the host's, a goal at a lane end of the tactical layer moves only
    /// [`ISLET_OBJECTIVE_REACH`]. Replaces the host's earlier set.
    pub fn set_objectives(&mut self, objectives: &[([f32; 3], f32)]) {
        self.host_objectives = objectives.to_vec();
    }

    /// Builds destroyed tiles on a worker thread with this builder (round BOT-PERF-2: one MP_012GR / MP_005 tile
    /// takes 20-50 ms to build, more than a frame). Each tick `observe` swaps in the tiles built since (at most
    /// [`BridgeOptions::rebuild_budget`]'s tile count, one without a budget) and sends the next queued ones out, at
    /// most one more than that in flight; the server thread keeps only the job's set-up, the swap (connections,
    /// islands, abstract graph) and the tactical refresh. Takes over from [`Self::with_rebuilder`]; `apply_event`
    /// never rebuilds at once with it. Tiles swap in a tick or more later than a builder in-line would, by when the
    /// worker is done: not deterministic. Without a thread (`spawn` failed) the builder runs in-line.
    pub fn with_rebuild_worker(mut self, builder: Arc<dyn TileBuilder + Send + Sync>) -> Self {
        self.set_rebuild_worker(builder);
        self
    }

    /// [`Self::with_rebuild_worker`] on a bridge in place.
    pub fn set_rebuild_worker(&mut self, builder: Arc<dyn TileBuilder + Send + Sync>) {
        self.shared = Some(Arc::clone(&builder));
        match RebuildWorker::start(Arc::clone(&builder)) {
            Ok(w) => {
                self.worker = Some(w);
                self.builder = None;
                if self.opts.rebuild_budget.is_none() {
                    self.opts.rebuild_budget = Some(RebuildBudget::tiles(1));
                }
            }
            Err(_) => self.builder = Some(Box::new(SharedBuilder(builder))),
        }
    }

    /// One tick of the worker (round BOT-PERF-2): swap in what it built (up to `swaps` tiles), send out new jobs.
    /// Returns the tiles swapped in. A dead thread (a builder panic in an unwinding host) hands over to in-line
    /// builds with the same builder, and the tiles it held go back on the queue (review BP2 S3).
    fn worker_step(&mut self, swaps: u32) -> Vec<TileKey> {
        let Some(w) = self.worker.as_mut() else { return Vec::new() };
        let mut done = Vec::new();
        let mut dead = false;
        while done.len() < swaps.max(1) as usize {
            match w.built.try_recv() {
                Ok(d) => {
                    w.in_flight.pop_front();
                    done.push(d);
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    dead = true;
                    break;
                }
            }
        }
        while !dead && w.in_flight.len() <= swaps.max(1) as usize {
            let Some(job) = self.world.next_job() else { break };
            let key = job.key;
            match w.jobs.as_ref().map(|tx| tx.send(job).is_ok()) {
                Some(true) => w.in_flight.push_back(key),
                _ => {
                    self.world.requeue(&[key]);
                    dead = true;
                }
            }
        }
        if dead && let Some(w) = self.worker.take() {
            // whatever it finished before it died still swaps in; the rest is built again in-line
            for d in w.built.try_iter() {
                done.push(d);
            }
            let lost: Vec<TileKey> =
                w.in_flight.iter().copied().filter(|k| !done.iter().any(|(j, _)| j.key == *k)).collect();
            self.world.requeue(&lost);
            drop(w);
            self.builder = self.shared.clone().map(|b| Box::new(SharedBuilder(b)) as Box<dyn TileBuilder>);
            self.worker_fallbacks += 1;
        }
        let mut rebuilt = Vec::new();
        if !done.is_empty() {
            let rep = self.world.swap_built(done, true);
            self.tiles_rebuilt += rep.rebuilt.len() as u64;
            if let Some(t) = self.tact.as_mut()
                && !rep.rebuilt.is_empty()
            {
                t.refresh(&self.world, &rep.rebuilt);
            }
            rebuilt = rep.rebuilt;
        }
        rebuilt
    }

    /// Tiles a worker is building now (round BOT-PERF-2).
    pub fn rebuilds_in_flight(&self) -> usize {
        self.worker.as_ref().map_or(0, |w| w.in_flight.len())
    }

    /// Times the worker thread died and in-line builds took over (review BP2 S3; 0 in a healthy run).
    pub fn worker_fallbacks(&self) -> u64 {
        self.worker_fallbacks
    }

    /// Registers (or replaces) a vehicle entity's causeway description.
    pub fn register_vehicle(&mut self, entity: EntityId, template: VehicleTemplate) {
        self.vehicles.insert(entity.index(), VehicleEntry { entity, template, state: None, gone: false });
    }

    /// Sets the roles of a registered vehicle's seats (round BOT-45b): the host reads which seats have a gun of
    /// their own (a gunner's ring) after the vehicle is first seen. Seats not listed keep their role; the driver's
    /// seat is never changed. `false` when the vehicle is not registered.
    pub fn set_seat_roles(&mut self, entity: EntityId, roles: &[(u8, CwSeatRole)]) -> bool {
        let Some(e) = self.vehicles.get_mut(&entity.index()) else { return false };
        for &(index, role) in roles {
            if let Some(s) = e.template.seats.iter_mut().find(|s| s.index == index && s.role != CwSeatRole::Driver)
                && role != CwSeatRole::Driver
            {
                s.role = role;
            }
        }
        true
    }

    /// Each vehicle's value over walking, per mille, by entity (round BOT-45b; `MmOptions::vehicle_time_permille`):
    /// the host's team need. Replaces the previous list.
    pub fn set_vehicle_values(&mut self, values: &[(EntityId, u32)]) {
        self.opts.mm.vehicle_time_permille = values.iter().map(|&(e, w)| (e.index(), w)).collect();
    }

    /// Sets [`BridgeOptions::plan_budget`] (round BOT-PERF-1); searches kept under the old budget go on.
    pub fn set_plan_budget(&mut self, work: Option<u64>) {
        self.opts.plan_budget = work;
    }

    /// Sets the per-tick plan time budget, microseconds (see [`BridgeOptions::plan_budget_us`]).
    pub fn set_plan_budget_us(&mut self, us: Option<u64>) {
        self.opts.plan_budget_us = us;
    }

    /// The causeway world.
    pub fn world(&self) -> &World<'static> {
        &self.world
    }

    /// The tactical layer, if the file has one.
    pub fn tactical(&self) -> Option<&Tactical<'static>> {
        self.tact.as_ref()
    }

    /// Reserves `seat` of `vehicle` for `entity` until `until`, expecting it there at `eta` (round BOT-PERF-0b;
    /// `NavWorld::reserve_seat` gives the ETA `now`). Passengers wait for a driver's ETA up to
    /// `MmOptions::max_wait_s`. `false` when another agent holds it.
    pub fn reserve_seat_eta(
        &mut self,
        vehicle: EntityId,
        seat: u8,
        entity: EntityId,
        now: Tick,
        until: Tick,
        eta: Tick,
    ) -> bool {
        let (now_ms, until_ms, eta_ms) = (self.ms(now), self.ms(until), self.ms(eta));
        self.reservations.reserve(vehicle.index(), seat, entity.index(), now_ms, until_ms, eta_ms).is_ok()
    }

    /// The seat reservations.
    pub fn reservations(&self) -> &Reservations {
        &self.reservations
    }

    /// Work counters.
    pub fn counters(&self) -> BridgeCounters {
        BridgeCounters {
            plans: self.plans_made,
            events: self.events_applied,
            tiles_rebuilt: self.tiles_rebuilt,
            version: self.version,
            pending: self.world.pending_rebuilds(),
            failures_reused: self.failures_reused,
            failures_fresh: self.failures_fresh,
            miss_causes: self.miss_causes,
            failures_kept: self.failures_kept,
            plans_deferred: self.plans_deferred,
            crossing_hits: self.crossings.hits(),
        }
    }

    /// Plans answered `NoPath` or `OffMesh` from the agent's earlier identical request (round BOT-PERF-0), without
    /// a search: the memo's hits.
    pub fn failures_reused(&self) -> u64 {
        self.failures_reused
    }

    /// Plans that ended in `NoPath` or `OffMesh` after a search (round BOT-PERF-0b): the memo's misses.
    pub fn failures_fresh(&self) -> u64 {
        self.failures_fresh
    }

    fn ms(&self, t: Tick) -> u64 {
        t.0.saturating_mul(1000) / u64::from(self.opts.tick_hz.max(1))
    }

    fn entity_of(&self, id: u32) -> EntityId {
        self.vehicles.get(&id).map_or(EntityId::new(id, 0), |v| v.entity)
    }

    fn class_for(&self, domain: LocomotionDomain) -> AgentClassId {
        match domain {
            LocomotionDomain::Wheeled | LocomotionDomain::Tracked | LocomotionDomain::Amphibious => {
                self.opts.ground.unwrap_or(self.opts.foot)
            }
            LocomotionDomain::Naval => self.opts.boat.unwrap_or(self.opts.foot),
            _ => self.opts.foot,
        }
    }

    /// The vehicles as causeway sees them now (registered and observed at least once).
    fn live_vehicles(&self) -> Vec<Vehicle> {
        let mut out = Vec::new();
        for (&id, e) in &self.vehicles {
            let Some(s) = e.state else { continue };
            let t = &e.template;
            out.push(Vehicle {
                id,
                class: t.class,
                kind: t.kind,
                team: t.team,
                pos: v64(s.position),
                yaw: s.yaw_rad as f64,
                vel: v64(s.velocity),
                alive: s.alive && !e.gone,
                seats: t.seats.clone(),
            });
        }
        out
    }

    fn leg_to_nav(&self, l: &Leg) -> NavLeg {
        let mut points: Vec<LegWaypoint> = Vec::new();
        let refined = !matches!(l.geometry, Geometry::Lazy);
        match &l.geometry {
            Geometry::Foot(path) => {
                for w in &path.points {
                    let action = match w.kind {
                        WaypointKind::LinkStart { kind, reference } => match kind {
                            LinkKind::Ladder => WaypointAction::Ladder,
                            LinkKind::JumpUp => WaypointAction::JumpUp,
                            LinkKind::Drop | LinkKind::Parachute => WaypointAction::Drop,
                            LinkKind::Breach => WaypointAction::Breach { part: reference },
                            LinkKind::Door => WaypointAction::Door { id: reference },
                        },
                        _ => WaypointAction::None,
                    };
                    points.push(LegWaypoint { pos: n3(w.pos), action });
                }
            }
            Geometry::Vehicle(v) => points.extend(v.points.iter().map(|p| LegWaypoint::at(n64(p.pos)))),
            Geometry::Heli(h) => {
                if h.waypoints.is_empty() {
                    points.extend(h.points.iter().map(|p| LegWaypoint::at(n64(p.pos))));
                } else {
                    points.extend(h.waypoints.iter().map(|&p| LegWaypoint::at(n64(p))));
                }
            }
            Geometry::Plane(p) => points.extend(p.points.iter().map(|q| LegWaypoint::at(n64(q.pos)))),
            Geometry::Points(v) => points.extend(v.iter().map(|&p| LegWaypoint::at(n64(p)))),
            Geometry::Lazy => points.extend(l.route.iter().map(|&p| LegWaypoint::at(n64(p)))),
        }
        if points.is_empty() {
            points.push(LegWaypoint::at(n64(l.start)));
        }
        if points.len() == 1 {
            points.push(LegWaypoint::at(n64(l.end)));
        }
        NavLeg {
            mode: leg_mode(l.mode),
            vehicle: l.vehicle.map(|v| self.entity_of(v)),
            seat: l.seat,
            role: l.role.map(seat_role),
            start: n64(l.start),
            end: n64(l.end),
            points,
            refined,
            enter: self.transition(l.enter),
            exit: self.transition(l.exit),
            t_start_s: l.t_start as f32,
            eta_s: l.eta as f32,
            danger: l.danger as f32,
            end_yaw: l.end_yaw.map(|y| y as f32),
        }
    }

    fn transition(&self, a: Action) -> LegTransition {
        match a {
            Action::Board { vehicle, seat, role, wait_s } => LegTransition::Board {
                vehicle: self.entity_of(vehicle),
                seat,
                role: seat_role(role),
                wait_s: wait_s as f32,
            },
            Action::Dismount { vehicle, seat } => LegTransition::Dismount { vehicle: self.entity_of(vehicle), seat },
            Action::Beach { vehicle, .. } => LegTransition::Beach { vehicle: self.entity_of(vehicle) },
            Action::Dock { vehicle, .. } => LegTransition::Dock { vehicle: self.entity_of(vehicle) },
            Action::TakeOff { vehicle, .. } => LegTransition::TakeOff { vehicle: self.entity_of(vehicle) },
            Action::Land { vehicle, .. } => LegTransition::Land { vehicle: self.entity_of(vehicle) },
            Action::Parachute { vehicle, .. } => {
                LegTransition::Parachute { vehicle: vehicle.map(|v| self.entity_of(v)) }
            }
            Action::Swim => LegTransition::Swim,
            Action::None
            | Action::Ladder(_)
            | Action::JumpUp(_)
            | Action::Drop(_)
            | Action::Breach(_)
            | Action::Door(_) => LegTransition::None,
        }
    }

    fn rebuild_all(&mut self) -> Vec<TileKey> {
        self.rebuild_with(RebuildBudget { tiles: u32::MAX, time: None, compact: false })
    }

    fn rebuild_with(&mut self, budget: RebuildBudget) -> Vec<TileKey> {
        let Some(b) = self.builder.as_deref() else { return Vec::new() };
        if self.world.pending_rebuilds() == 0 {
            return Vec::new();
        }
        let rep = self.world.rebuild(budget, b);
        self.tiles_rebuilt += rep.rebuilt.len() as u64;
        if let Some(t) = self.tact.as_mut()
            && !rep.rebuilt.is_empty()
        {
            t.refresh(&self.world, &rep.rebuilt);
        }
        rep.rebuilt
    }

    /// Rebuilds queued tiles under `budget` (none queued, or no builder: nothing). Returns the tiles swapped in;
    /// the version moves when any was, so executors whose corridor changed replan. `observe` calls it with
    /// [`BridgeOptions::rebuild_budget`] once a tick; a host may call it itself (a level load, a worker's slice).
    pub fn rebuild_step(&mut self, budget: RebuildBudget) -> usize {
        let tiles = if self.worker.is_some() { self.worker_step(budget.tiles) } else { self.rebuild_with(budget) };
        if !tiles.is_empty() {
            self.version += 1;
            self.world_changed(&tiles);
        }
        tiles.len()
    }

    /// The world changed in `tiles` and the version moved (round BOT-PERF-1): each remembered `NoPath` whose explored
    /// tiles are all beyond reach of them is kept for the new version and epoch; every other remembered failure goes.
    fn world_changed(&mut self, tiles: &[TileKey]) {
        let (version, epoch, generation) = (self.version, self.world.epoch(), self.world.generation());
        let mut kept = 0u64;
        // the others stay with their old version: never matched again, they put the next miss down to the world
        for f in self.failed.values_mut() {
            if let Failed::NoPath { version: v, key, raw, explored: Some(ex), generation: g } = f
                && *g == generation
                && *v + 1 == version
                && !touches_explored(ex, tiles)
            {
                *v = version;
                *key = key.clone().rebased(epoch);
                // the raw request is answered only through a new set-up after a change
                raw.epoch = u64::MAX;
                kept += 1;
            }
        }
        self.failures_kept += kept;
        // a search the budget cut short starts again on the new world anyway
        self.pending.clear();
    }

    fn nearest_objective(&self, p: [f32; 3], within: f32) -> Option<u32> {
        let d2 = |q: [f32; 3]| (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2);
        self.objectives
            .iter()
            .filter(|(_, q)| d2(*q) <= within * within)
            .min_by(|a, b| d2(a.1).total_cmp(&d2(b.1)).then(a.0.cmp(&b.0)))
            .map(|o| o.0)
    }

    fn release_agent_plans(&mut self, agent: u32) {
        let held: Vec<u32> = self.plans.iter().filter(|(_, h)| h.agent == agent).map(|(&k, _)| k).collect();
        for k in held {
            if let Some(h) = self.plans.remove(&k) {
                for c in &h.plan.claims {
                    self.reservations.release(c.vehicle, c.seat, agent);
                }
            }
        }
    }

    /// A goal's replacement when it lies on an islet (round BOT-PERF-1, P1; narrowed in round BOT-PERF-2, review
    /// BP1 S3): for a foot start (one off the mesh, in the water or at an off-mesh spawn, counts as on the level's
    /// largest island), when the goal's walkable point is on another, smaller island than the start's, the point
    /// of the start's island (or else of the level's largest) within [`ISLET_REACH`] of the goal nearest to it,
    /// Round CW-V1-NAV: "island" here is the strong component ([`World::strong_components`]): a crate top or a
    /// raised slab one can drop off but not get onto is an islet too, though one-way links tie it to the island
    /// round it (MP_005's Conquest flags: 6% of the bots' goals there had no path),
    /// height counting [`ISLET_Z_WEIGHT`] times; an objective's goal moves only within its reach (see
    /// [`CausewayNav::set_objectives`]). `None` keeps the goal. Asked only after a plan to the goal itself found no
    /// path (the islet may still be reached by swimming, a boat or a helicopter); with the start island and the
    /// goal's polygon, for [`Self::islets`].
    fn islet_goal(&self, start: &Start, goal: [f64; 3]) -> Option<((u32, u32), [f64; 3])> {
        let Start::Foot(at) = *start else { return None };
        let foot = self.opts.foot;
        let f32s = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let snap = |p: [f64; 3], ext: [f32; 3]| self.world.nearest_in(foot, f32s(p), ext).ok();
        let g = snap(goal, [4.0, 4.0, 2.0]).or_else(|| snap(goal, GOAL_REACH))?;
        self.refresh_strong();
        let strong = self.strong.borrow();
        let (_, labels, sizes, largest) = &*strong;
        let label = |p: causeway_runtime::PolyRef| labels.get(p.id as usize).copied().filter(|&l| l != NO_LABEL);
        let to = label(g.poly)?;
        // a start off the foot mesh (in the water, at an off-mesh spawn) has no island: the largest stands in
        let from = snap(at, [4.0, 4.0, 2.0]).and_then(|n| label(n.poly));
        if from == Some(to) {
            return None;
        }
        let g32 = f32s(goal);
        let near = |q: &[f32; 3]| (q[0] - g32[0]).powi(2) + (q[1] - g32[1]).powi(2) <= OBJECTIVE_NEAR * OBJECTIVE_NEAR;
        let used = match self.host_objectives.iter().filter(|o| near(&o.0)).map(|o| o.1).reduce(f32::min) {
            Some(r) => Some(r.max(0.0)),
            None if self.host_objectives.is_empty() && self.nearest_objective(g32, OBJECTIVE_NEAR).is_some() => {
                Some(ISLET_OBJECTIVE_REACH)
            }
            None => None,
        };
        let ext = match used {
            Some(r) => [r.min(ISLET_REACH[0]), r.min(ISLET_REACH[0]), r.min(ISLET_REACH[2])],
            None => ISLET_REACH,
        };
        let size = |i: u32| sizes.get(i as usize).copied().unwrap_or(0);
        [from, *largest]
            .into_iter()
            .flatten()
            .filter(|&i| i != to && size(i) > size(to))
            .find_map(|i| {
                // the polygon search box is loose: the point itself must lie within reach (an objective's in 3-D,
                // as the game tests a soldier's position, which the mesh's edge already bounds by its radius)
                self.world.nearest_labelled(foot, g32, ext, labels, i, ISLET_Z_WEIGHT).ok().filter(|n| {
                    let (dx, dy, dz) = (n.pos[0] - g32[0], n.pos[1] - g32[1], (n.pos[2] - g32[2]).abs());
                    let plan = (dx * dx + dy * dy).sqrt();
                    plan <= ext[0] && dz <= ext[2] && used.is_none_or(|r| (plan * plan + dz * dz).sqrt() <= r)
                })
            })
            .map(|n| {
                ((from.unwrap_or(u32::MAX), g.poly.id), [f64::from(n.pos[0]), f64::from(n.pos[1]), f64::from(n.pos[2])])
            })
    }

    /// Round CW-V1-NAV: the foot class's strong components for the current world epoch ([`Self::strong`]).
    fn refresh_strong(&self) {
        let epoch = self.world.epoch();
        if self.strong.borrow().0 == epoch {
            return;
        }
        let labels = self.world.strong_components(self.opts.foot);
        let mut sizes = vec![0u32; labels.len()];
        for &l in labels.iter().filter(|&&l| l != NO_LABEL) {
            if let Some(n) = sizes.get_mut(l as usize) {
                *n += 1;
            }
        }
        let largest =
            (0..sizes.len()).filter(|&i| sizes[i] > 0).max_by(|&a, &b| sizes[a].cmp(&sizes[b]).then(b.cmp(&a)));
        *self.strong.borrow_mut() = (epoch, labels, sizes, largest.map(|i| i as u32));
    }

    /// The redirect recorded for this start and goal on the current world (see [`Self::islets`]).
    fn islet_redirect(&mut self, start: &Start, goal: [f64; 3]) -> Option<[f64; 3]> {
        let generation = self.world.generation();
        if self.islets.0 != generation {
            self.islets = (generation, BTreeMap::new());
            return None;
        }
        if self.islets.1.is_empty() {
            return None;
        }
        let Start::Foot(at) = *start else { return None };
        let foot = self.opts.foot;
        let snap =
            |p: [f64; 3]| self.world.nearest_in(foot, [p[0] as f32, p[1] as f32, p[2] as f32], [4.0, 4.0, 2.0]).ok();
        self.refresh_strong();
        let strong = self.strong.borrow();
        let labels = &strong.1;
        let label = |p: causeway_runtime::PolyRef| labels.get(p.id as usize).copied().filter(|&l| l != NO_LABEL);
        let from = snap(at).and_then(|n| label(n.poly));
        let g = snap(goal).or_else(|| {
            self.world.nearest_in(foot, [goal[0] as f32, goal[1] as f32, goal[2] as f32], GOAL_REACH).ok()
        })?;
        let key = (from.unwrap_or(u32::MAX), g.poly.id);
        let to = *self.islets.1.get(&key)?;
        // still cut off from the start (the goal not in its strong component) and the replacement still in another
        // component than the goal's (the start's, or the largest that stood in for it)
        let lands = snap(to).and_then(|n| label(n.poly));
        let goal_island = label(g.poly);
        let still = from.is_none_or(|f| goal_island != Some(f)) && lands.is_some() && lands != goal_island;
        if !still {
            self.islets.1.remove(&key);
            return None;
        }
        Some(to)
    }

    /// One plan as the bridge makes it (`NavWorld::plan` without round BOT-PERF-2's islet retry and queue
    /// bookkeeping).
    fn plan_inner(&mut self, req: &NavPlanRequest, cost: &dyn CostOverlay) -> Result<NavPlan, PlanError> {
        self.now_ms = self.ms(req.now);
        let agent_id = req.entity.index();
        let mut vehicles = self.live_vehicles();
        if let Some(allowed) = &req.vehicles {
            vehicles.retain(|v| allowed.iter().any(|e| e.index() == v.id));
        }
        let start = match req.start {
            NavStart::Foot(p) => Start::Foot(v64(p)),
            NavStart::InVehicle { vehicle, seat, pos } => {
                Start::InVehicle { vehicle: vehicle.index(), seat, pos: v64(pos) }
            }
            NavStart::Swimming(p) => Start::Swimming(v64(p)),
            NavStart::Falling { pos, parachute } => Start::Falling { pos: v64(pos), parachute },
        };
        let agent = Agent {
            id: agent_id,
            team: req.faction.0.min(255) as u8,
            foot: self.opts.foot,
            may_drive: req.profile.may_drive,
            may_pilot: req.profile.may_pilot,
            modes: req.profile.modes.0 & 0x7F,
        };
        // A goal off the walkable surface within reach of it (a capture point's position on a flag pole or a roof,
        // metres above the ground): the nearest walkable point within a capture area's reach (the planner itself
        // snaps only 4 m in plan and 2 m in height; round BOT-MOVE1, MP_005's base flags).
        let mut goal = v64(req.goal);
        let g32 = v3(req.goal);
        if self.world.nearest_in(self.opts.foot, g32, [4.0, 4.0, 2.0]).is_err()
            && let Ok(n) = self.world.nearest_in(self.opts.foot, g32, GOAL_REACH)
        {
            goal = [f64::from(n.pos[0]), f64::from(n.pos[1]), f64::from(n.pos[2])];
        }
        // A goal that snaps onto an islet next to the agent's island (round BOT-PERF-1, P1: three of MP_012GR's
        // eight objectives sit on 8-25-polygon islands cut off from the level's main island by a step or a wall
        // edge, 0.7-3 m away from it in plan, so every spawn's plan to them failed): the nearest point on the
        // agent's own, larger island within the islet redirect's reach.
        // Round BOT-PERF-2 (review BP1 S3): only once a plan to the goal itself found no path (`NavWorld::plan`).
        let redirect = self.islet_redirect(&start, goal);
        self.last_ask = Some((start, goal, redirect.is_some()));
        if let Some(g) = redirect {
            goal = g;
        }
        let epoch = self.world.epoch();
        let version = self.version;
        let off_keyed = !matches!(start, Start::InVehicle { .. });
        // a stored start is never an in-vehicle one; a goal-caused entry (start None) serves every start kind
        if let Some(Failed::OffMesh(k)) = self.failed.get(&agent_id)
            && k.epoch == epoch
            && k.version == version
            && k.agent == agent
            && k.start.is_none_or(|s| s == start)
            && k.goal == goal
            && options_eq_unweighted(&mut self.opts.mm, &k.options)
        {
            self.failures_reused += 1;
            return Err(PlanError::OffMesh);
        }
        let creq = PlanRequest { agent, start, goal, now_ms: self.now_ms, vehicles, options: self.opts.mm.clone() };
        // The seats held by others as the planner will read them (after this agent's own claims went).
        let mut holders = Vec::new();
        for v in &creq.vehicles {
            for seat in &v.seats {
                if let Some(c) = self.reservations.holder(v.id, seat.index, self.now_ms)
                    && c.agent != agent_id
                {
                    holders.push((v.id, seat.index, c));
                }
            }
        }
        if let Some(Failed::NoPath { version: v, raw, .. }) = self.failed.get(&agent_id)
            && *v == version
            && raw.matches(epoch, &creq, &holders)
        {
            self.failures_reused += 1;
            return Err(PlanError::NoPath);
        }
        // The per-tick budgets (round BOT-PERF-1) are shared first come, first served by the time an agent began to
        // wait: while agents wait, only the longest-waiting ones may spend, so the agents a host asks first each tick
        // do not starve the rest.
        let budgeted = self.opts.plan_budget.is_some() || self.opts.plan_budget_us.is_some();
        if budgeted {
            let now = self.now_ms;
            self.forget_waiters();
            let first = self.waiting.values().map(|w| w.0).min();
            if let Some(f) = first
                && self.waiting.get(&agent_id).is_none_or(|w| w.0 > f)
            {
                self.waiting.entry(agent_id).or_insert((now, now)).1 = now;
                self.plans_deferred += 1;
                return Err(PlanError::WorkLimit);
            }
        }
        // The per-tick search budget (round BOT-PERF-1): once this tick's work is spent, later plans wait a tick.
        let budget = match self.opts.plan_budget {
            Some(b) => {
                if self.tick_work.0 != self.now_ms {
                    self.tick_work = (self.now_ms, 0);
                }
                let left = b.saturating_sub(self.tick_work.1);
                if left == 0 {
                    let now = self.now_ms;
                    self.waiting.entry(agent_id).or_insert((now, now)).1 = now;
                    self.plans_deferred += 1;
                    return Err(PlanError::WorkLimit);
                }
                Some(left)
            }
            None => None,
        };
        let clock = std::time::Instant::now();
        let time_left = match self.opts.plan_budget_us {
            Some(b) => {
                if self.tick_time.0 != self.now_ms {
                    self.tick_time = (self.now_ms, 0);
                }
                let left = b.saturating_sub(self.tick_time.1);
                if left == 0 {
                    let now = self.now_ms;
                    self.waiting.entry(agent_id).or_insert((now, now)).1 = now;
                    self.plans_deferred += 1;
                    return Err(PlanError::WorkLimit);
                }
                Some(left)
            }
            None => None,
        };
        // served this tick: the agent's wait ends (a search cut short below waits again, at the back)
        self.waiting.remove(&agent_id);
        let danger = OverlayDanger(cost);
        let env = MmEnv::new(&self.air, &danger).with_crossings(&self.crossings);
        // A search the budget cut short goes on without a new set-up when the agent asks again for the same goal from
        // about the same start on the same world (round BOT-PERF-1: a set-up per deferred tick cost more than the
        // search it waited for); otherwise it may still go on after the set-up, when the set-up's key is the same.
        let mut stash = None;
        let resumed = match self.pending.remove(&agent_id) {
            Some(p) if p.version == version && p.search.epoch() == epoch && same_ask(p.search.request(), &creq) => {
                Some(p)
            }
            other => {
                stash = other;
                None
            }
        };
        let (mut planner, reach, cause, holders, refining) = if let Some(p) = resumed {
            let refining = p.search.refining();
            (p.search.attach(&env), Some(p.key), p.cause, p.holders, refining)
        } else {
            let planner = match MmPlanner::new(&self.world, &env, &self.reservations, creq) {
                Ok(p) => p,
                Err(e) => {
                    let e = match e {
                        MmError::UnknownClass | MmError::OffMesh => PlanError::OffMesh,
                        // the planner's own limit is no budget cut (review BP1 S1): no path, not remembered
                        MmError::NoPath | MmError::WorkLimit => PlanError::NoPath,
                    };
                    self.pending.remove(&agent_id);
                    self.failures_fresh += 1;
                    let cause = match self.failed.get(&agent_id) {
                        None => CAUSE_FIRST,
                        Some(Failed::NoPath { .. }) => CAUSE_OTHER,
                        Some(Failed::OffMesh(k)) => {
                            if k.epoch != epoch || k.version != version {
                                CAUSE_WORLD
                            } else if k.goal != goal {
                                CAUSE_GOAL
                            } else if k.start.is_some_and(|s| s != start) {
                                CAUSE_START
                            } else {
                                CAUSE_OTHER
                            }
                        }
                    };
                    self.miss_causes[cause] += 1;
                    // the planner's own first step (its goal snap, MmPlanner::init): when it fails, set-up never read
                    // the start or a vehicle, so the answer holds for any start, in a vehicle too (re-review N1)
                    let o = &self.opts.mm;
                    let (r, h) = (o.snap[0] as f32, o.snap[1] as f32);
                    let goal_off = e == PlanError::OffMesh
                        && self
                            .world
                            .nearest_in(agent.foot, [goal[0] as f32, goal[1] as f32, goal[2] as f32], [r, r, h])
                            .is_err();
                    if e == PlanError::OffMesh && (off_keyed || goal_off) {
                        let mut options = self.opts.mm.clone();
                        options.class_time_permille.clear();
                        options.vehicle_time_permille.clear();
                        let start = (!goal_off).then_some(start);
                        let k = OffKey { epoch, version, agent, start, goal, options };
                        self.failed.insert(agent_id, Failed::OffMesh(Box::new(k)));
                    } else {
                        self.failed.remove(&agent_id);
                    }
                    return Err(e);
                }
            };
            let reach = planner.reach_key();
            if let (Some(r), Some(Failed::NoPath { version: v, key, raw, .. })) =
                (&reach, self.failed.get_mut(&agent_id))
                && *v == version
                && key == r
            {
                // Debug builds check the key's contract (re-review S2): the search it stands for must fail too. An
                // edge added to MmPlanner::expand that the key does not record (a position, distance or time gate)
                // shows up here in every debug test run instead of as a stale NoPath in live play. Round BOT-PERF-1:
                // the same check covers a key kept over a world change outside the explored tiles.
                // this request next time without a set-up
                **raw = RawKey { epoch, req: planner.request().clone(), holders };
                #[cfg(debug_assertions)]
                {
                    let mut planner = planner;
                    let r = planner.run(&self.world);
                    debug_assert!(
                        matches!(r, Err(MmError::NoPath | MmError::WorkLimit)),
                        "reach key hit for agent {agent_id}, but the search finds {r:?}"
                    );
                }
                self.pending.remove(&agent_id);
                self.failures_reused += 1;
                return Err(PlanError::NoPath);
            }
            // What a failure of this search is put down to (round BOT-PERF-1).
            let mut cause = match self.failed.get(&agent_id) {
                None => CAUSE_FIRST,
                Some(Failed::OffMesh(_)) => CAUSE_OTHER,
                Some(Failed::NoPath { version: v, key, .. }) => {
                    if *v != version {
                        CAUSE_WORLD
                    } else {
                        reach.as_ref().map_or(CAUSE_UNKEYED, |r| cause_of(key.diff(r)))
                    }
                }
            };
            self.failed.remove(&agent_id);
            // The agent's search the budget cut short goes on when its set-up is the same graph (round BOT-PERF-1).
            let mut refining = false;
            let planner = match (stash, &reach) {
                (Some(p), Some(r)) if p.version == version && p.key == *r && p.search.epoch() == epoch => {
                    cause = p.cause;
                    holders = p.holders;
                    refining = p.search.refining();
                    p.search.attach(&env)
                }
                _ => planner,
            };
            (planner, reach, cause, holders, refining)
        };
        let before = planner.work;
        // a search keyed on nothing (a ride's late driver) cannot be matched again, and a resumed refinement would
        // start its leg again: both run to their end
        let sliced = reach.is_some() && !refining;
        let result = match (budget, time_left) {
            (b, Some(us)) if sliced => {
                let mut work_left = b.unwrap_or(u64::MAX);
                loop {
                    let w0 = planner.work;
                    let r = planner.step(&self.world, PLAN_SLICE_WORK.min(work_left));
                    work_left = work_left.saturating_sub(planner.work - w0);
                    if r.is_some() || work_left == 0 || clock.elapsed().as_micros() as u64 >= us {
                        break r;
                    }
                }
            }
            (Some(b), _) if sliced => planner.step(&self.world, b),
            _ => Some(planner.run(&self.world)),
        };
        if budget.is_some() {
            self.tick_work.1 += planner.work - before;
        }
        if time_left.is_some() {
            self.tick_time.1 += clock.elapsed().as_micros() as u64;
        }
        let plan = match result {
            None => {
                let search = planner.detach();
                let key = reach.expect("a budgeted search is keyed");
                self.pending.insert(agent_id, Pending { search, key, version, cause, holders });
                self.waiting.insert(agent_id, (self.now_ms + 1, self.now_ms));
                self.plans_deferred += 1;
                return Err(PlanError::WorkLimit);
            }
            Some(Ok(p)) => p,
            // the planner's own work limit (MmOptions::max_work): WorkLimit means "ask again next tick" to nemesis
            // (a budget cut), so a search that hit the limit reports no path, not remembered (review BP1 S1)
            Some(Err(MmError::WorkLimit)) => {
                self.failed.remove(&agent_id);
                return Err(PlanError::NoPath);
            }
            Some(Err(e)) => {
                self.failures_fresh += 1;
                self.miss_causes[cause] += 1;
                if e == MmError::NoPath
                    && let Some(key) = reach
                {
                    let explored = planner.explored_tiles(&self.world);
                    let raw = Box::new(RawKey { epoch, req: planner.request().clone(), holders });
                    let generation = self.world.generation();
                    self.failed.insert(agent_id, Failed::NoPath { version, key, raw, explored, generation });
                }
                return Err(match e {
                    MmError::NoPath => PlanError::NoPath,
                    _ => PlanError::OffMesh,
                });
            }
        };
        // A new plan replaces the agent's earlier ones (and their seat claims); until now the agent may have followed
        // them (round BOT-PERF-2, review BP1 S5). A refused claim leaves the plan usable: `check_plan` reports the
        // lost seat and the executor replans.
        self.release_agent_plans(agent_id);
        let _ = plan.reserve(&mut self.reservations, agent_id, self.now_ms);
        let id = self.next_plan;
        self.next_plan = self.next_plan.wrapping_add(1).max(1);
        self.plans_made += 1;
        let legs = plan.legs.iter().map(|l| self.leg_to_nav(l)).collect();
        let out = NavPlan {
            id: PlanId(id),
            legs,
            eta_s: plan.eta as f32,
            cost: plan.cost as f32 / 1000.0,
            danger: plan.danger as f32,
            made_at: req.now,
        };
        self.plans.insert(id, HeldPlan { plan, agent: agent_id });
        Ok(out)
    }

    /// Drops what the plan budget keeps for agents that stopped asking (review BP1 S4 / N3).
    fn forget_waiters(&mut self) {
        let now = self.now_ms;
        self.waiting.retain(|_, w| now.saturating_sub(w.1) <= WAIT_FORGET_MS);
        let waiting = &self.waiting;
        self.pending.retain(|a, _| waiting.contains_key(a));
    }
}

/// How far [`NavWorld::posture_at`] looks for the surface round its point (half extents, metres): a step's width
/// across, a storey's height up and down.
pub const POSTURE_EXT: [f32; 3] = [0.3, 0.3, 1.0];

/// The posture a polygon's flags leave room for (round BOT-PERF-2): crouch on a crouch-only polygon, prone on a
/// prone-only one, else stand.
pub fn posture_of(flags: u16) -> NavPosture {
    use causeway_format::nav::{POLY_CROUCH, POLY_PRONE, POLY_STAND};
    if flags & POLY_STAND != 0 {
        NavPosture::Stand
    } else if flags & POLY_CROUCH != 0 {
        NavPosture::Crouch
    } else if flags & POLY_PRONE != 0 {
        NavPosture::Prone
    } else {
        NavPosture::Stand
    }
}

impl NavWorld for CausewayNav {
    fn is_traversable(&self, point: NVec3, domain: LocomotionDomain) -> bool {
        self.world.nearest(self.class_for(domain), v3(point), 1.0).is_ok()
    }

    fn find_path(
        &self,
        start: NVec3,
        goal: NVec3,
        domain: LocomotionDomain,
        cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        let class = self.class_for(domain);
        let base = AreaCosts::for_class(&self.world.class(class)?);
        let overlay = PointCost { world: &self.world, base, overlay: cost, mode: leg_mode_of_domain(domain) };
        let p = self.world.find_path_with(class, v3(start), v3(goal), &PlanOptions::default(), overlay).ok()?;
        Some(NavPath { waypoints: p.points.iter().map(|w| n3(w.pos)).collect() })
    }

    fn capabilities(&self) -> NavCaps {
        let t = self.tact.is_some();
        NavCaps {
            multimodal: true,
            seats: true,
            cover: t,
            visibility: t,
            exposure: t,
            perches: t,
            lanes: t && self.opts.lanes,
            events: true,
        }
    }

    fn nearest(&self, point: NVec3, domain: LocomotionDomain, max_dist: f32) -> Option<NVec3> {
        self.world.nearest(self.class_for(domain), v3(point), max_dist).ok().map(|n| n3(n.pos))
    }

    fn posture_at(&self, point: NVec3, domain: LocomotionDomain) -> NavPosture {
        let class = self.class_for(domain);
        self.world
            .nearest_in(class, v3(point), POSTURE_EXT)
            .ok()
            .and_then(|n| self.world.poly_attrs(n.poly))
            .map_or(NavPosture::Stand, |a| posture_of(a.flags))
    }

    fn raycast(&self, from: NVec3, to: NVec3, domain: LocomotionDomain) -> Option<NVec3> {
        let class = self.class_for(domain);
        let start = self.world.nearest(class, v3(from), 1.0).ok()?;
        let cost = AreaCosts::for_class(&self.world.class(class)?);
        let h = self.world.raycast(start, v3(to), &cost).ok()?;
        h.hit.then(|| n3(h.pos))
    }

    fn plan(&mut self, req: &NavPlanRequest, cost: &dyn CostOverlay) -> Result<NavPlan, PlanError> {
        let agent = req.entity.index();
        let mut r = self.plan_inner(req, cost);
        // Review BP1 S3: a foot plan to a goal on an islet that found no path goes to the nearest point of the
        // agent's island beside it, remembered for this world so the next ask goes there at once.
        if r == Err(PlanError::NoPath)
            && let Some((start, goal, false)) = self.last_ask
            && let Some((key, to)) = self.islet_goal(&start, goal)
        {
            let generation = self.world.generation();
            if self.islets.0 != generation {
                self.islets = (generation, BTreeMap::new());
            }
            self.islets.1.insert(key, to);
            r = self.plan_inner(req, cost);
        }
        // Review BP1 S4 / S5: an agent answered (a plan, a failure, from memory or not) stops waiting for the budget;
        // its earlier plans are released unless the answer is a deferral (it follows them meanwhile).
        if r != Err(PlanError::WorkLimit) {
            self.waiting.remove(&agent);
            self.pending.remove(&agent);
            if r.is_err() {
                self.release_agent_plans(agent);
            }
        }
        r
    }

    fn refine_leg(&mut self, plan: PlanId, leg: usize, from: Option<NVec3>) -> Option<NavLeg> {
        let held = self.plans.get(&plan.0)?;
        let mut l = held.plan.legs.get(leg)?.clone();
        if let Some(f) = from {
            let f = v64(f);
            let d = ((f[0] - l.start[0]).powi(2) + (f[1] - l.start[1]).powi(2)).sqrt();
            // Vehicle and foot legs refine from where the agent is now; falls and swims keep their planned line.
            if d > 3.0 && !matches!(l.mode, Mode::Parachute | Mode::Swim) {
                l.start = f;
                if let Some(r) = l.route.first_mut() {
                    *r = f;
                }
            }
        }
        let vehicles = self.live_vehicles();
        let danger = NoDangerHere;
        let env = MmEnv::new(&self.air, &danger);
        let g = LegRefiner::new(&self.world, &env, &l, &self.opts.mm, &vehicles).run(&self.world);
        if let Geometry::Foot(p) = &g {
            l.actions = actions_of(p);
        }
        l.geometry = g;
        let out = self.leg_to_nav(&l);
        if let Some(h) = self.plans.get_mut(&plan.0)
            && let Some(slot) = h.plan.legs.get_mut(leg)
        {
            *slot = l;
        }
        Some(out)
    }

    fn check_plan(&self, plan: PlanId, entity: EntityId, now: Tick) -> Result<(), ReplanReason> {
        let Some(h) = self.plans.get(&plan.0) else { return Err(ReplanReason::UnknownPlan) };
        let vehicles = self.live_vehicles();
        h.plan
            .check(&self.world, &vehicles, &self.reservations, entity.index(), self.ms(now), self.opts.moved_m)
            .map_err(|r| match r {
                Replan::TilesChanged => ReplanReason::WorldChanged,
                Replan::VehicleGone(v) => ReplanReason::VehicleGone(self.entity_of(v)),
                Replan::SeatTaken { vehicle, seat } => {
                    ReplanReason::SeatTaken { vehicle: self.entity_of(vehicle), seat }
                }
                Replan::ReservationLost { vehicle, seat } => {
                    ReplanReason::ReservationLost { vehicle: self.entity_of(vehicle), seat }
                }
                Replan::VehicleMoved(v, m) => {
                    ReplanReason::VehicleMoved { vehicle: self.entity_of(v), metres: m as f32 }
                }
                // Round BOT-45b: the ride's driver is gone; nemesis sees the driver's seat lost to the ride.
                Replan::NoDriver { vehicle, seat } => {
                    ReplanReason::ReservationLost { vehicle: self.entity_of(vehicle), seat }
                }
            })
    }

    fn release_plan(&mut self, plan: PlanId, entity: EntityId) {
        if let Some(h) = self.plans.remove(&plan.0) {
            for c in &h.plan.claims {
                self.reservations.release(c.vehicle, c.seat, entity.index());
            }
        }
    }

    fn reserve_seat(&mut self, vehicle: EntityId, seat: u8, entity: EntityId, now: Tick, until: Tick) -> bool {
        let (now_ms, until_ms) = (self.ms(now), self.ms(until));
        self.reservations.reserve(vehicle.index(), seat, entity.index(), now_ms, until_ms, now_ms).is_ok()
    }

    fn release_seat(&mut self, vehicle: EntityId, seat: u8, entity: EntityId) {
        self.reservations.release(vehicle.index(), seat, entity.index());
    }

    fn observe(&mut self, now: Tick, vehicles: &[NavVehicleState]) {
        self.now_ms = self.ms(now);
        for s in vehicles {
            if let Some(e) = self.vehicles.get_mut(&s.entity.index()) {
                e.state = Some(*s);
            }
        }
        let _ = self.reservations.expire(self.now_ms);
        self.forget_waiters();
        if let Some(b) = self.opts.rebuild_budget {
            self.rebuild_step(b);
        }
    }

    fn apply_event(&mut self, event: &NavEvent) -> NavChange {
        self.events_applied += 1;
        let cw = match *event {
            NavEvent::PartState { object, part, state } => CwEvent::PartState { object, part, state },
            NavEvent::ObjectCollapsed { object } => CwEvent::ObjectCollapsed { object },
            NavEvent::LinkState { link, open } => CwEvent::LinkState { link, open },
            NavEvent::BlockerCylinder { id, center, radius, height } => {
                CwEvent::BlockerAdd { id, shape: Shape::Cylinder { base: v3(center), radius, height } }
            }
            NavEvent::BlockerRemove { id } => CwEvent::BlockerRemove { id },
            NavEvent::SeatOccupancy { vehicle, seat, occupant } => {
                let occ = occupant.map(|o| o.index());
                if let Some(e) = self.vehicles.get_mut(&vehicle.index())
                    && let Some(s) = e.template.seats.iter_mut().find(|s| s.index == seat)
                {
                    s.occupant = occ;
                }
                let _ = self.reservations.occupied(vehicle.index(), seat, occ);
                // A seat the agent got into is no longer a claim of its plan (nor the vehicle a meeting to check):
                // the plan holds after the agent leaves it again and the vehicle drives off.
                if let Some(o) = occ {
                    for h in self.plans.values_mut().filter(|h| h.agent == o) {
                        h.plan.claims.retain(|c| !(c.vehicle == vehicle.index() && c.seat == seat));
                        h.plan.meets.retain(|m| m.vehicle != vehicle.index());
                    }
                }
                return NavChange { world_changed: false, vehicles_changed: true };
            }
            NavEvent::VehicleGone { vehicle } => {
                if let Some(e) = self.vehicles.get_mut(&vehicle.index()) {
                    e.gone = true;
                }
                let _ = self.reservations.vehicle_gone(vehicle.index());
                return NavChange { world_changed: false, vehicles_changed: true };
            }
            NavEvent::Custom(_) => return NavChange::default(),
        };
        let inv = self.world.apply(&cw);
        let changed = !inv.tiles.is_empty() || !inv.links.is_empty() || !inv.uncached.is_empty();
        if changed {
            let mut tiles: Vec<TileKey> = inv.tiles.iter().chain(&inv.links).chain(&inv.uncached).copied().collect();
            if self.opts.rebuild_budget.is_none() && self.worker.is_none() {
                tiles.extend(self.rebuild_all());
            }
            self.version += 1;
            self.world_changed(&tiles);
        }
        NavChange { world_changed: changed, vehicles_changed: false }
    }

    fn version(&self) -> u64 {
        self.version
    }

    fn cover(&self, q: &NavCoverQuery, out: &mut Vec<NavCover>) {
        let Some(t) = self.tact.as_ref() else { return };
        let cq = CoverQuery {
            center: v3(q.center),
            radius: q.radius,
            dz: 2.0,
            threat: q.threat.map(v3),
            min_kind: if q.full_only { COVER_FULL } else { COVER_HALF },
            verify: q.threat.is_some(),
        };
        let mut v = Vec::new();
        t.cover(&self.world, &cq, &mut v);
        out.extend(v.into_iter().map(|c| NavCover {
            pos: n3(c.pos),
            dir: NVec3::new(c.dir[0], c.dir[1], 0.0),
            height: c.height,
            full: c.kind == COVER_FULL,
            destructible: c.part != u16::MAX,
            exposure: c.exposure,
        }));
    }

    fn visible(&self, from: NVec3, to: NVec3) -> Option<bool> {
        self.tact.as_ref().map(|t| t.visible(&self.world, v3(from), v3(to)))
    }

    /// The highest solid (ground, roofs, trees, the sea surface) at a point from the air layer's flight field (round
    /// BOT-15): the true top, not the flight floor (that one is raised by the class's clearance, and a pilot keeps
    /// its own). The first air class's field that covers the point answers; none without an `AIRF` chunk.
    fn air_floor(&self, x: f32, y: f32) -> Option<f32> {
        self.air.fields.iter().find_map(|(_, f)| f.top_z(f64::from(x), f64::from(y))).map(|z| z as f32)
    }

    fn exposure(&self, p: NVec3) -> Option<f32> {
        let t = self.tact.as_ref()?;
        let e = t.exposure_at(v3(p), CROUCH)?;
        let max = t.exposure_max()[CROUCH].max(1);
        Some(e as f32 / max as f32)
    }

    fn perches(&self, q: &PerchQuery, out: &mut Vec<NavPerch>) {
        let Some(t) = self.tact.as_ref() else { return };
        let mut objectives: Vec<(u32, u32)> = Vec::new();
        for &(p, w) in &q.front {
            if let Some(o) = self.nearest_objective(v3(p), 40.0)
                && !objectives.iter().any(|x| x.0 == o)
            {
                objectives.push((o, w));
            }
        }
        let vq = VantageQuery {
            center: q.center.map(v3),
            radius: q.radius,
            role: match q.role {
                PerchRole::Sniper => ROLE_SNIPER,
                PerchRole::MachineGun => ROLE_MG,
                PerchRole::AntiTank => ROLE_AT,
            },
            team: q.faction.0.min(255) as u8,
            objectives,
        };
        let mut v = Vec::new();
        t.vantage_points(&self.world, &vq, &mut v);
        out.extend(v.into_iter().map(|p| NavPerch {
            id: p.index,
            pos: n3(p.pos),
            score: p.score,
            height: p.height,
            exposure: p.exposure,
        }));
    }

    fn perch_valid(&self, id: u32) -> bool {
        self.tact.as_ref().is_none_or(|t| t.perch_valid(&self.world, id))
    }

    fn lanes(&self, from: NVec3, to: NVec3, mode: LegMode, out: &mut Vec<NavLane>) {
        let Some(t) = self.tact.as_ref().filter(|_| self.opts.lanes) else { return };
        let class = match mode {
            LegMode::Ground => self.opts.ground.unwrap_or(self.opts.foot),
            LegMode::Boat => self.opts.boat.unwrap_or(self.opts.foot),
            _ => self.opts.foot,
        };
        let Some(objective) = self.nearest_objective(v3(to), 60.0) else { return };
        let f = v3(from);
        let d2 = |q: [f32; 3]| (q[0] - f[0]).powi(2) + (q[1] - f[1]).powi(2);
        let Some(spawn) = self.spawns.iter().min_by(|a, b| d2(a.1).total_cmp(&d2(b.1)).then(a.0.cmp(&b.0))) else {
            return;
        };
        for i in t.lanes_for(class, spawn.0, objective) {
            let Some(l) = t.lane(i) else { continue };
            out.push(NavLane {
                id: i,
                rank: l.lane.rank,
                points: l.points.iter().map(|p| n3(p.0)).collect(),
                length: l.lane.length_dm as f32 / 10.0,
                overlap_pm: l.lane.overlap_pm,
                open: t.lane_open(&self.world, i),
            });
        }
    }

    fn avoid(
        &self,
        me: (NVec3, NVec3, f32),
        neighbours: &[(NVec3, NVec3, f32)],
        pref_vel: NVec3,
        max_speed: f32,
    ) -> Option<NVec3> {
        let k = |p: &(NVec3, NVec3, f32)| causeway_steer::AgentKinematics {
            pos: v3(p.0),
            vel: v3(p.1),
            radius: p.2,
            max_speed,
        };
        let nb: Vec<_> = neighbours.iter().map(k).collect();
        Some(n3(causeway_steer::avoid(&k(&me), &nb, v3(pref_vel))))
    }
}

fn leg_mode_of_domain(d: LocomotionDomain) -> LegMode {
    match d {
        LocomotionDomain::Wheeled | LocomotionDomain::Tracked | LocomotionDomain::Amphibious => LegMode::Ground,
        LocomotionDomain::Naval => LegMode::Boat,
        LocomotionDomain::RotaryAir => LegMode::Heli,
        LocomotionDomain::FixedWingAir => LegMode::Plane,
        LocomotionDomain::Foot | LocomotionDomain::Stationary => LegMode::Foot,
    }
}

/// Refinement keeps the route the planner chose under the agent's overlay; no extra danger there.
struct NoDangerHere;

impl Danger for NoDangerHere {
    fn cost_per_mille(&self, _mode: Mode, _p: [f64; 3]) -> u32 {
        0
    }
}

/// A single-domain search priced with nemesis's overlay at polygon centres (factor raised by the overlay's per
/// mille, never lowered, so the A* heuristic stays admissible).
struct PointCost<'a, 'w> {
    world: &'a World<'w>,
    base: AreaCosts,
    overlay: &'a dyn CostOverlay,
    mode: LegMode,
}

impl CostModel for PointCost<'_, '_> {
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
        let f = self.base.poly(area, flags, part)?;
        let extra = self.world.poly_center(poly).map_or(0, |c| self.overlay.cost_per_mille(self.mode, n3(c)));
        let add = (u64::from(f) * u64::from(extra) / 1000).min(u64::from(u32::MAX / 2)) as u32;
        Some(f.saturating_add(add))
    }
}

/// causeway's world seen through nemesis's single-domain `NavBackend` (one agent class).
pub struct Bridge<'w, 'a> {
    world: &'w World<'a>,
    class: AgentClassId,
}

impl std::fmt::Debug for Bridge<'_, '_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Bridge").field("class", &self.class).finish_non_exhaustive()
    }
}

impl<'w, 'a> Bridge<'w, 'a> {
    /// A bridge answering for one agent class.
    pub fn new(world: &'w World<'a>, class: AgentClassId) -> Self {
        Self { world, class }
    }

    /// `NavBackend::is_traversable`: is there navmesh within 1 m of `p`?
    pub fn is_traversable(&self, p: Vec3) -> bool {
        self.world.nearest(self.class, p, 1.0).is_ok()
    }

    /// `NavBackend::find_path`: a polyline from `from` to `to` (start and goal snapped onto the mesh within 4 m),
    /// `None` when there is no route.
    pub fn find_path(&self, from: Vec3, to: Vec3) -> Option<Vec<Vec3>> {
        self.world.find_path(self.class, from, to).ok().map(|p| p.positions())
    }

    /// Steering for an agent of this class (forwarded to causeway-steer).
    pub fn avoid(
        &self,
        me: &causeway_steer::AgentKinematics,
        neighbours: &[causeway_steer::AgentKinematics],
        pref_vel: Vec3,
    ) -> Vec3 {
        causeway_steer::avoid(me, neighbours, pref_vel)
    }
}

impl nemesis_nav::NavBackend for Bridge<'_, '_> {
    fn is_traversable(&self, point: NVec3, _domain: LocomotionDomain) -> bool {
        Bridge::is_traversable(self, v3(point))
    }

    fn find_path(&self, start: NVec3, goal: NVec3, _domain: LocomotionDomain) -> Option<NavPath> {
        Bridge::find_path(self, v3(start), v3(goal)).map(|w| NavPath { waypoints: w.into_iter().map(n3).collect() })
    }
}
