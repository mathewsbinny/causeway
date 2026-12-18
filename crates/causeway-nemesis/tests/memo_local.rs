//! Round BOT-PERF-1: a remembered `NoPath` lives on through destruction far from what its search explored, and goes
//! when the destruction is near it; a search the per-tick budget cuts short goes on in the agent's next request and
//! ends as an uncut one does. Debug builds also re-run the search on every remembered answer (the bridge's
//! `debug_assert`), so each kept `NoPath` here is checked against a full search on the changed world.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav, MISS_CAUSES};
use causeway_runtime::World;
use nemesis_nav::{NavAgentProfile, NavEvent, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

const GOAL: Vec3 = Vec3 { x: 100.0, y: 20.0, z: 0.0 };
const IN_PEN: Vec3 = Vec3 { x: 20.0, y: 20.0, z: 0.0 };
const OUTSIDE: Vec3 = Vec3 { x: 50.0, y: 20.0, z: 0.0 };

/// A walled pen (x 8-32, y 8-32) on a 200 x 40 m field: three static walls and a destructible east wall (object
/// 400); a destructible wall standing alone far east (object 500, x 170).
fn pen() -> Scene {
    let mut b = SceneBuilder::new("pen_and_far_wall");
    b.add_heightfield([0.0, 0.0], 201, 41, 1.0, |_, _| 0.0);
    b.add_box([8.0, 8.0, 0.0], [32.0, 9.0, 3.0], PieceKind::Static);
    b.add_box([8.0, 31.0, 0.0], [32.0, 32.0, 3.0], PieceKind::Static);
    b.add_box([8.0, 8.0, 0.0], [9.0, 32.0, 3.0], PieceKind::Static);
    let east = b.add_object(400, &[2], None, 0);
    b.add_part_box([31.0, 9.0, 0.0], [32.0, 31.0, 3.0], east[0], 0);
    b.add_part_box([31.0, 9.0, 0.0], [32.0, 31.0, 0.1], east[0], 1);
    let far = b.add_object(500, &[2], None, 0);
    b.add_part_box([170.0, 10.0, 0.0], [171.0, 30.0, 3.0], far[0], 0);
    b.add_part_box([170.0, 10.0, 0.0], [171.0, 30.0, 0.1], far[0], 1);
    b.seed(SeedKind::SoldierSpawn, 1, [IN_PEN.x, IN_PEN.y, 0.0]);
    b.seed(SeedKind::SoldierSpawn, 1, [OUTSIDE.x, OUTSIDE.y, 0.0]);
    b.seed(SeedKind::Objective, 0, [GOAL.x, GOAL.y, 0.0]);
    b.scene
}

fn nav_bytes() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| bake(&pen().to_bytes(), BakeOptions::default()).expect("bake").0)
}

fn bridge() -> CausewayNav {
    let classes = World::load(nav_bytes()).expect("world").classes().to_vec();
    CausewayNav::new(nav_bytes(), BridgeOptions::default())
        .expect("bridge")
        .with_rebuilder(Box::new(Rebuilder::new(&classes)))
}

fn req(now: u64, start: Vec3) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(1, 0),
        entity: EntityId::new(1, 0),
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal: GOAL,
        now: Tick(now),
        profile: NavAgentProfile::default(),
        vehicles: Some(Vec::new()),
    }
}

fn fall(nav: &mut CausewayNav, object: u32) {
    assert!(nav.apply_event(&NavEvent::PartState { object, part: 0, state: 1 }).world_changed, "object {object}");
}

fn cause(nav: &CausewayNav, name: &str) -> u64 {
    nav.counters().miss_causes[MISS_CAUSES.iter().position(|c| *c == name).expect("cause")]
}

#[test]
fn a_no_path_is_kept_over_destruction_far_from_its_search_and_dropped_near_it() {
    let mut nav = bridge();
    assert_eq!(nav.plan(&req(1, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    assert_eq!((nav.failures_fresh(), cause(&nav, "first")), (1, 1));
    // the far wall falls: 140 m from the pen, the remembered failure stays
    fall(&mut nav, 500);
    assert_eq!(nav.counters().failures_kept, 1);
    // a jittered start (another raw request, the same polygon): answered from the kept key without a search
    let jitter = Vec3::new(IN_PEN.x + 0.01, IN_PEN.y, 0.0);
    assert_eq!(nav.plan(&req(2, jitter), &NoOverlay).err(), Some(PlanError::NoPath));
    assert_eq!((nav.failures_reused(), nav.failures_fresh()), (1, 1));
    // a fresh bridge over the same changed world agrees
    let mut fresh = bridge();
    fall(&mut fresh, 500);
    assert_eq!(fresh.plan(&req(2, jitter), &NoOverlay).err(), Some(PlanError::NoPath));
    // the pen's own east wall falls: the failure goes and the bot plans out over the rubble
    fall(&mut nav, 400);
    assert_eq!(nav.counters().failures_kept, 1);
    let out = nav.plan(&req(3, IN_PEN), &NoOverlay);
    assert!(out.is_ok(), "{out:?}");
    fall(&mut fresh, 400);
    assert!(fresh.plan(&req(3, IN_PEN), &NoOverlay).is_ok());
}

#[test]
fn a_no_path_after_a_near_change_is_put_down_to_the_world() {
    let mut nav = bridge();
    assert_eq!(nav.plan(&req(1, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    // a blocker in the pen changes tiles the search explored: the failure goes; the next one is the world's
    assert!(
        nav.apply_event(&NavEvent::BlockerCylinder {
            id: 1,
            center: Vec3::new(15.0, 15.0, 0.0),
            radius: 1.0,
            height: 2.0
        })
        .world_changed
    );
    assert_eq!(nav.counters().failures_kept, 0);
    assert_eq!(nav.plan(&req(2, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    assert_eq!((nav.failures_fresh(), cause(&nav, "first"), cause(&nav, "world")), (2, 1, 1), "{:?}", nav.counters());
}

/// Plans `start` to the goal with a tick budget of `work`, asking again each tick (as nemesis does after
/// `WorkLimit`), the start moved a millimetre each tick: the answer and the ticks it took.
fn budgeted(nav: &mut CausewayNav, work: u64, start: Vec3) -> (Result<NavPlan, PlanError>, u64) {
    nav.set_plan_budget(Some(work));
    let mut tick = 1u64;
    loop {
        let s = Vec3::new(start.x + 0.001 * (tick % 3) as f32, start.y, start.z);
        match nav.plan(&req(tick, s), &NoOverlay) {
            Err(PlanError::WorkLimit) => {
                tick += 1;
                assert!(tick < 100_000, "no end");
            }
            r => return (r, tick),
        }
    }
}

#[test]
fn a_search_cut_by_the_tick_budget_goes_on_next_tick_and_ends_alike() {
    // a NoPath: the same answer, remembered alike
    let mut whole = bridge();
    let all = whole.plan(&req(1, IN_PEN), &NoOverlay);
    let mut cut = bridge();
    let (r, ticks) = budgeted(&mut cut, 5, IN_PEN);
    assert_eq!(r.err(), all.err());
    // round BOT-PERF-2: the pen is an island of its own, so set-up answers at once (no search to cut)
    assert_eq!(ticks, 1);
    assert_eq!(cut.counters().plans_deferred, 0);
    assert_eq!(cut.counters().failures_fresh, 1);
    // asked again: remembered, no search
    assert_eq!(cut.plan(&req(ticks + 1, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    assert_eq!(cut.failures_reused(), 1);
    // a plan: found too, to the same goal, with the same modes
    let mut whole = bridge();
    let all = whole.plan(&req(1, OUTSIDE), &NoOverlay).expect("plan");
    let mut cut = bridge();
    let (r, ticks) = budgeted(&mut cut, 3, OUTSIDE);
    let p = r.expect("plan");
    assert!(ticks > 1, "the search was cut ({ticks} ticks)");
    assert_eq!(p.legs.iter().map(|l| l.mode).collect::<Vec<_>>(), all.legs.iter().map(|l| l.mode).collect::<Vec<_>>());
    let (a, b) = (p.legs.last().expect("leg").end, all.legs.last().expect("leg").end);
    assert!(a.distance(b) < 0.5, "{a:?} {b:?}");
    // without a budget nothing is deferred
    assert_eq!(whole.counters().plans_deferred, 0);
}

#[test]
fn a_search_cut_by_the_tick_time_budget_goes_on_and_ends_alike() {
    // 1 us a tick (with 3 work, so this small scene's searches span ticks): every tick spends one slice and stops;
    // the answers are the uncut ones
    let run = |start: Vec3| {
        let mut nav = bridge();
        nav.set_plan_budget_us(Some(1));
        nav.set_plan_budget(Some(3));
        let mut tick = 1u64;
        loop {
            match nav.plan(&req(tick, start), &NoOverlay) {
                Err(PlanError::WorkLimit) => {
                    tick += 1;
                    assert!(tick < 1_000_000, "no end");
                }
                r => return (r, tick, nav.counters().plans_deferred),
            }
        }
    };
    let (r, ticks, deferred) = run(IN_PEN);
    assert_eq!(r.err(), Some(PlanError::NoPath));
    // the pen's search may end within its first slice; every tick before the answer was a deferral
    assert_eq!(deferred, ticks - 1);
    let (r, ticks, deferred) = run(OUTSIDE);
    assert!(ticks > 1 && deferred == ticks - 1, "the plan was cut: {ticks} {deferred}");
    let all = bridge().plan(&req(1, OUTSIDE), &NoOverlay).expect("plan");
    let p = r.expect("plan");
    assert!(p.legs.last().expect("leg").end.distance(all.legs.last().expect("leg").end) < 0.5);
}

#[test]
fn a_no_path_is_kept_over_a_far_rebuild_sliced_over_ticks() {
    // Review BP1 T4: with a tile budget the destroyed tiles are queued by the event and swapped in by `observe`
    // (two version moves); the far wall's change keeps the pen's failure through both.
    let classes = World::load(nav_bytes()).expect("world").classes().to_vec();
    let opts =
        BridgeOptions { rebuild_budget: Some(causeway_runtime::RebuildBudget::tiles(1)), ..BridgeOptions::default() };
    let mut nav =
        CausewayNav::new(nav_bytes(), opts).expect("bridge").with_rebuilder(Box::new(Rebuilder::new(&classes)));
    assert_eq!(nav.plan(&req(1, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    fall(&mut nav, 500);
    let v = nav.version();
    for t in 2..40 {
        nav.observe(Tick(t), &[]);
    }
    assert!(nav.version() > v, "the queued tiles were rebuilt");
    assert!(nav.counters().failures_kept >= 2, "{:?}", nav.counters());
    let jitter = Vec3::new(IN_PEN.x + 0.01, IN_PEN.y, 0.0);
    assert_eq!(nav.plan(&req(40, jitter), &NoOverlay).err(), Some(PlanError::NoPath));
    assert_eq!((nav.failures_reused(), nav.failures_fresh()), (1, 1));
}

#[test]
fn a_worker_thread_rebuilds_the_tiles_and_swaps_them_in_on_observe() {
    // Round BOT-PERF-2: the pen's wall falls; the worker builds its tiles off the calling thread, observe swaps them
    // in; the bot then plans out over the rubble as with tiles built in-line, and the world matches.
    let classes = World::load(nav_bytes()).expect("world").classes().to_vec();
    let mut nav = CausewayNav::new(nav_bytes(), BridgeOptions::default())
        .expect("bridge")
        .with_rebuild_worker(std::sync::Arc::new(Rebuilder::new(&classes)));
    assert_eq!(nav.plan(&req(1, IN_PEN), &NoOverlay).err(), Some(PlanError::NoPath));
    fall(&mut nav, 400);
    assert!(nav.counters().pending > 0, "queued, not rebuilt in apply_event");
    let mut t = 2;
    while nav.counters().pending > 0 || nav.rebuilds_in_flight() > 0 {
        nav.observe(Tick(t), &[]);
        t += 1;
        std::thread::sleep(std::time::Duration::from_millis(2));
        assert!(t < 20_000, "the worker never finished");
    }
    let out = nav.plan(&req(t, IN_PEN), &NoOverlay).expect("out of the pen");
    let mut inline = bridge();
    fall(&mut inline, 400);
    let p = inline.plan(&req(t, IN_PEN), &NoOverlay).expect("out of the pen, in-line");
    assert_eq!(nav.counters().tiles_rebuilt, inline.counters().tiles_rebuilt);
    assert_eq!(out.legs.len(), p.legs.len());
    assert!((out.eta_s - p.eta_s).abs() < 1e-3, "{} {}", out.eta_s, p.eta_s);
    drop(nav); // joins the worker
}

/// A builder that panics on its first tile, then builds as [`Rebuilder`] does (review BP2 S3).
struct DiesOnce(Rebuilder, std::sync::atomic::AtomicBool);

impl causeway_runtime::TileBuilder for DiesOnce {
    fn build(&self, job: &causeway_runtime::RebuildJob) -> Option<causeway_format::nav::NavTile> {
        if !self.1.swap(true, std::sync::atomic::Ordering::SeqCst) {
            panic!("test: the worker's builder dies on its first tile");
        }
        self.0.build(job)
    }
}

#[test]
fn a_dead_worker_hands_over_to_in_line_builds_and_loses_no_tile() {
    let classes = World::load(nav_bytes()).expect("world").classes().to_vec();
    let builder = std::sync::Arc::new(DiesOnce(Rebuilder::new(&classes), std::sync::atomic::AtomicBool::new(false)));
    let mut nav = CausewayNav::new(nav_bytes(), BridgeOptions::default()).expect("bridge").with_rebuild_worker(builder);
    fall(&mut nav, 400);
    let mut t = 2;
    while nav.counters().pending > 0 || nav.rebuilds_in_flight() > 0 {
        nav.observe(Tick(t), &[]);
        t += 1;
        std::thread::sleep(std::time::Duration::from_millis(2));
        assert!(t < 20_000, "the tiles were never rebuilt");
    }
    assert_eq!(nav.worker_fallbacks(), 1);
    let mut inline = bridge();
    fall(&mut inline, 400);
    assert_eq!(nav.counters().tiles_rebuilt, inline.counters().tiles_rebuilt, "the dead worker's tile built again");
    nav.plan(&req(t, IN_PEN), &NoOverlay).expect("out of the pen over the rubble");
}

/// A builder that takes `ms` per tile.
struct Slow(Rebuilder, u64);

impl causeway_runtime::TileBuilder for Slow {
    fn build(&self, job: &causeway_runtime::RebuildJob) -> Option<causeway_format::nav::NavTile> {
        std::thread::sleep(std::time::Duration::from_millis(self.1));
        self.0.build(job)
    }
}

#[test]
fn dropping_the_bridge_stops_its_worker_after_the_tile_in_hand() {
    // review BP2 S4: the tiles still queued for the worker are not built on drop (a level change drops the bridge
    // under the host's lock)
    let classes = World::load(nav_bytes()).expect("world").classes().to_vec();
    let opts =
        BridgeOptions { rebuild_budget: Some(causeway_runtime::RebuildBudget::tiles(8)), ..BridgeOptions::default() };
    let mut nav = CausewayNav::new(nav_bytes(), opts)
        .expect("bridge")
        .with_rebuild_worker(std::sync::Arc::new(Slow(Rebuilder::new(&classes), 400)));
    fall(&mut nav, 400);
    fall(&mut nav, 500);
    nav.observe(Tick(2), &[]);
    let sent = nav.rebuilds_in_flight();
    assert!(sent >= 2, "jobs out: {sent}");
    let t0 = std::time::Instant::now();
    drop(nav);
    let ms = t0.elapsed().as_millis();
    assert!(ms < 700, "drop took {ms} ms with {sent} tiles of 400 ms queued: it built the queue");
}
