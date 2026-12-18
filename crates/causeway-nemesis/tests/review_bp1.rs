//! Round BOT-PERF-2: the independent review of round BOT-PERF-1 (REVIEW-BP1) as tests.
//! - S1: the planner's own work limit is a `NoPath` (not remembered), with budgets off and under a time budget alike;
//! - S2: a door closing on a plan's route fails its check (a link change swaps no tile);
//! - S4: an agent answered from memory leaves the budget queue at once, so the others are not held up.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::nav::LinkKind;
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav};
use nemesis_nav::{NavAgentProfile, NavEvent, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError, ReplanReason};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

const WEST: Vec3 = Vec3 { x: 20.0, y: 20.0, z: 0.0 };
const EAST: Vec3 = Vec3 { x: 100.0, y: 20.0, z: 0.0 };

/// A 120 x 40 m field cut in two by a wall at x 50-51 with a door link through it at y 20 (link id 0).
fn walled() -> Scene {
    let mut b = SceneBuilder::new("door_wall");
    b.add_heightfield([0.0, 0.0], 121, 41, 1.0, |_, _| 0.0);
    b.add_box([50.0, -1.0, 0.0], [51.0, 41.0, 3.0], PieceKind::Static);
    b.link(LinkKind::Door, [48.5, 20.0, 0.0], [52.5, 20.0, 0.0], 1.0);
    b.seed(SeedKind::SoldierSpawn, 1, [WEST.x, WEST.y, 0.0]);
    b.seed(SeedKind::Objective, 0, [EAST.x, EAST.y, 0.0]);
    b.scene
}

fn bridge_with(opts: BridgeOptions) -> CausewayNav {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    let bytes = NAV.get_or_init(|| bake(&walled().to_bytes(), BakeOptions::default()).expect("bake").0);
    CausewayNav::new(bytes, opts).expect("bridge")
}

fn req(agent: u32, now: u64, start: Vec3, goal: Vec3) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(agent, 0),
        entity: EntityId::new(agent, 0),
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal,
        now: Tick(now),
        profile: NavAgentProfile::default(),
        vehicles: Some(Vec::new()),
    }
}

#[test]
fn the_door_joins_the_halves() {
    let mut nav = bridge_with(BridgeOptions::default());
    let p = nav.plan(&req(1, 1, WEST, EAST), &NoOverlay).expect("a plan through the door");
    assert!(p.legs.last().expect("leg").end.distance(EAST) < 0.5);
}

#[test]
fn the_planners_own_work_limit_is_no_path_with_or_without_budgets() {
    // S1: before, with budgets off or under a time budget only, it reached nemesis as WorkLimit ("ask again next
    // tick"), so the same doomed search ran every tick.
    for us in [None, Some(1_000_000)] {
        let mut opts = BridgeOptions::default();
        opts.mm.max_work = 2;
        opts.plan_budget_us = us;
        let mut nav = bridge_with(opts);
        assert_eq!(nav.plan(&req(1, 1, WEST, EAST), &NoOverlay).err(), Some(PlanError::NoPath), "budget {us:?}");
        // not remembered: the next ask searches again (and is no reuse)
        assert_eq!(nav.plan(&req(1, 2, WEST, EAST), &NoOverlay).err(), Some(PlanError::NoPath));
        assert_eq!(nav.failures_reused(), 0);
    }
}

#[test]
fn a_door_closing_on_the_route_fails_the_plans_check() {
    // S2: LinkState swaps no tile; the stamp's link revisions catch it
    let mut nav = bridge_with(BridgeOptions::default());
    let p = nav.plan(&req(1, 1, WEST, EAST), &NoOverlay).expect("plan");
    let e = EntityId::new(1, 0);
    assert_eq!(nav.check_plan(p.id, e, Tick(2)), Ok(()));
    let v = nav.version();
    assert!(nav.apply_event(&NavEvent::LinkState { link: 0, open: false }).world_changed);
    assert!(nav.version() > v);
    assert_eq!(nav.check_plan(p.id, e, Tick(3)), Err(ReplanReason::WorldChanged));
    assert_eq!(nav.plan(&req(1, 4, WEST, EAST), &NoOverlay).err(), Some(PlanError::NoPath));
    // a plan on the west side alone does not cross the door's tiles: still valid after it opens again
    let near = nav.plan(&req(2, 5, WEST, Vec3::new(10.0, 10.0, 0.0)), &NoOverlay).expect("west plan");
    assert!(nav.apply_event(&NavEvent::LinkState { link: 0, open: true }).world_changed);
    assert_eq!(nav.check_plan(near.id, EntityId::new(2, 0), Tick(6)), Ok(()));
    assert!(nav.plan(&req(1, 7, WEST, EAST), &NoOverlay).is_ok());
}

#[test]
fn an_agent_answered_from_memory_leaves_the_budget_queue() {
    // S4: agent 3 heads the budget queue (deferred before its set-up, its remembered OffMesh intact), agent 2 is
    // next (its search cut). Agent 3 is then answered from memory: it must leave the queue, or agents 2 and 1 are
    // held up for WAIT_FORGET_MS.
    let mut nav = bridge_with(BridgeOptions::default());
    let off = Vec3::new(20.0, 20.0, 80.0);
    assert_eq!(nav.plan(&req(3, 0, WEST, off), &NoOverlay).err(), Some(PlanError::OffMesh));
    nav.set_plan_budget(Some(1));
    assert_eq!(nav.plan(&req(2, 1, WEST, EAST), &NoOverlay).err(), Some(PlanError::WorkLimit));
    assert_eq!(nav.plan(&req(3, 1, WEST, EAST), &NoOverlay).err(), Some(PlanError::WorkLimit));
    nav.set_plan_budget(None);
    nav.set_plan_budget_us(Some(10_000_000));
    assert_eq!(nav.plan(&req(3, 2, WEST, off), &NoOverlay).err(), Some(PlanError::OffMesh));
    assert_eq!(nav.failures_reused(), 1, "agent 3 from memory");
    assert_eq!(nav.plan(&req(2, 2, WEST, off), &NoOverlay).err(), Some(PlanError::OffMesh));
    let deferred = nav.counters().plans_deferred;
    assert!(nav.plan(&req(1, 2, WEST, EAST), &NoOverlay).is_ok(), "agent 1 was held up");
    assert_eq!(nav.counters().plans_deferred, deferred);
}
