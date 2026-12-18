//! Round FIX-T5-NAV: a soldier on a deck in the sea (BF1943 Wake's carriers) or in the water beside it plans ashore
//! through the bridge: walk to the deck's edge, swim, walk on. Before the round the planner had no path off an island
//! (NoPath) and no foot start in the water (OffMesh), so Wake's bots stood on their carriers for the whole match.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake, mcorpus};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav, VehicleTemplate};
use causeway_runtime::AgentClassId;
use causeway_runtime::multimodal::{SeatInfo, SeatRole, VehicleKind};
use causeway_runtime::vehicle::VehicleSpec;
use nemesis_nav::{
    LegMode, LegTransition, NavAgentProfile, NavPlan, NavPlanRequest, NavStart, NavVehicleState, NavWorld, NoOverlay,
    PlanError,
};
use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3};

/// The deck: 40 x 15 m, 12 m over the sea, 25 m off the beach's waterline (y 45).
const DECK_LO: [f32; 3] = [100.0, 5.0, -4.0];
const DECK_HI: [f32; 3] = [140.0, 20.0, 12.0];
const GOAL: Vec3 = Vec3 { x: 120.0, y: 150.0, z: 2.0 };

/// `mm_coast` with a deck standing in its sea.
fn deck_coast() -> Scene {
    let mut s = mcorpus::mm_coast();
    let mut b = SceneBuilder::new("deck_coast");
    b.scene = std::mem::take(&mut s);
    b.add_box(DECK_LO, DECK_HI, PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [120.0, 12.0, DECK_HI[2]]);
    b.scene
}

fn nav_bytes() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| bake(&deck_coast().to_bytes(), BakeOptions::default()).expect("bake").0)
}

fn bridge(cross_reach: f64) -> CausewayNav {
    let mut opts =
        BridgeOptions { ground: Some(AgentClassId(1)), boat: Some(AgentClassId(3)), ..BridgeOptions::default() };
    opts.mm.cross_reach = cross_reach;
    CausewayNav::new(nav_bytes(), opts).expect("bridge")
}

fn plan(nav: &mut CausewayNav, start: NavStart) -> Result<NavPlan, PlanError> {
    nav.plan(
        &NavPlanRequest {
            agent: AgentId::new(1, 0),
            entity: EntityId::new(1, 0),
            faction: FactionId(1),
            start,
            goal: GOAL,
            now: Tick(1),
            profile: NavAgentProfile::default(),
            vehicles: Some(Vec::new()),
        },
        &NoOverlay,
    )
}

fn modes(p: &NavPlan) -> Vec<LegMode> {
    p.legs.iter().map(|l| l.mode).collect()
}

#[test]
fn a_soldier_on_a_deck_walks_to_its_edge_swims_ashore_and_walks_on() {
    let on_deck = NavStart::Foot(Vec3::new(120.0, 12.0, DECK_HI[2]));
    // Before: the deck is its own island and nothing leaves it on foot.
    assert_eq!(plan(&mut bridge(0.0), on_deck).err(), Some(PlanError::NoPath));
    let p = plan(&mut bridge(300.0), on_deck).expect("a plan off the deck");
    assert_eq!(modes(&p), [LegMode::Foot, LegMode::Swim, LegMode::Foot], "{p:?}");
    let (walk, swim, ashore) = (&p.legs[0], &p.legs[1], &p.legs[2]);
    // The walk ends on the deck's edge facing the beach, refined on the foot mesh; the swim lands on the beach.
    assert!(walk.refined && walk.points.len() >= 2, "{walk:?}");
    assert!(walk.end.y > DECK_HI[1] - 2.0 && (walk.end.z - DECK_HI[2]).abs() < 1.0, "{walk:?}");
    assert_eq!(walk.exit, LegTransition::Swim);
    assert_eq!((swim.enter, swim.exit), (LegTransition::Swim, LegTransition::Swim));
    assert!(swim.end.y > 30.0 && swim.end.y < 60.0 && swim.end.z.abs() < 4.0, "{swim:?}");
    assert!((ashore.end.x - GOAL.x).abs() < 4.0 && (ashore.end.y - GOAL.y).abs() < 4.0, "{ashore:?}");
}

#[test]
fn a_soldier_in_the_water_at_the_hull_swims_to_the_shore() {
    // Beside the deck at the surface: the deck is 12 m up, the sea floor 3 m down; no foot point within the snap.
    let in_water = NavStart::Foot(Vec3::new(120.0, 22.0, 0.0));
    assert_eq!(plan(&mut bridge(0.0), in_water).err(), Some(PlanError::OffMesh));
    let p = plan(&mut bridge(300.0), in_water).expect("a plan out of the water");
    assert_eq!(modes(&p), [LegMode::Swim, LegMode::Foot], "{p:?}");
    // It swims to the beach, not back onto the deck above it.
    assert!(p.legs[0].end.y > 30.0 && p.legs[0].end.z < 4.0, "{:?}", p.legs[0]);
}

#[test]
fn nobody_swims_onto_a_deck() {
    // From the land, a goal on the deck stays unreachable: crossings only lead off a smaller island.
    let mut nav = bridge(300.0);
    let r = nav.plan(
        &NavPlanRequest {
            agent: AgentId::new(2, 0),
            entity: EntityId::new(2, 0),
            faction: FactionId(1),
            start: NavStart::Foot(GOAL),
            goal: Vec3::new(120.0, 12.0, DECK_HI[2]),
            now: Tick(1),
            profile: NavAgentProfile::default(),
            vehicles: Some(Vec::new()),
        },
        &NoOverlay,
    );
    assert_eq!(r.err(), Some(PlanError::NoPath));
}

/// Round BOT-PERF-0: an agent asking again what found no path gets `NoPath` (and an `OffMesh` start its `OffMesh`)
/// without a search (a stuck bot retried every second, each search expanding the whole island: about 110 ms on
/// MP_012GR); another agent or a reachable goal searches again, and a fresh bridge gives the same answers.
#[test]
fn a_repeated_no_path_request_is_answered_without_a_search() {
    let on_deck = NavStart::Foot(Vec3::new(120.0, 12.0, DECK_HI[2]));
    let mut nav = bridge(0.0);
    assert_eq!(plan(&mut nav, on_deck).err(), Some(PlanError::NoPath));
    assert_eq!((nav.failures_reused(), nav.failures_fresh()), (0, 1));
    for n in 1..=3 {
        assert_eq!(plan(&mut nav, on_deck).err(), Some(PlanError::NoPath));
        assert_eq!(nav.failures_reused(), n);
    }
    // a step along the deck: the same answer, from memory when it stays in the start's polygon (BOT-PERF-0b)
    let moved = NavStart::Foot(Vec3::new(121.0, 12.0, DECK_HI[2]));
    assert_eq!(plan(&mut nav, moved).err(), Some(PlanError::NoPath));
    let r = nav.failures_reused();
    assert!(r >= 3);
    // another agent with the first request: its own search
    let other = nav.plan(
        &NavPlanRequest {
            agent: AgentId::new(2, 0),
            entity: EntityId::new(2, 0),
            faction: FactionId(1),
            start: on_deck,
            goal: GOAL,
            now: Tick(2),
            profile: NavAgentProfile::default(),
            vehicles: Some(Vec::new()),
        },
        &NoOverlay,
    );
    assert_eq!(other.err(), Some(PlanError::NoPath));
    assert_eq!(nav.failures_reused(), r);
    // a goal on the deck is reachable: planned, and the remembered failure is gone
    let deck_goal = nav.plan(
        &NavPlanRequest {
            agent: AgentId::new(1, 0),
            entity: EntityId::new(1, 0),
            faction: FactionId(1),
            start: moved,
            goal: Vec3::new(130.0, 12.0, DECK_HI[2]),
            now: Tick(3),
            profile: NavAgentProfile::default(),
            vehicles: Some(Vec::new()),
        },
        &NoOverlay,
    );
    assert!(deck_goal.is_ok(), "{deck_goal:?}");
    assert_eq!(plan(&mut nav, moved).err(), Some(PlanError::NoPath));
    assert_eq!(nav.failures_reused(), r);
    // and the same answer with and without the memory: a fresh bridge agrees
    assert_eq!(plan(&mut bridge(0.0), moved).err(), Some(PlanError::NoPath));
    // a start in the water with no swim: OffMesh, then the same OffMesh from memory
    let in_water = NavStart::Foot(Vec3::new(120.0, 22.0, 0.0));
    assert_eq!(plan(&mut nav, in_water).err(), Some(PlanError::OffMesh));
    assert_eq!(nav.failures_reused(), r);
    assert_eq!(plan(&mut nav, in_water).err(), Some(PlanError::OffMesh));
    assert_eq!(nav.failures_reused(), r + 1);
}

const ENEMY_JEEP: EntityId = EntityId::new(40, 0);
const OWN_BOAT: EntityId = EntityId::new(41, 0);

fn vstate(entity: EntityId, domain: LocomotionDomain, p: Vec3, vel: Vec3) -> NavVehicleState {
    NavVehicleState { entity, faction: FactionId(1), domain, position: p, yaw_rad: 0.0, velocity: vel, alive: true }
}

fn live_request(tick: u64, start: Vec3) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(1, 0),
        entity: EntityId::new(1, 0),
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal: GOAL,
        now: Tick(tick),
        profile: NavAgentProfile::default(),
        // as LegExecutor::replan asks in live play: every live vehicle
        vehicles: None,
    }
}

/// Round BOT-PERF-0b (review BOT-PERF-0 S1): in live play a stuck bot's position jitters by millimetres and vehicles
/// drive about elsewhere on the map. The memo keys the set-up planner's graph (start and goal polygons, the usable
/// vehicles' points), so those retries are still answered from memory; a vehicle the agent may use appearing changes
/// the key and searches again, and every answer equals a fresh bridge's.
#[test]
fn a_stuck_bot_jittering_while_an_enemy_jeep_drives_reuses_its_no_path() {
    let mut nav = bridge(0.0);
    // team 2's jeep: the planner never uses it for a team 1 agent
    let mut tpl = jeep();
    tpl.team = 2;
    nav.register_vehicle(ENEMY_JEEP, tpl);
    let deck = |i: u64| Vec3::new(120.0 + 0.001 * (i % 7) as f32, 12.0 - 0.002 * (i % 3) as f32, DECK_HI[2]);
    let mut fresh_answers = Vec::new();
    for i in 0..20u64 {
        // the jeep drives along the beach road, 1.5 m a tick
        let jeep_at = Vec3::new(10.0 + 1.5 * i as f32, 150.0, 2.0);
        nav.observe(Tick(30 + i), &[vstate(ENEMY_JEEP, LocomotionDomain::Wheeled, jeep_at, Vec3::new(15.0, 0.0, 0.0))]);
        let got = nav.plan(&live_request(30 + i, deck(i)), &NoOverlay).err();
        assert_eq!(got, Some(PlanError::NoPath), "tick {i}");
        if i % 5 == 0 {
            let mut f = bridge(0.0);
            f.register_vehicle(ENEMY_JEEP, {
                let mut t = jeep();
                t.team = 2;
                t
            });
            f.observe(
                Tick(30 + i),
                &[vstate(ENEMY_JEEP, LocomotionDomain::Wheeled, jeep_at, Vec3::new(15.0, 0.0, 0.0))],
            );
            fresh_answers.push(f.plan(&live_request(30 + i, deck(i)), &NoOverlay).err());
        }
    }
    assert!(fresh_answers.iter().all(|a| *a == Some(PlanError::NoPath)), "{fresh_answers:?}");
    let (hits, misses) = (nav.failures_reused(), nav.failures_fresh());
    assert_eq!((hits, misses), (19, 1), "memo hits / misses");
    assert_eq!((nav.counters().failures_reused, nav.counters().failures_fresh), (19, 1));
    // a boat of the agent's own team arrives: its points join the graph, so the next retry searches again
    nav.register_vehicle(OWN_BOAT, boat());
    nav.observe(Tick(60), &[vstate(OWN_BOAT, LocomotionDomain::Naval, Vec3::new(24.0, 33.0, 0.0), Vec3::ZERO)]);
    let got = nav.plan(&live_request(60, deck(0)), &NoOverlay);
    assert_eq!(nav.failures_reused(), 19, "a usable vehicle is a new graph: searched");
    let mut f = bridge(0.0);
    f.register_vehicle(OWN_BOAT, boat());
    f.observe(Tick(60), &[vstate(OWN_BOAT, LocomotionDomain::Naval, Vec3::new(24.0, 33.0, 0.0), Vec3::ZERO)]);
    assert_eq!(got.err(), f.plan(&live_request(60, deck(0)), &NoOverlay).err(), "same answer as a fresh bridge");
    // a goal with no foot mesh anywhere near: OffMesh from the goal alone, so a jittering start keeps the answer
    let far =
        |tick: u64, i: u64| NavPlanRequest { goal: Vec3::new(-900.0, -900.0, 0.0), ..live_request(tick, deck(i)) };
    let before = nav.failures_reused();
    for i in 0..5u64 {
        assert_eq!(nav.plan(&far(61 + i, i), &NoOverlay).err(), Some(PlanError::OffMesh));
    }
    assert_eq!(nav.failures_reused() - before, 4, "goal off the mesh: hits whatever the start");
    assert_eq!(bridge(0.0).plan(&far(70, 3), &NoOverlay).err(), Some(PlanError::OffMesh));
}

fn seat(index: u8, role: SeatRole, entry: [f64; 3], radius: f64) -> SeatInfo {
    SeatInfo { index, role, entry, exit: entry, radius, occupant: None, parachute: false }
}

fn jeep() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(1),
        kind: VehicleKind::Ground(VehicleSpec::JEEP),
        team: 0,
        seats: vec![
            seat(0, SeatRole::Driver, [0.0, 1.6, 0.0], 2.0),
            seat(1, SeatRole::Passenger, [0.0, -1.6, 0.0], 2.0),
        ],
    }
}

fn boat() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(3),
        kind: VehicleKind::Boat(VehicleSpec::RHIB),
        team: 1,
        seats: vec![seat(0, SeatRole::Driver, [0.0, 0.0, 0.5], 5.0), seat(1, SeatRole::Gunner, [2.0, 0.0, 0.5], 5.0)],
    }
}

const FERRY: EntityId = EntityId::new(42, 0);
const SKIPPER: EntityId = EntityId::new(43, 0);
/// A second deck off the coast: a boat has no beach or dock there to land a passenger.
const DECK2_LO: [f32; 3] = [180.0, 5.0, -4.0];
const DECK2_HI: [f32; 3] = [220.0, 20.0, 12.0];

fn two_decks() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| {
        let mut b = SceneBuilder::new("two_decks");
        b.scene = deck_coast();
        b.add_box(DECK2_LO, DECK2_HI, PieceKind::Static);
        bake(&b.scene.to_bytes(), BakeOptions::default()).expect("bake").0
    })
}

/// A boat moored west of the first deck, both seats boarded from the deck (entries 11.5 m up its side).
fn ferry() -> VehicleTemplate {
    let up = [9.0, 0.0, 11.5];
    VehicleTemplate {
        class: AgentClassId(3),
        kind: VehicleKind::Boat(VehicleSpec::RHIB),
        team: 1,
        seats: vec![seat(0, SeatRole::Driver, up, 5.0), seat(1, SeatRole::Passenger, up, 5.0)],
    }
}

/// The ferry's driver seat held by someone else, who is due at `eta` (ticks).
fn ferry_bridge(now: u64, eta: u64) -> CausewayNav {
    let mut opts =
        BridgeOptions { ground: Some(AgentClassId(1)), boat: Some(AgentClassId(3)), ..BridgeOptions::default() };
    opts.mm.cross_reach = 0.0; // no swim off the deck: the ferry is the only way
    let mut nav = CausewayNav::new(two_decks(), opts).expect("bridge");
    nav.register_vehicle(FERRY, ferry());
    ferry_tick(&mut nav, now);
    assert!(nav.reserve_seat_eta(FERRY, 0, SKIPPER, Tick(now), Tick(now + 30 * 600), Tick(eta)));
    nav
}

fn ferry_tick(nav: &mut CausewayNav, now: u64) {
    nav.observe(Tick(now), &[vstate(FERRY, LocomotionDomain::Naval, Vec3::new(92.0, 12.0, 0.0), Vec3::ZERO)]);
}

fn ferry_request(now: u64, goal: Vec3, jitter: f32) -> NavPlanRequest {
    NavPlanRequest { goal, ..live_request(now, Vec3::new(120.0 + jitter, 12.0, DECK_HI[2])) }
}

/// Re-review BOT-PERF-0b S1: the one edge a time closes. A passenger seat whose driver is due later than
/// `max_wait_s` (45 s) is no route now but is one once the driver's ETA comes within the window, so that NoPath must
/// not be remembered (`reach_key` is `None`); when it does open, the plan equals a fresh bridge's.
#[test]
fn a_ride_behind_a_driver_due_later_than_max_wait_is_never_remembered() {
    let now = 300;
    let eta = now + 30 * 60; // 60 s away
    let mut nav = ferry_bridge(now, eta);
    for i in 0..3 {
        let got = nav.plan(&ferry_request(now, GOAL, 0.001 * i as f32), &NoOverlay);
        assert_eq!(got.err(), Some(PlanError::NoPath), "no ride yet");
    }
    assert_eq!((nav.failures_reused(), nav.failures_fresh()), (0, 3), "never answered from memory");
    // 20 s later the driver is due in 40 s: the ride is a route now
    let later = now + 30 * 20;
    ferry_tick(&mut nav, later);
    let got = nav.plan(&ferry_request(later, GOAL, 0.0), &NoOverlay).expect("the ride");
    assert!(got.legs.iter().any(|l| l.vehicle == Some(FERRY) && l.seat == Some(1)), "{:?}", modes(&got));
    let mut fresh = ferry_bridge(now, eta);
    ferry_tick(&mut fresh, later);
    let f = fresh.plan(&ferry_request(later, GOAL, 0.0), &NoOverlay).expect("fresh: the ride");
    assert_eq!(modes(&got), modes(&f));
    assert_eq!(
        got.legs.iter().map(|l| (l.vehicle, l.seat)).collect::<Vec<_>>(),
        f.legs.iter().map(|l| (l.vehicle, l.seat)).collect::<Vec<_>>()
    );
}

/// The same ride with the driver due within `max_wait_s`: the edge is there for any arrival, the key holds, so a
/// NoPath (a goal on the second deck, where a boat lands nobody) is remembered and equals a fresh bridge's.
#[test]
fn a_ride_behind_a_driver_due_within_max_wait_keeps_the_memo() {
    let now = 300;
    let eta = now + 30 * 10;
    let goal2 = Vec3::new(200.0, 12.0, DECK2_HI[2]);
    let mut nav = ferry_bridge(now, eta);
    for i in 0..4u64 {
        ferry_tick(&mut nav, now + i);
        let got = nav.plan(&ferry_request(now + i, goal2, 0.001 * i as f32), &NoOverlay);
        assert_eq!(got.err(), Some(PlanError::NoPath), "tick {i}");
    }
    assert_eq!((nav.failures_reused(), nav.failures_fresh()), (3, 1));
    let mut fresh = ferry_bridge(now, eta);
    ferry_tick(&mut fresh, now + 3);
    assert_eq!(fresh.plan(&ferry_request(now + 3, goal2, 0.003), &NoOverlay).err(), Some(PlanError::NoPath));
    // and the ride itself is a route: the same request to the shore plans aboard
    let shore = nav.plan(&ferry_request(now + 3, GOAL, 0.0), &NoOverlay).expect("the ride");
    assert!(shore.legs.iter().any(|l| l.vehicle == Some(FERRY) && l.seat == Some(1)), "{:?}", modes(&shore));
}
