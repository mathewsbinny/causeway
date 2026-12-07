//! The bridge's `NavWorld` answers on synthetic scenes (round CW12): multimodal plans with nemesis threat knowledge
//! as CW9's danger, seat reservations and the replan reasons, destruction moving the version, the tactical queries
//! and the single-domain `NavBackend`.

use std::sync::OnceLock;

use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake, corpus, mcorpus, tcorpus};
use causeway_nemesis::{Bridge, BridgeOptions, CausewayNav, VehicleTemplate};
use causeway_runtime::multimodal::{SeatInfo, SeatRole, VehicleKind};
use causeway_runtime::vehicle::VehicleSpec;
use causeway_runtime::{AgentClassId, RebuildBudget, World};
use nemesis_ai::{NavTuning, TacticalOverlay, ThreatZone};
use nemesis_nav::{
    CostOverlay, LegMode, NavAgentProfile, NavBackend, NavCoverQuery, NavEvent, NavPlan, NavPlanRequest, NavStart,
    NavVehicleState, NavWorld, NoOverlay, PerchQuery, PerchRole, ReplanReason,
};
use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3};

fn baked(cell: &'static OnceLock<Vec<u8>>, scene: fn() -> causeway_format::Scene) -> &'static [u8] {
    cell.get_or_init(|| bake(&scene().to_bytes(), BakeOptions::default()).expect("bake").0)
}

fn coast() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, mcorpus::mm_coast)
}

fn wall() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, corpus::destructible_wall)
}

fn tactics() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, tcorpus::tactics)
}

const ME: EntityId = EntityId::new(0, 0);
const OTHER: EntityId = EntityId::new(9, 0);
const JEEP: EntityId = EntityId::new(1, 0);
const BOAT: EntityId = EntityId::new(2, 0);

fn seat(index: u8, role: SeatRole, entry: [f64; 3], radius: f64) -> SeatInfo {
    SeatInfo { index, role, entry, exit: entry, radius, occupant: None, parachute: false }
}

/// The coast with a jeep on the road and a boat off the beach, both observed at tick 30.
fn coast_bridge() -> CausewayNav {
    let opts = BridgeOptions { ground: Some(AgentClassId(1)), boat: Some(AgentClassId(3)), ..BridgeOptions::default() };
    let mut nav = CausewayNav::new(coast(), opts).expect("bridge");
    nav.register_vehicle(
        JEEP,
        VehicleTemplate {
            class: AgentClassId(1),
            kind: VehicleKind::Ground(VehicleSpec::JEEP),
            team: 0,
            seats: vec![
                seat(0, SeatRole::Driver, [0.0, 1.6, 0.0], 2.0),
                seat(1, SeatRole::Passenger, [0.0, -1.6, 0.0], 2.0),
            ],
        },
    );
    nav.register_vehicle(
        BOAT,
        VehicleTemplate {
            class: AgentClassId(3),
            kind: VehicleKind::Boat(VehicleSpec::RHIB),
            team: 0,
            seats: vec![
                seat(0, SeatRole::Driver, [0.0, 0.0, 0.5], 5.0),
                seat(1, SeatRole::Gunner, [2.0, 0.0, 0.5], 5.0),
            ],
        },
    );
    let state = |entity, domain, p: Vec3| NavVehicleState {
        entity,
        faction: FactionId(1),
        domain,
        position: p,
        yaw_rad: 0.0,
        velocity: Vec3::ZERO,
        alive: true,
    };
    nav.observe(
        Tick(30),
        &[
            state(JEEP, LocomotionDomain::Wheeled, Vec3::new(30.0, 150.0, 2.0)),
            state(BOAT, LocomotionDomain::Naval, Vec3::new(24.0, 33.0, 0.0)),
        ],
    );
    nav
}

fn request(entity: EntityId, start: Vec3, goal: Vec3) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(entity.index(), 0),
        entity,
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal,
        now: Tick(30),
        profile: NavAgentProfile::default(),
        vehicles: None,
    }
}

fn modes(p: &NavPlan) -> Vec<LegMode> {
    p.legs.iter().map(|l| l.mode).collect()
}

#[test]
fn nemesis_threats_are_the_planners_danger() {
    let start = Vec3::new(20.0, 150.0, 2.0);
    let goal = Vec3::new(220.0, 150.0, 2.0);
    let mut nav = coast_bridge();
    let fast = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    assert_eq!(modes(&fast), [LegMode::Foot, LegMode::Ground, LegMode::Foot]);
    assert_eq!(fast.danger, 0.0);
    // Threats the bot believes in over the land between x 70 and 170: heavy on land, none for boats out at sea.
    let mut tuning = NavTuning { jitter_pm: 0, ..NavTuning::default() };
    tuning.threat_cost_pm = [12_000, 12_000, 12_000, 12_000, 0, 1000, 500];
    tuning.threat_radius_m = [45.0, 45.0, 45.0, 45.0, 45.0, 150.0, 200.0];
    let threats: Vec<ThreatZone> = (0..6)
        .flat_map(|k| (0..4).map(move |r| (k, r)))
        .map(|(k, r)| ThreatZone { pos: Vec3::new(70.0 + 20.0 * k as f32, 80.0 + 30.0 * r as f32, 2.0), weight: 1.0 })
        .collect();
    let overlay = TacticalOverlay {
        tuning: &tuning,
        now: Tick(30),
        lane: None,
        crowd: None,
        threats: &threats,
        memory: None,
        jitter_seed: 0,
    };
    let safe = nav.plan(&request(ME, start, goal), &overlay).expect("plan");
    assert!(modes(&safe).contains(&LegMode::Boat), "{:?}", modes(&safe));
    assert!(safe.eta_s > fast.eta_s, "{} vs {}", safe.eta_s, fast.eta_s);
    // A helicopter pays 1000 per mille per threat at the threat (the default tuning), any number of threats.
    let one = [threats[0]];
    let two = [threats[0], threats[0]];
    let d = TacticalOverlay { tuning: &NavTuning::default(), threats: &one, ..overlay };
    assert_eq!(d.cost_per_mille(LegMode::Heli, threats[0].pos), 1000);
    let d = TacticalOverlay { threats: &two, ..d };
    assert_eq!(d.cost_per_mille(LegMode::Heli, threats[0].pos), 2000);
    assert_eq!(nav.counters().plans, 2);
}

#[test]
fn seats_reservations_and_replan_reasons() {
    let start = Vec3::new(20.0, 150.0, 2.0);
    let goal = Vec3::new(220.0, 150.0, 2.0);
    let mut nav = coast_bridge();
    let p = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    // The jeep's driver seat is reserved for the plan: someone else's plan does not take it.
    assert!(nav.reservations().holder(1, 0, 1000).is_some_and(|c| c.agent == ME.index()));
    assert!(!nav.reserve_seat(JEEP, 0, OTHER, Tick(30), Tick(300)));
    let q = nav.plan(&request(OTHER, start, goal), &NoOverlay).expect("plan");
    assert!(!q.legs.iter().any(|l| l.vehicle == Some(JEEP) && l.seat == Some(0)), "{:?}", modes(&q));
    nav.release_plan(q.id, OTHER);
    assert_eq!(nav.check_plan(p.id, ME, Tick(31)), Ok(()));
    // Someone else jumps in: the plan must be replanned.
    let _ = nav.apply_event(&NavEvent::SeatOccupancy { vehicle: JEEP, seat: 0, occupant: Some(OTHER) });
    assert_eq!(nav.check_plan(p.id, ME, Tick(32)), Err(ReplanReason::SeatTaken { vehicle: JEEP, seat: 0 }));
    let _ = nav.apply_event(&NavEvent::SeatOccupancy { vehicle: JEEP, seat: 0, occupant: None });
    // The jeep blows up.
    let p = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    let change = nav.apply_event(&NavEvent::VehicleGone { vehicle: JEEP });
    assert!(change.vehicles_changed && !change.world_changed);
    assert_eq!(nav.check_plan(p.id, ME, Tick(33)), Err(ReplanReason::VehicleGone(JEEP)));
    assert!(
        !nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan").legs.iter().any(|l| l.vehicle == Some(JEEP))
    );
    // Refining the driving leg later gives its first window, from where the agent is.
    let mut nav = coast_bridge();
    let p = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    assert!(!p.legs[1].refined);
    let leg = nav.refine_leg(p.id, 1, Some(Vec3::new(30.0, 150.0, 2.0))).expect("refined");
    assert!(leg.refined && leg.points.len() > 10 && leg.mode == LegMode::Ground);
    assert_eq!(nav.check_plan(nemesis_nav::PlanId(999), ME, Tick(33)), Err(ReplanReason::UnknownPlan));
}

#[test]
fn destruction_rebuilds_and_moves_the_version() {
    let classes = World::load(wall()).expect("world").classes().to_vec();
    let mut nav = CausewayNav::new(wall(), BridgeOptions::default())
        .expect("bridge")
        .with_rebuilder(Box::new(Rebuilder::new(&classes)));
    let (a, b) = (Vec3::new(13.5, 8.0, 0.0), Vec3::new(13.5, 22.0, 0.0));
    let length = |p: &[Vec3]| p.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>();
    let round = nav.find_path(a, b, LocomotionDomain::Foot, &NoOverlay).expect("path");
    assert_eq!(nav.version(), 0);
    let change = nav.apply_event(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    assert!(change.world_changed);
    assert_eq!(nav.version(), 1);
    assert!(nav.counters().tiles_rebuilt > 0);
    let through = nav.find_path(a, b, LocomotionDomain::Foot, &NoOverlay).expect("path");
    assert!(length(&through.waypoints) + 2.0 < length(&round.waypoints));
    // The same state again changes nothing; a custom event is ignored.
    assert!(!nav.apply_event(&NavEvent::PartState { object: 200, part: 1, state: 1 }).world_changed);
    assert_eq!(nav.version(), 1);
    let custom = nemesis_proto::NavEventRecord { kind: 0x8001, payload: vec![1, 2] };
    assert!(!nav.apply_event(&NavEvent::Custom(custom)).world_changed);
    // A blocker on the gap closes it again.
    let change = nav.apply_event(&NavEvent::BlockerCylinder {
        id: 7,
        center: Vec3::new(13.5, 15.0, 0.0),
        radius: 2.5,
        height: 2.0,
    });
    assert!(change.world_changed);
    let blocked = nav.find_path(a, b, LocomotionDomain::Foot, &NoOverlay).expect("path");
    assert!(length(&blocked.waypoints) > length(&through.waypoints) + 1.0);
}

#[test]
fn tactical_queries() {
    let nav = CausewayNav::new(tactics(), BridgeOptions::default()).expect("bridge");
    let caps = nav.capabilities();
    assert!(caps.multimodal && caps.perches && caps.lanes && caps.cover && caps.visibility && caps.exposure);
    // The tower perch ranks first for a sniper; perches stay valid while nothing is destroyed.
    let mut perches = Vec::new();
    let q = PerchQuery { center: None, radius: 0.0, role: PerchRole::Sniper, faction: FactionId(1), front: vec![] };
    nav.perches(&q, &mut perches);
    let top = perches.first().expect("a perch");
    assert!(top.pos.z > 9.0 && (17.0..=23.0).contains(&top.pos.x), "{top:?}");
    assert!(nav.perch_valid(top.id));
    // Three lanes from the spawn through the three doors.
    let mut lanes = Vec::new();
    nav.lanes(Vec3::new(5.0, 40.0, 0.0), Vec3::new(230.0, 40.0, 0.0), LegMode::Foot, &mut lanes);
    assert!(lanes.len() >= 3, "{}", lanes.len());
    assert!(lanes.iter().all(|l| l.open && l.points.len() >= 2 && l.length > 200.0));
    // Cover by the static wall (x 60-70, y 20) from a threat in the south; lines of sight; exposure.
    let mut cover = Vec::new();
    let cq = NavCoverQuery {
        center: Vec3::new(65.0, 22.0, 0.0),
        radius: 8.0,
        threat: Some(Vec3::new(65.0, 2.0, 1.6)),
        full_only: false,
    };
    nav.cover(&cq, &mut cover);
    assert!(!cover.is_empty());
    assert_eq!(nav.visible(Vec3::new(65.0, 10.0, 1.6), Vec3::new(65.0, 30.0, 1.6)), Some(false));
    assert_eq!(nav.visible(Vec3::new(30.0, 10.0, 1.6), Vec3::new(30.0, 30.0, 1.6)), Some(true));
    let e = nav.exposure(Vec3::new(120.0, 40.0, 0.0)).expect("exposure");
    assert!((0.0..=1.0).contains(&e));
    // Local avoidance through causeway-steer.
    let v = nav.avoid(
        (Vec3::ZERO, Vec3::ZERO, 0.4),
        &[(Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO, 0.4)],
        Vec3::new(1.0, 0.0, 0.0),
        4.5,
    );
    assert!(v.is_some_and(|v| v.is_finite()));
    // Lane answers can be turned off.
    let off = CausewayNav::new(tactics(), BridgeOptions { lanes: false, ..BridgeOptions::default() }).expect("bridge");
    let mut none = Vec::new();
    off.lanes(Vec3::new(5.0, 40.0, 0.0), Vec3::new(230.0, 40.0, 0.0), LegMode::Foot, &mut none);
    assert!(none.is_empty() && !off.capabilities().lanes);
}

#[test]
fn single_domain_backend() {
    let w = World::load(wall()).expect("world");
    let b = Bridge::new(&w, AgentClassId(0));
    assert!(NavBackend::is_traversable(&b, Vec3::new(5.0, 5.0, 0.0), LocomotionDomain::Foot));
    let p = NavBackend::find_path(&b, Vec3::new(13.5, 8.0, 0.0), Vec3::new(13.5, 22.0, 0.0), LocomotionDomain::Foot);
    assert!(p.is_some_and(|p| p.waypoints.len() >= 3));
    // The world adapter answers the same.
    let nav = CausewayNav::new(wall(), BridgeOptions::default()).expect("bridge");
    assert!(nav.is_traversable(Vec3::new(5.0, 5.0, 0.0), LocomotionDomain::Foot));
    assert!(nav.nearest(Vec3::new(5.0, 5.0, 0.4), LocomotionDomain::Foot, 1.0).is_some());
    assert!(nav.raycast(Vec3::new(13.5, 8.0, 0.0), Vec3::new(13.5, 22.0, 0.0), LocomotionDomain::Foot).is_some());
}

#[test]
fn budgeted_rebuilds_run_a_slice_per_tick_in_observe() {
    let classes = World::load(wall()).expect("world").classes().to_vec();
    let opts = BridgeOptions { rebuild_budget: Some(RebuildBudget::tiles(1)), ..BridgeOptions::default() };
    let mut nav = CausewayNav::new(wall(), opts).expect("bridge").with_rebuilder(Box::new(Rebuilder::new(&classes)));
    let (a, b) = (Vec3::new(13.5, 8.0, 0.0), Vec3::new(13.5, 22.0, 0.0));
    let length = |p: &[Vec3]| p.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>();
    let round = nav.find_path(a, b, LocomotionDomain::Foot, &NoOverlay).expect("path");
    let change = nav.apply_event(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    assert!(change.world_changed);
    // Queued, not rebuilt: the event itself does no tile work.
    let queued = nav.counters().pending;
    assert!(queued > 0 && nav.counters().tiles_rebuilt == 0);
    let v = nav.version();
    // One tile per tick until the queue is empty; each slice moves the version.
    let mut ticks = 0u64;
    while nav.counters().pending > 0 {
        ticks += 1;
        nav.observe(Tick(ticks), &[]);
        assert!(ticks <= queued as u64, "one tile per tick");
    }
    assert_eq!(nav.counters().tiles_rebuilt, queued as u64);
    assert_eq!(nav.version(), v + queued as u64);
    // The rebuilt world equals the unbudgeted one: the wall gap is open.
    let through = nav.find_path(a, b, LocomotionDomain::Foot, &NoOverlay).expect("path");
    assert!(length(&through.waypoints) + 2.0 < length(&round.waypoints));
    // Nothing queued: a step does nothing and keeps the version.
    assert_eq!(nav.rebuild_step(RebuildBudget::tiles(4)), 0);
    assert_eq!(nav.version(), v + queued as u64);
}

#[test]
fn a_goal_metres_above_the_ground_plans_to_the_walkable_point_below() {
    // A capture point's position is often its flag high on a pole or on a roof (BOT-MOVE1: MP_005's base flags
    // 9-15 m above the ground): the planner reaches the walkable point under it instead of failing OffMesh.
    let start = Vec3::new(20.0, 150.0, 2.0);
    let ground_goal = Vec3::new(60.0, 150.0, 2.0);
    let mut nav = coast_bridge();
    let below = nav.plan(&request(ME, start, ground_goal), &NoOverlay).expect("plan below");
    let high = nav.plan(&request(ME, start, Vec3::new(60.0, 150.0, 12.0)), &NoOverlay).expect("plan to a high goal");
    let end = |p: &NavPlan| p.legs.last().map(|l| l.end).expect("a leg");
    assert!(end(&high).distance(end(&below)) < 1.0, "{:?} vs {:?}", end(&high), end(&below));
    // Out of reach (40 m up) it still fails.
    assert!(nav.plan(&request(ME, start, Vec3::new(60.0, 150.0, 42.0)), &NoOverlay).is_err());
}

#[test]
fn seat_roles_and_vehicle_values_reach_the_planner() {
    let start = Vec3::new(20.0, 150.0, 2.0);
    let goal = Vec3::new(220.0, 150.0, 2.0);
    let mut nav = coast_bridge();
    // Unknown vehicles are refused; the driver's seat keeps its role.
    assert!(!nav.set_seat_roles(EntityId::new(77, 0), &[(1, SeatRole::Gunner)]));
    assert!(nav.set_seat_roles(JEEP, &[(0, SeatRole::Gunner), (1, SeatRole::Gunner)]));
    let p = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    assert_eq!(modes(&p), [LegMode::Foot, LegMode::Ground, LegMode::Foot]);
    assert!(p.legs.iter().any(|l| l.vehicle == Some(JEEP) && l.seat == Some(0)), "{p:?}");
    nav.release_plan(p.id, ME);
    // A vehicle the team needs is worth more than its class: the plan's cost drops, the route stays.
    nav.set_vehicle_values(&[(JEEP, 100)]);
    let q = nav.plan(&request(ME, start, goal), &NoOverlay).expect("plan");
    assert_eq!(modes(&q), modes(&p));
    assert!(q.cost < p.cost, "{} vs {}", q.cost, p.cost);
}
