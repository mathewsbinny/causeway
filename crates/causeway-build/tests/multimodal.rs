//! The multimodal planner (round CW9) on `mm_coast`, `air_valley` and `destructible_bridge`: walk, drive and walk;
//! walk, sail and land on a beach; a helicopter pickup and drop; an aeroplane take-off and jump; bail-outs from every
//! domain; danger choosing a sheltered sea flank over an exposed road (and the road without danger); seat
//! reservations and the replanning triggers; time-slicing that does not change the plan; goldens shared by x86_64
//! and i686.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::OnceLock;

use causeway_build::acorpus::{self, HELI, PLANE};
use causeway_build::golden::Goldens;
use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake, corpus, mcorpus};
use causeway_format::hash::{Hash128, hex};
use causeway_runtime::air::{HeliSpec, PlaneSpec};
use causeway_runtime::multimodal::{
    Action, Agent, AirSet, Danger, Geometry, Leg, MmEnv, MmError, MmOptions, MmPlan, MmPlanner, Mode, NoDanger,
    PlanRequest, Replan, Reservations, SeatInfo, SeatRole, Start, Vehicle, VehicleKind, Zone, ZoneDanger,
};
use causeway_runtime::vehicle::VehicleSpec;
use causeway_runtime::{AgentClassId, NavEvent, RebuildBudget, World};

const INF: AgentClassId = AgentClassId(0);
const AGENT: u32 = 7;

fn coast() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| bake(&mcorpus::mm_coast().to_bytes(), BakeOptions::default()).unwrap().0)
}

fn valley() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| bake(&acorpus::air_valley().to_bytes(), BakeOptions::default()).unwrap().0)
}

fn seat(index: u8, role: SeatRole, entry: [f64; 3], parachute: bool) -> SeatInfo {
    SeatInfo { index, role, entry, exit: entry, radius: 2.0, occupant: None, parachute }
}

fn jeep(id: u32, pos: [f64; 3], yaw: f64) -> Vehicle {
    Vehicle {
        id,
        class: AgentClassId(1),
        kind: VehicleKind::Ground(VehicleSpec::JEEP),
        team: 0,
        pos,
        yaw,
        vel: [0.0; 3],
        alive: true,
        seats: vec![
            seat(0, SeatRole::Driver, [0.0, 1.6, 0.0], false),
            seat(1, SeatRole::Passenger, [0.0, -1.6, 0.0], false),
        ],
    }
}

fn boat(id: u32, pos: [f64; 3], yaw: f64) -> Vehicle {
    let mut s0 = seat(0, SeatRole::Driver, [0.0, 0.0, 0.5], false);
    let mut s1 = seat(1, SeatRole::Gunner, [2.0, 0.0, 0.5], false);
    s0.radius = 5.0;
    s1.radius = 5.0;
    Vehicle {
        id,
        class: AgentClassId(3),
        kind: VehicleKind::Boat(VehicleSpec::RHIB),
        team: 0,
        pos,
        yaw,
        vel: [0.0; 3],
        alive: true,
        seats: vec![s0, s1],
    }
}

fn heli(id: u32, pos: [f64; 3], pilot: Option<u32>) -> Vehicle {
    let mut s0 = seat(0, SeatRole::Driver, [1.0, 2.5, -1.0], true);
    s0.occupant = pilot;
    Vehicle {
        id,
        class: AgentClassId(HELI),
        kind: VehicleKind::Heli(HeliSpec::default()),
        team: 0,
        pos,
        yaw: 0.0,
        vel: [0.0; 3],
        alive: true,
        seats: vec![
            s0,
            seat(1, SeatRole::Passenger, [-1.0, 2.5, -1.0], true),
            seat(2, SeatRole::Passenger, [-1.0, -2.5, -1.0], true),
        ],
    }
}

fn plane(id: u32, pos: [f64; 3], yaw: f64) -> Vehicle {
    Vehicle {
        id,
        class: AgentClassId(PLANE),
        kind: VehicleKind::Plane(PlaneSpec::for_class(&acorpus::plane_class())),
        team: 0,
        pos,
        yaw,
        vel: [0.0; 3],
        alive: true,
        seats: vec![seat(0, SeatRole::Driver, [0.0, 3.0, -0.1], true)],
    }
}

fn request(start: Start, goal: [f64; 3], vehicles: Vec<Vehicle>, use_danger: bool) -> PlanRequest {
    PlanRequest {
        agent: Agent::new(AGENT, 1, INF),
        start,
        goal,
        now_ms: 1000,
        vehicles,
        options: MmOptions { use_danger, ..MmOptions::default() },
    }
}

fn plan_with(nav: &[u8], danger: &dyn Danger, res: &Reservations, req: PlanRequest) -> Result<MmPlan, MmError> {
    let w = World::load(nav).unwrap();
    let air = AirSet::load(&w);
    let env = MmEnv::new(&air, danger);
    MmPlanner::new(&w, &env, res, req)?.run(&w)
}

fn plan(nav: &[u8], req: PlanRequest) -> MmPlan {
    plan_with(nav, &NoDanger, &Reservations::new(), req).unwrap()
}

fn modes(p: &MmPlan) -> Vec<&'static str> {
    p.legs.iter().map(|l| l.mode.name()).collect()
}

fn show(p: &MmPlan) -> String {
    let mut s = format!("eta {:.1} cost {} danger {:.1}\n", p.eta, p.cost, p.danger);
    for l in &p.legs {
        s += &format!(
            "  {:9} v{:?} s{:?} {:?} -> {:?} {:.1}..{:.1} d{:.1} {:?} -> {:?} pts {}\n",
            l.mode.name(),
            l.vehicle,
            l.seat,
            l.start.map(|v| v.round()),
            l.end.map(|v| v.round()),
            l.t_start,
            l.eta,
            l.danger,
            l.enter,
            l.exit,
            l.route.len()
        );
    }
    s
}

/// The road's danger: everything between x 60 and 180 is exposed (the land, the beach and wading or swimming off it)
/// except boats out at sea.
fn exposed_road() -> ZoneDanger<'static, 'static> {
    let mut z = Zone::rect([60.0, 0.0], [180.0, 180.0], 12_000);
    z.cost[Mode::Boat.index()] = 0;
    ZoneDanger::new(vec![z])
}

fn coast_vehicles() -> Vec<Vehicle> {
    vec![jeep(1, [30.0, 150.0, 2.0], 0.0), boat(2, [24.0, 33.0, 0.0], 0.0)]
}

#[test]
fn walk_drive_dismount_walk() {
    let p = plan(coast(), request(Start::Foot([20.0, 150.0, 2.0]), [220.0, 150.0, 2.0], coast_vehicles(), false));
    assert_eq!(modes(&p), ["foot", "ground", "foot"], "{}", show(&p));
    let (walk, drive, last) = (&p.legs[0], &p.legs[1], &p.legs[2]);
    assert!(matches!(walk.exit, Action::Board { vehicle: 1, seat: 0, role: SeatRole::Driver, .. }), "{}", show(&p));
    assert!(matches!(drive.exit, Action::Dismount { vehicle: 1, seat: 0 }), "{}", show(&p));
    assert_eq!((drive.vehicle, drive.seat, drive.role), (Some(1), Some(0), Some(SeatRole::Driver)));
    assert!(last.end[0] > 210.0 && drive.end[0] > 150.0, "{}", show(&p));
    // Faster than walking the 200 m (57 s at 3.5 m/s); times add up leg after leg.
    assert!(p.eta < 45.0, "{}", show(&p));
    for w in p.legs.windows(2) {
        assert!(w[1].t_start >= w[0].eta - 1e-9 && w[0].exit == w[1].enter, "{}", show(&p));
    }
    // The first leg is refined (a foot path to the board point); the others wait for the executor.
    assert!(matches!(walk.geometry, Geometry::Foot(_)));
    assert!(matches!(drive.geometry, Geometry::Lazy));
    assert_eq!(p.claims.len(), 1);
    assert_eq!((p.claims[0].vehicle, p.claims[0].seat), (1, 0));
    assert_eq!(p.meets.len(), 1);
}

/// Round BOT-45: a vehicle class's value over walking (`MmOptions::class_time_permille`) makes a detour to a vehicle worth
/// taking that walking beats on time alone; the plan's times stay true times.
#[test]
fn a_valued_vehicle_class_is_worth_a_detour() {
    // 120 m to walk, or 70 m back to the jeep and 190 m of road.
    let goal = [GOAL_X, 150.0, 2.0];
    let start = Start::Foot([100.0, 150.0, 2.0]);
    let walk = plan(coast(), request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false));
    assert_eq!(modes(&walk), ["foot"], "{}", show(&walk));
    let mut req = request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false);
    req.options.class_time_permille = vec![(AgentClassId(1), 300)];
    let ride = plan(coast(), req);
    assert_eq!(modes(&ride), ["foot", "ground", "foot"], "{}", show(&ride));
    // True times: the ride takes longer than the walk, its cost is lower.
    assert!(
        ride.eta >= walk.eta && ride.cost < walk.cost,
        "{}
{}",
        show(&walk),
        show(&ride)
    );
    // Other classes are untouched.
    let mut req = request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false);
    req.options.class_time_permille = vec![(AgentClassId(2), 300)];
    assert_eq!(modes(&plan(coast(), req)), ["foot"]);
}

const GOAL_X: f64 = 220.0;

/// Round BOT-45b: one vehicle's value (`MmOptions::vehicle_time_permille`, the host's team need) replaces its class's.
#[test]
fn a_vehicle_value_replaces_its_class_value() {
    let goal = [GOAL_X, 150.0, 2.0];
    let start = Start::Foot([100.0, 150.0, 2.0]);
    let mut req = request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false);
    req.options.vehicle_time_permille = vec![(1, 300)];
    assert_eq!(modes(&plan(coast(), req)), ["foot", "ground", "foot"]);
    // Worth no more than walking although its class is valued: walked.
    let mut req = request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false);
    req.options.class_time_permille = vec![(AgentClassId(1), 300)];
    req.options.vehicle_time_permille = vec![(1, 1000)];
    assert_eq!(modes(&plan(coast(), req)), ["foot"]);
    // Another vehicle's value leaves this one on its class's.
    let mut req = request(start, goal, vec![jeep(1, [30.0, 150.0, 2.0], 0.0)], false);
    req.options.class_time_permille = vec![(AgentClassId(1), 300)];
    req.options.vehicle_time_permille = vec![(9, 1000)];
    assert_eq!(modes(&plan(coast(), req)), ["foot", "ground", "foot"]);
}

/// A jeep driven by agent 42, with a passenger's seat (1) and a gunner's ring (2).
fn crewed_jeep() -> Vehicle {
    let mut j = jeep(1, [30.0, 150.0, 2.0], 0.0);
    j.seats[0].occupant = Some(42);
    j.seats.push(seat(2, SeatRole::Gunner, [-2.0, 0.0, 0.0], false));
    j
}

/// Round BOT-45b: a rider takes the gunner's seat first (as a player takes the gun), then the passengers'.
#[test]
fn a_rider_takes_the_gun_first() {
    let goal = [GOAL_X, 150.0, 2.0];
    let p = plan(coast(), request(Start::Foot([25.0, 140.0, 2.0]), goal, vec![crewed_jeep()], false));
    assert!(
        matches!(p.legs[0].exit, Action::Board { vehicle: 1, seat: 2, role: SeatRole::Gunner, .. }),
        "{}",
        show(&p)
    );
    let mut j = crewed_jeep();
    j.seats[2].occupant = Some(43);
    let p = plan(coast(), request(Start::Foot([25.0, 140.0, 2.0]), goal, vec![j], false));
    assert!(
        matches!(p.legs[0].exit, Action::Board { vehicle: 1, seat: 1, role: SeatRole::Passenger, .. }),
        "{}",
        show(&p)
    );
}

/// Round BOT-45b: a ride holds while its driver sits in the driver's seat or holds it on the way there; once
/// nobody does, the rider replans (MP_005: passengers sat in vehicles whose driver never came).
#[test]
fn a_ride_needs_a_driver_who_is_coming() {
    let w = World::load(coast()).unwrap();
    let goal = [GOAL_X, 150.0, 2.0];
    let res = Reservations::new();
    let p = plan(coast(), request(Start::Foot([25.0, 140.0, 2.0]), goal, vec![crewed_jeep()], false));
    assert!(matches!(p.legs[0].exit, Action::Board { vehicle: 1, .. }), "{}", show(&p));
    assert_eq!(p.check(&w, &[crewed_jeep()], &res, AGENT, 2000, 5.0), Ok(()));
    // The driver got out: nobody is coming.
    let mut empty = crewed_jeep();
    empty.seats[0].occupant = None;
    assert_eq!(p.check(&w, &[empty.clone()], &res, AGENT, 2000, 5.0), Err(Replan::NoDriver { vehicle: 1, seat: 0 }));
    // Agent 42 holds the driver's seat on its way back: the ride holds.
    let mut coming = Reservations::new();
    coming.reserve(1, 0, 42, 1500, 90_000, 20_000).unwrap();
    assert_eq!(p.check(&w, &[empty.clone()], &coming, AGENT, 2000, 5.0), Ok(()));
    // Seated already, the plan from the seat checks the same.
    let mut seated = crewed_jeep();
    seated.seats[2].occupant = Some(AGENT);
    let s = plan(
        coast(),
        request(Start::InVehicle { vehicle: 1, seat: 2, pos: seated.pos }, goal, vec![seated.clone()], false),
    );
    assert_eq!(s.legs[0].role, Some(SeatRole::Gunner), "{}", show(&s));
    assert_eq!(s.check(&w, &[seated.clone()], &res, AGENT, 2000, 5.0), Ok(()));
    seated.seats[0].occupant = None;
    assert_eq!(s.check(&w, &[seated], &res, AGENT, 2000, 5.0), Err(Replan::NoDriver { vehicle: 1, seat: 0 }));
}

#[test]
fn danger_takes_the_sea_flank_and_no_danger_the_road() {
    let danger = exposed_road();
    let res = Reservations::new();
    let start = Start::Foot([20.0, 150.0, 2.0]);
    let goal = [220.0, 150.0, 2.0];
    let safe = plan_with(coast(), &danger, &res, request(start, goal, coast_vehicles(), true)).unwrap();
    // The jeep only takes it down to the boat (west of the exposed stretch); the boat goes round it at sea and lands
    // on the beach beyond.
    let m = modes(&safe);
    assert_eq!(m, ["foot", "ground", "foot", "boat", "foot"], "{}", show(&safe));
    let ground = &safe.legs[1];
    assert!(ground.route.iter().all(|p| p[0] < 60.0), "{}", show(&safe));
    let sail = &safe.legs[3];
    assert!(matches!(sail.exit, Action::Beach { vehicle: 2, .. }), "{}", show(&safe));
    assert!(sail.end[0] > 180.0, "{}", show(&safe));
    assert!(safe.legs.iter().all(|l| l.danger < 1.0), "{}", show(&safe));
    // Without the jeep: walk to the boat, sail, land on the beach, walk.
    let boat_only = vec![coast_vehicles().remove(1)];
    let walk_sail = plan_with(coast(), &danger, &res, request(start, goal, boat_only, true)).unwrap();
    assert_eq!(modes(&walk_sail), ["foot", "boat", "foot"], "{}", show(&walk_sail));
    assert!(matches!(walk_sail.legs[1].exit, Action::Beach { vehicle: 2, .. }));
    assert!(walk_sail.legs[0].exit == walk_sail.legs[1].enter && walk_sail.legs[1].exit == walk_sail.legs[2].enter);
    // Danger off (same zones): the road.
    let fast = plan_with(coast(), &danger, &res, request(start, goal, coast_vehicles(), false)).unwrap();
    assert_eq!(modes(&fast), ["foot", "ground", "foot"], "{}", show(&fast));
    assert!(fast.eta < safe.eta && fast.danger == 0.0, "{}\n{}", show(&fast), show(&safe));
    // Refining every leg keeps the flank: the boat's first window stays at sea, south of the exposed land.
    let mut req = request(start, goal, coast_vehicles(), true);
    req.options.refine = causeway_runtime::multimodal::Refine::All;
    let all = plan_with(coast(), &danger, &res, req).unwrap();
    assert_eq!(modes(&all), modes(&safe));
    match &all.legs[3].geometry {
        Geometry::Vehicle(v) => assert!(v.points.iter().all(|q| q.pos[1] < 47.0), "boat window on land"),
        g => panic!("boat leg not refined: {g:?}"),
    }
    assert!(all.legs.iter().all(|l| !matches!(l.geometry, Geometry::Lazy)), "{}", show(&all));
}

#[test]
fn heli_pickup_and_drop() {
    // A seated pilot (agent 99) on the helipad; the agent may not fly, so it rides.
    let mut req = request(
        Start::Foot([80.0, 75.0, 2.5]),
        [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64],
        vec![heli(5, [60.0, 60.0, 2.8], Some(99))],
        false,
    );
    req.agent.may_pilot = false;
    let p = plan(valley(), req);
    let m = modes(&p);
    assert_eq!(&m[..2], ["foot", "heli"], "{}", show(&p));
    assert_eq!(*m.last().unwrap(), "foot");
    let ride = &p.legs[1];
    assert_eq!(ride.role, Some(SeatRole::Passenger), "{}", show(&p));
    assert!(matches!(p.legs[0].exit, Action::Board { vehicle: 5, role: SeatRole::Passenger, .. }));
    assert!(matches!(ride.exit, Action::Land { vehicle: 5, .. } | Action::Parachute { vehicle: Some(5), .. }));
    assert_eq!(ride.actions.first().map(|a| a.1), Some(Action::TakeOff { vehicle: 5, lane: None }));
    // Faster than the 450 m walk over the ridge.
    assert!(p.eta < 100.0, "{}", show(&p));
    // A passenger waits for a driver: no pilot, no ride (it walks).
    let mut req = request(
        Start::Foot([80.0, 75.0, 2.5]),
        [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64],
        vec![heli(5, [60.0, 60.0, 2.8], None)],
        false,
    );
    req.agent.may_pilot = false;
    assert_eq!(modes(&plan(valley(), req)), ["foot"]);
}

#[test]
fn plane_take_off_and_jump() {
    let p = plan(
        valley(),
        request(
            Start::Foot([60.0, 325.0, 2.0]),
            [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64],
            vec![plane(6, [50.0, 340.0, 2.1], 0.0)],
            false,
        ),
    );
    let m = modes(&p);
    assert_eq!(&m[..2], ["foot", "plane"], "{}", show(&p));
    let fly = &p.legs[1];
    assert!(matches!(fly.actions.first(), Some((0, Action::TakeOff { vehicle: 6, lane: Some(_) }))), "{}", show(&p));
    assert!(matches!(fly.exit, Action::Parachute { vehicle: Some(6), .. } | Action::Land { vehicle: 6, .. }));
    // Refined on demand: the take-off roll, the climb and the flight.
    let w = World::load(valley()).unwrap();
    let air = AirSet::load(&w);
    let env = MmEnv::new(&air, &NoDanger);
    let g = causeway_runtime::multimodal::LegRefiner::new(
        &w,
        &env,
        fly,
        &MmOptions::default(),
        &[plane(6, [50.0, 340.0, 2.1], 0.0)],
    )
    .run(&w);
    match g {
        Geometry::Plane(path) => {
            assert!(path.points.len() > 10);
            assert!(path.points.windows(2).all(|w| w[1].t >= w[0].t));
        }
        g => panic!("plane leg not refined: {g:?}"),
    }
}

fn first_modes(nav: &[u8], start: Start, vehicles: Vec<Vehicle>, goal: [f64; 3]) -> (Vec<&'static str>, MmPlan) {
    let p = plan(nav, request(start, goal, vehicles, false));
    (modes(&p), p)
}

#[test]
fn bail_out_and_replan_from_any_mode() {
    let goal = [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64];
    // A helicopter shot down at 80 m: a parachute, then on foot.
    let mut h = heli(5, [200.0, 150.0, 80.0], Some(AGENT));
    h.alive = false;
    let (m, p) = first_modes(valley(), Start::InVehicle { vehicle: 5, seat: 0, pos: h.pos }, vec![h], goal);
    assert_eq!(&m[..2], ["parachute", "foot"], "{}", show(&p));
    assert!(matches!(p.legs[0].exit, Action::Parachute { vehicle: Some(5), .. }));
    assert!(p.legs[0].end[2] < 20.0 && p.legs[0].eta > 8.0, "{}", show(&p));
    // Falling without a vehicle.
    let (m, p) = first_modes(valley(), Start::Falling { pos: [250.0, 120.0, 60.0], parachute: true }, vec![], goal);
    assert_eq!(m, ["parachute", "foot"], "{}", show(&p));
    // A boat sunk off the coast: swim to the nearest shore or beach.
    let coast_goal = [120.0, 150.0, 2.0];
    let mut b = boat(2, [120.0, 20.0, 0.0], 0.0);
    b.alive = false;
    let (m, p) = first_modes(coast(), Start::InVehicle { vehicle: 2, seat: 0, pos: b.pos }, vec![b], coast_goal);
    assert_eq!(m, ["swim", "foot"], "{}", show(&p));
    assert!(p.legs[0].end[1] > 25.0 && p.legs[0].end[1] < 50.0, "{}", show(&p));
    // Swimming already.
    let (m, _) = first_modes(coast(), Start::Swimming([60.0, 15.0, 0.0]), vec![], coast_goal);
    assert_eq!(m, ["swim", "foot"]);
    // A jeep destroyed: step out where it stands.
    let mut j = jeep(1, [100.0, 120.0, 2.0], 0.0);
    j.alive = false;
    let (m, p) = first_modes(coast(), Start::InVehicle { vehicle: 1, seat: 0, pos: j.pos }, vec![j], coast_goal);
    assert_eq!(m, ["ground", "foot"], "{}", show(&p));
    assert!(matches!(p.legs[0].exit, Action::Dismount { vehicle: 1, seat: 0 }));
    // Still in a live jeep: drive on, from the seat.
    let mut j = jeep(1, [30.0, 150.0, 2.0], 0.0);
    j.seats[0].occupant = Some(AGENT);
    let (m, p) =
        first_modes(coast(), Start::InVehicle { vehicle: 1, seat: 0, pos: j.pos }, vec![j], [220.0, 150.0, 2.0]);
    assert_eq!(m, ["ground", "foot"], "{}", show(&p));
    assert_eq!(p.legs[0].enter, Action::None);
    assert!(p.claims.is_empty());
}

#[test]
fn reservations_and_replan_triggers() {
    let w = World::load(coast()).unwrap();
    let start = Start::Foot([20.0, 150.0, 2.0]);
    let goal = [220.0, 150.0, 2.0];
    let mut res = Reservations::new();
    let a = plan_with(coast(), &NoDanger, &res, request(start, goal, coast_vehicles(), false)).unwrap();
    let tokens = a.reserve(&mut res, AGENT, 1000).unwrap();
    assert_eq!(tokens.len(), 1);
    let vs = coast_vehicles();
    assert_eq!(a.check(&w, &vs, &res, AGENT, 2000, 5.0), Ok(()));
    // Agent 3 asks later: the driver's seat is held, so it rides with agent 7 (waiting for it) or walks.
    let mut rb = request(Start::Foot([25.0, 140.0, 2.0]), goal, coast_vehicles(), false);
    rb.agent.id = 3;
    rb.now_ms = 1500;
    let b = plan_with(coast(), &NoDanger, &res, rb.clone()).unwrap();
    assert!(b.claims.iter().all(|c| (c.vehicle, c.seat) != (1, 0)), "{}", show(&b));
    if let Some(Leg { exit: Action::Board { seat, role, wait_s, .. }, .. }) = b.legs.first() {
        assert_eq!((*seat, *role), (1, SeatRole::Passenger));
        assert!(*wait_s >= 0.0);
    }
    // The seat taken by someone else, the reservation lost, the vehicle destroyed or moved away.
    let mut taken = coast_vehicles();
    taken[0].seats[0].occupant = Some(42);
    assert_eq!(a.check(&w, &taken, &res, AGENT, 2000, 5.0), Err(Replan::SeatTaken { vehicle: 1, seat: 0 }));
    let mut lost = res.clone();
    lost.reserve(1, 0, 2, 900, 99_000, 5000).unwrap(); // an earlier request from agent 2 wins
    assert_eq!(lost.take_lost().len(), 1);
    assert_eq!(a.check(&w, &vs, &lost, AGENT, 2000, 5.0), Err(Replan::ReservationLost { vehicle: 1, seat: 0 }));
    let mut gone = coast_vehicles();
    gone[0].alive = false;
    assert_eq!(a.check(&w, &gone, &res, AGENT, 2000, 5.0), Err(Replan::VehicleGone(1)));
    let mut moved = coast_vehicles();
    moved[0].pos[0] += 30.0;
    assert!(matches!(a.check(&w, &moved, &res, AGENT, 2000, 5.0), Err(Replan::VehicleMoved(1, d)) if d > 29.0));
    // Replanning with the lost reservation: no jeep driving for agent 7.
    let again = plan_with(coast(), &NoDanger, &lost, request(start, goal, coast_vehicles(), false)).unwrap();
    assert!(again.claims.iter().all(|c| (c.vehicle, c.seat) != (1, 0)), "{}", show(&again));
}

#[test]
fn tile_change_invalidates_the_plan() {
    let (nav, _) = bake(&corpus::scene("destructible_bridge").unwrap().to_bytes(), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let air = AirSet::load(&w);
    assert!(air.fields.is_empty());
    let req = request(Start::Foot([3.0, 15.0, 0.0]), [37.0, 15.0, 0.0], vec![], false);
    let p = {
        let env = MmEnv::new(&air, &NoDanger);
        MmPlanner::new(&w, &env, &Reservations::new(), req.clone()).unwrap().run(&w).unwrap()
    };
    assert_eq!(modes(&p), ["foot"]);
    assert_eq!(p.check(&w, &[], &Reservations::new(), AGENT, 1000, 5.0), Ok(()));
    w.apply(&NavEvent::PartState { object: 300, part: 0, state: 1 });
    w.rebuild(RebuildBudget::default(), &Rebuilder::new(&w.classes().to_vec()));
    assert_eq!(p.check(&w, &[], &Reservations::new(), AGENT, 1000, 5.0), Err(Replan::TilesChanged));
    // A planner started before the change starts again on its next step (the deck is gone: no way on foot).
    let env = MmEnv::new(&air, &NoDanger);
    let r = MmPlanner::new(&w, &env, &Reservations::new(), req).unwrap().run(&w);
    assert!(r.is_err() || r.as_ref().unwrap().eta > p.eta, "{r:?}");
}

#[test]
fn time_slicing_does_not_change_the_plan() {
    let danger = exposed_road();
    let w = World::load(coast()).unwrap();
    let air = AirSet::load(&w);
    let env = MmEnv::new(&air, &danger);
    let res = Reservations::new();
    let req = request(Start::Foot([20.0, 150.0, 2.0]), [220.0, 150.0, 2.0], coast_vehicles(), true);
    let whole = MmPlanner::new(&w, &env, &res, req.clone()).unwrap().run(&w).unwrap();
    for budget in [1u64, 7, 64, 1000] {
        let mut p = MmPlanner::new(&w, &env, &res, req.clone()).unwrap();
        let mut steps = 0;
        let got = loop {
            steps += 1;
            if let Some(r) = p.step(&w, budget) {
                break r.unwrap();
            }
        };
        assert_eq!(got, whole, "budget {budget}");
        if budget == 1 {
            assert!(steps > 100);
        }
    }
}

/// Fixed multimodal plans per scene, hashed: identical on two runs and against goldens/multimodal.txt (recorded on
/// x86_64, checked on i686 too).
fn plan_line(name: &str, nav: &[u8], cases: &[(PlanRequest, bool)]) -> String {
    let w = World::load(nav).unwrap();
    let air = AirSet::load(&w);
    let road = exposed_road();
    let mut h = Hash128::new();
    let mut legs = Vec::new();
    for (req, danger) in cases {
        let d: &dyn Danger = if *danger { &road } else { &NoDanger };
        let env = MmEnv::new(&air, d);
        match MmPlanner::new(&w, &env, &Reservations::new(), req.clone()).and_then(|mut p| p.run(&w)) {
            Ok(p) => {
                legs.push(modes(&p).join("+"));
                h.update(format!("{} {}", p.cost, p.work).as_bytes());
                for l in &p.legs {
                    h.update(
                        format!("{:?} {:?} {:?} {:?} {:?}", l.mode, l.vehicle, l.seat, l.enter, l.exit).as_bytes(),
                    );
                    for v in [l.t_start, l.eta, l.danger] {
                        h.update(&v.to_bits().to_le_bytes());
                    }
                    for q in &l.route {
                        for v in q {
                            h.update(&v.to_bits().to_le_bytes());
                        }
                    }
                    if let Geometry::Foot(path) = &l.geometry {
                        for q in &path.points {
                            for v in q.pos {
                                h.update(&v.to_bits().to_le_bytes());
                            }
                        }
                    }
                }
            }
            Err(e) => {
                legs.push(format!("{e:?}"));
                h.update(format!("{e:?}").as_bytes());
            }
        }
    }
    format!("{name} plans={} hash={}", legs.join(","), hex(&h.finish()))
}

/// A golden scene: name, baked bytes, (request, with the road's danger) cases.
type GoldenScene = (&'static str, &'static [u8], Vec<(PlanRequest, bool)>);

fn golden_cases() -> Vec<GoldenScene> {
    let coast_goal = [220.0, 150.0, 2.0];
    let vgoal = [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64];
    let mut ride = request(Start::Foot([80.0, 75.0, 2.5]), vgoal, vec![heli(5, [60.0, 60.0, 2.8], Some(99))], false);
    ride.agent.may_pilot = false;
    let mut down = heli(5, [200.0, 150.0, 80.0], Some(AGENT));
    down.alive = false;
    vec![
        (
            "mm_coast",
            coast(),
            vec![
                (request(Start::Foot([20.0, 150.0, 2.0]), coast_goal, coast_vehicles(), false), false),
                (request(Start::Foot([20.0, 150.0, 2.0]), coast_goal, coast_vehicles(), true), true),
                (request(Start::Swimming([60.0, 15.0, 0.0]), [120.0, 150.0, 2.0], coast_vehicles(), false), false),
            ],
        ),
        (
            "air_valley",
            valley(),
            vec![
                (ride, false),
                (
                    request(Start::Foot([60.0, 325.0, 2.0]), vgoal, vec![plane(6, [50.0, 340.0, 2.1], 0.0)], false),
                    false,
                ),
                (request(Start::InVehicle { vehicle: 5, seat: 0, pos: down.pos }, vgoal, vec![down], false), false),
            ],
        ),
    ]
}

#[test]
fn multimodal_is_deterministic_and_matches_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/multimodal.txt");
    let mut current = BTreeMap::new();
    for (name, nav, cases) in golden_cases() {
        let l1 = plan_line(name, nav, &cases);
        assert_eq!(l1, plan_line(name, nav, &cases), "{name}: two runs differ");
        current.insert(name.to_string(), l1);
    }
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            std::fs::write(&path, g.bless(&current, &reason)).unwrap();
        }
        return;
    }
    assert!(diff.is_empty(), "multimodal goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
