//! Round BOT-PERF-1 (P1): a goal on an islet (a walkable top cut off from the agent's island, as three of
//! MP_012GR's objectives are) is moved to the nearest point of the agent's island within `ISLET_REACH`; a goal on a
//! top higher than that reach, or a goal the agent's island already holds, stays where it is.
//!
//! Round BOT-PERF-2 (review BP1 S3): only after a foot plan to the goal itself found no path, never for a start
//! swimming, falling or in a vehicle, and an objective's goal only within its use radius in 3-D (the host's, else
//! `ISLET_OBJECTIVE_REACH`). A foot start off the foot mesh (MP_012GR's off-mesh spawns, see level_probe) counts as
//! on the level's largest island.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav, ISLET_REACH};
use nemesis_nav::{NavAgentProfile, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

const FIELD: Vec3 = Vec3 { x: 10.0, y: 20.0, z: 0.0 };
/// The low platform's top (x 60-70, y 15-25, 1.5 m: no step up onto it).
const LOW: Vec3 = Vec3 { x: 65.0, y: 20.0, z: 1.5 };
/// The tall platform's top (x 110-120, y 15-25, 9 m: beyond the islet reach in height).
const TALL: Vec3 = Vec3 { x: 115.0, y: 20.0, z: 9.0 };

/// The objective platform (x 160-170, y 15-25, 1.5 m, like the low one).
const OBJ: Vec3 = Vec3 { x: 165.0, y: 20.0, z: 1.5 };

fn scene() -> Scene {
    let mut b = SceneBuilder::new("islets");
    b.add_heightfield([0.0, 0.0], 191, 41, 1.0, |_, _| 0.0);
    b.add_box([60.0, 15.0, 0.0], [70.0, 25.0, LOW.z], PieceKind::Static);
    b.add_box([110.0, 15.0, 0.0], [120.0, 25.0, TALL.z], PieceKind::Static);
    b.add_box([160.0, 15.0, 0.0], [170.0, 25.0, OBJ.z], PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [FIELD.x, FIELD.y, 0.0]);
    b.seed(SeedKind::Objective, 0, [OBJ.x, OBJ.y, OBJ.z]);
    b.scene
}

fn bridge() -> CausewayNav {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    let bytes = NAV.get_or_init(|| bake(&scene().to_bytes(), BakeOptions::default()).expect("bake").0);
    CausewayNav::new(bytes, BridgeOptions::default()).expect("bridge")
}

fn plan(nav: &mut CausewayNav, start: Vec3, goal: Vec3) -> Result<NavPlan, PlanError> {
    let r = NavPlanRequest {
        agent: AgentId::new(1, 0),
        entity: EntityId::new(1, 0),
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal,
        now: Tick(1),
        profile: NavAgentProfile::default(),
        vehicles: Some(Vec::new()),
    };
    nav.plan(&r, &NoOverlay)
}

fn island(nav: &CausewayNav, p: Vec3) -> Option<u32> {
    let w = nav.world();
    let foot = BridgeOptions::default().foot;
    w.nearest_in(foot, [p.x, p.y, p.z], [4.0, 4.0, 2.0]).ok().and_then(|n| w.island(n.poly))
}

#[test]
fn the_platforms_are_islets_of_their_own() {
    let nav = bridge();
    let field = island(&nav, FIELD).expect("field");
    let (low, tall) = (island(&nav, LOW).expect("low top"), island(&nav, TALL).expect("tall top"));
    assert!(field != low && field != tall && low != tall, "{field} {low} {tall}");
}

#[test]
fn a_goal_on_a_low_islet_moves_to_the_agents_island_beside_it() {
    let mut nav = bridge();
    let p = plan(&mut nav, FIELD, LOW).expect("a plan to beside the platform");
    let end = p.legs.last().expect("leg").end;
    // the platform's nearest edge is 5 m from its centre; the end is on the field, next to it
    let plan_d = ((end.x - LOW.x).powi(2) + (end.y - LOW.y).powi(2)).sqrt();
    assert!(plan_d <= ISLET_REACH[0] && end.z.abs() < 0.5, "{end:?}");
    assert_eq!(island(&nav, end), island(&nav, FIELD));
}

#[test]
fn a_goal_on_a_tall_islet_or_from_the_islet_itself_stays() {
    let mut nav = bridge();
    assert!(plan(&mut nav, FIELD, TALL).is_err(), "9 m above the field: out of the islet reach");
    // on the low platform: the field is the larger island, so a goal on it is kept; the platform's own goal too
    let from_top = Vec3::new(LOW.x + 2.0, LOW.y, LOW.z);
    let on_top = Vec3::new(LOW.x - 2.0, LOW.y, LOW.z);
    let p = plan(&mut nav, from_top, on_top).expect("a plan on the platform");
    assert!(p.legs.last().expect("leg").end.distance(on_top) < 0.5);
}

fn ask(nav: &mut CausewayNav, start: NavStart, goal: Vec3) -> Result<NavPlan, PlanError> {
    let r = NavPlanRequest {
        agent: AgentId::new(1, 0),
        entity: EntityId::new(1, 0),
        faction: FactionId(1),
        start,
        goal,
        now: Tick(1),
        profile: NavAgentProfile::default(),
        vehicles: Some(Vec::new()),
    };
    nav.plan(&r, &NoOverlay)
}

#[test]
fn a_start_in_a_vehicle_in_the_water_or_the_air_keeps_an_islet_goal() {
    // Review BP1 S3: the islet may be the helicopter's rooftop or a boat's island: such starts are never redirected
    // (they reach the goal itself or fail).
    let starts = [
        NavStart::Falling { pos: Vec3::new(FIELD.x, FIELD.y, 30.0), parachute: true },
        NavStart::Swimming(FIELD),
        NavStart::InVehicle { vehicle: EntityId::new(9, 0), seat: 0, pos: FIELD },
    ];
    for start in starts {
        let mut nav = bridge();
        if let Ok(p) = ask(&mut nav, start, LOW) {
            let end = p.legs.last().expect("leg").end;
            assert_ne!(island(&nav, end), island(&nav, FIELD), "{start:?} moved to the field: {end:?}");
        }
    }
}

#[test]
fn a_redirect_is_remembered_for_the_next_ask() {
    let mut nav = bridge();
    assert!(plan(&mut nav, FIELD, LOW).is_ok());
    let fresh = nav.failures_fresh();
    let p = plan(&mut nav, FIELD, LOW).expect("the remembered redirect");
    assert_eq!(nav.failures_fresh(), fresh, "the goal itself was searched again");
    assert_eq!(island(&nav, p.legs.last().expect("leg").end), island(&nav, FIELD));
}

#[test]
fn an_objectives_goal_moves_only_within_arming_range() {
    // the objective platform's edge is 5 m from its centre: beyond ISLET_OBJECTIVE_REACH (2 m), so the goal stays (and
    // fails) rather than send bots where they cannot arm or capture it
    let mut nav = bridge();
    nav.set_objectives(&[([OBJ.x, OBJ.y, OBJ.z], 2.0)]);
    assert_eq!(plan(&mut nav, FIELD, OBJ).map(|_| ()), Err(PlanError::NoPath));
}

#[test]
fn an_objectives_goal_moves_within_its_use_radius_in_3d() {
    // the field's mesh stops a soldier's radius (0.4 m) from the platform's wall, 5 m from its centre, 1.5 m below
    // its top: the nearest point a soldier stands on is about 5.6 m from the objective in 3-D
    let edge = Vec3::new(OBJ.x - 5.4, OBJ.y, 0.0).distance(OBJ);
    let mut nav = bridge();
    nav.set_objectives(&[([OBJ.x, OBJ.y, OBJ.z], edge + 0.3)]);
    let p = plan(&mut nav, FIELD, OBJ).expect("within the use radius");
    let end = p.legs.last().expect("leg").end;
    assert!(end.distance(OBJ) <= edge + 0.3, "{end:?}");
    assert_eq!(island(&nav, end), island(&nav, FIELD));
    // in plan alone the edge is within 5.5 m, but not with the height: the goal stays
    let mut nav = bridge();
    nav.set_objectives(&[([OBJ.x, OBJ.y, OBJ.z], 5.5)]);
    assert_eq!(plan(&mut nav, FIELD, OBJ).map(|_| ()), Err(PlanError::NoPath));
}
