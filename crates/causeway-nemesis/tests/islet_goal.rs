//! Round BOT-PERF-1 (P1): a goal on an islet (a walkable top cut off from the agent's island, as three of
//! MP_012GR's objectives are) is moved to the nearest point of the agent's island within `ISLET_REACH`; a goal on a
//! top higher than that reach, or a goal the agent's island already holds, stays where it is.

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

fn scene() -> Scene {
    let mut b = SceneBuilder::new("islets");
    b.add_heightfield([0.0, 0.0], 141, 41, 1.0, |_, _| 0.0);
    b.add_box([60.0, 15.0, 0.0], [70.0, 25.0, LOW.z], PieceKind::Static);
    b.add_box([110.0, 15.0, 0.0], [120.0, 25.0, TALL.z], PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [FIELD.x, FIELD.y, 0.0]);
    b.seed(SeedKind::Objective, 0, [LOW.x, LOW.y, LOW.z]);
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

#[test]
fn a_start_in_the_water_or_the_air_heads_for_the_largest_island_beside_an_islet() {
    let mut nav = bridge();
    // a falling start (no island under it): the goal on the low platform moves onto the field beside it
    let r = NavPlanRequest {
        agent: AgentId::new(1, 0),
        entity: EntityId::new(1, 0),
        faction: FactionId(1),
        start: NavStart::Falling { pos: Vec3::new(FIELD.x, FIELD.y, 30.0), parachute: true },
        goal: LOW,
        now: Tick(1),
        profile: NavAgentProfile::default(),
        vehicles: Some(Vec::new()),
    };
    let p = nav.plan(&r, &NoOverlay).expect("a plan from the air");
    let end = p.legs.last().expect("leg").end;
    assert_eq!(island(&nav, end), island(&nav, FIELD), "{end:?}");
}
