//! Round CW-V1-NAV: a goal on a top one can drop off but not get onto. With the infantry jump (BFBC2 JumpHeight
//! 0.95 m, drops up to 2 m) a 1.5 m slab gets one-way drop links down to the field, so the slab and the field are one
//! island: the islet redirect (round BOT-PERF-1) never fired and a goal snapped onto the slab had no path. MP_005's
//! Conquest flags (crates, sandbags and raised slabs round them) left 6% of the sim's bots without a plan that way.
//! The redirect now compares strong components (polygons that reach each other both ways).

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav, ISLET_REACH};
use causeway_runtime::AgentClassId;
use nemesis_nav::{NavAgentProfile, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

const FOOT: AgentClassId = AgentClassId(0);
const FIELD: Vec3 = Vec3 { x: 10.0, y: 20.0, z: 0.0 };
/// The slab's top (x 30-40, y 15-25, 1.5 m: above the 0.95 m jump, within the 2 m drop).
const SLAB: Vec3 = Vec3 { x: 35.0, y: 20.0, z: 1.5 };

fn scene() -> Scene {
    let mut b = SceneBuilder::new("one-way");
    b.add_heightfield([0.0, 0.0], 61, 41, 1.0, |_, _| 0.0);
    b.add_box([30.0, 15.0, 0.0], [40.0, 25.0, SLAB.z], PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [FIELD.x, FIELD.y, 0.0]);
    for c in b.scene.classes.iter_mut().filter(|c| c.id == FOOT.0) {
        c.jump_mm = 950;
    }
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

fn snap(nav: &CausewayNav, p: Vec3) -> causeway_runtime::NavPoint {
    nav.world().nearest_in(FOOT, [p.x, p.y, p.z], [4.0, 4.0, 2.0]).expect("on the mesh")
}

#[test]
fn the_slab_is_one_island_with_the_field_but_its_own_strong_component() {
    let nav = bridge();
    let w = nav.world();
    let (field, slab) = (snap(&nav, FIELD), snap(&nav, SLAB));
    assert_eq!(w.island(field.poly), w.island(slab.poly), "the drop links join them into one island");
    assert!(w.find_path(FOOT, slab.pos, field.pos).is_ok(), "one drops off the slab");
    assert!(w.find_path(FOOT, field.pos, slab.pos).is_err(), "and cannot get onto it");
    let labels = w.strong_components(FOOT);
    assert_ne!(labels[field.poly.id as usize], labels[slab.poly.id as usize]);
}

#[test]
fn a_goal_on_a_drop_only_slab_moves_to_the_field_beside_it() {
    let mut nav = bridge();
    let p = plan(&mut nav, FIELD, SLAB).expect("a plan to beside the slab (no path before round CW-V1-NAV)");
    let end = p.legs.last().expect("leg").end;
    let plan_d = ((end.x - SLAB.x).powi(2) + (end.y - SLAB.y).powi(2)).sqrt();
    assert!(plan_d <= ISLET_REACH[0] && end.z.abs() < 0.5, "{end:?}");
    // the remembered redirect is used on the next ask, with no new search to the slab
    let fresh = nav.failures_fresh();
    assert!(plan(&mut nav, FIELD, SLAB).is_ok());
    assert_eq!(nav.failures_fresh(), fresh);
}

#[test]
fn from_the_slab_the_field_is_reached_as_before() {
    let mut nav = bridge();
    let on_slab = Vec3::new(SLAB.x + 2.0, SLAB.y, SLAB.z);
    let p = plan(&mut nav, on_slab, FIELD).expect("dropping off the slab");
    assert!(p.legs.last().expect("leg").end.distance(FIELD) < 0.5);
    // and a goal on the slab from the slab stays on it
    let p = plan(&mut nav, on_slab, Vec3::new(SLAB.x - 2.0, SLAB.y, SLAB.z)).expect("on the slab");
    assert!(p.legs.last().expect("leg").end.z > 1.0);
}
