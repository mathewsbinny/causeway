//! Round NM-AAA-5: synthetic tests for past bot bugs that had none (each names its bug id), so the regression gate's
//! control (the fix switched off on current code) has a test that fails.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav};
use nemesis_nav::{NavAgentProfile, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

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

fn island(nav: &CausewayNav, p: Vec3, ext: [f32; 3]) -> Option<u32> {
    let w = nav.world();
    let foot = BridgeOptions::default().foot;
    w.nearest_in(foot, [p.x, p.y, p.z], ext).ok().and_then(|n| w.island(n.poly))
}

// ---- REVIEW-BP1-N1-islet-goal-wrong-floor ----

const FIELD: Vec3 = Vec3 { x: 10.0, y: 15.0, z: 0.0 };
/// The goal: the middle of a 6 x 6 m slab 5 m up (x 36-42, y 12-18, 0.4 m thick) with open ground under it.
const SLAB_TOP: Vec3 = Vec3 { x: 39.0, y: 15.0, z: 5.0 };

/// A field (z 0) and, east of a cliff at x 45-46, a plateau 5 m up (the slab's own height), joined to the field by a
/// ramp along y 30-40 (x 20-40): one island. The slab floats 4 m short of the cliff top, 4.6 m over the field: an
/// islet nobody reaches on foot (no jump, a 5 m drop all round). From the goal on it, the field 5 m straight down
/// is nearer in 3-D than the plateau's edge about 7.4 m away on the goal's own level.
fn floors() -> Scene {
    let mut b = SceneBuilder::new("islet_floors");
    b.add_heightfield([0.0, 0.0], 81, 41, 1.0, |x, y| {
        if y >= 30.0 {
            ((x - 20.0) / 20.0 * 5.0).clamp(0.0, 5.0)
        } else if x >= 46.0 {
            5.0
        } else {
            0.0
        }
    });
    b.add_box([36.0, 12.0, 4.6], [42.0, 18.0, SLAB_TOP.z], PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [FIELD.x, FIELD.y, FIELD.z]);
    b.scene
}

fn floors_bridge() -> CausewayNav {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    let bytes = NAV.get_or_init(|| bake(&floors().to_bytes(), BakeOptions::default()).expect("bake").0);
    CausewayNav::new(bytes, BridgeOptions::default()).expect("bridge")
}

/// REVIEW-BP1-N1 (islet goal on the wrong floor): an islet goal's replacement on the agent's island weighs height
/// (`ISLET_Z_WEIGHT`), so it is the plateau's edge on the goal's own level, not the field 5 m straight below the slab
/// (another floor, another room) that plain 3-D distance prefers.
#[test]
fn an_islet_goal_moves_to_the_agents_island_on_its_own_level_not_the_floor_below() {
    let mut nav = floors_bridge();
    let near = [4.0, 4.0, 2.0];
    // the set-up: the slab is an islet; field, ramp and plateau are one island
    let (field, top) = (island(&nav, FIELD, near), island(&nav, SLAB_TOP, near));
    assert!(field.is_some() && top.is_some() && field != top, "{field:?} {top:?}");
    assert_eq!(island(&nav, Vec3::new(55.0, 15.0, 5.0), near), field, "the plateau is on the field's island");
    assert_eq!(island(&nav, Vec3::new(SLAB_TOP.x, SLAB_TOP.y, 0.0), [1.0, 1.0, 1.0]), field, "open ground under it");
    let p = plan(&mut nav, FIELD, SLAB_TOP).expect("a plan to beside the islet");
    let end = p.legs.last().expect("leg").end;
    assert_eq!(island(&nav, end, near), field);
    assert!(end.z > SLAB_TOP.z - 1.0, "the goal moved to another floor: {end:?}");
    assert!(end.x > 45.0 && (end.y - SLAB_TOP.y).abs() < 4.0, "not the plateau's edge beside the slab: {end:?}");
}
