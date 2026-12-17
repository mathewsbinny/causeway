//! Round FIX-T5-NAV: a soldier on a deck in the sea (BF1943 Wake's carriers) or in the water beside it plans ashore
//! through the bridge: walk to the deck's edge, swim, walk on. Before the round the planner had no path off an island
//! (NoPath) and no foot start in the water (OffMesh), so Wake's bots stood on their carriers for the whole match.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake, mcorpus};
use causeway_format::scene::{PieceKind, Scene, SeedKind};
use causeway_nemesis::{BridgeOptions, CausewayNav};
use causeway_runtime::AgentClassId;
use nemesis_nav::{
    LegMode, LegTransition, NavAgentProfile, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError,
};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3};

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

/// Round BOT-PERF-0: an agent asking again exactly what found no path gets `NoPath` (and an `OffMesh` start its
/// `OffMesh`) without a search (a stuck bot
/// retried every second, each search expanding the whole island: about 110 ms on MP_012GR); anything changed in
/// the request (here the start, another agent, a reachable goal) searches again.
#[test]
fn a_repeated_no_path_request_is_answered_without_a_search() {
    let on_deck = NavStart::Foot(Vec3::new(120.0, 12.0, DECK_HI[2]));
    let mut nav = bridge(0.0);
    assert_eq!(plan(&mut nav, on_deck).err(), Some(PlanError::NoPath));
    assert_eq!(nav.failures_reused(), 0);
    for n in 1..=3 {
        assert_eq!(plan(&mut nav, on_deck).err(), Some(PlanError::NoPath));
        assert_eq!(nav.failures_reused(), n);
    }
    // a step along the deck: a new request, searched (and failing the same way)
    let moved = NavStart::Foot(Vec3::new(121.0, 12.0, DECK_HI[2]));
    assert_eq!(plan(&mut nav, moved).err(), Some(PlanError::NoPath));
    assert_eq!(nav.failures_reused(), 3);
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
    assert_eq!(nav.failures_reused(), 3);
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
    assert_eq!(nav.failures_reused(), 3);
    // and the same answer with and without the memory: a fresh bridge agrees
    assert_eq!(plan(&mut bridge(0.0), moved).err(), Some(PlanError::NoPath));
    // a start in the water with no swim: OffMesh, then the same OffMesh from memory
    let in_water = NavStart::Foot(Vec3::new(120.0, 22.0, 0.0));
    assert_eq!(plan(&mut nav, in_water).err(), Some(PlanError::OffMesh));
    assert_eq!(nav.failures_reused(), 3);
    assert_eq!(plan(&mut nav, in_water).err(), Some(PlanError::OffMesh));
    assert_eq!(nav.failures_reused(), 4);
}
