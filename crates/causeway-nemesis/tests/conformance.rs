//! nemesis's `NavWorld` conformance suite on `CausewayNav` (round BOT-CONTRACT1): the rules nemesis's own backends
//! keep (nemesis-nav's `conformance` module, rules `NW-*`), checked on causeway's corpus worlds: destruction and
//! blockers (the wall), vehicles, seats and multimodal plans (the coast), and the tactical layer (cover, sight,
//! exposure, perches, lanes).

use std::sync::OnceLock;

use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake, corpus, mcorpus, tcorpus};
use causeway_nemesis::{BridgeOptions, CausewayNav, VehicleTemplate};
use causeway_runtime::multimodal::{SeatInfo, SeatRole, VehicleKind};
use causeway_runtime::vehicle::VehicleSpec;
use causeway_runtime::{AgentClassId, RebuildBudget, World};
use nemesis_nav::conformance::{Site, check};
use nemesis_nav::{LegMode, NavCoverQuery, NavEvent, NavVehicleState, NavWorld, PerchQuery, PerchRole};
use nemesis_proto::{EntityId, FactionId, LocomotionDomain, NavEventRecord, Tick, Vec3};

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

const JEEP: EntityId = EntityId::new(1, 0);
const OFF_WORLD: Vec3 = Vec3::new(5000.0, 5000.0, 0.0);

fn wall_world(budget: Option<RebuildBudget>) -> CausewayNav {
    let classes = World::load(wall()).expect("world").classes().to_vec();
    let opts = BridgeOptions { rebuild_budget: budget, ..BridgeOptions::default() };
    CausewayNav::new(wall(), opts).expect("bridge").with_rebuilder(Box::new(Rebuilder::new(&classes)))
}

fn wall_site() -> Site {
    let mut s = Site::new(
        LocomotionDomain::Foot,
        vec![
            (Vec3::new(13.5, 8.0, 0.0), Vec3::new(13.5, 22.0, 0.0)),
            (Vec3::new(5.0, 5.0, 0.0), Vec3::new(22.0, 25.0, 0.0)),
        ],
        Some(OFF_WORLD),
    );
    s.world_events = vec![
        // The wall's part breaks (tiles rebuild, the version moves), the same state again (no change), a seat
        // event (vehicles only), a blocker on the gap and its removal.
        NavEvent::PartState { object: 200, part: 1, state: 1 },
        NavEvent::PartState { object: 200, part: 1, state: 1 },
        NavEvent::SeatOccupancy { vehicle: JEEP, seat: 0, occupant: None },
        NavEvent::BlockerCylinder { id: 7, center: Vec3::new(13.5, 15.0, 0.0), radius: 2.5, height: 2.0 },
        NavEvent::BlockerRemove { id: 7 },
        NavEvent::Custom(NavEventRecord { kind: 0x8001, payload: vec![1, 2] }),
    ];
    s
}

#[test]
fn the_wall_world_conforms_with_immediate_and_budgeted_rebuilds() {
    let site = wall_site();
    let r = check(&|| wall_world(None), &site);
    r.assert_ok();
    for rule in [
        "NW-PATH-1",
        "NW-PATH-2",
        "NW-NEAR-1",
        "NW-NEAR-2",
        "NW-PLAN-1",
        "NW-PLAN-3",
        "NW-PLAN-4",
        "NW-PLAN-5",
        "NW-RAY-1",
        "NW-ADAPT-1",
        "NW-EV-2",
        "NW-EV-4",
        "NW-EV-5",
        "NW-EV-6",
    ] {
        assert!(r.rules().contains(&rule), "{rule} not checked");
    }
    // A game host's budgeted rebuilds: the events queue tiles, `observe` swaps them in later; the rules still hold.
    check(&|| wall_world(Some(RebuildBudget::tiles(1))), &site).assert_ok();
}

fn seat(index: u8, role: SeatRole, entry: [f64; 3], radius: f64) -> SeatInfo {
    SeatInfo { index, role, entry, exit: entry, radius, occupant: None, parachute: false }
}

/// The coast with a jeep on the road, observed at tick 30 (as bridge.rs's).
fn coast_world() -> CausewayNav {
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
    nav.observe(
        Tick(30),
        &[NavVehicleState {
            entity: JEEP,
            faction: FactionId(1),
            domain: LocomotionDomain::Wheeled,
            position: Vec3::new(30.0, 150.0, 2.0),
            yaw_rad: 0.0,
            velocity: Vec3::ZERO,
            alive: true,
        }],
    );
    nav
}

#[test]
fn the_coast_world_conforms_with_vehicles_and_seats() {
    let mut site = Site::new(
        LocomotionDomain::Foot,
        vec![
            (Vec3::new(20.0, 150.0, 2.0), Vec3::new(220.0, 150.0, 2.0)),
            (Vec3::new(20.0, 150.0, 2.0), Vec3::new(60.0, 150.0, 2.0)),
        ],
        Some(OFF_WORLD),
    );
    site.seat = Some((JEEP, 1));
    site.world_events = vec![
        NavEvent::SeatOccupancy { vehicle: JEEP, seat: 0, occupant: Some(EntityId::new(9, 0)) },
        NavEvent::SeatOccupancy { vehicle: JEEP, seat: 0, occupant: None },
        NavEvent::VehicleGone { vehicle: JEEP },
    ];
    let r = check(&coast_world, &site);
    r.assert_ok();
    assert!(r.rules().contains(&"NW-SEAT-1"));
}

#[test]
fn the_tactical_world_conforms() {
    let make = || CausewayNav::new(tactics(), BridgeOptions::default()).expect("bridge");
    let mut site = Site::new(
        LocomotionDomain::Foot,
        vec![(Vec3::new(5.0, 40.0, 0.0), Vec3::new(230.0, 40.0, 0.0))],
        Some(OFF_WORLD),
    );
    site.cover = Some(NavCoverQuery {
        center: Vec3::new(65.0, 22.0, 0.0),
        radius: 8.0,
        threat: Some(Vec3::new(65.0, 2.0, 1.6)),
        full_only: false,
    });
    site.sight = Some((Vec3::new(30.0, 10.0, 1.6), Vec3::new(30.0, 30.0, 1.6)));
    site.perch =
        Some(PerchQuery { center: None, radius: 0.0, role: PerchRole::Sniper, faction: FactionId(1), front: vec![] });
    site.lanes = Some((Vec3::new(5.0, 40.0, 0.0), Vec3::new(230.0, 40.0, 0.0), LegMode::Foot));
    let r = check(&make, &site);
    r.assert_ok();
    for rule in ["NW-COVER-1", "NW-CAP-2", "NW-PERCH-1", "NW-LANE-1", "NW-AVOID-1"] {
        assert!(r.rules().contains(&rule), "{rule} not checked");
    }
    // Lanes switched off: the capability goes and the answers with it (the "unsupported" side).
    let off =
        || CausewayNav::new(tactics(), BridgeOptions { lanes: false, ..BridgeOptions::default() }).expect("bridge");
    let r = check(&off, &site);
    r.assert_ok();
    assert!(r.rules().contains(&"NW-CAP-1"));
}
