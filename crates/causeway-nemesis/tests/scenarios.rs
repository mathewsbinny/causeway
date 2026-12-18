//! Round CW12: nemesis bots on causeway worlds, headless (docs/reference/validation-gates.md). Each scenario runs
//! nemesis's `TacticalAgentManager` with a [`CausewayNav`] bridge against the kinematic host
//! (`causeway_nemesis::sim::Arena`), records a replay, sends it through the binary format and verifies it against a
//! fresh manager and bridge (the replay alone must reproduce the run: navigation events and seat changes travel in
//! it), and checks the final state hash and the measured numbers against goldens/nemesis.txt (re-record with
//! `CAUSEWAY_BLESS_REASON`).
//!
//! Synthetic scenes only (`corpus`, `mcorpus`, `acorpus`, `tcorpus`).

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::{Mutex, OnceLock};

use causeway_build::acorpus::{self, HELI, PLANE};
use causeway_build::golden::Goldens;
use causeway_build::rebuild::Rebuilder;
use causeway_build::tcorpus::{self, DOORS};
use causeway_build::{BakeOptions, bake, corpus, mcorpus};
use causeway_nemesis::sim::Arena;
use causeway_nemesis::{BridgeOptions, CausewayNav, VehicleTemplate};
use causeway_runtime::air::{HeliSpec, PlaneSpec};
use causeway_runtime::multimodal::{SeatInfo, SeatRole, VehicleKind};
use causeway_runtime::vehicle::VehicleSpec;
use causeway_runtime::{AgentClassId, World};
use nemesis_ai::{
    LegPhase, NavAgentStatus, RelocateReason, SensorConfig, TacticalAgentManager, TelemetryMask, route_overlap,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_nav::{LegMode, NavAgentProfile, NavEvent, PerchRole};
use nemesis_proto::{Aabb, AgentId, EntityId, FactionId, ReplayFile, Tick, Vec3, WorldEvent, WorldSeed};
use nemesis_sim::verify_replay;

const TEAM: FactionId = FactionId(1);
const INF: AgentClassId = AgentClassId(0);

fn baked(cell: &'static OnceLock<Vec<u8>>, scene: fn() -> causeway_format::Scene) -> &'static [u8] {
    cell.get_or_init(|| bake(&scene().to_bytes(), BakeOptions::default()).expect("bake").0)
}

fn coast() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, mcorpus::mm_coast)
}

fn valley() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, acorpus::air_valley)
}

fn wall() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, corpus::destructible_wall)
}

fn tactics() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    baked(&NAV, tcorpus::tactics)
}

/// The kinematic host over `bytes`, rebuilding its own world after destruction (CW12's host).
fn host(bytes: &'static [u8]) -> Arena {
    let classes = World::load(bytes).expect("world").classes().to_vec();
    Arena::new(bytes, INF).expect("arena world").with_rebuilder(Box::new(Rebuilder::new(&classes)))
}

fn seat(index: u8, role: SeatRole, entry: [f64; 3], parachute: bool, radius: f64) -> SeatInfo {
    SeatInfo { index, role, entry, exit: entry, radius, occupant: None, parachute }
}

fn jeep() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(1),
        kind: VehicleKind::Ground(VehicleSpec::JEEP),
        team: 0,
        seats: vec![
            seat(0, SeatRole::Driver, [0.0, 1.6, 0.0], false, 2.0),
            seat(1, SeatRole::Passenger, [0.0, -1.6, 0.0], false, 2.0),
        ],
    }
}

fn boat() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(3),
        kind: VehicleKind::Boat(VehicleSpec::RHIB),
        team: 0,
        seats: vec![
            seat(0, SeatRole::Driver, [0.0, 0.0, 0.5], false, 5.0),
            seat(1, SeatRole::Gunner, [2.0, 0.0, 0.5], false, 5.0),
        ],
    }
}

fn heli() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(HELI),
        kind: VehicleKind::Heli(HeliSpec::default()),
        team: 0,
        seats: vec![
            seat(0, SeatRole::Driver, [1.0, 2.5, -1.0], true, 2.0),
            seat(1, SeatRole::Passenger, [-1.0, 2.5, -1.0], true, 2.0),
            seat(2, SeatRole::Passenger, [-1.0, -2.5, -1.0], true, 2.0),
        ],
    }
}

fn plane() -> VehicleTemplate {
    VehicleTemplate {
        class: AgentClassId(PLANE),
        kind: VehicleKind::Plane(PlaneSpec::for_class(&acorpus::plane_class())),
        team: 0,
        seats: vec![seat(0, SeatRole::Driver, [0.0, 3.0, -0.1], true, 2.0)],
    }
}

/// A scenario: the host, the manager (with its bridge), the bots and the vehicles.
struct Scenario {
    arena: Arena,
    mgr: TacticalAgentManager,
    bots: Vec<EntityId>,
    vehicles: Vec<EntityId>,
}

/// The manager with a bridge over `bytes` knowing the arena's vehicles (registered before the bridge is handed over:
/// the manager holds it as `dyn NavWorld`).
fn manager(
    bytes: &'static [u8],
    bounds: Aabb,
    rebuild: bool,
    arena: &Arena,
    vehicles: &[EntityId],
) -> TacticalAgentManager {
    let opts = BridgeOptions { ground: Some(AgentClassId(1)), boat: Some(AgentClassId(3)), ..BridgeOptions::default() };
    manager_with(bytes, bounds, rebuild, arena, vehicles, opts)
}

fn manager_with(
    bytes: &'static [u8],
    bounds: Aabb,
    rebuild: bool,
    arena: &Arena,
    vehicles: &[EntityId],
    opts: BridgeOptions,
) -> TacticalAgentManager {
    let mut nav = CausewayNav::new(bytes, opts).expect("bridge");
    if rebuild {
        let classes = World::load(bytes).expect("world").classes().to_vec();
        nav = nav.with_rebuilder(Box::new(Rebuilder::new(&classes)));
    }
    for &v in vehicles {
        let Some(vb) = arena.body(v).vehicle.as_ref() else { panic!("not a vehicle") };
        nav.register_vehicle(v, vb.template.clone());
    }
    let mut mgr = TacticalAgentManager::new(bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
    mgr.set_nav_world(Box::new(nav));
    mgr
}

fn agent(e: EntityId) -> AgentId {
    AgentId::new(e.index(), 0)
}

fn status(mgr: &TacticalAgentManager, e: EntityId) -> NavAgentStatus {
    mgr.nav_status(agent(e)).expect("nav status")
}

fn mode_name(m: LegMode) -> &'static str {
    match m {
        LegMode::Foot => "foot",
        LegMode::Swim => "swim",
        LegMode::Parachute => "parachute",
        LegMode::Ground => "ground",
        LegMode::Boat => "boat",
        LegMode::Heli => "heli",
        LegMode::Plane => "plane",
    }
}

/// With `CW12_TRACE` set, prints each leg as the bot enters it (for tuning; never in CI).
fn trace(m: &TacticalAgentManager, a: &Arena, e: EntityId, t: u64, last: &mut (usize, u32)) {
    if std::env::var_os("CW12_TRACE").is_none() {
        return;
    }
    let st = status(m, e);
    if (st.leg_index, st.stats.plans) != *last {
        *last = (st.leg_index, st.stats.plans);
        if let Some(l) = st.current_leg.as_ref() {
            println!(
                "t{t} e{} plan{} leg{} {:?} {:?}->{:?} t{:.1}..{:.1} pts{} enter {:?} exit {:?} at {:?}",
                e.index(),
                st.stats.plans,
                st.leg_index,
                l.mode,
                l.start,
                l.end,
                l.t_start_s,
                l.eta_s,
                l.points.len(),
                l.enter,
                l.exit,
                a.body(e).pos
            );
        }
    }
}

fn legs(s: &NavAgentStatus) -> String {
    s.legs.iter().map(|&m| mode_name(m)).collect::<Vec<_>>().join("+")
}

/// A finished run.
struct Outcome {
    hash: u64,
    ticks: u64,
    replay: ReplayFile,
}

/// Runs a scenario for at most `ticks` ticks; `hook` sees every tick and stops the run by returning `true`.
fn run(
    sc: &mut Scenario,
    ticks: u64,
    seed: u64,
    mut hook: impl FnMut(&mut Arena, &TacticalAgentManager, u64) -> bool,
) -> Outcome {
    let mut rt =
        NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(seed), record_replay: true, ..RuntimeConfig::default() });
    let (mut hash, mut n) = (0, 0);
    for t in 1..=ticks {
        let input = sc.arena.input(Tick(t));
        let out = rt.step(&input, &mut sc.mgr);
        assert!(out.commands.iter().all(|c| c.move_dir.is_finite() && c.desired_speed.is_finite()), "tick {t}");
        sc.arena.apply(&out);
        hash = out.state_hash;
        n = t;
        if hook(&mut sc.arena, &sc.mgr, t) {
            break;
        }
    }
    Outcome { hash, ticks: n, replay: rt.export_replay() }
}

/// The replay through the binary format, verified tick by tick against a fresh manager and bridge.
fn verify(out: &Outcome, mut fresh: TacticalAgentManager) {
    let decoded = ReplayFile::decode(&out.replay.encode());
    let Ok(decoded) = decoded else { panic!("replay decode: {decoded:?}") };
    let r = verify_replay(&decoded, WorkBudget::default(), &mut fresh);
    let Ok(r) = r else { panic!("replay diverged: {r:?}") };
    assert_eq!(r.len() as u64, out.ticks);
    assert_eq!(r.last().map(|o| o.state_hash), Some(out.hash), "replay ended on another state");
}

static GOLDEN_LOCK: Mutex<()> = Mutex::new(());

/// Checks (or, with `CAUSEWAY_BLESS_REASON`, records) one scenario's golden line.
fn golden(name: &str, out: &Outcome, metrics: &str) {
    let line = format!("{name} ticks={} hash={:016x} {metrics}", out.ticks, out.hash);
    println!("{line}");
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/nemesis.txt");
    let _guard = GOLDEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let current: BTreeMap<String, String> = [(name.to_string(), line.clone())].into_iter().collect();
    let changed = g.lines.get(name) != Some(&line);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if changed {
            let mut all = g.lines.clone();
            all.insert(name.to_string(), line);
            let marker = format!("# change: {}", reason.replace('\n', " "));
            let text = if g.comments.contains(&marker) {
                let mut s = String::new();
                for c in &g.comments {
                    s.push_str(c);
                    s.push('\n');
                }
                for v in all.values() {
                    s.push_str(v);
                    s.push('\n');
                }
                s
            } else {
                let mut h = g.clone();
                if h.comments.is_empty() {
                    h.comments = vec![
                        "# causeway x nemesis scenario goldens (round CW12): <scenario> ticks=<run> hash=<nemesis final \
                         state hash> <measurements>"
                            .to_string(),
                        "# One-way ratchet: any change fails the tests until re-recorded with a reason.".to_string(),
                    ];
                }
                h.bless(&all, &reason)
            };
            std::fs::write(&path, text).expect("write goldens");
        }
        return;
    }
    let diff: Vec<String> = g.diff(&current).into_iter().filter(|d| !d.starts_with("missing")).collect();
    assert!(diff.is_empty(), "nemesis goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    ((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)).sqrt()
}

fn coast_bounds() -> Aabb {
    Aabb::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(250.0, 190.0, 60.0))
}

fn valley_bounds() -> Aabb {
    Aabb::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(520.0, 420.0, 400.0))
}

// --- 1. Walk to a jeep, drive, dismount, walk -------------------------------------------------------------------

const COAST_GOAL: Vec3 = Vec3 { x: 220.0, y: 150.0, z: 2.0 };

fn jeep_scenario() -> Scenario {
    let mut arena = host(coast());
    let bot = arena.soldier(TEAM, Vec3::new(20.0, 150.0, 2.0));
    let car = arena.vehicle(TEAM, Vec3::new(30.0, 150.0, 2.0), jeep());
    let mut mgr = manager(coast(), coast_bounds(), false, &arena, &[car]);
    mgr.set_objective(bot.index(), COAST_GOAL);
    Scenario { arena, mgr, bots: vec![bot], vehicles: vec![car] }
}

#[test]
fn walk_to_jeep_drive_dismount() {
    let mut sc = jeep_scenario();
    let (bot, car) = (sc.bots[0], sc.vehicles[0]);
    let mut first_legs = String::new();
    let mut seated_at = None;
    let mut tr = (usize::MAX, 0);
    let out = run(&mut sc, 2400, 12_01, |a, m, t| {
        trace(m, a, bot, t, &mut tr);
        if first_legs.is_empty() {
            first_legs = legs(&status(m, bot));
        }
        if seated_at.is_none() && a.body(bot).seat.is_some() {
            seated_at = Some(t);
        }
        a.body(bot).seat.is_none() && flat(a.body(bot).pos, COAST_GOAL) < 1.5
    });
    let st = status(&sc.mgr, bot);
    let (pos, car_pos) = (sc.arena.body(bot).pos, sc.arena.body(car).pos);
    assert_eq!(first_legs, "foot+ground+foot");
    assert!(flat(pos, COAST_GOAL) < 1.5, "did not arrive: {pos:?} {st:?}");
    assert_eq!((sc.arena.mounts, sc.arena.dismounts), (1, 1));
    assert!(car_pos.x > 150.0, "the jeep stayed behind: {car_pos:?}");
    // Faster than walking the 200 m at 4.5 m/s (44 s = 1333 ticks).
    assert!(out.ticks < 1333, "{} ticks", out.ticks);
    verify(&out, jeep_scenario().mgr);
    golden(
        "walk_drive_dismount",
        &out,
        &format!(
            "legs={first_legs} seated_at={} car_x={:.1} plans={} replans={}",
            seated_at.unwrap_or(0),
            car_pos.x,
            st.stats.plans,
            st.stats.replans_world + st.stats.replans_check + st.stats.replans_stuck
        ),
    );
}

// --- 2. Boat beach landing ----------------------------------------------------------------------------------------

const BEACH_GOAL: Vec3 = Vec3 { x: 220.0, y: 60.0, z: 1.2 };

fn boat_scenario() -> Scenario {
    let mut arena = host(coast());
    let bot = arena.soldier(TEAM, Vec3::new(20.0, 60.0, 1.2));
    let rhib = arena.vehicle(TEAM, Vec3::new(24.0, 33.0, 0.0), boat());
    let mut mgr = manager(coast(), coast_bounds(), false, &arena, &[rhib]);
    mgr.set_objective(bot.index(), BEACH_GOAL);
    Scenario { arena, mgr, bots: vec![bot], vehicles: vec![rhib] }
}

#[test]
fn boat_beach_landing() {
    let mut sc = boat_scenario();
    let (bot, rhib) = (sc.bots[0], sc.vehicles[0]);
    let mut first_legs = String::new();
    let mut landed = None;
    let mut tr = (usize::MAX, 0);
    let out = run(&mut sc, 2400, 12_02, |a, m, t| {
        trace(m, a, bot, t, &mut tr);
        if first_legs.is_empty() {
            first_legs = legs(&status(m, bot));
        }
        if landed.is_none() && a.dismounts > 0 {
            landed = Some((t, a.body(bot).pos));
        }
        a.body(bot).seat.is_none() && flat(a.body(bot).pos, BEACH_GOAL) < 1.5
    });
    let pos = sc.arena.body(bot).pos;
    let boat_pos = sc.arena.body(rhib).pos;
    assert_eq!(first_legs, "foot+boat+foot");
    assert!(flat(pos, BEACH_GOAL) < 1.5, "did not arrive: {pos:?} {:?}", status(&sc.mgr, bot));
    let Some((_, ashore)) = landed else { panic!("never got out of the boat") };
    // Out on the beach well east of the start, from a boat that ran up to it.
    assert!(ashore.x > 150.0, "{ashore:?}");
    assert!(boat_pos.x > 150.0 && boat_pos.y < 52.0, "{boat_pos:?}");
    verify(&out, boat_scenario().mgr);
    golden(
        "boat_beach_landing",
        &out,
        &format!(
            "legs={first_legs} ashore_at={} ashore=({:.1},{:.1}) boat=({:.1},{:.1})",
            landed.map_or(0, |l| l.0),
            ashore.x,
            ashore.y,
            boat_pos.x,
            boat_pos.y
        ),
    );
}

// --- 3. Helicopter pickup (a scripted pilot flies the passenger's leg) -------------------------------------------

fn valley_goal() -> Vec3 {
    Vec3::new(420.0, 300.0, acorpus::ground(420.0, 300.0))
}

fn heli_scenario() -> Scenario {
    let mut arena = host(valley());
    let bot = arena.soldier(TEAM, Vec3::new(80.0, 75.0, 2.5));
    let pilot = arena.dummy(TEAM, Vec3::new(60.0, 60.0, 2.8));
    let chopper = arena.vehicle(TEAM, Vec3::new(60.0, 60.0, 2.8), heli());
    arena.seat_now(pilot, chopper, 0);
    let mut mgr = manager(valley(), valley_bounds(), false, &arena, &[chopper]);
    mgr.set_objective(bot.index(), valley_goal());
    mgr.set_nav_profile(bot.index(), NavAgentProfile { may_pilot: false, ..NavAgentProfile::default() });
    Scenario { arena, mgr, bots: vec![bot], vehicles: vec![chopper] }
}

#[test]
fn helicopter_pickup() {
    let mut sc = heli_scenario();
    let (bot, chopper) = (sc.bots[0], sc.vehicles[0]);
    let goal = valley_goal();
    let mut first_legs = String::new();
    let mut boarded = None;
    let mut out_at = None;
    let out = run(&mut sc, 3600, 12_03, |a, m, t| {
        let st = status(m, bot);
        if first_legs.is_empty() {
            first_legs = legs(&st);
        }
        // The pilot (not a bot: NEM-VEH1 is a later round) flies the passenger's planned heli leg.
        if a.body(bot).seat.is_some()
            && let Some(l) = st.current_leg.as_ref().filter(|l| l.mode == LegMode::Heli)
        {
            a.set_route(chopper, l.points.iter().map(|w| w.pos).collect());
        }
        if boarded.is_none() && a.body(bot).seat.is_some() {
            boarded = Some(t);
        }
        if out_at.is_none() && boarded.is_some() && a.body(bot).seat.is_none() {
            out_at = Some((t, a.body(bot).pos));
        }
        a.body(bot).seat.is_none() && !a.body(bot).falling && st.phase == LegPhase::Arrived
    });
    let pos = sc.arena.body(bot).pos;
    assert!(first_legs.starts_with("foot+heli+"), "{first_legs}");
    assert!(boarded.is_some(), "never boarded");
    let Some((_, exit)) = out_at else { panic!("never got out") };
    assert!(flat(pos, goal) < 3.0, "did not arrive: {pos:?} {:?}", status(&sc.mgr, bot));
    // The ride covered most of the 440 m: out within 60 m of the goal.
    assert!(flat(exit, goal) < 60.0, "{exit:?}");
    verify(&out, heli_scenario().mgr);
    golden(
        "helicopter_pickup",
        &out,
        &format!(
            "legs={first_legs} boarded_at={} out_at={} out=({:.1},{:.1},{:.1}) landings={}",
            boarded.unwrap_or(0),
            out_at.map_or(0, |o| o.0),
            exit.x,
            exit.y,
            exit.z,
            sc.arena.landings
        ),
    );
}

// --- 4. Breach a wall ---------------------------------------------------------------------------------------------

const WALL_GOAL: Vec3 = Vec3 { x: 13.5, y: 22.0, z: 0.0 };

fn wall_scenario(breach_at: Option<u64>) -> Scenario {
    let mut arena = host(wall());
    let bot = arena.soldier(TEAM, Vec3::new(13.5, 8.0, 0.0));
    if let Some(t) = breach_at {
        // Wall segment 1 (x 12-15) falls to rubble.
        arena.schedule(t, NavEvent::PartState { object: 200, part: 1, state: 1 }.to_world_event());
    }
    let mut mgr =
        manager(wall(), Aabb::new(Vec3::new(-5.0, -5.0, -5.0), Vec3::new(35.0, 35.0, 10.0)), true, &arena, &[]);
    mgr.set_objective(bot.index(), WALL_GOAL);
    Scenario { arena, mgr, bots: vec![bot], vehicles: vec![] }
}

/// Where the bot crossed the wall line (y 15), and the arrival tick.
fn wall_run(breach_at: Option<u64>) -> (Outcome, f32, u64, NavAgentStatus) {
    let mut sc = wall_scenario(breach_at);
    let bot = sc.bots[0];
    let mut cross = None;
    let mut prev = sc.arena.body(bot).pos;
    let out = run(&mut sc, 900, 12_04, |a, _, _| {
        let p = a.body(bot).pos;
        if cross.is_none() && prev.y < 15.0 && p.y >= 15.0 {
            cross = Some(p.x);
        }
        prev = p;
        flat(p, WALL_GOAL) < 1.0
    });
    let st = status(&sc.mgr, bot);
    let Some(x) = cross else { panic!("never crossed the wall line: {:?}", sc.arena.body(bot).pos) };
    (out, x, sc.arena.tick, st)
}

#[test]
fn breach_a_wall() {
    let (closed, x_closed, t_closed, _) = wall_run(None);
    let (open, x_open, t_open, st) = wall_run(Some(10));
    // Intact: round an end of the wall (x 9-21); breached: through the rubble of segment 1 (x 12-15), sooner.
    assert!(!(9.0..=21.0).contains(&x_closed), "crossed the intact wall at x {x_closed}");
    assert!((12.0..=15.0).contains(&x_open), "did not go through the breach: x {x_open}");
    assert!(t_open + 10 < t_closed, "breach {t_open} ticks, round {t_closed}");
    assert!(st.stats.replans_world >= 1, "{st:?}");
    verify(&open, wall_scenario(Some(10)).mgr);
    verify(&closed, wall_scenario(None).mgr);
    golden(
        "breach_wall",
        &open,
        &format!(
            "cross_x={x_open:.2} arrive={t_open} round_cross_x={x_closed:.2} round_arrive={t_closed} round_hash={:016x} \
             replans_world={}",
            closed.hash, st.stats.replans_world
        ),
    );
}

// --- 5. Parachute onto an objective (the bot flies the plane and jumps) -------------------------------------------

fn plane_scenario() -> Scenario {
    let mut arena = host(valley());
    let bot = arena.soldier(TEAM, Vec3::new(60.0, 325.0, 2.0));
    let aircraft = arena.vehicle(TEAM, Vec3::new(50.0, 340.0, 2.1), plane());
    let mut mgr = manager(valley(), valley_bounds(), false, &arena, &[aircraft]);
    mgr.set_objective(bot.index(), valley_goal());
    Scenario { arena, mgr, bots: vec![bot], vehicles: vec![aircraft] }
}

#[test]
fn parachute_onto_objective() {
    let mut sc = plane_scenario();
    let bot = sc.bots[0];
    let goal = valley_goal();
    let mut first_legs = String::new();
    let mut jumped = None;
    let mut touchdown = None;
    let mut max_z = 0.0f32;
    let mut tr = (usize::MAX, 0);
    let out = run(&mut sc, 3600, 12_05, |a, m, t| {
        trace(m, a, bot, t, &mut tr);
        if first_legs.is_empty() {
            first_legs = legs(&status(m, bot));
        }
        let b = a.body(bot);
        max_z = max_z.max(b.pos.z);
        if jumped.is_none() && b.falling {
            jumped = Some((t, b.pos));
        }
        if touchdown.is_none() && jumped.is_some() && !b.falling {
            touchdown = Some((t, b.pos));
        }
        b.seat.is_none() && !b.falling && flat(b.pos, goal) < 1.5
    });
    let pos = sc.arena.body(bot).pos;
    assert!(first_legs.starts_with("foot+plane+parachute"), "{first_legs}");
    let Some((_, jump)) = jumped else { panic!("never jumped: {:?}", status(&sc.mgr, bot)) };
    let Some((_, land)) = touchdown else { panic!("never landed") };
    assert!(jump.z > 20.0, "jumped low: {jump:?}");
    // On target: down within 25 m of the objective, then walked onto it.
    assert!(flat(land, goal) < 25.0, "landed at {land:?}");
    assert!(flat(pos, goal) < 1.5, "did not arrive: {pos:?}");
    verify(&out, plane_scenario().mgr);
    golden(
        "parachute_objective",
        &out,
        &format!(
            "legs={first_legs} jump=({:.1},{:.1},{:.1}) land=({:.1},{:.1}) land_off={:.1} max_z={max_z:.1}",
            jump.x,
            jump.y,
            jump.z,
            land.x,
            land.y,
            flat(land, goal)
        ),
    );
}

// --- 6. Squads spread over the lanes --------------------------------------------------------------------------------

const T_OBJECTIVE: Vec3 = Vec3 { x: 230.0, y: 40.0, z: 0.0 };

fn squads_scenario(squads: usize, lanes: bool) -> Scenario {
    let mut arena = host(tactics());
    let mut bots = Vec::new();
    for s in 0..squads {
        for k in 0..2 {
            bots.push(arena.soldier(TEAM, Vec3::new(5.0 + 2.0 * k as f32, 34.0 + 4.0 * s as f32, 0.0)));
        }
    }
    let bounds = Aabb::new(Vec3::new(-5.0, -5.0, -5.0), Vec3::new(245.0, 85.0, 30.0));
    let mut mgr =
        manager_with(tactics(), bounds, false, &arena, &[], BridgeOptions { lanes, ..BridgeOptions::default() });
    for s in 0..squads {
        let id = mgr.create_squad(TEAM);
        for k in 0..2 {
            mgr.assign_agent_to_squad(bots[2 * s + k].index(), id);
        }
    }
    for b in &bots {
        mgr.set_objective(b.index(), T_OBJECTIVE);
    }
    Scenario { arena, mgr, bots, vehicles: vec![] }
}

fn nearest_door(y: f32) -> usize {
    (0..DOORS.len()).min_by(|&a, &b| (DOORS[a] - y).abs().total_cmp(&(DOORS[b] - y).abs())).unwrap_or(0)
}

/// A squads run: (outcome, door per bot, lane per bot, mean and pairwise route overlap between squads).
type SquadRun = (Outcome, BTreeMap<u32, usize>, BTreeMap<u32, u32>, f32, Vec<f32>);

fn squads_run(squads: usize, lanes_on: bool) -> SquadRun {
    let mut sc = squads_scenario(squads, lanes_on);
    let bots = sc.bots.clone();
    let mut door: BTreeMap<u32, usize> = BTreeMap::new();
    let mut prev: Vec<Vec3> = bots.iter().map(|&b| sc.arena.body(b).pos).collect();
    let mut lanes: BTreeMap<u32, u32> = BTreeMap::new();
    let mut tr = vec![(usize::MAX, 0); bots.len()];
    let out = run(&mut sc, 2700, 12_06, |a, m, t| {
        for (i, &b) in bots.iter().enumerate() {
            trace(m, a, b, t, &mut tr[i]);
            let p = a.body(b).pos;
            if prev[i].x < 200.0 && p.x >= 200.0 {
                door.entry(b.index()).or_insert_with(|| nearest_door(p.y));
            }
            prev[i] = p;
            if let Some((_, lane)) = status(m, b).lane {
                lanes.entry(b.index()).or_insert(lane);
            }
        }
        door.len() == bots.len()
    });
    assert_eq!(door.len(), bots.len(), "not everyone got through: {door:?}");
    // Route overlap between squads, on the first member's trail (sampled every 10 ticks), within 6 m.
    let trail = |s: usize| sc.arena.body(bots[2 * s]).trail.clone();
    let mut overlaps = Vec::new();
    for a in 0..squads {
        for b in a + 1..squads {
            overlaps.push(route_overlap(&trail(a), &trail(b), 6.0, 2.0));
        }
    }
    let mean = overlaps.iter().sum::<f32>() / overlaps.len() as f32;
    (out, door, lanes, mean, overlaps)
}

#[test]
fn squads_spread_over_lanes() {
    let squads = 3;
    let (out, door, lanes, mean, overlaps) = squads_run(squads, true);
    // Without lane answers (crowding and jitter only), for comparison.
    let (base, base_door, _, base_mean, _) = squads_run(squads, false);
    // Squads (pairs) spread: at least two doors and two lanes, and less overlap than without lanes.
    let doors_used: std::collections::BTreeSet<usize> = door.values().copied().collect();
    let lanes_used: std::collections::BTreeSet<u32> = lanes.values().copied().collect();
    let base_doors: std::collections::BTreeSet<usize> = base_door.values().copied().collect();
    assert!(doors_used.len() >= 2, "every squad took one door: {door:?}");
    assert!(lanes_used.len() >= 2, "one lane for all: {lanes:?}");
    assert!(mean < 0.5 && mean < base_mean, "squad routes overlap {overlaps:?} (without lanes {base_mean})");
    verify(&out, squads_scenario(squads, true).mgr);
    let squad_doors: Vec<String> =
        (0..squads).map(|s| door.get(&(2 * s as u32)).map_or("-".to_string(), |d| d.to_string())).collect();
    golden(
        "squads_lanes",
        &out,
        &format!(
            "doors={} squad_doors={} lanes={} overlap_mean={mean:.3} overlaps={} no_lanes_doors={} no_lanes_overlap_mean={base_mean:.3} no_lanes_ticks={} no_lanes_hash={:016x}",
            doors_used.len(),
            squad_doors.join(","),
            lanes_used.len(),
            overlaps.iter().map(|o| format!("{o:.3}")).collect::<Vec<_>>().join(","),
            base_doors.len(),
            base.ticks,
            base.hash
        ),
    );
}

// --- 7. A sniper reaches, reserves and holds a perch ----------------------------------------------------------------

fn sniper_scenario(hit_at: Option<u64>) -> Scenario {
    let mut arena = host(tactics());
    let a = arena.soldier(TEAM, Vec3::new(5.0, 40.0, 0.0));
    let b = arena.soldier(TEAM, Vec3::new(7.0, 42.0, 0.0));
    if let Some(t) = hit_at {
        arena.schedule(
            t,
            WorldEvent::DamageTaken {
                victim: a,
                attacker: None,
                amount: 10.0,
                impact_pos: Vec3::new(20.0, 67.0, 10.2),
            },
        );
    }
    let mut mgr =
        manager(tactics(), Aabb::new(Vec3::new(-5.0, -5.0, -5.0), Vec3::new(245.0, 85.0, 30.0)), false, &arena, &[]);
    for e in [a, b] {
        mgr.set_objective(e.index(), T_OBJECTIVE);
        mgr.set_perch_role(e.index(), PerchRole::Sniper);
    }
    Scenario { arena, mgr, bots: vec![a, b], vehicles: vec![] }
}

#[test]
fn sniper_reaches_reserves_and_holds_a_perch() {
    const HIT: u64 = 1500;
    let mut sc = sniper_scenario(Some(HIT));
    let (a, b) = (sc.bots[0], sc.bots[1]);
    let mut held_at: [Option<(u64, u32, Vec3)>; 2] = [None, None];
    let mut held_ticks = [0u64; 2];
    let mut after_hit: Option<(u64, u32)> = None;
    let mut tr = [(usize::MAX, 0); 2];
    let out = run(&mut sc, 2400, 12_07, |arena, m, t| {
        trace(m, arena, a, t, &mut tr[0]);
        trace(m, arena, b, t, &mut tr[1]);
        for (i, &e) in [a, b].iter().enumerate() {
            let st = status(m, e);
            if st.perch_holding {
                held_ticks[i] += 1;
                if held_at[i].is_none()
                    && let Some(p) = st.perch
                {
                    held_at[i] = Some((t, p.id, arena.body(e).pos));
                }
            }
        }
        let st = status(m, a);
        if t > HIT && after_hit.is_none() && st.perch_holding && st.perch_relocations > 0 {
            after_hit = st.perch.map(|p| (t, p.id));
        }
        after_hit.is_some()
    });
    let (Some((ta, pa, posa)), Some((tb, pb, _))) = (held_at[0], held_at[1]) else {
        panic!("a sniper never held a perch: {held_at:?} {:?} {:?}", status(&sc.mgr, a), status(&sc.mgr, b))
    };
    // One sniper per perch; the first holds the tower (10 m up, by the ladder).
    assert_ne!(pa, pb, "two snipers on one perch");
    assert!(posa.z > 9.0 || sc.arena.body(b).trail.iter().any(|p| p.z > 9.0), "nobody climbed the tower");
    assert!(ta < HIT && tb < HIT, "too slow: {ta} {tb}");
    let st = status(&sc.mgr, a);
    assert_eq!(st.perch_last_reason, Some(RelocateReason::Compromised), "{st:?}");
    let Some((t_new, p_new)) = after_hit else { panic!("did not relocate after the hit: {st:?}") };
    assert!(p_new != pa && p_new != pb, "relocated onto a held or compromised perch");
    verify(&out, sniper_scenario(Some(HIT)).mgr);
    golden(
        "sniper_perch",
        &out,
        &format!(
            "a=perch{pa}@{ta} b=perch{pb}@{tb} a_z={:.1} held={},{} relocated=perch{p_new}@{t_new}",
            posa.z, held_ticks[0], held_ticks[1]
        ),
    );
}

/// Round BOT-15: nemesis's pilots read the air floor (the highest solid under a point) from the bake's air fields;
/// it follows the valley's ground and rises over the ridge.
#[test]
fn air_floor_follows_the_ground_and_the_ridge() {
    use nemesis_nav::NavWorld;
    let nav = CausewayNav::new(valley(), BridgeOptions::default()).expect("bridge");
    let open = nav.air_floor(100.0, 150.0).expect("a floor over the valley");
    let g = acorpus::ground(100.0, 150.0);
    assert!((open - g).abs() < 3.0, "floor {open} vs ground {g}");
    let ridge = nav.air_floor(320.0, 120.0).expect("a floor over the ridge");
    assert!(ridge > open + 5.0, "ridge {ridge} vs valley {open}");
}

// --- Round BOT-44: dynamic cover under fire, dropped when its wall breaks ---------------------------------------

/// The enemy in the open field north of the destructible wall (x 150-156, y 30, 2 m: full cover).
const COVER_ENEMY: Vec3 = Vec3 { x: 153.0, y: 62.0, z: 0.0 };

fn cover_scenario(breach_at: Option<u64>) -> Scenario {
    let mut arena = host(tactics());
    let a = arena.soldier(TEAM, Vec3::new(146.0, 42.0, 0.0));
    let b = arena.soldier(TEAM, Vec3::new(160.0, 42.0, 0.0));
    let enemy = arena.dummy(FactionId(2), COVER_ENEMY);
    for (k, t) in [20u64, 35, 50].into_iter().enumerate() {
        for v in [a, b] {
            arena.schedule(
                t + k as u64,
                WorldEvent::DamageTaken { victim: v, attacker: Some(enemy), amount: 22.0, impact_pos: COVER_ENEMY },
            );
        }
    }
    // The enemy keeps firing at them (light hits) until the wall comes down.
    for t in (80..breach_at.unwrap_or(600)).step_by(30) {
        for v in [a, b] {
            arena.schedule(
                t,
                WorldEvent::DamageTaken { victim: v, attacker: Some(enemy), amount: 1.0, impact_pos: COVER_ENEMY },
            );
        }
    }
    if let Some(t) = breach_at {
        arena.schedule(t, NavEvent::PartState { object: tcorpus::WALL_OBJECT, part: 0, state: 1 }.to_world_event());
    }
    let mut mgr =
        manager(tactics(), Aabb::new(Vec3::new(-5.0, -5.0, -5.0), Vec3::new(245.0, 85.0, 30.0)), true, &arena, &[]);
    for e in [a, b] {
        mgr.set_objective(e.index(), T_OBJECTIVE);
    }
    Scenario { arena, mgr, bots: vec![a, b], vehicles: vec![] }
}

/// Two hurt bots under fire in the open take the wall's baked cover (different spots), hide behind it out of the
/// enemy's sight; when the wall breaks, the spot is dropped as destroyed.
#[test]
fn hurt_bots_take_cover_and_drop_it_when_the_wall_breaks() {
    use nemesis_ai::{CoverPhase, CoverSource};
    use nemesis_nav::NavWorld;
    const BREACH: u64 = 600;
    let mut sc = cover_scenario(Some(BREACH));
    let bots = sc.bots.clone();
    let probe = CausewayNav::new(tactics(), BridgeOptions::default()).expect("bridge");
    let eye = COVER_ENEMY + Vec3::new(0.0, 0.0, 1.6);
    let mut arrived: [Option<(u64, Vec3)>; 2] = [None, None];
    let mut hidden_unseen = [0u32; 2];
    let mut hidden_ticks = [0u32; 2];
    let mut dropped_at = None;
    let out = run(&mut sc, 900, 44_01, |arena, m, t| {
        for (i, &e) in bots.iter().enumerate() {
            let Some(c) = m.cover_status(agent(e)) else { continue };
            if c.phase.in_cover() && arrived[i].is_none() {
                arrived[i] = c.spot.map(|s| (t, s.pos));
                if let Some(s) = c.spot {
                    assert_eq!(s.source, CoverSource::Baked, "{s:?}");
                    assert!(s.full && s.destructible, "{s:?}");
                }
            }
            if c.phase == CoverPhase::Hidden && t < BREACH {
                hidden_ticks[i] += 1;
                let p = arena.body(e).pos + Vec3::new(0.0, 0.0, 1.6);
                if probe.visible(eye, p) == Some(false) {
                    hidden_unseen[i] += 1;
                }
            }
            if t >= BREACH && c.stats.dropped_destroyed > 0 && dropped_at.is_none() {
                dropped_at = Some(t);
            }
        }
        dropped_at.is_some()
    });
    let events = sc.mgr.take_cover_events();
    let (Some((ta, pa)), Some((tb, pb))) = (arrived[0], arrived[1]) else {
        panic!(
            "a bot never reached cover: {arrived:?} {:?} {:?} events {events:?}",
            sc.mgr.cover_status(agent(bots[0])),
            sc.mgr.cover_status(agent(bots[1]))
        )
    };
    assert!(ta < BREACH && tb < BREACH, "too slow: {ta} {tb}");
    assert!(flat(pa, pb) >= 2.0, "stacked on one spot: {pa:?} {pb:?}");
    for i in 0..2 {
        assert!(hidden_ticks[i] > 30, "bot {i} hidden {} ticks", hidden_ticks[i]);
        assert!(
            hidden_unseen[i] * 10 >= hidden_ticks[i] * 9,
            "bot {i} seen while hidden: {hidden_unseen:?} / {hidden_ticks:?}"
        );
    }
    let Some(td) = dropped_at else { panic!("cover kept after the breach") };
    assert!(td <= BREACH + 30, "dropped at {td}");
    verify(&out, cover_scenario(Some(BREACH)).mgr);
}
