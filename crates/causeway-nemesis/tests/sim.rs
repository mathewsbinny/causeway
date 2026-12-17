//! Round SIM-2: the public simulation host (`causeway_nemesis::sim`). Falls and parachutes on a synthetic bake, a
//! level opened from its bytes (classes, seeds, stale check) and the level as nemesis-sim's `Terrain`; then, with
//! `CAUSEWAY_LEVELS` naming a folder of real bakes (`<level>/<level>.cwnav` + `.cwscene`, never committed), a smoke
//! on each: terrain at the spawns, every spawn high in the air dropped on a parachute, four bots walking towards the
//! nearest objective. One `cw-sim-level {...}` line per level gives the figures.

use std::path::PathBuf;
use std::sync::{Arc, OnceLock};

use causeway_build::{BakeOptions, bake, tcorpus};
use causeway_nemesis::sim::{Arena, ChuteTuning, FallModel, LevelError, RealLevel, find_levels, stale_bake};
use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3, WorldEvent, WorldSeed, WorldStepOutput,
};
use nemesis_sim::{SimArena, Terrain};

const TEAM: FactionId = FactionId(1);

fn tactics_scene() -> &'static [u8] {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    S.get_or_init(|| tcorpus::tactics().to_bytes())
}

fn tactics() -> &'static [u8] {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    NAV.get_or_init(|| bake(tactics_scene(), BakeOptions::default()).expect("bake").0)
}

fn level() -> RealLevel {
    RealLevel::from_bytes("t_tactics", tactics(), tactics_scene()).expect("level")
}

/// No bot commands this tick (the host alone).
fn idle(t: u64) -> WorldStepOutput {
    WorldStepOutput { tick: Tick(t), commands: Vec::new(), query_requests: Vec::new(), state_hash: 0 }
}

/// The BFBC2 host's fall watch (battlefield-opfor `opfor-bots/src/fall_watch.rs`): the parachute is asked for once
/// the soldier has sunk faster than 9 m/s for 0.3 s.
#[derive(Default)]
struct FallWatch {
    since: Option<u64>,
}

impl FallWatch {
    fn step(&mut self, a: &Arena, e: EntityId, tick: u64) -> bool {
        if -a.body(e).vel.z >= 9.0 {
            let s = *self.since.get_or_insert(tick);
            (tick - s) as f32 * a.dt >= 0.3
        } else {
            self.since = None;
            false
        }
    }
}

/// Steps the host alone (no bots: empty outputs) until `e` lands or `ticks` pass; the watch may deploy the canopy.
/// Returns the landing tick.
fn drop_until_landed(a: &mut Arena, e: EntityId, ticks: u64, watch: bool) -> Option<u64> {
    let mut w = FallWatch::default();
    for t in 1..=ticks {
        let _ = a.input(Tick(t));
        if watch && a.body(e).falling && w.step(a, e, t) {
            a.deploy_chute(e);
        }
        a.apply(&idle(t));
        if !a.body(e).falling {
            return Some(t);
        }
    }
    None
}

#[test]
fn kinematic_fall_keeps_cw12s_speeds() {
    let mut a = level().arena().expect("arena");
    let e = a.soldier_in_air(TEAM, Vec3::new(40.0, 40.0, 105.0));
    let landed = drop_until_landed(&mut a, e, 600, false).expect("landed");
    // 105 m at 20 m/s: 5.25 s = 158 ticks; no damage in CW12's model.
    assert!((155..=160).contains(&landed), "{landed}");
    let b = a.body(e);
    assert!(b.alive && b.health == 100.0);
    assert!((b.landing_sink_mps - 20.0).abs() < 1e-3);
    assert_eq!((a.landings, a.fall_deaths, a.chute_deploys), (1, 0, 0));
}

#[test]
fn ballistic_drop_without_a_parachute_kills() {
    let mut a = level().arena().expect("arena").with_falls(FallModel::Ballistic(ChuteTuning::default()));
    let e = a.soldier_in_air(TEAM, Vec3::new(40.0, 40.0, 105.0));
    let landed = drop_until_landed(&mut a, e, 600, false).expect("landed");
    // Free fall from rest: sqrt(2 * 105 / 9.81) = 4.63 s = 139 ticks, at 45 m/s (under the 55 m/s terminal).
    assert!((136..=142).contains(&landed), "{landed}");
    let b = a.body(e);
    assert!(!b.alive && b.health == 0.0, "{b:?}");
    assert!((b.landing_sink_mps - 45.4).abs() < 1.0, "{}", b.landing_sink_mps);
    assert_eq!((a.landings, a.fall_deaths), (1, 1));
    // The death reaches nemesis: the damage on the next input, then no ALIVE flag.
    let input = a.input(Tick(landed + 1));
    assert!(
        input
            .events
            .iter()
            .any(|ev| matches!(ev, WorldEvent::DamageTaken { victim, attacker: None, .. } if *victim == e))
    );
    let u = input.updates.iter().find(|u| u.entity_id == e).expect("update");
    assert_eq!(u.flags.0 & nemesis_proto::EntityStateFlags::ALIVE.0, 0);
}

#[test]
fn ballistic_drop_with_the_hosts_fall_watch_lands_alive() {
    let t = ChuteTuning::default();
    let mut a = level().arena().expect("arena").with_falls(FallModel::Ballistic(t));
    let e = a.soldier_in_air(TEAM, Vec3::new(40.0, 40.0, 105.0));
    let mut deployed_at = None;
    let mut w = FallWatch::default();
    let mut landed = None;
    let mut max_sink = 0.0f32;
    for tick in 1..=1200 {
        let _ = a.input(Tick(tick));
        if a.body(e).falling && w.step(&a, e, tick) {
            a.deploy_chute(e);
            deployed_at.get_or_insert(tick);
        }
        a.apply(&idle(tick));
        max_sink = max_sink.max(-a.body(e).vel.z);
        assert!(a.body(e).airborne() || a.body(e).landed_tick.is_some());
        if !a.body(e).falling {
            landed = Some(tick);
            break;
        }
    }
    let (deployed_at, landed) = (deployed_at.expect("asked"), landed.expect("landed"));
    // 9 m/s after 0.92 s, asked 0.3 s later; the canopy slows the sink from ~12 m/s to 5 m/s over 1.5 s.
    assert!((36..=39).contains(&deployed_at), "{deployed_at}");
    assert!(max_sink < 13.0, "{max_sink}");
    let b = a.body(e);
    assert!(b.alive && b.health == 100.0, "{b:?}");
    assert!((b.landing_sink_mps - t.sink_mps).abs() < 1e-3);
    // ~8 m in free fall, ~13 m while opening, the rest at 5 m/s: about 18 s in the air.
    assert!((520..=600).contains(&landed), "{landed}");
    assert_eq!((a.landings, a.fall_deaths, a.chute_deploys), (1, 0, 1));
}

#[test]
fn landing_damage_grows_between_safe_and_lethal() {
    let t = ChuteTuning::default();
    assert_eq!(t.landing_damage(5.0), 0.0);
    assert_eq!(t.landing_damage(t.safe_landing_mps), 0.0);
    assert!((t.landing_damage(13.5) - 0.5).abs() < 1e-6);
    assert_eq!(t.landing_damage(t.lethal_landing_mps), 1.0);
}

#[test]
fn a_level_from_its_bytes() {
    let l = level();
    assert_eq!(l.classes.foot.0, 0);
    assert_eq!((l.soldier_spawns.len(), l.objectives.len()), (1, 1));
    assert_eq!(l.soldier_spawns[0].team, 1);
    let s = l.soldier_spawns[0].pos;
    assert!(s.x >= l.bounds.min.x && s.x <= l.bounds.max.x && s.y >= l.bounds.min.y && s.y <= l.bounds.max.y);
    assert!(l.bridge(l.bridge_options()).is_ok());
    assert!(l.concealment(causeway_nemesis::concealment::ConcFrame::Causeway).is_ok());
    // Stale: another scene than the bake's, or a bake that fails to open.
    assert_eq!(stale_bake(tactics(), Some(tactics_scene())), None);
    let other = causeway_build::corpus::destructible_wall().to_bytes();
    assert!(stale_bake(tactics(), Some(&other)).is_some_and(|w| w.contains("scene")));
    match RealLevel::from_bytes("x", tactics(), &other) {
        Err(LevelError::Stale(_)) => {}
        r => panic!("{r:?}"),
    }
    assert!(stale_bake(b"not a bake", None).is_some());
}

#[test]
fn the_level_as_nemesis_sims_terrain() {
    let l = level();
    let t = l.terrain().expect("terrain");
    // The flat field, the top of the 6 m mound at (110, 64).
    let g0 = t.ground_z(5.0, 40.0).expect("field");
    assert!(g0.abs() < 0.5, "{g0}");
    let top = t.ground_z(110.0, 64.0).expect("mound");
    assert!((top - 6.0).abs() < 0.7, "{top}");
    assert!(t.ground_near(5.0, 40.0, 1.0).is_some_and(|z| z.abs() < 0.5));
    assert!(t.max_step_m() > 0.2 && t.max_step_m() < 1.0, "{}", t.max_step_m());
    // Lines: clear across the field, blocked by the mound and by the static wall at y = 20 (x 60..70).
    assert!(t.line_clear(Vec3::new(5.0, 40.0, 1.7), Vec3::new(50.0, 40.0, 1.7)));
    assert!(!t.line_clear(Vec3::new(80.0, 64.0, 1.0), Vec3::new(140.0, 64.0, 1.0)));
    assert!(!t.line_clear(Vec3::new(65.0, 10.0, 1.0), Vec3::new(65.0, 30.0, 1.0)));
    assert!(t.line_clear(Vec3::new(65.0, 10.0, 4.0), Vec3::new(65.0, 30.0, 4.0)));
    // The host answers the same lines.
    let a = l.arena().expect("arena");
    assert!(a.line_clear(Vec3::new(5.0, 40.0, 1.7), Vec3::new(50.0, 40.0, 1.7)));
    assert!(!a.line_clear(Vec3::new(80.0, 64.0, 1.0), Vec3::new(140.0, 64.0, 1.0)));
    // nemesis-sim's own arena on it: a soldier spawned on the mound stands on its top.
    let bounds = l.bounds;
    let mut sim = SimArena::new(bounds, 1.0 / 30.0).with_terrain(Arc::new(t));
    let e = sim.spawn_entity(TEAM, LocomotionDomain::Foot, Vec3::new(110.0, 64.0, 0.0), 100.0, true);
    let z = sim.entity(e).expect("entity").transform.position.z;
    assert!((z - top).abs() < 1e-3, "{z} {top}");
}

/// Real bakes (`CAUSEWAY_LEVELS`): see the file documentation.
#[test]
fn real_levels_smoke() {
    let Some(dir) = std::env::var_os("CAUSEWAY_LEVELS").map(PathBuf::from) else {
        eprintln!("cw-sim-level: CAUSEWAY_LEVELS not set; skipped");
        return;
    };
    let paths = find_levels(&dir);
    assert!(!paths.is_empty(), "no .cwnav under {}", dir.display());
    let mut opened = 0;
    for p in paths {
        let l = match RealLevel::open(&p) {
            Ok(l) => l,
            Err(LevelError::Stale(why)) => {
                eprintln!(
                    "cw-sim-level {{\"level\":\"{}\",\"stale\":\"{why}\"}}",
                    p.display().to_string().replace('\\', "/")
                );
                continue;
            }
            Err(e) => panic!("{}: {e}", p.display()),
        };
        opened += 1;
        smoke(&l);
    }
    assert!(opened > 0, "every bake under {} is stale", dir.display());
}

fn smoke(l: &RealLevel) {
    let clock = std::time::Instant::now();
    let terrain = l.terrain().expect("terrain");
    let mut on_ground = 0;
    let mut high: Vec<(Vec3, f32)> = Vec::new();
    for s in &l.soldier_spawns {
        match terrain.ground_near(s.pos.x, s.pos.y, s.pos.z) {
            Some(z) if (s.pos.z - z).abs() <= 3.0 => on_ground += 1,
            _ => {
                if let Some(g) = terrain.ground_z(s.pos.x, s.pos.y).filter(|&g| s.pos.z - g > 30.0) {
                    high.push((s.pos, s.pos.z - g));
                }
            }
        }
    }
    // Every high spawn dropped with the host's fall watch (the T7 MP_012GR attackers: ~105 m up).
    let mut a = l.arena().expect("arena").with_falls(FallModel::Ballistic(ChuteTuning::default()));
    let drops: Vec<EntityId> = high.iter().map(|&(p, _)| a.soldier_in_air(TEAM, p)).collect();
    let mut watches: Vec<FallWatch> = drops.iter().map(|_| FallWatch::default()).collect();
    let mut last_landing = 0;
    for t in 1..=3600 {
        let _ = a.input(Tick(t));
        for (e, w) in drops.iter().zip(watches.iter_mut()) {
            if a.body(*e).falling && w.step(&a, *e, t) {
                a.deploy_chute(*e);
            }
        }
        a.apply(&idle(t));
        if drops.iter().all(|e| !a.body(*e).falling) {
            last_landing = t;
            break;
        }
    }
    let landed_alive = drops.iter().filter(|e| !a.body(**e).falling && a.body(**e).alive).count();
    assert_eq!(landed_alive, drops.len(), "{}: drops that did not land alive", l.name);
    // Four bots from ground spawns towards the objective nearest them, 30 s.
    let mut walk = l.arena().expect("arena");
    let starts: Vec<Vec3> = l
        .soldier_spawns
        .iter()
        .filter(|s| terrain.ground_near(s.pos.x, s.pos.y, s.pos.z).is_some_and(|z| (s.pos.z - z).abs() <= 3.0))
        .take(4)
        .map(|s| s.pos)
        .collect();
    // The objective nearest the first start (a far one may be across water: a foot plan has no way there).
    let goal = starts.first().and_then(|s| {
        l.objectives.iter().map(|o| o.pos).min_by(|a, b| (*a - *s).length().total_cmp(&(*b - *s).length()))
    });
    let bots: Vec<EntityId> = starts.iter().map(|&p| walk.soldier(TEAM, p)).collect();
    let mut mgr = TacticalAgentManager::new(l.bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
    mgr.set_nav_world(Box::new(l.bridge(l.bridge_options()).expect("bridge")));
    if let Some(g) = goal {
        for b in &bots {
            mgr.set_objective(b.index(), g);
        }
    }
    let before: Vec<f32> = bots.iter().map(|b| goal.map_or(0.0, |g| (walk.body(*b).pos - g).length())).collect();
    let mut rt = NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(2), ..RuntimeConfig::default() });
    for t in 1..=900 {
        let input = walk.input(Tick(t));
        let out = rt.step(&input, &mut mgr);
        walk.apply(&out);
    }
    let after: Vec<f32> = bots.iter().map(|b| goal.map_or(0.0, |g| (walk.body(*b).pos - g).length())).collect();
    let closer: f32 = before.iter().zip(&after).map(|(b, a)| b - a).sum();
    let mut plans = 0;
    let mut fails: Vec<String> = Vec::new();
    for b in &bots {
        if let Some(st) = mgr.nav_status(AgentId::new(b.index(), 0)) {
            plans += st.stats.plans;
            if let Some(e) = st.stats.last_failure {
                fails.push(format!("\"{e:?}\""));
            }
        }
    }
    assert!(bots.iter().all(|b| {
        let p = walk.body(*b).pos;
        p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
    }));
    let high_m: Vec<String> = high.iter().map(|(_, h)| format!("{h:.0}")).collect();
    eprintln!(
        "cw-sim-level {{\"level\":\"{}\",\"spawns\":{},\"spawns_on_ground\":{on_ground},\"spawns_high\":{},\"high_m\":[{}],\
         \"drops_landed_alive\":{landed_alive},\"last_landing_s\":{:.1},\"objectives\":{},\"sites\":{},\"bots\":{},\
         \"walked_closer_m\":{closer:.0},\"plans\":{plans},\"plan_failures\":[{}],\"conc\":{},\"secs\":{:.1}}}",
        l.name,
        l.soldier_spawns.len(),
        high.len(),
        high_m.join(","),
        last_landing as f32 * a.dt,
        l.objectives.len(),
        l.sites.len(),
        bots.len(),
        fails.join(","),
        terrain.concealment().is_some(),
        clock.elapsed().as_secs_f64()
    );
}
