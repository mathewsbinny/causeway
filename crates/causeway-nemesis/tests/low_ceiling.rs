//! Round BOT-PERF-2: a ceiling too low to stand under. The bridge names the posture a place needs
//! (`NavWorld::posture_at`: crouch on a crouch-only polygon) and, on the simulation host with ceilings (a soldier who
//! does not crouch stops at the ceiling's edge, as in the game), a bot walks through a crouch-high passage crouched.
//! MP_012GR's way from the east to M-COM 106 is such a passage; standing, the attackers stopped at its mouth.

use std::sync::OnceLock;

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::PieceKind;
use causeway_nemesis::sim::RealLevel;
use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{NavPosture, NavWorld};
use nemesis_proto::{FactionId, LocomotionDomain, Tick, Vec3, WorldSeed};

/// A 40 m x 10 m field crossed at x 15..20 by a slab 1.4 m up (room to crouch, not to stand) from edge to edge.
fn scene() -> &'static [u8] {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    S.get_or_init(|| {
        let mut b = SceneBuilder::new("low_ceiling");
        b.add_heightfield([0.0, 0.0], 41, 11, 1.0, |_, _| 0.0);
        b.add_box([15.0, -2.0, 1.4], [20.0, 12.0, 1.6], PieceKind::Static);
        b.scene.to_bytes()
    })
}

fn level() -> RealLevel {
    static NAV: OnceLock<Vec<u8>> = OnceLock::new();
    let nav = NAV.get_or_init(|| bake(scene(), BakeOptions::default()).expect("bake").0);
    RealLevel::from_bytes("low_ceiling", nav, scene()).expect("level")
}

#[test]
fn the_bridge_names_the_posture_under_a_low_ceiling() {
    let l = level();
    let nav = l.bridge(l.bridge_options()).expect("bridge");
    let at = |x: f32| nav.posture_at(Vec3::new(x, 5.0, 0.0), LocomotionDomain::Foot);
    assert_eq!(at(5.0), NavPosture::Stand);
    assert_eq!(at(17.5), NavPosture::Crouch);
    assert_eq!(at(30.0), NavPosture::Stand);
}

/// One bot from x = 3 to x = 35 through the passage on the host with ceilings: (its x after 30 s, steps a ceiling
/// stopped).
fn cross() -> (f32, u32) {
    let l = level();
    let mut a = l.arena().expect("arena").with_ceilings();
    let bot = a.soldier(FactionId(1), Vec3::new(3.0, 5.0, 0.0));
    let mut mgr = TacticalAgentManager::new(l.bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
    mgr.set_nav_world(Box::new(l.bridge(l.bridge_options()).expect("bridge")));
    mgr.set_objective(bot.index(), Vec3::new(35.0, 5.0, 0.0));
    let mut rt = NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(26), ..RuntimeConfig::default() });
    for t in 1..=(30.0 / a.dt) as u64 {
        let input = a.input(Tick(t));
        let out = rt.step(&input, &mut mgr);
        a.apply(&out);
    }
    (a.body(bot).pos.x, a.ceiling_stops)
}

#[test]
fn a_bot_crouches_through_a_crouch_high_passage() {
    let (x, stops) = cross();
    assert!(x > 30.0, "the bot got to x {x} ({stops} steps stopped at the ceiling)");
    assert!(stops <= 3, "{stops} steps stopped at the ceiling");
}
