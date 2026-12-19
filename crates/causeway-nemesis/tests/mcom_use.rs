//! Round BOT-PERF-2: an attacker walks up to an M-COM on a real bake and holds the use input there. With
//! `CW_MCOM_NAV` naming a `.cwnav` (its `.cwscene` beside it; never committed) and `CW_MCOM` the M-COM as
//! `x,y,z` (bake frame), one bot from each of `CW_MCOM_STARTS` (`x,y,z;x,y,z;...`) is sent there with the M-COM's
//! forward axis along each of +x, +y, -x, -y (DICE's `UseWithinRadius` 2 m, `UseWithinAngle` 120 degrees, as the
//! BFBC2 host reads them). One `cw-mcom {...}` line per run: whether the bot started a use and where it ended up;
//! every run must start one. MP_012GR's M-COM 106 (`-42.5,180.5,18.1`, its axis along -x into the room, a thin
//! wall behind it) failed with the axis along -x before nemesis's stand point check: the walk to the spot behind
//! it ended 2.2 m off, past the wall.

use causeway_nemesis::sim::RealLevel;
use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask, UseKind, UsePoint};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{AgentId, FactionId, Tick, Vec3, WorldSeed, ZoneId};

fn v3(s: &str) -> Vec3 {
    let f: Vec<f32> = s.split(',').map(|x| x.trim().parse().expect("number")).collect();
    Vec3::new(f[0], f[1], f[2])
}

#[test]
fn an_attacker_reaches_the_mcom_and_holds_the_input() {
    let (Some(nav), Some(mcom)) = (std::env::var_os("CW_MCOM_NAV"), std::env::var("CW_MCOM").ok()) else {
        eprintln!("cw-mcom: CW_MCOM_NAV / CW_MCOM not set; skipped");
        return;
    };
    let l = RealLevel::open(std::path::Path::new(&nav)).expect("level");
    let mcom = v3(&mcom);
    let starts: Vec<Vec3> =
        std::env::var("CW_MCOM_STARTS").unwrap_or_default().split(';').filter(|s| !s.is_empty()).map(v3).collect();
    let secs: f32 = std::env::var("CW_MCOM_SECS").ok().and_then(|s| s.parse().ok()).unwrap_or(60.0);
    // round NM-AAA-5: a run with no start proves nothing (the check below would hold vacuously)
    assert!(!starts.is_empty(), "CW_MCOM_STARTS names no start (x,y,z;x,y,z;...)");
    assert!(secs > 0.0, "CW_MCOM_SECS {secs}: no ticks to run");
    let mut unused = Vec::new();
    for &start in &starts {
        for facing in
            [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, -1.0, 0.0)]
        {
            let mut a = l.arena().expect("arena");
            // low ceilings stop a soldier who does not crouch under them (CW_CEILINGS=0: off)
            if std::env::var("CW_CEILINGS").as_deref() != Ok("0") {
                a = a.with_ceilings();
            }
            let bot = a.soldier(FactionId(1), start);
            let mut mgr =
                TacticalAgentManager::new(l.bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
            mgr.set_nav_world(Box::new(l.bridge(l.bridge_options()).expect("bridge")));
            mgr.set_objective(bot.index(), mcom);
            let mut p = UsePoint::new(ZoneId(106), mcom, FactionId(1), UseKind::Arm, 2.0);
            p.radius_m = Some(2.0);
            p.angle_deg = Some(120.0);
            p.facing = Some(facing);
            mgr.set_use_points(&[p]);
            let mut rt = NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(3), ..RuntimeConfig::default() });
            let ticks = (secs / a.dt) as u64;
            let mut first_use = None;
            for t in 1..=ticks {
                let input = a.input(Tick(t));
                let out = rt.step(&input, &mut mgr);
                a.apply(&out);
                if first_use.is_none() && mgr.use_board().stats.uses_started > 0 {
                    first_use = Some(t as f32 * a.dt);
                }
            }
            let end = a.body(bot).pos;
            let flat = Vec3::new(end.x - mcom.x, end.y - mcom.y, 0.0).length();
            let s = mgr.use_board().stats;
            let nav = mgr.nav_status(AgentId::new(bot.index(), 0));
            let (plans, failures, last) =
                nav.as_ref().map_or((0, 0, None), |n| (n.stats.plans, n.stats.failures, n.stats.last_failure));
            let goal = nav.as_ref().and_then(|n| n.goal);
            eprintln!(
                "cw-mcom {{\"start\":[{:.1},{:.1}],\"facing\":[{},{}],\"uses_started\":{},\"claims\":{},\"timeouts\":{},\
                 \"first_use_s\":{},\"end\":[{:.2},{:.2},{:.2}],\"end_flat_m\":{flat:.2},\"plans\":{plans},\"failures\":{failures},\"last_failure\":\"{last:?}\",\"goal\":\"{goal:?}\",\"ceiling_stops\":{}}}",
                start.x,
                start.y,
                facing.x,
                facing.y,
                s.uses_started,
                s.claims,
                s.timeouts,
                first_use.map_or("null".to_string(), |t| format!("{t:.1}")),
                end.x,
                end.y,
                end.z,
                a.ceiling_stops
            );
            if s.uses_started == 0 {
                unused.push((start, facing, flat));
            }
        }
    }
    assert!(unused.is_empty(), "runs that never started a use (start, facing, end flat m): {unused:?}");
}
