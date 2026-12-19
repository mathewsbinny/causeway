//! Round BOT-PERF-2: the share of bots holding a plan to their goal over a Rush stage on a real bake (off unless
//! `CW_RUSH_NAV` names a `.cwnav`, its `.cwscene` beside it; never committed). `CW_RUSH_MCOMS` lists the stage's
//! M-COMs as `x,y,z,fx,fy;...` (bake frame; `fx,fy` the forward axis, `0,0` unknown), `CW_RUSH_BOTS` the bots per
//! team (16), `CW_RUSH_SECS` the run (480). Attackers (team 1) are sent to the M-COMs and arm them; defenders (team
//! 2) to the M-COMs too. The kinematic host has no damage: nobody dies, so what is measured is planning alone. One
//! `cw-rush-sample {...}` line every 10 s (bots with a goal, with a plan, failures by kind, the goals without a
//! plan) and a `cw-rush {...}` summary; the run fails when under 95% of the bots with a goal hold a plan. The level is
//! EA data and never committed, so without `CW_RUSH_NAV` this skips (CI covers the pieces in `low_ceiling.rs`).

use std::collections::BTreeMap;

use causeway_nemesis::sim::RealLevel;
use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask, UseKind, UsePoint};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{AgentId, FactionId, Tick, Vec3, WorldSeed, ZoneId};

fn nums(s: &str) -> Vec<f32> {
    s.split(',').map(|x| x.trim().parse().expect("number")).collect()
}

#[test]
fn planned_share_over_a_rush_stage() {
    let (Some(nav), Ok(mcoms)) = (std::env::var_os("CW_RUSH_NAV"), std::env::var("CW_RUSH_MCOMS")) else {
        eprintln!("cw-rush: CW_RUSH_NAV / CW_RUSH_MCOMS not set; skipped");
        return;
    };
    let l = RealLevel::open(std::path::Path::new(&nav)).expect("level");
    let per_team: usize = std::env::var("CW_RUSH_BOTS").ok().and_then(|s| s.parse().ok()).unwrap_or(16);
    let secs: f32 = std::env::var("CW_RUSH_SECS").ok().and_then(|s| s.parse().ok()).unwrap_or(480.0);
    let points: Vec<UsePoint> = mcoms
        .split(';')
        .filter(|s| !s.is_empty())
        .enumerate()
        .map(|(k, s)| {
            let v = nums(s);
            let mut p =
                UsePoint::new(ZoneId(100 + k as u32), Vec3::new(v[0], v[1], v[2]), FactionId(1), UseKind::Arm, 2.0);
            p.radius_m = Some(2.0);
            p.angle_deg = Some(120.0);
            if v[3] != 0.0 || v[4] != 0.0 {
                p.facing = Some(Vec3::new(v[3], v[4], 0.0));
            }
            p
        })
        .collect();
    let terrain = l.terrain().expect("terrain");
    let mut a = l.arena().expect("arena");
    // low ceilings stop a soldier who does not crouch under them (CW_CEILINGS=0: off)
    if std::env::var("CW_CEILINGS").as_deref() != Ok("0") {
        a = a.with_ceilings();
    }
    let mut mgr = TacticalAgentManager::new(l.bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
    mgr.set_nav_world(Box::new(l.bridge(l.bridge_options()).expect("bridge")));
    mgr.set_use_points(&points);
    let mut bots = Vec::new();
    for team in [1u8, 2] {
        // the team's spawns on the ground nearest the M-COMs
        let n = points.len() as f32;
        let centre = Vec3::new(
            points.iter().map(|p| p.position.x).sum::<f32>() / n,
            points.iter().map(|p| p.position.y).sum::<f32>() / n,
            points.iter().map(|p| p.position.z).sum::<f32>() / n,
        );
        let mut spawns: Vec<Vec3> = l
            .soldier_spawns
            .iter()
            .filter(|s| s.team == team)
            .filter(|s| terrain.ground_near(s.pos.x, s.pos.y, s.pos.z).is_some_and(|z| (s.pos.z - z).abs() <= 3.0))
            .map(|s| s.pos)
            .collect();
        spawns.sort_by(|x, y| (*x - centre).length().total_cmp(&(*y - centre).length()));
        for k in 0..per_team {
            let Some(&p) = spawns.get(k % spawns.len().max(1)) else { break };
            let dx = (k / spawns.len().max(1)) as f32 * 1.5;
            let e = a.soldier(FactionId(u16::from(team)), Vec3::new(p.x + dx, p.y, p.z));
            let goal = points[k % points.len()].position;
            mgr.set_objective(e.index(), goal);
            bots.push(e);
        }
    }
    let mut rt = NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(4), ..RuntimeConfig::default() });
    let ticks = (secs / a.dt) as u64;
    let trace: Option<usize> = std::env::var("CW_RUSH_TRACE").ok().and_then(|s| s.parse().ok());
    let every = (10.0 / a.dt) as u64;
    let (mut samples, mut planned_total) = (0u32, 0u32);
    let mut prev_fail: BTreeMap<u32, u32> = BTreeMap::new();
    for t in 1..=ticks {
        let input = a.input(Tick(t));
        let out = rt.step(&input, &mut mgr);
        a.apply(&out);
        // CW_RUSH_TRACE=<k>: the claimant of the k-th point every second (its plan's leg and points, bodies near it)
        if let Some(k) = trace
            && t % (1.0 / a.dt).round() as u64 == 0
            && let Some(p) = points.get(k)
            && let Some((who, _, using)) = mgr.use_board().claim_state(p.zone)
            && let Some(b) = bots.iter().find(|b| b.index() == who.index())
        {
            let at = a.body(*b).pos;
            let crowd = bots.iter().filter(|o| o.index() != b.index() && (a.body(**o).pos - at).length() < 1.5).count();
            let n = mgr.nav_status(who);
            let leg = n.as_ref().and_then(|n| n.current_leg.clone());
            eprintln!(
                "cw-rush-trace t={:.0} bot={} pos=[{:.2},{:.2},{:.2}] using={using} crowd={crowd} phase={:?} leg={:?} \
                 end={:?} pts={:?} stats={:?}",
                t as f32 * a.dt,
                who.index(),
                at.x,
                at.y,
                at.z,
                n.as_ref().map(|n| n.phase),
                n.as_ref().map(|n| n.leg_index),
                leg.as_ref().map(|l| [l.end.x, l.end.y, l.end.z]),
                leg.as_ref().map(|l| l.points.iter().take(6).map(|w| [w.pos.x, w.pos.y]).collect::<Vec<_>>()),
                n.as_ref().map(|n| (
                    n.stats.plans,
                    n.stats.replans_stuck,
                    n.stats.stuck_sidesteps,
                    n.stats.stuck_blocks
                )),
            );
        }
        if t % every != 0 {
            continue;
        }
        let (mut with_goal, mut planned) = (0u32, 0u32);
        let mut kinds: BTreeMap<String, u32> = BTreeMap::new();
        let mut unplanned: Vec<String> = Vec::new();
        for b in &bots {
            let Some(n) = mgr.nav_status(AgentId::new(b.index(), 0)) else { continue };
            let Some(g) = n.goal else { continue };
            with_goal += 1;
            if n.legs.is_empty() {
                let p = a.body(*b).pos;
                unplanned.push(format!(
                    "{{\"bot\":{},\"pos\":[{:.1},{:.1},{:.1}],\"goal\":[{:.1},{:.1},{:.1}],\"last\":\"{:?}\"}}",
                    b.index(),
                    p.x,
                    p.y,
                    p.z,
                    g.x,
                    g.y,
                    g.z,
                    n.stats.last_failure
                ));
            } else {
                planned += 1;
            }
            let f = n.stats.failures;
            let before = prev_fail.insert(b.index(), f).unwrap_or(0);
            if f > before {
                *kinds.entry(format!("{:?}", n.stats.last_failure)).or_default() += f - before;
            }
        }
        samples += with_goal;
        planned_total += planned;
        let u = mgr.use_board().stats;
        // each claimed point: where its claimant is, how far off, where it stands, its plan
        let claims: Vec<String> = points
            .iter()
            .filter_map(|p| {
                let (who, stand, using) = mgr.use_board().claim_state(p.zone)?;
                let at = bots.iter().find(|b| b.index() == who.index()).map(|b| a.body(*b).pos)?;
                let n = mgr.nav_status(who);
                Some(format!(
                    "{{\"zone\":{},\"bot\":{},\"pos\":[{:.1},{:.1},{:.1}],\"flat_m\":{:.2},\"stand\":{:?},\
                     \"using\":{using},\"goal\":{:?},\"legs\":{},\"last\":\"{:?}\"}}",
                    p.zone.0,
                    who.index(),
                    at.x,
                    at.y,
                    at.z,
                    ((at.x - p.position.x).powi(2) + (at.y - p.position.y).powi(2)).sqrt(),
                    stand.map(|v| [v.x, v.y, v.z]),
                    n.as_ref().and_then(|n| n.goal).map(|v| [v.x, v.y, v.z]),
                    n.as_ref().map_or(0, |n| n.legs.len()),
                    n.as_ref().and_then(|n| n.stats.last_failure),
                ))
            })
            .collect();
        eprintln!(
            "cw-rush-sample {{\"t\":{:.0},\"with_goal\":{with_goal},\"planned\":{planned},\"new_failures\":{kinds:?},\
             \"claims\":{},\"uses\":{},\"timeouts\":{},\"claimed\":[{}],\"unplanned\":[{}]}}",
            t as f32 * a.dt,
            u.claims,
            u.uses_started,
            u.timeouts,
            claims.join(","),
            unplanned.join(",")
        );
    }
    let share = if samples == 0 { 1.0 } else { planned_total as f32 / samples as f32 };
    let u = mgr.use_board().stats;
    eprintln!(
        "cw-rush {{\"bots\":{},\"samples\":{samples},\"planned_share\":{share:.3},\"uses\":{},\"ceiling_stops\":{}}}",
        bots.len(),
        u.uses_started,
        a.ceiling_stops
    );
    // the kinematic host has no deaths or destruction: every bot with a goal holds a plan (BOT-PERF-2 measured
    // 1.000 on MP_012GR); review BP4 N6: the probe asserts it
    assert!(share >= 0.95, "planned share {share:.3} on {}", l.name);
}
