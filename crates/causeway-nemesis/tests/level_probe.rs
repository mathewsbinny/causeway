//! A baked level's foot plans through the bridge, as a host asks for them (round FIX-T5-NAV): every soldier spawn to
//! every objective of the level's `.cwscene`, and any extra start points (a host log's stall positions), planned with
//! `NavWorld::plan` from a foot start. Off unless `CW_PROBE_NAV` names a `.cwnav` (its `.cwscene` beside it);
//! `CW_PROBE_POINTS` may name a text file of extra starts, one `x y z` per line in Frostbite's Y-up frame. One
//! `cw-probe {...}` line gives the figures.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_format::scene::{SceneView, SeedKind};
use causeway_format::{AgentClass, Domain};
use causeway_nemesis::sim::LevelTerrain;
use causeway_nemesis::{BridgeOptions, CausewayNav};
use causeway_runtime::{AgentClassId, World};
use nemesis_nav::{LegMode, NavAgentProfile, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError};
use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3};
use nemesis_sim::Terrain;

fn class_of(classes: &[AgentClass], d: Domain) -> Option<AgentClassId> {
    classes.iter().filter(|c| Domain::from_u8(c.domain) == Some(d)).map(|c| AgentClassId(c.id)).min()
}

fn err_name(e: PlanError) -> String {
    format!("{e:?}")
}

#[test]
fn probe_a_baked_level() {
    let Some(path) = std::env::var_os("CW_PROBE_NAV").map(PathBuf::from) else {
        eprintln!("cw-probe: CW_PROBE_NAV not set; skipped");
        return;
    };
    let bytes: &'static [u8] = Box::leak(std::fs::read(&path).expect("the .cwnav").into_boxed_slice());
    let classes: Vec<AgentClass> = World::load(bytes).expect("world").classes().iter().collect();
    let foot = class_of(&classes, Domain::Foot).expect("a foot class");
    let mut opts = BridgeOptions {
        foot,
        ground: class_of(&classes, Domain::GroundVehicle),
        boat: class_of(&classes, Domain::Boat),
        ..BridgeOptions::default()
    };
    // CW_PROBE_LEGACY: the planner as before round FIX-T5-NAV (no island crossings, no swim out of the water).
    let legacy = std::env::var_os("CW_PROBE_LEGACY").is_some();
    if legacy {
        opts.mm.cross_reach = 0.0;
    }
    let mut nav = CausewayNav::new(bytes, opts).expect("bridge");
    let scene_bytes = std::fs::read(path.with_extension("cwscene")).expect("the .cwscene");
    let scene = SceneView::open(&scene_bytes).expect("scene");
    let (mut spawns, mut objectives) = (Vec::new(), Vec::new());
    for i in 0..scene.seeds.len() {
        let s = scene.seeds.get(i).expect("seed");
        let p = Vec3::new(s.pos[0], s.pos[1], s.pos[2]);
        if s.kind == SeedKind::SoldierSpawn as u8 {
            spawns.push((s.team, p));
        } else if s.kind == SeedKind::Objective as u8 {
            objectives.push(p);
        }
    }
    // Round BOT-PERF-2: a spawn high in the air (MP_012GR's Rush attackers: DICE's "Landing zone",
    // MP_ATTACKERS_DEPLOYMENT, 132 m up with its alternates at 148-150 m) is a parachute drop; the host's fall
    // watch lands it on the floor below (live: bot_chute at t 23 s). Its plans start there, as a bot's do.
    let terrain = LevelTerrain::new(bytes, foot).expect("terrain");
    for (team, sp) in &mut spawns {
        if terrain.ground_near(sp.x, sp.y, sp.z).is_none()
            && let Some(g) = terrain.ground_z(sp.x, sp.y).filter(|&g| sp.z - g > 30.0)
        {
            eprintln!(
                "cw-probe-drop {{\"team\":{team},\"fb\":[{:.1},{:.1},{:.1}],\"lands_fb_y\":{g:.1}}}",
                sp.x, sp.z, sp.y
            );
            sp.z = g;
        }
    }
    // CW_PROBE_REACH (round BOT-PERF-2): the objectives handed over as the host's, with this use radius (bfo: the
    // M-COM's UseWithinRadius, 2 m)
    if let Some(r) = std::env::var("CW_PROBE_REACH").ok().and_then(|v| v.parse::<f32>().ok()) {
        let pts: Vec<([f32; 3], f32)> = objectives.iter().map(|o: &Vec3| ([o.x, o.y, o.z], r)).collect();
        nav.set_objectives(&pts);
    }
    let mut extra: Vec<Vec3> = Vec::new();
    if let Some(f) = std::env::var_os("CW_PROBE_POINTS") {
        for line in std::fs::read_to_string(f).expect("points").lines() {
            let v: Vec<f32> = line.split_whitespace().filter_map(|t| t.parse().ok()).collect();
            if v.len() == 3 {
                // Frostbite (x, y up, z) -> causeway (x, z, y)
                extra.push(Vec3::new(v[0], v[2], v[1]));
            }
        }
    }
    let mut n = 0u32;
    let mut plan = |nav: &mut CausewayNav, team: u8, from: Vec3, to: Vec3| {
        n += 1;
        nav.plan(
            &NavPlanRequest {
                agent: AgentId::new(n, 0),
                entity: EntityId::new(n, 0),
                faction: FactionId(u16::from(team.max(1))),
                start: NavStart::Foot(from),
                goal: to,
                now: Tick(u64::from(n)),
                profile: NavAgentProfile::default(),
                vehicles: Some(Vec::new()),
            },
            &NoOverlay,
        )
    };
    let modes = |p: &nemesis_nav::NavPlan| {
        p.legs
            .iter()
            .map(|l| match l.mode {
                LegMode::Foot => "foot",
                LegMode::Swim => "swim",
                _ => "other",
            })
            .collect::<Vec<_>>()
            .join("+")
    };
    let swim_m = |p: &nemesis_nav::NavPlan| -> f32 {
        p.legs
            .iter()
            .filter(|l| l.mode == LegMode::Swim)
            .map(|l| ((l.end.x - l.start.x).powi(2) + (l.end.y - l.start.y).powi(2)).sqrt())
            .sum()
    };
    // round NM-AAA-5: the level loads with a foot mesh, and there is something to plan between
    assert!(!nav.world().polys(foot).is_empty(), "no foot polygons");
    assert!(!spawns.is_empty(), "the scene has no soldier spawn");
    assert!(!objectives.is_empty(), "the scene has no objective");
    let mut swims: Vec<f32> = Vec::new();
    let (mut tried, mut found) = (0u32, 0u32);
    let mut fails: BTreeMap<String, u32> = BTreeMap::new();
    let mut shapes: BTreeMap<String, u32> = BTreeMap::new();
    let mut spawn_ok = vec![0u32; spawns.len()];
    let mut obj_res: Vec<BTreeMap<String, u32>> = vec![BTreeMap::new(); objectives.len()];
    let clock = std::time::Instant::now();
    for (si, &(team, sp)) in spawns.iter().enumerate() {
        for (oi, &ob) in objectives.iter().enumerate() {
            tried += 1;
            match plan(&mut nav, team, sp, ob) {
                Ok(p) => {
                    found += 1;
                    spawn_ok[si] += 1;
                    *obj_res[oi].entry("ok".into()).or_default() += 1;
                    if swim_m(&p) > 0.0 {
                        swims.push(swim_m(&p));
                    }
                    *shapes.entry(modes(&p)).or_default() += 1;
                }
                Err(e) => {
                    *fails.entry(err_name(e)).or_default() += 1;
                    *obj_res[oi].entry(format!("t{team}:{}", err_name(e))).or_default() += 1;
                }
            }
        }
    }
    for (oi, r) in obj_res.iter().enumerate() {
        eprintln!("cw-probe-objective-plans {{\"i\":{oi},\"results\":{r:?}}}");
    }
    let plan_ms = clock.elapsed().as_secs_f64() * 1000.0 / f64::from(tried.max(1));
    swims.sort_by(f32::total_cmp);
    let swim_max = swims.last().copied().unwrap_or(0.0);
    let swim_med = swims.get(swims.len() / 2).copied().unwrap_or(0.0);
    let stranded = spawn_ok.iter().filter(|&&k| k == 0).count();
    for (si, _) in spawn_ok.iter().enumerate().filter(|&(_, &k)| k == 0) {
        let (team, sp) = spawns[si];
        eprintln!("cw-probe-stranded {{\"team\":{team},\"fb\":[{:.1},{:.1},{:.1}]}}", sp.x, sp.z, sp.y);
    }
    // Round BOT-PERF-1 (P1): why a spawn cannot reach an objective. Per objective: where its goal snaps (the
    // planner's own 4 m / 2 m, else the bridge's GOAL_REACH), the island it lands on and that island's size; per
    // spawn, its island; then the spawn x objective outcomes by island pair.
    {
        let w = nav.world();
        let mut size: BTreeMap<u32, usize> = BTreeMap::new();
        for p in w.polys(foot) {
            if let Some(i) = w.island(p) {
                *size.entry(i).or_default() += 1;
            }
        }
        let mut big: Vec<(usize, u32)> = size.iter().map(|(&i, &n)| (n, i)).collect();
        big.sort_unstable_by(|a, b| b.cmp(a));
        eprintln!(
            "cw-probe-islands {{\"count\":{},\"largest\":{:?}}}",
            big.len(),
            big.iter().take(8).map(|&(n, i)| (i, n)).collect::<Vec<_>>()
        );
        let isl = |p: Vec3, ext: [f32; 3]| {
            w.nearest_in(foot, [p.x, p.y, p.z], ext).ok().map(|np| {
                let d = ((np.pos[0] - p.x).powi(2) + (np.pos[1] - p.y).powi(2)).sqrt();
                (w.island(np.poly), d, np.pos[2] - p.z)
            })
        };
        for (oi, &ob) in objectives.iter().enumerate() {
            let near = isl(ob, [4.0, 4.0, 2.0]);
            let reach = isl(ob, causeway_nemesis::GOAL_REACH);
            let wide = isl(ob, [30.0, 30.0, 60.0]);
            let island = near.or(reach).and_then(|x| x.0);
            let walk_ok = spawns
                .iter()
                .filter(|&&(_, sp)| isl(sp, [4.0, 4.0, 2.0]).and_then(|x| x.0) == island && island.is_some())
                .count();
            eprintln!(
                "cw-probe-objective {{\"i\":{oi},\"fb\":[{:.1},{:.1},{:.1}],\"snap_4m\":{},\"snap_goal_reach\":{},\"snap_30m\":{},\
                 \"island\":{:?},\"island_polys\":{},\"spawns_on_island\":{walk_ok}}}",
                ob.x,
                ob.z,
                ob.y,
                near.map_or("null".into(), |x| format!("[{:?},{:.1},{:.1}]", x.0, x.1, x.2)),
                reach.map_or("null".into(), |x| format!("[{:?},{:.1},{:.1}]", x.0, x.1, x.2)),
                wide.map_or("null".into(), |x| format!("[{:?},{:.1},{:.1}]", x.0, x.1, x.2)),
                island,
                island.and_then(|i| size.get(&i)).copied().unwrap_or(0),
            );
        }
        // An objective off the largest island: how far the largest island's nearest polygon is, and the small
        // island's extent (is it a platform, a room, a crate top?).
        let main = big.first().map(|&(_, i)| i);
        let polys = w.polys(foot);
        for (oi, &ob) in objectives.iter().enumerate() {
            let Some(island) = isl(ob, causeway_nemesis::GOAL_REACH).and_then(|x| x.0) else { continue };
            if Some(island) == main {
                continue;
            }
            let (mut best, mut lo, mut hi) = ((f32::MAX, 0.0f32), [f32::MAX; 3], [f32::MIN; 3]);
            for &p in &polys {
                let Some(c) = w.poly_center(p) else { continue };
                let i = w.island(p);
                if i == main {
                    let d = ((c[0] - ob.x).powi(2) + (c[1] - ob.y).powi(2)).sqrt();
                    if d < best.0 {
                        best = (d, c[2] - ob.z);
                    }
                } else if i == Some(island) {
                    for k in 0..3 {
                        lo[k] = lo[k].min(c[k]);
                        hi[k] = hi[k].max(c[k]);
                    }
                }
            }
            eprintln!(
                "cw-probe-off-main {{\"i\":{oi},\"island\":{island},\"main_nearest_m\":{:.1},\"main_dz\":{:.1},\"small_lo\":[{:.1},{:.1},{:.1}],\"small_hi\":[{:.1},{:.1},{:.1}],\"goal\":[{:.1},{:.1},{:.1}]}}",
                best.0, best.1, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], ob.x, ob.y, ob.z
            );
        }
        let mut by_island: BTreeMap<String, u32> = BTreeMap::new();
        for &(team, sp) in &spawns {
            let s = isl(sp, [4.0, 4.0, 2.0]).and_then(|x| x.0);
            *by_island
                .entry(format!("t{team}:{s:?}:{}", s.and_then(|i| size.get(&i)).copied().unwrap_or(0)))
                .or_default() += 1;
        }
        eprintln!("cw-probe-spawn-islands {by_island:?}");
    }
    let mut extra_rows = Vec::new();
    let (mut extra_ok, mut extra_tried) = (0u32, 0u32);
    for &p in &extra {
        let snap = nav.nearest(p, LocomotionDomain::Foot, 4.0).map(|q| (q.z - p.z).abs());
        let mut row = format!(
            "{{\"fb\":[{:.1},{:.1},{:.1}],\"foot_within_4m\":{}",
            p.x,
            p.z,
            p.y,
            snap.map_or("null".to_string(), |d| format!("{d:.1}"))
        );
        let mut ok = 0;
        let mut why: BTreeMap<String, u32> = BTreeMap::new();
        for &ob in &objectives {
            extra_tried += 1;
            match plan(&mut nav, 1, p, ob) {
                Ok(pl) => {
                    ok += 1;
                    *why.entry(format!("{} swim {:.0} m", modes(&pl), swim_m(&pl))).or_default() += 1;
                }
                Err(e) => *why.entry(err_name(e)).or_default() += 1,
            }
        }
        extra_ok += ok;
        row.push_str(&format!(",\"plans\":{ok},\"of\":{},\"results\":{why:?}}}", objectives.len()));
        extra_rows.push(row);
    }
    eprintln!(
        "cw-probe {{\"cwnav\":\"{}\",\"legacy\":{legacy},\"spawns\":{},\"objectives\":{},\"plans_tried\":{tried},\"plans_found\":{found},\
         \"spawns_with_no_plan\":{stranded},\"fail\":{fails:?},\"shapes\":{shapes:?},\"extra_tried\":{extra_tried},\
         \"extra_found\":{extra_ok},\"mean_plan_ms\":{plan_ms:.2},\"swims\":{},\"swim_median_m\":{swim_med:.0},\"swim_max_m\":{swim_max:.0}}}",
        path.display().to_string().replace('\\', "/"),
        spawns.len(),
        objectives.len(),
        swims.len()
    );
    for r in extra_rows {
        eprintln!("cw-probe-point {r}");
    }
    // round NM-AAA-5: plans were found, most spawns reach something, and a plan's mean cost stays bounded
    assert_eq!(tried, (spawns.len() * objectives.len()) as u32);
    assert!(found > 0, "no spawn reaches any objective ({fails:?})");
    assert!(stranded < spawns.len(), "every spawn is stranded");
    assert!(plan_ms.is_finite() && plan_ms < 5_000.0, "mean plan {plan_ms:.1} ms");
}
