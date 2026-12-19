//! Round CW-V1-NAV: one baked level's navigation matrix, for every v1 map and mode (off unless `CW_MATRIX_NAV` names
//! a `.cwnav`, its `.cwscene` beside it; level bakes are EA-derived and never committed).
//!
//! - **foot**: every soldier spawn (an air-drop spawn from the floor it lands on, as `level_probe` does) to every
//!   objective, planned through the bridge with the objective reaches bfo's host sends (M-COMs 2 m, their
//!   `UseWithinRadius`; capture points 12 m; `CW_MATRIX_REACH` overrides). A level without objectives (Squad
//!   Deathmatch) plans each spawn to up to 12 other spawns more than 20 m away (squads share the spawn points).
//!   Off-mesh spawns (no foot polygon within 4 m in plan and 2 m in height) and stranded spawns (no plan) are named.
//! - **vehicles**: every vehicle spawner of a ground class drives to every objective that has the spawner's strong
//!   component of that class's mesh within 30 m in plan (the multimodal planner's dismount: the rest of the way is on
//!   foot; objectives with none are `no_drivable_within_reach`), and every boat spawner to the
//!   other boat spawners and docks, with the hull planner a host drives by (`VehiclePlanner` windows: corridor, then
//!   the heading-aware lattice): `reached`, `stuck` (a window that gets nowhere) or `no_path`.
//! - **sim** (`CW_MATRIX_MODE` `rush` | `conquest` | `sdm`, `CW_MATRIX_SECS`, default 300; `CW_MATRIX_BOTS` per team,
//!   default 16): the kinematic host with low ceilings, bots sent as the mode sends them (Rush: attackers arm the
//!   M-COMs, defenders go to them; Conquest: both teams to the flags; SDM: each bot to an enemy spawn, the next one
//!   when it gets there). Figures: planned share, the M-COMs a bot started using, the flags a bot stood on (8 m in
//!   plan, 3 m in height).
//!
//! One `cw-matrix {...}` line; the test fails when a sim's planned share is under 0.95 (the round's ceiling).

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_format::Domain;
use causeway_format::scene::SiteKind;
use causeway_nemesis::sim::{LevelPoint, LevelTerrain, RealLevel};
use causeway_runtime::vehicle::{Pose, Status, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
use causeway_runtime::{AgentClassId, World};
use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask, UseKind, UsePoint};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{NavAgentProfile, NavPlanRequest, NavStart, NavWorld, NoOverlay};
use nemesis_proto::{AgentId, EntityId, FactionId, Tick, Vec3, WorldSeed, ZoneId};
use nemesis_sim::Terrain;

fn env_f(name: &str, def: f32) -> f32 {
    std::env::var(name).ok().and_then(|s| s.parse().ok()).unwrap_or(def)
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

fn fb(p: Vec3) -> String {
    format!("[{:.1},{:.1},{:.1}]", p.x, p.z, p.y)
}

/// The level's spawns with air spawns moved to the floor they land on: a spawn off the foot mesh more than 2 m above
/// the top floor below falls (or parachutes) there; `level_probe` counts only drops of more than 30 m.
fn landed_spawns(l: &RealLevel, terrain: &LevelTerrain) -> (Vec<LevelPoint>, usize) {
    let mut drops = 0;
    let spawns = l
        .soldier_spawns
        .iter()
        .map(|s| {
            let mut s = *s;
            if terrain.ground_near(s.pos.x, s.pos.y, s.pos.z).is_none()
                && let Some(g) = terrain.ground_z(s.pos.x, s.pos.y).filter(|&g| s.pos.z - g > 2.0)
            {
                s.pos.z = g;
                drops += 1;
            }
            s
        })
        .collect();
    (spawns, drops)
}

/// Up to `n` of `pts`, spread out (farthest-point order from the first).
fn spread(pts: &[Vec3], n: usize) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = Vec::new();
    let Some(&first) = pts.first() else { return out };
    out.push(first);
    while out.len() < n.min(pts.len()) {
        let next = pts
            .iter()
            .copied()
            .max_by(|a, b| {
                let da = out.iter().map(|o| (*a - *o).length()).fold(f32::MAX, f32::min);
                let db = out.iter().map(|o| (*b - *o).length()).fold(f32::MAX, f32::min);
                da.total_cmp(&db)
            })
            .expect("points");
        if out.iter().any(|o| (*o - next).length() < 0.1) {
            break;
        }
        out.push(next);
    }
    out
}

/// An objective's islet reach as bfo's host sends it (`opfor_nemesis`: a capture area's `FLAG_ISLET_REACH_M` 12 m,
/// an M-COM's arming radius 2 m); `CW_MATRIX_REACH` overrides.
fn objective_reach(mode: &str) -> f32 {
    env_f("CW_MATRIX_REACH", if mode == "conquest" { 12.0 } else { 2.0 })
}

fn foot_section(l: &RealLevel, mode: &str, out: &mut Vec<String>) -> (u32, u32) {
    let terrain = l.terrain().expect("terrain");
    let (spawns, drops) = landed_spawns(l, &terrain);
    let mut nav = l.bridge(l.bridge_options()).expect("bridge");
    let reach = objective_reach(mode);
    let objectives: Vec<Vec3> = l.objectives.iter().map(|o| o.pos).collect();
    if !objectives.is_empty() {
        let pts: Vec<([f32; 3], f32)> = objectives.iter().map(|o| ([o.x, o.y, o.z], reach)).collect();
        nav.set_objectives(&pts);
    }
    let w = l.bridge(l.bridge_options()).expect("bridge");
    let world = w.world();
    let foot = l.classes.foot;
    let mut n = 0u32;
    let (mut tried, mut found) = (0u32, 0u32);
    let mut fails: BTreeMap<String, u32> = BTreeMap::new();
    let mut per_obj: Vec<(u32, u32)> = vec![(0, 0); objectives.len()];
    let (mut stranded, mut off_mesh) = (Vec::new(), Vec::new());
    for s in &spawns {
        if world.nearest_in(foot, [s.pos.x, s.pos.y, s.pos.z], [4.0, 4.0, 2.0]).is_err() {
            off_mesh.push(format!("{{\"team\":{},\"fb\":{}}}", s.team, fb(s.pos)));
        }
        let targets: Vec<Vec3> = if objectives.is_empty() {
            // Squad Deathmatch is squad against squad on shared spawn points: every other spawn
            // (on the foot mesh: an unlanded air spawn is no place to go)
            let enemy: Vec<Vec3> = spawns
                .iter()
                .filter(|o| flat(o.pos, s.pos) > 20.0)
                .filter(|o| world.nearest_in(foot, [o.pos.x, o.pos.y, o.pos.z], [4.0, 4.0, 2.0]).is_ok())
                .map(|o| o.pos)
                .collect();
            spread(&enemy, 12)
        } else {
            objectives.clone()
        };
        let mut ok = 0;
        for (oi, &t) in targets.iter().enumerate() {
            n += 1;
            tried += 1;
            let r = nav.plan(
                &NavPlanRequest {
                    agent: AgentId::new(n, 0),
                    entity: EntityId::new(n, 0),
                    faction: FactionId(u16::from(s.team.max(1))),
                    start: NavStart::Foot(s.pos),
                    goal: t,
                    now: Tick(u64::from(n)),
                    profile: NavAgentProfile::default(),
                    vehicles: Some(Vec::new()),
                },
                &NoOverlay,
            );
            let hit = r.is_ok();
            if let Some(po) = per_obj.get_mut(oi).filter(|_| !objectives.is_empty()) {
                po.1 += 1;
                po.0 += u32::from(hit);
            }
            match r {
                Ok(_) => {
                    found += 1;
                    ok += 1;
                }
                Err(e) => *fails.entry(format!("{e:?}")).or_default() += 1,
            }
        }
        if ok == 0 && !targets.is_empty() {
            stranded.push(format!("{{\"team\":{},\"fb\":{}}}", s.team, fb(s.pos)));
        }
    }
    let objs: Vec<String> = per_obj
        .iter()
        .zip(&objectives)
        .map(|((k, of), o)| format!("{{\"fb\":{},\"plans\":{k},\"of\":{of}}}", fb(*o)))
        .collect();
    out.push(format!(
        "\"foot\":{{\"spawns\":{},\"drops\":{drops},\"objectives\":{},\"targets\":\"{}\",\"plans_tried\":{tried},\
         \"plans_found\":{found},\"fail\":{fails:?},\"off_mesh\":[{}],\"stranded\":[{}],\"per_objective\":[{}]}}",
        spawns.len(),
        objectives.len(),
        if objectives.is_empty() { "enemy_spawns" } else { "objectives" },
        off_mesh.join(","),
        stranded.join(","),
        objs.join(",")
    ));
    (tried, found)
}

/// Drive a vehicle of `class` / `spec` from `start` to `goal` window by window, as a host does (it follows each
/// window and plans the next one from where the window ends). `Ok(windows)` on reaching the goal.
fn drive(
    world: &World<'_>,
    class: AgentClassId,
    spec: VehicleSpec,
    boat: bool,
    start: Pose,
    goal: Vec3,
) -> Result<u32, String> {
    let opts = if boat { VehiclePlanOptions::boat() } else { VehiclePlanOptions::default() };
    let corridor = world
        .find_path(class, [start.pos[0] as f32, start.pos[1] as f32, start.pos[2] as f32], [goal.x, goal.y, goal.z])
        .map_err(|e| format!("{e:?}"))?;
    let n = corridor.points.len();
    let gyaw = if n >= 2 {
        let (a, b) = (corridor.points[n - 2].pos, corridor.points[n - 1].pos);
        causeway_runtime::vehicle::fmath::atan2(f64::from(b[1] - a[1]), f64::from(b[0] - a[0]))
    } else {
        start.yaw
    };
    let goal = Pose { pos: [f64::from(goal.x), f64::from(goal.y), f64::from(goal.z)], yaw: gyaw };
    let mut pose = start;
    let mut squeezed = 0u32;
    for k in 1..=60u32 {
        let plan = VehiclePlanner::new(world, class, spec, pose, 0.0, goal, opts.clone())
            .and_then(|mut p| p.run(world))
            .map_err(|e| format!("window {k}: {e:?}"))?;
        squeezed += u32::from(plan.squeezed);
        if plan.status == Status::None || plan.points.len() < 2 {
            return Err(format!(
                "stuck: window {k} {:?} with {} points ({} expansions, {} window polys, squeezed {}) at \
                 [{:.1},{:.1},{:.1}] yaw {:.2}",
                plan.status,
                plan.points.len(),
                plan.expansions,
                plan.window_polys,
                plan.squeezed,
                pose.pos[0],
                pose.pos[1],
                pose.pos[2],
                pose.yaw
            ));
        }
        if plan.reaches_goal {
            return Ok(k);
        }
        let last = plan.points.last().expect("points");
        let moved = ((last.pos[0] - pose.pos[0]).powi(2) + (last.pos[1] - pose.pos[1]).powi(2)).sqrt();
        let left = ((last.pos[0] - goal.pos[0]).powi(2) + (last.pos[1] - goal.pos[1]).powi(2)).sqrt();
        if left < 6.0 {
            return Ok(k);
        }
        if moved < 2.0 {
            return Err(format!(
                "stuck: window {k} ({:?}, squeezed {squeezed}) moved {moved:.1} m at [{:.1},{:.1},{:.1}], {left:.0} m left",
                plan.status, pose.pos[0], pose.pos[1], pose.pos[2]
            ));
        }
        pose = Pose { pos: last.pos, yaw: last.yaw };
    }
    Err("stuck: 60 windows without reaching the goal".into())
}

fn vehicle_section(l: &RealLevel, out: &mut Vec<String>) -> Vec<String> {
    let w = l.bridge(l.bridge_options()).expect("bridge");
    let world = w.world();
    let cap = env_f("CW_MATRIX_VEH_MAX", 400.0) as usize;
    let mut failures = Vec::new();
    let mut rows: BTreeMap<String, (u32, u32, u32, u32)> = BTreeMap::new(); // reached, stuck, no_path, not_vehicle
    let mut detail = Vec::new();
    let mut heli = 0u32;
    let mut done = 0usize;
    let mut strong: BTreeMap<u16, Vec<u32>> = BTreeMap::new();
    let mut spawner_fragments: Vec<String> = Vec::new();
    let objectives: Vec<Vec3> = l.objectives.iter().map(|o| o.pos).collect();
    let boat_targets: Vec<Vec3> = l
        .sites
        .iter()
        .filter(|s| {
            s.kind == SiteKind::Dock
                || (s.kind == SiteKind::VehicleSpawner
                    && world
                        .class(AgentClassId(s.class))
                        .is_some_and(|c| Domain::from_u8(c.domain) == Some(Domain::Boat)))
        })
        .map(|s| s.pos)
        .collect();
    for s in l.sites.iter().filter(|s| s.kind == SiteKind::VehicleSpawner && s.class != 0) {
        let class = AgentClassId(s.class);
        let Some(c) = world.class(class) else { continue };
        let (spec, boat, label) = match Domain::from_u8(c.domain) {
            Some(Domain::GroundVehicle) if c.radius_mm >= 2000 => (VehicleSpec::TANK, false, "heavy"),
            Some(Domain::GroundVehicle) => (VehicleSpec::JEEP, false, "light"),
            Some(Domain::Boat) => (VehicleSpec::RHIB, true, "boat"),
            Some(Domain::RotaryWing) | Some(Domain::FixedWing) => {
                heli += 1;
                continue;
            }
            _ => continue,
        };
        // a spawner placed above the ground (Vietnam's are up to ~11 m up) drops its vehicle onto what lies below;
        // the runtime plans from the vehicle's own pose, so the start is the mesh under a high spawner
        let st = world
            .nearest_in(class, [s.pos.x, s.pos.y, s.pos.z], [10.0, 10.0, 6.0])
            .or_else(|_| world.nearest_in(class, [s.pos.x, s.pos.y, s.pos.z - 15.0], [10.0, 10.0, 15.0]));
        let Ok(st) = st else {
            let r = rows.entry(label.into()).or_default();
            r.1 += 1;
            let why =
                format!("{label} spawner {} at {} has no {label} mesh within 10 m (nor 30 m below)", s.id, fb(s.pos));
            failures.push(why.clone());
            detail.push(format!("\"{why}\""));
            continue;
        };
        let start =
            Pose { pos: [f64::from(st.pos[0]), f64::from(st.pos[1]), f64::from(st.pos[2])], yaw: f64::from(s.yaw) };
        // the goal is the nearest point of the start's strong component (the multimodal planner's dismount: a
        // vehicle drives as near the objective as its mesh from the spawner allows, the rest is on foot)
        let labels = strong.entry(s.class).or_insert_with(|| world.strong_components(class));
        let Some(&from) = labels.get(st.poly.id as usize) else { continue };
        let comp_size = labels.iter().filter(|&&l| l == from).count();
        let largest = {
            let mut n: BTreeMap<u32, usize> = BTreeMap::new();
            for &l in labels.iter().filter(|&&l| l != causeway_runtime::mesh::NONE) {
                *n.entry(l).or_default() += 1;
            }
            n.values().copied().max().unwrap_or(0)
        };
        if comp_size * 4 < largest {
            spawner_fragments.push(format!(
                "{{\"class\":\"{label}\",\"spawner\":{},\"fb\":{},\"component\":{comp_size},\"largest\":{largest}}}",
                s.id,
                fb(s.pos)
            ));
        }
        let targets: Vec<Vec3> = if boat {
            boat_targets.iter().copied().filter(|t| flat(*t, s.pos) > 30.0).collect()
        } else {
            objectives.clone()
        };
        for t in targets {
            if done >= cap {
                break;
            }
            let ext = if boat { [60.0, 60.0, 10.0] } else { [30.0, 30.0, 10.0] };
            let Ok(g) = world.nearest_labelled(class, [t.x, t.y, t.z], ext, labels, from, 1.0) else {
                rows.entry(label.into()).or_default().3 += 1;
                continue;
            };
            done += 1;
            let goal = Vec3::new(g.pos[0], g.pos[1], g.pos[2]);
            match drive(world, class, spec, boat, start, goal) {
                Ok(_) => rows.entry(label.into()).or_default().0 += 1,
                Err(e) => {
                    let r = rows.entry(label.into()).or_default();
                    if e.starts_with("stuck") {
                        r.1 += 1
                    } else {
                        r.2 += 1
                    }
                    let isl = |p: causeway_runtime::PolyRef| world.island(p).map(|i| (i, world.island_size(class, i)));
                    let why = format!(
                        "{label} {} {} -> {}: {e} (islands start {:?} goal {:?}, largest {:?})",
                        s.id,
                        fb(s.pos),
                        fb(t),
                        isl(st.poly),
                        isl(g.poly),
                        world.largest_island(class).map(|i| (i, world.island_size(class, i)))
                    );
                    detail.push(format!("\"{}\"", why.replace('"', "'")));
                    failures.push(why);
                }
            }
        }
    }
    let rows: Vec<String> = rows
        .iter()
        .map(|(k, (a, b, c, d))| {
            format!("\"{k}\":{{\"reached\":{a},\"stuck\":{b},\"no_path\":{c},\"no_drivable_within_reach\":{d}}}")
        })
        .collect();
    out.push(format!(
        "\"vehicles\":{{{}{}\"air_spawners\":{heli},\"drives\":{done},\"spawner_fragments\":[{}],\"failures\":[{}]}}",
        rows.join(","),
        if rows.is_empty() { "" } else { "," },
        spawner_fragments.join(","),
        detail.join(",")
    ));
    failures
}

/// Offsets round a spawn point, nearest first, metres.
const RING: [(f32, f32); 13] = [
    (0.0, 0.0),
    (1.0, 0.0),
    (-1.0, 0.0),
    (0.0, 1.0),
    (0.0, -1.0),
    (1.0, 1.0),
    (-1.0, 1.0),
    (1.0, -1.0),
    (-1.0, -1.0),
    (2.0, 0.0),
    (-2.0, 0.0),
    (0.0, 2.0),
    (0.0, -2.0),
];

fn sim_section(l: &RealLevel, mode: &str, out: &mut Vec<String>) -> f32 {
    let per_team = env_f("CW_MATRIX_BOTS", 16.0) as usize;
    let secs = env_f("CW_MATRIX_SECS", 300.0);
    let terrain = l.terrain().expect("terrain");
    let (spawns, _) = landed_spawns(l, &terrain);
    let mut a = l.arena().expect("arena").with_ceilings();
    let mut mgr = TacticalAgentManager::new(l.bounds, 2.0, 0.5, 0.0, SensorConfig::default(), TelemetryMask::NONE);
    let mut nav = l.bridge(l.bridge_options()).expect("bridge");
    if !l.objectives.is_empty() {
        let reach = objective_reach(mode);
        let pts: Vec<([f32; 3], f32)> = l.objectives.iter().map(|o| ([o.pos.x, o.pos.y, o.pos.z], reach)).collect();
        nav.set_objectives(&pts);
    }
    mgr.set_nav_world(Box::new(nav));
    let objectives: Vec<LevelPoint> = l.objectives.clone();
    let rush = mode == "rush";
    let points: Vec<UsePoint> = if rush {
        objectives
            .iter()
            .enumerate()
            .map(|(k, o)| {
                let mut p = UsePoint::new(ZoneId(100 + k as u32), o.pos, FactionId(1), UseKind::Arm, 2.0);
                p.radius_m = Some(2.0);
                p.angle_deg = Some(120.0);
                let (sy, cy) = causeway_runtime::vehicle::fmath::sin_cos(f64::from(o.yaw));
                p.facing = Some(Vec3::new(cy as f32, sy as f32, 0.0));
                p
            })
            .collect()
    } else {
        Vec::new()
    };
    mgr.set_use_points(&points);
    // a spawn's soldier stands on the foot floor within 2 m in plan and 3 m in height of the point (DICE's spawn
    // points sit off a floor's eroded edge, or over a dock the terrain lies under)
    let stand = |s: &LevelPoint| {
        RING.iter().find_map(|&(dx, dy)| {
            let (x, y) = (s.pos.x + dx, s.pos.y + dy);
            terrain.ground_near(x, y, s.pos.z).filter(|z| (s.pos.z - z).abs() <= 3.0).map(|z| Vec3::new(x, y, z))
        })
    };
    let sdm = mode == "sdm";
    // Squad Deathmatch: four squads share the level's spawn points (DICE's SDM levels place most as team 0); squad
    // k takes every fourth standing spawn and hunts at the others
    let mut team_ids: Vec<u8> = spawns.iter().map(|s| s.team).filter(|&t| t != 0).collect();
    team_ids.sort_unstable();
    team_ids.dedup();
    // a level whose teams' own spawns do not stand (headquarters air drops) or are all team 0 (capture points'
    // spawns: who holds the point spawns there) splits its standing spawns in two halves along their widest axis
    let halves = !sdm
        && (team_ids.len() < 2 || team_ids.iter().any(|&t| !spawns.iter().any(|s| s.team == t && stand(s).is_some())));
    let mut pool: Vec<Vec3> = if sdm || halves { spawns.iter().filter_map(stand).collect() } else { Vec::new() };
    if halves {
        let span = |k: usize| {
            let v: Vec<f32> = pool.iter().map(|p| if k == 0 { p.x } else { p.y }).collect();
            v.iter().copied().fold(f32::MIN, f32::max) - v.iter().copied().fold(f32::MAX, f32::min)
        };
        let k = usize::from(span(1) > span(0));
        pool.sort_by(|a, b| if k == 0 { a.x.total_cmp(&b.x) } else { a.y.total_cmp(&b.y) });
    }
    let teams: Vec<u8> = if sdm {
        vec![1, 2, 3, 4]
    } else if halves {
        vec![1, 2]
    } else {
        team_ids
    };
    let half = pool.len() / 2;
    if std::env::var_os("CW_MATRIX_DEBUG").is_some() {
        for sp in spawns.iter().take(8) {
            let g = terrain.ground_near(sp.pos.x, sp.pos.y, sp.pos.z);
            eprintln!("cw-debug spawn team {} at {:?} ground_near {g:?} stand {:?}", sp.team, sp.pos, stand(sp));
        }
        eprintln!("cw-debug teams {teams:?} pool {} halves {halves}", pool.len());
    }
    let mut bots: Vec<(EntityId, u8, usize)> = Vec::new();
    let enemy_of = |team: u8| -> Vec<Vec3> {
        if sdm {
            pool.iter().enumerate().filter(|(i, _)| i % 4 != usize::from(team - 1)).map(|(_, p)| *p).collect()
        } else if halves {
            if team == 1 { pool[half..].to_vec() } else { pool[..half].to_vec() }
        } else {
            spawns.iter().filter(|s| s.team != team && s.team != 0).map(|s| s.pos).collect()
        }
    };
    for &team in &teams {
        let mine: Vec<Vec3> = if sdm {
            let own: Vec<Vec3> =
                pool.iter().enumerate().filter(|(i, _)| i % 4 == usize::from(team - 1)).map(|(_, p)| *p).collect();
            if own.is_empty() { pool.clone() } else { own }
        } else if halves {
            if team == 1 { pool[..half].to_vec() } else { pool[half..].to_vec() }
        } else {
            spawns.iter().filter(|s| s.team == team).filter_map(stand).collect()
        };
        let n = if mode == "sdm" { per_team.min(4) } else { per_team };
        for k in 0..n {
            let Some(&p) = mine.get(k % mine.len().max(1)) else { break };
            let dx = (k / mine.len().max(1)) as f32 * 1.5;
            let e = a.soldier(FactionId(u16::from(team)), Vec3::new(p.x + dx, p.y, p.z));
            let goal = if objectives.is_empty() {
                let en = enemy_of(team);
                if en.is_empty() { continue } else { en[k % en.len()] }
            } else {
                objectives[k % objectives.len()].pos
            };
            mgr.set_objective(e.index(), goal);
            bots.push((e, team, k));
        }
    }
    let mut rt = NemesisRuntime::new(RuntimeConfig { seed: WorldSeed(4), ..RuntimeConfig::default() });
    let ticks = (secs / a.dt) as u64;
    let every = (10.0 / a.dt) as u64;
    let second = (1.0 / a.dt).round() as u64;
    let (mut samples, mut planned_total) = (0u32, 0u32);
    let mut used = vec![0u32; objectives.len()];
    let mut sdm_reached = 0u32;
    let mut fail_kinds: BTreeMap<String, u32> = BTreeMap::new();
    let mut unplanned_at: BTreeMap<String, u32> = BTreeMap::new();
    let mut goal_ix: Vec<usize> = bots.iter().map(|b| b.2).collect();
    // the first unplanned bots (one per start / goal pair, 2 m): where, to where, and the foot islands of both
    let mut detail: Vec<(String, String)> = Vec::new();
    let diag = l.bridge(l.bridge_options()).expect("bridge");
    let dw = diag.world();
    for t in 1..=ticks {
        let input = a.input(Tick(t));
        let o = rt.step(&input, &mut mgr);
        a.apply(&o);
        if t % second == 0 {
            if rush {
                for (k, p) in points.iter().enumerate() {
                    if mgr.use_board().claim_state(p.zone).is_some_and(|(_, _, using)| using) {
                        used[k] += 1;
                    }
                }
            } else if !objectives.is_empty() {
                for (k, ob) in objectives.iter().enumerate() {
                    if bots.iter().any(|(e, _, _)| {
                        let p = a.body(*e).pos;
                        flat(p, ob.pos) <= 8.0 && (p.z - ob.pos.z).abs() <= 3.0
                    }) {
                        used[k] += 1;
                    }
                }
            } else {
                for (bi, (e, team, _)) in bots.iter().enumerate() {
                    let Some(g) = mgr.nav_status(AgentId::new(e.index(), 0)).and_then(|n| n.goal) else { continue };
                    if flat(a.body(*e).pos, g) < 5.0 {
                        sdm_reached += 1;
                        let en = enemy_of(*team);
                        goal_ix[bi] += 1;
                        mgr.set_objective(e.index(), en[goal_ix[bi] % en.len()]);
                    }
                }
            }
        }
        if t % every != 0 {
            continue;
        }
        for (e, _, _) in &bots {
            let Some(n) = mgr.nav_status(AgentId::new(e.index(), 0)) else { continue };
            if n.goal.is_none() {
                continue;
            }
            samples += 1;
            if n.legs.is_empty() {
                let p = a.body(*e).pos;
                *fail_kinds.entry(format!("{:?}", n.stats.last_failure)).or_default() += 1;
                if let Some(g) = n.goal {
                    let key = format!("{:.0},{:.0}>{:.0},{:.0}", p.x / 2.0, p.y / 2.0, g.x / 2.0, g.y / 2.0);
                    if detail.len() < 12 && !detail.iter().any(|(k, _)| *k == key) {
                        let isl = |q: Vec3, ext: [f32; 3]| {
                            dw.nearest_in(l.classes.foot, [q.x, q.y, q.z], ext).ok().map(|np| {
                                let i = dw.island(np.poly);
                                (i, i.map_or(0, |i| dw.island_size(l.classes.foot, i)), np.pos)
                            })
                        };
                        let (si, gi) = (isl(p, [4.0, 4.0, 2.0]), isl(g, causeway_nemesis::GOAL_REACH));
                        detail.push((
                            key,
                            format!(
                                "{{\"bot\":{},\"pos\":[{:.1},{:.1},{:.1}],\"goal\":[{:.1},{:.1},{:.1}],\"last\":\"{:?}\",\
                                 \"start_island\":{},\"goal_island\":{}}}",
                                e.index(),
                                p.x,
                                p.y,
                                p.z,
                                g.x,
                                g.y,
                                g.z,
                                n.stats.last_failure,
                                si.map_or("null".into(), |x| format!("[{},{}]", x.0.map_or(-1, i64::from), x.1)),
                                gi.map_or("null".into(), |x| format!(
                                    "[{},{},[{:.1},{:.1},{:.1}]]",
                                    x.0.map_or(-1, i64::from),
                                    x.1,
                                    x.2[0],
                                    x.2[1],
                                    x.2[2]
                                ))
                            ),
                        ));
                    }
                }
                *unplanned_at.entry(format!("{:.0},{:.0},{:.0}", p.x / 5.0, p.y / 5.0, p.z / 5.0)).or_default() += 1;
            } else {
                planned_total += 1;
            }
        }
    }
    let share = if samples == 0 { 0.0 } else { planned_total as f32 / samples as f32 };
    let mut hot: Vec<(u32, String)> = unplanned_at.into_iter().map(|(k, v)| (v, k)).collect();
    hot.sort_unstable_by(|x, y| y.cmp(x));
    let objs: Vec<String> =
        objectives.iter().zip(&used).map(|(o, u)| format!("{{\"fb\":{},\"used_s\":{u}}}", fb(o.pos))).collect();
    out.push(format!(
        "\"sim\":{{\"mode\":\"{mode}\",\"bots\":{},\"secs\":{secs},\"samples\":{samples},\"planned_share\":{share:.3},\
         \"objectives_used\":{},\"of\":{},\"per_objective\":[{}],\"sdm_reached\":{sdm_reached},\"ceiling_stops\":{},\
         \"unplanned_why\":{fail_kinds:?},\"unplanned_cells_5m\":{:?},\"unplanned\":[{}]}}",
        bots.len(),
        used.iter().filter(|&&u| u > 0).count(),
        used.len(),
        objs.join(","),
        a.ceiling_stops,
        hot.iter().take(6).map(|(v, k)| format!("{k}:{v}")).collect::<Vec<_>>(),
        detail.iter().map(|(_, d)| d.as_str()).collect::<Vec<_>>().join(",")
    ));
    share
}

#[test]
fn a_levels_navigation_matrix() {
    let Some(path) = std::env::var_os("CW_MATRIX_NAV").map(PathBuf::from) else {
        eprintln!("cw-matrix: CW_MATRIX_NAV not set; skipped");
        return;
    };
    let l = RealLevel::open(&path).expect("level");
    let mut out = vec![format!("\"level\":\"{}\"", l.name)];
    let clock = std::time::Instant::now();
    if std::env::var("CW_MATRIX_FOOT").as_deref() != Ok("0") {
        foot_section(&l, std::env::var("CW_MATRIX_MODE").as_deref().unwrap_or("rush"), &mut out);
    }
    if std::env::var("CW_MATRIX_VEH").as_deref() != Ok("0") {
        vehicle_section(&l, &mut out);
    }
    let mut share = 1.0;
    if let Ok(mode) = std::env::var("CW_MATRIX_MODE") {
        share = sim_section(&l, &mode, &mut out);
    }
    out.push(format!("\"secs\":{:.0}", clock.elapsed().as_secs_f64()));
    eprintln!("cw-matrix {{{}}}", out.join(","));
    assert!(share >= 0.95, "planned share {share:.3} on {}", l.name);
}

/// `CW_MATRIX_PAIRS` = `x,y,z>x,y,z;...` (bake frame): each pair planned on foot through the bridge and with the
/// world's own `find_path`, with where each end snaps (diagnosis of a sim's unplanned bots).
#[test]
fn foot_pairs() {
    let (Some(path), Ok(pairs)) = (std::env::var_os("CW_MATRIX_NAV"), std::env::var("CW_MATRIX_PAIRS")) else {
        return;
    };
    let l = RealLevel::open(std::path::Path::new(&path)).expect("level");
    let mut nav = l.bridge(l.bridge_options()).expect("bridge");
    let w = l.bridge(l.bridge_options()).expect("bridge");
    let world = w.world();
    let v = |s: &str| {
        let f: Vec<f32> = s.split(',').map(|x| x.trim().parse().expect("number")).collect();
        Vec3::new(f[0], f[1], f[2])
    };
    for (k, pair) in pairs.split(';').filter(|s| !s.is_empty()).enumerate() {
        let (a, b) = pair.split_once('>').expect("a>b");
        let (a, b) = (v(a), v(b));
        let r = nav.plan(
            &NavPlanRequest {
                agent: AgentId::new(k as u32 + 1, 0),
                entity: EntityId::new(k as u32 + 1, 0),
                faction: FactionId(1),
                start: NavStart::Foot(a),
                goal: b,
                now: Tick(k as u64 + 1),
                profile: NavAgentProfile::default(),
                vehicles: Some(Vec::new()),
            },
            &NoOverlay,
        );
        let snap = |p: Vec3, e: [f32; 3]| {
            world.nearest_in(l.classes.foot, [p.x, p.y, p.z], e).ok().map(|n| (n.poly, n.pos, world.island(n.poly)))
        };
        let fp = world.find_path(l.classes.foot, [a.x, a.y, a.z], [b.x, b.y, b.z]);
        eprintln!(
            "cw-pair {k}: bridge {:?} | find_path {:?} | start {:?} | goal {:?}",
            r.as_ref().map(|p| p.legs.len()).map_err(|e| format!("{e:?}")),
            fp.as_ref().map(|p| (p.points.len(), p.corridor.len())).map_err(|e| format!("{e:?}")),
            snap(a, [4.0, 4.0, 2.0]),
            snap(b, [4.0, 4.0, 2.0]),
        );
    }
}

/// `CW_MATRIX_MAP` = `class,x,y,z,half` (bake frame, metres): a plan view of the class's mesh round a point, one
/// character a metre: `#` the class's largest island, `@` the island under the point, a letter for other islands,
/// `.` no polygon within 0.5 m in plan and 6 m in height of `z`.
#[test]
fn plan_map() {
    let (Some(path), Ok(spec)) = (std::env::var_os("CW_MATRIX_NAV"), std::env::var("CW_MATRIX_MAP")) else {
        return;
    };
    let nav: &'static [u8] = Box::leak(std::fs::read(&path).expect("nav").into_boxed_slice());
    let world = World::load(nav).expect("world");
    let f: Vec<f32> = spec.split(',').map(|x| x.trim().parse().expect("number")).collect();
    let class = AgentClassId(f[0] as u16);
    let (x, y, z, half) = (f[1], f[2], f[3], f[4] as i32);
    let main = world.largest_island(class);
    let here = world.nearest_in(class, [x, y, z], [3.0, 3.0, 6.0]).ok().and_then(|n| world.island(n.poly));
    let mut others: BTreeMap<u32, char> = BTreeMap::new();
    for j in (-half..=half).rev() {
        let mut row = String::new();
        for i in -half..=half {
            let p = [x + i as f32, y + j as f32, z];
            let c = match world.nearest_in(class, p, [0.5, 0.5, 6.0]).ok().and_then(|n| world.island(n.poly)) {
                None => '.',
                Some(isl) if Some(isl) == main => '#',
                Some(isl) if Some(isl) == here => '@',
                Some(isl) => {
                    let n = others.len() as u8;
                    *others.entry(isl).or_insert((b'a' + n % 26) as char)
                }
            };
            row.push(if i == 0 && j == 0 { 'X' } else { c });
        }
        eprintln!("cw-map {row}");
    }
    eprintln!(
        "cw-map-key main {main:?} ({}) here {here:?} ({}) others {others:?}",
        main.map_or(0, |i| world.island_size(class, i)),
        here.map_or(0, |i| world.island_size(class, i))
    );
}

/// `CW_MATRIX_TRAP` = `class,x,y,z,half`: one-way reach round a point, a character a metre (the cell's polygon within
/// 0.5 m in plan and 3 m in height): `#` both ways, `o` only from the point, `i` only to the point, `x` neither,
/// `.` no polygon; then the cells' heights against `z` (`0`-`9` metres up, `a`-`z` 1-26 m down).
#[test]
fn trap_map() {
    let (Some(path), Ok(spec)) = (std::env::var_os("CW_MATRIX_NAV"), std::env::var("CW_MATRIX_TRAP")) else {
        return;
    };
    let nav: &'static [u8] = Box::leak(std::fs::read(&path).expect("nav").into_boxed_slice());
    let world = World::load(nav).expect("world");
    let f: Vec<f32> = spec.split(',').map(|x| x.trim().parse().expect("number")).collect();
    let class = AgentClassId(f[0] as u16);
    let (x, y, z, half) = (f[1], f[2], f[3], f[4] as i32);
    let at = world.nearest_in(class, [x, y, z], [3.0, 3.0, 3.0]).expect("the point on the mesh").pos;
    let (mut reach, mut height) = (Vec::new(), Vec::new());
    for j in (-half..=half).rev() {
        let (mut r, mut h) = (String::new(), String::new());
        for i in -half..=half {
            let p = [x + i as f32, y + j as f32, z];
            let Ok(n) = world.nearest_in(class, p, [0.5, 0.5, 3.0]) else {
                r.push('.');
                h.push('.');
                continue;
            };
            let fw = world.find_path(class, at, n.pos).is_ok();
            let bw = world.find_path(class, n.pos, at).is_ok();
            r.push(if i == 0 && j == 0 {
                'X'
            } else {
                match (fw, bw) {
                    (true, true) => '#',
                    (true, false) => 'o',
                    (false, true) => 'i',
                    (false, false) => 'x',
                }
            });
            let d = (n.pos[2] - z + 0.5).floor() as i32;
            h.push(if d >= 0 { char::from(b'0' + d.min(9) as u8) } else { char::from(b'a' + (-d - 1).min(25) as u8) });
        }
        reach.push(r);
        height.push(h);
    }
    for r in reach {
        eprintln!("cw-trap {r}");
    }
    for h in height {
        eprintln!("cw-trap-z {h}");
    }
}
