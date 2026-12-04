//! `cwmbench`: multimodal planning timings (round CW9).
//!
//! ```text
//! cwmbench <file.cwnav> [--scene <file.cwscene>] [--queries N] [--seed S] [--danger] [--refine none|first|all]
//!          [--budget B] [--any-island] [--verbose]
//! ```
//!
//! Picks `N` (50) random queries on the foot class's largest island (start and goal polygon centres 100 m or more
//! apart; `--any-island`: anywhere; deterministic from the seed) and plans each with every vehicle of the scene's spawners (their seats as the scene
//! gives them: seat 0 drives or pilots, the others ride; ground vehicles as the jeep, or the tank for class 2, boats
//! as the patrol boat, helicopters and aeroplanes with the CW8 defaults). `--danger` adds a few random danger circles
//! (800 m^2 .. 60 m radius, every mode but boats); `--budget` plans in slices of B work units, as a host would.
//! Prints the plan time (median, p95), the search work, the legs, which modes the plans used and the failures.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use causeway_format::scene::{SEAT_PARACHUTE, SiteKind};
use causeway_format::{Domain, SceneView};
use causeway_runtime::air::{HeliSpec, PlaneSpec};
use causeway_runtime::multimodal::{
    Agent, AirSet, Danger, MmEnv, MmOptions, MmPlanner, Mode, NoDanger, PlanRequest, Refine, Reservations, SeatInfo,
    SeatRole, Start, Vehicle, VehicleKind, Zone, ZoneDanger,
};
use causeway_runtime::vehicle::VehicleSpec;
use causeway_runtime::{AgentClassId, World};

fn stats(name: &str, unit: &str, v: &mut [f64]) {
    if v.is_empty() {
        println!("{name}: n=0");
        return;
    }
    v.sort_by(f64::total_cmp);
    let q = |f: f64| v[((v.len() - 1) as f64 * f).round() as usize];
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    println!(
        "{name}: n={} min={:.3} median={:.3} mean={:.3} p95={:.3} max={:.3} {unit}",
        v.len(),
        v[0],
        q(0.5),
        mean,
        q(0.95),
        v[v.len() - 1]
    );
}

/// The vehicles of a scene's spawners.
fn vehicles(scene: &SceneView<'_>, w: &World<'_>) -> Vec<Vehicle> {
    let mut out = Vec::new();
    for site in scene.sites.iter() {
        if SiteKind::from_u8(site.kind) != Some(SiteKind::VehicleSpawner) {
            continue;
        }
        let Some(c) = w.class(AgentClassId(site.class)) else { continue };
        let kind = match Domain::from_u8(c.domain) {
            Some(Domain::GroundVehicle) => {
                VehicleKind::Ground(if site.class == 2 { VehicleSpec::TANK } else { VehicleSpec::JEEP })
            }
            Some(Domain::Boat) => VehicleKind::Boat(VehicleSpec::RHIB),
            Some(Domain::RotaryWing) => VehicleKind::Heli(HeliSpec::default()),
            Some(Domain::FixedWing) => VehicleKind::Plane(PlaneSpec::for_class(&c)),
            _ => continue,
        };
        let mut seats = Vec::new();
        for k in 0..site.seat_count {
            let Some(s) = scene.seats.get((site.seat_first + k) as usize) else { continue };
            seats.push(SeatInfo {
                index: s.seat,
                role: if s.seat == 0 { SeatRole::Driver } else { SeatRole::Passenger },
                entry: s.entry.map(|v| v as f64),
                exit: s.exit.map(|v| v as f64),
                radius: s.radius as f64,
                occupant: None,
                parachute: s.flags & SEAT_PARACHUTE != 0,
            });
        }
        if seats.is_empty() {
            seats.push(SeatInfo {
                index: 0,
                role: SeatRole::Driver,
                entry: [0.0, 2.0, 0.0],
                exit: [0.0, 2.0, 0.0],
                radius: 3.0,
                occupant: None,
                parachute: matches!(kind, VehicleKind::Heli(_) | VehicleKind::Plane(_)),
            });
        }
        out.push(Vehicle {
            id: site.id,
            class: AgentClassId(site.class),
            kind,
            team: 0,
            pos: site.pos.map(|v| v as f64),
            yaw: site.yaw as f64,
            vel: [0.0; 3],
            alive: true,
            seats,
        });
    }
    out
}

fn run(args: &[String]) -> Result<(), String> {
    let opt = |f: &str| args.iter().position(|a| a == f).and_then(|k| args.get(k + 1)).cloned();
    let num = |f: &str, d: u64| opt(f).map_or(Ok(d), |v| v.parse::<u64>().map_err(|e| e.to_string()));
    let queries = num("--queries", 50)? as usize;
    let seed = num("--seed", 1)?;
    let budget = num("--budget", 0)?;
    let verbose = args.iter().any(|a| a == "--verbose");
    let file = args.first().filter(|a| !a.starts_with("--")).cloned().ok_or("no .cwnav given")?;
    let bytes = std::fs::read(&file).map_err(|e| format!("{file}: {e}"))?;
    let t = Instant::now();
    let w = World::load(&bytes).map_err(|e| e.to_string())?;
    let load_ms = t.elapsed().as_secs_f64() * 1000.0;
    let t = Instant::now();
    let air = AirSet::load(&w);
    println!("load {load_ms:.1} ms, air fields {:.1} ms, {} bytes", t.elapsed().as_secs_f64() * 1000.0, bytes.len());
    let scene_bytes = match opt("--scene") {
        Some(p) => Some(std::fs::read(&p).map_err(|e| format!("{p}: {e}"))?),
        None => None,
    };
    let vs = match &scene_bytes {
        Some(b) => vehicles(&SceneView::open(b).map_err(|e| e.to_string())?, &w),
        None => Vec::new(),
    };
    let mut by_kind: BTreeMap<&str, usize> = BTreeMap::new();
    for v in &vs {
        *by_kind.entry(v.kind.mode().name()).or_default() += 1;
    }
    println!("vehicles: {} {by_kind:?}", vs.len());
    let foot = w
        .classes()
        .iter()
        .find(|c| Domain::from_u8(c.domain) == Some(Domain::Foot))
        .map(|c| AgentClassId(c.id))
        .ok_or("no foot class")?;
    let mut polys = w.polys(foot);
    if polys.is_empty() {
        return Err("no foot polygons".into());
    }
    // Queries on the foot class's largest island (rooftops and walled-in pockets are islands of their own: a plan
    // there fails whatever the vehicles), unless --any-island.
    if !args.iter().any(|a| a == "--any-island") {
        let mut count: BTreeMap<u32, usize> = BTreeMap::new();
        for &p in &polys {
            *count.entry(w.island(p).unwrap_or(u32::MAX)).or_default() += 1;
        }
        let main = count.iter().max_by_key(|(k, n)| (**n, std::cmp::Reverse(**k))).map(|(k, _)| *k);
        polys.retain(|&p| Some(w.island(p).unwrap_or(u32::MAX)) == main);
        println!("foot islands: {}, the largest has {} polygons", count.len(), polys.len());
    }
    let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut rnd = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state >> 11
    };
    let mut zones = Vec::new();
    if args.iter().any(|a| a == "--danger") {
        for _ in 0..6 {
            let p = w.poly_center(polys[(rnd() % polys.len() as u64) as usize]).unwrap_or([0.0; 3]);
            let r = 16.0 + (rnd() % 45) as f64;
            let mut z = Zone::circle([p[0] as f64, p[1] as f64], r, 2000 + (rnd() % 6000) as u32);
            z.cost[Mode::Boat.index()] = 0;
            zones.push(z);
        }
    }
    let zd = ZoneDanger::new(zones);
    let danger: &dyn Danger = if zd.zones.is_empty() { &NoDanger } else { &zd };
    let env = MmEnv::new(&air, danger);
    let res = Reservations::new();
    let refine = match opt("--refine").as_deref() {
        Some("none") => Refine::None,
        Some("all") => Refine::All,
        _ => Refine::First,
    };
    let (mut plan_ms, mut work, mut legs, mut eta, mut dist) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut setup_ms = Vec::new();
    let mut used: BTreeMap<String, usize> = BTreeMap::new();
    let mut failed: BTreeMap<String, usize> = BTreeMap::new();
    let mut tries = 0;
    while plan_ms.len() < queries && tries < queries * 200 {
        tries += 1;
        let (pa, pb) = (polys[(rnd() % polys.len() as u64) as usize], polys[(rnd() % polys.len() as u64) as usize]);
        let (Some(a), Some(b)) = (w.poly_center(pa), w.poly_center(pb)) else { continue };
        let d = (((a[0] - b[0]) as f64).powi(2) + ((a[1] - b[1]) as f64).powi(2)).sqrt();
        if d < 100.0 {
            continue;
        }
        let req = PlanRequest {
            agent: Agent::new(1, 1, foot),
            start: Start::Foot(a.map(|v| v as f64)),
            goal: b.map(|v| v as f64),
            now_ms: 0,
            vehicles: vs.clone(),
            options: MmOptions { refine, use_danger: !zd.zones.is_empty(), ..MmOptions::default() },
        };
        let t = Instant::now();
        let r = MmPlanner::new(&w, &env, &res, req).and_then(|mut p| {
            setup_ms.push(t.elapsed().as_secs_f64() * 1000.0);
            if budget == 0 {
                p.run(&w)
            } else {
                loop {
                    if let Some(r) = p.step(&w, budget) {
                        break r;
                    }
                }
            }
        });
        let ms = t.elapsed().as_secs_f64() * 1000.0;
        plan_ms.push(ms);
        dist.push(d);
        match r {
            Ok(p) => {
                work.push(p.work as f64);
                legs.push(p.legs.len() as f64);
                eta.push(p.eta);
                let m: Vec<&str> = p.legs.iter().map(|l| l.mode.name()).collect();
                if verbose {
                    println!("{a:?} -> {b:?} ({d:.0} m): {ms:.2} ms, eta {:.1} s, {}", p.eta, m.join("+"));
                }
                let mut kinds: Vec<&str> = m.clone();
                kinds.sort_unstable();
                kinds.dedup();
                *used.entry(kinds.join("+")).or_default() += 1;
            }
            Err(e) => {
                if verbose {
                    println!("{a:?} -> {b:?} ({d:.0} m): {ms:.2} ms, {e:?}");
                }
                let same = if w.island(pa) == w.island(pb) { "same island" } else { "other island" };
                *failed.entry(format!("{e:?} ({same})")).or_default() += 1;
            }
        }
    }
    println!("queries: {} (failed {failed:?})", plan_ms.len());
    println!("modes used: {used:?}");
    stats("plan", "ms", &mut plan_ms);
    stats("setup (MmPlanner::new)", "ms", &mut setup_ms);
    stats("work", "units", &mut work);
    stats("legs", "per plan", &mut legs);
    stats("eta", "s", &mut eta);
    stats("distance", "m (straight)", &mut dist);
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("cwmbench: {e}");
            ExitCode::FAILURE
        }
    }
}
