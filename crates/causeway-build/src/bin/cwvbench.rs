//! `cwvbench`: ground vehicle planning timings (round CW6).
//!
//! ```text
//! cwvbench [<file.cwnav>] [--routes N] [--class ID] [--spec NAME] [--seed S] [--windows W] [--verbose]
//!          [--horizon M] [--rings N] [--band M] [--cap N] [--margin M] [--pitch M] [--reach M] [--radius M]
//! ```
//!
//! Picks `N` random routes (start and goal polygon centres on one island of the class, 40 m or more apart, random
//! headings; deterministic from the seed) and drives each window by window as a host would (plan, follow to where
//! less than `replan_m` is left, plan again), up to `W` windows (60). Prints the plan time of the first window (what a
//! bot waits for), of every window, the whole route's planning time, expansions, windows per route and how many
//! routes reached their goal (and, for the others, why they stopped and how far from the goal; `--verbose` prints
//! each such route's windows). The options after the first line override the planner's options and the spec's
//! lattice for experiments. Without a file the `long_road` vehicle scene is baked and used. A boat class (round CW7)
//! defaults to the `rhib` spec and `VehiclePlanOptions::boat`.

use std::process::ExitCode;
use std::time::Instant;

use causeway_build::{BakeOptions, bake, vcorpus};
use causeway_format::Domain;
use causeway_runtime::vehicle::fmath::PI;
use causeway_runtime::vehicle::{Pose, Status, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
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

fn fmt(p: [f32; 3]) -> String {
    format!("({:.1}, {:.1}, {:.1})", p[0], p[1], p[2])
}

fn run(args: &[String]) -> Result<(), String> {
    let opt = |f: &str| args.iter().position(|a| a == f).and_then(|k| args.get(k + 1)).cloned();
    let num = |f: &str, d: u64| opt(f).map_or(Ok(d), |v| v.parse::<u64>().map_err(|e| e.to_string()));
    let routes = num("--routes", 50)? as usize;
    let class = AgentClassId(num("--class", 1)? as u16);
    let seed = num("--seed", 1)?;
    let file = args.first().filter(|a| !a.starts_with("--")).cloned();
    let bytes = match &file {
        Some(p) => std::fs::read(p).map_err(|e| format!("{p}: {e}"))?,
        None => bake(&vcorpus::long_road().to_bytes(), BakeOptions::default()).map_err(|e| e.to_string())?.0,
    };
    let t = Instant::now();
    let w = World::load(&bytes).map_err(|e| e.to_string())?;
    println!("load {:.1} ms, {} bytes", t.elapsed().as_secs_f64() * 1000.0, bytes.len());
    // A boat class (round CW7) plans with DICE's patrol boat and the boat options by default.
    let boat = w.class(class).is_some_and(|c| Domain::from_u8(c.domain) == Some(Domain::Boat));
    let spec_name = opt("--spec").unwrap_or_else(|| {
        if boat {
            "rhib".into()
        } else if class.0 == 2 {
            "tank".into()
        } else {
            "jeep".into()
        }
    });
    let mut spec = VehicleSpec::by_name(&spec_name).ok_or(format!("unknown spec {spec_name}"))?;
    if let Some(v) = opt("--pitch") {
        spec.kind.pitch = v.parse::<f64>().map_err(|e| e.to_string())?;
    }
    if let Some(v) = opt("--reach") {
        spec.kind.reach = v.parse::<f64>().map_err(|e| e.to_string())?;
    }
    if let Some(v) = opt("--radius") {
        spec.kind.radius = v.parse::<f64>().map_err(|e| e.to_string())?;
    }
    let mut opts = if boat { VehiclePlanOptions::boat() } else { VehiclePlanOptions::default() };
    if let Some(v) = opt("--margin") {
        opts.margin = Some(v.parse::<f64>().map_err(|e| e.to_string())?);
    }
    if let Some(v) = opt("--rings") {
        opts.rings = v.parse::<usize>().map_err(|e| e.to_string())?;
    }
    if let Some(v) = opt("--band") {
        opts.hybrid.corridor_m = v.parse::<f64>().map_err(|e| e.to_string())?;
    }
    if let Some(v) = opt("--cap") {
        opts.hybrid.max_expansions = v.parse::<u32>().map_err(|e| e.to_string())?;
    }
    if let Some(h) = opt("--horizon") {
        opts.horizon_m = h.parse::<f64>().map_err(|e| e.to_string())?;
    }
    let polys = w.polys(class);
    println!("class {}: {} polys, spec {} (kind {:?})", class.0, polys.len(), spec.name, spec.kind.kind);
    if polys.is_empty() {
        return Err("no polygons for the class".into());
    }
    let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut rnd = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state >> 11
    };
    let (mut first_ms, mut window_ms, mut route_ms, mut exps, mut nwin, mut dist) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut reached, mut failed, mut tries) = (0usize, 0usize, 0usize);
    let mut shots = 0usize;
    let mut short: Vec<f64> = Vec::new();
    let mut squeezed = 0usize;
    let max_windows = num("--windows", 60)? as usize;
    let verbose = args.iter().any(|a| a == "--verbose");
    let mut why: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    while route_ms.len() < routes && tries < routes * 200 {
        tries += 1;
        let (pa, pb) = (polys[(rnd() % polys.len() as u64) as usize], polys[(rnd() % polys.len() as u64) as usize]);
        let (ya, yb) = ((rnd() % 3600) as f64 / 3600.0 * 2.0 * PI - PI, (rnd() % 3600) as f64 / 3600.0 * 2.0 * PI - PI);
        if w.island(pa) != w.island(pb) {
            continue;
        }
        let (Some(a), Some(b)) = (w.poly_center(pa), w.poly_center(pb)) else { continue };
        let d = (((a[0] - b[0]) as f64).powi(2) + ((a[1] - b[1]) as f64).powi(2)).sqrt();
        if d < 40.0 {
            continue;
        }
        let goal = Pose { pos: [b[0] as f64, b[1] as f64, b[2] as f64], yaw: yb };
        let mut at = Pose { pos: [a[0] as f64, a[1] as f64, a[2] as f64], yaw: ya };
        let mut v = 0.0;
        let mut total = 0.0;
        let mut ok = false;
        let mut k_win = 0;
        let mut reason = String::from("window cap");
        let mut trace = String::new();
        for win in 0..max_windows {
            let t = Instant::now();
            let r = VehiclePlanner::new(&w, class, spec, at, v, goal, opts.clone()).and_then(|mut p| p.run(&w));
            let ms = t.elapsed().as_secs_f64() * 1000.0;
            total += ms;
            window_ms.push(ms);
            if win == 0 {
                first_ms.push(ms);
            }
            k_win = win + 1;
            let p = match r {
                Ok(p) => p,
                Err(e) => {
                    reason = format!("{e:?}");
                    break;
                }
            };
            trace.push_str(&format!(
                " [{:?} exp={} shot={} at=({:.0},{:.0}) end=({:.0},{:.0})]",
                p.status,
                p.expansions,
                p.shot,
                at.pos[0],
                at.pos[1],
                p.points.last().map_or(0.0, |q| q.pos[0]),
                p.points.last().map_or(0.0, |q| q.pos[1])
            ));
            exps.push(p.expansions as f64);
            if p.shot {
                shots += 1;
            }
            if p.squeezed {
                squeezed += 1;
            }
            if p.reaches_goal {
                ok = true;
                break;
            }
            if p.status == Status::None || p.points.len() < 2 {
                reason = format!("{:?} window, {} points", p.status, p.points.len());
                break;
            }
            let k = (0..p.points.len())
                .find(|&k| p.needs_replan(p.points[k].pos, opts.replan_m))
                .unwrap_or(p.points.len() - 1)
                .clamp(1, p.points.len() - 1);
            let q = p.points[k];
            let moved = ((q.pos[0] - at.pos[0]).powi(2) + (q.pos[1] - at.pos[1]).powi(2)).sqrt();
            at = Pose { pos: q.pos, yaw: q.yaw };
            v = q.speed;
            if moved < 0.5 {
                reason = "stuck (moved < 0.5 m)".into();
                break;
            }
        }
        route_ms.push(total);
        nwin.push(k_win as f64);
        dist.push(d);
        let left = ((at.pos[0] - goal.pos[0]).powi(2) + (at.pos[1] - goal.pos[1]).powi(2)).sqrt();
        if ok {
            reached += 1;
        } else {
            failed += 1;
            short.push(left);
            if verbose {
                println!("route {} -> {} ({d:.0} m, ended {left:.1} m away): {reason}:{trace}", fmt(a), fmt(b));
            }
            *why.entry(reason).or_default() += 1;
        }
    }
    println!(
        "routes: {} ({} reached the goal, {} stopped short), {} windows ended with a shot",
        route_ms.len(),
        reached,
        failed,
        shots
    );
    println!("windows planned squeezed (clearance disc only): {squeezed}");
    for (k, v) in &why {
        println!("stopped short: {v} x {k}");
    }
    stats("stopped_short_distance_left", "m", &mut short);
    stats("first_window", "ms", &mut first_ms);
    stats("window", "ms", &mut window_ms);
    stats("route_total", "ms", &mut route_ms);
    stats("expansions", "per window", &mut exps);
    stats("windows", "per route", &mut nwin);
    stats("route_distance", "m (straight)", &mut dist);
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("cwvbench: {e}");
            ExitCode::FAILURE
        }
    }
}
