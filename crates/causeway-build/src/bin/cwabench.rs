//! `cwabench`: air layer timings and the overhang measurement (round CW8).
//!
//! ```text
//! cwabench [<file.cwscene>] [--overhangs] [--add-plane] [--pairs N] [--seed S] [--threads N]
//!          [--weight W] [--threat-weight W] [--plan-cell M] [--threat-cost C] [--hybrid] [--threat-range M] [--exposure-cost C]
//!
//! `--hybrid` (round CW8b): per route 1-3 synthetic threats (range `--threat-range`, 400 m by default, eye 3 m over the solid top) placed 80 m
//! beside the transit route; the hybrid planner's time to the first plan, its refinement time and expansions, the
//! height over the floor inside the threats' ranges and outside their ramps, against a pure threatened plan with
//! the same exposure.
//! ```
//!
//! Bakes the air layer of the scene alone (`causeway_build::air::bake_air`; time, `AIRF` bytes, tiles, cells,
//! spots, lanes, drops), then plans `N` random helicopter routes (start and goal 20 m over the floor inside the
//! scene's bounds, threatened and transit alternately) and `N` random aeroplane routes (cruise height, random
//! headings), and prints their times. `--add-plane` adds the air scenes' aeroplane class (id 5) to a scene without
//! one (BFBC2 levels have no fixed-wing spawner). `--overhangs`: the overhang measurement of every air class over
//! the whole scene, rasterised again tile by tile (time and counts). Without a file the `air_valley` scene is used.

use std::process::ExitCode;
use std::time::Instant;

use causeway_build::acorpus;
use causeway_build::air::field::{bounds, scene_tris};
use causeway_build::air::measure::measure_overhangs_scene;
use causeway_build::air::{AirParams, bake_air};
use causeway_format::scene::{Scene, SceneView};
use causeway_format::{Domain, NavData, NavView};
use causeway_runtime::air::dubins3::Pose3;
use causeway_runtime::air::{
    AirField, HeliLayer, HeliPlanner, HeliSpec, HybridPlanner, HybridSpec, PlaneLayer, PlaneSpec, Threat, ThreatSite,
    ThreatZones,
};
use causeway_runtime::vehicle::fmath::TWO_PI;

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

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn run(args: &[String]) -> Result<(), String> {
    let opt = |f: &str| args.iter().position(|a| a == f).and_then(|k| args.get(k + 1)).cloned();
    let num = |f: &str, d: u64| opt(f).map_or(Ok(d), |v| v.parse::<u64>().map_err(|e| e.to_string()));
    let pairs = num("--pairs", 50)? as usize;
    let seed = num("--seed", 1)?;
    let threads = num("--threads", 1)? as usize;
    let file = args.iter().find(|a| a.ends_with(".cwscene")).cloned();
    let mut scene: Scene = match &file {
        Some(f) => {
            let b = std::fs::read(f).map_err(|e| format!("{f}: {e}"))?;
            SceneView::open(&b).map_err(|e| e.to_string())?.to_owned_scene()
        }
        None => acorpus::air_valley(),
    };
    if args.iter().any(|a| a == "--add-plane") && !scene.classes.iter().any(|c| c.domain == Domain::FixedWing as u8) {
        let mut p = acorpus::plane_class();
        let used: Vec<u16> = scene.classes.iter().flat_map(|c| [c.id, c.layer]).collect();
        let id = (5..u16::MAX).find(|i| !used.contains(i)).ok_or("no free class id")?;
        p.id = id;
        p.layer = id;
        p.origin_mm = scene.classes.first().map_or([0; 3], |c| c.origin_mm);
        scene.classes.push(p);
    }
    let bytes = scene.to_bytes();
    let sv = SceneView::open(&bytes).map_err(|e| e.to_string())?;
    let t0 = Instant::now();
    let (air, report) = bake_air(&sv, threads);
    let bake_ms = t0.elapsed().as_secs_f64() * 1000.0;
    println!("air bake: {bake_ms:.1} ms ({threads} thread(s)); {}", report.line());
    println!("AIRF hash: {}", causeway_format::hash::hex(&causeway_format::hash::hash128(&air.encode())));
    let tris = scene_tris(&sv);
    let b = bounds(&sv, &tris).ok_or("empty scene")?;
    println!(
        "scene bounds: x {:.0}..{:.0} y {:.0}..{:.0} z {:.0}..{:.0}",
        b.lo[0], b.hi[0], b.lo[1], b.hi[1], b.lo[2], b.hi[2]
    );
    let nav = NavData { classes: scene.classes.clone(), air, ..NavData::default() }.to_bytes();
    let v = NavView::open(&nav).map_err(|e| e.to_string())?;
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let point =
        |rng: &mut Rng| [b.lo[0] + rng.next() * (b.hi[0] - b.lo[0]), b.lo[1] + rng.next() * (b.hi[1] - b.lo[1])];
    for c in scene.classes.iter().filter(|c| AirParams::of(c).is_some()) {
        let f = AirField::new(&v, c.id).map_err(|e| format!("{e:?}"))?;
        println!(
            "class {} ({}): field {} x {} cells of {} m, {} spots, {} lanes, {} drops, ceiling {:.0} m",
            c.id,
            c.name_str(),
            f.width(),
            f.height(),
            f.cell(),
            f.spots.len(),
            f.lanes.len(),
            f.drops.len(),
            f.ceiling()
        );
        let (mut times, mut exps, mut lens) = (Vec::new(), Vec::new(), Vec::new());
        let (mut agl_low, mut agl_high) = (Vec::new(), Vec::new());
        let (mut t_low, mut t_high) = (Vec::new(), Vec::new());
        let mut fails = 0;
        if c.domain == Domain::RotaryWing as u8 {
            let mut spec = HeliSpec::default();
            if let Some(w) = opt("--weight") {
                spec.weight = w.parse().map_err(|e| format!("{e}"))?;
            }
            if let Some(w) = opt("--threat-weight") {
                spec.threat_weight = w.parse().map_err(|e| format!("{e}"))?;
            }
            if let Some(w) = opt("--plan-cell") {
                spec.plan_cell_m = w.parse().map_err(|e| format!("{e}"))?;
            }
            if let Some(w) = opt("--threat-cost") {
                spec.threat_band_cost = w.parse().map_err(|e| format!("{e}"))?;
            }
            let t = Instant::now();
            let layer = HeliLayer::new(&f, &spec);
            println!("  heli layer: {:.1} ms ({} x {} blocks)", t.elapsed().as_secs_f64() * 1000.0, layer.cw, layer.ch);
            for i in 0..pairs {
                let (p, q) = (point(&mut rng), point(&mut rng));
                let a = [p[0], p[1], f.floor_z(p[0], p[1]) + 20.0];
                let g = [q[0], q[1], f.floor_z(q[0], q[1]) + 20.0];
                let threat = if i % 2 == 0 { Threat::Threatened } else { Threat::Transit };
                let t = Instant::now();
                match HeliPlanner::new(&layer, a, g, threat, spec).and_then(|mut s| s.run(&layer)) {
                    Ok(plan) => {
                        let ms = t.elapsed().as_secs_f64() * 1000.0;
                        times.push(ms);
                        if threat == Threat::Threatened {
                            t_low.push(ms)
                        } else {
                            t_high.push(ms)
                        }
                        exps.push(plan.expansions as f64);
                        lens.push(plan.length());
                        let agl = plan.points.iter().map(|q| q.pos[2] - f.floor_z(q.pos[0], q.pos[1])).sum::<f64>()
                            / plan.points.len() as f64;
                        if threat == Threat::Threatened { agl_low.push(agl) } else { agl_high.push(agl) }
                    }
                    Err(e) => {
                        fails += 1;
                        println!("  route {i} ({threat:?}): {e:?} {a:.0?} -> {g:.0?}");
                    }
                }
            }
        } else {
            let spec = PlaneSpec::for_class(c);
            let t = Instant::now();
            let layer = PlaneLayer::new(&f, spec);
            println!(
                "  plane layer: {:.1} ms ({} x {} blocks)",
                t.elapsed().as_secs_f64() * 1000.0,
                layer.cw,
                layer.ch
            );
            let mut violations = 0;
            for i in 0..pairs {
                let (p, q) = (point(&mut rng), point(&mut rng));
                let (ya, yb) = (rng.next() * TWO_PI, rng.next() * TWO_PI);
                let za = layer.cruise_z(p[0], p[1]).ok_or("outside")?;
                let zb = layer.cruise_z(q[0], q[1]).ok_or("outside")?;
                let t = Instant::now();
                match layer.plan(Pose3 { pos: [p[0], p[1], za], yaw: ya }, Pose3 { pos: [q[0], q[1], zb], yaw: yb }) {
                    Ok(path) => {
                        times.push(t.elapsed().as_secs_f64() * 1000.0);
                        lens.push(path.length());
                        exps.push(path.points.len() as f64);
                        violations += path.violations;
                    }
                    Err(e) => {
                        fails += 1;
                        println!("  route {i}: {e:?}");
                    }
                }
            }
            println!("  curves still under the floor: {violations}");
        }
        println!("  routes: {} planned, {fails} failed", times.len());
        stats("  plan time", "ms", &mut times);
        stats(if c.domain == Domain::RotaryWing as u8 { "  expansions" } else { "  samples" }, "", &mut exps);
        stats("  length", "m", &mut lens);
        stats("  plan time, threatened", "ms", &mut t_low);
        stats("  plan time, transit", "ms", &mut t_high);
        stats("  mean height over the floor, threatened", "m", &mut agl_low);
        stats("  mean height over the floor, transit", "m", &mut agl_high);
    }
    if args.iter().any(|a| a == "--hybrid") {
        for c in scene.classes.iter().filter(|c| c.domain == Domain::RotaryWing as u8) {
            let f = AirField::new(&v, c.id).map_err(|e| format!("{e:?}"))?;
            let range: f64 = opt("--threat-range").map_or(Ok(400.0), |v| v.parse().map_err(|e| format!("{e}")))?;
            let ec: u32 = opt("--exposure-cost").map_or(Ok(4000), |v| v.parse().map_err(|e| format!("{e}")))?;
            hybrid_bench(&f, &b, pairs, seed, range, ec);
        }
    }
    if args.iter().any(|a| a == "--overhangs") {
        for c in scene.classes.iter().filter(|c| AirParams::of(c).is_some()) {
            let t = Instant::now();
            let r = measure_overhangs_scene(&sv, c, threads);
            println!("overhangs, class {} ({:.1} s): {}", c.id, t.elapsed().as_secs_f64(), r.line());
        }
    }
    Ok(())
}

/// The hybrid planner on random routes with synthetic threats beside them (see the module doc).
fn hybrid_bench(
    f: &AirField<'_>,
    b: &causeway_build::air::field::Bounds,
    pairs: usize,
    seed: u64,
    range_m: f64,
    exposure_cost: u32,
) {
    let mut zone_t = Vec::new();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(f, &spec);
    let hs = HybridSpec::default();
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5151 | 1);
    let (mut first, mut refine, mut total, mut exps, mut pure_t) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut agl_in, mut agl_out, mut pure_in, mut stretches) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut fails, mut pure_fails) = (0, 0);
    let point =
        |rng: &mut Rng| [b.lo[0] + rng.next() * (b.hi[0] - b.lo[0]), b.lo[1] + rng.next() * (b.hi[1] - b.lo[1])];
    for i in 0..pairs {
        let (p, q) = (point(&mut rng), point(&mut rng));
        let a = [p[0], p[1], f.floor_z(p[0], p[1]) + spec.cruise_m];
        let g = [q[0], q[1], f.floor_z(q[0], q[1]) + spec.cruise_m];
        // Threats beside the transit route.
        let Ok(tr) = HeliPlanner::new(&layer, a, g, Threat::Transit, spec).and_then(|mut s| s.run(&layer)) else {
            fails += 1;
            continue;
        };
        let k = 1 + i % 3;
        let n = tr.points.len();
        let threats: Vec<ThreatSite> = (0..k)
            .map(|j| {
                let pt = &tr.points[(n - 1) * (j + 1) / (k + 1)];
                let side = if (i + j) % 2 == 0 { 1.0 } else { -1.0 };
                let (s, c) = causeway_runtime::vehicle::fmath::sin_cos(pt.yaw);
                let (x, y) = (pt.pos[0] - s * 80.0 * side, pt.pos[1] + c * 80.0 * side);
                let top = f.top_z(x, y).unwrap_or(pt.pos[2] - spec.cruise_m);
                ThreatSite { pos: [x, y, top + 3.0], range_m, cost: exposure_cost }
            })
            .collect();
        let tz = Instant::now();
        let z = ThreatZones::new(f, threats.clone(), spec.cruise_m, hs);
        zone_t.push(tz.elapsed().as_secs_f64() * 1000.0);
        let t0 = Instant::now();
        let Ok(mut h) = HybridPlanner::new(&layer, a, g, &z, spec) else {
            fails += 1;
            continue;
        };
        first.push(t0.elapsed().as_secs_f64() * 1000.0);
        let t1 = Instant::now();
        h.run(&layer);
        refine.push(t1.elapsed().as_secs_f64() * 1000.0);
        total.push(t0.elapsed().as_secs_f64() * 1000.0);
        exps.push(h.stretches().iter().map(|s| s.expansions as f64).sum::<f64>());
        stretches.push(h.stretches().len() as f64);
        let near = |pos: [f64; 3], extra: f64| {
            threats
                .iter()
                .any(|t| ((t.pos[0] - pos[0]).powi(2) + (t.pos[1] - pos[1]).powi(2)).sqrt() <= t.range_m + extra)
        };
        let pts = h.points();
        let mean = |v: &[f64]| if v.is_empty() { None } else { Some(v.iter().sum::<f64>() / v.len() as f64) };
        let ins: Vec<f64> =
            pts.iter().filter(|q| near(q.pos, 0.0)).map(|q| q.pos[2] - f.floor_z(q.pos[0], q.pos[1])).collect();
        let outs: Vec<f64> =
            pts.iter().filter(|q| !near(q.pos, hs.ramp_m)).map(|q| q.pos[2] - f.floor_z(q.pos[0], q.pos[1])).collect();
        agl_in.extend(mean(&ins));
        agl_out.extend(mean(&outs));
        // The same route flown threatened all the way, with the same exposure.
        let t2 = Instant::now();
        match HeliPlanner::new(&layer, a, g, Threat::Threatened, spec).and_then(|s| s.with_exposure(&z).run(&layer)) {
            Ok(pp) => {
                pure_t.push(t2.elapsed().as_secs_f64() * 1000.0);
                let ins: Vec<f64> = pp
                    .points
                    .iter()
                    .filter(|q| near(q.pos, 0.0))
                    .map(|q| q.pos[2] - f.floor_z(q.pos[0], q.pos[1]))
                    .collect();
                pure_in.extend(mean(&ins));
            }
            Err(_) => pure_fails += 1,
        }
    }
    println!(
        "hybrid: {} routes, {fails} failed (transit), 1-3 threats of {range_m:.0} m each, exposure {exposure_cost} per mille",
        first.len()
    );
    stats("  threat zones (shadow maps) built", "ms", &mut zone_t);
    stats("  time to first plan", "ms", &mut first);
    stats("  refinement time", "ms", &mut refine);
    stats("  first plan + refinement", "ms", &mut total);
    stats("  refinement expansions", "", &mut exps);
    stats("  stretches", "", &mut stretches);
    stats("  mean height over the floor inside ranges", "m", &mut agl_in);
    stats("  mean height over the floor outside ranges + ramp", "m", &mut agl_out);
    println!("pure threatened with the same exposure: {pure_fails} failed");
    stats("  plan time", "ms", &mut pure_t);
    stats("  mean height over the floor inside ranges", "m", &mut pure_in);
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("cwabench: {e}");
            ExitCode::FAILURE
        }
    }
}
