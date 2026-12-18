//! `cwtool`: bake and inspect causeway files.
//!
//! ```text
//! cwtool corpus <dir>                          write the synthetic corpus as <dir>/<name>.cwscene
//! cwtool bake <in.cwscene> <out.cwnav> [--threads N] [--foot-jump-mm N]
//! cwtool json <file> [--full]                  .cwscene / .cwnav -> JSON on stdout
//! cwtool obj <file> [--spans]                  .cwscene / .cwnav -> OBJ on stdout
//! cwtool check <file>                          validate, print a one-line summary
//! cwtool bench [--runs N] [--threads N]        bake every corpus scene N times, print min / median ms
//! cwtool qbench [<file.cwnav>] [--grid M] [--pairs N] [--threads N] [--class ID] [--seed S]
//!                                              query timings: nearest, A*, HPA*, raycast (synthetic M m grid
//!                                              baked first when no file is given)
//! cwtool dynbench <in.cwscene> [--nav <baked.cwnav>] [--threads N] [--no-verify] [--churn N]
//!                                              destruction scenarios (a wall with a breach link, the largest
//!                                              collapsing object, the part carrying the most walkable area):
//!                                              rebuild and swap times, memory, and (unless --no-verify) the
//!                                              rebuilt world against a fresh bake of the same part states
//! cwtool tbench [<in.cwscene>] [--threads N] [--runs N] [--out <file.cwnav>]
//!                                              the tactical layer (round CW11): bake time split (total,
//!                                              visibility field + cover, tactical bake), TACT bytes and counts,
//!                                              and whether the runs' bytes are identical (the tactical corpus
//!                                              scene when no file is given)
//! ```

use std::process::ExitCode;

use causeway_build::{BakeOptions, BakeTimes, bake, bake_timed, corpus, tcorpus};
use causeway_format::debug::{nav_to_json, nav_to_obj, scene_to_json, scene_to_obj};
use causeway_format::{NavView, SceneView, nav, scene};

fn usage() -> ExitCode {
    eprintln!(
        "usage: cwtool corpus <dir> | bake <in.cwscene> <out.cwnav> [--threads N] [--foot-jump-mm N] | json <file> [--full] | \
         obj <file> [--spans] | check <file> | bench [--runs N] [--threads N] | \
         qbench [<file.cwnav>] [--grid M] [--pairs N] [--threads N] [--class ID] [--seed S] | \
         dynbench <in.cwscene> [--nav <file.cwnav>] [--threads N] [--no-verify] [--churn N] |          tbench [<in.cwscene>] [--threads N] [--runs N] [--out <file.cwnav>]"
    );
    ExitCode::from(2)
}

fn read(p: &str) -> Result<Vec<u8>, String> {
    std::fs::read(p).map_err(|e| format!("{p}: {e}"))
}

fn run(args: &[String]) -> Result<(), String> {
    let flag = |f: &str| args.iter().any(|a| a == f);
    let num = |f: &str, d: usize| -> Result<usize, String> {
        args.iter()
            .position(|a| a == f)
            .and_then(|k| args.get(k + 1))
            .map_or(Ok(d), |v| v.parse::<usize>())
            .map_err(|e| e.to_string())
    };
    match args.first().map(String::as_str) {
        Some("bench") => {
            let (runs, threads) = (num("--runs", 5)?.max(1), num("--threads", 1)?);
            for (name, s) in corpus::all() {
                let sb = s.to_bytes();
                let mut ms: Vec<f64> = Vec::with_capacity(runs);
                let mut line = String::new();
                for _ in 0..runs {
                    let t = std::time::Instant::now();
                    let (bytes, r) = bake(&sb, BakeOptions { threads }).map_err(|e| format!("{name}: {e}"))?;
                    ms.push(t.elapsed().as_secs_f64() * 1000.0);
                    line = format!("{} bytes, {} tiles, {} polys", bytes.len(), r.tiles, r.polys);
                }
                ms.sort_by(f64::total_cmp);
                println!(
                    "{name}: min {:.1} ms, median {:.1} ms ({runs} runs, {threads} threads; {line})",
                    ms[0],
                    ms[ms.len() / 2]
                );
            }
        }
        Some("qbench") => qbench(args, &num)?,
        Some("dynbench") => dynbench(args, &num)?,
        Some("tbench") => tbench(args, &num)?,
        Some("corpus") => {
            let dir = args.get(1).ok_or("missing <dir>")?;
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
            for (name, s) in corpus::all() {
                let p = format!("{dir}/{name}.cwscene");
                std::fs::write(&p, s.to_bytes()).map_err(|e| format!("{p}: {e}"))?;
                println!("{p}");
            }
        }
        Some("bake") => {
            let (i, o) = (args.get(1).ok_or("missing <in>")?, args.get(2).ok_or("missing <out>")?);
            let threads = args
                .iter()
                .position(|a| a == "--threads")
                .and_then(|k| args.get(k + 1))
                .map_or(Ok(1), |v| v.parse::<usize>())
                .map_err(|e| e.to_string())?;
            let mut sb = read(i)?;
            // --foot-jump-mm N (round BOT-PERF-2): the foot classes' jump, for a scene written before the field
            if args.iter().any(|a| a == "--foot-jump-mm") {
                let jump = num("--foot-jump-mm", 0)? as u32;
                let mut sc = scene::Scene::from_bytes(&sb).map_err(|e| format!("{i}: {e}"))?;
                for c in sc.classes.iter_mut().filter(|c| c.domain == causeway_format::Domain::Foot as u8) {
                    c.jump_mm = jump;
                }
                sb = sc.to_bytes();
            }
            let (bytes, report) = bake(&sb, BakeOptions { threads }).map_err(|e| format!("{i}: {e}"))?;
            std::fs::write(o, &bytes).map_err(|e| format!("{o}: {e}"))?;
            println!("{o}: {} bytes, {}", bytes.len(), report.line());
        }
        Some(cmd @ ("json" | "obj" | "check")) => {
            let p = args.get(1).ok_or("missing <file>")?;
            let b = read(p)?;
            let out = if b.starts_with(&scene::MAGIC) {
                let s = SceneView::open(&b).map_err(|e| format!("{p}: {e}"))?;
                match cmd {
                    "json" => scene_to_json(&s),
                    "obj" => scene_to_obj(&s),
                    _ => format!(
                        "{p}: cwscene {}.{}, {} classes, {} triangles, {} pieces, {} heightfields, {} parts\n",
                        s.container.header.major,
                        s.container.header.minor,
                        s.classes.len(),
                        s.tris.len(),
                        s.pieces.len(),
                        s.heightfields.len(),
                        s.parts.parts.len()
                    ),
                }
            } else if b.starts_with(&nav::MAGIC) {
                let n = NavView::open(&b).map_err(|e| format!("{p}: {e}"))?;
                match cmd {
                    "json" => nav_to_json(&n, flag("--full")),
                    "obj" => nav_to_obj(&n, flag("--spans")),
                    _ => format!(
                        "{p}: cwnav {}.{}, {} classes, {} tiles, {} cache tiles\n",
                        n.container.header.major,
                        n.container.header.minor,
                        n.classes.len(),
                        n.tiles.len(),
                        n.cache.len()
                    ),
                }
            } else {
                return Err(format!("{p}: not a .cwscene or .cwnav file"));
            };
            print!("{out}");
        }
        _ => return Err(String::new()),
    }
    Ok(())
}

fn stats(name: &str, unit: &str, v: &mut [f64]) {
    if v.is_empty() {
        println!("{name}: no samples");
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

fn qbench(args: &[String], num: &dyn Fn(&str, usize) -> Result<usize, String>) -> Result<(), String> {
    use causeway_runtime::{AgentClassId, AreaCosts, PlanOptions, Planner, World};
    use std::time::Instant;
    let (pairs, threads, class, seed) =
        (num("--pairs", 200)?, num("--threads", 1)?, num("--class", 0)?, num("--seed", 1)?);
    let file = args.get(1).filter(|a| !a.starts_with("--"));
    let bytes = match file {
        Some(p) => read(p)?,
        None => {
            let m = num("--grid", 512)? as f32;
            let s = corpus::grid_scene(m, seed as u64).to_bytes();
            let t = Instant::now();
            let (b, r) = bake(&s, BakeOptions { threads }).map_err(|e| e.to_string())?;
            println!(
                "grid {m} m: bake {:.0} ms ({threads} threads), {} bytes, {}",
                t.elapsed().as_secs_f64() * 1e3,
                b.len(),
                r.line()
            );
            b
        }
    };
    let t = Instant::now();
    let w = World::load(&bytes).map_err(|e| e.to_string())?;
    println!("load {:.1} ms, {} bytes", t.elapsed().as_secs_f64() * 1e3, bytes.len());
    let t = Instant::now();
    let fresh = World::load_without_hpa(&bytes).map_err(|e| e.to_string())?;
    let t_conn = t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let hd = causeway_runtime::hpa::bake(&fresh);
    println!(
        "connections + islands {t_conn:.1} ms; abstract graph from scratch {:.1} ms ({} entrances, {} edges, {})",
        t.elapsed().as_secs_f64() * 1e3,
        hd.entrances.len(),
        hd.edges.len(),
        if hd == causeway_runtime::hpa::current(&w) { "same as the file" } else { "DIFFERS from the file" }
    );
    drop(fresh);
    let cid = AgentClassId(class as u16);
    let c = w.class(cid).ok_or("no such class")?;
    let costs = AreaCosts::for_class(&c);
    let polys = w.polys(cid);
    if let Some(g) = w.abstract_graph(cid) {
        println!(
            "class {}: {} polys, HPA {} vertices / {} edges",
            c.name_str(),
            polys.len(),
            g.vertex_count(),
            g.edge_count()
        );
    }
    if polys.is_empty() {
        return Err("class has no polygons".into());
    }
    let mut state = (seed as u64).wrapping_mul(0x2545_F491_4F6C_DD1D) | 1;
    let mut rnd = move |n: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % n as u64) as usize
    };
    let (mut t_near, mut t_flat, mut t_hpa, mut t_ray) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut w_flat, mut w_hpa, mut ratio, mut dist) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut tries = 0;
    while t_flat.len() < pairs && tries < pairs * 50 {
        tries += 1;
        let (a, b) = (polys[rnd(polys.len())], polys[rnd(polys.len())]);
        if a == b || w.island(a) != w.island(b) {
            continue;
        }
        let (pa, pb) = (w.poly_center(a).unwrap(), w.poly_center(b).unwrap());
        let t = Instant::now();
        let na = w.nearest(cid, pa, 2.0).map_err(|e| format!("{e:?}"))?;
        t_near.push(t.elapsed().as_secs_f64() * 1e6);
        let run = |h: bool| {
            let o = PlanOptions { hierarchical: Some(h), ..PlanOptions::default() };
            let t = Instant::now();
            let mut p = Planner::new(&w, cid, pa, pb, o, costs).ok()?;
            let r = loop {
                if let Some(r) = p.step(&w, u64::MAX) {
                    break r;
                }
            };
            Some((t.elapsed().as_secs_f64() * 1e6, p.work, r.ok()?))
        };
        let (Some((tf, wf, pf)), Some((th, wh, ph))) = (run(false), run(true)) else { continue };
        t_flat.push(tf);
        t_hpa.push(th);
        w_flat.push(wf as f64);
        w_hpa.push(wh as f64);
        ratio.push(ph.length() / pf.length().max(1e-6));
        let d = ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2)).sqrt();
        dist.push(d as f64);
        let t = Instant::now();
        let _ = w.raycast(na, pb, &costs);
        t_ray.push(t.elapsed().as_secs_f64() * 1e6);
    }
    stats("nearest", "us", &mut t_near);
    stats("astar", "us", &mut t_flat);
    stats("hpa", "us", &mut t_hpa);
    stats("raycast", "us", &mut t_ray);
    stats("astar_expansions", "polys", &mut w_flat);
    stats("hpa_work", "expansions", &mut w_hpa);
    stats("hpa_length_over_astar_length", "", &mut ratio);
    stats("pair_distance", "m", &mut dist);
    Ok(())
}

fn dynbench(args: &[String], num: &dyn Fn(&str, usize) -> Result<usize, String>) -> Result<(), String> {
    use causeway_build::rebuild::{Rebuilder, compare_world};
    use causeway_format::nav::LinkKind;
    use causeway_runtime::{NavEvent, TileBuilder, World};
    use std::time::Instant;
    let scene_path = args.get(1).filter(|a| !a.starts_with("--")).ok_or("missing <in.cwscene>")?;
    let sb = read(scene_path)?;
    let threads = num("--threads", 1)?;
    let churn = num("--churn", 40)?;
    let verify = !args.iter().any(|a| a == "--no-verify");
    let nav = match args.iter().position(|a| a == "--nav").and_then(|k| args.get(k + 1)) {
        Some(p) => read(p)?,
        None => {
            let t = Instant::now();
            let (b, r) = bake(&sb, BakeOptions { threads }).map_err(|e| e.to_string())?;
            println!("bake {:.1} s, {} bytes, {}", t.elapsed().as_secs_f64(), b.len(), r.line());
            b
        }
    };
    let t = Instant::now();
    let base = World::load(&nav).map_err(|e| e.to_string())?;
    println!(
        "load {:.1} ms, file {} bytes, world heap {} bytes, pointer width {} bits",
        t.elapsed().as_secs_f64() * 1e3,
        nav.len(),
        base.heap_bytes(),
        usize::BITS
    );
    let rb = Rebuilder::new(&base.classes().to_vec());
    let v = base.file();
    let g = &v.parts;
    // Scenarios.
    let wall = v
        .tiles
        .iter()
        .flat_map(|r| v.tile(r.key).map(|t| t.links.iter().collect::<Vec<_>>()).unwrap_or_default())
        .filter(|l| LinkKind::from_u8(l.kind) == Some(LinkKind::Breach))
        .map(|l| l.reference)
        .min();
    let house = g
        .objects
        .iter()
        .enumerate()
        .filter(|(_, o)| o.ruin_part != u16::MAX)
        .max_by_key(|(i, o)| (o.part_count, usize::MAX - i))
        .map(|(_, o)| o.object_ref);
    let infantry_layer = v.classes.iter().map(|c| c.layer).min().unwrap_or(0);
    let mut area: std::collections::BTreeMap<u16, i64> = std::collections::BTreeMap::new();
    for r in v.tiles.iter().filter(|r| r.key.layer == infantry_layer) {
        let Some(t) = v.tile(r.key) else { continue };
        let two_state = |p: u16| g.parts.get(p as usize).is_some_and(|d| d.state_count >= 2);
        for p in t.polys.iter().filter(|p| p.part != u16::MAX && two_state(p.part)) {
            let n = p.vert_count as usize;
            let q: Vec<[i64; 2]> = (0..n)
                .map(|k| t.verts.get(p.verts[k] as usize).unwrap_or([0; 3]))
                .map(|x| [x[0] as i64, x[1] as i64])
                .collect();
            let a2: i64 = (0..n).map(|k| q[k][0] * q[(k + 1) % n][1] - q[(k + 1) % n][0] * q[k][1]).sum();
            *area.entry(p.part).or_default() += a2.abs();
        }
    }
    let bridge = area.iter().max_by_key(|&(p, a)| (*a, u16::MAX - p)).map(|(&p, _)| p as u32);
    let part_ev = |p: u32| -> Option<NavEvent> {
        let dp = g.parts.get(p as usize)?;
        let o = g.objects.get(dp.object as usize)?;
        Some(NavEvent::PartState {
            object: o.object_ref,
            part: dp.part_number,
            state: dp.state_count.saturating_sub(1) as u8,
        })
    };
    let scenarios: Vec<(&str, Option<NavEvent>)> = vec![
        ("wall", wall.and_then(part_ev)),
        ("house_collapse", house.map(|object| NavEvent::ObjectCollapsed { object })),
        ("bridge_part", bridge.and_then(part_ev)),
    ];
    let mut all_build = Vec::new();
    let mut all_swap = Vec::new();
    for (name, ev) in scenarios {
        let Some(ev) = ev else {
            println!("{name}: no candidate");
            continue;
        };
        let mut w = World::load(&nav).map_err(|e| e.to_string())?;
        let t = Instant::now();
        let inv = w.apply(&ev);
        let apply_us = t.elapsed().as_secs_f64() * 1e6;
        let (mut build, mut swap) = (Vec::new(), Vec::new());
        while let Some(job) = w.next_job() {
            let t = Instant::now();
            let tile = rb.build(&job);
            build.push(t.elapsed().as_secs_f64() * 1e3);
            let t = Instant::now();
            w.finish_job(&job, tile).map_err(|e| e.to_string())?;
            swap.push(t.elapsed().as_secs_f64() * 1e3);
        }
        println!(
            "{name}: {ev:?} -> {} tiles queued ({} classes), {} link tiles, apply {apply_us:.0} us, heap {} bytes",
            inv.tiles.len(),
            inv.tiles.iter().map(|k| k.layer).collect::<std::collections::BTreeSet<_>>().len(),
            inv.links.len(),
            w.heap_bytes()
        );
        let mut wb = World::load(&nav).map_err(|e| e.to_string())?;
        wb.apply(&ev);
        let r = wb.rebuild(causeway_runtime::RebuildBudget::default(), &rb);
        println!(
            "{name}: one rebuild() call: {} tiles, build {:.1} ms, swap {:.1} ms (islands once per call)",
            r.rebuilt.len(),
            r.build_us as f64 / 1e3,
            r.swap_us as f64 / 1e3
        );
        all_build.extend_from_slice(&build);
        all_swap.extend_from_slice(&swap);
        stats(&format!("{name} build"), "ms", &mut build);
        stats(&format!("{name} swap"), "ms", &mut swap);
        if verify {
            let t = Instant::now();
            let (fresh, _) = causeway_build::bake_states(&sb, BakeOptions { threads }, w.part_states())
                .map_err(|e| e.to_string())?;
            let fv = NavView::open(&fresh).map_err(|e| e.to_string())?;
            let d = compare_world(&w, &fv);
            println!(
                "{name}: fresh bake {:.1} s; {} tiles compared, polygons {}, authored links {}, breach links differ in {} {:?} \
                 tiles, abstract graph {}",
                t.elapsed().as_secs_f64(),
                d.tiles,
                if d.poly_mismatch.is_empty() {
                    "IDENTICAL".to_string()
                } else {
                    format!("DIFFER in {:?}", d.poly_mismatch)
                },
                if d.link_mismatch.is_empty() {
                    "identical".to_string()
                } else {
                    format!("DIFFER in {:?}", d.link_mismatch)
                },
                d.breach_mismatch.len(),
                d.breach_mismatch,
                if d.hpa_equal { "identical" } else { "DIFFERS" }
            );
        }
    }
    stats("all build", "ms", &mut all_build);
    stats("all swap", "ms", &mut all_swap);
    // Churn: toggle the wall part, then compact.
    if let Some(p) = wall.or(bridge)
        && let Some(NavEvent::PartState { object, part, .. }) = part_ev(p)
    {
        let mut w = World::load(&nav).map_err(|e| e.to_string())?;
        let h0 = w.heap_bytes();
        let mut swaps = 0;
        for k in 0..churn {
            w.apply(&NavEvent::PartState { object, part, state: ((k + 1) % 2) as u8 });
            let r = w.rebuild(causeway_runtime::RebuildBudget { compact: false, ..Default::default() }, &rb);
            swaps += r.rebuilt.len();
        }
        let h1 = w.heap_bytes();
        let t = Instant::now();
        w.compact();
        println!(
            "churn: {churn} toggles, {swaps} swaps: heap {h0} -> {h1} bytes; compact {:.1} ms -> {} bytes",
            t.elapsed().as_secs_f64() * 1e3,
            w.heap_bytes()
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) if e.is_empty() => usage(),
        Err(e) => {
            eprintln!("cwtool: {e}");
            ExitCode::FAILURE
        }
    }
}

fn tbench(args: &[String], num: &dyn Fn(&str, usize) -> Result<usize, String>) -> Result<(), String> {
    let (threads, runs) = (num("--threads", 4)?, num("--runs", 1)?.max(1));
    let (name, sb) = match args.get(1).filter(|a| !a.starts_with("--")) {
        Some(p) => (p.clone(), read(p)?),
        None => ("tactics".to_string(), tcorpus::tactics().to_bytes()),
    };
    let mut first: Option<Vec<u8>> = None;
    let mut same = true;
    for run in 0..runs {
        let mut t = BakeTimes::default();
        let (bytes, _) = bake_timed(&sb, BakeOptions { threads }, &[], &mut t).map_err(|e| format!("{name}: {e}"))?;
        let v = NavView::open(&bytes).map_err(|e| e.to_string())?;
        let vis = v.tact.as_ref().map_or(0, |c| c.vis.len() + c.dyn_vis.len());
        let rep = v.meta().into_iter().find(|(k, _)| k == "tact_report").map(|x| x.1).unwrap_or_default();
        println!(
            "{name} run {run}: total {:.0} ms, tactical {:.0} ms (field + cover {:.0} ms; points {:.0}, sweeps {:.0}, \
             pairs + cover {:.0}, lanes + chokes {:.0}, perches {:.0} ms), file {} bytes; {rep}; visibility streams {vis} bytes",
            t.total_ms,
            t.tact_prep_ms + t.tact_ms,
            t.tact_prep_ms,
            t.tact_phases[0],
            t.tact_phases[1],
            t.tact_phases[2],
            t.tact_phases[3],
            t.tact_phases[4],
            bytes.len()
        );
        match &first {
            None => first = Some(bytes),
            Some(f) => same &= *f == bytes,
        }
    }
    if let (Some(f), Some(p)) = (&first, args.iter().position(|a| a == "--out").and_then(|k| args.get(k + 1))) {
        std::fs::write(p, f).map_err(|e| format!("{p}: {e}"))?;
    }
    println!("runs identical: {same}");
    Ok(())
}
