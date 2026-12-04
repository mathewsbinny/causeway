//! `cwtool`: bake and inspect causeway files.
//!
//! ```text
//! cwtool corpus <dir>                          write the synthetic corpus as <dir>/<name>.cwscene
//! cwtool bake <in.cwscene> <out.cwnav> [--threads N]
//! cwtool json <file> [--full]                  .cwscene / .cwnav -> JSON on stdout
//! cwtool obj <file> [--spans]                  .cwscene / .cwnav -> OBJ on stdout
//! cwtool check <file>                          validate, print a one-line summary
//! cwtool bench [--runs N] [--threads N]        bake every corpus scene N times, print min / median ms
//! cwtool qbench [<file.cwnav>] [--grid M] [--pairs N] [--threads N] [--class ID] [--seed S]
//!                                              query timings: nearest, A*, HPA*, raycast (synthetic M m grid
//!                                              baked first when no file is given)
//! ```

use std::process::ExitCode;

use causeway_build::{BakeOptions, bake, corpus};
use causeway_format::debug::{nav_to_json, nav_to_obj, scene_to_json, scene_to_obj};
use causeway_format::{NavView, SceneView, nav, scene};

fn usage() -> ExitCode {
    eprintln!(
        "usage: cwtool corpus <dir> | bake <in.cwscene> <out.cwnav> [--threads N] | json <file> [--full] | \
         obj <file> [--spans] | check <file> | bench [--runs N] [--threads N] | \
         qbench [<file.cwnav>] [--grid M] [--pairs N] [--threads N] [--class ID] [--seed S]"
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
            let (bytes, report) = bake(&read(i)?, BakeOptions { threads }).map_err(|e| format!("{i}: {e}"))?;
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
