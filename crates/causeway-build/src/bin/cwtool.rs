//! `cwtool`: bake and inspect causeway files.
//!
//! ```text
//! cwtool corpus <dir>                          write the synthetic corpus as <dir>/<name>.cwscene
//! cwtool bake <in.cwscene> <out.cwnav> [--threads N]
//! cwtool json <file> [--full]                  .cwscene / .cwnav -> JSON on stdout
//! cwtool obj <file> [--spans]                  .cwscene / .cwnav -> OBJ on stdout
//! cwtool check <file>                          validate, print a one-line summary
//! cwtool bench [--runs N] [--threads N]        bake every corpus scene N times, print min / median ms
//! ```

use std::process::ExitCode;

use causeway_build::{BakeOptions, bake, corpus};
use causeway_format::debug::{nav_to_json, nav_to_obj, scene_to_json, scene_to_obj};
use causeway_format::{NavView, SceneView, nav, scene};

fn usage() -> ExitCode {
    eprintln!(
        "usage: cwtool corpus <dir> | bake <in.cwscene> <out.cwnav> [--threads N] | json <file> [--full] | \
         obj <file> [--spans] | check <file> | bench [--runs N] [--threads N]"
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
