//! Round BOT-PERF-2: what one destroyed object's rebuild costs on a baked level, by step (off unless
//! `CW_PROBE_NAV` names a `.cwnav`): the job (`next_job`), the build (`TileBuilder::build`), the swap of each tile
//! (`finish_job` with the islands and the abstract graph deferred), the deferred islands and abstract graph
//! (`swap_built` with nothing), and the tactical layer's refresh. One `cw-rebuild-cost {...}` line.

use std::time::Instant;

use causeway_build::rebuild::Rebuilder;
use causeway_runtime::tact::Tactical;
use causeway_runtime::{NavEvent, TileBuilder, World};

fn stats(v: &mut [f64]) -> String {
    if v.is_empty() {
        return "null".into();
    }
    v.sort_by(f64::total_cmp);
    let q = |f: f64| v[((v.len() - 1) as f64 * f).round() as usize];
    format!("{{\"n\":{},\"median\":{:.2},\"p95\":{:.2},\"max\":{:.2}}}", v.len(), q(0.5), q(0.95), q(1.0))
}

#[test]
fn rebuild_cost_on_a_baked_level() {
    let Some(path) = std::env::var_os("CW_PROBE_NAV") else {
        eprintln!("cw-rebuild-cost: CW_PROBE_NAV not set; skipped");
        return;
    };
    let bytes: &'static [u8] = Box::leak(std::fs::read(path).expect("the .cwnav").into_boxed_slice());
    let mut w = World::load(bytes).expect("world");
    let b = Rebuilder::new(&w.classes().to_vec());
    let mut tact = Tactical::load(&w);
    let objects: Vec<u32> = w.file().parts.objects.iter().map(|o| o.object_ref).collect();
    // round NM-AAA-5: a level with nothing to destroy measures nothing
    assert!(!objects.is_empty(), "the level has no destructible object");
    let n: usize = std::env::var("CW_PROBE_OBJECTS").ok().and_then(|v| v.parse().ok()).unwrap_or(40);
    let (mut job, mut build, mut swap, mut tail, mut refresh, mut per_obj, mut tiles) =
        (vec![], vec![], vec![], vec![], vec![], vec![], vec![]);
    let (mut hpa, mut isl) = (vec![], vec![]);
    for &o in objects.iter().step_by((objects.len() / n).max(1)).take(n) {
        let _ = w.apply(&NavEvent::ObjectCollapsed { object: o });
        let t_obj = Instant::now();
        let mut done = Vec::new();
        loop {
            let t0 = Instant::now();
            let Some(j) = w.next_job() else { break };
            let t1 = Instant::now();
            let built = b.build(&j);
            let t2 = Instant::now();
            job.push((t1 - t0).as_secs_f64() * 1000.0);
            build.push((t2 - t1).as_secs_f64() * 1000.0);
            done.push((j, built));
        }
        let t3 = Instant::now();
        let rep = w.swap_built(done, false);
        let t4 = Instant::now();
        swap.push(rep.swap_us as f64 / 1000.0);
        if !rep.rebuilt.is_empty() {
            hpa.push(rep.hpa_us as f64 / 1000.0);
            isl.push(rep.islands_us as f64 / 1000.0);
        }
        tail.push((t4 - t3).as_secs_f64() * 1000.0);
        tiles.push(rep.rebuilt.len() as f64);
        if let Some(t) = tact.as_mut() {
            t.refresh(&w, &rep.rebuilt);
        }
        let t5 = Instant::now();
        refresh.push((t5 - t4).as_secs_f64() * 1000.0);
        per_obj.push((t5 - t_obj).as_secs_f64() * 1000.0);
    }
    println!(
        "cw-rebuild-cost {{\"objects\":{},\"tiles\":{},\"job_ms\":{},\"build_ms\":{},\"swap_built_ms\":{},\"swap_us_part_ms\":{},\"tact_refresh_ms\":{},\"per_object_ms\":{},\"hpa_ms\":{},\"islands_ms\":{}}}",
        objects.len(),
        stats(&mut tiles),
        stats(&mut job),
        stats(&mut build),
        stats(&mut tail),
        stats(&mut swap),
        stats(&mut refresh),
        stats(&mut per_obj),
        stats(&mut hpa),
        stats(&mut isl)
    );
    // round NM-AAA-5: something was measured, and a destroyed object's whole rebuild stays within a generous bound
    // (a stall of seconds on the server thread is the regression this probe exists to catch)
    assert!(!per_obj.is_empty(), "no object was destroyed");
    assert!(tiles.iter().sum::<f64>() > 0.0, "no destroyed object rebuilt a tile");
    let worst = per_obj.iter().copied().fold(0.0f64, f64::max);
    assert!(worst.is_finite() && worst < 10_000.0, "one object's rebuild took {worst:.1} ms");
}
