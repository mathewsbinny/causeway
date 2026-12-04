//! `cwsbench`: steering timings (round CW10).
//!
//! ```text
//! cwsbench [--agents N] [--ticks T] [--scene plaza|pillars|doorway] [--vehicles N]
//! ```
//!
//! Infantry: `N` agents (64) on a ring around the scene's centre cross to the opposite side, re-crossing whenever
//! they arrive, for `T` ticks (900, 30 s at 30 Hz), moved by `causeway_steer::sim::InfantryBody`. Times only
//! `Crowd::tick` (path following, wall queries, ORCA, output) and prints the cost per agent-tick and per tick
//! (median, p95, max), the wall segments per agent, local repairs and re-plan requests. Vehicles: `--vehicles N`
//! (16) jeeps tracking the street scene's U-turn plan, timing `GroundTracker::tick` alone.

use std::process::ExitCode;
use std::time::Instant;

use causeway_build::{BakeOptions, bake, scorpus, vcorpus};
use causeway_runtime::vehicle::fmath::{PI, cos, sin};
use causeway_runtime::vehicle::{Pose, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
use causeway_runtime::{AgentClassId, AreaCosts, World};
use causeway_steer::sim::{Bicycle, InfantryBody};
use causeway_steer::{Chassis, Crowd, CrowdParams, GroundParams, GroundTracker, InfantryParams, Status, VehicleState};

fn stats(name: &str, unit: &str, v: &mut [f64]) {
    if v.is_empty() {
        println!("{name}: n=0");
        return;
    }
    v.sort_by(f64::total_cmp);
    let q = |f: f64| v[((v.len() - 1) as f64 * f).round() as usize];
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    println!(
        "{name}: n={} median={:.2} mean={:.2} p95={:.2} max={:.2} {unit}",
        v.len(),
        q(0.5),
        mean,
        q(0.95),
        v[v.len() - 1]
    );
}

fn run(args: &[String]) -> Result<(), String> {
    let opt = |f: &str| args.iter().position(|a| a == f).and_then(|k| args.get(k + 1)).cloned();
    let num = |f: &str, d: u64| opt(f).map_or(Ok(d), |v| v.parse::<u64>().map_err(|e| e.to_string()));
    let n = num("--agents", 64)? as usize;
    let ticks = num("--ticks", 900)? as usize;
    let nveh = num("--vehicles", 16)? as usize;
    let scene = opt("--scene").unwrap_or_else(|| "pillars".into());
    let sc = scorpus::scene(&scene).ok_or(format!("unknown scene {scene}"))?;
    let nav = bake(&sc.to_bytes(), BakeOptions::default()).map_err(|e| format!("{e:?}"))?.0;
    let w = World::load(&nav).map_err(|e| format!("{e:?}"))?;
    let inf = AgentClassId(0);
    let cost = AreaCosts::for_class(&w.class(inf).ok_or("no infantry class")?);
    let (c, r) = if scene == "doorway" { ([20.0, 15.0], 9.0) } else { ([24.0, 24.0], 18.0) };
    let mut crowd = Crowd::new(CrowdParams::default());
    let mut bodies = Vec::new();
    let mut goals = Vec::new();
    for k in 0..n {
        // Two rings so 64 agents fit: odd agents 2.5 m further in.
        let a = 2.0 * PI * k as f64 / n as f64;
        let rr = if k % 2 == 1 { r - 2.5 } else { r };
        let (s, g) = ([c[0] + cos(a) * rr, c[1] + sin(a) * rr, 0.0], [c[0] - cos(a) * rr, c[1] - sin(a) * rr, 0.0]);
        let i = crowd.add(k as u32, inf, InfantryParams::default(), s, a + PI);
        let f = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let p = w.find_path(inf, f(s), f(g)).map_err(|e| format!("agent {k}: {e:?}"))?;
        crowd.set_path(i, p);
        bodies.push(InfantryBody::new(s));
        goals.push((s, g));
    }
    let dt = InfantryParams::default().dt;
    let (mut per_tick, mut per_agent) = (Vec::with_capacity(ticks), Vec::with_capacity(ticks));
    let (mut replans, mut arrivals) = (0usize, 0usize);
    for _ in 0..ticks {
        let t0 = Instant::now();
        let out = crowd.tick(&w).to_vec();
        let us = t0.elapsed().as_secs_f64() * 1e6;
        per_tick.push(us);
        per_agent.push(us / n as f64);
        for (i, tk) in out.iter().enumerate() {
            let tr = crowd.agents()[i].follower.traversal();
            bodies[i].step(&w, inf, &cost, &tk.out, tr, dt);
            crowd.set_state(i, bodies[i].pos, bodies[i].vel);
            let f = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
            if tk.replan.is_some() {
                replans += 1;
                if let Ok(p) = w.find_path(inf, f(bodies[i].pos), f(goals[i].1)) {
                    crowd.set_path(i, p);
                }
            }
            if tk.status == Status::Arrived {
                // Turn round: back to where it came from.
                arrivals += 1;
                goals[i] = (goals[i].1, goals[i].0);
                if let Ok(p) = w.find_path(inf, f(bodies[i].pos), f(goals[i].1)) {
                    crowd.set_path(i, p);
                }
            }
        }
    }
    let repairs: u32 = crowd.agents().iter().map(|a| a.follower.repairs).sum();
    println!(
        "infantry: scene {scene}, {n} agents, {ticks} ticks; arrivals {arrivals}, re-plan requests {replans}, local repairs {repairs}"
    );
    stats("crowd tick per agent", "us", &mut per_agent);
    stats("crowd tick (all agents)", "us", &mut per_tick);

    if nveh > 0 {
        let street = bake(&vcorpus::street().to_bytes(), BakeOptions::default()).map_err(|e| format!("{e:?}"))?.0;
        let ws = World::load(&street).map_err(|e| format!("{e:?}"))?;
        let spec = VehicleSpec::JEEP;
        let (a, b) = (Pose { pos: [20.0, 17.0, 0.0], yaw: 0.0 }, Pose { pos: [14.0, 17.0, 0.0], yaw: PI });
        let plan = VehiclePlanner::new(&ws, AgentClassId(1), spec, a, 0.0, b, VehiclePlanOptions::default())
            .and_then(|mut p| p.run(&ws))
            .map_err(|e| format!("{e:?}"))?;
        let gp = GroundParams::for_spec(&spec);
        let Chassis::Wheeled { wheelbase, max_steer } = gp.chassis else { return Err("not wheeled".into()) };
        let mut fleet: Vec<(GroundTracker, Bicycle)> = (0..nveh)
            .map(|_| {
                let mut t = GroundTracker::new(gp);
                t.set_plan(&plan);
                let st = VehicleState { pos: plan.points[0].pos, yaw: plan.points[0].yaw, speed: 0.0 };
                (t, Bicycle::new(st, wheelbase, max_steer, spec.accel, spec.decel, spec.v_max, spec.v_reverse))
            })
            .collect();
        let mut per = Vec::new();
        for _ in 0..300 {
            for (t, car) in fleet.iter_mut() {
                let t0 = Instant::now();
                let tk = t.tick(None, &car.st);
                per.push(t0.elapsed().as_secs_f64() * 1e6);
                car.step(&tk.out, gp.dt);
            }
        }
        println!("vehicles: {nveh} jeeps on the street U-turn, 300 ticks");
        stats("ground tracker tick per vehicle", "us", &mut per);
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("cwsbench: {e}");
            ExitCode::FAILURE
        }
    }
}
