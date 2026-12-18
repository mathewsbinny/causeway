//! Steering (round CW10) with simulated agents on baked scenes: a crowd through a doorway (one way and both ways)
//! without deadlock, 20 agents crossing a plaza and a pillar field, a ladder climb, a jeep U-turn and a tank pivot
//! tracked on CW6 plans within tolerance, helicopter and fixed-wing tracking of a timed 3-D path; every run hashed
//! into goldens/steer.txt (recorded on x86_64, checked on i686).

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::golden::Goldens;
use causeway_build::{BakeOptions, bake, corpus, scorpus, vcorpus};
use causeway_format::hash::{Hash128, hex};
use causeway_format::nav::LinkKind;
use causeway_runtime::vehicle::fmath::{HALF_PI, PI, wrap_pi};
use causeway_runtime::vehicle::{Pose, VehiclePlan, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
use causeway_runtime::{AgentClassId, AreaCosts, NavEvent, WaypointKind, World};
use causeway_steer::air::{AirTrajectory, PoseTrack, TimedPose};
use causeway_steer::sim::{Bicycle, HeliModel, InfantryBody, PlaneModel, Tracked};
use causeway_steer::v2::{atan2, cos, sin};
use causeway_steer::{
    AirState, Chassis, Crowd, CrowdParams, GroundParams, GroundTracker, HeliParams, HeliTracker, InfantryParams,
    Lateral, PlaneParams, PlaneTracker, Replan, Status, VehicleState,
};

const INF: AgentClassId = AgentClassId(0);
const LIGHT: AgentClassId = AgentClassId(1);
const HEAVY: AgentClassId = AgentClassId(2);
const DT: f64 = 1.0 / 30.0;

fn bake_scene(s: causeway_format::scene::Scene) -> Vec<u8> {
    bake(&s.to_bytes(), BakeOptions::default()).unwrap().0
}

fn hash_f64s(h: &mut Hash128, v: &[f64]) {
    for x in v {
        h.update(&x.to_bits().to_le_bytes());
    }
}

/// The outcome of a crowd run.
#[derive(Debug)]
struct CrowdRun {
    arrived: usize,
    ticks: usize,
    min_sep: f64,
    replans: usize,
    max_wall_overlap: f64,
    hash: String,
}

/// Run a crowd from `starts` to `goals` (the host loop: tick, move the bodies, report their state, re-plan on
/// request) until every agent arrived or `max_ticks`.
fn run_crowd(w: &World<'_>, starts: &[[f64; 3]], goals: &[[f64; 3]], max_ticks: usize) -> CrowdRun {
    let cost = AreaCosts::for_class(&w.class(INF).unwrap());
    let mut crowd = Crowd::new(CrowdParams::default());
    let mut bodies = Vec::new();
    for (k, (&s, &g)) in starts.iter().zip(goals).enumerate() {
        let yaw = atan2(g[1] - s[1], g[0] - s[0]);
        let i = crowd.add(k as u32, INF, InfantryParams::default(), s, yaw);
        let p = w.find_path(INF, f32p(s), f32p(g)).unwrap();
        crowd.set_path(i, p);
        bodies.push(InfantryBody::new(s));
    }
    let mut h = Hash128::new();
    let (mut min_sep, mut replans, mut max_wall_overlap) = (f64::INFINITY, 0, 0.0f64);
    let mut done = vec![false; starts.len()];
    let mut ticks = 0;
    for t in 0..max_ticks {
        ticks = t + 1;
        let out = crowd.tick(w).to_vec();
        for (i, tk) in out.iter().enumerate() {
            assert!(tk.out.is_sane(), "agent {i}: {:?}", tk.out);
            let tr = crowd.agents()[i].follower.traversal();
            bodies[i].step(w, INF, &cost, &tk.out, tr, DT);
            crowd.set_state(i, bodies[i].pos, bodies[i].vel);
            if std::env::var_os("CW_STEER_TRACE").is_some() && !done[i] && tk.status == Status::Arrived {
                eprintln!("cw-trace arrived t={t} agent={i}");
            }
            done[i] = tk.status == Status::Arrived;
            if let Some(r) = tk.replan
                && r != Replan::Horizon
            {
                replans += 1;
                if std::env::var_os("CW_STEER_TRACE").is_some() {
                    eprintln!(
                        "cw-trace replan t={t} agent={i} why={r:?} pos=[{:.2},{:.2}]",
                        bodies[i].pos[0], bodies[i].pos[1]
                    );
                }
                if let Ok(p) = w.find_path(INF, f32p(bodies[i].pos), f32p(goals[i])) {
                    crowd.set_path(i, p);
                }
            }
            hash_f64s(&mut h, &[bodies[i].pos[0], bodies[i].pos[1], bodies[i].pos[2]]);
            TRACE_WALLS.with(|tw| {
                let mut tw = tw.borrow_mut();
                let p = bodies[i].pos;
                let d =
                    tw.0.iter()
                        .map(|b| {
                            let dx = (b[0] - p[0]).max(p[0] - b[2]).max(0.0);
                            let dy = (b[1] - p[1]).max(p[1] - b[3]).max(0.0);
                            (dx * dx + dy * dy).sqrt()
                        })
                        .fold(f64::INFINITY, f64::min);
                tw.1 = tw.1.min(d);
            });
        }
        for i in 0..bodies.len() {
            for j in i + 1..bodies.len() {
                let d = dist_xy(bodies[i].pos, bodies[j].pos);
                if (bodies[i].pos[2] - bodies[j].pos[2]).abs() < 1.0 {
                    min_sep = min_sep.min(d);
                }
            }
            // The body must stay on the mesh (it moves by surface raycasts, so off-mesh means a bug).
            let n = w.nearest_in(INF, f32p(bodies[i].pos), [0.05, 0.05, 0.5]);
            if n.is_err() {
                max_wall_overlap = max_wall_overlap.max(1.0);
            }
        }
        if done.iter().all(|&d| d) {
            break;
        }
    }
    CrowdRun {
        arrived: done.iter().filter(|&&d| d).count(),
        ticks,
        min_sep,
        replans,
        max_wall_overlap,
        hash: hex(&h.finish()),
    }
}

fn f32p(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

fn dist_xy(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn doorway_case(both_ways: bool) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let (mut s, mut g) = (Vec::new(), Vec::new());
    // Ten agents in two rows south of the door, heading to mirrored spots north of it.
    for k in 0..10 {
        let x = 16.0 + (k % 5) as f64 * 2.0;
        let y = 9.0 - (k / 5) as f64 * 2.0;
        let north = both_ways && k % 2 == 1;
        let (a, b) = ([x, y, 0.0], [x, 30.0 - y, 0.0]);
        if north {
            s.push(b);
            g.push(a);
        } else {
            s.push(a);
            g.push(b);
        }
    }
    (s, g)
}

#[test]
fn crowd_passes_a_doorway_without_deadlock() {
    let nav = bake_scene(scorpus::doorway());
    let w = World::load(&nav).unwrap();
    for both in [false, true] {
        let (s, g) = doorway_case(both);
        let r = run_crowd(&w, &s, &g, 3600);
        assert_eq!(r.arrived, s.len(), "both ways {both}: {r:?}");
        // Ten agents through a 0.8 m wide gap of mesh, one way or both ways: under a minute.
        assert!(r.ticks < 1800, "both ways {both}: {r:?}");
        assert!(r.min_sep > 0.6, "both ways {both}: agents overlapped: {r:?}");
        assert_eq!(r.max_wall_overlap, 0.0, "left the mesh: {r:?}");
    }
}

fn crossing_case(n: usize, r: f64, c: [f64; 2]) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let (mut s, mut g) = (Vec::new(), Vec::new());
    for k in 0..n {
        let a = 2.0 * PI * k as f64 / n as f64;
        let (x, y) = (cos(a) * r, sin(a) * r);
        s.push([c[0] + x, c[1] + y, 0.0]);
        g.push([c[0] - x, c[1] - y, 0.0]);
    }
    (s, g)
}

#[test]
fn twenty_agents_cross_a_plaza_and_a_pillar_field() {
    for name in ["plaza", "pillars"] {
        let nav = bake_scene(scorpus::scene(name).unwrap());
        let w = World::load(&nav).unwrap();
        let (s, g) = crossing_case(20, 15.0, [24.0, 24.0]);
        let r = run_crowd(&w, &s, &g, 2700);
        assert_eq!(r.arrived, 20, "{name}: {r:?}");
        // 30 m at 3.5 m/s is 8.6 s alone; the jam in the middle may take up to three times that.
        assert!(r.ticks < 900, "{name}: {r:?}");
        assert!(r.min_sep > 0.6, "{name}: {r:?}");
        assert_eq!(r.max_wall_overlap, 0.0, "{name}: {r:?}");
    }
}

/// A single agent up the ladder tower: forward held on the ladder, the platform reached.
fn ladder_run(w: &World<'_>) -> (bool, usize, usize, String) {
    let cost = AreaCosts::for_class(&w.class(INF).unwrap());
    let mut crowd = Crowd::new(CrowdParams::default());
    let (s, g) = ([5.0, 5.0, 0.0], [12.0, 12.0, 6.2]);
    crowd.add(1, INF, InfantryParams::default(), s, 0.0);
    let path = w.find_path(INF, f32p(s), f32p(g)).unwrap();
    assert!(path.points.iter().any(|q| matches!(q.kind, WaypointKind::LinkStart { kind: LinkKind::Ladder, .. })));
    crowd.set_path(0, path);
    let mut body = InfantryBody::new(s);
    let mut h = Hash128::new();
    let (mut ladder_ticks, mut forward_on_ladder) = (0, 0);
    for t in 0..1200 {
        let tk = crowd.tick(w)[0];
        let tr = crowd.agents()[0].follower.traversal();
        if let Some(tr) = tr
            && tr.kind == LinkKind::Ladder
        {
            ladder_ticks += 1;
            if tk.out.throttle == 1.0 && tk.out.look_pitch > 0.0 {
                forward_on_ladder += 1;
            }
        }
        body.step(w, INF, &cost, &tk.out, tr, DT);
        crowd.set_state(0, body.pos, body.vel);
        hash_f64s(&mut h, &body.pos);
        if tk.status == Status::Arrived {
            return (body.pos[2] > 6.0, ladder_ticks, forward_on_ladder, format!("{} {t}", hex(&h.finish())));
        }
    }
    (false, ladder_ticks, forward_on_ladder, hex(&h.finish()))
}

#[test]
fn ladder_is_climbed_holding_forward() {
    let nav = bake_scene(corpus::ladder());
    let w = World::load(&nav).unwrap();
    let (up, ladder, fwd, _) = ladder_run(&w);
    assert!(up, "not on the platform");
    assert!(ladder > 30, "{ladder} ticks on the ladder");
    assert_eq!(fwd, ladder, "forward not held on the whole ladder");
}

#[test]
fn breach_waits_until_the_part_is_breached() {
    let nav = bake_scene(corpus::destructible_wall());
    let mut w = World::load(&nav).unwrap();
    let cost = AreaCosts::for_class(&w.class(INF).unwrap());
    let (s, g) = ([15.0, 5.0, 0.0], [13.5, 25.0, 0.0]);
    // Planned through the breach while part 1 is down, then the part is rebuilt: the agent waits at the breach.
    w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    let path = w.find_path(INF, f32p(s), f32p(g)).unwrap();
    assert!(path.points.iter().any(|q| matches!(q.kind, WaypointKind::LinkStart { kind: LinkKind::Breach, .. })));
    w.apply(&NavEvent::PartState { object: 200, part: 1, state: 0 });
    let mut crowd = Crowd::new(CrowdParams::default());
    crowd.add(1, INF, InfantryParams::default(), s, HALF_PI);
    crowd.set_path(0, path);
    let mut body = InfantryBody::new(s);
    let (mut waited, mut arrived) = (0, false);
    for t in 0..1500 {
        if t == 300 {
            w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
        }
        let tk = crowd.tick(&w)[0];
        if tk.status == Status::Waiting {
            waited += 1;
            assert!(t < 300, "still waiting after the breach");
            assert_eq!(tk.replan, None, "waiting is not being stuck");
        }
        let tr = crowd.agents()[0].follower.traversal();
        body.step(&w, INF, &cost, &tk.out, tr, DT);
        crowd.set_state(0, body.pos, body.vel);
        if tk.status == Status::Arrived {
            arrived = true;
            break;
        }
    }
    assert!(waited > 100, "waited {waited} ticks");
    assert!(arrived);
    assert!(dist_xy(body.pos, g) < 0.5, "{:?}", body.pos);
}

fn pose(x: f64, y: f64, yaw: f64) -> Pose {
    Pose { pos: [x, y, 0.0], yaw }
}

fn vplan(w: &World<'_>, c: AgentClassId, spec: VehicleSpec, a: Pose, b: Pose) -> VehiclePlan {
    VehiclePlanner::new(w, c, spec, a, 0.0, b, VehiclePlanOptions::default()).unwrap().run(w).unwrap()
}

/// Max cross-track error, end position error, end yaw error, ticks, arrived, hash.
#[derive(Debug)]
struct TrackRun {
    max_err: f64,
    end_err: f64,
    yaw_err: f64,
    ticks: usize,
    arrived: bool,
    max_abs_steer: f32,
    hash: String,
}

fn track(plan: &VehiclePlan, spec: VehicleSpec, lateral: Lateral, goal: Pose) -> TrackRun {
    let mut gp = GroundParams::for_spec(&spec);
    gp.lateral = lateral;
    let start = VehicleState { pos: plan.points[0].pos, yaw: plan.points[0].yaw, speed: 0.0 };
    let mut tr = GroundTracker::new(gp);
    tr.set_plan(plan);
    enum Model {
        B(Bicycle),
        T(Tracked),
    }
    let mut m = match gp.chassis {
        Chassis::Wheeled { wheelbase, max_steer } => {
            Model::B(Bicycle::new(start, wheelbase, max_steer, spec.accel, spec.decel, spec.v_max, spec.v_reverse))
        }
        Chassis::Tracked { max_yaw_rate, pivot_rate } => Model::T(Tracked {
            st: start,
            max_yaw_rate,
            pivot_rate,
            accel: spec.accel,
            decel: spec.decel,
            drag: 0.3,
            v_max: spec.v_max,
            v_reverse: spec.v_reverse,
        }),
    };
    let mut h = Hash128::new();
    let (mut max_err, mut max_steer) = (0.0f64, 0.0f32);
    for t in 0..3000 {
        let st = match &m {
            Model::B(b) => b.st,
            Model::T(k) => k.st,
        };
        let tk = tr.tick(None, &st);
        assert!(tk.out.is_sane(), "{:?}", tk.out);
        max_steer = max_steer.max(tk.out.yaw.abs());
        max_err = max_err.max(tr.cross_track);
        match &mut m {
            Model::B(b) => b.step(&tk.out, DT),
            Model::T(k) => k.step(&tk.out, DT),
        }
        hash_f64s(&mut h, &[st.pos[0], st.pos[1], st.yaw, st.speed]);
        if tk.status == Status::Arrived {
            return TrackRun {
                max_err,
                end_err: dist_xy(st.pos, goal.pos),
                yaw_err: wrap_pi(st.yaw - goal.yaw).abs(),
                ticks: t,
                arrived: true,
                max_abs_steer: max_steer,
                hash: hex(&h.finish()),
            };
        }
    }
    TrackRun {
        max_err,
        end_err: f64::INFINITY,
        yaw_err: f64::INFINITY,
        ticks: 3000,
        arrived: false,
        max_abs_steer: max_steer,
        hash: hex(&h.finish()),
    }
}

#[test]
fn jeep_u_turn_is_tracked_within_tolerance() {
    let nav = bake_scene(vcorpus::street());
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(20.0, 17.0, 0.0), pose(14.0, 17.0, PI));
    let plan = vplan(&w, LIGHT, VehicleSpec::JEEP, a, b);
    assert!(plan.points.iter().any(|q| q.dir < 0), "the U-turn has a reverse leg");
    for lat in [Lateral::Auto, Lateral::PurePursuit, Lateral::Stanley] {
        let r = track(&plan, VehicleSpec::JEEP, lat, b);
        assert!(r.arrived, "{lat:?}: {r:?}");
        assert!(r.max_err < 1.0, "{lat:?}: {r:?}");
        assert!(r.end_err < 1.0 && r.yaw_err < 0.25, "{lat:?}: {r:?}");
        assert!(r.ticks < 900, "{lat:?}: {r:?}");
    }
}

#[test]
fn tank_pivot_is_tracked_within_tolerance() {
    let nav = bake_scene(vcorpus::pen());
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(16.0, 40.0, HALF_PI), pose(16.0, 8.0, -HALF_PI));
    let plan = vplan(&w, HEAVY, VehicleSpec::TANK, a, b);
    let r = track(&plan, VehicleSpec::TANK, Lateral::Auto, b);
    assert!(r.arrived, "{r:?}");
    assert!(r.max_err < 1.0, "{r:?}");
    assert!(r.end_err < 1.0 && r.yaw_err < 0.25, "{r:?}");
    // The plan pivots; the tracker turned on the spot with a strong steer.
    assert!(plan_pivots(&w, b), "no pivot in the tank plan");
    assert!(r.max_abs_steer > 0.5, "{r:?}");
}

fn plan_pivots(w: &World<'_>, b: Pose) -> bool {
    let p = vplan(w, HEAVY, VehicleSpec::TANK, pose(16.0, 40.0, HALF_PI), b);
    p.points.iter().any(|q| q.motion == causeway_runtime::vehicle::Motion::Pivot)
}

/// The receding horizon driven as a host would: track a window, plan the next one from the vehicle's pose and
/// speed when the tracker asks (`Replan::Horizon`), until the goal.
fn drive_long_road(w: &World<'_>) -> (bool, usize, usize, f64, String) {
    let spec = VehicleSpec::JEEP;
    let goal = pose(292.0, 33.0, 0.0);
    let gp = GroundParams::for_spec(&spec);
    let Chassis::Wheeled { wheelbase, max_steer } = gp.chassis else { unreachable!() };
    let mut car = Bicycle::new(
        VehicleState { pos: [5.0, 7.0, 0.0], yaw: 0.0, speed: 0.0 },
        wheelbase,
        max_steer,
        spec.accel,
        spec.decel,
        spec.v_max,
        spec.v_reverse,
    );
    let mut tr = GroundTracker::new(gp);
    let first = VehiclePlanner::new(w, LIGHT, spec, pose(5.0, 7.0, 0.0), 0.0, goal, VehiclePlanOptions::default())
        .unwrap()
        .run(w)
        .unwrap();
    tr.set_plan(&first);
    let (mut windows, mut max_err) = (1, 0.0f64);
    let mut h = Hash128::new();
    for t in 0..6000 {
        let tk = tr.tick(Some(w), &car.st);
        max_err = max_err.max(tr.cross_track);
        if tk.status == Status::Arrived {
            return (dist_xy(car.st.pos, goal.pos) < 1.5, windows, t, max_err, hex(&h.finish()));
        }
        if tk.replan == Some(Replan::Horizon) {
            let here = Pose { pos: car.st.pos, yaw: car.st.yaw };
            let opts = VehiclePlanOptions::default();
            if let Ok(p) =
                VehiclePlanner::new(w, LIGHT, spec, here, car.st.speed.max(0.0), goal, opts).and_then(|mut q| q.run(w))
            {
                tr.set_plan(&p);
                windows += 1;
            }
        }
        car.step(&tk.out, DT);
        hash_f64s(&mut h, &[car.st.pos[0], car.st.pos[1], car.st.yaw, car.st.speed]);
    }
    (false, windows, 6000, max_err, hex(&h.finish()))
}

#[test]
fn receding_horizon_windows_are_driven_to_the_goal() {
    let nav = bake_scene(vcorpus::long_road());
    let w = World::load(&nav).unwrap();
    let (ok, windows, ticks, max_err, _) = drive_long_road(&w);
    assert!(ok, "windows {windows} ticks {ticks} max_err {max_err}");
    assert!(windows >= 3, "{windows}");
    assert!(max_err < 1.5, "{max_err}");
}

fn heli_track() -> PoseTrack {
    // Hover at 10 m, climb to 30 m, then at 15 m/s: 100 m east, a 70 m radius left turn climbing to 50 m, 80 m
    // north, a 70 m radius left turn back south descending to 20 m, 60 m south to the end (a stop there).
    let mut pts = vec![[0.0, 0.0, 30.0], [100.0, 0.0, 30.0]];
    for k in 1..=12 {
        let a = HALF_PI * k as f64 / 12.0;
        pts.push([100.0 + 70.0 * sin(a), 70.0 - 70.0 * cos(a), 30.0 + 20.0 * k as f64 / 12.0]);
    }
    pts.push([170.0, 150.0, 50.0]);
    for k in 1..=24 {
        let a = PI * k as f64 / 24.0;
        pts.push([100.0 + 70.0 * cos(a), 150.0 + 70.0 * sin(a), 50.0 - 30.0 * k as f64 / 24.0]);
    }
    pts.push([30.0, 90.0, 20.0]);
    let mut p = PoseTrack::from_waypoints(&pts, 15.0, 7.0);
    p.poses.insert(0, TimedPose { t: 0.0, pos: [0.0, 0.0, 10.0], yaw: None });
    p.poses.insert(1, TimedPose { t: 2.0, pos: [0.0, 0.0, 10.0], yaw: None });
    p
}

fn heli_run() -> (f64, f64, bool, String) {
    let traj = heli_track();
    let hp = HeliParams::default();
    let mut tr = HeliTracker::new(hp);
    let mut m = HeliModel { st: AirState { pos: [0.0, 0.0, 10.0], ..AirState::default() }, params: hp };
    let mut h = Hash128::new();
    let mut max_err = 0.0f64;
    let mut arrived = false;
    let steps = ((traj.duration() + 30.0) / DT) as usize;
    for k in 0..steps {
        let tk = tr.tick(&traj, &m.st);
        assert!(tk.out.is_sane(), "{:?}", tk.out);
        if k as f64 * DT > 5.0 {
            max_err = max_err.max(tr.error);
        }
        m.step(&tk.out, DT);
        hash_f64s(&mut h, &[m.st.pos[0], m.st.pos[1], m.st.pos[2], m.st.yaw]);
        if tk.status == Status::Arrived {
            arrived = true;
            break;
        }
    }
    let end = traj.sample(traj.duration()).pos;
    let e = ((m.st.pos[0] - end[0]).powi(2) + (m.st.pos[1] - end[1]).powi(2) + (m.st.pos[2] - end[2]).powi(2)).sqrt();
    (max_err, e, arrived, hex(&h.finish()))
}

#[test]
fn helicopter_tracks_waypoints() {
    let (max_err, end_err, arrived, _) = heli_run();
    assert!(arrived);
    assert!(max_err < 12.0, "max error {max_err} m");
    assert!(end_err < 3.0, "end error {end_err} m");
}

fn plane_run() -> (f64, bool, String) {
    // A climbing racetrack: 1.2 km legs, 500 m turns, 60 m/s.
    let mut pts = Vec::new();
    for k in 0..=24 {
        let a = PI * k as f64 / 24.0;
        pts.push([1200.0 + 500.0 * sin(a), 500.0 - 500.0 * cos(a), 300.0 + 2.0 * k as f64]);
    }
    for k in 0..=24 {
        let a = PI * k as f64 / 24.0;
        pts.push([-500.0 * sin(a), 500.0 + 500.0 * cos(a), 348.0 + 2.0 * k as f64]);
    }
    let mut wp = vec![[-200.0, 0.0, 300.0]];
    wp.extend(pts);
    let traj = PoseTrack::from_waypoints(&wp, 60.0, 0.0);
    let pp = PlaneParams::default();
    let mut tr = PlaneTracker::new(pp);
    let mut m = PlaneModel {
        st: AirState { pos: [-200.0, -30.0, 290.0], vel: [60.0, 0.0, 0.0], ..AirState::default() },
        speed: 60.0,
        params: pp,
    };
    let mut h = Hash128::new();
    let mut max_err = 0.0f64;
    let steps = (traj.duration() / DT) as usize + 600;
    let mut done = false;
    for k in 0..steps {
        let tk = tr.tick(&traj, &m.st);
        assert!(tk.out.is_sane(), "{:?}", tk.out);
        if k as f64 * DT > 30.0 {
            max_err = max_err.max(tr.error);
        }
        m.step(&tk.out, DT);
        hash_f64s(&mut h, &[m.st.pos[0], m.st.pos[1], m.st.pos[2]]);
        if tk.status == Status::Arrived {
            done = true;
            break;
        }
    }
    (max_err, done, hex(&h.finish()))
}

#[test]
fn fixed_wing_tracks_a_racetrack() {
    let (max_err, done, _) = plane_run();
    assert!(done);
    assert!(max_err < 40.0, "max error {max_err} m");
}

/// Every scenario hashed: identical on two runs and against goldens/steer.txt (recorded on x86_64, checked on
/// i686 too).
fn lines() -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    let door = bake_scene(scorpus::doorway());
    let w = World::load(&door).unwrap();
    for both in [false, true] {
        let (s, g) = doorway_case(both);
        let r = run_crowd(&w, &s, &g, 3600);
        let name = if both { "doorway_both" } else { "doorway" };
        out.insert(
            name.into(),
            format!("{name} arrived={} ticks={} replans={} hash={}", r.arrived, r.ticks, r.replans, r.hash),
        );
    }
    for name in ["plaza", "pillars"] {
        let nav = bake_scene(scorpus::scene(name).unwrap());
        let w = World::load(&nav).unwrap();
        let (s, g) = crossing_case(20, 15.0, [24.0, 24.0]);
        let r = run_crowd(&w, &s, &g, 2700);
        let key = format!("crossing_{name}");
        out.insert(
            key.clone(),
            format!("{key} arrived={} ticks={} replans={} hash={}", r.arrived, r.ticks, r.replans, r.hash),
        );
    }
    let lad = bake_scene(corpus::ladder());
    let w = World::load(&lad).unwrap();
    let (_, l, _, hsh) = ladder_run(&w);
    out.insert("ladder".into(), format!("ladder ladder_ticks={l} hash={hsh}"));
    let street = bake_scene(vcorpus::street());
    let w = World::load(&street).unwrap();
    let (a, b) = (pose(20.0, 17.0, 0.0), pose(14.0, 17.0, PI));
    let plan = vplan(&w, LIGHT, VehicleSpec::JEEP, a, b);
    for (lat, n) in [(Lateral::Auto, "auto"), (Lateral::PurePursuit, "pp"), (Lateral::Stanley, "stanley")] {
        let r = track(&plan, VehicleSpec::JEEP, lat, b);
        let key = format!("uturn_jeep_{n}");
        out.insert(key.clone(), format!("{key} ticks={} hash={}", r.ticks, r.hash));
    }
    let pen = bake_scene(vcorpus::pen());
    let w = World::load(&pen).unwrap();
    let (a, b) = (pose(16.0, 40.0, HALF_PI), pose(16.0, 8.0, -HALF_PI));
    let r = track(&vplan(&w, HEAVY, VehicleSpec::TANK, a, b), VehicleSpec::TANK, Lateral::Auto, b);
    out.insert("pivot_tank".into(), format!("pivot_tank ticks={} hash={}", r.ticks, r.hash));
    let road = bake_scene(vcorpus::long_road());
    let w = World::load(&road).unwrap();
    let (_, windows, ticks, _, hr) = drive_long_road(&w);
    out.insert("long_road_jeep".into(), format!("long_road_jeep windows={windows} ticks={ticks} hash={hr}"));
    let (_, _, _, hh) = heli_run();
    out.insert("heli".into(), format!("heli hash={hh}"));
    let (_, _, hp) = plane_run();
    out.insert("plane".into(), format!("plane hash={hp}"));
    out
}

// Review BP3 SF2 (round BOT-PERF-2): with `CW_STEER_TRACE` set, `steer_trace_probe` prints the doorway's walkable
// plan view, every replan and arrival, and each run's closest approach of a body centre to the true walls (the
// boxes below, collected in `run_crowd`). Old erosion vs new: the doorway's mouths widen, bodies keep >= 0.466 m from
// the jambs (r 0.4 m); the slower two-way doorway is head-on agents meeting in the wider mouth (OffPath replans).
thread_local! {
    static TRACE_WALLS: std::cell::RefCell<(Vec<[f64; 4]>, f64)> = const { std::cell::RefCell::new((Vec::new(), f64::INFINITY)) };
}

#[test]
fn steer_trace_probe() {
    if std::env::var_os("CW_STEER_TRACE").is_none() {
        return;
    }
    let door = bake_scene(scorpus::doorway());
    let w = World::load(&door).unwrap();
    // the walkable plan view of the door (0.1 m samples): '.' on the mesh, '#' off it
    for j in (0..30).rev() {
        let y = 13.5 + j as f32 * 0.1;
        let row: String = (0..50)
            .map(|i| {
                let x = 17.5 + i as f32 * 0.1;
                if w.nearest_in(INF, [x, y, 0.0], [0.01, 0.01, 0.5]).is_ok() { '.' } else { '#' }
            })
            .collect();
        eprintln!("cw-trace map y={y:.2} {row}");
    }
    for both in [false, true] {
        TRACE_WALLS
            .with(|tw| *tw.borrow_mut() = (vec![[0.0, 14.85, 19.2, 15.15], [20.8, 14.85, 40.0, 15.15]], f64::INFINITY));
        let (s, g) = doorway_case(both);
        let r = run_crowd(&w, &s, &g, 3600);
        let wall = TRACE_WALLS.with(|tw| tw.borrow().1);
        eprintln!(
            "cw-trace doorway both={both} ticks={} replans={} min_sep={:.3} min_wall={wall:.3}",
            r.ticks, r.replans, r.min_sep
        );
    }
    let mut pil = Vec::new();
    for j in 0..5 {
        for i in 0..5 {
            let (x, y) = (12.0 + 6.0 * i as f64, 12.0 + 6.0 * j as f64);
            pil.push([x - 0.6, y - 0.6, x + 0.6, y + 0.6]);
        }
    }
    TRACE_WALLS.with(|tw| *tw.borrow_mut() = (pil, f64::INFINITY));
    let nav = bake_scene(scorpus::pillars());
    let w = World::load(&nav).unwrap();
    let (s, g) = crossing_case(20, 15.0, [24.0, 24.0]);
    let r = run_crowd(&w, &s, &g, 2700);
    let wall = TRACE_WALLS.with(|tw| tw.borrow().1);
    eprintln!(
        "cw-trace crossing_pillars ticks={} replans={} min_sep={:.3} min_wall={wall:.3}",
        r.ticks, r.replans, r.min_sep
    );
}

#[test]
fn steering_is_deterministic_and_matches_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/steer.txt");
    let current = lines();
    assert_eq!(current, lines(), "two runs differ");
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let mut g = Goldens::parse(&text);
    if g.comments.is_empty() {
        g.comments = vec![
            "# causeway steering goldens: <scenario> <outcome> hash=<hash128 of every simulated state, every tick>"
                .into(),
            "# Simulated agents (causeway_steer::sim models) on baked scenes; recorded on x86_64, checked on i686."
                .into(),
            "# One-way ratchet: any change fails the tests until re-recorded with CAUSEWAY_BLESS_REASON=\"<why>\"."
                .into(),
        ];
    }
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            std::fs::write(&path, g.bless(&current, &reason)).unwrap();
        }
        return;
    }
    assert!(diff.is_empty(), "steering goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
