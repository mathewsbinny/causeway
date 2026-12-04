//! Ground vehicle planning (round CW6) on the vehicle scenes: a U-turn in a street, a gate that forces a reverse, a
//! tank turning on the spot in a dead-end lane, a narrow bridge approached from the side; the receding horizon on a
//! 300 m road, time slicing, speed profiles; determinism and goldens shared by x86_64 and i686.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::golden::Goldens;
use causeway_build::{BakeOptions, bake, vcorpus};
use causeway_format::hash::{Hash128, hex};
use causeway_runtime::vehicle::fmath::{HALF_PI, PI, wrap_pi};
use causeway_runtime::vehicle::{
    HybridParams, KindSpec, Motion, Pose, Status, VehiclePlan, VehiclePlanOptions, VehiclePlanner, VehicleSpec,
};
use causeway_runtime::{AgentClassId, World};

const LIGHT: AgentClassId = AgentClassId(1);
const HEAVY: AgentClassId = AgentClassId(2);

fn baked(name: &str) -> Vec<u8> {
    bake(&vcorpus::scene(name).unwrap().to_bytes(), BakeOptions::default()).unwrap().0
}

fn pose(x: f64, y: f64, z: f64, yaw: f64) -> Pose {
    Pose { pos: [x, y, z], yaw }
}

/// Options without analytic shots: the lattice search alone (rsnvhybrid's behaviour).
fn lattice_only() -> VehiclePlanOptions {
    VehiclePlanOptions { hybrid: HybridParams { shot_every: 0, ..HybridParams::default() }, ..Default::default() }
}

fn plan_with(
    w: &World<'_>,
    c: AgentClassId,
    spec: VehicleSpec,
    a: Pose,
    b: Pose,
    o: VehiclePlanOptions,
) -> VehiclePlan {
    VehiclePlanner::new(w, c, spec, a, 0.0, b, o).unwrap().run(w).unwrap()
}

fn plan(w: &World<'_>, c: AgentClassId, spec: VehicleSpec, a: Pose, b: Pose) -> VehiclePlan {
    plan_with(w, c, spec, a, b, VehiclePlanOptions::default())
}

fn reversing(p: &VehiclePlan) -> usize {
    p.points.iter().filter(|q| q.dir < 0).count()
}

fn pivots(p: &VehiclePlan) -> usize {
    p.points.iter().filter(|q| q.motion == Motion::Pivot).count()
}

fn ends_near(p: &VehiclePlan, goal: Pose, dist: f64, yaw_tol: f64) -> bool {
    let e = p.points.last().unwrap();
    let d = ((e.pos[0] - goal.pos[0]).powi(2) + (e.pos[1] - goal.pos[1]).powi(2)).sqrt();
    d <= dist && wrap_pi(e.yaw - goal.yaw).abs() <= yaw_tol
}

/// Every point of the trajectory: a sane speed and time, zero speed at cusps and pivots.
fn check_profile(p: &VehiclePlan, spec: &VehicleSpec) {
    let pts = &p.points;
    assert_eq!(pts[0].speed, 0.0);
    if p.reaches_goal {
        assert_eq!(pts.last().unwrap().speed, 0.0);
    }
    for k in 0..pts.len() {
        let q = pts[k];
        assert!(q.speed >= 0.0 && q.speed <= spec.v_max + 1e-9, "{q:?}");
        if q.dir < 0 {
            assert!(q.speed <= spec.v_reverse + 1e-9);
        }
        if k > 0 {
            assert!(q.t >= pts[k - 1].t);
        }
        if k + 1 < pts.len() && (pts[k + 1].dir != q.dir && pts[k + 1].motion != Motion::Pivot) {
            assert_eq!(q.speed, 0.0, "cusp at {k}");
        }
        if q.motion == Motion::Pivot {
            assert_eq!(q.speed, 0.0);
        }
    }
}

#[test]
fn u_turn_in_a_street() {
    let nav = baked("street");
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(20.0, 17.0, 0.0, 0.0), pose(14.0, 17.0, 0.0, PI));
    for (opts, shot) in [(VehiclePlanOptions::default(), true), (lattice_only(), false)] {
        let p = plan_with(&w, LIGHT, VehicleSpec::JEEP, a, b, opts);
        assert_eq!(p.status, Status::Done);
        assert!(p.reaches_goal);
        assert_eq!(p.shot, shot);
        // Exactly on the goal with a shot; within rsnvhybrid's tolerance (2 cells, 1 heading) without.
        let (d, y) = if shot { (1e-6, 1e-6) } else { (2.0 * 0.8 * 1.01, PI / 8.0 + 1e-9) };
        assert!(ends_near(&p, b, d, y), "{:?}", p.points.last());
        // The street is 14 m between the house fronts (y 10 .. 24); the eroded lane is y 11.8 .. 22.2.
        for q in &p.points {
            assert!(q.pos[1] > 11.5 && q.pos[1] < 22.5, "off the street: {q:?}");
            assert!(q.pos[2].abs() < 0.3);
        }
        // A 10.4 m lane is too narrow for a 9 m turning circle plus the body: the turn needs a reverse leg.
        assert!(reversing(&p) > 0, "no reverse in the U-turn");
        check_profile(&p, &VehicleSpec::JEEP);
    }
}

#[test]
fn gate_forces_a_reverse() {
    let nav = baked("gate");
    let w = World::load(&nav).unwrap();
    // Nosed into the 6 m alley up to the gate (the lane is 2.4 m wide after erosion): out to the street, eastward.
    let (a, b) = (pose(30.0, 30.0, 0.0, HALF_PI), pose(50.0, 11.0, 0.0, 0.0));
    for opts in [VehiclePlanOptions::default(), lattice_only()] {
        let p = plan_with(&w, LIGHT, VehicleSpec::JEEP, a, b, opts);
        assert_eq!(p.status, Status::Done, "{:?}", p.points.last());
        assert!(reversing(&p) > 0);
        // Inside the alley (y > 19) the car only backs out: never forward while still in it, after the start.
        let in_alley: Vec<_> = p.points.iter().skip(1).take_while(|q| q.pos[1] > 19.0).collect();
        assert!(!in_alley.is_empty() && in_alley.iter().all(|q| q.dir < 0), "{in_alley:?}");
        for q in &p.points {
            assert!(q.pos[1] < 34.0 && (q.pos[1] < 18.0 || (27.0..=33.0).contains(&q.pos[0])), "through a wall: {q:?}");
        }
        check_profile(&p, &VehicleSpec::JEEP);
    }
    // A vehicle that may not reverse cannot get out (forward-only search with Dubins shots).
    let fwd = VehicleSpec { kind: KindSpec { may_reverse: false, ..VehicleSpec::JEEP.kind }, ..VehicleSpec::JEEP };
    let p = plan(&w, LIGHT, fwd, a, b);
    assert_ne!(p.status, Status::Done);
    assert_eq!(reversing(&p), 0);
}

#[test]
fn tank_pivots_in_a_dead_end() {
    let nav = baked("pen");
    let w = World::load(&nav).unwrap();
    // Facing the dead end; the goal is 32 m back the other way.
    let (a, b) = (pose(16.0, 40.0, 0.0, HALF_PI), pose(16.0, 8.0, 0.0, -HALF_PI));
    for opts in [VehiclePlanOptions::default(), lattice_only()] {
        let p = plan_with(&w, HEAVY, VehicleSpec::TANK, a, b, opts);
        assert_eq!(p.status, Status::Done);
        assert!(pivots(&p) >= 6, "{} pivots", pivots(&p));
        // Turning on the spot beats reversing 32 m (x1.5): no reverse.
        assert_eq!(reversing(&p), 0);
        for q in &p.points {
            assert!((q.pos[0] - 16.0).abs() < 3.1 && q.pos[1] < 46.0, "{q:?}");
        }
        check_profile(&p, &VehicleSpec::TANK);
        // Pivot time: 180 degrees at the tank's pivot rate.
        assert!(p.points.last().unwrap().t > PI / VehicleSpec::TANK.pivot_rate);
    }
    // A jeep in the same lane (8.4 m wide after erosion) needs a multi-point turn.
    let p = plan(&w, LIGHT, VehicleSpec::JEEP, a, b);
    assert_eq!(p.status, Status::Done);
    assert!(reversing(&p) > 0 && pivots(&p) == 0);
}

#[test]
fn narrow_bridge_is_crossed_in_its_lane() {
    let nav = baked("narrow_bridge");
    let w = World::load(&nav).unwrap();
    // From the south-west bank facing north, onto the 4 m lane of the deck (y 21.15 .. 25.05), to the east bank.
    let (a, b) = (pose(8.0, 6.0, 0.0, HALF_PI), pose(56.0, 23.0, 0.0, 0.0));
    let fwd = VehicleSpec { kind: KindSpec { may_reverse: false, ..VehicleSpec::JEEP.kind }, ..VehicleSpec::JEEP };
    for (spec, opts) in [
        (VehicleSpec::JEEP, VehiclePlanOptions::default()),
        (VehicleSpec::JEEP, lattice_only()),
        (fwd, VehiclePlanOptions::default()),
    ] {
        let p = plan_with(&w, LIGHT, spec, a, b, opts);
        assert_eq!(p.status, Status::Done);
        let mut on_deck = 0;
        for q in &p.points {
            if q.pos[0] > 24.0 && q.pos[0] < 40.0 {
                on_deck += 1;
                assert!(q.pos[1] > 21.0 && q.pos[1] < 25.2, "off the lane: {q:?}");
                assert!(q.pos[2] > -0.3, "in the river: {q:?}");
                // On the deck the vehicle points along the bridge.
                assert!(wrap_pi(q.yaw).abs() < 0.45, "crooked on the deck: {q:?}");
            }
        }
        assert!(on_deck > 5);
        if !spec.kind.may_reverse {
            assert_eq!(reversing(&p), 0);
        }
        check_profile(&p, &spec);
    }
    // A tank (heavy class, 2.5 m radius) has a 1.5 m lane on the deck: it lines up and drives straight over.
    let p = plan(&w, HEAVY, VehicleSpec::TANK, a, b);
    assert_eq!(p.status, Status::Done);
    for q in p.points.iter().filter(|q| q.pos[0] > 24.0 && q.pos[0] < 40.0) {
        assert!(q.pos[1] > 22.0 && q.pos[1] < 24.2 && q.motion != Motion::Pivot, "{q:?}");
    }
    check_profile(&p, &VehicleSpec::TANK);
}

/// Follow a route window by window, as a host would: drive to where the window says to replan, plan again there.
fn drive(w: &World<'_>, c: AgentClassId, spec: VehicleSpec, a: Pose, b: Pose, max_windows: usize) -> Vec<VehiclePlan> {
    let opts = VehiclePlanOptions::default();
    let mut out: Vec<VehiclePlan> = Vec::new();
    let (mut at, mut v) = (a, 0.0);
    for _ in 0..max_windows {
        let p = VehiclePlanner::new(w, c, spec, at, v, b, opts.clone()).unwrap().run(w).unwrap();
        let done = p.reaches_goal;
        // The point where the remaining window drops below replan_m.
        let k = (0..p.points.len())
            .find(|&k| p.needs_replan(p.points[k].pos, opts.replan_m))
            .unwrap_or(p.points.len() - 1)
            .max(1)
            .min(p.points.len() - 1);
        let q = p.points[k];
        at = Pose { pos: q.pos, yaw: q.yaw };
        v = q.speed;
        out.push(p);
        if done {
            break;
        }
    }
    out
}

#[test]
fn receding_horizon_drives_a_long_road() {
    let nav = baked("long_road");
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(5.0, 7.0, 0.0, 0.0), pose(292.0, 33.0, 0.0, 0.0));
    let windows = drive(&w, LIGHT, VehicleSpec::JEEP, a, b, 20);
    let last = windows.last().unwrap();
    assert!(last.reaches_goal, "{} windows, last {:?}", windows.len(), last.points.last());
    assert!(windows.len() >= 4, "{} windows for a ~330 m route", windows.len());
    for p in &windows[..windows.len() - 1] {
        assert!(!p.reaches_goal);
        // A window covers about the horizon: its target lies 80 m along the corridor.
        let s: f64 = p
            .points
            .windows(2)
            .map(|w| ((w[1].pos[0] - w[0].pos[0]).powi(2) + (w[1].pos[1] - w[0].pos[1]).powi(2)).sqrt())
            .sum();
        assert!(s > 50.0 && s < 160.0, "window length {s}");
        assert!(p.expansions <= HybridParams::default().max_expansions);
        // Windows end moving (no stop at a sub-goal).
        assert!(p.points.last().unwrap().speed > 0.0);
    }
    // The first corridor crosses tiles: HPA* (start and goal are four vehicle tiles apart).
    assert!(windows[0].corridor.hierarchical);
    // Never through the slalom walls.
    for p in &windows {
        for q in &p.points {
            for k in 1..6 {
                let x = 50.0 * k as f64;
                let (y0, y1) = if k % 2 == 1 { (0.0, 26.0) } else { (14.0, 40.0) };
                assert!(!(q.pos[0] > x - 0.5 && q.pos[0] < x + 2.5 && q.pos[1] > y0 && q.pos[1] < y1), "{q:?}");
            }
        }
    }
}

#[test]
fn time_slicing_gives_the_same_plan() {
    let nav = baked("gate");
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(30.0, 30.0, 0.0, HALF_PI), pose(50.0, 11.0, 0.0, 0.0));
    let whole = plan(&w, LIGHT, VehicleSpec::JEEP, a, b);
    for budget in [1u64, 5, 37] {
        let mut p =
            VehiclePlanner::new(&w, LIGHT, VehicleSpec::JEEP, a, 0.0, b, VehiclePlanOptions::default()).unwrap();
        let mut steps = 0u64;
        let r = loop {
            steps += 1;
            if let Some(r) = p.step(&w, budget) {
                break r.unwrap();
            }
        };
        assert_eq!(r, whole, "budget {budget}");
        assert!(steps * budget >= p.work, "budget {budget}: {steps} steps, {} work", p.work);
        assert!(steps > 1);
    }
}

/// Fixed vehicle plans per scene, hashed: identical on two loads and against goldens/vehicles.txt (recorded on
/// x86_64, checked on i686 too).
fn plans_line(name: &str, nav: &[u8]) -> String {
    let w = World::load(nav).unwrap();
    let mut h = Hash128::new();
    let mut n = (0, 0);
    let cases: Vec<(AgentClassId, VehicleSpec, Pose, Pose)> = match name {
        "street" => vec![
            (LIGHT, VehicleSpec::JEEP, pose(20.0, 17.0, 0.0, 0.0), pose(14.0, 17.0, 0.0, PI)),
            (LIGHT, VehicleSpec::QUAD, pose(8.0, 13.0, 0.0, 0.0), pose(55.0, 20.0, 0.0, 0.3)),
            (HEAVY, VehicleSpec::APC, pose(30.0, 17.0, 0.0, PI), pose(40.0, 17.0, 0.0, 0.0)),
        ],
        "gate" => vec![
            (LIGHT, VehicleSpec::JEEP, pose(30.0, 30.0, 0.0, HALF_PI), pose(50.0, 11.0, 0.0, 0.0)),
            (LIGHT, VehicleSpec::CAR, pose(10.0, 11.0, 0.0, 0.0), pose(30.0, 30.0, 0.0, HALF_PI)),
        ],
        "pen" => vec![
            (HEAVY, VehicleSpec::TANK, pose(16.0, 40.0, 0.0, HALF_PI), pose(16.0, 8.0, 0.0, -HALF_PI)),
            (LIGHT, VehicleSpec::JEEP, pose(16.0, 40.0, 0.0, HALF_PI), pose(16.0, 8.0, 0.0, -HALF_PI)),
        ],
        "narrow_bridge" => vec![
            (LIGHT, VehicleSpec::JEEP, pose(8.0, 6.0, 0.0, HALF_PI), pose(56.0, 23.0, 0.0, 0.0)),
            (LIGHT, VehicleSpec::QUAD, pose(58.0, 40.0, 0.0, PI), pose(6.0, 23.0, 0.0, PI)),
        ],
        _ => vec![(LIGHT, VehicleSpec::JEEP, pose(5.0, 7.0, 0.0, 0.0), pose(292.0, 33.0, 0.0, 0.0))],
    };
    for opts in [VehiclePlanOptions::default(), lattice_only()] {
        for &(c, spec, a, b) in &cases {
            match VehiclePlanner::new(&w, c, spec, a, 0.0, b, opts.clone()).and_then(|mut p| p.run(&w)) {
                Ok(p) => {
                    n.0 += 1;
                    h.update(format!("{:?} {} {} {}", p.status, p.cost, p.expansions, p.shot).as_bytes());
                    for q in &p.points {
                        for v in [q.pos[0], q.pos[1], q.pos[2], q.yaw, q.speed, q.t] {
                            h.update(&v.to_bits().to_le_bytes());
                        }
                        h.update(&[q.dir as u8]);
                    }
                    n.1 += p.points.len();
                }
                Err(e) => {
                    h.update(format!("{e:?}").as_bytes());
                }
            }
        }
    }
    format!("{name} plans={} ok={} points={} hash={}", 2 * cases.len(), n.0, n.1, hex(&h.finish()))
}

#[test]
fn vehicle_plans_are_deterministic_and_match_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/vehicles.txt");
    let mut current = BTreeMap::new();
    for name in vcorpus::NAMES {
        let nav = baked(name);
        let l1 = plans_line(name, &nav);
        let nav2 = nav.clone();
        assert_eq!(l1, plans_line(name, &nav2), "{name}: two loads differ");
        current.insert(name.to_string(), l1);
    }
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            std::fs::write(&path, g.bless(&current, &reason)).unwrap();
        }
        return;
    }
    assert!(diff.is_empty(), "vehicle goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
