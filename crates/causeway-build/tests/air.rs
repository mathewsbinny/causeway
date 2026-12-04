//! The air layer (round CW8) on the air scenes: the flight field, spots, lanes, air entries and drop zones of the
//! bake; helicopter plans (terrain following through a pass, around a tower, landing on the helipad, time slicing);
//! fixed-wing take-off, routes, landing, attack runs and loiters (climb limit, floor clearance); parachute links and
//! pickup points onto the infantry mesh; the overhang measurement; determinism and goldens shared by x86_64 and
//! i686.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::acorpus::{self, HELI, PLANE};
use causeway_build::air::measure::{measure_overhangs, measure_overhangs_scene};
use causeway_build::golden::Goldens;
use causeway_build::{BakeOptions, bake};
use causeway_format::NavView;
use causeway_format::air::{
    AIRF, LANE_AIR_ENTRY, LANE_CARRIED, LANE_CLEAR, LANE_LANDING, LANE_TAKEOFF, SPOT_HELIPAD, SPOT_OPEN,
};
use causeway_format::hash::{Hash128, hash128, hex};
use causeway_format::nav::LinkKind;
use causeway_format::scene::SceneView;
use causeway_runtime::air::dubins3::{Pose3, tan};
use causeway_runtime::air::{
    AirField, AirPoint, AirPointKind, Exposure, HeliLayer, HeliPlan, HeliPlanner, HeliSpec, MaskedThreats, PlaneLayer,
    PlaneSpec, Threat, ThreatSite, parachute_at, parachute_links, pickup_points,
};
use causeway_runtime::vehicle::fmath::{HALF_PI, PI};
use causeway_runtime::{AgentClassId, WaypointKind, World};

fn baked(name: &str) -> Vec<u8> {
    bake(&acorpus::scene(name).unwrap().to_bytes(), BakeOptions::default()).unwrap().0
}

fn heli_plan(f: &AirField<'_>, a: [f64; 3], b: [f64; 3], threat: Threat) -> HeliPlan {
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(f, &spec);
    HeliPlanner::new(&layer, a, b, threat, spec).unwrap().run(&layer).unwrap()
}

/// Every flown point is on or above the floor and under the ceiling, and so is the segment to the next flown point.
fn assert_flyable(f: &AirField<'_>, pts: &[AirPoint]) {
    let fly = |p: &AirPoint| matches!(p.kind, AirPointKind::Fly | AirPointKind::Hover | AirPointKind::Loiter);
    for w in pts.windows(2) {
        if fly(&w[0]) {
            assert!(f.point_ok(w[0].pos), "below the floor: {:?} floor {}", w[0], f.floor_z(w[0].pos[0], w[0].pos[1]));
        }
        if fly(&w[0]) && fly(&w[1]) {
            assert!(f.segment_clear(w[0].pos, w[1].pos), "segment under the floor: {:?} -> {:?}", w[0], w[1]);
        }
        assert!(w[1].t >= w[0].t);
    }
}

#[test]
fn bake_writes_the_air_layer() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let air = v.air.expect("AIRF");
    assert_eq!(air.classes.len(), 2);
    // Spots: the helipad first, then open ground (helicopters only).
    let heli = AirField::new(&v, HELI).unwrap();
    assert_eq!(heli.spots[0].kind, SPOT_HELIPAD);
    assert_eq!(heli.spots[0].pos, [60_000, 60_000, 2_800]);
    assert!(heli.spots.iter().filter(|s| s.kind == SPOT_OPEN).count() >= 3);
    let mut roofs = 0;
    for s in heli.spots.iter().filter(|s| s.kind == SPOT_OPEN) {
        // Not on the sea, the ridge or in the ravine; on the ground or on the hangar's flat roof.
        let (x, y, z) = (s.pos[0] as f32 / 1000.0, s.pos[1] as f32 / 1000.0, s.pos[2] as f32 / 1000.0);
        let ridge = (280.0..=360.0).contains(&x) && (40.0..=300.0).contains(&y);
        assert!(y > 40.0 && !ridge && (x - 140.0).abs() > 20.0, "{s:?}");
        if (400.0..=460.0).contains(&x) && (40.0..=100.0).contains(&y) {
            assert!((z - 26.0).abs() < 0.11, "{s:?}");
            roofs += 1;
        } else {
            assert!((z - acorpus::ground(x, y)).abs() < 1.5, "{s:?}");
        }
    }
    assert_eq!(roofs, 1, "the hangar roof is a landing spot");
    let plane = AirField::new(&v, PLANE).unwrap();
    assert!(plane.spots.is_empty());
    // Lanes: the airstrip and the spawner, each a take-off and a landing, along the strip, clear and carried.
    assert_eq!(plane.lanes.len(), 4);
    for l in &plane.lanes {
        assert!(l.kind == LANE_TAKEOFF || l.kind == LANE_LANDING);
        assert_eq!(l.flags, LANE_CLEAR | LANE_CARRIED, "{l:?}");
        assert_eq!((l.start[1], l.end[1]), (340_000, 340_000));
        assert_eq!(l.end[0] - l.start[0], 120_000);
    }
    // Drops: two objectives and two teams' spawns, for both classes.
    assert_eq!(heli.drops.len(), 4);
    assert_eq!(plane.drops.len(), 4);
    // The floor: over the tower at least its top plus the clearance, over the open sea the sea clearance.
    assert!(heli.floor_z(230.0, 120.0) >= 75.0);
    assert!(heli.floor_z(236.0, 120.0) >= 75.0, "grown by the clearance radius");
    assert!(heli.floor_z(260.0, 120.0) < 20.0);
    assert!((heli.floor_z(256.0, -200.0) - 4.0).abs() < 0.11, "{}", heli.floor_z(256.0, -200.0));
    assert!((plane.floor_z(256.0, -400.0) - 29.0).abs() < 0.11);
    assert!(heli.top_z(230.0, 120.0).unwrap() >= 70.0);
    assert!(heli.ceiling() > heli.floor_z(230.0, 120.0) + 150.0);
    // The air-only scene: air entries per team instead of lanes, no spots without a helipad but open ground.
    let open = baked("air_open");
    let vo = NavView::open(&open).unwrap();
    let po = AirField::new(&vo, PLANE).unwrap();
    assert_eq!(po.lanes.len(), 2);
    assert!(po.lanes.iter().all(|l| l.kind == LANE_AIR_ENTRY));
    let (t1, t2) = (&po.lanes[0], &po.lanes[1]);
    assert!(t1.start[0] < 0 && t2.start[0] > 512_000, "team 1 enters from the west, team 2 from the east");
}

#[test]
fn ground_only_scenes_have_no_air_layer() {
    let nav = bake(&causeway_build::corpus::stairs().to_bytes(), BakeOptions::default()).unwrap().0;
    let v = NavView::open(&nav).unwrap();
    assert!(v.air.is_none() && v.container.chunk(AIRF).is_none());
}

#[test]
fn helicopter_follows_terrain_through_the_pass_when_threatened() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let a = [240.0, 200.0, 20.0];
    let b = [400.0, 205.0, 20.0];
    let low = heli_plan(&f, a, b, Threat::Threatened);
    let high = heli_plan(&f, a, b, Threat::Transit);
    assert_flyable(&f, &low.points);
    assert_flyable(&f, &high.points);
    let max_z = |p: &HeliPlan| p.points.iter().map(|q| q.pos[2]).fold(f64::NEG_INFINITY, f64::max);
    let mean_agl = |p: &HeliPlan| {
        p.points.iter().map(|q| q.pos[2] - f.floor_z(q.pos[0], q.pos[1])).sum::<f64>() / p.points.len() as f64
    };
    // Through the pass (its floor about 45 m on the 8 m blocks: the saddle is narrow for a 10 m clearance radius),
    // under the ridge's crest floor (67 m). On this short hop climbing to the cruise band does not pay in transit
    // either.
    assert!(max_z(&low) < 62.0, "threatened path climbs to {}", max_z(&low));
    assert!(max_z(&high) < 62.0, "transit path climbs to {}", max_z(&high));
    assert_eq!(low.points.last().unwrap().pos, b);
    // Across the whole valley the transit plan climbs to its cruise band, the threatened one hugs the floor.
    let (a, b) = ([20.0, 300.0, 30.0], [480.0, 120.0, 30.0]);
    let low = heli_plan(&f, a, b, Threat::Threatened);
    let high = heli_plan(&f, a, b, Threat::Transit);
    assert_flyable(&f, &low.points);
    assert_flyable(&f, &high.points);
    assert!(mean_agl(&low) + 4.0 < mean_agl(&high), "{} vs {}", mean_agl(&low), mean_agl(&high));
}

#[test]
fn threatened_helicopter_takes_the_ridge_s_cover() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    // A launcher east of the ridge; the route runs north along the ridge's east foot, in its sight, unless it
    // takes the ridge's cover on the west side.
    let threat =
        ThreatSite { pos: [470.0, 170.0, acorpus::ground(470.0, 170.0) as f64 + 3.0], range_m: 600.0, cost: 4000 };
    let seen = MaskedThreats { field: &f, threats: vec![threat] };
    let at = |x: f64, y: f64| [x, y, f.floor_z(x, y)];
    let (a, b) = (at(360.0, 70.0), at(360.0, 280.0));
    let plain = HeliPlanner::new(&layer, a, b, Threat::Threatened, spec).unwrap().run(&layer).unwrap();
    let masked =
        HeliPlanner::new(&layer, a, b, Threat::Threatened, spec).unwrap().with_exposure(&seen).run(&layer).unwrap();
    assert_flyable(&f, &plain.points);
    assert_flyable(&f, &masked.points);
    let exposed = |p: &HeliPlan| {
        p.points.iter().filter(|q| seen.cost_per_mille(q.pos) > 0).count() as f64 / p.points.len() as f64
    };
    let mean_z = |p: &HeliPlan| p.points.iter().map(|q| q.pos[2]).sum::<f64>() / p.points.len() as f64;
    // The masked route is longer and flies higher (it climbs round the ridge's ends) but stays out of sight.
    assert!(mean_z(&masked) > mean_z(&plain));
    assert!(exposed(&plain) > 0.7, "{}", exposed(&plain));
    assert!(exposed(&masked) < 0.3, "{}", exposed(&masked));
    assert!(masked.length() > plain.length());
    // Under threat the levels are 5 m apart near the floor; DICE's attack height sets the attack hover.
    assert_eq!(&spec.levels(Threat::Threatened)[..6], &[0.0, 5.0, 10.0, 15.0, 20.0, 30.0]);
    assert_eq!(&spec.levels(Threat::Transit)[..3], &[0.0, 10.0, 20.0]);
    let tgt = [200.0, 200.0, acorpus::ground(200.0, 200.0) as f64];
    let hover = causeway_runtime::air::attack_point(&f, tgt, &spec);
    assert!((hover[2] - (tgt[2] + 55.0)).abs() < 1e-9);
    assert!((spec.yaw_rate_at(0.0) - 1.0).abs() < 1e-12 && (spec.yaw_rate_at(40.0) - 0.3).abs() < 1e-12);
}

#[test]
fn helicopter_clears_the_tower_and_lands_on_the_helipad() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let p = heli_plan(&f, [200.0, 120.0, 25.0], [262.0, 121.0, 25.0], Threat::Threatened);
    assert_flyable(&f, &p.points);
    // Around the tower, not over it (it is 70 m tall).
    assert!(p.points.iter().all(|q| q.pos[2] < 60.0));
    assert!(p.length() > 62.0);
    // From the open ground near the objective to the helipad: vertical take-off, flight, hover, landing.
    let pad = f.spots[0];
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    let start = [256.0, 200.0, acorpus::ground(256.0, 200.0) as f64];
    let plan = HeliPlanner::to_spot(&layer, start, &pad, Threat::Transit, spec).unwrap().run(&layer).unwrap();
    let pts = &plan.points;
    assert_eq!(pts[0].kind, AirPointKind::Land);
    assert_eq!(pts[1].kind, AirPointKind::TakeOff);
    assert_eq!(pts[pts.len() - 2].kind, AirPointKind::Hover);
    assert_eq!(pts[pts.len() - 1].kind, AirPointKind::Land);
    assert_eq!(pts[pts.len() - 1].pos, [60.0, 60.0, 2.8]);
    assert_flyable(&f, &pts[1..pts.len() - 1]);
}

#[test]
fn helicopter_time_slicing_gives_the_same_plan() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    let (a, b) = ([20.0, 300.0, 30.0], [480.0, 120.0, 30.0]);
    let whole = HeliPlanner::new(&layer, a, b, Threat::Threatened, spec).unwrap().run(&layer).unwrap();
    for budget in [1u32, 7, 100] {
        let mut p = HeliPlanner::new(&layer, a, b, Threat::Threatened, spec).unwrap();
        let mut steps = 0;
        let r = loop {
            steps += 1;
            if let Some(r) = p.step(&layer, budget) {
                break r.unwrap();
            }
        };
        assert_eq!(r, whole, "budget {budget}");
        assert!(budget == 100 || steps > 10);
    }
    assert_flyable(&f, &whole.points);
}

fn climb_ok(pts: &[AirPoint], gamma: f64) -> bool {
    pts.windows(2).all(|w| {
        let d = ((w[1].pos[0] - w[0].pos[0]).powi(2) + (w[1].pos[1] - w[0].pos[1]).powi(2)).sqrt();
        d < 1e-9 || (w[1].pos[2] - w[0].pos[2]).abs() <= d * tan(gamma) + 1e-6
    })
}

#[test]
fn aeroplane_takes_off_flies_attacks_loiters_and_lands() {
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, PLANE).unwrap();
    let cls = v.classes.iter().find(|c| c.id == PLANE).unwrap();
    let spec = PlaneSpec::for_class(&cls);
    let layer = PlaneLayer::new(&f, spec);
    // The cruise surface: over the floor by the cruise height, climbing at most 0.12 m/m between blocks.
    for by in 0..layer.ch {
        for bx in 0..layer.cw {
            let p = layer.cruise_point(bx, by);
            assert!(p[2] >= f.floor_z(p[0], p[1]) + 60.0 - 0.01 || p[2] >= f.ceiling() - 0.01);
        }
    }
    let to = f.lanes.iter().find(|l| l.kind == LANE_TAKEOFF).unwrap();
    let up = layer.takeoff(to);
    assert_eq!(up.points[0].kind, AirPointKind::Roll);
    assert!(up.points.iter().any(|p| p.kind == AirPointKind::TakeOff));
    assert!(climb_ok(&up.points, spec.gamma_max));
    let last = *up.points.last().unwrap();
    assert!(f.point_ok(last.pos));
    // Across the ridge to the far side, then an attack run on the east objective and a loiter.
    let from = Pose3 { pos: last.pos, yaw: last.yaw };
    let goal = Pose3 { pos: [450.0, 150.0, 140.0], yaw: -HALF_PI };
    let route = layer.plan(from, goal).unwrap();
    assert_eq!(route.violations, 0, "{route:?}");
    assert!(route.clear_of(&f));
    assert!(climb_ok(&route.points, spec.gamma_max));
    assert_flyable(&f, &route.points);
    let attack = layer.attack_run(goal, [420.0, 300.0, acorpus::ground(420.0, 300.0) as f64], PI, 400.0, 80.0).unwrap();
    assert_eq!(attack.violations, 0);
    assert!(attack.clear_of(&f) && climb_ok(&attack.points, spec.gamma_max));
    let lo = layer.loiter([256.0, 200.0], 100.0, 100.0, 2).unwrap();
    assert!(lo.points.iter().all(|p| p.kind == AirPointKind::Loiter));
    let r = ((lo.points[0].pos[0] - 256.0).powi(2) + (lo.points[0].pos[1] - 200.0).powi(2)).sqrt();
    assert!((r - 150.0).abs() < 1e-6, "radius at least the turning radius: {r}");
    assert!(lo.clear_of(&f));
    // Land on the strip from the end of the attack run.
    let end = *attack.points.last().unwrap();
    let ld = f.lanes.iter().find(|l| l.kind == LANE_LANDING).unwrap();
    let down = layer.landing(Pose3 { pos: end.pos, yaw: end.yaw }, ld).unwrap();
    assert_eq!(down.violations, 0);
    assert_eq!(down.points.last().unwrap().kind, AirPointKind::Roll);
    assert!(down.points.iter().any(|p| p.kind == AirPointKind::Land));
    assert!(climb_ok(&down.points, spec.gamma_max));
    assert!(down.clear_of(&f));
    // An air entry on the air-only scene.
    let open = baked("air_open");
    let vo = NavView::open(&open).unwrap();
    let fo = AirField::new(&vo, PLANE).unwrap();
    let lo = PlaneLayer::new(&fo, spec);
    let entry = PlaneLayer::entry_pose(&fo.lanes[0]);
    assert!(fo.point_ok(entry.pos));
    let p = lo.plan(entry, Pose3 { pos: [256.0, 200.0, 150.0], yaw: 0.0 }).unwrap();
    assert_eq!(p.violations, 0);
    assert!(p.clear_of(&fo));
}

#[test]
fn parachute_links_and_pickup_points_reach_the_infantry_mesh() {
    let nav = baked("air_valley");
    let w = World::load(&nav).unwrap();
    let v = w.file().clone();
    let f = AirField::new(&v, HELI).unwrap();
    let foot = AgentClassId(0);
    let links = parachute_links(&w, &f, foot);
    assert_eq!(links.len(), 4, "{links:?}");
    for l in &links {
        let [s, e] = l.waypoints();
        assert!(matches!(s.kind, WaypointKind::LinkStart { kind: LinkKind::Parachute, .. }));
        assert!(matches!(e.kind, WaypointKind::LinkEnd { kind: LinkKind::Parachute, .. }));
        assert!(s.pos[2] >= e.pos[2] + 29.0 && l.fall_s > 5.0);
        assert!(f.point_ok([s.pos[0] as f64, s.pos[1] as f64, s.pos[2] as f64 + 0.01]));
        // The ground leg from the landing point continues the waypoints.
        let leg = w.find_path(foot, e.pos, [40.0, 200.0, acorpus::ground(40.0, 200.0)]).unwrap();
        let all = l.then(&leg);
        assert_eq!(all.len(), leg.points.len() + 1);
        assert!(matches!(all.last().unwrap().kind, WaypointKind::End));
    }
    // A jump from anywhere over land lands within its drift cone; none over the sea.
    let j = parachute_at(&w, &f, foot, [200.0, 200.0, 120.0]).unwrap();
    let d = ((j.ground.pos[0] - 200.0).powi(2) + (j.ground.pos[1] - 200.0).powi(2)).sqrt();
    assert!(d <= j.drift + 0.01);
    assert!(parachute_at(&w, &f, foot, [256.0, 5.0, 60.0]).is_none());
    // Pickups: the helipad (its deck is walkable) and open-ground spots.
    let pk = pickup_points(&w, &f, foot, 5.0);
    assert!(pk.iter().any(|p| p.spot == 0 && p.walk_m < 1.0), "{pk:?}");
    assert!(pk.len() >= 3);
}

#[test]
fn overhangs_are_measured() {
    let scene = acorpus::air_valley().to_bytes();
    let sv = SceneView::open(&scene).unwrap();
    let heli = sv.classes.iter().find(|c| c.id == HELI).unwrap();
    let r = measure_overhangs_scene(&sv, &heli, 1);
    // Since round CW5 the tile cache holds only the tiles that can change (none here): measured from it, nothing.
    let nav = baked("air_valley");
    let v = NavView::open(&nav).unwrap();
    assert_eq!(measure_overhangs(&v, &heli).solid_columns, 0);
    // The hangar (60 x 60 m under a roof 23 m over the ground) is a usable passage; the bridge (a 12 m deck over a
    // 20 m gap) overhangs but is narrower than the clearance disc.
    assert!(r.overhang_cells >= 900 + 200, "{r:?}");
    assert!(r.passage_cells >= 800, "{r:?}");
    assert_eq!(r.usable_components, 1, "{r:?}");
    assert!(r.usable_cells >= 100 && r.usable_cells <= 400, "{r:?}");
}

#[test]
fn bakes_are_deterministic() {
    let s = acorpus::air_valley().to_bytes();
    let a = bake(&s, BakeOptions::default()).unwrap().0;
    let b = bake(&s, BakeOptions::default()).unwrap().0;
    assert_eq!(a, b);
    #[cfg(feature = "parallel")]
    {
        let c = bake(&s, BakeOptions { threads: 4 }).unwrap().0;
        assert_eq!(a, c, "parallel bake differs");
    }
}

fn hash_points(h: &mut Hash128, pts: &[AirPoint]) {
    for p in pts {
        for v in [p.pos[0], p.pos[1], p.pos[2], p.yaw, p.t] {
            h.update(&v.to_bits().to_le_bytes());
        }
        h.update(&[p.kind as u8]);
    }
}

/// The AIRF chunk and fixed air plans per scene, hashed: against goldens/air.txt (recorded on x86_64, checked on
/// i686 too). Only the air layer goes in (the ground bake has its own goldens).
fn air_line(name: &str, nav: &[u8]) -> String {
    let v = NavView::open(nav).unwrap();
    let airf = v.container.chunk(AIRF).unwrap().data;
    let a = v.air.unwrap();
    let mut h = Hash128::new();
    let mut n = (0, 0, 0);
    let heli = AirField::new(&v, HELI).unwrap();
    let plane = AirField::new(&v, PLANE).unwrap();
    let cases: [([f64; 3], [f64; 3]); 3] = [
        ([240.0, 200.0, 20.0], [400.0, 205.0, 20.0]),
        ([200.0, 120.0, 25.0], [262.0, 121.0, 25.0]),
        ([20.0, 300.0, 30.0], [480.0, 120.0, 30.0]),
    ];
    for (a, b) in cases {
        for threat in [Threat::Threatened, Threat::Transit] {
            n.0 += 1;
            let spec = HeliSpec::default();
            let layer = HeliLayer::new(&heli, &spec);
            match HeliPlanner::new(&layer, a, b, threat, spec).and_then(|mut p| p.run(&layer)) {
                Ok(p) => {
                    n.1 += 1;
                    n.2 += p.points.len();
                    h.update(format!("{} {}", p.cost, p.expansions).as_bytes());
                    hash_points(&mut h, &p.points);
                }
                Err(e) => {
                    h.update(format!("{e:?}").as_bytes());
                }
            }
        }
    }
    let cls = v.classes.iter().find(|c| c.id == PLANE).unwrap();
    let pl = PlaneLayer::new(&plane, PlaneSpec::for_class(&cls));
    let entry = match plane.lanes.iter().find(|l| l.kind == LANE_TAKEOFF) {
        Some(l) => {
            let up = pl.takeoff(l);
            hash_points(&mut h, &up.points);
            let e = *up.points.last().unwrap();
            Pose3 { pos: e.pos, yaw: e.yaw }
        }
        None => PlaneLayer::entry_pose(&plane.lanes[0]),
    };
    n.0 += 1;
    if let Ok(p) = pl.plan(entry, Pose3 { pos: [450.0, 150.0, 140.0], yaw: -HALF_PI }) {
        n.1 += 1;
        n.2 += p.points.len();
        h.update(format!("{} {} {}", p.raised, p.inserted, p.violations).as_bytes());
        hash_points(&mut h, &p.points);
    }
    format!(
        "{name} airf={} airf_bytes={} classes={} spots={} lanes={} drops={} tiles={} | plans={} ok={} points={} hash={}",
        hex(&hash128(airf)),
        airf.len(),
        a.classes.len(),
        a.spots.len(),
        a.lanes.len(),
        a.drops.len(),
        a.tiles.len(),
        n.0,
        n.1,
        n.2,
        hex(&h.finish())
    )
}

#[test]
fn air_layer_matches_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/air.txt");
    let mut current = BTreeMap::new();
    for name in acorpus::NAMES {
        let nav = baked(name);
        let l1 = air_line(name, &nav);
        assert_eq!(l1, air_line(name, &nav.clone()), "{name}: two loads differ");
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
    assert!(diff.is_empty(), "air goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
