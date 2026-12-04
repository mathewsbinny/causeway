//! Hybrid helicopter flight (round CW8b): transit height where it is safe, nap-of-the-earth only near threats,
//! refined while flying; on the `air_valley` scene of `causeway_build::acorpus`.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::acorpus::{self, HELI};
use causeway_build::golden::Goldens;
use causeway_build::{BakeOptions, bake};
use causeway_format::NavView;
use causeway_format::hash::{Hash128, hex};
use causeway_runtime::air::{
    AirField, AirPoint, AirPointKind, HeliLayer, HeliSpec, HybridPlanner, HybridSpec, ThreatSite, ThreatZones,
};

fn baked() -> Vec<u8> {
    bake(&acorpus::scene("air_valley").unwrap().to_bytes(), BakeOptions::default()).unwrap().0
}

/// A threat with its eye 3 m over the ground.
fn threat(x: f64, y: f64, range_m: f64) -> ThreatSite {
    ThreatSite { pos: [x, y, acorpus::ground(x as f32, y as f32).max(0.0) as f64 + 3.0], range_m, cost: 4000 }
}

fn zones<'f, 'a>(f: &'f AirField<'a>, threats: Vec<ThreatSite>) -> ThreatZones<'f, 'a> {
    ThreatZones::new(f, threats, HeliSpec::default().cruise_m, HybridSpec::default())
}

fn agl(f: &AirField<'_>, p: &AirPoint) -> f64 {
    p.pos[2] - f.floor_z(p.pos[0], p.pos[1])
}

/// Every flown point is on or above the floor, every flown segment clear, times rising.
fn assert_flyable(f: &AirField<'_>, pts: &[AirPoint]) {
    let fly = |p: &AirPoint| matches!(p.kind, AirPointKind::Fly | AirPointKind::Hover | AirPointKind::Loiter);
    for w in pts.windows(2) {
        if fly(&w[0]) {
            assert!(f.point_ok(w[0].pos), "below the floor: {:?}", w[0]);
        }
        if fly(&w[0]) && fly(&w[1]) {
            assert!(f.segment_clear(w[0].pos, w[1].pos), "segment under the floor: {:?} -> {:?}", w[0], w[1]);
        }
        assert!(w[1].t >= w[0].t);
    }
}

/// Along-route distance of each point.
fn along(pts: &[AirPoint]) -> Vec<f64> {
    let mut s = 0.0;
    let mut out = vec![0.0];
    for w in pts.windows(2) {
        s += ((w[1].pos[0] - w[0].pos[0]).powi(2) + (w[1].pos[1] - w[0].pos[1]).powi(2)).sqrt();
        out.push(s);
    }
    out
}

/// The route down the valley west of the ridge, past the pass (y = 200), from the sea to the airstrip.
const A: [f64; 2] = [250.0, -150.0];
const B: [f64; 2] = [250.0, 550.0];

fn at(f: &AirField<'_>, p: [f64; 2]) -> [f64; 3] {
    [p[0], p[1], f.floor_z(p[0], p[1]) + 50.0]
}

#[test]
fn crossing_a_zone_descends_before_it_is_masked_inside_and_climbs_after() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    // A launcher east of the ridge sees through the pass.
    let z = zones(&f, vec![threat(400.0, 200.0, 160.0)]);
    let mut h = HybridPlanner::new(&layer, at(&f, A), at(&f, B), &z, spec).unwrap();
    let transit = h.transit().points.clone();
    let seen_transit: Vec<usize> = (0..transit.len()).filter(|&i| z.sees(transit[i].pos)).collect();
    assert!(!seen_transit.is_empty(), "the transit route is in the launcher's sight at the pass");
    assert_eq!(h.stretches().len(), 1);
    assert!(!h.stretches()[0].refined);
    h.run(&layer);
    let pts = h.points();
    assert_flyable(&f, &pts);
    let seen = pts.iter().filter(|p| z.sees(p.pos)).count();
    assert!(seen * 5 <= seen_transit.len(), "in sight at {seen} points, transit {}", seen_transit.len());
    // Low where the transit route was first seen: it descended before the zone.
    let s = along(&pts);
    let s_in = h.along()[seen_transit[0]];
    let k = s.iter().position(|&d| d >= s_in).unwrap();
    let edge = agl(&f, &transit[seen_transit[0]]);
    assert!(
        agl(&f, &pts[k]) < 25.0 && agl(&f, &pts[k]) < edge / 2.0,
        "{} m over the floor at the zone edge",
        agl(&f, &pts[k])
    );
    // At transit height at both ends, far from the launcher.
    assert!(agl(&f, &pts[2]) > 35.0 && agl(&f, &pts[pts.len() - 3]) > 35.0);
    assert_eq!(pts.last().unwrap().pos, at(&f, B));
}

#[test]
fn far_from_threats_the_route_stays_at_transit_height() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    let z = zones(&f, vec![threat(-250.0, 700.0, 120.0)]);
    let mut h = HybridPlanner::new(&layer, at(&f, A), at(&f, B), &z, spec).unwrap();
    assert!(h.stretches().is_empty());
    assert!(h.step(&layer, 1));
    let pts = h.points();
    assert_eq!(pts, h.transit().points);
    let inner = &pts[10..pts.len() - 10];
    let mean = inner.iter().map(|p| agl(&f, p)).sum::<f64>() / inner.len() as f64;
    assert!(mean > 35.0, "mean {mean} m over the floor");
}

/// Two launchers on the beach whose zones nearly touch along a route over the sea.
fn two_zones<'f, 'a>(f: &'f AirField<'a>) -> ThreatZones<'f, 'a> {
    zones(f, vec![threat(150.0, 20.0, 130.0), threat(450.0, 20.0, 130.0)])
}

#[test]
fn two_near_zones_make_no_yo_yo() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    let z = two_zones(&f);
    let (a, b) = ([-250.0, -60.0], [750.0, -60.0]);
    let mut h = HybridPlanner::new(&layer, at(&f, a), at(&f, b), &z, spec).unwrap();
    assert_eq!(h.stretches().len(), 1, "{:?}", h.stretches());
    h.run(&layer);
    let pts = h.points();
    assert_flyable(&f, &pts);
    // Between the zones (x 280..320 lies outside both ranges) the helicopter stays low.
    let gap: Vec<f64> = pts.iter().filter(|p| p.pos[0] > 270.0 && p.pos[0] < 330.0).map(|p| agl(&f, p)).collect();
    assert!(!gap.is_empty());
    let max = gap.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(max < 15.0, "climbs to {max} m between the zones");
}

#[test]
fn refinement_is_the_same_for_any_budget_split_and_the_first_plan_is_cheap() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    let z = zones(&f, vec![threat(400.0, 200.0, 160.0), threat(150.0, 20.0, 130.0)]);
    let mut whole = HybridPlanner::new(&layer, at(&f, A), at(&f, B), &z, spec).unwrap();
    // The first plan: the transit route, ready at once and cheap.
    assert!(whole.transit().expansions < 5_000, "{}", whole.transit().expansions);
    assert_eq!(whole.points(), whole.transit().points);
    assert!(whole.urgent(0.0) || whole.next_unrefined_m().unwrap() > HybridSpec::default().lookahead_m);
    whole.run(&layer);
    let want = whole.points();
    for budget in [1u32, 37, 1000] {
        let mut h = HybridPlanner::new(&layer, at(&f, A), at(&f, B), &z, spec).unwrap();
        let mut steps = 0;
        while !h.step(&layer, budget) {
            steps += 1;
            // Flyable while refining.
            if steps % 200 == 0 {
                assert_flyable(&f, &h.points());
            }
        }
        assert_eq!(h.points(), want, "budget {budget}");
    }
}

#[test]
fn a_moved_threat_replans_only_its_stretch() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(&f, &spec);
    // Two zones far apart along a route over the sea.
    let (a, b) = ([-250.0, -60.0], [750.0, -60.0]);
    let z1 = zones(&f, vec![threat(-180.0, 20.0, 110.0), threat(700.0, 20.0, 110.0)]);
    let mut h = HybridPlanner::new(&layer, at(&f, a), at(&f, b), &z1, spec).unwrap();
    assert_eq!(h.stretches().len(), 2, "{:?}", h.stretches());
    h.run(&layer);
    let first = h.stretches();
    // The second threat moves; the first stretch is kept.
    let z2 = zones(&f, vec![threat(-180.0, 20.0, 110.0), threat(710.0, 25.0, 110.0)]);
    let pending = h.update_threats(&layer, &z2);
    assert_eq!(pending, 1);
    let now = h.stretches();
    assert!(now[0].refined && now[0].expansions == first[0].expansions);
    assert!(!now[1].refined);
    h.run(&layer);
    assert_flyable(&f, &h.points());
}

fn case_line(name: &str, f: &AirField<'_>, threats: Vec<ThreatSite>, a: [f64; 2], b: [f64; 2]) -> String {
    let spec = HeliSpec::default();
    let layer = HeliLayer::new(f, &spec);
    let z = zones(f, threats);
    let mut h = HybridPlanner::new(&layer, at(f, a), at(f, b), &z, spec).unwrap();
    let first = h.transit().points.len();
    h.run(&layer);
    let pts = h.points();
    let mut hs = Hash128::new();
    for p in h.transit().points.iter().chain(&pts) {
        for c in p.pos {
            hs.update(&c.to_le_bytes());
        }
        hs.update(&p.yaw.to_le_bytes()).update(&p.t.to_le_bytes()).update(&[p.kind as u8]);
    }
    for s in h.stretches() {
        hs.update(&s.start_m.to_le_bytes()).update(&s.end_m.to_le_bytes()).update(&[s.failed as u8]);
    }
    format!("{name} stretches={} first={first} points={} hash={}", h.stretches().len(), pts.len(), hex(&hs.finish()))
}

/// A golden case: name, threats, route ends.
type Case = (&'static str, Vec<ThreatSite>, [f64; 2], [f64; 2]);

#[test]
fn hybrid_matches_goldens() {
    let nav = baked();
    let v = NavView::open(&nav).unwrap();
    let f = AirField::new(&v, HELI).unwrap();
    let mut current = BTreeMap::new();
    let cases: [Case; 3] = [
        ("pass", vec![threat(400.0, 200.0, 160.0)], A, B),
        ("two_beach", vec![threat(150.0, 20.0, 130.0), threat(450.0, 20.0, 130.0)], [-250.0, -60.0], [750.0, -60.0]),
        ("far", vec![threat(-250.0, 700.0, 120.0)], A, B),
    ];
    for (name, t, a, b) in cases {
        current.insert(name.to_string(), case_line(name, &f, t, a, b));
    }
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/hybrid.txt");
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let g = Goldens::parse(&text);
    let diff = g.diff(&current);
    if let Ok(reason) = std::env::var("CAUSEWAY_BLESS_REASON") {
        if !diff.is_empty() {
            std::fs::write(&path, g.bless(&current, &reason)).unwrap();
        }
        return;
    }
    assert!(diff.is_empty(), "hybrid goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
