//! Boats (round CW7) on the water scenes: the water layer (depth >= draft, the waterline band, the shore buffer),
//! boat planning on it (the hybrid's boat kind with DICE's patrol boat, the receding horizon), the `WATR` chunk's
//! transition links (beach, dock, spawner seats), a destructible bridge opening the water, determinism and goldens
//! shared by x86_64 and i686.

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::golden::Goldens;
use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake, corpus, wcorpus};
use causeway_format::NavView;
use causeway_format::hash::{Hash128, hex};
use causeway_format::nav::{AREA_GROUND, AREA_SHALLOW};
use causeway_format::watr::{WaterLink, XL_ALIGHT, XL_BEACH, XL_BOARD, XL_DOCK, XL_MAIN_ISLAND, XL_SPAWN_SEAT};
use causeway_runtime::vehicle::fmath::{HALF_PI, wrap_pi};
use causeway_runtime::vehicle::{Pose, Status, VehiclePlan, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
use causeway_runtime::{AgentClassId, NavEvent, QueryError, RebuildBudget, World, water};

const INF: AgentClassId = AgentClassId(0);
const BOAT: AgentClassId = AgentClassId(3);

fn baked(name: &str) -> Vec<u8> {
    let (nav, r) = bake(&wcorpus::scene(name).unwrap().to_bytes(), BakeOptions::default()).unwrap();
    assert_eq!(r.bad_triangulations, 0, "{name}: {}", r.line());
    nav
}

fn pose(x: f64, y: f64, yaw: f64) -> Pose {
    Pose { pos: [x, y, 0.0], yaw }
}

fn plan(w: &World<'_>, a: Pose, b: Pose) -> Result<VehiclePlan, QueryError> {
    VehiclePlanner::new(w, BOAT, VehicleSpec::RHIB, a, 0.0, b, VehiclePlanOptions::boat())?.run(w)
}

/// Drive window after window from `a` to `b` (each window from the previous one's end), at most `max` windows.
fn drive(w: &World<'_>, a: Pose, b: Pose, max: usize) -> Vec<VehiclePlan> {
    try_drive(w, a, b, max).unwrap()
}

fn try_drive(w: &World<'_>, a: Pose, b: Pose, max: usize) -> Result<Vec<VehiclePlan>, QueryError> {
    let mut out = Vec::new();
    let mut at = a;
    for _ in 0..max {
        let p = plan(w, at, b)?;
        let done = p.reaches_goal;
        let e = *p.points.last().unwrap();
        at = Pose { pos: e.pos, yaw: e.yaw };
        out.push(p);
        if done {
            break;
        }
    }
    Ok(out)
}

fn on(w: &World<'_>, c: AgentClassId, p: [f64; 3], d: f32) -> bool {
    w.nearest_in(c, [p[0] as f32, p[1] as f32, p[2] as f32], [d, d, 1.0]).is_ok()
}

fn mm(p: [i32; 3]) -> [f64; 3] {
    water::mm(p)
}

#[test]
fn water_layer_follows_draft_band_and_shore_buffer() {
    let nav = baked("pier");
    let w = World::load(&nav).unwrap();
    // Open water: on the layer, at the surface.
    let p = w.nearest_in(BOAT, [85.0, 40.0, 0.0], [0.5, 0.5, 0.5]).expect("open water");
    assert!(p.pos[2].abs() < 0.25, "surface height {}", p.pos[2]);
    // Under the pier deck (1.0 m over the water, inside the 2 m band) and within the radius of its piles: off.
    assert!(!on(&w, BOAT, [53.0, 40.0, 0.0], 0.1), "a boat under the pier deck");
    assert!(!on(&w, BOAT, [57.5, 40.0, 0.0], 0.1), "a boat inside the shore buffer of the pier");
    // The quay: the layer keeps the class radius (2.2 m) from the wall at y 20 (depth is 6 m right at it).
    assert!(!on(&w, BOAT, [85.0, 21.5, 0.0], 0.1), "a boat within its radius of the quay");
    assert!(on(&w, BOAT, [85.0, 23.5, 0.0], 0.1), "no water 3.5 m off the quay");
    // Nothing on land.
    assert!(!on(&w, BOAT, [85.0, 10.0, 2.0], 2.0));
    // Classes: the boat polygons are deep water (6 m) here; the beach scene has shallow polygons too.
    let v = NavView::open(&nav).unwrap();
    let areas = |v: &NavView<'_>| -> Vec<u8> {
        let mut a: Vec<u8> = v
            .tiles
            .iter()
            .filter(|r| r.key.layer == 3)
            .flat_map(|r| v.tile(r.key).unwrap().polys.iter().map(|p| p.area).collect::<Vec<_>>())
            .collect();
        a.sort_unstable();
        a.dedup();
        a
    };
    assert_eq!(areas(&v), vec![AREA_GROUND]);
    let beach = baked("beach");
    assert_eq!(areas(&NavView::open(&beach).unwrap()), vec![AREA_GROUND, AREA_SHALLOW]);
    // The draft: the beach layer starts where the water is 0.6 m deep (y 45) plus the 2.2 m radius.
    let bw = World::load(&beach).unwrap();
    assert!(!on(&bw, BOAT, [50.0, 46.0, 0.0], 0.1) && on(&bw, BOAT, [50.0, 49.0, 0.0], 0.1));
}

#[test]
fn water_blocker_stops_boats_only() {
    // corpus `shore`: a boom (a water blocker) at x 40 .. 40.3, y 0 .. 10 reaching 0.3 m over the water.
    let (nav, _) = bake(&corpus::scene("shore").unwrap().to_bytes(), BakeOptions::default()).unwrap();
    let w = World::load(&nav).unwrap();
    assert!(!on(&w, BOAT, [40.15, 5.0, 0.0], 0.5), "a boat on the boom");
    assert!(on(&w, BOAT, [44.0, 22.0, 0.0], 0.1), "no open water east of the pier");
}

#[test]
fn boat_goes_round_the_pier() {
    let nav = baked("pier");
    let w = World::load(&nav).unwrap();
    let (a, b) = (pose(30.0, 35.0, HALF_PI), pose(80.0, 35.0, -HALF_PI));
    let plans = drive(&w, a, b, 6);
    let last = plans.last().unwrap();
    assert!(last.reaches_goal && last.status == Status::Done, "{:?}", last.status);
    // Every point stays clear of the pier (x 50 .. 56 up to y 63) by the class radius.
    for p in &plans {
        for q in &p.points {
            let inside = q.pos[0] > 47.8 && q.pos[0] < 58.2 && q.pos[1] < 65.2;
            assert!(!inside, "trajectory point {:?} at the pier", q.pos);
            assert!(q.speed <= VehicleSpec::RHIB.v_max + 1e-9);
        }
    }
    // It had to go north past the pier's end.
    let north = plans.iter().flat_map(|p| p.points.iter()).map(|q| q.pos[1]).fold(f64::MIN, f64::max);
    assert!(north > 65.0, "max y {north}");
}

#[test]
fn river_bridge_clearance() {
    let nav = baked("river");
    let w = World::load(&nav).unwrap();
    // Under the high bridge (4 m clearance): on the layer and passable.
    assert!(on(&w, BOAT, [54.0, 40.0, 0.0], 0.1), "no water under the high bridge");
    let plans = drive(&w, pose(10.0, 40.0, 0.0), pose(95.0, 40.0, 0.0), 4);
    assert!(plans.last().unwrap().reaches_goal, "the boat does not pass under the high bridge");
    // The low bridge (1.2 m over the water) blocks: no water under it, and the far reach is another island.
    assert!(!on(&w, BOAT, [114.0, 40.0, 0.0], 0.1), "water under the low bridge");
    let a = w.nearest(BOAT, [95.0, 40.0, 0.0], 1.0).unwrap();
    let b = w.nearest(BOAT, [145.0, 40.0, 0.0], 1.0).unwrap();
    assert_ne!(w.island(a.poly), w.island(b.poly), "the low bridge does not split the river");
    // The bridges are walkable for infantry above.
    assert!(on(&w, INF, [54.0, 30.0, 4.5], 0.5) && on(&w, INF, [114.0, 30.0, 1.6], 0.5));
}

fn links(nav: &[u8]) -> Vec<WaterLink> {
    let w = World::load(nav).unwrap();
    water::links(&w, BOAT)
}

#[test]
fn beach_landing_points() {
    let nav = baked("beach");
    let w = World::load(&nav).unwrap();
    let l = links(&nav);
    let beach: Vec<&WaterLink> = l.iter().filter(|l| l.kind == XL_BEACH).collect();
    assert!(beach.len() >= 3 && beach.len() <= 5, "{} beach points along 100 m: {l:?}", beach.len());
    for x in &beach {
        let (wp, lp) = (mm(x.water), mm(x.land));
        assert_eq!(x.flags & (XL_BOARD | XL_ALIGHT | XL_MAIN_ISLAND), XL_BOARD | XL_ALIGHT | XL_MAIN_ISLAND);
        assert!(on(&w, BOAT, wp, 0.05), "water point {wp:?} off the layer");
        assert!(on(&w, INF, lp, 0.05), "land point {lp:?} off the infantry mesh");
        assert!(lp[2] >= -0.55 && lp[2] <= 1.05, "land height {}", lp[2]);
        // Facing the shore (south, -y).
        assert!(wrap_pi(x.yaw_mrad as f64 / 1000.0 + HALF_PI).abs() < 0.35, "yaw {}", x.yaw_mrad);
    }
    for (i, a) in beach.iter().enumerate() {
        for b in &beach[i + 1..] {
            let (dx, dy) = ((a.water[0] - b.water[0]) as f64, (a.water[1] - b.water[1]) as f64);
            let d = (dx * dx + dy * dy).sqrt() / 1000.0;
            assert!(d >= 25.0, "beach points {d} m apart");
        }
    }
    // A boat plans to a landing point.
    let x = beach[0];
    let goal = pose(mm(x.water)[0], mm(x.water)[1], x.yaw_mrad as f64 / 1000.0);
    let plans = drive(&w, pose(50.0, 85.0, -HALF_PI), goal, 4);
    assert!(plans.last().unwrap().reaches_goal);
}

#[test]
fn dock_and_spawner_links() {
    let nav = baked("pier");
    let w = World::load(&nav).unwrap();
    let l = links(&nav);
    let docks: Vec<&WaterLink> = l.iter().filter(|l| l.kind == XL_DOCK).collect();
    assert!(docks.len() >= 4, "{l:?}");
    for d in &docks {
        assert_eq!(d.site, 1);
        let (wp, lp) = (mm(d.water), mm(d.land));
        // On the deck (1.4 m), or on the quay (2 m) where the pier's footprint starts.
        assert!(lp[2] > 1.15 && lp[2] < 2.25, "dock land {lp:?} not on the deck");
        assert!(on(&w, BOAT, wp, 0.05) && on(&w, INF, lp, 0.05));
        assert!(d.radius_mm < 7000, "dock gap {}", d.radius_mm);
    }
    // No beach on a quay 2 m over the water.
    assert!(l.iter().all(|l| l.kind != XL_BEACH), "{l:?}");
    let seats: Vec<&WaterLink> = l.iter().filter(|l| l.kind == XL_SPAWN_SEAT).collect();
    assert_eq!(seats.len(), 2, "{l:?}");
    for (k, s) in seats.iter().enumerate() {
        assert_eq!((s.site, s.seat, s.radius_mm), (2, k as u8, 5000));
        // The bow points north (the site's right axis is +x).
        assert!(wrap_pi(s.yaw_mrad as f64 / 1000.0 - HALF_PI).abs() < 0.002, "yaw {}", s.yaw_mrad);
        assert!((mm(s.land)[2] - 1.4).abs() < 0.25, "seat land {:?}", s.land);
    }
    // The WATR records.
    let v = NavView::open(&nav).unwrap();
    let wv = v.water.unwrap();
    let c = wv.class(3).unwrap();
    assert_eq!((c.draft_mm, c.above_mm, c.shallow_mm, c.radius_mm), (600, 2000, 1200, 2200));
    assert!(c.polys > 0);
    assert_eq!(wv.bodies.len(), 1);
    assert_eq!(wv.bodies.get(0).unwrap().surface_mm, 0);
}

#[test]
fn destroyed_bridge_opens_the_river() {
    // corpus `destructible_bridge`: the deck (0.3 m over the -1 m river, inside the band) splits the boat layer;
    // its collapse into the river bed (rubble 1.4 m under the surface) opens it, rebuilt from the boat's own cache.
    let (nav, _) = bake(&corpus::scene("destructible_bridge").unwrap().to_bytes(), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let ends = |w: &World<'_>| {
        let a = w.nearest(BOAT, [20.0, 3.0, -1.0], 1.0).unwrap();
        let b = w.nearest(BOAT, [20.0, 27.0, -1.0], 1.0).unwrap();
        w.island(a.poly) == w.island(b.poly)
    };
    assert!(!ends(&w), "boats pass under the intact deck");
    let inv = w.apply(&NavEvent::PartState { object: 300, part: 0, state: 1 });
    assert!(inv.tiles.iter().any(|k| k.layer == 3), "the boat layer is not invalidated: {inv:?}");
    let r = w.rebuild(RebuildBudget::default(), &Rebuilder::new(&w.classes().to_vec()));
    assert_eq!(r.pending, 0);
    assert!(ends(&w), "the river stays split after the deck fell");
}

/// Fixed boat plans and the transition links per water scene, hashed: identical on two loads and against
/// goldens/water.txt (recorded on x86_64, checked on i686 too).
fn water_line(name: &str, nav: &[u8]) -> String {
    let w = World::load(nav).unwrap();
    let mut h = Hash128::new();
    h.update(&causeway_format::hash::hash128(nav));
    let cases: Vec<(Pose, Pose)> = match name {
        "pier" => vec![
            (pose(30.0, 35.0, HALF_PI), pose(80.0, 35.0, -HALF_PI)),
            (pose(100.0, 80.0, 0.0), pose(62.0, 45.0, HALF_PI)),
        ],
        "river" => {
            vec![(pose(10.0, 40.0, 0.0), pose(95.0, 40.0, 0.0)), (pose(95.0, 40.0, 0.0), pose(140.0, 40.0, 0.0))]
        }
        _ => vec![(pose(10.0, 90.0, 0.0), pose(90.0, 60.0, -HALF_PI))],
    };
    let mut n = (0, 0);
    for &(a, b) in &cases {
        let plans = match try_drive(&w, a, b, 4) {
            Ok(p) => p,
            Err(e) => {
                h.update(format!("{e:?}").as_bytes());
                Vec::new()
            }
        };
        for p in plans {
            n.0 += 1;
            h.update(format!("{:?} {} {} {} {}", p.status, p.cost, p.expansions, p.shot, p.squeezed).as_bytes());
            for q in &p.points {
                for v in [q.pos[0], q.pos[1], q.pos[2], q.yaw, q.speed, q.t] {
                    h.update(&v.to_bits().to_le_bytes());
                }
            }
            n.1 += p.points.len();
        }
    }
    let l = water::links(&w, BOAT);
    let count = |k: u8| l.iter().filter(|x| x.kind == k).count();
    format!(
        "{name} links=beach:{},dock:{},seat:{} windows={} points={} hash={}",
        count(XL_BEACH),
        count(XL_DOCK),
        count(XL_SPAWN_SEAT),
        n.0,
        n.1,
        hex(&h.finish())
    )
}

#[test]
fn water_is_deterministic_and_matches_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/water.txt");
    let mut current = BTreeMap::new();
    for name in wcorpus::NAMES {
        let nav = baked(name);
        assert_eq!(nav, baked(name), "{name}: two bakes differ");
        let l1 = water_line(name, &nav);
        assert_eq!(l1, water_line(name, &nav.clone()), "{name}: two loads differ");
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
    assert!(diff.is_empty(), "water goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}
