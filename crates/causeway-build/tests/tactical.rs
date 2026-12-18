//! The tactical layer (round CW11) on the tactical scene ([`causeway_build::tcorpus`]): deterministic bakes,
//! exact lines of sight, cover that disappears when its wall is breached (and equals a fresh bake of the breached
//! state), the tower perch ranking first for a sniper, distinct lanes through the three doors, chokes at the
//! doors, and the danger overlay.

use causeway_build::rebuild::Rebuilder;
use causeway_build::{BakeOptions, bake, bake_states, tcorpus, wcorpus};
use causeway_format::NavView;
use causeway_format::tact::{CHOKE_LADDER, CHOKE_PORTAL, COVER_FULL, COVER_HALF, ROLE_MG, ROLE_SNIPER};
use causeway_runtime::tact::{CROUCH, Cover, CoverQuery, DangerCost, LaneCost, STAND, Tactical, Vantage, VantageQuery};
use causeway_runtime::{AgentClassId, AreaCosts, NavEvent, PlanOptions, RebuildBudget, World};

const INF: AgentClassId = AgentClassId(0);

fn baked() -> (Vec<u8>, Vec<u8>) {
    let sb = tcorpus::tactics().to_bytes();
    let (nav, _) = bake(&sb, BakeOptions::default()).unwrap();
    (sb, nav)
}

fn covers_near(t: &Tactical<'_>, w: &World<'_>, c: [f32; 3], r: f32) -> Vec<Cover> {
    let mut out = Vec::new();
    let q = CoverQuery { center: c, radius: r, dz: 2.0, threat: None, min_kind: COVER_HALF, verify: false };
    t.cover(w, &q, &mut out);
    out
}

#[test]
fn tact_bake_is_deterministic_and_reported() {
    let (sb, a) = baked();
    let (b, _) = bake(&sb, BakeOptions::default()).unwrap();
    assert_eq!(a, b, "two bakes differ");
    let (c, _) = bake(&sb, BakeOptions { threads: 3 }).unwrap();
    assert_eq!(a, c, "the threaded bake differs");
    let v = NavView::open(&a).unwrap();
    let t = v.tact.expect("TACT chunk");
    assert!(t.covers.len() > 20 && t.points.len() > 100 && t.clusters.len() > 40, "{:?}", t.params);
    assert!(v.meta().iter().any(|(k, val)| k == "tact_report" && val.contains("lanes=")));
}

#[test]
fn lines_of_sight_follow_the_solid() {
    let (_, nav) = baked();
    let w = World::load(&nav).unwrap();
    let t = Tactical::load(&w).unwrap();
    assert!(t.visible(&w, [10.0, 10.0, 1.6], [100.0, 10.0, 1.6]), "open field");
    assert!(!t.visible(&w, [65.0, 10.0, 1.6], [65.0, 30.0, 1.6]), "through the static wall");
    assert!(t.visible(&w, [65.0, 10.0, 2.5], [65.0, 30.0, 2.5]), "over the 2.2 m wall");
    assert!(!t.visible(&w, [153.0, 25.0, 1.0], [153.0, 35.0, 1.0]), "through the destructible wall");
    // Cluster pairs across the open field see each other at every posture; across the wall at none.
    let (a, b) = (t.cluster_at([10.0, 10.0, 0.0]).unwrap(), t.cluster_at([100.0, 10.0, 0.0]).unwrap());
    assert_eq!(t.sees(&w, a, b), 7);
    // Exposure behind the wall's north face is below the open field's.
    let behind = t.exposure_at([65.0, 21.0, 0.0], STAND).unwrap();
    let open = t.exposure_at([100.0, 60.0, 0.0], STAND).unwrap();
    assert!(behind < open, "behind {behind} open {open}");
}

#[test]
fn cover_behind_a_breached_wall_disappears() {
    let (sb, nav) = baked();
    let mut w = World::load(&nav).unwrap();
    let mut t = Tactical::load(&w).unwrap();
    let mut out = Vec::new();
    let q = CoverQuery {
        center: [153.0, 29.3, 0.0],
        radius: 3.0,
        dz: 2.0,
        threat: Some([153.0, 60.0, 0.0]),
        min_kind: COVER_FULL,
        verify: true,
    };
    t.cover(&w, &q, &mut out);
    assert!(!out.is_empty(), "no full cover behind the intact wall");
    assert!(out.iter().all(|c| c.part == 0 && c.dir[1] > 0.9), "{out:?}");
    // Breach it and rebuild.
    let inv = w.apply(&NavEvent::PartState { object: tcorpus::WALL_OBJECT, part: 0, state: 1 });
    assert!(!inv.tiles.is_empty());
    let b = Rebuilder::new(&w.classes().to_vec());
    let r = w.rebuild(RebuildBudget::default(), &b);
    assert_eq!(r.pending, 0);
    let done = t.refresh(&w, &r.rebuilt);
    assert!(!done.is_empty(), "no tile refreshed");
    t.cover(&w, &q, &mut out);
    assert!(out.is_empty(), "cover still there after the breach: {out:?}");
    let low = CoverQuery { min_kind: COVER_HALF, threat: None, verify: false, ..q };
    t.cover(&w, &low, &mut out);
    assert!(out.is_empty(), "rubble counted as cover: {out:?}");
    // The refreshed tiles equal a fresh bake of the breached state.
    let states = w.part_states().to_vec();
    let (fresh, _) = bake_states(&sb, BakeOptions::default(), &states).unwrap();
    let fw = World::load(&fresh).unwrap();
    let ft = Tactical::load(&fw).unwrap();
    let key = |c: &Cover| (c.pos, c.dir, c.height, c.kind, c.part);
    let a: Vec<_> = covers_near(&t, &w, [153.0, 30.0, 0.0], 12.0).iter().map(key).collect();
    let b: Vec<_> = covers_near(&ft, &fw, [153.0, 30.0, 0.0], 12.0).iter().map(key).collect();
    assert_eq!(a, b, "refreshed cover differs from a fresh bake");
    // Lines of sight through the breach open.
    assert!(t.visible(&w, [153.0, 25.0, 1.0], [153.0, 35.0, 1.0]));
}

#[test]
fn the_tower_ranks_first_for_a_sniper() {
    let (_, nav) = baked();
    let w = World::load(&nav).unwrap();
    let t = Tactical::load(&w).unwrap();
    let mut out: Vec<Vantage> = Vec::new();
    let q = VantageQuery { center: None, radius: 0.0, role: ROLE_SNIPER, team: 0, objectives: vec![] };
    t.vantage_points(&w, &q, &mut out);
    let top = out.first().expect("no sniper perch");
    assert!((17.0..=23.0).contains(&top.pos[0]) && (64.0..=70.0).contains(&top.pos[1]) && top.pos[2] > 9.5, "{top:?}");
    assert!(top.height > 9.0, "{top:?}");
    assert!(out.iter().any(|v| (v.pos[0] - 110.0).abs() < 12.0), "the mound is no sniper perch: {out:?}");
    // With the objective as the front the tower still leads, its score raised.
    let q = VantageQuery { objectives: vec![(0, 1000)], ..q };
    let mut front = Vec::new();
    t.vantage_points(&w, &q, &mut front);
    assert_eq!(front[0].index, top.index);
    assert!(front[0].score >= top.score);
    // The MG role exists too.
    let q = VantageQuery { role: ROLE_MG, ..q };
    t.vantage_points(&w, &q, &mut out);
    assert!(!out.is_empty());
}

#[test]
fn lanes_are_distinct_and_chokes_found() {
    let (_, nav) = baked();
    let w = World::load(&nav).unwrap();
    let t = Tactical::load(&w).unwrap();
    let ls = t.lanes_for(INF, 0, 1);
    assert!(ls.len() >= 2, "lanes {ls:?}");
    let mut doors = Vec::new();
    for &i in &ls {
        let l = t.lane(i).unwrap();
        assert!(t.lane_open(&w, i));
        if l.lane.rank > 0 {
            assert!(l.lane.overlap_pm <= 500, "{:?}", l.lane);
        }
        // The door the lane passes.
        let p = l.points.iter().min_by(|a, b| (a.0[0] - 200.0).abs().total_cmp(&(b.0[0] - 200.0).abs())).unwrap();
        let d = tcorpus::DOORS.iter().position(|&d| (p.0[1] - d).abs() < 3.0).expect("lane misses every door");
        doors.push(d);
        assert!(!l.chokes.is_empty(), "lane through a door has no choke");
    }
    // The best lanes, one per door, take distinct doors; a further lane may pass a door again when it overlaps the
    // others at most the limit (asserted above): with the foot erosion of round BOT-PERF-2 the field's wider
    // passages give a fourth.
    let n = tcorpus::DOORS.len();
    assert!(doors.len() >= n, "fewer lanes than doors: {doors:?}");
    let mut u = doors[..n].to_vec();
    u.sort_unstable();
    u.dedup();
    assert_eq!(u.len(), n, "the best lanes share a door: {doors:?}");
    for d in tcorpus::DOORS {
        let near = t.chokes_near([200.0, d, 0.0], 1.5);
        let c = near.iter().filter_map(|&i| t.chokes().get(i as usize)).find(|c| c.kind == CHOKE_PORTAL);
        let c = c.unwrap_or_else(|| panic!("no choke at the door at y {d}"));
        assert!((1200..=2200).contains(&c.width_mm), "door width {}", c.width_mm);
    }
    assert!(t.chokes().iter().any(|c| c.kind == CHOKE_LADDER));
}

#[test]
fn danger_overlay_prices_exposed_ground() {
    let (_, nav) = baked();
    let w = World::load(&nav).unwrap();
    let t = Tactical::load(&w).unwrap();
    let base = AreaCosts::for_class(&w.class(INF).unwrap());
    let d = DangerCost::new(&t, &w, INF, base, 3000, CROUCH).unwrap();
    let (a, b) = ([5.0, 40.0, 0.0], [120.0, 40.0, 0.0]);
    let plain = w.find_path_with(INF, a, b, &PlanOptions::default(), base).unwrap();
    let danger = w.find_path_with(INF, a, b, &PlanOptions::default(), d).unwrap();
    assert!(danger.cost > plain.cost, "danger {} plain {}", danger.cost, plain.cost);
}

#[test]
fn overlays_compose_with_boat_classes() {
    // A water scene (round CW7): the tactical layer loads beside WATR, and the infantry overlays leave the boat
    // class's costs alone while an overlay built for the boat class still plans.
    let (nav, _) = bake(&wcorpus::pier().to_bytes(), BakeOptions::default()).unwrap();
    let v = NavView::open(&nav).unwrap();
    assert!(v.tact.is_some() && v.water.is_some());
    let w = World::load(&nav).unwrap();
    let t = Tactical::load(&w).unwrap();
    const BOAT: AgentClassId = AgentClassId(3);
    let (a, b) = ([30.0, 35.0, 0.0], [80.0, 35.0, 0.0]);
    let boat = AreaCosts::for_class(&w.class(BOAT).unwrap());
    let plain = w.find_path_with(BOAT, a, b, &PlanOptions::default(), boat).unwrap();
    let inf = AreaCosts::for_class(&w.class(INF).unwrap());
    let d_inf = DangerCost::new(&t, &w, INF, boat, 5000, STAND).unwrap();
    let p = w.find_path_with(BOAT, a, b, &PlanOptions::default(), d_inf).unwrap();
    assert_eq!(p.cost, plain.cost, "an infantry overlay changed a boat plan");
    let d_boat = DangerCost::new(&t, &w, BOAT, boat, 5000, STAND).unwrap();
    let p = w.find_path_with(BOAT, a, b, &PlanOptions::default(), d_boat).unwrap();
    assert!(p.cost >= plain.cost);
    // A lane overlay for infantry on top of a danger overlay: composes and plans.
    if let Some(i) = (0..t.lane_count() as u32).next() {
        let lane = t.lane(i).unwrap();
        let d = DangerCost::new(&t, &w, INF, inf, 1000, CROUCH).unwrap();
        let lc = LaneCost::new(&w, &lane, INF, d, 4000).unwrap();
        let (s0, g0) = (lane.points[0].0, lane.points.last().unwrap().0);
        assert!(w.find_path_with(INF, s0, g0, &PlanOptions::default(), lc).is_ok());
    }
}
