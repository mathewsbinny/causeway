//! The dynamic layer on the synthetic corpus (round CW5): part states, collapses and blockers queue the right
//! tiles, rebuilds equal a fresh bake of the same destruction state (polygons, authored links, the abstract
//! graph), repairs restore the bake, budgets slice deterministically, compaction keeps the world working.

use causeway_build::corpus;
use causeway_build::rebuild::{Rebuilder, compare_world};
use causeway_build::{BakeOptions, bake, bake_states};
use causeway_format::NavView;
use causeway_format::nav::LinkKind;
use causeway_runtime::{
    AgentClassId, NavEvent, QueryError, RebuildBudget, Shape, TileBuilder, WaypointKind, World, hpa,
};

const INF: AgentClassId = AgentClassId(0);

fn scene(name: &str) -> Vec<u8> {
    corpus::scene(name).unwrap().to_bytes()
}

fn rebuild_all(w: &mut World<'_>) {
    let b = Rebuilder::new(&w.classes().to_vec());
    let r = w.rebuild(RebuildBudget::default(), &b);
    assert_eq!(r.pending, 0);
}

/// Apply `events` to a world over the intact bake, rebuild everything, and compare with a fresh bake of the
/// resulting part states. Returns the world's bytes source and the states.
fn check_scenario(name: &str, events: &[NavEvent]) -> Vec<u8> {
    let sb = scene(name);
    let (nav, _) = bake(&sb, BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let epoch = w.epoch();
    let mut queued = 0;
    for ev in events {
        queued += w.apply(ev).tiles.len();
    }
    assert!(queued > 0, "{name}: {events:?} queued nothing");
    rebuild_all(&mut w);
    assert!(w.epoch() > epoch, "{name}: no epoch bump");
    let states = w.part_states().to_vec();
    assert!(states.iter().any(|&s| s > 0), "{name}: no part changed");
    let (fresh, _) = bake_states(&sb, BakeOptions::default(), &states).unwrap();
    let fv = NavView::open(&fresh).unwrap();
    let d = compare_world(&w, &fv);
    assert!(d.polygons_identical(), "{name}: rebuilt tiles differ from a fresh bake of {states:?}: {d:?}");
    assert!(d.breach_mismatch.is_empty(), "{name}: breach links differ: {d:?}");
    assert!(d.hpa_equal, "{name}: abstract graph differs from the fresh bake's");
    // Repair everything: the world equals the intact bake again (links included).
    for p in 0..states.len() as u32 {
        let g = &w.file().parts;
        let dp = g.parts.get(p as usize).unwrap();
        let o = g.objects.get(dp.object as usize).unwrap();
        w.apply(&NavEvent::PartState { object: o.object_ref, part: dp.part_number, state: 0 });
    }
    rebuild_all(&mut w);
    let back = compare_world(&w, &NavView::open(&nav).unwrap());
    assert!(back.polygons_identical() && back.breach_mismatch.is_empty() && back.hpa_equal, "{name}: {back:?}");
    fresh
}

#[test]
fn wall_part_rebuild_equals_a_fresh_bake() {
    check_scenario("destructible_wall", &[NavEvent::PartState { object: 200, part: 1, state: 1 }]);
}

#[test]
fn collapse_rebuild_equals_a_fresh_bake() {
    check_scenario("destructible_wall", &[NavEvent::ObjectCollapsed { object: 200 }]);
    check_scenario("house", &[NavEvent::ObjectCollapsed { object: 100 }]);
}

#[test]
fn bridge_part_rebuild_equals_a_fresh_bake() {
    check_scenario("destructible_bridge", &[NavEvent::PartState { object: 300, part: 0, state: 1 }]);
}

#[test]
fn wall_invalidation_covers_tiles_without_polygons_of_the_part_and_vehicles() {
    let (nav, _) = bake(&scene("destructible_wall"), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let part = w.part_index(200, 1).unwrap();
    // The intact wall segment carries no polygon anywhere ...
    let tagged = w.file().tiles.iter().any(|r| w.tile(r.key).unwrap().polys.iter().any(|q| q.part as u32 == part));
    assert!(!tagged, "the intact wall carries a polygon");
    // ... but its tiles are queued, for all three ground classes.
    let inv = w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    let layers: std::collections::BTreeSet<u16> = inv.tiles.iter().map(|k| k.layer).collect();
    assert_eq!(layers.into_iter().collect::<Vec<_>>(), vec![0, 1, 2], "{inv:?}");
    assert_eq!(inv.tiles, w.part_tiles(part));
    assert_eq!(w.queued(), inv.tiles);
    // The breach link through it became usable and its tile is reported.
    assert!(!inv.links.is_empty());
    // The same state again changes nothing.
    assert_eq!(w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 }).tiles, vec![]);
    // Unknown objects and parts are ignored; states past the last are clamped.
    assert!(w.apply(&NavEvent::PartState { object: 999, part: 0, state: 1 }).tiles.is_empty());
    assert!(w.apply(&NavEvent::PartState { object: 200, part: 9, state: 1 }).tiles.is_empty());
    w.apply(&NavEvent::PartState { object: 200, part: 2, state: 7 });
    assert_eq!(w.part_state(w.part_index(200, 2).unwrap()), 1);
}

#[test]
fn paths_follow_the_destruction() {
    let (nav, _) = bake(&scene("destructible_wall"), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let (a, b) = ([13.5, 12.0, 0.0], [13.5, 18.0, 0.0]);
    let before = w.find_path(INF, a, b).unwrap();
    w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    // Before the rebuild the breach link is the way through.
    let mid = w.find_path(INF, a, b).unwrap();
    assert!(mid.points.iter().any(|p| matches!(p.kind, WaypointKind::LinkStart { kind: LinkKind::Breach, .. })));
    assert!(!w.still_valid(&before.stamp) || mid.length() < before.length());
    rebuild_all(&mut w);
    assert!(!w.still_valid(&mid.stamp), "the rebuilt tile did not invalidate the plan");
    let after = w.find_path(INF, a, b).unwrap();
    assert!(after.points.iter().all(|p| !matches!(p.kind, WaypointKind::LinkStart { .. })), "{:?}", after.points);
    assert!(after.length() < 6.5 && after.length() < before.length(), "{} vs {}", after.length(), before.length());

    // The bridge: crossing before, no way over the deep river after the span is destroyed.
    let (nav, _) = bake(&scene("destructible_bridge"), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let (a, b) = ([3.0, 15.0, 0.0], [37.0, 15.0, 0.0]);
    assert!(w.find_path(INF, a, b).is_ok());
    w.apply(&NavEvent::PartState { object: 300, part: 0, state: 1 });
    rebuild_all(&mut w);
    assert_eq!(w.find_path(INF, a, b).map(|p| p.length()), Err(QueryError::NoPath));
}

#[test]
fn budgeted_rebuilds_slice_deterministically() {
    let (nav, _) = bake(&scene("destructible_wall"), BakeOptions::default()).unwrap();
    let ev = NavEvent::ObjectCollapsed { object: 200 };
    let mut one = World::load(&nav).unwrap();
    one.apply(&ev);
    rebuild_all(&mut one);
    let mut sliced = World::load(&nav).unwrap();
    sliced.apply(&ev);
    let b = Rebuilder::new(&sliced.classes().to_vec());
    let mut order = Vec::new();
    loop {
        let r = sliced.rebuild(RebuildBudget::tiles(1), &b);
        assert!(r.rebuilt.len() <= 1);
        order.extend(r.rebuilt);
        if r.pending == 0 {
            break;
        }
    }
    let mut want = order.clone();
    want.sort();
    assert_eq!(order, want, "rebuilds not in (layer, ty, tx) order");
    for k in &order {
        assert_eq!(one.tile(*k).unwrap().to_owned_tile(), sliced.tile(*k).unwrap().to_owned_tile());
    }
    assert_eq!(hpa::current(&one), hpa::current(&sliced));
    // A worker-thread style split: take every job first, build them, finish them in reverse order.
    let mut split = World::load(&nav).unwrap();
    split.apply(&ev);
    let mut jobs = Vec::new();
    while let Some(j) = split.next_job() {
        jobs.push(j);
    }
    let built: Vec<_> = std::thread::scope(|s| {
        let h: Vec<_> = jobs.iter().map(|j| s.spawn(|| b.build(j))).collect();
        h.into_iter().map(|h| h.join().unwrap()).collect()
    });
    for (j, t) in jobs.iter().zip(built).rev() {
        split.finish_job(j, t).unwrap();
    }
    for k in &order {
        assert_eq!(one.tile(*k).unwrap().to_owned_tile(), split.tile(*k).unwrap().to_owned_tile());
    }
    assert_eq!(hpa::current(&one), hpa::current(&split));
}

#[test]
fn blockers_carve_cached_tiles_and_report_the_rest() {
    let (nav, _) = bake(&scene("destructible_wall"), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let probe = [13.5, 12.0, 0.0];
    assert!(w.nearest(INF, probe, 0.3).is_ok());
    let shape = Shape::Box { centre: [13.5, 12.0, 0.5], half: [1.0, 0.5, 0.5], axis: [1.0, 1.0] };
    let inv = w.apply(&NavEvent::BlockerAdd { id: 7, shape });
    assert!(!inv.tiles.is_empty());
    rebuild_all(&mut w);
    // The box grown by the infantry radius (0.4 m) carries no polygon.
    assert!(w.nearest(INF, probe, 0.3).is_err(), "polygon under the blocker");
    assert!(w.nearest(INF, [13.5, 9.0, 0.0], 0.3).is_ok());
    // A path from one side of the blocker to the other goes round it.
    let p = w.find_path(INF, [11.0, 12.0, 0.0], [16.0, 12.0, 0.0]).unwrap();
    assert!(p.length() > 5.05, "{}", p.length());
    // Removing it restores the bake exactly.
    w.apply(&NavEvent::BlockerRemove { id: 7 });
    rebuild_all(&mut w);
    let back = compare_world(&w, &NavView::open(&nav).unwrap());
    assert!(back.polygons_identical() && back.hpa_equal, "{back:?}");
    // A blocker on a level without destructibles: nothing to rebuild, the navmesh tiles are reported.
    let (nav, _) = bake(&scene("bridge"), BakeOptions::default()).unwrap();
    assert_eq!(NavView::open(&nav).unwrap().cache.len(), 0, "a level without destructibles caches nothing");
    let mut w = World::load(&nav).unwrap();
    let c = Shape::Cylinder { base: [3.0, 15.0, 0.0], radius: 1.5, height: 2.0 };
    let inv = w.apply(&NavEvent::BlockerAdd { id: 1, shape: c });
    assert!(inv.tiles.is_empty() && !inv.uncached.is_empty(), "{inv:?}");
    assert_eq!(w.pending_rebuilds(), 0);
}

#[test]
fn compaction_reclaims_retired_slots() {
    let (nav, _) = bake(&scene("destructible_wall"), BakeOptions::default()).unwrap();
    let mut w = World::load(&nav).unwrap();
    let b = Rebuilder::new(&w.classes().to_vec());
    let (live0, dead0) = w.poly_ids(INF);
    assert_eq!(dead0, 0);
    let (a, z) = ([13.5, 12.0, 0.0], [13.5, 18.0, 0.0]);
    for k in 0..20u8 {
        w.apply(&NavEvent::PartState { object: 200, part: 1, state: (k + 1) % 2 });
        let r = w.rebuild(RebuildBudget { compact: false, ..RebuildBudget::default() }, &b);
        assert_eq!(r.compacted, 0);
    }
    let (live, dead) = w.poly_ids(INF);
    assert_eq!(live, live0, "an even number of toggles returns to the intact tiles");
    assert!(dead > 10 * live0, "{dead}");
    let heap = w.heap_bytes();
    let before = w.find_path(INF, a, z).unwrap();
    let (gen0, epoch0) = (w.generation(), w.epoch());
    w.compact();
    assert_eq!(w.poly_ids(INF), (live0, 0));
    assert_eq!(w.generation(), gen0 + 1);
    assert!(w.epoch() > epoch0);
    assert!(!w.still_valid(&before.stamp), "a plan survived a compaction");
    assert!(w.heap_bytes() < heap, "{} >= {heap}", w.heap_bytes());
    let after = w.find_path(INF, a, z).unwrap();
    assert_eq!(after.positions(), before.positions());
    let back = compare_world(&w, &NavView::open(&nav).unwrap());
    assert!(back.polygons_identical() && back.hpa_equal, "{back:?}");
    // Swaps keep working after the compaction; the automatic one triggers above COMPACT_MIN only.
    w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    rebuild_all(&mut w);
    assert!(w.find_path(INF, a, z).unwrap().length() < before.length());
}

#[test]
fn part_index_matches_a_scan() {
    for name in ["destructible_wall", "house", "destructible_bridge"] {
        let (nav, _) = bake(&scene(name), BakeOptions::default()).unwrap();
        let w = World::load(&nav).unwrap();
        let g = &w.file().parts;
        for (i, p) in g.parts.iter().enumerate() {
            let o = g.objects.get(p.object as usize).unwrap();
            assert_eq!(w.part_index(o.object_ref, p.part_number), Some(i as u32));
            assert!(!w.part_tiles(i as u32).is_empty() || p.state_count == 0, "{name}: part {i} has no tiles");
        }
        assert_eq!(w.part_index(123_456, 0), None);
        // The breach candidates the bake used are in the file.
        let sb = scene(name);
        let sv = causeway_format::SceneView::open(&sb).unwrap();
        let cands: Vec<_> = causeway_build::links::breach_candidates(&sv).iter().map(|c| c.to_record()).collect();
        assert_eq!(w.file().breach.to_vec(), cands);
    }
}

#[test]
fn every_wall_state_rebuilds_like_the_bake() {
    // Combinations of the wall scene's five parts (four segments and the ruin; every part on and off, pairs,
    // all): each cached tile rebuilt from its record (fine for infantry, coarse for the vehicles) equals the bake
    // of that state.
    let sb = scene("destructible_wall");
    let (nav, _) = bake(&sb, BakeOptions::default()).unwrap();
    let v = NavView::open(&nav).unwrap();
    let rb = Rebuilder::new(&v.classes.to_vec());
    for bits in [1u8, 2, 4, 8, 16, 3, 6, 12, 21, 31] {
        let states: Vec<u8> = (0..5).map(|k| (bits >> k) & 1).collect();
        let (fresh, _) = bake_states(&sb, BakeOptions::default(), &states).unwrap();
        let fv = NavView::open(&fresh).unwrap();
        for r in v.cache.iter() {
            let class = v.classes.iter().find(|c| c.layer == r.key.layer).unwrap().id;
            let cache = v.cache_tile(r.key).unwrap().unwrap();
            let got = rb.build_from(class, &cache, &states, &[]).filter(|t| !t.polys.is_empty());
            let want = fv.tile(r.key).map(|t| t.to_owned_tile()).filter(|t| !t.polys.is_empty()).map(|mut t| {
                t.links.clear();
                t
            });
            assert_eq!(got.map(|t| t.encode()), want.map(|t| t.encode()), "{states:?} {:?}", r.key);
        }
    }
}
