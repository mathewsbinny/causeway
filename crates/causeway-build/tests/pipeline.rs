//! The ground pipeline on the synthetic corpus (round CW2): walkability, connectivity, links, water, postures,
//! destruction rebuilt from the tile cache.

use std::collections::BTreeMap;

use causeway_build::bake::class_plan;
use causeway_build::corpus::{self, SceneBuilder};
use causeway_build::inspect::NavGraph;
use causeway_build::pipeline::field::PartStates;
use causeway_build::pipeline::params::ClassParams;
use causeway_build::pipeline::{Source, tile_from_cache};
use causeway_build::vcorpus;
use causeway_build::{BakeOptions, bake};
use causeway_format::NavView;
use causeway_format::common::CLASS_PRONE;
use causeway_format::nav::{
    AREA_GROUND, AREA_SHALLOW, CacheTile, LINK_INACTIVE, LinkKind, NavTile, NavTileView, POLY_CROUCH, POLY_PRONE,
    POLY_STAND,
};
use causeway_format::scene::PieceKind;

const INFANTRY: u16 = 0;
const LIGHT: u16 = 1;

fn baked(name: &str) -> Vec<u8> {
    let sb = corpus::scene(name).unwrap().to_bytes();
    let (nav, r) = bake(&sb, BakeOptions::default()).unwrap();
    assert_eq!(r.bad_triangulations, 0, "{name}: {}", r.line());
    nav
}

fn graph(v: &NavView<'_>, class: u16, links: bool) -> NavGraph {
    NavGraph::new(v, class, links).expect("class")
}

fn at(g: &NavGraph, p: [f32; 3]) -> usize {
    g.locate(p, 0.6).unwrap_or_else(|| panic!("no {} polygon at {p:?}", g.class.name_str()))
}

#[test]
fn stairs_are_walkable() {
    let nav = baked("stairs");
    let v = NavView::open(&nav).unwrap();
    let mut g = graph(&v, INFANTRY, true);
    let (spawn, top) = (at(&g, [5.0, 13.0, 0.0]), at(&g, [15.0, 13.0, 2.0]));
    assert!(g.connected(spawn, top), "stairs do not connect the ground to the platform");
    // Halfway up.
    at(&g, [11.55, 13.0, 1.2]);
    // A light vehicle (0.35 m step) cannot climb them.
    let mut lv = graph(&v, LIGHT, true);
    if let (Some(a), Some(b)) = (lv.locate([5.0, 13.0, 0.0], 0.6), lv.locate([15.0, 13.0, 2.0], 0.6)) {
        assert!(!lv.connected(a, b), "a light vehicle climbs 0.2 m stairs");
    }
}

#[test]
fn vehicles_climb_a_kerb_within_their_step() {
    // Round CW7: the vehicle layers (0.6 m / 0.2 m cells) compare the fine (0.1 m) span tops, so a 0.2 m kerb reads
    // 0.2-0.3 m, not 0.4 m.
    let sb = vcorpus::kerbs().to_bytes();
    let (nav, r) = bake(&sb, BakeOptions::default()).unwrap();
    assert_eq!(r.bad_triangulations, 0);
    let v = NavView::open(&nav).unwrap();
    for (class, climbs_high) in [(LIGHT, false), (2, true)] {
        let mut g = graph(&v, class, false);
        let road = at(&g, [5.0, 20.0, 0.0]);
        let low = at(&g, [17.0, 20.0, 0.2]);
        let high = at(&g, [43.0, 20.0, 0.5]);
        assert!(g.connected(road, low), "class {class} does not climb the 0.2 m kerb");
        assert_eq!(g.connected(road, high), climbs_high, "class {class} and the 0.5 m step");
    }
}

#[test]
fn house_floors_connect_via_the_stairs() {
    let nav = baked("house");
    let v = NavView::open(&nav).unwrap();
    let mut g = graph(&v, INFANTRY, true);
    let outside = at(&g, [14.6, 5.0, 0.0]);
    let ground = at(&g, [17.0, 12.0, 0.1]);
    let upper = at(&g, [17.0, 15.0, 3.2]);
    assert!(g.connected(outside, ground), "the door does not connect");
    assert!(g.connected(ground, upper), "the staircase does not connect the floors");
    // Stacked: both floors have polygons over the same plan position.
    assert_ne!(g.locate([17.0, 15.0, 0.1], 0.6), g.locate([17.0, 15.0, 3.2], 0.6));
    // The no-nav roof carries nothing.
    assert!(g.nearest([15.0, 14.0, 6.3], 0.5, 0.5).is_none(), "polygon on the roof");
}

#[test]
fn bridge_spans_the_gap() {
    let nav = baked("bridge");
    let v = NavView::open(&nav).unwrap();
    let mut g = graph(&v, INFANTRY, true);
    let (west, east) = (at(&g, [3.0, 15.0, 0.0]), at(&g, [37.0, 15.0, 0.0]));
    let deck = at(&g, [20.0, 15.0, 0.5]);
    assert!(g.connected(west, deck) && g.connected(deck, east), "the bridge does not join the banks");
    // The deep channel (2 m of water, wading depth 1.2 m) has no mesh, its shallow banks do.
    assert!(g.nearest([20.0, 5.0, -3.0], 0.5, 1.0).is_none(), "polygon in deep water");
    let shallow = at(&g, [25.5, 5.0, -1.6]);
    assert_eq!(g.polys[shallow].area, AREA_SHALLOW);
    // The deck is the only crossing: points on each bank far from it still connect, and nothing walkable lies
    // under it in the deep channel.
    let (w2, e2) = (at(&g, [3.0, 3.0, 0.0]), at(&g, [37.0, 3.0, 0.0]));
    assert!(g.connected(w2, e2), "the banks connect through the bridge");
    assert!(g.nearest([20.0, 15.0, -3.0], 0.5, 1.0).is_none(), "polygon under the deck in deep water");
}

#[test]
fn ladder_link_joins_the_tower() {
    let nav = baked("ladder");
    let v = NavView::open(&nav).unwrap();
    let g = graph(&v, INFANTRY, true);
    let ladders: Vec<_> = g.links.iter().filter(|l| l.3 == LinkKind::Ladder as u8).collect();
    assert_eq!(ladders.len(), 1, "{:?}", g.links);
    let (a, b) = (ladders[0].0, ladders[0].1);
    assert!((a[2] - 0.0).abs() < 0.11 && (b[2] - 6.2).abs() < 0.11, "{a:?} {b:?}");
    let mut with = g;
    let (spawn, top) = (at(&with, [5.0, 5.0, 0.0]), at(&with, [12.0, 12.0, 6.2]));
    assert!(with.connected(spawn, top), "the ladder link does not join ground and platform");
    let mut without = graph(&v, INFANTRY, false);
    let (spawn, top) = (at(&without, [5.0, 5.0, 0.0]), at(&without, [12.0, 12.0, 6.2]));
    assert!(!without.connected(spawn, top), "the platform is reachable without the ladder");
    // Vehicles get no ladder links.
    assert!(graph(&v, LIGHT, true).links.is_empty());
}

#[test]
fn shore_boundary_follows_the_wading_depth() {
    let nav = baked("shore");
    let v = NavView::open(&nav).unwrap();
    let mut g = graph(&v, INFANTRY, true);
    let dry = at(&g, [5.0, 5.0, 2.1]);
    assert_eq!(g.polys[dry].area, AREA_GROUND);
    // Terrain z = 3 - 0.18 x, sea at 0: dry to x 16.7, wadeable (1.2 m) to x 23.3, minus the 0.4 m radius.
    let wet = at(&g, [20.0, 5.0, -0.6]);
    assert_eq!(g.polys[wet].area, AREA_SHALLOW);
    assert!(g.nearest([26.0, 5.0, -1.7], 0.3, 1.0).is_none(), "polygon beyond the wading depth");
    // The last x along y = 5 that has a polygon at the terrain's height.
    let edge = |g: &NavGraph| {
        (100..350)
            .map(|k| k as f32 * 0.1)
            .filter(|&x| g.locate([x, 5.0, 3.0 - 0.18 * x], 0.4).is_some())
            .fold(0.0f32, f32::max)
    };
    let inf_edge = edge(&g);
    assert!((22.4..=23.6).contains(&inf_edge), "infantry shore edge at x {inf_edge}");
    // Light vehicles ford 0.8 m only (x 21.1, minus 1.5 m radius).
    let lv = graph(&v, LIGHT, true);
    let lv_edge = edge(&lv);
    assert!(lv_edge < inf_edge - 1.0 && lv_edge > 17.0, "light vehicle shore edge at x {lv_edge}");
    eprintln!("shore edge: infantry x {inf_edge}, light vehicle x {lv_edge}");
    // The pier is on the mesh and joined to the shore.
    let (beach, pier) = (at(&g, [3.0, 15.0, 2.5]), at(&g, [25.0, 15.0, 1.2]));
    assert!(g.connected(beach, pier));
}

#[test]
fn postures_follow_the_clearance() {
    let mut b = SceneBuilder::new("postures");
    b.add_heightfield([0.0, 0.0], 31, 11, 1.0, |_, _| 0.0);
    // Three 6 m x 6 m slabs: 1.4 m (crouch), 0.8 m (prone) and 0.4 m (nothing) above the ground.
    for (k, z) in [1.4f32, 0.8, 0.4].into_iter().enumerate() {
        let x = 2.0 + k as f32 * 9.0;
        b.add_box([x, 2.0, z], [x + 6.0, 8.0, z + 0.2], PieceKind::Static);
    }
    // A class that cannot lie prone (the corpus default, as the Bad Company soldier; round BOT-PERF-2) gets no floor
    // under the 0.8 m slab: a crawlspace it cannot enter must not catch its snap. With CLASS_PRONE it lies there.
    for (prone, under) in [(false, None), (true, Some(POLY_PRONE))] {
        for c in b.scene.classes.iter_mut() {
            c.flags = if prone { c.flags | CLASS_PRONE } else { c.flags & !CLASS_PRONE };
        }
        let (nav, _) = bake(&b.scene.to_bytes(), BakeOptions::default()).unwrap();
        let v = NavView::open(&nav).unwrap();
        let g = graph(&v, INFANTRY, true);
        let flags = |x: f32| g.locate([x, 5.0, 0.0], 0.3).map(|i| g.polys[i].flags);
        assert_eq!(flags(1.0), Some(POLY_STAND));
        assert_eq!(flags(5.0), Some(POLY_CROUCH));
        assert_eq!(flags(14.0), under, "prone {prone}");
        assert_eq!(flags(23.0), None);
    }
}

fn covering(t: &NavTile, p: &ClassParams, x: f32, y: f32) -> Vec<(usize, f64)> {
    let lx = (x as f64 * 1000.0 - p.origin_mm[0] as f64) / p.cell_mm as f64 - (t.header.tx * p.tile) as f64;
    let ly = (y as f64 * 1000.0 - p.origin_mm[1] as f64) / p.cell_mm as f64 - (t.header.ty * p.tile) as f64;
    let mut out = Vec::new();
    for (i, poly) in t.polys.iter().enumerate() {
        let n = poly.vert_count as usize;
        let v: Vec<[f64; 3]> = poly.verts[..n]
            .iter()
            .map(|&k| t.verts[k as usize])
            .map(|q| [q[0] as f64, q[1] as f64, q[2] as f64])
            .collect();
        let inside = (0..n).all(|e| {
            let (a, b) = (v[e], v[(e + 1) % n]);
            (b[0] - a[0]) * (ly - a[1]) - (b[1] - a[1]) * (lx - a[0]) >= 0.0
        });
        if inside {
            let z = v.iter().map(|q| q[2]).sum::<f64>() / n as f64;
            let zw = (p.origin_mm[2] as f64 + (t.header.origin_z as f64 + z) * p.cell_h_mm as f64) / 1000.0;
            out.push((i, zw));
        }
    }
    out
}

#[test]
fn destructible_wall_blocks_until_rebuilt_without_it() {
    let sb = corpus::destructible_wall().to_bytes();
    let (nav, r) = bake(&sb, BakeOptions::default()).unwrap();
    assert!(r.breach_links > 0, "{}", r.line());
    let v = NavView::open(&nav).unwrap();
    let plan = class_plan(&v.classes.to_vec());
    let (_, p, leader) = plan.iter().find(|(c, _, _)| c.id == INFANTRY).copied().unwrap();
    let cache: Vec<CacheTile> = v
        .cache
        .iter()
        .filter(|rec| rec.key.layer == leader.layer)
        .map(|rec| v.cache_tile(rec.key).unwrap().unwrap())
        .collect();
    let map: BTreeMap<(i32, i32), &CacheTile> = cache.iter().map(|t| ((t.header.tx, t.header.ty), t)).collect();
    // A rebuild from the decoded cache with the intact states gives the baked tiles exactly (links aside). Only
    // the tiles with destructible spans are cached (round CW5).
    for rec in v.tiles.iter().filter(|rec| rec.key.layer == p.layer && v.cache.get(rec.key).is_some()) {
        let mut baked = NavTileView::parse(rec.stored).unwrap().to_owned_tile();
        let links = core::mem::take(&mut baked.links);
        let rebuilt = tile_from_cache(&p, Source::Own(&map), rec.key.tx, rec.key.ty, PartStates::default()).unwrap();
        assert!(rebuilt.tile.encode() == baked.encode(), "tile {:?}: rebuild differs from the bake", rec.key);
        if (rec.key.tx, rec.key.ty) == (0, 0) {
            let breaches: Vec<_> = links.iter().filter(|l| l.kind == LinkKind::Breach as u8).collect();
            assert_eq!(breaches.len(), 4, "{links:?}");
            assert!(breaches.iter().all(|l| l.flags & LINK_INACTIVE != 0));
            let mut refs: Vec<u32> = breaches.iter().map(|l| l.reference).collect();
            refs.sort_unstable();
            assert_eq!(refs, vec![0, 1, 2, 3]);
        }
    }
    // Wall segment 1 (part 1) stands at x 12..15, y 14.8..15.2.
    let intact = tile_from_cache(&p, Source::Own(&map), 0, 0, PartStates::default()).unwrap();
    assert!(covering(&intact.tile, &p, 13.5, 15.0).is_empty(), "the intact wall carries a polygon");
    let destroyed = [0u8, 1, 0, 0, 0];
    let open = tile_from_cache(&p, Source::Own(&map), 0, 0, PartStates(&destroyed)).unwrap();
    let hits = covering(&open.tile, &p, 13.5, 15.0);
    assert_eq!(hits.len(), 1, "no polygon where the wall stood after destroying it");
    let (pi, z) = hits[0];
    assert!((z - 0.4).abs() < 0.15, "rubble height {z}");
    assert_eq!(open.tile.polys[pi].part, 1, "the rubble polygon is tagged with its part");
    // The neighbouring segments still block.
    assert!(covering(&open.tile, &p, 10.5, 15.0).is_empty() && covering(&open.tile, &p, 16.5, 15.0).is_empty());
}

#[test]
fn vehicle_classes_share_the_infantry_rasterisation() {
    let nav = baked("bridge");
    let v = NavView::open(&nav).unwrap();
    // One rasterisation (infantry's), tiles for three ground classes and the boat's water layer (round CW7);
    // nothing destructible, nothing cached.
    assert_eq!(v.cache.len(), 0);
    let r = bake(&corpus::scene("bridge").unwrap().to_bytes(), BakeOptions::default()).unwrap().1;
    assert!(r.raster_tiles > 0 && r.cache_tiles == 0, "{}", r.line());
    // With a destructible span the vehicle classes get coarse cache records of their own layers (the boat too: the
    // bridge's parts cross its water).
    let db = baked("destructible_bridge");
    let dv = NavView::open(&db).unwrap();
    let layers: std::collections::BTreeSet<u16> = dv.cache.iter().map(|r| r.key.layer).collect();
    assert_eq!(layers.into_iter().collect::<Vec<_>>(), vec![INFANTRY, LIGHT, 2, 3]);
    let classes: std::collections::BTreeSet<u16> =
        v.tiles.iter().map(|r| NavTileView::parse(r.stored).unwrap().header.class).collect();
    assert_eq!(classes.into_iter().collect::<Vec<_>>(), vec![0, 1, 2, 3]);
    // The heavy vehicle (2.5 m radius) still crosses the 4 m deck between the railings? No: 3.7 m < 5 m.
    let mut hv = graph(&v, 2, true);
    if let (Some(a), Some(b)) = (hv.locate([3.0, 15.0, 0.0], 0.8), hv.locate([37.0, 15.0, 0.0], 0.8)) {
        assert!(!hv.connected(a, b), "a 5 m wide tank crosses a 3.7 m bridge");
    }
}
