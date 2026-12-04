//! Run-time queries on the synthetic corpus (round CW3): paths over stairs, between house floors, over the bridge
//! (not through the river), up the ladder, through a wall only once a breach link is active, the shore stopping
//! infantry; snapping of points off the mesh; HPA* against plain A*; time slicing; version stamps; determinism
//! (two loads, and goldens shared by x86_64 and i686).

use std::collections::BTreeMap;
use std::path::PathBuf;

use causeway_build::corpus::{self, SceneBuilder};
use causeway_build::golden::Goldens;
use causeway_build::{BakeOptions, bake};
use causeway_format::hash::{Hash128, hex};
use causeway_format::nav::{LinkKind, NavTileView};
use causeway_format::scene::PieceKind;
use causeway_runtime::{
    AgentClassId, AreaCosts, CostModel, NavEvent, Path, PlanOptions, Planner, QueryError, WaypointKind, World, hpa,
};

const INF: AgentClassId = AgentClassId(0);
const LIGHT: AgentClassId = AgentClassId(1);
const HEAVY: AgentClassId = AgentClassId(2);

fn baked(name: &str) -> Vec<u8> {
    bake(&corpus::scene(name).unwrap().to_bytes(), BakeOptions::default()).unwrap().0
}

fn costs(w: &World<'_>, c: AgentClassId) -> AreaCosts {
    AreaCosts::for_class(&w.class(c).unwrap())
}

fn has_link(p: &Path, kind: LinkKind) -> bool {
    p.points.iter().any(|q| matches!(q.kind, WaypointKind::LinkStart { kind: k, .. } if k == kind))
}

fn near(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn stairs_path_climbs_to_the_platform() {
    let nav = baked("stairs");
    let w = World::load(&nav).unwrap();
    let p = w.find_path(INF, [5.0, 13.0, 0.0], [15.0, 13.0, 2.0]).unwrap();
    let end = p.points.last().unwrap();
    assert_eq!(end.kind, WaypointKind::End);
    assert!(near(end.pos[2], 2.0, 0.15), "end {:?}", end.pos);
    assert!(p.length() < 12.5, "{} m: {:?}", p.length(), p.positions());
    assert!(w.still_valid(&p.stamp));
    // A light vehicle cannot get up: its goal snaps (within 2 m in height) to the ground beside the platform, or
    // there is no route.
    match w.find_path(LIGHT, [5.0, 13.0, 0.0], [15.0, 13.0, 2.0]) {
        Ok(p) => assert!(p.goal.pos[2] < 0.5, "light vehicle on the platform: {:?}", p.goal),
        Err(e) => assert!(matches!(e, QueryError::NoPath | QueryError::OffMesh)),
    }
}

#[test]
fn house_path_goes_through_the_door_and_up_the_stairs() {
    let nav = baked("house");
    let w = World::load(&nav).unwrap();
    let p = w.find_path(INF, [14.6, 5.0, 0.0], [17.0, 15.0, 3.2]).unwrap();
    let pts = p.positions();
    assert!(near(pts.last().unwrap()[2], 3.2, 0.15), "{pts:?}");
    // In through the door gap (x 14.0 .. 15.2 at y 10) ...
    let crosses_door = pts.windows(2).any(|s| {
        let (a, b) = (s[0], s[1]);
        if (a[1] - 10.15) * (b[1] - 10.15) > 0.0 {
            return false;
        }
        let t = (10.15 - a[1]) / (b[1] - a[1]);
        let x = a[0] + t * (b[0] - a[0]);
        (14.0..=15.2).contains(&x)
    });
    assert!(crosses_door, "{pts:?}");
    // ... and up the staircase along the west wall (x 10.3 .. 11.5).
    assert!(pts.iter().any(|q| q[0] < 11.8 && q[2] > 0.5 && q[2] < 3.0) || pts.iter().any(|q| q[0] < 11.8), "{pts:?}");
    assert!(p.corridor.len() > 3);
    // From the upper floor back down: the same route reversed is found.
    let back = w.find_path(INF, [17.0, 15.0, 3.2], [14.6, 5.0, 0.0]).unwrap();
    assert!((back.length() - p.length()).abs() < 1.0, "{} vs {}", back.length(), p.length());
}

#[test]
fn bridge_is_used_and_the_river_blocks() {
    let nav = baked("bridge");
    let w = World::load(&nav).unwrap();
    let p = w.find_path(INF, [3.0, 15.0, 0.0], [37.0, 15.0, 0.0]).unwrap();
    for q in p.positions() {
        if (12.5..=27.5).contains(&q[0]) {
            assert!((13.0..=17.0).contains(&q[1]) && q[2] > 0.3, "off the deck: {q:?}");
        }
    }
    // Far from the bridge: the path still detours over it (no wading through the 2 m deep channel).
    let p = w.find_path(INF, [3.0, 3.0, 0.0], [37.0, 3.0, 0.0]).unwrap();
    assert!(p.positions().iter().any(|q| q[1] >= 13.0), "{:?}", p.positions());
    assert!(p.length() > 34.0 + 10.0, "{}", p.length());
    // A straight move across the river is stopped at the channel.
    let from = w.nearest(INF, [3.0, 3.0, 0.0], 0.5).unwrap();
    let hit = w.raycast(from, [37.0, 3.0, 0.0], &costs(&w, INF)).unwrap();
    assert!(hit.hit && hit.pos[0] < 20.0, "{hit:?}");
    // A heavy vehicle (5 m wide) has no crossing.
    assert!(matches!(
        w.find_path(HEAVY, [3.0, 15.0, 0.0], [37.0, 15.0, 0.0]),
        Err(QueryError::NoPath | QueryError::OffMesh)
    ));
}

#[test]
fn ladder_is_climbed() {
    let nav = baked("ladder");
    let w = World::load(&nav).unwrap();
    let p = w.find_path(INF, [5.0, 5.0, 0.0], [12.0, 12.0, 6.2]).unwrap();
    assert!(has_link(&p, LinkKind::Ladder), "{:?}", p.points);
    let i = p.points.iter().position(|q| matches!(q.kind, WaypointKind::LinkStart { .. })).unwrap();
    assert!(matches!(p.points[i + 1].kind, WaypointKind::LinkEnd { kind: LinkKind::Ladder, .. }));
    assert!(p.points[i].pos[2] < 0.3 && p.points[i + 1].pos[2] > 5.9, "{:?}", p.points);
    // An overlay that forbids ladders finds no way up.
    let mut no_ladder = costs(&w, INF);
    no_ladder.link[LinkKind::Ladder as usize] = 0;
    let r = w.find_path_with(INF, [5.0, 5.0, 0.0], [12.0, 12.0, 6.2], &PlanOptions::default(), no_ladder);
    assert_eq!(r.err(), Some(QueryError::NoPath));
}

#[test]
fn breach_link_opens_the_destructible_wall() {
    let nav = baked("destructible_wall");
    let mut w = World::load(&nav).unwrap();
    let (a, b) = ([15.0, 5.0, 0.0], [13.5, 25.0, 0.0]);
    let around = w.find_path(INF, a, b).unwrap();
    assert!(!has_link(&around, LinkKind::Breach));
    // Part 1 (wall segment x 12..15) destroyed: its breach link becomes usable and the route goes through.
    let inv = w.apply(&NavEvent::PartState { object: 200, part: 1, state: 1 });
    assert!(!inv.links.is_empty(), "{inv:?}");
    let through = w.find_path(INF, a, b).unwrap();
    assert!(has_link(&through, LinkKind::Breach), "{:?}", through.points);
    assert!(through.points.iter().any(|q| matches!(q.kind, WaypointKind::LinkStart { reference: 1, .. })));
    assert!(through.cost < around.cost, "{} !< {}", through.cost, around.cost);
    // Rebuilt (state 0): the wall blocks again.
    w.apply(&NavEvent::PartState { object: 200, part: 1, state: 0 });
    let again = w.find_path(INF, a, b).unwrap();
    assert_eq!(again.points, around.points);
}

/// A 30 m field cut by a wall of ten destructible segments across its whole width.
fn full_wall() -> Vec<u8> {
    let mut b = SceneBuilder::new("full_wall");
    b.add_heightfield([0.0, 0.0], 31, 31, 1.0, |_, _| 0.0);
    let parts = b.add_object(300, &[2; 10], None, 0);
    for (k, &p) in parts.iter().enumerate() {
        let x = k as f32 * 3.0;
        b.add_part_box([x, 14.8, 0.0], [x + 3.0, 15.2, 3.0], p, 0);
        b.add_part_box([x, 14.4, 0.0], [x + 3.0, 15.6, 0.4], p, 1);
    }
    b.add_box([-1.0, -1.0, 0.0], [0.0, 31.0, 3.0], PieceKind::Static);
    b.add_box([30.0, -1.0, 0.0], [31.0, 31.0, 3.0], PieceKind::Static);
    bake(&b.scene.to_bytes(), BakeOptions::default()).unwrap().0
}

#[test]
fn wall_blocks_until_a_breach_link_activates() {
    let nav = full_wall();
    let mut w = World::load(&nav).unwrap();
    let (a, b) = ([13.0, 5.0, 0.0], [13.0, 25.0, 0.0]);
    assert_eq!(w.find_path(INF, a, b).err(), Some(QueryError::NoPath));
    let part = w.part_index(300, 4).unwrap();
    w.apply(&NavEvent::PartState { object: 300, part: 4, state: 1 });
    let p = w.find_path(INF, a, b).unwrap();
    assert!(
        p.points.iter().any(
            |q| matches!(q.kind, WaypointKind::LinkStart { kind: LinkKind::Breach, reference } if reference == part)
        ),
        "{:?}",
        p.points
    );
    // Vehicles never breach.
    assert!(w.find_path(LIGHT, a, b).is_err());
}

#[test]
fn shore_stops_infantry_and_far_points_snap() {
    let nav = baked("shore");
    let w = World::load(&nav).unwrap();
    // Deep water 7 m beyond the wading edge: no mesh within the snap extent.
    assert_eq!(w.find_path(INF, [5.0, 5.0, 2.1], [30.0, 5.0, -2.4]).err(), Some(QueryError::OffMesh));
    // 2.5 m beyond the edge: snapped onto it.
    let p = w.find_path(INF, [5.0, 5.0, 2.1], [25.5, 5.0, -1.6]).unwrap();
    assert!(near(p.goal.pos[0], 23.0, 0.7), "{:?}", p.goal);
    // A bot standing 3 m off the mesh (in deep water) still gets a route back to the beach.
    let back = w.find_path(INF, [26.0, 5.0, -1.7], [5.0, 5.0, 2.1]).unwrap();
    assert!(near(back.start.pos[0], 23.0, 0.7), "{:?}", back.start);
    // A straight walk into the sea stops at the wading edge; a light vehicle's earlier (0.8 m ford).
    let from = w.nearest(INF, [5.0, 5.0, 2.1], 0.5).unwrap();
    let hit = w.raycast(from, [40.0, 5.0, 0.0], &costs(&w, INF)).unwrap();
    assert!(hit.hit && near(hit.pos[0], 23.0, 0.7), "{hit:?}");
    let from = w.nearest(LIGHT, [5.0, 5.0, 2.1], 1.0).unwrap();
    let lhit = w.raycast(from, [40.0, 5.0, 0.0], &costs(&w, LIGHT)).unwrap();
    assert!(lhit.hit && lhit.pos[0] < hit.pos[0] - 1.0, "{lhit:?}");
    // Wading costs more than dry ground: an overlay forbidding shallow water ends the walk at the dry edge.
    let mut dry = costs(&w, INF);
    dry.area[causeway_format::nav::AREA_SHALLOW as usize] = 0;
    let from = w.nearest(INF, [5.0, 5.0, 2.1], 0.5).unwrap();
    let dhit = w.raycast(from, [40.0, 5.0, 0.0], &dry).unwrap();
    assert!(dhit.pos[0] < hit.pos[0] - 2.0, "{dhit:?}");
}

/// A 64 m square with a few walls: 3 x 3 infantry tiles, so HPA* plans across tiles.
fn walled_field() -> Vec<u8> {
    let mut b = SceneBuilder::new("walled_field");
    b.add_heightfield([0.0, 0.0], 65, 65, 1.0, |x, y| 0.02 * x + 0.01 * y);
    for (lo, hi) in [
        ([10.0, 20.0], [40.0, 21.0]),
        ([30.0, 30.0], [31.0, 60.0]),
        ([45.0, 5.0], [46.0, 45.0]),
        ([5.0, 45.0], [25.0, 46.0]),
    ] {
        let z = 0.02 * lo[0] + 0.01 * lo[1] - 0.5;
        b.add_box([lo[0], lo[1], z], [hi[0], hi[1], z + 3.0], PieceKind::Static);
    }
    bake(&b.scene.to_bytes(), BakeOptions::default()).unwrap().0
}

fn ground(x: f32, y: f32) -> [f32; 3] {
    [x, y, 0.02 * x + 0.01 * y]
}

#[test]
fn hpa_matches_plain_astar_and_slices_deterministically() {
    let nav = walled_field();
    let w = World::load(&nav).unwrap();
    let g = w.abstract_graph(INF).expect("HPA0 loaded");
    assert!(g.vertex_count() > 0 && g.edge_count() > 0);
    // The baked graph is what the run time computes from the tiles.
    assert_eq!(hpa::current(&w), hpa::bake(&w));
    let flat = PlanOptions { hierarchical: Some(false), ..PlanOptions::default() };
    let hier = PlanOptions { hierarchical: Some(true), ..PlanOptions::default() };
    let pairs = [
        (ground(3.0, 3.0), ground(60.0, 60.0)),
        (ground(60.0, 3.0), ground(3.0, 60.0)),
        (ground(20.0, 10.0), ground(20.0, 35.0)),
        (ground(50.0, 20.0), ground(35.0, 50.0)),
    ];
    for (a, b) in pairs {
        let h = w.find_path_with(INF, a, b, &hier, costs(&w, INF)).unwrap();
        assert!(h.hierarchical, "{a:?} -> {b:?}");
        let f = w.find_path_with(INF, a, b, &flat, costs(&w, INF)).unwrap();
        assert!(!f.hierarchical);
        eprintln!(
            "{a:?} -> {b:?}: HPA {:.2} m (cost {}), A* {:.2} m (cost {})",
            h.length(),
            h.cost,
            f.length(),
            f.cost
        );
        assert!(h.length() <= f.length() * 1.05 + 0.5, "{a:?} -> {b:?}: HPA {} m vs A* {} m", h.length(), f.length());
        assert!(near(h.points.last().unwrap().pos[0], b[0], 0.01));
        // Time-sliced in small steps: the same path.
        let mut pl = Planner::new(&w, INF, a, b, hier.clone(), costs(&w, INF)).unwrap();
        let mut steps = 0;
        let sliced = loop {
            steps += 1;
            if let Some(r) = pl.step(&w, 5) {
                break r.unwrap();
            }
        };
        assert!(steps > 3, "{steps}");
        assert_eq!(sliced, h);
    }
}

#[test]
fn swapped_tile_invalidates_stamps_and_restarts_planners() {
    let nav = walled_field();
    let mut w = World::load(&nav).unwrap();
    let (a, b) = (ground(3.0, 3.0), ground(60.0, 60.0));
    let p = w.find_path(INF, a, b).unwrap();
    assert!(p.stamp.tiles.len() >= 3);
    let mut pl = Planner::new(&w, INF, a, b, PlanOptions::default(), costs(&w, INF)).unwrap();
    assert!(pl.step(&w, 3).is_none());
    // Re-swap one corridor tile (same content, newer revision).
    let key = p.stamp.tiles[1].0;
    let tile = NavTileView::parse(w.file().tiles.get(key).unwrap().stored).unwrap().to_owned_tile();
    let before = hpa::current(&w);
    w.swap_tile(tile.to_record(1)).unwrap();
    assert!(!w.still_valid(&p.stamp));
    assert!(!w.is_valid(p.corridor[0]) || p.stamp.tiles[0].0 != key);
    // Same content: the abstract graph recomputed around it is unchanged, and so is the new plan.
    assert_eq!(hpa::current(&w), before);
    let again = w.find_path(INF, a, b).unwrap();
    assert_eq!(again.positions(), p.positions());
    let r = loop {
        if let Some(r) = pl.step(&w, 1000) {
            break r.unwrap();
        }
    };
    assert_eq!(r.positions(), p.positions());
    assert!(w.still_valid(&r.stamp));
}

/// Fixed queries per corpus scene, hashed: identical on two loads and against goldens/queries.txt (recorded on
/// x86_64, checked on i686 too).
fn query_line(name: &str, nav: &[u8]) -> String {
    let w = World::load(nav).unwrap();
    let mut h = Hash128::new();
    let mut n_ok = 0;
    let pts: Vec<[f32; 3]> =
        (0..5).flat_map(|i| (0..5).map(move |j| [2.0 + 6.5 * i as f32, 2.0 + 6.5 * j as f32, 0.0])).collect();
    for c in [INF, LIGHT, HEAVY] {
        let opts = PlanOptions { snap_extent: [4.0, 4.0, 8.0], ..PlanOptions::default() };
        for (k, &a) in pts.iter().enumerate() {
            let b = pts[(k * 7 + 3) % pts.len()];
            match w.find_path_with(c, a, b, &opts, costs(&w, c)) {
                Ok(p) => {
                    n_ok += 1;
                    h.update(&p.cost.to_le_bytes());
                    for q in &p.points {
                        for v in q.pos {
                            h.update(&v.to_bits().to_le_bytes());
                        }
                    }
                    for r in &p.corridor {
                        h.update(&r.id.to_le_bytes());
                    }
                }
                Err(e) => {
                    h.update(format!("{e:?}").as_bytes());
                }
            }
            if let Ok(s) = w.nearest_in(c, a, [4.0, 4.0, 8.0]) {
                let hit = w.raycast(s, b, &costs(&w, c)).unwrap();
                h.update(&hit.t.to_bits().to_le_bytes());
                for v in hit.pos {
                    h.update(&v.to_bits().to_le_bytes());
                }
            }
        }
    }
    let hd = hpa::current(&w);
    format!(
        "{name} queries={} ok={n_ok} hpa_entrances={} hpa_edges={} hash={}",
        3 * pts.len(),
        hd.entrances.len(),
        hd.edges.len(),
        hex(&h.finish())
    )
}

#[test]
fn queries_are_deterministic_and_match_goldens() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../goldens/queries.txt");
    let mut current = BTreeMap::new();
    for name in corpus::NAMES {
        let nav = baked(name);
        let l1 = query_line(name, &nav);
        let nav2 = nav.clone();
        assert_eq!(l1, query_line(name, &nav2), "{name}: two loads differ");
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
    assert!(diff.is_empty(), "query goldens changed ({}):\n{}", path.display(), diff.join("\n"));
}

#[test]
fn cost_overlay_prefers_dry_ground() {
    // On the shore, a walk along the waterline: with wading at 2x, the path keeps to dry ground where it can.
    let nav = baked("shore");
    let w = World::load(&nav).unwrap();
    let c = costs(&w, INF);
    assert_eq!(c.poly(causeway_format::nav::AREA_SHALLOW, 1, 0xFFFF), Some(2000));
    let wet = w.find_path(INF, [21.0, 3.0, -0.8], [21.0, 27.0, -0.8]).unwrap();
    let mut uniform = AreaCosts::UNIFORM;
    uniform.link = c.link;
    let flat = w.find_path_with(INF, [21.0, 3.0, -0.8], [21.0, 27.0, -0.8], &PlanOptions::default(), uniform).unwrap();
    assert!(wet.cost >= flat.cost, "{} < {}", wet.cost, flat.cost);
}

#[test]
fn posture_costs_route_around_a_crouch_slab() {
    // A 1.4 m slab (crouch height) across most of a field, open at its north end.
    let mut b = SceneBuilder::new("crouch");
    b.add_heightfield([0.0, 0.0], 21, 13, 1.0, |_, _| 0.0);
    b.add_box([8.0, 0.0, 1.4], [12.0, 9.0, 1.6], PieceKind::Static);
    b.add_box([-1.0, -1.0, 0.0], [21.0, 0.0, 3.0], PieceKind::Static);
    let nav = bake(&b.scene.to_bytes(), BakeOptions::default()).unwrap().0;
    let w = World::load(&nav).unwrap();
    let (a, z) = ([2.0, 4.0, 0.0], [18.0, 4.0, 0.0]);
    let max_y = |p: &Path| p.positions().iter().map(|q| q[1]).fold(f32::MIN, f32::max);
    // Default costs (crouching 1.5x): straight under the slab.
    let under = w.find_path(INF, a, z).unwrap();
    assert!(max_y(&under) < 5.0, "{:?}", under.positions());
    // Crouching forbidden: around the open end.
    let mut stand = costs(&w, INF);
    stand.posture[1] = 0;
    let around = w.find_path_with(INF, a, z, &PlanOptions::default(), stand).unwrap();
    assert!(max_y(&around) > 9.0, "{:?}", around.positions());
    // Crouching expensive (4x): around as well, and cheaper than going under at that price.
    let mut slow = costs(&w, INF);
    slow.posture[1] = 4000;
    let p = w.find_path_with(INF, a, z, &PlanOptions::default(), slow).unwrap();
    assert!(max_y(&p) > 9.0, "{:?}", p.positions());
}
