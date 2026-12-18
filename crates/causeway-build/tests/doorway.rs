//! Round BOT-PERF-2: MP_012GR's objective 1 stood in a room cut off by its own doorway. Two floors carried by two
//! destructible parts meet inside a 0.4 m wall; erosion narrows the doorway to one cell and the lintel leaves room
//! only to crouch, so each of the doorway's two cells is a lone crouch span on its own part. A lone span has no
//! contour, and its key (posture, part) matched no neighbour, so it could not merge: the doorway became a hole and
//! the rooms two islands. A region of one span now gets its own polygon, so the crouch doorway joins the rooms
//! whenever the same doorway with a high lintel does, and keeps its crouch posture (review BP2 S1).

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::nav::{POLY_CROUCH, POLY_STAND};
use causeway_format::scene::PieceKind;
use causeway_runtime::{AgentClassId, World};

const FOOT: AgentClassId = AgentClassId(0);
const FLOOR: f32 = 0.3;

/// Two rooms on floor slabs of two parts (west to x = 10.2, east from there), split by a wall over x 10.0..10.4
/// with a doorway `door` wide whose lintel is `lintel` above the floor: is the west room on the east room's island,
/// and the doorway's polygons' posture flags (both of its cells)?
fn joined(door: f32, lintel: f32) -> (bool, Vec<u16>) {
    let mut b = SceneBuilder::new("doorway");
    b.add_heightfield([0.0, 0.0], 21, 11, 1.0, |_, _| 0.0);
    let parts = b.add_object(100, &[1, 1], None, 0);
    b.add_part_box([0.0, 0.0, 0.0], [10.2, 10.0, FLOOR], parts[0], 0);
    b.add_part_box([10.2, 0.0, 0.0], [20.0, 10.0, FLOOR], parts[1], 0);
    let (y0, y1) = (5.0 - door / 2.0, 5.0 + door / 2.0);
    let top = FLOOR + 2.5;
    b.add_box([10.0, -1.0, FLOOR], [10.4, y0, top], PieceKind::Static);
    b.add_box([10.0, y1, FLOOR], [10.4, 11.0, top], PieceKind::Static);
    b.add_box([10.0, y0, FLOOR + lintel], [10.4, y1, top], PieceKind::Static);
    let nav = bake(&b.scene.to_bytes(), BakeOptions::default()).expect("bake").0;
    let w = World::load(&nav).expect("world");
    let isl = |p: [f32; 3]| w.nearest_in(FOOT, p, [1.0, 1.0, 1.0]).ok().and_then(|n| w.island(n.poly));
    let (west, east) = (isl([5.0, 5.0, FLOOR]), isl([15.0, 5.0, FLOOR]));
    assert!(west.is_some() && east.is_some(), "door {door} lintel {lintel}: no floor");
    let posture = [10.1f32, 10.3]
        .iter()
        .filter_map(|&x| w.nearest_in(FOOT, [x, 5.0, FLOOR], [0.05, 0.05, 0.5]).ok())
        .filter_map(|n| w.poly_attrs(n.poly).map(|a| a.flags & (POLY_STAND | POLY_CROUCH)))
        .collect();
    (west == east, posture)
}

#[test]
fn a_one_cell_crouch_doorway_between_two_parts_joins_the_rooms() {
    let mut open = 0;
    for door in [0.9f32, 1.0, 1.1, 1.2, 1.3, 1.4, 1.6] {
        let (standing, _) = joined(door, 2.2);
        let (crouching, posture) = joined(door, 1.5);
        assert_eq!(crouching, standing, "door {door} m: crouch-only lintel {crouching}, high lintel {standing}");
        if crouching {
            // under the lintel the soldier crouches: no polygon there may claim standing room
            assert!(!posture.is_empty(), "door {door} m: no polygon in the doorway");
            assert!(posture.iter().all(|&f| f == POLY_CROUCH), "door {door} m: doorway posture {posture:?}");
        }
        open += standing as u32;
    }
    assert!(open > 0, "no doorway width opened at all");
}
