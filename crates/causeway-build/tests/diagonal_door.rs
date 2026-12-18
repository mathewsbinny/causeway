//! Round BOT-PERF-2: MP_012GR's objective 3 stands behind a 1.3 m doorway in a wall turned 23 degrees off the grid.
//! Recast's erosion (`2 ceil(r / cs)` chamfer units) kept the doorway only as a chain of cells touching at their
//! corners, which joins nothing, so the room became an island. Foot classes now keep a cell whose centre is the
//! class radius from the nearest blocked cell (`2 r / cs - 1`), which keeps the cells diagonal to an edge cell.

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::scene::PieceKind;
use causeway_runtime::{AgentClassId, World};

const FOOT: AgentClassId = AgentClassId(0);

/// A closed square room (inside 8 m, walls 0.2 m thick and 2.5 m high) turned by `yaw_deg`, with a doorway `door`
/// wide (lintel 2.2 m) in its south wall: is the room's floor on the island outside it?
fn joined(door: f32, yaw_deg: f32) -> bool {
    let mut b = SceneBuilder::new("diagonal_door");
    b.add_heightfield([0.0, 0.0], 25, 25, 1.0, |_, _| 0.0);
    let (cx, cy, half, t, h) = (12.0f32, 12.0f32, 4.0f32, 0.1f32, 2.5f32);
    let yaw = yaw_deg.to_radians();
    let (s, c) = causeway_runtime::vehicle::fmath::sin_cos(yaw as f64);
    let (s, c) = (s as f32, c as f32);
    // a wall piece from local (x0, y) to (x1, y), `z0..z1` high, turned with the room
    let wall = |b: &mut SceneBuilder, x0: f32, x1: f32, y: f32, z0: f32, z1: f32, along_y: bool| {
        let (mx, my) = if along_y { (y, (x0 + x1) / 2.0) } else { ((x0 + x1) / 2.0, y) };
        let (hx, hy) = if along_y { (t, (x1 - x0) / 2.0) } else { ((x1 - x0) / 2.0, t) };
        let centre = [cx + mx * c - my * s, cy + mx * s + my * c, (z0 + z1) / 2.0];
        b.add_turned_box(centre, [hx, hy, (z1 - z0) / 2.0], yaw, PieceKind::Static);
    };
    let o = half + t;
    let d = door / 2.0;
    wall(&mut b, -o - t, -d, -o, 0.0, h, false);
    wall(&mut b, d, o + t, -o, 0.0, h, false);
    wall(&mut b, -d, d, -o, 2.2, h, false);
    wall(&mut b, -o - t, o + t, o, 0.0, h, false);
    wall(&mut b, -o, o, -o, 0.0, h, true);
    wall(&mut b, -o, o, o, 0.0, h, true);
    let nav = bake(&b.scene.to_bytes(), BakeOptions::default()).expect("bake").0;
    let w = World::load(&nav).expect("world");
    let isl = |p: [f32; 3]| w.nearest_in(FOOT, p, [1.0, 1.0, 1.0]).ok().and_then(|n| w.island(n.poly));
    let (inside, outside) = (isl([cx, cy, 0.0]), isl([2.0, 2.0, 0.0]));
    assert!(inside.is_some() && outside.is_some(), "door {door} yaw {yaw_deg}: no floor");
    inside == outside
}

#[test]
fn a_doorway_in_a_turned_wall_opens_as_wide_as_one_on_the_grid() {
    for yaw in [0.0f32, 10.0, 15.0, 23.0, 30.0, 45.0] {
        assert!(joined(1.3, yaw), "a 1.3 m doorway turned {yaw} degrees stays shut to a 0.4 m radius");
        assert!(!joined(0.7, yaw), "a 0.7 m doorway turned {yaw} degrees lets a 0.8 m wide soldier through");
    }
}

/// Review BP3 NIT2: doorways a little wider than the soldier (0.9-1.0 m) stay shut off the grid too, so a later
/// loosening of the erosion is caught near the limit, not only at 0.7 m.
#[test]
fn a_doorway_barely_wider_than_a_soldier_stays_shut_off_the_grid() {
    for yaw in [30.0f32, 45.0] {
        for door in [0.9f32, 1.0] {
            assert!(!joined(door, yaw), "a {door} m doorway turned {yaw} degrees opens to a 0.4 m radius");
        }
    }
}

/// The narrowest doorway that opens at each angle (`CW_DOOR_SWEEP` set; a probe, not a check).
#[test]
fn door_sweep_probe() {
    if std::env::var_os("CW_DOOR_SWEEP").is_none() {
        return;
    }
    for yaw in [0.0f32, 10.0, 15.0, 23.0, 30.0, 45.0] {
        let first = (70..=150).step_by(4).find(|&w| joined(w as f32 / 100.0, yaw));
        eprintln!("cw-door yaw {yaw} first open {first:?} cm");
    }
}
