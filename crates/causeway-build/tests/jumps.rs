//! Round BOT-PERF-2: jump links over low obstacles. A pen of 0.9 m sandbag walls (MP_012GR's objectives 0 and 3
//! are reached over such walls) on a field: with the soldier's jump (BFBC2's `JumpHeight`, 0.95 m) the bake links the pen's floor to the
//! field over a wall and the two are one island; without a jump, or with walls 2 m high, they stay apart.

use causeway_build::corpus::SceneBuilder;
use causeway_build::{BakeOptions, bake};
use causeway_format::nav::LinkKind;
use causeway_format::scene::{PieceKind, Scene};
use causeway_runtime::{AgentClassId, World};

const FOOT: AgentClassId = AgentClassId(0);

/// A 40 x 40 m field with a pen of 1 m thick walls `wall_h` high around (15..25, 15..25).
fn pen(wall_h: f32, jump_mm: u32) -> Scene {
    let mut b = SceneBuilder::new("pen");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    b.add_box([14.0, 14.0, 0.0], [26.0, 15.0, wall_h], PieceKind::Static);
    b.add_box([14.0, 25.0, 0.0], [26.0, 26.0, wall_h], PieceKind::Static);
    b.add_box([14.0, 15.0, 0.0], [15.0, 25.0, wall_h], PieceKind::Static);
    b.add_box([25.0, 15.0, 0.0], [26.0, 25.0, wall_h], PieceKind::Static);
    for c in b.scene.classes.iter_mut().filter(|c| c.id == FOOT.0) {
        c.jump_mm = jump_mm;
    }
    b.scene
}

/// (inside island, outside island, jump links of the foot class)
fn islands(s: &Scene) -> (Option<u32>, Option<u32>, usize) {
    let nav = bake(&s.to_bytes(), BakeOptions::default()).expect("bake").0;
    let w = World::load(&nav).expect("world");
    let isl = |p: [f32; 3]| w.nearest_in(FOOT, p, [1.0, 1.0, 1.0]).ok().and_then(|n| w.island(n.poly));
    let jumps = w.link_report(FOOT).iter().filter(|(l, _, _)| l.kind == LinkKind::JumpUp as u8).count();
    (isl([20.0, 20.0, 0.0]), isl([5.0, 5.0, 0.0]), jumps)
}

#[test]
fn a_low_walled_pen_joins_the_field_with_a_jump() {
    let (inside, outside, jumps) = islands(&pen(0.9, 950));
    assert!(jumps >= 1, "{jumps}");
    assert!(inside.is_some() && outside.is_some());
    assert_eq!(inside, outside, "one island over the wall");
}

#[test]
fn without_a_jump_or_over_a_tall_wall_the_pen_stays_apart() {
    let (inside, outside, jumps) = islands(&pen(0.9, 0));
    assert!(inside.is_some() && inside != outside && jumps == 0, "{inside:?} {outside:?} {jumps}");
    let (inside, outside, jumps) = islands(&pen(2.0, 950));
    assert!(inside.is_some() && inside != outside && jumps == 0, "{inside:?} {outside:?} {jumps}");
}
