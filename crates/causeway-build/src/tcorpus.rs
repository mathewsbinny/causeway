//! The tactical scene for round CW11's tests and `cwtool tbench` (not part of [`crate::corpus::NAMES`]: baked in
//! the tests, not committed as a `.cwscene` file).
//!
//! A flat 240 x 80 m field:
//!
//! | Feature | Where | What it exercises |
//! |---|---|---|
//! | ladder tower, 6 x 6 m platform at 10 m with a 0.9 m parapet on two sides | x 17-23, y 64-70 | the sniper perch that must rank first (docs/explanation/techniques.md 3.10.1) |
//! | mound, 6 m high, radius 18 m | (110, 64) | a lower perch that must rank below the tower |
//! | static wall, 2.2 m | x 60-70, y 20 | full cover, a blocked line of sight |
//! | destructible wall, 2 m (object 500, part 0; state 1 rubble 0.3 m) | x 150-156, y 30 | cover that disappears when breached |
//! | wall across the field with three 1.6 m doors | x 200, doors at y 12, 40, 68 | chokes; three distinct lanes |
//! | soldier spawn (team 1), objective | (5, 40), (230, 40) | lanes spawn -> objective |

use causeway_format::nav::LinkKind;
use causeway_format::scene::{PieceKind, Scene, SeedKind};

use crate::corpus::SceneBuilder;

/// The object reference of the destructible wall.
pub const WALL_OBJECT: u32 = 500;
/// Door centres (y) in the cross wall at x = 200.
pub const DOORS: [f32; 3] = [12.0, 40.0, 68.0];

/// The tactical scene.
pub fn tactics() -> Scene {
    let mut b = SceneBuilder::new("t_tactics");
    // Flat, with a 6 m mound (radius 18 m) at (110, 64): a lower perch competing with the tower.
    b.add_heightfield([0.0, 0.0], 121, 41, 2.0, |x, y| {
        let d = ((x - 110.0) * (x - 110.0) + (y - 64.0) * (y - 64.0)).sqrt();
        if d < 18.0 { 6.0 * (1.0 - d / 18.0) } else { 0.0 }
    });
    // The tower: legs, platform, parapet on the north and west sides (open towards the field and the ladder), the ladder and its link.
    for (x, y) in [(17.0, 64.0), (22.7, 64.0), (17.0, 69.7), (22.7, 69.7)] {
        b.add_box([x, y, 0.0], [x + 0.3, y + 0.3, 10.0], PieceKind::Static);
    }
    b.add_box([17.0, 64.0, 10.0], [23.0, 70.0, 10.2], PieceKind::Static);
    b.add_box([17.0, 69.8, 10.2], [23.0, 70.0, 11.1], PieceKind::Static);
    b.add_box([17.0, 64.0, 10.2], [17.2, 70.0, 11.1], PieceKind::Static);
    b.add_box([19.5, 63.7, 0.0], [20.5, 63.8, 11.0], PieceKind::Ladder);
    b.link(LinkKind::Ladder, [20.0, 63.4, 0.0], [20.0, 64.6, 10.2], 0.8);
    // A static wall.
    b.add_box([60.0, 19.85, -0.5], [70.0, 20.15, 2.2], PieceKind::Static);
    // The destructible wall: one part, intact a 2 m wall, state 1 a low rubble heap.
    let parts = b.add_object(WALL_OBJECT, &[2], None, 0);
    b.add_part_box([150.0, 29.8, 0.0], [156.0, 30.2, 2.0], parts[0], 0);
    b.add_part_box([150.0, 29.6, 0.0], [156.0, 30.4, 0.3], parts[0], 1);
    // The cross wall with three doors.
    let mut y0 = 0.0f32;
    for d in DOORS {
        b.add_box([199.85, y0, -0.5], [200.15, d - 0.8, 3.0], PieceKind::Static);
        y0 = d + 0.8;
    }
    b.add_box([199.85, y0, -0.5], [200.15, 80.0, 3.0], PieceKind::Static);
    b.seed(SeedKind::SoldierSpawn, 1, [5.0, 40.0, 0.0]);
    b.seed(SeedKind::Objective, 0, [230.0, 40.0, 0.0]);
    b.scene
}
