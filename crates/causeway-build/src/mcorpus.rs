//! The multimodal scene for round CW9's tests (not part of [`crate::corpus::NAMES`]: baked in the tests, not
//! committed as a `.cwscene` file). The air legs use [`crate::acorpus::air_valley`].
//!
//! | Scene | What it exercises |
//! |---|---|
//! | `mm_coast` | 240 x 180 m: flat land at 2 m (y >= 70) running down a gentle beach (8 cm per metre, the waterline at y 45) into a 4 m deep sea along the south edge; infantry (0.4 m cells), the light vehicle and the boat class: walk, drive or sail along the coast, land on the beach |

use causeway_format::scene::{Scene, SeedKind, WaterKind};

use crate::corpus::SceneBuilder;

/// The scene names, in order.
pub const NAMES: [&str; 1] = ["mm_coast"];

/// The ground height of `mm_coast`.
pub fn coast_ground(_x: f32, y: f32) -> f32 {
    if y >= 70.0 { 2.0 } else { (2.0 - 0.08 * (70.0 - y)).max(-4.0) }
}

/// The coast: land in the north, a beach, the sea in the south.
pub fn mm_coast() -> Scene {
    let mut b = SceneBuilder::new("mm_coast");
    let mut classes = crate::corpus::default_classes();
    classes.retain(|c| c.id != 2);
    classes[0].cell_mm = 400;
    b.scene.classes = classes;
    b.add_heightfield([0.0, 0.0], 241, 181, 1.0, coast_ground);
    b.add_water(1, WaterKind::Sea, [0.0, 0.0], [240.0, 52.0], 0.0);
    b.seed(SeedKind::SoldierSpawn, 1, [20.0, 150.0, 2.0]);
    b.seed(SeedKind::Objective, 0, [220.0, 150.0, 2.0]);
    b.scene
}

/// A scene by name.
pub fn scene(name: &str) -> Option<Scene> {
    Some(match name {
        "mm_coast" => mm_coast(),
        _ => return None,
    })
}
