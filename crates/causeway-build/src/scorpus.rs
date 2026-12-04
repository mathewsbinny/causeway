//! Steering scenes for round CW10's tests and `cwsbench` (not part of [`crate::corpus::NAMES`]: baked in the
//! tests, not committed as `.cwscene` files). The ladder climb uses the corpus `ladder` scene and the vehicle tests
//! use [`crate::vcorpus`].
//!
//! | Scene | What it exercises |
//! |---|---|
//! | `doorway` | two 40 x 14 m yards split by a wall with one 1.6 m door (0.8 m of mesh after erosion): crowds queue through it |
//! | `plaza` | an open 48 x 48 m square: agents crossing each other, the 64-agent benchmark |
//! | `pillars` | the plaza with a 5 x 5 grid of 1.2 m pillars: walls in every agent's ORCA set |

use causeway_format::scene::{PieceKind, Scene};

use crate::corpus::SceneBuilder;

/// The scene names, in order.
pub const NAMES: [&str; 3] = ["doorway", "plaza", "pillars"];

fn flat(b: &mut SceneBuilder, w: u32, h: u32) {
    b.add_heightfield([0.0, 0.0], w + 1, h + 1, 1.0, |_, _| 0.0);
}

/// Two yards (y 0 .. 14.85 and 15.15 .. 30) split by a wall along y = 15 with a door at x 19.2 .. 20.8.
pub fn doorway() -> Scene {
    let mut b = SceneBuilder::new("s_doorway");
    flat(&mut b, 40, 30);
    b.add_box([0.0, 14.85, -0.5], [19.2, 15.15, 3.0], PieceKind::Static);
    b.add_box([20.8, 14.85, -0.5], [40.0, 15.15, 3.0], PieceKind::Static);
    b.scene
}

/// An open 48 x 48 m square.
pub fn plaza() -> Scene {
    let mut b = SceneBuilder::new("s_plaza");
    flat(&mut b, 48, 48);
    b.scene
}

/// The plaza with 25 pillars of 1.2 x 1.2 m every 6 m around its centre.
pub fn pillars() -> Scene {
    let mut b = SceneBuilder::new("s_pillars");
    flat(&mut b, 48, 48);
    for j in 0..5 {
        for i in 0..5 {
            let (x, y) = (12.0 + 6.0 * i as f32, 12.0 + 6.0 * j as f32);
            b.add_box([x - 0.6, y - 0.6, -0.5], [x + 0.6, y + 0.6, 3.0], PieceKind::Static);
        }
    }
    b.scene
}

/// A steering scene by name.
pub fn scene(name: &str) -> Option<Scene> {
    Some(match name {
        "doorway" => doorway(),
        "plaza" => plaza(),
        "pillars" => pillars(),
        _ => return None,
    })
}
