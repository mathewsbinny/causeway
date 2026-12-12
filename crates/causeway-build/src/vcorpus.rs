//! Vehicle scenes for round CW6's tests (not part of [`crate::corpus::NAMES`]: they are baked in the tests, not
//! committed as `.cwscene` files).
//!
//! | Scene | What it exercises |
//! |---|---|
//! | `street` | a 60 m street, 14 m between the house fronts, closed at both ends: a U-turn |
//! | `gate` | the street with a 6 m dead-end alley closed by a gate: a car nosed in must reverse out |
//! | `pen` | a 12 m wide, 44 m long dead-end lane: a tank turns on the spot |
//! | `long_road` | a 300 m slalom road across four vehicle tiles: the receding horizon and HPA* corridors |
//! | `narrow_bridge` | an 8 m deck with railings (a 4 m lane for a light vehicle) over a river, approached from the side |

use causeway_format::scene::{PieceKind, Scene, WaterKind};

use crate::corpus::SceneBuilder;

/// The scene names, in order.
pub const NAMES: [&str; 5] = ["street", "gate", "pen", "narrow_bridge", "long_road"];

fn flat(b: &mut SceneBuilder, w: u32, h: u32) {
    b.add_heightfield([0.0, 0.0], w + 1, h + 1, 1.0, |_, _| 0.0);
}

fn wall(b: &mut SceneBuilder, lo: [f32; 2], hi: [f32; 2]) {
    b.add_box([lo[0], lo[1], -0.5], [hi[0], hi[1], 4.0], PieceKind::Static);
}

/// A 60 m east-west street (y 10 .. 24) between two rows of houses, closed at both ends.
pub fn street() -> Scene {
    let mut b = SceneBuilder::new("v_street");
    flat(&mut b, 64, 34);
    wall(&mut b, [0.0, 0.0], [64.0, 10.0]);
    wall(&mut b, [0.0, 24.0], [64.0, 34.0]);
    wall(&mut b, [0.0, 10.0], [2.0, 24.0]);
    wall(&mut b, [62.0, 10.0], [64.0, 24.0]);
    b.scene
}

/// The street (y 4 .. 18) with a 6 m wide alley (x 27 .. 33) running 16 m north to a gate.
pub fn gate() -> Scene {
    let mut b = SceneBuilder::new("v_gate");
    flat(&mut b, 64, 40);
    wall(&mut b, [0.0, 0.0], [64.0, 4.0]);
    wall(&mut b, [0.0, 18.0], [27.0, 40.0]);
    wall(&mut b, [33.0, 18.0], [64.0, 40.0]);
    // The gate closing the alley.
    wall(&mut b, [27.0, 34.0], [33.0, 40.0]);
    wall(&mut b, [0.0, 4.0], [2.0, 18.0]);
    wall(&mut b, [62.0, 4.0], [64.0, 18.0]);
    b.scene
}

/// A dead-end lane 12 m wide (x 10 .. 22) and 44 m long (y 2 .. 46), closed at the north end.
pub fn pen() -> Scene {
    let mut b = SceneBuilder::new("v_pen");
    flat(&mut b, 32, 50);
    wall(&mut b, [0.0, 0.0], [10.0, 50.0]);
    wall(&mut b, [22.0, 0.0], [32.0, 50.0]);
    wall(&mut b, [10.0, 46.0], [22.0, 50.0]);
    wall(&mut b, [10.0, 0.0], [22.0, 2.0]);
    b.scene
}

/// A river channel (x 24 .. 40) crossed by an 8 m deck (y 19 .. 27) level with the
/// banks, with railings; open banks.
pub fn narrow_bridge() -> Scene {
    let mut b = SceneBuilder::new("v_narrow_bridge");
    b.add_heightfield([0.0, 0.0], 65, 47, 1.0, |x, _| {
        let d = (x - 32.0).abs();
        if d < 6.0 {
            -3.0 + d * 0.25
        } else if d < 8.0 {
            -1.5 + (d - 6.0) * 0.75
        } else {
            0.0
        }
    });
    b.add_water(1, WaterKind::River, [23.0, 0.0], [41.0, 46.0], -1.0);
    // A deck flush with the banks (until round CW7 the vehicle layers rounded span tops up to their 0.2 m cell height,
    // so a 0.2 m step read as 0.4 m; the climb test now uses the fine heights: see `kerbs`).
    b.add_box([22.2, 19.2, -0.3], [42.0, 27.0, 0.0], PieceKind::Static);
    b.add_box([22.2, 19.2, 0.0], [42.0, 19.35, 1.0], PieceKind::Static);
    b.add_box([22.2, 26.85, 0.0], [42.0, 27.0, 1.0], PieceKind::Static);
    b.scene
}

/// Flat ground (60 x 40 m) with two 14 x 20 m platforms: a 0.2 m kerb (x 10 .. 24) and a 0.5 m step (x 36 .. 50).
/// A light vehicle (0.35 m climb) drives onto the first, not the second; a heavy vehicle (0.6 m) onto both (round
/// CW7's fix of the vehicle layers' step rounding; not in [`NAMES`]).
pub fn kerbs() -> Scene {
    let mut b = SceneBuilder::new("v_kerbs");
    flat(&mut b, 60, 40);
    b.add_box([10.0, 10.0, -0.5], [24.0, 30.0, 0.2], PieceKind::Static);
    b.add_box([36.0, 10.0, -0.5], [50.0, 30.0, 0.5], PieceKind::Static);
    b.scene
}

/// A 300 m road (y 0 .. 40) on gently rolling ground with staggered walls across it every 50 m (a slalom), over
/// four 76.8 m vehicle tiles.
pub fn long_road() -> Scene {
    let mut b = SceneBuilder::new("v_long_road");
    let h = |x: f32, y: f32| 0.6 * crate::corpus::sin32(x * 0.021) + 0.01 * y;
    b.add_heightfield([0.0, 0.0], 151, 21, 2.0, h);
    for k in 1..6 {
        let x = 50.0 * k as f32;
        let (y0, y1) = if k % 2 == 1 { (0.0, 26.0) } else { (14.0, 40.0) };
        let z = h(x, y0).min(h(x, y1)) - 1.0;
        b.add_box([x, y0, z], [x + 2.0, y1, z + 5.0], PieceKind::Static);
    }
    b.scene
}

/// A vehicle scene by name.
pub fn scene(name: &str) -> Option<Scene> {
    Some(match name {
        "street" => street(),
        "gate" => gate(),
        "pen" => pen(),
        "narrow_bridge" => narrow_bridge(),
        "long_road" => long_road(),
        _ => return None,
    })
}
