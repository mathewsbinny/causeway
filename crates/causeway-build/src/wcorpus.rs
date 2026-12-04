//! Water scenes for round CW7's tests (not part of [`crate::corpus::NAMES`]: baked in the tests, not committed as
//! `.cwscene` files).
//!
//! | Scene | What it exercises |
//! |---|---|
//! | `pier` | a harbour: a quay, a 45 m pier on piles (its deck inside the waterline band), a dock site and a boat spawner beside the pier: boats go round the pier's end, board at the dock and the spawner |
//! | `river` | a 160 m river under two bridges: a high one (4 m clearance, boats pass) and a low one (1.2 m, the band blocks) |
//! | `beach` | a gentle beach along a 100 m bay: beach landing points |

use causeway_format::scene::{PieceKind, Scene, Seat, Site, SiteKind, WaterKind};

use crate::corpus::SceneBuilder;

/// The scene names, in order.
pub const NAMES: [&str; 3] = ["pier", "river", "beach"];

/// A harbour (x 0 .. 120, y 0 .. 90): a quay (land at 2 m for y < 20, a vertical wall into 6 m deep water), a
/// 45 m pier (x 50 .. 56, y 18 .. 63, deck 1.0 .. 1.4 m) on piles, a dock site on the pier and a boat spawner east of
/// it heading north.
pub fn pier() -> Scene {
    let mut b = SceneBuilder::new("w_pier");
    b.add_heightfield([0.0, 0.0], 121, 91, 1.0, |_, y| if y < 20.0 { 2.0 } else { -6.0 });
    b.add_water(1, WaterKind::Sea, [0.0, 0.0], [120.0, 90.0], 0.0);
    b.add_box([50.0, 18.0, 1.0], [56.0, 63.0, 1.4], PieceKind::Static);
    for k in 0..8 {
        let y = 24.0 + 5.5 * k as f32;
        for x in [50.0f32, 55.6] {
            b.add_box([x, y, -6.5], [x + 0.4, y + 0.4, 1.0], PieceKind::Static);
        }
    }
    let s = &mut b.scene;
    let p0 = s.site_points.len() as u32;
    s.site_points.extend_from_slice(&[[50.0, 18.0, 1.4], [56.0, 18.0, 1.4], [56.0, 63.0, 1.4], [50.0, 63.0, 1.4]]);
    s.sites.push(Site {
        kind: SiteKind::Dock as u8,
        id: 1,
        pos: [53.0, 40.0, 1.4],
        point_first: p0,
        point_count: 4,
        ..Site::default()
    });
    // A patrol boat 3.5 m east of the pier, bow north (its right axis +x: yaw 0). Seats as DICE's RHIB: driver
    // amidships, gunners fore and aft; entry radius 5 m, exits beside the hull.
    let seat0 = s.seats.len() as u32;
    for (k, (entry, exit)) in
        [([0.2, -0.6, 1.5], [-2.5, 0.0, 0.5]), ([0.0, 3.5, 1.4], [-2.5, 2.0, 0.5])].into_iter().enumerate()
    {
        s.seats.push(Seat { seat: k as u8, entry, radius: 5.0, exit, ..Seat::default() });
    }
    s.sites.push(Site {
        kind: SiteKind::VehicleSpawner as u8,
        team: 1,
        class: 3,
        id: 2,
        pos: [59.5, 45.0, 0.0],
        yaw: 0.0,
        seat_first: seat0,
        seat_count: 2,
        ..Site::default()
    });
    b.scene
}

/// A river (y 30 .. 50, bed 4 m deep, banks at 1 m) from x 0 to 160 under a high bridge (x 50 .. 58, deck bottom
/// 4 m over the water) and a low bridge (x 110 .. 118, deck bottom 1.2 m).
pub fn river() -> Scene {
    let mut b = SceneBuilder::new("w_river");
    b.add_heightfield([0.0, 0.0], 161, 81, 1.0, |_, y| {
        let d = (y - 40.0).abs();
        if d < 8.0 {
            -4.0
        } else if d < 12.0 {
            -4.0 + (d - 8.0) * 1.25
        } else {
            1.0
        }
    });
    b.add_water(1, WaterKind::River, [0.0, 27.0], [160.0, 53.0], 0.0);
    b.add_box([50.0, 24.0, 4.0], [58.0, 56.0, 4.5], PieceKind::Static);
    b.add_box([110.0, 24.0, 1.2], [118.0, 56.0, 1.6], PieceKind::Static);
    b.scene
}

/// A bay (x 0 .. 100, y 0 .. 100) with a gentle beach: ground at 3 m at y 0 falling 8 cm per metre (the waterline
/// at y 37.5, the draft's depth at y 45), down to 4 m deep.
pub fn beach() -> Scene {
    let mut b = SceneBuilder::new("w_beach");
    b.add_heightfield([0.0, 0.0], 101, 101, 1.0, |_, y| (3.0 - 0.08 * y).max(-4.0));
    b.add_water(1, WaterKind::Sea, [0.0, 30.0], [100.0, 100.0], 0.0);
    b.scene
}

/// A scene by name.
pub fn scene(name: &str) -> Option<Scene> {
    Some(match name {
        "pier" => pier(),
        "river" => river(),
        "beach" => beach(),
        _ => return None,
    })
}
