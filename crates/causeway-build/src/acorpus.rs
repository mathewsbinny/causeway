//! Air scenes for round CW8's tests (not part of [`crate::corpus::NAMES`]: baked in the tests, not committed as
//! `.cwscene` files).
//!
//! | Scene | What it exercises |
//! |---|---|
//! | `air_valley` | 512 x 384 m: a beach and sea, a 60 m ridge with an 18 m pass, a 70 m tower, a ravine crossed by a bridge (a 20 m gap under a 12 m deck), an open hangar (a 60 x 60 m roof at 25 m), a helipad, a 300 m airstrip with an aeroplane spawner, two teams' spawns and two objectives; infantry (0.5 m cells), helicopter and aeroplane classes |
//! | `air_open` | the same ground with no airstrip, helipad or spawner and no infantry: air entries instead of lanes |

use causeway_format::scene::{PieceKind, Scene, SeedKind, Site, SiteKind, WaterKind};
use causeway_format::{AgentClass, Domain};
use causeway_runtime::vehicle::fmath;

use crate::corpus::SceneBuilder;

/// The scene names, in order.
pub const NAMES: [&str; 2] = ["air_valley", "air_open"];

/// Helicopter class id in the air scenes (the BFBC2 adapter's settings: radius 8 m, 2 m cells, 64-cell tiles).
pub const HELI: u16 = 4;
/// Aeroplane class id in the air scenes (radius 6 m, turn radius 150 m, 4 m cells, 32-cell tiles).
pub const PLANE: u16 = 5;

/// The helicopter class (the BFBC2 adapter's estimates, CW4).
pub fn heli_class() -> AgentClass {
    AgentClass {
        id: HELI,
        domain: Domain::RotaryWing as u8,
        radius_mm: 8000,
        height_mm: 4000,
        speed_mmps: 40_000,
        cell_mm: 2000,
        cell_h_mm: 500,
        tile_cells: 64,
        layer: HELI,
        ..AgentClass::default()
    }
    .with_name("helicopter")
}

/// The aeroplane class (BF1943 airnav1943's turn radius 150 m and half wingspan 6 m).
pub fn plane_class() -> AgentClass {
    AgentClass {
        id: PLANE,
        domain: Domain::FixedWing as u8,
        radius_mm: 6000,
        height_mm: 3000,
        turn_radius_mm: 150_000,
        speed_mmps: 60_000,
        cell_mm: 4000,
        cell_h_mm: 1000,
        tile_cells: 32,
        layer: PLANE,
        ..AgentClass::default()
    }
    .with_name("aeroplane")
}

/// The ground height of the valley scenes.
pub fn ground(x: f32, y: f32) -> f32 {
    // fmath's sine and cosine: the scene's bytes are the same on x86_64 and i686.
    let mut z = 2.0 + 1.5 * (fmath::sin(x as f64 * 0.02) * fmath::cos(y as f64 * 0.017)) as f32;
    // Flattened under the helipad and the airstrip.
    if (x - 60.0).abs() < 20.0 && (y - 60.0).abs() < 20.0 {
        z = 2.5;
    }
    if y > 320.0 && x < 360.0 {
        z = 2.0;
    }
    // The beach into the sea (y < 40).
    if y < 40.0 {
        z -= (40.0 - y) * 0.25;
    }
    // The ridge at x = 320, with a pass at y = 200, tapering out at y 40 and 300.
    let d = (x - 320.0).abs();
    if d < 40.0 && y > 40.0 && y < 300.0 {
        let mut r = 60.0 * (1.0 - d / 40.0);
        let s = (y - 200.0).abs();
        if s < 30.0 {
            r *= 0.3 + 0.7 * s / 30.0;
        }
        let taper = ((y - 40.0) / 20.0).min((300.0 - y) / 20.0).clamp(0.0, 1.0);
        z += r * taper;
    }
    // The ravine at x = 140.
    let d2 = (x - 140.0).abs();
    if d2 < 20.0 && y >= 40.0 {
        z -= 22.0 * (1.0 - d2 / 20.0);
    }
    z
}

fn valley(name: &str, sites: bool, infantry: bool) -> Scene {
    let mut b = SceneBuilder::new(name);
    let mut classes = Vec::new();
    if infantry {
        let mut inf = crate::corpus::default_classes()[0];
        inf.cell_mm = 500;
        classes.push(inf);
    }
    classes.push(heli_class());
    classes.push(plane_class());
    b.scene.classes = classes;
    b.add_heightfield([0.0, 0.0], 129, 97, 4.0, ground);
    b.add_water(1, WaterKind::Sea, [0.0, 0.0], [512.0, 24.0], -1.0);
    // The tower.
    b.add_box([228.0, 118.0, -3.0], [232.0, 122.0, 70.0], PieceKind::Static);
    // The bridge over the ravine: a 12 m deck at 2.5 .. 3.5 m with low railings.
    b.add_box([110.0, 250.0, 2.5], [170.0, 262.0, 3.5], PieceKind::Static);
    b.add_box([110.0, 250.0, 3.5], [170.0, 250.3, 4.5], PieceKind::Static);
    b.add_box([110.0, 261.7, 3.5], [170.0, 262.0, 4.5], PieceKind::Static);
    // The open hangar: a 60 x 60 m roof at 25 m on four pillars.
    b.add_box([400.0, 40.0, 25.0], [460.0, 100.0, 26.0], PieceKind::NoNav);
    for (x, y) in [(400.0, 40.0), (459.0, 40.0), (400.0, 99.0), (459.0, 99.0)] {
        b.add_box([x, y, -3.0], [x + 1.0, y + 1.0, 25.0], PieceKind::Static);
    }
    if sites {
        // The helipad.
        b.add_box([54.0, 54.0, 2.4], [66.0, 66.0, 2.8], PieceKind::Static);
        // The airstrip, heading +x.
        b.add_box([40.0, 330.0, 1.9], [340.0, 350.0, 2.1], PieceKind::Static);
        let s = &mut b.scene;
        let p0 = s.site_points.len() as u32;
        s.site_points.extend_from_slice(&[[54.0, 54.0, 2.8], [66.0, 54.0, 2.8], [66.0, 66.0, 2.8], [54.0, 66.0, 2.8]]);
        s.sites.push(Site {
            kind: SiteKind::Helipad as u8,
            id: 10,
            pos: [60.0, 60.0, 2.8],
            point_first: p0,
            point_count: 4,
            ..Site::default()
        });
        let p1 = s.site_points.len() as u32;
        s.site_points.extend_from_slice(&[
            [40.0, 330.0, 2.1],
            [340.0, 330.0, 2.1],
            [340.0, 350.0, 2.1],
            [40.0, 350.0, 2.1],
        ]);
        s.sites.push(Site {
            kind: SiteKind::Airstrip as u8,
            team: 1,
            id: 11,
            pos: [50.0, 340.0, 2.1],
            yaw: 0.0,
            point_first: p1,
            point_count: 4,
            ..Site::default()
        });
        s.sites.push(Site {
            kind: SiteKind::VehicleSpawner as u8,
            team: 1,
            class: PLANE,
            id: 12,
            pos: [50.0, 340.0, 2.1],
            yaw: 0.0,
            ..Site::default()
        });
    }
    for (team, x, y) in [(1u8, 40.0f32, 200.0f32), (1, 52.0, 214.0), (2, 470.0, 200.0), (2, 458.0, 186.0)] {
        b.seed(SeedKind::SoldierSpawn, team, [x, y, ground(x, y)]);
    }
    b.seed(SeedKind::Objective, 0, [256.0, 200.0, ground(256.0, 200.0)]);
    b.seed(SeedKind::Objective, 0, [420.0, 300.0, ground(420.0, 300.0)]);
    b.scene
}

/// The valley with its helipad, airstrip and aeroplane spawner; infantry, helicopter and aeroplane classes.
pub fn air_valley() -> Scene {
    valley("air_valley", true, true)
}

/// The valley without runways, helipad or infantry: aeroplanes get air entries.
pub fn air_open() -> Scene {
    valley("air_open", false, false)
}

/// An air scene by name.
pub fn scene(name: &str) -> Option<Scene> {
    Some(match name {
        "air_valley" => air_valley(),
        "air_open" => air_open(),
        _ => return None,
    })
}
