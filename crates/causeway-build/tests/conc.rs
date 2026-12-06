//! The concealment layer (`CONC`, round BOT-17): the meadow's ground cover baked into 1 m cells, the bake digest,
//! determinism, and scenes without ground cover unchanged.

use causeway_build::conc::{CONC_VERSION, bake_conc, ground_at, meadow};
use causeway_build::{BakeOptions, bake, corpus};
use causeway_format::conc::{CELL_PRESENT, CONC_TILE_CELLS, ConcData, FOLIAGE_OPAQUE};
use causeway_format::{NavView, SceneView};

fn cell(d: &ConcData, x: f32, y: f32) -> Option<causeway_format::conc::ConcCell> {
    let g = d.grid;
    let i = ((x - g.origin[0]) / g.cell).floor() as i32;
    let j = ((y - g.origin[1]) / g.cell).floor() as i32;
    let tc = CONC_TILE_CELLS as i32;
    let (_, cells) = d.tiles.iter().find(|(k, _)| *k == (j.div_euclid(tc), i.div_euclid(tc)))?;
    let c = cells[(j.rem_euclid(tc) * tc + i.rem_euclid(tc)) as usize];
    (c.flags & CELL_PRESENT != 0).then_some(c)
}

#[test]
fn meadow_bakes_grass_cells_and_volumes() {
    let bytes = meadow().to_bytes();
    let s = SceneView::open(&bytes).expect("scene");
    assert_eq!(s.ground_cover.layers.len(), 2);
    let (d, rep) = bake_conc(&s);
    // West: 30 x 60 m of tall grass; east: 32 x 60 m of short grass less one bare 4 m raster cell (16 cells).
    assert_eq!(d.grid.cell, 1.0);
    assert_eq!(d.grid.origin, [-30.0, -30.0]);
    assert_eq!(rep.cells, 30 * 60 + 32 * 60 - 16, "{}", rep.line());
    assert_eq!(rep.no_ground, 0);
    assert_eq!(rep.volumes, 2);
    assert_eq!(rep.opaque, 1);

    let tall = cell(&d, -10.5, 3.5).expect("tall grass cell");
    assert_eq!((tall.height_cm, tall.density, tall.view_distance_m), (75, 255, 55));
    let z = ground_at(&s, -10.5, 3.5).expect("ground");
    assert!((tall.ground_z - z).abs() < 1e-4 && (z - (-0.21)).abs() < 0.02, "{z}");
    let short = cell(&d, 20.5, -3.5).expect("short grass cell");
    assert_eq!((short.height_cm, short.density, short.view_distance_m), (25, 153, 40));
    // The bare raster cell (east raster's first, 0..4 x -30..-26) and outside every raster.
    assert!(cell(&d, 1.5, -29.5).is_none());
    assert!(cell(&d, -31.5, 0.5).is_none());
    assert_eq!(d.volumes.iter().filter(|v| v.flags & FOLIAGE_OPAQUE != 0).count(), 1);
}

#[test]
fn the_bake_writes_conc_into_the_digest_and_is_deterministic() {
    let scene = meadow().to_bytes();
    let (a, _) = bake(&scene, BakeOptions::default()).expect("bake");
    let (b, _) = bake(&scene, BakeOptions::default()).expect("bake");
    assert_eq!(a, b, "deterministic");
    let v = NavView::open(&a).expect("nav");
    let conc = v.conc.expect("CONC chunk");
    assert_eq!(conc.volumes.len(), 2);
    let owned = conc.to_owned_data().expect("tiles");
    assert_eq!(owned.grid.cells as usize, 30 * 60 + 32 * 60 - 16);
    let meta = v.meta();
    assert!(meta.iter().any(|(k, l)| k == "conc_report" && l.contains("conc_cells=3704")), "{meta:?}");
    // The digest: the ground bake's hash, then the CONC tag.
    let ground_only = causeway_build::bake::source_hash(&scene);
    assert_eq!(v.container.header.source_hash, causeway_build::conc::source_hash(ground_only));
    assert_ne!(v.container.header.source_hash, ground_only);
    assert_eq!(CONC_VERSION, "conc-1");
    // Round trip of the whole file keeps CONC byte for byte.
    assert_eq!(v.to_owned_data().to_bytes(), a);
}

#[test]
fn scenes_without_ground_cover_bake_as_before() {
    let scene = corpus::stairs().to_bytes();
    let s = SceneView::open(&scene).expect("scene");
    assert!(s.ground_cover.layers.is_empty() && s.ground_cover.volumes.is_empty());
    let (nav, _) = bake(&scene, BakeOptions::default()).expect("bake");
    let v = NavView::open(&nav).expect("nav");
    assert!(v.conc.is_none());
    assert_eq!(v.container.header.source_hash, causeway_build::bake::source_hash(&scene));
    assert!(!v.meta().iter().any(|(k, _)| k == "conc_report"));
}

#[test]
fn ground_cover_round_trips_through_the_scene_file() {
    let m = meadow();
    let bytes = m.to_bytes();
    let back = causeway_format::Scene::from_bytes(&bytes).expect("scene");
    assert_eq!(back.ground_cover, m.ground_cover);
    assert_eq!(back.to_bytes(), bytes);
}
