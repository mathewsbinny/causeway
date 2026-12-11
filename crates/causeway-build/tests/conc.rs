//! The concealment layer (`CONC`, round BOT-17): the meadow's ground cover baked into 1 m cells, the bake digest,
//! determinism, and scenes without ground cover: an empty layer with its reason (since `.cwnav` 1.6, round CONC-ALL),
//! and a file without the layer refused as a stale bake.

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
fn scenes_without_ground_cover_get_an_empty_layer_with_its_reason() {
    let scene = corpus::stairs().to_bytes();
    let s = SceneView::open(&scene).expect("scene");
    assert!(s.ground_cover.layers.is_empty() && s.ground_cover.volumes.is_empty());
    let (nav, _) = bake(&scene, BakeOptions::default()).expect("bake");
    let v = NavView::open(&nav).expect("nav");
    assert_eq!(v.container.header.minor, causeway_format::nav::MINOR);
    let conc = v.conc.expect("every bake writes CONC");
    assert_eq!((conc.tiles.len(), conc.volumes.len(), conc.grid.cells), (0, 0, 0));
    assert_eq!((conc.grid.cell, conc.grid.origin), (1.0, [0.0, 0.0]));
    assert!(v.stale_reason().is_none());
    // The digest chains the CONC tag for every bake.
    let ground_only = causeway_build::bake::source_hash(&scene);
    assert_eq!(v.container.header.source_hash, causeway_build::conc::source_hash(ground_only));
    let meta = v.meta();
    assert!(meta.iter().any(|(k, l)| k == "conc_report" && l.contains("conc_cells=0")), "{meta:?}");
    let none = meta.iter().find(|(k, _)| k == "conc_none").map(|(_, v)| v.as_str());
    assert_eq!(none, Some("the scene has no ground cover (no GCOV rasters)"));
    // The world loads it.
    causeway_runtime::World::load(&nav).expect("a current bake loads");
}

#[test]
fn the_engine_adapters_reason_reaches_conc_none() {
    let mut sc = corpus::stairs();
    sc.meta.push(("ground_cover".into(), "none: no MP_X.Visual.res in the terrain unpack".into()));
    let (nav, _) = bake(&sc.to_bytes(), BakeOptions::default()).expect("bake");
    let v = NavView::open(&nav).expect("nav");
    let none = v.meta().into_iter().find(|(k, _)| k == "conc_none").map(|(_, v)| v);
    assert_eq!(none.as_deref(), Some("scene: no MP_X.Visual.res in the terrain unpack"));
    // A scene with ground cover has no reason.
    let (m, _) = bake(&meadow().to_bytes(), BakeOptions::default()).expect("bake");
    assert!(!NavView::open(&m).expect("nav").meta().iter().any(|(k, _)| k == "conc_none"));
}

#[test]
fn a_cwnav_without_conc_is_a_stale_bake() {
    use causeway_format::FormatError;
    use causeway_format::container::{Container, ContainerWriter};
    use causeway_format::{conc::CONC, nav};
    let (cur, _) = bake(&corpus::stairs().to_bytes(), BakeOptions::default()).expect("bake");
    let c = Container::parse(&cur, nav::MAGIC, nav::MAJOR).expect("container");
    let without = |minor: u16| {
        let mut w = ContainerWriter::new(nav::MAGIC, nav::MAJOR, minor, c.header.source_hash);
        for ch in c.chunks.iter().filter(|ch| ch.id != CONC) {
            w.add(ch.id, ch.major, ch.minor, ch.data.to_vec());
        }
        w.finish()
    };
    // A 1.5 file (from before every bake carried CONC) opens, but it is stale and the world refuses it.
    let old = without(5);
    let v = NavView::open(&old).expect("a 1.5 file opens");
    assert!(v.stale_reason().is_some_and(|r| r.starts_with("stale bake: .cwnav 1.5")), "{:?}", v.stale_reason());
    match causeway_runtime::World::load(&old) {
        Err(FormatError::Stale { what }) => assert!(what.contains("CONC"), "{what}"),
        other => panic!("expected Stale, got {:?}", other.map(|_| ())),
    }
    assert!(matches!(causeway_runtime::World::load_without_hpa(&old), Err(FormatError::Stale { .. })));
    // A 1.6 file without it lost it: refused outright.
    assert_eq!(NavView::open(&without(nav::MINOR)).unwrap_err(), FormatError::MissingChunk { id: CONC });
}

#[test]
fn ground_cover_round_trips_through_the_scene_file() {
    let m = meadow();
    let bytes = m.to_bytes();
    let back = causeway_format::Scene::from_bytes(&bytes).expect("scene");
    assert_eq!(back.ground_cover, m.ground_cover);
    assert_eq!(back.to_bytes(), bytes);
}
