//! The synthetic corpus: committed files match a fresh generation, load and validate, and bake reproducibly.

use std::path::PathBuf;

use causeway_build::{BakeOptions, bake, corpus};
use causeway_format::debug::{nav_to_json, nav_to_obj, scene_to_json, scene_to_obj};
use causeway_format::nav::{SPAN_INACTIVE, decode_cache_tile};
use causeway_format::scene::PieceKind;
use causeway_format::{NavView, SceneView};

fn corpus_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus")
}

#[test]
fn committed_corpus_matches_generation_and_loads() {
    let regen = std::env::var_os("CAUSEWAY_REGEN_CORPUS").is_some();
    for (name, s) in corpus::all() {
        let p = corpus_dir().join(format!("{name}.cwscene"));
        let fresh = s.to_bytes();
        if regen {
            std::fs::write(&p, &fresh).unwrap();
        }
        let disk =
            std::fs::read(&p).unwrap_or_else(|e| panic!("{}: {e} (CAUSEWAY_REGEN_CORPUS=1 writes it)", p.display()));
        assert!(disk == fresh, "{name}: committed corpus differs from the generator (CAUSEWAY_REGEN_CORPUS=1)");
        let v = SceneView::open(&disk).unwrap();
        assert_eq!(v.classes.len(), 4, "{name}");
        assert!(!v.tris.is_empty() && !v.heightfields.is_empty() && !v.seeds.is_empty(), "{name}");
        assert_eq!(v.to_owned_scene().to_bytes(), disk, "{name}: read -> write");
    }
}

#[test]
fn corpus_features_present() {
    let has = |name: &str, f: &dyn Fn(&SceneView<'_>) -> bool| {
        let b = corpus::scene(name).unwrap().to_bytes();
        assert!(f(&SceneView::open(&b).unwrap()), "{name}");
    };
    has("house", &|v| v.pieces.iter().any(|p| p.kind == PieceKind::NoNav as u8) && v.parts.parts.len() == 2);
    has("bridge", &|v| v.water.len() == 1);
    has("destructible_wall", &|v| v.parts.objects.get(0).is_some_and(|o| o.ruin_part == 4 && o.collapse_pct == 75));
    has("ladder", &|v| v.links.len() == 1 && v.pieces.iter().any(|p| p.kind == PieceKind::Ladder as u8));
    has("shore", &|v| v.sites.len() == 2 && v.seats.len() == 2 && v.water.len() == 1);
    has("stairs", &|v| v.pieces.len() == 11);
}

#[test]
fn bakes_are_byte_identical_and_valid() {
    for (name, s) in corpus::all() {
        let sb = s.to_bytes();
        let (a, ra) = bake(&sb, BakeOptions::default()).unwrap();
        let (b, rb) = bake(&sb, BakeOptions::default()).unwrap();
        assert!(a == b && ra == rb, "{name}: two bakes differ");
        #[cfg(feature = "parallel")]
        {
            let (c, rc) = bake(&sb, BakeOptions { threads: 4 }).unwrap();
            assert!(a == c && ra == rc, "{name}: parallel bake differs from single-threaded");
        }
        let v = NavView::open(&a).unwrap();
        assert_eq!(v.to_owned_data().to_bytes(), a, "{name}: read -> write");
        assert!(ra.raster_tiles > 0 && ra.raster_spans > 0, "{name}: {}", ra.line());
        // Only tiles with destructible spans are cached (round CW5), each tagged and compressed.
        assert_eq!(ra.cache_tiles > 0, ra.tagged_spans > 0, "{name}: {}", ra.line());
        for r in v.cache.iter() {
            let t = decode_cache_tile(&r).unwrap();
            assert!(t.spans.iter().any(|s| s.part != u16::MAX), "{name}: untagged cache tile {:?}", r.key);
            assert!(r.stored.len() < r.raw_len as usize, "{name}: cache tile did not compress");
            assert_eq!(t.to_record(0).stored, r.stored, "{name}: cache tile re-encodes differently");
        }
        // Exports run and are deterministic.
        assert_eq!(nav_to_json(&v, false), nav_to_json(&NavView::open(&a).unwrap(), false));
        let _ = nav_to_obj(&v, false);
        let sv = SceneView::open(&sb).unwrap();
        let _ = (scene_to_json(&sv), scene_to_obj(&sv));
    }
}

#[test]
fn destruction_is_tagged_in_the_tile_cache() {
    let sb = corpus::destructible_wall().to_bytes();
    let (a, r) = bake(&sb, BakeOptions::default()).unwrap();
    assert!(r.tagged_spans > 0 && r.inactive_spans > 0, "{}", r.line());
    let v = NavView::open(&a).unwrap();
    let mut parts_seen = std::collections::BTreeSet::new();
    for rec in v.cache.iter() {
        let t = decode_cache_tile(&rec).unwrap();
        for &s in &t.spans {
            if s.part != u16::MAX {
                parts_seen.insert((s.part, s.state));
                assert_eq!(s.state != 0, s.area & SPAN_INACTIVE != 0, "later states start inactive");
            }
        }
    }
    // Four wall parts intact + rubble, and the ruin's collapsed state.
    for p in 0..4u16 {
        assert!(parts_seen.contains(&(p, 0)) && parts_seen.contains(&(p, 1)), "part {p}: {parts_seen:?}");
    }
    assert!(parts_seen.contains(&(4, 1)));
}
