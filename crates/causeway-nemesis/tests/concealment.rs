//! The `.cwnav`'s concealment layer as nemesis's `ConcealmentGrid` (round BOT-17), in causeway's frame and
//! mirrored for the BFBC2 host; a prone soldier in the meadow's tall grass is hidden, one on the short grass is not.

use causeway_build::conc::meadow;
use causeway_build::{BakeOptions, bake};
use causeway_nemesis::concealment::{ConcFrame, concealment_grid};
use nemesis_ai::{GrassView, SightLine, concealment};
use nemesis_proto::Vec3;

#[test]
fn conc_reaches_nemesis_in_both_frames() {
    let (nav, _) = bake(&meadow().to_bytes(), BakeOptions::default()).expect("bake");
    let g = concealment_grid(&nav, ConcFrame::Causeway).expect("conc").expect("grid");
    assert_eq!(g.cell_count(), 3704);
    assert_eq!(g.volumes().len(), 2);
    let c = g.cover_at(-10.5, 3.5).expect("tall grass");
    assert_eq!((c.height, c.view_distance), (0.75, 55.0));
    assert!((c.ground_z + 0.21).abs() < 0.02);
    assert!(g.cover_at(1.5, -29.5).is_none(), "bare raster cell");

    let m = concealment_grid(&nav, ConcFrame::MirrorY).expect("conc").expect("grid");
    assert_eq!(m.cell_count(), 3704);
    assert_eq!(m.cover_at(-10.5, -3.5), Some(c));
    assert!(m.cover_at(1.5, 29.5).is_none(), "bare raster cell, mirrored");
    assert!(m.cover_at(1.5, 25.5).is_some());
    let bush = m.volumes().iter().find(|v| v.opaque).expect("bush");
    assert_eq!(bush.base, Vec3::new(10.0, -10.0, 0.2));

    // A prone soldier 20 m into the tall grass is hidden; one on the short grass is mostly seen.
    let v = GrassView::default();
    let eye = Vec3::new(-30.0, 3.5, -0.6 + 1.6);
    let prone = |x: f32| {
        concealment(&g, &v, SightLine { eye, feet: Vec3::new(x, 3.5, 0.02 * x), body_height: 0.45 }, 8.0, 0.45).total
    };
    assert!(prone(-10.0) > 0.85, "{}", prone(-10.0));
    // Past the tall grass, on the short grass at 40 m: its layer draws to 32 m, so nothing hides the target there.
    assert!(prone(10.0) < 0.3, "{}", prone(10.0));
    // No ground cover: an empty grid (every bake writes CONC since .cwnav 1.6, round CONC-ALL).
    let (plain, _) = bake(&causeway_build::corpus::stairs().to_bytes(), BakeOptions::default()).expect("bake");
    let empty = concealment_grid(&plain, ConcFrame::Causeway).expect("open").expect("grid");
    assert_eq!(empty.cell_count(), 0);
    assert!(empty.volumes().is_empty());
}
