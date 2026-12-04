//! Detail heights on slopes (round CW14): the infantry surface on the tactical scene's mound against the ground it
//! was baked from, and the heights two polygons give at their shared edges.

use causeway_build::{BakeOptions, bake, tcorpus};
use causeway_runtime::World;
use causeway_runtime::query::{Candidate, candidates};

fn mound(x: f64, y: f64) -> f64 {
    let d = ((x - 110.0).powi(2) + (y - 64.0).powi(2)).sqrt();
    if d < 18.0 { 6.0 * (1.0 - d / 18.0) } else { 0.0 }
}

/// The ground's height band at (x, y): the scene samples the mound every 2 m and triangulates, so the ground in a
/// grid cell lies between its lowest and highest corner.
fn ground(x: f64, y: f64) -> (f64, f64) {
    let (x0, y0) = ((x / 2.0).floor() * 2.0, (y / 2.0).floor() * 2.0);
    let c = [mound(x0, y0), mound(x0 + 2.0, y0), mound(x0, y0 + 2.0), mound(x0 + 2.0, y0 + 2.0)];
    (c.iter().copied().fold(f64::INFINITY, f64::min), c.iter().copied().fold(f64::NEG_INFINITY, f64::max))
}

/// (worst distance of the surface outside the ground band in m, worst height gap between polygons at one point in m, points measured, where the
/// surface is worst)
fn survey(w: &World<'_>) -> (f64, f64, usize, [f64; 3]) {
    let mut out: Vec<Candidate> = Vec::new();
    let (mut worst_ground, mut worst_gap, mut n, mut at) = (0.0f64, 0.0f64, 0usize, [0.0; 3]);
    let mut gx = 94.0;
    while gx <= 126.0 {
        let mut gy = 48.0;
        while gy <= 79.5 {
            let g = mound(gx, gy);
            candidates(w, 0, [gx, gy, g], [0.02, 0.02, 3.0], &mut out);
            if !out.is_empty() {
                n += 1;
                let zs: Vec<f64> = out.iter().map(|c| c.point[2]).collect();
                let lo = zs.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                worst_gap = worst_gap.max(hi - lo);
                let (lo, hi) = ground(gx, gy);
                let off = zs.iter().map(|&z| (lo - z).max(z - hi).max(0.0)).fold(f64::INFINITY, f64::min);
                if off > worst_ground {
                    worst_ground = off;
                    at = [gx, gy, zs[0]];
                }
            }
            gy += 0.25;
        }
        gx += 0.25;
    }
    (worst_ground, worst_gap, n, at)
}

#[test]
fn mound_surface_follows_the_ground_and_polygons_agree_at_edges() {
    let sb = tcorpus::tactics().to_bytes();
    let (nav, _) = bake(&sb, BakeOptions::default()).unwrap();
    let w = World::load(&nav).unwrap();
    let (ground, gap, n, at) = survey(&w);
    println!(
        "mound: {n} points, worst surface - ground {ground:.3} m at {at:?}, worst gap between polygons {gap:.3} m"
    );
    assert!(n > 10_000, "{n}");
    assert!(gap < 0.3, "polygons disagree by {gap:.3} m at a shared edge");
    // Before CW14 3.0 m (a square polygon's fan diagonal across the mound, never refined). What is left (0.38 m at
    // the mound's foot) is a diagonal polygon edge whose cell offsets are coprime: no lattice point lies on it, so it
    // takes no edge samples (detail vertices are whole cells; open issue for the format).
    assert!(ground < 0.45, "surface off the ground by {ground:.3} m");
}
