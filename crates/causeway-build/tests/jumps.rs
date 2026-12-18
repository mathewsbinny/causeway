//! Round BOT-PERF-2: jump links over low obstacles, by BFBC2's soldier physics (`JumpHeight` 0.95 m, no vault).
//! A pen of 0.9 m sandbag walls on a field joins the field over a wall; walls of 1.0 m and more, a window with no
//! standing room through it and a class without a jump do not. Each direction is judged on its own (review BP2 B1):
//! off a raised platform over its parapet is a one-way link down, and nothing climbs back. Jumps follow destruction
//! (review BP2 S2): rubble higher than the jump ends the links over a fallen wall, as a fresh bake of that state has it.

use causeway_build::corpus::SceneBuilder;
use causeway_build::rebuild::{Rebuilder, compare_world};
use causeway_build::{BakeOptions, bake, bake_states};
use causeway_format::NavView;
use causeway_format::nav::{LINK_BIDIR, LinkKind, OffMeshLink};
use causeway_format::scene::{PieceKind, Scene};
use causeway_runtime::{AgentClassId, NavEvent, RebuildBudget, World};

const FOOT: AgentClassId = AgentClassId(0);

type Jump = (OffMeshLink, [[f32; 3]; 2]);

fn with_jump(mut b: SceneBuilder, jump_mm: u32) -> Scene {
    for c in b.scene.classes.iter_mut().filter(|c| c.id == FOOT.0) {
        c.jump_mm = jump_mm;
    }
    b.scene
}

/// A 40 x 40 m field with a pen of 1 m thick walls `wall_h` high around (15..25, 15..25).
fn pen(wall_h: f32, jump_mm: u32) -> Scene {
    let mut b = SceneBuilder::new("pen");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    b.add_box([14.0, 14.0, 0.0], [26.0, 15.0, wall_h], PieceKind::Static);
    b.add_box([14.0, 25.0, 0.0], [26.0, 26.0, wall_h], PieceKind::Static);
    b.add_box([14.0, 15.0, 0.0], [15.0, 25.0, wall_h], PieceKind::Static);
    b.add_box([25.0, 15.0, 0.0], [26.0, 25.0, wall_h], PieceKind::Static);
    with_jump(b, jump_mm)
}

/// The foot class's jump links with their world ends.
fn jump_links(w: &World<'_>) -> Vec<Jump> {
    w.link_report(FOOT)
        .into_iter()
        .filter(|(l, _, _)| l.kind == LinkKind::JumpUp as u8)
        .map(|(l, e, _)| (l, e))
        .collect()
}

/// (inside island, outside island, jump links of the foot class)
fn islands(s: &Scene, inside: [f32; 3], outside: [f32; 3]) -> (Option<u32>, Option<u32>, Vec<Jump>) {
    let nav = bake(&s.to_bytes(), BakeOptions::default()).expect("bake").0;
    let w = World::load(&nav).expect("world");
    let isl = |p: [f32; 3]| w.nearest_in(FOOT, p, [1.0, 1.0, 1.0]).ok().and_then(|n| w.island(n.poly));
    (isl(inside), isl(outside), jump_links(&w))
}

#[test]
fn a_low_walled_pen_joins_the_field_with_a_jump_both_ways() {
    let (inside, outside, links) = islands(&pen(0.9, 950), [20.0, 20.0, 0.0], [5.0, 5.0, 0.0]);
    assert!(!links.is_empty());
    assert!(links.iter().all(|(l, _)| l.flags & LINK_BIDIR != 0), "level ground both sides: two-way");
    assert!(inside.is_some() && outside.is_some());
    assert_eq!(inside, outside, "one island over the wall");
    // the east wall (x 25-26) lies on the tile edge at x 25.6: its crossing is found from both tiles, kept once
    // (review BP2 N1)
    let near = |p: [f32; 3], q: [f32; 3]| (p[0] - q[0]).abs() < 1.5 && (p[1] - q[1]).abs() < 1.5;
    for (i, (_, [a, b])) in links.iter().enumerate() {
        for (_, [c, d]) in &links[i + 1..] {
            let same = (near(*a, *c) && near(*b, *d)) || (near(*a, *d) && near(*b, *c));
            assert!(!same, "one crossing twice: {a:?} {b:?} / {c:?} {d:?}");
        }
    }
}

#[test]
fn no_jump_without_a_jump_or_over_a_wall_above_the_jump_height() {
    for (wall, jump) in [(0.9, 0), (1.1, 950), (1.2, 950), (2.0, 950)] {
        let (inside, outside, links) = islands(&pen(wall, jump), [20.0, 20.0, 0.0], [5.0, 5.0, 0.0]);
        let n = links.len();
        assert!(inside.is_some() && inside != outside && n == 0, "wall {wall} jump {jump}: {inside:?} {outside:?} {n}");
    }
}

#[test]
fn no_jump_through_a_window_without_standing_room() {
    // the pen's walls are 3 m high with a 1.1 m opening over a 0.7 m sill in the east wall: the sill is low enough,
    // the opening is not a standing soldier's height (the east wall straddles the tile edge at x 25.6)
    let mut b = SceneBuilder::new("window");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    b.add_box([14.0, 14.0, 0.0], [26.0, 15.0, 3.0], PieceKind::Static);
    b.add_box([14.0, 25.0, 0.0], [26.0, 26.0, 3.0], PieceKind::Static);
    b.add_box([14.0, 15.0, 0.0], [15.0, 25.0, 3.0], PieceKind::Static);
    b.add_box([25.0, 15.0, 0.0], [26.0, 18.0, 3.0], PieceKind::Static);
    b.add_box([25.0, 22.0, 0.0], [26.0, 25.0, 3.0], PieceKind::Static);
    b.add_box([25.0, 18.0, 0.0], [26.0, 22.0, 0.7], PieceKind::Static);
    b.add_box([25.0, 18.0, 1.8], [26.0, 22.0, 3.0], PieceKind::Static);
    let (inside, outside, links) = islands(&with_jump(b, 950), [20.0, 20.0, 0.0], [35.0, 20.0, 0.0]);
    let n = links.len();
    assert!(inside.is_some() && inside != outside && n == 0, "{inside:?} {outside:?} {n}");
    // the same opening a standing soldier's height tall is jumped through
    let mut b = SceneBuilder::new("window_tall");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    b.add_box([14.0, 14.0, 0.0], [26.0, 15.0, 3.5], PieceKind::Static);
    b.add_box([14.0, 25.0, 0.0], [26.0, 26.0, 3.5], PieceKind::Static);
    b.add_box([14.0, 15.0, 0.0], [15.0, 25.0, 3.5], PieceKind::Static);
    b.add_box([25.0, 15.0, 0.0], [26.0, 18.0, 3.5], PieceKind::Static);
    b.add_box([25.0, 22.0, 0.0], [26.0, 25.0, 3.5], PieceKind::Static);
    b.add_box([25.0, 18.0, 0.0], [26.0, 22.0, 0.7], PieceKind::Static);
    b.add_box([25.0, 18.0, 3.0], [26.0, 22.0, 3.5], PieceKind::Static);
    let (inside, outside, _) = islands(&with_jump(b, 950), [20.0, 20.0, 0.0], [35.0, 20.0, 0.0]);
    assert!(inside.is_some() && inside == outside, "{inside:?} {outside:?}");
}

/// A 10 x 10 m platform `deck` high on a field, with a 0.3 m thick parapet `parapet` above the deck along its edges.
fn platform(deck: f32, parapet: f32) -> Scene {
    let mut b = SceneBuilder::new("platform");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    b.add_box([15.0, 15.0, 0.0], [25.0, 25.0, deck], PieceKind::Static);
    let top = deck + parapet;
    b.add_box([15.0, 15.0, deck], [25.0, 15.3, top], PieceKind::Static);
    b.add_box([15.0, 24.7, deck], [25.0, 25.0, top], PieceKind::Static);
    b.add_box([15.0, 15.3, deck], [15.3, 24.7, top], PieceKind::Static);
    b.add_box([24.7, 15.3, deck], [25.0, 24.7, top], PieceKind::Static);
    with_jump(b, 950)
}

#[test]
fn off_a_platform_over_its_parapet_is_one_way_down() {
    // deck 1.0 m up, parapet 0.5 m: from the deck the parapet is 0.5 m and the drop to the field 1.5 m (legal); from
    // the field the parapet's top is 1.5 m up (no jump reaches it)
    let (_, _, links) = islands(&platform(1.0, 0.5), [20.0, 20.0, 1.0], [5.0, 5.0, 0.0]);
    assert!(!links.is_empty(), "a way down");
    for (l, [a, b]) in &links {
        assert_eq!(l.flags & LINK_BIDIR, 0, "never two-way: {a:?} -> {b:?}");
        assert!(a[2] > b[2] + 0.5, "from the deck down to the field: {a:?} -> {b:?}");
    }
}

#[test]
fn a_parapet_above_the_jump_on_a_raised_deck_has_no_link_either_way() {
    // review BP2 B1's case: deck 1.2 m up, parapet 1.2 m: down, the parapet is above the jump; up, it is 2.4 m
    let (_, _, links) = islands(&platform(1.2, 1.2), [20.0, 20.0, 1.2], [5.0, 5.0, 0.0]);
    assert!(links.is_empty(), "{links:?}");
}

#[test]
fn rubble_above_the_jump_ends_the_links_over_a_fallen_wall_as_a_fresh_bake_does() {
    // the pen's four walls are one destructible part: 0.9 m sandbags, then a 1.5 m heap of rubble
    let mut b = SceneBuilder::new("pen_rubble");
    b.add_heightfield([0.0, 0.0], 41, 41, 1.0, |_, _| 0.0);
    let part = b.add_object(700, &[2], None, 0)[0];
    for (lo, hi) in [
        ([14.0, 14.0], [26.0, 15.0]),
        ([14.0, 25.0], [26.0, 26.0]),
        ([14.0, 15.0], [15.0, 25.0]),
        ([25.0, 15.0], [26.0, 25.0]),
    ] {
        b.add_part_box([lo[0], lo[1], 0.0], [hi[0], hi[1], 0.9], part, 0);
        b.add_part_box([lo[0], lo[1], 0.0], [hi[0], hi[1], 1.5], part, 1);
    }
    let sb = with_jump(b, 950).to_bytes();
    let (nav, _) = bake(&sb, BakeOptions::default()).expect("bake");
    let mut w = World::load(&nav).expect("world");
    assert!(!jump_links(&w).is_empty(), "over the sandbags");
    let object_ref = {
        let g = &w.file().parts;
        g.objects.get(g.parts.get(0).expect("part").object as usize).expect("object").object_ref
    };
    assert!(!w.apply(&NavEvent::PartState { object: object_ref, part: 0, state: 1 }).tiles.is_empty());
    let builder = Rebuilder::new(&w.classes().to_vec());
    assert_eq!(w.rebuild(RebuildBudget::default(), &builder).pending, 0);
    assert!(jump_links(&w).is_empty(), "the rubble is above the jump: {:?}", jump_links(&w));
    let isl = |p: [f32; 3]| w.nearest_in(FOOT, p, [1.0, 1.0, 1.0]).ok().and_then(|n| w.island(n.poly));
    assert_ne!(isl([20.0, 20.0, 0.0]), isl([5.0, 5.0, 0.0]));
    let states = w.part_states().to_vec();
    let (fresh, _) = bake_states(&sb, BakeOptions::default(), &states).expect("fresh");
    let d = compare_world(&w, &NavView::open(&fresh).expect("view"));
    assert!(d.polygons_identical(), "{d:?}");
}

/// An 80 x 80 m field with 11 x 11 pens (4 m inside, 0.9 m walls 0.6 m thick) 6.9 m apart, so their walls cross the
/// 25.6 m tiles at every offset; every other pen holds a 0.6 m crate 0.5 m high (a speck no mesh keeps).
fn pens() -> Scene {
    let mut b = SceneBuilder::new("pens");
    b.add_heightfield([0.0, 0.0], 81, 81, 1.0, |_, _| 0.0);
    let (t, h) = (0.6f32, 0.9f32);
    for i in 0..11 {
        for j in 0..11 {
            let (x0, y0) = (3.0 + 6.9 * i as f32, 3.0 + 6.9 * j as f32);
            let (x1, y1) = (x0 + 4.0 + 2.0 * t, y0 + 4.0 + 2.0 * t);
            b.add_box([x0, y0, 0.0], [x1, y0 + t, h], PieceKind::Static);
            b.add_box([x0, y1 - t, 0.0], [x1, y1, h], PieceKind::Static);
            b.add_box([x0, y0 + t, 0.0], [x0 + t, y1 - t, h], PieceKind::Static);
            b.add_box([x1 - t, y0 + t, 0.0], [x1, y1 - t, h], PieceKind::Static);
            if (i + j) % 2 == 0 {
                let (cx, cy) = (x0 + t + 0.4, y0 + t + 0.4);
                b.add_box([cx, cy, 0.0], [cx + 0.6, cy + 0.6, 0.5], PieceKind::Static);
            }
        }
    }
    with_jump(b, 950)
}

#[test]
fn every_jump_link_ends_on_the_mesh_across_tile_edges() {
    // review BP3 NIT4: a landing past a tile's edge on a floor the far tile drops (its outermost ring, a speck under
    // the smallest region) leaves a link with an end on no polygon
    let nav = bake(&pens().to_bytes(), BakeOptions::default()).expect("bake").0;
    let w = World::load(&nav).expect("world");
    let report: Vec<_> = w.link_report(FOOT).into_iter().filter(|(l, _, _)| l.kind == LinkKind::JumpUp as u8).collect();
    let dead: Vec<_> = report.iter().filter(|(_, _, isl)| isl[0].is_none() || isl[1].is_none()).collect();
    eprintln!("cw-jumps {{\"links\":{},\"dead\":{}}}", report.len(), dead.len());
    assert!(report.len() >= 121, "a pen without a jump link: {}", report.len());
    assert!(
        dead.is_empty(),
        "{} of {} jump links end off the mesh: {:?}",
        dead.len(),
        report.len(),
        &dead[..dead.len().min(5)]
    );
}
