//! Round BOT-PERF-2: what cuts a baked level's objectives off (off unless `CW_PROBE_NAV` names a `.cwnav`, its
//! `.cwscene` beside it). For each objective seed whose walkable point lies on a foot island smaller than the
//! largest: the island's polygon count and plan bounds, the largest island's nearest point (plan distance, height
//! step), and the scene pieces whose triangles come within 3 m of the seed in plan (kind, part, state, height
//! range). One `cw-islet {...}` line per objective.

use std::path::PathBuf;

use causeway_format::scene::{SceneView, SeedKind};
use causeway_format::{AgentClass, Domain};
use causeway_runtime::{AgentClassId, World};

#[test]
fn probe_objective_islets() {
    let Some(path) = std::env::var_os("CW_PROBE_NAV").map(PathBuf::from) else {
        eprintln!("cw-islet: CW_PROBE_NAV not set; skipped");
        return;
    };
    let bytes: &'static [u8] = Box::leak(std::fs::read(&path).expect("the .cwnav").into_boxed_slice());
    let w = World::load(bytes).expect("world");
    let classes: Vec<AgentClass> = w.classes().iter().collect();
    let foot = classes
        .iter()
        .filter(|c| Domain::from_u8(c.domain) == Some(Domain::Foot))
        .map(|c| AgentClassId(c.id))
        .min()
        .expect("foot");
    let fc = w.class(foot).expect("class");
    println!(
        "cw-islet-class {{\"radius_mm\":{},\"height_mm\":{},\"step_mm\":{},\"cell_mm\":{},\"cell_h_mm\":{}}}",
        fc.radius_mm, fc.height_mm, fc.step_mm, fc.cell_mm, fc.cell_h_mm
    );
    let largest = w.largest_island(foot).expect("islands");
    // round BOT-PERF-2: the foot class's links as resolved, by kind: (both ends on the mesh, one or both off it)
    let report = w.link_report(foot);
    let mut kinds: std::collections::BTreeMap<u8, (u32, u32)> = std::collections::BTreeMap::new();
    for (rec, ends, isl) in &report {
        let e = kinds.entry(rec.kind).or_default();
        if isl[0].is_some() && isl[1].is_some() {
            e.0 += 1;
        } else {
            e.1 += 1;
            // each dead end's nearest mesh point within 3 m: plan distance, height step
            let near: Vec<Option<(f32, f32)>> = (0..2)
                .map(|k| {
                    w.nearest_in(foot, ends[k], [3.0, 3.0, 3.0]).ok().map(|m| {
                        let d = ((m.pos[0] - ends[k][0]).powi(2) + (m.pos[1] - ends[k][1]).powi(2)).sqrt();
                        ((d * 100.0).round() / 100.0, ((m.pos[2] - ends[k][2]) * 100.0).round() / 100.0)
                    })
                })
                .collect();
            println!(
                "cw-link-dead {{\"kind\":{},\"ends\":{ends:?},\"islands\":{isl:?},\"radius\":{},\"nearest\":{near:?}}}",
                rec.kind, rec.radius
            );
        }
    }
    println!("cw-link-kinds {kinds:?}");
    let scene_bytes = std::fs::read(path.with_extension("cwscene")).expect("scene");
    let scene = SceneView::open(&scene_bytes).expect("scene");
    // round NM-AAA-5: the level loads with a foot mesh and has objectives to look at
    assert!(!w.polys(foot).is_empty(), "no foot polygons");
    assert!(w.island_size(foot, largest) > 0, "the largest island is empty");
    let objectives = (0..scene.seeds.len())
        .filter(|&i| scene.seeds.get(i).is_some_and(|s| s.kind == SeedKind::Objective as u8))
        .count();
    assert!(objectives > 0, "the scene has no objective seed");
    for i in 0..scene.seeds.len() {
        let s = scene.seeds.get(i).expect("seed");
        if s.kind != SeedKind::Objective as u8 {
            continue;
        }
        let Ok(n) = w.nearest_in(foot, s.pos, [4.0, 4.0, 2.0]) else { continue };
        let Some(isl) = w.island(n.poly) else { continue };
        if isl == largest {
            continue;
        }
        let polys: Vec<_> = w.polys(foot).into_iter().filter(|&p| w.island(p) == Some(isl)).collect();
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for &p in &polys {
            if let Some(c) = w.poly_center(p) {
                for k in 0..3 {
                    lo[k] = lo[k].min(c[k]);
                    hi[k] = hi[k].max(c[k]);
                }
            }
        }
        let main = w.nearest_on_island(foot, n.pos, [12.0, 12.0, 8.0], largest, 1.0).ok();
        let step = main.map(|m| {
            let d = ((m.pos[0] - n.pos[0]).powi(2) + (m.pos[1] - n.pos[1]).powi(2)).sqrt();
            (d, m.pos[2] - n.pos[2], m.pos)
        });
        let mut near: Vec<String> = Vec::new();
        for pi in 0..scene.pieces.len() {
            let pc = scene.pieces.get(pi).expect("piece");
            let (mut zl, mut zh, mut hit) = (f32::MAX, f32::MIN, false);
            for t in pc.tri_first..pc.tri_first + pc.tri_count {
                let Some(tri) = scene.tris.get(t as usize) else { continue };
                for v in tri {
                    let Some(p) = scene.verts.get(v as usize) else { continue };
                    if (p[0] - s.pos[0]).abs() <= 3.0 && (p[1] - s.pos[1]).abs() <= 3.0 {
                        hit = true;
                        zl = zl.min(p[2]);
                        zh = zh.max(p[2]);
                    }
                }
            }
            if hit {
                near.push(format!(
                    "[{pi},{},{},{},{:.1},{:.1},{}]",
                    pc.kind,
                    if pc.part == u32::MAX { -1 } else { pc.part as i64 },
                    pc.state,
                    zl,
                    zh,
                    pc.tri_count
                ));
            }
        }
        // a 24 x 24 m map around the seed at 0.5 m: M main island, o the objective's islet, other islands by a
        // digit, '.' nothing walkable within 1 m in height of the islet's floor or the main's (seed row on top);
        // upper case X where a NoNav / static piece's triangle vertex lies (in plan) and nothing walkable
        let mut solid = std::collections::BTreeSet::new();
        for pi in 0..scene.pieces.len() {
            let pc = scene.pieces.get(pi).expect("piece");
            for t in pc.tri_first..pc.tri_first + pc.tri_count {
                let Some(tri) = scene.tris.get(t as usize) else { continue };
                for v in tri {
                    let Some(q) = scene.verts.get(v as usize) else { continue };
                    if (q[0] - s.pos[0]).abs() <= 12.0
                        && (q[1] - s.pos[1]).abs() <= 12.0
                        && (q[2] - n.pos[2]).abs() < 3.0
                    {
                        solid
                            .insert((((q[0] - s.pos[0] + 12.0) * 2.0) as i32, ((q[1] - s.pos[1] + 12.0) * 2.0) as i32));
                    }
                }
            }
        }
        let mut grid = vec![vec![None; 48]; 48];
        for row in (0..48).rev() {
            let mut line = String::new();
            for col in 0..48 {
                let x = s.pos[0] - 12.0 + col as f32 * 0.5 + 0.25;
                let y = s.pos[1] - 12.0 + row as f32 * 0.5 + 0.25;
                let hit = w.nearest_in(foot, [x, y, n.pos[2]], [0.25, 0.25, 2.5]).ok().and_then(|m| {
                    let d = ((m.pos[0] - x).powi(2) + (m.pos[1] - y).powi(2)).sqrt();
                    if d < 0.3 { w.island(m.poly).map(|i| (i, m.pos[2])) } else { None }
                });
                grid[row as usize][col as usize] = hit;
                let c = match hit {
                    Some((i, _)) if i == isl => 'o',
                    Some((i, _)) if i == largest => 'M',
                    Some((i, _)) => char::from_digit(i % 10, 10).unwrap_or('?'),
                    None if solid.contains(&(col, row)) => 'X',
                    None => '.',
                };
                line.push(c);
            }
            println!("cw-islet-map {i} {line}");
        }
        // where the islet meets the main island cell to cell: the two floors' heights
        let mut seams = Vec::new();
        for row in 0..48 {
            for col in 0..48 {
                for (dr, dc) in [(0i32, 1i32), (1, 0), (0, -1), (-1, 0)] {
                    let (r2, c2) = (row as i32 + dr, col as i32 + dc);
                    if !(0..48).contains(&r2) || !(0..48).contains(&c2) {
                        continue;
                    }
                    if let (Some((a, za)), Some((b, zb))) = (grid[row][col], grid[r2 as usize][c2 as usize])
                        && a == isl
                        && b == largest
                        && seams.len() < 8
                    {
                        seams.push(format!("[{row},{col},{za:.2},{zb:.2}]"));
                    }
                }
            }
        }
        println!("cw-islet-seams {i} [{}]", seams.join(","));
        let mut links: Vec<String> = Vec::new();
        for l in scene.links.iter() {
            let d = |q: [f32; 3]| ((q[0] - s.pos[0]).powi(2) + (q[1] - s.pos[1]).powi(2)).sqrt();
            if d(l.a).min(d(l.b)) <= 15.0 {
                links.push(format!("[{},{:?},{:?},{}]", l.kind, l.a, l.b, l.width));
            }
        }
        println!("cw-islet-links {{\"seed\":{i},\"total\":{},\"near\":[{}]}}", scene.links.len(), links.join(","));
        println!(
            "cw-islet {{\"seed\":{i},\"pos\":{:?},\"snap\":{:?},\"island\":{isl},\"polys\":{},\"bounds\":[{lo:?},{hi:?}],\"main_step\":{step:?},\"pieces\":[{}]}}",
            s.pos,
            n.pos,
            polys.len(),
            near.join(",")
        );
    }
}
