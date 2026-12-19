//! Round BOT-PERF-2 probe (off unless `CW_COL_NAV` names a `.cwnav`): the foot class's columns along a line,
//! rebuilt from the bake's tile cache: compact floors (height, area, part, links of the four directions) and the
//! span field's solids, so a jump or a gap can be read cell by cell. `CW_COL_PT` = "x,y" (causeway frame),
//! `CW_COL_DIR` = 0..3 (compact direction), `CW_COL_LEN` = cells.

use std::collections::BTreeMap;

use causeway_build::bake::class_plan;
use causeway_build::links;
use causeway_build::pipeline::field::PartStates;
use causeway_build::pipeline::{Source, build_tile_from, compact, field_of};
use causeway_format::NavView;
use causeway_format::tiles::TileKey;

#[test]
fn col_probe() {
    let Ok(path) = std::env::var("CW_COL_NAV") else { return };
    let nav = std::fs::read(&path).expect("nav");
    let v = NavView::open(&nav).expect("open");
    let w = causeway_runtime::World::load(&nav).expect("world");
    let classes = w.classes().to_vec();
    let pt: Vec<f64> = std::env::var("CW_COL_PT").expect("pt").split(',').map(|s| s.trim().parse().unwrap()).collect();
    let dir: usize = std::env::var("CW_COL_DIR").map(|s| s.parse().unwrap()).unwrap_or(0);
    let len: i32 = std::env::var("CW_COL_LEN").map(|s| s.parse().unwrap()).unwrap_or(20);
    let (c, p, _) = class_plan(&classes).into_iter().find(|(c, p, l)| p.foot && c.id == l.id).expect("foot");
    let cell = |v: f64, o: i32| ((v * 1000.0 - o as f64) / p.cell_mm as f64).floor() as i32;
    let (gx, gy) = (cell(pt[0], p.origin_mm[0]), cell(pt[1], p.origin_mm[1]));
    let (tx, ty) = (gx.div_euclid(p.tile), gy.div_euclid(p.tile));
    let ct = v.cache_tile(TileKey { layer: p.layer, tx, ty }).expect("cache").expect("decode");
    let map: BTreeMap<(i32, i32), _> = [((tx, ty), &ct)].into_iter().collect();
    let f = field_of(&p, Source::Own(&map), tx, ty, PartStates(&[])).expect("field");
    let ch = compact::build(&p, &f);
    let b = build_tile_from(&p, &f, ch.clone());
    let reg = causeway_build::pipeline::region::build(&p, &b.compact);
    let cont = causeway_build::pipeline::contour::build(
        &b.compact,
        &reg,
        causeway_build::pipeline::params::MAX_ERROR_TENTHS,
        p.max_edge,
    );
    println!("cw-col contours {} regions {}", cont.len(), reg.iter().max().unwrap_or(&0));
    let ch_m = p.cell_h_mm as f64 / 1000.0;
    let z0 = p.origin_mm[2] as f64 / 1000.0 + ch.origin_z as f64 * ch_m;
    println!(
        "cw-col tile ({tx},{ty}) n={} border={} class r={} jump={} climb={} crouch={} stand={} min_region={} z0={z0:.2}",
        ch.n, ch.border, c.radius_mm, c.jump_mm, p.climb, p.crouch, p.stand, p.min_region
    );
    // Plan view (`CW_COL_MAP` = "zlo,zhi,half"): per cell around the point, the floor in [zlo, zhi]:
    // '.' kept stand, 'c' kept crouch, 'p' kept prone, 'e' eroded, 'r' cut out (ledge/steep), '#' solid there,
    // ' ' nothing. The point is '@'; rows print from high y to low y.
    if let Ok(m) = std::env::var("CW_COL_MAP") {
        let m: Vec<f64> = m.split(',').map(|s| s.trim().parse().unwrap()).collect();
        let (zlo, zhi, half) = (m[0], m[1], m[2] as i32);
        let (bx, by) = (gx - tx * p.tile + ch.border, gy - ty * p.tile + ch.border);
        for y in (by - half..=by + half).rev() {
            let mut row = String::new();
            for x in bx - half..=bx + half {
                if x < 0 || y < 0 || x >= ch.n || y >= ch.n {
                    row.push('?');
                    continue;
                }
                let mut ch_ = ' ';
                for i in ch.col(x, y) {
                    let z = z0 + ch.spans[i].y as f64 * ch_m;
                    if z < zlo || z > zhi {
                        continue;
                    }
                    let (s, e) = (ch.spans[i], b.compact.spans[i]);
                    ch_ = if s.area == 0 {
                        'r'
                    } else if e.area == 0 {
                        'e'
                    } else if e.flags & 1 != 0 {
                        '.'
                    } else if e.flags & 2 != 0 {
                        'c'
                    } else {
                        'p'
                    };
                }
                if ch_ == ' ' {
                    let solid = f.column((y * f.n + x) as usize).iter().any(|s| {
                        let (a, b2) = (z0 + s.smin as f64 * ch_m, z0 + s.smax as f64 * ch_m);
                        b2 > zlo && a < zhi
                    });
                    if solid {
                        ch_ = '#';
                    }
                }
                if x == bx && y == by {
                    ch_ = '@';
                }
                row.push(ch_);
            }
            println!("cw-map y{:>4} {row}", y - ch.border + ty * p.tile);
        }
        return;
    }
    let (dx, dy) = (compact::DX[dir], compact::DY[dir]);
    let (bx, by) = (gx - tx * p.tile + ch.border, gy - ty * p.tile + ch.border);
    let mut line_regs = std::collections::BTreeSet::new();
    for k in 0..len {
        let (x, y) = (bx + dx * k, by + dy * k);
        if x < 0 || y < 0 || x >= ch.n || y >= ch.n {
            break;
        }
        let fl: Vec<String> = ch
            .col(x, y)
            .map(|i| {
                let s = ch.spans[i];
                let e = b.compact.spans[i];
                line_regs.insert(reg[i]);
                format!("{:.2}/a{}/e{}/p{}/r{}", z0 + s.y as f64 * ch_m, s.area, e.area, s.part, reg[i])
            })
            .collect();
        let so: Vec<String> = f
            .column((y * f.n + x) as usize)
            .iter()
            .map(|s| format!("[{:.2},{:.2} a{}]", z0 + s.smin as f64 * ch_m, z0 + s.smax as f64 * ch_m, s.area))
            .collect();
        println!("cw-col k={k} ({x},{y}) floors {fl:?} solids {}", so.join(""));
    }
    for c in cont.iter().filter(|c| line_regs.contains(&c.reg)) {
        println!("cw-col contour reg {} part {} verts {:?}", c.reg, c.key >> 16, c.verts);
    }
    println!("cw-col line regions {line_regs:?}");
    // polygons whose plan bounds hold any probed cell (verts are tile-local cells: x, y, height)
    let cells: Vec<(i32, i32)> = (0..len).map(|k| (bx + dx * k - ch.border, by + dy * k - ch.border)).collect();
    for (pi, q) in b.tile.polys.iter().enumerate() {
        let vs: Vec<[u16; 3]> = (0..q.vert_count as usize).map(|e| b.tile.verts[q.verts[e] as usize]).collect();
        let (x0, x1) = (vs.iter().map(|v| v[0] as i32).min().unwrap(), vs.iter().map(|v| v[0] as i32).max().unwrap());
        let (y0, y1) = (vs.iter().map(|v| v[1] as i32).min().unwrap(), vs.iter().map(|v| v[1] as i32).max().unwrap());
        if cells.iter().any(|&(x, y)| x >= x0 && x <= x1 && y >= y0 && y <= y1) {
            println!("cw-col poly {pi} part {} verts {vs:?} neis {:?}", q.part, &q.neis[..q.vert_count as usize]);
        }
    }
    let jl = links::jumps(&p, (950, c.radius_mm, c.step_mm), &b.compact, &f);
    println!("cw-col jumps(950) in tile: {}", jl.len());
    for l in jl {
        println!("cw-col jump {:?} -> {:?}", l.a, l.b);
    }
}

/// Round CW-V1-NAV probe (off unless `CW_SCENE` names a `.cwscene`): the scene's pieces with a triangle near a point,
/// `CW_SCENE_PT` = "x,y,z,r,dz" (causeway frame, metres; a triangle counts when its centroid is within `r` in plan
/// and `dz` in height): kind, body, material, part / state, triangles near, and their height and plan extent.
#[test]
fn scene_near() {
    let Ok(path) = std::env::var("CW_SCENE") else { return };
    let bytes = std::fs::read(&path).expect("scene");
    let s = causeway_format::SceneView::open(&bytes).expect("open");
    let q: Vec<f32> = std::env::var("CW_SCENE_PT").expect("pt").split(',').map(|s| s.trim().parse().unwrap()).collect();
    let verts: Vec<[f32; 3]> = s.verts.iter().collect();
    for (i, p) in s.pieces.iter().enumerate() {
        let (mut n, mut lo, mut hi) = (0u32, [f32::MAX; 3], [f32::MIN; 3]);
        for t in p.tri_first..p.tri_first + p.tri_count {
            let Some(t) = s.tris.get(t as usize) else { continue };
            let v = [verts[t[0] as usize], verts[t[1] as usize], verts[t[2] as usize]];
            let c = [0, 1, 2].map(|k| (v[0][k] + v[1][k] + v[2][k]) / 3.0);
            if ((c[0] - q[0]).powi(2) + (c[1] - q[1]).powi(2)).sqrt() > q[3] || (c[2] - q[2]).abs() > q[4] {
                continue;
            }
            n += 1;
            for w in v {
                for k in 0..3 {
                    lo[k] = lo[k].min(w[k]);
                    hi[k] = hi[k].max(w[k]);
                }
            }
        }
        if n > 0 {
            println!(
                "cw-scene piece {i} kind {} body {} material {} part {} state {} tris {}/{} x {:.1}..{:.1} y {:.1}..{:.1} z {:.1}..{:.1}",
                p.kind,
                p.body,
                p.material,
                p.part as i64,
                p.state,
                n,
                p.tri_count,
                lo[0],
                hi[0],
                lo[1],
                hi[1],
                lo[2],
                hi[2]
            );
        }
    }
}
