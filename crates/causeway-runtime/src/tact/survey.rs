//! Mesh surveys the tactical bake runs on the finished world (round CW11): observer samples on a tile's
//! polygons and the escape directions around a place. They live here because they read the run time's loaded
//! meshes; the baker calls them on the world it loads from its own output.

use crate::cost::AreaCosts;
use crate::geom::{P3, inside_xy};
use crate::query::{Candidate, NodePool, PolySearch, Tiles, candidates};
use crate::{AgentClassId, QueryError, World};

/// An observer sample on the mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Position on the polygon's surface.
    pub pos: P3,
    /// 1 grid sample, 2 polygon centroid.
    pub kind: u8,
    /// The polygon's posture flags.
    pub posture: u8,
    /// The part carrying the polygon (`0xFFFF` static).
    pub part: u16,
    /// Polygon id.
    pub gid: u32,
}

/// The observer samples of one tile of `class`: a `div` x `div` grid over the tile, one sample on every polygon
/// that holds a grid point (so every floor), then the centroid of each polygon without a grid point whose height
/// is more than 2 m from every grid sample within 8 m (roof tops, tower tops, platforms) and from the centroids
/// kept before it within 4 m. Grid order (rows, then columns, floors by height), then centroids by polygon.
pub fn tile_samples(w: &World<'_>, class: AgentClassId, tx: i32, ty: i32, div: u32) -> Result<Vec<Sample>, QueryError> {
    let ci = w.class_index(class)?;
    let m = &w.meshes[ci];
    let mut out: Vec<Sample> = Vec::new();
    let Some(&si) = m.by_tile.get(&(tx, ty)) else { return Ok(out) };
    let s = &m.slots[si as usize];
    let st = w.store();
    let t = st.view(s);
    let geos: Vec<_> = t.polys.iter().map(|p| m.poly_geo(&t, &p)).collect();
    let tm = m.geo.tile_m();
    let o = m.geo.world(tx, ty, 0, [0, 0, 0]);
    let div = div.max(1);
    let mut has_sample = vec![false; geos.len()];
    for j in 0..div {
        for i in 0..div {
            let x = o[0] + (i as f64 + 0.5) * tm / div as f64;
            let y = o[1] + (j as f64 + 0.5) * tm / div as f64;
            let mut here: Vec<Sample> = Vec::new();
            for (pi, g) in geos.iter().enumerate() {
                let v = g.verts();
                let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
                for q in v {
                    x0 = x0.min(q[0]);
                    y0 = y0.min(q[1]);
                    x1 = x1.max(q[0]);
                    y1 = y1.max(q[1]);
                }
                if x < x0 || x > x1 || y < y0 || y > y1 || !inside_xy(v, [x, y, 0.0], 1e-9) {
                    continue;
                }
                let Some(p) = t.polys.get(pi) else { continue };
                let z = m.poly_height(&t, pi, g, x, y);
                has_sample[pi] = true;
                if here.iter().any(|h| (h.pos[2] - z).abs() < 0.5) {
                    continue;
                }
                here.push(Sample {
                    pos: [x, y, z],
                    kind: 1,
                    posture: (p.flags & 7) as u8,
                    part: p.part,
                    gid: s.poly_base + pi as u32,
                });
            }
            here.sort_by(|a, b| a.pos[2].total_cmp(&b.pos[2]).then(a.gid.cmp(&b.gid)));
            out.extend(here);
        }
    }
    let grid = out.len();
    for (pi, g) in geos.iter().enumerate() {
        if has_sample[pi] {
            continue;
        }
        let Some(p) = t.polys.get(pi) else { continue };
        let v = g.verts();
        let n = v.len().max(1) as f64;
        let (cx, cy) = (v.iter().map(|q| q[0]).sum::<f64>() / n, v.iter().map(|q| q[1]).sum::<f64>() / n);
        let z = m.poly_height(&t, pi, g, cx, cy);
        let near = |q: &Sample, r: f64| {
            let (dx, dy) = (q.pos[0] - cx, q.pos[1] - cy);
            dx * dx + dy * dy <= r * r && (q.pos[2] - z).abs() < 2.0
        };
        if out[..grid].iter().any(|q| near(q, 8.0)) || out[grid..].iter().any(|q| near(q, 4.0)) {
            continue;
        }
        out.push(Sample {
            pos: [cx, cy, z],
            kind: 2,
            posture: (p.flags & 7) as u8,
            part: p.part,
            gid: s.poly_base + pi as u32,
        });
    }
    Ok(out)
}

/// The escape directions around `pos`: the octants (plan, counter-clockwise from +x) holding a polygon of `class`
/// reached by a Dijkstra of at most `budget` expansions under the class's default costs whose entry point lies
/// `near`-`far` metres away in plan. A bit per octant.
pub fn escape(
    w: &World<'_>,
    class: AgentClassId,
    pos: P3,
    near: f64,
    far: f64,
    budget: u64,
    pool: &mut NodePool,
) -> Result<u8, QueryError> {
    let ci = w.class_index(class)?;
    let m = &w.meshes[ci];
    let mut c: Vec<Candidate> = Vec::new();
    candidates(w, ci, pos, [1.0, 1.0, 1.5], &mut c);
    let Some(start) = c.first() else { return Ok(0) };
    let costs = AreaCosts::for_class(&m.class);
    let mut s = PolySearch::new(pool, m, ci, start.gid, start.point, None, Tiles::All, false, &costs);
    let mut b = budget;
    s.run(w, pool, &costs, &mut b);
    let (t0, t1) = (m.geo.tile_of(pos[0] - far, pos[1] - far), m.geo.tile_of(pos[0] + far, pos[1] + far));
    let mut bits = 0u8;
    for ty in t0.1..=t1.1 {
        for tx in t0.0..=t1.0 {
            let Some(&si) = m.by_tile.get(&(tx, ty)) else { continue };
            let sl = &m.slots[si as usize];
            for gid in sl.poly_base..sl.poly_base + sl.poly_count {
                if !pool.seen(gid) {
                    continue;
                }
                let q = pool.pos[gid as usize];
                let (dx, dy) = (q[0] - pos[0], q[1] - pos[1]);
                let d2 = dx * dx + dy * dy;
                if d2 < near * near || d2 > far * far {
                    continue;
                }
                bits |= 1 << octant(dx, dy);
            }
        }
    }
    Ok(bits)
}

/// The tiles of `class`'s mesh, sorted by (ty, tx).
pub fn tiles(w: &World<'_>, class: AgentClassId) -> Result<Vec<(i32, i32)>, QueryError> {
    let ci = w.class_index(class)?;
    let mut v: Vec<(i32, i32)> = w.meshes[ci].by_tile.keys().copied().collect();
    v.sort_by_key(|&(x, y)| (y, x));
    Ok(v)
}

/// The island of the polygon of `class` nearest to `pos` within (`ext`, `ext`, `dz`), if any.
pub fn island_at(w: &World<'_>, class: AgentClassId, pos: P3, ext: f64, dz: f64) -> Option<u32> {
    let ci = w.class_index(class).ok()?;
    let mut c: Vec<Candidate> = Vec::new();
    candidates(w, ci, pos, [ext, ext, dz], &mut c);
    let first = c.first()?;
    w.island(crate::PolyRef { class: ci as u16, id: first.gid })
}

/// The octant of a plan direction, 0-7 counter-clockwise from +x (no trigonometry).
pub fn octant(dx: f64, dy: f64) -> u8 {
    let (ax, ay) = (dx.abs(), dy.abs());
    let base = match (dx >= 0.0, dy >= 0.0) {
        (true, true) => 0,
        (false, true) => 2,
        (false, false) => 4,
        (true, false) => 6,
    };
    // Within the quadrant: the first half is nearer the axis the quadrant starts from.
    let second = match base {
        0 | 4 => ay > ax,
        _ => ax > ay,
    };
    base + second as u8
}

#[cfg(test)]
mod tests {
    use super::octant;

    #[test]
    fn octants() {
        assert_eq!(octant(1.0, 0.1), 0);
        assert_eq!(octant(0.1, 1.0), 1);
        assert_eq!(octant(-0.1, 1.0), 2);
        assert_eq!(octant(-1.0, 0.1), 3);
        assert_eq!(octant(-1.0, -0.1), 4);
        assert_eq!(octant(-0.1, -1.0), 5);
        assert_eq!(octant(0.1, -1.0), 6);
        assert_eq!(octant(1.0, -0.1), 7);
    }
}
