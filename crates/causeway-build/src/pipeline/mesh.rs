//! Polygons (docs/explanation/techniques.md 3.2 step 5): each contour ear-clipped (shortest diagonal first, Recast's
//! rule), the triangles merged greedily into convex polygons of up to six vertices (longest shared edge first),
//! vertices shared across the tile (same x, y and a height within two cell heights), neighbours across shared edges,
//! and portals on the tile's edges. Coordinates are tile-local cells (the border removed); polygons are
//! counter-clockwise seen from above.

use std::collections::BTreeMap;

use causeway_format::nav::{MAX_POLY_VERTS, NEI_NONE, NEI_PORTAL};

use super::contour::{Contour, cross, intersect};

/// A polygon under construction.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MeshPoly {
    /// Vertex indices, counter-clockwise.
    pub verts: Vec<u16>,
    /// Per edge: [`NEI_NONE`], 1 + polygon, or [`NEI_PORTAL`] | side.
    pub neis: Vec<u16>,
    /// Region id it came from.
    pub reg: u16,
    /// Region key (area | posture << 8 | part << 16).
    pub key: u32,
}

/// The polygon mesh of one tile.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PolyMesh {
    /// Vertices: tile-local x, y (cells), z (cell heights above the tile's `origin_z`).
    pub verts: Vec<[u16; 3]>,
    /// Polygons.
    pub polys: Vec<MeshPoly>,
    /// Contours whose triangulation failed (kept partially).
    pub bad_triangulations: u32,
}

fn diagonal_ok(v: &[[i32; 2]], idx: &[usize], i: usize, j: usize, loose: bool) -> bool {
    let n = idx.len();
    let (pi, pj) = (v[idx[i]], v[idx[j]]);
    // In cone at i.
    let pin1 = v[idx[(i + n - 1) % n]];
    let pi1 = v[idx[(i + 1) % n]];
    let cone = if cross(pin1, pi, pi1) >= 0 {
        if loose {
            cross(pi, pj, pin1) >= 0 && cross(pj, pi, pi1) >= 0
        } else {
            cross(pi, pj, pin1) > 0 && cross(pj, pi, pi1) > 0
        }
    } else {
        !(cross(pi, pj, pi1) >= 0 && cross(pj, pi, pin1) >= 0)
    };
    if !cone {
        return false;
    }
    for k in 0..n {
        let k1 = (k + 1) % n;
        if k == i || k1 == i || k == j || k1 == j {
            continue;
        }
        let (p0, p1) = (v[idx[k]], v[idx[k1]]);
        if pi == p0 || pj == p0 || pi == p1 || pj == p1 {
            continue;
        }
        if intersect(pi, pj, p0, p1) {
            return false;
        }
    }
    true
}

/// Ear-clip a counter-clockwise polygon; returns the triangles (indices into `v`) and whether it completed.
fn triangulate(v: &[[i32; 2]]) -> (Vec<[usize; 3]>, bool) {
    let mut idx: Vec<usize> = (0..v.len()).collect();
    let mut tris = Vec::new();
    let mut ear: Vec<bool> = (0..idx.len()).map(|i| diagonal_ok(v, &idx, i, (i + 2) % idx.len(), false)).collect();
    // ear[i] marks the vertex after i (Recast's convention: diagonal i -> i + 2 cuts off i + 1).
    while idx.len() > 3 {
        let n = idx.len();
        let mut best: Option<(i64, usize)> = None;
        for i in 0..n {
            if ear[i] {
                let (p0, p2) = (v[idx[i]], v[idx[(i + 2) % n]]);
                let (dx, dy) = ((p2[0] - p0[0]) as i64, (p2[1] - p0[1]) as i64);
                let len = dx * dx + dy * dy;
                if best.is_none_or(|(l, _)| len < l) {
                    best = Some((len, i));
                }
            }
        }
        if best.is_none() {
            for i in 0..n {
                if diagonal_ok(v, &idx, i, (i + 2) % n, true) {
                    let (p0, p2) = (v[idx[i]], v[idx[(i + 2) % n]]);
                    let (dx, dy) = ((p2[0] - p0[0]) as i64, (p2[1] - p0[1]) as i64);
                    let len = dx * dx + dy * dy;
                    if best.is_none_or(|(l, _)| len < l) {
                        best = Some((len, i));
                    }
                }
            }
        }
        let Some((_, i)) = best else { return (tris, false) };
        let i1 = (i + 1) % n;
        let i2 = (i + 2) % n;
        tris.push([idx[i], idx[i1], idx[i2]]);
        idx.remove(i1);
        ear.remove(i1);
        let n = idx.len();
        // The removed vertex's predecessor is i (or i - 1 if i1 wrapped to 0).
        let a = if i1 == 0 { n - 1 } else { i % n };
        let pa = (a + n - 1) % n;
        ear[pa] = diagonal_ok(v, &idx, pa, (pa + 2) % n, false);
        ear[a] = diagonal_ok(v, &idx, a, (a + 2) % n, false);
    }
    if idx.len() == 3 {
        tris.push([idx[0], idx[1], idx[2]]);
    }
    (tris, true)
}

fn merge_value(v: &[[u16; 3]], a: &[u16], b: &[u16]) -> Option<(i64, usize, usize)> {
    let (na, nb) = (a.len(), b.len());
    if na + nb - 2 > MAX_POLY_VERTS {
        return None;
    }
    let mut found = None;
    for i in 0..na {
        let (va0, va1) = (a[i], a[(i + 1) % na]);
        for j in 0..nb {
            if va0 == b[(j + 1) % nb] && va1 == b[j] {
                found = Some((i, j));
            }
        }
    }
    let (ea, eb) = found?;
    let p = |k: u16| [v[k as usize][0] as i32, v[k as usize][1] as i32];
    if cross(p(a[(ea + na - 1) % na]), p(a[ea]), p(b[(eb + 2) % nb])) <= 0 {
        return None;
    }
    if cross(p(b[(eb + nb - 1) % nb]), p(b[eb]), p(a[(ea + 2) % na])) <= 0 {
        return None;
    }
    let (x0, x1) = (p(a[ea]), p(a[(ea + 1) % na]));
    let (dx, dy) = ((x1[0] - x0[0]) as i64, (x1[1] - x0[1]) as i64);
    Some((dx * dx + dy * dy, ea, eb))
}

/// Build the tile's polygons from its contours. `border` is subtracted from contour coordinates; `tile` is the
/// tile size in cells (portal edges lie on x or y = 0 or `tile`).
pub fn build(contours: &[Contour], border: i32, tile: i32) -> PolyMesh {
    let mut m = PolyMesh::default();
    let mut lookup: BTreeMap<(u16, u16), Vec<(u16, u16)>> = BTreeMap::new();
    let mut add_vert = |verts: &mut Vec<[u16; 3]>, x: i32, y: i32, z: i32| -> u16 {
        let (x, y) = ((x - border).clamp(0, 0xFFFF) as u16, (y - border).clamp(0, 0xFFFF) as u16);
        let z = z.clamp(0, 0xFFFF) as u16;
        let list = lookup.entry((x, y)).or_default();
        if let Some(&(_, i)) = list.iter().find(|(vz, _)| (*vz as i32 - z as i32).abs() <= 2) {
            return i;
        }
        let i = verts.len() as u16;
        verts.push([x, y, z]);
        list.push((z, i));
        i
    };
    for c in contours {
        let pts: Vec<[i32; 2]> = c.verts.iter().map(|v| [v[0], v[1]]).collect();
        let (tris, ok) = triangulate(&pts);
        if !ok {
            m.bad_triangulations += 1;
        }
        let ids: Vec<u16> = c.verts.iter().map(|v| add_vert(&mut m.verts, v[0], v[1], v[2])).collect();
        let mut polys: Vec<Vec<u16>> = Vec::new();
        for t in tris {
            let p = [ids[t[0]], ids[t[1]], ids[t[2]]];
            if p[0] == p[1] || p[1] == p[2] || p[0] == p[2] {
                continue;
            }
            let q = |k: u16| [m.verts[k as usize][0] as i32, m.verts[k as usize][1] as i32];
            if cross(q(p[0]), q(p[1]), q(p[2])) <= 0 {
                continue;
            }
            polys.push(p.to_vec());
        }
        loop {
            let mut best: Option<(i64, usize, usize, usize, usize)> = None;
            for a in 0..polys.len() {
                for b in a + 1..polys.len() {
                    if let Some((val, ea, eb)) = merge_value(&m.verts, &polys[a], &polys[b])
                        && best.is_none_or(|bst| val > bst.0)
                    {
                        best = Some((val, a, b, ea, eb));
                    }
                }
            }
            let Some((_, a, b, ea, eb)) = best else { break };
            let (pa, pb) = (polys[a].clone(), polys[b].clone());
            let (na, nb) = (pa.len(), pb.len());
            let mut merged = Vec::with_capacity(na + nb - 2);
            for k in 0..na - 1 {
                merged.push(pa[(ea + 1 + k) % na]);
            }
            for k in 0..nb - 1 {
                merged.push(pb[(eb + 1 + k) % nb]);
            }
            polys[a] = merged;
            polys.swap_remove(b);
        }
        for p in polys {
            let n = p.len();
            m.polys.push(MeshPoly { verts: p, neis: vec![NEI_NONE; n], reg: c.reg, key: c.key });
        }
    }
    // Neighbours across shared edges.
    let mut edges: BTreeMap<(u16, u16), (usize, usize)> = BTreeMap::new();
    for (pi, p) in m.polys.iter().enumerate() {
        let n = p.verts.len();
        for e in 0..n {
            let (a, b) = (p.verts[e], p.verts[(e + 1) % n]);
            if a < b {
                edges.entry((a, b)).or_insert((pi, e));
            }
        }
    }
    let mut links: Vec<(usize, usize, usize, usize)> = Vec::new();
    for (pi, p) in m.polys.iter().enumerate() {
        let n = p.verts.len();
        for e in 0..n {
            let (a, b) = (p.verts[e], p.verts[(e + 1) % n]);
            if a > b
                && let Some(&(qi, qe)) = edges.get(&(b, a))
                && qi != pi
            {
                links.push((pi, e, qi, qe));
            }
        }
    }
    for (pi, e, qi, qe) in links {
        if m.polys[pi].neis[e] == NEI_NONE && m.polys[qi].neis[qe] == NEI_NONE {
            m.polys[pi].neis[e] = qi as u16 + 1;
            m.polys[qi].neis[qe] = pi as u16 + 1;
        }
    }
    // Portals on the tile's edges.
    let t = tile.clamp(0, 0xFFFF) as u16;
    for p in m.polys.iter_mut() {
        let n = p.verts.len();
        for e in 0..n {
            if p.neis[e] != NEI_NONE {
                continue;
            }
            let (va, vb) = (m.verts[p.verts[e] as usize], m.verts[p.verts[(e + 1) % n] as usize]);
            let side = if va[0] == 0 && vb[0] == 0 {
                Some(0)
            } else if va[1] == t && vb[1] == t {
                Some(1)
            } else if va[0] == t && vb[0] == t {
                Some(2)
            } else if va[1] == 0 && vb[1] == 0 {
                Some(3)
            } else {
                None
            };
            if let Some(s) = side {
                p.neis[e] = NEI_PORTAL | s;
            }
        }
    }
    m
}
