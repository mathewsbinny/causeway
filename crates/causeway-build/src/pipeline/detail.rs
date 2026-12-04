//! Detail meshes and BV trees (docs/03-techniques.md 3.2 steps 5-6).
//!
//! Detail: per polygon, a fan over its vertices, refined by inserting heightfield samples (every
//! [`DETAIL_STEP`](super::params::DETAIL_STEP) cells, at least two cells inside the polygon) whose floor is more than
//! one cell height off the current triangles, worst first, each splitting the triangle that holds it. Edges are not
//! sampled, so neighbouring polygons agree on their shared edges. Integer arithmetic throughout.
//!
//! BV tree: Detour's layout, median split on the longest axis, leaves are polygons, an internal node's index is
//! minus its escape offset (the subtree's node count).

use causeway_format::nav::{BvNode, DETAIL_EDGE_BOUNDARY, DetailMesh, DetailTri};

use super::compact::Compact;
use super::mesh::PolyMesh;
use super::params::{DETAIL_MAX_ERROR, DETAIL_STEP};

/// Most samples added per polygon (keeps detail indices below 256 with the polygon's own vertices).
pub const MAX_DETAIL_VERTS: usize = 48;

fn cross(a: [i64; 2], b: [i64; 2], c: [i64; 2]) -> i64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
}

/// The detail of every polygon: meshes, vertices (tile-local cells), triangles.
pub fn build(m: &PolyMesh, ch: &Compact, reg: &[u16]) -> (Vec<DetailMesh>, Vec<[u16; 3]>, Vec<DetailTri>) {
    let mut meshes = Vec::with_capacity(m.polys.len());
    let mut dverts: Vec<[u16; 3]> = Vec::new();
    let mut dtris: Vec<DetailTri> = Vec::new();
    let b = ch.border;
    for p in &m.polys {
        let nv = p.verts.len();
        let pv: Vec<[i64; 3]> =
            p.verts.iter().map(|&i| m.verts[i as usize]).map(|v| [v[0] as i64, v[1] as i64, v[2] as i64]).collect();
        // All points: polygon vertices first, then added samples.
        let mut pts: Vec<[i64; 3]> = pv.clone();
        let mut tris: Vec<[usize; 3]> = (1..nv - 1).map(|k| [0, k, k + 1]).collect();
        // Candidate samples.
        let (minx, maxx) = (pv.iter().map(|v| v[0]).min().unwrap_or(0), pv.iter().map(|v| v[0]).max().unwrap_or(0));
        let (miny, maxy) = (pv.iter().map(|v| v[1]).min().unwrap_or(0), pv.iter().map(|v| v[1]).max().unwrap_or(0));
        let step = DETAIL_STEP as i64;
        let margin = 2i64;
        let mut cand: Vec<[i64; 3]> = Vec::new();
        let mut y = (miny + step - 1).div_euclid(step) * step;
        while y <= maxy {
            let mut x = (minx + step - 1).div_euclid(step) * step;
            while x <= maxx {
                let inside = (0..nv).all(|e| {
                    let (a, c) = (pv[e], pv[(e + 1) % nv]);
                    let cr = cross([a[0], a[1]], [c[0], c[1]], [x, y]);
                    let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
                    cr > 0 && cr * cr >= margin * margin * (dx * dx + dy * dy)
                });
                if inside {
                    let (cx, cy) = (x as i32 + b, y as i32 + b);
                    if cx >= 0 && cy >= 0 && cx < ch.n && cy < ch.n {
                        let hit = ch.col(cx, cy).find(|&i| reg[i] == p.reg);
                        if let Some(i) = hit {
                            cand.push([x, y, ch.spans[i].y as i64]);
                        }
                    }
                }
                x += step;
            }
            y += step;
        }
        // Insert the worst sample while it is off by more than the error.
        let mut used = vec![false; cand.len()];
        while pts.len() - nv < MAX_DETAIL_VERTS {
            // (error numerator, denominator, candidate, triangle)
            let mut best: Option<(i64, i64, usize, usize)> = None;
            for (ci, c) in cand.iter().enumerate() {
                if used[ci] {
                    continue;
                }
                let q = [c[0], c[1]];
                for (ti, t) in tris.iter().enumerate() {
                    let (a, bb, cc) = (pts[t[0]], pts[t[1]], pts[t[2]]);
                    let d = cross([a[0], a[1]], [bb[0], bb[1]], [cc[0], cc[1]]);
                    if d <= 0 {
                        continue;
                    }
                    let wa = cross([bb[0], bb[1]], [cc[0], cc[1]], q);
                    let wb = cross([cc[0], cc[1]], [a[0], a[1]], q);
                    let wc = cross([a[0], a[1]], [bb[0], bb[1]], q);
                    if wa <= 0 || wb <= 0 || wc <= 0 {
                        continue;
                    }
                    let err = (c[2] * d - (wa * a[2] + wb * bb[2] + wc * cc[2])).abs();
                    if err > DETAIL_MAX_ERROR * d
                        && best.is_none_or(|(e, dd, _, _)| (err as i128) * (dd as i128) > (e as i128) * (d as i128))
                    {
                        best = Some((err, d, ci, ti));
                    }
                    break;
                }
            }
            let Some((_, _, ci, ti)) = best else { break };
            used[ci] = true;
            let k = pts.len();
            pts.push(cand[ci]);
            let [a, bb, cc] = tris[ti];
            tris[ti] = [a, bb, k];
            tris.push([bb, cc, k]);
            tris.push([cc, a, k]);
        }
        let vert_base = dverts.len() as u32;
        let tri_base = dtris.len() as u32;
        for q in &pts[nv..] {
            dverts.push([q[0] as u16, q[1] as u16, q[2].clamp(0, 0xFFFF) as u16]);
        }
        for t in &tris {
            let mut flags = 0u8;
            for e in 0..3 {
                let (u, v) = (t[e], t[(e + 1) % 3]);
                if u < nv && v < nv && (v == (u + 1) % nv) {
                    flags |= DETAIL_EDGE_BOUNDARY << e;
                }
            }
            dtris.push(DetailTri { v: [t[0] as u8, t[1] as u8, t[2] as u8], flags });
        }
        meshes.push(DetailMesh {
            vert_base,
            tri_base,
            vert_count: (pts.len() - nv) as u16,
            tri_count: tris.len() as u16,
        });
    }
    (meshes, dverts, dtris)
}

/// The BV tree over polygon bounds (min / max corners in tile cells).
pub fn bv_tree(bounds: &[([u16; 3], [u16; 3])]) -> Vec<BvNode> {
    let mut items: Vec<usize> = (0..bounds.len()).collect();
    let mut nodes = Vec::with_capacity(bounds.len() * 2);
    if !items.is_empty() {
        subdivide(bounds, &mut items, &mut nodes);
    }
    nodes
}

fn subdivide(b: &[([u16; 3], [u16; 3])], items: &mut [usize], nodes: &mut Vec<BvNode>) {
    let at = nodes.len();
    let mut min = [u16::MAX; 3];
    let mut max = [0u16; 3];
    for &i in items.iter() {
        for k in 0..3 {
            min[k] = min[k].min(b[i].0[k]);
            max[k] = max[k].max(b[i].1[k]);
        }
    }
    nodes.push(BvNode { min, max, index: 0 });
    if items.len() == 1 {
        nodes[at].index = items[0] as i32;
        return;
    }
    let ext = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };
    items.sort_unstable_by_key(|&i| (b[i].0[axis], i));
    let mid = items.len() / 2;
    let (lo, hi) = items.split_at_mut(mid);
    subdivide(b, lo, nodes);
    subdivide(b, hi, nodes);
    let escape = (nodes.len() - at) as i32;
    nodes[at].index = -escape;
}
