//! Detail meshes and BV trees (docs/explanation/techniques.md 3.2 steps 5-6).
//!
//! Detail: per polygon, a fan over its vertices, refined first along its edges, then inside; every insertion is
//! followed by Lawson flips (round CW14), so the triangles stay near Delaunay rather than fanning into slivers.
//!
//! - **Edges** (round CW14): the floor under each edge's lattice points (every [`EDGE_STEP`] cells or more), as
//!   [`edge_samples`] reads it, simplified Douglas-Peucker style to the points more than one cell height off the
//!   straight edge, each splitting the triangle on that edge. The samples are a function of the edge's two ends and
//!   the floor only (taken in a fixed direction), so two polygons sharing an edge add the same points, and the two
//!   sides of a tile portal, whose vertices differ, both follow the floor within the error. Before, edges were not
//!   sampled: a long edge across a slope interpolated its ends and two tiles' edges along one border disagreed by
//!   metres (2 m on `t_tactics`' mound), which also kept portals from connecting.
//! - **Inside**: heightfield samples (every [`DETAIL_STEP`](super::params::DETAIL_STEP) cells, at least two cells
//!   inside the polygon) whose floor is more than one cell height off the current triangles, worst first, each
//!   splitting the triangle that holds it, or the two triangles beside the side it lies on (round CW14: samples on a
//!   side were skipped, so a square polygon's fan diagonal, which runs through the sample lattice, was never refined
//!   and stayed a straight line across `t_tactics`' mound, 3 m under the ground).
//!
//! Integer arithmetic throughout.
//!
//! BV tree: Detour's layout, median split on the longest axis, leaves are polygons, an internal node's index is
//! minus its escape offset (the subtree's node count).

use causeway_format::nav::{BvNode, DETAIL_EDGE_BOUNDARY, DetailMesh, DetailTri};

use super::compact::Compact;
use super::mesh::PolyMesh;
use super::params::{DETAIL_MAX_ERROR, DETAIL_STEP};

/// Most samples added per polygon (keeps detail indices below 256 with the polygon's own vertices).
pub const MAX_DETAIL_VERTS: usize = 249;
/// Edge lattice points are read at least this many cells apart.
pub const EDGE_STEP: i64 = 3;
/// Most samples kept per edge.
pub const MAX_EDGE_SAMPLES: usize = 12;
/// An edge sample takes the floor nearest the straight edge's height within this many cell heights.
pub const EDGE_REACH: i64 = 25;

fn gcd(a: i64, b: i64) -> i64 {
    if b == 0 { a.abs() } else { gcd(b, a % b) }
}

/// The floor at a vertex lattice point (x, y) (tile-local cells, a cell corner) nearest to height `est`: per
/// adjacent column the span nearest `est` within [`EDGE_REACH`], the highest of those (as contour corners take it).
fn corner_floor(ch: &Compact, x: i64, y: i64, est: i64) -> Option<i64> {
    let b = ch.border as i64;
    let mut best: Option<i64> = None;
    for (dx, dy) in [(-1, -1), (0, -1), (-1, 0), (0, 0)] {
        let (cx, cy) = (x + b + dx, y + b + dy);
        if cx < 0 || cy < 0 || cx >= ch.n as i64 || cy >= ch.n as i64 {
            continue;
        }
        let near = ch
            .col(cx as i32, cy as i32)
            .map(|i| ch.spans[i].y as i64)
            .filter(|&h| (h - est).abs() <= EDGE_REACH)
            .min_by_key(|&h| ((h - est).abs(), h));
        if let Some(h) = near {
            best = Some(best.map_or(h, |q: i64| q.max(h)));
        }
    }
    best
}

/// The samples of the edge `a` -> `b` (tile-local cells; z in cell heights): points strictly between the ends, as
/// (parameter from `a` in lattice steps, point), in order from `a`; and the lattice step count. The same two ends
/// give the same points whichever way the edge runs.
pub fn edge_samples(ch: &Compact, a: [i64; 3], b: [i64; 3]) -> (i64, Vec<(i64, [i64; 3])>) {
    let flip = (b[0], b[1]) < (a[0], a[1]);
    let (p, q) = if flip { (b, a) } else { (a, b) };
    let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
    let g = gcd(dx, dy);
    if g < 2 {
        return (g.max(1), Vec::new());
    }
    let (ux, uy) = (dx / g, dy / g);
    let unit2 = ux * ux + uy * uy;
    let mut stride = 1i64;
    while stride * stride * unit2 < EDGE_STEP * EDGE_STEP {
        stride += 1;
    }
    // (k, height) along p -> q, ends included
    let mut line: Vec<(i64, i64)> = vec![(0, p[2])];
    let mut k = stride;
    while k < g {
        let est = (p[2] * (g - k) + q[2] * k).div_euclid(g);
        if let Some(h) = corner_floor(ch, p[0] + ux * k, p[1] + uy * k, est) {
            line.push((k, h));
        }
        k += stride;
    }
    line.push((g, q[2]));
    // Douglas-Peucker on the height profile: keep the worst point while it is more than one cell height off.
    let mut keep = vec![false; line.len()];
    let last = line.len() - 1;
    keep[0] = true;
    keep[last] = true;
    let mut stack = vec![(0usize, last)];
    let mut kept = 0usize;
    while let Some((i0, i1)) = stack.pop() {
        if i1 <= i0 + 1 || kept >= MAX_EDGE_SAMPLES {
            continue;
        }
        let ((k0, z0), (k1, z1)) = (line[i0], line[i1]);
        let span = k1 - k0;
        let mut worst: Option<(i64, usize)> = None;
        for (j, &(kj, zj)) in line.iter().enumerate().take(i1).skip(i0 + 1) {
            let err = (zj * span - (z0 * (k1 - kj) + z1 * (kj - k0))).abs();
            if err > super::params::DETAIL_MAX_ERROR * span && worst.is_none_or(|(e, _)| err > e) {
                worst = Some((err, j));
            }
        }
        if let Some((_, j)) = worst {
            keep[j] = true;
            kept += 1;
            stack.push((j, i1));
            stack.push((i0, j));
        }
    }
    let mut out: Vec<(i64, [i64; 3])> = line
        .iter()
        .zip(&keep)
        .filter(|&(&(k, _), &on)| on && k > 0 && k < g)
        .map(|(&(k, z), _)| {
            let t = if flip { g - k } else { k };
            (t, [p[0] + ux * k, p[1] + uy * k, z])
        })
        .collect();
    out.sort_by_key(|x| x.0);
    (g, out)
}

fn cross(a: [i64; 2], b: [i64; 2], c: [i64; 2]) -> i64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
}

/// A candidate sample's place: the triangle holding it, the side it lies on (`s` -> `s + 1`; 3 = inside), and its
/// height error against the triangle as a fraction `err / d` (cell heights).
#[derive(Clone, Copy)]
struct Slot {
    ti: usize,
    side: usize,
    err: i64,
    d: i64,
}

/// The sample `c` against triangle `ti`: its [`Slot`] if the triangle holds it (inside or on one side, not at a
/// corner).
fn locate(pts: &[[i64; 3]], tris: &[[usize; 3]], c: [i64; 3], ti: usize) -> Option<Slot> {
    let t = tris[ti];
    let (a, bb, cc) = (pts[t[0]], pts[t[1]], pts[t[2]]);
    let d = cross([a[0], a[1]], [bb[0], bb[1]], [cc[0], cc[1]]);
    if d <= 0 {
        return None;
    }
    let q = [c[0], c[1]];
    let wa = cross([bb[0], bb[1]], [cc[0], cc[1]], q);
    let wb = cross([cc[0], cc[1]], [a[0], a[1]], q);
    let wc = cross([a[0], a[1]], [bb[0], bb[1]], q);
    // On a side (one weight zero) counts: samples on a fan diagonal are otherwise never taken.
    if wa < 0 || wb < 0 || wc < 0 || [wa, wb, wc].iter().filter(|&&x| x == 0).count() > 1 {
        return None;
    }
    let side = if wc == 0 {
        0
    } else if wa == 0 {
        1
    } else if wb == 0 {
        2
    } else {
        3
    };
    Some(Slot { ti, side, err: (c[2] * d - (wa * a[2] + wb * bb[2] + wc * cc[2])).abs(), d })
}

/// Whether `d` lies strictly inside the circle through the counter-clockwise `a`, `b`, `c` (plan view).
fn in_circle(a: [i64; 3], b: [i64; 3], c: [i64; 3], d: [i64; 3]) -> bool {
    let r = |p: [i64; 3]| {
        let (x, y) = ((p[0] - d[0]) as i128, (p[1] - d[1]) as i128);
        (x, y, x * x + y * y)
    };
    let ((ax, ay, aw), (bx, by, bw), (cx, cy, cw)) = (r(a), r(b), r(c));
    ax * (by * cw - bw * cy) - ay * (bx * cw - bw * cx) + aw * (bx * cy - by * cx) > 0
}

/// Lawson flips from the sides in `stack` (each the side u -> v of a triangle holding the point just added): a side
/// whose triangle across has its far corner inside this triangle's circle is flipped, and the two sides beyond are
/// checked in turn; the triangles rewritten are added to `changed`. Polygon edges have no triangle across and stay. Keeps the detail triangles near Delaunay, so
/// they do not degrade into slivers between the lattice samples that could refine them.
fn legalise(pts: &[[i64; 3]], tris: &mut [[usize; 3]], mut stack: Vec<(usize, usize)>, changed: &mut Vec<usize>) {
    let mut guard = 0usize;
    while let Some((u, v)) = stack.pop() {
        guard += 1;
        if guard > 64 * tris.len() + 64 {
            break;
        }
        let find = |tris: &[[usize; 3]], a: usize, b: usize| {
            tris.iter()
                .enumerate()
                .find_map(|(ti, t)| (0..3).find(|&s| t[s] == a && t[(s + 1) % 3] == b).map(|s| (ti, s)))
        };
        let (Some((t1, s1)), Some((t2, s2))) = (find(tris, u, v), find(tris, v, u)) else { continue };
        let w = tris[t1][(s1 + 2) % 3];
        let o = tris[t2][(s2 + 2) % 3];
        let xy = |i: usize| [pts[i][0], pts[i][1]];
        // the quad must be strictly convex across the new diagonal w - o
        let (cu, cv) = (cross(xy(w), xy(o), xy(u)), cross(xy(w), xy(o), xy(v)));
        if !((cu > 0 && cv < 0) || (cu < 0 && cv > 0)) || !in_circle(pts[u], pts[v], pts[w], pts[o]) {
            continue;
        }
        tris[t1] = [u, o, w];
        tris[t2] = [o, v, w];
        changed.extend([t1, t2]);
        stack.push((u, o));
        stack.push((o, v));
    }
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
        // Edge samples: (edge, parameter) of every point past the corners.
        let mut on_edge: Vec<(usize, i64)> = Vec::new();
        let mut edge_len: Vec<i64> = Vec::with_capacity(nv);
        let mut edge_pts: Vec<Vec<(i64, [i64; 3])>> = Vec::with_capacity(nv);
        for e in 0..nv {
            let (g, smp) = edge_samples(ch, pv[e], pv[(e + 1) % nv]);
            edge_len.push(g);
            edge_pts.push(smp);
        }
        // a point's parameter on edge e (corners: 0 at e, the edge's length at e + 1)
        let param = |on_edge: &[(usize, i64)], i: usize, e: usize| -> Option<i64> {
            if i == e {
                Some(0)
            } else if i == (e + 1) % nv {
                Some(edge_len[e])
            } else if i >= nv {
                on_edge.get(i - nv).filter(|x| x.0 == e).map(|x| x.1)
            } else {
                None
            }
        };
        for (e, smp) in edge_pts.iter().enumerate() {
            for &(t, q) in smp {
                if pts.len() - nv >= MAX_DETAIL_VERTS {
                    break;
                }
                let k = pts.len();
                // the triangle whose side on edge e holds parameter t
                let hit = tris.iter().enumerate().find_map(|(ti, tr)| {
                    (0..3).find_map(|s| {
                        let (u, v) = (tr[s], tr[(s + 1) % 3]);
                        let (pu, pw) = (param(&on_edge, u, e)?, param(&on_edge, v, e)?);
                        (pu.min(pw) < t && t < pu.max(pw)).then_some((ti, s))
                    })
                });
                let Some((ti, s)) = hit else { continue };
                pts.push(q);
                on_edge.push((e, t));
                let tr = tris[ti];
                let (u, v, w) = (tr[s], tr[(s + 1) % 3], tr[(s + 2) % 3]);
                tris[ti] = [u, k, w];
                tris.push([k, v, w]);
                legalise(&pts, &mut tris, vec![(w, u), (v, w)], &mut Vec::new());
            }
        }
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
        // Insert the worst sample while it is off by more than the error. Each candidate keeps the triangle that
        // holds it and its error there; an insertion re-locates only the candidates of the triangles it changed.
        let mut slot: Vec<Option<Slot>> =
            cand.iter().map(|&c| (0..tris.len()).find_map(|ti| locate(&pts, &tris, c, ti))).collect();
        let mut changed: Vec<usize> = Vec::new();
        while pts.len() - nv < MAX_DETAIL_VERTS {
            let mut best: Option<(usize, Slot)> = None;
            for (ci, sl) in slot.iter().enumerate() {
                let Some(sl) = *sl else { continue };
                if sl.err > DETAIL_MAX_ERROR * sl.d
                    && best.is_none_or(|(_, b)| (sl.err as i128) * (b.d as i128) > (b.err as i128) * (sl.d as i128))
                {
                    best = Some((ci, sl));
                }
            }
            let Some((ci, Slot { ti, side, .. })) = best else { break };
            slot[ci] = None;
            let k = pts.len();
            pts.push(cand[ci]);
            let tr = tris[ti];
            changed.clear();
            changed.push(ti);
            if side == 3 {
                let [a, bb, cc] = tr;
                tris[ti] = [a, bb, k];
                tris.push([bb, cc, k]);
                tris.push([cc, a, k]);
                changed.extend([tris.len() - 2, tris.len() - 1]);
                legalise(&pts, &mut tris, vec![(a, bb), (bb, cc), (cc, a)], &mut changed);
            } else {
                // On the side u -> v: split this triangle and the one across the side (samples keep a margin from
                // the polygon's edges, so the side is inside and has a neighbour).
                let (u, v, w) = (tr[side], tr[(side + 1) % 3], tr[(side + 2) % 3]);
                tris[ti] = [u, k, w];
                tris.push([k, v, w]);
                changed.push(tris.len() - 1);
                let across = tris
                    .iter()
                    .enumerate()
                    .find_map(|(tj, t)| (0..3).find(|&s| t[s] == v && t[(s + 1) % 3] == u).map(|s| (tj, s)));
                let mut sides = vec![(w, u), (v, w)];
                if let Some((tj, s)) = across {
                    let o = tris[tj][(s + 2) % 3];
                    tris[tj] = [v, k, o];
                    tris.push([k, u, o]);
                    changed.extend([tj, tris.len() - 1]);
                    sides.extend([(u, o), (o, v)]);
                }
                legalise(&pts, &mut tris, sides, &mut changed);
            }
            changed.sort_unstable();
            changed.dedup();
            for (cj, sl) in slot.iter_mut().enumerate() {
                if sl.is_some_and(|x| changed.binary_search(&x.ti).is_ok()) {
                    let c = cand[cj];
                    *sl = changed
                        .iter()
                        .find_map(|&tj| locate(&pts, &tris, c, tj))
                        .or_else(|| (0..tris.len()).find_map(|tj| locate(&pts, &tris, c, tj)));
                }
            }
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
                if (0..nv).any(|pe| param(&on_edge, u, pe).is_some() && param(&on_edge, v, pe).is_some()) {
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
