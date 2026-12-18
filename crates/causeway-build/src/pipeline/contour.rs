//! Contours (docs/explanation/techniques.md 3.2 step 5): each region's boundary walked span edge by span edge (Recast's
//! walk), simplified to within 1.3 cells along walls, kept straight between the points where the neighbouring
//! region changes (so two regions get the same shared edge), long wall edges split at 12 m, holes (a pillar inside
//! a region) spliced into their outline. Output contours run counter-clockwise seen from above (+z).

use std::collections::BTreeMap;

use super::compact::{Compact, DX, DY};
use super::region::BORDER_REG;

const REG_MASK: i32 = 0xFFFF;
const AREA_BORDER: i32 = 0x20000;

/// A contour vertex: x, y (cell corners of the field, border included), z (floor height), and the neighbour
/// region of the edge that starts here (bits 0..16, [`BORDER_REG`] for the tile border).
pub type CVert = [i32; 4];

/// The simplified contour of one region.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Contour {
    /// Region id.
    pub reg: u16,
    /// The region's key (area | posture << 8 | part << 16).
    pub key: u32,
    /// Vertices, counter-clockwise.
    pub verts: Vec<CVert>,
}

fn corner_height(ch: &Compact, i: usize, dir: usize) -> i32 {
    let mut h = ch.spans[i].y;
    let dirp = (dir + 1) & 3;
    if let Some(a) = ch.nei(i, dir) {
        h = h.max(ch.spans[a].y);
        if let Some(b) = ch.nei(a, dirp) {
            h = h.max(ch.spans[b].y);
        }
    }
    if let Some(a) = ch.nei(i, dirp) {
        h = h.max(ch.spans[a].y);
        if let Some(b) = ch.nei(a, dir) {
            h = h.max(ch.spans[b].y);
        }
    }
    h
}

fn walk(ch: &Compact, reg: &[u16], keys: &[u32], start: (i32, i32, usize), flags: &mut [u8], pts: &mut Vec<CVert>) {
    let (mut x, mut y, mut i) = start;
    let mut dir = 0usize;
    while flags[i] & (1 << dir) == 0 {
        dir += 1;
    }
    let (start_dir, start_i) = (dir, i);
    let key = keys[i];
    for _ in 0..400_000 {
        if flags[i] & (1 << dir) != 0 {
            let (mut px, mut py) = (x, y);
            match dir {
                0 => py += 1,
                1 => {
                    px += 1;
                    py += 1
                }
                2 => px += 1,
                _ => {}
            }
            let pz = corner_height(ch, i, dir);
            let mut r = 0i32;
            if let Some(a) = ch.nei(i, dir) {
                r = if keys[a] == 0 { 0 } else { reg[a] as i32 };
                if keys[a] != key && keys[a] != 0 {
                    r |= AREA_BORDER;
                }
            }
            pts.push([px, py, pz, r]);
            flags[i] &= !(1 << dir);
            dir = (dir + 1) & 3;
        } else {
            let Some(a) = ch.nei(i, dir) else { return };
            x += DX[dir];
            y += DY[dir];
            i = a;
            dir = (dir + 3) & 3;
        }
        if i == start_i && dir == start_dir {
            break;
        }
    }
}

fn dist_pt_seg(x: i32, y: i32, ax: i32, ay: i32, bx: i32, by: i32) -> f64 {
    let (px, py) = ((bx - ax) as f64, (by - ay) as f64);
    let (dx, dy) = ((x - ax) as f64, (y - ay) as f64);
    let d = px * px + py * py;
    let mut t = px * dx + py * dy;
    if d > 0.0 {
        t /= d;
    }
    let t = t.clamp(0.0, 1.0);
    let (ex, ey) = (ax as f64 + t * px - x as f64, ay as f64 + t * py - y as f64);
    ex * ex + ey * ey
}

fn simplify(pts: &[CVert], max_error: f64, max_edge: i32) -> Vec<CVert> {
    let pn = pts.len();
    // Simplified vertices: x, y, z, raw index.
    let mut s: Vec<[i32; 4]> = Vec::new();
    let has_conn = pts.iter().any(|p| p[3] & REG_MASK != 0);
    if has_conn {
        for i in 0..pn {
            let ii = (i + 1) % pn;
            let diff_reg = pts[i][3] & REG_MASK != pts[ii][3] & REG_MASK;
            let area_b = pts[i][3] & AREA_BORDER != pts[ii][3] & AREA_BORDER;
            if diff_reg || area_b {
                s.push([pts[i][0], pts[i][1], pts[i][2], i as i32]);
            }
        }
    }
    if s.is_empty() {
        let (mut ll, mut ur) = (0usize, 0usize);
        for (i, p) in pts.iter().enumerate() {
            if (p[0], p[1]) < (pts[ll][0], pts[ll][1]) {
                ll = i;
            }
            if (p[0], p[1]) > (pts[ur][0], pts[ur][1]) {
                ur = i;
            }
        }
        s.push([pts[ll][0], pts[ll][1], pts[ll][2], ll as i32]);
        s.push([pts[ur][0], pts[ur][1], pts[ur][2], ur as i32]);
    }
    // Add the farthest raw point of each wall edge until all are within the error.
    let me2 = max_error * max_error;
    let mut i = 0;
    while i < s.len() {
        let ii = (i + 1) % s.len();
        let (mut ax, mut ay, ai) = (s[i][0], s[i][1], s[i][3] as usize);
        let (mut bx, mut by, bi) = (s[ii][0], s[ii][1], s[ii][3] as usize);
        let (cinc, mut ci, endi) = if (bx, by) > (ax, ay) {
            (1, (ai + 1) % pn, bi)
        } else {
            core::mem::swap(&mut ax, &mut bx);
            core::mem::swap(&mut ay, &mut by);
            (pn - 1, (bi + pn - 1) % pn, ai)
        };
        let mut maxd = 0.0f64;
        let mut maxi: Option<usize> = None;
        if pts[ci][3] & REG_MASK == 0 || pts[ci][3] & AREA_BORDER != 0 {
            while ci != endi {
                let d = dist_pt_seg(pts[ci][0], pts[ci][1], ax, ay, bx, by);
                if d > maxd {
                    maxd = d;
                    maxi = Some(ci);
                }
                ci = (ci + cinc) % pn;
            }
        }
        match maxi {
            Some(m) if maxd > me2 => s.insert(i + 1, [pts[m][0], pts[m][1], pts[m][2], m as i32]),
            _ => i += 1,
        }
    }
    // Split long wall edges.
    if max_edge > 0 {
        let ml2 = max_edge as i64 * max_edge as i64;
        let mut i = 0;
        while i < s.len() {
            let ii = (i + 1) % s.len();
            let (ax, ay, ai) = (s[i][0], s[i][1], s[i][3] as usize);
            let (bx, by, bi) = (s[ii][0], s[ii][1], s[ii][3] as usize);
            let ci = (ai + 1) % pn;
            let mut maxi = None;
            if pts[ci][3] & REG_MASK == 0 {
                let (dx, dy) = ((bx - ax) as i64, (by - ay) as i64);
                if dx * dx + dy * dy > ml2 {
                    let n = if bi < ai { bi + pn - ai } else { bi - ai };
                    if n > 1 {
                        maxi = Some(if (bx, by) > (ax, ay) { (ai + n / 2) % pn } else { (ai + n.div_ceil(2)) % pn });
                    }
                }
            }
            match maxi {
                Some(m) => s.insert(i + 1, [pts[m][0], pts[m][1], pts[m][2], m as i32]),
                None => i += 1,
            }
        }
    }
    // The edge's neighbour region comes from the raw point after the vertex.
    let mut out: Vec<CVert> = s
        .iter()
        .map(|v| {
            let ai = (v[3] as usize + 1) % pn;
            [v[0], v[1], v[2], pts[ai][3] & (REG_MASK | AREA_BORDER)]
        })
        .collect();
    // Remove degenerate segments (two vertices at one x, y).
    let mut i = 0;
    while out.len() > 1 && i < out.len() {
        let ni = (i + 1) % out.len();
        if out[i][0] == out[ni][0] && out[i][1] == out[ni][1] {
            out.remove(i);
        } else {
            i += 1;
        }
    }
    out
}

fn area2(v: &[CVert]) -> i64 {
    let mut a = 0i64;
    for i in 0..v.len() {
        let j = (i + v.len() - 1) % v.len();
        a += v[j][0] as i64 * v[i][1] as i64 - v[i][0] as i64 * v[j][1] as i64;
    }
    a
}

/// Twice the signed area of triangle (a, b, c): positive when c is left of a -> b.
pub fn cross(a: [i32; 2], b: [i32; 2], c: [i32; 2]) -> i64 {
    (b[0] - a[0]) as i64 * (c[1] - a[1]) as i64 - (c[0] - a[0]) as i64 * (b[1] - a[1]) as i64
}

fn xy(v: &CVert) -> [i32; 2] {
    [v[0], v[1]]
}

fn between(a: [i32; 2], b: [i32; 2], c: [i32; 2]) -> bool {
    if cross(a, b, c) != 0 {
        return false;
    }
    if a[0] != b[0] {
        (a[0] <= c[0] && c[0] <= b[0]) || (a[0] >= c[0] && c[0] >= b[0])
    } else {
        (a[1] <= c[1] && c[1] <= b[1]) || (a[1] >= c[1] && c[1] >= b[1])
    }
}

/// Segments a-b and c-d intersect (properly, or touching).
pub fn intersect(a: [i32; 2], b: [i32; 2], c: [i32; 2], d: [i32; 2]) -> bool {
    let (abc, abd, cda, cdb) = (cross(a, b, c), cross(a, b, d), cross(c, d, a), cross(c, d, b));
    if abc != 0 && abd != 0 && cda != 0 && cdb != 0 {
        return ((abc > 0) != (abd > 0)) && ((cda > 0) != (cdb > 0));
    }
    between(a, b, c) || between(a, b, d) || between(c, d, a) || between(c, d, b)
}

fn in_cone(v: &[CVert], i: usize, pj: [i32; 2]) -> bool {
    let n = v.len();
    let pi = xy(&v[i]);
    let pi1 = xy(&v[(i + 1) % n]);
    let pin1 = xy(&v[(i + n - 1) % n]);
    if cross(pin1, pi, pi1) >= 0 {
        return cross(pi, pj, pin1) > 0 && cross(pj, pi, pi1) > 0;
    }
    !(cross(pi, pj, pi1) >= 0 && cross(pj, pi, pin1) >= 0)
}

fn seg_hits_contour(d0: [i32; 2], d1: [i32; 2], skip: Option<usize>, v: &[CVert]) -> bool {
    let n = v.len();
    for k in 0..n {
        let k1 = (k + 1) % n;
        if skip == Some(k) || skip == Some(k1) {
            continue;
        }
        let (p0, p1) = (xy(&v[k]), xy(&v[k1]));
        if d0 == p0 || d1 == p0 || d0 == p1 || d1 == p1 {
            continue;
        }
        if intersect(d0, d1, p0, p1) {
            return true;
        }
    }
    false
}

fn point_in_poly(v: &[CVert], p: [i32; 2]) -> bool {
    let mut inside = false;
    let n = v.len();
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (xy(&v[i]), xy(&v[j]));
        if (a[1] > p[1]) != (b[1] > p[1]) {
            // x of the edge at p.y, compared without division.
            let lhs = (p[0] - a[0]) as i64 * (b[1] - a[1]) as i64;
            let rhs = (b[0] - a[0]) as i64 * (p[1] - a[1]) as i64;
            if (b[1] > a[1] && lhs < rhs) || (b[1] < a[1] && lhs > rhs) {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn merge_holes(outline: &mut Vec<CVert>, mut holes: Vec<Vec<CVert>>) {
    // Leftmost vertex of each hole; holes in order of it.
    let left = |h: &Vec<CVert>| (0..h.len()).min_by_key(|&k| (h[k][0], h[k][1], k)).unwrap_or(0);
    holes.sort_by_key(|h| {
        let l = left(h);
        (h[l][0], h[l][1])
    });
    for hi in 0..holes.len() {
        let hole = holes[hi].clone();
        let hn = hole.len();
        let mut best = left(&hole);
        let mut found = None;
        for _ in 0..hn {
            let corner = xy(&hole[best]);
            let mut diags: Vec<(i64, usize)> = (0..outline.len())
                .filter(|&j| in_cone(outline, j, corner))
                .map(|j| {
                    let (dx, dy) = ((outline[j][0] - corner[0]) as i64, (outline[j][1] - corner[1]) as i64);
                    (dx * dx + dy * dy, j)
                })
                .collect();
            diags.sort_unstable();
            for &(_, j) in &diags {
                let pt = xy(&outline[j]);
                let mut hit = seg_hits_contour(pt, corner, Some(j), outline);
                for other in holes.iter().skip(hi) {
                    if hit {
                        break;
                    }
                    hit = seg_hits_contour(pt, corner, None, other);
                }
                if !hit {
                    found = Some(j);
                    break;
                }
            }
            if found.is_some() {
                break;
            }
            best = (best + 1) % hn;
        }
        let Some(ia) = found else { continue };
        let on = outline.len();
        let mut v = Vec::with_capacity(on + hn + 2);
        for k in 0..=on {
            v.push(outline[(ia + k) % on]);
        }
        for k in 0..=hn {
            v.push(hole[(best + k) % hn]);
        }
        *outline = v;
    }
}

/// The contours of every non-border region of a compact heightfield.
pub fn build(ch: &Compact, reg: &[u16], max_error_tenths: i32, max_edge: i32) -> Vec<Contour> {
    let ns = ch.spans.len();
    let span_keys: Vec<u32> = (0..ns).map(|i| ch.key(i)).collect();
    // Each region's key is its spans' most common key (round BOT-PERF-2: a lone span merged in from another part or
    // posture takes its region's key); a region of one key, every region before that merge, is unchanged.
    let mut first = vec![0u32; u16::MAX as usize + 1];
    let mut mixed: BTreeMap<u16, BTreeMap<u32, u32>> = BTreeMap::new();
    for i in 0..ns {
        let (r, k) = (reg[i] as usize, span_keys[i]);
        if k == 0 || r == 0 {
            continue;
        }
        if first[r] == 0 {
            first[r] = k;
        } else if first[r] != k {
            mixed.entry(reg[i]).or_default();
        }
    }
    if !mixed.is_empty() {
        for i in 0..ns {
            if span_keys[i] != 0
                && let Some(c) = mixed.get_mut(&reg[i])
            {
                *c.entry(span_keys[i]).or_default() += 1;
            }
        }
        for (&r, c) in &mixed {
            let mut best = (0u32, 0u32);
            for (&k, &n) in c {
                if n > best.0 {
                    best = (n, k);
                }
            }
            first[r as usize] = best.1;
        }
    }
    let keys: Vec<u32> =
        (0..ns).map(|i| if span_keys[i] == 0 || reg[i] == 0 { span_keys[i] } else { first[reg[i] as usize] }).collect();
    let mut flags = vec![0u8; ns];
    for i in 0..ns {
        let r = reg[i];
        if r == 0 || r & BORDER_REG != 0 {
            continue;
        }
        let mut same = 0u8;
        for d in 0..4 {
            if let Some(a) = ch.nei(i, d)
                && keys[a] != 0
                && reg[a] == r
            {
                same |= 1 << d;
            }
        }
        flags[i] = same ^ 0xF;
    }
    let max_error = max_error_tenths as f64 / 10.0;
    let mut raw: Vec<CVert> = Vec::new();
    // (region, key, simplified vertices, signed area)
    let mut found: Vec<(u16, u32, Vec<CVert>, i64)> = Vec::new();
    for y in 0..ch.n {
        for x in 0..ch.n {
            for i in ch.col(x, y) {
                // Nothing to walk, or a lone span with no same-region neighbour (Recast skips those too).
                if flags[i] == 0 || flags[i] == 0xF {
                    flags[i] = 0;
                    continue;
                }
                let r = reg[i];
                raw.clear();
                walk(ch, reg, &keys, (x, y, i), &mut flags, &mut raw);
                if raw.len() < 3 {
                    continue;
                }
                let mut v = simplify(&raw, max_error, max_edge);
                if v.len() < 3 {
                    continue;
                }
                // The walk runs clockwise around an outline: reverse to counter-clockwise. The neighbour-region
                // tag belongs to the edge starting at a vertex, so it moves to the reversed edge's start.
                let n = v.len();
                let tags: Vec<i32> = v.iter().map(|p| p[3]).collect();
                v.reverse();
                for (k, p) in v.iter_mut().enumerate() {
                    // Reversed vertex k is original n-1-k; its outgoing edge is the original edge (n-2-k) -> (n-1-k).
                    p[3] = tags[(2 * n - 2 - k) % n];
                }
                let a = area2(&v);
                found.push((r, keys[i], v, a));
            }
        }
    }
    // Splice holes (negative area after reversing) into their region's outline.
    let mut out: Vec<Contour> = Vec::new();
    let mut regions: Vec<u16> = found.iter().map(|f| f.0).collect();
    regions.sort_unstable();
    regions.dedup();
    for r in regions {
        let mut outlines: Vec<(u32, Vec<CVert>)> = Vec::new();
        let mut holes: Vec<Vec<CVert>> = Vec::new();
        for (fr, key, v, a) in &found {
            if *fr != r {
                continue;
            }
            if *a > 0 {
                outlines.push((*key, v.clone()));
            } else if *a < 0 {
                holes.push(v.clone());
            }
        }
        if outlines.is_empty() {
            continue;
        }
        let mut per: Vec<Vec<Vec<CVert>>> = vec![Vec::new(); outlines.len()];
        for h in holes {
            let k = if outlines.len() == 1 {
                0
            } else {
                let p = xy(&h[0]);
                outlines.iter().position(|(_, o)| point_in_poly(o, p)).unwrap_or(0)
            };
            per[k].push(h);
        }
        for ((key, mut o), hs) in outlines.into_iter().zip(per) {
            if !hs.is_empty() {
                merge_holes(&mut o, hs);
            }
            out.push(Contour { reg: r, key, verts: o });
        }
    }
    out
}
