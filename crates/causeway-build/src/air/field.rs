//! The flight field of one air class: the highest solid per cell (exact: every triangle clipped to the cell's
//! square, the clipped polygon's highest corner), grown by the clearance radius and raised by the vertical
//! clearance into the flight floor (docs/explanation/techniques.md 3.7.1).
//!
//! Deterministic: every height is computed in f64 from the scene's f32 values with + - x / only and quantised up
//! (`ceil`) to the class's height step; tiles are independent (computed in parallel, merged in tile order); the
//! grow pass is a per-row window maximum, parallel by output row. The bytes do not depend on the thread count.

use causeway_format::air::{AirClassRec, AirTile, AirTileHeader, CELL_TERRAIN, CELL_WATER};
use causeway_format::scene::{PieceKind, SceneView, WaterKind};
use causeway_format::{AgentClass, OwnedTileRecord};

use super::AirParams;
use crate::bake::par_map;

/// A triangle for the field: corners in world metres (f64) and the cell flags it gives.
#[derive(Clone, Copy, Debug)]
pub struct FTri {
    /// Corners.
    pub v: [[f64; 3]; 3],
    /// `CELL_*` flags.
    pub flags: u8,
}

/// The scene's extent: plan bounds and the height range, metres.
#[derive(Clone, Copy, Debug)]
pub struct Bounds {
    /// Minimum (x, y, z).
    pub lo: [f64; 3],
    /// Maximum (x, y, z).
    pub hi: [f64; 3],
    /// Highest sea surface, if any.
    pub sea: Option<f64>,
}

/// Every solid and water triangle of the scene (heightfields are read per tile): pieces of every kind and state
/// (a later state can stand taller than the intact one; flying is planned for the worst case), then water.
pub fn scene_tris(s: &SceneView<'_>) -> Vec<FTri> {
    let mut out = Vec::new();
    let tri = |t: u32| -> Option<[[f64; 3]; 3]> {
        let t = s.tris.get(t as usize)?;
        Some(t.map(|i| s.verts.get(i as usize).unwrap_or([0.0; 3]).map(|c| c as f64)))
    };
    for p in s.pieces.iter() {
        if PieceKind::from_u8(p.kind).is_none() {
            continue;
        }
        for t in p.tri_first..p.tri_first + p.tri_count {
            if let Some(v) = tri(t) {
                out.push(FTri { v, flags: 0 });
            }
        }
    }
    for w in s.water.iter() {
        for t in w.tri_first..w.tri_first + w.tri_count {
            if let Some(v) = tri(t) {
                out.push(FTri { v, flags: CELL_WATER });
            }
        }
    }
    out
}

/// The scene's bounds over pieces, water and heightfields (`None` when the scene is empty).
pub fn bounds(s: &SceneView<'_>, tris: &[FTri]) -> Option<Bounds> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut add = |p: [f64; 3]| {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    };
    for t in tris {
        t.v.iter().for_each(|&p| add(p));
    }
    for h in s.heightfields.iter() {
        let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
        for j in 0..h.height {
            for i in 0..h.width {
                if let Some(z) = s.hf_sample(&h, i, j) {
                    zmin = zmin.min(z as f64);
                    zmax = zmax.max(z as f64);
                }
            }
        }
        if zmin > zmax {
            continue;
        }
        let o = h.origin.map(|c| c as f64);
        let c = h.cell as f64;
        add([o[0], o[1], zmin]);
        add([o[0] + (h.width - 1) as f64 * c, o[1] + (h.height - 1) as f64 * c, zmax]);
    }
    let mut sea: Option<f64> = None;
    for w in s.water.iter() {
        if w.kind != WaterKind::Sea as u8 {
            continue;
        }
        for t in w.tri_first..w.tri_first + w.tri_count {
            let Some(t) = s.tris.get(t as usize) else { continue };
            for i in t {
                let z = s.verts.get(i as usize).map_or(f64::NEG_INFINITY, |v| v[2] as f64);
                sea = Some(sea.map_or(z, |m: f64| m.max(z)));
            }
        }
    }
    (lo[0] <= hi[0]).then_some(Bounds { lo, hi, sea })
}

/// The highest z of a triangle over the closed rectangle [x0, x1] x [y0, y1] (Sutherland-Hodgman clip of the
/// triangle's projection, z interpolated along the edges; the maximum of a linear function lies at a corner of the
/// clipped polygon). `None` when they do not meet.
pub fn clip_max_z(v: &[[f64; 3]; 3], x0: f64, y0: f64, x1: f64, y1: f64) -> Option<f64> {
    let inside = v.iter().all(|p| p[0] >= x0 && p[0] <= x1 && p[1] >= y0 && p[1] <= y1);
    if inside {
        return Some(v[0][2].max(v[1][2]).max(v[2][2]));
    }
    let mut a = [[0.0f64; 3]; 10];
    let mut b = [[0.0f64; 3]; 10];
    a[..3].copy_from_slice(v);
    let mut n = 3usize;
    // (axis, bound, keep >= bound)
    for (axis, bound, ge) in [(0usize, x0, true), (0, x1, false), (1, y0, true), (1, y1, false)] {
        let d = |p: &[f64; 3]| if ge { p[axis] - bound } else { bound - p[axis] };
        let mut m = 0usize;
        for i in 0..n {
            let p = a[i];
            let q = a[(i + 1) % n];
            let (dp, dq) = (d(&p), d(&q));
            if dp >= 0.0 {
                b[m] = p;
                m += 1;
            }
            if (dp >= 0.0) != (dq >= 0.0) {
                let t = dp / (dp - dq);
                b[m] = [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, p[2] + (q[2] - p[2]) * t];
                if axis == 0 {
                    b[m][0] = bound;
                } else {
                    b[m][1] = bound;
                }
                m += 1;
            }
        }
        if m == 0 {
            return None;
        }
        a[..m].copy_from_slice(&b[..m]);
        n = m;
    }
    Some(a[..n].iter().fold(f64::NEG_INFINITY, |z, p| z.max(p[2])))
}

/// The field grid of one class: its record and the whole grid (all tiles) of tops, flags and floors.
pub struct FieldGrid {
    /// The class's record (`empty_floor` and `ceiling_mm` filled in by [`build`]).
    pub rec: AirClassRec,
    /// Cells across (tiles_x x tile_cells).
    pub w: usize,
    /// Cells down.
    pub h: usize,
    /// Highest solid per cell (0 none).
    pub top: Vec<u16>,
    /// Flags per cell.
    pub flags: Vec<u8>,
    /// Flight floor per cell.
    pub floor: Vec<u16>,
}

impl FieldGrid {
    /// The grid cell holding world (x, y), if inside.
    pub fn cell_of(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let c = self.rec.cell_mm as f64 / 1000.0;
        let n = self.rec.tile_cells as i64;
        let gx = ((x - self.rec.origin_mm[0] as f64 / 1000.0) / c).floor() as i64 - self.rec.tx0 as i64 * n;
        let gy = ((y - self.rec.origin_mm[1] as f64 / 1000.0) / c).floor() as i64 - self.rec.ty0 as i64 * n;
        (gx >= 0 && gy >= 0 && (gx as usize) < self.w && (gy as usize) < self.h).then_some((gx as usize, gy as usize))
    }

    /// World (x, y) of a grid cell's centre.
    pub fn centre(&self, gx: usize, gy: usize) -> (f64, f64) {
        let c = self.rec.cell_mm as f64 / 1000.0;
        let n = self.rec.tile_cells as i64;
        let i = gx as i64 + self.rec.tx0 as i64 * n;
        let j = gy as i64 + self.rec.ty0 as i64 * n;
        (
            self.rec.origin_mm[0] as f64 / 1000.0 + (i as f64 + 0.5) * c,
            self.rec.origin_mm[1] as f64 / 1000.0 + (j as f64 + 0.5) * c,
        )
    }

    /// World z of a stored height value.
    pub fn z_of(&self, h: u16) -> f64 {
        (self.rec.origin_mm[2] as f64 + h as f64 * self.rec.quantum_mm as f64) / 1000.0
    }

    /// The highest solid's z at world (x, y), `None` outside the grid or where there is no solid.
    pub fn top_z(&self, x: f64, y: f64) -> Option<f64> {
        let (gx, gy) = self.cell_of(x, y)?;
        let t = self.top[gy * self.w + gx];
        (t != 0).then(|| self.z_of(t))
    }

    /// The flight floor's z at world (x, y) (the empty floor outside the grid).
    pub fn floor_z(&self, x: f64, y: f64) -> f64 {
        match self.cell_of(x, y) {
            Some((gx, gy)) => self.z_of(self.floor[gy * self.w + gx]),
            None => self.z_of(self.rec.empty_floor),
        }
    }

    /// The field tiles to store (tiles with a solid or a floor other than the empty floor), in (ty, tx) order.
    pub fn tiles(&self) -> Vec<OwnedTileRecord> {
        let n = self.rec.tile_cells as usize;
        let mut out = Vec::new();
        for ty in 0..self.rec.tiles_y as usize {
            for tx in 0..self.rec.tiles_x as usize {
                let mut t = AirTile {
                    header: AirTileHeader {
                        class: self.rec.class,
                        tx: self.rec.tx0 + tx as i32,
                        ty: self.rec.ty0 + ty as i32,
                        cells: n as u16,
                        ..AirTileHeader::default()
                    },
                    ..AirTile::default()
                };
                for y in 0..n {
                    let row = (ty * n + y) * self.w + tx * n;
                    t.top.extend_from_slice(&self.top[row..row + n]);
                    t.floor.extend_from_slice(&self.floor[row..row + n]);
                    t.flags.extend_from_slice(&self.flags[row..row + n]);
                }
                if t.top.iter().any(|&v| v != 0) || t.floor.iter().any(|&v| v != self.rec.empty_floor) {
                    out.push(t.to_record(self.rec.layer, 0));
                }
            }
        }
        out
    }
}

fn div_floor(a: i64, b: i64) -> i64 {
    a.div_euclid(b)
}

/// The class's record: grid placement from the scene bounds plus the class's margin, the height step.
pub fn class_record(c: &AgentClass, p: &AirParams, b: &Bounds) -> AirClassRec {
    let cell = c.cell_mm as i64;
    let n = c.tile_cells as i64;
    let tile_mm = cell * n;
    let to_mm = |v: f64| (v * 1000.0).floor() as i64;
    let (ox, oy) = (c.origin_mm[0] as i64, c.origin_mm[1] as i64);
    let m = p.margin_mm as i64;
    let tx0 = div_floor(to_mm(b.lo[0]) - m - ox, tile_mm);
    let ty0 = div_floor(to_mm(b.lo[1]) - m - oy, tile_mm);
    let tx1 = div_floor(to_mm(b.hi[0]) + m - ox, tile_mm);
    let ty1 = div_floor(to_mm(b.hi[1]) + m - oy, tile_mm);
    // Height 0 a metre below the lowest solid, on a whole metre.
    let oz = (div_floor(to_mm(b.lo[2]), 1000) - 1) * 1000;
    let span = to_mm(b.hi[2]) - oz + p.clear_v_mm as i64 + p.sea_clear_mm as i64 + p.headroom_mm as i64;
    let quantum = [100i64, 200, 500, 1000].into_iter().find(|q| span / q < 60_000).unwrap_or(2000);
    AirClassRec {
        class: c.id,
        layer: c.layer,
        domain: c.domain,
        tile_cells: c.tile_cells,
        cell_mm: c.cell_mm,
        quantum_mm: quantum as u32,
        origin_mm: [ox as i32, oy as i32, oz as i32],
        tx0: tx0 as i32,
        ty0: ty0 as i32,
        tiles_x: (tx1 - tx0 + 1) as u32,
        tiles_y: (ty1 - ty0 + 1) as u32,
        clear_r_mm: p.clear_r_mm,
        clear_v_mm: p.clear_v_mm,
        ..AirClassRec::default()
    }
}

/// Quantise a world z (metres) up to the record's height step (at least 1, the lowest solid).
pub fn quantise_up(rec: &AirClassRec, z: f64) -> u16 {
    let v = ((z * 1000.0 - rec.origin_mm[2] as f64) / rec.quantum_mm as f64).ceil();
    v.clamp(1.0, 65535.0) as u16
}

/// Tops and flags of one tile (n x n cells).
fn tile_tops(
    rec: &AirClassRec,
    s: &SceneView<'_>,
    tris: &[FTri],
    idx: &[u32],
    tx: i32,
    ty: i32,
) -> (Vec<u16>, Vec<u8>) {
    let n = rec.tile_cells as usize;
    let c = rec.cell_mm as f64 / 1000.0;
    let x0 = rec.origin_mm[0] as f64 / 1000.0 + (tx as f64 * n as f64) * c;
    let y0 = rec.origin_mm[1] as f64 / 1000.0 + (ty as f64 * n as f64) * c;
    let mut top = vec![0u16; n * n];
    let mut flags = vec![0u8; n * n];
    let put = |v: &[[f64; 3]; 3], f: u8, top: &mut Vec<u16>, flags: &mut Vec<u8>| {
        let xs = [v[0][0], v[1][0], v[2][0]];
        let ys = [v[0][1], v[1][1], v[2][1]];
        let fx = |x: f64| ((x - x0) / c).floor();
        let fy = |y: f64| ((y - y0) / c).floor();
        let (i0, i1) = (fx(xs[0].min(xs[1]).min(xs[2])), fx(xs[0].max(xs[1]).max(xs[2])));
        let (j0, j1) = (fy(ys[0].min(ys[1]).min(ys[2])), fy(ys[0].max(ys[1]).max(ys[2])));
        if i1 < 0.0 || j1 < 0.0 || i0 >= n as f64 || j0 >= n as f64 {
            return;
        }
        let (i0, i1) = (i0.max(0.0) as usize, (i1 as usize).min(n - 1));
        let (j0, j1) = (j0.max(0.0) as usize, (j1 as usize).min(n - 1));
        for j in j0..=j1 {
            for i in i0..=i1 {
                let (cx, cy) = (x0 + i as f64 * c, y0 + j as f64 * c);
                if let Some(z) = clip_max_z(v, cx, cy, cx + c, cy + c) {
                    let h = quantise_up(rec, z);
                    let k = j * n + i;
                    if h > top[k] {
                        top[k] = h;
                        flags[k] = f;
                    }
                }
            }
        }
    };
    for &i in idx {
        let t = &tris[i as usize];
        put(&t.v, t.flags, &mut top, &mut flags);
    }
    // Heightfields: the grid quads under the tile, two triangles each as the ground rasteriser splits them.
    let (x1, y1) = (x0 + n as f64 * c, y0 + n as f64 * c);
    for h in s.heightfields.iter() {
        let o = h.origin.map(|v| v as f64);
        let hc = h.cell as f64;
        let range = |lo: f64, hi: f64, o: f64, len: u32| -> Option<(u32, u32)> {
            let a = ((lo - o) / hc).floor() - 1.0;
            let b = ((hi - o) / hc).floor() + 1.0;
            let last = len as f64 - 2.0;
            if b < 0.0 || a > last {
                return None;
            }
            Some((a.max(0.0) as u32, b.min(last) as u32))
        };
        let (Some((i0, i1)), Some((j0, j1))) = (range(x0, x1, o[0], h.width), range(y0, y1, o[1], h.height)) else {
            continue;
        };
        for j in j0..=j1 {
            for i in i0..=i1 {
                let p = |a: u32, b: u32| {
                    s.hf_sample(&h, a, b).map(|z| {
                        [(h.origin[0] + a as f32 * h.cell) as f64, (h.origin[1] + b as f32 * h.cell) as f64, z as f64]
                    })
                };
                let (Some(a), Some(b), Some(cc), Some(d)) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)) else {
                    continue;
                };
                put(&[a, b, cc], CELL_TERRAIN, &mut top, &mut flags);
                put(&[a, cc, d], CELL_TERRAIN, &mut top, &mut flags);
            }
        }
    }
    (top, flags)
}

/// The windowed maximum of a row: `out[x] = max(row[x - r ..= x + r])` (clipped), monotonic deque, O(len).
fn window_max(row: &[u16], r: usize, out: &mut [u16]) {
    let n = row.len();
    let mut dq: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    let mut next = 0usize;
    for (x, slot) in out.iter_mut().enumerate().take(n) {
        let hi = (x + r).min(n - 1);
        while next <= hi {
            while dq.back().is_some_and(|&b| row[b] <= row[next]) {
                dq.pop_back();
            }
            dq.push_back(next);
            next += 1;
        }
        while dq.front().is_some_and(|&f| f + r < x) {
            dq.pop_front();
        }
        *slot = row[*dq.front().expect("window not empty")];
    }
}

/// Each cell the highest top within the clearance disc (cells whose centres lie within `clear_r` of the cell's
/// centre), computed row by row in parallel.
pub fn grow(top: &[u16], w: usize, h: usize, cell_mm: u32, clear_r_mm: u32, threads: usize) -> Vec<u16> {
    let k = (clear_r_mm / cell_mm.max(1)) as i64;
    let r2 = clear_r_mm as u64 * clear_r_mm as u64;
    let c = cell_mm as u64;
    // Half widths per row offset.
    let half: Vec<(i64, usize)> = (-k..=k)
        .map(|dy| {
            let dy2 = (dy.unsigned_abs() * c).pow(2);
            let mut dx = 0u64;
            while ((dx + 1) * c).pow(2) + dy2 <= r2 {
                dx += 1;
            }
            (dy, dx as usize)
        })
        .collect();
    let rows: Vec<usize> = (0..h).collect();
    let out_rows = par_map(&rows, threads, |&y| {
        let mut acc = vec![0u16; w];
        let mut tmp = vec![0u16; w];
        for &(dy, hw) in &half {
            let yy = y as i64 + dy;
            if yy < 0 || yy >= h as i64 {
                continue;
            }
            let row = &top[yy as usize * w..(yy as usize + 1) * w];
            window_max(row, hw, &mut tmp);
            for (a, &t) in acc.iter_mut().zip(&tmp) {
                *a = (*a).max(t);
            }
        }
        acc
    });
    out_rows.concat()
}

/// Bucket triangles by the tiles their bounds touch: per tile (in (ty, tx) order over the class's range) the
/// triangle indices in file order.
fn buckets(rec: &AirClassRec, tris: &[FTri]) -> Vec<Vec<u32>> {
    let tile_m = rec.cell_mm as f64 * rec.tile_cells as f64 / 1000.0;
    let (tw, th) = (rec.tiles_x as i64, rec.tiles_y as i64);
    let mut out = vec![Vec::new(); (tw * th) as usize];
    for (i, t) in tris.iter().enumerate() {
        let xs = [t.v[0][0], t.v[1][0], t.v[2][0]];
        let ys = [t.v[0][1], t.v[1][1], t.v[2][1]];
        let f = |v: f64, o: i32, t0: i32| ((v - o as f64 / 1000.0) / tile_m).floor() as i64 - t0 as i64;
        let a = f(xs[0].min(xs[1]).min(xs[2]), rec.origin_mm[0], rec.tx0).max(0);
        let b = f(xs[0].max(xs[1]).max(xs[2]), rec.origin_mm[0], rec.tx0).min(tw - 1);
        let c = f(ys[0].min(ys[1]).min(ys[2]), rec.origin_mm[1], rec.ty0).max(0);
        let d = f(ys[0].max(ys[1]).max(ys[2]), rec.origin_mm[1], rec.ty0).min(th - 1);
        for ty in c..=d {
            for tx in a..=b {
                out[(ty * tw + tx) as usize].push(i as u32);
            }
        }
    }
    out
}

/// Build the whole field of one class.
pub fn build(c: &AgentClass, p: &AirParams, s: &SceneView<'_>, tris: &[FTri], b: &Bounds, threads: usize) -> FieldGrid {
    let mut rec = class_record(c, p, b);
    let n = rec.tile_cells as usize;
    let (tw, th) = (rec.tiles_x as usize, rec.tiles_y as usize);
    let (w, h) = (tw * n, th * n);
    let bk = buckets(&rec, tris);
    let jobs: Vec<usize> = (0..tw * th).collect();
    let per_tile = par_map(&jobs, threads, |&k| {
        let (tx, ty) = (rec.tx0 + (k % tw) as i32, rec.ty0 + (k / tw) as i32);
        tile_tops(&rec, s, tris, &bk[k], tx, ty)
    });
    let mut top = vec![0u16; w * h];
    let mut flags = vec![0u8; w * h];
    for (k, (t, f)) in per_tile.into_iter().enumerate() {
        let (tx, ty) = (k % tw, k / tw);
        for y in 0..n {
            let row = (ty * n + y) * w + tx * n;
            top[row..row + n].copy_from_slice(&t[y * n..(y + 1) * n]);
            flags[row..row + n].copy_from_slice(&f[y * n..(y + 1) * n]);
        }
    }
    let grown = grow(&top, w, h, rec.cell_mm, p.clear_r_mm, threads);
    let q = rec.quantum_mm as u64;
    let clear_v = p.clear_v_mm.div_ceil(rec.quantum_mm);
    // The empty floor: over the sea its clearance, else the vertical clearance over the lowest solid.
    let base = match b.sea {
        Some(sea) => quantise_up(&rec, sea + p.sea_clear_mm as f64 / 1000.0),
        None => (1 + clear_v).min(65535) as u16,
    };
    rec.empty_floor = base;
    let floor: Vec<u16> =
        grown.iter().map(|&g| if g == 0 { base } else { ((g as u32 + clear_v).min(65535) as u16).max(base) }).collect();
    let max_floor = floor.iter().copied().max().unwrap_or(base).max(base);
    let ceiling = rec.origin_mm[2] as i64 + max_floor as i64 * q as i64 + p.headroom_mm as i64;
    rec.ceiling_mm = ceiling.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    FieldGrid { rec, w, h, top, flags, floor }
}
