//! The planning window: a set of polygons of the vehicle class's navmesh (the CW3 corridor and its neighbours), and
//! the lattice cells' ground on them.
//!
//! rsnvhybrid asks its vehicle world for "the walkable cell at (x, z) whose ground is nearest the reference height
//! within DY". Here the vehicle class's navmesh is eroded by the class's clearance radius, so a lattice cell is
//! drivable when its centre lies on a window polygon the cost model lets the class enter, or within `margin` of one;
//! its ground is the polygon's detail surface there (at the nearest boundary point for a cell in the margin). The
//! margin is the erosion's rounding slack (the bake erodes whole cells: 3 x 0.6 m = 1.8 m for a 1.5 m radius), so the
//! class radius stays clear while lattice cells (0.8 m) still find the narrow strips the eroded mesh leaves in gaps a
//! vehicle just fits through: without it a strip narrower than a cell can fall between the cell centres. Cells are looked up once and cached (a cell may lie on several stacked polygons: a bridge
//! deck over a road, so every layer is kept and the one nearest the reference height within DY is chosen; equal
//! distances pick the lowest polygon id).

use std::collections::HashMap;

use crate::World;
use crate::cost::CostModel;
use crate::geom::{P3, inside_xy};
use crate::mesh::closest_on_boundary;
use crate::query::poly_rec;

/// Bucket size of the polygon lookup grid, metres.
const BUCKET: f64 = 4.0;

#[derive(Clone, Debug)]
struct WPoly {
    gid: u32,
    v: [P3; 6],
    n: usize,
}

/// A planning window over one class's mesh.
#[derive(Clone, Debug)]
pub struct Window {
    class: usize,
    pitch: f64,
    margin: f64,
    polys: Vec<WPoly>,
    buckets: HashMap<(i32, i32), Vec<u32>>,
    cells: HashMap<(i32, i32), (u32, u8)>,
    grounds: Vec<(f64, u32)>,
    /// Cell lookups that were not cached.
    pub lookups: u64,
}

impl Window {
    /// A window over polygons `gids` of class index `ci` (each polygon once, any order), for lattice `pitch`, with a
    /// containment `margin` in metres. Polygons the cost model forbids are left out.
    pub fn new(w: &World<'_>, ci: usize, gids: &[u32], pitch: f64, margin: f64, cost: &dyn CostModel) -> Self {
        let m = &w.meshes[ci];
        let mut sorted: Vec<u32> = gids.to_vec();
        sorted.sort_unstable();
        sorted.dedup();
        let mut polys = Vec::with_capacity(sorted.len());
        let mut buckets: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for gid in sorted {
            if !m.is_live(gid) {
                continue;
            }
            let Some((poly, t, _)) = poly_rec(w, m, gid) else { continue };
            if cost.poly(poly.area, poly.flags, poly.part).is_none() {
                continue;
            }
            let g = m.poly_geo(&t, &poly);
            let k = polys.len() as u32;
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for v in g.verts() {
                for a in 0..2 {
                    lo[a] = lo[a].min(v[a]);
                    hi[a] = hi[a].max(v[a]);
                }
            }
            let b0 = (((lo[0] - margin) / BUCKET).floor() as i32, ((lo[1] - margin) / BUCKET).floor() as i32);
            let b1 = (((hi[0] + margin) / BUCKET).floor() as i32, ((hi[1] + margin) / BUCKET).floor() as i32);
            for by in b0.1..=b1.1 {
                for bx in b0.0..=b1.0 {
                    buckets.entry((bx, by)).or_default().push(k);
                }
            }
            polys.push(WPoly { gid, v: g.v, n: g.n });
        }
        Self { class: ci, pitch, margin, polys, buckets, cells: HashMap::new(), grounds: Vec::new(), lookups: 0 }
    }

    /// Every polygon over (or within the margin of) plan point (x, y): (ground height, polygon id), in window order.
    fn hits(&self, w: &World<'_>, x: f64, y: f64, out: &mut Vec<(f64, u32)>) {
        let key = ((x / BUCKET).floor() as i32, (y / BUCKET).floor() as i32);
        let m = &w.meshes[self.class];
        let Some(list) = self.buckets.get(&key) else { return };
        let q = [x, y, 0.0];
        for &k in list {
            let p = &self.polys[k as usize];
            let g = crate::mesh::PolyGeo { v: p.v, n: p.n };
            let (hx, hy) = if inside_xy(&p.v[..p.n], q, 1e-9) {
                (x, y)
            } else if self.margin > 0.0 {
                let (b, d2, _) = closest_on_boundary(&g, q);
                if d2 > self.margin * self.margin {
                    continue;
                }
                (b[0], b[1])
            } else {
                continue;
            };
            let Some((_, t, pi)) = poly_rec(w, m, p.gid) else { continue };
            out.push((m.poly_height(&t, pi, &g, hx, hy), p.gid));
        }
    }

    /// Polygons in the window.
    pub fn poly_count(&self) -> usize {
        self.polys.len()
    }

    /// The polygon ids in the window, ascending.
    pub fn gids(&self) -> Vec<u32> {
        self.polys.iter().map(|p| p.gid).collect()
    }

    fn layers(&mut self, w: &World<'_>, i: i32, j: i32) -> (u32, u8) {
        if let Some(&e) = self.cells.get(&(i, j)) {
            return e;
        }
        self.lookups += 1;
        let (x, y) = (i as f64 * self.pitch, j as f64 * self.pitch);
        let first = self.grounds.len() as u32;
        let mut hits = std::mem::take(&mut self.grounds);
        self.hits(w, x, y, &mut hits);
        self.grounds = hits;
        let n = (self.grounds.len() as u32 - first).min(255) as u8;
        self.cells.insert((i, j), (first, n));
        (first, n)
    }

    /// The lowest and highest ground of cell (i, j) over all its layers, or `None` without ground.
    pub fn any_ground(&mut self, w: &World<'_>, i: i32, j: i32) -> Option<(f64, f64)> {
        let (first, n) = self.layers(w, i, j);
        let g = &self.grounds[first as usize..first as usize + n as usize];
        (!g.is_empty())
            .then(|| g.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(z, _)| (lo.min(z), hi.max(z))))
    }

    /// The ground of cell (i, j) nearest `zref` within `dy` (rsnvhybrid `cell_ground`), or `None`.
    pub fn ground(&mut self, w: &World<'_>, i: i32, j: i32, zref: f64, dy: f64) -> Option<f64> {
        let (first, n) = self.layers(w, i, j);
        let mut best: Option<(f64, u32, f64)> = None;
        for &(z, gid) in &self.grounds[first as usize..first as usize + n as usize] {
            let d = (z - zref).abs();
            if d <= dy && best.is_none_or(|b| d < b.0 || (d == b.0 && gid < b.1)) {
                best = Some((d, gid, z));
            }
        }
        best.map(|b| b.2)
    }

    /// The polygon under cell (i, j) nearest `zref` within `dy`.
    pub fn poly_at(&mut self, w: &World<'_>, i: i32, j: i32, zref: f64, dy: f64) -> Option<u32> {
        let (first, n) = self.layers(w, i, j);
        let mut best: Option<(f64, u32)> = None;
        for &(z, gid) in &self.grounds[first as usize..first as usize + n as usize] {
            let d = (z - zref).abs();
            if d <= dy && best.is_none_or(|b| d < b.0 || (d == b.0 && gid < b.1)) {
                best = Some((d, gid));
            }
        }
        best.map(|b| b.1)
    }

    /// The ground at an arbitrary plan point (x, y) nearest `zref` within `dy`: the point itself, not its cell
    /// (for analytic curves, whose samples are tested where they are).
    pub fn ground_at(&self, w: &World<'_>, x: f64, y: f64, zref: f64, dy: f64) -> Option<f64> {
        let mut hits = Vec::new();
        self.hits(w, x, y, &mut hits);
        let mut best: Option<(f64, u32, f64)> = None;
        for (z, gid) in hits {
            let d = (z - zref).abs();
            if d <= dy && best.is_none_or(|b| d < b.0 || (d == b.0 && gid < b.1)) {
                best = Some((d, gid, z));
            }
        }
        best.map(|b| b.2)
    }
}

/// The polygons of `seed` plus `rings` rings of neighbours through shared edges and tile portals (no off-mesh
/// links: vehicles use none), in first-reached order.
pub fn grow(w: &World<'_>, ci: usize, seed: &[u32], rings: usize) -> Vec<u32> {
    let m = &w.meshes[ci];
    let mut seen: std::collections::HashSet<u32> = seed.iter().copied().collect();
    let mut out: Vec<u32> = Vec::new();
    for &g in seed {
        if !out.contains(&g) {
            out.push(g);
        }
    }
    let mut frontier: Vec<u32> = out.clone();
    for _ in 0..rings {
        let mut next = Vec::new();
        for &g in &frontier {
            if !m.is_live(g) {
                continue;
            }
            for c in m.conns_of(g).1 {
                if c.is_link() {
                    continue;
                }
                if seen.insert(c.to) {
                    next.push(c.to);
                    out.push(c.to);
                }
            }
        }
        frontier = next;
    }
    out
}
