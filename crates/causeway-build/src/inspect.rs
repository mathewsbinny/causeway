//! Inspecting a baked `.cwnav` per class: polygons in world space, connectivity (shared edges, tile portals matched
//! by overlap, active off-mesh links), islands and walkable area. Used by the tests and the golden summary; the run
//! time's queries (paths, nearest, raycasts) are round CW3.

use causeway_format::nav::{LINK_INACTIVE, LinkKind, NEI_NONE, NEI_PORTAL, NavTileView, NavView};
use causeway_format::{AgentClass, TileKey};

/// A polygon in world space.
#[derive(Clone, Debug, PartialEq)]
pub struct WPoly {
    /// Tile key.
    pub key: TileKey,
    /// Index inside the tile.
    pub index: usize,
    /// Corners, world metres, counter-clockwise from above.
    pub verts: Vec<[f64; 3]>,
    /// Corners in global cells (x, y) and the class's cell heights (z).
    pub cells: Vec<[i64; 3]>,
    /// Area id.
    pub area: u8,
    /// Flags.
    pub flags: u16,
    /// Part tag.
    pub part: u16,
}

/// An off-mesh link in world space: (a, b, radius m, kind, flags, reference).
pub type WLink = ([f64; 3], [f64; 3], f64, u8, u8, u32);

/// One class's navmesh as a graph.
#[derive(Clone, Debug)]
pub struct NavGraph {
    /// The class.
    pub class: AgentClass,
    /// Polygons, tiles in file order.
    pub polys: Vec<WPoly>,
    /// Off-mesh links in world space: (a, b, radius m, kind, flags, reference).
    pub links: Vec<WLink>,
    parent: Vec<usize>,
}

fn find(p: &mut [usize], mut i: usize) -> usize {
    while p[i] != i {
        p[i] = p[p[i]];
        i = p[i];
    }
    i
}

fn union(p: &mut [usize], a: usize, b: usize) {
    let (a, b) = (find(p, a), find(p, b));
    if a != b {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        p[hi] = lo;
    }
}

impl NavGraph {
    /// The graph of class `class` (`with_links`: join polygons through active off-mesh links).
    pub fn new(v: &NavView<'_>, class: u16, with_links: bool) -> Option<Self> {
        let c = v.classes.iter().find(|c| c.id == class)?;
        let (cs, ch) = (c.cell_mm as f64 / 1000.0, c.cell_h_mm as f64 / 1000.0);
        let t = c.tile_cells as i64;
        let mut polys = Vec::new();
        let mut links = Vec::new();
        let mut first: Vec<(TileKey, usize)> = Vec::new();
        let mut portal_edges: Vec<(usize, usize, u16)> = Vec::new();
        let mut inner: Vec<(usize, usize)> = Vec::new();
        for r in v.tiles.iter() {
            let Ok(tv) = NavTileView::parse(r.stored) else { continue };
            let h = tv.header;
            if h.class != class {
                continue;
            }
            let base = polys.len();
            first.push((r.key, base));
            let w = |x: i64, y: i64, z: i64| {
                [
                    c.origin_mm[0] as f64 / 1000.0 + x as f64 * cs,
                    c.origin_mm[1] as f64 / 1000.0 + y as f64 * cs,
                    c.origin_mm[2] as f64 / 1000.0 + z as f64 * ch,
                ]
            };
            for (i, p) in tv.polys.iter().enumerate() {
                let n = p.vert_count as usize;
                let cells: Vec<[i64; 3]> = p.verts[..n]
                    .iter()
                    .map(|&k| tv.verts.get(k as usize).unwrap_or([0; 3]))
                    .map(|q| {
                        [h.tx as i64 * t + q[0] as i64, h.ty as i64 * t + q[1] as i64, h.origin_z as i64 + q[2] as i64]
                    })
                    .collect();
                let verts = cells.iter().map(|q| w(q[0], q[1], q[2])).collect();
                for (e, &nb) in p.neis[..n].iter().enumerate() {
                    if nb & NEI_PORTAL != 0 {
                        portal_edges.push((base + i, e, nb & 7));
                    } else if nb != NEI_NONE {
                        inner.push((base + i, base + nb as usize - 1));
                    }
                }
                polys.push(WPoly { key: r.key, index: i, verts, cells, area: p.area, flags: p.flags, part: p.part });
            }
            for l in tv.links.iter() {
                let e = |q: [i32; 3]| {
                    w(h.tx as i64 * t + q[0] as i64, h.ty as i64 * t + q[1] as i64, h.origin_z as i64 + q[2] as i64)
                };
                links.push((e(l.a), e(l.b), l.radius as f64 * cs, l.kind, l.flags, l.reference));
            }
        }
        let mut parent: Vec<usize> = (0..polys.len()).collect();
        for (a, b) in inner {
            union(&mut parent, a, b);
        }
        // Portals: an edge on side s of a tile meets an edge on the opposite side of the neighbour along the same
        // grid line with an overlapping span and heights within a step.
        let climb = c.step_mm as f64 / 1000.0 + 2.0 * ch;
        let seg = |pi: usize, e: usize| {
            let p: &WPoly = &polys[pi];
            let n = p.cells.len();
            (p.cells[e], p.cells[(e + 1) % n], p.verts[e][2], p.verts[(e + 1) % n][2])
        };
        let mut joins = Vec::new();
        for (i, &(pa, ea, sa)) in portal_edges.iter().enumerate() {
            for &(pb, eb, sb) in &portal_edges[i + 1..] {
                if (sa + 2) % 4 != sb {
                    continue;
                }
                let (a0, a1, za0, za1) = seg(pa, ea);
                let (b0, b1, zb0, zb1) = seg(pb, eb);
                let axis = if sa % 2 == 0 { 0 } else { 1 };
                let along = 1 - axis;
                if a0[axis] != b0[axis] {
                    continue;
                }
                let (alo, ahi) = (a0[along].min(a1[along]), a0[along].max(a1[along]));
                let (blo, bhi) = (b0[along].min(b1[along]), b0[along].max(b1[along]));
                let (lo, hi) = (alo.max(blo), ahi.min(bhi));
                if hi <= lo {
                    continue;
                }
                let mid = (lo + hi) as f64 / 2.0;
                let zat = |p0: [i64; 3], p1: [i64; 3], z0: f64, z1: f64| {
                    let d = (p1[along] - p0[along]) as f64;
                    if d == 0.0 { z0 } else { z0 + (z1 - z0) * (mid - p0[along] as f64) / d }
                };
                if (zat(a0, a1, za0, za1) - zat(b0, b1, zb0, zb1)).abs() <= climb {
                    joins.push((pa, pb));
                }
            }
        }
        for (a, b) in joins {
            union(&mut parent, a, b);
        }
        let mut g = Self { class: c, polys, links, parent };
        if with_links {
            let tol = 0.5 + 2.0 * ch;
            let pairs: Vec<(usize, usize)> = g
                .links
                .iter()
                .filter(|l| l.4 & LINK_INACTIVE == 0)
                .filter_map(|l| Some((g.nearest(l.0, l.2 + cs * 2.0, tol)?, g.nearest(l.1, l.2 + cs * 2.0, tol)?)))
                .collect();
            for (a, b) in pairs {
                union(&mut g.parent, a, b);
            }
        }
        Some(g)
    }

    /// The polygon's height at (x, y): on the fan triangle that holds the point, else the mean of its corners.
    pub fn height_at(p: &WPoly, x: f64, y: f64) -> f64 {
        let v = &p.verts;
        for k in 1..v.len() - 1 {
            let (a, b, c) = (v[0], v[k], v[k + 1]);
            let d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            if d.abs() < 1e-12 {
                continue;
            }
            let wb = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / d;
            let wc = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / d;
            if wb >= -1e-9 && wc >= -1e-9 && wb + wc <= 1.0 + 1e-9 {
                return a[2] + wb * (b[2] - a[2]) + wc * (c[2] - a[2]);
            }
        }
        v.iter().map(|q| q[2]).sum::<f64>() / v.len() as f64
    }

    fn dist2d(p: &WPoly, x: f64, y: f64) -> f64 {
        let n = p.verts.len();
        let mut inside = true;
        let mut best = f64::INFINITY;
        for e in 0..n {
            let (a, b) = (p.verts[e], p.verts[(e + 1) % n]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            if dx * (y - a[1]) - dy * (x - a[0]) < -1e-9 {
                inside = false;
            }
            let l = dx * dx + dy * dy;
            let t = if l > 0.0 { (((x - a[0]) * dx + (y - a[1]) * dy) / l).clamp(0.0, 1.0) } else { 0.0 };
            let (ex, ey) = (a[0] + t * dx - x, a[1] + t * dy - y);
            best = best.min((ex * ex + ey * ey).sqrt());
        }
        if inside { 0.0 } else { best }
    }

    /// The polygon nearest to a point: within `r` metres in plan and `dz` metres of its mean height.
    pub fn nearest(&self, q: [f64; 3], r: f64, dz: f64) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for (i, p) in self.polys.iter().enumerate() {
            let hz = (Self::height_at(p, q[0], q[1]) - q[2]).abs();
            if hz > dz {
                continue;
            }
            let d = Self::dist2d(p, q[0], q[1]);
            if d > r {
                continue;
            }
            let score = d * 10.0 + hz;
            if best.is_none_or(|(s, _)| score < s) {
                best = Some((score, i));
            }
        }
        best.map(|b| b.1)
    }

    /// The polygon containing a point in plan, nearest in height (within `dz`).
    pub fn locate(&self, q: [f32; 3], dz: f64) -> Option<usize> {
        self.nearest([q[0] as f64, q[1] as f64, q[2] as f64], 1e-6, dz)
    }

    /// Whether two polygons are connected.
    pub fn connected(&mut self, a: usize, b: usize) -> bool {
        find(&mut self.parent, a) == find(&mut self.parent, b)
    }

    /// Connected groups of polygons.
    pub fn islands(&mut self) -> usize {
        (0..self.polys.len()).filter(|&i| find(&mut self.parent, i) == i).count()
    }

    /// Each polygon's island: the index of its group's first polygon (round CW14's botmeasure).
    pub fn island_roots(&mut self) -> Vec<usize> {
        (0..self.polys.len()).map(|i| find(&mut self.parent, i)).collect()
    }

    /// Twice a polygon's area in square cells (exact).
    fn twice_cells(p: &WPoly) -> i128 {
        let n = p.cells.len();
        (0..n)
            .map(|i| {
                let (a, b) = (p.cells[i], p.cells[(i + 1) % n]);
                a[0] as i128 * b[1] as i128 - b[0] as i128 * a[1] as i128
            })
            .sum::<i128>()
    }

    /// One polygon's area in square millimetres (exact, from the cell coordinates).
    pub fn poly_area_mm2(&self, i: usize) -> u64 {
        let cell2 = self.class.cell_mm as i128 * self.class.cell_mm as i128;
        self.polys.get(i).map_or(0, |p| (Self::twice_cells(p) * cell2 / 2) as u64)
    }

    /// Walkable area in square millimetres (exact, from the cell coordinates).
    pub fn area_mm2(&self) -> u64 {
        let cell2 = self.class.cell_mm as i128 * self.class.cell_mm as i128;
        let twice: i128 = self.polys.iter().map(Self::twice_cells).sum();
        (twice * cell2 / 2) as u64
    }

    /// One summary line: `<class>:polys=..,area_m2=..,islands=..,links=<kind>:<n>/..`.
    pub fn summary(&mut self) -> String {
        let mut kinds: Vec<(String, usize)> = Vec::new();
        for l in &self.links {
            let k = LinkKind::from_u8(l.3).map_or("?", |k| k.name()).to_string();
            match kinds.iter_mut().find(|(n, _)| *n == k) {
                Some((_, c)) => *c += 1,
                None => kinds.push((k, 1)),
            }
        }
        kinds.sort();
        let links: Vec<String> = kinds.iter().map(|(k, n)| format!("{k}:{n}")).collect();
        let a = self.area_mm2();
        format!(
            "{}:polys={},area_m2={}.{:02},islands={},links={}",
            self.class.name_str(),
            self.polys.len(),
            a / 1_000_000,
            (a % 1_000_000) / 10_000,
            self.islands(),
            if links.is_empty() { "-".to_string() } else { links.join("/") }
        )
    }
}

/// Summary lines of every class that has tiles, in class-id order.
pub fn summary(v: &NavView<'_>) -> Vec<String> {
    let mut ids: Vec<u16> = v.classes.iter().map(|c| c.id).collect();
    ids.sort_unstable();
    ids.into_iter()
        .filter_map(|id| NavGraph::new(v, id, true))
        .filter(|g| !g.polys.is_empty() || !g.links.is_empty())
        .map(|mut g| g.summary())
        .collect()
}
