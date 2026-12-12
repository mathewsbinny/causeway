//! Navmesh boundary queries for local steering (round CW10): the wall segments near a point (polygon edges, or parts
//! of edges, with no connection a mover may take: ORCA's static obstacles, docs/explanation/techniques.md 3.9), a
//! polygon's area / flags (posture: crouch-only and prone-only polygons), and the state of breach parts.
//!
//! Additive to the CW3 queries: nothing here changes a search. Deterministic (candidate order, then edge order).

use crate::cost::CostModel;
use crate::geom::{P3, lerp, seg_t_xy};
use crate::query::{candidates, poly_rec};
use crate::{AgentClassId, PolyRef, QueryError, Vec3, World, to32, to64};

/// A navmesh boundary segment: the walkable side lies to the left of `a -> b` seen from above (the polygon's
/// counter-clockwise order), so the wall's outward normal (from the mesh into the wall) is `(dy, -dx)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallSegment {
    /// Start.
    pub a: Vec3,
    /// End.
    pub b: Vec3,
    /// The polygon whose edge it is.
    pub poly: PolyRef,
}

/// A polygon's surface attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolyAttrs {
    /// Area id.
    pub area: u8,
    /// Flags (`POLY_STAND`, `POLY_CROUCH`, `POLY_PRONE` ...).
    pub flags: u16,
    /// Destructible part index (`0xFFFF`: none).
    pub part: u16,
}

impl World<'_> {
    /// The boundary segments within `radius` metres in plan (and `dz` in height) of `p`, for class `class` under
    /// cost model `cost` (an edge into a polygon the model forbids is a wall too). Off-mesh links are not walls'
    /// gaps: a ladder foot is still bounded by its edges. Segments come nearest polygon first (ties by id), then by
    /// edge; each is clipped to the part of its edge not covered by a connection. `out` is cleared first.
    pub fn boundary_segments(
        &self,
        class: AgentClassId,
        p: Vec3,
        radius: f32,
        dz: f32,
        cost: &dyn CostModel,
        out: &mut Vec<WallSegment>,
    ) -> Result<(), QueryError> {
        out.clear();
        let ci = self.class_index(class)?;
        let m = &self.meshes[ci];
        let q = to64(p);
        let r = radius as f64;
        let mut cands = Vec::new();
        candidates(self, ci, q, [r, r, dz as f64], &mut cands);
        let mut cover: Vec<(f64, f64)> = Vec::new();
        for c in &cands {
            let Some((poly, t, _)) = poly_rec(self, m, c.gid) else { continue };
            let g = m.poly_geo(&t, &poly);
            let (_, conns) = m.conns_of(c.gid);
            for e in 0..g.n {
                let (a, b) = (g.v[e], g.v[(e + 1) % g.n]);
                cover.clear();
                for k in conns.iter().filter(|k| !k.is_link() && k.edge as usize == e) {
                    if k.dir & crate::mesh::FWD == 0 {
                        continue;
                    }
                    let open =
                        poly_rec(self, m, k.to).is_some_and(|(o, _, _)| cost.poly(o.area, o.flags, o.part).is_some());
                    if !open {
                        continue;
                    }
                    let (t0, t1) = (seg_t_xy(k.right, a, b), seg_t_xy(k.left, a, b));
                    cover.push((t0.min(t1), t0.max(t1)));
                }
                cover.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.total_cmp(&y.1)));
                // The uncovered parts of [0, 1].
                let mut from = 0.0f64;
                let emit = |t0: f64, t1: f64, out: &mut Vec<WallSegment>| {
                    if t1 - t0 <= 1e-6 {
                        return;
                    }
                    let (sa, sb) = (lerp(a, b, t0), lerp(a, b, t1));
                    if seg_dist2_xy(q, sa, sb) <= r * r {
                        out.push(WallSegment {
                            a: to32(sa),
                            b: to32(sb),
                            poly: PolyRef { class: ci as u16, id: c.gid },
                        });
                    }
                };
                for &(c0, c1) in &cover {
                    if c0 > from {
                        emit(from, c0, out);
                    }
                    from = from.max(c1);
                }
                if from < 1.0 {
                    emit(from, 1.0, out);
                }
            }
        }
        Ok(())
    }

    /// A polygon's area, flags and part (`None` for a stale reference).
    pub fn poly_attrs(&self, p: PolyRef) -> Option<PolyAttrs> {
        let m = self.meshes.get(p.class as usize)?;
        if !m.is_live(p.id) {
            return None;
        }
        poly_rec(self, m, p.id).map(|(q, _, _)| PolyAttrs { area: q.area, flags: q.flags, part: q.part })
    }

    /// Whether a destructible part (index into `PART`) is marked breached ([`World::set_breached`]).
    pub fn is_breached(&self, part: u32) -> bool {
        self.breached.contains(&part)
    }

    /// Whether a door / gate link is open (not marked closed by [`World::set_door`]).
    pub fn is_door_open(&self, door: u32) -> bool {
        !self.closed_doors.contains(&door)
    }
}

fn seg_dist2_xy(p: P3, a: P3, b: P3) -> f64 {
    let t = seg_t_xy(p, a, b);
    let c = lerp(a, b, t);
    let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
    dx * dx + dy * dy
}
