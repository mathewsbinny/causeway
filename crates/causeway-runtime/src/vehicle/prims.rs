//! The motion primitives of a kind: rsnvhybrid's `table` / `_sweep` ported.
//!
//! Lattice frame: cell (I, J) has its centre at (I x pitch, J x pitch) in world plan coordinates (x, y); heading h
//! of H points along (sin a, cos a) with a = 2 pi h / H (rsnav's atan2(dx, dz) convention: h = 0 is +Y, headings
//! increase clockwise seen from above). A primitive leaves a cell at heading h, either straight on or as an arc of the
//! kind's turning radius that turns one heading, forward or (at the reverse cost factor) backward; pivoting kinds
//! also turn one heading on the spot. Each primitive lists the cells it sweeps (its centre line every quarter cell,
//! with the end, first; then the points `reach` ahead of and behind the centre along the heading there), relative to
//! the start cell.

use super::classes::KindSpec;
use super::fmath::{TWO_PI, sin_cos};

/// One motion primitive out of a heading.
#[derive(Clone, Debug, PartialEq)]
pub struct Prim {
    /// End cell, relative to the start cell.
    pub di: i32,
    /// End cell, relative.
    pub dj: i32,
    /// End heading.
    pub h_end: u16,
    /// +1 forward, -1 reverse.
    pub dir: i8,
    /// +1 / -1 one heading clockwise / counter-clockwise (in the direction of travel's sense, as rsnav), 0 straight.
    pub turn: i8,
    /// A pivot turn on the spot.
    pub pivot: bool,
    /// Cost, 1/16 m (reverse factor applied).
    pub cost: u32,
    /// Swept cells, relative: the centre line's (and the end) first.
    pub cells: Vec<(i32, i32)>,
    /// How many of `cells` are the centre line's.
    pub n_centre: usize,
    /// Path length, metres (0 for pivots).
    pub length: f64,
}

/// The primitives of a kind, per start heading.
#[derive(Clone, Debug, PartialEq)]
pub struct PrimTable {
    /// The kind.
    pub spec: KindSpec,
    /// `per_heading[h]`: the primitives leaving heading h, in rsnav's order (forward straight, forward arcs, reverse
    /// straight, reverse arcs, then pivots).
    pub per_heading: Vec<Vec<Prim>>,
}

#[inline]
fn round_i(v: f64) -> i32 {
    // Python's round() is half-to-even; ties do not occur on these arcs (irrational positions), so half away from
    // zero gives the same cells.
    v.round() as i32
}

/// Points (x, y) in cells swept by a move (rsnvhybrid `_sweep`): per sub-step the centre, then `reach` ahead and
/// behind along the heading there.
fn sweep(spec: &KindSpec, theta0: f64, direction: i8, turn: i8, length: f64, n_sub: usize) -> Vec<(f64, f64)> {
    let (r, pitch, reach) = (spec.radius, spec.pitch, spec.reach);
    let d = direction as f64;
    let (s0, c0) = sin_cos(theta0);
    let mut points = Vec::with_capacity(n_sub * 3);
    for k in 1..=n_sub {
        let t = length * k as f64 / n_sub as f64;
        let (theta, x, z) = if turn == 0 || r == 0.0 {
            (theta0, d * t * s0, d * t * c0)
        } else {
            let s = turn as f64;
            let theta = theta0 + d * s * t / r;
            let (st, ct) = sin_cos(theta);
            let k = r / (d * s);
            (theta, d * k * (c0 - ct), d * k * (st - s0))
        };
        let (st, ct) = sin_cos(theta);
        for offset in [0.0, reach, -reach] {
            points.push(((x + offset * st) / pitch, (z + offset * ct) / pitch));
        }
    }
    points
}

impl PrimTable {
    /// The primitives of a kind (rsnvhybrid `table`).
    pub fn new(spec: KindSpec) -> Self {
        let h_n = spec.headings as usize;
        let (pitch, r) = (spec.pitch, spec.radius);
        // One heading's turn (or a straight step for pivoting kinds).
        let arc = (if r > 0.0 { r } else { 2.0 * pitch }) * TWO_PI / h_n as f64;
        let mut per_heading = Vec::with_capacity(h_n);
        for h in 0..h_n {
            let theta = TWO_PI * h as f64 / h_n as f64;
            let mut prims = Vec::new();
            let moves: &[(i8, i8)] =
                if r > 0.0 { &[(1, 0), (1, 1), (1, -1), (-1, 0), (-1, 1), (-1, -1)] } else { &[(1, 0), (-1, 0)] };
            for &(direction, turn) in moves {
                if direction < 0 && !spec.may_reverse {
                    continue;
                }
                let length = arc;
                let n_sub = 4usize.max((length / pitch * 4.0).ceil() as usize);
                let points = sweep(&spec, theta, direction, turn, length, n_sub);
                let (ex, ez) = points[points.len() - 3];
                let (di, dj) = (round_i(ex), round_i(ez));
                let h_end = (h as i32 + direction as i32 * turn as i32).rem_euclid(h_n as i32) as u16;
                let mut cells: Vec<(i32, i32)> = Vec::new();
                for p in points.iter().step_by(3) {
                    let c = (round_i(p.0), round_i(p.1));
                    if c != (0, 0) && !cells.contains(&c) {
                        cells.push(c);
                    }
                }
                if !cells.contains(&(di, dj)) {
                    cells.push((di, dj));
                }
                let n_centre = cells.len();
                for (k, p) in points.iter().enumerate() {
                    if k % 3 == 0 {
                        continue;
                    }
                    let c = (round_i(p.0), round_i(p.1));
                    if c != (0, 0) && !cells.contains(&c) {
                        cells.push(c);
                    }
                }
                let mut cost = (length * 16.0).round() as u32;
                if direction < 0 {
                    cost = (cost * spec.reverse) >> 8;
                }
                prims.push(Prim { di, dj, h_end, dir: direction, turn, pivot: false, cost, cells, n_centre, length });
            }
            if spec.pivot > 0 {
                for turn in [1i8, -1] {
                    let mut cells = Vec::new();
                    for offset in [spec.reach, -spec.reach] {
                        for angle in
                            [theta + turn as f64 * TWO_PI / h_n as f64 / 2.0, theta + turn as f64 * TWO_PI / h_n as f64]
                        {
                            let (sa, ca) = sin_cos(angle);
                            let c = (round_i(offset * sa / pitch), round_i(offset * ca / pitch));
                            if c != (0, 0) && !cells.contains(&c) {
                                cells.push(c);
                            }
                        }
                    }
                    let h_end = (h as i32 + turn as i32).rem_euclid(h_n as i32) as u16;
                    prims.push(Prim {
                        di: 0,
                        dj: 0,
                        h_end,
                        dir: 1,
                        turn,
                        pivot: true,
                        cost: spec.pivot,
                        cells,
                        n_centre: 0,
                        length: 0.0,
                    });
                }
            }
            per_heading.push(prims);
        }
        Self { spec, per_heading }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_table_matches_rsnvhybrid() {
        let t = PrimTable::new(KindSpec::CAR);
        assert_eq!(t.per_heading.len(), 16);
        // Heading 0 (+Y): forward straight 1.767 m -> 2 cells of 0.8 m; cost round(1.767 * 16) = 28; reverse x2.
        let p = &t.per_heading[0];
        assert_eq!(p.len(), 6);
        assert_eq!((p[0].di, p[0].dj, p[0].h_end, p[0].cost), (0, 2, 0, 28));
        assert_eq!((p[3].di, p[3].dj, p[3].h_end, p[3].cost), (0, -2, 0, 56));
        // Forward arc turning clockwise: ends right of the straight end, heading 1.
        assert_eq!((p[1].dj, p[1].h_end), (2, 1));
        assert!(p[1].di >= 0);
        assert_eq!(p[2].h_end, 15);
        // Symmetry: heading 4 (+X) forward straight -> (2, 0).
        assert_eq!((t.per_heading[4][0].di, t.per_heading[4][0].dj), (2, 0));
    }

    #[test]
    fn tracked_table_pivots() {
        let t = PrimTable::new(KindSpec::TRACKED);
        let p = &t.per_heading[0];
        assert_eq!(p.len(), 4);
        assert!(p[2].pivot && p[2].h_end == 1 && p[2].cost == 24);
        assert!(p[3].pivot && p[3].h_end == 15);
        // Straight steps of 2 x pitch x 2 pi / 16 = 0.628 m: one cell.
        assert_eq!((p[0].di, p[0].dj), (0, 1));
        let fwd_only = PrimTable::new(KindSpec { may_reverse: false, ..KindSpec::CAR });
        assert!(fwd_only.per_heading.iter().all(|v| v.len() == 3 && v.iter().all(|p| p.dir == 1)));
    }
}
