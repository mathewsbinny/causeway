//! Analytic curves between two poses: Reeds-Shepp (Reeds and Shepp 1990: shortest forward / backward paths of a car
//! with a minimum turning radius, the 48 words in 18 families plus their time-flip and reflection symmetries),
//! Dubins (Dubins 1957: forward only, 6 words) and the pivot curve of tracked vehicles (turn on the spot, drive
//! straight, turn on the spot).
//!
//! Poses here are (x, y, yaw) with yaw counter-clockwise from +X. Every candidate word is integrated and kept only
//! if it ends on the goal (within 1e-6 of the radius), so a word whose formula has no solution can never produce a
//! wrong curve. All trigonometry is [`super::fmath`]'s, so curves are identical on x86_64 and i686.

use super::fmath::{HALF_PI, PI, TWO_PI, acos, asin, atan2, sin_cos, wrap_pi};

/// One piece of a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seg {
    /// Arc turning left (counter-clockwise), signed length in radians of turn (negative: backward).
    L(f64),
    /// Arc turning right, signed radians (negative: backward).
    R(f64),
    /// Straight, signed length in radius units (negative: backward).
    S(f64),
    /// Turn on the spot, signed radians (counter-clockwise positive).
    Pivot(f64),
}

impl Seg {
    /// The path length in radius units (0 for a pivot).
    pub fn len(&self) -> f64 {
        match *self {
            Seg::L(v) | Seg::R(v) | Seg::S(v) => v.abs(),
            Seg::Pivot(_) => 0.0,
        }
    }
    /// +1 forward, -1 backward (pivots count as forward).
    pub fn dir(&self) -> i8 {
        match *self {
            Seg::L(v) | Seg::R(v) | Seg::S(v) if v < 0.0 => -1,
            _ => 1,
        }
    }
}

/// A curve: pieces and the radius they are scaled by.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    /// Pieces, in order (zero-length pieces dropped).
    pub segs: Vec<Seg>,
    /// Turning radius, metres (1 for pivot curves: their straights are in metres).
    pub radius: f64,
}

impl Curve {
    /// Path length, metres.
    pub fn length(&self) -> f64 {
        self.segs.iter().map(|s| s.len()).sum::<f64>() * self.radius
    }
    /// Number of direction changes (cusps) along the curve.
    pub fn cusps(&self) -> usize {
        let dirs: Vec<i8> = self.segs.iter().filter(|s| s.len() > 0.0).map(|s| s.dir()).collect();
        dirs.windows(2).filter(|w| w[0] != w[1]).count()
    }
}

/// A sample along a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePoint {
    /// World position (plan).
    pub x: f64,
    /// World position (plan).
    pub y: f64,
    /// Yaw, counter-clockwise from +X.
    pub yaw: f64,
    /// +1 forward, -1 backward.
    pub dir: i8,
    /// Signed curvature, 1/m (left positive); for pivots, infinite curvature is reported as `f64::INFINITY`.
    pub curvature: f64,
    /// Distance along the curve from its start, metres.
    pub s: f64,
}

const ZERO: f64 = 10.0 * f64::EPSILON;

fn polar(x: f64, y: f64) -> (f64, f64) {
    ((x * x + y * y).sqrt(), atan2(y, x))
}

fn mod2pi(x: f64) -> f64 {
    wrap_pi(x)
}

fn tau_omega(u: f64, v: f64, xi: f64, eta: f64, phi: f64) -> (f64, f64) {
    let delta = mod2pi(u - v);
    let (su, cu) = sin_cos(u);
    let (sd, cd) = sin_cos(delta);
    let (_, cv) = sin_cos(v);
    let a = su - sd;
    let b = cu - cd - 1.0;
    let t1 = atan2(eta * a - xi * b, xi * a + eta * b);
    let t2 = 2.0 * (cd - cv - cu) + 3.0;
    let tau = if t2 < 0.0 { mod2pi(t1 + PI) } else { mod2pi(t1) };
    (tau, mod2pi(tau - u + v - phi))
}

// Formula 8.1: L+ S+ L+.
fn lp_sp_lp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (u, t) = polar(x - sp, y - 1.0 + cp);
    if t >= -ZERO {
        let v = mod2pi(phi - t);
        if v >= -ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.2: L+ S+ R+.
fn lp_sp_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (u1, t1) = polar(x + sp, y - 1.0 - cp);
    let u1 = u1 * u1;
    if u1 >= 4.0 {
        let u = (u1 - 4.0).sqrt();
        let theta = atan2(2.0, u);
        let t = mod2pi(t1 + theta);
        let v = mod2pi(t - phi);
        if t >= -ZERO && v >= -ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.3: L+ R- L.
fn lp_rm_l(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (u1, theta) = polar(x - sp, y - 1.0 + cp);
    if u1 <= 4.0 {
        let u = -2.0 * asin(0.25 * u1);
        let t = mod2pi(theta + 0.5 * u + PI);
        let v = mod2pi(phi - t + u);
        if t >= -ZERO && u <= ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.7: L+ R+ L- R-.
fn lp_rup_lum_rm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (xi, eta) = (x + sp, y - 1.0 - cp);
    let rho = 0.25 * (2.0 + (xi * xi + eta * eta).sqrt());
    if rho <= 1.0 {
        let u = acos(rho);
        let (t, v) = tau_omega(u, -u, xi, eta, phi);
        if t >= -ZERO && v <= ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.8: L+ R- L- R+.
fn lp_rum_lum_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (xi, eta) = (x + sp, y - 1.0 - cp);
    let rho = (20.0 - xi * xi - eta * eta) / 16.0;
    if (0.0..=1.0).contains(&rho) {
        let u = -acos(rho);
        if u >= -HALF_PI {
            let (t, v) = tau_omega(u, u, xi, eta, phi);
            if t >= -ZERO && v >= -ZERO {
                return Some((t, u, v));
            }
        }
    }
    None
}

// Formula 8.9 (first part): L+ R- S- L-.
fn lp_rm_sm_lm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (xi, eta) = (x - sp, y - 1.0 + cp);
    let (rho, theta) = polar(xi, eta);
    if rho >= 2.0 {
        let r = (rho * rho - 4.0).sqrt();
        let u = 2.0 - r;
        let t = mod2pi(theta + atan2(r, -2.0));
        let v = mod2pi(phi - HALF_PI - t);
        if t >= -ZERO && u <= ZERO && v <= ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.10 (first part): L+ R- S- R-.
fn lp_rm_sm_rm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (xi, eta) = (x + sp, y - 1.0 - cp);
    let (rho, theta) = polar(-eta, xi);
    if rho >= 2.0 {
        let t = theta;
        let u = 2.0 - rho;
        let v = mod2pi(t + HALF_PI - phi);
        if t >= -ZERO && u <= ZERO && v <= ZERO {
            return Some((t, u, v));
        }
    }
    None
}

// Formula 8.11: L+ R- S- L- R+.
fn lp_rm_s_lm_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
    let (sp, cp) = sin_cos(phi);
    let (xi, eta) = (x + sp, y - 1.0 - cp);
    let (rho, _) = polar(xi, eta);
    if rho >= 2.0 {
        let u = 4.0 - (rho * rho - 4.0).sqrt();
        if u <= ZERO {
            let t = mod2pi(atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta));
            let v = mod2pi(t - phi);
            if t >= -ZERO && v >= -ZERO {
                return Some((t, u, v));
            }
        }
    }
    None
}

#[derive(Clone, Copy)]
enum T {
    L,
    R,
    S,
}

fn word(types: &[T], lens: &[f64]) -> Vec<Seg> {
    types
        .iter()
        .zip(lens)
        .map(|(t, &v)| match t {
            T::L => Seg::L(v),
            T::R => Seg::R(v),
            T::S => Seg::S(v),
        })
        .collect()
}

/// Every Reeds-Shepp candidate word from (0, 0, 0) to (x, y, phi), radius 1 (unchecked).
fn rs_candidates(x: f64, y: f64, phi: f64) -> Vec<Vec<Seg>> {
    use T::{L, R, S};
    let mut out = Vec::new();
    // Symmetries: (x, y, phi) as is, time-flipped (-x, y, -phi; lengths negated), reflected (x, -y, -phi; L <-> R),
    // both (-x, -y, phi).
    let sym = |x: f64, y: f64, phi: f64| {
        [(x, y, phi, 1.0, false), (-x, y, -phi, -1.0, false), (x, -y, -phi, 1.0, true), (-x, -y, phi, -1.0, true)]
    };
    let swap = |ts: &[T], refl: bool| -> Vec<T> {
        ts.iter()
            .map(|t| match (t, refl) {
                (L, true) => R,
                (R, true) => L,
                (t, _) => *t,
            })
            .collect()
    };
    // CSC
    for (xx, yy, pp, k, refl) in sym(x, y, phi) {
        if let Some((t, u, v)) = lp_sp_lp(xx, yy, pp) {
            out.push(word(&swap(&[L, S, L], refl), &[k * t, k * u, k * v]));
        }
        if let Some((t, u, v)) = lp_sp_rp(xx, yy, pp) {
            out.push(word(&swap(&[L, S, R], refl), &[k * t, k * u, k * v]));
        }
    }
    // CCC, forwards and backwards
    let (sp, cp) = sin_cos(phi);
    let (xb, yb) = (x * cp + y * sp, x * sp - y * cp);
    for (xx, yy, pp, k, refl) in sym(x, y, phi) {
        if let Some((t, u, v)) = lp_rm_l(xx, yy, pp) {
            out.push(word(&swap(&[L, R, L], refl), &[k * t, k * u, k * v]));
        }
    }
    for (xx, yy, pp, k, refl) in sym(xb, yb, phi) {
        if let Some((t, u, v)) = lp_rm_l(xx, yy, pp) {
            out.push(word(&swap(&[L, R, L], refl), &[k * v, k * u, k * t]));
        }
    }
    // CCCC
    for (xx, yy, pp, k, refl) in sym(x, y, phi) {
        if let Some((t, u, v)) = lp_rup_lum_rm(xx, yy, pp) {
            out.push(word(&swap(&[L, R, L, R], refl), &[k * t, k * u, -k * u, k * v]));
        }
        if let Some((t, u, v)) = lp_rum_lum_rp(xx, yy, pp) {
            out.push(word(&swap(&[L, R, L, R], refl), &[k * t, k * u, k * u, k * v]));
        }
    }
    // CCSC and its backward form CSCC
    for (xx, yy, pp, k, refl) in sym(x, y, phi) {
        if let Some((t, u, v)) = lp_rm_sm_lm(xx, yy, pp) {
            out.push(word(&swap(&[L, R, S, L], refl), &[k * t, -k * HALF_PI, k * u, k * v]));
        }
        if let Some((t, u, v)) = lp_rm_sm_rm(xx, yy, pp) {
            out.push(word(&swap(&[L, R, S, R], refl), &[k * t, -k * HALF_PI, k * u, k * v]));
        }
    }
    for (xx, yy, pp, k, refl) in sym(xb, yb, phi) {
        if let Some((t, u, v)) = lp_rm_sm_lm(xx, yy, pp) {
            out.push(word(&swap(&[L, S, R, L], refl), &[k * v, k * u, -k * HALF_PI, k * t]));
        }
        if let Some((t, u, v)) = lp_rm_sm_rm(xx, yy, pp) {
            out.push(word(&swap(&[R, S, R, L], refl), &[k * v, k * u, -k * HALF_PI, k * t]));
        }
    }
    // CCSCC
    for (xx, yy, pp, k, refl) in sym(x, y, phi) {
        if let Some((t, u, v)) = lp_rm_s_lm_rp(xx, yy, pp) {
            out.push(word(&swap(&[L, R, S, L, R], refl), &[k * t, -k * HALF_PI, k * u, -k * HALF_PI, k * v]));
        }
    }
    out
}

/// Every Dubins candidate word from (0, 0, 0) to (x, y, phi), radius 1 (unchecked).
fn dubins_candidates(x: f64, y: f64, phi: f64) -> Vec<Vec<Seg>> {
    let d = (x * x + y * y).sqrt();
    let th = atan2(y, x);
    let a = crate::vehicle::fmath::wrap_2pi(-th);
    let b = crate::vehicle::fmath::wrap_2pi(phi - th);
    let m = crate::vehicle::fmath::wrap_2pi;
    let (sa, ca) = sin_cos(a);
    let (sb, cb) = sin_cos(b);
    let (_, cab) = sin_cos(a - b);
    let mut out = Vec::new();
    // LSL
    let p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb);
    if p2 >= 0.0 {
        let tmp = atan2(cb - ca, d + sa - sb);
        out.push(vec![Seg::L(m(tmp - a)), Seg::S(p2.sqrt()), Seg::L(m(b - tmp))]);
    }
    // RSR
    let p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa);
    if p2 >= 0.0 {
        let tmp = atan2(ca - cb, d - sa + sb);
        out.push(vec![Seg::R(m(a - tmp)), Seg::S(p2.sqrt()), Seg::R(m(tmp - b))]);
    }
    // LSR
    let p2 = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb);
    if p2 >= 0.0 {
        let p = p2.sqrt();
        let tmp = atan2(-ca - cb, d + sa + sb) - atan2(-2.0, p);
        out.push(vec![Seg::L(m(tmp - a)), Seg::S(p), Seg::R(m(tmp - b))]);
    }
    // RSL
    let p2 = -2.0 + d * d + 2.0 * cab - 2.0 * d * (sa + sb);
    if p2 >= 0.0 {
        let p = p2.sqrt();
        let tmp = atan2(ca + cb, d - sa - sb) - atan2(2.0, p);
        out.push(vec![Seg::R(m(a - tmp)), Seg::S(p), Seg::L(m(b - tmp))]);
    }
    // RLR
    let c = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0;
    if c.abs() <= 1.0 {
        let p = m(TWO_PI - acos(c));
        let t = m(a - atan2(ca - cb, d - sa + sb) + 0.5 * p);
        out.push(vec![Seg::R(t), Seg::L(p), Seg::R(m(a - b - t + p))]);
    }
    // LRL
    let c = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sb - sa)) / 8.0;
    if c.abs() <= 1.0 {
        let p = m(TWO_PI - acos(c));
        let t = m(-a + atan2(-ca + cb, d + sa - sb) + 0.5 * p);
        out.push(vec![Seg::L(t), Seg::R(p), Seg::L(m(b - a - t + p))]);
    }
    out
}

/// Integrate pieces (radius 1) from (0, 0, 0).
fn integrate(segs: &[Seg]) -> (f64, f64, f64) {
    let (mut x, mut y, mut th) = (0.0f64, 0.0f64, 0.0f64);
    for s in segs {
        (x, y, th) = step((x, y, th), *s, 1.0);
    }
    (x, y, th)
}

/// The pose after a piece from `p` (pieces in radius units except pivots).
fn step(p: (f64, f64, f64), s: Seg, r: f64) -> (f64, f64, f64) {
    let (x, y, th) = p;
    let (st, ct) = sin_cos(th);
    match s {
        Seg::S(v) => (x + v * r * ct, y + v * r * st, th),
        Seg::L(v) => {
            let (s2, c2) = sin_cos(th + v);
            (x + r * (s2 - st), y - r * (c2 - ct), th + v)
        }
        Seg::R(v) => {
            let (s2, c2) = sin_cos(th - v);
            (x - r * (s2 - st), y + r * (c2 - ct), th - v)
        }
        Seg::Pivot(v) => (x, y, th + v),
    }
}

fn relative(from: (f64, f64, f64), to: (f64, f64, f64), r: f64) -> (f64, f64, f64) {
    let (s, c) = sin_cos(from.2);
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    ((c * dx + s * dy) / r, (-s * dx + c * dy) / r, wrap_pi(to.2 - from.2))
}

fn best_of(cands: Vec<Vec<Seg>>, goal: (f64, f64, f64)) -> Option<Vec<Seg>> {
    let mut best: Option<(f64, Vec<Seg>)> = None;
    for w in cands {
        let e = integrate(&w);
        let err = (e.0 - goal.0).abs() + (e.1 - goal.1).abs() + wrap_pi(e.2 - goal.2).abs();
        if err > 1e-6 {
            continue;
        }
        let len: f64 = w.iter().map(|s| s.len()).sum();
        if best.as_ref().is_none_or(|b| len < b.0 - 1e-12) {
            best = Some((len, w));
        }
    }
    best.map(|(_, w)| w.into_iter().filter(|s| s.len() > 1e-12).collect())
}

/// The shortest Reeds-Shepp curve from `from` to `to` (poses (x, y, yaw)) with turning radius `r`.
pub fn reeds_shepp(from: (f64, f64, f64), to: (f64, f64, f64), r: f64) -> Option<Curve> {
    let g = relative(from, to, r);
    best_of(rs_candidates(g.0, g.1, g.2), g).map(|segs| Curve { segs, radius: r })
}

/// The shortest Dubins (forward only) curve from `from` to `to` with turning radius `r`.
pub fn dubins(from: (f64, f64, f64), to: (f64, f64, f64), r: f64) -> Option<Curve> {
    let g = relative(from, to, r);
    best_of(dubins_candidates(g.0, g.1, g.2), g).map(|segs| Curve { segs, radius: r })
}

/// A pivot curve for vehicles turning on the spot: turn towards the goal, drive straight, turn to the goal's yaw;
/// backward when `reverse_ok` and that turns less. Straights are in metres (radius 1).
pub fn pivot_curve(from: (f64, f64, f64), to: (f64, f64, f64), reverse_ok: bool, reverse_factor: f64) -> Curve {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let d = (dx * dx + dy * dy).sqrt();
    if d < 1e-9 {
        return Curve { segs: vec![Seg::Pivot(wrap_pi(to.2 - from.2))], radius: 1.0 };
    }
    let bearing = atan2(dy, dx);
    let fwd = (wrap_pi(bearing - from.2), wrap_pi(to.2 - bearing));
    let back = (wrap_pi(bearing + PI - from.2), wrap_pi(to.2 - bearing - PI));
    let turn_f = fwd.0.abs() + fwd.1.abs();
    let turn_b = back.0.abs() + back.1.abs();
    // Compare turning (radians, as metres of a 1 m lever) plus the straight with the reverse factor.
    let use_back = reverse_ok && turn_b + d * reverse_factor < turn_f + d;
    let (a, s, b) = if use_back { (back.0, -d, back.1) } else { (fwd.0, d, fwd.1) };
    let segs = [Seg::Pivot(a), Seg::S(s), Seg::Pivot(b)]
        .into_iter()
        .filter(|s| !matches!(s, Seg::Pivot(v) if v.abs() < 1e-12))
        .collect();
    Curve { segs, radius: 1.0 }
}

/// Samples along a curve from `from`, at most `step` metres apart (and at every piece's ends).
pub fn sample(from: (f64, f64, f64), c: &Curve, step_m: f64) -> Vec<CurvePoint> {
    let mut out = Vec::new();
    let mut p = from;
    let mut s_acc = 0.0;
    for seg in &c.segs {
        let len_m = seg.len() * c.radius;
        let dir = seg.dir();
        let curvature = match seg {
            Seg::L(_) => 1.0 / c.radius,
            Seg::R(_) => -1.0 / c.radius,
            Seg::S(_) => 0.0,
            Seg::Pivot(_) => f64::INFINITY,
        };
        if let Seg::Pivot(v) = *seg {
            let n = ((v.abs() / (PI / 8.0)).ceil() as usize).max(1);
            for k in 1..=n {
                let q = step(p, Seg::Pivot(v * k as f64 / n as f64), 1.0);
                out.push(CurvePoint { x: q.0, y: q.1, yaw: wrap_pi(q.2), dir, curvature, s: s_acc });
            }
            p = step(p, *seg, 1.0);
            continue;
        }
        let n = ((len_m / step_m).ceil() as usize).max(1);
        for k in 1..=n {
            let f = k as f64 / n as f64;
            let part = match *seg {
                Seg::L(v) => Seg::L(v * f),
                Seg::R(v) => Seg::R(v * f),
                Seg::S(v) => Seg::S(v * f),
                Seg::Pivot(v) => Seg::Pivot(v * f),
            };
            let q = step(p, part, c.radius);
            out.push(CurvePoint { x: q.0, y: q.1, yaw: wrap_pi(q.2), dir, curvature, s: s_acc + len_m * f });
        }
        p = step(p, *seg, c.radius);
        s_acc += len_m;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rng(seed: &mut u64) -> f64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        (*seed >> 11) as f64 / (1u64 << 53) as f64
    }

    fn ends_at(from: (f64, f64, f64), c: &Curve, to: (f64, f64, f64)) -> bool {
        let pts = sample(from, c, 0.5);
        let e = pts.last().map_or(from, |q| (q.x, q.y, q.yaw));
        (e.0 - to.0).abs() < 1e-5 && (e.1 - to.1).abs() < 1e-5 && wrap_pi(e.2 - to.2).abs() < 1e-5
    }

    #[test]
    fn curves_reach_random_goals() {
        let mut seed = 0x1234_5678_9abc_def1u64;
        for _ in 0..2000 {
            let from = (rng(&mut seed) * 40.0 - 20.0, rng(&mut seed) * 40.0 - 20.0, rng(&mut seed) * 6.0 - 3.0);
            let to = (rng(&mut seed) * 40.0 - 20.0, rng(&mut seed) * 40.0 - 20.0, rng(&mut seed) * 6.0 - 3.0);
            let r = 1.0 + rng(&mut seed) * 8.0;
            let rs = reeds_shepp(from, to, r).expect("a Reeds-Shepp curve always exists");
            assert!(ends_at(from, &rs, to), "{from:?} {to:?} {r} {rs:?}");
            let du = dubins(from, to, r).expect("a Dubins curve always exists");
            assert!(ends_at(from, &du, to));
            assert!(du.segs.iter().all(|s| s.dir() == 1));
            // Reeds-Shepp is never longer than Dubins, and both are at least the straight distance.
            let d = ((to.0 - from.0).powi(2) + (to.1 - from.1).powi(2)).sqrt();
            assert!(rs.length() <= du.length() + 1e-6, "{} {}", rs.length(), du.length());
            assert!(rs.length() >= d - 1e-6);
            let pv = pivot_curve(from, to, true, 1.5);
            assert!(ends_at(from, &pv, to));
        }
    }

    #[test]
    fn known_cases() {
        // Straight ahead: one straight piece, length d.
        let c = reeds_shepp((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), 4.5).unwrap();
        assert_eq!(c.segs.len(), 1);
        assert!((c.length() - 10.0).abs() < 1e-9);
        // Straight behind: backward, length d, no cusp; Dubins must loop around instead.
        let c = reeds_shepp((0.0, 0.0, 0.0), (-10.0, 0.0, 0.0), 4.5).unwrap();
        assert!((c.length() - 10.0).abs() < 1e-9 && c.segs[0].dir() == -1);
        assert!(dubins((0.0, 0.0, 0.0), (-10.0, 0.0, 0.0), 4.5).unwrap().length() > 20.0);
        // A quarter circle to the left.
        let c = reeds_shepp((0.0, 0.0, 0.0), (4.5, 4.5, HALF_PI), 4.5).unwrap();
        assert!((c.length() - 4.5 * HALF_PI).abs() < 1e-6, "{c:?}");
        // Parallel parking: a sideways shift needs cusps.
        let c = reeds_shepp((0.0, 0.0, 0.0), (0.0, 2.0, 0.0), 4.5).unwrap();
        assert!(c.cusps() >= 1, "{c:?}");
    }
}
