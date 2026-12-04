//! Small geometry helpers on world-space points (`[f64; 3]`, metres, Z up). All run-time geometry is computed in
//! `f64` (IEEE, SSE2 on both x86_64 and i686), so results are identical on the two hosts.

/// A world point in metres.
pub type P3 = [f64; 3];

/// `b - a`.
#[inline]
pub fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Linear interpolation `a + (b - a) t`.
#[inline]
pub fn lerp(a: P3, b: P3, t: f64) -> P3 {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

/// Euclidean distance in 3-D.
#[inline]
pub fn dist(a: P3, b: P3) -> f64 {
    let d = sub(a, b);
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Squared distance in plan (x, y).
#[inline]
pub fn dist2_xy(a: P3, b: P3) -> f64 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    dx * dx + dy * dy
}

/// Twice the signed area of (a, b, c) in plan: positive when c is left of a -> b (counter-clockwise).
#[inline]
pub fn cross_xy(a: P3, b: P3, c: P3) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
}

/// Metres to integer millimetres, rounded.
#[inline]
pub fn mm(d: f64) -> u64 {
    if d <= 0.0 { 0 } else { (d * 1000.0).round() as u64 }
}

/// The point of segment a-b nearest to p in plan, as the parameter t in [0, 1].
#[inline]
pub fn seg_t_xy(p: P3, a: P3, b: P3) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = dx * dx + dy * dy;
    if l <= 0.0 { 0.0 } else { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l).clamp(0.0, 1.0) }
}

/// Whether p lies inside (or on) the convex counter-clockwise polygon `v` in plan.
pub fn inside_xy(v: &[P3], p: P3, eps: f64) -> bool {
    let n = v.len();
    (0..n).all(|i| cross_xy(v[i], v[(i + 1) % n], p) >= -eps)
}

/// Height at (x, y) on triangle (a, b, c) by barycentric weights, if the point is inside it (with tolerance).
pub fn tri_height(a: P3, b: P3, c: P3, p: P3, eps: f64) -> Option<f64> {
    let d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
    if d.abs() < 1e-12 {
        return None;
    }
    let wb = ((p[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (p[1] - a[1])) / d;
    let wc = ((b[0] - a[0]) * (p[1] - a[1]) - (p[0] - a[0]) * (b[1] - a[1])) / d;
    (wb >= -eps && wc >= -eps && wb + wc <= 1.0 + eps).then(|| a[2] + wb * (b[2] - a[2]) + wc * (c[2] - a[2]))
}

/// Clip the plan segment p0 -> p1 against a convex counter-clockwise polygon: `(tmin, tmax, exit edge)`; the
/// exit edge is the edge that limits `tmax` (`None` if the segment ends inside). `None` if they do not meet.
pub fn clip_segment_poly(v: &[P3], p0: P3, p1: P3) -> Option<(f64, f64, Option<usize>)> {
    let (mut tmin, mut tmax) = (0.0f64, 1.0f64);
    let mut exit = None;
    let d = [p1[0] - p0[0], p1[1] - p0[1]];
    let n = v.len();
    for i in 0..n {
        let (a, b) = (v[i], v[(i + 1) % n]);
        let e = [b[0] - a[0], b[1] - a[1]];
        // Inside: cross(e, q - a) >= 0 along q(t) = p0 + t d.
        let num = e[0] * (p0[1] - a[1]) - e[1] * (p0[0] - a[0]);
        let den = e[0] * d[1] - e[1] * d[0];
        if den.abs() < 1e-12 {
            if num < -1e-9 {
                return None;
            }
            continue;
        }
        let t = -num / den;
        if den < 0.0 {
            if t < tmax {
                tmax = t;
                exit = Some(i);
            }
        } else if t > tmin {
            tmin = t;
        }
        if tmin > tmax + 1e-12 {
            return None;
        }
    }
    Some((tmin, tmax, exit))
}
