//! Plan-view vector helpers in `f64`. Only + - x / and sqrt (exactly rounded IEEE operations) and the
//! deterministic trigonometry of `causeway_runtime::vehicle::fmath`, so x86_64 and i686 hosts steer identically.

pub use causeway_runtime::vehicle::fmath::{HALF_PI, PI, TWO_PI, atan, atan2, cos, sin, sin_cos, wrap_pi};

/// A plan vector (x east, y north), metres or m/s.
pub type V2 = [f64; 2];

/// `a + b`.
#[inline]
pub fn add(a: V2, b: V2) -> V2 {
    [a[0] + b[0], a[1] + b[1]]
}

/// `a - b`.
#[inline]
pub fn sub(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}

/// `a * k`.
#[inline]
pub fn scale(a: V2, k: f64) -> V2 {
    [a[0] * k, a[1] * k]
}

/// Dot product.
#[inline]
pub fn dot(a: V2, b: V2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// The 2-D cross product (determinant) `a x b`: positive when b is counter-clockwise of a.
#[inline]
pub fn det(a: V2, b: V2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// Squared length.
#[inline]
pub fn len2(a: V2) -> f64 {
    dot(a, a)
}

/// Length.
#[inline]
pub fn len(a: V2) -> f64 {
    len2(a).sqrt()
}

/// `a` scaled to unit length (zero stays zero).
#[inline]
pub fn norm(a: V2) -> V2 {
    let l = len(a);
    if l > 1e-12 { scale(a, 1.0 / l) } else { [0.0, 0.0] }
}

/// `a` clamped to length `max`.
#[inline]
pub fn clamp_len(a: V2, max: f64) -> V2 {
    let l2 = len2(a);
    if l2 > max * max && l2 > 0.0 { scale(a, max / l2.sqrt()) } else { a }
}

/// The plan part of a 3-D point.
#[inline]
pub fn xy(p: [f64; 3]) -> V2 {
    [p[0], p[1]]
}

/// The plan part of an `f32` point, widened.
#[inline]
pub fn xy32(p: [f32; 3]) -> V2 {
    [p[0] as f64, p[1] as f64]
}

/// A widened `f32` point.
#[inline]
pub fn p64(p: [f32; 3]) -> [f64; 3] {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

/// The unit vector at yaw `a` (counter-clockwise from +X).
#[inline]
pub fn dir(a: f64) -> V2 {
    let (s, c) = sin_cos(a);
    [c, s]
}

/// `a` rotated counter-clockwise by the angle whose sine and cosine are `s`, `c`.
#[inline]
pub fn rot(a: V2, s: f64, c: f64) -> V2 {
    [a[0] * c - a[1] * s, a[0] * s + a[1] * c]
}

/// The closest point of segment `a-b` to `p` and its parameter.
#[inline]
pub fn closest_on_seg(p: V2, a: V2, b: V2) -> (V2, f64) {
    let ab = sub(b, a);
    let l = len2(ab);
    let t = if l <= 0.0 { 0.0 } else { (dot(sub(p, a), ab) / l).clamp(0.0, 1.0) };
    (add(a, scale(ab, t)), t)
}

/// `tan x` from the deterministic sine and cosine.
#[inline]
pub fn tan(x: f64) -> f64 {
    let (s, c) = sin_cos(x);
    s / c
}

/// Linear interpolation of numbers.
#[inline]
pub fn mix(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// Linear interpolation of 3-D points.
#[inline]
pub fn mix3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [mix(a[0], b[0], t), mix(a[1], b[1], t), mix(a[2], b[2], t)]
}

/// 3-D distance.
#[inline]
pub fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}
