//! Deterministic trigonometry: `sin`, `cos`, `atan2`, `asin`, `acos` from additions, multiplications, divisions and
//! square roots only (all exactly rounded IEEE operations, no fused multiply-add), so x86_64 and i686 hosts give
//! bit-identical results. The platform's `f64::sin` etc. call the C runtime, whose last bits differ between the
//! 32-bit and 64-bit runtimes, and a vehicle plan's collision tests and goldens must not depend on that.
//!
//! Accuracy: within a few ulp of the true value over the ranges a planner uses (|x| < 1e5 rad for sin / cos); this
//! is a determinism tool, not a correctly rounded library.

/// pi.
pub const PI: f64 = std::f64::consts::PI;
/// 2 pi.
pub const TWO_PI: f64 = 2.0 * PI;
/// pi / 2.
pub const HALF_PI: f64 = 0.5 * PI;

// pi / 2 split in two (fdlibm's pio2_1 / pio2_1t): the first 33 bits and the rest, for an exact k * pi / 2.
const PIO2_HI: f64 = f64::from_bits(0x3FF9_21FB_5440_0000);
const PIO2_LO: f64 = f64::from_bits(0x3DD0_B461_1A62_6331);

// 1 / n! for the Taylor series on |r| <= pi / 4 (error below 1e-16 there).
const INV_FACT: [f64; 18] = [
    1.0,
    1.0,
    1.0 / 2.0,
    1.0 / 6.0,
    1.0 / 24.0,
    1.0 / 120.0,
    1.0 / 720.0,
    1.0 / 5040.0,
    1.0 / 40320.0,
    1.0 / 362880.0,
    1.0 / 3628800.0,
    1.0 / 39916800.0,
    1.0 / 479001600.0,
    1.0 / 6227020800.0,
    1.0 / 87178291200.0,
    1.0 / 1307674368000.0,
    1.0 / 20922789888000.0,
    1.0 / 355687428096000.0,
];

#[inline]
fn sin_poly(r: f64) -> f64 {
    let r2 = r * r;
    // r (1 - r2/3! (1 - ...)) as a Horner sum of the odd terms up to r^17.
    let mut s = INV_FACT[17];
    for k in [15usize, 13, 11, 9, 7, 5, 3] {
        s = INV_FACT[k] - r2 * s;
    }
    r * (1.0 - r2 * s)
}

#[inline]
fn cos_poly(r: f64) -> f64 {
    let r2 = r * r;
    let mut s = INV_FACT[16];
    for k in [14usize, 12, 10, 8, 6, 4, 2] {
        s = INV_FACT[k] - r2 * s;
    }
    1.0 - r2 * s
}

/// `(sin x, cos x)`.
pub fn sin_cos(x: f64) -> (f64, f64) {
    let k = (x * (2.0 / PI)).round();
    let r = (x - k * PIO2_HI) - k * PIO2_LO;
    let (s, c) = (sin_poly(r), cos_poly(r));
    match (k as i64).rem_euclid(4) {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// `sin x`.
#[inline]
pub fn sin(x: f64) -> f64 {
    sin_cos(x).0
}

/// `cos x`.
#[inline]
pub fn cos(x: f64) -> f64 {
    sin_cos(x).1
}

/// `atan x`.
pub fn atan(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    let neg = x < 0.0;
    let mut a = x.abs();
    let inv = a > 1.0;
    if inv {
        a = 1.0 / a;
    }
    // Two half-angle steps: atan a = 2 atan(a / (1 + sqrt(1 + a^2))); |a| <= tan(pi / 16) after them.
    a /= 1.0 + (1.0 + a * a).sqrt();
    a /= 1.0 + (1.0 + a * a).sqrt();
    let a2 = a * a;
    let mut s = 1.0 / 23.0;
    for n in [21.0f64, 19.0, 17.0, 15.0, 13.0, 11.0, 9.0, 7.0, 5.0, 3.0] {
        s = 1.0 / n - a2 * s;
    }
    let mut r = 4.0 * (a * (1.0 - a2 * s));
    if inv {
        r = HALF_PI - r;
    }
    if neg { -r } else { r }
}

/// `atan2(y, x)`, the angle of (x, y) in (-pi, pi].
pub fn atan2(y: f64, x: f64) -> f64 {
    if x > 0.0 {
        atan(y / x)
    } else if x < 0.0 {
        if y >= 0.0 { atan(y / x) + PI } else { atan(y / x) - PI }
    } else if y > 0.0 {
        HALF_PI
    } else if y < 0.0 {
        -HALF_PI
    } else {
        0.0
    }
}

/// `asin x` (x clamped to [-1, 1]).
pub fn asin(x: f64) -> f64 {
    let x = x.clamp(-1.0, 1.0);
    atan2(x, ((1.0 - x) * (1.0 + x)).sqrt())
}

/// `acos x` (x clamped to [-1, 1]).
pub fn acos(x: f64) -> f64 {
    let x = x.clamp(-1.0, 1.0);
    atan2(((1.0 - x) * (1.0 + x)).sqrt(), x)
}

/// An angle wrapped into (-pi, pi].
pub fn wrap_pi(a: f64) -> f64 {
    let mut v = a % TWO_PI;
    if v <= -PI {
        v += TWO_PI;
    } else if v > PI {
        v -= TWO_PI;
    }
    v
}

/// An angle wrapped into [0, 2 pi).
pub fn wrap_2pi(a: f64) -> f64 {
    let v = a % TWO_PI;
    if v < 0.0 { v + TWO_PI } else { v }
}

#[cfg(test)]
#[allow(clippy::disallowed_methods, reason = "the tests compare against the platform functions")]
mod tests {
    use super::*;

    #[test]
    fn close_to_the_platform_functions() {
        let mut x = -40.0f64;
        while x < 40.0 {
            assert!((sin(x) - x.sin()).abs() < 1e-14, "sin {x}");
            assert!((cos(x) - x.cos()).abs() < 1e-14, "cos {x}");
            assert!((atan(x) - x.atan()).abs() < 1e-14, "atan {x}");
            for y in [-3.0f64, -0.5, 0.0, 0.25, 7.0] {
                assert!((atan2(y, x) - y.atan2(x)).abs() < 1e-14, "atan2 {y} {x}");
            }
            x += 0.0137;
        }
        let mut u = -1.0f64;
        while u <= 1.0 {
            assert!((asin(u) - u.asin()).abs() < 1e-13, "asin {u}");
            assert!((acos(u) - u.acos()).abs() < 1e-13, "acos {u}");
            u += 0.001;
        }
        assert_eq!(atan2(0.0, -1.0), PI);
        assert!((wrap_pi(3.0 * PI) - PI).abs() < 1e-12 && wrap_2pi(-0.5) > 5.0);
    }
}
