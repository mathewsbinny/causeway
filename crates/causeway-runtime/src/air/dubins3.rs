//! Dubins-airplane curves (Chitsaz and LaValle 2007; the implementation cases of Owen, Beard and McLain 2014):
//! the shortest plan curve of a forward-flying vehicle with a minimum turning radius (Dubins 1957, from
//! [`crate::vehicle::curves`]) lifted into 3-D with a constant flight-path angle no steeper than the climb limit.
//!
//! - **Low altitude** (|dz| <= L tan(gamma_max) for the plan curve's length L): the plan curve flown at the
//!   flight-path angle atan(dz / L).
//! - **High altitude** (steeper): whole turns are added where the curve starts (climbing) or ends (descending),
//!   in the direction of that end's turn, until the climb fits: n = ceil((|dz| / tan(gamma_max) - L) / (2 pi r)).
//!   Owen et al.'s optimum stretches the radius instead of adding a fraction of a turn and handles a "medium"
//!   case with an extra turn mid-curve; this version is feasible (never steeper than gamma_max) and at most one
//!   turn longer than that optimum.
//!
//! Trigonometry from [`crate::vehicle::fmath`]: bit-identical on x86_64 and i686.

use crate::vehicle::curves::{Curve, Seg, dubins, sample};
use crate::vehicle::fmath::{TWO_PI, atan, sin_cos};

/// A 3-D pose: position and heading (counter-clockwise from +x).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose3 {
    /// World position.
    pub pos: [f64; 3],
    /// Heading.
    pub yaw: f64,
}

/// A Dubins-airplane curve.
#[derive(Clone, Debug, PartialEq)]
pub struct Dubins3 {
    /// The start.
    pub from: Pose3,
    /// The plan curve, the added turns included.
    pub curve: Curve,
    /// Flight-path angle, radians (positive climbing).
    pub gamma: f64,
    /// Whole turns added to gain or lose height.
    pub loops: u32,
}

/// A sample along a Dubins-airplane curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample3 {
    /// World position.
    pub pos: [f64; 3],
    /// Heading.
    pub yaw: f64,
    /// Plan distance from the start, metres.
    pub s: f64,
}

/// tan(x) from fmath's sine and cosine.
pub fn tan(x: f64) -> f64 {
    let (s, c) = sin_cos(x);
    s / c
}

impl Dubins3 {
    /// Plan length, metres.
    pub fn plan_length(&self) -> f64 {
        self.curve.length()
    }

    /// 3-D length, metres.
    pub fn length(&self) -> f64 {
        let l = self.plan_length();
        let dz = l * tan(self.gamma);
        (l * l + dz * dz).sqrt()
    }

    /// Samples at most `step` metres apart in plan, the start included.
    pub fn sample(&self, step: f64) -> Vec<Sample3> {
        let tg = tan(self.gamma);
        let p = self.from.pos;
        let mut out = vec![Sample3 { pos: p, yaw: self.from.yaw, s: 0.0 }];
        for q in sample((p[0], p[1], self.from.yaw), &self.curve, step) {
            out.push(Sample3 { pos: [q.x, q.y, p[2] + q.s * tg], yaw: q.yaw, s: q.s });
        }
        out
    }
}

/// The Dubins-airplane curve from `from` to `to` with turning radius `r` and climb limit `gamma_max` (radians).
pub fn dubins_airplane(from: Pose3, to: Pose3, r: f64, gamma_max: f64) -> Option<Dubins3> {
    let mut c = dubins((from.pos[0], from.pos[1], from.yaw), (to.pos[0], to.pos[1], to.yaw), r)?;
    let l = c.length();
    let dz = to.pos[2] - from.pos[2];
    let tg = tan(gamma_max);
    if dz.abs() <= l * tg + 1e-9 {
        let gamma = if l > 1e-9 { atan(dz / l) } else { 0.0 };
        return Some(Dubins3 { from, curve: c, gamma, loops: 0 });
    }
    let turn = TWO_PI * r;
    let n = ((dz.abs() / tg - l) / turn).ceil().max(1.0) as u32;
    let total = l + n as f64 * turn;
    let angle = n as f64 * TWO_PI;
    if dz > 0.0 {
        let left = !matches!(c.segs.first(), Some(Seg::R(_)));
        c.segs.insert(0, if left { Seg::L(angle) } else { Seg::R(angle) });
    } else {
        let left = !matches!(c.segs.last(), Some(Seg::R(_)));
        c.segs.push(if left { Seg::L(angle) } else { Seg::R(angle) });
    }
    Some(Dubins3 { from, curve: c, gamma: atan(dz / total), loops: n })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::fmath::{HALF_PI, PI};

    fn end(d: &Dubins3) -> Sample3 {
        *d.sample(1.0).last().unwrap()
    }

    #[test]
    fn low_and_high_altitude() {
        let a = Pose3 { pos: [0.0, 0.0, 100.0], yaw: 0.0 };
        let b = Pose3 { pos: [1000.0, 300.0, 140.0], yaw: HALF_PI };
        let d = dubins_airplane(a, b, 150.0, 0.2).unwrap();
        assert_eq!(d.loops, 0);
        let e = end(&d);
        assert!((e.pos[0] - 1000.0).abs() < 1e-6 && (e.pos[1] - 300.0).abs() < 1e-6 && (e.pos[2] - 140.0).abs() < 1e-6);
        // 400 m up over a short hop: loops added at the start, never steeper than the limit.
        let c = Pose3 { pos: [300.0, 0.0, 500.0], yaw: PI };
        let d = dubins_airplane(a, c, 150.0, 0.2).unwrap();
        assert!(d.loops >= 1 && d.gamma <= 0.2 + 1e-12);
        let e = end(&d);
        assert!((e.pos[0] - 300.0).abs() < 1e-6 && (e.pos[1]).abs() < 1e-6 && (e.pos[2] - 500.0).abs() < 1e-6);
        // Descending: loops at the end.
        let d = dubins_airplane(c, a, 150.0, 0.2).unwrap();
        assert!(d.loops >= 1 && d.gamma >= -0.2 - 1e-12);
        assert!((end(&d).pos[2] - 100.0).abs() < 1e-6);
    }
}
