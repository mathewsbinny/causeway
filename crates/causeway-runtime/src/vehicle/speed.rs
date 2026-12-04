//! Speed profiles: a speed limit per trajectory point from curvature (v^2 |k| <= lateral grip), slope (DICE's slope
//! grip band: full speed up to `SlopeGripMinAngle`, falling linearly to a fraction at `SlopeGripMaxAngle`) and
//! direction (reverse top speed), stops at cusps and pivots, then the acceleration and braking limits by a forward
//! and a backward pass (v_next^2 <= v^2 + 2 a ds); times from the mean speed of each step.

use super::classes::VehicleSpec;
use super::fmath::atan2;
use super::hybrid::{Motion, TrajPoint};

/// Fill `speed` and `t` of every point. `v_start`: the vehicle's speed now; `stop_at_end`: the trajectory ends at
/// the goal (else it is a horizon window that continues at its limit speed).
pub fn profile(pts: &mut [TrajPoint], spec: &VehicleSpec, v_start: f64, stop_at_end: bool) {
    let n = pts.len();
    if n == 0 {
        return;
    }
    let deg = std::f64::consts::PI / 180.0;
    let slope_lim = |grade_rad: f64| -> f64 {
        let a = grade_rad.abs();
        let (lo, hi) = (spec.slope_full_deg * deg, spec.slope_zero_deg * deg);
        if a <= lo || hi <= lo {
            1.0
        } else if a >= hi {
            spec.slope_min_factor
        } else {
            1.0 - (1.0 - spec.slope_min_factor) * (a - lo) / (hi - lo)
        }
    };
    // Limits per point.
    let mut lim = vec![0.0f64; n];
    for k in 0..n {
        let p = pts[k];
        let top = if p.dir < 0 { spec.v_reverse } else { spec.v_max };
        let mut v = top;
        if p.curvature.is_infinite() || p.motion == Motion::Pivot {
            v = 0.0;
        } else if p.curvature != 0.0 {
            v = v.min((spec.lateral / p.curvature.abs()).sqrt());
        }
        if k > 0 {
            let q = pts[k - 1];
            let ds = ((p.pos[0] - q.pos[0]).powi(2) + (p.pos[1] - q.pos[1]).powi(2)).sqrt();
            if ds > 1e-6 {
                v *= slope_lim(atan2(p.pos[2] - q.pos[2], ds));
            }
        }
        // A cusp: stop where the direction changes (at the last point of the old direction).
        if k + 1 < n && pts[k + 1].dir != p.dir && pts[k + 1].motion != Motion::Pivot {
            v = 0.0;
        }
        // Before a pivot, stop.
        if k + 1 < n && pts[k + 1].motion == Motion::Pivot {
            v = 0.0;
        }
        lim[k] = v;
    }
    lim[0] = v_start.min(if pts[0].dir < 0 { spec.v_reverse } else { spec.v_max }).max(0.0);
    if stop_at_end {
        lim[n - 1] = 0.0;
    }
    // Step lengths: dsv[k] from point k - 1 to k.
    let dsv: Vec<f64> = (0..n)
        .map(|k| {
            if k == 0 {
                return 0.0;
            }
            let (a, b) = (pts[k - 1].pos, pts[k].pos);
            ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
        })
        .collect();
    let ds = |k: usize| dsv[k];
    // Forward pass: acceleration.
    let mut v = lim.clone();
    for k in 1..n {
        let reach = (v[k - 1] * v[k - 1] + 2.0 * spec.accel * ds(k)).sqrt();
        v[k] = v[k].min(reach);
    }
    // Backward pass: braking.
    for k in (0..n - 1).rev() {
        let reach = (v[k + 1] * v[k + 1] + 2.0 * spec.decel * ds(k + 1)).sqrt();
        v[k] = v[k].min(reach);
    }
    // Times.
    let mut t = 0.0;
    pts[0].speed = v[0];
    pts[0].t = 0.0;
    for k in 1..n {
        let d = ds(k);
        let vm = 0.5 * (v[k - 1] + v[k]);
        t += if d <= 1e-9 {
            // A pivot step: the heading change at the pivot rate.
            let dyaw = super::fmath::wrap_pi(pts[k].yaw - pts[k - 1].yaw).abs();
            if spec.pivot_rate > 0.0 { dyaw / spec.pivot_rate } else { 0.0 }
        } else if vm > 1e-3 {
            d / vm
        } else {
            // Starting from (or stopping at) rest over one step: d = a t^2 / 2.
            (2.0 * d / spec.accel.max(1e-3)).sqrt()
        };
        pts[k].speed = v[k];
        pts[k].t = t;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f64, z: f64, dir: i8, curvature: f64, motion: Motion) -> TrajPoint {
        TrajPoint { pos: [x, 0.0, z], yaw: 0.0, dir, curvature, motion, speed: 0.0, t: 0.0 }
    }

    #[test]
    fn straight_accelerates_then_brakes() {
        let spec = VehicleSpec::JEEP;
        let mut pts: Vec<TrajPoint> = (0..=200).map(|k| pt(k as f64, 0.0, 1, 0.0, Motion::Lattice)).collect();
        profile(&mut pts, &spec, 0.0, true);
        assert_eq!(pts[0].speed, 0.0);
        assert_eq!(pts[200].speed, 0.0);
        assert!((pts[100].speed - spec.v_max).abs() < 1e-9);
        // v^2 = 2 a s at the start.
        assert!((pts[8].speed - (2.0 * spec.accel * 8.0).sqrt()).abs() < 1e-9);
        assert!(pts.windows(2).all(|w| w[1].t > w[0].t));
    }

    #[test]
    fn curvature_slope_and_cusps_limit() {
        let spec = VehicleSpec::JEEP;
        let mut pts: Vec<TrajPoint> = (0..=100)
            .map(|k| {
                let c = if (40..60).contains(&k) { 1.0 / 4.5 } else { 0.0 };
                let dir = if k > 80 { -1 } else { 1 };
                pt(k as f64, 0.0, dir, c, Motion::Lattice)
            })
            .collect();
        profile(&mut pts, &spec, 10.0, false);
        let arc = (spec.lateral * 4.5).sqrt();
        assert!(pts[50].speed <= arc + 1e-9);
        assert_eq!(pts[80].speed, 0.0, "cusp");
        assert!(pts[100].speed <= spec.v_reverse + 1e-9);
        // A 30 deg slope (between 20 and 35) slows the jeep.
        let mut hill: Vec<TrajPoint> =
            (0..=100).map(|k| pt(k as f64, k as f64 * 0.577, 1, 0.0, Motion::Lattice)).collect();
        profile(&mut hill, &spec, 15.0, false);
        assert!(hill[50].speed < spec.v_max * 0.6 && hill[50].speed > spec.v_max * 0.3, "{}", hill[50].speed);
    }
}
