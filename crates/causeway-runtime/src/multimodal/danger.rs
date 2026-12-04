//! The danger term (the user's addition to CW9, 2026-12-03): a pluggable exposure / threat overlay per mode, charged
//! alongside time.
//!
//! [`Danger::cost_per_mille`] says how dangerous it is to be at a point in a mode, per mille of the time spent
//! there: 1000 means a second there costs as much as one more second of travel (at weight 1000). The planner samples
//! it along every edge and integrates it over the edge's time, so a fast vehicle crossing an exposed road pays less
//! than a walker, and a sheltered detour wins only when it saves more danger than it costs time.
//!
//! Plugs:
//! - CW11's exposure overlay and nemesis's influence / death-zone data (through CW12) implement [`Danger`].
//! - CW8's [`Exposure`] (a helicopter's cost for being seen by known AA / launcher / tank positions) becomes a
//!   [`Danger`] for the air modes with [`ExposureDanger`]; the other way, [`ModeExposure`] hands a [`Danger`] to
//!   [`crate::air::HeliPlanner::with_exposure`] when a helicopter leg is refined, so the flight takes the cover the
//!   multimodal choice assumed.
//! - [`ZoneDanger`] is the simple test implementation: circles or boxes with a cost per mode, optionally masked by
//!   the flight field's tops (a threat that cannot see the point charges nothing).
//!
//! Implementations must be deterministic (the same answer for the same point on every platform).

use super::Mode;
use crate::air::{AirField, Exposure};

/// Danger per mode and point.
pub trait Danger {
    /// Extra cost while at `p` (world metres) in `mode`, per mille of the time spent there; 0 when safe.
    fn cost_per_mille(&self, mode: Mode, p: [f64; 3]) -> u32;
}

/// No danger anywhere.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NoDanger;

impl Danger for NoDanger {
    fn cost_per_mille(&self, _mode: Mode, _p: [f64; 3]) -> u32 {
        0
    }
}

/// CW8's helicopter exposure as a danger for the air modes (helicopter, aeroplane, parachute); 0 elsewhere.
#[derive(Clone, Copy)]
pub struct ExposureDanger<'e> {
    /// The exposure model.
    pub exposure: &'e dyn Exposure,
}

impl std::fmt::Debug for ExposureDanger<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ExposureDanger")
    }
}

impl Danger for ExposureDanger<'_> {
    fn cost_per_mille(&self, mode: Mode, p: [f64; 3]) -> u32 {
        match mode {
            Mode::Heli | Mode::Plane | Mode::Parachute => self.exposure.cost_per_mille(p),
            _ => 0,
        }
    }
}

/// A danger seen from one mode, as CW8's [`Exposure`] (for [`crate::air::HeliPlanner::with_exposure`]).
#[derive(Clone, Copy)]
pub struct ModeExposure<'d> {
    /// The danger.
    pub danger: &'d dyn Danger,
    /// The mode it is asked for.
    pub mode: Mode,
}

impl std::fmt::Debug for ModeExposure<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ModeExposure").field("mode", &self.mode).finish_non_exhaustive()
    }
}

impl Exposure for ModeExposure<'_> {
    fn cost_per_mille(&self, p: [f64; 3]) -> u32 {
        self.danger.cost_per_mille(self.mode, p)
    }
}

/// One danger zone of [`ZoneDanger`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zone {
    /// Plan-view box (min x, min y, max x, max y), metres; a point outside costs nothing.
    pub rect: [f64; 4],
    /// A circle instead (centre x, y and radius), when `Some`.
    pub circle: Option<[f64; 3]>,
    /// Cost per mode ([`Mode::index`]), per mille.
    pub cost: [u32; 7],
    /// The threat's eye: with a flight field given to [`ZoneDanger`], a point counts only when the straight line from
    /// the eye clears the field's tops (terrain masking, as CW8's `MaskedThreats`).
    pub eye: Option<[f64; 3]>,
}

impl Zone {
    /// A box zone with the same cost in every mode.
    pub fn rect(min: [f64; 2], max: [f64; 2], cost: u32) -> Self {
        Self { rect: [min[0], min[1], max[0], max[1]], circle: None, cost: [cost; 7], eye: None }
    }

    /// A circle zone with the same cost in every mode.
    pub fn circle(c: [f64; 2], r: f64, cost: u32) -> Self {
        Self {
            rect: [c[0] - r, c[1] - r, c[0] + r, c[1] + r],
            circle: Some([c[0], c[1], r]),
            cost: [cost; 7],
            eye: None,
        }
    }

    /// Whether the zone covers `p` in plan.
    pub fn covers(&self, p: [f64; 3]) -> bool {
        let [x0, y0, x1, y1] = self.rect;
        if p[0] < x0 || p[0] > x1 || p[1] < y0 || p[1] > y1 {
            return false;
        }
        match self.circle {
            Some([cx, cy, r]) => (p[0] - cx) * (p[0] - cx) + (p[1] - cy) * (p[1] - cy) <= r * r,
            None => true,
        }
    }
}

/// The simple danger model for tests and first use: zones with a cost per mode, summed; with a flight field, a zone
/// with an eye charges only points it can see over the field's solid tops.
#[derive(Clone, Debug, Default)]
pub struct ZoneDanger<'f, 'a> {
    /// The zones.
    pub zones: Vec<Zone>,
    /// The field whose tops mask the zones' eyes (none: no masking).
    pub field: Option<&'f AirField<'a>>,
}

impl ZoneDanger<'_, '_> {
    /// Zones without masking.
    pub fn new(zones: Vec<Zone>) -> Self {
        Self { zones, field: None }
    }

    fn sees(&self, eye: [f64; 3], p: [f64; 3]) -> bool {
        let Some(f) = self.field else { return true };
        let d = ((p[0] - eye[0]).powi(2) + (p[1] - eye[1]).powi(2)).sqrt();
        let n = (d / f.cell()).ceil() as usize;
        (1..n).all(|k| {
            let u = k as f64 / n as f64;
            let (x, y) = (eye[0] + (p[0] - eye[0]) * u, eye[1] + (p[1] - eye[1]) * u);
            let z = eye[2] + (p[2] - eye[2]) * u;
            f.top_z(x, y).is_none_or(|top| z > top)
        })
    }
}

impl Danger for ZoneDanger<'_, '_> {
    fn cost_per_mille(&self, mode: Mode, p: [f64; 3]) -> u32 {
        let mut c = 0u32;
        for z in &self.zones {
            if z.covers(p) && z.eye.is_none_or(|e| self.sees(e, p)) {
                c = c.saturating_add(z.cost[mode.index()]);
            }
        }
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zones_add_up_per_mode() {
        let mut a = Zone::rect([0.0, 0.0], [10.0, 10.0], 500);
        a.cost[Mode::Boat.index()] = 0;
        let b = Zone::circle([10.0, 10.0], 5.0, 250);
        let d = ZoneDanger::new(vec![a, b]);
        assert_eq!(d.cost_per_mille(Mode::Foot, [5.0, 5.0, 0.0]), 500);
        assert_eq!(d.cost_per_mille(Mode::Foot, [9.0, 9.0, 0.0]), 750);
        assert_eq!(d.cost_per_mille(Mode::Boat, [9.0, 9.0, 0.0]), 250);
        assert_eq!(d.cost_per_mille(Mode::Foot, [14.0, 14.0, 0.0]), 0);
        assert_eq!(NoDanger.cost_per_mille(Mode::Heli, [0.0; 3]), 0);
        let e = ModeExposure { danger: &d, mode: Mode::Foot };
        assert_eq!(Exposure::cost_per_mille(&e, [5.0, 5.0, 0.0]), 500);
        let x = ExposureDanger { exposure: &e };
        assert_eq!(x.cost_per_mille(Mode::Heli, [5.0, 5.0, 0.0]), 500);
        assert_eq!(x.cost_per_mille(Mode::Foot, [5.0, 5.0, 0.0]), 0);
    }
}
