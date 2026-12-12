//! Hybrid helicopter flight (docs/explanation/techniques.md 3.7.1, round CW8b): transit height where it is safe,
//! nap-of-the-earth only near threats, refined while flying.
//!
//! 1. **Threat zones:** each known threat ([`ThreatSite`]: eye point, weapon range, cost) covers what it can see within
//!    its range over the flight field's solid tops ([`MaskedThreats`]' rule), cached per threat as a shadow map (the
//!    lowest visible height on an 8 m grid) behind the planner's [`Exposure`] hook.
//! 2. **Transit first:** a plain transit plan (weight 1.5, DICE's evasive altitude 50 m) is planned at once and
//!    returned as the first plan.
//! 3. **Split:** the stretches of the transit plan that a threat sees, widened by `margin_m` along the route on both
//!    sides and merged when less than `merge_gap_m` apart, are planned again with the threatened planner (5 m levels,
//!    weight 1.1, the exposure as a cost), from the transit plan's point before the stretch to its point after, so
//!    the helicopter descends before the zone edge and climbs once clear. A stretch over the expansion cap is tried
//!    once more at the transit weight (1.5), then flown at transit height.
//! 4. **Graded height:** inside a stretch the preferred height follows the danger ([`ThreatZones`] as the
//!    planner's [`PreferredHeight`]): the floor within a threat's range, rising linearly to the transit height over
//!    `ramp_m` beyond it; between two zones whose edges are less than `merge_gap_m` apart it stays at the floor
//!    (hysteresis: no climb between them).
//! 5. **Fly while refining:** [`HybridPlanner::points`] is flyable at any time (unrefined stretches fly the transit
//!    plan); [`HybridPlanner::step`] refines the stretches in route order under an expansion budget (the same result
//!    for any split); [`HybridPlanner::urgent`] says when the next unrefined stretch is closer than `lookahead_m`
//!    ahead of the helicopter; [`HybridPlanner::update_threats`] re-plans only the stretches whose threats changed.

use super::field::AirField;
use super::heli::{
    Exposure, HeliLayer, HeliPlan, HeliPlanner, HeliSpec, MaskedThreats, PreferredHeight, Threat, ThreatSite,
    finish_points,
};
use super::{AirError, AirPoint, dist2d};

/// Hybrid flight parameters ([E] estimates).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HybridSpec {
    /// A stretch starts this far along the route before the first point a threat sees and ends this far after the
    /// last, metres (150 [E]: room to descend from 50 m before the zone edge).
    pub margin_m: f64,
    /// The preferred height rises from the floor at a threat's range to the transit height this far beyond it,
    /// metres (200 [E]).
    pub ramp_m: f64,
    /// Stretches closer than this along the route merge, and the height between two zones whose edges are closer than
    /// this stays at the floor, metres (400 [E]).
    pub merge_gap_m: f64,
    /// Refine a stretch before the helicopter is this close to it, metres (600 [E]: 15 s at 40 m/s).
    pub lookahead_m: f64,
    /// Node spacing of each threat's cached shadow map, metres (8: the planning block).
    pub shadow_step_m: f64,
}

impl Default for HybridSpec {
    fn default() -> Self {
        Self { margin_m: 150.0, ramp_m: 200.0, merge_gap_m: 400.0, lookahead_m: 600.0, shadow_step_m: 8.0 }
    }
}

/// One threat's zone cached: on a square grid over its range, the lowest height at which it sees each node (the
/// line of sight over the field's solid tops, the same rule as [`MaskedThreats::sees`], once per node).
#[derive(Clone, Debug)]
struct Shadow {
    site: ThreatSite,
    x0: f64,
    y0: f64,
    step: f64,
    n: usize,
    /// Lowest visible height per node (+inf beyond the range in plan).
    zvis: Vec<f64>,
}

impl Shadow {
    fn build(f: &AirField<'_>, t: ThreatSite, step: f64) -> Self {
        let step = step.max(f.cell());
        let n = (2.0 * t.range_m / step).ceil() as usize + 1;
        let (x0, y0) = (t.pos[0] - t.range_m, t.pos[1] - t.range_m);
        let mut zvis = vec![f64::INFINITY; n * n];
        for j in 0..n {
            for i in 0..n {
                let p = [x0 + i as f64 * step, y0 + j as f64 * step, 0.0];
                let d = dist2d(t.pos, p);
                if d > t.range_m {
                    continue;
                }
                // The line from the eye to (p, z) clears a top at fraction u when z > eye + (top - eye) / u.
                let m = (d / f.cell()).ceil() as usize;
                let mut zv = f64::NEG_INFINITY;
                for k in 1..m {
                    let u = k as f64 / m as f64;
                    let q = [t.pos[0] + (p[0] - t.pos[0]) * u, t.pos[1] + (p[1] - t.pos[1]) * u];
                    if let Some(top) = f.top_z(q[0], q[1]) {
                        zv = zv.max(t.pos[2] + (top - t.pos[2]) / u);
                    }
                }
                zvis[j * n + i] = zv;
            }
        }
        Self { site: t, x0, y0, step, n, zvis }
    }

    fn sees(&self, p: [f64; 3]) -> bool {
        if super::dist3(self.site.pos, p) > self.site.range_m {
            return false;
        }
        let i = ((p[0] - self.x0) / self.step).round();
        let j = ((p[1] - self.y0) / self.step).round();
        if i < 0.0 || j < 0.0 || i >= self.n as f64 || j >= self.n as f64 {
            return false;
        }
        p[2] > self.zvis[j as usize * self.n + i as usize]
    }
}

/// The known threats with their zones: the exposure (line of sight within range, cached per threat) and the graded
/// preferred height.
#[derive(Clone, Debug)]
pub struct ThreatZones<'f, 'a> {
    /// The threats and the field that masks them.
    pub seen: MaskedThreats<'f, 'a>,
    /// The transit height, metres (the planner spec's `cruise_m`).
    pub cruise_m: f64,
    /// Ramp and merge distances.
    pub spec: HybridSpec,
    shadows: Vec<Shadow>,
}

impl<'f, 'a> ThreatZones<'f, 'a> {
    /// The zones of `threats` over `field`, each threat's shadow map built once (a host caches this per threat set
    /// and rebuilds it when a threat appears or moves).
    pub fn new(field: &'f AirField<'a>, threats: Vec<ThreatSite>, cruise_m: f64, spec: HybridSpec) -> Self {
        let shadows = threats.iter().map(|&t| Shadow::build(field, t, spec.shadow_step_m)).collect();
        Self { seen: MaskedThreats { field, threats }, cruise_m, spec, shadows }
    }
}

impl ThreatZones<'_, '_> {
    /// Whether any threat sees `p` (from the cached shadow maps, to the nearest node).
    pub fn sees(&self, p: [f64; 3]) -> bool {
        self.shadows.iter().any(|s| s.sees(p))
    }

    /// The threats whose range plus the ramp and the margin reach within plan distance of a polyline.
    fn near(&self, pts: &[[f64; 3]]) -> Vec<ThreatSite> {
        let reach = self.spec.ramp_m + self.spec.margin_m;
        self.seen
            .threats
            .iter()
            .filter(|t| pts.iter().any(|&p| dist2d(t.pos, p) <= t.range_m + reach))
            .copied()
            .collect()
    }
}

impl Exposure for ThreatZones<'_, '_> {
    fn cost_per_mille(&self, p: [f64; 3]) -> u32 {
        self.shadows.iter().filter(|s| s.sees(p)).map(|s| s.site.cost).fold(0u32, u32::saturating_add)
    }
}

impl PreferredHeight for ThreatZones<'_, '_> {
    fn preferred_m(&self, x: f64, y: f64) -> f64 {
        // Distances outside each zone's edge (0 inside), the two smallest.
        let (mut e1, mut e2) = (f64::INFINITY, f64::INFINITY);
        for t in &self.seen.threats {
            let e = (dist2d(t.pos, [x, y, 0.0]) - t.range_m).max(0.0);
            if e < e1 {
                e2 = e1;
                e1 = e;
            } else if e < e2 {
                e2 = e;
            }
        }
        if !e1.is_finite() {
            return self.cruise_m;
        }
        // Between two zones that nearly touch: stay low (no climb between them).
        if e2.is_finite() && e1 + e2 < self.spec.merge_gap_m {
            return 0.0;
        }
        if self.spec.ramp_m <= 0.0 {
            return if e1 > 0.0 { self.cruise_m } else { 0.0 };
        }
        self.cruise_m * (e1 / self.spec.ramp_m).min(1.0)
    }
}

enum Refine<'e> {
    Pending(Box<HeliPlanner<'e>>),
    /// The first search failed (expansion cap): the retry at the transit weight.
    Retry(Box<HeliPlanner<'e>>, u32),
    Done(HeliPlan),
    /// The threatened search found no way: the transit plan is flown there.
    Failed,
}

/// One stretch of the transit plan to fly low.
struct Stretch<'e> {
    /// First and last transit point index replaced.
    i0: usize,
    i1: usize,
    /// The threats near it when it was planned (the key for re-use).
    key: Vec<ThreatSite>,
    state: Refine<'e>,
}

/// What a stretch is, for hosts and tests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StretchInfo {
    /// Along-route distance (on the transit plan) where it starts and ends, metres.
    pub start_m: f64,
    /// See `start_m`.
    pub end_m: f64,
    /// Refined (planned low, or failed and flown at transit height).
    pub refined: bool,
    /// The threatened search failed.
    pub failed: bool,
    /// Expansions spent on it so far.
    pub expansions: u32,
}

/// A helicopter route at transit height, refined to nap-of-the-earth near threats while it is flown.
pub struct HybridPlanner<'e> {
    spec: HeliSpec,
    zones: &'e ThreatZones<'e, 'e>,
    transit: HeliPlan,
    /// Along-route distance of each transit point.
    cum: Vec<f64>,
    stretches: Vec<Stretch<'e>>,
}

impl std::fmt::Debug for HybridPlanner<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("HybridPlanner")
            .field("transit_points", &self.transit.points.len())
            .field("stretches", &self.stretches())
            .finish_non_exhaustive()
    }
}

impl<'e> HybridPlanner<'e> {
    /// Plan the transit route at once (the first plan) and find the stretches to fly low.
    pub fn new(
        layer: &HeliLayer<'_, '_>,
        from: [f64; 3],
        to: [f64; 3],
        zones: &'e ThreatZones<'e, 'e>,
        spec: HeliSpec,
    ) -> Result<Self, AirError> {
        let transit = HeliPlanner::new(layer, from, to, Threat::Transit, spec)?.run(layer)?;
        let mut cum = Vec::with_capacity(transit.points.len());
        let mut s = 0.0;
        for (i, p) in transit.points.iter().enumerate() {
            if i > 0 {
                s += dist2d(transit.points[i - 1].pos, p.pos);
            }
            cum.push(s);
        }
        let mut h = Self { spec, zones, transit, cum, stretches: Vec::new() };
        h.stretches = h.split(layer, &[]);
        Ok(h)
    }

    /// The transit plan (the first plan).
    pub fn transit(&self) -> &HeliPlan {
        &self.transit
    }

    /// Along-route distance (on the transit plan) of each of its points.
    pub fn along(&self) -> &[f64] {
        &self.cum
    }

    /// The stretches, in route order.
    pub fn stretches(&self) -> Vec<StretchInfo> {
        self.stretches
            .iter()
            .map(|s| StretchInfo {
                start_m: self.cum[s.i0],
                end_m: self.cum[s.i1],
                refined: matches!(s.state, Refine::Done(_) | Refine::Failed),
                failed: matches!(s.state, Refine::Failed),
                expansions: match &s.state {
                    Refine::Pending(p) => p.expansions(),
                    Refine::Retry(p, first) => first + p.expansions(),
                    Refine::Done(p) => p.expansions,
                    Refine::Failed => 0,
                },
            })
            .collect()
    }

    /// The transit-plan index ranges to fly low: points a threat sees, widened by the margin, merged when close.
    fn ranges(&self) -> Vec<(usize, usize)> {
        let hs = self.zones.spec;
        let n = self.transit.points.len();
        let seen: Vec<bool> = self.transit.points.iter().map(|p| self.zones.sees(p.pos)).collect();
        let mut out: Vec<(usize, usize)> = Vec::new();
        let mut i = 0;
        while i < n {
            if !seen[i] {
                i += 1;
                continue;
            }
            let mut j = i;
            while j + 1 < n && seen[j + 1] {
                j += 1;
            }
            // Widen by the margin along the route.
            let (a, b) = (self.cum[i] - hs.margin_m, self.cum[j] + hs.margin_m);
            let i0 = self.cum.iter().rposition(|&c| c <= a).unwrap_or(0);
            let i1 = self.cum.iter().position(|&c| c >= b).unwrap_or(n - 1);
            match out.last_mut() {
                Some(last) if self.cum[i0] - self.cum[last.1] < hs.merge_gap_m => last.1 = last.1.max(i1),
                _ => out.push((i0, i1)),
            }
            i = j + 1;
        }
        out.retain(|&(a, b)| b > a);
        out
    }

    /// The stretches for the current threats, re-using refined ones from `old` whose range and threats are the same.
    fn split(&self, layer: &HeliLayer<'_, '_>, old: &[(usize, usize, Vec<ThreatSite>, HeliPlan)]) -> Vec<Stretch<'e>> {
        let pts: Vec<[f64; 3]> = self.transit.points.iter().map(|p| p.pos).collect();
        let mut out = Vec::new();
        for (i0, i1) in self.ranges() {
            let key = self.zones.near(&pts[i0..=i1]);
            if let Some((_, _, _, plan)) = old.iter().find(|o| o.0 == i0 && o.1 == i1 && o.2 == key) {
                out.push(Stretch { i0, i1, key, state: Refine::Done(plan.clone()) });
                continue;
            }
            let state = match HeliPlanner::new(layer, pts[i0], pts[i1], Threat::Threatened, self.spec) {
                Ok(p) => Refine::Pending(Box::new(p.with_exposure(self.zones).with_preferred(self.zones))),
                Err(_) => Refine::Failed,
            };
            out.push(Stretch { i0, i1, key, state });
        }
        out
    }

    /// New or moved threats: find the stretches again and re-plan only those whose range or nearby threats changed
    /// (refined stretches with the same range and threats are kept). Returns how many stretches must be refined.
    pub fn update_threats(&mut self, layer: &HeliLayer<'_, '_>, zones: &'e ThreatZones<'e, 'e>) -> usize {
        let old: Vec<(usize, usize, Vec<ThreatSite>, HeliPlan)> = self
            .stretches
            .iter()
            .filter_map(|s| match &s.state {
                Refine::Done(p) => Some((s.i0, s.i1, s.key.clone(), p.clone())),
                _ => None,
            })
            .collect();
        self.zones = zones;
        self.stretches = self.split(layer, &old);
        self.stretches.iter().filter(|s| matches!(s.state, Refine::Pending(_) | Refine::Retry(..))).count()
    }

    /// Refine the stretches in route order with at most `budget` expansions; `true` once all are refined. Any split
    /// of the budget gives the same route.
    pub fn step(&mut self, layer: &HeliLayer<'_, '_>, budget: u32) -> bool {
        let mut left = budget;
        let pts: Vec<[f64; 3]> = self.transit.points.iter().map(|p| p.pos).collect();
        for s in self.stretches.iter_mut() {
            loop {
                let (p, first) = match &mut s.state {
                    Refine::Pending(p) => (p, None),
                    Refine::Retry(p, n) => (p, Some(*n)),
                    _ => break,
                };
                if left == 0 {
                    return false;
                }
                let before = p.expansions();
                let r = p.step(layer, left);
                left = left.saturating_sub(p.expansions() - before);
                match (r, first) {
                    (Some(Ok(plan)), _) => s.state = Refine::Done(plan),
                    (Some(Err(_)), None) => {
                        // Over the cap: once more at the transit weight (faster, a little less tight).
                        let spent = p.expansions();
                        let spec = HeliSpec { threat_weight: self.spec.weight, ..self.spec };
                        s.state = match HeliPlanner::new(layer, pts[s.i0], pts[s.i1], Threat::Threatened, spec) {
                            Ok(q) => {
                                Refine::Retry(Box::new(q.with_exposure(self.zones).with_preferred(self.zones)), spent)
                            }
                            Err(_) => Refine::Failed,
                        };
                    }
                    (Some(Err(_)), Some(_)) => s.state = Refine::Failed,
                    (None, _) => return false,
                }
            }
        }
        true
    }

    /// Refine everything.
    pub fn run(&mut self, layer: &HeliLayer<'_, '_>) {
        while !self.step(layer, u32::MAX) {}
    }

    /// Along-route distance where the next unrefined stretch starts.
    pub fn next_unrefined_m(&self) -> Option<f64> {
        self.stretches
            .iter()
            .find(|s| matches!(s.state, Refine::Pending(_) | Refine::Retry(..)))
            .map(|s| self.cum[s.i0])
    }

    /// The next unrefined stretch starts less than `lookahead_m` ahead of a helicopter `progress_m` along the route:
    /// refine now.
    pub fn urgent(&self, progress_m: f64) -> bool {
        self.next_unrefined_m().is_some_and(|s| s - progress_m < self.zones.spec.lookahead_m)
    }

    /// The route as it stands: the transit plan with every refined stretch flown low, timed again.
    pub fn points(&self) -> Vec<AirPoint> {
        let t = &self.transit.points;
        let mut out: Vec<([f64; 3], super::AirPointKind)> = Vec::with_capacity(t.len());
        let mut next = 0usize;
        for s in &self.stretches {
            let Refine::Done(plan) = &s.state else { continue };
            out.extend(t[next..s.i0].iter().map(|p| (p.pos, p.kind)));
            out.extend(plan.points.iter().map(|p| (p.pos, p.kind)));
            next = s.i1 + 1;
        }
        out.extend(t[next..].iter().map(|p| (p.pos, p.kind)));
        out.dedup_by(|a, b| a.0 == b.0);
        finish_points(out, &self.spec)
    }
}
