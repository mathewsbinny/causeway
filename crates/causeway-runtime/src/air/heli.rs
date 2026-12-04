//! Helicopter planning (docs/03-techniques.md 3.7.1): A* over (cell, altitude band) on a coarse copy of the flight
//! floor, bands every 10 m above the floor; string-pulled against the fine floor and smoothed into a centripetal
//! Catmull-Rom spline whose samples stay on or above the floor.
//!
//! - **Grid:** blocks of the field's cells about `plan_cell_m` across (8 m), each with the highest floor of its
//!   cells, so a plan clear of the coarse floor is clear of the fine one.
//! - **Moves:** up or down one band in place; to each of the 8 neighbours at the band below, the same band, the band
//!   above, or the band that holds the current altitude. A move is allowed when the height at its middle (where it
//!   crosses into the next block) clears the floors of the blocks it touches (both side blocks too on diagonals),
//!   so the helicopter climbs before a wall and descends after it.
//! - **Costs** (integer millimetre-equivalents): plan distance x (1000 + band cost x |band - preferred band|) /
//!   1000, plus climbing x `climb_cost` / 1000 and descending x `descend_cost` / 1000. The preferred band is the
//!   tactical knob: [`Threat::Threatened`] prefers band 0 (terrain following, 10 m bands over a floor that already
//!   holds the clearances), [`Threat::Transit`] the cruise band (40 m) with a weaker pull.
//! - **Heuristic:** plan distance plus the climb or descent still needed (admissible: the factors are at least 1).
//! - **Time-sliced:** [`HeliPlanner::step`] runs at most a budget of expansions; any split gives the same plan.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use causeway_format::air::AirSpot;

use super::field::AirField;
use super::{AirError, AirPoint, AirPointKind, FnvMap, dist2d};
use crate::vehicle::fmath::atan2;

/// Helicopter planning parameters ([E] estimates: BFBC2's helicopter flight data are not in the scene).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeliSpec {
    /// Planning block size, metres (8).
    pub plan_cell_m: f64,
    /// Band height, metres (10).
    pub band_m: f64,
    /// Number of bands (24: up to 230 m over the floor).
    pub bands: u8,
    /// The transit band (4: 40 m over the floor).
    pub cruise_band: u8,
    /// Cost per metre climbed, per mille of a horizontal metre (2000).
    pub climb_cost: u32,
    /// Cost per metre descended (500).
    pub descend_cost: u32,
    /// Per band away from the preferred band, per mille added to a horizontal metre: threatened (250).
    pub threat_band_cost: u32,
    /// The same in transit (60).
    pub transit_band_cost: u32,
    /// Cruise speed, m/s (40, the BFBC2 adapter's helicopter class [E]).
    pub speed: f64,
    /// Climb / descent rate, m/s (6 [E]).
    pub vrate: f64,
    /// Expansion cap (200,000).
    pub max_expansions: u32,
    /// Heuristic weight, per mille (1500: a plan costs at most 1.5 times the optimum; on MP_005 this cut the
    /// median plan from 13 ms to 0.4 ms and kept threatened routes about half as high over the floor as transit
    /// ones; 1000 is admissible and optimal).
    pub weight: u32,
    /// Spline sample spacing, metres (4).
    pub sample_m: f64,
    /// String pulling looks at most this many points ahead (48).
    pub lookahead: usize,
}

impl Default for HeliSpec {
    fn default() -> Self {
        Self {
            plan_cell_m: 8.0,
            band_m: 10.0,
            bands: 24,
            cruise_band: 4,
            climb_cost: 2000,
            descend_cost: 500,
            threat_band_cost: 250,
            transit_band_cost: 60,
            speed: 40.0,
            vrate: 6.0,
            max_expansions: 200_000,
            weight: 1500,
            sample_m: 4.0,
            lookahead: 48,
        }
    }
}

/// The tactical knob: how the planner weighs altitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Threat {
    /// Under threat: hug the terrain (prefer band 0).
    Threatened,
    /// In transit: prefer the cruise band.
    Transit,
}

/// The coarse planning grid of one helicopter class.
#[derive(Clone, Debug)]
pub struct HeliLayer<'f, 'a> {
    /// The field.
    pub field: &'f AirField<'a>,
    /// Field cells per block side.
    pub k: usize,
    /// Blocks across.
    pub cw: usize,
    /// Blocks down.
    pub ch: usize,
    cfloor: Vec<u16>,
}

impl<'f, 'a> HeliLayer<'f, 'a> {
    /// Build the coarse grid (each block the highest floor of its cells).
    pub fn new(field: &'f AirField<'a>, spec: &HeliSpec) -> Self {
        let k = ((spec.plan_cell_m / field.cell()).round() as usize).max(1);
        let (w, h) = (field.width(), field.height());
        let (cw, ch) = (w.div_ceil(k), h.div_ceil(k));
        let mut cfloor = vec![0u16; cw * ch];
        for gy in 0..h {
            for gx in 0..w {
                let c = &mut cfloor[(gy / k) * cw + gx / k];
                *c = (*c).max(field.floor_h(gx, gy));
            }
        }
        Self { field, k, cw, ch, cfloor }
    }

    /// The block holding world (x, y).
    pub fn block_of(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        self.field.cell_of(x, y).map(|(gx, gy)| (gx / self.k, gy / self.k))
    }

    /// World (x, y) of a block's centre.
    pub fn block_centre(&self, bx: usize, by: usize) -> (f64, f64) {
        let (x0, y0) = self.field.corner();
        let c = self.field.cell();
        let span = |b: usize, n: usize| (n - b * self.k).min(self.k) as f64;
        (
            x0 + (bx * self.k) as f64 * c + span(bx, self.field.width()) * c / 2.0,
            y0 + (by * self.k) as f64 * c + span(by, self.field.height()) * c / 2.0,
        )
    }

    /// The floor of a block, world z.
    pub fn block_floor(&self, bx: usize, by: usize) -> f64 {
        self.field.z_of(self.cfloor[by * self.cw + bx])
    }
}

/// A helicopter plan.
#[derive(Clone, Debug, PartialEq)]
pub struct HeliPlan {
    /// The search's points: the start, one per (block, band) state, the goal.
    pub raw: Vec<[f64; 3]>,
    /// The string-pulled waypoints (start and goal included).
    pub waypoints: Vec<[f64; 3]>,
    /// The smoothed trajectory, sampled.
    pub points: Vec<AirPoint>,
    /// Search cost.
    pub cost: u64,
    /// Expansions used.
    pub expansions: u32,
}

impl HeliPlan {
    /// Trajectory length, metres (3-D).
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| super::dist3(w[0].pos, w[1].pos)).sum()
    }
}

/// A time-sliced helicopter search.
#[derive(Clone, Debug)]
pub struct HeliPlanner {
    spec: HeliSpec,
    from: [f64; 3],
    to: [f64; 3],
    goal: u32,
    pref: i64,
    band_cost: u64,
    open: BinaryHeap<Reverse<(u64, u64, u32)>>,
    /// state -> (g, parent, closed)
    g: FnvMap<u32, (u64, u32, bool)>,
    seq: u64,
    expansions: u32,
    result: Option<Result<HeliPlan, AirError>>,
}

const NO_PARENT: u32 = u32::MAX;

impl HeliPlanner {
    /// A search from `from` to `to` (world points; below the floor at either end means a vertical take-off from /
    /// landing onto that point).
    pub fn new(
        layer: &HeliLayer<'_, '_>,
        from: [f64; 3],
        to: [f64; 3],
        threat: Threat,
        spec: HeliSpec,
    ) -> Result<Self, AirError> {
        let s = Self::state_at(layer, &spec, from).ok_or(AirError::OutOfField)?;
        let t = Self::state_at(layer, &spec, to).ok_or(AirError::OutOfField)?;
        let (pref, band_cost) = match threat {
            Threat::Threatened => (0, spec.threat_band_cost as u64),
            Threat::Transit => (spec.cruise_band as i64, spec.transit_band_cost as u64),
        };
        let mut p = Self {
            spec,
            from,
            to,
            goal: t,
            pref,
            band_cost,
            open: BinaryHeap::new(),
            g: FnvMap::default(),
            seq: 0,
            expansions: 0,
            result: None,
        };
        p.g.insert(s, (0, NO_PARENT, false));
        let h = p.heuristic(layer, s);
        p.open.push(Reverse((h, 0, s)));
        Ok(p)
    }

    /// A search to land on a spot.
    pub fn to_spot(
        layer: &HeliLayer<'_, '_>,
        from: [f64; 3],
        spot: &AirSpot,
        threat: Threat,
        spec: HeliSpec,
    ) -> Result<Self, AirError> {
        Self::new(layer, from, spot.pos.map(|v| v as f64 / 1000.0), threat, spec)
    }

    fn state_at(layer: &HeliLayer<'_, '_>, spec: &HeliSpec, p: [f64; 3]) -> Option<u32> {
        let (bx, by) = layer.block_of(p[0], p[1])?;
        if p[2] > layer.field.ceiling() {
            return None;
        }
        let f = layer.block_floor(bx, by);
        let band = (((p[2] - f) / spec.band_m).round().max(0.0) as i64).min(spec.bands as i64 - 1);
        if f + band as f64 * spec.band_m > layer.field.ceiling() + 1e-6 {
            return None;
        }
        Some(((by * layer.cw + bx) * spec.bands as usize + band as usize) as u32)
    }

    fn decode(&self, layer: &HeliLayer<'_, '_>, s: u32) -> (usize, usize, i64) {
        let b = self.spec.bands as usize;
        let c = s as usize / b;
        (c % layer.cw, c / layer.cw, (s as usize % b) as i64)
    }

    fn z(&self, layer: &HeliLayer<'_, '_>, bx: usize, by: usize, band: i64) -> f64 {
        layer.block_floor(bx, by) + band as f64 * self.spec.band_m
    }

    fn heuristic(&self, layer: &HeliLayer<'_, '_>, s: u32) -> u64 {
        let (bx, by, band) = self.decode(layer, s);
        let (gx, gy, gb) = self.decode(layer, self.goal);
        let block_mm = layer.k as f64 * layer.field.cell() * 1000.0;
        let (dx, dy) = ((bx as f64 - gx as f64) * block_mm, (by as f64 - gy as f64) * block_mm);
        let plan = (dx * dx + dy * dy).sqrt();
        let dz = (self.z(layer, gx, gy, gb) - self.z(layer, bx, by, band)) * 1000.0;
        let vert = if dz > 0.0 {
            dz * self.spec.climb_cost as f64 / 1000.0
        } else {
            -dz * self.spec.descend_cost as f64 / 1000.0
        };
        (plan + vert).floor().max(0.0) as u64 * self.spec.weight as u64 / 1000
    }

    fn vcost(&self, dz_m: f64) -> u64 {
        let mm = (dz_m.abs() * 1000.0).round() as u64;
        if dz_m > 0.0 { mm * self.spec.climb_cost as u64 / 1000 } else { mm * self.spec.descend_cost as u64 / 1000 }
    }

    fn push(&mut self, layer: &HeliLayer<'_, '_>, s: u32, g: u64, parent: u32) {
        let better = match self.g.get(&s) {
            Some(&(old, _, closed)) => !closed && g < old,
            None => true,
        };
        if better {
            self.g.insert(s, (g, parent, false));
            self.seq += 1;
            let f = g + self.heuristic(layer, s);
            self.open.push(Reverse((f, self.seq, s)));
        }
    }

    fn expand(&mut self, layer: &HeliLayer<'_, '_>, s: u32, g: u64) {
        let (bx, by, band) = self.decode(layer, s);
        let nb = self.spec.bands as i64;
        let z = self.z(layer, bx, by, band);
        let ceiling = layer.field.ceiling() + 1e-6;
        let id = |x: usize, y: usize, b: i64| ((y * layer.cw + x) * nb as usize + b as usize) as u32;
        // Up and down in place.
        for db in [-1i64, 1] {
            let b2 = band + db;
            if b2 >= 0 && b2 < nb && self.z(layer, bx, by, b2) <= ceiling {
                let c = self.vcost(db as f64 * self.spec.band_m);
                self.push(layer, id(bx, by, b2), g + c, s);
            }
        }
        let block_mm = (layer.k as f64 * layer.field.cell() * 1000.0).round() as u64;
        let diag_mm = (block_mm as f64 * std::f64::consts::SQRT_2).round() as u64;
        for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let (nx, ny) = (bx as i64 + dx, by as i64 + dy);
            if nx < 0 || ny < 0 || nx >= layer.cw as i64 || ny >= layer.ch as i64 {
                continue;
            }
            let (nx, ny) = (nx as usize, ny as usize);
            let fn_ = layer.block_floor(nx, ny);
            let mut need = layer.block_floor(bx, by).max(fn_);
            if dx != 0 && dy != 0 {
                need = need.max(layer.block_floor(nx, by)).max(layer.block_floor(bx, ny));
            }
            let hold = ((z - fn_) / self.spec.band_m).ceil();
            let mut cands = [band - 1, band, band + 1, if hold >= 0.0 { hold as i64 } else { 0 }];
            cands.sort_unstable();
            let d = if dx != 0 && dy != 0 { diag_mm } else { block_mm };
            let mut last = -1i64;
            for b2 in cands {
                if b2 == last || b2 < 0 || b2 >= nb {
                    continue;
                }
                last = b2;
                let z2 = fn_ + b2 as f64 * self.spec.band_m;
                if z2 > ceiling || (z + z2) / 2.0 < need - 1e-9 {
                    continue;
                }
                let c = d * self.factor(b2) / 1000 + self.vcost(z2 - z);
                self.push(layer, id(nx, ny, b2), g + c, s);
            }
        }
    }

    fn factor(&self, band: i64) -> u64 {
        1000 + self.band_cost * (band - self.pref).unsigned_abs()
    }

    /// Run at most `budget` expansions; `Some` once the search is finished (the same result on every later call).
    pub fn step(&mut self, layer: &HeliLayer<'_, '_>, budget: u32) -> Option<Result<HeliPlan, AirError>> {
        if let Some(r) = &self.result {
            return Some(r.clone());
        }
        let mut left = budget;
        while left > 0 {
            let Some(Reverse((_, _, s))) = self.open.pop() else {
                self.result = Some(Err(AirError::NoPath));
                return self.result.clone();
            };
            let (g, _, closed) = self.g[&s];
            if closed {
                continue;
            }
            self.g.insert(s, (g, self.g[&s].1, true));
            if s == self.goal {
                self.result = Some(Ok(self.finish(layer, g)));
                return self.result.clone();
            }
            self.expansions += 1;
            left -= 1;
            if self.expansions > self.spec.max_expansions {
                self.result = Some(Err(AirError::NoPath));
                return self.result.clone();
            }
            self.expand(layer, s, g);
        }
        None
    }

    /// Run to the end.
    pub fn run(&mut self, layer: &HeliLayer<'_, '_>) -> Result<HeliPlan, AirError> {
        loop {
            if let Some(r) = self.step(layer, u32::MAX) {
                return r;
            }
        }
    }

    /// Expansions so far.
    pub fn expansions(&self) -> u32 {
        self.expansions
    }

    fn finish(&self, layer: &HeliLayer<'_, '_>, cost: u64) -> HeliPlan {
        let mut states = Vec::new();
        let mut s = self.goal;
        loop {
            states.push(s);
            let p = self.g[&s].1;
            if p == NO_PARENT {
                break;
            }
            s = p;
        }
        states.reverse();
        let n = states.len();
        let mut raw = vec![self.from];
        for (i, &s) in states.iter().enumerate() {
            let (bx, by, band) = self.decode(layer, s);
            let z = self.z(layer, bx, by, band);
            let (x, y) = if i == 0 {
                (self.from[0], self.from[1])
            } else if i + 1 == n {
                (self.to[0], self.to[1])
            } else {
                layer.block_centre(bx, by)
            };
            raw.push([x, y, z]);
        }
        raw.push(self.to);
        raw.dedup();
        let waypoints = pull(layer.field, &raw, self.spec.lookahead, self.spec.band_m);
        let points = smooth(layer.field, &waypoints, &self.spec);
        HeliPlan { raw, waypoints, points, cost, expansions: self.expansions }
    }
}

/// String pulling: keep the start and the goal; from each kept point jump to the farthest later point (at most
/// `look` ahead) the straight segment to which clears the fine floor and stays no higher over it than the search's
/// own points in between (their highest height over the floor plus one band, `slack`), so a shortcut keeps the
/// chosen altitude band: a threatened route still follows the terrain instead of bridging valleys. The first and
/// last legs (vertical take-off and landing below the floor) are kept as they are.
fn pull(f: &AirField<'_>, raw: &[[f64; 3]], look: usize, slack: f64) -> Vec<[f64; 3]> {
    if raw.len() <= 3 {
        return raw.to_vec();
    }
    let agl: Vec<f64> = raw.iter().map(|p| p[2] - f.floor_z(p[0], p[1])).collect();
    let last = raw.len() - 2; // the last state point; raw[last + 1] is the goal
    let mut out = vec![raw[0], raw[1]];
    let mut i = 1;
    while i < last {
        let mut j = (i + look).min(last);
        while j > i + 1
            && !(f.segment_clear(raw[i], raw[j])
                && under(f, raw[i], raw[j], agl[i..=j].iter().copied().fold(f64::NEG_INFINITY, f64::max) + slack))
        {
            j -= 1;
        }
        out.push(raw[j]);
        i = j;
    }
    out.push(raw[raw.len() - 1]);
    out.dedup();
    out
}

/// The segment a-b stays at most `cap` over the floor (samples every half cell).
fn under(f: &AirField<'_>, a: [f64; 3], b: [f64; 3], cap: f64) -> bool {
    let n = ((dist2d(a, b) / (f.cell() * 0.5)).ceil() as usize).max(1);
    (0..=n).all(|k| {
        let q = lerp(a, b, k as f64 / n as f64);
        q[2] - f.floor_z(q[0], q[1]) <= cap + 1e-9
    })
}

fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

/// Centripetal Catmull-Rom between p1 and p2 (neighbours p0, p3) at u in [0, 1] (Barry-Goldman).
fn catmull(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3], u: f64) -> [f64; 3] {
    let knot = |a: [f64; 3], b: [f64; 3]| super::dist3(a, b).sqrt().max(1e-6);
    let t0 = 0.0;
    let t1 = t0 + knot(p0, p1);
    let t2 = t1 + knot(p1, p2);
    let t3 = t2 + knot(p2, p3);
    let t = t1 + (t2 - t1) * u;
    let a1 = lerp(p0, p1, (t - t0) / (t1 - t0));
    let a2 = lerp(p1, p2, (t - t1) / (t2 - t1));
    let a3 = lerp(p2, p3, (t - t2) / (t3 - t2));
    let b1 = lerp(a1, a2, (t - t0) / (t2 - t0));
    let b2 = lerp(a2, a3, (t - t1) / (t3 - t1));
    lerp(b1, b2, (t - t1) / (t2 - t1))
}

/// The trajectory: the vertical take-off leg, the spline through the flown waypoints (each span sampled every
/// `sample_m`, samples raised onto the floor; a span whose samples do not clear the floor between them is flown
/// straight instead), the hover and the landing leg.
fn smooth(f: &AirField<'_>, wp: &[[f64; 3]], spec: &HeliSpec) -> Vec<AirPoint> {
    let n = wp.len();
    let mut pts: Vec<([f64; 3], AirPointKind)> = vec![(wp[0], AirPointKind::Fly)];
    if n < 2 {
        return finish_points(pts, spec);
    }
    // Vertical legs: the start / goal below the floor (take-off, landing).
    let takeoff = n >= 3 && !f.point_ok(wp[0]);
    let landing = n >= 3 && !f.point_ok(wp[n - 1]);
    let (a, b) = (if takeoff { 1 } else { 0 }, if landing { n - 2 } else { n - 1 });
    if takeoff {
        pts[0].1 = AirPointKind::Land;
        pts.push((wp[1], AirPointKind::TakeOff));
    }
    for i in a..b {
        let p0 = if i > a { wp[i - 1] } else { wp[i] };
        let p3 = if i + 2 <= b { wp[i + 2] } else { wp[i + 1] };
        let (p1, p2) = (wp[i], wp[i + 1]);
        let m = ((dist2d(p1, p2).max((p2[2] - p1[2]).abs()) / spec.sample_m).ceil() as usize).max(1);
        let mut span: Vec<[f64; 3]> = (1..=m)
            .map(|k| {
                let mut q = catmull(p0, p1, p2, p3, k as f64 / m as f64);
                q[2] = q[2].max(f.floor_z(q[0], q[1])).min(f.ceiling());
                q
            })
            .collect();
        let mut prev = p1;
        let ok = span.iter().all(|&q| {
            let c = f.segment_clear(prev, q);
            prev = q;
            c
        });
        if !ok {
            span = (1..=m).map(|k| lerp(p1, p2, k as f64 / m as f64)).collect();
        }
        *span.last_mut().expect("span") = p2;
        pts.extend(span.into_iter().map(|q| (q, AirPointKind::Fly)));
    }
    if landing {
        if let Some(l) = pts.last_mut() {
            l.1 = AirPointKind::Hover;
        }
        pts.push((wp[n - 1], AirPointKind::Land));
    }
    finish_points(pts, spec)
}

fn finish_points(pts: Vec<([f64; 3], AirPointKind)>, spec: &HeliSpec) -> Vec<AirPoint> {
    let mut out: Vec<AirPoint> = Vec::with_capacity(pts.len());
    let mut yaw = 0.0;
    let mut t = 0.0;
    for (k, &(p, kind)) in pts.iter().enumerate() {
        if let Some(q) = pts.get(k + 1).map(|q| q.0)
            && dist2d(p, q) > 1e-6
        {
            yaw = atan2(q[1] - p[1], q[0] - p[0]);
        }
        if let Some(prev) = out.last() {
            t += (dist2d(prev.pos, p) / spec.speed).max((p[2] - prev.pos[2]).abs() / spec.vrate);
        }
        out.push(AirPoint { pos: p, yaw, kind, t });
    }
    out
}
