//! Helicopter planning (docs/explanation/techniques.md 3.7.1): A* over (cell, altitude level) on a coarse copy of the
//! flight floor; string-pulled against the fine floor and smoothed into a centripetal Catmull-Rom spline whose samples
//! stay on or above the floor.
//!
//! - **Grid:** blocks of the field's cells about `plan_cell_m` across (8 m), each with the highest floor of its
//!   cells, so a plan clear of the coarse floor is clear of the fine one.
//! - **Levels:** heights over the block floor. In transit every 10 m; under threat every 5 m up to 20 m (nap of the
//!   earth, where a few metres decide whether a ridge masks the aircraft), then every 10 m.
//! - **Moves:** up or down one level in place; to each of the 8 neighbours at the level below, the same level, the
//!   level above, or the lowest level that holds the current altitude. A move is allowed when the height at its
//!   middle (where it crosses into the next block) clears the floors of the blocks it touches (both side blocks too
//!   on diagonals), so the helicopter climbs before a wall and descends after it.
//! - **Costs** (integer millimetre-equivalents): plan distance x (1000 + band cost x |height - preferred height| /
//!   10 m + exposure) / 1000, plus climbing x `climb_cost` / 1000 and descending x `descend_cost` / 1000. The
//!   preferred height is the tactical knob: [`Threat::Threatened`] prefers the floor (terrain following over a floor
//!   that already holds the clearances), [`Threat::Transit`] DICE's evasive altitude (50 m) with a weaker pull. The
//!   optional [`Exposure`] adds a cost per metre flown where known threats see the aircraft ([`MaskedThreats`]: a
//!   line of sight over the flight field's terrain).
//! - **Heuristic:** plan distance plus the climb or descent still needed (admissible: the factors are at least 1),
//!   weighted: 1.5 in transit, 1.1 under threat (closer to the optimum, so the route really uses the cover).
//! - **Time-sliced:** [`HeliPlanner::step`] runs at most a budget of expansions; any split gives the same plan.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use causeway_format::air::AirSpot;

use super::field::AirField;
use super::{AirError, AirPoint, AirPointKind, FnvMap, dist2d};
use crate::vehicle::fmath::{PI, TWO_PI, atan2};

/// Helicopter planning parameters. [D] DICE's values (BFBC2's AI pilot settings, `HelicopterControlConstantData`,
/// and the helicopters' tail-rotor engines, round CW-RE2); [E] estimates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeliSpec {
    /// Planning block size, metres (8).
    pub plan_cell_m: f64,
    /// Band height, metres (10).
    pub band_m: f64,
    /// Number of 10 m bands (24: up to 230 m over the floor).
    pub bands: u8,
    /// Under threat: the fine level spacing near the floor, metres (5 [E]).
    pub fine_band_m: f64,
    /// Under threat: fine levels up to this height over the floor, metres (20 [E]); 10 m levels above.
    pub fine_top_m: f64,
    /// Transit height over the floor, metres (50 [D]: DICE's `EvasiveAltitude`).
    pub cruise_m: f64,
    /// Hover height over a target for an attack, metres (55 [D]: DICE's `AttackHeight`), see [`attack_point`].
    pub attack_height_m: f64,
    /// Cost per metre climbed, per mille of a horizontal metre (2000).
    pub climb_cost: u32,
    /// Cost per metre descended (500).
    pub descend_cost: u32,
    /// Per 10 m away from the preferred height, per mille added to a horizontal metre: threatened (250).
    pub threat_band_cost: u32,
    /// The same in transit (60).
    pub transit_band_cost: u32,
    /// Cruise speed, m/s (40, the BFBC2 adapter's helicopter class [E]).
    pub speed: f64,
    /// Climb / descent rate, m/s (6 [E]).
    pub vrate: f64,
    /// Yaw rate with full tail-rotor authority, rad/s (1.0 [E]).
    pub yaw_rate: f64,
    /// Speed at which the tail rotor's yaw authority has faded to `yaw_authority_fast`, m/s (95 km/h [D]).
    pub yaw_fade_speed: f64,
    /// Tail-rotor yaw authority left at and above `yaw_fade_speed` (0.3 [D]: `HorisontalMinEffectMod`).
    pub yaw_authority_fast: f64,
    /// Expansion cap in transit (200,000).
    pub max_expansions: u32,
    /// Expansion cap under threat (800,000: the fine levels and the low weight search far more states on long
    /// routes; the search is time-sliced, so a host spreads it over frames).
    pub threat_max_expansions: u32,
    /// Heuristic weight in transit, per mille (1500: a plan costs at most 1.5 times the optimum; on MP_005 this
    /// cut the median plan from 13 ms to 0.4 ms; 1000 is admissible and optimal).
    pub weight: u32,
    /// Heuristic weight under threat, per mille (1100: close to the optimum, so the route takes the cover).
    pub threat_weight: u32,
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
            fine_band_m: 5.0,
            fine_top_m: 20.0,
            cruise_m: 50.0,
            attack_height_m: 55.0,
            climb_cost: 2000,
            descend_cost: 500,
            threat_band_cost: 250,
            transit_band_cost: 60,
            speed: 40.0,
            vrate: 6.0,
            yaw_rate: 1.0,
            yaw_fade_speed: 95.0 / 3.6,
            yaw_authority_fast: 0.3,
            max_expansions: 200_000,
            threat_max_expansions: 800_000,
            weight: 1500,
            threat_weight: 1100,
            sample_m: 4.0,
            lookahead: 48,
        }
    }
}

impl HeliSpec {
    /// The altitude levels over the floor of a search, metres, ascending from 0.
    pub fn levels(&self, threat: Threat) -> Vec<f64> {
        let top = (self.bands.max(1) - 1) as f64 * self.band_m;
        let mut out = Vec::new();
        if threat == Threat::Threatened && self.fine_band_m > 0.0 {
            let mut k = 0u32;
            while k as f64 * self.fine_band_m <= self.fine_top_m.min(top) + 1e-9 {
                out.push(k as f64 * self.fine_band_m);
                k += 1;
            }
        }
        let start = out.last().copied();
        for b in 0..self.bands as u32 {
            let h = b as f64 * self.band_m;
            if start.is_none_or(|s| h > s + 1e-9) {
                out.push(h);
            }
        }
        out
    }

    /// Yaw rate available at a speed, rad/s: the tail rotor's authority fades linearly to `yaw_authority_fast` at
    /// `yaw_fade_speed` (DICE's formula, round CW-RE2).
    pub fn yaw_rate_at(&self, speed: f64) -> f64 {
        let f = if self.yaw_fade_speed > 0.0 { (speed / self.yaw_fade_speed).min(1.0) } else { 1.0 };
        self.yaw_rate * (1.0 - (1.0 - self.yaw_authority_fast) * f)
    }
}

/// The tactical knob: how the planner weighs altitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Threat {
    /// Under threat: hug the terrain (prefer the floor, fine levels, a heuristic weight near 1).
    Threatened,
    /// In transit: prefer the cruise height.
    Transit,
}

/// Exposure to known threats: the hook for the tactical layer (CW9 / CW11) to charge for being seen, not only for
/// height. Must be deterministic (the same answer for the same point on every platform).
pub trait Exposure {
    /// Extra cost while at `p` (world metres), per mille of a horizontal metre flown there; 0 when unseen.
    fn cost_per_mille(&self, p: [f64; 3]) -> u32;
}

/// A preferred height over the floor that varies with position (round CW8b: graded by the danger near threat
/// zones). Must be deterministic.
pub trait PreferredHeight {
    /// The preferred height over the floor at world (x, y), metres.
    fn preferred_m(&self, x: f64, y: f64) -> f64;
}

/// A known threat (an AA gun, a launcher, a tank) for [`MaskedThreats`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreatSite {
    /// Its eye point, world metres.
    pub pos: [f64; 3],
    /// Range, metres (no cost beyond it).
    pub range_m: f64,
    /// Cost per metre flown in its sight, per mille.
    pub cost: u32,
}

/// The simple exposure model: a threat sees a point within its range when the straight line between them clears
/// the flight field's solid tops (terrain masking), sampled every field cell.
#[derive(Clone, Debug)]
pub struct MaskedThreats<'f, 'a> {
    /// The field whose tops mask.
    pub field: &'f AirField<'a>,
    /// The threats.
    pub threats: Vec<ThreatSite>,
}

impl MaskedThreats<'_, '_> {
    /// Whether `t` sees `p` (within range, the line of sight over every solid top in between).
    pub fn sees(&self, t: &ThreatSite, p: [f64; 3]) -> bool {
        let d = dist2d(t.pos, p);
        if d > t.range_m || super::dist3(t.pos, p) > t.range_m {
            return false;
        }
        let n = (d / self.field.cell()).ceil() as usize;
        (1..n).all(|k| {
            let u = k as f64 / n as f64;
            let q = [t.pos[0] + (p[0] - t.pos[0]) * u, t.pos[1] + (p[1] - t.pos[1]) * u];
            let z = t.pos[2] + (p[2] - t.pos[2]) * u;
            self.field.top_z(q[0], q[1]).is_none_or(|top| z > top)
        })
    }
}

impl Exposure for MaskedThreats<'_, '_> {
    fn cost_per_mille(&self, p: [f64; 3]) -> u32 {
        self.threats.iter().filter(|t| self.sees(t, p)).map(|t| t.cost).fold(0u32, u32::saturating_add)
    }
}

/// Where to hover to attack a ground target: DICE's attack height over it, never below the flight floor nor above
/// the ceiling.
pub fn attack_point(field: &AirField<'_>, target: [f64; 3], spec: &HeliSpec) -> [f64; 3] {
    let z = (target[2] + spec.attack_height_m).max(field.floor_z(target[0], target[1])).min(field.ceiling());
    [target[0], target[1], z]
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

/// A time-sliced helicopter search (borrows an optional [`Exposure`] for its lifetime).
#[derive(Clone)]
pub struct HeliPlanner<'e> {
    spec: HeliSpec,
    threat: Threat,
    from: [f64; 3],
    to: [f64; 3],
    goal: u32,
    levels: Vec<f64>,
    pref_m: f64,
    band_cost: u64,
    weight: u64,
    exposure: Option<&'e dyn Exposure>,
    preferred: Option<&'e dyn PreferredHeight>,
    /// block -> preferred height (metres), memoised.
    prefs: FnvMap<u32, f64>,
    /// state -> exposure cost (per mille), memoised.
    seen: FnvMap<u32, u32>,
    open: BinaryHeap<Reverse<(u64, u64, u32)>>,
    /// state -> (g, parent, closed)
    g: FnvMap<u32, (u64, u32, bool)>,
    seq: u64,
    expansions: u32,
    result: Option<Result<HeliPlan, AirError>>,
}

impl std::fmt::Debug for HeliPlanner<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("HeliPlanner")
            .field("threat", &self.threat)
            .field("from", &self.from)
            .field("to", &self.to)
            .field("exposure", &self.exposure.is_some())
            .field("expansions", &self.expansions)
            .finish_non_exhaustive()
    }
}

const NO_PARENT: u32 = u32::MAX;

impl<'e> HeliPlanner<'e> {
    /// A search from `from` to `to` (world points; below the floor at either end means a vertical take-off from /
    /// landing onto that point).
    pub fn new(
        layer: &HeliLayer<'_, '_>,
        from: [f64; 3],
        to: [f64; 3],
        threat: Threat,
        spec: HeliSpec,
    ) -> Result<Self, AirError> {
        let levels = spec.levels(threat);
        let s = Self::state_at(layer, &levels, from).ok_or(AirError::OutOfField)?;
        let t = Self::state_at(layer, &levels, to).ok_or(AirError::OutOfField)?;
        let (pref_m, band_cost, weight) = match threat {
            Threat::Threatened => (0.0, spec.threat_band_cost as u64, spec.threat_weight as u64),
            Threat::Transit => (spec.cruise_m, spec.transit_band_cost as u64, spec.weight as u64),
        };
        let mut p = Self {
            spec,
            threat,
            from,
            to,
            goal: t,
            levels,
            pref_m,
            band_cost,
            weight,
            exposure: None,
            preferred: None,
            prefs: FnvMap::default(),
            seen: FnvMap::default(),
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

    /// Charge for exposure to known threats (set before the first [`Self::step`]): every metre flown into a block
    /// at a level costs the exposure there on top of the distance, and string pulling keeps no shortcut more exposed
    /// than the route it replaces.
    pub fn with_exposure(mut self, exposure: &'e dyn Exposure) -> Self {
        self.exposure = Some(exposure);
        self
    }

    /// Prefer a height that varies with position instead of the threat mode's constant one (set before the first
    /// [`Self::step`]); the mode still sets the levels, the band cost and the weight.
    pub fn with_preferred(mut self, preferred: &'e dyn PreferredHeight) -> Self {
        self.preferred = Some(preferred);
        self
    }

    fn state_at(layer: &HeliLayer<'_, '_>, levels: &[f64], p: [f64; 3]) -> Option<u32> {
        let (bx, by) = layer.block_of(p[0], p[1])?;
        if p[2] > layer.field.ceiling() {
            return None;
        }
        let f = layer.block_floor(bx, by);
        let h = (p[2] - f).max(0.0);
        // The nearest level (the lower one on a tie).
        let mut best = 0usize;
        for (i, &l) in levels.iter().enumerate() {
            if (l - h).abs() < (levels[best] - h).abs() {
                best = i;
            }
        }
        while best > 0 && f + levels[best] > layer.field.ceiling() + 1e-6 {
            best -= 1;
        }
        if f + levels[best] > layer.field.ceiling() + 1e-6 {
            return None;
        }
        Some(((by * layer.cw + bx) * levels.len() + best) as u32)
    }

    fn decode(&self, layer: &HeliLayer<'_, '_>, s: u32) -> (usize, usize, usize) {
        let n = self.levels.len();
        let c = s as usize / n;
        (c % layer.cw, c / layer.cw, s as usize % n)
    }

    fn id(&self, layer: &HeliLayer<'_, '_>, x: usize, y: usize, b: usize) -> u32 {
        ((y * layer.cw + x) * self.levels.len() + b) as u32
    }

    fn z(&self, layer: &HeliLayer<'_, '_>, bx: usize, by: usize, level: usize) -> f64 {
        layer.block_floor(bx, by) + self.levels[level]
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
        (plan + vert).floor().max(0.0) as u64 * self.weight / 1000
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

    /// The exposure at a state (its block centre at its level), memoised.
    fn exposure_at(&mut self, layer: &HeliLayer<'_, '_>, s: u32) -> u64 {
        let Some(e) = self.exposure else { return 0 };
        if let Some(&c) = self.seen.get(&s) {
            return c as u64;
        }
        let (bx, by, b) = self.decode(layer, s);
        let (x, y) = layer.block_centre(bx, by);
        let c = e.cost_per_mille([x, y, self.z(layer, bx, by, b)]);
        self.seen.insert(s, c);
        c as u64
    }

    fn expand(&mut self, layer: &HeliLayer<'_, '_>, s: u32, g: u64) {
        let (bx, by, band) = self.decode(layer, s);
        let nl = self.levels.len();
        let z = self.z(layer, bx, by, band);
        let ceiling = layer.field.ceiling() + 1e-6;
        // Up and down in place.
        for b2 in [band.wrapping_sub(1), band + 1] {
            if b2 < nl && self.z(layer, bx, by, b2) <= ceiling {
                let c = self.vcost(self.levels[b2] - self.levels[band]);
                let id = self.id(layer, bx, by, b2);
                self.push(layer, id, g + c, s);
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
            // The lowest level holding the current altitude over the neighbour's floor.
            let hold = self.levels.iter().position(|&l| fn_ + l >= z - 1e-9).unwrap_or(nl);
            let mut cands = [band.wrapping_sub(1), band, band + 1, hold];
            cands.sort_unstable();
            let d = if dx != 0 && dy != 0 { diag_mm } else { block_mm };
            let mut last = usize::MAX;
            for b2 in cands {
                if b2 == last || b2 >= nl {
                    continue;
                }
                last = b2;
                let z2 = fn_ + self.levels[b2];
                if z2 > ceiling || (z + z2) / 2.0 < need - 1e-9 {
                    continue;
                }
                let id = self.id(layer, nx, ny, b2);
                let ex = self.exposure_at(layer, id);
                let pref = self.pref_at(layer, nx, ny);
                let c = d * (self.factor(b2, pref) + ex) / 1000 + self.vcost(z2 - z);
                self.push(layer, id, g + c, s);
            }
        }
    }

    /// The preferred height at a block (the hook's, memoised, or the mode's constant).
    fn pref_at(&mut self, layer: &HeliLayer<'_, '_>, bx: usize, by: usize) -> f64 {
        let Some(p) = self.preferred else { return self.pref_m };
        let key = (by * layer.cw + bx) as u32;
        if let Some(&h) = self.prefs.get(&key) {
            return h;
        }
        let (x, y) = layer.block_centre(bx, by);
        let h = p.preferred_m(x, y);
        self.prefs.insert(key, h);
        h
    }

    fn factor(&self, level: usize, pref_m: f64) -> u64 {
        let dh = (self.levels[level] - pref_m).abs();
        1000 + (self.band_cost as f64 * dh / self.spec.band_m).round() as u64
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
            let cap = if self.threat == Threat::Threatened {
                self.spec.threat_max_expansions
            } else {
                self.spec.max_expansions
            };
            if self.expansions > cap {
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
        let slack = if self.threat == Threat::Threatened { self.spec.fine_band_m } else { self.spec.band_m };
        let waypoints = pull(layer.field, &raw, self.spec.lookahead, slack, self.exposure, self.spec.plan_cell_m);
        let points = smooth(layer.field, &waypoints, &self.spec);
        HeliPlan { raw, waypoints, points, cost, expansions: self.expansions }
    }
}

/// String pulling: keep the start and the goal; from each kept point jump to the farthest later point (at most
/// `look` ahead) the straight segment to which clears the fine floor and stays no higher over it than the search's
/// own points in between (their highest height over the floor plus one level spacing, `slack`), so a shortcut keeps
/// the chosen altitude: a threatened route still follows the terrain instead of bridging valleys. With an exposure
/// the shortcut must also be no more exposed (sampled every `ex_step` metres) than the most exposed point it
/// replaces. The first and last legs (vertical take-off and landing below the floor) are kept as they are.
fn pull(
    f: &AirField<'_>,
    raw: &[[f64; 3]],
    look: usize,
    slack: f64,
    exposure: Option<&dyn Exposure>,
    ex_step: f64,
) -> Vec<[f64; 3]> {
    if raw.len() <= 3 {
        return raw.to_vec();
    }
    let agl: Vec<f64> = raw.iter().map(|p| p[2] - f.floor_z(p[0], p[1])).collect();
    let ex: Vec<u32> = match exposure {
        Some(e) => raw.iter().map(|&p| e.cost_per_mille(p)).collect(),
        None => Vec::new(),
    };
    let last = raw.len() - 2; // the last state point; raw[last + 1] is the goal
    let mut out = vec![raw[0], raw[1]];
    let mut i = 1;
    while i < last {
        let mut j = (i + look).min(last);
        while j > i + 1 {
            let cap = agl[i..=j].iter().copied().fold(f64::NEG_INFINITY, f64::max) + slack;
            let ok = f.segment_clear(raw[i], raw[j])
                && under(f, raw[i], raw[j], cap)
                && exposure.is_none_or(|e| {
                    let worst = ex[i..=j].iter().copied().max().unwrap_or(0);
                    no_more_exposed(e, raw[i], raw[j], worst, ex_step)
                });
            if ok {
                break;
            }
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

/// The segment a-b is nowhere more exposed than `worst` (samples every `step` metres).
fn no_more_exposed(e: &dyn Exposure, a: [f64; 3], b: [f64; 3], worst: u32, step: f64) -> bool {
    let n = ((dist2d(a, b) / step.max(1.0)).ceil() as usize).max(1);
    (1..n).all(|k| e.cost_per_mille(lerp(a, b, k as f64 / n as f64)) <= worst)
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

pub(crate) fn finish_points(pts: Vec<([f64; 3], AirPointKind)>, spec: &HeliSpec) -> Vec<AirPoint> {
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
            // Flying time, climb time, and the yaw change at the tail rotor's authority at cruise speed (DICE's fade).
            let mut dyaw = (yaw - prev.yaw).abs() % TWO_PI;
            if dyaw > PI {
                dyaw = TWO_PI - dyaw;
            }
            let yaw_t = dyaw / spec.yaw_rate_at(spec.speed).max(1e-6);
            t += (dist2d(prev.pos, p) / spec.speed).max((p[2] - prev.pos[2]).abs() / spec.vrate).max(yaw_t);
        }
        out.push(AirPoint { pos: p, yaw, kind, t });
    }
    out
}
