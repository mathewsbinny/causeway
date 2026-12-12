//! The lattice hybrid A* (rsnvhybrid `plan`, ported), with analytic shots and time slicing.
//!
//! State: a lattice cell (I, J), one of H headings and the direction of the last move. Moves are the kind's
//! primitives ([`super::prims`]); a move is allowed when every cell it sweeps (out of the start state only the
//! centre line: the vehicle may have squeezed where its body test fails and must be able to drive out) has ground in
//! the window within DY of the move's start, and its end lies within `corridor_m` of the corridor polyline.
//! f = g + floor(16 x pitch x |dI, dJ| x weight / 256); the open list is ordered by (f, push sequence); closed states
//! are never reopened; a state is the goal when its cell lies within `tol` cells of the goal cell and its heading
//! within `htol` headings. At the expansion cap the plan ends at the closed state nearest the goal (least heuristic,
//! then the earliest). Costs are integers in 1/16 m.
//!
//! Added to rsnvhybrid (docs/explanation/techniques.md 3.6): every `shot_every` expansions within `shot_range` of the
//! goal, an analytic curve to the exact goal pose (Reeds-Shepp, Dubins for kinds that may not reverse, the pivot curve
//! for kinds that turn on the spot) is tried; it is accepted when every sample (each quarter cell, plus the body's
//! reach ahead and behind) has ground within DY of the previous sample, and the plan then ends exactly on the goal
//! pose.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use super::classes::DriveKind;
use super::curves::{Curve, Seg, dubins, pivot_curve, reeds_shepp, sample};
use super::fmath::{HALF_PI, TWO_PI, sin_cos, wrap_pi};
use super::occ::Window;
use super::prims::PrimTable;
use crate::World;

/// Search parameters (rsnvhybrid `DEFAULTS`, plus the analytic shots).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HybridParams {
    /// Expansion cap (6000).
    pub max_expansions: u32,
    /// A move's end must lie within this of the corridor polyline, metres (10).
    pub corridor_m: f64,
    /// Goal tolerance, cells (2).
    pub tol: i32,
    /// Goal heading tolerance, headings (1).
    pub htol: u16,
    /// Heuristic weight, x / 256 (320).
    pub weight: u32,
    /// The start's ground within this of the vehicle's height, metres (1.5).
    pub start_dy: f64,
    /// A swept cell's ground within this of the move's start, metres (rsnvhybrid's DY, 1.2).
    pub dy: f64,
    /// Try an analytic shot every this many expansions (0: never). Default 8.
    pub shot_every: u32,
    /// Try shots only within this plan distance of the goal, metres. Default 40.
    pub shot_range: f64,
}

impl Default for HybridParams {
    fn default() -> Self {
        Self {
            max_expansions: 6000,
            corridor_m: 10.0,
            tol: 2,
            htol: 1,
            weight: 320,
            start_dy: 1.5,
            dy: 1.2,
            shot_every: 8,
            shot_range: 40.0,
        }
    }
}

/// A vehicle pose: position (Z up) and yaw, radians counter-clockwise from +X.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Position, metres.
    pub pos: [f64; 3],
    /// Yaw.
    pub yaw: f64,
}

/// How a trajectory point was reached.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// The start.
    Start,
    /// A lattice primitive (straight or arc).
    Lattice,
    /// A pivot turn on the spot.
    Pivot,
    /// A sample of the analytic shot.
    Shot,
}

/// A point of a vehicle trajectory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrajPoint {
    /// Position on the ground, metres.
    pub pos: [f64; 3],
    /// Yaw, radians counter-clockwise from +X.
    pub yaw: f64,
    /// +1 driving forward, -1 reversing (into this point).
    pub dir: i8,
    /// Signed path curvature into this point, 1/m (left positive; infinite for pivots).
    pub curvature: f64,
    /// How it was reached.
    pub motion: Motion,
    /// Speed limit at this point, m/s (filled by the speed profile; 0 before).
    pub speed: f64,
    /// Time from the trajectory's start, seconds (filled by the speed profile).
    pub t: f64,
}

/// The outcome of a search.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// The goal (within tolerance, or exactly by a shot) was reached.
    Done,
    /// The cap or the open list ran out: the plan ends at the closed state nearest the goal.
    Partial,
    /// No start cell on the window.
    None,
}

/// A search's result.
#[derive(Clone, Debug, PartialEq)]
pub struct HybridResult {
    /// Outcome.
    pub status: Status,
    /// Cost, 1/16 m.
    pub cost: u64,
    /// The trajectory (lattice poses, then the shot's samples).
    pub points: Vec<TrajPoint>,
    /// Expansions.
    pub expansions: u32,
    /// Whether the plan ends with an analytic shot.
    pub shot: bool,
}

/// rsnvhybrid's SNAP: start cells tried in turn, the vehicle's own, then those within 2 cells, nearest first (then
/// by dj, di).
fn snap_order() -> Vec<(i32, i32)> {
    let mut v: Vec<(i32, i32)> =
        (-2..=2).flat_map(|dj| (-2..=2).map(move |di| (di, dj))).filter(|(di, dj)| di * di + dj * dj <= 4).collect();
    v.sort_by_key(|&(di, dj)| (di * di + dj * dj, dj, di));
    v
}

/// The lattice heading of a yaw (counter-clockwise from +X): rsnav's `heading_of` on its clockwise-from-+Y angle.
pub fn heading_of(yaw: f64, h: u16) -> u16 {
    let a = HALF_PI - yaw;
    ((a / TWO_PI * h as f64 + 0.5).floor() as i64).rem_euclid(h as i64) as u16
}

/// The yaw (counter-clockwise from +X) of a lattice heading.
pub fn yaw_of(heading: u16, h: u16) -> f64 {
    wrap_pi(HALF_PI - TWO_PI * heading as f64 / h as f64)
}

fn corridor_d2(x: f64, y: f64, c: &[(f64, f64)]) -> f64 {
    if c.len() == 1 {
        return (x - c[0].0).powi(2) + (y - c[0].1).powi(2);
    }
    let mut best = f64::INFINITY;
    for k in 0..c.len().saturating_sub(1) {
        let (ax, ay) = c[k];
        let (bx, by) = c[k + 1];
        let (vx, vy) = (bx - ax, by - ay);
        let l2 = vx * vx + vy * vy;
        let t = if l2 <= 0.0 { 0.0 } else { (((x - ax) * vx + (y - ay) * vy) / l2).clamp(0.0, 1.0) };
        let (qx, qy) = (x - (ax + t * vx), y - (ay + t * vy));
        best = best.min(qx * qx + qy * qy);
    }
    best
}

/// A resumable hybrid A* over a [`Window`].
#[derive(Clone, Debug)]
pub struct HybridSearch {
    table: PrimTable,
    params: HybridParams,
    corridor: Vec<(f64, f64)>,
    goal: Pose,
    goal_cell: (i32, i32, u16),
    // States, one vector per field.
    si: Vec<i32>,
    sj: Vec<i32>,
    sh: Vec<u16>,
    sd: Vec<i8>,
    sy: Vec<f64>,
    sg: Vec<u64>,
    parent: Vec<u32>,
    via: Vec<u8>,
    closed: Vec<bool>,
    hv: Vec<u64>,
    index: HashMap<(i32, i32, u16, i8), u32>,
    open: BinaryHeap<Reverse<(u64, u64, u32)>>,
    seq: u64,
    nearest: Option<(u64, u32)>,
    start_cell: Option<(i32, i32, u16, f64)>,
    field: Field,
    /// Expansions so far.
    pub expansions: u32,
    /// Work so far: expansions (a shot is part of its expansion's unit), plus one per 16 heuristic-field cells.
    pub work: u64,
    /// Analytic shots tried.
    pub shots_tried: u32,
    result: Option<HybridResult>,
}

const NONE: u32 = u32::MAX;

impl HybridSearch {
    /// Prepare a search from `start` to `goal` in `window` (whose polygons must be the class's), along the corridor
    /// polyline `corridor` (plan points; at least one). Snaps the start cell as rsnvhybrid.
    pub fn new(
        w: &World<'_>,
        window: &mut Window,
        table: PrimTable,
        params: HybridParams,
        start: Pose,
        goal: Pose,
        corridor: Vec<(f64, f64)>,
    ) -> Self {
        let pitch = table.spec.pitch;
        let hn = table.spec.headings;
        let gc = ((goal.pos[0] / pitch).round() as i32, (goal.pos[1] / pitch).round() as i32, heading_of(goal.yaw, hn));
        let mut s = Self {
            table,
            params,
            corridor: if corridor.is_empty() { vec![(goal.pos[0], goal.pos[1])] } else { corridor },
            goal,
            goal_cell: gc,
            si: Vec::new(),
            sj: Vec::new(),
            sh: Vec::new(),
            sd: Vec::new(),
            sy: Vec::new(),
            sg: Vec::new(),
            parent: Vec::new(),
            via: Vec::new(),
            closed: Vec::new(),
            hv: Vec::new(),
            index: HashMap::new(),
            open: BinaryHeap::new(),
            seq: 0,
            nearest: None,
            start_cell: None,
            field: Field::default(),
            expansions: 0,
            work: 0,
            shots_tried: 0,
            result: None,
        };
        let (i0, j0) = ((start.pos[0] / pitch).round() as i32, (start.pos[1] / pitch).round() as i32);
        let h0 = heading_of(start.yaw, hn);
        for (di, dj) in snap_order() {
            if let Some(y0) = window.ground(w, i0 + di, j0 + dj, start.pos[2], params.start_dy) {
                s.start_cell = Some((i0 + di, j0 + dj, h0, y0));
                s.field = Field::new(&s.corridor, params.corridor_m, pitch, (gc.0, gc.1), (i0 + di, j0 + dj));
                return s;
            }
        }
        s.result = Some(HybridResult { status: Status::None, cost: 0, points: Vec::new(), expansions: 0, shot: false });
        s
    }

    fn heuristic(&self, i: i32, j: i32) -> u64 {
        let (di, dj) = ((i - self.goal_cell.0) as f64, (j - self.goal_cell.1) as f64);
        let v = 16.0 * self.table.spec.pitch * (di * di + dj * dj).sqrt();
        let euclid = (v * self.params.weight as f64 / 256.0).floor() as u64;
        match self.field.dist(i, j) {
            FieldDist::Outside => euclid,
            FieldDist::Unreached => UNREACHED,
            FieldDist::Tenths(d) => {
                let v = 16.0 * self.table.spec.pitch * d as f64 / 10.0;
                euclid.max((v * self.params.weight as f64 / 256.0).floor() as u64)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_state(&mut self, i: i32, j: i32, h: u16, d: i8, y: f64, g: u64, parent: u32, via: u8) -> u32 {
        let k = self.si.len() as u32;
        let hv = self.heuristic(i, j);
        self.si.push(i);
        self.sj.push(j);
        self.sh.push(h);
        self.sd.push(d);
        self.sy.push(y);
        self.sg.push(g);
        self.parent.push(parent);
        self.via.push(via);
        self.closed.push(false);
        self.hv.push(hv);
        self.index.insert((i, j, h, d), k);
        k
    }

    fn pose_of(&self, k: u32) -> Pose {
        let p = self.table.spec.pitch;
        let k = k as usize;
        Pose {
            pos: [self.si[k] as f64 * p, self.sj[k] as f64 * p, self.sy[k]],
            yaw: yaw_of(self.sh[k], self.table.spec.headings),
        }
    }

    fn lattice_points(&self, end: u32) -> Vec<TrajPoint> {
        let mut chain = Vec::new();
        let mut at = end;
        while at != NONE {
            chain.push(at);
            at = self.parent[at as usize];
        }
        chain.reverse();
        chain
            .iter()
            .map(|&k| {
                let p = self.pose_of(k);
                let v = self.via[k as usize];
                let (motion, curvature, dir) = if v == u8::MAX {
                    (Motion::Start, 0.0, 1)
                } else {
                    let parent_h = self.sh[self.parent[k as usize] as usize] as usize;
                    let prim = &self.table.per_heading[parent_h][v as usize];
                    if prim.pivot {
                        (Motion::Pivot, f64::INFINITY, 1)
                    } else {
                        let r = self.table.spec.radius;
                        // rsnav's turn +1 is clockwise (right) going forward: negative curvature.
                        let c = if prim.turn == 0 || r == 0.0 { 0.0 } else { -(prim.turn as f64) / r };
                        (Motion::Lattice, c, prim.dir)
                    }
                };
                TrajPoint { pos: p.pos, yaw: p.yaw, dir, curvature, motion, speed: 0.0, t: 0.0 }
            })
            .collect()
    }

    /// The finished result, if the search is over.
    pub fn result(&self) -> Option<&HybridResult> {
        self.result.as_ref()
    }

    fn shot(&self, w: &World<'_>, window: &Window, k: u32) -> Option<(u64, Vec<TrajPoint>)> {
        let spec = self.table.spec;
        let from = self.pose_of(k);
        let a = (from.pos[0], from.pos[1], from.yaw);
        let b = (self.goal.pos[0], self.goal.pos[1], self.goal.yaw);
        let curve: Curve = if spec.radius <= 0.0 {
            pivot_curve(a, b, spec.may_reverse, spec.reverse as f64 / 256.0)
        } else if spec.may_reverse {
            reeds_shepp(a, b, spec.radius)?
        } else {
            dubins(a, b, spec.radius)?
        };
        // Cost, 1/16 m: as the primitives.
        let mut cost = 0u64;
        let mut last_dir = self.sd[k as usize];
        for s in &curve.segs {
            let c = match *s {
                Seg::Pivot(v) => {
                    let steps = v.abs() / (TWO_PI / spec.headings as f64);
                    (steps * spec.pivot as f64).round() as u64
                }
                _ => {
                    let l = (s.len() * curve.radius * 16.0).round() as u64;
                    if s.dir() < 0 { (l * spec.reverse as u64) >> 8 } else { l }
                }
            };
            let d = if matches!(s, Seg::Pivot(_)) { 1 } else { s.dir() };
            if d != last_dir && !matches!(s, Seg::Pivot(_)) {
                cost += spec.switch as u64;
                last_dir = d;
            }
            cost += c;
        }
        let pts = sample(a, &curve, spec.pitch / 4.0);
        let centre_only = k == 0;
        let mut z = from.pos[2];
        let mut out = Vec::with_capacity(pts.len());
        for q in &pts {
            let g = window.ground_at(w, q.x, q.y, z, self.params.dy)?;
            if !centre_only && spec.reach > 0.0 {
                let (s, c) = sin_cos(q.yaw);
                for off in [spec.reach, -spec.reach] {
                    window.ground_at(w, q.x + off * c, q.y + off * s, g, self.params.dy)?;
                }
            }
            z = g;
            let motion = if q.curvature.is_infinite() { Motion::Pivot } else { Motion::Shot };
            out.push(TrajPoint {
                pos: [q.x, q.y, g],
                yaw: q.yaw,
                dir: q.dir,
                curvature: q.curvature,
                motion,
                speed: 0.0,
                t: 0.0,
            });
        }
        Some((cost, out))
    }

    /// Run up to `budget` expansions. Returns the result once the search is over (then [`Self::result`] keeps it).
    pub fn step(&mut self, w: &World<'_>, window: &mut Window, budget: u64) -> Option<&HybridResult> {
        if self.result.is_some() {
            return self.result.as_ref();
        }
        let mut budget = budget.max(1);
        if !self.field.done {
            let pops = self.field.run(w, window, self.params.dy, budget.saturating_mul(16));
            let units = pops.div_ceil(16).max(1);
            self.work += units;
            budget = budget.saturating_sub(units);
            if !self.field.done || budget == 0 {
                if self.field.done {
                    self.seed_start();
                }
                return None;
            }
            self.seed_start();
        }
        let p = self.params;
        let (pitch, hn) = (self.table.spec.pitch, self.table.spec.headings as i32);
        let corridor_max2 = p.corridor_m * p.corridor_m;
        while let Some(Reverse((_f, _seq, k))) = self.open.pop() {
            let ku = k as usize;
            if self.closed[ku] {
                continue;
            }
            self.closed[ku] = true;
            let (i, j, h) = (self.si[ku], self.sj[ku], self.sh[ku]);
            let dh = (h as i32 - self.goal_cell.2 as i32).rem_euclid(hn);
            let dh = dh.min(hn - dh);
            let near = (i - self.goal_cell.0).pow(2) + (j - self.goal_cell.1).pow(2) <= p.tol * p.tol;
            if near && dh <= p.htol as i32 {
                let points = self.lattice_points(k);
                self.result = Some(HybridResult {
                    status: Status::Done,
                    cost: self.sg[ku],
                    points,
                    expansions: self.expansions,
                    shot: false,
                });
                return self.result.as_ref();
            }
            if self.expansions >= p.max_expansions {
                break;
            }
            // Analytic shot to the exact goal pose.
            if p.shot_every > 0 && self.expansions.is_multiple_of(p.shot_every) {
                let d2 = (i as f64 * pitch - self.goal.pos[0]).powi(2) + (j as f64 * pitch - self.goal.pos[1]).powi(2);
                if d2 <= p.shot_range * p.shot_range {
                    self.shots_tried += 1;
                    if let Some((c, tail)) = self.shot(w, window, k) {
                        let mut points = self.lattice_points(k);
                        points.extend(tail);
                        self.result = Some(HybridResult {
                            status: Status::Done,
                            cost: self.sg[ku] + c,
                            points,
                            expansions: self.expansions,
                            shot: true,
                        });
                        return self.result.as_ref();
                    }
                }
            }
            self.expansions += 1;
            self.work += 1;
            if self.nearest.is_none_or(|n| (self.hv[ku], k) < n) {
                self.nearest = Some((self.hv[ku], k));
            }
            let y = self.sy[ku];
            let n_prims = self.table.per_heading[h as usize].len();
            for pi in 0..n_prims {
                let prim = &self.table.per_heading[h as usize][pi];
                let (i2, j2) = (i + prim.di, j + prim.dj);
                if corridor_d2(i2 as f64 * pitch, j2 as f64 * pitch, &self.corridor) > corridor_max2 {
                    continue;
                }
                let cells = if k == 0 { &prim.cells[..prim.n_centre] } else { &prim.cells[..] };
                let mut clear = true;
                for &(ci, cj) in cells {
                    if window.ground(w, i + ci, j + cj, y, p.dy).is_none() {
                        clear = false;
                        break;
                    }
                }
                if !clear {
                    continue;
                }
                let y2 = window.ground(w, i2, j2, y, p.dy).unwrap_or(y);
                let switch = if prim.dir != self.sd[ku] { self.table.spec.switch as u64 } else { 0 };
                let g2 = self.sg[ku] + prim.cost as u64 + switch;
                let key = (i2, j2, prim.h_end, prim.dir);
                let (h_end, dir) = (prim.h_end, prim.dir);
                let known = self.index.get(&key).copied();
                if let Some(kn) = known
                    && (self.closed[kn as usize] || g2 >= self.sg[kn as usize])
                {
                    continue;
                }
                if self.hv_of_new(known, i2, j2) >= UNREACHED {
                    continue;
                }
                let kn = match known {
                    None => self.push_state(i2, j2, h_end, dir, y2, g2, k, pi as u8),
                    Some(kn) => {
                        let u = kn as usize;
                        self.sg[u] = g2;
                        self.parent[u] = k;
                        self.via[u] = pi as u8;
                        self.sy[u] = y2;
                        kn
                    }
                };
                self.open.push(Reverse((g2 + self.hv[kn as usize], self.seq, kn)));
                self.seq += 1;
            }
            budget -= 1;
            if budget == 0 {
                return None;
            }
        }
        let r = match self.nearest {
            None => HybridResult {
                status: Status::None,
                cost: 0,
                points: Vec::new(),
                expansions: self.expansions,
                shot: false,
            },
            Some((_, k)) => HybridResult {
                status: Status::Partial,
                cost: self.sg[k as usize],
                points: self.lattice_points(k),
                expansions: self.expansions,
                shot: false,
            },
        };
        self.result = Some(r);
        self.result.as_ref()
    }

    fn hv_of_new(&self, known: Option<u32>, i: i32, j: i32) -> u64 {
        match known {
            Some(k) => self.hv[k as usize],
            None => self.heuristic(i, j),
        }
    }

    fn seed_start(&mut self) {
        if !self.si.is_empty() {
            return;
        }
        if let Some((i, j, h, y)) = self.start_cell {
            // The field cannot see the start (the goal lies in a pocket the lattice reaches only through a strip
            // narrower than its cells, or beyond the band): fall back to the plain heuristic, so the search still
            // ends as near the goal as it can get.
            if matches!(self.field.dist(i, j), FieldDist::Unreached) {
                self.field.dist.clear();
            }
            self.push_state(i, j, h, 1, y, 0, NONE, u8::MAX);
            self.open.push(Reverse((self.hv[0], 0, 0)));
            self.seq = 1;
        }
    }

    /// The kind of the search's table.
    pub fn kind(&self) -> DriveKind {
        self.table.spec.kind
    }
}

/// A heuristic value meaning "the goal cannot be reached from here in the window".
const UNREACHED: u64 = u64::MAX / 4;

enum FieldDist {
    /// Not in the field's box: no information.
    Outside,
    /// In the box but cut off from the goal.
    Unreached,
    /// Grid distance to the goal, tenths of a cell.
    Tenths(u32),
}

/// Dolgov's "holonomic with obstacles" heuristic: an 8-connected grid Dijkstra over the lattice cells with ground in
/// the window (any layer; no corner cutting), from the goal cell, restricted to the band the search may use (within
/// the corridor distance of the corridor polyline). Resumable, so a search stays time-sliced.
#[derive(Clone, Debug, Default)]
struct Field {
    lo: (i32, i32),
    w: i32,
    h: i32,
    band: Vec<bool>,
    dist: Vec<u32>,
    open: BinaryHeap<Reverse<(u32, u32)>>,
    done: bool,
}

impl Field {
    fn new(corridor: &[(f64, f64)], band_m: f64, pitch: f64, goal: (i32, i32), start: (i32, i32)) -> Self {
        let m = band_m + pitch;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &(x, y) in corridor {
            x0 = x0.min(x - m);
            y0 = y0.min(y - m);
            x1 = x1.max(x + m);
            y1 = y1.max(y + m);
        }
        let lo_i = ((x0 / pitch).floor() as i32).min(goal.0 - 2).min(start.0 - 2);
        let lo_j = ((y0 / pitch).floor() as i32).min(goal.1 - 2).min(start.1 - 2);
        let hi_i = ((x1 / pitch).ceil() as i32).max(goal.0 + 2).max(start.0 + 2);
        let hi_j = ((y1 / pitch).ceil() as i32).max(goal.1 + 2).max(start.1 + 2);
        let (w, h) = (hi_i - lo_i + 1, hi_j - lo_j + 1);
        let n = (w as usize) * (h as usize);
        let mut band = vec![false; n];
        let m2 = m * m;
        for j in 0..h {
            for i in 0..w {
                let (x, y) = ((lo_i + i) as f64 * pitch, (lo_j + j) as f64 * pitch);
                band[(j * w + i) as usize] = corridor_d2(x, y, corridor) <= m2;
            }
        }
        let mut f =
            Self { lo: (lo_i, lo_j), w, h, band, dist: vec![u32::MAX; n], open: BinaryHeap::new(), done: false };
        if let Some(k) = f.idx(goal.0, goal.1) {
            f.band[k] = true;
            f.dist[k] = 0;
            f.open.push(Reverse((0, k as u32)));
        }
        f
    }

    fn idx(&self, i: i32, j: i32) -> Option<usize> {
        let (a, b) = (i - self.lo.0, j - self.lo.1);
        (a >= 0 && b >= 0 && a < self.w && b < self.h).then(|| (b * self.w + a) as usize)
    }

    fn dist(&self, i: i32, j: i32) -> FieldDist {
        if self.dist.is_empty() {
            return FieldDist::Outside;
        }
        match self.idx(i, j) {
            None => FieldDist::Outside,
            Some(k) if !self.band[k] => FieldDist::Outside,
            Some(k) if self.dist[k] == u32::MAX => FieldDist::Unreached,
            Some(k) => FieldDist::Tenths(self.dist[k]),
        }
    }

    /// Run up to `pops` cell expansions; returns how many were done.
    fn run(&mut self, w: &World<'_>, window: &mut Window, dy: f64, pops: u64) -> u64 {
        let mut n = 0u64;
        if self.dist.is_empty() {
            self.done = true;
            return 0;
        }
        while n < pops {
            let Some(Reverse((d, k))) = self.open.pop() else {
                self.done = true;
                return n;
            };
            n += 1;
            let k = k as usize;
            if d > self.dist[k] {
                continue;
            }
            let (i, j) = (self.lo.0 + (k as i32 % self.w), self.lo.1 + (k as i32 / self.w));
            let z = window.any_ground(w, i, j);
            let mut open_dir = [false; 4];
            for (q, (di, dj)) in [(1, 0), (0, 1), (-1, 0), (0, -1)].into_iter().enumerate() {
                open_dir[q] = self.relax(w, window, dy, z, i + di, j + dj, d + 10);
            }
            for (q, (di, dj)) in [(1, 1), (-1, 1), (-1, -1), (1, -1)].into_iter().enumerate() {
                if open_dir[q] && open_dir[(q + 1) % 4] {
                    self.relax(w, window, dy, z, i + di, j + dj, d + 14);
                }
            }
        }
        n
    }

    /// Whether cell (i, j) is passable from a cell at heights `z` (none: the goal cell without ground); relaxes it.
    #[allow(clippy::too_many_arguments)]
    fn relax(
        &mut self,
        w: &World<'_>,
        window: &mut Window,
        dy: f64,
        z: Option<(f64, f64)>,
        i: i32,
        j: i32,
        d: u32,
    ) -> bool {
        let Some(k) = self.idx(i, j) else { return false };
        if !self.band[k] {
            return false;
        }
        let Some((lo, hi)) = window.any_ground(w, i, j) else { return false };
        if let Some((zl, zh)) = z
            && (lo > zh + dy || hi < zl - dy)
        {
            return false;
        }
        if d < self.dist[k] {
            self.dist[k] = d;
            self.open.push(Reverse((d, k as u32)));
        }
        true
    }
}
