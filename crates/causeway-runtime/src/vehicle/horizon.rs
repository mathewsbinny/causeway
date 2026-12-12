//! The receding-horizon vehicle planner: a CW3 polygon corridor to the goal (HPA* for far goals), then a hybrid A*
//! window over the first `horizon_m` metres of it (the corridor's polygons there plus `rings` rings of neighbours),
//! ending on the goal pose when the goal is inside the horizon, else on a sub-goal on the corridor's straight path
//! with the path's heading. The host follows the window's trajectory and calls [`VehiclePlanner::new`] again from
//! where the vehicle is once [`VehiclePlan::needs_replan`] says so; a long route never runs a big hybrid search.
//! Both stages are time-sliced under one work budget ([`VehiclePlanner::step`]); results are deterministic.

use super::classes::{KindSpec, VehicleSpec};
use super::hybrid::{HybridParams, HybridResult, HybridSearch, Pose, Status, TrajPoint};
use super::occ::{Window, grow};
use super::prims::PrimTable;
use super::speed::profile;
use crate::cost::AreaCosts;
use crate::geom::inside_xy;
use crate::hpa::{PlanOptions, Planner};
use crate::query::poly_rec;
use crate::{AgentClassId, Path, QueryError, VersionStamp, World};

/// Options of a vehicle plan.
#[derive(Clone, Debug, PartialEq)]
pub struct VehiclePlanOptions {
    /// Planning horizon along the corridor, metres (80; docs/explanation/techniques.md 3.6: 60-100 m).
    pub horizon_m: f64,
    /// A goal within the horizon plus this slack is planned to directly, metres (20).
    pub slack_m: f64,
    /// Neighbour rings added around the corridor's polygons (2).
    pub rings: usize,
    /// Replan when less than this much of a window's trajectory is left, metres (25).
    pub replan_m: f64,
    /// The hybrid search's parameters.
    pub hybrid: HybridParams,
    /// Sub-goal tolerances (cells, headings) for horizon windows: looser than the goal's (3 cells, 4 headings: the next
    /// window starts from wherever this one ends, so the heading there hardly matters).
    pub subgoal_tol: (i32, u16),
    /// The corridor search's options (snapping, HPA*).
    pub corridor: PlanOptions,
    /// Containment margin of lattice cells around the window's polygons, metres; `None` (default): the class's
    /// erosion slack (whole erosion cells minus the radius: 0.3 m for light vehicles, 0.5 m for heavy ones), at most
    /// half the lattice pitch.
    pub margin: Option<f64>,
}

impl Default for VehiclePlanOptions {
    fn default() -> Self {
        Self {
            horizon_m: 80.0,
            slack_m: 20.0,
            rings: 2,
            replan_m: 25.0,
            hybrid: HybridParams::default(),
            subgoal_tol: (3, 4),
            corridor: PlanOptions::default(),
            margin: None,
        }
    }
}

impl VehiclePlanOptions {
    /// Options for boats on the water layer (round CW7): a longer horizon (160 m + 40 m slack, replan at 50 m: an 8 m
    /// turning radius at up to 25 m/s needs room), a 24 m corridor band (3 turning radii) and shots within 80 m.
    pub fn boat() -> Self {
        Self {
            horizon_m: 160.0,
            slack_m: 40.0,
            replan_m: 50.0,
            hybrid: HybridParams { corridor_m: 24.0, shot_range: 80.0, ..HybridParams::default() },
            ..Self::default()
        }
    }
}

/// A planned vehicle window.
#[derive(Clone, Debug, PartialEq)]
pub struct VehiclePlan {
    /// The trajectory with speeds and times.
    pub points: Vec<TrajPoint>,
    /// The hybrid search's outcome.
    pub status: Status,
    /// The window ends on the goal (status `Done` on a window holding the goal).
    pub reaches_goal: bool,
    /// The window's target pose (the goal or the horizon's sub-goal).
    pub target: Pose,
    /// Cost, 1/16 m.
    pub cost: u64,
    /// Lattice expansions.
    pub expansions: u32,
    /// The plan ends with an analytic shot.
    pub shot: bool,
    /// The window was planned with the clearance disc alone (body reach 0): the body test found no way to the
    /// target, as at a choke point a disc passes but the body test's stadium (wider than the real body) does not.
    /// rsnvhybrid's rule for the start state ("the vehicle may have squeezed where its body test fails") applied to
    /// the window. The host may drive it slower.
    pub squeezed: bool,
    /// Polygons in the window.
    pub window_polys: usize,
    /// The corridor the window was cut from.
    pub corridor: Path,
    /// Tile revisions of the corridor (replan when [`World::still_valid`] turns false).
    pub stamp: VersionStamp,
}

impl VehiclePlan {
    /// The trajectory's length left after the point nearest `pos` (plan distance), metres.
    pub fn remaining_from(&self, pos: [f64; 3]) -> f64 {
        let p = &self.points;
        if p.len() < 2 {
            return 0.0;
        }
        let mut best = (f64::INFINITY, 0usize);
        for (k, q) in p.iter().enumerate() {
            let d = (q.pos[0] - pos[0]).powi(2) + (q.pos[1] - pos[1]).powi(2);
            if d < best.0 {
                best = (d, k);
            }
        }
        p[best.1..]
            .windows(2)
            .map(|w| ((w[1].pos[0] - w[0].pos[0]).powi(2) + (w[1].pos[1] - w[0].pos[1]).powi(2)).sqrt())
            .sum()
    }

    /// Whether the host should plan the next window from `pos` now: the window does not reach the goal and less
    /// than `replan_m` of it is left.
    pub fn needs_replan(&self, pos: [f64; 3], replan_m: f64) -> bool {
        !self.reaches_goal && self.remaining_from(pos) < replan_m
    }
}

#[derive(Clone, Debug)]
enum Phase {
    Corridor(Box<Planner<AreaCosts>>),
    Hybrid {
        search: Box<HybridSearch>,
        window: Box<Window>,
        path: Box<Path>,
        target: Pose,
        last: bool,
        // For the squeeze retry: the search's corridor polyline and parameters, and the body-test result.
        poly: Vec<(f64, f64)>,
        hp: HybridParams,
        first: Option<Box<HybridResult>>,
    },
    Done,
}

/// A time-sliced vehicle plan request.
#[derive(Clone, Debug)]
pub struct VehiclePlanner {
    ci: usize,
    spec: VehicleSpec,
    opts: VehiclePlanOptions,
    start: Pose,
    v_start: f64,
    goal: Pose,
    costs: AreaCosts,
    phase: Phase,
    /// Work done (corridor polygon expansions, then the hybrid search's work: lattice expansions, heuristic field
    /// cells / 16).
    pub work: u64,
}

fn interp(points: &[[f64; 3]], s_at: f64) -> ([f64; 3], f64) {
    let mut s = 0.0;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        if l > 1e-9 && s + l >= s_at {
            let t = (s_at - s) / l;
            let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
            return (p, super::fmath::atan2(b[1] - a[1], b[0] - a[0]));
        }
        s += l;
    }
    let n = points.len();
    let yaw = if n >= 2 {
        let (a, b) = (points[n - 2], points[n - 1]);
        super::fmath::atan2(b[1] - a[1], b[0] - a[0])
    } else {
        0.0
    };
    (points[n - 1], yaw)
}

impl VehiclePlanner {
    /// Start planning for a vehicle of class `class` (its navmesh layer) and `spec` (lattice and dynamics) at
    /// `start` moving at `v_start` m/s, to `goal`.
    pub fn new(
        w: &World<'_>,
        class: AgentClassId,
        spec: VehicleSpec,
        start: Pose,
        v_start: f64,
        goal: Pose,
        opts: VehiclePlanOptions,
    ) -> Result<Self, QueryError> {
        let ci = w.class_index(class)?;
        let costs = AreaCosts::for_class(&w.meshes[ci].class);
        let f32p = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let planner = Planner::new(w, class, f32p(start.pos), f32p(goal.pos), opts.corridor.clone(), costs)?;
        Ok(Self { ci, spec, opts, start, v_start, goal, costs, phase: Phase::Corridor(Box::new(planner)), work: 0 })
    }

    /// Like [`Self::new`], but on a corridor the caller already has (round CW9: the multimodal planner's leg,
    /// searched over the tiles its route chose, so a danger-aware route choice survives the refinement). The corridor
    /// must be a path of class `class` from (near) `start` to (near) `goal`.
    #[allow(clippy::too_many_arguments)]
    pub fn with_corridor(
        w: &World<'_>,
        class: AgentClassId,
        spec: VehicleSpec,
        start: Pose,
        v_start: f64,
        goal: Pose,
        corridor: Path,
        opts: VehiclePlanOptions,
    ) -> Result<Self, QueryError> {
        let ci = w.class_index(class)?;
        let costs = AreaCosts::for_class(&w.meshes[ci].class);
        let mut p = Self { ci, spec, opts, start, v_start, goal, costs, phase: Phase::Done, work: 0 };
        p.phase = p.open_window(w, corridor);
        Ok(p)
    }

    fn open_window(&self, w: &World<'_>, path: Path) -> Phase {
        let pts: Vec<[f64; 3]> =
            path.points.iter().map(|q| [q.pos[0] as f64, q.pos[1] as f64, q.pos[2] as f64]).collect();
        let total: f64 =
            pts.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt()).sum();
        let last = total <= self.opts.horizon_m + self.opts.slack_m;
        let mut hp = self.opts.hybrid;
        let target = if last {
            let g = path.goal.pos;
            Pose { pos: [g[0] as f64, g[1] as f64, g[2] as f64], yaw: self.goal.yaw }
        } else {
            hp.tol = self.opts.subgoal_tol.0;
            hp.htol = self.opts.subgoal_tol.1;
            let (p, yaw) = interp(&pts, self.opts.horizon_m);
            Pose { pos: p, yaw }
        };
        // The corridor's polygons up to the one holding the target (and two more), grown by the rings.
        let m = &w.meshes[self.ci];
        let mut upto = path.corridor.len();
        for (k, r) in path.corridor.iter().enumerate() {
            if let Some((poly, t, _)) = poly_rec(w, m, r.id) {
                let g = m.poly_geo(&t, &poly);
                if inside_xy(g.verts(), [target.pos[0], target.pos[1], 0.0], 1e-6) {
                    upto = (k + 3).min(path.corridor.len());
                    break;
                }
            }
        }
        let seed: Vec<u32> = path.corridor[..upto].iter().map(|r| r.id).collect();
        let gids = grow(w, self.ci, &seed, self.opts.rings);
        let table = PrimTable::new(self.spec.kind);
        let c = &m.class;
        let slack = || {
            let (r, cs) = (c.radius_mm as f64, c.cell_mm.max(1) as f64);
            ((r / cs).ceil() * cs - r) / 1000.0
        };
        let margin = self.opts.margin.unwrap_or_else(slack).clamp(0.0, table.spec.pitch / 2.0);
        let mut window = Window::new(w, self.ci, &gids, table.spec.pitch, margin, &self.costs);
        // The corridor polyline for the move-end rule: the straight path up to the target (and 10 m on).
        let mut poly: Vec<(f64, f64)> = vec![(self.start.pos[0], self.start.pos[1])];
        let mut s = 0.0;
        for wnd in pts.windows(2) {
            poly.push((wnd[0][0], wnd[0][1]));
            s += ((wnd[1][0] - wnd[0][0]).powi(2) + (wnd[1][1] - wnd[0][1]).powi(2)).sqrt();
            if s > self.opts.horizon_m + 10.0 {
                break;
            }
        }
        if last {
            poly.push((target.pos[0], target.pos[1]));
        } else {
            let (p, _) = interp(&pts, (self.opts.horizon_m + 10.0).min(total));
            poly.push((target.pos[0], target.pos[1]));
            poly.push((p[0], p[1]));
        }
        poly.dedup();
        let search = HybridSearch::new(w, &mut window, table, hp, self.start, target, poly.clone());
        Phase::Hybrid {
            search: Box::new(search),
            window: Box::new(window),
            path: Box::new(path),
            target,
            last,
            poly,
            hp,
            first: None,
        }
    }

    /// Do up to `budget` units of work (corridor polygon expansions, then lattice expansions). `None`: not done.
    pub fn step(&mut self, w: &World<'_>, budget: u64) -> Option<Result<VehiclePlan, QueryError>> {
        let mut budget = budget.max(1);
        loop {
            match &mut self.phase {
                Phase::Corridor(p) => {
                    let before = p.work;
                    let r = p.step(w, budget);
                    let used = p.work - before;
                    self.work += used;
                    budget = budget.saturating_sub(used.max(1));
                    match r {
                        None => return None,
                        Some(Err(e)) => {
                            self.phase = Phase::Done;
                            return Some(Err(e));
                        }
                        Some(Ok(path)) => {
                            self.phase = self.open_window(w, path);
                            if budget == 0 {
                                return None;
                            }
                        }
                    }
                }
                Phase::Hybrid { search, window, path, target, last, poly, hp, first } => {
                    let before = search.work;
                    let done = search.step(w, window, budget).is_some();
                    let used = search.work - before;
                    self.work += used;
                    budget = budget.saturating_sub(used.max(1));
                    if !done {
                        return None;
                    }
                    let mut r = search.result().cloned().expect("finished search");
                    let mut squeezed = false;
                    if r.status != Status::Done && first.is_none() && self.spec.kind.reach > 0.0 {
                        // Retry with the clearance disc alone.
                        let table = PrimTable::new(KindSpec { reach: 0.0, ..self.spec.kind });
                        **search = HybridSearch::new(w, window, table, *hp, self.start, *target, poly.clone());
                        *first = Some(Box::new(r));
                        if budget == 0 {
                            return None;
                        }
                        continue;
                    }
                    if let Some(f) = first.take() {
                        // The squeezed search wins when it reaches the target, or ends nearer it.
                        let near = |x: &HybridResult| {
                            x.points.last().map_or(f64::INFINITY, |q| {
                                (q.pos[0] - target.pos[0]).powi(2) + (q.pos[1] - target.pos[1]).powi(2)
                            })
                        };
                        let better = (r.status == Status::Done && f.status != Status::Done)
                            || (r.status == f.status && near(&r) < near(&f));
                        if better {
                            squeezed = true;
                        } else {
                            r = *f;
                        }
                    }
                    let (target, last, wp) = (*target, *last, window.poly_count());
                    let path = (**path).clone();
                    self.phase = Phase::Done;
                    if r.status == Status::None {
                        return Some(Err(QueryError::OffMesh));
                    }
                    let mut points = r.points;
                    let reaches = last && r.status == Status::Done;
                    profile(&mut points, &self.spec, self.v_start, reaches);
                    let stamp = path.stamp.clone();
                    return Some(Ok(VehiclePlan {
                        points,
                        status: r.status,
                        reaches_goal: reaches,
                        target,
                        cost: r.cost,
                        expansions: r.expansions,
                        shot: r.shot,
                        squeezed,
                        window_polys: wp,
                        corridor: path,
                        stamp,
                    }));
                }
                Phase::Done => return Some(Err(QueryError::NoPath)),
            }
        }
    }

    /// Plan to completion.
    pub fn run(&mut self, w: &World<'_>) -> Result<VehiclePlan, QueryError> {
        loop {
            if let Some(r) = self.step(w, u64::MAX) {
                return r;
            }
        }
    }
}
