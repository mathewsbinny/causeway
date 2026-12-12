//! Fixed-wing planning (docs/explanation/techniques.md 3.7.1): a coarse route graph on the cruise surface, then
//! Dubins-airplane curves between its waypoints checked against the flight floor; take-off and landing on the
//! baked lanes, air entries, attack runs and loiter patterns.
//!
//! - **Cruise surface** (the user's BF1943 `airnav1943` [B]): over blocks of about 64 m, the highest floor of the
//!   block plus the cruise height (60 m), raised so that it climbs at most 0.12 m per metre between neighbouring
//!   blocks (an exact max-propagation over the 8-neighbour metric), never above the ceiling.
//! - **Route:** A* over block centres at cruise height, moves to the 8 neighbours and the 8 knight moves, a move
//!   kept when its straight segment clears the floor; cost = 3-D length in millimetres.
//! - **Trajectory:** the route is string-pulled (straight segments that clear the floor), headings at the inner
//!   waypoints point from the previous to the next waypoint, and consecutive poses are joined by Dubins-airplane
//!   curves ([`super::dubins3`]) with the class's turning radius and climb limit. A curve whose samples dip under
//!   the floor is lifted (its end raised by the deficit plus a margin, up to 4 times); if it still does not clear,
//!   the route waypoint halfway between its ends is put back and both halves are tried again. Whatever still fails
//!   is counted in [`PlanePath::violations`].

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use causeway_format::AgentClass;
use causeway_format::air::AirLane;

use super::dubins3::{Pose3, dubins_airplane};
use super::field::AirField;
use super::{AirError, AirPoint, AirPointKind, FnvMap, dist2d, dist3};
use crate::vehicle::fmath::{PI, TWO_PI, atan2, sin_cos};

/// Fixed-wing parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneSpec {
    /// Minimum turning radius, metres (the class's `turn_radius_mm`; BF1943 airnav1943's 150 m [E]).
    pub turn_radius: f64,
    /// Climb / descent limit of the curves, radians (0.2, about 11.5 deg [E]).
    pub gamma_max: f64,
    /// Speed, m/s (the class's `speed_mmps`; BF1943's 130 km/h gear, 36 m/s [B]).
    pub speed: f64,
    /// Route block size, metres (64 [B: 4 x 16 m cells]).
    pub block_m: f64,
    /// Cruise height over the floor, metres (60 [B]).
    pub cruise_agl: f64,
    /// The cruise surface's steepest climb, metres per metre (0.12 [B]).
    pub surface_climb: f64,
    /// Trajectory sample spacing, metres (10).
    pub sample_m: f64,
    /// Lift margin over the floor when a curve is raised, metres (5).
    pub lift_margin: f64,
    /// Route search expansion cap (50,000).
    pub max_expansions: u32,
}

impl PlaneSpec {
    /// The parameters of an aeroplane class (radius and speed from the class when set).
    pub fn for_class(c: &AgentClass) -> Self {
        let mut s = Self::default();
        if c.turn_radius_mm > 0 {
            s.turn_radius = c.turn_radius_mm as f64 / 1000.0;
        }
        if c.speed_mmps > 0 {
            s.speed = c.speed_mmps as f64 / 1000.0;
        }
        s
    }
}

impl Default for PlaneSpec {
    fn default() -> Self {
        Self {
            turn_radius: 150.0,
            gamma_max: 0.2,
            speed: 130.0 / 3.6,
            block_m: 64.0,
            cruise_agl: 60.0,
            surface_climb: 0.12,
            sample_m: 10.0,
            lift_margin: 5.0,
            max_expansions: 50_000,
        }
    }
}

/// The route grid of one aeroplane class: blocks and their cruise heights.
#[derive(Clone, Debug)]
pub struct PlaneLayer<'f, 'a> {
    /// The field.
    pub field: &'f AirField<'a>,
    /// The parameters.
    pub spec: PlaneSpec,
    /// Field cells per block side.
    pub k: usize,
    /// Blocks across.
    pub cw: usize,
    /// Blocks down.
    pub ch: usize,
    /// Cruise height per block, world millimetres.
    pub cruise: Vec<i64>,
}

const KNIGHT: [(i64, i64); 16] = [
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
    (2, 1),
    (1, 2),
    (-1, 2),
    (-2, 1),
    (-2, -1),
    (-1, -2),
    (1, -2),
    (2, -1),
];

impl<'f, 'a> PlaneLayer<'f, 'a> {
    /// Build the cruise surface.
    pub fn new(field: &'f AirField<'a>, spec: PlaneSpec) -> Self {
        let k = ((spec.block_m / field.cell()).round() as usize).max(1);
        let (w, h) = (field.width(), field.height());
        let (cw, ch) = (w.div_ceil(k), h.div_ceil(k));
        let mut cf = vec![0u16; cw * ch];
        for gy in 0..h {
            for gx in 0..w {
                let c = &mut cf[(gy / k) * cw + gx / k];
                *c = (*c).max(field.floor_h(gx, gy));
            }
        }
        let agl = (spec.cruise_agl * 1000.0).round() as i64;
        let mut v: Vec<i64> = cf.iter().map(|&f| (field.z_of(f) * 1000.0).round() as i64 + agl).collect();
        // Max-propagation: v[j] >= v[i] - climb x d(i, j) over 8-neighbour steps.
        let block_mm = (k as f64 * field.cell() * 1000.0).round() as i64;
        let climb = (spec.surface_climb * 1000.0).round() as i64;
        let fall =
            [block_mm * climb / 1000, (block_mm as f64 * std::f64::consts::SQRT_2).round() as i64 * climb / 1000];
        let mut heap: BinaryHeap<(i64, Reverse<usize>)> = v.iter().enumerate().map(|(i, &x)| (x, Reverse(i))).collect();
        while let Some((x, Reverse(i))) = heap.pop() {
            if x != v[i] {
                continue;
            }
            let (bx, by) = ((i % cw) as i64, (i / cw) as i64);
            for &(dx, dy) in &KNIGHT[..8] {
                let (nx, ny) = (bx + dx, by + dy);
                if nx < 0 || ny < 0 || nx >= cw as i64 || ny >= ch as i64 {
                    continue;
                }
                let j = ny as usize * cw + nx as usize;
                let cand = x - fall[usize::from(dx != 0 && dy != 0)];
                if cand > v[j] {
                    v[j] = cand;
                    heap.push((cand, Reverse(j)));
                }
            }
        }
        let ceiling = field.rec.ceiling_mm as i64;
        for x in &mut v {
            *x = (*x).min(ceiling);
        }
        Self { field, spec, k, cw, ch, cruise: v }
    }

    /// The block holding world (x, y).
    pub fn block_of(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        self.field.cell_of(x, y).map(|(gx, gy)| (gx / self.k, gy / self.k))
    }

    /// The cruise point of a block: its centre at cruise height.
    pub fn cruise_point(&self, bx: usize, by: usize) -> [f64; 3] {
        let (x0, y0) = self.field.corner();
        let c = self.field.cell();
        let span = |b: usize, n: usize| (n - b * self.k).min(self.k) as f64;
        [
            x0 + (bx * self.k) as f64 * c + span(bx, self.field.width()) * c / 2.0,
            y0 + (by * self.k) as f64 * c + span(by, self.field.height()) * c / 2.0,
            self.cruise[by * self.cw + bx] as f64 / 1000.0,
        ]
    }

    /// The cruise height at world (x, y) (its block's).
    pub fn cruise_z(&self, x: f64, y: f64) -> Option<f64> {
        self.block_of(x, y).map(|(bx, by)| self.cruise[by * self.cw + bx] as f64 / 1000.0)
    }

    /// The route: block cruise points from the block of `a` to the block of `b` (both included).
    pub fn route(&self, a: [f64; 3], b: [f64; 3]) -> Result<Vec<[f64; 3]>, AirError> {
        let (sx, sy) = self.block_of(a[0], a[1]).ok_or(AirError::OutOfField)?;
        let (gx, gy) = self.block_of(b[0], b[1]).ok_or(AirError::OutOfField)?;
        let id = |x: usize, y: usize| (y * self.cw + x) as u32;
        let (s, g) = (id(sx, sy), id(gx, gy));
        let pt = |i: u32| self.cruise_point(i as usize % self.cw, i as usize / self.cw);
        let h = |i: u32| (dist3(pt(i), pt(g)) * 1000.0).floor() as u64;
        let mut best: FnvMap<u32, (u64, u32, bool)> = FnvMap::default();
        let mut open = BinaryHeap::new();
        best.insert(s, (0, u32::MAX, false));
        open.push(Reverse((h(s), 0u64, s)));
        let mut seq = 0u64;
        let mut expansions = 0u32;
        while let Some(Reverse((_, _, i))) = open.pop() {
            let (gi, parent, closed) = best[&i];
            if closed {
                continue;
            }
            best.insert(i, (gi, parent, true));
            if i == g {
                let mut out = vec![pt(i)];
                let mut c = parent;
                while c != u32::MAX {
                    out.push(pt(c));
                    c = best[&c].1;
                }
                out.reverse();
                return Ok(out);
            }
            expansions += 1;
            if expansions > self.spec.max_expansions {
                break;
            }
            let (bx, by) = ((i as usize % self.cw) as i64, (i as usize / self.cw) as i64);
            for &(dx, dy) in &KNIGHT {
                let (nx, ny) = (bx + dx, by + dy);
                if nx < 0 || ny < 0 || nx >= self.cw as i64 || ny >= self.ch as i64 {
                    continue;
                }
                let j = id(nx as usize, ny as usize);
                if best.get(&j).is_some_and(|e| e.2) || !self.field.segment_clear(pt(i), pt(j)) {
                    continue;
                }
                let gj = gi + (dist3(pt(i), pt(j)) * 1000.0).round() as u64;
                if best.get(&j).is_none_or(|e| gj < e.0) {
                    best.insert(j, (gj, i, false));
                    seq += 1;
                    open.push(Reverse((gj + h(j), seq, j)));
                }
            }
        }
        Err(AirError::NoPath)
    }

    /// A trajectory from pose `from` to pose `to` over the route between them.
    pub fn plan(&self, from: Pose3, to: Pose3) -> Result<PlanePath, AirError> {
        let route = self.route(from.pos, to.pos)?;
        let mut full = vec![from.pos];
        full.extend(route.iter().copied());
        full.push(to.pos);
        full.dedup();
        let mut path = PlanePath::default();
        self.fly(&full, from, to, &mut path);
        path.finish(self.spec.speed);
        Ok(path)
    }

    /// Join the points `full` (from the start pose's position to the goal's) by Dubins-airplane curves.
    fn fly(&self, full: &[[f64; 3]], from: Pose3, to: Pose3, path: &mut PlanePath) {
        // String pulling over `full`: indices kept.
        let mut keep = vec![0usize];
        let mut i = 0usize;
        while i + 1 < full.len() {
            let mut j = full.len() - 1;
            while j > i + 1 && !self.field.segment_clear(full[i], full[j]) {
                j -= 1;
            }
            keep.push(j);
            i = j;
        }
        let mut pts = full.to_vec();
        let mut k = 0usize;
        let mut pose = from;
        path.push(from.pos, from.yaw, AirPointKind::Fly);
        while k + 1 < keep.len() {
            let (a, b) = (keep[k], keep[k + 1]);
            let last = k + 2 == keep.len();
            let yaw_b = if last {
                to.yaw
            } else {
                let (p, q) = (pts[a], pts[keep[k + 2]]);
                atan2(q[1] - p[1], q[0] - p[0])
            };
            let mut end = Pose3 { pos: pts[b], yaw: yaw_b };
            let mut ok = false;
            let mut samples = Vec::new();
            for attempt in 0..5 {
                let Some(d) = dubins_airplane(pose, end, self.spec.turn_radius, self.spec.gamma_max) else { break };
                samples = d.sample(self.spec.sample_m);
                let deficit = samples.iter().map(|s| self.field.deficit(s.pos)).fold(0.0, f64::max);
                let between = samples.windows(2).all(|w| self.field.segment_clear(w[0].pos, w[1].pos));
                if deficit <= 0.0 && between {
                    ok = true;
                    break;
                }
                if last || attempt == 4 {
                    break;
                }
                // Lift the curve's end (the start is where the aircraft is).
                let lift = deficit + self.spec.lift_margin;
                end.pos[2] = (end.pos[2] + lift).min(self.field.ceiling());
                pts[b][2] = end.pos[2];
                path.raised += 1;
            }
            if !ok && b > a + 1 {
                // Put back the route point halfway and retry the first half.
                keep.insert(k + 1, (a + b) / 2);
                path.inserted += 1;
                continue;
            }
            if !ok {
                path.violations += 1;
            }
            for s in samples.iter().skip(1) {
                path.push(s.pos, s.yaw, AirPointKind::Fly);
            }
            pose = end;
            k += 1;
        }
    }

    /// Take off along a lane: the roll on the ground, lift-off at the lane's end, the climb-out curve.
    pub fn takeoff(&self, lane: &AirLane) -> PlanePath {
        let (s, e, o) = (mm3(lane.start), mm3(lane.end), mm3(lane.outer));
        let yaw = atan2(e[1] - s[1], e[0] - s[0]);
        let mut path = PlanePath::default();
        roll(&mut path, s, e, yaw, self.spec.sample_m);
        path.points.last_mut().expect("roll").kind = AirPointKind::TakeOff;
        // The climb-out: the lane search checked it is clear of obstacles; it starts under the flight floor.
        if let Some(d) =
            dubins_airplane(Pose3 { pos: e, yaw }, Pose3 { pos: o, yaw }, self.spec.turn_radius, self.spec.gamma_max)
        {
            let samples = d.sample(self.spec.sample_m);
            let n = samples.len();
            for (i, q) in samples.iter().enumerate().skip(1) {
                let kind = if i + 1 == n { AirPointKind::Fly } else { AirPointKind::Approach };
                path.push(q.pos, q.yaw, kind);
            }
        }
        dedup_join(&mut path);
        path.finish(self.spec.speed);
        path
    }

    /// Land on a lane from a pose in flight: the route to the approach point, the final approach on the lane's
    /// heading down to the touchdown, the roll-out.
    pub fn landing(&self, from: Pose3, lane: &AirLane) -> Result<PlanePath, AirError> {
        let (s, e, o) = (mm3(lane.start), mm3(lane.end), mm3(lane.outer));
        let yaw = atan2(e[1] - s[1], e[0] - s[0]);
        let mut path = self.plan(from, Pose3 { pos: o, yaw })?;
        let mut tail = PlanePath::default();
        let d =
            dubins_airplane(Pose3 { pos: o, yaw }, Pose3 { pos: s, yaw }, self.spec.turn_radius, self.spec.gamma_max)
                .ok_or(AirError::NoPath)?;
        for q in d.sample(self.spec.sample_m).iter().skip(1) {
            tail.push(q.pos, q.yaw, AirPointKind::Approach);
        }
        if let Some(l) = tail.points.last_mut() {
            l.kind = AirPointKind::Land;
        }
        let mut r = PlanePath::default();
        roll(&mut r, s, e, yaw, self.spec.sample_m);
        path.points.extend(tail.points);
        path.points.extend(r.points.into_iter().skip(1));
        dedup_join(&mut path);
        path.finish(self.spec.speed);
        Ok(path)
    }

    /// The pose an aircraft enters with on an air-entry lane.
    pub fn entry_pose(lane: &AirLane) -> Pose3 {
        let (s, e) = (mm3(lane.start), mm3(lane.end));
        Pose3 { pos: s, yaw: atan2(e[1] - s[1], e[0] - s[0]) }
    }

    /// An attack run: fly to a point `run_in` metres before `target` on heading `yaw`, at `agl` metres over the
    /// highest floor along the run (or the target's height plus `agl`), then straight over the target and 200 m
    /// beyond.
    pub fn attack_run(
        &self,
        from: Pose3,
        target: [f64; 3],
        yaw: f64,
        run_in: f64,
        agl: f64,
    ) -> Result<PlanePath, AirError> {
        let (sn, cs) = sin_cos(yaw);
        let a = [target[0] - cs * run_in, target[1] - sn * run_in];
        let b = [target[0] + cs * 200.0, target[1] + sn * 200.0];
        let mut top = target[2];
        let n = ((run_in + 200.0) / (self.field.cell() * 0.5)).ceil() as usize;
        for i in 0..=n {
            let f = i as f64 / n as f64;
            top = top.max(self.field.floor_z(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f));
        }
        if !top.is_finite() {
            return Err(AirError::OutOfField);
        }
        let z = (top.max(target[2]) + agl).min(self.field.ceiling());
        let mut path = self.plan(from, Pose3 { pos: [a[0], a[1], z], yaw })?;
        let steps = ((run_in + 200.0) / self.spec.sample_m).ceil() as usize;
        for i in 1..=steps {
            let f = i as f64 / steps as f64;
            path.push([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, z], yaw, AirPointKind::Fly);
        }
        path.finish(self.spec.speed);
        Ok(path)
    }

    /// A loiter circle (counter-clockwise) of `laps` laps around `centre`, radius at least the turning radius, at
    /// `agl` metres over the highest floor under the circle.
    pub fn loiter(&self, centre: [f64; 2], radius: f64, agl: f64, laps: u32) -> Result<PlanePath, AirError> {
        let r = radius.max(self.spec.turn_radius);
        let n = ((TWO_PI * r / self.spec.sample_m).ceil() as usize).max(8);
        let mut top = f64::NEG_INFINITY;
        for i in 0..n {
            let (sn, cs) = sin_cos(TWO_PI * i as f64 / n as f64);
            top = top.max(self.field.floor_z(centre[0] + r * cs, centre[1] + r * sn));
        }
        if !top.is_finite() {
            return Err(AirError::OutOfField);
        }
        let z = top + agl;
        if z > self.field.ceiling() {
            return Err(AirError::NoPath);
        }
        let mut path = PlanePath::default();
        for i in 0..=(n * laps.max(1) as usize) {
            let a = TWO_PI * (i % n) as f64 / n as f64;
            let (sn, cs) = sin_cos(a);
            path.push([centre[0] + r * cs, centre[1] + r * sn, z], a + PI / 2.0, AirPointKind::Loiter);
        }
        path.finish(self.spec.speed);
        Ok(path)
    }
}

fn mm3(p: [i32; 3]) -> [f64; 3] {
    p.map(|v| v as f64 / 1000.0)
}

fn roll(path: &mut PlanePath, s: [f64; 3], e: [f64; 3], yaw: f64, step: f64) {
    let n = ((dist2d(s, e) / step).ceil() as usize).max(1);
    for i in 0..=n {
        let f = i as f64 / n as f64;
        path.push(
            [s[0] + (e[0] - s[0]) * f, s[1] + (e[1] - s[1]) * f, s[2] + (e[2] - s[2]) * f],
            yaw,
            AirPointKind::Roll,
        );
    }
}

fn dedup_join(path: &mut PlanePath) {
    path.points.dedup_by(|b, a| dist3(a.pos, b.pos) < 1e-9);
}

/// A fixed-wing trajectory.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanePath {
    /// Samples, with times at the class's speed.
    pub points: Vec<AirPoint>,
    /// Curves whose end was lifted to clear the floor.
    pub raised: u32,
    /// Route points put back because a curve between thinned waypoints did not clear.
    pub inserted: u32,
    /// Curves that still dip under the floor.
    pub violations: u32,
}

impl PlanePath {
    fn push(&mut self, pos: [f64; 3], yaw: f64, kind: AirPointKind) {
        self.points.push(AirPoint { pos, yaw, kind, t: 0.0 });
    }

    fn finish(&mut self, speed: f64) {
        let mut t = 0.0;
        for i in 0..self.points.len() {
            if i > 0 {
                t += dist3(self.points[i - 1].pos, self.points[i].pos) / speed;
            }
            self.points[i].t = t;
        }
    }

    /// Length, metres (3-D).
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| dist3(w[0].pos, w[1].pos)).sum()
    }

    /// Whether every sample is flyable (the roll excepted) against the field.
    pub fn clear_of(&self, f: &AirField<'_>) -> bool {
        let ground = |k: AirPointKind| {
            matches!(k, AirPointKind::Roll | AirPointKind::TakeOff | AirPointKind::Land | AirPointKind::Approach)
        };
        self.points.iter().filter(|p| !ground(p.kind)).all(|p| f.point_ok(p.pos))
    }
}
