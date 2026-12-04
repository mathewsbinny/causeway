//! Ground vehicle path tracking (docs/03-techniques.md 3.9.1): CW6's [`VehiclePlan`] trajectories (poses with
//! direction, motion kind, speed profile) followed with pure pursuit or Stanley, split at cusps and pivots, with a
//! speed loop on the profile, a stop at every cusp, pivot or goal, and a slow-or-stop check against other movers
//! (never a swerve off the planned poses: car-like ORCA is unstable).
//!
//! Both lateral laws give a curvature for the vehicle's reference point in the *motion frame* (forward when driving,
//! backward when reversing): pure pursuit `k = 2 y / Ld^2` towards the point `Ld = ld_gain |v| + ld_min` ahead on
//! the segment (extended along the segment's end pose), Stanley `theta_d = theta_path + atan(k e / (soft + |v|))`
//! turned into a curvature that closes the heading error in `stanley_tau` seconds, plus the path's curvature as
//! feed-forward. [`Lateral::Auto`] uses pure pursuit when driving forward above `stanley_below` m/s and Stanley
//! when slow or reversing (the doc's rule). The curvature becomes the steer axis through the chassis model:
//! wheeled `tan(delta) = sign(v) L k` scaled by the steering lock, tracked `yaw rate = |v| k` scaled by the track
//! turn rate; tracked pivots steer on the spot with no throttle.
//!
//! **Gains and the input model are estimates [E]**: how BFBC2 maps throttle to speed and steer to turn radius is
//! identified in game in CW13 (docs/05-plan.md risk table); the presets below are conservative, sized against the
//! CW6 class presets (turn radius 4.5 m, speeds, accelerations).

use causeway_runtime::vehicle::{Motion, TrajPoint, VehiclePlan, VehicleSpec};
use causeway_runtime::{VersionStamp, World};

use crate::orca::Neighbour;
use crate::output::{Controller, Replan, Status, SteerOutput, Tick};
use crate::v2::{PI, V2, atan, atan2, dir, dot, len, sub, tan, wrap_pi, xy};

/// How the vehicle turns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Chassis {
    /// Front-wheel steering (kinematic bicycle about the reference point).
    Wheeled {
        /// Wheelbase, metres.
        wheelbase: f64,
        /// Steering lock, radians (full steer axis).
        max_steer: f64,
    },
    /// Skid steering.
    Tracked {
        /// Yaw rate at full steer while moving, rad/s.
        max_yaw_rate: f64,
        /// Yaw rate at full steer standing (pivot), rad/s.
        pivot_rate: f64,
    },
}

/// The lateral control law.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lateral {
    /// Pure pursuit always.
    PurePursuit,
    /// Stanley always.
    Stanley,
    /// Pure pursuit forward above `stanley_below`, Stanley below it and when reversing.
    Auto,
}

/// Ground tracking parameters (estimates [E] until CW13 identifies the input response).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundParams {
    /// The chassis model.
    pub chassis: Chassis,
    /// Acceleration at full throttle, m/s^2 (the input model's; CW6 spec's `accel`).
    pub accel: f64,
    /// Deceleration at full brake, m/s^2.
    pub decel: f64,
    /// Lateral law.
    pub lateral: Lateral,
    /// Pure pursuit look-ahead: `ld_gain` seconds of speed ...
    pub ld_gain: f64,
    /// ... plus this, metres ...
    pub ld_min: f64,
    /// ... at most this, metres.
    pub ld_max: f64,
    /// Stanley cross-track gain.
    pub stanley_k: f64,
    /// Stanley softening speed, m/s.
    pub stanley_soft: f64,
    /// Stanley heading-error time constant, seconds.
    pub stanley_tau: f64,
    /// Auto: Stanley below this speed, m/s.
    pub stanley_below: f64,
    /// Speed loop gain, 1/s.
    pub speed_kp: f64,
    /// The profile speed is read this many seconds ahead.
    pub speed_preview: f64,
    /// Minimum crawl speed while a segment has length left, m/s.
    pub creep: f64,
    /// A segment end (cusp, pivot, goal) is reached within this distance, metres ...
    pub end_tol: f64,
    /// ... and below this speed, m/s.
    pub stop_speed: f64,
    /// A pivot is done within this yaw error, radians.
    pub pivot_tol: f64,
    /// Pivot gain (steer per radian of error).
    pub pivot_kp: f64,
    /// Re-plan when farther than this from the trajectory, metres.
    pub off_path: f64,
    /// Re-plan when commanded to move but slower than 0.2 m/s for this long, seconds.
    pub stuck_time: f64,
    /// Ask for the next window when less than this is left of a window that does not reach the goal, metres
    /// (CW6's `replan_m`).
    pub replan_m: f64,
    /// Slow-or-stop: other movers are checked this many seconds ahead.
    pub headway: f64,
    /// The tick length, seconds.
    pub dt: f64,
}

impl GroundParams {
    /// Parameters for a CW6 vehicle preset: wheeled presets get a 3 m wheelbase and a 0.7 rad lock (turn radius
    /// 3.6 m: a 20 % margin on the lattice's 4.5 m, so the tracker can still correct at the planned minimum radius),
    /// tracked ones a 0.8 rad/s moving turn rate and the preset's pivot rate.
    pub fn for_spec(spec: &VehicleSpec) -> Self {
        let chassis = if spec.pivot_rate > 0.0 {
            Chassis::Tracked { max_yaw_rate: 0.8, pivot_rate: spec.pivot_rate }
        } else {
            Chassis::Wheeled { wheelbase: 3.0, max_steer: 0.7 }
        };
        Self {
            chassis,
            accel: spec.accel,
            decel: spec.decel,
            lateral: Lateral::Auto,
            ld_gain: 0.5,
            ld_min: 3.0,
            ld_max: 15.0,
            stanley_k: 1.5,
            stanley_soft: 1.0,
            stanley_tau: 0.6,
            stanley_below: 3.0,
            speed_kp: 2.5,
            speed_preview: 0.5,
            creep: 1.0,
            end_tol: 0.6,
            stop_speed: 0.3,
            pivot_tol: 0.06,
            pivot_kp: 2.0,
            off_path: 4.0,
            stuck_time: 4.0,
            replan_m: 25.0,
            headway: 3.0,
            dt: 1.0 / 30.0,
        }
    }
}

/// The vehicle's measured state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleState {
    /// Reference point, metres.
    pub pos: [f64; 3],
    /// Yaw, radians counter-clockwise from +X.
    pub yaw: f64,
    /// Signed speed along the heading, m/s (negative reversing).
    pub speed: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SegKind {
    Drive(i8),
    Pivot,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Seg {
    kind: SegKind,
    a: usize,
    b: usize,
}

/// Tracks one vehicle trajectory.
#[derive(Clone, Debug)]
pub struct GroundTracker {
    /// Parameters.
    pub params: GroundParams,
    pts: Vec<TrajPoint>,
    /// Plan arc length at each point (0 within pivots).
    cum: Vec<f64>,
    segs: Vec<Seg>,
    seg: usize,
    idx: usize,
    reaches_goal: bool,
    stamp: Option<VersionStamp>,
    obstacles: Vec<Neighbour>,
    slow_since: Option<u64>,
    tick: u64,
    replan_at: Option<u64>,
    /// Last cross-track error, metres.
    pub cross_track: f64,
    last_steer: f64,
    done: bool,
}

impl GroundTracker {
    /// A tracker with no trajectory.
    pub fn new(params: GroundParams) -> Self {
        Self {
            params,
            pts: Vec::new(),
            cum: Vec::new(),
            segs: Vec::new(),
            seg: 0,
            idx: 0,
            reaches_goal: true,
            stamp: None,
            obstacles: Vec::new(),
            slow_since: None,
            tick: 0,
            replan_at: None,
            cross_track: 0.0,
            last_steer: 0.0,
            done: false,
        }
    }

    /// Follow a CW6 plan window (its trajectory, whether it reaches the goal, its stamp).
    pub fn set_plan(&mut self, plan: &VehiclePlan) {
        self.set_trajectory(&plan.points, plan.reaches_goal);
        self.stamp = Some(plan.stamp.clone());
    }

    /// Follow a trajectory; `reaches_goal` false means a horizon window (ask for the next before its end).
    pub fn set_trajectory(&mut self, pts: &[TrajPoint], reaches_goal: bool) {
        self.pts = pts.to_vec();
        self.cum = vec![0.0; pts.len()];
        for k in 1..pts.len() {
            self.cum[k] = self.cum[k - 1] + len(sub(xy(pts[k].pos), xy(pts[k - 1].pos)));
        }
        self.segs.clear();
        let kind = |p: &TrajPoint| if p.motion == Motion::Pivot { SegKind::Pivot } else { SegKind::Drive(p.dir) };
        if pts.len() >= 2 {
            let mut cur = Seg { kind: kind(&pts[1]), a: 0, b: 1 };
            for (k, q) in pts.iter().enumerate().skip(2) {
                let kk = kind(q);
                if kk == cur.kind {
                    cur.b = k;
                } else {
                    self.segs.push(cur);
                    cur = Seg { kind: kk, a: k - 1, b: k };
                }
            }
            self.segs.push(cur);
        }
        self.seg = 0;
        self.idx = 0;
        self.reaches_goal = reaches_goal;
        self.stamp = None;
        self.slow_since = None;
        self.replan_at = None;
        self.done = self.segs.is_empty();
    }

    /// Other movers to slow or stop for (other vehicles, infantry on the road).
    pub fn set_obstacles(&mut self, movers: &[Neighbour]) {
        self.obstacles.clear();
        self.obstacles.extend_from_slice(movers);
    }

    /// Cusps (direction changes) and pivots in the trajectory: the number of segments minus one.
    pub fn segment_count(&self) -> usize {
        self.segs.len()
    }

    /// The index of the segment being driven.
    pub fn segment(&self) -> usize {
        self.seg
    }

    fn request(&mut self, r: Replan) -> Option<Replan> {
        let repeat = (1.0 / self.params.dt).ceil() as u64;
        match self.replan_at {
            Some(t) if self.tick < t + repeat => None,
            _ => {
                self.replan_at = Some(self.tick);
                Some(r)
            }
        }
    }

    /// The trajectory point at arc length `s` of segment `sg` (interpolated), extended beyond its end along the
    /// end pose's motion direction.
    fn point_at(&self, sg: &Seg, s: f64, sign: f64) -> (V2, f64) {
        let end = self.cum[sg.b];
        if s >= end {
            let e = &self.pts[sg.b];
            let m = dir(e.yaw);
            let over = s - end;
            return ([e.pos[0] + m[0] * sign * over, e.pos[1] + m[1] * sign * over], e.speed);
        }
        let mut j = sg.a;
        while j + 1 < sg.b && self.cum[j + 1] < s {
            j += 1;
        }
        let (p0, p1) = (&self.pts[j], &self.pts[j + 1]);
        let l = self.cum[j + 1] - self.cum[j];
        let t = if l > 1e-9 { ((s - self.cum[j]) / l).clamp(0.0, 1.0) } else { 1.0 };
        let p = [p0.pos[0] + (p1.pos[0] - p0.pos[0]) * t, p0.pos[1] + (p1.pos[1] - p0.pos[1]) * t];
        (p, p0.speed + (p1.speed - p0.speed) * t)
    }

    /// One tick: what to press, from the vehicle's state. `w` (optional) checks the plan's stamp.
    pub fn tick(&mut self, w: Option<&World<'_>>, st: &VehicleState) -> Tick {
        self.tick += 1;
        let p = self.params;
        let mut t = Tick {
            out: SteerOutput { controller: Controller::Ground, look_yaw: st.yaw as f32, ..SteerOutput::default() },
            status: Status::Moving,
            replan: None,
        };
        if let (Some(w), Some(s)) = (w, self.stamp.as_ref())
            && !w.still_valid(s)
        {
            t.replan = self.request(Replan::Invalidated);
        }
        if self.done || self.segs.is_empty() {
            t.status = if self.segs.is_empty() { Status::Idle } else { Status::Arrived };
            t.out.brake = 1.0;
            return t;
        }
        let sg = self.segs[self.seg];
        match sg.kind {
            SegKind::Pivot => {
                let target = self.pts[sg.b].yaw;
                let err = wrap_pi(target - st.yaw);
                if err.abs() <= p.pivot_tol {
                    self.next_segment();
                    return self.tick_again(w, st, t.replan);
                }
                // Brake any roll first, then turn on the spot: steer +1 is right (yaw decreasing).
                t.out.steer_like(-(p.pivot_kp * err).clamp(-1.0, 1.0));
                if st.speed.abs() > p.stop_speed {
                    t.out.brake = 1.0;
                }
                t.status = Status::Waiting;
                self.slow_since = None;
                t
            }
            SegKind::Drive(d) => {
                let sign = if d < 0 { -1.0 } else { 1.0 };
                // Progress: the nearest point of the segment's polyline, searched forward from the last one.
                let pos = xy(st.pos);
                let mut best = (f64::INFINITY, self.idx.max(sg.a), 0.0);
                let j0 = self.idx.max(sg.a);
                let j1 = (j0 + 40).min(sg.b);
                for j in j0..j1.max(j0 + 1).min(sg.b) {
                    let (a, b) = (xy(self.pts[j].pos), xy(self.pts[j + 1].pos));
                    let ab = sub(b, a);
                    let l2 = dot(ab, ab);
                    let u = if l2 > 1e-12 { (dot(sub(pos, a), ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
                    let c = [a[0] + ab[0] * u, a[1] + ab[1] * u];
                    let dd = len(sub(pos, c));
                    if dd < best.0 - 1e-9 {
                        best = (dd, j, u);
                    }
                }
                if sg.b == sg.a {
                    best = (len(sub(pos, xy(self.pts[sg.a].pos))), sg.a, 0.0);
                }
                let (_, j, u) = best;
                self.idx = j;
                let s = self.cum[j] + (self.cum[(j + 1).min(sg.b)] - self.cum[j]) * u;
                let seg_len = self.cum[sg.b];
                let rem = (seg_len - s).max(0.0);
                let last = self.seg + 1 == self.segs.len();
                let end_dist = len(sub(xy(self.pts[sg.b].pos), pos));
                // How far past the segment's end the vehicle is, along the end pose's motion direction.
                let end_m = dir(self.pts[sg.b].yaw);
                // Only once progress reached the segment's last piece (a curved segment may start "past" its end).
                let past = if rem < 0.3 { sign * dot(sub(pos, xy(self.pts[sg.b].pos)), end_m) } else { -1.0 };

                // Segment end: stop, then go on (or arrive).
                let at_end = end_dist <= p.end_tol || (past > 0.0 && end_dist <= 3.0);
                if at_end && (st.speed.abs() <= p.stop_speed || (last && !self.reaches_goal)) {
                    if last {
                        self.done = true;
                        t.status = if self.reaches_goal { Status::Arrived } else { Status::Waiting };
                        t.out.brake = 1.0;
                        if !self.reaches_goal {
                            t.replan = t.replan.or(self.request(Replan::Horizon));
                        }
                        return t;
                    }
                    self.next_segment();
                    return self.tick_again(w, st, t.replan);
                }

                // Signed cross-track error (path left of the vehicle positive), path heading at the projection.
                let (a, b) = (xy(self.pts[j].pos), xy(self.pts[(j + 1).min(sg.b)].pos));
                let ab = sub(b, a);
                // The segment's travel direction (the motion frame: positions advance along it either way).
                let path_yaw = if len(ab) > 1e-6 {
                    atan2(ab[1], ab[0])
                } else {
                    self.pts[j].yaw + if sign < 0.0 { PI } else { 0.0 }
                };
                let c = [a[0] + ab[0] * u, a[1] + ab[1] * u];
                let to_c = sub(c, pos);
                let motion_yaw = st.yaw + if sign < 0.0 { PI } else { 0.0 };
                let m = dir(motion_yaw);
                let e = m[0] * to_c[1] - m[1] * to_c[0];
                self.cross_track = len(to_c);

                // Speed target: the profile ahead, a stopping ramp to a segment end that is a stop, a crawl floor.
                let vabs = st.speed.abs();
                let (_, v_prof) = self.point_at(&sg, s + vabs * p.speed_preview, sign);
                let stop_at_end = !last || self.reaches_goal;
                let crawl = rem > p.end_tol * 0.5 || end_dist > p.end_tol;
                let mut v_ref = v_prof.max(if crawl { p.creep } else { 0.0 });
                // At full lock and off the line: the chassis cannot turn tighter, so slow down instead.
                if self.last_steer.abs() >= 0.95 && self.cross_track > 0.3 {
                    v_ref = v_ref.min(p.creep.max(0.6 * vabs));
                }
                if stop_at_end {
                    let gap = if past > 0.0 { 0.0 } else { (end_dist - 0.25 * p.end_tol).max(0.0) };
                    v_ref = v_ref.min((2.0 * p.decel * 0.6 * gap).sqrt());
                }
                // Slow or stop for other movers (never swerve); stuck counts against the plan's speed.
                let v_plan = v_ref;
                v_ref = v_ref.min(self.obstacle_cap(st, sign, v_ref));
                // Far off the line: slow down to get back.
                if self.cross_track > 1.0 {
                    v_ref /= 1.0 + 0.5 * (self.cross_track - 1.0);
                }

                // Lateral law -> motion-frame curvature.
                let use_pp = match p.lateral {
                    Lateral::PurePursuit => true,
                    Lateral::Stanley => false,
                    Lateral::Auto => sign > 0.0 && vabs >= p.stanley_below,
                };
                let k = if use_pp {
                    let ld = (p.ld_gain * vabs + p.ld_min).min(p.ld_max);
                    let (tp, _) = self.point_at(&sg, s + ld, sign);
                    let d = sub(tp, pos);
                    let (xm, ym) = (dot(d, m), m[0] * d[1] - m[1] * d[0]);
                    let d2 = xm * xm + ym * ym;
                    if d2 > 1e-9 { 2.0 * ym / d2 } else { 0.0 }
                } else {
                    let theta_d = path_yaw + atan(p.stanley_k * e / (p.stanley_soft + vabs));
                    let herr = wrap_pi(theta_d - motion_yaw);
                    let ff = self.path_curvature(j, sg);
                    ff + herr / (p.stanley_tau * vabs.max(0.5))
                };
                t.out.steer_like(self.steer_axis(k, sign, vabs));
                self.last_steer = t.out.yaw as f64;

                // Longitudinal: speed loop on the signed speed.
                let v_cmd = sign * v_ref;
                let a_des = p.speed_kp * (v_cmd - st.speed);
                if st.speed * sign < -p.stop_speed {
                    // Still rolling the wrong way (after a cusp): brake.
                    t.out.brake = 1.0;
                } else if a_des * sign >= 0.0 || vabs <= p.stop_speed {
                    t.out.throttle = (a_des / p.accel).clamp(-1.0, 1.0) as f32;
                    if t.out.throttle * sign as f32 <= 0.0 {
                        t.out.throttle = 0.0;
                    }
                } else {
                    t.out.brake = ((-a_des * sign) / p.decel).clamp(0.0, 1.0) as f32;
                }
                t.out.speed = v_ref as f32;
                let md = dir(motion_yaw);
                t.out.move_dir = [md[0] as f32, md[1] as f32, 0.0];

                // Re-plan triggers.
                if self.cross_track > p.off_path {
                    t.replan = t.replan.or(self.request(Replan::OffPath));
                }
                if v_plan > 1.0 && vabs < 0.2 {
                    let since = *self.slow_since.get_or_insert(self.tick);
                    if (self.tick - since) as f64 * p.dt >= p.stuck_time {
                        self.slow_since = None;
                        t.replan = t.replan.or(self.request(Replan::Stuck));
                    }
                } else {
                    self.slow_since = None;
                }
                if !self.reaches_goal && self.remaining(s) < p.replan_m {
                    t.replan = t.replan.or(self.request(Replan::Horizon));
                }
                t
            }
        }
    }

    fn tick_again(&mut self, w: Option<&World<'_>>, st: &VehicleState, replan: Option<Replan>) -> Tick {
        // The tick counter advanced already: undo so one call is one tick.
        self.tick -= 1;
        let mut t = self.tick(w, st);
        t.replan = t.replan.or(replan);
        t
    }

    fn next_segment(&mut self) {
        self.seg += 1;
        if self.seg >= self.segs.len() {
            self.done = true;
            self.seg = self.segs.len() - 1;
        } else {
            self.idx = self.segs[self.seg].a;
        }
    }

    /// Trajectory length left from arc length `s` of the current segment to the end, metres.
    fn remaining(&self, s: f64) -> f64 {
        let n = self.cum.len();
        if n == 0 {
            return 0.0;
        }
        (self.cum[n - 1] - s).max(0.0)
    }

    /// The path's curvature in the motion frame around point j (yaw change per metre).
    fn path_curvature(&self, j: usize, sg: Seg) -> f64 {
        let k = (j + 1).min(sg.b);
        let ds = self.cum[k] - self.cum[j];
        if ds > 1e-6 { wrap_pi(self.pts[k].yaw - self.pts[j].yaw) / ds } else { 0.0 }
    }

    /// Motion-frame curvature to the steer axis (+1 right).
    fn steer_axis(&self, k: f64, sign: f64, vabs: f64) -> f64 {
        match self.params.chassis {
            Chassis::Wheeled { wheelbase, max_steer } => {
                // Yaw rate = |v| k = v tan(delta) / L  =>  tan(delta) = sign L k.
                let delta = atan(sign * wheelbase * k);
                (-delta / max_steer).clamp(-1.0, 1.0)
            }
            Chassis::Tracked { max_yaw_rate, .. } => {
                let rate = vabs.max(0.5) * k;
                (-rate / max_yaw_rate).clamp(-1.0, 1.0)
            }
        }
    }

    /// The largest speed that keeps `headway` seconds to every mover ahead along the motion direction.
    fn obstacle_cap(&self, st: &VehicleState, sign: f64, v_ref: f64) -> f64 {
        let p = self.params;
        let m = dir(st.yaw + if sign < 0.0 { PI } else { 0.0 });
        let mut cap = f64::INFINITY;
        for o in &self.obstacles {
            let rel = sub(o.pos, xy(st.pos));
            let ahead = dot(rel, m);
            if ahead <= 0.0 {
                continue;
            }
            let clear = o.radius + 1.5;
            // Where the mover will be when we get there (constant velocities), checked at a few times.
            let mut conflict = None;
            for step in 0..=12 {
                let tt = p.headway * step as f64 / 12.0;
                let me = [m[0] * v_ref * tt, m[1] * v_ref * tt];
                let them = [rel[0] + o.vel[0] * tt, rel[1] + o.vel[1] * tt];
                if len(sub(them, me)) < clear {
                    conflict = Some(tt);
                    break;
                }
            }
            if let Some(tc) = conflict {
                // Stop short of the mover: the speed whose braking distance fits the gap.
                let gap = (ahead - clear).max(0.0);
                let v_stop = (2.0 * p.decel * 0.5 * gap).sqrt();
                cap = cap.min(if tc < 0.8 { 0.0 } else { v_stop.min(v_ref * tc / p.headway) });
            }
        }
        cap
    }
}

impl SteerOutput {
    /// Set the ground steer axis (`EiaYaw`, +1 right).
    fn steer_like(&mut self, v: f64) {
        self.yaw = v.clamp(-1.0, 1.0) as f32;
    }
}

/// The steering angle a wheeled chassis needs for a turn radius (for input-model identification, CW13).
pub fn steer_for_radius(wheelbase: f64, radius: f64) -> f64 {
    if radius.abs() < 1e-9 { 0.0 } else { atan(wheelbase / radius) }
}

/// The turn radius of a wheeled chassis at steering angle `delta`.
pub fn radius_for_steer(wheelbase: f64, delta: f64) -> f64 {
    let t = tan(delta);
    if t.abs() < 1e-12 { f64::INFINITY } else { wheelbase / t }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Bicycle;

    fn straight(len_m: f64, v: f64) -> Vec<TrajPoint> {
        let n = (len_m / 0.8) as usize;
        (0..=n)
            .map(|k| {
                let x = k as f64 * 0.8;
                // A trapezoid: up from 0, down to 0 at the end.
                let speed = v.min((2.0 * 3.0 * x).sqrt()).min((2.0 * 5.0 * (len_m - x).max(0.0)).sqrt());
                TrajPoint {
                    pos: [x, 0.0, 0.0],
                    yaw: 0.0,
                    dir: 1,
                    curvature: 0.0,
                    motion: if k == 0 { Motion::Start } else { Motion::Lattice },
                    speed,
                    t: 0.0,
                }
            })
            .collect()
    }

    fn run(tr: &mut GroundTracker, car: &mut Bicycle, ticks: usize) -> (Status, f64) {
        let mut max_err = 0.0f64;
        for _ in 0..ticks {
            let t = tr.tick(None, &car.st);
            assert!(t.out.is_sane());
            max_err = max_err.max(tr.cross_track);
            if t.status == Status::Arrived {
                return (t.status, max_err);
            }
            car.step(&t.out, tr.params.dt);
        }
        (Status::Moving, max_err)
    }

    #[test]
    fn straight_line_from_an_offset_start_converges_and_stops() {
        let spec = VehicleSpec::JEEP;
        let mut tr = GroundTracker::new(GroundParams::for_spec(&spec));
        tr.set_trajectory(&straight(60.0, 12.0), true);
        let st = VehicleState { pos: [0.0, 1.0, 0.0], yaw: 0.2, speed: 0.0 };
        let mut car = Bicycle::new(st, 3.0, 0.6, spec.accel, spec.decel, spec.v_max, spec.v_reverse);
        let (s, err) = run(&mut tr, &mut car, 900);
        assert_eq!(s, Status::Arrived);
        assert!(err < 1.3, "{err}");
        assert!((car.st.pos[0] - 60.0).abs() < 0.8 && car.st.pos[1].abs() < 0.3, "{:?}", car.st);
    }

    #[test]
    fn stops_for_a_mover_ahead_and_never_swerves() {
        let spec = VehicleSpec::JEEP;
        let mut tr = GroundTracker::new(GroundParams::for_spec(&spec));
        tr.set_trajectory(&straight(80.0, 12.0), true);
        tr.set_obstacles(&[Neighbour { id: 9, pos: [40.0, 0.5], vel: [0.0, 0.0], radius: 1.5, responsibility: 1.0 }]);
        let st = VehicleState { pos: [0.0, 0.0, 0.0], yaw: 0.0, speed: 0.0 };
        let mut car = Bicycle::new(st, 3.0, 0.6, spec.accel, spec.decel, spec.v_max, spec.v_reverse);
        let mut stuck = false;
        for _ in 0..600 {
            let t = tr.tick(None, &car.st);
            car.step(&t.out, tr.params.dt);
            assert!(car.st.pos[1].abs() < 0.2, "swerved: {:?}", car.st);
            stuck |= t.replan == Some(Replan::Stuck);
        }
        // Stopped short of the mover (its 1.5 m radius plus 1.5 m clearance), not at the goal.
        assert!(car.st.pos[0] < 40.0 - 1.5 && car.st.pos[0] > 25.0, "{:?}", car.st);
        assert!(car.st.speed.abs() < 0.3);
        // Waiting behind a mover for 20 s asks for a new plan.
        assert!(stuck);
        // The mover leaves: drive on.
        tr.set_obstacles(&[]);
        let (s, _) = run(&mut tr, &mut car, 900);
        assert_eq!(s, Status::Arrived);
    }

    #[test]
    fn cusp_splits_segments() {
        let mut pts = straight(10.0, 4.0);
        let back: Vec<TrajPoint> = straight(10.0, 3.0)
            .into_iter()
            .skip(1)
            .map(|mut q| {
                q.pos[0] = 10.0 - q.pos[0];
                q.dir = -1;
                q
            })
            .collect();
        pts.extend(back);
        let mut tr = GroundTracker::new(GroundParams::for_spec(&VehicleSpec::JEEP));
        tr.set_trajectory(&pts, true);
        assert_eq!(tr.segment_count(), 2);
        let st = VehicleState { pos: [0.0, 0.0, 0.0], yaw: 0.0, speed: 0.0 };
        let spec = VehicleSpec::JEEP;
        let mut car = Bicycle::new(st, 3.0, 0.6, spec.accel, spec.decel, spec.v_max, spec.v_reverse);
        let mut min_speed = 0.0f64;
        let (s, err) = {
            let mut max_err = 0.0f64;
            let mut s = Status::Moving;
            for _ in 0..900 {
                let t = tr.tick(None, &car.st);
                max_err = max_err.max(tr.cross_track);
                if t.status == Status::Arrived {
                    s = t.status;
                    break;
                }
                car.step(&t.out, tr.params.dt);
                min_speed = min_speed.min(car.st.speed);
            }
            (s, max_err)
        };
        assert_eq!(s, Status::Arrived);
        assert!(min_speed < -1.0, "never reversed: {min_speed}");
        assert!(err < 0.5, "{err}");
        assert!(car.st.pos[0].abs() < 0.8, "{:?}", car.st);
    }
}
