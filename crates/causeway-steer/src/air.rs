//! Aircraft trajectory tracking (docs/explanation/techniques.md 3.9.1): a helicopter tracker (pitch / roll / yaw /
//! collective) and a fixed-wing tracker (pitch / roll / throttle) following a timed 3-D path.
//!
//! The path is anything implementing [`AirTrajectory`]: a position, velocity and optional heading per time. CW8's
//! air paths plug in by implementing it (or by converting to a [`PoseTrack`], a sequence of timed poses), so the
//! trackers do not depend on CW8's internals.
//!
//! - **Helicopter**: a cascade. Position error -> desired velocity (feed-forward + P) -> desired acceleration (P on
//!   the velocity error, plus drag feed-forward) -> tilt angles (`pitch = -atan(a_fwd / g)`, `roll = atan(a_right /
//!   g)`, clamped) -> pitch / roll axes (P on the attitude error, scaled by the input model's rates). Height:
//!   desired climb rate (feed-forward + P) -> vertical acceleration -> collective (the thrust that holds it at the
//!   current tilt). Heading: the path's yaw when given, else the direction of travel above 3 m/s, else held.
//! - **Fixed wing**: L1-style carrot guidance: the carrot is the path point `L1 / V` seconds ahead of the nearest
//!   point; lateral acceleration `2 V^2 / L1 sin(eta)` -> bank (coordinated turn) -> roll axis; flight path angle to
//!   the carrot's height plus the path's climb angle -> pitch axis; airspeed loop -> throttle.
//!
//! The reference time advances with the clock but slows down when the aircraft falls behind, so a late aircraft
//! catches the path instead of cutting across it. All gains and the input model are estimates [E] (BFBC2 / BF1943
//! flight models are identified in game in CW13); the models in [`crate::sim`] use the same parameters.

use crate::output::{Controller, Status, SteerOutput, Tick};
use crate::v2::{V2, atan, atan2, cos, dir, dot, len, wrap_pi};

/// Gravity, m/s^2.
pub const G: f64 = 9.81;

/// A trajectory sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirSample {
    /// Position, metres.
    pub pos: [f64; 3],
    /// Velocity, m/s.
    pub vel: [f64; 3],
    /// Heading to hold, radians counter-clockwise from +X (`None`: face the direction of travel).
    pub yaw: Option<f64>,
}

/// A timed 3-D path (CW8's air paths implement this).
pub trait AirTrajectory {
    /// The time of the last sample, seconds from the start.
    fn duration(&self) -> f64;
    /// The sample at time `t` (clamped to `0..=duration`; after the end: the end position at rest).
    fn sample(&self, t: f64) -> AirSample;
}

/// A timed pose of a [`PoseTrack`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TimedPose {
    /// Time, seconds.
    pub t: f64,
    /// Position, metres.
    pub pos: [f64; 3],
    /// Heading to hold here (`None`: the direction of travel).
    pub yaw: Option<f64>,
}

/// A piecewise-linear trajectory through timed poses.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseTrack {
    /// The poses, times increasing.
    pub poses: Vec<TimedPose>,
}

impl PoseTrack {
    /// A track from timed poses (sorted by time; equal times keep the later pose).
    pub fn new(mut poses: Vec<TimedPose>) -> Self {
        poses.sort_by(|a, b| a.t.total_cmp(&b.t));
        poses.dedup_by(|b, a| {
            let same = (b.t - a.t).abs() < 1e-9;
            if same {
                *a = *b;
            }
            same
        });
        Self { poses }
    }

    /// A track through waypoints flown at `speed` m/s (times from the 3-D distances), starting at `t0`.
    pub fn from_waypoints(points: &[[f64; 3]], speed: f64, t0: f64) -> Self {
        let mut t = t0;
        let mut poses = Vec::with_capacity(points.len());
        for (k, &p) in points.iter().enumerate() {
            if k > 0 {
                let q = points[k - 1];
                let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
                t += (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() / speed.max(1e-6);
            }
            poses.push(TimedPose { t, pos: p, yaw: None });
        }
        Self::new(poses)
    }
}

impl AirTrajectory for PoseTrack {
    fn duration(&self) -> f64 {
        self.poses.last().map_or(0.0, |p| p.t)
    }

    fn sample(&self, t: f64) -> AirSample {
        let n = self.poses.len();
        if n == 0 {
            return AirSample::default();
        }
        if n == 1 || t <= self.poses[0].t {
            let p = self.poses[0];
            let vel = if n > 1 && t >= p.t - 1e-9 { seg_vel(&p, &self.poses[1]) } else { [0.0; 3] };
            return AirSample { pos: p.pos, vel, yaw: p.yaw };
        }
        if t >= self.poses[n - 1].t {
            let p = self.poses[n - 1];
            return AirSample { pos: p.pos, vel: [0.0; 3], yaw: p.yaw };
        }
        let k = self.poses.partition_point(|p| p.t <= t).clamp(1, n - 1);
        let (a, b) = (self.poses[k - 1], self.poses[k]);
        let u = ((t - a.t) / (b.t - a.t).max(1e-9)).clamp(0.0, 1.0);
        let pos = [
            a.pos[0] + (b.pos[0] - a.pos[0]) * u,
            a.pos[1] + (b.pos[1] - a.pos[1]) * u,
            a.pos[2] + (b.pos[2] - a.pos[2]) * u,
        ];
        AirSample { pos, vel: seg_vel(&a, &b), yaw: b.yaw.or(a.yaw) }
    }
}

fn seg_vel(a: &TimedPose, b: &TimedPose) -> [f64; 3] {
    let dt = (b.t - a.t).max(1e-9);
    [(b.pos[0] - a.pos[0]) / dt, (b.pos[1] - a.pos[1]) / dt, (b.pos[2] - a.pos[2]) / dt]
}

/// A PID controller (derivative on the error, clamped integral).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pid {
    /// Proportional gain.
    pub kp: f64,
    /// Integral gain.
    pub ki: f64,
    /// Derivative gain.
    pub kd: f64,
    /// Integral clamp (absolute).
    pub i_max: f64,
    integ: f64,
    prev: Option<f64>,
}

impl Pid {
    /// A controller with gains.
    pub fn new(kp: f64, ki: f64, kd: f64, i_max: f64) -> Self {
        Self { kp, ki, kd, i_max, integ: 0.0, prev: None }
    }
    /// The control for error `e` over a step of `dt` seconds.
    pub fn step(&mut self, e: f64, dt: f64) -> f64 {
        self.integ = (self.integ + e * dt).clamp(-self.i_max, self.i_max);
        let d = self.prev.map_or(0.0, |p| (e - p) / dt.max(1e-9));
        self.prev = Some(e);
        self.kp * e + self.ki * self.integ + self.kd * d
    }
    /// Forget the integral and the last error.
    pub fn reset(&mut self) {
        self.integ = 0.0;
        self.prev = None;
    }
}

/// An aircraft's measured state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirState {
    /// Position, metres.
    pub pos: [f64; 3],
    /// Velocity, m/s.
    pub vel: [f64; 3],
    /// Yaw, radians counter-clockwise from +X.
    pub yaw: f64,
    /// Pitch, radians, nose up positive (fixed wing: the flight path angle).
    pub pitch: f64,
    /// Roll, radians, right wing down positive.
    pub roll: f64,
}

/// A helicopter's input model and tracking gains [E].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeliParams {
    /// Pitch rate at full pitch axis, rad/s.
    pub max_pitch_rate: f64,
    /// Roll rate at full roll axis, rad/s.
    pub max_roll_rate: f64,
    /// Yaw rate at full yaw axis, rad/s.
    pub max_yaw_rate: f64,
    /// Thrust above / below hover at full collective, m/s^2.
    pub collective_accel: f64,
    /// Linear drag, 1/s.
    pub drag: f64,
    /// Tilt limit, radians.
    pub max_tilt: f64,
    /// Horizontal speed limit, m/s.
    pub max_speed: f64,
    /// Climb / sink rate limit, m/s.
    pub max_climb: f64,
    /// Position gain (horizontal), 1/s.
    pub pos_kp: f64,
    /// Velocity gain (horizontal), 1/s.
    pub vel_kp: f64,
    /// Height gain, 1/s.
    pub z_kp: f64,
    /// Climb-rate gain, 1/s.
    pub vz_kp: f64,
    /// Attitude gain, 1/s.
    pub att_kp: f64,
    /// Heading gain, 1/s.
    pub yaw_kp: f64,
    /// Arrived within this distance of the end, metres (and below 1.5 m/s).
    pub arrive: f64,
    /// The speed is capped to a stop at the path's end during its last this many seconds.
    pub brake_window: f64,
    /// The reference time runs at full rate while the position error is below this, metres ...
    pub lag_free: f64,
    /// ... and slows to a tenth of it over this much more error, metres.
    pub lag_span: f64,
    /// Tick, seconds.
    pub dt: f64,
}

impl Default for HeliParams {
    fn default() -> Self {
        Self {
            max_pitch_rate: 1.2,
            max_roll_rate: 1.5,
            max_yaw_rate: 1.0,
            collective_accel: 6.0,
            drag: 0.15,
            max_tilt: 0.45,
            max_speed: 40.0,
            max_climb: 8.0,
            pos_kp: 0.5,
            vel_kp: 1.0,
            z_kp: 0.8,
            vz_kp: 2.0,
            att_kp: 4.0,
            yaw_kp: 2.0,
            arrive: 3.0,
            brake_window: 10.0,
            lag_free: 4.0,
            lag_span: 8.0,
            dt: 1.0 / 30.0,
        }
    }
}

/// Follows an [`AirTrajectory`] with a helicopter.
#[derive(Clone, Debug)]
pub struct HeliTracker {
    /// Parameters.
    pub params: HeliParams,
    t_ref: f64,
    hold_yaw: Option<f64>,
    /// Last position error, metres.
    pub error: f64,
    z_pid: Pid,
}

impl HeliTracker {
    /// A tracker at the trajectory's start.
    pub fn new(params: HeliParams) -> Self {
        Self { params, t_ref: 0.0, hold_yaw: None, error: 0.0, z_pid: Pid::new(0.0, 0.3, 0.0, 3.0) }
    }

    /// The reference time, seconds.
    pub fn reference_time(&self) -> f64 {
        self.t_ref
    }

    /// One tick.
    pub fn tick(&mut self, traj: &dyn AirTrajectory, st: &AirState) -> Tick {
        let p = self.params;
        let r = traj.sample(self.t_ref);
        let e = [r.pos[0] - st.pos[0], r.pos[1] - st.pos[1], r.pos[2] - st.pos[2]];
        self.error = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
        // The reference waits for a late aircraft (full rate within `lag_free` metres of error, slowing to a tenth
        // over the next `lag_span` metres) and runs up to twice as fast to catch one that is ahead of it.
        let rv = (r.vel[0] * r.vel[0] + r.vel[1] * r.vel[1] + r.vel[2] * r.vel[2]).sqrt();
        let ahead = if rv > 0.5 { -(e[0] * r.vel[0] + e[1] * r.vel[1] + e[2] * r.vel[2]) / rv } else { 0.0 };
        let rate = if ahead > p.lag_free {
            1.0 + ((ahead - p.lag_free) / p.lag_span).min(1.0)
        } else {
            (1.0 - (self.error - p.lag_free) / p.lag_span).clamp(0.1, 1.0)
        };
        self.t_ref = (self.t_ref + p.dt * rate).min(traj.duration());

        // Horizontal cascade.
        let mut v_des = [r.vel[0] + p.pos_kp * e[0], r.vel[1] + p.pos_kp * e[1]];
        // Near the end (the last `brake_window` seconds of the path): no faster than a stop at the end allows,
        // so a path that ends abruptly at speed is not overshot.
        let a_max = G * crate::v2::tan(p.max_tilt);
        let mut v_lim = p.max_speed;
        if traj.duration() - self.t_ref <= p.brake_window {
            let end = traj.sample(traj.duration()).pos;
            let d = len([end[0] - st.pos[0], end[1] - st.pos[1]]);
            v_lim = v_lim.min((2.0 * 0.5 * a_max * d).sqrt());
        }
        let vl = len(v_des);
        if vl > v_lim {
            v_des = [v_des[0] * v_lim / vl, v_des[1] * v_lim / vl];
        }
        let mut a = [
            p.vel_kp * (v_des[0] - st.vel[0]) + p.drag * v_des[0],
            p.vel_kp * (v_des[1] - st.vel[1]) + p.drag * v_des[1],
        ];
        let al = len(a);
        if al > a_max {
            a = [a[0] * a_max / al, a[1] * a_max / al];
        }
        let f = dir(st.yaw);
        let right: V2 = [f[1], -f[0]];
        let (a_fwd, a_right) = (dot(a, f), dot(a, right));
        let pitch_des = (-atan(a_fwd / G)).clamp(-p.max_tilt, p.max_tilt);
        let roll_des = atan(a_right / G).clamp(-p.max_tilt, p.max_tilt);
        let pitch_ax = (p.att_kp * (pitch_des - st.pitch) / p.max_pitch_rate).clamp(-1.0, 1.0);
        let roll_ax = (p.att_kp * (roll_des - st.roll) / p.max_roll_rate).clamp(-1.0, 1.0);

        // Height.
        let vz_des = (r.vel[2] + p.z_kp * e[2]).clamp(-p.max_climb, p.max_climb);
        let az = p.vz_kp * (vz_des - st.vel[2]) + p.drag * vz_des + self.z_pid.step(e[2], p.dt);
        let tilt = cos(st.pitch) * cos(st.roll);
        let thrust = (G + az) / tilt.max(0.5);
        let collective = ((thrust - G) / p.collective_accel).clamp(-1.0, 1.0);

        // Heading.
        let yaw_des = match r.yaw {
            Some(y) => y,
            None if len(v_des) > 3.0 => atan2(v_des[1], v_des[0]),
            None => *self.hold_yaw.get_or_insert(st.yaw),
        };
        if len(v_des) > 3.0 || r.yaw.is_some() {
            self.hold_yaw = Some(yaw_des);
        }
        let yaw_ax = (-(p.yaw_kp * wrap_pi(yaw_des - st.yaw)) / p.max_yaw_rate).clamp(-1.0, 1.0);

        let speed = (v_des[0] * v_des[0] + v_des[1] * v_des[1] + vz_des * vz_des).sqrt();
        let md = if speed > 1e-6 { [v_des[0] / speed, v_des[1] / speed, vz_des / speed] } else { [0.0; 3] };
        let vs = (st.vel[0] * st.vel[0] + st.vel[1] * st.vel[1] + st.vel[2] * st.vel[2]).sqrt();
        let arrived = self.t_ref >= traj.duration() && self.error <= p.arrive && vs < 1.5;
        Tick {
            out: SteerOutput {
                controller: Controller::Helicopter,
                move_dir: [md[0] as f32, md[1] as f32, md[2] as f32],
                speed: speed as f32,
                look_yaw: yaw_des as f32,
                look_pitch: 0.0,
                throttle: collective as f32,
                pitch: pitch_ax as f32,
                roll: roll_ax as f32,
                yaw: yaw_ax as f32,
                ..SteerOutput::default()
            },
            status: if arrived { Status::Arrived } else { Status::Moving },
            replan: None,
        }
    }
}

/// A fixed-wing input model and tracking gains [E].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneParams {
    /// Pitch (flight path) rate at full pitch axis, rad/s.
    pub max_pitch_rate: f64,
    /// Roll rate at full roll axis, rad/s.
    pub max_roll_rate: f64,
    /// Bank limit, radians.
    pub max_bank: f64,
    /// Climb / dive angle limit, radians.
    pub max_climb_angle: f64,
    /// Speed with the throttle axis at 0, m/s.
    pub v_cruise: f64,
    /// Speed at full throttle, m/s.
    pub v_max: f64,
    /// Speed at throttle -1, m/s.
    pub v_min: f64,
    /// Speed response time constant, seconds.
    pub speed_tau: f64,
    /// L1 distance: `l1_time` seconds of speed ...
    pub l1_time: f64,
    /// ... at least this, metres.
    pub l1_min: f64,
    /// Roll gain, 1/s.
    pub roll_kp: f64,
    /// Pitch gain, 1/s.
    pub pitch_kp: f64,
    /// Speed gain (throttle per m/s).
    pub speed_kp: f64,
    /// Tick, seconds.
    pub dt: f64,
}

impl Default for PlaneParams {
    fn default() -> Self {
        Self {
            max_pitch_rate: 0.6,
            max_roll_rate: 2.0,
            max_bank: 1.0,
            max_climb_angle: 0.35,
            v_cruise: 60.0,
            v_max: 90.0,
            v_min: 40.0,
            speed_tau: 3.0,
            l1_time: 2.5,
            l1_min: 80.0,
            roll_kp: 3.0,
            pitch_kp: 2.0,
            speed_kp: 0.1,
            dt: 1.0 / 30.0,
        }
    }
}

/// Follows an [`AirTrajectory`] with a fixed-wing aircraft.
#[derive(Clone, Debug)]
pub struct PlaneTracker {
    /// Parameters.
    pub params: PlaneParams,
    t_ref: f64,
    /// Last distance to the nearest path point, metres.
    pub error: f64,
}

impl PlaneTracker {
    /// A tracker at the trajectory's start.
    pub fn new(params: PlaneParams) -> Self {
        Self { params, t_ref: 0.0, error: 0.0 }
    }

    /// The reference time (nearest path point), seconds.
    pub fn reference_time(&self) -> f64 {
        self.t_ref
    }

    /// One tick.
    pub fn tick(&mut self, traj: &dyn AirTrajectory, st: &AirState) -> Tick {
        let p = self.params;
        let d2 = |s: &AirSample| {
            let e = [s.pos[0] - st.pos[0], s.pos[1] - st.pos[1], s.pos[2] - st.pos[2]];
            e[0] * e[0] + e[1] * e[1] + e[2] * e[2]
        };
        // The nearest path time ahead of the last one (monotone, 5 s window, 0.1 s steps).
        let mut best = (d2(&traj.sample(self.t_ref)), self.t_ref);
        for k in 1..=50 {
            let t = (self.t_ref + 0.1 * k as f64).min(traj.duration());
            let d = d2(&traj.sample(t));
            if d < best.0 {
                best = (d, t);
            }
            if t >= traj.duration() {
                break;
            }
        }
        self.t_ref = best.1;
        self.error = best.0.sqrt();
        let v = (st.vel[0] * st.vel[0] + st.vel[1] * st.vel[1] + st.vel[2] * st.vel[2]).sqrt().max(1.0);
        let r = traj.sample(self.t_ref);
        let v_ref = len([r.vel[0], r.vel[1]]).hypot_det(r.vel[2]).max(p.v_min);
        let l1 = (p.l1_time * v).max(p.l1_min);
        let c = traj.sample(self.t_ref + l1 / v_ref);
        // Past the end: keep flying through the end point.
        let c_pos = if self.t_ref + l1 / v_ref > traj.duration() {
            let end = traj.sample(traj.duration());
            let back = traj.sample((traj.duration() - 1.0).max(0.0));
            let d = [end.pos[0] - back.pos[0], end.pos[1] - back.pos[1]];
            let dl = len(d).max(1e-6);
            let over = self.t_ref + l1 / v_ref - traj.duration();
            [end.pos[0] + d[0] / dl * over * v_ref, end.pos[1] + d[1] / dl * over * v_ref, end.pos[2]]
        } else {
            c.pos
        };

        // Lateral: L1.
        let to_c = [c_pos[0] - st.pos[0], c_pos[1] - st.pos[1]];
        let bearing = atan2(to_c[1], to_c[0]);
        let eta = wrap_pi(bearing - st.yaw).clamp(-crate::v2::HALF_PI, crate::v2::HALF_PI);
        let a_lat = 2.0 * v * v / l1 * crate::v2::sin(eta);
        // Roll right (+) turns right (yaw decreasing): a left carrot (eta > 0) wants a negative bank.
        let bank_des = (-atan(a_lat / G)).clamp(-p.max_bank, p.max_bank);
        let roll_ax = (p.roll_kp * (bank_des - st.roll) / p.max_roll_rate).clamp(-1.0, 1.0);

        // Vertical: flight path angle to the carrot's height plus the path's climb.
        let horiz = len(to_c).max(l1 * 0.5);
        let climb_ff = atan2(r.vel[2], len([r.vel[0], r.vel[1]]).max(1.0));
        let gamma_des = (atan((c_pos[2] - st.pos[2]) / horiz) + climb_ff).clamp(-p.max_climb_angle, p.max_climb_angle);
        let pitch_ax = (p.pitch_kp * (gamma_des - st.pitch) / p.max_pitch_rate).clamp(-1.0, 1.0);

        // Speed: the throttle position whose steady speed is v_ref, plus a correction.
        let base = if v_ref >= p.v_cruise {
            (v_ref - p.v_cruise) / (p.v_max - p.v_cruise).max(1e-6)
        } else {
            (v_ref - p.v_cruise) / (p.v_cruise - p.v_min).max(1e-6)
        };
        let throttle = (base + p.speed_kp * (v_ref - v)).clamp(-1.0, 1.0);

        let done = self.t_ref >= traj.duration() - 1e-9;
        let md = dir(bearing);
        Tick {
            out: SteerOutput {
                controller: Controller::FixedWing,
                move_dir: [md[0] as f32, md[1] as f32, 0.0],
                speed: v_ref as f32,
                look_yaw: bearing as f32,
                look_pitch: gamma_des as f32,
                throttle: throttle as f32,
                pitch: pitch_ax as f32,
                roll: roll_ax as f32,
                ..SteerOutput::default()
            },
            status: if done { Status::Arrived } else { Status::Moving },
            replan: None,
        }
    }
}

trait HypotDet {
    fn hypot_det(self, o: f64) -> f64;
}

impl HypotDet for f64 {
    /// `sqrt(a^2 + b^2)` with exactly rounded operations only (`f64::hypot` calls the C runtime).
    fn hypot_det(self, o: f64) -> f64 {
        (self * self + o * o).sqrt()
    }
}
