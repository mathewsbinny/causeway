//! Simple kinematic models that consume [`SteerOutput`] the way the game would (for tests, benchmarks and
//! nemesis-sim scenarios in CW12): an infantry body moving on the navmesh (surface raycasts, sliding along walls,
//! links traversed in a straight line), a kinematic bicycle, a skid-steer (tracked) model, a helicopter and a
//! coordinated-turn fixed-wing model. They read the axes with the same sign conventions and input-model
//! parameters as the controllers; they are not BFBC2's physics (CW13 identifies that).

use causeway_format::nav::LinkKind;
use causeway_runtime::{AgentClassId, CostModel, NavPoint, World};

use crate::air::{AirState, G, HeliParams, PlaneParams};
use crate::ground::VehicleState;
use crate::infantry::Traversal;
use crate::output::{Buttons, SteerOutput};
use crate::v2::{V2, clamp_len, cos, dir, dot, len, sin, sub, tan};

/// An infantry body on the navmesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InfantryBody {
    /// Position on the surface.
    pub pos: [f64; 3],
    /// Plan velocity.
    pub vel: V2,
    /// Its polygon.
    pub nav: Option<NavPoint>,
    /// Acceleration limit, m/s^2.
    pub accel: f64,
    /// Ladder climbing speed, m/s.
    pub ladder_speed: f64,
    /// Jump / drop / breach traversal speed, m/s.
    pub link_speed: f64,
}

impl InfantryBody {
    /// A body at `pos`.
    pub fn new(pos: [f64; 3]) -> Self {
        Self { pos, vel: [0.0, 0.0], nav: None, accel: 30.0, ladder_speed: 2.0, link_speed: 4.0 }
    }

    /// Move one tick under `out`; `tr` is the follower's traversal (links move in a straight 3-D line).
    pub fn step(
        &mut self,
        w: &World<'_>,
        class: AgentClassId,
        cost: &dyn CostModel,
        out: &SteerOutput,
        tr: Option<Traversal>,
        dt: f64,
    ) {
        let f32p = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        if let Some(t) = tr.filter(|t| t.active) {
            let go = match t.kind {
                LinkKind::Ladder => out.throttle > 0.5,
                LinkKind::JumpUp => out.buttons.contains(Buttons::JUMP) || self.pos[2] > t.from[2] + 0.05,
                _ => true,
            };
            if go {
                let speed = if t.kind == LinkKind::Ladder { self.ladder_speed } else { self.link_speed };
                let d = [t.to[0] - self.pos[0], t.to[1] - self.pos[1], t.to[2] - self.pos[2]];
                let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                let step = speed * dt;
                let k = if l <= step { 1.0 } else { step / l };
                self.pos = [self.pos[0] + d[0] * k, self.pos[1] + d[1] * k, self.pos[2] + d[2] * k];
                self.vel = [d[0] * k / dt, d[1] * k / dt];
                self.nav = w.nearest_in(class, f32p(self.pos), [0.6, 0.6, 0.6]).ok();
                return;
            }
        }
        let want = [out.move_dir[0] as f64 * out.speed as f64, out.move_dir[1] as f64 * out.speed as f64];
        let dv = clamp_len(sub(want, self.vel), self.accel * dt);
        self.vel = [self.vel[0] + dv[0], self.vel[1] + dv[1]];
        // Stand on the mesh (the engine's collision keeps a body there): snap to the nearest surface point.
        self.nav = w.nearest_in(class, f32p(self.pos), [1.0, 1.0, 1.5]).ok();
        let Some(nav) = self.nav else { return };
        let start = self.pos;
        self.pos = [nav.pos[0] as f64, nav.pos[1] as f64, nav.pos[2] as f64];
        let mut from = nav;
        let mut mv = [self.vel[0] * dt, self.vel[1] * dt];
        // Up to two raycasts: the move, then the slide along the wall it hit.
        for _ in 0..2 {
            let l = len(mv);
            if l < 1e-6 {
                break;
            }
            let to = [from.pos[0] + mv[0] as f32, from.pos[1] + mv[1] as f32, from.pos[2]];
            let Ok(h) = w.raycast(from, to, cost) else { break };
            let poly = *h.polys.last().unwrap_or(&from.poly);
            if !h.hit {
                self.pos = [h.pos[0] as f64, h.pos[1] as f64, h.pos[2] as f64];
                from = NavPoint { pos: h.pos, poly };
                break;
            }
            // Stop 5 mm short of the wall, then slide the rest along it.
            let t = ((h.t as f64 * l - 0.005) / l).max(0.0);
            let p = [from.pos[0] as f64 + mv[0] * t, from.pos[1] as f64 + mv[1] * t];
            let z = h.pos[2] as f64;
            self.pos = [p[0], p[1], z];
            from = NavPoint { pos: f32p(self.pos), poly };
            let n = [h.normal[0] as f64, h.normal[1] as f64];
            let rest = [mv[0] * (1.0 - t), mv[1] * (1.0 - t)];
            let dn = dot(rest, n);
            mv = [rest[0] - n[0] * dn, rest[1] - n[1] * dn];
        }
        self.nav = w.nearest_in(class, f32p(self.pos), [0.5, 0.5, 1.0]).ok().or(Some(from));
        self.vel = [(self.pos[0] - start[0]) / dt, (self.pos[1] - start[1]) / dt];
    }
}

/// A kinematic bicycle (front-wheel steering) reading throttle / brake / steer (`EiaYaw`, +1 right).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bicycle {
    /// State (reference point = the rear axle).
    pub st: VehicleState,
    /// Wheelbase, metres.
    pub wheelbase: f64,
    /// Steering lock, radians.
    pub max_steer: f64,
    /// Steering slew rate, rad/s.
    pub steer_rate: f64,
    /// Full-throttle acceleration, m/s^2.
    pub accel: f64,
    /// Full-brake deceleration, m/s^2.
    pub decel: f64,
    /// Rolling drag, m/s^2.
    pub drag: f64,
    /// Top speed, m/s.
    pub v_max: f64,
    /// Top reverse speed, m/s.
    pub v_reverse: f64,
    /// Current steering angle (left positive), radians.
    pub delta: f64,
}

impl Bicycle {
    /// A bicycle matching a wheeled tracker preset.
    pub fn new(
        st: VehicleState,
        wheelbase: f64,
        max_steer: f64,
        accel: f64,
        decel: f64,
        v_max: f64,
        v_rev: f64,
    ) -> Self {
        Self { st, wheelbase, max_steer, steer_rate: 2.5, accel, decel, drag: 0.3, v_max, v_reverse: v_rev, delta: 0.0 }
    }

    /// One tick.
    pub fn step(&mut self, out: &SteerOutput, dt: f64) {
        let cmd = -(out.yaw as f64) * self.max_steer;
        let ds = (cmd - self.delta).clamp(-self.steer_rate * dt, self.steer_rate * dt);
        self.delta += ds;
        self.st.speed =
            longitudinal(self.st.speed, out, self.accel, self.decel, self.drag, self.v_max, self.v_reverse, dt);
        let v = self.st.speed;
        self.st.yaw = crate::v2::wrap_pi(self.st.yaw + v / self.wheelbase * tan(self.delta) * dt);
        let h = dir(self.st.yaw);
        self.st.pos = [self.st.pos[0] + h[0] * v * dt, self.st.pos[1] + h[1] * v * dt, self.st.pos[2]];
    }
}

/// A skid-steer (tracked) model: steer sets the yaw rate, blending from the pivot rate standing to the moving
/// rate at 2 m/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tracked {
    /// State.
    pub st: VehicleState,
    /// Yaw rate at full steer moving, rad/s.
    pub max_yaw_rate: f64,
    /// Yaw rate at full steer standing, rad/s.
    pub pivot_rate: f64,
    /// Full-throttle acceleration, m/s^2.
    pub accel: f64,
    /// Full-brake deceleration, m/s^2.
    pub decel: f64,
    /// Rolling drag, m/s^2.
    pub drag: f64,
    /// Top speed, m/s.
    pub v_max: f64,
    /// Top reverse speed, m/s.
    pub v_reverse: f64,
}

impl Tracked {
    /// One tick.
    pub fn step(&mut self, out: &SteerOutput, dt: f64) {
        self.st.speed =
            longitudinal(self.st.speed, out, self.accel, self.decel, self.drag, self.v_max, self.v_reverse, dt);
        let k = (self.st.speed.abs() / 2.0).min(1.0);
        let rate = self.pivot_rate + (self.max_yaw_rate - self.pivot_rate) * k;
        self.st.yaw = crate::v2::wrap_pi(self.st.yaw - out.yaw as f64 * rate * dt);
        let h = dir(self.st.yaw);
        let v = self.st.speed;
        self.st.pos = [self.st.pos[0] + h[0] * v * dt, self.st.pos[1] + h[1] * v * dt, self.st.pos[2]];
    }
}

#[allow(clippy::too_many_arguments)]
fn longitudinal(v: f64, out: &SteerOutput, accel: f64, decel: f64, drag: f64, v_max: f64, v_rev: f64, dt: f64) -> f64 {
    let thr = out.throttle as f64;
    let brake = out.brake as f64;
    let mut nv = v + thr * accel * dt;
    // Brake and drag act against the motion and stop at zero.
    let resist = (brake * decel + if thr.abs() < 1e-6 { drag } else { 0.0 }) * dt;
    if nv > 0.0 {
        nv = (nv - resist).max(0.0);
    } else if nv < 0.0 {
        nv = (nv + resist).min(0.0);
    }
    nv.clamp(-v_rev, v_max)
}

/// A helicopter: pitch / roll / yaw axes are rates, collective adds thrust; thrust along the rotor axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeliModel {
    /// State.
    pub st: AirState,
    /// The input model (shared with the tracker).
    pub params: HeliParams,
}

impl HeliModel {
    /// One tick.
    pub fn step(&mut self, out: &SteerOutput, dt: f64) {
        let p = self.params;
        let s = &mut self.st;
        s.pitch = (s.pitch + out.pitch as f64 * p.max_pitch_rate * dt).clamp(-0.8, 0.8);
        s.roll = (s.roll + out.roll as f64 * p.max_roll_rate * dt).clamp(-0.8, 0.8);
        s.yaw = crate::v2::wrap_pi(s.yaw - out.yaw as f64 * p.max_yaw_rate * dt);
        let thrust = G + out.throttle as f64 * p.collective_accel;
        let f = dir(s.yaw);
        let r = [f[1], -f[0]];
        let a_fwd = -thrust * sin(s.pitch);
        let a_right = thrust * sin(s.roll) * cos(s.pitch);
        let a = [
            f[0] * a_fwd + r[0] * a_right - p.drag * s.vel[0],
            f[1] * a_fwd + r[1] * a_right - p.drag * s.vel[1],
            thrust * cos(s.pitch) * cos(s.roll) - G - p.drag * s.vel[2],
        ];
        for k in 0..3 {
            s.vel[k] += a[k] * dt;
            s.pos[k] += s.vel[k] * dt;
        }
    }
}

/// A fixed-wing aircraft: coordinated turns (`yaw rate = -g tan(roll) / V`), pitch axis sets the flight path
/// angle's rate, throttle sets the speed the aircraft settles at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneModel {
    /// State (pitch = flight path angle).
    pub st: AirState,
    /// Airspeed, m/s.
    pub speed: f64,
    /// The input model (shared with the tracker).
    pub params: PlaneParams,
}

impl PlaneModel {
    /// One tick.
    pub fn step(&mut self, out: &SteerOutput, dt: f64) {
        let p = self.params;
        let s = &mut self.st;
        s.roll = (s.roll + out.roll as f64 * p.max_roll_rate * dt).clamp(-1.3, 1.3);
        s.pitch = (s.pitch + out.pitch as f64 * p.max_pitch_rate * dt).clamp(-0.7, 0.7);
        let thr = out.throttle as f64;
        let v_tgt = if thr >= 0.0 {
            p.v_cruise + thr * (p.v_max - p.v_cruise)
        } else {
            p.v_cruise + thr * (p.v_cruise - p.v_min)
        };
        self.speed = (self.speed + ((v_tgt - self.speed) / p.speed_tau - G * sin(s.pitch) * 0.2) * dt).max(10.0);
        s.yaw = crate::v2::wrap_pi(s.yaw - G * tan(s.roll) / self.speed * dt);
        let h = dir(s.yaw);
        let (cg, sg) = (cos(s.pitch), sin(s.pitch));
        s.vel = [h[0] * cg * self.speed, h[1] * cg * self.speed, sg * self.speed];
        for k in 0..3 {
            s.pos[k] += s.vel[k] * dt;
        }
    }
}
