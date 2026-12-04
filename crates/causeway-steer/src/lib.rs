//! causeway's steering (round CW10; API stubs since CW1).
//!
//! Planned (docs/03-techniques.md 3.9): ORCA with navmesh edges as static obstacles for infantry, pure pursuit /
//! Stanley tracking for ground vehicles and boats with slow-or-stop velocity-obstacle checks, and trajectory
//! tracking for aircraft. Outputs are desired velocities or poses; turning them into engine input axes is the
//! host's calibration (docs/02-integration.md 2.8).

/// A vector in the world frame (Z up, metres).
pub type Vec3 = [f32; 3];

/// An agent's state as steering sees it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AgentKinematics {
    /// Position.
    pub pos: Vec3,
    /// Velocity, m/s.
    pub vel: Vec3,
    /// Radius, metres.
    pub radius: f32,
    /// Top speed, m/s.
    pub max_speed: f32,
}

/// Reciprocal collision avoidance: the velocity closest to `pref_vel` that avoids `neighbours` over the time
/// horizon. Stub until CW10: returns `pref_vel` clamped to the agent's top speed.
pub fn avoid(me: &AgentKinematics, _neighbours: &[AgentKinematics], pref_vel: Vec3) -> Vec3 {
    let s = (pref_vel[0] * pref_vel[0] + pref_vel[1] * pref_vel[1] + pref_vel[2] * pref_vel[2]).sqrt();
    if me.max_speed > 0.0 && s > me.max_speed {
        let k = me.max_speed / s;
        return [pref_vel[0] * k, pref_vel[1] * k, pref_vel[2] * k];
    }
    pref_vel
}

/// Pure-pursuit path tracking for wheeled vehicles and boats (CW10).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PurePursuit {
    /// Look-ahead distance, metres.
    pub lookahead: f32,
    /// Wheelbase (or pivot-to-rudder length), metres.
    pub wheelbase: f32,
}

impl PurePursuit {
    /// Steering curvature (1/m) towards a target point in the vehicle frame (x forward, y left). Implemented in CW10;
    /// the geometric formula is already exact: `2 y / d^2`.
    pub fn curvature(&self, target_local: [f32; 2]) -> f32 {
        let d2 = target_local[0] * target_local[0] + target_local[1] * target_local[1];
        if d2 <= f32::EPSILON { 0.0 } else { 2.0 * target_local[1] / d2 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stubs() {
        let me = AgentKinematics { max_speed: 2.0, ..Default::default() };
        assert_eq!(avoid(&me, &[], [3.0, 4.0, 0.0]), [1.2, 1.6, 0.0]);
        let p = PurePursuit { lookahead: 5.0, wheelbase: 2.5 };
        assert_eq!(p.curvature([0.0, 0.0]), 0.0);
        assert!((p.curvature([3.0, 4.0]) - 0.32).abs() < 1e-6);
    }
}
