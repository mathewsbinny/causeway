//! causeway's steering (round CW10; docs/explanation/techniques.md 3.9 and 3.9.1).
//!
//! - **Infantry** ([`infantry`], [`crowd`]): CW3 paths followed with visibility shortcuts (surface raycasts),
//!   link traversals by waypoint kind (ladder: hold forward; jump: press jump; breach / door: wait), arrival,
//!   posture from polygon flags, re-plan triggers; ORCA ([`orca`]) against neighbours and against the navmesh's
//!   boundary edges near the agent (`World::boundary_segments`) as static obstacles.
//! - **Ground vehicles** ([`ground`]): CW6 trajectories tracked with pure pursuit and Stanley, segments split at
//!   cusps and pivots, a speed loop on the plan's speed profile, slow-or-stop for other movers.
//! - **Aircraft** ([`air`]): helicopter and fixed-wing trackers of any timed 3-D path ([`air::AirTrajectory`]).
//! - **Output** ([`output`]): one [`SteerOutput`] per agent per tick, in BFBC2 `EntryInputAction` terms (axes and
//!   buttons) plus nemesis's world-frame intent (move direction, speed, look angles).
//! - **Models** ([`sim`]): kinematic bodies that read the output for tests, benchmarks and nemesis-sim.
//!
//! No dependencies outside causeway; no `unsafe`; deterministic: only + - x / and sqrt in `f64` plus
//! `causeway_runtime::vehicle::fmath`'s trigonometry, so x86_64 and i686 hosts steer bit-identically. Gains and
//! input models are estimates [E] until the BFBC2 input response is identified in game (CW13).

pub mod air;
pub mod crowd;
pub mod ground;
pub mod infantry;
pub mod orca;
pub mod output;
pub mod sim;
pub mod v2;

pub use air::{
    AirSample, AirState, AirTrajectory, HeliParams, HeliTracker, Pid, PlaneParams, PlaneTracker, PoseTrack, TimedPose,
};
pub use crowd::{Crowd, CrowdParams};
pub use ground::{Chassis, GroundParams, GroundTracker, Lateral, VehicleState};
pub use infantry::{InfantryFollower, InfantryParams, Traversal};
pub use orca::{Neighbour, Orca, OrcaParams, Wall};
pub use output::{Buttons, Controller, Replan, Status, SteerOutput, Tick};

/// A vector in the world frame (Z up, metres).
pub type Vec3 = [f32; 3];

/// An agent's state as steering sees it (the nemesis bridge's shape).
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

/// Reciprocal collision avoidance without walls: the velocity closest to `pref_vel` that avoids `neighbours`
/// (each assumed to avoid too) over ORCA's default horizon, at most the agent's top speed. Neighbours are
/// identified by their index. The vertical component of `pref_vel` passes through (scaled with the speed limit).
/// For walls and many agents use [`Crowd`] or [`Orca::solve`].
pub fn avoid(me: &AgentKinematics, neighbours: &[AgentKinematics], pref_vel: Vec3) -> Vec3 {
    let nb: Vec<Neighbour> = neighbours
        .iter()
        .enumerate()
        .filter(|(_, n)| (n.pos[2] - me.pos[2]).abs() <= 1.5)
        .map(|(k, n)| Neighbour {
            id: k as u32,
            pos: [n.pos[0] as f64, n.pos[1] as f64],
            vel: [n.vel[0] as f64, n.vel[1] as f64],
            radius: n.radius as f64,
            responsibility: 0.5,
        })
        .collect();
    let s = (pref_vel[0] * pref_vel[0] + pref_vel[1] * pref_vel[1] + pref_vel[2] * pref_vel[2]).sqrt();
    let k = if me.max_speed > 0.0 && s > me.max_speed { me.max_speed / s } else { 1.0 };
    let pv = [(pref_vel[0] * k) as f64, (pref_vel[1] * k) as f64];
    let v = if nb.is_empty() {
        pv
    } else {
        let max = if me.max_speed > 0.0 { me.max_speed as f64 } else { 1e6 };
        Orca::new().solve(
            &OrcaParams::default(),
            [me.pos[0] as f64, me.pos[1] as f64],
            [me.vel[0] as f64, me.vel[1] as f64],
            me.radius as f64,
            max,
            pv,
            &nb,
            &[],
        )
    };
    [v[0] as f32, v[1] as f32, pref_vel[2] * k]
}

/// Pure-pursuit geometry for wheeled vehicles and boats (the full tracker is [`GroundTracker`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PurePursuit {
    /// Look-ahead distance, metres.
    pub lookahead: f32,
    /// Wheelbase (or pivot-to-rudder length), metres.
    pub wheelbase: f32,
}

impl PurePursuit {
    /// Steering curvature (1/m) towards a target point in the vehicle frame (x forward, y left): `2 y / d^2`.
    pub fn curvature(&self, target_local: [f32; 2]) -> f32 {
        let d2 = target_local[0] * target_local[0] + target_local[1] * target_local[1];
        if d2 <= f32::EPSILON { 0.0 } else { 2.0 * target_local[1] / d2 }
    }

    /// The steering angle (radians, left positive) for that curvature: `atan(L k)`.
    pub fn steer_angle(&self, target_local: [f32; 2]) -> f32 {
        v2::atan(self.wheelbase as f64 * self.curvature(target_local) as f64) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bridge_api() {
        let me = AgentKinematics { max_speed: 2.0, ..Default::default() };
        assert_eq!(avoid(&me, &[], [3.0, 4.0, 0.0]), [1.2, 1.6, 0.0]);
        let p = PurePursuit { lookahead: 5.0, wheelbase: 2.5 };
        assert_eq!(p.curvature([0.0, 0.0]), 0.0);
        assert!((p.curvature([3.0, 4.0]) - 0.32).abs() < 1e-6);
        assert!((p.steer_angle([3.0, 4.0]) - (causeway_runtime::vehicle::fmath::atan(0.8) as f32)).abs() < 1e-6);
        // A neighbour straight ahead, coming closer: the agent turns away.
        let other = AgentKinematics { pos: [1.5, 0.05, 0.0], vel: [-1.0, 0.0, 0.0], radius: 0.4, max_speed: 2.0 };
        let me = AgentKinematics { radius: 0.4, vel: [1.0, 0.0, 0.0], ..me };
        let v = avoid(&me, &[other], [1.0, 0.0, 0.0]);
        assert!(v[1] < -0.05, "{v:?}");
    }
}
