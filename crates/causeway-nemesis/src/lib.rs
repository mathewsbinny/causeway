//! The bridge between causeway and the nemesis bot framework (round CW12; API stubs since CW1).
//!
//! Dependencies run one way (docs/02-integration.md 2.1): this crate knows both causeway and nemesis; nemesis never
//! depends on causeway. Until nemesis-nav grows the `NavWorld` trait (a nemesis round approved by the user,
//! docs/05-plan.md 5.6), the bridge offers the shape of today's `nemesis_nav::NavBackend` (points in, points out)
//! so battlefield-opfor can switch from its flat grid as soon as the queries exist (CW3). The nemesis crates join
//! as dependencies in CW12.

use causeway_runtime::{AgentClassId, Vec3, World};

/// causeway's world seen through nemesis's single-domain navigation interface.
pub struct Bridge<'w, 'a> {
    world: &'w World<'a>,
    class: AgentClassId,
}

impl<'w, 'a> Bridge<'w, 'a> {
    /// A bridge answering for one agent class.
    pub fn new(world: &'w World<'a>, class: AgentClassId) -> Self {
        Self { world, class }
    }

    /// `NavBackend::is_traversable`: is there navmesh within 1 m of `p`?
    pub fn is_traversable(&self, p: Vec3) -> bool {
        self.world.nearest(self.class, p, 1.0).is_ok()
    }

    /// `NavBackend::find_path`: a polyline from `from` to `to` (start and goal snapped onto the mesh within 4 m),
    /// `None` when there is no route.
    pub fn find_path(&self, from: Vec3, to: Vec3) -> Option<Vec<Vec3>> {
        self.world.find_path(self.class, from, to).ok().map(|p| p.positions())
    }

    /// Steering for an agent of this class (forwarded to causeway-steer).
    pub fn avoid(
        &self,
        me: &causeway_steer::AgentKinematics,
        neighbours: &[causeway_steer::AgentKinematics],
        pref_vel: Vec3,
    ) -> Vec3 {
        causeway_steer::avoid(me, neighbours, pref_vel)
    }
}
