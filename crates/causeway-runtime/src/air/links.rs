//! Links between the air layer and the ground mesh (docs/explanation/techniques.md 3.7.1, 3.8): parachute drops (from
//! the baked drop zones, or from any point in flight with a drift cone) and helicopter pickup / drop-off points
//! (landing spots within walking reach of the foot class's mesh).
//!
//! A parachute link behaves like an off-mesh link of kind [`LinkKind::Parachute`]: [`ParachuteLink::waypoints`]
//! gives the `LinkStart` (the exit point in the air) and `LinkEnd` (the landing point on the ground mesh) waypoints a
//! funnel would emit, and [`ParachuteLink::then`] prepends them to the ground leg's path, so a follower treats the
//! jump like any other link traversal (round CW3's note for CW8).

use causeway_format::air::AirSpot;
use causeway_format::nav::LinkKind;

use super::field::AirField;
use crate::{AgentClassId, NavPoint, Path, Waypoint, WaypointKind, World};

/// Parachute descent rate, m/s (5 [E]).
pub const DESCENT_RATE: f64 = 5.0;
/// Horizontal drift per metre of fall for a jump from an arbitrary point (0.3 [E]): the drift cone.
pub const DRIFT_PER_M: f64 = 0.3;

/// A parachute drop from the air layer onto the ground mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParachuteLink {
    /// The drop zone's index in the class's drops, or `u32::MAX` for a jump from an arbitrary point.
    pub drop: u32,
    /// The link's reference (the drop zone's seed id; `u32::MAX` for an arbitrary jump).
    pub reference: u32,
    /// The exit point in the air.
    pub air: [f32; 3],
    /// Where the jumper lands on the foot class's mesh.
    pub ground: NavPoint,
    /// Drift radius allowed around the landing point, metres.
    pub drift: f32,
    /// Time from the exit to the ground, seconds.
    pub fall_s: f32,
}

impl ParachuteLink {
    /// The link's two waypoints: `LinkStart` at the exit point, `LinkEnd` on the ground.
    pub fn waypoints(&self) -> [Waypoint; 2] {
        let kind = LinkKind::Parachute;
        let reference = self.reference;
        [
            Waypoint { pos: self.air, kind: WaypointKind::LinkStart { kind, reference } },
            Waypoint { pos: self.ground.pos, kind: WaypointKind::LinkEnd { kind, reference } },
        ]
    }

    /// The whole drop as one waypoint list: the link, then the ground leg from the landing point (its first
    /// point, the landing point again, dropped).
    pub fn then(&self, ground_leg: &Path) -> Vec<Waypoint> {
        let mut out = self.waypoints().to_vec();
        out.extend(ground_leg.points.iter().skip(1).copied());
        out
    }
}

fn to32(p: [f64; 3]) -> [f32; 3] {
    p.map(|v| v as f32)
}

/// The parachute links of an air class's drop zones onto the foot class's mesh: each zone's ground point snapped
/// onto the mesh within the drift radius (zones with no mesh there are left out), the exit at the zone's exit
/// height or the flight floor, whichever is higher (never above the ceiling).
pub fn parachute_links(world: &World<'_>, field: &AirField<'_>, foot: AgentClassId) -> Vec<ParachuteLink> {
    let mut out = Vec::new();
    for (i, d) in field.drops.iter().enumerate() {
        let g = d.ground.map(|v| v as f64 / 1000.0);
        let r = d.radius_mm as f32 / 1000.0;
        let Ok(np) = world.nearest_in(foot, to32(g), [r, r, r.max(10.0)]) else { continue };
        let (x, y) = (np.pos[0] as f64, np.pos[1] as f64);
        let z = (np.pos[2] as f64 + d.exit_agl_mm as f64 / 1000.0).max(field.floor_z(x, y)).min(field.ceiling());
        if !z.is_finite() {
            continue;
        }
        out.push(ParachuteLink {
            drop: i as u32,
            reference: d.id,
            air: to32([x, y, z]),
            ground: np,
            drift: r,
            fall_s: ((z - np.pos[2] as f64) / DESCENT_RATE) as f32,
        });
    }
    out
}

/// A jump from any point in flight: the landing point is the foot mesh's nearest point under it within the drift
/// cone (`DRIFT_PER_M` x the height over the highest solid below); `None` over water or with no mesh in reach.
pub fn parachute_at(
    world: &World<'_>,
    field: &AirField<'_>,
    foot: AgentClassId,
    air: [f64; 3],
) -> Option<ParachuteLink> {
    let top = field.top_z(air[0], air[1])?;
    let (gx, gy) = field.cell_of(air[0], air[1])?;
    if field.flags(gx, gy) & causeway_format::air::CELL_WATER != 0 || air[2] <= top {
        return None;
    }
    let drift = ((air[2] - top) * DRIFT_PER_M).max(2.0) as f32;
    let probe = [air[0], air[1], top];
    let np = world.nearest_in(foot, to32(probe), [drift, drift, 10.0]).ok()?;
    Some(ParachuteLink {
        drop: u32::MAX,
        reference: u32::MAX,
        air: to32(air),
        ground: np,
        drift,
        fall_s: ((air[2] - np.pos[2] as f64) / DESCENT_RATE) as f32,
    })
}

/// A helicopter pickup / drop-off point: a landing spot and the foot mesh point beside it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PickupPoint {
    /// The spot's index in the class's spots.
    pub spot: u32,
    /// The spot.
    pub at: AirSpot,
    /// The nearest point of the foot class's mesh.
    pub ground: NavPoint,
    /// Plan distance from the touchdown point to it, metres.
    pub walk_m: f32,
}

/// The landing spots of a helicopter class that have the foot class's mesh within `reach` metres.
pub fn pickup_points(world: &World<'_>, field: &AirField<'_>, foot: AgentClassId, reach: f32) -> Vec<PickupPoint> {
    let mut out = Vec::new();
    for (i, s) in field.spots.iter().enumerate() {
        let p = s.pos.map(|v| v as f32 / 1000.0);
        let Ok(np) = world.nearest_in(foot, p, [reach, reach, 5.0]) else { continue };
        let walk = ((np.pos[0] - p[0]) * (np.pos[0] - p[0]) + (np.pos[1] - p[1]) * (np.pos[1] - p[1])).sqrt();
        out.push(PickupPoint { spot: i as u32, at: *s, ground: np, walk_m: walk });
    }
    out
}
