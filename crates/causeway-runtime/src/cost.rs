//! Cost overlays: how a class (or one agent) weighs polygons and links (docs/explanation/integration.md 2.4,
//! `CostOverlay`). Costs are integers, millimetres times a per-mille factor, so searches are deterministic.

use crate::PolyRef;
use causeway_format::common::{AgentClass, Domain};
use causeway_format::nav::{AREA_GROUND, AREA_SHALLOW, AREA_WALK_ONLY, LinkKind, POLY_CROUCH, POLY_PRONE, POLY_STAND};

/// Weighs polygons and off-mesh links for a search.
pub trait CostModel {
    /// The cost factor (per mille of the distance) of moving across a polygon, `None` if it may not be entered.
    fn poly(&self, area: u8, flags: u16, part: u16) -> Option<u32>;
    /// The cost of traversing a link of `len_mm` millimetres, `None` if the link may not be used.
    fn link(&self, kind: LinkKind, reference: u32, len_mm: u64) -> Option<u64>;
    /// A lower bound of every polygon factor (the A* heuristic multiplies the straight distance by it).
    fn min_factor(&self) -> u32;
    /// The factor of one polygon (round CW11): per-polygon overlays such as the tactical layer's danger cost
    /// (`tact::DangerCost`) override this; by default the factor of its area, flags and part. Searches call this,
    /// so an override must stay at or above [`Self::min_factor`].
    fn poly_at(&self, poly: PolyRef, area: u8, flags: u16, part: u16) -> Option<u32> {
        let _ = poly;
        self.poly(area, flags, part)
    }
}

/// The default overlay: a factor per area id and per posture, a factor and a fixed cost per link kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AreaCosts {
    /// Factor per area id (index = area id, 0..8); 0 = impassable.
    pub area: [u32; 8],
    /// Factor per posture: stand, crouch, prone (multiplied with the area factor, / 1000); 0 = not allowed.
    pub posture: [u32; 3],
    /// Factor per link kind (index = kind byte, 0..8) on the link's length; 0 = not allowed.
    pub link: [u32; 8],
    /// Fixed cost per link kind, millimetre-equivalents (time to mount a ladder, open a door ...).
    pub link_fixed: [u32; 8],
}

impl AreaCosts {
    /// Everything at factor 1000 (plain distance), every link allowed without a fixed cost.
    pub const UNIFORM: Self = Self { area: [1000; 8], posture: [1000; 3], link: [1000; 8], link_fixed: [0; 8] };

    /// The class's default costs: shallow water slower (infantry wade at half speed, vehicles ford at two
    /// thirds), crouched passages 1.5x, prone 3x; foot classes climb ladders at a third of their speed plus 2 s
    /// to mount, jump and drop with a 1 s penalty, cross an opened breach (rubble) at two thirds of their speed; vehicles use no links. Times
    /// become distances at the class's speed. [E]: estimates until CW14 measures bots.
    pub fn for_class(c: &AgentClass) -> Self {
        let foot = Domain::from_u8(c.domain) == Some(Domain::Foot);
        let speed = c.speed_mmps.max(1) as u64;
        let secs = |s: u64| (s * speed).min(u32::MAX as u64) as u32;
        let mut area = [0u32; 8];
        area[AREA_GROUND as usize] = 1000;
        area[AREA_WALK_ONLY as usize] = if foot { 1000 } else { 0 };
        area[AREA_SHALLOW as usize] = if foot { 2000 } else { 1500 };
        let mut link = [0u32; 8];
        let mut link_fixed = [0u32; 8];
        if foot {
            for (k, f, fixed) in [
                (LinkKind::Ladder, 3000, secs(2)),
                (LinkKind::JumpUp, 1000, secs(1)),
                (LinkKind::Drop, 1000, secs(1)),
                (LinkKind::Breach, 1500, 0),
                (LinkKind::Door, 1000, secs(1)),
            ] {
                link[k as usize] = f;
                link_fixed[k as usize] = fixed;
            }
        }
        Self { area, posture: [1000, 1500, 3000], link, link_fixed }
    }
}

impl CostModel for AreaCosts {
    fn poly(&self, area: u8, flags: u16, _part: u16) -> Option<u32> {
        let a = *self.area.get(area as usize)?;
        let p = if flags & POLY_STAND != 0 {
            self.posture[0]
        } else if flags & POLY_CROUCH != 0 {
            self.posture[1]
        } else if flags & POLY_PRONE != 0 {
            self.posture[2]
        } else {
            self.posture[0]
        };
        let f = (a as u64 * p as u64 / 1000) as u32;
        (a != 0 && p != 0).then_some(f.max(1))
    }

    fn link(&self, kind: LinkKind, _reference: u32, len_mm: u64) -> Option<u64> {
        let f = self.link[kind as usize];
        (f != 0).then(|| len_mm * f as u64 / 1000 + self.link_fixed[kind as usize] as u64)
    }

    fn min_factor(&self) -> u32 {
        let a = self.area.iter().filter(|&&x| x != 0).min().copied().unwrap_or(1000);
        let p = self.posture.iter().filter(|&&x| x != 0).min().copied().unwrap_or(1000);
        ((a as u64 * p as u64 / 1000) as u32).max(1)
    }
}
