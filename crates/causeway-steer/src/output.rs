//! The per-tick steering output: what an agent should press this tick, in BFBC2's input terms
//! (docs/explanation/techniques.md 3.9.1, for rounds CW12 / CW13).
//!
//! BFBC2 drives every seat through one `EntryInputState`: analog axes indexed by the `EntryInputAction` enum and
//! digital actions by the same enum (indices verified in battlefield-opfor's host from the game's type info, build
//! 795745). The same axes mean different things per seat, so [`SteerOutput`] names them by their BFBC2 action and
//! documents the meaning per controller:
//!
//! | field | EIA index | on foot | ground vehicle | helicopter | fixed wing |
//! |---|---|---|---|---|---|
//! | `throttle` | 0 `EiaThrottle` | move forward (+) / back | throttle (+), reverse (-) | collective, climb (+) | throttle |
//! | `strafe` | 1 `EiaStrafe` | move right (+) / left | - | - | - |
//! | `brake` | 2 `EiaBrake` | - | brake 0..1 | - | air brake 0..1 |
//! | `yaw` | 4 `EiaYaw` | (look: see `look_yaw`) | steer right (+) | pedals, yaw right (+) | rudder right (+) |
//! | `pitch` | 5 `EiaPitch` | (look: see `look_pitch`) | - | nose up (+) | nose up (+) |
//! | `roll` | 6 `EiaRoll` | - | - | roll right (+) | roll right (+) |
//!
//! Signs: "+ = right / up" is nemesis's `VehicleControlAxes` convention (steer +1 = right) and the convention the
//! host passes to the game today; whether the game reads `EiaYaw` +1 as right and `EiaPitch` +1 as nose up is
//! identified in game in CW13 (until then [E]). On foot, the host sets the aim directly
//! (`setAuthoritativeAim`), so `look_yaw` / `look_pitch` are absolute world angles, and `throttle` / `strafe` are the
//! move direction in the frame of `look_yaw`.

/// BFBC2 `EntryInputAction` indices used here (build 795745; battlefield-opfor `opfor_nemesis.rs`).
pub mod eia {
    /// `EiaThrottle` (analog).
    pub const THROTTLE: usize = 0;
    /// `EiaStrafe` (analog).
    pub const STRAFE: usize = 1;
    /// `EiaBrake` (analog).
    pub const BRAKE: usize = 2;
    /// `EiaYaw` (analog).
    pub const YAW: usize = 4;
    /// `EiaPitch` (analog).
    pub const PITCH: usize = 5;
    /// `EiaRoll` (analog).
    pub const ROLL: usize = 6;
    /// `EiaJump` (digital).
    pub const JUMP: i32 = 15;
    /// `EiaChangePose` (digital: crouch / stand toggle in the game; the host turns the held `CROUCH` into presses).
    pub const CHANGE_POSE: i32 = 26;
    /// `EiaInteract` (digital: doors, ladders' use key where a level needs it).
    pub const INTERACT: i32 = 27;
    /// `EiaToggleParachute` (digital).
    pub const TOGGLE_PARACHUTE: i32 = 28;
    /// `EiaSprint` (digital).
    pub const SPRINT: i32 = 31;
}

/// Digital actions, held for the tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Buttons(pub u32);

impl Buttons {
    /// Nothing pressed.
    pub const NONE: Self = Self(0);
    /// Jump (`EiaJump`; nemesis `ActionFlags::JUMP`).
    pub const JUMP: Self = Self(1);
    /// Crouch held (`EiaChangePose`; nemesis `CROUCH`).
    pub const CROUCH: Self = Self(1 << 1);
    /// Prone held (nemesis `PRONE`; BFBC2 has no prone: the host maps it to crouch).
    pub const PRONE: Self = Self(1 << 2);
    /// Sprint (`EiaSprint`; nemesis `SPRINT`).
    pub const SPRINT: Self = Self(1 << 3);
    /// Interact / use (`EiaInteract`; nemesis `INTERACT`).
    pub const INTERACT: Self = Self(1 << 4);
    /// Parachute (`EiaToggleParachute`; nemesis `DEPLOY_CHUTE`).
    pub const PARACHUTE: Self = Self(1 << 5);

    /// Whether every bit of `o` is set.
    pub const fn contains(self, o: Self) -> bool {
        self.0 & o.0 == o.0
    }
    /// With `o` set.
    pub const fn with(self, o: Self) -> Self {
        Self(self.0 | o.0)
    }
    /// The BFBC2 `EntryInputAction` indices held (prone maps to change-pose).
    pub fn eia(self) -> impl Iterator<Item = i32> {
        [
            (Self::JUMP, eia::JUMP),
            (Self::CROUCH, eia::CHANGE_POSE),
            (Self::PRONE, eia::CHANGE_POSE),
            (Self::SPRINT, eia::SPRINT),
            (Self::INTERACT, eia::INTERACT),
            (Self::PARACHUTE, eia::TOGGLE_PARACHUTE),
        ]
        .into_iter()
        .filter(move |&(b, _)| self.contains(b))
        .map(|(_, i)| i)
        .scan(-1, |last, i| {
            // CROUCH and PRONE share one action: report it once.
            let dup = *last == i;
            *last = i;
            Some(if dup { None } else { Some(i) })
        })
        .flatten()
    }
}

/// Which controller produced an output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Controller {
    /// Nothing (idle output).
    #[default]
    Idle,
    /// On foot.
    Infantry,
    /// Wheeled or tracked ground vehicle.
    Ground,
    /// Helicopter.
    Helicopter,
    /// Fixed wing.
    FixedWing,
}

/// One tick of steering for one agent.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SteerOutput {
    /// The controller that wrote it.
    pub controller: Controller,
    /// Desired movement direction, world frame, unit length or zero (nemesis `AgentCommand::move_dir`).
    pub move_dir: [f32; 3],
    /// Desired speed, m/s (nemesis `desired_speed`).
    pub speed: f32,
    /// Desired look yaw, radians counter-clockwise from +X (world, Z up); on foot also the frame of `throttle` /
    /// `strafe`.
    pub look_yaw: f32,
    /// Desired look pitch, radians, up positive.
    pub look_pitch: f32,
    /// `EiaThrottle`, -1 ..= 1.
    pub throttle: f32,
    /// `EiaStrafe`, -1 ..= 1 (right positive).
    pub strafe: f32,
    /// `EiaBrake`, 0 ..= 1.
    pub brake: f32,
    /// `EiaYaw`, -1 ..= 1 (right positive).
    pub yaw: f32,
    /// `EiaPitch`, -1 ..= 1 (nose up positive).
    pub pitch: f32,
    /// `EiaRoll`, -1 ..= 1 (right positive).
    pub roll: f32,
    /// Digital actions held.
    pub buttons: Buttons,
}

impl SteerOutput {
    /// An idle output (nothing pressed) looking along `yaw`.
    pub fn idle(yaw: f64) -> Self {
        Self { look_yaw: yaw as f32, ..Self::default() }
    }

    /// The analog axes as (`EntryInputAction` index, value), clamped to their ranges.
    pub fn eia_analogs(&self) -> [(usize, f32); 6] {
        let c = |v: f32| v.clamp(-1.0, 1.0);
        [
            (eia::THROTTLE, c(self.throttle)),
            (eia::STRAFE, c(self.strafe)),
            (eia::BRAKE, self.brake.clamp(0.0, 1.0)),
            (eia::YAW, c(self.yaw)),
            (eia::PITCH, c(self.pitch)),
            (eia::ROLL, c(self.roll)),
        ]
    }

    /// Every value finite and within its range.
    pub fn is_sane(&self) -> bool {
        let r = |v: f32| v.is_finite() && (-1.0..=1.0).contains(&v);
        r(self.throttle)
            && r(self.strafe)
            && r(self.yaw)
            && r(self.pitch)
            && r(self.roll)
            && self.brake.is_finite()
            && (0.0..=1.0).contains(&self.brake)
            && self.speed.is_finite()
            && self.speed >= 0.0
            && self.look_yaw.is_finite()
            && self.look_pitch.is_finite()
            && self.move_dir.iter().all(|v| v.is_finite())
    }
}

/// Why a controller asks for a new plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Replan {
    /// A tile the plan crosses changed (`World::still_valid` is false).
    Invalidated,
    /// No progress along the path for the stuck window.
    Stuck,
    /// The agent left the path's corridor (pushed off, fell, teleported).
    OffPath,
    /// The next waypoint is hidden behind a wall for too long.
    Blocked,
    /// A vehicle window is nearly used up (`VehiclePlan::needs_replan`): plan the next one.
    Horizon,
}

/// What a controller reports with its output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Status {
    /// No path.
    #[default]
    Idle,
    /// Following.
    Moving,
    /// Waiting (a breach not open yet, a closed door, a cusp's stop).
    Waiting,
    /// At the goal.
    Arrived,
}

/// A controller's tick result.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tick {
    /// What to press.
    pub out: SteerOutput,
    /// Progress.
    pub status: Status,
    /// A re-plan request, if any (the controller keeps steering on the old plan meanwhile).
    pub replan: Option<Replan>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn buttons_map_to_eia_once() {
        let b = Buttons::JUMP.with(Buttons::CROUCH).with(Buttons::PRONE).with(Buttons::SPRINT);
        assert_eq!(b.eia().collect::<Vec<_>>(), vec![eia::JUMP, eia::CHANGE_POSE, eia::SPRINT]);
        assert_eq!(Buttons::NONE.eia().count(), 0);
        let o = SteerOutput { throttle: 2.0, brake: -1.0, ..SteerOutput::default() };
        assert_eq!(o.eia_analogs()[0], (0, 1.0));
        assert_eq!(o.eia_analogs()[2], (2, 0.0));
        assert!(!o.is_sane());
        assert!(SteerOutput::idle(1.0).is_sane());
    }
}
