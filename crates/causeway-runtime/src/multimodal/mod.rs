//! The multimodal planner (round CW9, docs/explanation/techniques.md 3.8 and 3.8.1): one search over walking, driving,
//! boating, flying, parachuting and swimming, with time and a pluggable danger term as costs, seat reservations, and
//! replanning from any mode and position.
//!
//! - **Graph** ([`search`]): the search state is (node, mode). Nodes are the per-class abstract vertices (the CW3
//!   `HPA0` graphs of the foot class and of every ground-vehicle and boat class a vehicle of the request uses) plus
//!   *transition points*: the start and the goal, a board point beside each usable vehicle (its predicted pose at the
//!   agent's arrival times the seat's entry offset), the vehicle's own point on its layer, dismount points (stop points
//!   on the vehicle layer near the goal and near other vehicles, each with the foot point beside it), the water
//!   layer's beach and dock links (`WATR`, baked; re-snapped onto the live layers so destruction cannot leave a
//!   stale one), helicopter landing spots, parachute drop zones and jumps over the goal, take-off and landing lanes
//!   (`AIRF`). Ladders, jumps, drops, doors and breach links are off-mesh links inside the foot layer: the abstract
//!   graph's costs hold them and a refined foot leg lists them as [`Action`]s. Modes: on foot (0), driving vehicle `i`
//!   (`1 + 2 i`), riding in vehicle `i` (`2 + 2 i`). Mode changes only on transitions.
//! - **Costs** ([`MmOptions`]): time in milliseconds (abstract costs over each class's speed: the foot class's speed,
//!   a vehicle's cruise speed; mount, dismount, take-off and landing times; waiting for a driver; a speed dip at every
//!   corner of a vehicle route whose radius is tighter than the vehicle's r(v) or lateral limit allows, CW-RE2's
//!   turning radius by speed) plus a **danger** term: [`Danger::cost_per_mille`] per mode and point, integrated over
//!   the time spent there (sampled along each edge), weighted per mode. A helicopter's danger is charged for being
//!   seen by known threats (CW8's [`Exposure`] hook: [`ExposureDanger`] in, [`ModeExposure`] out), not for height.
//! - **Search**: A* with a deterministic tie-break, the heuristic the straight distance at the fastest speed the
//!   request can use; time-sliced ([`MmPlanner::step`]: the budget counts search expansions and the polygon
//!   expansions of the attachment searches; any split gives the same plan).
//! - **Legs** ([`Leg`]): mode, vehicle, seat, the abstract route, the entry and exit transitions, start time, ETA,
//!   danger and the refined geometry. Legs are refined lazily: the first one by the planner ([`Refine`]), the others
//!   by [`LegRefiner`] when the executor reaches them (CW12): foot legs as a CW3 path searched over the tiles the
//!   route chose, ground vehicles and boats as a CW6 window on that corridor, helicopters as a CW8 flight with the
//!   danger as exposure, aeroplanes as CW8 lanes and Dubins-airplane curves.
//! - **Seats** ([`Reservations`]): reservations with deadlines, the driver's seat exclusive like every seat; the
//!   earliest request wins, ties by agent id, whatever order the host files them in; a passenger leg needs a driver
//!   (seated, or holding the driver's seat with an ETA, then the passenger waits).
//! - **Replanning** ([`MmPlan::check`]): tile versions (CW5), a vehicle gone, destroyed or moved off its predicted
//!   pose, a seat taken, a reservation lost. A new request may start in any mode and position ([`Start`]): in a
//!   vehicle, swimming (to the nearest shore or beach), falling (a parachute onto the foot mesh, else the ground
//!   below), or from a destroyed vehicle (bail out by its domain).
//!
//! Engine-agnostic: vehicles, seats and threats come from the host ([`Vehicle`], [`Danger`]); nemesis's side (the
//! leg executor, `SeatCommand`, crew roles) is CW12's.

pub mod danger;
pub mod env;
pub mod refine;
pub mod reserve;
pub mod search;

pub use danger::{Danger, ExposureDanger, ModeExposure, NoDanger, Zone, ZoneDanger};
pub use env::{AirSet, CrossingCache, MmEnv};
pub use refine::LegRefiner;
pub use reserve::{Claim, Denied, Lost, Reservations, Token};
pub use search::{EXPLORED_REACH, KeyDiff, MmPlanner, MmSearch, ReachKey, touches_explored};

use causeway_format::TileKey;

use crate::air::{HeliPlan, HeliSpec, PlanePath, PlaneSpec};
use crate::vehicle::{VehiclePlan, VehicleSpec};
use crate::{AgentClassId, Path, VersionStamp, World};

/// What carries the agent on a leg.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Mode {
    /// Walking on the foot class's navmesh.
    Foot,
    /// Swimming (off the foot mesh, in a straight line to the shore).
    Swim,
    /// Falling under a parachute (or without one, onto the ground below).
    Parachute,
    /// In a ground vehicle (driving or riding).
    Ground,
    /// In a boat.
    Boat,
    /// In a helicopter.
    Heli,
    /// In an aeroplane.
    Plane,
}

impl Mode {
    /// Every mode, in order (index = [`Mode::index`]).
    pub const ALL: [Mode; 7] =
        [Mode::Foot, Mode::Swim, Mode::Parachute, Mode::Ground, Mode::Boat, Mode::Heli, Mode::Plane];

    /// The mode's index in [`Mode::ALL`] (and in per-mode tables such as [`MmOptions::danger_weight`]).
    pub fn index(self) -> usize {
        self as usize
    }

    /// Lower-case name.
    pub fn name(self) -> &'static str {
        match self {
            Mode::Foot => "foot",
            Mode::Swim => "swim",
            Mode::Parachute => "parachute",
            Mode::Ground => "ground",
            Mode::Boat => "boat",
            Mode::Heli => "heli",
            Mode::Plane => "plane",
        }
    }

    /// The mode's bit in [`Agent::modes`].
    pub fn bit(self) -> u32 {
        1 << self.index()
    }
}

/// Every mode allowed.
pub const ALL_MODES: u32 = 0x7F;

/// A seat's role.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SeatRole {
    /// Drives or pilots the vehicle (exclusive; a vehicle moves only with one).
    Driver,
    /// A gunner's seat (rides; may fight).
    Gunner,
    /// A passenger's seat.
    Passenger,
}

/// A vehicle seat as the host reports it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeatInfo {
    /// The seat's index in the vehicle (the engine's seat number).
    pub index: u8,
    /// Its role.
    pub role: SeatRole,
    /// Entry point in the vehicle's frame (rotated by the vehicle's yaw about +Z, then moved to its position), metres.
    pub entry: [f64; 3],
    /// Exit point in the vehicle's frame.
    pub exit: [f64; 3],
    /// Entry radius: how close to `entry` the agent must be to mount, metres.
    pub radius: f64,
    /// Who sits there now (agent / player id).
    pub occupant: Option<u32>,
    /// The occupant may parachute out.
    pub parachute: bool,
}

/// What a vehicle is, for its planner and its speeds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VehicleKind {
    /// A ground vehicle on its class's navmesh (CW6).
    Ground(VehicleSpec),
    /// A boat on its class's water layer (CW7).
    Boat(VehicleSpec),
    /// A helicopter on its class's flight field (CW8).
    Heli(HeliSpec),
    /// An aeroplane on its class's flight field and lanes (CW8).
    Plane(PlaneSpec),
}

impl VehicleKind {
    /// The mode it carries its crew in.
    pub fn mode(&self) -> Mode {
        match self {
            VehicleKind::Ground(_) => Mode::Ground,
            VehicleKind::Boat(_) => Mode::Boat,
            VehicleKind::Heli(_) => Mode::Heli,
            VehicleKind::Plane(_) => Mode::Plane,
        }
    }

    /// Top speed, m/s.
    pub fn top_speed(&self) -> f64 {
        match self {
            VehicleKind::Ground(s) | VehicleKind::Boat(s) => s.v_max,
            VehicleKind::Heli(s) => s.speed,
            VehicleKind::Plane(s) => s.speed,
        }
    }
}

/// A vehicle the planner may use, as the host sees it now (docs/explanation/integration.md 2.6's `VehiclePose` and
/// `SeatOccupancy`).
#[derive(Clone, Debug, PartialEq)]
pub struct Vehicle {
    /// Host entity id.
    pub id: u32,
    /// Its agent class (the navmesh, water or air layer it moves on).
    pub class: AgentClassId,
    /// Kind and dynamics.
    pub kind: VehicleKind,
    /// Team that may use it (0: anyone).
    pub team: u8,
    /// Position, metres.
    pub pos: [f64; 3],
    /// Heading of its frame, radians counter-clockwise from +X.
    pub yaw: f64,
    /// Velocity, m/s (board points are predicted at constant velocity).
    pub vel: [f64; 3],
    /// Not destroyed.
    pub alive: bool,
    /// Seats.
    pub seats: Vec<SeatInfo>,
}

impl Vehicle {
    /// A seat by index.
    pub fn seat(&self, index: u8) -> Option<&SeatInfo> {
        self.seats.iter().find(|s| s.index == index)
    }

    /// A point of the vehicle's frame in the world, with the vehicle at `pos`.
    pub fn to_world(&self, pos: [f64; 3], local: [f64; 3]) -> [f64; 3] {
        let (s, c) = crate::vehicle::fmath::sin_cos(self.yaw);
        [pos[0] + c * local[0] - s * local[1], pos[1] + s * local[0] + c * local[1], pos[2] + local[2]]
    }

    /// The driver's (or pilot's) seat.
    pub fn driver_seat(&self) -> Option<&SeatInfo> {
        self.seats.iter().find(|s| s.role == SeatRole::Driver)
    }
}

/// The agent a plan is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Agent {
    /// Agent id (reservations, seat occupancy).
    pub id: u32,
    /// Team (vehicles of team 0 or this team are usable).
    pub team: u8,
    /// The agent's foot class.
    pub foot: AgentClassId,
    /// May drive ground vehicles and boats.
    pub may_drive: bool,
    /// May pilot aircraft.
    pub may_pilot: bool,
    /// Modes allowed ([`Mode::bit`]s; [`ALL_MODES`]).
    pub modes: u32,
}

impl Agent {
    /// An agent of `team` on foot class `foot` that may drive, pilot and use every mode.
    pub fn new(id: u32, team: u8, foot: AgentClassId) -> Self {
        Self { id, team, foot, may_drive: true, may_pilot: true, modes: ALL_MODES }
    }
}

/// Where the agent is when it asks for a plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Start {
    /// On foot (snapped onto the foot mesh).
    Foot([f64; 3]),
    /// In a seat of a vehicle of the request. A vehicle that is not alive (or not listed) means bail out: from an
    /// aircraft a parachute (or a fall onto the ground below), from a boat a swim to the shore, from a ground vehicle
    /// a step onto the foot mesh where it stands; `pos` is used when the vehicle is not listed.
    InVehicle {
        /// Vehicle id.
        vehicle: u32,
        /// Seat index.
        seat: u8,
        /// The agent's position (where the vehicle was).
        pos: [f64; 3],
    },
    /// Swimming: off the foot mesh, in water.
    Swimming([f64; 3]),
    /// In the air without a vehicle.
    Falling {
        /// Position.
        pos: [f64; 3],
        /// With a parachute.
        parachute: bool,
    },
}

/// How much of a plan the planner refines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refine {
    /// None: every leg keeps only its abstract route ([`Geometry::Lazy`]).
    None,
    /// The first leg (the default: the executor starts on it at once; [`LegRefiner`] for the rest).
    First,
    /// Every leg.
    All,
}

/// Planner options: times, weights, limits. [E] estimates until CW13 measures them in game.
#[derive(Clone, Debug, PartialEq)]
pub struct MmOptions {
    /// Time to get into a seat, s (2 [E]; docs/explanation/techniques.md 3.8).
    pub mount_s: f64,
    /// Time to get out, s (1.5 [E]).
    pub dismount_s: f64,
    /// A helicopter's lift-off and climb to its route, s (8 [E]).
    pub heli_takeoff_s: f64,
    /// A helicopter's approach and touchdown, s (10 [E]).
    pub heli_landing_s: f64,
    /// Vehicles cruise at this share of their top speed between corners (800 per mille [E]).
    pub cruise_permille: u32,
    /// Swimming speed, m/s (1.0 [E]).
    pub swim_speed: f64,
    /// Weight of time, per mille (1000).
    pub time_weight: u32,
    /// Weight of danger per mode ([`Mode::index`]), per mille (1000 each). 0 for a mode ignores its danger.
    pub danger_weight: [u32; 7],
    /// Charge danger at all (false: time only).
    pub use_danger: bool,
    /// Heuristic weight, per mille (1000: admissible, optimal plans).
    pub heuristic_weight: u32,
    /// Search expansions before giving up (the attachment searches' polygon expansions count too).
    pub max_work: u64,
    /// Danger sampling step along edges, metres (8).
    pub danger_step_m: f64,
    /// Rings of dismount points around the goal: radii, metres (12, 30).
    pub dismount_radii: [f64; 2],
    /// Dismount points per ring (8).
    pub dismount_dirs: u32,
    /// The farthest a vehicle's stop point near the goal may be from it, metres (80).
    pub dismount_reach: f64,
    /// Board points are predicted at most this far ahead, s (20).
    pub predict_max_s: f64,
    /// The longest a passenger waits for a driver, s (45 [E]).
    pub max_wait_s: f64,
    /// Snap extent for the start and the goal: plan radius and height, metres (4, 2).
    pub snap: [f64; 2],
    /// Swimmers look for the shore this far, metres (150).
    pub swim_reach: f64,
    /// Island crossings (round FIX-T5-NAV): a foot start on an island cut off from the goal's larger island (a
    /// carrier's deck, an islet) walks to its edge nearest that island and swims across, at most this far in plan,
    /// metres (300: BF1943 Wake's carriers lie 170 - 180 m off the island; 0: no crossings). The same reach serves a
    /// foot start off the mesh (in the water at a hull, under a quay, down a river bank): it swims to the nearest foot
    /// point it can climb onto.
    pub cross_reach: f64,
    /// A crossing leaves its island at most this far above the water, metres (30: a carrier's deck, not a cliff top).
    pub cross_drop: f64,
    /// A crossing (or a swim out of the water) lands at most this far above the water's surface, metres (4: a shore,
    /// not a quay wall).
    pub cross_climb: f64,
    /// A helicopter flies to landing spots whose foot point is at most this far from the spot, metres (25).
    pub pickup_reach: f64,
    /// Jumps over the goal leave from this height over the flight floor, metres (40 [E]).
    pub jump_agl: f64,
    /// Refinement.
    pub refine: Refine,
    /// What a vehicle class is worth over walking (round BOT-45): time aboard a vehicle of the class counts at this
    /// share, per mille (clamped 100..=1000; a class not listed counts 1000). A tank's armour and gun or a
    /// transport's seats make the same minutes worth more than on foot, so a plan takes them when they cost a little
    /// more time. Reported times and ETAs stay true times.
    pub class_time_permille: Vec<(AgentClassId, u32)>,
    /// One vehicle's value over walking (round BOT-45b), per mille, by vehicle id: it replaces its class's
    /// [`Self::class_time_permille`] (clamped the same). The host sets it from its team's need: a tank nobody of the
    /// team crews is worth more than a fourth jeep, an armed vehicle whose gunner's seat is empty more than a full one.
    pub vehicle_time_permille: Vec<(u32, u32)>,
}

impl Default for MmOptions {
    fn default() -> Self {
        Self {
            mount_s: 2.0,
            dismount_s: 1.5,
            heli_takeoff_s: 8.0,
            heli_landing_s: 10.0,
            cruise_permille: 800,
            swim_speed: 1.0,
            time_weight: 1000,
            danger_weight: [1000; 7],
            use_danger: true,
            heuristic_weight: 1000,
            max_work: 4_000_000,
            danger_step_m: 8.0,
            dismount_radii: [12.0, 30.0],
            dismount_dirs: 8,
            dismount_reach: 80.0,
            predict_max_s: 20.0,
            max_wait_s: 45.0,
            snap: [4.0, 2.0],
            swim_reach: 150.0,
            cross_reach: 300.0,
            cross_drop: 30.0,
            cross_climb: 4.0,
            pickup_reach: 25.0,
            jump_agl: 40.0,
            refine: Refine::First,
            class_time_permille: Vec::new(),
            vehicle_time_permille: Vec::new(),
        }
    }
}

/// A plan request.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanRequest {
    /// Who.
    pub agent: Agent,
    /// From where, in which mode.
    pub start: Start,
    /// The goal (reached on foot).
    pub goal: [f64; 3],
    /// The host's clock, milliseconds (reservations, ETAs).
    pub now_ms: u64,
    /// The vehicles the agent may consider (the host's pick: its team's, nearby ones ...).
    pub vehicles: Vec<Vehicle>,
    /// Options.
    pub options: MmOptions,
}

/// A transition (or an off-mesh link inside a foot leg): what the executor does there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    /// Nothing (the plan's start or goal).
    None,
    /// Get into a seat (nemesis `SeatCommand::Mount`); a passenger may have to wait for the driver first.
    Board {
        /// Vehicle.
        vehicle: u32,
        /// Seat.
        seat: u8,
        /// Role of the seat.
        role: SeatRole,
        /// Seconds to wait for a driver before mounting (passengers).
        wait_s: f64,
    },
    /// Get out (nemesis `SeatCommand::Dismount`) at the stop point.
    Dismount {
        /// Vehicle.
        vehicle: u32,
        /// Seat.
        seat: u8,
    },
    /// Run the boat onto a beach landing point (`WATR` link index of the boat class) and get out.
    Beach {
        /// Vehicle.
        vehicle: u32,
        /// Index into the boat class's `WATR` links.
        link: u32,
    },
    /// Moor alongside a dock (`WATR` link index) and get out.
    Dock {
        /// Vehicle.
        vehicle: u32,
        /// Index into the boat class's `WATR` links.
        link: u32,
    },
    /// Take off (an aeroplane: along a lane, `AIRF` lane index; a helicopter: vertically, `lane` none).
    TakeOff {
        /// Vehicle.
        vehicle: u32,
        /// Lane index in the class's lanes.
        lane: Option<u32>,
    },
    /// Land and get out (a helicopter on a landing spot, an aeroplane on a landing lane).
    Land {
        /// Vehicle.
        vehicle: u32,
        /// Spot index (helicopter) in the class's spots.
        spot: Option<u32>,
        /// Lane index (aeroplane) in the class's lanes.
        lane: Option<u32>,
    },
    /// Jump with a parachute (link kind 6): from a drop zone (`AIRF` drop index) or anywhere (`drop` none).
    Parachute {
        /// Vehicle jumped from (none: already falling).
        vehicle: Option<u32>,
        /// Drop zone.
        drop: Option<u32>,
    },
    /// Swim to the shore.
    Swim,
    /// Climb a ladder (link reference).
    Ladder(u32),
    /// Jump up a ledge.
    JumpUp(u32),
    /// Drop down a ledge.
    Drop(u32),
    /// Go through a breach (part index).
    Breach(u32),
    /// Go through a door (door id).
    Door(u32),
}

/// A leg's refined geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum Geometry {
    /// Not refined yet: the leg's [`Leg::route`] only.
    Lazy,
    /// A foot path (CW3).
    Foot(Path),
    /// The first window of a ground vehicle or boat (CW6 / CW7); the executor plans the next windows.
    Vehicle(Box<VehiclePlan>),
    /// A helicopter flight (CW8).
    Heli(Box<HeliPlan>),
    /// An aeroplane trajectory (CW8): take-off roll, flight, landing or jump point.
    Plane(Box<PlanePath>),
    /// Straight points (swimming, a parachute's fall).
    Points(Vec<[f64; 3]>),
}

/// One leg: one mode, one vehicle (or none), one controller (docs/explanation/integration.md 2.4).
#[derive(Clone, Debug, PartialEq)]
pub struct Leg {
    /// Mode.
    pub mode: Mode,
    /// The navmesh class the leg moves on (foot, ground vehicle, boat; the air class for aircraft; none for swims and
    /// falls).
    pub class: Option<AgentClassId>,
    /// Vehicle.
    pub vehicle: Option<u32>,
    /// Seat in it.
    pub seat: Option<u8>,
    /// The seat's role (driving or riding).
    pub role: Option<SeatRole>,
    /// Where the leg starts.
    pub start: [f64; 3],
    /// Where it ends.
    pub end: [f64; 3],
    /// The abstract route: the start, the abstract vertices or flight points crossed, the end.
    pub route: Vec<[f64; 3]>,
    /// The navmesh tiles the abstract route crosses (a refined foot or vehicle leg's corridor is searched inside
    /// them first, so the refinement keeps the route the multimodal search chose; anywhere else only if that fails).
    pub tiles: Vec<TileKey>,
    /// How the leg is entered (the transition before it).
    pub enter: Action,
    /// How it is left (the transition after it).
    pub exit: Action,
    /// Start time, seconds after the request's `now_ms` (after the entering transition).
    pub t_start: f64,
    /// Arrival at the leg's end, seconds after `now_ms`.
    pub eta: f64,
    /// Danger accumulated on the leg (and its entering transition), in weighted seconds.
    pub danger: f64,
    /// Heading at the end (vehicle legs: the route's last direction).
    pub end_yaw: Option<f64>,
    /// Refined geometry.
    pub geometry: Geometry,
    /// Off-mesh link traversals of a refined foot leg: (waypoint index, action).
    pub actions: Vec<(u32, Action)>,
}

/// A seat the plan needs: reserve it ([`MmPlan::reserve`]) so other agents' plans keep off it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SeatClaim {
    /// Vehicle.
    pub vehicle: u32,
    /// Seat.
    pub seat: u8,
    /// Expected arrival at the seat, host milliseconds.
    pub eta_ms: u64,
    /// Reservation deadline, host milliseconds (the ETA plus slack).
    pub deadline_ms: u64,
}

/// A vehicle the plan boards, as the plan expects it: its pose at planning time moving at the planned velocity until
/// the boarding time (the board point was placed there: docs/explanation/techniques.md 3.8, "constant-velocity
/// prediction, replanned when it diverges").
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meet {
    /// Vehicle.
    pub vehicle: u32,
    /// Its position when planned.
    pub pos: [f64; 3],
    /// Its velocity when planned.
    pub vel: [f64; 3],
    /// Planning time, host milliseconds.
    pub plan_ms: u64,
    /// Boarding time, host milliseconds.
    pub board_ms: u64,
    /// Where the agent boards (the predicted entry point).
    pub at: [f64; 3],
}

/// A multimodal plan.
#[derive(Clone, Debug, PartialEq)]
pub struct MmPlan {
    /// Legs in order.
    pub legs: Vec<Leg>,
    /// Arrival at the goal, seconds after `now_ms`.
    pub eta: f64,
    /// Total weighted cost (time and danger, milliseconds).
    pub cost: u64,
    /// Total danger, weighted seconds.
    pub danger: f64,
    /// Revisions of the tiles the plan's routes cross.
    pub stamp: VersionStamp,
    /// Seats to reserve.
    pub claims: Vec<SeatClaim>,
    /// The vehicles the plan boards and where it expects them (a moving vehicle at constant velocity).
    pub meets: Vec<Meet>,
    /// Search work.
    pub work: u64,
}

/// Why a plan should be replanned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Replan {
    /// A tile on the plan's routes was rebuilt, or the world compacted.
    TilesChanged,
    /// A vehicle the plan uses is gone or destroyed.
    VehicleGone(u32),
    /// A seat the plan needs is occupied by someone else.
    SeatTaken {
        /// Vehicle.
        vehicle: u32,
        /// Seat.
        seat: u8,
    },
    /// The agent's reservation of a seat was lost or expired.
    ReservationLost {
        /// Vehicle.
        vehicle: u32,
        /// Seat.
        seat: u8,
    },
    /// A vehicle the agent is to board is this far from where the plan expected it, metres.
    VehicleMoved(u32, f64),
    /// A ride's driver is gone (round BOT-45b): nobody else sits in the vehicle's driver's seat or holds it.
    NoDriver {
        /// Vehicle.
        vehicle: u32,
        /// Its driver's seat.
        seat: u8,
    },
}

impl MmPlan {
    /// Reserve the plan's seats for `agent` (in plan order). The first refusal is returned (replan without it).
    pub fn reserve(&self, res: &mut Reservations, agent: u32, now_ms: u64) -> Result<Vec<Token>, Denied> {
        let mut out = Vec::new();
        for c in &self.claims {
            out.push(res.reserve(c.vehicle, c.seat, agent, now_ms, c.deadline_ms, c.eta_ms)?);
        }
        Ok(out)
    }

    /// Whether the plan still holds: tile versions, vehicles alive and listed, seats free or the agent's, the
    /// agent's reservations held, vehicles to board within `moved_m` of where the plan expects them now (a vehicle the
    /// agent already sits in is not checked for that). `vehicles` is the host's current list.
    pub fn check(
        &self,
        world: &World<'_>,
        vehicles: &[Vehicle],
        res: &Reservations,
        agent: u32,
        now_ms: u64,
        moved_m: f64,
    ) -> Result<(), Replan> {
        if !world.still_valid(&self.stamp) {
            return Err(Replan::TilesChanged);
        }
        for c in &self.claims {
            let Some(v) = vehicles.iter().find(|v| v.id == c.vehicle) else {
                return Err(Replan::VehicleGone(c.vehicle));
            };
            if !v.alive {
                return Err(Replan::VehicleGone(c.vehicle));
            }
            if let Some(s) = v.seat(c.seat)
                && s.occupant.is_some_and(|o| o != agent)
            {
                return Err(Replan::SeatTaken { vehicle: c.vehicle, seat: c.seat });
            }
            let mine = v.seat(c.seat).is_some_and(|s| s.occupant == Some(agent));
            if !mine && res.holder(c.vehicle, c.seat, now_ms).is_some_and(|h| h.agent != agent) {
                return Err(Replan::ReservationLost { vehicle: c.vehicle, seat: c.seat });
            }
        }
        for m in &self.meets {
            let Some(v) = vehicles.iter().find(|v| v.id == m.vehicle) else {
                return Err(Replan::VehicleGone(m.vehicle));
            };
            if !v.alive {
                return Err(Replan::VehicleGone(m.vehicle));
            }
            if v.seats.iter().any(|s| s.occupant == Some(agent)) {
                continue; // boarded already
            }
            // Where the plan expects it now: its pose at planning time moved on at the planned velocity (up to the
            // boarding time).
            let t = (now_ms.min(m.board_ms).saturating_sub(m.plan_ms)) as f64 / 1000.0;
            let e = [m.pos[0] + m.vel[0] * t, m.pos[1] + m.vel[1] * t];
            let d = ((v.pos[0] - e[0]).powi(2) + (v.pos[1] - e[1]).powi(2)).sqrt();
            if d > moved_m {
                return Err(Replan::VehicleMoved(m.vehicle, d));
            }
        }
        for l in &self.legs {
            if let Some(id) = l.vehicle
                && !vehicles.iter().any(|v| v.id == id && v.alive)
            {
                return Err(Replan::VehicleGone(id));
            }
            // A ride needs its driver (round BOT-45b): someone else seated in the driver's seat, or holding it on the
            // way there. MP_005: passengers boarded vehicles whose driver never came.
            if let (Some(id), Some(SeatRole::Passenger | SeatRole::Gunner)) = (l.vehicle, l.role)
                && let Some(v) = vehicles.iter().find(|v| v.id == id)
                && let Some(d) = v.driver_seat()
            {
                let seated = d.occupant.is_some_and(|o| o != agent);
                let coming = res.holder(id, d.index, now_ms).is_some_and(|h| h.agent != agent);
                if !seated && !coming {
                    return Err(Replan::NoDriver { vehicle: id, seat: d.index });
                }
            }
        }
        Ok(())
    }
}

/// Why no plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MmError {
    /// The foot class (or a vehicle's class) is not in the world.
    UnknownClass,
    /// No foot mesh near the start or the goal.
    OffMesh,
    /// No way within the modes, vehicles and limits.
    NoPath,
    /// The work limit ran out.
    WorkLimit,
}
