//! The kinematic host: nemesis's `WorldStepInput` / `WorldStepOutput` loop over a causeway world, with seats,
//! vehicles, falls, parachutes and scheduled navigation events (nemesis-sim's `SimArena` has none of these: it is a
//! box or a height grid). Round CW12 wrote it for the scenarios; round SIM-2 made it public.
//!
//! Kinematic, on purpose (the bots, the bridge and the planner are what is tested, not vehicle physics):
//! - **Soldiers** walk at the commanded speed (at most 8 m/s), kept on the foot mesh (a step off it comes back to the
//!   nearest point, which slides along walls). A command with a vertical part (a ladder, a jump) moves freely in 3-D.
//! - **Vehicles** move where their driver's command points, at the commanded speed (capped at the kind's top speed):
//!   ground vehicles on their class's mesh, boats at the waterline, aircraft in 3-D. They translate only (no yaw), so
//!   seat points stay where the planner expects them (seat offsets are in the vehicle's spawn frame). A vehicle whose
//!   driver is not a bot follows its autopilot route (a scripted pilot), if any.
//! - **Seats**: `Mount` within the seat's entry radius (+1 m) of its entry point takes a free seat; `Dismount` puts
//!   the soldier at the exit point (onto the foot mesh, or into a fall from an aircraft in the air). Both are
//!   reported to nemesis as `SeatOccupancy` navigation events (recorded in replays).
//! - **Falls**: a soldier out of an aircraft, or spawned in the air ([`Arena::soldier_in_air`]), falls until it
//!   reaches the foot mesh below. The [`FallModel`] says how: [`FallModel::Kinematic`] (the default, CW12's model
//!   that the goldens record) or [`FallModel::Ballistic`] (gravity, a canopy that takes time to open, landing damage;
//!   round SIM-2). The canopy comes from the soldier's command (`DEPLOY_CHUTE`, also on a `Dismount`) or from the
//!   host ([`Arena::deploy_chute`], a game host's parachute key).
//! - **Scheduled events** (destruction, doors, damage) enter the input at their tick; navigation events are also
//!   applied to the host's own world, rebuilt at once when the host has a tile builder ([`Arena::with_rebuilder`]),
//!   so walls fall for the host as for the bots.
//!
//! The host works in the bake's frame (causeway's: z up). A game host whose nemesis frame differs (the BFBC2 host
//! mirrors y) converts at its own seam.

use std::collections::BTreeMap;

use causeway_format::FormatError;
use causeway_runtime::multimodal::{SeatRole, VehicleKind};
use causeway_runtime::tact::Tactical;
use causeway_runtime::{AgentClassId, NavEvent as CwEvent, RebuildBudget, Shape, TileBuilder, World};
use nemesis_nav::{NavEvent, NavPosture};
use nemesis_proto::{
    ActionFlags, EntityId, EntitySpawn, EntityStateFlags, EntityUpdate, FactionId, LocomotionDomain, SeatCommand, Tick,
    Transform, Vec3, WorldEvent, WorldStepInput, WorldStepOutput,
};

use crate::VehicleTemplate;

/// How a falling soldier moves.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum FallModel {
    /// CW12's model: 20 m/s straight down without a canopy; under one, the command's direction at up to 6 m/s with
    /// its vertical part held between 1 and 6 m/s of sink. The canopy opens at once and landings never hurt.
    #[default]
    Kinematic,
    /// Gravity, a canopy that opens over time and landing damage ([`ChuteTuning`]).
    Ballistic(ChuteTuning),
}

/// The ballistic fall's numbers. The defaults are estimates to calibrate against recorded live sessions (the
/// twin's fidelity check, `_rounds/sim-0/design.md` section 8). They agree with what the BFBC2 host's fall watch
/// expects: a long fall passes 9 m/s of sink within a second, a jump or a 2 m drop does not.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChuteTuning {
    /// Gravity, m/s².
    pub gravity: f32,
    /// Free-fall terminal speed, m/s.
    pub terminal_mps: f32,
    /// Horizontal speed a free-falling soldier steers at (the command's direction), m/s.
    pub air_steer_mps: f32,
    /// Seconds from the deploy to a full canopy; the sink eases linearly from the deploy's to [`Self::sink_mps`].
    pub deploy_s: f32,
    /// Steady sink under a full canopy, m/s.
    pub sink_mps: f32,
    /// Horizontal speed under a full canopy (the command's direction), m/s; a quarter of it while it opens.
    pub glide_mps: f32,
    /// A landing at or below this sink takes no damage, m/s.
    pub safe_landing_mps: f32,
    /// A landing at or above this sink kills; damage grows linearly in between, m/s.
    pub lethal_landing_mps: f32,
}

impl Default for ChuteTuning {
    fn default() -> Self {
        Self {
            gravity: 9.81,
            terminal_mps: 55.0,
            air_steer_mps: 2.0,
            deploy_s: 1.5,
            sink_mps: 5.0,
            glide_mps: 6.0,
            safe_landing_mps: 9.0,
            lethal_landing_mps: 18.0,
        }
    }
}

impl ChuteTuning {
    /// The damage share (0 to 1 of full health) of a landing at `sink` m/s.
    pub fn landing_damage(&self, sink: f32) -> f32 {
        if sink <= self.safe_landing_mps {
            0.0
        } else if sink >= self.lethal_landing_mps {
            1.0
        } else {
            (sink - self.safe_landing_mps) / (self.lethal_landing_mps - self.safe_landing_mps).max(1e-3)
        }
    }
}

/// A vehicle body.
#[derive(Clone, Debug)]
pub struct VehicleBody {
    /// The vehicle's causeway description (also registered with the bridge).
    pub template: VehicleTemplate,
    /// Seat -> occupant entity index.
    pub occupants: BTreeMap<u8, u32>,
    /// Top speed, m/s (the kind's).
    pub top_speed: f32,
    /// Scripted pilot: points to fly (or drive) through.
    pub route: Vec<Vec3>,
    /// The scripted pilot's next point.
    pub route_next: usize,
}

/// An entity of the host.
#[derive(Clone, Debug)]
pub struct Body {
    /// Its nemesis entity.
    pub id: EntityId,
    /// Its side.
    pub faction: FactionId,
    /// How it moves.
    pub domain: LocomotionDomain,
    /// Position (bake frame).
    pub pos: Vec3,
    /// Velocity of the last tick, m/s.
    pub vel: Vec3,
    /// Heading, radians.
    pub yaw: f32,
    /// Health.
    pub health: f32,
    /// Full health.
    pub max_health: f32,
    /// Alive (a fatal landing kills).
    pub alive: bool,
    /// A bot (nemesis commands it), not a scripted dummy.
    pub autonomous: bool,
    /// (vehicle entity index, seat) the soldier sits in.
    pub seat: Option<(u32, u8)>,
    /// In the air, not seated.
    pub falling: bool,
    /// Under a canopy (deployed; it may still be opening).
    pub chute: bool,
    /// Seconds since the canopy was deployed ([`FallModel::Ballistic`]).
    pub chute_open_s: f32,
    /// The canopy is asked for ([`Arena::deploy_chute`], or `DEPLOY_CHUTE` on a dismount); taken at the next tick of
    /// the fall.
    pub chute_key: bool,
    /// Tick of the last landing.
    pub landed_tick: Option<u64>,
    /// Sink speed of the last landing, m/s.
    pub landing_sink_mps: f32,
    /// The vehicle part, when the entity is one.
    pub vehicle: Option<VehicleBody>,
    /// Positions every 10 ticks (for measurements).
    pub trail: Vec<Vec3>,
}

impl Body {
    /// In the air (falling, with or without a canopy): what a host's "airborne" read reports.
    pub fn airborne(&self) -> bool {
        self.falling
    }
}

/// The host (see the module documentation).
pub struct Arena {
    /// The host's own copy of the level (destruction applied to it as to the bots').
    pub world: World<'static>,
    builder: Option<Box<dyn TileBuilder>>,
    tact: Option<Tactical<'static>>,
    /// The foot class soldiers walk on.
    pub foot: AgentClassId,
    /// Seconds per tick.
    pub dt: f32,
    /// How falls move ([`FallModel::Kinematic`] by default).
    pub falls: FallModel,
    /// Every entity by its index.
    pub bodies: BTreeMap<u32, Body>,
    next: u32,
    pending_spawns: Vec<EntitySpawn>,
    pending_events: Vec<WorldEvent>,
    scheduled: Vec<(u64, WorldEvent)>,
    /// Seats taken.
    pub mounts: u32,
    /// Seats left.
    pub dismounts: u32,
    /// Falls that reached the ground.
    pub landings: u32,
    /// Canopies deployed ([`FallModel::Ballistic`]).
    pub chute_deploys: u32,
    /// Soldiers killed by a landing ([`FallModel::Ballistic`]).
    pub fall_deaths: u32,
    /// The tick of the last input.
    pub tick: u64,
    /// Whether low ceilings stop soldiers (round BOT-PERF-2; off by default, the goldens predate it): a soldier
    /// whose command does not crouch (go prone) does not step onto a crouch-only (prone-only) polygon, as a
    /// standing soldier's body stops at a ceiling's edge in the game.
    pub ceilings: bool,
    /// Steps a low ceiling stopped ([`Self::ceilings`]).
    pub ceiling_stops: u32,
}

impl std::fmt::Debug for Arena {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Arena")
            .field("bodies", &self.bodies.len())
            .field("tick", &self.tick)
            .field("falls", &self.falls)
            .field("rebuilds", &self.builder.is_some())
            .field("tactical", &self.tact.is_some())
            .finish_non_exhaustive()
    }
}

fn cw(p: Vec3) -> [f32; 3] {
    [p.x, p.y, p.z]
}

fn nv(p: [f32; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    let (dx, dy) = (a.x - b.x, a.y - b.y);
    (dx * dx + dy * dy).sqrt()
}

impl Arena {
    /// A host over a baked level (`.cwnav` bytes) whose soldiers walk on `foot`.
    pub fn new(bytes: &'static [u8], foot: AgentClassId) -> Result<Self, FormatError> {
        let world = World::load(bytes)?;
        let tact = Tactical::load(&world);
        Ok(Self {
            world,
            builder: None,
            tact,
            foot,
            dt: 1.0 / 30.0,
            falls: FallModel::Kinematic,
            bodies: BTreeMap::new(),
            next: 0,
            pending_spawns: Vec::new(),
            pending_events: Vec::new(),
            scheduled: Vec::new(),
            mounts: 0,
            dismounts: 0,
            landings: 0,
            chute_deploys: 0,
            fall_deaths: 0,
            tick: 0,
            ceilings: false,
            ceiling_stops: 0,
        })
    }

    /// Rebuilds the host's world after each destruction event with `builder` (causeway-build's `Rebuilder`);
    /// without one the events are applied but the tiles are not rebuilt.
    #[must_use]
    pub fn with_rebuilder(mut self, builder: Box<dyn TileBuilder>) -> Self {
        self.builder = Some(builder);
        self
    }

    /// Low ceilings stop soldiers who do not crouch under them ([`Self::ceilings`]).
    #[must_use]
    pub fn with_ceilings(mut self) -> Self {
        self.ceilings = true;
        self
    }

    /// Sets the fall model.
    #[must_use]
    pub fn with_falls(mut self, falls: FallModel) -> Self {
        self.falls = falls;
        self
    }

    fn spawn(&mut self, faction: FactionId, domain: LocomotionDomain, pos: Vec3, autonomous: bool) -> EntityId {
        let id = EntityId::new(self.next, 0);
        self.next += 1;
        let transform = Transform::from_position(pos);
        self.pending_spawns.push(EntitySpawn {
            entity_id: id,
            faction,
            domain,
            transform,
            velocity: Vec3::ZERO,
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE,
            autonomous,
        });
        self.bodies.insert(
            id.index(),
            Body {
                id,
                faction,
                domain,
                pos,
                vel: Vec3::ZERO,
                yaw: 0.0,
                health: 100.0,
                max_health: 100.0,
                alive: true,
                autonomous,
                seat: None,
                falling: false,
                chute: false,
                chute_open_s: 0.0,
                chute_key: false,
                landed_tick: None,
                landing_sink_mps: 0.0,
                vehicle: None,
                trail: vec![pos],
            },
        );
        id
    }

    /// A bot soldier on foot (snapped onto the foot mesh within 4 m).
    pub fn soldier(&mut self, faction: FactionId, pos: Vec3) -> EntityId {
        let p = self.world.nearest_in(self.foot, cw(pos), [4.0, 4.0, 4.0]).map_or(pos, |n| nv(n.pos));
        self.spawn(faction, LocomotionDomain::Foot, p, true)
    }

    /// A bot soldier spawned in the air at `pos` (a spawn point above the ground, such as MP_012GR's Rush attackers
    /// about 105 m up): it falls from rest, without a canopy until it or the host deploys one.
    pub fn soldier_in_air(&mut self, faction: FactionId, pos: Vec3) -> EntityId {
        let id = self.spawn(faction, LocomotionDomain::Foot, pos, true);
        if let Some(b) = self.bodies.get_mut(&id.index()) {
            b.falling = true;
        }
        id
    }

    /// A soldier the host controls (a scripted pilot), not a bot.
    pub fn dummy(&mut self, faction: FactionId, pos: Vec3) -> EntityId {
        self.spawn(faction, LocomotionDomain::Foot, pos, false)
    }

    /// A vehicle.
    pub fn vehicle(&mut self, faction: FactionId, pos: Vec3, template: VehicleTemplate) -> EntityId {
        let domain = match template.kind {
            VehicleKind::Ground(_) => LocomotionDomain::Wheeled,
            VehicleKind::Boat(_) => LocomotionDomain::Naval,
            VehicleKind::Heli(_) => LocomotionDomain::RotaryAir,
            VehicleKind::Plane(_) => LocomotionDomain::FixedWingAir,
        };
        let top_speed = template.kind.top_speed() as f32;
        let id = self.spawn(faction, domain, pos, false);
        if let Some(b) = self.bodies.get_mut(&id.index()) {
            b.vehicle =
                Some(VehicleBody { template, occupants: BTreeMap::new(), top_speed, route: Vec::new(), route_next: 0 });
        }
        id
    }

    /// Seats `who` in `vehicle`'s seat at once (a scripted pilot), reported to nemesis on the next input.
    pub fn seat_now(&mut self, who: EntityId, vehicle: EntityId, seat: u8) {
        let vpos = self.bodies.get(&vehicle.index()).map_or(Vec3::ZERO, |b| b.pos);
        if let Some(v) = self.bodies.get_mut(&vehicle.index()).and_then(|b| b.vehicle.as_mut()) {
            v.occupants.insert(seat, who.index());
        }
        if let Some(b) = self.bodies.get_mut(&who.index()) {
            b.seat = Some((vehicle.index(), seat));
            b.pos = vpos;
        }
        self.pending_events.push(NavEvent::SeatOccupancy { vehicle, seat, occupant: Some(who) }.to_world_event());
    }

    /// The host deploys `who`'s canopy (a game host's parachute key, such as the BFBC2 host's fall watch). It takes
    /// effect on the next tick of the fall; a soldier not falling ignores it.
    pub fn deploy_chute(&mut self, who: EntityId) {
        if let Some(b) = self.bodies.get_mut(&who.index())
            && b.falling
        {
            b.chute_key = true;
        }
    }

    /// Schedules an event for a tick (navigation events are applied to the host's world too).
    pub fn schedule(&mut self, tick: u64, ev: WorldEvent) {
        self.scheduled.push((tick, ev));
    }

    /// Sets a vehicle's scripted route (a pilot that is not a bot); the same route again changes nothing.
    pub fn set_route(&mut self, vehicle: EntityId, route: Vec<Vec3>) {
        if let Some(v) = self.bodies.get_mut(&vehicle.index()).and_then(|b| b.vehicle.as_mut())
            && v.route != route
        {
            v.route = route;
            v.route_next = 0;
        }
    }

    /// An entity's body (panics on an entity the host never spawned).
    pub fn body(&self, e: EntityId) -> &Body {
        &self.bodies[&e.index()]
    }

    /// Whether the straight line from `from` to `to` is clear under the host's current destruction: the level's
    /// tactical visibility field when the bake has one, else the foot mesh taken as the ground
    /// ([`super::line_over_mesh`]).
    pub fn line_clear(&self, from: Vec3, to: Vec3) -> bool {
        match &self.tact {
            Some(t) => t.visible(&self.world, cw(from), cw(to)),
            None => super::line_over_mesh(&self.world, self.foot, from, to),
        }
    }

    fn apply_nav(&mut self, ev: &NavEvent) {
        let e = match *ev {
            NavEvent::PartState { object, part, state } => CwEvent::PartState { object, part, state },
            NavEvent::ObjectCollapsed { object } => CwEvent::ObjectCollapsed { object },
            NavEvent::LinkState { link, open } => CwEvent::LinkState { link, open },
            NavEvent::BlockerCylinder { id, center, radius, height } => {
                CwEvent::BlockerAdd { id, shape: Shape::Cylinder { base: cw(center), radius, height } }
            }
            NavEvent::BlockerRemove { id } => CwEvent::BlockerRemove { id },
            _ => return,
        };
        self.world.apply(&e);
        if let Some(b) = self.builder.as_deref() {
            self.world.rebuild(RebuildBudget { tiles: u32::MAX, time: None, compact: false }, b);
        }
    }

    /// This tick's input.
    pub fn input(&mut self, tick: Tick) -> WorldStepInput {
        self.tick = tick.0;
        let mut input = WorldStepInput::empty(tick, self.dt);
        input.spawns.append(&mut self.pending_spawns);
        input.events.append(&mut self.pending_events);
        let due: Vec<WorldEvent> =
            self.scheduled.iter().filter(|(t, _)| *t == tick.0).map(|(_, e)| e.clone()).collect();
        for ev in due {
            if let WorldEvent::Nav(rec) = &ev
                && let Some(n) = NavEvent::from_record(rec)
            {
                self.apply_nav(&n);
            }
            if let WorldEvent::DamageTaken { victim, amount, .. } = &ev
                && let Some(b) = self.bodies.get_mut(&victim.index())
            {
                b.health = (b.health - amount).max(1.0);
            }
            input.events.push(ev);
        }
        for b in self.bodies.values() {
            let mut flags = if b.alive { EntityStateFlags::ALIVE.0 } else { 0 };
            if b.seat.is_some() {
                flags |= EntityStateFlags::IN_VEHICLE.0;
            }
            input.updates.push(EntityUpdate {
                entity_id: b.id,
                transform: Transform { yaw_rad: b.yaw, ..Transform::from_position(b.pos) },
                velocity: b.vel,
                health: b.health,
                flags: EntityStateFlags(flags),
                // nemesis protocol 0.5: the side and domain on every update (unchanged here: bodies keep both).
                faction: Some(b.faction),
                domain: Some(b.domain),
            });
        }
        input
    }

    fn seat_point(&self, vehicle: u32, seat: u8, exit: bool) -> Option<(Vec3, f32)> {
        let b = self.bodies.get(&vehicle)?;
        let v = b.vehicle.as_ref()?;
        let s = v.template.seats.iter().find(|s| s.index == seat)?;
        let l = if exit { s.exit } else { s.entry };
        // Vehicles never turn here: the frame is the spawn's (yaw 0).
        Some((Vec3::new(b.pos.x + l[0] as f32, b.pos.y + l[1] as f32, b.pos.z + l[2] as f32), s.radius as f32))
    }

    /// The foot mesh under (or over) `p`: the candidate nearest in plan, then in height. Detail heights of
    /// neighbouring polygons can disagree by a metre or two at an edge on slopes, so a plain 3-D nearest point would
    /// keep a walker on the lower edge.
    fn snap(&self, p: Vec3) -> Option<Vec3> {
        let mut best: Option<(i64, f32, Vec3)> = None;
        for dz in [0.0f32, 1.5, -1.5] {
            let q = Vec3::new(p.x, p.y, p.z + dz);
            let Ok(n) = self.world.nearest_in(self.foot, cw(q), [0.6, 0.6, 1.6]) else { continue };
            let c = nv(n.pos);
            let key = ((flat(c, p) * 100.0).round() as i64, (c.z - p.z).abs());
            if best.is_none_or(|(k, d, _)| key.0 < k || (key.0 == k && key.1 < d)) {
                best = Some((key.0, key.1, c));
            }
        }
        best.map(|b| b.2).filter(|c| (c.z - p.z).abs() <= 3.0)
    }

    /// The foot mesh below `p` (the nearest point within 3 m in plan and 2 km in height, not above `p` + 0.5 m).
    pub fn ground_below(&self, p: Vec3) -> Option<Vec3> {
        self.world.nearest_in(self.foot, cw(p), [3.0, 3.0, 2000.0]).ok().map(|n| nv(n.pos)).filter(|g| g.z <= p.z + 0.5)
    }

    /// Integrates the output's commands.
    pub fn apply(&mut self, out: &WorldStepOutput) {
        let dt = self.dt;
        let mut cmds = BTreeMap::new();
        for c in &out.commands {
            cmds.insert(c.entity_id.index(), *c);
        }
        // 1. Seats.
        for (&id, c) in &cmds {
            let Some(b) = self.bodies.get(&id) else { continue };
            if !b.alive {
                continue;
            }
            match c.seat_command {
                SeatCommand::Mount { vehicle_entity, preferred_seat } if b.seat.is_none() && !b.falling => {
                    let vi = vehicle_entity.index();
                    let free = self
                        .bodies
                        .get(&vi)
                        .and_then(|v| v.vehicle.as_ref().map(|vb| (v.alive, vb)))
                        .is_some_and(|(alive, vb)| alive && !vb.occupants.contains_key(&preferred_seat));
                    let Some((entry, radius)) = self.seat_point(vi, preferred_seat, false) else { continue };
                    if free && flat(entry, b.pos) <= radius + 1.0 {
                        let vpos = self.bodies[&vi].pos;
                        if let Some(vb) = self.bodies.get_mut(&vi).and_then(|v| v.vehicle.as_mut()) {
                            vb.occupants.insert(preferred_seat, id);
                        }
                        if let Some(b) = self.bodies.get_mut(&id) {
                            b.seat = Some((vi, preferred_seat));
                            b.pos = vpos;
                        }
                        self.mounts += 1;
                        self.pending_events.push(
                            NavEvent::SeatOccupancy {
                                vehicle: vehicle_entity,
                                seat: preferred_seat,
                                occupant: Some(EntityId::new(id, 0)),
                            }
                            .to_world_event(),
                        );
                    }
                }
                SeatCommand::Dismount => {
                    let Some((vi, seat)) = b.seat else { continue };
                    let chute = (c.actions.0 & ActionFlags::DEPLOY_CHUTE.0) != 0;
                    let Some((exit, _)) = self.seat_point(vi, seat, true) else { continue };
                    let airborne = self.bodies[&vi]
                        .vehicle
                        .as_ref()
                        .is_some_and(|v| matches!(v.template.kind, VehicleKind::Heli(_) | VehicleKind::Plane(_)))
                        && self.ground_below(exit).is_none_or(|g| exit.z - g.z > 3.0);
                    let landed = if airborne {
                        None
                    } else {
                        self.world.nearest_in(self.foot, cw(exit), [15.0, 15.0, 8.0]).ok().map(|n| nv(n.pos))
                    };
                    if !airborne && landed.is_none() {
                        continue;
                    }
                    if let Some(vb) = self.bodies.get_mut(&vi).and_then(|v| v.vehicle.as_mut()) {
                        vb.occupants.remove(&seat);
                    }
                    let ballistic = matches!(self.falls, FallModel::Ballistic(_));
                    if let Some(b) = self.bodies.get_mut(&id) {
                        b.seat = None;
                        b.vel = Vec3::ZERO;
                        match landed {
                            Some(p) => b.pos = p,
                            None => {
                                b.pos = exit;
                                b.falling = true;
                                if ballistic {
                                    // the fall step deploys it (counted and timed there)
                                    b.chute = false;
                                    b.chute_key = chute;
                                } else {
                                    b.chute = chute;
                                }
                            }
                        }
                    }
                    self.dismounts += 1;
                    self.pending_events.push(
                        NavEvent::SeatOccupancy { vehicle: EntityId::new(vi, 0), seat, occupant: None }
                            .to_world_event(),
                    );
                }
                _ => {}
            }
        }
        // 2. Vehicles: the bot driver's command, else the autopilot route, else stop.
        let ids: Vec<u32> = self.bodies.iter().filter(|(_, b)| b.vehicle.is_some()).map(|(&k, _)| k).collect();
        for vi in ids {
            let (driver, kind, top, route_target) = {
                let b = &self.bodies[&vi];
                let Some(v) = b.vehicle.as_ref() else { continue };
                let dseat = v.template.seats.iter().find(|s| s.role == SeatRole::Driver).map(|s| s.index);
                let driver = dseat.and_then(|s| v.occupants.get(&s).copied());
                let target = v.route.get(v.route_next).copied();
                (driver, v.template.kind, v.top_speed, target)
            };
            let bot = driver.and_then(|d| cmds.get(&d)).filter(|_| driver.is_some_and(|d| self.bodies[&d].autonomous));
            let mut vel = Vec3::ZERO;
            if let Some(c) = bot {
                vel = c.move_dir.normalize_or_zero().scale(c.desired_speed.clamp(0.0, top));
            } else if driver.is_some()
                && let Some(t) = route_target
            {
                let p = self.bodies[&vi].pos;
                let d = t - p;
                let last = self.bodies[&vi].vehicle.as_ref().is_some_and(|v| v.route_next + 1 >= v.route.len());
                let speed = if last { top.min(1.0 + 0.6 * d.length()) } else { top.min(30.0) };
                vel = d.normalize_or_zero().scale(speed);
                let reach = if last { 1.0 } else { 8.0 };
                if d.length() <= reach
                    && let Some(v) = self.bodies.get_mut(&vi).and_then(|b| b.vehicle.as_mut())
                {
                    v.route_next = (v.route_next + 1).min(v.route.len());
                }
            }
            let b = self.bodies.get(&vi).map_or(Vec3::ZERO, |b| b.pos);
            let mut p = b + vel.scale(dt);
            match kind {
                VehicleKind::Ground(_) => {
                    p.z = b.z;
                    let class = self.bodies[&vi].vehicle.as_ref().map_or(self.foot, |v| v.template.class);
                    match self.world.nearest_in(class, cw(p), [1.0, 1.0, 3.0]) {
                        Ok(n) => p = nv(n.pos),
                        Err(_) => {
                            p = b;
                            vel = Vec3::ZERO;
                        }
                    }
                }
                VehicleKind::Boat(_) => p.z = b.z,
                VehicleKind::Heli(_) | VehicleKind::Plane(_) => {
                    if let Some(g) = self.ground_below(p)
                        && p.z < g.z
                    {
                        p.z = g.z;
                    }
                }
            }
            if let Some(body) = self.bodies.get_mut(&vi) {
                body.pos = p;
                body.vel = vel;
            }
        }
        // 3. Soldiers.
        let ids: Vec<u32> = self.bodies.iter().filter(|(_, b)| b.vehicle.is_none()).map(|(&k, _)| k).collect();
        for id in ids {
            let b = self.bodies[&id].clone();
            if let Some((vi, _)) = b.seat {
                let v = &self.bodies[&vi];
                let (p, vel) = (v.pos, v.vel);
                if let Some(s) = self.bodies.get_mut(&id) {
                    s.pos = p;
                    s.vel = vel;
                }
                continue;
            }
            if !b.alive {
                continue;
            }
            let c = cmds.get(&id);
            let dir = c.map_or(Vec3::ZERO, |c| c.move_dir.normalize_or_zero());
            let speed = c.map_or(0.0, |c| c.desired_speed.clamp(0.0, 8.0));
            if b.falling {
                let cmd_chute = c.is_some_and(|c| (c.actions.0 & ActionFlags::DEPLOY_CHUTE.0) != 0);
                match self.falls {
                    FallModel::Kinematic => self.fall_kinematic(id, &b, dir, speed, cmd_chute),
                    FallModel::Ballistic(t) => self.fall_ballistic(id, &b, dir, speed, cmd_chute, &t),
                }
                continue;
            }
            if speed <= 1e-3 || dir.length_sq() <= 1e-6 {
                if let Some(s) = self.bodies.get_mut(&id) {
                    s.vel = Vec3::ZERO;
                }
                continue;
            }
            let step = dir.scale(speed * dt);
            let mut p = b.pos + step;
            if dir.z.abs() <= 0.2 {
                // Kept on the foot mesh: a step off it comes back to the nearest point (sliding along walls; a step
                // is 0.3 m at most, far less than any wall's hole in the mesh, so nobody slips through).
                p = self.snap(p).unwrap_or(b.pos);
            }
            if self.ceilings && p != b.pos {
                let need = self
                    .world
                    .nearest_in(self.foot, cw(p), crate::POSTURE_EXT)
                    .ok()
                    .and_then(|n| self.world.poly_attrs(n.poly))
                    .map_or(NavPosture::Stand, |a| crate::posture_of(a.flags));
                let flags = c.map_or(0, |c| c.actions.0);
                let fits = match need {
                    NavPosture::Stand => true,
                    NavPosture::Crouch => flags & (ActionFlags::CROUCH.0 | ActionFlags::PRONE.0) != 0,
                    NavPosture::Prone => flags & ActionFlags::PRONE.0 != 0,
                };
                if !fits {
                    p = b.pos;
                    self.ceiling_stops += 1;
                }
            }
            let vel = (p - b.pos).scale(1.0 / dt);
            if let Some(s) = self.bodies.get_mut(&id) {
                s.pos = p;
                s.vel = vel;
            }
        }
        if self.tick.is_multiple_of(10) {
            for b in self.bodies.values_mut() {
                b.trail.push(b.pos);
            }
        }
    }

    /// CW12's fall (the goldens record it): see [`FallModel::Kinematic`].
    fn fall_kinematic(&mut self, id: u32, b: &Body, dir: Vec3, speed: f32, cmd_chute: bool) {
        let dt = self.dt;
        let chute = b.chute || b.chute_key || cmd_chute;
        let mut vel = if chute {
            let mut v = dir.scale(speed.min(6.0));
            v.z = v.z.clamp(-6.0, -1.0);
            v
        } else {
            Vec3::new(0.0, 0.0, -20.0)
        };
        let sink = -vel.z;
        let mut p = b.pos + vel.scale(dt);
        let mut landed = false;
        if let Some(g) = self.ground_below(b.pos)
            && p.z <= g.z + 0.05
        {
            p = g;
            vel = Vec3::ZERO;
            landed = true;
        }
        let tick = self.tick;
        if let Some(s) = self.bodies.get_mut(&id) {
            s.pos = p;
            s.vel = vel;
            s.chute = chute;
            if landed {
                s.falling = false;
                s.chute = false;
                s.chute_key = false;
                s.landed_tick = Some(tick);
                s.landing_sink_mps = sink;
            }
        }
        if landed {
            self.landings += 1;
        }
    }

    /// Gravity, a canopy that opens over [`ChuteTuning::deploy_s`], landing damage: see [`FallModel::Ballistic`].
    fn fall_ballistic(&mut self, id: u32, b: &Body, dir: Vec3, speed: f32, cmd_chute: bool, t: &ChuteTuning) {
        let dt = self.dt;
        let deploy = !b.chute && (b.chute_key || cmd_chute);
        let chute = b.chute || deploy;
        let mut vel;
        let mut open_s = b.chute_open_s;
        if chute {
            // The sink eases linearly from the deploy's to the canopy's over what is left of the opening time.
            if deploy {
                open_s = 0.0;
            }
            let left = t.deploy_s - open_s;
            let now = -b.vel.z;
            let sink = if left <= dt { t.sink_mps } else { now + (t.sink_mps - now) * (dt / left) };
            open_s += dt;
            let full = t.deploy_s <= 0.0 || open_s >= t.deploy_s;
            let glide = if full { t.glide_mps } else { 0.25 * t.glide_mps };
            let h = Vec3::new(dir.x, dir.y, 0.0).normalize_or_zero().scale(speed.min(glide));
            vel = Vec3::new(h.x, h.y, -sink);
        } else {
            let h = Vec3::new(dir.x, dir.y, 0.0).normalize_or_zero().scale(speed.min(t.air_steer_mps));
            let vz = (b.vel.z - t.gravity * dt).max(-t.terminal_mps);
            vel = Vec3::new(h.x, h.y, vz);
        }
        let sink = -vel.z;
        let mut p = b.pos + vel.scale(dt);
        let mut landed = false;
        if let Some(g) = self.ground_below(b.pos)
            && p.z <= g.z + 0.05
        {
            p = g;
            vel = Vec3::ZERO;
            landed = true;
        }
        let damage = if landed { t.landing_damage(sink) } else { 0.0 };
        let tick = self.tick;
        let (mut hurt, mut killed) = (0.0, false);
        if let Some(s) = self.bodies.get_mut(&id) {
            s.pos = p;
            s.vel = vel;
            s.chute = chute;
            s.chute_open_s = open_s;
            s.chute_key = false;
            if landed {
                s.falling = false;
                s.chute = false;
                s.chute_open_s = 0.0;
                s.landed_tick = Some(tick);
                s.landing_sink_mps = sink;
                if damage > 0.0 {
                    hurt = (damage * s.max_health).min(s.health);
                    s.health -= hurt;
                    if damage >= 1.0 || s.health <= 0.0 {
                        s.health = 0.0;
                        s.alive = false;
                        killed = true;
                    }
                }
            }
        }
        if deploy {
            self.chute_deploys += 1;
        }
        if landed {
            self.landings += 1;
            if hurt > 0.0 {
                self.pending_events.push(WorldEvent::DamageTaken {
                    victim: EntityId::new(id, 0),
                    attacker: None,
                    amount: hurt,
                    impact_pos: p,
                });
            }
            if killed {
                self.fall_deaths += 1;
            }
        }
    }
}
