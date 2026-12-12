//! A deterministic headless host for the CW12 scenarios: nemesis's `WorldStepInput` / `WorldStepOutput` loop over a
//! causeway world, with seats, vehicles, falls and scheduled navigation events (nemesis-sim's `SimArena` has none of
//! these: it is a flat box).
//!
//! Kinematic, on purpose (the bots, the bridge and the planner are what is tested, not vehicle physics):
//! - **Soldiers** walk at the commanded speed (at most 8 m/s), kept on the foot mesh (a step off it comes back to the
//!   nearest point, which slides along walls). A command with a vertical part (a ladder, a jump) moves freely in 3-D.
//! - **Vehicles** move where their driver's command points, at the commanded speed (capped at the kind's top speed):
//!   ground vehicles on their class's mesh, boats at the waterline, aircraft in 3-D. They translate only (no yaw), so
//!   seat points stay where the planner expects them. A vehicle whose driver is not a bot follows its autopilot
//!   route (a scripted pilot), if any.
//! - **Seats**: `Mount` within the seat's entry radius (+1 m) of its entry point takes a free seat; `Dismount` puts
//!   the soldier at the exit point (onto the foot mesh, or into a fall from an aircraft in the air). Both are
//!   reported to nemesis as `SeatOccupancy` navigation events (recorded in replays).
//! - **Falls**: a soldier out of an aircraft falls under a canopy (`DEPLOY_CHUTE`) along its command, sinking 1 to
//!   6 m/s, or at 20 m/s without one, and lands on the foot mesh.
//! - **Scheduled events** (destruction, doors, damage) enter the input at their tick; navigation events are also
//!   applied to the host's own world (rebuilt at once), so walls fall for the host as for the bots.

#![allow(dead_code)]

use std::collections::BTreeMap;

use causeway_build::rebuild::Rebuilder;
use causeway_nemesis::VehicleTemplate;
use causeway_runtime::multimodal::{SeatRole, VehicleKind};
use causeway_runtime::{AgentClassId, NavEvent as CwEvent, RebuildBudget, Shape, World};
use nemesis_nav::NavEvent;
use nemesis_proto::{
    ActionFlags, EntityId, EntitySpawn, EntityStateFlags, EntityUpdate, FactionId, LocomotionDomain, SeatCommand, Tick,
    Transform, Vec3, WorldEvent, WorldStepInput, WorldStepOutput,
};

/// A vehicle body.
#[derive(Clone, Debug)]
pub struct VehicleBody {
    pub template: VehicleTemplate,
    /// Seat -> occupant entity index.
    pub occupants: BTreeMap<u8, u32>,
    pub top_speed: f32,
    /// Scripted pilot: points to fly (or drive) through, and the next one.
    pub route: Vec<Vec3>,
    pub route_next: usize,
}

/// An entity of the arena.
#[derive(Clone, Debug)]
pub struct Body {
    pub id: EntityId,
    pub faction: FactionId,
    pub domain: LocomotionDomain,
    pub pos: Vec3,
    pub vel: Vec3,
    pub yaw: f32,
    pub health: f32,
    pub max_health: f32,
    pub alive: bool,
    pub autonomous: bool,
    /// (vehicle entity index, seat) the soldier sits in.
    pub seat: Option<(u32, u8)>,
    pub falling: bool,
    pub chute: bool,
    pub vehicle: Option<VehicleBody>,
    /// Positions every 10 ticks (for measurements).
    pub trail: Vec<Vec3>,
}

/// The host.
pub struct Arena {
    pub world: World<'static>,
    builder: Rebuilder,
    pub foot: AgentClassId,
    pub dt: f32,
    pub bodies: BTreeMap<u32, Body>,
    next: u32,
    pending_spawns: Vec<EntitySpawn>,
    pending_events: Vec<WorldEvent>,
    scheduled: Vec<(u64, WorldEvent)>,
    pub mounts: u32,
    pub dismounts: u32,
    pub landings: u32,
    pub tick: u64,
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
    pub fn new(bytes: &'static [u8], foot: AgentClassId) -> Self {
        let world = World::load(bytes).expect("arena world");
        let builder = Rebuilder::new(&world.classes().to_vec());
        Self {
            world,
            builder,
            foot,
            dt: 1.0 / 30.0,
            bodies: BTreeMap::new(),
            next: 0,
            pending_spawns: Vec::new(),
            pending_events: Vec::new(),
            scheduled: Vec::new(),
            mounts: 0,
            dismounts: 0,
            landings: 0,
            tick: 0,
        }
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
                vehicle: None,
                trail: vec![pos],
            },
        );
        id
    }

    /// A bot soldier on foot (snapped onto the foot mesh).
    pub fn soldier(&mut self, faction: FactionId, pos: Vec3) -> EntityId {
        let p = self.world.nearest_in(self.foot, cw(pos), [4.0, 4.0, 4.0]).map_or(pos, |n| nv(n.pos));
        self.spawn(faction, LocomotionDomain::Foot, p, true)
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

    pub fn body(&self, e: EntityId) -> &Body {
        &self.bodies[&e.index()]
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
        self.world.rebuild(RebuildBudget { tiles: u32::MAX, time: None, compact: false }, &self.builder);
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

    fn ground_below(&self, p: Vec3) -> Option<Vec3> {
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
                    if let Some(b) = self.bodies.get_mut(&id) {
                        b.seat = None;
                        b.vel = Vec3::ZERO;
                        match landed {
                            Some(p) => b.pos = p,
                            None => {
                                b.pos = exit;
                                b.falling = true;
                                b.chute = chute;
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
            let c = cmds.get(&id);
            let dir = c.map_or(Vec3::ZERO, |c| c.move_dir.normalize_or_zero());
            let speed = c.map_or(0.0, |c| c.desired_speed.clamp(0.0, 8.0));
            if b.falling {
                let chute = b.chute || c.is_some_and(|c| (c.actions.0 & ActionFlags::DEPLOY_CHUTE.0) != 0);
                let mut vel = if chute {
                    let mut v = dir.scale(speed.min(6.0));
                    v.z = v.z.clamp(-6.0, -1.0);
                    v
                } else {
                    Vec3::new(0.0, 0.0, -20.0)
                };
                let mut p = b.pos + vel.scale(dt);
                let mut landed = false;
                if let Some(g) = self.ground_below(b.pos)
                    && p.z <= g.z + 0.05
                {
                    p = g;
                    vel = Vec3::ZERO;
                    landed = true;
                }
                if let Some(s) = self.bodies.get_mut(&id) {
                    s.pos = p;
                    s.vel = vel;
                    s.chute = chute;
                    if landed {
                        s.falling = false;
                        s.chute = false;
                    }
                }
                if landed {
                    self.landings += 1;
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
}
