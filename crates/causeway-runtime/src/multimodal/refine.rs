//! Lazy leg refinement: turn a leg's abstract route into the geometry its controller follows
//! (docs/explanation/techniques.md 3.8.1).
//!
//! - **Foot**: a CW3 polygon corridor searched inside the tiles the leg's abstract route crosses ([`Leg::tiles`]),
//!   so the refined path keeps the route the multimodal search chose (a sheltered flank stays a flank); anywhere if
//!   that fails. Off-mesh links on it are listed as [`Action`]s ([`actions_of`]).
//! - **Ground vehicles and boats**: the same corridor, then the CW6 / CW7 first window on it
//!   ([`VehiclePlanner::with_corridor`]); the executor plans the next windows as it drives.
//! - **Helicopters**: a CW8 flight to the leg's end (a landing spot, or the jump point), threatened (low, with the
//!   danger as the flight's exposure) when the plan used danger, else in transit.
//! - **Aeroplanes**: the CW8 take-off roll and climb-out on the leg's lane, then a landing on the exit's lane or a
//!   Dubins-airplane flight to the jump point.
//! - **Swims and falls**: their two points.
//!
//! A refinement that fails falls back to the leg's route as [`Geometry::Points`] (the executor replans from there).
//! Every refiner is time-sliced and deterministic like the search.

use causeway_format::nav::LinkKind;

use super::env::{AirLayer, MmEnv};
use super::{Action, Geometry, Leg, MmOptions, Mode, Vehicle, VehicleKind};
use crate::air::dubins3::Pose3;
use crate::air::{HeliLayer, HeliPlanner, HeliSpec, PlanePath, Threat};
use crate::cost::AreaCosts;
use crate::geom::P3;
use crate::hpa::path_from;
use crate::query::{NodePool, PolySearch, Tiles, corridor};
use crate::vehicle::fmath::atan2;
use crate::vehicle::{Pose, VehiclePlanOptions, VehiclePlanner, VehicleSpec};
use crate::{Path, WaypointKind, World, to32};

/// What follows a corridor search (held in a box with the search).
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug)]
enum Then {
    Foot,
    Vehicle { spec: VehicleSpec, boat: bool, start: Pose, goal: Pose },
}

#[derive(Clone, Debug)]
struct Corr {
    ci: usize,
    costs: AreaCosts,
    start: (u32, P3),
    goal: (u32, P3),
    pool: NodePool,
    search: PolySearch,
    restricted: bool,
    then: Then,
}

enum St<'e> {
    Corridor(Box<Corr>),
    Vehicle(Box<VehiclePlanner>),
    Heli(Box<HeliPlanner<'e>>, &'e HeliLayer<'e, 'e>),
    Done(Option<Geometry>),
}

/// A time-sliced refinement of one leg.
pub struct LegRefiner<'e> {
    st: St<'e>,
    fallback: Vec<P3>,
    /// Work done (polygon, lattice or flight-search expansions).
    pub work: u64,
}

impl std::fmt::Debug for LegRefiner<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let st = match &self.st {
            St::Corridor(_) => "corridor",
            St::Vehicle(_) => "vehicle",
            St::Heli(..) => "heli",
            St::Done(_) => "done",
        };
        f.debug_struct("LegRefiner").field("state", &st).field("work", &self.work).finish()
    }
}

fn p64(p: [f32; 3]) -> P3 {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

fn heading(a: P3, b: P3) -> f64 {
    if (b[0] - a[0]).abs() + (b[1] - a[1]).abs() < 1e-9 { 0.0 } else { atan2(b[1] - a[1], b[0] - a[0]) }
}

impl<'e> LegRefiner<'e> {
    /// Prepare the refinement of `leg` (a leg of a plan made with `options`, using `vehicles`).
    pub fn new(world: &World<'_>, env: &'e MmEnv<'e>, leg: &Leg, options: &MmOptions, vehicles: &[Vehicle]) -> Self {
        let fallback = leg.route.clone();
        let st = Self::start(world, env, leg, options, vehicles).unwrap_or(St::Done(None));
        Self { st, fallback, work: 0 }
    }

    fn start(
        world: &World<'_>,
        env: &'e MmEnv<'e>,
        leg: &Leg,
        options: &MmOptions,
        vehicles: &[Vehicle],
    ) -> Option<St<'e>> {
        let veh = leg.vehicle.and_then(|id| vehicles.iter().find(|v| v.id == id));
        match leg.mode {
            Mode::Swim | Mode::Parachute => Some(St::Done(Some(Geometry::Points(leg.route.clone())))),
            Mode::Foot => Self::corridor(world, leg, Then::Foot),
            Mode::Ground | Mode::Boat => {
                let v = veh?;
                let spec = match v.kind {
                    VehicleKind::Ground(s) | VehicleKind::Boat(s) => s,
                    _ => return None,
                };
                let next = leg.route.get(1).copied().unwrap_or(leg.end);
                let near = ((v.pos[0] - leg.start[0]).powi(2) + (v.pos[1] - leg.start[1]).powi(2)).sqrt() < 6.0;
                let yaw = if near { v.yaw } else { heading(leg.start, next) };
                let n = leg.route.len();
                let gyaw = leg.end_yaw.unwrap_or_else(|| if n >= 2 { heading(leg.route[n - 2], leg.end) } else { yaw });
                let then = Then::Vehicle {
                    spec,
                    boat: leg.mode == Mode::Boat,
                    start: Pose { pos: leg.start, yaw },
                    goal: Pose { pos: leg.end, yaw: gyaw },
                };
                Self::corridor(world, leg, then)
            }
            Mode::Heli => {
                let v = veh?;
                let spec = match v.kind {
                    VehicleKind::Heli(s) => s,
                    _ => HeliSpec::default(),
                };
                let Some(AirLayer::Heli(layer)) = env.layer(v.class) else { return None };
                let threat = if options.use_danger { Threat::Threatened } else { Threat::Transit };
                let mut p = HeliPlanner::new(layer, leg.start, leg.end, threat, spec).ok()?;
                if options.use_danger {
                    p = p.with_exposure(&env.heli_exposure);
                }
                Some(St::Heli(Box::new(p), layer))
            }
            Mode::Plane => {
                let v = veh?;
                let Some(AirLayer::Plane(pl)) = env.layer(v.class) else { return None };
                let field = pl.field;
                let mut path = PlanePath::default();
                let lane = leg.actions.iter().find_map(|(_, a)| match a {
                    Action::TakeOff { lane: Some(l), .. } => Some(*l as usize),
                    _ => None,
                });
                let mut from = Pose3 { pos: leg.start, yaw: v.yaw };
                if let Some(ln) = lane.and_then(|l| field.lanes.get(l)) {
                    path = pl.takeoff(ln);
                    let last = path.points.last()?;
                    from = Pose3 { pos: last.pos, yaw: last.yaw };
                }
                let rest = match leg.exit {
                    Action::Land { lane: Some(l), .. } => pl.landing(from, field.lanes.get(l as usize)?).ok()?,
                    _ => {
                        let yaw = heading(from.pos, leg.end);
                        pl.plan(from, Pose3 { pos: leg.end, yaw }).ok()?
                    }
                };
                let t0 = path.points.last().map_or(0.0, |p| p.t);
                let skip = usize::from(!path.points.is_empty());
                path.points.extend(rest.points.into_iter().skip(skip).map(|mut p| {
                    p.t += t0;
                    p
                }));
                path.raised += rest.raised;
                path.inserted += rest.inserted;
                path.violations += rest.violations;
                Some(St::Done(Some(Geometry::Plane(Box::new(path)))))
            }
        }
    }

    fn corridor(world: &World<'_>, leg: &Leg, then: Then) -> Option<St<'e>> {
        let class = leg.class?;
        let ci = world.class_index(class).ok()?;
        let m = &world.meshes[ci];
        let costs = AreaCosts::for_class(&m.class);
        let ext = [3.0f32, 3.0, 4.0];
        let s = world.nearest_in(class, to32(leg.start), ext).ok()?;
        let g = world.nearest_in(class, to32(leg.end), ext).ok()?;
        let start = (s.poly.id, p64(s.pos));
        let goal = (g.poly.id, p64(g.pos));
        let restricted = world.hpa_of(ci).is_some() && !leg.tiles.is_empty();
        let tiles = if restricted { Self::tile_set(world, ci, leg, start.0, goal.0) } else { Tiles::All };
        let mut pool = NodePool::default();
        let search = PolySearch::new(&mut pool, m, ci, start.0, start.1, Some(goal), tiles, false, &costs);
        Some(St::Corridor(Box::new(Corr { ci, costs, start, goal, pool, search, restricted, then })))
    }

    fn tile_set(world: &World<'_>, ci: usize, leg: &Leg, a: u32, b: u32) -> Tiles {
        let m = &world.meshes[ci];
        let mut set = vec![false; m.slots.len()];
        for t in &leg.tiles {
            if t.layer == m.class.layer
                && let Some(&s) = m.by_tile.get(&(t.tx, t.ty))
            {
                set[s as usize] = true;
            }
        }
        for gid in [a, b] {
            if let Some(x) = set.get_mut(m.slot_of(gid) as usize) {
                *x = true;
            }
        }
        Tiles::Set(set)
    }

    /// Do up to `budget` units of work. `Some`: the geometry (the leg's route as points if refining failed).
    pub fn step(&mut self, world: &World<'_>, budget: u64) -> Option<Geometry> {
        let mut budget = budget.max(1);
        loop {
            match &mut self.st {
                St::Done(g) => {
                    let g = g.take().unwrap_or_else(|| Geometry::Points(self.fallback.clone()));
                    self.st = St::Done(None);
                    return Some(g);
                }
                St::Corridor(c) => {
                    let before = budget;
                    let m = &world.meshes[c.ci];
                    c.search.run(world, &mut c.pool, &c.costs, &mut budget);
                    self.work += before - budget;
                    if !c.search.finished {
                        return None;
                    }
                    if !c.search.found {
                        if c.restricted {
                            // The route's tiles changed under it: search anywhere.
                            c.restricted = false;
                            c.search = PolySearch::new(
                                &mut c.pool,
                                m,
                                c.ci,
                                c.start.0,
                                c.start.1,
                                Some(c.goal),
                                Tiles::All,
                                false,
                                &c.costs,
                            );
                        } else {
                            self.st = St::Done(None);
                        }
                    } else {
                        let corr = corridor(&c.pool, c.goal.0);
                        let cost = c.pool.g[c.goal.0 as usize];
                        let path = path_from(world, c.ci, &corr, c.start, c.goal, cost, c.restricted, false);
                        self.st = match c.then.clone() {
                            Then::Foot => St::Done(Some(Geometry::Foot(path))),
                            Then::Vehicle { spec, boat, start, goal } => {
                                let class = crate::AgentClassId(world.meshes[c.ci].class.id);
                                let opts =
                                    if boat { VehiclePlanOptions::boat() } else { VehiclePlanOptions::default() };
                                match VehiclePlanner::with_corridor(world, class, spec, start, 0.0, goal, path, opts) {
                                    Ok(p) => St::Vehicle(Box::new(p)),
                                    Err(_) => St::Done(None),
                                }
                            }
                        };
                    }
                    if budget == 0 {
                        return None;
                    }
                }
                St::Vehicle(p) => {
                    let before = p.work;
                    let out = p.step(world, budget);
                    let used = p.work - before;
                    self.work += used;
                    budget = budget.saturating_sub(used.max(1));
                    match out {
                        None => return None,
                        Some(Ok(plan)) => self.st = St::Done(Some(Geometry::Vehicle(Box::new(plan)))),
                        Some(Err(_)) => self.st = St::Done(None),
                    }
                }
                St::Heli(p, layer) => {
                    let before = p.expansions();
                    let out = p.step(layer, budget.min(u32::MAX as u64) as u32);
                    let used = (p.expansions() - before) as u64;
                    self.work += used;
                    budget = budget.saturating_sub(used.max(1));
                    match out {
                        None => return None,
                        Some(Ok(plan)) => self.st = St::Done(Some(Geometry::Heli(Box::new(plan)))),
                        Some(Err(_)) => self.st = St::Done(None),
                    }
                }
            }
        }
    }

    /// Refine to completion.
    pub fn run(&mut self, world: &World<'_>) -> Geometry {
        loop {
            if let Some(g) = self.step(world, u64::MAX / 4) {
                return g;
            }
        }
    }
}

/// The off-mesh link traversals of a foot path: (waypoint index of the link's start, action).
pub fn actions_of(path: &Path) -> Vec<(u32, Action)> {
    let mut out = Vec::new();
    for (i, w) in path.points.iter().enumerate() {
        if let WaypointKind::LinkStart { kind, reference } = w.kind {
            let a = match kind {
                LinkKind::Ladder => Action::Ladder(reference),
                LinkKind::JumpUp => Action::JumpUp(reference),
                LinkKind::Drop => Action::Drop(reference),
                LinkKind::Breach => Action::Breach(reference),
                LinkKind::Door => Action::Door(reference),
                LinkKind::Parachute => Action::Parachute { vehicle: None, drop: Some(reference) },
            };
            out.push((i as u32, a));
        }
    }
    out
}
