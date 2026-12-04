//! Many infantry agents steered together: path following ([`crate::infantry`]) plus ORCA ([`crate::orca`]) against
//! each other, against outside movers (players, vehicles: [`Crowd::set_external`]) and against the navmesh walls
//! near each agent ([`World::boundary_segments`], cached per agent and refreshed after it moves
//! `wall_refresh_dist` metres, every `wall_refresh_ticks` ticks, or when the world changes).
//!
//! Synchronous update: every agent solves against the velocities of the previous tick, agents in insertion order,
//! neighbours nearest first with ties by id, so the outcome does not depend on anything but the inputs. The host
//! moves the bodies (the engine does) and reports their positions and velocities back with [`Crowd::set_state`]
//! before the next tick. Neighbour search is a scan of all agents (64 agents: 4,096 distance tests a tick); a grid
//! is the next step if crowds grow past a few hundred.

use causeway_runtime::{AgentClassId, AreaCosts, NavPoint, Path, WallSegment, World};

use crate::infantry::{InfantryFollower, InfantryParams, Preferred};
use crate::orca::{Neighbour, Orca, OrcaParams, Wall};
use crate::output::{Status, Tick};
use crate::v2::{V2, dot, len, norm, rot, sin_cos, sub, xy, xy32};

/// Crowd parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrowdParams {
    /// ORCA's parameters.
    pub orca: OrcaParams,
    /// Walls are gathered within this radius, metres (3 m: the obstacle horizon's reach, 0.6 s x 3.5 m/s, plus the
    /// refresh distance and slack).
    pub wall_query_radius: f32,
    /// ... and this height, metres.
    pub wall_query_dz: f32,
    /// Re-gather after moving this far, metres.
    pub wall_refresh_dist: f64,
    /// ... or after this many ticks.
    pub wall_refresh_ticks: u64,
    /// An agent is on the mesh within this distance in plan of it (metres) ...
    pub snap_xy: f32,
    /// ... and this height.
    pub snap_z: f32,
    /// Keep-right convention: with a neighbour within `bias_dist`, the preferred velocity turns this many radians
    /// clockwise, so two agents meeting head-on, or a ring of agents crossing, pass each other the same way
    /// instead of mirroring each other into a standstill (ORCA's symmetric deadlock).
    pub pass_bias: f64,
    /// See `pass_bias`, metres.
    pub bias_dist: f64,
    /// A deterministic per-agent, per-tick jitter of the preferred direction, at most this many radians (RVO2's
    /// examples use a random one to the same end).
    pub jitter: f64,
    /// Standoffs in a single-file gap (a door ORCA cannot share): when two agents within `standoff_dist` metres
    /// have both been slower than 0.3 m/s for `standoff_time` seconds though they want to move, one gives way for
    /// `yield_time` seconds: facing each other, the larger id backs off along its path; else the one behind (the
    /// larger id when side by side) stands still.
    pub standoff_time: f64,
    /// See `standoff_time`, metres.
    pub standoff_dist: f64,
    /// See `standoff_time`: the longest yield, seconds.
    pub yield_time: f64,
    /// A head-on yield ends early, after at least `yield_min` seconds, once the agent given way to is farther than
    /// this, metres; a same-way yield (standing still) lasts `yield_min`.
    pub yield_clear: f64,
    /// See `yield_clear`, seconds.
    pub yield_min: f64,
}

impl Default for CrowdParams {
    fn default() -> Self {
        Self {
            orca: OrcaParams::default(),
            wall_query_radius: 3.0,
            wall_query_dz: 1.5,
            wall_refresh_dist: 0.75,
            wall_refresh_ticks: 15,
            snap_xy: 1.0,
            snap_z: 1.5,
            pass_bias: 0.15,
            bias_dist: 3.0,
            jitter: 0.05,
            standoff_time: 0.5,
            standoff_dist: 1.6,
            yield_time: 4.0,
            yield_clear: 2.5,
            yield_min: 1.0,
        }
    }
}

/// One crowd member.
#[derive(Clone, Debug)]
pub struct CrowdAgent {
    /// Stable id.
    pub id: u32,
    /// Navigation class.
    pub class: AgentClassId,
    /// Its path follower.
    pub follower: InfantryFollower,
    /// Position (from the host).
    pub pos: [f64; 3],
    /// Velocity in plan (from the host).
    pub vel: V2,
    /// Where it is on the mesh (refreshed each tick).
    pub nav: Option<NavPoint>,
    walls: Vec<Wall>,
    walls_at: [f64; 3],
    walls_tick: u64,
    walls_epoch: u64,
    walls_valid: bool,
    slow_ticks: u32,
    yield_until: u64,
    yield_from: u64,
    yield_back: bool,
    yield_to: usize,
}

/// A crowd of infantry agents.
#[derive(Clone, Debug, Default)]
pub struct Crowd {
    /// Parameters.
    pub params: CrowdParams,
    agents: Vec<CrowdAgent>,
    external: Vec<Neighbour>,
    costs: Vec<(AgentClassId, AreaCosts)>,
    orca: Orca,
    nbuf: Vec<Neighbour>,
    segs: Vec<WallSegment>,
    prefs: Vec<Preferred>,
    ticks: Vec<Tick>,
    tick: u64,
}

impl Crowd {
    /// An empty crowd.
    pub fn new(params: CrowdParams) -> Self {
        Self { params, ..Self::default() }
    }

    /// Add an agent; returns its index.
    pub fn add(&mut self, id: u32, class: AgentClassId, params: InfantryParams, pos: [f64; 3], yaw: f64) -> usize {
        self.agents.push(CrowdAgent {
            id,
            class,
            follower: InfantryFollower::new(params, yaw),
            pos,
            vel: [0.0, 0.0],
            nav: None,
            walls: Vec::new(),
            walls_at: pos,
            walls_tick: 0,
            walls_epoch: 0,
            walls_valid: false,
            slow_ticks: 0,
            yield_until: 0,
            yield_from: 0,
            yield_back: false,
            yield_to: 0,
        });
        self.agents.len() - 1
    }

    /// The agents.
    pub fn agents(&self) -> &[CrowdAgent] {
        &self.agents
    }

    /// One agent, mutable (its follower, e.g. to hand it a path).
    pub fn agent_mut(&mut self, i: usize) -> &mut CrowdAgent {
        &mut self.agents[i]
    }

    /// Hand agent `i` a path.
    pub fn set_path(&mut self, i: usize, path: Path) {
        self.agents[i].follower.set_path(path);
    }

    /// The host's measured state of agent `i`.
    pub fn set_state(&mut self, i: usize, pos: [f64; 3], vel: V2) {
        let a = &mut self.agents[i];
        a.pos = pos;
        a.vel = vel;
    }

    /// Movers outside the crowd (players, vehicles) that do not avoid the bots: they get responsibility 1.
    pub fn set_external(&mut self, movers: &[Neighbour]) {
        self.external.clear();
        self.external.extend(movers.iter().map(|m| Neighbour { responsibility: 1.0, ..*m }));
    }

    fn costs_for(&mut self, w: &World<'_>, c: AgentClassId) -> AreaCosts {
        if let Some(&(_, k)) = self.costs.iter().find(|(id, _)| *id == c) {
            return k;
        }
        let k = w.class(c).map(|cl| AreaCosts::for_class(&cl)).unwrap_or(AreaCosts {
            area: [1000; 8],
            posture: [1000; 3],
            link: [1000; 8],
            link_fixed: [0; 8],
        });
        self.costs.push((c, k));
        k
    }

    /// Find standoffs (two agents in contact, both slow for `standoff_time` though they want to move) and make one
    /// give way: facing each other, the larger id backs off along its path; otherwise the one behind (along their
    /// mean direction; the larger id when side by side) stands still for `yield_time`.
    fn standoffs(&mut self, p: CrowdParams) {
        for (a, pref) in self.agents.iter_mut().zip(&self.prefs) {
            let wants = pref.status == Status::Moving && len(pref.vel) > 1.0;
            a.slow_ticks = if wants && len(a.vel) < 0.3 { a.slow_ticks + 1 } else { 0 };
        }
        let n = self.agents.len();
        for i in 0..n {
            let need = (p.standoff_time / self.agents[i].follower.params.dt).ceil() as u32;
            if self.agents[i].slow_ticks < need || self.tick < self.agents[i].yield_until {
                continue;
            }
            for j in 0..n {
                let (a, b) = (&self.agents[i], &self.agents[j]);
                if j == i || b.slow_ticks < need || self.tick < b.yield_until {
                    continue;
                }
                let rel = sub(xy(b.pos), xy(a.pos));
                if len(rel) > p.standoff_dist || (a.pos[2] - b.pos[2]).abs() > 1.5 {
                    continue;
                }
                let (ua, ub) = (norm(self.prefs[i].vel), norm(self.prefs[j].vel));
                let (loser, back) = if dot(ua, ub) <= -0.5 {
                    (if a.id > b.id { i } else { j }, true)
                } else {
                    // Who is behind along the mean direction (b ahead of a when rel . mean > 0).
                    let mean = norm([ua[0] + ub[0], ua[1] + ub[1]]);
                    let along = dot(rel, mean);
                    let l = if along > 0.2 {
                        i
                    } else if along < -0.2 {
                        j
                    } else if a.id > b.id {
                        i
                    } else {
                        j
                    };
                    (l, false)
                };
                let ticks = (p.yield_time / self.agents[loser].follower.params.dt).ceil() as u64;
                self.agents[loser].yield_until = self.tick + ticks;
                self.agents[loser].yield_from = self.tick;
                self.agents[loser].yield_back = back;
                self.agents[loser].yield_to = if loser == i { j } else { i };
                self.agents[loser].slow_ticks = 0;
                break;
            }
        }
    }

    /// One tick for every agent: the outputs, in agent order.
    pub fn tick(&mut self, w: &World<'_>) -> &[Tick] {
        self.tick += 1;
        let p = self.params;
        self.prefs.clear();
        for i in 0..self.agents.len() {
            let class = self.agents[i].class;
            let cost = self.costs_for(w, class);
            let a = &mut self.agents[i];
            let pos32 = [a.pos[0] as f32, a.pos[1] as f32, a.pos[2] as f32];
            // Keep the last polygon while it is still under the agent; else snap again.
            a.nav = w.nearest_in(class, pos32, [p.snap_xy, p.snap_xy, p.snap_z]).ok();
            // Walls.
            let moved = len(sub(xy(a.pos), xy(a.walls_at)));
            if !a.walls_valid
                || moved > p.wall_refresh_dist
                || self.tick >= a.walls_tick + p.wall_refresh_ticks
                || w.epoch() != a.walls_epoch
            {
                let _ = w.boundary_segments(class, pos32, p.wall_query_radius, p.wall_query_dz, &cost, &mut self.segs);
                a.walls.clear();
                a.walls.extend(self.segs.iter().map(|s| Wall { a: xy32(s.a), b: xy32(s.b) }));
                a.walls_at = a.pos;
                a.walls_tick = self.tick;
                a.walls_epoch = w.epoch();
                a.walls_valid = true;
            }
            let pref = a.follower.preferred(w, &cost, a.pos, a.nav);
            self.prefs.push(pref);
        }
        self.standoffs(p);
        self.ticks.clear();
        for i in 0..self.agents.len() {
            let mut pref = self.prefs[i];
            let (dt, w_at) = (self.agents[i].follower.params.dt, self.agents[self.agents[i].yield_to].pos);
            let clear = len(sub(xy(w_at), xy(self.agents[i].pos))) > p.yield_clear;
            if self.tick < self.agents[i].yield_until
                && (clear || !self.agents[i].yield_back)
                && (self.tick - self.agents[i].yield_from) as f64 * dt >= p.yield_min
            {
                // The agent given way to has passed or left (head-on), or had its head start (same way): go on.
                self.agents[i].yield_until = self.tick;
            }
            if self.tick < self.agents[i].yield_until && pref.status == Status::Moving {
                // Back off along the path while the other is close; or stand aside.
                let k = if self.agents[i].yield_back && !clear { 1.0 } else { 0.0 };
                let u = norm(pref.vel);
                pref.vel = [-u[0] * k, -u[1] * k];
                self.agents[i].follower.hold_progress();
            }
            let a = &self.agents[i];
            let mut held = false;
            let v = if pref.avoid && pref.status != Status::Idle {
                self.nbuf.clear();
                for (j, b) in self.agents.iter().enumerate() {
                    if j == i {
                        continue;
                    }
                    // Agents on a link (ladder, jump) are not in the plane: skip them unless at the same height.
                    if (b.pos[2] - a.pos[2]).abs() > 1.5 {
                        continue;
                    }
                    self.nbuf.push(Neighbour {
                        id: b.id,
                        pos: xy(b.pos),
                        vel: b.vel,
                        radius: b.follower.params.radius,
                        responsibility: 0.5,
                    });
                }
                self.nbuf.extend_from_slice(&self.external);
                let fp = a.follower.params;
                let me = xy(a.pos);
                let crowded = self.nbuf.iter().any(|n| len(sub(n.pos, me)) <= p.bias_dist);
                let pv = if crowded { perturb(pref.vel, a.id, self.tick, p.pass_bias, p.jitter) } else { pref.vel };
                let v = self.orca.solve(&p.orca, me, a.vel, fp.radius, fp.max_speed, pv, &self.nbuf, &a.walls);
                held = crowded && len(v) < 0.5 * len(pref.vel);
                v
            } else {
                pref.vel
            };
            if held {
                self.agents[i].follower.hold_progress();
            }
            let t = self.agents[i].follower.output(&pref, v);
            self.ticks.push(t);
        }
        &self.ticks
    }
}

/// `v` turned clockwise by `bias` plus a jitter in `-jitter ..= jitter` from (agent id, tick) (a 32-bit mix, no
/// state): deterministic on every host.
fn perturb(v: V2, id: u32, tick: u64, bias: f64, jitter: f64) -> V2 {
    let mut h = id.wrapping_mul(0x9E37_79B9) ^ (tick as u32).wrapping_mul(0x85EB_CA6B);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    let u = (h as f64 / u32::MAX as f64) * 2.0 - 1.0;
    let (s, c) = sin_cos(-bias + jitter * u);
    rot(v, s, c)
}
