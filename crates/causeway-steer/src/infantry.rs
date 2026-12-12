//! Infantry path following (docs/explanation/techniques.md 3.9.1): a CW3 [`Path`] followed corner by corner with
//! visibility-based shortcuts, link traversals by waypoint kind, arrival, posture from the polygon flags, and
//! re-plan triggers (stamp, stuck, off path, blocked). Local avoidance is [`crate::orca`]; [`crate::crowd`] runs
//! both for many agents.
//!
//! The follower never plans: it reports [`Replan`] and keeps steering on the old path until the host hands it a new
//! one ([`InfantryFollower::set_path`]).
//!
//! **Visibility optimisation** (Detour's `optimizePathVisibility` in spirit): every few ticks, and whenever the
//! steered-to waypoint changes, surface raycasts ([`World::raycast`]) from the agent towards the waypoints ahead
//! pick the farthest one in straight, unobstructed reach (never past a link start, at most `lookahead` metres ahead,
//! at the same height). An agent pushed off its line by avoidance therefore heads for the next visible corner
//! instead of walking back to the line. If the current waypoint is hidden (the agent was pushed behind a corner),
//! a short plain-A* search from the agent to it re-funnels locally (its corners are spliced in, at most every
//! `repair_every` seconds); if that fails too, the waypoint is steered to anyway and a [`Replan::Blocked`] follows
//! after `blocked_time`.
//!
//! **Waypoint kinds** (CW3's `WaypointKind`): at a `LinkStart` the follower starts a [`Traversal`]: `Ladder` holds
//! forward (throttle 1) towards the link's end, looking up or down the ladder; `JumpUp` presses jump for
//! `jump_ticks` while moving at the ledge; `Drop` walks off; `Breach` waits (status `Waiting`) until the part is
//! breached ([`World::is_breached`]) - the behaviour layer (nemesis) decides how to breach; `Door` waits while the
//! door is closed, holding `INTERACT`. A traversal ends at the link's end (`LinkEnd`).

use causeway_format::nav::{LinkKind, POLY_CROUCH, POLY_PRONE, POLY_STAND};
use causeway_runtime::{
    AgentClassId, AreaCosts, CostModel, NavPoint, Path, PlanOptions, Waypoint, WaypointKind, World,
};

use crate::output::{Buttons, Controller, Replan, Status, SteerOutput, Tick};
use crate::v2::{V2, atan2, clamp_len, closest_on_seg, dist3, dot, len, norm, p64, scale, sub, wrap_pi, xy};

/// Infantry steering parameters (per class; values [E] until measured in game, CW13).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InfantryParams {
    /// Top speed, m/s (the class's `speed_mmps`; BFBC2 run ~3.5 m/s [E]).
    pub max_speed: f64,
    /// Agent radius for avoidance, metres (the class radius, 0.4).
    pub radius: f64,
    /// A corner counts as reached within this distance in plan, metres.
    pub corner_radius: f64,
    /// Slow down within this distance of the goal, metres.
    pub slow_radius: f64,
    /// Arrived within this distance of the goal, metres.
    pub arrive_radius: f64,
    /// Visibility shortcuts at most every this many ticks.
    pub visibility_every: u32,
    /// Shortcuts look at most this far ahead along the path, metres.
    pub lookahead: f64,
    /// A shortcut target must be within this height of the ray's end, metres.
    pub shortcut_dz: f64,
    /// Stuck: the remaining path length did not drop by `stuck_progress` metres within this time, seconds.
    pub stuck_time: f64,
    /// See `stuck_time`, metres.
    pub stuck_progress: f64,
    /// Off path: farther than this from the current path leg in plan, metres.
    pub off_path: f64,
    /// Blocked: the steered-to waypoint hidden for this long, seconds.
    pub blocked_time: f64,
    /// Start a link traversal within this distance of the link start (plan), metres.
    pub link_trigger: f64,
    /// A traversal ends within this distance of the link end (plan), metres, and `link_end_dz` in height.
    pub link_end_radius: f64,
    /// See `link_end_radius`.
    pub link_end_dz: f64,
    /// Ticks the jump button is held at a `JumpUp` link.
    pub jump_ticks: u32,
    /// Look yaw turn rate, rad/s.
    pub turn_rate: f64,
    /// Local re-funnels around a corner the agent was pushed behind at most every this many seconds.
    pub repair_every: f64,
    /// Repeat an unanswered re-plan request after this long, seconds.
    pub replan_repeat: f64,
    /// The tick length, seconds.
    pub dt: f64,
}

impl Default for InfantryParams {
    fn default() -> Self {
        Self {
            max_speed: 3.5,
            radius: 0.4,
            corner_radius: 0.35,
            slow_radius: 1.5,
            arrive_radius: 0.3,
            visibility_every: 6,
            lookahead: 25.0,
            shortcut_dz: 0.6,
            stuck_time: 3.0,
            stuck_progress: 0.5,
            off_path: 2.5,
            blocked_time: 1.0,
            link_trigger: 0.6,
            link_end_radius: 0.6,
            link_end_dz: 0.6,
            jump_ticks: 6,
            turn_rate: 6.0,
            repair_every: 0.5,
            replan_repeat: 1.0,
            dt: 1.0 / 30.0,
        }
    }
}

/// An off-mesh link being traversed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Traversal {
    /// The link's kind.
    pub kind: LinkKind,
    /// The link's reference (scene link id; part index for breaches, door id for doors).
    pub reference: u32,
    /// The link's start on the mesh.
    pub from: [f64; 3],
    /// The link's end on the mesh.
    pub to: [f64; 3],
    /// The traversal is under way (false: waiting at the start for a breach or a door).
    pub active: bool,
}

/// The follower's wish before avoidance.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Preferred {
    /// Preferred velocity in plan, m/s.
    pub vel: V2,
    /// Avoid others (false while on a link: ladders and jumps are not steered around neighbours).
    pub avoid: bool,
    /// Status this tick.
    pub status: Status,
    /// A re-plan request.
    pub replan: Option<Replan>,
    /// The direction the agent should face (yaw), radians.
    pub face: f64,
    /// Look pitch, radians.
    pub pitch: f64,
    /// Buttons this tick.
    pub buttons: Buttons,
    /// 3-D movement direction override (ladders), unit.
    pub dir3: Option<[f64; 3]>,
}

/// Follows one agent's path.
#[derive(Clone, Debug)]
pub struct InfantryFollower {
    /// Parameters.
    pub params: InfantryParams,
    path: Option<Path>,
    pts: Vec<[f64; 3]>,
    /// Path length from waypoint i to the end.
    suffix: Vec<f64>,
    next: usize,
    target: usize,
    traversal: Option<Traversal>,
    tick: u64,
    vis_tick: u64,
    best_remaining: f64,
    best_at: u64,
    hidden_since: Option<u64>,
    replan_at: Option<u64>,
    jump_left: u32,
    look_yaw: f64,
    arrived: bool,
    repair_at: u64,
    /// Local repairs made (re-funnels around a corner the agent was pushed behind).
    pub repairs: u32,
}

impl InfantryFollower {
    /// A follower without a path, facing `yaw`.
    pub fn new(params: InfantryParams, yaw: f64) -> Self {
        Self {
            params,
            path: None,
            pts: Vec::new(),
            suffix: Vec::new(),
            next: 0,
            target: 0,
            traversal: None,
            tick: 0,
            vis_tick: 0,
            best_remaining: f64::INFINITY,
            best_at: 0,
            hidden_since: None,
            replan_at: None,
            jump_left: 0,
            look_yaw: yaw,
            arrived: false,
            repair_at: 0,
            repairs: 0,
        }
    }

    /// Follow `path` from now on (a new plan or a re-plan).
    pub fn set_path(&mut self, path: Path) {
        self.pts = path.points.iter().map(|q| p64(q.pos)).collect();
        self.suffix = vec![0.0; self.pts.len()];
        for i in (0..self.pts.len().saturating_sub(1)).rev() {
            self.suffix[i] = self.suffix[i + 1] + dist3(self.pts[i], self.pts[i + 1]);
        }
        self.next = 1.min(self.pts.len().saturating_sub(1));
        self.target = self.next;
        self.traversal = None;
        self.best_remaining = f64::INFINITY;
        self.best_at = self.tick;
        self.hidden_since = None;
        self.replan_at = None;
        self.jump_left = 0;
        self.vis_tick = 0;
        self.arrived = false;
        self.path = Some(path);
    }

    /// Drop the path (idle).
    pub fn clear(&mut self) {
        self.path = None;
        self.pts.clear();
        self.traversal = None;
    }

    /// The path being followed.
    pub fn path(&self) -> Option<&Path> {
        self.path.as_ref()
    }

    /// The link being traversed or waited at.
    pub fn traversal(&self) -> Option<Traversal> {
        self.traversal
    }

    /// The index of the waypoint steered to.
    pub fn target_index(&self) -> usize {
        self.target
    }

    /// A local re-funnel to the hidden waypoint `next`: a short plain-A* path from the agent to it (the class's
    /// default costs) whose corners are spliced in before it. False when there is none.
    fn repair(&mut self, w: &World<'_>, pos: [f64; 3]) -> bool {
        let Some(path) = self.path.as_ref() else { return false };
        let Some(class) = w.classes().get(path.start.poly.class as usize).map(|c| AgentClassId(c.id)) else {
            return false;
        };
        let Some(cl) = w.class(class) else { return false };
        let q = self.pts[self.next];
        let opts = PlanOptions { hierarchical: Some(false), snap_extent: [1.0, 1.0, 1.5], ..PlanOptions::default() };
        let f = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let Ok(local) = w.find_path_with(class, f(pos), f(q), &opts, AreaCosts::for_class(&cl)) else { return false };
        // Only the corners between the agent and the waypoint (not its start, not its end = the waypoint).
        let n = local.points.len();
        if n < 3
            || local
                .points
                .iter()
                .any(|x| !matches!(x.kind, WaypointKind::Start | WaypointKind::Corner | WaypointKind::End))
        {
            return false;
        }
        let ins: Vec<Waypoint> =
            local.points[1..n - 1].iter().map(|x| Waypoint { pos: x.pos, kind: WaypointKind::Corner }).collect();
        let at = self.next;
        if let Some(path) = self.path.as_mut() {
            path.points.splice(at..at, ins);
            self.pts = path.points.iter().map(|x| p64(x.pos)).collect();
        }
        self.suffix = vec![0.0; self.pts.len()];
        for i in (0..self.pts.len().saturating_sub(1)).rev() {
            self.suffix[i] = self.suffix[i + 1] + dist3(self.pts[i], self.pts[i + 1]);
        }
        self.target = self.next;
        self.repairs += 1;
        true
    }

    /// Progress is held up by others (a queue, a crowd): restart the stuck window instead of asking for a
    /// re-plan that would not help.
    pub fn hold_progress(&mut self) {
        self.best_at = self.tick;
    }

    /// The current look yaw.
    pub fn look_yaw(&self) -> f64 {
        self.look_yaw
    }

    fn kind(&self, i: usize) -> WaypointKind {
        self.path.as_ref().map_or(WaypointKind::End, |p| p.points[i].kind)
    }

    fn request(&mut self, r: Replan) -> Option<Replan> {
        let repeat = (self.params.replan_repeat / self.params.dt).ceil() as u64;
        match self.replan_at {
            Some(t) if self.tick < t + repeat => None,
            _ => {
                self.replan_at = Some(self.tick);
                Some(r)
            }
        }
    }

    /// The preferred velocity and state for this tick, before avoidance. `nav` is the agent's point on the mesh
    /// (for shortcuts, posture and the blocked test; `None` when it is off the mesh).
    pub fn preferred(
        &mut self,
        w: &World<'_>,
        cost: &dyn CostModel,
        pos: [f64; 3],
        nav: Option<NavPoint>,
    ) -> Preferred {
        self.tick += 1;
        let p = self.params;
        let mut pref = Preferred { face: self.look_yaw, avoid: true, ..Preferred::default() };
        let Some(path) = self.path.as_ref() else { return pref };
        if self.pts.len() < 2 {
            pref.status = Status::Arrived;
            return pref;
        }
        if !w.still_valid(&path.stamp) {
            pref.replan = self.request(Replan::Invalidated);
        }
        // Posture from the polygon under the agent.
        if let Some(a) = nav.and_then(|n| w.poly_attrs(n.poly)) {
            if a.flags & POLY_STAND == 0 && a.flags & POLY_CROUCH != 0 {
                pref.buttons = pref.buttons.with(Buttons::CROUCH);
            } else if a.flags & (POLY_STAND | POLY_CROUCH) == 0 && a.flags & POLY_PRONE != 0 {
                pref.buttons = pref.buttons.with(Buttons::PRONE);
            }
        }

        // A link traversal in progress (or waited for).
        if let Some(tr) = self.traversal {
            return self.traverse(w, pos, tr, pref);
        }

        let last = self.pts.len() - 1;
        // Advance past reached waypoints.
        let before = self.next;
        while self.next <= last && !self.arrived {
            let q = self.pts[self.next];
            let d = len(sub(xy(pos), xy(q)));
            let dz = (pos[2] - q[2]).abs();
            let k = self.kind(self.next);
            if let WaypointKind::LinkStart { kind, reference } = k {
                if d <= p.link_trigger.max(p.corner_radius) && dz < 1.5 {
                    let to = self.pts.get(self.next + 1).copied().unwrap_or(q);
                    let open = match kind {
                        LinkKind::Breach => w.is_breached(reference),
                        LinkKind::Door => w.is_door_open(reference),
                        _ => true,
                    };
                    let tr = Traversal { kind, reference, from: q, to, active: open };
                    self.traversal = Some(tr);
                    self.jump_left = if kind == LinkKind::JumpUp { p.jump_ticks } else { 0 };
                    return self.traverse(w, pos, tr, pref);
                }
                break;
            }
            if k == WaypointKind::End {
                if d <= p.arrive_radius && dz < 1.5 {
                    self.arrived = true;
                }
                break;
            }
            let passed = self.next < last && {
                let n = self.pts[self.next + 1];
                dot(sub(xy(pos), xy(q)), sub(xy(n), xy(q))) > 0.0 && d < 1.0
            };
            if (d <= p.corner_radius && dz < 1.5) || passed {
                self.next += 1;
            } else {
                break;
            }
        }
        if self.arrived {
            pref.status = Status::Arrived;
            pref.avoid = true;
            return pref;
        }
        if self.target < self.next {
            self.target = self.next;
        }

        // Visibility shortcuts and the hidden-waypoint test.
        let refresh = self.next != before || self.tick >= self.vis_tick + p.visibility_every as u64;
        if refresh && let Some(np) = nav {
            self.vis_tick = self.tick;
            let vis = |pts: &[[f64; 3]], j: usize| -> bool {
                let q = pts[j];
                match w.raycast(np, [q[0] as f32, q[1] as f32, q[2] as f32], cost) {
                    // A waypoint on the mesh's edge (every funnel corner is one) may stop the ray a hair short.
                    Ok(h) => {
                        let short = (1.0 - h.t as f64) * dist3(np.pos.map(|v| v as f64), q);
                        (!h.hit || short < 0.1) && (h.pos[2] as f64 - q[2]).abs() <= p.shortcut_dz
                    }
                    Err(_) => false,
                }
            };
            let mut best = self.next;
            let mut next_visible = vis(&self.pts, self.next);
            if !next_visible && self.tick >= self.repair_at + (p.repair_every / p.dt) as u64 {
                // Pushed behind a corner (avoidance, a shove): re-funnel locally to the hidden waypoint.
                self.repair_at = self.tick;
                next_visible = self.repair(w, pos);
            }
            if next_visible {
                let mut j = self.next;
                while j < last {
                    if matches!(self.kind(j), WaypointKind::LinkStart { .. }) {
                        break;
                    }
                    let ahead = self.suffix[self.next] - self.suffix[j + 1];
                    if ahead > p.lookahead || !vis(&self.pts, j + 1) {
                        break;
                    }
                    j += 1;
                    best = j;
                }
                self.hidden_since = None;
            } else if self.hidden_since.is_none() {
                self.hidden_since = Some(self.tick);
            }
            self.target = best;
        }
        if let Some(t0) = self.hidden_since
            && (self.tick - t0) as f64 * p.dt >= p.blocked_time
            && let Some(r) = self.request(Replan::Blocked)
        {
            pref.replan = pref.replan.or(Some(r));
        }

        // Off the path leg.
        let leg_a = xy(self.pts[self.next - 1]);
        let leg_b = xy(self.pts[self.next]);
        let (c, _) = closest_on_seg(xy(pos), leg_a, leg_b);
        let off = len(sub(xy(pos), c));
        let tgt = self.pts[self.target];
        let to_t = sub(xy(tgt), xy(pos));
        let d = len(to_t);
        if off > p.off_path
            && d > p.off_path
            && let Some(r) = self.request(Replan::OffPath)
        {
            pref.replan = pref.replan.or(Some(r));
        }

        // Stuck: no progress along the path.
        let remaining = d + self.suffix[self.target];
        if remaining < self.best_remaining - p.stuck_progress {
            self.best_remaining = remaining;
            self.best_at = self.tick;
        } else if (self.tick - self.best_at) as f64 * p.dt >= p.stuck_time {
            self.best_at = self.tick;
            self.best_remaining = remaining;
            if let Some(r) = self.request(Replan::Stuck) {
                pref.replan = pref.replan.or(Some(r));
            }
        }

        // Speed: full, easing in at the goal and at link starts.
        let mut speed = p.max_speed;
        let goal_d = len(sub(xy(self.pts[last]), xy(pos)));
        if self.target == last {
            speed = speed.min(p.max_speed * (goal_d / p.slow_radius));
        }
        if matches!(self.kind(self.target), WaypointKind::LinkStart { .. }) {
            speed = speed.min(p.max_speed * (d / p.slow_radius).max(0.4));
        }
        pref.vel = clamp_len(scale(norm(to_t), speed.max(0.0)), p.max_speed);
        if d > 1e-6 {
            pref.face = atan2(to_t[1], to_t[0]);
        }
        pref.status = Status::Moving;
        pref
    }

    fn traverse(&mut self, w: &World<'_>, pos: [f64; 3], mut tr: Traversal, mut pref: Preferred) -> Preferred {
        let p = self.params;
        if !tr.active {
            let open = match tr.kind {
                LinkKind::Breach => w.is_breached(tr.reference),
                LinkKind::Door => w.is_door_open(tr.reference),
                _ => true,
            };
            if !open {
                // Hold at the link start; doors get the use key.
                let to = sub(xy(tr.from), xy(pos));
                pref.vel = clamp_len(scale(to, 2.0), p.max_speed * 0.5);
                pref.status = Status::Waiting;
                pref.face = atan2(tr.to[1] - tr.from[1], tr.to[0] - tr.from[0]);
                if tr.kind == LinkKind::Door {
                    pref.buttons = pref.buttons.with(Buttons::INTERACT);
                }
                // Waiting is not being stuck.
                self.best_at = self.tick;
                return pref;
            }
            tr.active = true;
            self.traversal = Some(tr);
        }
        let dxy = len(sub(xy(tr.to), xy(pos)));
        let dz = tr.to[2] - pos[2];
        if dxy <= p.link_end_radius && dz.abs() <= p.link_end_dz {
            // Done: continue after the link end.
            self.traversal = None;
            let mut i = self.next;
            while i < self.pts.len() && !matches!(self.kind(i), WaypointKind::LinkEnd { .. }) {
                i += 1;
            }
            self.next = (i + 1).min(self.pts.len() - 1);
            self.target = self.next;
            self.best_remaining = f64::INFINITY;
            self.best_at = self.tick;
            self.vis_tick = 0;
            return self.preferred_after_link(w, pos, pref);
        }
        let plan = sub(xy(tr.to), xy(pos));
        let along = sub(xy(tr.to), xy(tr.from));
        pref.face = if len(along) > 1e-3 { atan2(along[1], along[0]) } else { atan2(plan[1], plan[0]) };
        pref.status = Status::Moving;
        pref.avoid = false;
        self.best_at = self.tick;
        match tr.kind {
            LinkKind::Ladder => {
                let d3 = [tr.to[0] - pos[0], tr.to[1] - pos[1], dz];
                let l = (d3[0] * d3[0] + d3[1] * d3[1] + d3[2] * d3[2]).sqrt().max(1e-9);
                pref.dir3 = Some([d3[0] / l, d3[1] / l, d3[2] / l]);
                pref.pitch = if dz >= 0.0 { 0.6 } else { -0.6 };
                pref.vel = scale(norm(plan), p.max_speed.min(len(plan) / p.dt));
            }
            LinkKind::JumpUp => {
                if self.jump_left > 0 {
                    self.jump_left -= 1;
                    pref.buttons = pref.buttons.with(Buttons::JUMP);
                }
                pref.vel = scale(norm(plan), p.max_speed);
            }
            _ => pref.vel = scale(norm(plan), p.max_speed),
        }
        pref
    }

    fn preferred_after_link(&mut self, w: &World<'_>, pos: [f64; 3], pref: Preferred) -> Preferred {
        // One plain steering step towards the waypoint after the link (shortcuts resume next tick).
        let mut pref = pref;
        let q = self.pts[self.target];
        let to = sub(xy(q), xy(pos));
        pref.vel = clamp_len(scale(norm(to), self.params.max_speed), len(to) / self.params.dt);
        pref.face = if len(to) > 1e-6 { atan2(to[1], to[0]) } else { pref.face };
        pref.status = Status::Moving;
        pref.avoid = true;
        let _ = w;
        pref
    }

    /// Turn the chosen velocity (after avoidance) into this tick's output.
    pub fn output(&mut self, pref: &Preferred, vel: V2) -> Tick {
        let p = self.params;
        // Face the path direction (not the avoidance velocity), turn-rate limited.
        let max_turn = p.turn_rate * p.dt;
        let dy = wrap_pi(pref.face - self.look_yaw).clamp(-max_turn, max_turn);
        self.look_yaw = wrap_pi(self.look_yaw + dy);
        let speed = len(vel);
        let mut out = SteerOutput {
            controller: Controller::Infantry,
            look_yaw: self.look_yaw as f32,
            look_pitch: pref.pitch as f32,
            buttons: pref.buttons,
            speed: speed as f32,
            ..SteerOutput::default()
        };
        if let Some(d3) = pref.dir3 {
            out.move_dir = [d3[0] as f32, d3[1] as f32, d3[2] as f32];
            out.throttle = 1.0;
            out.speed = p.max_speed as f32;
        } else if speed > 1e-6 {
            let u = scale(vel, 1.0 / speed);
            out.move_dir = [u[0] as f32, u[1] as f32, 0.0];
            // Into the look frame: forward along look_yaw, right = forward rotated clockwise.
            let f = crate::v2::dir(self.look_yaw);
            let r = [f[1], -f[0]];
            let k = 1.0 / p.max_speed.max(1e-6);
            out.throttle = (dot(vel, f) * k).clamp(-1.0, 1.0) as f32;
            out.strafe = (dot(vel, r) * k).clamp(-1.0, 1.0) as f32;
        }
        Tick { out, status: pref.status, replan: pref.replan }
    }

    /// One tick without neighbours (walls only through `walls`): preferred velocity, avoidance, output.
    #[allow(clippy::too_many_arguments)]
    pub fn tick_alone(
        &mut self,
        w: &World<'_>,
        cost: &dyn CostModel,
        pos: [f64; 3],
        vel: V2,
        nav: Option<NavPoint>,
        orca: &mut crate::orca::Orca,
        op: &crate::orca::OrcaParams,
        walls: &[crate::orca::Wall],
    ) -> Tick {
        let pref = self.preferred(w, cost, pos, nav);
        let v = if pref.avoid && pref.status == Status::Moving {
            orca.solve(op, xy(pos), vel, self.params.radius, self.params.max_speed, pref.vel, &[], walls)
        } else {
            pref.vel
        };
        self.output(&pref, v)
    }
}
