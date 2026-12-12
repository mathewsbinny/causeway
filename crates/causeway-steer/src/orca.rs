//! Optimal reciprocal collision avoidance (van den Berg, Guy, Lin, Manocha 2011) in plan, with navmesh boundary
//! segments as static obstacles (Detour's crowd idea, docs/explanation/techniques.md 3.9).
//!
//! Each neighbour adds a half-plane of permitted velocities (an ORCA line); each wall segment near the agent adds
//! one that keeps the agent from reaching the wall within the obstacle horizon. The new velocity is the one closest
//! to the preferred velocity inside every half-plane and the speed disc (2-D linear program, incremental); when the
//! half-planes leave nothing, the velocity that violates the agent lines least is taken (the 3-D program), with the
//! wall lines kept hard.
//!
//! Determinism: neighbours are taken nearest first with ties broken by id, walls in the order given (the run-time
//! query's order), every step is + - x / sqrt in `f64`. The agent's own navmesh is already eroded by its class
//! radius, so a wall line uses only `wall_margin`, not the agent radius.

use crate::v2::{V2, add, det, dot, len, len2, norm, scale, sub};

/// A neighbour as avoidance sees it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Neighbour {
    /// Stable id (ties in the nearest-first order are broken by it).
    pub id: u32,
    /// Position in plan.
    pub pos: V2,
    /// Velocity in plan.
    pub vel: V2,
    /// Radius.
    pub radius: f64,
    /// The share of the avoidance this agent takes for this neighbour: 0.5 when the neighbour avoids too
    /// (another bot), 1.0 when it does not (a player, a parked vehicle).
    pub responsibility: f64,
}

/// A static obstacle segment in plan: the free side is to the left of `a -> b`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wall {
    /// Start.
    pub a: V2,
    /// End.
    pub b: V2,
}

/// ORCA parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrcaParams {
    /// Time horizon against agents, seconds (RVO2's default range 1-5 s; 2 s).
    pub time_horizon: f64,
    /// Time horizon against walls, seconds (0.6 s: walls are planned around already).
    pub time_horizon_obst: f64,
    /// Neighbours farther than this are ignored, metres (5 m).
    pub neighbour_dist: f64,
    /// At most this many nearest neighbours (10).
    pub max_neighbours: usize,
    /// Distance kept from navmesh walls, metres (0.05: the mesh is eroded by the class radius already).
    pub wall_margin: f64,
    /// The simulation step, seconds (used when two agents already overlap).
    pub dt: f64,
}

impl Default for OrcaParams {
    fn default() -> Self {
        Self {
            time_horizon: 2.0,
            time_horizon_obst: 0.6,
            neighbour_dist: 5.0,
            max_neighbours: 10,
            wall_margin: 0.05,
            dt: 1.0 / 30.0,
        }
    }
}

/// A half-plane: velocities `v` with `det(direction, v - point) >= 0` (to the left of the directed line).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// A point on the line.
    pub point: V2,
    /// Unit direction.
    pub direction: V2,
}

/// Reusable buffers of the solver (no allocation per tick once warm).
#[derive(Clone, Debug, Default)]
pub struct Orca {
    lines: Vec<Line>,
    proj: Vec<Line>,
    order: Vec<(f64, u32, usize)>,
}

const EPS: f64 = 1e-9;

impl Orca {
    /// A solver with empty buffers.
    pub fn new() -> Self {
        Self::default()
    }

    /// The new velocity for an agent at `pos` moving with `vel` (radius `radius`, top speed `max_speed`) that
    /// prefers `pref_vel`, given its neighbours and the wall segments near it.
    #[allow(clippy::too_many_arguments)]
    pub fn solve(
        &mut self,
        p: &OrcaParams,
        pos: V2,
        vel: V2,
        radius: f64,
        max_speed: f64,
        pref_vel: V2,
        neighbours: &[Neighbour],
        walls: &[Wall],
    ) -> V2 {
        self.lines.clear();
        // Walls first: they stay hard in the fallback program.
        let inv_to = 1.0 / p.time_horizon_obst;
        for w in walls {
            let rel_a = sub(w.a, pos);
            let rel_b = sub(w.b, pos);
            // Only walls the agent faces from the free side.
            if det(sub(w.b, w.a), sub(pos, w.a)) < -EPS {
                continue;
            }
            let ab = sub(rel_b, rel_a);
            let l2 = len2(ab);
            let t = if l2 <= 0.0 { 0.0 } else { (-dot(rel_a, ab) / l2).clamp(0.0, 1.0) };
            let closest = add(rel_a, scale(ab, t)); // relative to the agent
            let d = len(closest);
            if d > max_speed * p.time_horizon_obst + p.wall_margin + 0.5 {
                continue;
            }
            // Unit normal from the wall towards the agent.
            let n = if d > EPS { scale(closest, -1.0 / d) } else { norm([ab[1], -ab[0]]) };
            let n = if d > EPS { n } else { scale(n, -1.0) };
            let gap = d - p.wall_margin;
            // v . n >= -gap / tau : approach no faster than the gap allows (or move out when already inside).
            let point = if gap > 0.0 { scale(n, -gap * inv_to) } else { scale(n, -gap / p.dt.max(1e-3)) };
            let line = Line { point, direction: [n[1], -n[0]] };
            if self.lines.iter().any(|l| same_line(l, &line)) {
                continue;
            }
            self.lines.push(line);
        }
        let n_walls = self.lines.len();

        // Nearest neighbours first, ties by id.
        self.order.clear();
        let nd2 = p.neighbour_dist * p.neighbour_dist;
        for (k, nb) in neighbours.iter().enumerate() {
            let d2 = len2(sub(nb.pos, pos));
            if d2 <= nd2 {
                self.order.push((d2, nb.id, k));
            }
        }
        self.order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        self.order.truncate(p.max_neighbours);
        let inv_th = 1.0 / p.time_horizon;
        for &(_, _, k) in &self.order {
            let nb = &neighbours[k];
            let rel_pos = sub(nb.pos, pos);
            let rel_vel = sub(vel, nb.vel);
            let dist2 = len2(rel_pos);
            let r = radius + nb.radius;
            let r2 = r * r;
            let (direction, u);
            if dist2 > r2 {
                // No collision: the velocity obstacle is a truncated cone.
                let w = sub(rel_vel, scale(rel_pos, inv_th));
                let w_len2 = len2(w);
                let dot1 = dot(w, rel_pos);
                if dot1 < 0.0 && dot1 * dot1 > r2 * w_len2 {
                    // Project on the cut-off circle.
                    let w_len = w_len2.sqrt();
                    let unit_w = scale(w, 1.0 / w_len);
                    direction = [unit_w[1], -unit_w[0]];
                    u = scale(unit_w, r * inv_th - w_len);
                } else {
                    // Project on a leg.
                    let leg = (dist2 - r2).sqrt();
                    direction = if det(rel_pos, w) > 0.0 {
                        scale([rel_pos[0] * leg - rel_pos[1] * r, rel_pos[0] * r + rel_pos[1] * leg], 1.0 / dist2)
                    } else {
                        scale([rel_pos[0] * leg + rel_pos[1] * r, -rel_pos[0] * r + rel_pos[1] * leg], -1.0 / dist2)
                    };
                    let dot2 = dot(rel_vel, direction);
                    u = sub(scale(direction, dot2), rel_vel);
                }
            } else {
                // Overlapping: separate within one step.
                let inv_dt = 1.0 / p.dt;
                let w = sub(rel_vel, scale(rel_pos, inv_dt));
                let w_len = len(w);
                let unit_w = if w_len > EPS { scale(w, 1.0 / w_len) } else { norm(scale(rel_pos, -1.0)) };
                direction = [unit_w[1], -unit_w[0]];
                u = scale(unit_w, r * inv_dt - w_len);
            }
            self.lines.push(Line { point: add(vel, scale(u, nb.responsibility)), direction });
        }

        let mut result = [0.0, 0.0];
        let fail = lp2(&self.lines, max_speed, pref_vel, false, &mut result);
        if fail < self.lines.len() {
            lp3(&self.lines, n_walls, fail, max_speed, &mut result, &mut self.proj);
        }
        result
    }
}

fn same_line(a: &Line, b: &Line) -> bool {
    (a.point[0] - b.point[0]).abs() < 1e-9
        && (a.point[1] - b.point[1]).abs() < 1e-9
        && (a.direction[0] - b.direction[0]).abs() < 1e-9
        && (a.direction[1] - b.direction[1]).abs() < 1e-9
}

/// The optimum on line `i` subject to lines `0..i` and the speed disc. False when infeasible.
fn lp1(lines: &[Line], i: usize, radius: f64, opt: V2, dir_opt: bool, result: &mut V2) -> bool {
    let li = lines[i];
    let dot_p = dot(li.point, li.direction);
    let disc = dot_p * dot_p + radius * radius - len2(li.point);
    if disc < 0.0 {
        return false;
    }
    let sq = disc.sqrt();
    let (mut t_left, mut t_right) = (-dot_p - sq, -dot_p + sq);
    for lj in &lines[..i] {
        let denom = det(li.direction, lj.direction);
        let numer = det(lj.direction, sub(li.point, lj.point));
        if denom.abs() <= EPS {
            // Parallel.
            if numer < 0.0 {
                return false;
            }
            continue;
        }
        let t = numer / denom;
        if denom >= 0.0 {
            t_right = t_right.min(t);
        } else {
            t_left = t_left.max(t);
        }
        if t_left > t_right {
            return false;
        }
    }
    let t = if dir_opt {
        if dot(opt, li.direction) > 0.0 { t_right } else { t_left }
    } else {
        dot(li.direction, sub(opt, li.point)).clamp(t_left, t_right)
    };
    *result = add(li.point, scale(li.direction, t));
    true
}

/// Incremental 2-D linear program; returns the index of the first line it could not satisfy (`lines.len()` if
/// none).
fn lp2(lines: &[Line], radius: f64, opt: V2, dir_opt: bool, result: &mut V2) -> usize {
    *result = if dir_opt {
        scale(opt, radius)
    } else if len2(opt) > radius * radius {
        scale(norm(opt), radius)
    } else {
        opt
    };
    for i in 0..lines.len() {
        if det(lines[i].direction, sub(lines[i].point, *result)) > 0.0 {
            let keep = *result;
            if !lp1(lines, i, radius, opt, dir_opt, result) {
                *result = keep;
                return i;
            }
        }
    }
    lines.len()
}

/// The 3-D program: minimise the largest violation of the agent lines from `begin`, keeping the first `n_hard`.
fn lp3(lines: &[Line], n_hard: usize, begin: usize, radius: f64, result: &mut V2, proj: &mut Vec<Line>) {
    let mut distance = 0.0;
    for i in begin..lines.len() {
        if det(lines[i].direction, sub(lines[i].point, *result)) <= distance {
            continue;
        }
        proj.clear();
        proj.extend_from_slice(&lines[..n_hard]);
        for j in n_hard..i {
            let (li, lj) = (lines[i], lines[j]);
            let d = det(li.direction, lj.direction);
            let point = if d.abs() <= EPS {
                if dot(li.direction, lj.direction) > 0.0 {
                    continue;
                }
                scale(add(li.point, lj.point), 0.5)
            } else {
                add(li.point, scale(li.direction, det(lj.direction, sub(li.point, lj.point)) / d))
            };
            proj.push(Line { point, direction: norm(sub(lj.direction, li.direction)) });
        }
        let keep = *result;
        let opt = [-lines[i].direction[1], lines[i].direction[0]];
        if lp2(proj, radius, opt, true, result) < proj.len() {
            // Only numerical trouble gets here; keep the previous answer.
            *result = keep;
        }
        distance = det(lines[i].direction, sub(lines[i].point, *result));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nb(id: u32, pos: V2, vel: V2) -> Neighbour {
        Neighbour { id, pos, vel, radius: 0.4, responsibility: 0.5 }
    }

    #[test]
    fn free_agent_keeps_its_preference() {
        let mut o = Orca::new();
        let v = o.solve(&OrcaParams::default(), [0.0, 0.0], [0.0, 0.0], 0.4, 3.5, [2.0, 1.0], &[], &[]);
        assert_eq!(v, [2.0, 1.0]);
        let v = o.solve(&OrcaParams::default(), [0.0, 0.0], [0.0, 0.0], 0.4, 1.0, [3.0, 4.0], &[], &[]);
        assert!((v[0] - 0.6).abs() < 1e-12 && (v[1] - 0.8).abs() < 1e-12);
    }

    #[test]
    fn head_on_pair_sidesteps_in_opposite_directions() {
        let mut o = Orca::new();
        let p = OrcaParams::default();
        let a = o.solve(&p, [0.0, 0.0], [1.5, 0.0], 0.4, 3.5, [1.5, 0.0], &[nb(2, [2.0, 0.01], [-1.5, 0.0])], &[]);
        let b = o.solve(&p, [2.0, 0.01], [-1.5, 0.0], 0.4, 3.5, [-1.5, 0.0], &[nb(1, [0.0, 0.0], [1.5, 0.0])], &[]);
        assert!(a[1] < 0.0 && b[1] > 0.0, "{a:?} {b:?}");
        // Symmetric up to the offset's sign.
        assert!((a[1] + b[1]).abs() < 1e-9);
    }

    #[test]
    fn wall_stops_approach_but_allows_sliding() {
        let mut o = Orca::new();
        let p = OrcaParams::default();
        // A wall along y = 0.3 (free side below: a -> b runs west so the left side is south).
        let wall = Wall { a: [5.0, 0.3], b: [-5.0, 0.3] };
        let v = o.solve(&p, [0.0, 0.0], [0.0, 0.0], 0.4, 3.5, [1.0, 3.0], &[], &[wall]);
        assert!(v[1] <= (0.3 - 0.05) / 0.6 + 1e-9, "{v:?}");
        assert!((v[0] - 1.0).abs() < 1e-9, "{v:?}");
        // Seen from behind (outside the mesh) the wall is ignored.
        let v = o.solve(&p, [0.0, 1.0], [0.0, 0.0], 0.4, 3.5, [0.0, 1.0], &[], &[wall]);
        assert_eq!(v, [0.0, 1.0]);
    }

    #[test]
    fn neighbour_order_is_by_distance_then_id() {
        let mut o = Orca::new();
        let p = OrcaParams { max_neighbours: 1, ..OrcaParams::default() };
        let n = [nb(7, [1.0, 0.0], [0.0, 0.0]), nb(3, [-1.0, 0.0], [0.0, 0.0])];
        let v1 = o.solve(&p, [0.0, 0.0], [0.0, 0.0], 0.4, 3.5, [1.0, 0.0], &n, &[]);
        let m = [n[1], n[0]];
        let v2 = o.solve(&p, [0.0, 0.0], [0.0, 0.0], 0.4, 3.5, [1.0, 0.0], &m, &[]);
        assert_eq!(v1, v2);
        // Id 3 (west) wins the tie, so moving east is free.
        assert_eq!(v1, [1.0, 0.0]);
    }
}
