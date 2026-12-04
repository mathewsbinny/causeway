//! Landing spots, take-off / landing lanes, air entries and parachute drop zones of one air class.
//!
//! - **Spots** (helicopters): the scene's helipad and deck sites, then open ground: points of a 16 m lattice whose
//!   tops within the landing radius (15 m) are solid, dry and within 1 m of the centre's, taken greedily by
//!   flatness (then y, x) at least 60 m apart [E].
//! - **Lanes** (aeroplanes): at each airstrip or deck site and each spawner of the class, the take-off lane search
//!   of the user's BF1943 `airnav1943.choose_lane` [B]: the spawn heading and a 120 m roll when its centre line
//!   (+-2 m, to 40 m past the end) rises no more than 0.5 m over the spawn and the ground carries the roll to
//!   lift-off (85 m, no drop over 3.5 m); else the first clear and carried lane by (start ahead 0-16 m, length
//!   120-75 m, heading offset +-20 deg in 0.5 deg steps, then +-22.5-180 deg in 2.5 deg steps, least wing
//!   obstacle); flagged when none is. A landing lane uses the same roll from an approach point 400 m behind the
//!   spawn; take-off climbs out to 300 m past the end, at cruise height over the floor. Without any runway the
//!   class gets an **air entry** per team: over the team's spawns' side of the field, heading to the field's
//!   centre, at cruise height.
//! - **Drops**: every objective, and each team's spawn area (the spawn nearest the team's spawn centroid); exit no
//!   lower than the class's drop height, drift radius 30 m [E].
//!
//! Angles use `causeway_runtime::vehicle::fmath` (bit-identical on x86_64 and i686).

use causeway_format::air::{
    AirDrop, AirLane, AirSpot, CELL_WATER, DROP_OBJECTIVE, DROP_SPAWN, LANE_AIR_ENTRY, LANE_CARRIED, LANE_CLEAR,
    LANE_LANDING, LANE_TAKEOFF, LANE_TURNED, SPOT_AIRSTRIP, SPOT_DECK, SPOT_HELIPAD, SPOT_OPEN,
};
use causeway_format::scene::{SceneView, SeedKind, Site, SiteKind};
use causeway_format::{AgentClass, Domain};
use causeway_runtime::vehicle::fmath::{PI, atan2, sin_cos};

use super::AirParams;
use super::field::{Bounds, FieldGrid};

fn mm(v: f64) -> i32 {
    (v * 1000.0).round().clamp(i32::MIN as f64, i32::MAX as f64) as i32
}

fn mm3(p: [f64; 3]) -> [i32; 3] {
    p.map(mm)
}

fn cdeg(yaw: f64) -> i32 {
    (yaw * 18_000.0 / PI).round() as i32
}

fn site_points(s: &SceneView<'_>, site: &Site) -> Vec<[f64; 3]> {
    (site.point_first..site.point_first + site.point_count)
        .filter_map(|i| s.site_points.get(i as usize))
        .map(|p| p.map(|c| c as f64))
        .collect()
}

/// The landing spots of a helicopter class (none for aeroplanes).
pub fn spots(s: &SceneView<'_>, c: &AgentClass, p: &AirParams, g: &FieldGrid, b: &Bounds) -> Vec<AirSpot> {
    if p.domain != Domain::RotaryWing {
        return Vec::new();
    }
    let mut out = Vec::new();
    for site in s.sites.iter() {
        let kind = match SiteKind::from_u8(site.kind) {
            Some(SiteKind::Helipad) => SPOT_HELIPAD,
            Some(SiteKind::Deck) => SPOT_DECK,
            Some(SiteKind::Airstrip) => SPOT_AIRSTRIP,
            _ => continue,
        };
        let pos = site.pos.map(|v| v as f64);
        let r = site_points(s, &site)
            .iter()
            .map(|q| ((q[0] - pos[0]) * (q[0] - pos[0]) + (q[1] - pos[1]) * (q[1] - pos[1])).sqrt())
            .fold(0.0f64, f64::max);
        let r = if r > 0.0 { r } else { 10.0 };
        out.push(AirSpot {
            kind,
            class: c.id,
            id: site.id,
            pos: mm3(pos),
            radius_mm: (r * 1000.0).round() as u32,
            yaw_cdeg: cdeg(site.yaw as f64),
            ..AirSpot::default()
        });
    }
    out.sort_by_key(|q| (q.kind, q.id));
    out.extend(open_ground(c, p, g, b));
    out
}

/// Open-ground landing spots inside the scene's bounds.
fn open_ground(c: &AgentClass, p: &AirParams, g: &FieldGrid, b: &Bounds) -> Vec<AirSpot> {
    let cell = g.rec.cell_mm as f64 / 1000.0;
    let rad = p.land_radius_mm as f64 / 1000.0;
    let flat = p.land_flat_mm as f64 / 1000.0;
    let rc = (rad / cell).floor() as i64;
    let disc: Vec<(i64, i64)> = (-rc..=rc)
        .flat_map(|dy| (-rc..=rc).map(move |dx| (dx, dy)))
        .filter(|&(dx, dy)| ((dx * dx + dy * dy) as f64) * cell * cell <= rad * rad)
        .collect();
    let step = 16.0f64;
    let mut cands: Vec<(i64, i64, i64, f64, f64, f64)> = Vec::new(); // (rough mm, y mm, x mm, x, y, z)
    let mut y = b.lo[1] + rad;
    while y <= b.hi[1] - rad {
        let mut x = b.lo[0] + rad;
        while x <= b.hi[0] - rad {
            if let Some((gx, gy)) = g.cell_of(x, y) {
                let k0 = gy * g.w + gx;
                let t0 = g.top[k0];
                if t0 != 0 && g.flags[k0] & CELL_WATER == 0 {
                    let z0 = g.z_of(t0);
                    let mut rough = 0.0f64;
                    let mut ok = true;
                    for &(dx, dy) in &disc {
                        let (xx, yy) = (gx as i64 + dx, gy as i64 + dy);
                        if xx < 0 || yy < 0 || xx >= g.w as i64 || yy >= g.h as i64 {
                            ok = false;
                            break;
                        }
                        let k = yy as usize * g.w + xx as usize;
                        let t = g.top[k];
                        if t == 0 || g.flags[k] & CELL_WATER != 0 {
                            ok = false;
                            break;
                        }
                        let d = (g.z_of(t) - z0).abs();
                        if d > flat {
                            ok = false;
                            break;
                        }
                        rough = rough.max(d);
                    }
                    if ok {
                        let (cx, cy) = g.centre(gx, gy);
                        cands.push((mm(rough) as i64, mm(cy) as i64, mm(cx) as i64, cx, cy, z0));
                    }
                }
            }
            x += step;
        }
        y += step;
    }
    cands.sort_by_key(|k| (k.0, k.1, k.2));
    let sp = p.land_spacing_mm as f64 / 1000.0;
    let mut picked: Vec<(f64, f64, f64)> = Vec::new();
    for &(_, _, _, x, y, z) in &cands {
        if picked.iter().all(|q| (q.0 - x) * (q.0 - x) + (q.1 - y) * (q.1 - y) >= sp * sp) {
            picked.push((x, y, z));
        }
    }
    picked
        .iter()
        .enumerate()
        .map(|(i, &(x, y, z))| AirSpot {
            kind: SPOT_OPEN,
            class: c.id,
            id: i as u32,
            pos: mm3([x, y, z]),
            radius_mm: p.land_radius_mm,
            ..AirSpot::default()
        })
        .collect()
}

// The take-off lane search of airnav1943 [B].
const TAKEOFF_RUN: f64 = 120.0;
const LENGTHS: [f64; 6] = [120.0, 110.0, 100.0, 90.0, 80.0, 75.0];
const STARTS: [f64; 9] = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0];
const CLEAR_PAST: f64 = 40.0;
const CLEAR_ACROSS: i32 = 2;
const CLEAR_RISE: f64 = 0.5;
const WING_HALF: i32 = 6;
const LIFT_OFF: f64 = 85.0;
const SUPPORT_DROP: f64 = 3.5;
const CLIMB_OUT: f64 = 300.0;
const APPROACH: f64 = 400.0;

/// Offsets in half degrees: 0, then +-0.5 .. +-20 (narrow), +-22.5 .. +-180 in 2.5 deg steps (wide).
fn headings(wide: bool) -> Vec<f64> {
    if wide {
        (9..=72).flat_map(|k| [k as f64 * 2.5, -(k as f64) * 2.5]).collect()
    } else {
        std::iter::once(0.0).chain((1..=40).flat_map(|k| [k as f64 * 0.5, -(k as f64) * 0.5])).collect()
    }
}

#[derive(Clone, Copy, Debug)]
struct Lane {
    yaw: f64,
    ahead: f64,
    length: f64,
    clear: bool,
    carried: bool,
    turned: bool,
}

fn obstacle(g: &FieldGrid, x: f64, y: f64) -> f64 {
    g.top_z(x, y).unwrap_or(f64::NEG_INFINITY)
}

/// (centre line clear, roll carried to lift-off, highest obstacle within the half wingspan over the lane, mm).
fn lane_check(g: &FieldGrid, a: [f64; 2], yaw: f64, length: f64, z: f64) -> (bool, bool, i64) {
    let (sn, cs) = sin_cos(yaw);
    let (mut clear, mut carried, mut wing) = (true, true, f64::NEG_INFINITY);
    let at = |along: f64, across: f64| (a[0] + cs * along - sn * across, a[1] + sn * along + cs * across);
    let end = (length + CLEAR_PAST) as i32;
    for along in 0..=end {
        let al = along as f64;
        for across in -CLEAR_ACROSS..=CLEAR_ACROSS {
            let (x, y) = at(al, across as f64);
            if obstacle(g, x, y) - z > CLEAR_RISE {
                clear = false;
                break;
            }
        }
        if !clear {
            break;
        }
        let (x, y) = at(al, 0.0);
        if al <= LIFT_OFF && obstacle(g, x, y) < z - SUPPORT_DROP {
            carried = false;
        }
        if al <= length && along % 2 == 0 {
            for across in (-WING_HALF..=WING_HALF).step_by(2) {
                let (x, y) = at(al, across as f64);
                wing = wing.max(obstacle(g, x, y) - z);
            }
        }
    }
    let wing_mm = if wing.is_finite() { mm(wing) as i64 } else { i64::MIN };
    (clear, carried, wing_mm)
}

fn choose_lane(g: &FieldGrid, p0: [f64; 3], yaw0: f64) -> Lane {
    let geometry = |ahead: f64, offset: f64| {
        let yaw = yaw0 + offset * PI / 180.0;
        let (sn, cs) = sin_cos(yaw);
        (yaw, [p0[0] + cs * ahead, p0[1] + sn * ahead])
    };
    let (_, a) = geometry(0.0, 0.0);
    let (clear, carried, _) = lane_check(g, a, yaw0, TAKEOFF_RUN, p0[2]);
    if clear && carried {
        return Lane { yaw: yaw0, ahead: 0.0, length: TAKEOFF_RUN, clear, carried, turned: false };
    }
    for wide in [false, true] {
        let hs = headings(wide);
        let mut best: Option<((i64, i64, i64, i64), Lane)> = None;
        for &ahead in &STARTS {
            for &length in &LENGTHS {
                for &off in &hs {
                    let (yaw, a) = geometry(ahead, off);
                    let (c, k, w) = lane_check(g, a, yaw, length, p0[2]);
                    if c && k {
                        let key = (mm(ahead) as i64, -(mm(length) as i64), mm(off.abs()) as i64, w);
                        if best.as_ref().is_none_or(|b| key < b.0) {
                            let lane = Lane { yaw, ahead, length, clear: true, carried: true, turned: true };
                            best = Some((key, lane));
                        }
                    }
                }
                if best.as_ref().is_some_and(|b| b.0.0 == mm(ahead) as i64 && b.0.1 == -(mm(length) as i64)) {
                    break;
                }
            }
            if best.is_some() {
                break;
            }
        }
        if let Some((_, l)) = best {
            return l;
        }
    }
    Lane { yaw: yaw0, ahead: 0.0, length: TAKEOFF_RUN, clear, carried, turned: !clear }
}

/// Take-off and landing lanes (aeroplanes) at the scene's runways, or air entries when it has none.
pub fn lanes(s: &SceneView<'_>, c: &AgentClass, p: &AirParams, g: &FieldGrid, b: &Bounds) -> Vec<AirLane> {
    if p.domain != Domain::FixedWing {
        return Vec::new();
    }
    let cruise = p.cruise_agl_mm as f64 / 1000.0;
    let ceiling = g.rec.ceiling_mm as f64 / 1000.0;
    let at_cruise = |x: f64, y: f64| [x, y, (g.floor_z(x, y) + cruise).min(ceiling)];
    let mut out = Vec::new();
    for site in s.sites.iter() {
        let runway = match SiteKind::from_u8(site.kind) {
            Some(SiteKind::Airstrip | SiteKind::Deck) => true,
            Some(SiteKind::VehicleSpawner) => site.class == c.id,
            _ => false,
        };
        if !runway {
            continue;
        }
        let p0 = site.pos.map(|v| v as f64);
        let l = choose_lane(g, p0, site.yaw as f64);
        let (sn, cs) = sin_cos(l.yaw);
        let start = [p0[0] + cs * l.ahead, p0[1] + sn * l.ahead, p0[2]];
        let end = [start[0] + cs * l.length, start[1] + sn * l.length, p0[2]];
        let flags = (if l.clear { LANE_CLEAR } else { 0 })
            | (if l.carried { LANE_CARRIED } else { 0 })
            | (if l.turned { LANE_TURNED } else { 0 });
        let climb = at_cruise(end[0] + cs * CLIMB_OUT, end[1] + sn * CLIMB_OUT);
        let approach = at_cruise(start[0] - cs * APPROACH, start[1] - sn * APPROACH);
        for (kind, outer) in [(LANE_TAKEOFF, climb), (LANE_LANDING, approach)] {
            out.push(AirLane {
                kind,
                flags,
                team: site.team,
                class: c.id,
                site: site.id,
                start: mm3(start),
                end: mm3(end),
                outer: mm3(outer),
                ..AirLane::default()
            });
        }
    }
    if out.is_empty() {
        out = air_entries(s, c, g, b, &at_cruise);
    }
    out.sort_by_key(|l| (l.kind, l.site, l.team));
    out
}

/// Air entries per team: from the team's spawn centroid outwards to the field's edge (100 m inside), heading to
/// the scene's centre; one entry from the -x edge when the scene has no team spawns.
fn air_entries(
    s: &SceneView<'_>,
    c: &AgentClass,
    g: &FieldGrid,
    b: &Bounds,
    at_cruise: &dyn Fn(f64, f64) -> [f64; 3],
) -> Vec<AirLane> {
    let centre = [(b.lo[0] + b.hi[0]) / 2.0, (b.lo[1] + b.hi[1]) / 2.0];
    let tile_m = g.rec.cell_mm as f64 * g.rec.tile_cells as f64 / 1000.0;
    let fx0 = g.rec.origin_mm[0] as f64 / 1000.0 + g.rec.tx0 as f64 * tile_m;
    let fy0 = g.rec.origin_mm[1] as f64 / 1000.0 + g.rec.ty0 as f64 * tile_m;
    let (fx1, fy1) = (fx0 + g.rec.tiles_x as f64 * tile_m, fy0 + g.rec.tiles_y as f64 * tile_m);
    let mut teams: Vec<(u8, f64, f64, u32)> = Vec::new();
    for sd in s.seeds.iter() {
        if sd.kind != SeedKind::SoldierSpawn as u8 || sd.team == 0 {
            continue;
        }
        match teams.iter_mut().find(|t| t.0 == sd.team) {
            Some(t) => {
                t.1 += sd.pos[0] as f64;
                t.2 += sd.pos[1] as f64;
                t.3 += 1;
            }
            None => teams.push((sd.team, sd.pos[0] as f64, sd.pos[1] as f64, 1)),
        }
    }
    teams.sort_by_key(|t| t.0);
    let mut dirs: Vec<(u8, [f64; 2])> = teams
        .iter()
        .map(|t| {
            let (x, y) = (t.1 / t.3 as f64, t.2 / t.3 as f64);
            let (dx, dy) = (x - centre[0], y - centre[1]);
            let d = (dx * dx + dy * dy).sqrt();
            (t.0, if d > 1.0 { [dx / d, dy / d] } else { [-1.0, 0.0] })
        })
        .collect();
    if dirs.is_empty() {
        dirs.push((0, [-1.0, 0.0]));
    }
    dirs.into_iter()
        .map(|(team, d)| {
            // Distance from the centre to the field's edge along d, less 100 m.
            let tx = if d[0] > 0.0 {
                (fx1 - centre[0]) / d[0]
            } else if d[0] < 0.0 {
                (fx0 - centre[0]) / d[0]
            } else {
                f64::INFINITY
            };
            let ty = if d[1] > 0.0 {
                (fy1 - centre[1]) / d[1]
            } else if d[1] < 0.0 {
                (fy0 - centre[1]) / d[1]
            } else {
                f64::INFINITY
            };
            let reach = (tx.min(ty) - 100.0).max(0.0);
            let start = at_cruise(centre[0] + d[0] * reach, centre[1] + d[1] * reach);
            let inward = (reach - 1000.0).max(reach / 2.0);
            let end = at_cruise(centre[0] + d[0] * inward, centre[1] + d[1] * inward);
            AirLane {
                kind: LANE_AIR_ENTRY,
                flags: LANE_CLEAR,
                team,
                class: c.id,
                site: u32::MAX,
                start: mm3(start),
                end: mm3(end),
                outer: mm3(start),
                ..AirLane::default()
            }
        })
        .collect()
}

/// Parachute drop zones: objectives and each team's spawn area.
pub fn drops(s: &SceneView<'_>, c: &AgentClass, p: &AirParams, _g: &FieldGrid) -> Vec<AirDrop> {
    let mut out = Vec::new();
    for sd in s.seeds.iter() {
        if sd.kind == SeedKind::Objective as u8 {
            out.push(AirDrop {
                kind: DROP_OBJECTIVE,
                team: sd.team,
                class: c.id,
                id: sd.id,
                ground: mm3(sd.pos.map(|v| v as f64)),
                radius_mm: p.drop_radius_mm,
                exit_agl_mm: p.drop_exit_mm,
                ..AirDrop::default()
            });
        }
    }
    let mut teams: Vec<u8> =
        s.seeds.iter().filter(|sd| sd.kind == SeedKind::SoldierSpawn as u8 && sd.team != 0).map(|sd| sd.team).collect();
    teams.sort_unstable();
    teams.dedup();
    for team in teams {
        let spawns: Vec<_> =
            s.seeds.iter().filter(|sd| sd.kind == SeedKind::SoldierSpawn as u8 && sd.team == team).collect();
        let n = spawns.len() as f64;
        let cx = spawns.iter().map(|sd| sd.pos[0] as f64).sum::<f64>() / n;
        let cy = spawns.iter().map(|sd| sd.pos[1] as f64).sum::<f64>() / n;
        let near = spawns
            .iter()
            .min_by_key(|sd| {
                let (dx, dy) = (sd.pos[0] as f64 - cx, sd.pos[1] as f64 - cy);
                (mm((dx * dx + dy * dy).sqrt()), sd.id)
            })
            .expect("a spawn");
        out.push(AirDrop {
            kind: DROP_SPAWN,
            team,
            class: c.id,
            id: near.id,
            ground: mm3(near.pos.map(|v| v as f64)),
            radius_mm: p.drop_radius_mm,
            exit_agl_mm: p.drop_exit_mm,
            ..AirDrop::default()
        });
    }
    out.sort_by_key(|d| (d.kind, d.id));
    out
}

/// The heading (yaw, counter-clockwise from +x) from a to b.
pub fn heading(a: [f64; 2], b: [f64; 2]) -> f64 {
    atan2(b[1] - a[1], b[0] - a[0])
}
