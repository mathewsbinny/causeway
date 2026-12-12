//! The water layer's `WATR` data (round CW7, docs/explanation/techniques.md 3.6.2, docs/reference/file-formats.md
//! 6.3.8).
//!
//! The boat classes' navmeshes (the water layer proper) are baked by the ground pipeline
//! ([`crate::pipeline::field::water`]). This module, run on the finished world, writes what `WATR` adds:
//!
//! - **classes**: each boat class's draft, waterline band, shallow limit, shore buffer and polygon count;
//! - **bodies**: each scene water body's surface height and plan bounds;
//! - **transition links** to the foot class (the lowest-id foot class), for the multimodal planner (CW9):
//!   - *beach landing points* (BF1943 seanav's landing zones on the navmeshes): the water layer's open edges are
//!     sampled every 2 m; a boat stopped there facing out of the layer has its bow `radius + 2 m` ahead (DICE's
//!     patrol boat: exit points 4.5 m from the hull centre); the foot point nearest the bow within 3 m whose floor
//!     lies between 0.5 m under the surface and 1 m above it is a beach; candidates nearest the shore first, one
//!     per 25 m (seanav's `ZONE_SPACING`); points inside a dock's footprint are left to the dock;
//!   - *dock boarding points*: each scene dock site's footprint edge, sampled every 2 m at deck height: the water
//!     point nearest within `radius + 4 m`, the foot point on the deck within 2 m; nearest the water first, one per
//!     10 m of each dock; the boat lies alongside (heading along the edge);
//!   - *spawner seats*: each boat spawner of the class, per seat: the spawner's pose snapped onto the water layer
//!     (else kept and flagged off the layer), the foot point nearest the seat's exit point (within 2 m), else its
//!     entry point (within the entry radius).
//!
//! Integer millimetres and milliradians, fixed orders, deterministic trigonometry: byte-reproducible on x86_64 and
//! i686.

use std::collections::BTreeMap;

use causeway_format::common::{AgentClass, Domain};
use causeway_format::scene::{SceneView, SiteKind};
use causeway_format::watr::{
    WaterClass, WaterData, WaterLevel, WaterLink, XL_ALIGHT, XL_BEACH, XL_BOARD, XL_DOCK, XL_MAIN_ISLAND, XL_NONE,
    XL_OFF_LAYER, XL_SPAWN_SEAT,
};
use causeway_runtime::vehicle::fmath::{atan2, sin_cos, wrap_pi};
use causeway_runtime::water::open_edges;
use causeway_runtime::{AgentClassId, World};

use crate::bake::class_plan;

/// Plan spacing of shore and dock samples, metres.
pub const SAMPLE_M: f64 = 2.0;
/// The bow's reach beyond the class radius, metres [O: DICE's patrol boat exit points 4.5 m from the hull centre,
/// less the suite's 2.5 m class radius].
pub const BOW_EXTRA_M: f64 = 2.0;
/// A beach's foot point lies within this of the bow (plan), metres [E].
pub const LAND_REACH_M: f64 = 3.0;
/// A beach's floor is at most this far above the water, metres (higher is a quay: docks only) [E].
pub const BEACH_RISE_M: f64 = 1.0;
/// A beach's floor is at most this far under the water, metres [E: seanav's `beach_depth` 0.5 m].
pub const BEACH_DEPTH_M: f64 = 0.5;
/// One beach landing point per this much shore, metres (seanav's `ZONE_SPACING`).
pub const BEACH_SPACING_M: f64 = 25.0;
/// One dock boarding point per this much dock edge, metres [E].
pub const DOCK_SPACING_M: f64 = 10.0;
/// A dock's water point lies within the class radius plus this of its edge, metres [E].
pub const DOCK_REACH_EXTRA_M: f64 = 4.0;
/// A dock's foot point lies within this of its edge sample, metres.
pub const DOCK_LAND_M: f64 = 2.0;
/// A spawner's pose snaps onto the water layer within the class radius plus this, metres.
pub const SPAWN_SNAP_EXTRA_M: f64 = 6.0;

/// Counts of a water bake (deterministic).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WaterReport {
    /// Beach landing points.
    pub beach: u32,
    /// Dock boarding points.
    pub dock: u32,
    /// Spawner seat links.
    pub seats: u32,
    /// Spawner seats with no foot point near their exit or entry.
    pub seats_unreached: u32,
}

fn mm(v: f64) -> i32 {
    (v * 1000.0).round() as i32
}

fn mm3(p: [f64; 3]) -> [i32; 3] {
    [mm(p[0]), mm(p[1]), mm(p[2])]
}

fn mrad(yaw: f64) -> i32 {
    (yaw * 1000.0).round() as i32
}

fn f32p(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

fn f64p(p: [f32; 3]) -> [f64; 3] {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

fn dist2(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1])
}

/// The scene's water bodies: surface (highest vertex) and plan bounds.
fn bodies(s: &SceneView<'_>) -> Vec<WaterLevel> {
    s.water
        .iter()
        .map(|b| {
            let (mut lo, mut hi, mut top) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2], f64::NEG_INFINITY);
            for t in b.tri_first..b.tri_first + b.tri_count {
                let Some(t) = s.tris.get(t as usize) else { continue };
                for i in t {
                    let Some(v) = s.verts.get(i as usize) else { continue };
                    for a in 0..2 {
                        lo[a] = lo[a].min(v[a] as f64);
                        hi[a] = hi[a].max(v[a] as f64);
                    }
                    top = top.max(v[2] as f64);
                }
            }
            if !top.is_finite() {
                (lo, hi, top) = ([0.0; 2], [0.0; 2], 0.0);
            }
            WaterLevel {
                body: b.id,
                kind: b.kind.min(2),
                surface_mm: mm(top),
                min_mm: [mm(lo[0]), mm(lo[1])],
                max_mm: [mm(hi[0]), mm(hi[1])],
                ..WaterLevel::default()
            }
        })
        .collect()
}

/// The body a water point is on: among the bodies whose bounds (1 m grown) hold it, else all, the surface nearest
/// its height; ties to the lower index.
fn body_of(bodies: &[WaterLevel], p: [i32; 3]) -> u32 {
    let inside = |b: &WaterLevel| (0..2).all(|a| b.min_mm[a] - 1000 <= p[a] && p[a] <= b.max_mm[a] + 1000);
    let pick = |f: &dyn Fn(&WaterLevel) -> bool| {
        bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| f(b))
            .min_by_key(|(i, b)| ((b.surface_mm as i64 - p[2] as i64).abs(), *i))
            .map(|(i, _)| i as u32)
    };
    pick(&inside).or_else(|| pick(&|_| true)).unwrap_or(0)
}

/// Whether plan point p lies in a convex-or-not polygon (even-odd rule), grown by `grow` metres (bounding test on
/// the grown box for simplicity: the dock footprints are boxes).
fn in_footprint(pts: &[[f32; 3]], p: [f64; 3], grow: f64) -> bool {
    if pts.is_empty() {
        return false;
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for q in pts {
        for a in 0..2 {
            lo[a] = lo[a].min(q[a] as f64);
            hi[a] = hi[a].max(q[a] as f64);
        }
    }
    (0..2).all(|a| lo[a] - grow <= p[a] && p[a] <= hi[a] + grow)
}

/// Greedy spacing: candidates in key order, each kept if its water point is at least `spacing` from every kept one.
fn space_out<T>(mut cands: Vec<((i64, usize), [f64; 3], T)>, spacing: f64) -> Vec<([f64; 3], T)> {
    cands.sort_by_key(|c| c.0);
    let mut kept: Vec<([f64; 3], T)> = Vec::new();
    for (_, p, t) in cands {
        if kept.iter().all(|(q, _)| dist2(*q, p) >= spacing * spacing) {
            kept.push((p, t));
        }
    }
    kept
}

/// The foot class's largest island (most polygons; ties to the lower island id).
fn main_island(w: &World<'_>, foot: AgentClassId) -> Option<u32> {
    let mut counts: BTreeMap<u32, u32> = BTreeMap::new();
    for p in w.polys(foot) {
        if let Some(i) = w.island(p) {
            *counts.entry(i).or_default() += 1;
        }
    }
    counts.iter().max_by_key(|(i, n)| (**n, core::cmp::Reverse(**i))).map(|(i, _)| *i)
}

/// The `WATR` data of a baked world: every boat class of `classes` (sorted by id) with its links to the lowest-id
/// foot class.
pub fn water_data(s: &SceneView<'_>, w: &World<'_>, classes: &[AgentClass]) -> (WaterData, WaterReport) {
    let mut rep = WaterReport::default();
    let mut boats: Vec<AgentClass> =
        classes.iter().filter(|c| Domain::from_u8(c.domain) == Some(Domain::Boat)).copied().collect();
    boats.sort_by_key(|c| c.id);
    let foot = classes.iter().filter(|c| Domain::from_u8(c.domain) == Some(Domain::Foot)).map(|c| c.id).min();
    let mut out = WaterData { bodies: bodies(s), ..WaterData::default() };
    if boats.is_empty() {
        return (if out.bodies.is_empty() { WaterData::default() } else { out }, rep);
    }
    let island = foot.and_then(|f| main_island(w, AgentClassId(f)));
    let plan = class_plan(classes);
    for b in &boats {
        let Some((_, p, _)) = plan.iter().find(|(c, _, _)| c.id == b.id) else { continue };
        let Some(wp) = p.water else { continue };
        let fine = p.fine_h_mm.max(1);
        let first = out.links.len() as u32;
        let polys = w.poly_count(AgentClassId(b.id)) as u32;
        if let (Some(f), false) = (foot, out.bodies.is_empty() || polys == 0) {
            let links = class_links(s, w, b, AgentClassId(f), island, &out.bodies, &mut rep);
            out.links.extend(links);
        }
        out.classes.push(WaterClass {
            class: b.id,
            layer: b.layer,
            draft_mm: b.water_mm,
            above_mm: wp.above_f as u32 * fine,
            shallow_mm: wp.shallow_f as u32 * fine,
            radius_mm: b.radius_mm,
            link_first: first,
            link_count: out.links.len() as u32 - first,
            polys,
        });
    }
    (out, rep)
}

fn class_links(
    s: &SceneView<'_>,
    w: &World<'_>,
    b: &AgentClass,
    foot: AgentClassId,
    island: Option<u32>,
    bodies: &[WaterLevel],
    rep: &mut WaterReport,
) -> Vec<WaterLink> {
    let boat = AgentClassId(b.id);
    let radius = b.radius_mm as f64 / 1000.0;
    let bow = radius + BOW_EXTRA_M;
    let on_main = |np: &causeway_runtime::NavPoint| island.is_some() && w.island(np.poly) == island;
    let link = |kind: u8, flags: u8, water: [f64; 3], yaw: f64, land: [f64; 3], radius_mm: u32| {
        let water = mm3(water);
        WaterLink {
            kind,
            flags,
            seat: 0xFF,
            boat_class: b.id,
            foot_class: foot.0,
            site: XL_NONE,
            body: body_of(bodies, water),
            water,
            yaw_mrad: mrad(yaw),
            land: mm3(land),
            radius_mm,
            ..WaterLink::default()
        }
    };
    let docks: Vec<(u32, Vec<[f32; 3]>)> = s
        .sites
        .iter()
        .filter(|st| SiteKind::from_u8(st.kind) == Some(SiteKind::Dock))
        .map(|st| {
            let pts = (st.point_first..st.point_first + st.point_count)
                .filter_map(|i| s.site_points.get(i as usize))
                .collect();
            (st.id, pts)
        })
        .collect();
    let mut out = Vec::new();
    // Beach landing points.
    let mut cands = Vec::new();
    for (k, e) in open_edges(w, boat).iter().enumerate() {
        let d = [e.b[0] - e.a[0], e.b[1] - e.a[1], e.b[2] - e.a[2]];
        let len = (d[0] * d[0] + d[1] * d[1]).sqrt();
        if len < 1e-6 {
            continue;
        }
        let n = [d[1] / len, -d[0] / len];
        let m = (len / SAMPLE_M).ceil().max(1.0) as usize;
        for i in 0..m {
            let t = (i as f64 + 0.5) / m as f64;
            let sp = [e.a[0] + d[0] * t, e.a[1] + d[1] * t, e.a[2] + d[2] * t];
            let bp = [sp[0] + n[0] * bow, sp[1] + n[1] * bow, sp[2]];
            let ext = [LAND_REACH_M as f32, LAND_REACH_M as f32, BEACH_RISE_M.max(BEACH_DEPTH_M) as f32 + 0.5];
            let Ok(np) = w.nearest_in(foot, f32p(bp), ext) else { continue };
            let lp = f64p(np.pos);
            let rise = lp[2] - sp[2];
            if rise > BEACH_RISE_M || rise < -BEACH_DEPTH_M || dist2(lp, bp) > LAND_REACH_M * LAND_REACH_M {
                continue;
            }
            if docks.iter().any(|(_, pts)| in_footprint(pts, lp, 2.0)) {
                continue;
            }
            let key = ((dist2(lp, bp).sqrt() * 1000.0).round() as i64, k * 1024 + i);
            cands.push((key, sp, (atan2(n[1], n[0]), lp, on_main(&np))));
        }
    }
    for (sp, (yaw, lp, main)) in space_out(cands, BEACH_SPACING_M) {
        let flags = XL_BOARD | XL_ALIGHT | if main { XL_MAIN_ISLAND } else { 0 };
        out.push(link(XL_BEACH, flags, sp, yaw, lp, mm(bow) as u32));
        rep.beach += 1;
    }
    // Dock boarding points.
    for (id, pts) in &docks {
        let mut cands = Vec::new();
        let np_ = pts.len();
        for k in 0..np_ {
            let (a, c) = (f64p(pts[k]), f64p(pts[(k + 1) % np_]));
            let d = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let len = (d[0] * d[0] + d[1] * d[1]).sqrt();
            if len < 1e-6 {
                continue;
            }
            let yaw = atan2(d[1], d[0]);
            let m = (len / SAMPLE_M).ceil().max(1.0) as usize;
            for i in 0..m {
                let t = (i as f64 + 0.5) / m as f64;
                let q = [a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t];
                let reach = (radius + DOCK_REACH_EXTRA_M) as f32;
                let Ok(wn) = w.nearest_in(boat, f32p([q[0], q[1], q[2] - 3.0]), [reach, reach, 4.0]) else {
                    continue;
                };
                let lm = DOCK_LAND_M as f32;
                let Ok(ln) = w.nearest_in(foot, f32p(q), [lm, lm, 1.5]) else { continue };
                let wpos = f64p(wn.pos);
                let key = ((dist2(wpos, q).sqrt() * 1000.0).round() as i64, k * 1024 + i);
                cands.push((key, wpos, (yaw, f64p(ln.pos), on_main(&ln))));
            }
        }
        for (wpos, (yaw, lp, main)) in space_out(cands, DOCK_SPACING_M) {
            let flags = XL_BOARD | XL_ALIGHT | if main { XL_MAIN_ISLAND } else { 0 };
            let gap = (dist2(wpos, lp).sqrt() * 1000.0).round() as u32;
            out.push(WaterLink { site: *id, ..link(XL_DOCK, flags, wpos, yaw, lp, gap) });
            rep.dock += 1;
        }
    }
    // Spawner seats.
    for st in s.sites.iter() {
        if SiteKind::from_u8(st.kind) != Some(SiteKind::VehicleSpawner) || st.class != b.id {
            continue;
        }
        let pos = [st.pos[0] as f64, st.pos[1] as f64, st.pos[2] as f64];
        let snap = (radius + SPAWN_SNAP_EXTRA_M) as f32;
        let (wpos, off) = match w.nearest_in(boat, st.pos, [snap, snap, 3.0]) {
            Ok(np) => (f64p(np.pos), 0),
            Err(_) => (pos, XL_OFF_LAYER),
        };
        // The site's yaw is its right axis; the bow points 90 degrees left of it.
        let yaw = st.yaw as f64;
        let fwd = wrap_pi(yaw + core::f64::consts::FRAC_PI_2);
        let (sn, cs) = sin_cos(yaw);
        let world = |l: [f32; 3]| {
            let (x, y) = (l[0] as f64, l[1] as f64);
            [pos[0] + x * cs - y * sn, pos[1] + x * sn + y * cs, pos[2] + l[2] as f64]
        };
        for si in st.seat_first..st.seat_first + st.seat_count {
            let Some(seat) = s.seats.get(si as usize) else { continue };
            let (entry, exit) = (world(seat.entry), world(seat.exit));
            let er = (seat.radius as f64).max(1.0) as f32;
            let land = w
                .nearest_in(foot, f32p(exit), [2.0, 2.0, 2.0])
                .or_else(|_| w.nearest_in(foot, f32p(entry), [er, er, 2.0]));
            let Ok(ln) = land else {
                rep.seats_unreached += 1;
                continue;
            };
            let flags = XL_BOARD | XL_ALIGHT | off | if on_main(&ln) { XL_MAIN_ISLAND } else { 0 };
            let radius_mm = (seat.radius as f64 * 1000.0).round().max(0.0) as u32;
            out.push(WaterLink {
                seat: seat.seat,
                site: st.id,
                ..link(XL_SPAWN_SEAT, flags, wpos, fwd, f64p(ln.pos), radius_mm)
            });
            rep.seats += 1;
        }
    }
    out
}
