//! Cover points (docs/explanation/techniques.md 3.10.2): where a navmesh wall edge has solid beside it that rises to
//! half cover (0.9 - 1.6 m above the floor) or full cover (1.6 m and above), with the direction towards the cover and
//! the destructible part whose solid makes the cover's top.
//!
//! One function of a navmesh tile and the tactical class's rasterised spans of the same tile (a `TCAC` record:
//! the tile plus its border) under a set of part states, so the bake and a run-time rebuild after destruction give
//! the same points (round CW5's rule). Integer millimetres for positions, `f64` (`+ - * /`, `sqrt`) for the
//! probe directions: identical on x86_64 and i686.

use causeway_format::common::{AgentClass, NONE_U16};
use causeway_format::nav::{AREA_WATER_SURFACE, CacheTile, NavTileView};
use causeway_format::tact::{COVER_FULL, COVER_HALF, CoverPoint};

/// Spacing of cover samples along a wall edge, mm.
pub const COVER_SPACING_MM: i64 = 1000;
/// Lowest cover, mm above the floor (half cover).
pub const HALF_MIN_MM: i64 = 900;
/// Lowest full cover, mm (below it: half cover; docs/explanation/techniques.md's half band is 0.9-1.4 m, and 1.4-1.6 m
/// still hides only a crouched body, so it counts as half too).
pub const FULL_MIN_MM: i64 = 1600;
/// A solid counts as standing on the floor when its bottom is below floor + this (mm).
const BASE_MM: i64 = 500;
/// ... and when its top is above floor + this (mm): not the floor itself.
const KNEE_MM: i64 = 300;
/// Spans stacked within this gap (mm) form one cover.
const STACK_GAP_MM: i64 = 100;
/// Probe distances beyond the edge, mm, added to the class radius minus 100 mm.
const PROBES_MM: [i64; 4] = [0, 200, 400, 600];

/// The cover points of one navmesh tile of `class` (the tactical class) from its cache record `cache` (same
/// tile, any border) under `states` (index = part index; parts past the end intact). `cluster` and `exposure`
/// are left 0 for the caller. Points come polygon by polygon, edge by edge, along each edge.
pub fn extract(class: &AgentClass, t: &NavTileView<'_>, cache: &CacheTile, states: &[u8]) -> Vec<CoverPoint> {
    let mut out = Vec::new();
    let h = t.header;
    let cell = class.cell_mm.max(1) as i64;
    let cell_h = class.cell_h_mm.max(1) as i64;
    let tile = class.tile_cells.max(1) as i64;
    let o = class.origin_mm.map(|v| v as i64);
    let ch = cache.header;
    if (ch.tx, ch.ty) != (h.tx, h.ty) {
        return out;
    }
    let (w, border) = (ch.width as i64, ch.border as i64);
    let state_of = |p: u16| if p == NONE_U16 { 0 } else { states.get(p as usize).copied().unwrap_or(0) };
    let world = |v: [u16; 3]| -> [i64; 3] {
        [
            o[0] + (h.tx as i64 * tile + v[0] as i64) * cell,
            o[1] + (h.ty as i64 * tile + v[1] as i64) * cell,
            o[2] + (h.origin_z as i64 + v[2] as i64) * cell_h,
        ]
    };
    // The cover over the floor at `floor` (mm) in the cache column holding (x, y) mm: (height mm, part, state).
    let probe = |x: f64, y: f64, floor: i64| -> Option<(i64, u16, u8)> {
        let gx = ((x - o[0] as f64) / cell as f64).floor() as i64;
        let gy = ((y - o[1] as f64) / cell as f64).floor() as i64;
        let (lx, ly) = (gx - h.tx as i64 * tile + border, gy - h.ty as i64 * tile + border);
        if lx < 0 || ly < 0 || lx >= w || ly >= ch.height as i64 {
            return None;
        }
        let c = (ly * w + lx) as usize;
        let (a, b) = (*cache.columns.get(c)? as usize, *cache.columns.get(c + 1)? as usize);
        let z = |s: u16| o[2] + (ch.origin_z as i64 + s as i64) * cell_h;
        let mut top: Option<(i64, u16, u8)> = None;
        for s in cache.spans.get(a..b)? {
            if s.area & 0x7F == AREA_WATER_SURFACE || state_of(s.part) != s.state {
                continue;
            }
            let (lo, hi) = (z(s.smin), z(s.smax));
            let joins = match top {
                None => lo < floor + BASE_MM && hi > floor + KNEE_MM,
                Some((t, _, _)) => lo <= t + STACK_GAP_MM && hi > t,
            };
            if joins && top.is_none_or(|(t, _, _)| hi > t) {
                top = Some((hi, s.part, s.state));
            }
        }
        top.map(|(t, p, s)| (t - floor, p, s))
    };
    let r = class.radius_mm as i64 - 100;
    for p in t.polys.iter() {
        let n = (p.vert_count as usize).min(6);
        for e in 0..n {
            if p.neis[e] != 0 {
                continue;
            }
            let (Some(va), Some(vb)) = (t.verts.get(p.verts[e] as usize), t.verts.get(p.verts[(e + 1) % n] as usize))
            else {
                continue;
            };
            let (a, b) = (world(va), world(vb));
            let (dx, dy) = ((b[0] - a[0]) as f64, (b[1] - a[1]) as f64);
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1.0 {
                continue;
            }
            // Outward normal: polygons are counter-clockwise from above, so the wall is to the right of a -> b.
            let (nx, ny) = (dy / len, -dx / len);
            let count = ((len as i64 + COVER_SPACING_MM / 2) / COVER_SPACING_MM).max(1);
            for i in 0..count {
                let (num, den) = (2 * i + 1, 2 * count);
                let pos = [
                    a[0] + (b[0] - a[0]) * num / den,
                    a[1] + (b[1] - a[1]) * num / den,
                    a[2] + (b[2] - a[2]) * num / den,
                ];
                let mut best: Option<(i64, u16, u8)> = None;
                for d in PROBES_MM {
                    let dist = (r + d) as f64;
                    let (x, y) = (pos[0] as f64 + nx * dist, pos[1] as f64 + ny * dist);
                    if let Some(c) = probe(x, y, pos[2])
                        && best.is_none_or(|b| c.0 > b.0)
                    {
                        best = Some(c);
                    }
                }
                let Some((hgt, part, state)) = best else { continue };
                if hgt < HALF_MIN_MM {
                    continue;
                }
                let kind = if hgt < FULL_MIN_MM { COVER_HALF } else { COVER_FULL };
                out.push(CoverPoint {
                    pos: [pos[0] as i32, pos[1] as i32, pos[2] as i32],
                    dir: [(nx * 30000.0).round() as i16, (ny * 30000.0).round() as i16],
                    height_cm: (hgt / 10).min(u16::MAX as i64) as u16,
                    kind,
                    state,
                    part,
                    ..CoverPoint::default()
                });
            }
        }
    }
    out
}
