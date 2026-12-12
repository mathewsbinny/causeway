//! Boats on the water layer (round CW7, docs/explanation/techniques.md 3.6.2).
//!
//! A boat class's navmesh is its water layer: polygons at the water surface where the water is at least the draft
//! deep and no solid crosses the waterline band, eroded by the class radius (the shore buffer). Corridors, HPA* and
//! [`crate::vehicle::VehiclePlanner`] (with [`crate::vehicle::VehicleSpec::BOAT`] and
//! [`crate::vehicle::VehiclePlanOptions::boat`]) work on it unchanged. This module reads the `WATR` chunk's
//! transition links ([`links`]) and gives the water layer's open edges ([`open_edges`]: the shore line the bake
//! samples for beach landing points, and what local steering keeps off).

use causeway_format::watr::{WaterClass, WaterLink, WaterView};

use crate::geom::P3;
use crate::query::poly_rec;
use crate::{AgentClassId, PolyRef, World};

/// An edge of a live polygon with no polygon across it (a wall of the class's navmesh).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpenEdge {
    /// The polygon.
    pub poly: PolyRef,
    /// The edge's index in the polygon.
    pub edge: u8,
    /// Start corner (counter-clockwise seen from above, so the outside is on the right).
    pub a: P3,
    /// End corner.
    pub b: P3,
}

/// The open edges of a class's live polygons, in polygon id then edge order.
pub fn open_edges(w: &World<'_>, class: AgentClassId) -> Vec<OpenEdge> {
    let Ok(ci) = w.class_index(class) else { return Vec::new() };
    let m = &w.meshes[ci];
    let mut out = Vec::new();
    for p in w.polys(class) {
        let Some((poly, t, _)) = poly_rec(w, m, p.id) else { continue };
        let g = m.poly_geo(&t, &poly);
        let conns = m.conns_of(p.id).1;
        for k in 0..g.n {
            if conns.iter().any(|c| !c.is_link() && c.edge as usize == k) {
                continue;
            }
            out.push(OpenEdge { poly: p, edge: k as u8, a: g.v[k], b: g.v[(k + 1) % g.n] });
        }
    }
    out
}

/// The `WATR` chunk of the world's file, if it has one.
pub fn view<'a>(w: &World<'a>) -> Option<WaterView<'a>> {
    w.file().water
}

/// A boat class's water settings, if the file has them.
pub fn class(w: &World<'_>, class: AgentClassId) -> Option<WaterClass> {
    view(w).and_then(|v| v.class(class.0))
}

/// A boat class's transition links (beach landing points, dock boarding points, spawner seats), as baked.
pub fn links(w: &World<'_>, class: AgentClassId) -> Vec<WaterLink> {
    view(w).map(|v| v.links_of(class.0)).unwrap_or_default()
}

/// Millimetres to metres.
pub fn mm(p: [i32; 3]) -> P3 {
    [p[0] as f64 / 1000.0, p[1] as f64 / 1000.0, p[2] as f64 / 1000.0]
}
