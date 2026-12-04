//! Debug exports for viewing and diffing: `.cwscene` / `.cwnav` -> JSON, and meshes / links -> Wavefront OBJ.
//!
//! The output is deterministic (fixed field order, Rust's shortest round-trip float printing), so two exports of
//! the same file are identical and a text diff of two exports shows what changed.

use std::fmt::Write as _;

use crate::common::{AgentClass, DestructionView, Domain};
use crate::container::Container;
use crate::hash::hex;
use crate::nav::{CacheTileView, LinkKind, NavTileView, NavView, SPAN_INACTIVE, TCAC};
use crate::scene::{PieceKind, SceneView};
use crate::tiles::{TileRecord, TileSet};

/// A minimal JSON writer (objects and arrays, pretty-printed with two-space indents).
#[derive(Default)]
pub struct Json {
    out: String,
    stack: Vec<bool>, // per open container: has a first element been written
    pending_key: bool,
}

impl Json {
    /// A new writer.
    pub fn new() -> Self {
        Self::default()
    }

    fn indent(&mut self) {
        self.out.push('\n');
        for _ in 0..self.stack.len() {
            self.out.push_str("  ");
        }
    }

    fn before_value(&mut self) {
        if self.pending_key {
            self.pending_key = false;
            return;
        }
        if let Some(first) = self.stack.last_mut() {
            let had = *first;
            *first = true;
            if had {
                self.out.push(',');
            }
            self.indent();
        }
    }

    /// Write an object key (the next call writes its value).
    pub fn key(&mut self, k: &str) -> &mut Self {
        self.before_value();
        self.string_raw(k);
        self.out.push_str(": ");
        self.pending_key = true;
        self
    }

    fn string_raw(&mut self, s: &str) {
        self.out.push('"');
        for c in s.chars() {
            match c {
                '"' => self.out.push_str("\\\""),
                '\\' => self.out.push_str("\\\\"),
                '\n' => self.out.push_str("\\n"),
                c if (c as u32) < 0x20 => {
                    let _ = write!(self.out, "\\u{:04x}", c as u32);
                }
                c => self.out.push(c),
            }
        }
        self.out.push('"');
    }

    /// Open an object.
    pub fn begin_obj(&mut self) -> &mut Self {
        self.before_value();
        self.out.push('{');
        self.stack.push(false);
        self
    }

    /// Close an object.
    pub fn end_obj(&mut self) -> &mut Self {
        let had = self.stack.pop().unwrap_or(false);
        if had {
            self.indent();
        }
        self.out.push('}');
        self
    }

    /// Open an array.
    pub fn begin_arr(&mut self) -> &mut Self {
        self.before_value();
        self.out.push('[');
        self.stack.push(false);
        self
    }

    /// Close an array.
    pub fn end_arr(&mut self) -> &mut Self {
        self.end_obj();
        self.out.pop();
        self.out.push(']');
        self
    }

    /// A string value.
    pub fn str(&mut self, s: &str) -> &mut Self {
        self.before_value();
        self.string_raw(s);
        self
    }

    /// An integer value.
    pub fn int(&mut self, v: i64) -> &mut Self {
        self.before_value();
        let _ = write!(self.out, "{v}");
        self
    }

    /// A float value (`null` if not finite).
    pub fn num(&mut self, v: f32) -> &mut Self {
        self.before_value();
        if v.is_finite() {
            let _ = write!(self.out, "{v}");
        } else {
            self.out.push_str("null");
        }
        self
    }

    /// An array of numbers written on one line.
    pub fn ints<I: IntoIterator<Item = i64>>(&mut self, it: I) -> &mut Self {
        self.before_value();
        self.out.push('[');
        for (i, v) in it.into_iter().enumerate() {
            if i > 0 {
                self.out.push_str(", ");
            }
            let _ = write!(self.out, "{v}");
        }
        self.out.push(']');
        self
    }

    /// An array of floats written on one line.
    pub fn nums(&mut self, it: &[f32]) -> &mut Self {
        self.before_value();
        self.out.push('[');
        for (i, v) in it.iter().enumerate() {
            if i > 0 {
                self.out.push_str(", ");
            }
            if v.is_finite() {
                let _ = write!(self.out, "{v}");
            } else {
                self.out.push_str("null");
            }
        }
        self.out.push(']');
        self
    }

    /// `key: string`.
    pub fn kv_str(&mut self, k: &str, v: &str) -> &mut Self {
        self.key(k).str(v)
    }

    /// `key: integer`.
    pub fn kv_int(&mut self, k: &str, v: i64) -> &mut Self {
        self.key(k).int(v)
    }

    /// The text, with a final newline.
    pub fn finish(mut self) -> String {
        self.out.push('\n');
        self.out
    }
}

fn container_json(j: &mut Json, c: &Container<'_>) {
    let h = &c.header;
    j.key("header").begin_obj();
    j.kv_str("magic", &String::from_utf8_lossy(&h.magic));
    j.kv_str("version", &format!("{}.{}", h.major, h.minor));
    j.kv_str("axis", "z_up").kv_str("unit", "metres");
    j.kv_int("file_size", h.file_size as i64);
    j.kv_str("source_hash", &hex(&h.source_hash));
    j.end_obj();
    j.key("chunks").begin_arr();
    for ch in &c.chunks {
        j.begin_obj();
        j.kv_str("id", &ch.id.as_str());
        j.kv_str("version", &format!("{}.{}", ch.major, ch.minor));
        j.kv_int("offset", ch.offset as i64).kv_int("size", ch.data.len() as i64);
        j.kv_str("crc32", &format!("{:08x}", ch.crc));
        j.end_obj();
    }
    j.end_arr();
}

fn classes_json(j: &mut Json, cls: impl Iterator<Item = AgentClass>) {
    j.key("classes").begin_arr();
    for c in cls {
        j.begin_obj();
        j.kv_int("id", c.id as i64).kv_str("name", &c.name_str());
        j.kv_str("domain", Domain::from_u8(c.domain).map_or("?", |d| d.name()));
        for (k, v) in [
            ("radius_mm", c.radius_mm),
            ("height_mm", c.height_mm),
            ("crouch_height_mm", c.crouch_height_mm),
            ("step_mm", c.step_mm),
            ("slope_cdeg", c.slope_cdeg),
            ("water_mm", c.water_mm),
            ("turn_radius_mm", c.turn_radius_mm),
            ("speed_mmps", c.speed_mmps),
            ("cell_mm", c.cell_mm),
            ("cell_h_mm", c.cell_h_mm),
        ] {
            j.kv_int(k, v as i64);
        }
        j.kv_int("tile_cells", c.tile_cells as i64).kv_int("layer", c.layer as i64);
        j.key("origin_mm").ints(c.origin_mm.iter().map(|&v| v as i64));
        j.end_obj();
    }
    j.end_arr();
}

fn parts_json(j: &mut Json, p: &DestructionView<'_>) {
    j.key("destruction").begin_obj();
    j.key("objects").begin_arr();
    for (i, o) in p.objects.iter().enumerate() {
        j.begin_obj();
        j.kv_int("index", i as i64).kv_int("object_ref", o.object_ref as i64);
        j.key("parts").ints((o.part_first..o.part_first + o.part_count).map(|v| v as i64));
        j.kv_int("ruin_part", if o.ruin_part == u16::MAX { -1 } else { o.ruin_part as i64 });
        j.kv_int("collapse_pct", o.collapse_pct as i64);
        j.end_obj();
    }
    j.end_arr();
    j.key("parts").begin_arr();
    for (i, pt) in p.parts.iter().enumerate() {
        j.begin_obj();
        j.kv_int("index", i as i64).kv_int("object", pt.object as i64).kv_int("part_number", pt.part_number as i64);
        j.key("health_permille_by_state").ints(
            (pt.state_first..pt.state_first + pt.state_count as u32)
                .filter_map(|s| p.states.get(s as usize))
                .map(|s| s.health_permille as i64),
        );
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();
}

fn meta_json(j: &mut Json, meta: &[(String, String)]) {
    j.key("meta").begin_obj();
    for (k, v) in meta {
        j.kv_str(k, v);
    }
    j.end_obj();
}

/// A `.cwscene` as JSON (every record).
pub fn scene_to_json(s: &SceneView<'_>) -> String {
    let mut j = Json::new();
    j.begin_obj();
    container_json(&mut j, &s.container);
    classes_json(&mut j, s.classes.iter());
    j.kv_int("vertex_count", s.verts.len() as i64).kv_int("triangle_count", s.tris.len() as i64);
    j.key("pieces").begin_arr();
    for p in s.pieces.iter() {
        j.begin_obj();
        j.kv_str("kind", PieceKind::from_u8(p.kind).map_or("?", |k| k.name()));
        j.kv_int("tri_first", p.tri_first as i64).kv_int("tri_count", p.tri_count as i64);
        j.kv_int("body", p.body as i64).kv_int("material", p.material as i64);
        if p.part != u32::MAX {
            j.kv_int("part", p.part as i64).kv_int("state", p.state as i64);
        }
        j.end_obj();
    }
    j.end_arr();
    j.key("heightfields").begin_arr();
    for h in s.heightfields.iter() {
        j.begin_obj();
        j.key("origin").nums(&h.origin);
        j.key("cell").num(h.cell).key("scale").num(h.scale);
        j.kv_int("width", h.width as i64).kv_int("height", h.height as i64);
        j.kv_int("material", h.material as i64);
        j.end_obj();
    }
    j.end_arr();
    j.key("water").begin_arr();
    for w in s.water.iter() {
        j.begin_obj();
        j.kv_int("id", w.id as i64).kv_int("kind", w.kind as i64);
        j.kv_int("tri_first", w.tri_first as i64).kv_int("tri_count", w.tri_count as i64);
        j.kv_int("depth_mm", w.depth_mm as i64);
        j.end_obj();
    }
    j.end_arr();
    j.key("links").begin_arr();
    for l in s.links.iter() {
        j.begin_obj();
        j.kv_str("kind", LinkKind::from_u8(l.kind).map_or("?", |k| k.name()));
        j.kv_int("id", l.id as i64).kv_int("flags", l.flags as i64);
        j.key("a").nums(&l.a).key("b").nums(&l.b).key("width").num(l.width);
        j.end_obj();
    }
    j.end_arr();
    j.key("sites").begin_arr();
    for st in s.sites.iter() {
        j.begin_obj();
        j.kv_int("kind", st.kind as i64).kv_int("id", st.id as i64).kv_int("team", st.team as i64);
        j.kv_int("class", st.class as i64);
        j.key("pos").nums(&st.pos).key("yaw").num(st.yaw);
        j.key("points").begin_arr();
        for k in st.point_first..st.point_first + st.point_count {
            if let Some(p) = s.site_points.get(k as usize) {
                j.nums(&p);
            }
        }
        j.end_arr();
        j.key("seats").begin_arr();
        for k in st.seat_first..st.seat_first + st.seat_count {
            if let Some(se) = s.seats.get(k as usize) {
                j.begin_obj();
                j.kv_int("seat", se.seat as i64).kv_int("flags", se.flags as i64);
                j.key("entry").nums(&se.entry).key("radius").num(se.radius).key("exit").nums(&se.exit);
                j.end_obj();
            }
        }
        j.end_arr();
        j.end_obj();
    }
    j.end_arr();
    j.key("seeds").begin_arr();
    for sd in s.seeds.iter() {
        j.begin_obj();
        j.kv_int("kind", sd.kind as i64).kv_int("id", sd.id as i64).kv_int("team", sd.team as i64);
        j.key("pos").nums(&sd.pos).key("yaw").num(sd.yaw);
        j.end_obj();
    }
    j.end_arr();
    parts_json(&mut j, &s.parts);
    meta_json(&mut j, &s.meta());
    j.end_obj();
    j.finish()
}

fn tile_dir_json(j: &mut Json, set: &TileSet<'_>, f: &mut dyn FnMut(&mut Json, &TileRecord<'_>)) {
    j.begin_arr();
    for r in set.iter() {
        j.begin_obj();
        j.kv_int("layer", r.key.layer as i64).kv_int("tx", r.key.tx as i64).kv_int("ty", r.key.ty as i64);
        j.kv_int("revision", r.revision as i64).kv_int("payload_version", r.payload_version as i64);
        j.kv_str("codec", if r.codec == 0 { "none" } else { "cwlz1" });
        j.kv_int("stored_len", r.stored.len() as i64).kv_int("raw_len", r.raw_len as i64);
        j.kv_str("crc32", &format!("{:08x}", r.crc));
        f(j, &r);
        j.end_obj();
    }
    j.end_arr();
}

/// A `.cwnav` as JSON. With `full`, every navmesh polygon and link and every cache column is listed; without,
/// per-tile counts only.
pub fn nav_to_json(n: &NavView<'_>, full: bool) -> String {
    let mut j = Json::new();
    j.begin_obj();
    container_json(&mut j, &n.container);
    classes_json(&mut j, n.classes.iter());
    parts_json(&mut j, &n.parts);
    j.key("tiles");
    tile_dir_json(&mut j, &n.tiles, &mut |j, r| {
        let Ok(t) = NavTileView::parse(r.stored) else { return };
        let h = t.header;
        j.kv_int("class", h.class as i64).kv_int("origin_z", h.origin_z as i64);
        for (k, v) in [
            ("verts", h.vert_count),
            ("polys", h.poly_count),
            ("detail_tris", h.detail_tri_count),
            ("bv_nodes", h.bv_node_count),
            ("links", h.link_count),
        ] {
            j.kv_int(k, v as i64);
        }
        if full {
            j.key("vertices").begin_arr();
            for v in t.verts.iter() {
                j.ints(v.iter().map(|&c| c as i64));
            }
            j.end_arr();
            j.key("polygons").begin_arr();
            for p in t.polys.iter() {
                let n = p.vert_count as usize;
                j.begin_obj();
                j.key("verts").ints(p.verts[..n].iter().map(|&c| c as i64));
                j.key("neis").ints(p.neis[..n].iter().map(|&c| c as i64));
                j.kv_int("area", p.area as i64).kv_int("flags", p.flags as i64).kv_int("part", p.part as i64);
                j.end_obj();
            }
            j.end_arr();
            j.key("off_mesh_links").begin_arr();
            for l in t.links.iter() {
                j.begin_obj();
                j.kv_str("kind", LinkKind::from_u8(l.kind).map_or("?", |k| k.name()));
                j.key("a").ints(l.a.iter().map(|&c| c as i64)).key("b").ints(l.b.iter().map(|&c| c as i64));
                j.kv_int("radius", l.radius as i64).kv_int("flags", l.flags as i64);
                j.kv_int("reference", l.reference as i64);
                j.end_obj();
            }
            j.end_arr();
        }
    });
    j.key("tile_cache");
    tile_dir_json(&mut j, &n.cache, &mut |j, r| {
        let raw = match r.raw(TCAC) {
            Ok(raw) => raw,
            Err(e) => {
                j.kv_str("error", &e.to_string());
                return;
            }
        };
        let Ok(t) = CacheTileView::parse(&raw) else {
            j.kv_str("error", "malformed cache tile");
            return;
        };
        let h = t.header;
        j.kv_int("width", h.width as i64).kv_int("height", h.height as i64).kv_int("border", h.border as i64);
        j.kv_int("origin_z", h.origin_z as i64).kv_int("spans", h.span_count as i64);
        let tagged = t.spans.iter().filter(|s| s.part != u16::MAX).count();
        let inactive = t.spans.iter().filter(|s| s.area & SPAN_INACTIVE != 0).count();
        j.kv_int("part_tagged_spans", tagged as i64).kv_int("inactive_spans", inactive as i64);
        j.kv_int("overflow_tags", h.overflow_count as i64);
        if full {
            j.key("columns").begin_arr();
            for y in 0..h.height {
                for x in 0..h.width {
                    let spans: Vec<_> = t.column(x, y).collect();
                    if spans.is_empty() {
                        continue;
                    }
                    j.begin_obj();
                    j.key("xy").ints([x as i64, y as i64]);
                    j.key("spans").begin_arr();
                    for s in spans {
                        j.ints([s.smin as i64, s.smax as i64, s.part as i64, s.state as i64, s.area as i64]);
                    }
                    j.end_arr();
                    j.end_obj();
                }
            }
            j.end_arr();
        }
    });
    meta_json(&mut j, &n.meta());
    j.end_obj();
    j.finish()
}

/// A small OBJ builder.
#[derive(Default)]
pub struct Obj {
    out: String,
    nv: usize,
}

impl Obj {
    /// A new builder with a header comment.
    pub fn new(title: &str) -> Self {
        Self { out: format!("# causeway debug export: {title}\n# Z-up metres\n"), nv: 0 }
    }
    /// Start a named group.
    pub fn group(&mut self, name: &str) {
        let _ = writeln!(self.out, "g {name}");
    }
    /// Add a vertex; returns its 1-based OBJ index.
    pub fn v(&mut self, p: [f32; 3]) -> usize {
        let _ = writeln!(self.out, "v {} {} {}", p[0], p[1], p[2]);
        self.nv += 1;
        self.nv
    }
    /// A face over 1-based indices.
    pub fn f(&mut self, idx: &[usize]) {
        self.out.push('f');
        for i in idx {
            let _ = write!(self.out, " {i}");
        }
        self.out.push('\n');
    }
    /// A polyline over 1-based indices.
    pub fn l(&mut self, idx: &[usize]) {
        self.out.push('l');
        for i in idx {
            let _ = write!(self.out, " {i}");
        }
        self.out.push('\n');
    }
    /// The text.
    pub fn finish(self) -> String {
        self.out
    }
}

/// A `.cwscene`'s geometry as OBJ: one group per piece, heightfields as grids, water bodies, links and site
/// polygons as lines, seeds as short vertical lines.
pub fn scene_to_obj(s: &SceneView<'_>) -> String {
    let mut o = Obj::new("cwscene");
    let base = o.nv;
    for v in s.verts.iter() {
        o.v(v);
    }
    let tri =
        |o: &mut Obj, t: [u32; 3]| o.f(&[base + t[0] as usize + 1, base + t[1] as usize + 1, base + t[2] as usize + 1]);
    for (i, p) in s.pieces.iter().enumerate() {
        let kind = PieceKind::from_u8(p.kind).map_or("unknown", |k| k.name());
        if p.part != u32::MAX {
            o.group(&format!("piece_{i}_{kind}_part{}_state{}", p.part, p.state));
        } else {
            o.group(&format!("piece_{i}_{kind}"));
        }
        for t in p.tri_first..p.tri_first + p.tri_count {
            if let Some(t) = s.tris.get(t as usize) {
                tri(&mut o, t);
            }
        }
    }
    for (i, w) in s.water.iter().enumerate() {
        o.group(&format!("water_{i}_body{}", w.id));
        for t in w.tri_first..w.tri_first + w.tri_count {
            if let Some(t) = s.tris.get(t as usize) {
                tri(&mut o, t);
            }
        }
    }
    for (k, h) in s.heightfields.iter().enumerate() {
        o.group(&format!("heightfield_{k}"));
        let mut idx = vec![0usize; (h.width * h.height) as usize];
        for j in 0..h.height {
            for i in 0..h.width {
                if let Some(z) = s.hf_sample(&h, i, j) {
                    let p = [h.origin[0] + i as f32 * h.cell, h.origin[1] + j as f32 * h.cell, z];
                    idx[(j * h.width + i) as usize] = o.v(p);
                }
            }
        }
        for j in 0..h.height - 1 {
            for i in 0..h.width - 1 {
                let at = |a: u32, b: u32| idx[(b * h.width + a) as usize];
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                if a != 0 && b != 0 && c != 0 && d != 0 {
                    o.f(&[a, b, c]);
                    o.f(&[a, c, d]);
                }
            }
        }
    }
    for (i, l) in s.links.iter().enumerate() {
        o.group(&format!("link_{i}_{}", LinkKind::from_u8(l.kind).map_or("?", |k| k.name())));
        let a = o.v(l.a);
        let b = o.v(l.b);
        o.l(&[a, b]);
    }
    for (i, st) in s.sites.iter().enumerate() {
        o.group(&format!("site_{i}"));
        let pts: Vec<usize> = (st.point_first..st.point_first + st.point_count)
            .filter_map(|k| s.site_points.get(k as usize))
            .map(|p| o.v(p))
            .collect();
        if pts.len() >= 2 {
            let mut loop_ = pts.clone();
            loop_.push(pts[0]);
            o.l(&loop_);
        }
    }
    for (i, sd) in s.seeds.iter().enumerate() {
        o.group(&format!("seed_{i}_kind{}", sd.kind));
        let a = o.v(sd.pos);
        let b = o.v([sd.pos[0], sd.pos[1], sd.pos[2] + 2.0]);
        o.l(&[a, b]);
    }
    o.finish()
}

/// A `.cwnav` as OBJ: navmesh polygons per tile (world coordinates from the class settings), off-mesh links as
/// lines and, with `spans`, the top face of every active tile-cache span.
pub fn nav_to_obj(n: &NavView<'_>, spans: bool) -> String {
    let mut o = Obj::new("cwnav");
    for r in n.tiles.iter() {
        let Ok(t) = NavTileView::parse(r.stored) else { continue };
        let h = t.header;
        let Some(c) = n.classes.iter().find(|c| c.id == h.class) else { continue };
        let (cs, ch) = (c.cell_mm as f32 / 1000.0, c.cell_h_mm as f32 / 1000.0);
        let ox = c.origin_mm[0] as f32 / 1000.0 + (h.tx as f32 * c.tile_cells as f32) * cs;
        let oy = c.origin_mm[1] as f32 / 1000.0 + (h.ty as f32 * c.tile_cells as f32) * cs;
        let oz = c.origin_mm[2] as f32 / 1000.0 + h.origin_z as f32 * ch;
        let w = |p: [i64; 3]| [ox + p[0] as f32 * cs, oy + p[1] as f32 * cs, oz + p[2] as f32 * ch];
        o.group(&format!("tile_l{}_{}_{}_rev{}", h.layer, h.tx, h.ty, r.revision));
        let base = o.nv;
        for v in t.verts.iter() {
            o.v(w([v[0] as i64, v[1] as i64, v[2] as i64]));
        }
        for p in t.polys.iter() {
            let idx: Vec<usize> = p.verts[..p.vert_count as usize].iter().map(|&i| base + i as usize + 1).collect();
            o.f(&idx);
        }
        for (k, l) in t.links.iter().enumerate() {
            o.group(&format!(
                "tile_l{}_{}_{}_link{k}_{}",
                h.layer,
                h.tx,
                h.ty,
                LinkKind::from_u8(l.kind).map_or("?", |x| x.name())
            ));
            let a = o.v(w(l.a.map(|x| x as i64)));
            let b = o.v(w(l.b.map(|x| x as i64)));
            o.l(&[a, b]);
        }
    }
    if spans {
        for r in n.cache.iter() {
            let Ok(raw) = r.raw(TCAC) else { continue };
            let Ok(t) = CacheTileView::parse(&raw) else { continue };
            let h = t.header;
            let Some(c) = n.classes.iter().find(|c| c.layer == h.layer) else { continue };
            let (cs, ch) = (c.cell_mm as f32 / 1000.0, c.cell_h_mm as f32 / 1000.0);
            let b = h.border as f32;
            let ox = c.origin_mm[0] as f32 / 1000.0 + (h.tx as f32 * c.tile_cells as f32 - b) * cs;
            let oy = c.origin_mm[1] as f32 / 1000.0 + (h.ty as f32 * c.tile_cells as f32 - b) * cs;
            let oz = c.origin_mm[2] as f32 / 1000.0 + h.origin_z as f32 * ch;
            o.group(&format!("cache_l{}_{}_{}", h.layer, h.tx, h.ty));
            for y in 0..h.height {
                for x in 0..h.width {
                    for s in t.column(x, y) {
                        if s.area & SPAN_INACTIVE != 0 {
                            continue;
                        }
                        let z = oz + s.smax as f32 * ch;
                        let (x0, y0) = (ox + x as f32 * cs, oy + y as f32 * cs);
                        let a = o.v([x0, y0, z]);
                        let b = o.v([x0 + cs, y0, z]);
                        let c2 = o.v([x0 + cs, y0 + cs, z]);
                        let d = o.v([x0, y0 + cs, z]);
                        o.f(&[a, b, c2, d]);
                    }
                }
            }
        }
    }
    o.finish()
}
