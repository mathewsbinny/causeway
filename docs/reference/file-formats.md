---
title: File formats
type: reference
audience: developer
status: current
owner: nav
last-reviewed: 2026-12-12
---
# File formats

The code is `crates/causeway-format`; this page is the spec it implements. Both files are
little-endian, Z-up, metres. Format version **1.0** for `.cwscene`, **1.6** for `.cwnav` (1.1, round CW3: the `HPA0`
abstract graph, 6.3.4; 1.2, round CW5: the `PTIL` and `BRCH` chunks, 6.3.5 / 6.3.6, and tile-cache payload
version 2, 6.3.2; 1.3, round CW8: the `AIRF` chunk, 6.3.7, written only for scenes with air classes; 1.4, round
CW7: the `WATR` chunk, 6.3.8, written only for scenes with boat classes, and coarse cache records in fine heights,
6.3.2; 1.5, round CW11: the `TACT` tactical layer, 6.3.9, written for scenes with a foot class; 1.6, round CONC-ALL:
the `CONC` concealment layer, 6.3.10, in every file, empty with its reason when the scene has no ground cover). Every
file is written at 1.6; all chunks after `CLAS` are optional, so a reader takes files with any combination of `AIRF`, `WATR`
and `TACT`. Older readers skip the chunks they do not know, and refuse a 1.4 coarse record's `height_div` as a
reserved field instead of misreading it.

Design rules:

1. **Zero-copy loading.** Chunks start at 16-byte boundaries; every record has a fixed little-endian layout with
   no implicit padding, read in place from the (memory-mapped) file. Opening a file validates bounds, checksums and
   references once; after that a tile is a slice of the file, not a parsed copy. (Records are read field by field
   with `from_le_bytes`, so there is no `unsafe` and no dependence on host alignment or endianness; the 16-byte
   alignment keeps a pointer-cast reader in another language possible.)
2. **Per-tile records**, each independently compressed and versioned (section 4), for streaming, single-tile
   rebuilds and hot-swapping a re-baked tile (`causeway_runtime::World::swap_tile`).
3. **Deterministic bytes.** The layout is canonical (section 1.3): the same data always gives the same bytes, and
   the reader refuses any other placement, so write -> read -> write is byte-identical. Bakes use integer
   quantisation, fixed orders and no hash-map iteration; `META` holds no clocks.
4. **Debug export**: `cwtool json` (JSON) and `cwtool obj` (Wavefront OBJ) for viewing and diffing.
5. **No run-time dependencies**: the LZ codec (`CWLZ1`, section 5), CRC-32 and the 128-bit hash are built in.

## 6.1 The container (both files)

### 6.1.1 Header (64 bytes)

| Offset | Type | Field |
|---|---|---|
| 0 | `[u8; 4]` | magic: `CWSC` (scene) or `CWNV` (nav) |
| 4 | u16 | format major version (1) |
| 6 | u16 | format minor version (0) |
| 8 | u16 | header size (64) |
| 10 | u16 | chunk-table entry size (32) |
| 12 | u8 | axis tag (1 = Z up, right-handed) |
| 13 | u8 | unit tag (1 = metres) |
| 14 | u16 | flags (0) |
| 16 | u32 | chunk count |
| 20 | u32 | chunk-table offset (64) |
| 24 | u64 | file size |
| 32 | `[u8; 16]` | source hash (section 6.3.3 for `.cwnav`; producer-defined for `.cwscene`) |
| 48 | u32 | CRC-32 of the chunk table |
| 52 | `[u8; 8]` | reserved (0) |
| 60 | u32 | CRC-32 of header bytes 0..60 |

### 6.1.2 Chunk table (32 bytes per entry, right after the header)

| Offset | Type | Field |
|---|---|---|
| 0 | `[u8; 4]` | chunk id |
| 4 | u16 | chunk layout major version |
| 6 | u16 | chunk layout minor version |
| 8 | u64 | payload offset (a multiple of 16) |
| 16 | u64 | payload size |
| 24 | u32 | CRC-32 of the payload |
| 28 | u32 | reserved (0) |

### 6.1.3 Canonical layout and validation

The first payload starts at `align16(64 + 32 * count)`; each next payload at `align16(end of the previous)`; the
file ends at `align16(end of the last)`. Every gap is zero. The reader checks, in this order: the magic; the major
version (offset 4 is fixed for all versions, so a newer major is reported as such); the header CRC; the header
fields; the file size (shorter = truncated, longer = trailing bytes); the table CRC; then per chunk the alignment,
bounds, canonical position, zero padding, payload CRC and duplicate ids.

**Versions.** A different file major is refused (`MajorVersion`); a newer minor is read. A known chunk with a
different chunk major is refused (`ChunkVersion`); a newer chunk minor is read (minor revisions may only append
fields a 1.0 reader can ignore). **Unknown chunks are skipped**; `ContainerWriter::from_container` keeps them
verbatim, the typed writers drop them.

CRC-32 is IEEE 802.3 (reflected 0xEDB88320, check value `CBF43926`).

## 6.2 `.cwscene`: the source scene

Chunks, canonical order. Every array chunk's length must be a whole number of records. "Sectioned" chunks have a
16-byte header of `u32` counts (unused slots 0) followed by one section per count, each at a 16-byte boundary
(offsets computed, not stored), the payload padded to 16.

| Chunk | Layout | Contents |
|---|---|---|
| `CLAS` | array of `AgentClass` (80 B) | agent classes and bake settings (6.4.1); required |
| `VERT` | array of `[f32; 3]` | vertices of solids and water |
| `TRIS` | array of `[u32; 3]` | triangles, indices into `VERT` |
| `PIEC` | array of `Piece` (24 B) | tagged triangle ranges |
| `HFLD` | sectioned: heightfields (48 B), samples (u16) | regular grids |
| `WATR` | array of `WaterBody` (32 B) | water bodies, their surface triangles a range of `TRIS` |
| `LINK` | array of `SceneLink` (48 B) | ladders, jumps, drops, doors |
| `XSIT` | sectioned: sites (48 B), points (`[f32; 3]`), seats (32 B) | transition sites |
| `SEED` | array of `Seed` (32 B) | spawns and objectives |
| `PART` | 6.4.2 | destruction graph |
| `GCOV` | sectioned: layers (16 B), regions (32 B), cells (u16), volumes (32 B) | ground cover (round BOT-17; written only when not empty) |
| `META` | 6.4.3 | provenance |

**`Piece`** (24 B): `tri_first u32, tri_count u32, kind u8, body u8, material u16, part u32, state u8, flags u8,
reserved u16, reserved u32`. Kinds: 0 static, 1 destructible (shown by state `state` of part `part`), 2 walk-only
(infantry may walk it, vehicles may not), 3 no-nav (solid, carries no navmesh: roofs), 4 ladder (climbed through a
`LINK`), 5 water-blocker (boats only). Only destructible pieces name a part (else `0xFFFFFFFF`). `body` is the
engine body class (BFBC2 `'h'` / `'c'`).

**`Heightfield`** (48 B): `origin [f32; 3], cell f32, scale f32, width u32, height u32, sample_first u32,
material u16, flags u16, reserved [u32; 3]`. Sample (i, j) is at `origin + (i cell, j cell, s scale)`; `0xFFFF` is
a hole. At least 2 x 2 samples.

**`WaterBody`** (32 B): `id u32, kind u8 (0 sea, 1 river, 2 pond), flags u8, reserved u16, tri_first u32,
tri_count u32, depth_mm u32 (0 = from the ground), reserved [u32; 3]`.

**`SceneLink`** (48 B): `kind u8 (1 ladder, 2 jump up, 3 drop, 5 door; never 4 breach, which is baked), flags u8
(1 = both ways), reserved u16, id u32, a [f32; 3], b [f32; 3], width f32, part u32, reserved [u32; 2]`. Ladders run
from `a` (bottom) to `b` (top).

**`Site`** (48 B): `kind u8 (0 vehicle spawner, 1 deck, 2 airstrip, 3 helipad, 4 dock), team u8, class u16,
id u32, pos [f32; 3], yaw f32, point_first u32, point_count u32, seat_first u32, seat_count u32, reserved [u32; 2]`.
**`Seat`** (32 B): `seat u8, flags u8 (1 = may parachute), reserved u16, entry [f32; 3], radius f32, exit [f32; 3]`
(relative to the site pose).

**`Seed`** (32 B): `kind u8 (0 soldier spawn, 1 vehicle spawn, 2 objective), team u8, reserved u16, id u32,
pos [f32; 3], yaw f32, reserved [u32; 2]`.

**`GCOV`** (round BOT-17): what the adapter knows about ground cover. **`CoverLayer`** (16 B): `height f32` (grass
top above the ground, m), `density f32` (coverage at full density, 0-1), `view_distance f32` (the layer's draw
`ViewDistance` at scale 1.0, m; 0 unknown), `reserved u32`. **`CoverRegion`** (32 B): `origin [f32; 2], cell f32,
width u32, height u32, cell_first u32, reserved [u32; 2]`, a raster over the ground whose cells are `u16`: low byte
the layer (`0xFF` none), high byte its weight (0-255). **`FoliageRec`** (32 B): `base [f32; 3], radius f32,
height f32, density f32` (optical density per metre), `flags u32` (1 = opaque: blocks sight, as DICE's AI vision
ray stops at physics materials without SeeThrough), `reserved u32`; a vertical cylinder of foliage without
collision. BFBC2 source: the terrain's undergrowth meshes in `Terrains/<T>/<T>.Visual.res` (height = mesh height x
scale, `ViewDistance`); the grass mask shader is not decoded, so an adapter rasterises per patch-shader cell.

Validation at open: every index and range in bounds, coordinates finite, known kinds, destructible pieces' part
and state exist, reserved fields zero; `GCOV` layers finite with density in 0-1, rasters within the cells, cell
layers in range, volumes finite with positive size and known flags.

## 6.3 `.cwnav`: the navigation world

| Chunk | Layout | Contents | Since |
|---|---|---|---|
| `CLAS` | array of `AgentClass` | classes and settings (copied from the scene); required | CW1 |
| `PART` | 6.4.2 | destruction graph (copied from the scene) | CW1 |
| `TILE` | tile set (6.4), records raw | navmesh tiles, read in place | CW1 format, filled by CW2 |
| `TCAC` | tile set (6.4), records `CWLZ1` | tile cache: rasterised spans with part tags (since CW5 only tiles that can change) | CW1 |
| `PTIL` | 6.3.5 | part -> tile-cache records (written with the cache; after `TCAC`) | CW5 (file 1.2) |
| `BRCH` | 6.3.6 | breach candidates (written when there are any; after `PTIL`) | CW5 (file 1.2) |
| `HPA0` | 6.3.4 | abstract graph for HPA* (written when there are navmesh tiles; before `META`) | CW3 |
| `AIRF` | 6.3.7 | air layer: flight fields, landing spots, lanes, drop zones (written when the scene has air classes; after `HPA0`, before `WATR`) | CW8 (file 1.3) |
| `WATR` | 6.3.8 | the water layer's settings per boat class, the water bodies, the water transition links (written when the scene has water or boat classes; after `AIRF`, before `TACT`) | CW7 (file 1.4) |
| `TACT` | 6.3.9 | tactical layer: cover, observer clusters and visibility, perches, lanes, chokes, visibility field (written when the scene has a foot class; after `WATR`, before `META`) | CW11 (file 1.5) |
| `CONC` | 6.3.10 | concealment grid: 1 m cells of ground height, grass height, coverage and grass view distance; foliage volumes (after `TACT`, before `META`; written when the scene has `GCOV` since BOT-17, in every file since 1.6, empty with its reason when the scene has none) | BOT-17, CONC-ALL (file 1.6) |
| `META` | 6.4.3 | provenance, no clocks | CW1 |
| `XLNK` | reserved id | multimodal transitions (CW9 needed none: it builds its transition points per request from `WATR`, `AIRF` and the live meshes, [techniques](../explanation/techniques.md) 3.8.1) | CW9 |

### 6.3.1 Navmesh tile payload (`TILE` record, payload version 1)

A 48-byte header, then seven sections, each at a 16-byte boundary (offsets computed from the counts), payload
padded to 16. Coordinates are **cells** from the tile's corner: x, y in `cell_mm`, z in `cell_h_mm` above
`origin_z` (itself in cell heights above the class origin). World x of vertex x is
`origin_mm.x / 1000 + (tx * tile_cells + x) * cell_mm / 1000`.

Header (48 B): `layer u16, class u16, tx i32, ty i32, origin_z i32, vert_count, poly_count, detail_mesh_count,
detail_vert_count, detail_tri_count, bv_node_count, link_count, reserved` (all u32 after `origin_z`).

| Section | Record |
|---|---|
| vertices | `[u16; 3]` |
| polygons | `Poly` (32 B): `verts [u16; 6], neis [u16; 6], vert_count u8 (3..6), area u8, flags u16, part u16 (0xFFFF static), reserved u16`; `neis`: 0 wall, 1 + polygon, or `0x8000 | side` (portal to the neighbour tile; 0 -x, 1 +y, 2 +x, 3 -y); unused slots 0 |
| detail meshes | `DetailMesh` (12 B): `vert_base u32, tri_base u32, vert_count u16, tri_count u16` (0 or one per polygon) |
| detail vertices | `[u16; 3]` |
| detail triangles | `[u8; 3]` corners (< poly verts: polygon vertex, else detail vertex) + `flags u8` |
| BV tree | `BvNode` (16 B): `min [u16; 3], max [u16; 3], index i32` (>= 0 polygon, < 0 minus the escape offset) |
| off-mesh links | `OffMeshLink` (32 B): `a [i32; 3], b [i32; 3]` (tile cells, may lie outside), `radius u16, kind u8 (1 ladder, 2 jump up, 3 drop, 4 breach, 5 door), flags u8 (1 both ways, 2 inactive), reference u32` |

Validated at open: canonical length and padding, polygon vertex / neighbour indices, detail ranges and corner
indices, BV indices and escapes, link kinds; the header's (layer, tx, ty) equals its directory key and its
(class, layer) is in `CLAS`.

Semantics as baked by CW2's ground pipeline (`causeway_build::pipeline`):
- One tile per (class layer, tx, ty) that has polygons or links; each ground class bakes into its own layer.
- Vertices are cell corners inside the tile, `0..=tile_cells` in x and y; polygons are convex, **counter-clockwise
  seen from above (+z)**, 3-6 vertices. Vertices within two cell heights at the same x, y are shared. A wall edge
  has `neis = 0`; an edge on the tile's boundary (both ends on x = 0, y = tile, x = tile or y = 0) is a portal with
  side 0, 1, 2 or 3; neighbouring tiles' portal edges lie on the same grid line and overlap, but their vertices
  need not coincide (the run time matches them by overlap, like Detour).
- Polygon `area`: 1 ground, 2 walk-only, 3 shallow water (deeper than 0, at most the class's wading / fording
  depth). `flags`: exactly one posture bit, 1 stand, 2 crouch, 4 prone (the highest posture the clearance fits).
  `part`: the destructible part that carries the floor (rubble, a destructible floor), `0xFFFF` static.
- Detail: one sub-mesh per polygon; triangles over the polygon's vertices plus interior samples (detail vertices,
  tile cells, z in cell heights); detail triangle `flags` bit k marks edge `v[k] -> v[k+1]` on the polygon boundary.
- BV tree: bounds in tile cells over polygon and detail vertices; median split on the longest axis.
- Links: authored ladders / jumps / drops / doors (foot classes only) in the tile holding their start `a`,
  `reference` = the scene link id, `radius` = half the authored width. Breach links (`kind 4`, flags both ways +
  inactive, `reference` = part index) in the tile holding the part's centre. Generated jump links (`kind 2`,
  `reference` = `u32::MAX`, `radius` 1; classes with `jump_mm`) over low obstacles, judged each way: flags both ways
  when legal both ways, else 0 (one way, from `a`); in the tile holding `a` (a two-way link over a tile edge: the
  tile on the low side). Rebuilt tiles recompute them.

### 6.3.2 Tile-cache payload (`TCAC` record, payload version 1 and 2, compressed)

Header (32 B): `layer u16, height_div u16, tx i32, ty i32, width u16, height u16, border u16, reserved u16,
origin_z i32, span_count u32, overflow_count u32`. `height_div` (since file 1.4; reserved and 0 before): 0 for a
record in its own class's cell heights; `k >= 2` for a coarse record whose `origin_z` and span heights are in the
rasterising class's cell heights, `k` per cell height of the record's class (1 is invalid). The grid is the tile plus `border` cells on every side
(`border = ceil(radius / cell) + 3` of the rasterising class). Sections: `width * height + 1` u32 column prefix
indices (the spans of column `c` are `spans[col[c]..col[c+1]]`), spans, overflow tags.

`CacheSpan` (8 B): `smin u16, smax u16` (cell heights above `origin_z`), `part u16` (`0xFFFF` static),
`state u8, area u8` (area id in the low 7 bits; `0x80` = inactive). Within a column, spans are ordered by
(smin, smax, state). Spans merge Recast-style only within one source: the same (part, state), static with static,
water markers with water markers (since CW2; CW1 merged every intact span and kept the other parts in the overflow
list, which lost each part's own extent). So a rebuild that switches a part off removes exactly its solid. Later-
state spans (state > 0: rubble, a ruin) carry the inactive flag; a span is active when its part is in its state.
The overflow list is kept in the format and is empty in CW2's bakes. Water surfaces are marker spans with area
`0x7F` (not solid; the pipeline measures water depth from their top).

`SpanPart` (8 B): `span u32, part u16, state u8, reserved u8`, sorted by span.

Area ids: 0 not walkable (too steep, no-nav, ladder geometry), 1 ground, 2 walk-only, `0x7E` water blocker (since
CW7: a `WaterBlocker` piece, solid for boat classes only, never merged with other spans), `0x7F` water surface marker.

**Since CW5 (file 1.2):**

- *Which records exist.* Only tiles that can change: a rasterising class's tile whose grid holds a tagged span,
  and, for a class that downsamples another's rasterisation (the vehicle classes, `k` fine cells per cell), a
  **coarse record** for each of its tiles whose window touches such a fine tile. A coarse record is in the coarse
  class's own grid (its tile plus border, its cell heights): each column holds the spans of the `k * k` fine cells
  under it, every state, quantised outwards to coarse heights and not merged, exact duplicates dropped; `origin_z`
  is the lowest bottom. The rebuild merges the active ones as the bake downsamples the fine tiles (same result).
  Static tiles have no record. **Since file 1.4 (round CW7)** a coarse record keeps the fine heights: `origin_z`
  and the spans are in the rasterising class's cell heights (header `height_div` = the ratio), exact fine duplicates
  dropped; the rebuild quantises them outward exactly as the bake's downsampling, and the climb test and the water
  layer read the fine heights ([techniques](../explanation/techniques.md) 3.6.2). A boat class's tiles touching a destructible span get
  coarse records the same way (a destroyed pier or bridge changes its water layer).
- *Payload version 2* (entry version 2; version 1 is still read): the 32-byte header (counts filled in), five u32
  stream lengths, the overflow `SpanPart`s, then five LEB128 streams: (1) counts: spans per column minus the left
  column's (else the one above, else 0), zigzag; (2) bottoms: `smin` minus a prediction, zigzag; (3) heights:
  `smax - smin` minus the prediction's, zigzag; (4) tags: `2 * (part - predicted part) + flagged` (static part =
  -1), zigzag; (5) flags, for flagged spans only: state and area, each XOR the prediction's. The prediction of span
  `j` comes from span `j` of the left, above and above-left columns: planar (left + above - above-left) for bottom
  and top when all three have one, else the left or above span; otherwise bottom = the previous span's top (0 for
  the first), height 0, static, state 0, area 0; part, state and area come from the left (else above) span.
  Integer arithmetic only; the decoder refuses streams not consumed exactly, non-canonical LEB128 and values that
  do not fit. The whole payload is then `CWLZ1`-compressed as before.

### 6.3.3 Source hash

`FNV-1a-128("causeway-bake\0" || len64 || baker version || len64 || scene file bytes)` with
`BAKER_VERSION = "causeway-build <crate version> navmesh-5 hpa-1 cache-3 water-1 tact-1"` (CW1: `raster-1`; CW2: `navmesh-1`;
CW3: `hpa-1`; CW5: `cache-2`; CW7: `navmesh-2` (fine-height climb test, boat layers), `cache-3` (fine coarse records,
water blockers), `water-1` (`WATR`); BOT-PERF-2: `navmesh-3` (a region of one span gets its own contour, keeping its
posture, part and area, so a one-cell crouch doorway no longer cuts a room off; jump links when a class sets
`jump_mm`), `navmesh-4` (prone areas only for classes with `CLASS_PRONE`; foot erosion keeps a cell whose centre is
the radius from the nearest blocked cell; jump landings past the tile edge only on kept floors), `navmesh-5`
(no jump landing in the window's outermost ring; border landings only on floor the far tile keeps, review BP3)). The scene bytes hold the classes and bake settings,
so the hash covers scene + settings + baker. The algorithm tag is bumped whenever the baker's output bytes change.
A scene with air classes (CW8) adds the air tag after the baker version (`... || len64 || "air-1" || len64 || scene
bytes`); ground-only scenes hash as before, so their goldens did not change. A scene with ground cover (BOT-17)
then chains the concealment tag: `FNV-1a-128("causeway-conc\0" || previous hash || len64 || "conc-1")`; since file
1.6 (round CONC-ALL) every bake chains it, so a 1.6 bake of a scene without ground cover never shares its hash
with an older bake of it.

### 6.3.4 Abstract graph (`HPA0`, chunk version 1.0, since file 1.1)

Built by the baker from the finished navmesh tiles with the run time's own code (`causeway_runtime::hpa`), so the
run time can recompute any tile's part of it after a swap or a link change and get the same records.

Payload: a 16-byte header (`class_count`, `entrance_count`, `edge_count`, reserved; u32 each), then three sections
at 16-byte boundaries, padded to 16:

| Section | Record |
|---|---|
| classes | `HpaClass` (32 B): `class u16, layer u16, entrance_first u32, entrance_count u32, edge_first u32, edge_count u32, reserved [u32; 3]`, sorted by class id; ranges contiguous, every record owned by one class |
| entrances | `Entrance` (64 B): `kind u8 (0 portal run on the border to tile (tx + 1, ty), 1 to (tx, ty + 1), 2 link), flags u8 (1 cross A -> B, 2 cross B -> A), ord u16, tx_a i32, ty_a i32, poly_a u32, tx_b i32, ty_b i32, poly_b u32, pos_a [i32; 3], pos_b [i32; 3]` (world millimetres), `cost_ab u32, cost_ba u32, owner_dx i8, owner_dy i8, reserved u16` |
| edges | `HpaEdge` (12 B): `from u32, to u32, cost u32`, sorted by (from, to) within a class |

Semantics: an entrance has two vertices, `2 e` (side A: polygon `poly_a` of tile (tx_a, ty_a)) and `2 e + 1`
(side B), numbered within the class. Portal entrances: side A is the lower tile, `ord` the run's index along the
border, both points equal, crossing costs 0, owner offset 0. Link entrances: an off-mesh link whose snapped ends
lie in different tiles; side A holds its start; the link is link `ord` of tile (tx_a + owner_dx, ty_a + owner_dy)
(within one tile of side A); costs are the class's default link cost (`cost_ba` 0 and no `CROSS_BA` flag for
one-way links); the run time crosses it only while the link is usable (breach links once breached). Edges join two
vertices of one tile with the cost of the best path between them inside the tile. Costs are millimetres weighted
by the class's default costs (`causeway_runtime::AreaCosts::for_class`). Entrances are sorted by (ty_a, tx_a, kind,
owner_dy, owner_dx, ord).

Validated at open: canonical layout, contiguous class ranges, edge vertices in range and sorted, known kinds and
flags, reserved fields zero, owner offsets only on links; at load the run time checks every entrance against the
tiles (tile present, polygon index in range) and that every edge joins two vertices of one tile.

### 6.3.5 Part -> cache records (`PTIL`, since file 1.2)

Which `TCAC` records hold each part's spans, so a part's state change finds every tile to rebuild (a wall's spans
carry no polygon). Payload: a 16-byte header (`part_count`, `entry_count`, `cache_count`, reserved; u32 each), then
two sections at 16-byte boundaries: `part_count + 1` u32 prefix indices (part `p`'s records are
`entries[first[p]..first[p + 1]]`) and `entry_count` u32 `TCAC` directory indices, strictly ascending per part.
Validated against the file's `PART` count and `TCAC` record count. A file with a cache but no `PTIL` has the index
computed at load by decoding the cache.

### 6.3.6 Breach candidates (`BRCH`, since file 1.2)

Payload: a 16-byte header (`count`, three reserved u32), then `count` `BreachRecord`s (32 B) at a 16-byte
boundary: `part u32, axis u8 (0 x, 1 y: the thin axis the link crosses), reserved [u8; 3], center [f32; 2],
half_thick f32, long f32, zmin f32, reserved u32`, strictly ascending by part. One per destructible non-ruin part
with the footprint of its intact pieces; the bake and the run-time rebuild place a tile's breach links from these
and the tile's compact heightfields (current states against all breaches open), so they agree.

### 6.3.7 Air layer (`AIRF`, chunk version 1.0, since file 1.3, round CW8)

Payload: a 16-byte header (`class_count`, `spot_count`, `lane_count`, `drop_count`; u32 each), four sections at
16-byte boundaries, then a tile set (6.4.0) of field tiles keyed by (class layer, tx, ty), records raw, payload
version 1:

| Section | Record |
|---|---|
| classes | `AirClassRec` (64 B): `class u16, layer u16, domain u8 (3 rotary, 4 fixed wing), flags u8, tile_cells u16, cell_mm u32, quantum_mm u32, origin_mm [i32; 3], tx0 i32, ty0 i32, tiles_x u32, tiles_y u32, clear_r_mm u32, clear_v_mm u32, empty_floor u16, reserved u16, ceiling_mm i32, reserved u32`, sorted by class |
| spots | `AirSpot` (32 B): `kind u8 (0 helipad, 1 open ground, 2 deck, 3 airstrip), flags u8, class u16, id u32, pos [i32; 3]` (world mm, the touchdown point), `radius_mm u32, yaw_cdeg i32, reserved u32` |
| lanes | `AirLane` (48 B): `kind u8 (0 take-off, 1 landing, 2 air entry), flags u8 (1 clear, 2 carried, 4 turned), team u8, reserved u8, class u16, reserved u16, site u32 (u32::MAX for air entries), start, end, outer [i32; 3]` (world mm; outer = climb-out point, approach point, or the start again) |
| drops | `AirDrop` (32 B): `kind u8 (0 objective, 1 spawn), team u8, class u16, id u32 (seed), ground [i32; 3], radius_mm u32, exit_agl_mm u32, reserved u32` |

A field tile: `AirTileHeader` (16 B: `class u16, reserved u16, tx i32, ty i32, cells u16, reserved u16`), then
`top` (u16 per cell), `floor` (u16 per cell) and `flags` (u8 per cell: 1 water, 2 terrain), each section at a
16-byte boundary, cells row by row (x fastest). Heights are `quantum_mm` steps above `origin_mm[2]`; `top` 0 means
no solid. A tile that is not stored has top 0 and floor `empty_floor` in every cell.

Validated at open: canonical layout and exact length, classes sorted and each one an air class of `CLAS` with the
same layer and domain, spots / lanes / drops naming a listed class with known kinds and flags and zero reserved
fields, tiles inside their class's tile range with the class's size and class id. Link kind 6 (`parachute`) exists
for run-time waypoints from the air layer; it is refused inside navmesh tiles. `AIRF` arrived in file 1.3; since
round CW7 every file is written as 1.4 (6.3.8).

### 6.3.8 Water layer (`WATR`, chunk version 1.0, since file 1.4, round CW7)

The water layer itself is navmesh: each boat class (domain 2) bakes `TILE` records in its own layer, polygons at
the water surface (area 1 open water, 3 shallow: less than twice the draft deep), so corridors, `HPA0`, the vehicle
planner and run-time rebuilds treat it like any class ([techniques](../explanation/techniques.md) 3.6.2). `WATR` holds what the tiles do
not. Payload: a 16-byte header (`class_count`, `body_count`, `link_count`, reserved; u32 each), then three sections
at 16-byte boundaries, padded to 16:

| Section | Record |
|---|---|
| classes | `WaterClass` (32 B): `class u16, layer u16, draft_mm u32, above_mm u32` (waterline band above the surface), `shallow_mm u32, radius_mm u32` (shore buffer), `link_first u32, link_count u32, polys u32` (water polygons at bake time); sorted by class id, link ranges contiguous in class order and covering every link |
| bodies | `WaterLevel` (32 B): `body u32` (scene water body id), `kind u8` (0 sea, 1 river, 2 pond), `reserved u8, reserved u16, surface_mm i32` (highest surface vertex), `min_mm [i32; 2], max_mm [i32; 2]` (plan bounds), `reserved u32`; scene order |
| links | `WaterLink` (48 B), below; grouped by boat class |

**`WaterLink`** (48 B), a transition between a boat class's water layer and a foot class's navmesh, for the
multimodal planner (CW9): `kind u8` (1 beach landing point, 2 dock / pier boarding point, 3 boat spawner seat),
`flags u8` (1 board: foot -> boat, 2 alight: boat -> foot, 4 the land point is on the foot class's largest island at
bake time, 8 the water point is off the water layer: a spawner pose in the shore buffer), `seat u8` (kind 3; else
`0xFF`), `reserved u8, boat_class u16, foot_class u16, site u32` (scene site id of the dock / spawner, else
`0xFFFFFFFF`), `body u32` (index into the bodies section), `water [i32; 3]` mm (where the boat stops), `yaw_mrad
i32` (the boat's heading there, counter-clockwise from +x: bow to the shore, along the dock edge, the spawner's
forward = site yaw + pi / 2), `land [i32; 3]` mm (the foot class's point, on its navmesh), `radius_mm u32` (beach: the
bow's reach from the water point; dock: the plan gap between water and land points; seat: the seat's entry radius).
Order within a class: beaches (by distance bow -> land, then shore order, thinned to one per 25 m), docks (per site,
one per 10 m), seats (per spawner, per seat). Validated at open: layout, class ids in `CLAS`, link ranges, kinds,
flags, bodies, reserved fields. The links are baked against the intact world; a host re-snaps them onto the
current meshes after destruction (CW9).

### 6.3.9 Tactical layer (`TACT`, chunk version 1.0, since file 1.5, round CW11)

Baked from the finished world by `causeway_build::tactical` ([techniques](../explanation/techniques.md) 3.10.2); read in place by
`causeway_runtime::tact::Tactical`. Positions are world millimetres; directions are unit plan vectors times 30000
(i16).

Payload: a 128-byte header (16 u32 counts: tiles, covers, points, clusters, visibility bytes, part-blocked bytes,
perches, sight bytes, lanes, lane points, lane refs, chokes, field bytes, three reserved zero; then `TactParams`,
64 B), then thirteen sections at 16-byte boundaries in that order, padded to 16:

| Section | Record / encoding |
|---|---|
| params | `TactParams` (64 B): `class u16, layer u16` (the tactical class), `cell_mm u32` (field column, 3 class cells), `cell_h_mm u32, sub u8 (3), block u8 (32), reserved u16, origin_mm [i32; 3], range_mm u32 (300 m), sample_mm u32` (observer grid spacing), `eye_mm [u16; 3]` (1600, 1000, 400), `cluster_div u8 (2), ring u8` (the sweep's ring radius), `exposure_max [u16; 3], reserved` |
| tiles | `TactTile` (32 B): `tx, ty i32`, then (first, count) u32 pairs into covers, points and clusters; sorted by (ty, tx), ranges contiguous in tile order |
| covers | `CoverPoint` (32 B): `pos [i32; 3], dir [i16; 2]` (towards the cover), `height_cm u16, kind u8` (1 half, 2 full), `state u8, part u16` (the solid making the cover's top; `0xFFFF` static), `flags u16, cluster u32, exposure u16, reserved u16` |
| points | `ObsPoint` (24 B): `pos [i32; 3], cluster u32, exposure [u16; 3]` (clusters seeing a body at 1.6 / 1.0 / 0.4 m), `kind u8` (1 grid, 2 centroid), `posture u8` (the polygon's posture flags) |
| clusters | `Cluster` (48 B): `pos [i32; 3]` (representative), `tile u32, point_first u32, point_count u16, floor u8, flags u8` (1 objective, 2 road, 4 lane), `vis_off, vis_len, dyn_off, dyn_len u32, exposure [u16; 3], reserved u16` |
| visibility | per cluster, entries in ascending target order: LEB128 `(target - previous - 1) << 3 \| mask` (previous starts at -1; mask bit k: both see each other at posture k's eye height); symmetric |
| part-blocked | the same, each entry followed by LEB128 `part + 1`: pairs blocked at those postures only by that part's intact solid |
| perches | `Perch` (64 B): `pos, point u32, cluster u32, part u16, flags u8` (1 upper floor), `roles u8` (bit per role: sniper, MG, AT), `hadv_dm u16, cover u8, escape u8` (octants), `exposure u16, reserved, base [u16; 3]` (0-1000 per role), `reserved, sight_off u32, sight_len u32, area [u16; 3]` (clusters seen in each role's band), reserved |
| sights | per perch, sorted by (role, kind, index): LEB128 `index << 3 \| kind << 2 \| role` (kind 0 objective number, 1 lane index), then LEB128 per mille of its clusters seen in the role's band (zeros not stored) |
| lanes | `Lane` (48 B): `class u16, team u8, rank u8, spawn u32, objective u32` (seed ids), `point_first u32, point_count u32, ref_first u32, part_count u16, choke_count u16, cost_m u32, length_dm u32, overlap_pm u16, stretch_pm u16, reserved [u32; 2]` |
| lane points | `LanePoint` (16 B): `pos [i32; 3], flags u32` (bit 0: an off-mesh link starts here) |
| lane refs | u32: per lane `part_count` part indices then `choke_count` choke indices |
| chokes | `Choke` (48 B): `pos, dir [i16; 2], width_mm u32, kind u8` (0 portal, 1 door, 2 ladder, 3 breach), `flags u8, part u16, reference u32, cluster u32, lanes u16, capacity u8, reserved u8, half [i32; 2]` (half the portal segment), `reserved u32` |
| field | a tile set (6.4.0) of visibility-field blocks, key (layer 0, bx, by), payload version 1, `CWLZ1`: 32 x 32 columns of 0.6 m, each a list of solid intervals of the tactical class's spans regrouped over 3 x 3 sub-cells (`lo, hi` in cell heights above the origin, sub-cell mask, part, state; every state's spans, the run time picks the active ones). Block payload: 16-byte header (`bx i32, by i32, n u16`, zeros), then per column LEB128 count and per interval zigzag `lo - previous lo`, `hi - lo`, mask, `part + 1`, and the state byte for parts |

Validated at open: canonical layout, tiles sorted, every range and stream offset in bounds, record references
(clusters, points, tiles, lanes, chokes) in range, kinds known, reserved fields zero, field blocks of version 1 under
layer 0. The streams are decoded lazily (`tact::vis_entries`, `dyn_entries`, `sight_entries`).

### 6.3.10 Concealment layer (`CONC`, chunk version 1.0, round BOT-17; in every file since 1.6, round CONC-ALL)

Baked from the scene's `GCOV` by `causeway_build::conc`; read by `causeway_format::conc::ConcView` and handed to
nemesis by `causeway_nemesis::concealment::concealment_grid` (in the bake's frame or mirrored in y). Per 1 m cell
(centre sampled) every raster with grass offers its layer (height, density x weight / 255, view distance); the cell
keeps the most cover (height x density), the earlier raster on ties. Ground height is the first heightfield (scene
order) under the centre, bilinear; cells with no heightfield (or a hole) are dropped (grass grows on terrain).

Payload: a 16-byte header (`grid_count` = 1, `tile_count`, `volume_count`, `blob_bytes`), then four sections:
`ConcGrid` (32 B: `origin [f32; 2], cell f32, tile_cells u32` (32), `cells u32` (with ground cover), `reserved
[u32; 3]`), `ConcTile` (16 B: `tx i32, ty i32, offset u32, len u32`, sorted by (ty, tx)), `FoliageRec` (as in
`GCOV`), and the blob. A tile is 32 x 32 cells of 8 bytes, row-major: `ground_z f32, height_cm u8, density u8`
(/255), `view_distance_m u8, flags u8` (bit 0: has ground cover), compressed with `CWLZ1`. The meta key
`conc_report` holds the counts (`conc_cells, conc_tiles, conc_volumes, conc_opaque, conc_no_ground, conc_bytes`).

**Every bake writes it** (since file 1.6, round CONC-ALL). A scene with no ground cover gets an empty layer: the
canonical empty grid (origin 0, 1 m cells, `cells` 0, no tiles) and the meta key `conc_none`, why: the engine
adapter's reason when the scene's `META` `ground_cover` starts `none:` (`scene: <reason>`), else what the bake saw
(no `GCOV` rasters, grass off every heightfield, or rasters with no grass cell). So a missing `CONC` always means a
stale bake, never "no grass": a 1.6 file without it is refused (`MissingChunk`); an older one opens
(`NavView::stale_reason`) but `causeway_runtime::World::load` refuses it with `FormatError::Stale`. Re-bake it.

## 6.4 Shared layouts

### 6.4.0 Tile sets (`TILE`, `TCAC`)

Header (16 B): `record_count u32, entry_size u16 (32), reserved (10 B, 0)`. Directory: `TileEntry` (32 B):
`layer u16, codec u8 (0 raw, 1 CWLZ1), payload_version u8, tx i32, ty i32, revision u32, offset u32 (from the
payload start), stored_len u32, raw_len u32, crc u32 (CRC-32 of the stored bytes)`, strictly sorted by
(layer, ty, tx) (binary search). Records follow in directory order, each at a 16-byte boundary, zero-padded.
Raw records have `raw_len == stored_len`; `raw_len` is at most 64 MiB.

`revision` is 0 from a full bake and bumped by each single-tile rebuild; `causeway_runtime::World::swap_tile`
accepts a record only if its CRC, payload version, layout and key check out and its revision is newer. Plans keep
`VersionStamp`s (tile, revision) and stay valid while none of their tiles changed.

### 6.4.1 `AgentClass` (80 B)

`name [u8; 16]` (zero-padded UTF-8), `id u16, domain u8 (0 foot, 1 ground vehicle, 2 boat, 3 rotary wing,
4 fixed wing), flags u8 (1 = the class can lie prone: the bake keeps floors with only prone clearance as prone
areas; without it such floors are not walkable, as for the Bad Company soldier; round BOT-PERF-2, the byte was
reserved and zero before; 0 now means no prone areas, where before `navmesh-4` every crouching foot class got
them implicitly: a scene relying on that loses its prone areas on a re-bake, without a warning, unless it sets the
flag), radius_mm, height_mm, crouch_height_mm, step_mm, slope_cdeg, water_mm (wade / ford depth
or draft), turn_radius_mm, speed_mmps, cell_mm, cell_h_mm` (u32 each), `tile_cells u16, layer u16,
origin_mm [i32; 3], jump_mm u32` (foot classes: the jump's lift, 0 = none; round BOT-PERF-2, the field was reserved
and zero before). Integers (millimetres, centidegrees) so settings hash and bake exactly. Ids are unique; cell sizes
and tile size non-zero.

### 6.4.2 `PART`: the destruction graph

Sectioned: counts (objects, parts, states, 0), then `DestObject` (16 B: `object_ref u32, part_first u32,
part_count u32, ruin_part u16` (relative to `part_first`, `0xFFFF` none), `collapse_pct u8, reserved u8`),
`DestPart` (16 B: `object u32, state_first u32, state_count u16` (>= 1; state 0 intact), `part_number u16,
flags u32`), `DestState` (16 B: `part u32, health_permille u16, state u8, reserved u8, reserved [u32; 2]`).
Ranges must point back (`parts[object.part_first..].object == object`, and so on).

### 6.4.3 `META`

UTF-8 lines `key=value\n` in the writer's fixed order (keys contain no `=`, nothing contains a newline). The baker
writes `baker`, `scene_hash`, `scene_source_hash`, `raster_class`, `scene`, `report` (counts). No timestamps or
timings: they would break byte reproducibility (timings go to logs and benchmark files instead).

## 6.5 `CWLZ1`: the tile-cache codec

A block is a run of sequences: token byte (high nibble literal count, low nibble match length - 4; 15 = extended
by bytes adding up to a byte below 255), the literals, then (unless the block ends) a u16 offset (1..65535) and the
match-length extension. The last sequence is literals only and ends exactly at the end of the block. Matches may
overlap their output. The raw length lives in the tile entry; the decoder refuses any block that would overrun or
underrun it, read past its input or point before its output. The encoder is greedy with a fixed 8192-entry hash
table: deterministic on every platform.

## 6.6 Tools and tests

- `cwtool corpus <dir>`, `cwtool bake <in> <out> [--threads N]`, `cwtool json <file> [--full]`,
  `cwtool obj <file> [--spans]`, `cwtool check <file>`, `cwtool bench`, `cwtool qbench [<file.cwnav>] [--grid M]
  [--pairs N] [--threads N] [--class ID] [--seed S]` (query timings; a synthetic grid of M metres when no file),
  `cwtool dynbench <in.cwscene> [--nav F] [--threads N] [--no-verify] [--churn N]` (CW5: wall / house collapse /
  bridge part scenarios, per-tile build and swap times, heap, churn + compaction, and unless `--no-verify` a
  fresh bake of each state compared tile by tile).
- `tests/dynamic.rs` (CW5): run-time rebuilds against `bake_states` on the corpus (wall states, collapse, bridge,
  repair, blockers, budgets, compaction, `PTIL` / `BRCH` against the scene).
- `goldens/queries.txt` (CW3): per corpus scene a hash of fixed paths, nearest points and raycasts for the three
  ground classes; recorded on x86_64 and checked on i686 (`tests/queries.rs`).
- `corpus/*.cwscene`: the synthetic corpus (stairs, two-storey house, bridge over a river, destructible wall with a
  ruin, ladder tower, shore with pier, dock and boat spawner), byte-checked against the generator
  (`CAUSEWAY_REGEN_CORPUS=1` rewrites them).
- `goldens/corpus.txt`: per scene the scene hash, `.cwnav` hash, size and bake report; a change fails until
  re-recorded with `CAUSEWAY_BLESS_REASON="<why>"`, which appends the reason to the file's change log.
- Tests: write -> read -> write byte identity (container, typed `.cwnav` / `.cwscene`, tile sets), two bakes
  identical (and the parallel bake under `--features parallel`), every truncation and every single-bit flip
  refused, malformed contents with valid checksums refused, unknown chunks skipped and kept, major / minor version
  rules, 16-byte alignment of chunks, records and tile sections, the codec (property test with a fixed seed,
  corrupt and truncated blocks never panic), corpus loading, hot-swap with revisions.
- `goldens/air.txt` (CW8): per air scene the `AIRF` hash and counts and a hash of fixed helicopter and aeroplane
  plans; recorded on x86_64, checked on i686 (`tests/air.rs`). `cwabench [<file.cwscene>] [--overhangs]
  [--add-plane] [--pairs N] [--seed S] [--threads N] [--weight W] [--plan-cell M] [--threat-cost C]`: air bake and
  plan timings, the overhang measurement over the whole scene with `--overhangs`.
- `scripts/ci.ps1`: fmt, clippy `-D warnings`, the tests on x86_64, the parallel feature, and the run-time crates'
  tests on `i686-pc-windows-msvc`.
