# 4. BFBC2 feasibility: measurements on three levels

Round CW0, 2026-12-03. Three stock levels, read only from Project OPFOR's prepared NavKit work folders (the
suite's extraction: objects, static-group members, Havok collision, terrain, water, ladders): **MP_005** (Atacama
Desert, Conquest), **MP_002** (Valparaiso, Rush, coast), **MP_006** (Arica Harbor, Conquest, harbour). The game was
not launched; nothing was written to any game or work folder.

**Method.** A throwaway Rust prototype (`_rounds/cw0/proto`, not committed to any repo) links the suite's readers
(`bc2_navbuild::sampler::level::level_geometry` for the AI-visible collision bodies 'h' and 'c' in their intact
state, `inputs::level_terrain`, `bc2_formats::water::parse_mesh`) and reads the blueprints' `PartComponentData` /
`HealthStates`. It then runs the first half of a Recast-style pipeline written for this round: per 128 x 128-cell
tile, triangle rasterisation into span columns (row / column polygon clipping), terrain columns from the height
field, the low-clearance filter, the compact heightfield with 4-way step-limited neighbour links, and the two-pass
chamfer erosion by the agent radius. Release build, 4 rayon threads (the round rules' 4-job cap), this PC. Raw
output: `_rounds/cw0/m_<level>.json`.

The **core box** is the soldier spawns and objective points plus 250 m, clipped to NavKit's level box: the ground
bots use. (NavKit's own box is the extent of all objects + 50 m, 4.7 x 4.0 km on MP_005, mostly empty desert or sea.)

## 4.1 Geometry

| | MP_005 | MP_002 | MP_006 |
|---|---|---|---|
| placed objects / static-group members | 2,540 / 2,292 | 1,285 / 4,890 | 2,548 / 2,730 |
| collision triangles, all bodies, all states | 1,857,033 | 4,329,112 | 2,492,932 |
| AI-visible bodies (h, c), intact state | 286,788 | 441,410 | 349,482 |
| triangles in later (damaged / destroyed) states | 85,021 | 57,674 | 123,146 |
| core box (m) | 1,309 x 1,505 | 966 x 1,485 | 2,084 x 1,550 |
| terrain | 2048^2 at 1 m | 1024^2 at 1 m | 2048^2 at 1 m |
| geometry load (suite readers, 4 threads; warm file cache, MP_005 cold 4.9 s) | 1.0 s | 1.5 s | 2.3 s |

The AI sees about 15 % of the collision (the rest is other bodies: 'e' detail, vegetation leaves, and so on), so the
voxeliser's triangle input is 0.3-0.45 million per level, well within a single-pass budget.

## 4.2 Destruction

| | MP_005 | MP_002 | MP_006 |
|---|---|---|---|
| destructible blueprints placed | 98 | 136 | 128 |
| destructible instances | 3,311 | 4,003 | 3,412 |
| destructible parts (instance-weighted) | 9,638 | 11,604 | 13,145 |
| instances with a `ruin` part (collapse) | 75 | 129 | 226 |
| health states per part: 1 / 2 / 3 / 4 | 1,494 / 8,137 / 0 / 7 | 2,978 / 8,537 / 75 / 14 | 1,655 / 11,248 / 226 / 16 |
| most placed destructibles | barbed-wire fences, barrier boxes, cacti, sandbags, wooden walls | jungle bushes and trees, barrier boxes, banana plants | acacias, barbed wire, standing walls, barrier blocks, car wrecks, concrete cover (28 parts) |
| 0.2 m tiles holding a destructible instance | 261 of 3,068 (8.5 %) | 339 of 2,204 (15.4 %) | 390 of 5,002 (7.8 %) |

What this decides (doc 03, 3.4): parts are overwhelmingly two-state (intact, then gone; 84-86 % of parts), objects
have 1-28+ parts, so the number of reachable per-tile states is combinatorial; part-tagged spans with exact local
rebuilds is the only design that is both exact and small. Only 8-15 % of tiles ever need a tile cache entry, which
keeps the cache to single-digit megabytes (16k spans per tile, about 4 bytes each compressed 4x: ~16 KB per tile,
~6 MB per level).

## 4.3 Ladders, doors, water, vehicles

- **Ladders:** 36 / 6 / 71 (`ladders.json`, `LadderEntityData` blueprints): `Ladder` off-mesh links.
- **Doors:** 55 / 60 / 81 door-named objects, 12 / 4 / 21 gate-named. They are **not openable**: e.g. `door_t05`
  (18 on MP_006) is a `StaticModelEntityData` with one `PartComponentData` and two health states - a door opens only
  by being destroyed. So in BFBC2 doors are breach links, not door links (doc 03, 3.5).
- **Fences:** 705 / 226 / 550 fence-named objects - the heavy-vehicle class flattens most of them (BF1943 groundnav's
  rule); the infantry layer treats them as breachable or vaultable.
- **Water:** one `WaterMesh` per level, a sea plane under the whole terrain (12.2 / 17.7 / 13.4 km^2 at 58.0 / 64.2
  / 60.6 m), plus one small second surface on two levels (18-19 thousand m^2 at 0.1-0.3 m above the sea). The boat
  layer is therefore one 2-D water body per level, its navigable part decided by depth (terrain under it) and the
  waterline-band collision (harbour piers, wrecks).
- **Vehicles:** the vehicle spawners are level entities, not placed blueprints in `objects.json` (the count there is
  0); CW4 reads them from the level XML with their seats and entry / exit points.

## 4.4 Voxel pipeline timings (rasterise + filter + compact + links + erosion)

| level, run | tiles | columns | stacked columns (>= 2 spans) | walkable after erosion | wall s | CPU s | per tile p50 / p95 / max ms |
|---|---|---|---|---|---|---|---|
| MP_005 infantry 0.2 m | 3,068 | 50.3 M | 0.92 M (1.8 %) | 46.9 M | 1.05 | 4.12 | 1.0 / 2.5 / 17.3 |
| MP_005 infantry 0.3 m | 1,400 | 22.9 M | 0.40 M | 21.4 M | 0.52 | 2.01 | 1.1 / 3.2 / 13.4 |
| MP_005 vehicle 0.6 m | 360 | 5.9 M | 0.09 M | 4.6 M | 0.15 | 0.58 | 1.0 / 4.8 / 18.7 |
| MP_002 infantry 0.2 m | 2,204 | 36.1 M | 1.94 M (5.4 %) | 23.4 M | 0.78 | 3.02 | 0.9 / 4.2 / 16.0 |
| MP_002 infantry 0.3 m | 1,014 | 16.6 M | 0.87 M | 10.6 M | 0.41 | 1.62 | 1.0 / 5.5 / 13.6 |
| MP_002 vehicle 0.6 m | 260 | 4.3 M | 0.22 M | 1.7 M | 0.15 | 0.58 | 1.1 / 9.4 / 17.4 |
| MP_006 infantry 0.2 m | 5,002 | 82.0 M | 2.08 M (2.5 %) | 66.0 M | 2.27 | 9.01 | 1.4 / 3.8 / 29.3 |
| MP_006 infantry 0.3 m | 2,255 | 36.9 M | 0.92 M | 29.3 M | 1.25 | 4.94 | 2.0 / 4.8 / 22.2 |
| MP_006 vehicle 0.6 m | 588 | 9.6 M | 0.21 M | 5.5 M | 0.39 | 1.51 | 2.1 / 6.6 / 22.0 |

(The rasterisation alone is about half of the CPU time: 2.4 / 2.0 / 5.3 s at 0.2 m.)

### Estimated full bake

The prototype runs Recast's first stages; the rest (distance field, watershed or layer regions, contours, polygons,
detail mesh, BV tree, HPA* portals) costs, in Recast's own profiles on mixed terrain / building levels, roughly 1.5-3x
what was measured. Estimate for a whole level, all classes, 4 threads:

| | MP_005 | MP_002 | MP_006 |
|---|---|---|---|
| geometry + terrain load (cold) | 5 s | ~5-8 s | ~5-8 s |
| infantry 0.2 m, all stages | 3-4 s | 2-3 s | 6-9 s |
| two vehicle classes 0.6 m | < 1 s | < 1 s | 1-2 s |
| water, air floor (coarse grids) | < 1 s | < 1 s | < 1 s |
| tile cache, tactical layer (visibility rays dominate) | 5-20 s | 5-20 s | 10-30 s |
| **total** | **~15-30 s** | **~15-30 s** | **~25-50 s** |
| for comparison: NavKit today (offline sampler + build, one class; navmp1 table) | 48 s, 3.9 GB peak | 28 s, 2.0 GB | 43 s, 3.1 GB |

So causeway at 0.2 m for every infantry tile, three classes, water, air, destruction cache and the tactical layer is
expected to cost about what NavKit costs today for infantry alone, with memory bounded by the tiles in flight (one
tile's spans is about 0.2-0.6 MB). **Decision: infantry at 0.2 m everywhere** (doc 03's 0.25 m with 0.2 m detailed
tiles is not needed; 0.2 m with a 0.4 m radius erodes 2 cells, so a 1.0 m opening keeps 1 cell). All 73 levels
NavKit builds would bake in roughly 30-50 minutes on this PC.

### Run-time rebuild cost

A tile rebuild after a part changes state skips the rasterisation (the tile cache holds the spans), so it costs the
later stages only: from the per-tile figures, about 1-2 ms typical, 5-10 ms at the 95th percentile, 30-60 ms for
the densest tiles (harbour cranes, multi-storey blocks). An explosion touches 1-2 tiles; the host gives the rebuild
queue a budget (e.g. 2 ms per 30 Hz tick on a worker thread), so a wall's new opening is routable 1-15 ticks after
it falls.

## 4.5 What this says about air navigation

Columns holding more than one span (anything with open space under a solid: floors over ground, bridges, overhangs,
vegetation canopies) are 1.8 % / 5.4 % / 2.5 % of the core box at 0.2 m. The free space above BFBC2 levels is almost
entirely "above the highest solid of the column", which a 2.5-D floor field represents exactly; a sparse voxel octree
would mostly store empty sky. Hence doc 03, 3.7: floor field first, SVO only on measured need.

## 4.6 Not measured here (left to the rounds)

- The later Recast stages themselves (CW2 measures them and corrects the estimate).
- Peak memory of a full bake (the prototype's per-tile memory is small; the triangle list is ~15 MB as f32).
- Vehicle spawner, seat and exit-point counts (CW4, from the level XML).
- Whether craters deform collision (CW-RE1).
- Recast-style polygon counts: expect roughly one polygon per 20-60 m^2 of walkable ground on open terrain, far more in
  towns; at the eroded walkable areas above (0.94-2.6 km^2) that is 10^5 order per level, which is why the run-time
  must be tiled with per-tile BV trees (doc 01, 1.8).
