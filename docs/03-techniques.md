# 3. Technique specification

Round CW0, 2026-12-03. The coordinator's proposed design is checked here component by component; each section
says **kept**, **refined** or **overturned**, and why. Parameters marked [O] come from the game's data, [M] from
CW0's measurements (doc 04), [E] are estimates to be measured in later rounds.

## 3.0 What we take from where

| Source | Licence | What we take |
|---|---|---|
| Recast / Detour / DetourTileCache (Mononen) | zlib | The ideas: span heightfield, walkable filters, compact heightfield, distance field, watershed / monotone / layer regions, contour tracing and simplification, polygon mesh with tiles, detail mesh, BV tree per tile, tile cache layers. **We write our own code**, not a port: the per-span part tags (3.4), integer-only deterministic outputs, Z-up, `forbid(unsafe)`, i686 fit and the chunked format all cut across Recast's data layout, and a line-by-line port would be as much work with none of those. zlib permits reuse; we credit Recast in NOTICE for the ideas. |
| HPA* (Botea, Mueller, Schaeffer 2004) | paper | The abstract graph over tile borders for long routes and cheap replanning. |
| Hybrid A* (Dolgov, Thrun et al. 2008/2010), Reeds-Shepp (1990), Dubins (1957), Dubins airplane (Chitsaz, LaValle 2007) | papers | Heading-aware vehicle search, analytic expansions, 3-D curves for fixed wing. |
| The user's BF1943 NavKit (`bf1943-tool-suite`: `rsnvhybrid.py` / rsnav's `rsn_hybrid_plan`, `groundnav1943`, `seanav1943`, `airnav1943`, transfers / OFFM) | the user's own code | Direct reuse of designs and parameters: lattice hybrid A* with 16 headings and integer costs, per-class tables (car 4.5 m radius / boat 8 m / tracked pivot), corridor-constrained search, landing zones, launch lanes, take-off / landing lanes, parachute drops, BOARD / ALIGHT transfers. Ported to Rust in causeway. |
| SVO navigation (Brewer, "3D Flight Navigation Using Sparse Voxel Octrees", GDC 2015 / Game AI Pro 3) | talk / book | Considered for air; deferred (3.7). |
| ORCA / RVO2 (van den Berg, Guy, Lin, Manocha 2011) | paper (RVO2 is Apache-2.0) | Local avoidance; our own implementation. |
| Pure pursuit (Coulter 1992), Stanley (Hoffmann et al. 2007) | papers | Path tracking for wheeled / tracked / boats. |
| NavKit / k-navbuild (the suite) | the user's | What to keep: the BFBC2 readers, the exclusion rules, ladders, island pruning, botmeasure. What not to repeat: section 3.12. |

## 3.1 Agent classes and layers (kept, refined)

One navmesh **layer per agent class**, not per vehicle. Classes for BFBC2 (radius r, height h, step s, max slope,
water limit):

| Class | Members | r (m) | h (m) | step (m) | slope | water | Notes |
|---|---|---|---|---|---|---|---|
| `infantry` | soldiers | 0.4 [E] | 1.8 standing, 1.2 crouch, 0.6 prone [E] | 0.5 [E] | 45 deg [E] | wade 1.2 m [O: XVAL-PLACE-2's 1.2 m] | crouch / prone areas tagged, not separate layers |
| `light_vehicle` | quad, Vodnik, HMMWV, Cobra, UAZ | 1.5 [E] | 2.4 | 0.35 | 25-30 deg [E from BF1943 wheel grip 25] | ford 0.8 m [E] | |
| `heavy_vehicle` | tanks, APCs, BMD | 2.5 [O: DICE's Kynapse vehicle radius 2.5 m, KYNAPSE_SPEC 4.3] | 3.2 | 0.6 | 35 deg [E; BF1943 tanks 25/52 grip] | ford 1.2 m [E] | runs over fences / bushes / small props (BF1943 groundnav's "pushes through or flattens" set) |
| `boat` | RHIB patrol boat (and WW2 LCVP) | 2.2 [E] | - | - | - | draft 0.6 m [E] | water layer (3.6) |
| `heli` | AH-64, Mi-28, UH-60, Mi-24, UH-1 | 8 [E rotor] | - | - | - | - | air layer (3.7) |
| `fixed_wing` | WW2 Corsair / Zero, B-25 (side goals) | 6 / 10 [O: BF1943 wingspan 11.9 m] | - | - | - | - | air layer + Dubins (3.7) |

Infantry and vehicle layers share one voxelisation pass when their cell sizes are multiples (the vehicle layer
reads the infantry heightfield at 2x or 3x cells with its own filters and erosion), so the expensive rasterisation
runs once per level (doc 04 measures it).

## 3.2 Ground voxel pipeline (kept: Recast's stages, our implementation)

Per tile, per class:
1. **Rasterise** solids and the terrain grid into a span heightfield (cell `cs`, height `ch`), tile border of
   `ceil(r / cs) + 3` cells so erosion is seamless. Each span carries an area id and a **part tag** (3.4).
2. **Filter**: low-hanging obstacles (step), ledges (drop > step on any side), low clearance (< class height; a
   crouch / prone area id instead of removal when the clearance fits those heights).
3. **Compact** heightfield, neighbour connections (step-limited), **erode** by `r`, mark areas (water depth
   classes, forbid volumes, material costs, crouch / prone, stairs).
4. **Regions**: watershed on the distance field (best polygons for open terrain), with **layer partitioning** for
   tiles with many stacked floors (BFBC2's multi-storey houses, harbour cranes) where watershed spills.
5. **Contours** (max edge error 1.3 cs, max edge length 12 m), **polygons** (up to 6 vertices, quantised to cells),
   **detail mesh** (sample distance 6 cs, max error 1 ch) for accurate heights on terrain.
6. **Tile assembly**: BV tree, portals to neighbours, off-mesh links (ladders, jumps, drops), area costs.

Parameters (to be confirmed by CW2 against botmeasure; doc 04 has the timings):

| | infantry | light / heavy vehicle (shared) |
|---|---|---|
| cell `cs` | **0.2 m** everywhere | 0.6 m (r 1.5 / 2.5 m erode 3 / 5 cells) |
| cell height `ch` | 0.1 m | 0.2 m |
| tile | 128 x 128 cells = 25.6 m | 128 x 128 = 76.8 m |
| min region | 8 m^2 (removes 1 m^2 specks; connected to a link kept) | 20 m^2 |

The 0.2 m choice: Recast's rule of thumb `cs = r / 2 .. r / 3` gives 0.13-0.2 m for r = 0.4 m (DICE's infantry
radius: NavKit's fit puts DICE's nodes 0.35-0.45 m from collision, KYG); DICE's own detailed sectors use 0.2 m
(KYG-DET-1). With r = 0.4 m, erosion takes 2 cells (0.4 m) each side, so a 1.0 m opening keeps one cell; at 0.25 m
it would take 2 cells (0.5 m) each side and close it. doc 04 measured 0.2 m everywhere at 1-2.3 s per level for the
first stages (4 threads), so a coarser infantry grid buys nothing worth the lost openings.

### 3.2.1 As built (round CW2)

`causeway_build::pipeline` (filters / compact / erosion in `compact.rs`, watershed in `region.rs`, `contour.rs`,
`mesh.rs`, `detail.rs`), links in `links.rs`, the driver in `bake.rs`. What differs from the plan above, and why:

- **Shared rasterisation:** the finest ground class (infantry, 0.2 m / 0.1 m) rasterises; a class whose cell and
  cell height are whole multiples (vehicles, 0.6 m / 0.2 m) reads the infantry cache tiles as the union of its
  3 x 3 fine columns, heights rounded outward. One `TCAC` layer serves all three ground classes.
- **Tile cache per source:** spans merge only within one (part, state) and static with static; the pipeline merges
  the active spans per column. CW1's cross-part merge lost each part's extent (destroying a wall would also have
  removed the ground merged under it). Closed pieces are filled per column (a down-facing surface up to the next
  up-facing one of the same piece): surface-only rasterisation left a walkable "floor" inside a 2 m box.
- **Slope** comes from triangle normals for the rasterising class; coarser classes check the heightfield
  gradient (central difference, `tan(slope)`) and skip Recast's neighbour-spread test, which with a one-cell step
  marks every gentle slope steep.
- **Postures:** one polygon flag (stand >= 1.8 m, crouch >= 1.2 m, prone >= 0.6 m; prone is a build constant, the
  class record has no prone field). Regions never cross a change of (area, posture, part), so polygons are uniform.
- **Water:** water surfaces are marker spans in the cache; a floor under more than the wading / fording depth is
  removed before erosion (so agents keep their radius from deep water), shallower water is area 3.
- **Regions:** watershed only; the layer partition's guarantee (no region holds two floors of one column) is the
  merge rule, so stacked floors stay apart. The distance field is blurred (Recast's box blur). Recast's "single
  shared edge" merge test is not used; holes are spliced into outlines instead.
- **Detail:** interior samples only (edges are not sampled, so neighbours agree without coordination).
- **Links:** authored ladders / jumps / drops / doors (foot only); breach links per non-ruin part as in 3.4, with
  the part at least max(1 m, 2 r) wide. Auto-generated jump / drop links from ledges are not built yet.
- **Not yet:** min-region keep-if-linked (the 8 m^2 rule drops small linked areas), Recast's border-vertex
  removal, area costs by material, dynamic blockers (CW5).

Bake time per corpus scene (release, this PC, 3 ground classes; min of 7 runs; `cwtool bench`):

| scene | 1 thread | 4 threads |
|---|---|---|
| stairs | 35.9 ms | 22.2 ms |
| house | 50.3 ms | 37.2 ms |
| bridge | 40.5 ms | 23.1 ms |
| destructible_wall | 45.3 ms | 32.5 ms |
| ladder | 20.7 ms | 14.0 ms |
| shore | 42.4 ms | 26.9 ms |

## 3.3 Long routes: HPA* over tiles (added)

A two-level graph per class: abstract nodes on each tile's border portals (merged per portal span), intra-tile edges
with exact costs from a local A* inside the tile. Queries search the abstract graph between the start and goal
tiles, then refine leg by leg (only the tiles on the route are searched at polygon level). A rebuilt tile
recomputes only its own intra-tile edges, so a destroyed wall costs one tile's rebuild plus a few dozen local
searches, not a global re-bake. Polygon-level search is A* with a deterministic tie-break (f, then g, then poly
id), costs in integer millimetres, and the funnel for string pulling. D* Lite was considered for replanning and
rejected: per-agent search state for up to 64 agents and frequent goal changes costs more than an HPA* re-query,
which is sub-millisecond on the abstract graph.

### 3.3.1 As built (round CW3): run-time queries and HPA*

`causeway_runtime` (`mesh.rs`, `query.rs`, `hpa.rs`, `cost.rs`); `HPA0` is computed by the same code at bake time
(`causeway_runtime::hpa::bake`, called by `causeway_build::bake`) and loaded at run time.

- **Mesh access:** tiles are read in place; per class the world keeps *slots* (one per loaded tile version, never
  reused: a swapped tile gets new polygon ids, so a `PolyRef` from before the swap is recognisably stale), dense
  polygon ids, and owned *connections*: shared edges, tile portals matched by overlap on the same grid line with
  heights within step + 2 cell heights (the clipped overlap is the portal), and off-mesh links snapped onto the mesh
  (radius search; ends within one tile of the owning tile). A swap recomputes connections two tiles around it.
  Islands (union-find, links only while usable) are kept for fast "no route" answers and snapping.
- **Nearest polygon:** the BV trees of the tiles under a query box; the closest point is on the polygon's detail
  surface when the point is over it, else on its boundary; nearest by plan distance squared + height squared, ties
  by id. Default snap extent for plans: 4 m in plan, 2 m in height; the planner takes up to 16 candidates per end
  and picks the nearest start / goal *pair on one island*, so a bot 1-4 m off the mesh (NAV-HPD-FIX) or beside a wall
  snaps to the side it can actually reach from the goal.
- **A*:** Detour-style: one node per polygon, positioned at the portal midpoint where it was entered (link ends for
  links), costs in integer millimetres x per-mille factors, open list ordered by (f, g, polygon id), resumable.
  Links: ladders, jumps, drops, doors always (doors while open); breach links only once their part is breached
  (`NavEvent::PartState` with state > 0, `ObjectCollapsed`); `LINK_INACTIVE` links otherwise never.
- **Funnel:** the simple stupid funnel in plan over the corridor's portals (z from the portal ends); each off-mesh
  link splits the corridor: the funnel ends at the link start (`LinkStart` waypoint with kind and reference) and
  restarts at its end (`LinkEnd`).
- **Raycast:** walks polygons along the plan segment (convex clipping, exit edge, the connection that covers the
  exit point and that the cost overlay allows), returns t, the wall normal, the stop point on the surface and the
  polygons crossed.
- **Cost overlays:** a `CostModel` trait (polygon factor by area / posture flags / part; link cost by kind,
  reference, length; a lower bound for the heuristic). Defaults per class (`AreaCosts::for_class`) [E]: shallow
  water 2x infantry / 1.5x vehicles; crouch 1.5x, prone 3x; ladders 3x length + 2 s, jump / drop / door + 1 s,
  breach (rubble) 1.5x; vehicles no walk-only areas and no links. Times become distances at the class speed.
- **Version stamps:** every plan carries (tile, revision) of the tiles its corridor crosses; `still_valid`
  compares them; a `Planner` restarts by itself when the world's epoch moves (swap or event).
- **HPA*:** entrances are portal runs on each tile border (portals clustered where they touch along the border and
  lie within a step in height; a run longer than half a tile split into equal chunks, one entrance per chunk at
  its middle) and off-mesh links whose ends lie in different tiles. Two vertices per entrance (one per side);
  intra-tile edges from one Dijkstra per vertex inside its tile (class default costs, links as they stand).
  Query: Dijkstra from the start inside its tile, backward Dijkstra from the goal inside its tile, A* on the
  abstract graph, then **one A* over the polygons of the tiles the abstract route visits** (the doc's "only the tiles
  on the route are searched at polygon level"; leg-by-leg refinement was tried first and gave detours of up to 15 %
  at entrance midpoints), then the funnel. Auto mode uses HPA* when start and goal are more than one tile apart and
  the abstract graph has fewer vertices than the class has polygons. A swapped tile or a link state change
  recomputes the entrances of the borders and links around it and the edges of the tiles they touch (identical to a
  rebuild from scratch: tested).
- **Time slicing:** `Planner::step(world, budget)`: the budget counts polygon and abstract-node expansions, so a
  sliced plan is the same path as a one-shot plan (tested at a budget of 5).

Measured (release, this PC, `cwtool qbench`, 200-300 random same-island polygon pairs, single thread):

| mesh | polygons (class) | abstract graph | nearest median | A* median / p95 | HPA* median / p95 | HPA / A* length |
|---|---|---|---|---|---|---|
| synthetic 512 m grid | 3,148 (infantry) | 3,850 v / 27,606 e | 1.4 us | 0.11 / 0.37 ms | 0.18 / 0.48 ms | 0.999 median |
| synthetic 1024 m grid | 12,509 (infantry) | 16,786 v / 133,462 e | 2.4 us | 0.52 / 1.56 ms | 0.67 / 1.97 ms | 0.996 median |
| MP_005 (CW4 scene, core box) | 40,294 (infantry) | 22,988 v / 189,012 e | 6.2 us | 1.87 / 6.06 ms | 1.62 / 3.99 ms | 0.990 median |
| MP_005 | 6,846 (light vehicle) | 2,538 v / 19,298 e | 2.3 us | 0.25 / 1.02 ms | 0.25 / 0.68 ms | 1.000 median |

Raycasts: median 3-5 us. MP_005: bake 40.7 s with 4 threads (peak 2.07 GB; 313.5 MB `.cwnav`), world load 0.67 s
(validation + connections), abstract graph from scratch 0.18 s for all classes. On the open synthetic terrain the
polygons are few and large (about 12 per infantry tile) so the abstract graph is not coarser than the mesh and plain
A* is cheaper (hence the auto rule); on MP_005 HPA* wins at the median and by a third at p95.

## 3.4 Destruction (overturned in part: per-part tags, not per-state tile variants)

**What the data says (doc 04, spec DSTR-*):** BFBC2 destruction is per *part*: 599 destructible blueprints, 1-107
parts each, almost every part has two states (intact, then gone: 2,720 of 3,135 parts; 64 have three), and objects
collapse into a `ruin` / `ruin_downed` part when 75 % of their parts are gone. Most static model-group members are
destructible (80 %). A level holds hundreds to thousands of destructible instances (doc 04).

**Why per-state tile variants fail:** a tile with k independent parts has 2^k states; a single house with 20 wall
parts already gives 10^6 variants. Pre-baking "intact" and "fully destroyed" per tile is cheap but wrong for every
partial state - exactly the states that matter (one blown wall, an opened shortcut).

**The design instead: part-tagged tile cache + exact local rebuild.**
- During the bake every solid span records the destructible part that produced it (a 16-bit part index into the
  `PART` table, 0 = static; a span merged from several parts keeps a small overflow list). The tile cache stores the
  rasterised, *pre-filter* spans per tile, compressed (our own LZ-style codec), with these tags.
- Also baked into the tile cache: the spans of each part's **later states** (a damaged state's mesh, the
  `ruin_downed` collision), tagged with (part, state) and initially inactive.
- `PartState { object, part, state }` deactivates the part's previous-state spans and activates the new state's, in
  the tiles the part's bounds touch (usually 1-2), and queues those tiles. Rebuild = filters, compact, erode,
  regions, contours, polys from the cached spans: no triangle rasterisation at run time.
- Collapse (`ObjectCollapsed`) applies every remaining part at once plus the ruin state.
- **Breach links (added):** at bake time, for each destructible part that separates two walkable regions (its spans
  block a gap at least 1 m wide between them), the baker adds an inactive `Breach { part }` link with a cost
  (time to destroy with the class's means + exposure). The planner may route through a breach when the agent can
  destroy it (engineer, tank, explosive) - this is how bots "open" routes deliberately, nemesis phase 11.2's
  breaching made geometric. When the part is destroyed the rebuild makes the link real ground and drops it.
- **Craters:** BFBC2's terrain has a destruction layer (DSTR-TERR-1..3, crater width 1-13 m, depth 0.1-2 m per
  material pair); *whether craters deform the collision height field is not known* (DSTR open questions). If they
  do, `Crater` patches the cached terrain spans in a disc and rebuilds; if not, craters only change cover. RE first.
- **Bangers and wrecks** (loose physics objects, vehicle wrecks) are `DynamicBlocker`s: carved into the tile as
  obstacle cylinders / boxes in the compact stage (DetourTileCache's obstacle idea), never rasterised.

Expected rebuild cost per tile: doc 04's per-tile pass time without the rasterisation, run on the host's worker
under a per-tick budget, at most a few tiles per explosion.

### 3.4.1 As built (round CW5)

- **Which tiles are cached:** only tiles that can change. A fine (infantry) tile is cached when any span in its
  grid (tile plus border) carries a part. The vehicle classes share infantry's rasterisation and get a *coarse*
  record for each of their tiles whose window touches a cached fine tile: the downsampling window with every
  state's spans (exact duplicates dropped), from which the rebuild downsamples exactly as the bake does. Every
  other tile is static and has no cache. MP_005 (Port Valdez): 3,444 rasterised tiles, 398 cache records (254
  fine, 72 light, 72 heavy); the file went from 313.5 MB to 25.9 MB (cache 302.7 MB -> 14.9 MB stored, 59.2 MB
  raw).
- **Payload v2** (doc 06, 6.3.2): spans as predicted delta streams before `CWLZ1` (about 4x smaller than v1 +
  `CWLZ1` on the same records). The ~6 MB target was not reached: the v2 streams' order-0 entropy is about 8.4 MB,
  so only an entropy coder (a range coder) would get there; left as a later decision.
- **Breach links** are placed by the bake and by the rebuild from the same candidates (`BRCH`, doc 06, 6.3.6) and
  the tile's compact heightfields for the current and the all-open states, so a rebuilt tile's breach links equal
  a fresh bake's (a destroyed part whose centre stays unwalkable keeps its link).
- **Blockers** are carved in the compact stage after erosion: a floor whose cell centre lies inside the blocker
  grown by the class radius, and whose standing space meets the blocker's height range, becomes not walkable.
  Only cached tiles can be carved (`Invalidation::uncached` lists the rest for steering).
- **Craters: none.** CW-RE1 (doc 07, 7.2) showed BFBC2's craters are visual only; no crater event, no patches.
- **Gates** (tests `dynamic.rs` on the corpus, `cwtool dynbench` on MP_005): a wall part, a house collapse and a
  bridge part rebuild to tiles identical to a fresh bake (polygons, links, breach links, abstract graph); every
  wall state combination tested rebuilds like the bake; repairing returns the baked world.

## 3.5 Doors, gates and lifts (kept, but BFBC2 has almost none)

A door is an off-mesh `Door { id }` link plus a swept volume carved like a dynamic blocker when closed. BFBC2's
levels have essentially no openable doors (doc 04 counts door-named objects: doorways are holes, door leaves are
destructible parts), so this is generic machinery for other engines and WW2 maps, not a BFBC2 priority.

## 3.6 Ground vehicles and boats (kept, refined)

- **Long range:** the class layer's navmesh + HPA* gives a corridor (a polygon chain).
- **Short range:** a **lattice hybrid A*** inside the corridor, a Rust port of the user's `rsnvhybrid` /
  `rsn_hybrid_plan` (state = cell, one of 16 headings, last direction; primitives = straight and arcs of the class's
  turn radius, reverse at a cost factor, direction switch cost; integer costs in 1/16 m; swept-cell collision test
  with the body's reach). Added: a **Reeds-Shepp analytic expansion** every N expansions toward the goal pose
  (Dolgov's speed-up; Dubins for classes that may not reverse), and a **planning horizon** of 60-100 m along the
  corridor, re-planned as the vehicle advances (receding horizon), so a long route never runs a big hybrid search.
- Parameters per class (from BF1943's table, BFBC2 values [E] until measured in game): car turn radius 4.5 m,
  pitch 0.8 m, 16 headings, reverse x2, switch 3 m; tracked: pivot turns allowed (radius 0) at a cost, reverse
  x1.5; boat: radius 8 m, pitch 2 m, reverse x3 (as built: 3.6.1).
- **Boats:** the water layer is a 2-D navmesh built from the WaterMesh surface where `water height - bottom >=
  draft` (bottom = terrain height field or collision under the surface), eroded by the boat's radius, cut by any
  collision crossing the waterline band (BF1943 seanav's rule: `sea - draft - 0.3 .. sea + 2 m`). Multi-level water
  (BFBC2 levels have one sea level plus small ponds / rivers: doc 04) is separate water bodies.
- **Speed profiles:** each corridor point gets a speed limit from curvature (v^2 / R <= lateral grip) and slope.

### 3.6.1 As built (round CW6): ground vehicle planning

`causeway_runtime::vehicle` (`classes.rs`, `prims.rs`, `curves.rs`, `occ.rs`, `hybrid.rs`, `horizon.rs`,
`speed.rs`, `fmath.rs`); tests in `causeway-build/tests/vehicles.rs` over the vehicle scenes of
`causeway_build::vcorpus` (street, gate, pen, narrow_bridge, long_road); goldens in `goldens/vehicles.txt`; timings
with `cwvbench`.

- **Lattice (rsnvhybrid, ported as is):** kinds car (turn radius 4.5 m, pitch 0.8 m, 16 headings, body reach
  0.6 m, reverse x2 = 512/256, switch 48/16 m), tracked (radius 0, pivot turn 24, reach 1.2 m, reverse 384/256,
  switch 32) and boat (radius 8 m, pitch 2 m, reach 2.2 m, reverse 768/256, switch 160). Primitives: straight and
  one-heading arcs forward and back, pivots for tracked; swept cells (centre line, then `reach` ahead and behind).
  Costs integer 1/16 m; f = g + floor(16 x pitch x cells x 320 / 256); open list by (f, push order); goal within
  2 cells and 1 heading; 6000 expansions cap; ground continuity DY 1.2 m (start 1.5 m); cells more than 10 m from
  the corridor polyline are out. The rsnav heading h points along (sin a, cos a), a = 2 pi h / H; the public
  `Pose.yaw` is counter-clockwise from +X (yaw = pi / 2 - a).
- **The vehicle world is the class's eroded navmesh:** a lattice cell is drivable when its centre lies on a window
  polygon the cost model allows, or within a *containment margin* of one (the erosion's rounding slack: 0.3 m for
  light, 0.5 m for heavy vehicles, at most pitch / 2). Without the margin, strips of the eroded mesh narrower than a
  cell (gaps the vehicle just fits) fall between cell centres. Ground per cell from the polygon's detail surface,
  every stacked layer kept (bridge over road), the one nearest the reference height chosen.
- **Added to rsnvhybrid:** (1) analytic shots every 8 expansions within 40 m of the goal: Reeds-Shepp (the paper's formula
  families with their time-flip and reflection symmetries), Dubins for forward-only vehicles, rotate-straight-rotate
  for pivoting kinds; the curve is sampled every pitch / 4 against the window and taken if clear. (2) Dolgov's
  obstacle-aware holonomic heuristic: a resumable 8-connected Dijkstra over the window's cells from the goal,
  max(lattice estimate, field); start cells it does not reach fall back to the plain estimate. (3) A squeeze retry:
  if a window fails with the body reach, it is planned again with reach 0 (the clearance disc of the eroded mesh
  only) and marked `squeezed` (a host drives it slowly).
- **Receding horizon:** the CW3 planner (HPA* auto) gives the corridor; a window is the corridor's polygons up to
  80 m along the straight path (plus 20 m slack) with 2 rings of neighbours; the sub-goal is the straight path's
  point at 80 m with the segment's yaw, reached within 3 cells / 4 headings. `VehiclePlan::needs_replan` says
  replan when less than 25 m is left. Time-sliced: `VehiclePlanner::step(world, budget)`; any budget split gives the
  same plan (tested with budgets 1, 5 and 37). Deterministic: the trigonometry (`fmath`) uses only + - x / and
  sqrt, so x86_64 and i686 give identical plans (goldens).
- **Speed profile:** v_max (v_reverse when backing), lateral limit v^2 |k| <= lateral, slope factor 1 up to the
  slope grip minimum falling to `slope_min_factor` at the grip maximum, stops at cusps and pivots, then forward
  (accel) and backward (decel) passes; each point gets its speed and time (pivots at `pivot_rate` rad/s).
- **Class table (DICE data where it exists):** from the prepared levels' `Objects/Vehicles/Land/*` data:
  SlopeGripMin / Max (wheeled 20 / 35 deg, quad 20 / 45, tracked 30 / 45) are DICE's and used as the slope band.
  Wheel spans (HMMWV 3.67 m, quad 1.69 m, M1A2 7.30 m, T-90 6.76 m, M3A3 5.73 m, BMD-3 5.11 m) set the body reach
  per preset (jeep 0.8 m, quad 0, tank 1.6 m, APC 0.8 m beyond the class clearance radius). DICE has no turning
  radius or top speed field: `SteeringSensitivity` is a per-speed table of unresolved unit and the gearbox lists
  shift speeds only, so the 4.5 m turn radius (rsnvhybrid's) and every speed / acceleration / lateral value are [E].
  Presets: jeep 15 / 6 m/s, accel 4, decel 7, lateral 5; quad 18 / 5, 5, 8, 6; tank 10 / 4, 2, 5, 3, pivot
  0.6 rad/s; APC 12 / 5, 2.5, 5, 3.5, pivot 0.7; `car` and `boat` keep rsnvhybrid's kinds unchanged.
- **Measured (MP_005, 50 random routes, seed 1, release, one thread):** jeep (class 1) reached 47 / 50; first
  window median 3.3 ms, p95 18.1 ms; any window median 3.2 ms, p95 15.3 ms; whole route median 50 ms, p95 170 ms
  (median 14 windows over 757 m). Tank (class 2): 47 / 50; first window median 2.8 ms, p95 4.1 ms; window p95
  11.4 ms; route median 29 ms, p95 116 ms. The misses are goal pockets reached only through sub-cell strips and one
  window cap. Synthetic long_road: 20 / 20, window p95 1.8 ms.
- **Findings:** the vehicle layers round span tops up to the 0.2 m cell height, so a 0.2 m step reads as 0.4 m
  (above the 0.35 m climb): a bridge deck must be flush or ramped (the narrow_bridge scene is). Fixed in CW7 (3.6.2).
  The reach-stadium test is conservative against the real body rectangle at chokes (hence the squeeze retry).

### 3.6.2 As built (round CW7): the step fix, the water layer, boats, water transitions

**Step rounding (CW6's finding), root cause and fix.** A coarse class reads the infantry cache: each fine span
(0.1 m cell heights, tops already rounded up once by the rasteriser) was re-quantised outward to the class's 0.2 m
cell height, and the climb was rounded down to whole coarse cells (0.35 m -> 1 cell = 0.2 m). A kerb whose fine top
came out at 0.3 m (0.2 m plus rasterisation noise) became 0.4 m = 2 cells > 1: two roundings in the same direction plus
a floored limit. Now the field keeps each span's fine bottom and top beside the coarse ones (`FieldSpan::bot_f` /
`top_f`), the compact heightfield keeps the floor's fine height (`CSpan::yf`), and every climb test (column merge,
low-hanging obstacles, ledges, the spread test, neighbour connections) and the coarse classes' gradient slope check
compare fine heights against `climb_f = step / fine cell height` (0.35 m -> 3 fine cells). The step a vehicle sees is
the true step within one fine cell height (0.1 m). Coarse cache records (CW5) keep the fine heights too
(`height_div`, docs/06 6.3.2), so a run-time rebuild sees the same. For a class that rasterises itself (infantry)
`top_f == smax` and `climb_f == climb`: its tiles are byte-identical to before (corpus goldens: every infantry layer
unchanged). Test: `vcorpus::kerbs` (a 0.2 m kerb and a 0.5 m step): the light vehicle (0.35 m) drives onto the kerb
and not the step, the heavy vehicle (0.6 m) onto both.

**The water layer is a navmesh.** A boat class (domain boat) joins the ground rasterisation group like a vehicle
class (its cells a multiple of infantry's: corpus 0.6 / 0.2 m, BFBC2's adapter 1.0 / 0.2 m), so it reads the
infantry tile cache, and its span field becomes the water field (`pipeline::field::water`): a column is navigable
when it holds a water surface `W` (the highest marker) and **no solid crosses the waterline band `(W - draft, W +
above)`**: terrain or a floor shallower than the draft, piles, hulls, a pier deck or a bridge lower than the band
(BF1943 seanav's rule, `sea - draft - 0.3 .. sea + 2 m`; here the band starts at the draft itself, so "depth >=
draft" and "nothing in the band" are one test, and `above` is the class height, 2 m by default). A solid above the
band (a bridge with clearance) does not matter. All of it in fine heights. A navigable column gets one floor at the
surface: area 1, or area 3 (shallow) where the water is less than twice the draft deep (the class costs it 1.5x).
Then the ordinary pipeline: no ledge / spread / slope tests for water, levels within one cell height connect, erosion
by the class radius is the **shore buffer**, regions, contours, polygons, detail, BV tree; `TILE` records in the
boat class's layer. Boat tiles are only built over fine tiles that hold water. **Water blockers** (`PieceKind::
WaterBlocker`: booms, nets) are rasterised since CW7 as their own area (`0x7E`, never merged with other spans): solid
for boats, ignored by ground classes. **Destruction**: a boat tile whose window touches a destructible span gets a
coarse cache record like a vehicle tile, so a pier or a bridge deck that falls rebuilds the water layer at run time
(test: the corpus `destructible_bridge` deck splits the river for boats until it falls into the bed, then the river is
one island; CW5's gate `bridge_part_rebuild_equals_a_fresh_bake` now covers the boat layer too). Because the layer is
a navmesh, `HPA0`, corridors, nearest / raycast, the CW6 vehicle planner and CW5's rebuilds work on it unchanged.

**`WATR`** (docs/06 6.3.7) adds what the tiles do not hold: per boat class the draft, band, shallow limit, shore
buffer and polygon count; per water body its surface and bounds; and the **transition links** to the foot class:

| Kind | Where (bake, `causeway_build::water`) | Water point | Land point |
|---|---|---|---|
| beach | the water layer's open edges sampled every 2 m; the bow `radius + 2 m` ahead, facing out of the layer [O: DICE's RHIB exit points 4.5 m from the hull centre] | the edge sample (on the layer), yaw = outward normal | the infantry point nearest the bow within 3 m whose floor is 0.5 m under to 1 m over the water [E]; nearest-the-shore first, one per 25 m (seanav's `ZONE_SPACING`); not inside a dock's footprint |
| dock | each scene dock site's footprint edges sampled every 2 m at deck height | the boat point nearest within `radius + 4 m`, yaw along the edge (moored alongside) | the infantry point on the deck within 2 m; one per 10 m of each dock |
| spawner seat | each boat spawner of the class, per seat | the spawn pose snapped onto the layer within `radius + 6 m` (else kept, flag "off layer"), yaw = the spawner's forward (site yaw + pi / 2) | the infantry point within 2 m of the seat's exit point, else within the entry radius of its entry point |

Every link carries board / alight flags (both, for now), "on the foot class's largest island", the water body, the
site and seat, and a radius (bow reach, dock gap, entry radius). BFBC2 levels: the adapter maps `jetty` / `pier` /
`dock` / `quay` / `wharf` blueprints and Arica Harbor's `harbour_*` quay pieces (not its fences) to dock sites
(suite branch `cw7`, scene tag `scene-2`).

**Boats plan with the CW6 hybrid unchanged** on the boat class's layer: `VehicleSpec::RHIB` (rsnvhybrid's boat
kind: 8 m turning radius [E], 2 m pitch, reverse x3, switch 10 m; reach 2.0 m [O: exit points at +-4.5 m along the hull,
less the 2.5 m class radius]; 25 m/s forward and 5.5 m/s reverse [O: `GearboxConfigData.ForwardGearSpeeds` 20 / 60 /
90 and `ReverseGearSpeeds` 20, km/h [H] as in BF1943's tables]; acceleration 3, braking 4, lateral 4 m/s^2 [E]; the
water jet has no turning-radius field: `JetEngineConfigData.IsWaterJetEngine` / `IsTurnable`) and
`VehiclePlanOptions::boat()` (160 m horizon + 40 m slack, replan at 50 m, a 24 m corridor band, shots within 80 m).
The water is flat, so the DY rule holds as is. Speed profiles as in 3.6.1 (curvature and acceleration limits, stops
at cusps; no slope term on water). `causeway_runtime::water` gives the links (`links`), the class record and the
layer's open edges (`open_edges`: the shore line, for steering).

Tests (`causeway-build/tests/water.rs`, scenes in `causeway_build::wcorpus`: `pier` (a quay, a pier on piles, a dock
site, a boat spawner), `river` (a high bridge boats pass under, a low one that blocks), `beach`): the layer follows
the draft, the band and the shore buffer; a boom stops boats only (corpus `shore`); a boat goes round the pier's end
and keeps its radius clear; passes under the high bridge, not the low one; beach points (4 on a 100 m bay, 25 m
apart, facing the shore, land 0.5 m under to 1 m over the water); dock points on the deck; spawner seats with the
DICE entry radius; a falling bridge opens the river; determinism and `goldens/water.txt` (x86_64 = i686).

**Measured (round CW7, 4 threads, release, adapter `scene-2`).** Shipping MP_006 (Arica Harbor) has **no boats**:
its PWC assets are marked deleted in the level's manifest and none of its 46 vehicle spawners is a boat, so it
measures the layer and the beach / dock links, and MP_004 (Isla Inocentes: RHIB and PWC spawners) the seat links.

| | MP_006 | MP_004 |
|---|---|---|
| full bake / without the boat class | 41.8-55.4 s / 41.8-52.0 s (run-to-run noise larger than the layer) | 24.75 s / 24.28 s |
| file size added by the boat class | +2.57 MB (43.65 MB) | +2.72 MB (27.16 MB) |
| boat layer | 329 tiles, 1279 polys, 139 KB tiles + 28 cache records (2.17 MB) | 184 tiles, 1385 polys, 141 KB + 31 records (2.44 MB) |
| `WATR` | 4768 bytes, 2 bodies, 97 links (58 beach, 39 dock) | 6976 bytes, 2 bodies, 143 links (111 beach, 8 dock, 24 seats, 5 off the layer) |
| boat plan, 50 routes (`cwvbench --class 3`): first window median / p95 | 2.59 / 3.84 ms | 2.33 / 3.78 ms |
| route total median / p95 (all 50 reached) | 14.8 / 31.1 ms (straight-line median 612 m) | 14.6 / 32.7 ms (median 641 m) |

Single-threaded bakes are byte-identical to the 4-thread ones on both levels. Most of the boat layer's bytes are its
coarse cache records (destructible quay and pier pieces over the water).

## 3.7 Air (refined: 2.5-D flight field first, SVO only if needed)

**Overturned: a sparse voxel octree is not the first tool for BFBC2.** SVO pays when obstacles float in free space
in every direction (space stations, caves, forests of overhangs). On BFBC2's levels every obstacle is attached to
the ground: terrain, buildings, cranes, towers, trees, with a few overhangs (bridges, hangars, harbour cranes) that
aircraft must not fly *under* anyway. doc 04 measures that stacked open space (columns with more than one span) is
a small fraction of the level. So:
- **Flight floor field** (2.5-D): on a 4 m grid over the level plus a margin (600 m for jets, 300 m for helicopters,
  as BF1943 airnav), the highest solid top per cell (terrain or collision, from the same voxelisation at coarse
  resolution) grown by the class's clearance radius (25 m jets, 10 m helicopters [E]). A ceiling field (the level's
  vertical limit, the "too high" boundary) bounds it.
- **Helicopters:** A* over (cell, altitude band) with bands every 10 m above the floor, costs that prefer low
  terrain-following altitude when threatened and higher when transiting (a tactical knob), path smoothed into a
  3-D spline; the existing `drive_rotary_wing` follows it. Landing spots = helipads + flat open infantry-mesh areas
  of >= 15 m radius (precomputed), each a `Land` transition.
- **Fixed wing / bombers:** a coarse route graph on the cruise surface (floor + cruise AGL, climb-limited, BF1943
  airnav's envelope rule: <= 0.12 m/m), then **Dubins-airplane** curves between waypoints (min turn radius from
  speed and max bank, climb-rate limit) checked against the floor field; attack and bombing runs are generated as
  Dubins paths ending on a run-in heading. Take-off / landing lanes from spawn poses (BF1943 airnav's lane search)
  as `TakeOff` / `Land` links.
- **SVO:** kept behind the same `AirLayer` trait for a map with real free-space obstacles (a carrier's island is
  still ground-attached: floor field handles it). Decide in CW8 with a measurement, not now.

## 3.8 The multimodal graph and planner (kept, refined)

- **Nodes**: the per-class HPA* abstract nodes, plus **transition nodes**: `Board` (a vehicle seat's entry point;
  *dynamic*: its position is the vehicle's live pose x the seat's local entry offset), `Dismount` (anywhere a
  vehicle can stop with a seat exit point landing on the infantry layer; realised as "stop points" sampled along
  vehicle corridors near the goal), `Beach` (water cells within the bow distance of beachable infantry ground: BF1943
  seanav's landing zones), `Dock`, `TakeOff` / `Land` (lanes, helipads, carrier decks), `Parachute` (any air node
  above infantry ground, with a drift cone), `Ladder`, `JumpUp` / `Drop`, `Breach`, `Door`.
- **Search state**: (node, mode, vehicle id or none). Mode changes only on transition edges; each transition has a
  fixed cost (time to mount, 2 s; to dismount, 1.5 s [E]) and a precondition evaluated at query time: seat free and
  not reserved by another agent, vehicle class allowed for the agent's team, the agent may drive it.
- **Time awareness**: edge costs are times (distance / class speed + link times), so "walk 300 m" competes with "run
  60 m to a jeep, drive 400 m, dismount". Moving vehicles: board nodes use the vehicle's predicted position at the
  agent's arrival time (constant-velocity prediction, replanned when it diverges). Vehicles driven by other bots can
  be *passengers' rides*: a bot may plan to board a vehicle whose driver's plan passes near it (reservation of a
  passenger seat + a meeting point) - a later round, but the graph supports it.
- **Reservations**: seats are reserved with a deadline (`reserve(vehicle, seat, agent, until)`); a plan through a
  reserved seat is invalid for other agents; deterministic arbitration (earliest request, then agent id).
- **Hierarchy**: the multimodal search runs on the abstract level (tile portals + transition nodes), so a
  cross-map plan touching three domains searches a few thousand nodes; legs are refined lazily (only the current leg
  is refined to polygons / hybrid poses; later legs at execution time).
- **Replanning**: plans carry tile version stamps and reservation tokens; invalidation from `NavEvent`s marks only
  agents whose corridor crossed a changed tile; budgeted re-queries (nemesis's `WorkBudget`).
- **Seamless transitions** are the leg executor's job (doc 02, 2.4): the infantry leg ends at the seat entry with
  the vehicle's heading known, the executor emits `SeatCommand::Mount`, waits for `IN_VEHICLE` (timeout -> replan
  without that vehicle), then starts the vehicle leg with its controller; dismount emits `Dismount` at the stop
  point and the infantry leg starts from the seat's exit point (snapped to the infantry mesh).

## 3.9 Steering (kept, refined)

- **Infantry:** ORCA (reciprocal velocity obstacles) against nearby agents, with the navmesh boundary edges near the
  agent as static ORCA lines (Detour's crowd idea), then the desired velocity -> `move_dir` + speed.
- **Wheeled / tracked:** pure pursuit on the hybrid-A* pose sequence (look-ahead proportional to speed), Stanley at
  low speed / reversing; a velocity-obstacle check against other vehicles that only *slows / stops*, never swerves
  off the planned poses (car-like ORCA is unstable). Output: throttle / steer / brake axes through a per-vehicle
  input model (identified in game: steady-state speed per throttle, turn radius per steer).
- **Boats:** pure pursuit with drift compensation.
- **Aircraft:** trajectory tracking (cross-track + altitude PID) feeding nemesis's `drive_rotary_wing` /
  `drive_fixed_wing` instead of raw goals.

## 3.10 Tactical layer (kept, refined)

From the same voxels: **cover points** along navmesh boundary edges where the solid next to the edge rises to
half-cover (0.9-1.4 m) or full cover (>= 1.6 m), with the cover normal; tagged with the part that provides them, so
a destroyed wall removes its cover points in the same rebuild. **Visibility**: per tile a set of observer points
(cover points + 4 m grid samples, eye heights 1.6 / 1.0 / 0.4 m), visibility between cluster pairs by ray marching
the solid heightfield, stored as sparse bit sets per tile pair within 300 m (computed offline, invalidated by part
tags); exact rays at run time through the same structure (`visible()`). **Vantage / exposure** for nemesis's perches
and flanking derive from those sets.

### 3.10.1 Route diversity and vantage points (added 2026-12-03, the user's request)

Goal: bots do not mob together, take varied routes, and use the map's high ground by role (snipers in towers).
Split as everywhere else: causeway bakes and answers geometry; nemesis decides.

**Lanes (CW11, baked).** Per spawn -> objective pair and per class, k = 3-4 distinct corridors over the abstract
graph: find the best route, add a penalty to its portals, search again, keep a route only if its overlap with the
kept ones stays under a threshold. Stored in `TACT`, tagged by the parts they pass so destruction can open or close a
lane.

**Vantage points (CW11, baked).** Perch candidates are mesh polygons with height advantage over their surroundings:
towers, rooftops, upper-floor windows, ridgelines, reachable on the mesh (ladder links included). Each is scored per
role from the visibility sets:

| Role | Scored on |
|---|---|
| Sniper | Sightline length ~100-300 m onto objectives, lanes and enemy approaches; height advantage; cover at the perch; low exposure (few clusters see it back); an escape route |
| MG overwatch | Shorter range, wide arc over an objective or lane |
| AT ambush | View onto vehicle-class roads, cover, short retreat |

Each perch is tagged with the part it stands on, so a collapsed tower removes it in the same rebuild (CW5).
Run-time query: `vantage_points(area, role, team)`, scores reweighted by the current front (the Rush stage, the
contested flags).

**Anti-mobbing (CW12, nemesis side, on causeway's cost overlays).**
- Objective approach slots per squad (flank left, flank right, direct, overwatch), using nemesis's squad roles and
  influence-map flanking; squads are dealt across the baked lanes. Diversity is per squad; members of a squad stay
  together.
- A decaying crowding overlay: ground on teammates' planned routes costs more for a while, so the next plan picks
  another street or doorway.
- A small per-bot cost jitter from a seeded RNG (replays stay deterministic).
- Death-zone costs from nemesis's learning.
- Local spacing in shared corridors is CW10's ORCA.

**Perch use (CW12).** A sniper / MG / AT bot queries vantage points near the front, reserves one (one bot per perch),
routes there, holds, and relocates after a few kills or when spotted. The baked perches seed nemesis's `PerchRecord`
learning, which then adjusts each map's scores from results.

**Gates (CW14).** Squads sent to one objective use at least 2 distinct lanes; a sniper bot reaches and holds a perch.

## 3.11 Determinism and the 32-bit host

Integer quantisation of all baked geometry (cells), fixed iteration orders, no float-dependent sort keys, no
`HashMap` iteration in outputs, identical results single-threaded and parallel (tiles are independent; outputs
merged in tile order). Run-time crates build for `i686-pc-windows-msvc` and keep resident data small: tiles loaded
with u16 vertices, the tile cache kept compressed and decompressed per rebuild.

## 3.12 What the legacy NavKit / k-navbuild teach (and what not to repeat)

Keep: the BFBC2 readers and exclusion rules (`ExcludeFromPathfinding`, `ForbidPathfinding`, stairs, ladders,
body letters), island pruning from spawns and objectives, the botmeasure gate, BF1943's vehicle / sea / air
designs and transfers. Do not repeat: (1) reproducing a 2008 middleware's byte layout as the goal (DICE parity of
`.hpd` cost months and bought a format nothing but Kynapse reads; the user ruled MP bots are Nemesis); (2) a
0.8 m sample grid with a 0.2 m pass bolted on for detailed sectors - one voxel pipeline at the right resolution
instead; (3) Python-shaped Rust (the bc2-navbuild port keeps Python's float semantics and function shapes, 36k
lines); (4) sampling collision in game (`navsample`); (5) static-only data with destruction left to the runtime's
local obstacle layer.
