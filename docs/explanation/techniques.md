---
title: Techniques
type: explanation
audience: developer
status: current
owner: nav
last-reviewed: 2026-12-12
---
# Techniques

How causeway builds and uses navigation data, component by component, with the parameters it uses. Section numbers
are stable: code comments cite them (`docs/explanation/techniques.md 3.6.1`). Each component has a design section
and an "as built" section that records what the code does and how it was measured. Parameters marked [O] come from
the game's data, [M] from measurements on BFBC2 levels, [D] are derived from DICE's data, and [E] are estimates.
The first engine adapter is the BFBC2 one, so the examples and class tables use BFBC2's vehicles and levels; the
techniques themselves are engine-agnostic ([integration](integration.md) 2.1).

## 3.0 What we take from where

| Source | Licence | What we take |
|---|---|---|
| Recast / Detour / DetourTileCache (Mononen) | zlib | The ideas: span heightfield, walkable filters, compact heightfield, distance field, watershed / monotone / layer regions, contour tracing and simplification, polygon mesh with tiles, detail mesh, BV tree per tile, tile cache layers. **We write our own code**, not a port: the per-span part tags (3.4), integer-only deterministic outputs, Z-up, `forbid(unsafe)`, i686 fit and the chunked format all cut across Recast's data layout, and a line-by-line port would be as much work with none of those. zlib permits reuse; the README credits Recast for the ideas. |
| HPA* (Botea, Mueller, Schaeffer 2004) | paper | The abstract graph over tile borders for long routes and cheap replanning. |
| Hybrid A* (Dolgov, Thrun et al. 2008/2010), Reeds-Shepp (1990), Dubins (1957), Dubins airplane (Chitsaz, LaValle 2007) | papers | Heading-aware vehicle search, analytic expansions, 3-D curves for fixed wing. |
| The maintainer's BF1943 NavKit (`bf1943-tool-suite`: `rsnvhybrid.py` / rsnav's `rsn_hybrid_plan`, `groundnav1943`, `seanav1943`, `airnav1943`, transfers / OFFM) | the maintainer's own code | Direct reuse of designs and parameters: lattice hybrid A* with 16 headings and integer costs, per-class tables (car 4.5 m radius / boat 8 m / tracked pivot), corridor-constrained search, landing zones, launch lanes, take-off / landing lanes, parachute drops, BOARD / ALIGHT transfers. Ported to Rust in causeway. |
| SVO navigation (Brewer, "3D Flight Navigation Using Sparse Voxel Octrees", GDC 2015 / Game AI Pro 3) | talk / book | Considered for air; deferred (3.7). |
| ORCA / RVO2 (van den Berg, Guy, Lin, Manocha 2011) | paper (RVO2 is Apache-2.0) | Local avoidance; our own implementation. |
| Pure pursuit (Coulter 1992), Stanley (Hoffmann et al. 2007) | papers | Path tracking for wheeled / tracked / boats. |
| NavKit / k-navbuild (the suite) | the maintainer's | What to keep: the BFBC2 readers, the exclusion rules, ladders, island pruning, botmeasure. What not to repeat: section 3.12. |

## 3.1 Agent classes and layers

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
runs once per level (measured on BFBC2 levels).

## 3.2 Ground voxel pipeline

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

Parameters (the design values; 3.2.1 lists the values as built):

| | infantry | light / heavy vehicle (shared) |
|---|---|---|
| cell `cs` | **0.2 m** everywhere | 0.6 m (r 1.5 / 2.5 m erode 3 / 5 cells) |
| cell height `ch` | 0.1 m | 0.2 m |
| tile | 128 x 128 cells = 25.6 m | 128 x 128 = 76.8 m |
| min region | 8 m^2 (removes 1 m^2 specks; connected to a link kept) | 20 m^2 |

The 0.2 m choice: Recast's rule of thumb `cs = r / 2 .. r / 3` gives 0.13-0.2 m for r = 0.4 m (DICE's infantry
radius: NavKit's fit puts DICE's nodes 0.35-0.45 m from collision, KYG); DICE's own detailed sectors use 0.2 m
(KYG-DET-1). Foot classes keep a floor when its cell centre is at least `r` from the nearest blocked cell (chamfer
threshold `2 r / cs - 1`, round BOT-PERF-2): with r = 0.4 m that takes 2 cells (0.4 m) each side along a grid axis,
so a 1.0 m opening keeps one cell, and keeps the cells diagonal to an edge cell (Recast's `2 ceil(r / cs)` dropped
them too, which left a 1.3 m doorway in a diagonal wall as a chain of cells touching only at corners: MP_012GR's
objective 3). At 0.25 m cells it would take 2 cells (0.5 m) each side and close a 1.0 m opening. Vehicles keep
Recast's threshold. Limits (review BP3): along an axis the rule keeps centres `r` from the blocked cell only when
`frac(r / cs)` is 0 or over 1/2 (a debug assertion holds foot classes to it; every shipped class is 0.4 / 0.2 m), and
at convex corners (door jambs, pillars) it keeps centres 0.34-0.39 m from the wall, so a body can brush a corner by
about 6 cm. The exact test (a centre at least `r` from every blocked cell's boundary) was tried: it closes turned
doorways under 1.38-1.42 m and cut MP_012GR's objectives 0 and 3 off again, because the rasteriser blocks a whole
cell for any overlap and the wall may lie anywhere in it. Measuring to the true wall needs the obstacle's extent
inside each cell from the rasteriser (follow-up CW-SUBCELL-1). Measurements on BFBC2 levels found 0.2 m everywhere at 1-2.3 s per level for the
first stages (4 threads), so a coarser infantry grid buys nothing worth the lost openings.

### 3.2.1 As built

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
- **Postures:** one polygon flag (stand >= 1.8 m, crouch >= 1.2 m, prone >= 0.6 m; the prone height is a build
  constant, and only classes flagged as able to lie prone get prone areas: the Bad Company games have no prone, and a
  0.7 m crawlspace under MP_012GR's objective 0 slab took bots' snaps as a prone island, round BOT-PERF-2). Regions never cross a change of (area, posture, part), so polygons are uniform.
- **Water:** water surfaces are marker spans in the cache; a floor under more than the wading / fording depth is
  removed before erosion (so agents keep their radius from deep water), shallower water is area 3.
- **Regions:** watershed only; the layer partition's guarantee (no region holds two floors of one column) is the
  merge rule, so stacked floors stay apart. The distance field is blurred (Recast's box blur). Recast's "single
  shared edge" merge test is not used; holes are spliced into outlines instead.
- **Detail** (round CW14; `pipeline/detail.rs`): edges first, then inside, with Lawson flips after every
  insertion. An edge is sampled at the lattice points on it (every 3 cells or more), in a fixed direction, and
  simplified Douglas-Peucker style to one cell height, so the two polygons of a shared edge and the two sides of a tile
  portal add the same points. Interior samples (every 6 cells) are inserted worst first, including those lying on a
  triangle side (which split both triangles beside it); budget 249 per polygon (the u8 index). Before CW14 edges were
  not sampled, samples on a side were skipped and nothing was flipped: a square polygon's fan diagonal, which runs
  through the sample lattice, stayed a straight line across `t_tactics`' 6 m mound, 3.0 m under the ground (the ~2 m
  steps CW12 saw between polygons); now 0.38 m at worst (`tests/detail_heights.rs`). What is left: an edge whose cell
  offsets are coprime has no lattice point on it and takes no samples (detail vertices are whole cells; a format
  change would lift it).
- **Climb** is rounded **up** to whole cell heights (CW14): DICE's 0.28 m infantry step read as 0.2 m at 0.1 m cells,
  so a 0.28 m door threshold closed a barrack holding an M-COM on Valparaiso.
- **Links:** authored ladders / jumps / drops / doors (foot only); breach links per non-ruin part as in 3.4, with
  the part at least max(1 m, 2 r) wide. Generated jump links (BOT-PERF-2, classes with `jump_mm`, BFBC2's
  `JumpHeight` 0.95 m; BFBC2 has no vault) cross at most 2 r + 1.2 m of low obstacles straight along x or y between
  two kept regions the tile does not join. Each direction is judged alone: the highest top and the far floor at
  most the jump (rounded up, as climb) above the take-off, the drop from that top at most 2 m; standing room above
  both floors and every crossed top. A landing past the tile's edge (in the border strip, where erosion eats the
  window's edge) must still be a floor the compact heightfield keeps: no ledge, not steep, standing room (read from
  bare solid tops, such landings fell on steep terrain and ledges no polygon covers: MP_012GR 89 -> 73 dead jump
  links, MP_005 68 -> 53). Never in the window's outermost ring (every floor there reads as a ledge), and only on a
  stretch of floor that reaches past the window or holds the smallest region, as the far tile keeps it (review BP3
  NIT4; MP_012GR 73 -> 50, MP_005 53 -> 28 dead; the rest end on steep map-edge terrain and specks the far tile's
  erosion leaves under the smallest region).
  Legal both ways: one two-way link; one way: a one-way link. Generated
  drop-only links off ledges with no obstacle are not built.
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

## 3.3 Long routes: HPA* over tiles

A two-level graph per class: abstract nodes on each tile's border portals (merged per portal span), intra-tile edges
with exact costs from a local A* inside the tile. Queries search the abstract graph between the start and goal
tiles, then refine leg by leg (only the tiles on the route are searched at polygon level). A rebuilt tile
recomputes only its own intra-tile edges, so a destroyed wall costs one tile's rebuild plus a few dozen local
searches, not a global re-bake. Polygon-level search is A* with a deterministic tie-break (f, then g, then poly
id), costs in integer millimetres, and the funnel for string pulling. D* Lite was considered for replanning and
rejected: per-agent search state for up to 64 agents and frequent goal changes costs more than an HPA* re-query,
which is sub-millisecond on the abstract graph.

### 3.3.1 As built: run-time queries and HPA*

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

## 3.4 Destruction: per-part tags

**What the data says (BFBC2 measurements; the suite's spec, DSTR-*):** BFBC2 destruction is per *part*: 599 destructible blueprints, 1-107
parts each, almost every part has two states (intact, then gone: 2,720 of 3,135 parts; 64 have three), and objects
collapse into a `ruin` / `ruin_downed` part when 75 % of their parts are gone. Most static model-group members are
destructible (80 %). A level holds hundreds to thousands of destructible instances.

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

Expected rebuild cost per tile: the measured per-tile pass time without the rasterisation, run on the host's worker
under a per-tick budget, at most a few tiles per explosion.

### 3.4.1 As built

- **Which tiles are cached:** only tiles that can change. A fine (infantry) tile is cached when any span in its
  grid (tile plus border) carries a part. The vehicle classes share infantry's rasterisation and get a *coarse*
  record for each of their tiles whose window touches a cached fine tile: the downsampling window with every
  state's spans (exact duplicates dropped), from which the rebuild downsamples exactly as the bake does. Every
  other tile is static and has no cache. MP_005 (Port Valdez): 3,444 rasterised tiles, 398 cache records (254
  fine, 72 light, 72 heavy); the file went from 313.5 MB to 25.9 MB (cache 302.7 MB -> 14.9 MB stored, 59.2 MB
  raw).
- **Payload v2** ([file formats](../reference/file-formats.md) 6.3.2): spans as predicted delta streams before `CWLZ1` (about 4x smaller than v1 +
  `CWLZ1` on the same records). The ~6 MB target was not reached: the v2 streams' order-0 entropy is about 8.4 MB,
  so only an entropy coder (a range coder) would get there; left as a later decision.
- **Breach links** are placed by the bake and by the rebuild from the same candidates (`BRCH`, [file formats](../reference/file-formats.md) 6.3.6) and
  the tile's compact heightfields for the current and the all-open states, so a rebuilt tile's breach links equal
  a fresh bake's (a destroyed part whose centre stays unwalkable keeps its link).
- **Blockers** are carved in the compact stage after erosion: a floor whose cell centre lies inside the blocker
  grown by the class radius, and whose standing space meets the blocker's height range, becomes not walkable.
  Only cached tiles can be carved (`Invalidation::uncached` lists the rest for steering).
- **Craters: none.** Research on the BFBC2 host showed BFBC2's craters are visual only; no crater event, no patches.
- **Gates** (tests `dynamic.rs` on the corpus, `cwtool dynbench` on MP_005): a wall part, a house collapse and a
  bridge part rebuild to tiles identical to a fresh bake (polygons, links, breach links, abstract graph); every
  wall state combination tested rebuilds like the bake; repairing returns the baked world.

## 3.5 Doors, gates and lifts

A door is an off-mesh `Door { id }` link plus a swept volume carved like a dynamic blocker when closed. BFBC2's
levels have essentially no openable doors (a count of door-named objects: doorways are holes, door leaves are
destructible parts), so this is generic machinery for other engines and WW2 maps, not a BFBC2 priority.

## 3.6 Ground vehicles and boats

- **Long range:** the class layer's navmesh + HPA* gives a corridor (a polygon chain).
- **Short range:** a **lattice hybrid A*** inside the corridor, a Rust port of the maintainer's `rsnvhybrid` /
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
  (BFBC2 levels have one sea level plus small ponds / rivers) is separate water bodies.
- **Speed profiles:** each corridor point gets a speed limit from curvature (v^2 / R <= lateral grip) and slope.

### 3.6.1 As built: ground vehicle planning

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
- **Speed profile:** v_max (v_reverse when backing), lateral limit v^2 |k| <= lateral, DICE's turning radius at
  speed |k| <= 1 / r(v) (the highest speed in [0, top] where it holds, `VehicleSpec::max_speed_for_curvature`; CW-RE2),
  slope factor 1 up to the
  slope grip minimum falling to `slope_min_factor` at the grip maximum, stops at cusps and pivots, then forward
  (accel) and backward (decel) passes; each point gets its speed and time (pivots at `pivot_rate` rad/s).
- **Class table (DICE data where it exists):** from the prepared levels' `Objects/Vehicles/Land/*` data:
  SlopeGripMin / Max (wheeled 20 / 35 deg, quad 20 / 45, tracked 30 / 45) are DICE's and used as the slope band.
  Wheel spans (HMMWV 3.67 m, quad 1.69 m, M1A2 7.30 m, T-90 6.76 m, M3A3 5.73 m, BMD-3 5.11 m) set the body reach
  per preset (jeep 0.8 m, quad 0, tank 1.6 m, APC 0.8 m beyond the class clearance radius). DICE has no turning
  radius or top speed field; round CW-RE2 derived what the engine computes from the stored fields ([D]; BFBC2Game.exe
  PC build 795745, addresses only; `_rounds/cwre2/results.json` has every vehicle):
  - *Steering* [D]: wheels with `SteeringType` 1 turn `pi x yaw input x S(|v| km/h)` radians, S the
    `SteeringSensitivity` table (linear, clamped to +-0.5, 1 if empty; 0xAE34D0, 0xAE62D0, steer setter 0xAD5210 /
    0xACD7F0): the unit is half-turns (HMMWV 0.25 = 45 deg). Kinematic radius of the vehicle's centre
    `hypot(L / tan(steer), L / 2)` at 10 km/h: HMMWV 4.10 m, Vodnik 4.57, Cobra 4.29, CAV 4.16, quad 3.25 (its table
    rises with speed: 0.1 at 0, 0.2 at 22 km/h).
  - *Turning radius is a function of speed* [D] (decided 2026-12-03): each wheeled class carries r(v), a small
    piecewise-linear table sampled at DICE's table speeds (`VehicleSpec::turn_radius`, the widest member at each
    point). Jeep: 4.57 m to 15 km/h, 5.75 m at 30-55, 6.06 at 58, 7.02 at 66, 7.31 at 68-75, 8.86 at 90 (CAV the
    widest from 30 km/h). Quad: 5.26 m at 0, 3.95 at 5, 3.42 at 8, 3.25 at 10, 2.47 at 22-45, 2.79 at 50, 3.42 from 55
    km/h: it turns tighter when moving. The lattice keeps the low-speed minimum (jeep 4.6 m; quad 3.3 m = r(10 km/h),
    since its 2.47 m minimum needs 22-45 km/h where the lateral limit forbids it); the speed profile caps the speed
    where a curve is tighter than r(v) (tests: the jeep slows on a 4.8 m curve it takes at walking speed; the quad
    slows on a 3.0 m curve). Tracked, boat and `car` have no table.
  - *Slope* [D]: drive force x `(1 - clamp((slope - Min) / (Max - Min)))^SlopeGripExponent` (0xAE5620), exponent 1
    on every MP vehicle: `slope_min_factor` 0.
  - *Tracked* turning is a torque, zero at a yaw rate of `2 / TrackedTurnSpeedLimit` (0xAE63A0): M1A2 1.21 rad/s,
    T-90 1.00, M3A3 1.00, BMD-3 1.11; a ceiling for `pivot_rate`, not the rate reached.
  - *Speed bounds* [D]: engine rpm = driven wheels' `|w| x 60 / 2 pi x gear x DiffGearRatio x
    TransmissionEfficiency` (0xAEDFD0), clamped to `RpmMax` (0xAD89A0); the automatic gearbox keeps gear g up to
    `ForwardGearSpeeds[g - 1]` km/h (0xAE4E80). Wheeled vehicles keep 3-6 % of their peak torque at `RpmMax`, so the
    speed there bounds the top speed: HMMWV 46.8 m/s forward, 10.9 reverse; Vodnik / Cobra 54.1 / 12.6; CAV 49.0 /
    6.1; quad 33.5 / 11.2. Tracked vehicles keep 54-59 %, so their 15.5-17.0 m/s is no bound.
  - Still [E], to be measured in game by CW13 (measurement was chosen over re-simulating DICE's wheel model):
    top speeds, accelerations, braking, lateral limits, pivot rates.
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

### 3.6.2 As built: the step fix, the water layer, boats, water transitions

**Step rounding (CW6's finding), root cause and fix.** A coarse class reads the infantry cache: each fine span
(0.1 m cell heights, tops already rounded up once by the rasteriser) was re-quantised outward to the class's 0.2 m
cell height, and the climb was rounded down to whole coarse cells (0.35 m -> 1 cell = 0.2 m). A kerb whose fine top
came out at 0.3 m (0.2 m plus rasterisation noise) became 0.4 m = 2 cells > 1: two roundings in the same direction plus
a floored limit. Now the field keeps each span's fine bottom and top beside the coarse ones (`FieldSpan::bot_f` /
`top_f`), the compact heightfield keeps the floor's fine height (`CSpan::yf`), and every climb test (column merge,
low-hanging obstacles, ledges, the spread test, neighbour connections) and the coarse classes' gradient slope check
compare fine heights against `climb_f = step / fine cell height` (0.35 m -> 3 fine cells; rounded up since CW14,
0.35 m -> 4). The step a vehicle sees is
the true step within one fine cell height (0.1 m). Coarse cache records (CW5) keep the fine heights too
(`height_div`, [file formats](../reference/file-formats.md) 6.3.2), so a run-time rebuild sees the same. For a class that rasterises itself (infantry)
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

**`WATR`** ([file formats](../reference/file-formats.md) 6.3.8) adds what the tiles do not hold: per boat class the draft, band, shallow limit, shore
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
less the 2.5 m class radius]; 25 m/s forward and 5.5 m/s reverse [E]: CW-RE2 found the PBL's water jet uncapped
(`MaxVelocity` 0) and its `ForwardGearSpeeds` 20 / 60 / 90 km/h are shift points, not a top speed (the PWC's 80 km/h
cap is DICE's only boat speed), so 25 m/s sits at the last shift point; acceleration 3, braking 4, lateral 4 m/s^2
[E]; steering is a turnable jet nozzle (yaw x -45 deg) plus the hull's `NonEngineSteer` 45 between 45 and 70 km/h,
from which no turning radius derives, so no r(v) table; draft not stored either (`HullFloatPhysicsData.Depth` 0 on
the PBL), so the class's draft stays [E]) and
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

## 3.7 Air: a 2.5-D flight field

**Overturned: a sparse voxel octree is not the first tool for BFBC2.** SVO pays when obstacles float in free space
in every direction (space stations, caves, forests of overhangs). On BFBC2's levels every obstacle is attached to
the ground: terrain, buildings, cranes, towers, trees, with a few overhangs (bridges, hangars, harbour cranes) that
aircraft must not fly *under* anyway. Measurements on BFBC2 levels show that stacked open space (columns with more than one span) is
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

### 3.7.1 As built: the air layer

`causeway_build::air` (`field.rs`, `sites.rs`, `measure.rs`) bakes the `AIRF` chunk ([file formats](../reference/file-formats.md) 6.3.7);
`causeway_runtime::air` (`field.rs`, `heli.rs`, `dubins3.rs`, `plane.rs`, `links.rs`) plans on it. Tests in
`causeway-format/tests/air.rs` and `causeway-build/tests/air.rs` over the air scenes of `causeway_build::acorpus`
(`air_valley`: beach, a ridge with a pass, a ravine, a 70 m tower, a bridge, a hangar roof, a helipad, an airstrip
with an aeroplane spawner, spawns and objectives for two teams; `air_open`: no sites, no infantry); goldens in
`goldens/air.txt` (recorded on x86_64, checked on i686); timings with `cwabench`.

- **Flight field (per air class, on its own grid):** every scene triangle (terrain, collision, water surface) is
  clipped to each cell square (Sutherland-Hodgman) and the clipped polygon's highest corner kept; heights rounded
  *up* to a 100 mm quantum. The top is grown by the clearance radius (a disc as per-row sliding-window maxima),
  raised by the vertical clearance, and held at or above the base floor (sea level + sea clearance, or the
  clearance over the lowest solid). Tiles whose cells are all empty are not stored. Rows are baked in parallel;
  the bytes are the same for any thread count (tested; MP_005 1 vs 4 threads identical).
- **Class parameters:** rotary wing: 2 m cells, clearance radius max(class radius, 10 m) [E], vertical 5 m [E],
  margin 300 m [B: BF1943 airnav], sea clearance 5 m, ceiling 200 m over the highest top [E]. Fixed wing: 4 m
  cells, 25 m / 10 m [B], margin 600 m [B], sea clearance 30 m, ceiling + 600 m. DICE stores no helicopter speed,
  climb or turn rate (round CW-RE2): helicopter speeds and clearances are estimates [E], the pilot heights and the
  tail-rotor fade are DICE's [D] (below); BFBC2 has no fixed wing, so the aeroplane is
  BF1943's (turn radius 150 m, climb 0.12 m/m, cruise 60 m [B]; 36.1 m/s, flight-path angle 0.2 [E]).
- **Spots, lanes, drops:** helipad / deck / airstrip sites first, then a 16 m lattice of open ground (top flat
  within 1 m over a 15 m radius, not water) with greedy 60 m spacing. Lanes: airnav1943's `choose_lane` ported
  (take-off run 120 m, length and start candidates, centre line clear 40 m past and 2 m across, rise 0.5 m, wing
  half-span 6 m, lift-off at 85 m, support drop 3.5 m, climb-out 300 m, approach 400 m); a take-off and a landing
  lane per airstrip / deck site or spawner of the class; without one, an air entry per team (outside the field on
  the team's side, heading to the centre). Drops: every objective plus each team's spawn nearest its centroid
  (radius 30 m, exit 30 m over the ground for helicopters, 60 m for aeroplanes [E]).
- **Helicopter A*:** state (8 m block, altitude level over the block's floor). Levels: every 10 m up to 230 m in
  transit; under threat every 5 m up to 20 m, then every 10 m (nap of the earth: a few metres decide whether a
  ridge masks the aircraft). Moves: one level up or down in place; to each of 8 neighbours at level -1 / 0 / +1 or
  the lowest level holding the current altitude, valid when the move's mid height clears the floors of the blocks
  it touches (both side blocks on diagonals). Integer costs: horizontal millimetres x (1000 + band cost x
  |height - preferred height| / 10 m + exposure) / 1000, climb 2.0 and descent 0.5 per vertical millimetre.
  **Threat knob:** threatened prefers the floor with band cost 250 per mille and heuristic weight 1.1 (close to the
  optimum, so the route really takes the cover; expansion cap 800 k); transit prefers 50 m (DICE's
  `EvasiveAltitude` [D]) with 60 per mille and weight 1.5 (cap 200 k). The weight 1.5 was measured on MP_005 (50
  routes, uniform 10 m levels): 1.0 gave a median of 13.4 ms, p95 107 ms and 2 routes over the cap; 1.5 gave
  0.44 ms / 10.6 ms / 0 failures; 2.0 0.21 ms / 1.5 ms but threatened routes rose from 11 m to 21 m over the floor.
  Under threat with the fine levels, weights 1.1 / 1.2 / 1.3 gave on MP_005 a median of 20 / 7.9 / 4.0 ms and
  9.0 / 10.5 / 11.4 m over the floor; on MP_006 all three left long routes over a 200 k cap, hence the separate
  threatened cap. **Exposure hook:** `HeliPlanner::with_exposure(&dyn Exposure)`: `Exposure::cost_per_mille(p)` is
  charged per metre flown into a block at a level (memoised per state), and string pulling keeps no shortcut more
  exposed than the points it replaces; CW9 / CW11 plug their known AA / launcher / tank positions in here.
  `MaskedThreats` is the simple model: each `ThreatSite` (eye point, range, cost) sees a point when the straight
  line clears the field's solid tops, sampled every field cell. Tested on `air_valley`: a launcher east of the
  ridge, a threatened route north along the ridge's east foot is in sight at every sample without the hook; with
  it the plan goes round behind the ridge (longer, higher, in sight at 18 % of its samples). Time-sliced
  (`HeliPlanner::step(budget)`; any budget split gives the same plan). Smoothing: string pulling against the fine
  floor, a shortcut taken only if it stays no higher over the floor than the search's points it replaces plus one
  level spacing (5 m under threat, 10 m in transit; else a threatened route would bridge valleys and match transit),
  then a centripetal Catmull-Rom spline sampled every 4 m, samples raised onto the floor (a span that still cuts the
  floor is flown straight). Start or goal below the floor = vertical take-off / landing (`TakeOff`, `Hover`, `Land`
  points). **DICE pilot values [D]** (round CW-RE2, AI `HelicopterControlConstantData` and the tail-rotor engines):
  `attack_point` hovers at `AttackHeight` 55 m over a target; point times include the yaw change at the tail
  rotor's authority, which fades linearly to 30 % (`HorisontalMinEffectMod`) at 95 km/h (yaw rate 1 rad/s at full
  authority [E]).
- **Hybrid flight (round CW8b, `causeway_runtime::air::hybrid`):** transit height where it is safe,
  nap-of-the-earth only near threats, refined while flying. (1) `ThreatZones::new(field, threats, cruise, spec)`:
  each `ThreatSite` (eye point, weapon range, cost per metre seen) gets a cached shadow map, the lowest height it
  sees on an 8 m grid over its range (the `MaskedThreats` line-of-sight rule, one ray per node), behind the
  planner's `Exposure` hook. (2) `HybridPlanner::new` plans the transit route at once (weight 1.5, 50 m): the first
  plan. (3) The transit points a threat sees, widened by 150 m along the route each way and merged when less than
  400 m apart, are the stretches; each is planned again threatened (5 m levels, weight 1.1, exposure as a cost)
  from the transit point before it to the one after, so the helicopter descends before the zone edge and climbs
  once clear; over the expansion cap it is tried once more at weight 1.5, then flown at transit height. (4) Inside
  a stretch the preferred height is graded (`PreferredHeight` hook): the floor within a threat's range, rising
  linearly to 50 m over 200 m beyond it, and the floor between two zones whose edges are less than 400 m apart
  (no yo-yo). (5) `points()` is flyable at any time (unrefined stretches fly the transit route);
  `step(layer, budget)` refines the stretches in route order, the same route for any budget split;
  `urgent(progress_m)` says when the next unrefined stretch is less than 600 m ahead; `update_threats` re-plans
  only the stretches whose range or nearby threats changed. Distances [E]. Tests (`tests/hybrid.rs`, goldens
  `goldens/hybrid.txt`): a route past the ridge's pass in a launcher's sight descends before it, is in sight at
  under a fifth of its points, and is back at transit height at both ends; a route far from threats is the
  transit route; two beach launchers whose zones nearly touch give one stretch flown below 15 m between them;
  budgets 1, 37 and 1000 give the same route; a moved threat re-plans only its stretch.
  **Measured** (`cwabench --hybrid`, 50 random routes, 1-3 synthetic threats 80 m beside the transit route, eye
  3 m over the solid top; the pure threatened plan with the same exposure for comparison):

  | level, range, exposure | zones built | first plan median / p95 | refinement median / p95 | height inside ranges, hybrid / pure | outside | pure threatened median / p95 (failed) |
  |---|---|---|---|---|---|---|
  | MP_005, 400 m, 4000 | 27 ms | 0.42 / 1.7 ms | 646 ms / 11.4 s | 17.7 / 17.1 m | 52 m | 492 ms / 4.1 s (6) |
  | MP_006, 400 m, 4000 | 43 ms | 1.3 / 39 ms | 824 ms / 10.5 s | 15.9 / 11.1 m | 50 m | 766 ms / 2.9 s (4) |
  | MP_005, 400 m, 1000 | | 0.28 / 1.1 ms | 182 ms / 1.7 s | 17.7 / 16.8 m | 52 m | 165 ms / 1.6 s (0) |
  | MP_006, 400 m, 1000 | | 0.75 / 20 ms | 402 ms / 1.7 s | 15.5 / 11.2 m | 50 m | 430 ms / 1.5 s (0) |
  | MP_005, 200 m, 4000 | 5 ms | 0.47 / 2.2 ms | 130 ms / 826 ms | 23.5 / 19.4 m | 54 m | 142 ms / 694 ms (0) |
  | MP_006, 200 m, 4000 | 3 ms | 0.83 / 18 ms | 96 ms / 663 ms | 11.5 / 8.4 m | 50 m | 166 ms / 888 ms (0) |

  Heights are per-route means over the floor (medians over routes): inside a threat's range, and outside its range
  plus the ramp. Compared with CW8's pure threatened flight (median 10 / 72 ms on MP_005 / MP_006, threats as
  height only) the hybrid flies the first plan in about a millisecond and stays at transit height away from the
  threats; the refinement costs about what a threatened plan with the same exposure costs, since on these levels
  a 400 m threat beside an 800 m route covers most of it (one stretch per route). The exposure cost is the lever:
  4000 (a seen metre costs five) leaves the heuristic weak and long stretches over the cap; 1000 keeps the masking
  at a quarter of the time.
- **Fixed wing:** a cruise surface on 64 m blocks (the floor's block maximum + 60 m, climb-limited to 0.12 m/m by
  exact max-propagation from the highest blocks, BF1943 airnav's envelope), A* over 8 + 8 knight moves, string
  pulling, then a **Dubins-airplane** chain: a 2-D Dubins curve with a constant flight-path angle, whole helical
  turns added at the start (climb) or end (descent) when the height change is beyond the angle's reach (the
  high-altitude case of Chitsaz and LaValle). The medium-altitude case and radius stretching are not implemented:
  paths are feasible and at most one turn longer than the optimum. A curve under the floor lifts its end (up to 4
  times), then a midpoint is put back; remaining violations are counted (0 on MP_005 / MP_006). Take-off: roll,
  `TakeOff`, climb-out (`Approach`); landing: `Approach` to the lane's outer point, touchdown, roll-out; an attack
  run ends on a given heading; loiter = a circle of the turn radius sampled every 10 m.
- **Links to the ground:** `parachute_links` snaps each drop zone onto the foot class's mesh (`LinkStart` in the
  air, `LinkEnd` on the mesh, link kind 6 `parachute`; `ParachuteLink::then` prepends them to the ground leg);
  `parachute_at` jumps from any point with a drift cone of 0.3 m per metre of fall (none over water); descent 5 m/s
  [E]. `pickup_points`: landing spots with the infantry mesh within reach.
- **Measured (release, one thread unless said):** MP_005 (helicopter class from the scene, the aeroplane added
  with `--add-plane`): air bake 1.3-1.7 s (helicopter alone 874 ms, 284 ms on 4 threads), `AIRF` 4.0 MB (311
  tiles, 1.82 M cells, 97 spots, 2 air entries, 10 drops); helicopter layer 6 ms; aeroplane layer 3 ms, 50 / 50,
  median 0.22 ms, p95 0.64 ms. MP_006: air bake 2.3 s, `AIRF` 5.9 MB; aeroplane median 0.48 ms, p95 1.6 ms.
  Helicopter, 50 random routes each (25 threatened, 25 transit), all planned:

  | level | threatened median / p95 / max | transit median / p95 / max | mean height over the floor, threatened / transit |
  |---|---|---|---|
  | MP_005 | 10.2 / 286 / 426 ms | 0.26 / 2.3 / 7.6 ms | 8.7 / 26.5 m (median) |
  | MP_006 | 72 / 631 / 2,506 ms | 0.98 / 12 / 60 ms | 9.7 / 28.1 m (median) |

  Before the fine levels (uniform 10 m levels, weight 1.5 for both) threatened routes flew 15 m (MP_005) and 17 m
  (MP_006) over the floor at a plan median of 0.7 / 4.3 ms. The long threatened searches are the price of the
  terrain masking: a host runs them time-sliced over frames. Full `cwtool bake` of MP_005 with
  the air layer, 4 threads: 37.6 s, 317 MB.
- **SVO decision: not needed.** `measure_overhangs_scene` counts, over the finest ground rasterisation (the scene
  rasterised again tile by tile, the spans the pre-CW5 tile cache held for every tile; the numbers below were taken
  from those full caches), columns with a gap of at least
  2 m between solids, cells where such a gap is a flyable passage (the class height + twice the vertical
  clearance) and what survives eroding those cells by the clearance radius. MP_005: helicopter 3,312 of 495 k cells
  overhang (0.67 %), 43 passage cells, **0 usable**; aeroplane 729 / 2 / 0. MP_006: helicopter 5,706 / 712 / 0,
  aeroplane 1,205 / 11 / 0. Every under-space is narrower than the clearance disc, so the 2.5-D field loses no
  route on these levels; an SVO stays deferred behind the same layer for a level that measures otherwise.

## 3.8 The multimodal graph and planner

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
- **Seamless transitions** are the leg executor's job ([integration](integration.md) 2.4): the infantry leg ends at the seat entry with
  the vehicle's heading known, the executor emits `SeatCommand::Mount`, waits for `IN_VEHICLE` (timeout -> replan
  without that vehicle), then starts the vehicle leg with its controller; dismount emits `Dismount` at the stop
  point and the infantry leg starts from the seat's exit point (snapped to the infantry mesh).

### 3.8.1 As built: the multimodal planner

`causeway_runtime::multimodal` (new module; the air, water, vehicle and HPA modules are used, not changed, apart from
a few `pub(crate)` accessors in `hpa`, a shared `path_from` and `VehiclePlanner::with_corridor`).

- **Inputs** (engine-agnostic): `PlanRequest { agent, start, goal, now_ms, vehicles, options }`. `Agent` has an id,
  a team, its foot class, `may_drive`, `may_pilot` and a mode mask. `Vehicle` is the host's view: id, class,
  `VehicleKind` (`Ground(VehicleSpec)`, `Boat(VehicleSpec)`, `Heli(HeliSpec)`, `Plane(PlaneSpec)`), team (0 =
  anyone), pose, velocity, alive, and seats (`SeatInfo`: index, role driver / gunner / passenger, entry and exit in
  the vehicle frame, entry radius, occupant, parachute). `MmEnv` holds the air classes' fields and layers
  (`AirSet::load`, once per world) and the danger model.
- **Start in any mode** (`Start`): on foot; in a vehicle seat (driving on or riding); swimming (multi-source: the
  nearest foot point within `swim_reach` and every beach / dock land point in reach, each at its swim time);
  falling (CW8's `parachute_at`, else the ground below, or a splash and a swim); in a destroyed vehicle (bail out
  by its domain: aircraft -> parachute or fall, boat -> swim, ground -> step out where it stands). The plan then
  starts with that `Swim` / `Parachute` / dismount leg.
- **Graph.** The state is (node, mode). Modes: 0 on foot, `1 + 2i` driving vehicle `i`, `2 + 2i` riding in it.
  Nodes are the abstract vertices (CW3 `HPA0`) of the foot class and of every ground / boat class a usable vehicle
  has, plus **transition points** placed per request: the start(s) and the goal; per vehicle a **board point** (the
  chosen seat's entry at the vehicle's predicted pose: constant velocity for the agent's walking time, capped at
  `predict_max_s`; a boat off the foot mesh falls back to the nearest `WATR` board link within 15 m) and the
  vehicle's own point; **stop points** on each ground layer (nearest to the goal within `dismount_reach`, rings of
  8 at 12 m and 30 m around it, and beside other vehicles' board points), each paired with the foot point beside
  it; the boat layers' `WATR` beach and dock links, **re-snapped onto the live layers** (a destroyed pier's dock
  drops out); for aircraft, **flights** straight from the aircraft's point to foot points: helicopter landing spots
  with foot ground within `pickup_reach`, parachute drop zones and a jump over the goal (when the seat has a
  parachute), an aeroplane's take-off lane (starting within 60 m; none needed in the air) then landing lanes or
  jumps. Ladders, jump-ups, drops, doors and breach links are off-mesh links inside the foot layer (their costs are
  in the abstract graph; a refined foot leg lists them as actions).
- **Attachments**, lazily: a point's first expansion runs one Dijkstra inside its tile (to the tile's abstract
  vertices and the other targets there; a layer without `HPA0` searches its whole mesh); a target point's reverse
  costs are computed when a vertex of its tile is first expanded. The search's work counts these polygon
  expansions.
- **Costs** (integer ms; `cost = time x time_weight + danger`): edges take the abstract cost (mm-equivalents under
  the class's `AreaCosts`) over the mode's speed (the foot class's speed; vehicles cruise at `cruise_permille` of
  `v_max`); a vehicle pays a **speed dip at every corner**: the largest fillet `r` that fits the two halves caps the
  speed at `min(r(v)-limited speed, sqrt(lateral x r))` (CW-RE2's turning radius by speed), costing
  `(V - v_c)^2 / 2V x (1/accel + 1/decel)`; starting and stopping add `V / 2a` and `V / 2d`; mount 2 s, dismount
  1.5 s, helicopter take-off 8 s and landing 10 s, waiting for a driver [E]. **Danger** (`Danger::cost_per_mille(mode,
  p)`) is sampled every `danger_step_m` along an edge (cached per edge) and integrated over the edge's time, weighted
  per mode (`danger_weight`); `use_danger = false` charges none. Helicopter flights are costed at 10 m over the floor
  with danger on, at `cruise_m` without.
- **Search**: A* (priority `(f, g, key)`, FNV maps, no hash-order dependence), heuristic the straight distance at the
  fastest usable speed; `MmPlanner::step(world, budget)` is time-sliced (a budget split gives the same plan; a world
  epoch change between steps restarts it); `max_work` (4 M) caps a request. Reservations are read once, at `new`.
- **Seats**: a seat is usable when free (or the agent's own) and not held by another agent's live reservation; the
  vehicle's team is 0 or the agent's; `may_drive` / `may_pilot`. **Riding needs a driver**: the driver's seat
  occupied by someone else, or reserved by another agent with an ETA; the passenger waits `max(0, eta - arrival)`
  (at most `max_wait_s`, 45 s).
- **Output** (`MmPlan`, the contract for CW12's leg executor): `legs` in order, each a `Leg { mode, class, vehicle,
  seat, role, start, end, route (abstract points), tiles (crossed), enter, exit (Action), t_start, eta (s after
  now), danger (weighted s, the entering transition included), end_yaw, geometry, actions }`; consecutive legs share
  the transition (`legs[i].exit == legs[i + 1].enter`). `Action`s: `Board { vehicle, seat, role, wait_s }`,
  `Dismount`, `Beach { link }` / `Dock { link }` (`WATR` link index), `TakeOff { lane }`, `Land { spot | lane }`,
  `Parachute { vehicle, drop }`, `Swim`, and inside foot legs `Ladder` / `JumpUp` / `Drop` / `Breach` / `Door` with the
  waypoint index. Flights carry their take-off as `actions[0]`. Plus `claims` (seats to reserve: ETA and a deadline
  of ETA + max(10 s, half the travel time)), `meets` (where each boarded vehicle is expected), the tiles' version
  stamp, `eta`, `cost`, `danger`, `work`.
- **Refinement** (`Refine::First` by default; `LegRefiner` for the rest, time-sliced like the search): foot legs as a
  CW3 corridor searched **inside the tiles the route chose** (so a sheltered flank stays a flank; anywhere if that
  fails), vehicles and boats as the CW6 / CW7 first window on that corridor (`with_corridor`), helicopters as a CW8
  flight (threatened with the danger as its `Exposure` when danger is on, else transit), aeroplanes as CW8 take-off,
  then a landing or a Dubins-airplane flight to the jump; swims and falls as two points. A failed refinement returns
  the route as points (replan from there).
- **Reservations** (`Reservations`): every seat exclusive, one seat per agent, deadlines, arbitration by (request
  time, agent id) whatever the filing order (`reserve_batch`), occupancy reports (`occupied`), `vehicle_gone`, losses
  reported through `take_lost`. `MmPlan::reserve` files a plan's claims.
- **Replanning** (`MmPlan::check(world, vehicles, reservations, agent, now, moved_m)` -> `Replan`): `TilesChanged`
  (the stamp), `VehicleGone` (missing or destroyed), `SeatTaken`, `ReservationLost`, `VehicleMoved` (farther than
  `moved_m` from where the plan expects it now). The host then plans again from wherever the agent is, in any mode.
- **Danger plugs** (`danger.rs`): `trait Danger`; `ExposureDanger` wraps CW8's `Exposure` for the air modes,
  `ModeExposure` hands a `Danger` to `HeliPlanner::with_exposure`; `ZoneDanger` (boxes / circles per mode, masked by a
  flight field's tops) is the test and benchmark model. CW11's exposure overlay and nemesis's influence data (through
  CW12) implement `Danger`.
- **Tests** (`tests/multimodal.rs`, scene `mm_coast` in `mcorpus`, plus `air_valley` and `destructible_bridge`):
  walk -> jeep -> drive -> dismount -> walk; danger on picks jeep -> boat round the exposed stretch -> beach (walk ->
  boat -> beach without the jeep), danger off the road; helicopter pickup (seated pilot, passenger) and drop; no
  pilot, no ride; aeroplane take-off and jump, refined; bail-outs (shot-down helicopter, falling, sunk boat,
  swimming, destroyed jeep, still driving); reservations and every `Replan`; a destroyed bridge deck ->
  `TilesChanged`; budgets 1 / 7 / 64 / 1000 give the plan of one call; goldens `goldens/multimodal.txt` (x86_64 =
  i686).
- **Benchmarks** (`cwmbench`, release, 50 random queries 100 m+ apart on the foot class's largest island, every
  spawner vehicle of the scene, `Refine::First`; this machine, 2026-12-04):

  | level | vehicles | plan median / p95 / max | work median | modes used (plans) |
  |---|---|---|---|---|
  | MP_004 | 9 boats, 8 ground, 6 helicopters | 7.6 / 11.2 / 14.0 ms (an earlier run: 12.2 / 17.6 / 20.5) | 3,256 | foot 21, helicopter 28, boat + helicopter 1 |
  | MP_005 | 14 ground, 3 helicopters | 8.4 / 21.0 / 25.1 ms (earlier: 8.7 / 21.7 / 30.5) | 6,035 | foot 16, ground 10, helicopter 21, ground + helicopter 3 |

  With six random danger circles and 2,000-unit slices: MP_004 12.6 / 28.9 ms, MP_005 10.2 / 29.4 ms. The per-request set-up
  (`MmPlanner::new`: snapping the transition points, parachute and pickup candidates, the `WATR` re-snaps) takes a
  median 3.8 ms on MP_004 and 2.5 ms on MP_005, about half and a third of a plan; a host that plans often can cache
  it per world epoch (a CW12 item).

## 3.9 Steering

- **Infantry:** ORCA (reciprocal velocity obstacles) against nearby agents, with the navmesh boundary edges near the
  agent as static ORCA lines (Detour's crowd idea), then the desired velocity -> `move_dir` + speed.
- **Wheeled / tracked:** pure pursuit on the hybrid-A* pose sequence (look-ahead proportional to speed), Stanley at
  low speed / reversing; a velocity-obstacle check against other vehicles that only *slows / stops*, never swerves
  off the planned poses (car-like ORCA is unstable). Output: throttle / steer / brake axes through a per-vehicle
  input model (identified in game: steady-state speed per throttle, turn radius per steer).
- **Boats:** pure pursuit with drift compensation.
- **Aircraft:** trajectory tracking (cross-track + altitude PID) feeding nemesis's `drive_rotary_wing` /
  `drive_fixed_wing` instead of raw goals.

### 3.9.1 As built: steering

`causeway_steer` (`infantry.rs`, `crowd.rs`, `orca.rs`, `ground.rs`, `air.rs`, `output.rs`, `sim.rs`, `v2.rs`) plus
one additive run-time module, `causeway_runtime::walls` (`World::boundary_segments`, `poly_attrs`, `is_breached`,
`is_door_open`). Tests in `causeway-build/tests/steer.rs` on the steering scenes of `causeway_build::scorpus`
(doorway, plaza, pillars), the corpus ladder and breach scenes and the CW6 vehicle scenes; goldens in
`goldens/steer.txt`; timings with `cwsbench`. Deterministic: `f64` with + - x / sqrt and CW6's `fmath`
trigonometry only, so the goldens are shared by x86_64 and i686. Every gain and input model is an estimate [E]
until CW13 identifies BFBC2's input response.

- **Infantry follower** (`InfantryFollower`): follows a CW3 `Path` corner by corner (reached within 0.35 m); every
  6 ticks and on every corner change, surface raycasts from the agent pick the farthest waypoint in straight reach
  (never past a link start, at most 25 m ahead, height within 0.6 m): Detour's `optimizePathVisibility` in spirit.
  A waypoint hidden behind a corner (the agent was pushed there) triggers a *local re-funnel*: a plain A* from the
  agent to that waypoint, its corners spliced in (at most every 0.5 s); only if that fails does `Replan::Blocked`
  follow after 1 s. Arrival: slow within 1.5 m, done within 0.3 m. Posture from the polygon under the agent
  (crouch-only -> `CROUCH`, prone-only -> `PRONE`).
- **Waypoint kinds:** at a link start within 0.6 m a `Traversal` starts: `Ladder` holds forward (look pitch +-0.6) to
  the link end; `JumpUp` holds jump for 6 ticks while moving; `Drop` walks off; `Breach` waits (`Status::Waiting`,
  no stuck timer) until `World::is_breached(part)`; `Door` waits holding `INTERACT` while the door is closed.
- **Re-plan triggers** (the follower never plans; it reports a `Replan` reason at most once a second until handed a
  new path): `Invalidated` (stale world stamp), `Stuck` (remaining path not 0.5 m shorter in 3 s; not while waiting
  or held up by other agents), `OffPath` (more than 2.5 m from the current leg), `Blocked` (above).
- **ORCA** (`Orca::solve`, RVO2's algorithm, our code): agent lines over a 2 s horizon (responsibility 0.5 between
  bots, 1.0 against outside movers such as players), the 10 nearest neighbours within 5 m in (distance, id) order;
  **navmesh walls as static lines**: `World::boundary_segments` lists the uncovered parts of polygon edges (no
  connection, or a connection into a polygon the cost model forbids) within 3 m; each becomes the half-plane
  "approach the wall's closest point no faster than gap / 0.6 s". The mesh is already eroded by the class radius, so
  walls keep only a 0.05 m margin. Infeasible sets fall back to RVO2's 3-D program with the wall lines kept hard.
- **Crowd** (`Crowd`): synchronous ticks (everyone solves against last tick's velocities, agents in insertion order);
  wall sets cached per agent, refreshed after 0.75 m, 15 ticks or a world change. Two deterministic symmetry
  breakers: a *keep-right* bias (preferred velocity turned 0.15 rad clockwise when a neighbour is within 3 m) plus a
  +-0.05 rad jitter hashed from (id, tick); and *standoff yields* for single-file gaps ORCA cannot share: two agents
  within 1.6 m, both nearly still for 0.5 s although they want to move: facing each other, the larger id backs off
  along its path at 1 m/s until the other is 2.5 m away (1-4 s); same way, the one behind stands for 1 s.
- **Ground vehicles** (`GroundTracker`): the CW6 trajectory is split into segments at direction changes and pivots.
  Lateral laws give a motion-frame curvature: pure pursuit (look-ahead 0.5 s x speed + 3 m, at most 15 m), Stanley
  (gain 1.5, softening 1 m/s, heading error closed in 0.6 s, path curvature fed forward); `Lateral::Auto` = pure
  pursuit forward above 3 m/s, Stanley below and when reversing. Wheeled: `tan(delta) = sign(v) L k` over a 0.7 rad
  lock with a 3 m wheelbase (3.6 m radius, a 20 % margin on the lattice's turn radius); tracked: `yaw rate = |v| k`
  over 0.8 rad/s; pivots turn on the spot (done within 0.06 rad). Speed: the profile 0.5 s ahead, a stopping ramp
  `sqrt(2 x 0.6 decel x gap)` into every cusp / pivot / goal, a 1 m/s crawl floor, slower at full lock when off the
  line; a speed loop (2.5 /s) to throttle (negative = reverse) or brake. Movers predicted at constant velocity over
  3 s cap the speed to stop short of them (never a swerve). Re-plan: `OffPath` beyond 4 m, `Stuck` after 4 s nearly
  still while the plan asks for speed, `Horizon` when a window that does not reach the goal has less than 25 m left
  (CW6's `replan_m`), `Invalidated` on a stale stamp.
- **Aircraft** (`HeliTracker`, `PlaneTracker`) follow any `AirTrajectory` (position, velocity, optional heading per
  time; `PoseTrack` = timed poses): CW8's paths plug in through that trait. Helicopter: position (0.5 /s) ->
  velocity (1 /s, drag fed forward) -> tilt (`pitch = -atan(a_fwd / g)`, `roll = atan(a_right / g)`, <= 0.45 rad)
  -> pitch / roll axes (attitude gain 4 /s); height -> climb rate -> collective (the thrust that holds it at the
  current tilt); heading from the path, else the direction of travel; a stop is braked into over the last 10 s.
  Fixed wing: L1 carrot `max(2.5 s x V, 80 m)` ahead -> bank (<= 1 rad) -> roll; flight-path angle -> pitch;
  throttle from the speed map plus 0.1 per m/s. The reference time waits for a late aircraft (full rate within 4 m
  of error, a tenth 8 m later) and runs up to twice as fast for one that is ahead.
- **Output** (`SteerOutput`, one per agent per tick): nemesis's intent (`move_dir`, `speed`, absolute `look_yaw` /
  `look_pitch`) plus BFBC2's `EntryInputAction` axes by name: `throttle` (EIA 0: on-foot forward, ground throttle /
  reverse, helicopter collective, plane throttle), `strafe` (1), `brake` (2), `yaw` (4: steer / pedals / rudder,
  right +), `pitch` (5, nose up +), `roll` (6, right +), and `Buttons` (jump 15, change pose 26, interact 27,
  parachute 28, sprint 31). Signs follow nemesis's `VehicleControlAxes`; the game's own signs are CW13's to check.
- **Models** (`sim`): an infantry body moving by surface raycasts with a wall slide, a kinematic bicycle, a
  skid-steer model, a helicopter (rate axes, thrust along the rotor) and a coordinated-turn plane: test and benchmark
  stand-ins for the game, not BFBC2's physics.
- **Measured** (tests, 30 Hz): ten agents through one 1.6 m door in 21.9 s one way and 37.8 s both ways, no
  deadlock, never closer than 0.6 m; 20 agents crossing a ring in 10.5 s (open plaza) and 17.8 s (pillar field);
  ladder climbed holding forward; breach waits without a re-plan request and crosses once breached; jeep U-turn with
  a reverse leg within 1 m of the plan with all three lateral laws; tank pivot; a 300 m receding horizon in 5
  windows. Timing (`cwsbench`, release, one thread, 64 agents, 900 ticks): pillar field 1.8 us per agent-tick
  median (2.5 us p95; 116 us per 64-agent tick), open plaza 0.9 us, doorway 1.5 us; ground tracker 0.2 us per
  vehicle-tick. Finding: 64 agents through the single door jam (3 arrivals in 30 s): a single door needs queueing
  at the tactical layer, not more steering.

## 3.10 Tactical layer

From the same voxels: **cover points** along navmesh boundary edges where the solid next to the edge rises to
half-cover (0.9-1.4 m) or full cover (>= 1.6 m), with the cover normal; tagged with the part that provides them, so
a destroyed wall removes its cover points in the same rebuild. **Visibility**: per tile a set of observer points
(cover points + 4 m grid samples, eye heights 1.6 / 1.0 / 0.4 m), visibility between cluster pairs by ray marching
the solid heightfield, stored as sparse bit sets per tile pair within 300 m (computed offline, invalidated by part
tags); exact rays at run time through the same structure (`visible()`). **Vantage / exposure** for nemesis's perches
and flanking derive from those sets.

### 3.10.1 Route diversity and vantage points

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
Both run headless since CW12 (3.10.3).

### 3.10.2 As built: the tactical layer

Code: `causeway_build::tactical` (bake: `field`, `sweep`, orchestration), `causeway_runtime::tact` (run time:
`Tactical`, `cover`, `vfield`, `lanes`, `survey`), format `causeway_format::tact` (`TACT`, [file formats](../reference/file-formats.md) 6.3.9). The
tactical class is the finest foot class (infantry); everything is a function of the file and the part states.

- **Visibility field.** The infantry class's fine cache tiles (all of them, during the bake) regrouped into 0.6 m
  columns of 3 x 3 sub-cells: per column a few solid intervals with the mask of sub-cells holding them, part and
  state (spans of one source merge when they overlap and their tops lie within 0.3 m). Blocks of 32 x 32 columns,
  LEB128-coded and `CWLZ1`-compressed in a tile set inside `TACT`; every state's spans are kept, so destruction
  needs no re-bake. Run time: `Tactical::visible(from, to)` walks the sub-cells exactly (Amanatides-Woo) under the
  world's part states, blocks decoded on demand into a small LRU.
- **Cover points** (`tact::cover::extract`, shared by the bake and the run time): every 1 m along each navmesh wall
  edge, probes 0.3-0.9 m outward through the cache columns; solid standing on the floor and rising 0.9-1.6 m is half
  cover (1.4-1.6 m, between the bands above, still hides only a crouched body), 1.6 m and above full cover, tagged
  with the part and state of the cover's top. After a rebuild `Tactical::refresh` recomputes the
  rebuilt tiles' points from the new navmesh tile and the cached spans under the current states; the result equals
  a fresh bake of the same states (test `cover_behind_a_breached_wall_disappears`).
- **Observer points and clusters.** A 6 x 6 grid per tile (4.27 m) on every floor, plus the centroids of raised
  polygons the grid misses (roofs, towers); clusters = the floors (height gaps over 2 m) of each quarter tile
  (12.8 m), represented by the point nearest the floor's mean. Cover points take the nearest point's cluster.
- **Sweeps.** From each cluster's representative at eyes 1.6 / 1.0 / 0.4 m: rays to a square ring of 256 directions;
  each ray marched once through the 0.6 m columns building per-eye blocked slope segments (static, one part, several
  parts), ground merged into one horizon, early stop when the horizon covers every remaining target; each target
  then gets an exact sub-cell march over its last 3 m (cluster pairs) or 1.5 m (exposure points) along its true
  direction. Pairs are stored when both directions see (per posture mask), as LEB128 delta lists per cluster within
  300 m, plus the pairs blocked only by one intact part (they open when it is destroyed). Exposure per observer
  point = clusters within 150 m seeing a body at 1.6 / 1.0 / 0.4 m from a standing eye; a polygon's exposure is its
  nearest point's (`Tactical::exposure_at`, `DangerCost` for CW9).
- **Lanes and chokes.** Per ground class, spawn groups (per team, within 60 m; soldier spawns for foot, vehicle
  spawns for vehicles) x objectives: `tact::lanes::lanes` (penalty method over the HPA abstract graph: up to 4
  routes, overlap with kept lanes at most 50 % of the length away from the ends, cost at most 2x the best), refined
  to polygon corridors and straight paths, with the parts they cross and the chokes they pass. Chokes: wall-to-wall
  portals of at most 4 m free width with no mesh 1.5 m and 3 m beyond both ends (merged within 3 m), plus doors,
  ladders and breaches, each with its lane count and capacity (agents abreast). Clusters on lanes are flagged (lane,
  road for vehicle lanes), near objectives flagged objective.
- **Perches.** Points 2.5 m or more above the mean ground (lowest floors within 40 m), at most 2 per cluster and 3000
  per level, reachable from a soldier spawn's island (ladder links included); swept at the crouched eye to the
  cluster representatives. Per role (sniper 100-300 m and at least 4 m high, MG 20-120 m, AT 15-150 m onto road
  clusters) the clusters seen in the band, and the base score 1000 x (0.30 height + 0.20 cover + 0.20 (1 -
  exposure) + 0.15 escape octants + 0.15 sightline area); the sight stream stores the share of each objective's and
  lane's clusters seen. Run time: `Tactical::vantage_points` adds up to 600 for the front's objectives and 300 for
  the enemy's lanes, and drops perches whose floor part is destroyed or whose rebuilt tile lost the mesh.

**Measured** (release, 4 threads, `cwtool tbench`, other bakes sharing the machine):

| | MP_005 | MP_002 | budget (the estimate x 1.5) |
|---|---|---|---|
| tactical layer (field + cover + sweeps + lanes + perches) | 14.6-14.9 s (field + cover 0.4, sweeps 11.9-12.3, perches 1.5-1.6, lanes 0.14) | 4.4-4.5 s (field + cover 0.26, sweeps 2.9, perches 0.6, lanes 0.42) | <= 30 s |
| whole bake | 29.8 s | 11.9-12.5 s | <= 45 s |
| clusters / observer points / cover points | 9,415 / 72,708 / 22,593 | 4,759 / 19,749 / 19,791 | |
| visible / part-blocked cluster pairs (both orders) | 5,451,406 / 163,858 | 865,744 / 31,912 | |
| perches / lanes / chokes | 1,396 / 191 / 1,007 | 805 / 257 / 2,214 | |
| `TACT` bytes | 18.2 MB (5.74 M field intervals in 5,600 blocks; visibility streams 6.2 MB) of a 44.1 MB file | 9.2 MB (2.66 M intervals in 2,369 blocks; streams 1.0 MB) of a 32.6 MB file | |

Repeated bakes are byte-identical, threaded equals single-threaded, and the i686 build bakes the same bytes
(MP_005 and MP_002 `.cwnav` SHA-256 equal between the x86_64 and i686 `cwtool`). The sweeps are four fifths of the
tactical time; the visibility field is half (MP_005) to three quarters (MP_002) of `TACT`. Development steps that bought the budget (MP_005 tactical layer): sub-cell shared rays 200 s ->
0.6 m column rays 55 s -> ground horizon, early ray stop, 256 rays, 1.5 m exact stretch for points 28 s -> 150 m
exposure range 15 s.

### 3.10.3 As built: nemesis bots on causeway

Code: `causeway_nemesis::CausewayNav` (nemesis's `NavWorld` over a `World`, CW9's planner, CW11's `Tactical`, CW10's
`avoid`; [integration](integration.md) 2.4) and, in nemesis, `nemesis_ai::legs` (the leg executor), `spread` (anti-mobbing) and
`perch` (perch use), wired into `TacticalAgentManager`. Headless scenarios: `crates/causeway-nemesis/tests/
scenarios.rs` over a kinematic host (`tests/arena`: seats, vehicles, falls, scheduled events), goldens in
`goldens/nemesis.txt`; bridge answers in `tests/bridge.rs`.

- **Leg executor (3.8's contract, executed).** Walks `NavLeg`s: waypoint actions (ladder: hold forward with the
  vertical part; jump up: `JUMP`; door: `INTERACT`), board (`SeatCommand::Mount` until the host reports
  `IN_VEHICLE`; a passenger waits up to the plan's `wait_s` for a driver), drive (the leg's planned average speed over
  the leg, vehicle windows refined again near their end), ride (dismount when the vehicle stops near the leg's end, or
  jump over it for a parachute exit), dismount / beach / dock / land (brake, then `Dismount`), parachute (glide to the
  leg's end with `DEPLOY_CHUTE`). Replans when the goal moves, the world's version moves (a rebuild), `check_plan`
  fails (every 15 ticks), a seat action times out, or progress stops; a new plan starts in whatever mode the bot is
  in (on foot, seated, falling).
- **Anti-mobbing.** Objective approach slots dealt per squad and objective (direct, flank left, flank right,
  overwatch, in deal order); each slot takes a lane by its side of the spawn -> objective axis (overwatch stops at 70 %
  of it); `TacticalOverlay` prices distance from the lane (beyond 6 m), a decaying crowding map stamped with every new
  foot route (half-life 900 ticks), threats from beliefs, learned death zones and a seeded per-bot jitter (up to
  120 per mille on 8 m cells). With a NavWorld, local separation only gives way to allies of lower index (two allies
  pushing each other off a door for ever was the first failure).
- **Perch use.** A bot with a perch role (`set_perch_role`) asks for perches near the objective, takes the best by
  score + 40 per learned point - 1 per metre, reserves it (one bot per perch), routes there, holds it (crouched,
  facing the objective) and relocates when hit while holding (compromised; the perch is avoided 1,800 ticks),
  occupied, destroyed (`perch_valid`), after 3 hits dealt from it, or after an optional time. The world's perches
  seed the faction's learned perches once (score / 200).
- **Danger.** CW9's `Danger` is nemesis's overlay: threats cost 600 (foot, swim), 800 (parachute), 400 (ground, boat),
  1000 (helicopter), 500 (aeroplane) per mille at the threat, falling off linearly over 40 / 40 / 80 / 60 / 60 / 150 /
  200 m, per threat, scaled by the belief's confidence and threat score; every value is the caller's (`NavTuning`).

Measurements (x86_64 and i686 give the same hashes; each run's replay, sent through the binary format, reproduces
every tick's state hash against a fresh manager and bridge):

| Scenario | Scene | Result |
|---|---|---|
| walk to a jeep, drive, dismount | `mm_coast` | foot + ground + foot, seated at tick 62, arrived at 976 (32.5 s; walking the 200 m at 4.5 m/s: 44 s), one plan, no replans |
| boat beach landing | `mm_coast` | foot + boat + foot, ashore at (224.5, 36.8) at tick 777, arrived at 926 |
| helicopter pickup (a scripted pilot flies the passenger's leg) | `air_valley` | foot + heli + parachute + foot, boarded at 159, jumped at 596 over (379.6, 305.8, 22.0), arrived at 882 |
| breach a wall | `destructible_wall` | the wall's segment 1 falls at tick 10: one world replan, through the rubble at x 13.07, arrived at 89; intact: round the end at x 8.61, 111 |
| parachute onto an objective (the bot flies the plane) | `air_valley` | foot + plane + parachute + foot, jumped at (442.9, 335.0, 88.9), landed 0.7 m from the objective |
| squads spread over lanes | `t_tactics` | 3 squads of 2 through 3 doors on 3 lanes, route overlap between squads 0.034 / 0.241 / 0.207 (mean 0.161); without lane answers 2 doors, mean overlap 0.550 |
| a sniper reaches, reserves and holds a perch | `t_tactics` | sniper A holds the tower (perch 0, z 10.3, up the ladder) from tick 254, sniper B the mound (perch 5) from 717; A hit at 1500: relocated (compromised) to perch 4 at 2148 |

The host in the tests is kinematic on purpose (vehicles translate without turning, soldiers snap to the foot mesh);
CW13 replaces it with the game. The helicopter pilot is scripted (NEM-VEH1 decides who flies, a later round).

## 3.11 Determinism and the 32-bit host

Integer quantisation of all baked geometry (cells), fixed iteration orders, no float-dependent sort keys, no
`HashMap` iteration in outputs, identical results single-threaded and parallel (tiles are independent; outputs
merged in tile order). Run-time crates build for `i686-pc-windows-msvc` and keep resident data small: tiles loaded
with u16 vertices, the tile cache kept compressed and decompressed per rebuild.

## 3.12 Lessons from NavKit and k-navbuild

Keep: the BFBC2 readers and exclusion rules (`ExcludeFromPathfinding`, `ForbidPathfinding`, stairs, ladders,
body letters), island pruning from spawns and objectives, the botmeasure gate, BF1943's vehicle / sea / air
designs and transfers. Do not repeat: (1) reproducing a 2008 middleware's byte layout as the goal (DICE parity of
`.hpd` cost months and bought a format nothing but Kynapse reads; multiplayer bots are nemesis bots); (2) a
0.8 m sample grid with a 0.2 m pass bolted on for detailed sectors - one voxel pipeline at the right resolution
instead; (3) Python-shaped Rust (the bc2-navbuild port keeps Python's float semantics and function shapes, 36k
lines); (4) sampling collision in game (`navsample`); (5) static-only data with destruction left to the runtime's
local obstacle layer.
