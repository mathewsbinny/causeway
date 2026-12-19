---
title: Integration
type: explanation
audience: developer
status: current
owner: nav
last-reviewed: 2026-12-17
---
# Integration

How causeway fits between an engine, its host and the nemesis bot framework: the dependency direction, the
zero-dependency rule, the navigation trait nemesis owns, the files causeway reads and writes, the run-time update
API, and where steering ends. Section numbers are stable: code comments cite them
(`docs/explanation/integration.md 2.6`).

## 2.1 The shape in one paragraph

**causeway is a standalone, engine-agnostic Rust workspace that builds navigation data offline and answers
multimodal navigation queries at run time. nemesis consumes it through the `NavWorld` trait, which lives in
nemesis-nav and is implemented by a thin bridge crate, `causeway-nemesis`. nemesis never depends on causeway.**
nemesis-nav keeps its small backends (grid, waypoint graph, simple mesh) for simple hosts and its own tests. An
engine adapter turns a level into a source scene; for BFBC2 that adapter is `bc2-causeway` in the bfbc2-tool-suite.
The host that runs the game loads the baked file and feeds world changes; for BFBC2 that is battlefield-opfor.
Dependencies run in one direction only:

```
                 nemesis-proto <- nemesis-core <- nemesis-nav (trait NavWorld) <- nemesis-ai <- nemesis-sim / -ffi
                                                        ^
causeway-format <- causeway-build                       |
       ^                ^                               |
       |                |                       causeway-nemesis (bridge: impl NavWorld for causeway's World)
causeway-runtime <------+-------------------------------+
       ^                |
       |          engine adapter (offline: engine level -> .cwscene -> bake)
       |
   engine host (run time: loads .cwnav, feeds events, links nemesis + causeway-nemesis)
```

There are no cycles. causeway knows nothing of nemesis, of any engine or of any product; nemesis knows nothing of
causeway; the bridge knows both; adapters and hosts sit on top.
[Decision 0002](../decisions/0002-engine-agnostic-scope.md) records why.

## 2.2 The crates

| Crate | What | Dependencies |
|---|---|---|
| `causeway-format` | the on-disk containers, zero-copy views, the `CWLZ1` codec, JSON / OBJ debug export | none |
| `causeway-build` | the baker (`cwtool`), the synthetic corpora, the ground, vehicle, water, air and tactical bakes, the goldens and the benchmark tools (`cwvbench`, `cwsbench`, `cwabench`, `cwmbench`) | `causeway-format`, `causeway-runtime`; `rayon` behind the `parallel` feature |
| `causeway-runtime` | load a `.cwnav` in place; nearest, A*, funnel, raycast, cost overlays, HPA*, the time-sliced planner; tile revisions and rebuilds; ground vehicles, boats and air; the multimodal planner; the tactical queries (`tact`) | `causeway-format` |
| `causeway-steer` | steering: infantry follower, ORCA crowd with navmesh walls, ground and aircraft trackers, `SteerOutput` | `causeway-format`, `causeway-runtime` |
| `causeway-nemesis` | the bridge: `CausewayNav` implements nemesis's `NavWorld`; `Bridge` implements the single-domain `NavBackend`; headless bot scenarios; the simulation host (`sim` feature, 2.7) | the causeway run-time crates, `causeway-steer`, and nemesis's `nemesis-proto`, `nemesis-nav` and `nemesis-ai` by git revision; `nemesis-sim` with `sim` |

## 2.3 The zero-dependency rule

nemesis has no external dependencies, and causeway's **run-time** crates (`causeway-format`, `causeway-runtime`,
`causeway-steer`) follow the same rule. They are linked into a 32-bit game host, so they must be auditable,
deterministic and small, and need nothing beyond `std`: causeway has its own LZ-style block codec, BV tree, heap and
Dubins / Reeds-Shepp code. The **build** crate may use `rayon` behind its `parallel` feature, because a bake is
parallel per tile; the single-threaded path writes identical bytes. Recast / Detour (zlib) are read as references and
credited, not vendored ([techniques](techniques.md) 3.0).

## 2.4 The navigation trait (`NavWorld`)

nemesis owns the trait (`nemesis_nav::NavWorld`); causeway's bridge implements it. Only `is_traversable` and
`find_path` are required; the rest default to "unsupported", and nemesis wraps any old `NavBackend` as a single-leg
world. `TacticalAgentManager::set_nav_world` takes a `Box<dyn NavWorld>`; without one the manager behaves as before.

| Part of the trait | What it does |
|---|---|
| `plan(&mut self, &NavPlanRequest, &dyn CostOverlay) -> Result<NavPlan, PlanError>` | a multimodal plan; mutable because the world keeps the plan and reserves its seats |
| `refine_leg`, `check_plan` | fill a lazy leg from the agent's position; report a `ReplanReason` when the world changed under a plan |
| `NavLeg` | one mode, one vehicle and seat, one controller: start, end, waypoints, entry and exit transitions, timing, danger |
| `nearest`, `raycast`, `avoid` | snap a point, test a straight move, ORCA avoidance |
| `posture_at` | the posture the polygon under a point needs: crouch on a crouch-only polygon, prone on a prone-only one (round BOT-PERF-2) |
| `cover`, `visible`, `exposure`, `perches`, `perch_valid`, `lanes` | the tactical layer |
| `reserve`, `release_seat` | seat reservations |
| `observe`, `apply_event` | vehicle poses per tick; navigation events (`NavEvent`, recorded in nemesis replays as `WorldEvent::Nav`) |
| `version`, `capabilities` | what the world supports and when it changed |

Link kinds split into waypoint actions (ladder, jump up, drop, breach, door) and leg transitions (board, dismount,
beach, dock, take off, land, parachute, swim). `CostOverlay` is how nemesis's learning layers reach the planner.

`causeway_nemesis::CausewayNav` answers all of it:
- **Plans:** the multimodal planner ([techniques](techniques.md) 3.8.1) with nemesis's `CostOverlay` as the danger
  term, per mode and point. The first leg is refined at once; later legs are refined by `refine_leg` from the
  agent's position. Seat claims are reserved when a plan is made; a seat the agent got into stops being a claim.
- **Goals:** a goal off the walkable surface moves to the nearest walkable point within `GOAL_REACH`; a goal on an
  islet (an island smaller than the start's, or than the level's largest) moves to the nearest point of the larger
  island within `ISLET_REACH` (round BOT-PERF-1: MP_012GR's three cut-off objectives).
- **Failed plans:** a `NoPath` is remembered per agent and answered again without a search while the request's
  reach key holds; a world change keeps it when no rebuilt tile lies within `EXPLORED_REACH` tiles of what the
  failed search explored. `BridgeOptions::plan_budget` (search work) and `plan_budget_us` (wall time, set-ups
  included) cap the plans of one host tick: a search cut short answers `WorkLimit` (nemesis asks again next tick)
  and goes on where it stopped, without a new set-up while the agent asks for the same goal from within a metre.
  `BridgeCounters` reports each miss's cause (`MISS_CAUSES`), kept failures and deferred plans.
- **Vehicles:** the host registers each vehicle entity once (`VehicleTemplate`: class, kind, team, seats). Poses come
  from `observe`; occupancy and destruction come from `SeatOccupancy` / `VehicleGone` events, so a replay rebuilds
  them.
- **Destruction:** part, collapse, door and blocker events go to `World::apply`. With a `TileBuilder`, the queued
  tiles are rebuilt at once, or one budget's worth per tick when `BridgeOptions::rebuild_budget` is set
  (`CausewayNav::rebuild_step`), and the tactical layer follows (`Tactical::refresh`). The version moves and
  executors replan.
- **Tactics:** `cover`, `visible`, `exposure`, `perches` (vantage points), `perch_valid` and `lanes`
  (`BridgeOptions::lanes` turns them off).
- **Lifetimes:** the world borrows `'static` bytes, because nemesis holds its world as `Box<dyn NavWorld>`. A host
  loads the `.cwnav` once per level and keeps it.

The nemesis side (the leg executor, anti-mobbing, perch use) is described in nemesis's own docs;
[techniques](techniques.md) 3.10.3 covers what it means for causeway.

## 2.5 What causeway reads and writes

Two files, both versioned, little-endian, engine-agnostic, **Z-up metres** (the nemesis frame, so the run-time
bridge does no conversion; adapters convert once at bake time). The byte layouts are in
[file formats](../reference/file-formats.md); [decision 0005](../decisions/0005-cwnav-format-versions.md) gives the
versioning rule.

### Input: the source scene (`.cwscene`)
What an engine adapter writes and the baker reads. It is deliberately simple, so any engine can produce it:
- **Solids:** triangle soups grouped into pieces. Each piece is static or destructible (object, part, state), may be
  tagged walk-only, no-nav, ladder or water blocker, and carries a material id and a body class.
- **Heightfields:** regular grids kept as grids, not triangles, which are cheaper to rasterise exactly.
- **Destruction graph:** objects, parts and states, which piece each state shows, and collapse rules. The baker
  bakes the intact state and records, per voxel, which parts produced it ([techniques](techniques.md) 3.4).
- **Water surfaces:** triangles with a body id.
- **Links:** ladders, authored jump and drop links, doors.
- **Transition sites:** vehicle spawners with their seats and entry and exit points, decks, airstrips, helipads,
  docks, parachute-capable seats.
- **Seeds:** soldier and vehicle spawns and objectives, for island pruning and validation.
- **Agent classes:** radius, height, crouch height, step, slope, fording depth or draft, turn radius, speed and the
  domain set, plus the bake settings (cell size, cell height, tile size) per class.

### Output: the navigation world (`.cwnav`)
A chunked container: a 64-byte header with the format version and a 128-bit hash of the source scene, settings and
baker version, then a chunk table. Readers skip unknown chunks and refuse a different major version. The chunks hold
the agent classes, the navmesh tiles per class, the compressed tile cache the run time rebuilds from, the
destruction graph and its tile index, breach candidates, the abstract graph for HPA*, and the optional air, water,
tactical and concealment layers.

Bakes are **deterministic**: integer quantisation, a fixed tile order and no hash-map iteration in outputs, so a
`.cwnav` is reproducible byte for byte on any thread count and on i686. The goldens store hashes
([validation gates](../reference/validation-gates.md)).

## 2.6 The run-time update API

The host reports world changes to causeway; causeway answers with the tiles it invalidated and rebuilds them under a
per-tick budget (`causeway_runtime::dynamic`, `causeway_build::Rebuilder`).

```rust
impl World {
    pub fn apply(&mut self, ev: &NavEvent) -> Invalidation;          // marks tiles, no rebuild yet
    pub fn rebuild(&mut self, budget: RebuildBudget, builder: &dyn TileBuilder) -> RebuildReport;
    pub fn next_job(&mut self) -> Option<RebuildJob>;                // for a host worker thread
    pub fn finish_job(&mut self, job: &RebuildJob, built: Option<NavTile>) -> Result<Option<u32>, FormatError>;
    pub fn compact(&mut self);                                       // renumber polygons, drop dead slots
    pub fn part_index(&self, object: u32, part: u16) -> Option<u32>;
}
pub enum NavEvent { PartState { .. }, ObjectCollapsed { .. }, LinkState { .. },
                    BlockerAdd { .. }, BlockerRemove { .. } }
pub struct RebuildBudget { pub tiles: u32, pub time: Option<Duration>, pub compact: bool }
```

- Events find their part through `World::part_index`, a sorted (object, part) index. A part's tiles come from the
  file's `PTIL` chunk: every tile-cache record that holds its spans, including tiles where the part carries no
  polygon (a wall). The invalidation lists these tiles for every class whose cache record carries the part, plus
  the tiles whose links changed.
- `PartState` clamps the state to the part's state count; `ObjectCollapsed` puts every part at its last state (the
  ruin). Breach links become usable at once; the rebuild then places them as the bake would. `LinkState` opens and
  closes doors.
- `BlockerAdd` / `BlockerRemove` (wrecks, parked vehicles) are cylinders and oriented boxes, carved after erosion.
  Only tiles with a cache record can be carved; the others are reported in `Invalidation::uncached` for the steering
  layer to avoid.
- `rebuild` takes jobs in tile-key order until the budget runs out (at least one tile, so progress is guaranteed);
  islands and the abstract graph are recomputed once per call. Every swap bumps the tile's revision. `compact`
  renumbers polygons and bumps the world's generation.
- Plans carry `VersionStamp`s, so an agent replans only when its own corridor changed. A time-sliced `Planner`
  restarts by itself when the world changes between its steps. A link's state change does not invalidate stamps:
  existing plans stay walkable, and agents replan to profit from a new opening.
- A rebuilt tile equals a fresh bake of the same part states (`causeway_build::bake_states`), and
  `causeway_build::rebuild::compare_world` checks it in the tests and in `cwtool dynbench`.
- There is no crater event: the first engine's craters change no collision.

For exact replays, the same events reach nemesis's replay as `WorldEvent::Nav`.

## 2.7 Engine adapters and hosts

An engine uses causeway in two halves:
- **Offline, an adapter** reads the engine's levels and writes a `.cwscene`: collision geometry with its
  destructible parts and states, terrain as heightfields, water, ladders, exclusion volumes, vehicle spawners and
  seats, spawns and objectives, and the agent classes. It converts the engine's axes to Z-up metres once, here. The
  baker turns the scene into one `.cwnav` per level.
- **At run time, a host** loads the `.cwnav`, builds a `causeway_runtime::World`, wraps it in `causeway-nemesis`, and
  feeds `NavEvent`s from the engine: part state changes, vehicle poses and seat occupancy, and vehicle destruction.

For BFBC2, the adapter is `bc2-causeway` in the bfbc2-tool-suite and the host is battlefield-opfor's `opfor-host`.
Their documentation covers the BFBC2 sources and the event hooks.

### The simulation host (`causeway_nemesis::sim`)

A host can also be tested without its engine. `causeway-nemesis`'s `sim` feature (off by default; a game host
leaves it off) is a headless stand-in for the game on a causeway level, so a twin of a host (its real bot code with
the engine's reads and writes replaced) runs offline on real levels:
- `Arena` is a kinematic host: soldiers kept on the foot mesh, vehicles and their seats (mount and dismount reported
  as `SeatOccupancy` events), scheduled destruction and damage, and falls. `FallModel::Kinematic` is the scenario
  goldens' model; `FallModel::Ballistic` adds gravity, a canopy that opens over time (`ChuteTuning`; the canopy comes
  from the bot's `DEPLOY_CHUTE` or from the host's own parachute key, `Arena::deploy_chute`), landing damage and
  deaths. `Body::airborne` is the host's "in the air" read.
- `RealLevel::open` reads a `.cwnav` and the `.cwscene` beside it: the classes by domain, soldier and vehicle spawns,
  objectives, vehicle sites with their seats, the bounds, the concealment layer. It refuses a stale bake
  (`stale_bake`: no `CONC` layer, or a scene other than the one baked) and builds the bridge, the host and the terrain.
- `LevelTerrain` implements nemesis-sim's `Terrain` (ground height, step height, clear lines from the tactical
  visibility field, concealment), so nemesis-sim's own arena and match rules also run on a real level.

The host stays in the bake's frame; a host with another nemesis frame (BFBC2's mirrors y) converts at its seam.
Level bakes are EA-derived and never committed: the real-level smoke (`tests/sim.rs`) runs when `CAUSEWAY_LEVELS`
names a folder of `<level>/<level>.cwnav` bakes, and skips otherwise.

## 2.8 Steering and control: where the line is

causeway produces *where and how to move geometrically*: legs, corridors, kinematically feasible poses, ORCA
velocities. nemesis produces *why and what*: goals, tactics, which vehicle, when to dismount, and turns the
geometric answer into `AgentCommand`s. How much throttle gives what speed, and how fast steering responds, is
engine-specific calibration that belongs in the host, measured in game and passed in as parameters.

`causeway-steer` emits a per-tick `SteerOutput` ([techniques](techniques.md) 3.9.1): the world-frame intent
nemesis's `AgentCommand` carries (move direction, speed, look angles) and, for a host that drives a virtual player
through input axes, the axes and buttons (`SteerOutput::eia_analogs`, `Buttons::eia`). The input models behind the
axes (`GroundParams`, `HeliParams`, `PlaneParams`) are the calibration hook.
