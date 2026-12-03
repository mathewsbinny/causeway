# 1. Nemesis: what it has for navigation, and what it needs

Round CW0, 2026-12-03. Read from the nemesis repository at commit `59aa882` (the revision battlefield-opfor's host
pins). Nemesis was only read; nothing in it was changed.

## 1.1 The workspace in one paragraph

Six crates, about 12,500 lines of Rust, zero external dependencies, `unsafe` forbidden everywhere except
`nemesis-ffi`. The dependencies run one way: `proto` (contracts, math, replay codec) <- `core` (deterministic runtime,
scheduler, RNG, ECS-like storage, `SpatialProxy`) <- `nav` <- `ai` <- `sim` / `ffi`. Coordinates are right-handed,
**Z-up**, metres (`nemesis-proto/src/math.rs`); hosts convert at the boundary (battlefield-opfor does Frostbite Y-up to
Z-up in `opfor_nemesis.rs`). Determinism is a hard rule: `BTreeMap` everywhere, explicit RNG streams, f32 scores
quantised to integer milli-units in the A* open lists, an FNV-1a state hash per tick.

## 1.2 What `nemesis-nav` does today (1,280 lines)

| Piece | File | What it is | Limits that matter for causeway |
|---|---|---|---|
| `NavBackend` trait | `backend.rs` | `is_traversable(point, domain)`, `find_path(start, goal, domain) -> Option<NavPath>` | Two methods. No agent size, no area costs, no path metadata (ladder, jump, board, breach), no nearest-point or raycast query, no change notification, no time. |
| `NavPath` | `backend.rs` | `Vec<Vec3>` + `smooth()` (line-of-sight pruning against the `SpatialProxy`) | Bare points: a follower cannot tell a ladder from a corridor. |
| `NavGrid2D` | `grid.rs` | Uniform 2-D grid on one `plane_z`, cells blocked by AABB obstacles of the proxy, 8-way A*, `find_path_with_cost` with a per-cell penalty (the learning layers' danger and human-route costs) | One plane: no floors, bridges or slopes. Rebuilt whole when the obstacle count changes. |
| `WaypointGraph` | `graph.rs` | Omni-bot-style nodes and edges with flags (`FOOT_ONLY`, `VEHICLE_OK`, `LADDER`, `BLOCKED`), A* | Nearest-node lookup is a linear scan; flags but no dynamic state beyond `BLOCKED`. |
| `NavMesh` | `navmesh.rs` | Convex 3-D polygons in a `BTreeMap`, portals with left/right edge points and a cost multiplier, flags (`WALKABLE`, `VEHICLE_OK`, `WATER`, `DISABLED`), A* between centroids, Simple Stupid Funnel string-pulling | `locate_polygon` scans every polygon (O(n) per query); no tiles, no spatial index, no build step (the host must upload finished polygons); one mesh for every domain (flags decide); air domains return a straight line start -> goal. |
| Steering | `steering.rs` | `PathFollower` (cursor, arrival radius, stuck ticks), `compute_separation`, `blend_steering` | Horizontal seek only; no velocity obstacles, no vehicle kinematics. |

The ROADMAP's queued phase 11.1 asks for exactly what causeway supplies: area costs (fence, steep slope, water),
breach metadata on path points, timed runtime blocking (`block_area`), and "offline 0.2 m voxel / Recast-compatible
3-D convex polygon mesh ingestion".

## 1.3 What `nemesis-ai` expects from navigation

- **`TacticalAgentManager`** (`combat.rs`) owns `Option<NavGrid2D>` and `Option<NavMesh>` as concrete types, not a
  `dyn NavBackend`. A navmesh, when set, wins; otherwise the 2-D grid (built from `bounds`, `cell_size`,
  `agent_radius`, `plane_z`) is rebuilt whenever the proxy's obstacle count changes, and every agent's path is
  dropped so "newly opened shortcuts" are used. Planning is budgeted (`is_budgeted_replan`, `WorkBudget`).
- **Squad, influence and cover code** take `&dyn NavBackend` and only call `is_traversable` (cover candidates are the
  four sides of each sight-and-movement-blocking AABB, `find_cover_position`).
- **Domain controllers** (`domains.rs`, phase 10) are pure functions from state to `VehicleControlAxes`:
  `drive_fixed_wing` (bank-to-turn toward a goal, stall guard, return to base), `drive_rotary_wing` (altitude band
  above `min_altitude_z`, collective P-control), `drive_naval_craft` (seek + beach-and-dismount within a radius),
  `evaluate_parachute_drop`, kit support. None of them asks navigation for a route: aircraft and boats steer
  straight at their target and rely on altitude or open water.
- **Vehicles as crews** (`vehicles.rs`): `VehicleCrewHolon` splits orders into driver and gunner seats; boarding and
  dismounting are `SeatCommand::Mount { vehicle_entity, preferred_seat }` / `Dismount` and
  `HighLevelIntent::BoardVehicle` / `DismountVehicle`. Nothing plans *which* vehicle to take or *where* to leave it.
- **Learning layers** (phase 7 and 10: danger, stuck spots and escapes, human routes, perches) feed costs into the
  2-D grid's A* only; the navmesh path ignores them.

## 1.4 The contracts (`nemesis-proto`, protocol 0.1)

- `LocomotionDomain`: Foot, Wheeled, Tracked, Amphibious, RotaryAir, FixedWingAir, Naval, Stationary. Good enough
  as a domain key; it carries no size class (a quad bike and a tank are both Wheeled/Tracked).
- `ObstacleDelta::{Upsert{id, Aabb, blocks_sight, blocks_movement}, Remove}`: the only world-change input. Boxes,
  not geometry; no notion of a destructible part, a state, a door or a crater.
- `AgentCommand`: `move_dir` + `desired_speed`, `aim_dir`, `ActionFlags` (incl. `JUMP`, `CROUCH`, `PRONE`,
  `INTERACT`, `DEPLOY_CHUTE`), `HighLevelIntent` + target, `VehicleControlAxes` (throttle, steer, brake, pitch, roll,
  yaw rate, collective), `SeatCommand`, `desired_slot`. This is already the right output surface for
  causeway-driven movement: a path follower produces `move_dir` / axes, a transition produces a `SeatCommand` or an
  action flag.
- `HostCapabilities` has `provides_spatial_proxy`, `supports_dynamic_obstacles`, `supports_vehicles`: a natural
  place to negotiate "host supplies a causeway world".
- Replays (`replay.rs`) record `WorldStepInput` and outputs bit-exactly; anything that changes navigation at run time
  must be part of the recorded input or replays diverge.

## 1.5 The C ABI (`nemesis-ffi`)

`nemesis_world_navmesh_add_poly(world, poly_id, vertices, len, flags)`, `nemesis_world_navmesh_connect(world, a, b,
portal_midpoint, cost)` and `nemesis_world_navmesh_set_flags(world, poly_id, flags)`. Polygons are uploaded one by
one and connected by a **midpoint** only (the funnel then degenerates to midpoints: `connect_portals` passes the
midpoint as both edge ends). There is no bulk load of a baked file, no tile API, no query API across the ABI. For
battlefield-opfor this does not matter (it links the Rust crates directly), but a causeway ABI should load a whole
baked file and expose queries, not polygon uploads.

## 1.6 How battlefield-opfor uses it today (`crates/opfor-host/src/opfor_nemesis.rs`)

- Reads DICE/NavKit `pathdata.hpd` (v1/v2) into a `WaypointGraph` kept in `OpforNemesisAdapter::hpd_graph`, and a
  NavKit "traversal v3" text side-file into a `NavMesh` set on the manager.
- **Finding: the HPD graph is decoded and stored but never used.** `hpd_graph` is written in `load_hpd_bytes` and
  read nowhere; `TacticalAgentManager` only knows its grid and its navmesh.
- **Finding: without the side-file the bots navigate a flat 2-D grid at Z = 0 with no obstacles.** The manager is
  built with `cell_size 2.0, agent_radius 0.5, plane_z 0.0`, and the host sends no `ObstacleDelta`s, while BFBC2's
  ground is 50-400 m above zero (MP_005's spawns are at 87-162 m). The grid's A* then finds straight lines.
- Bots are virtual server players driven through `EntryInputState` (`map_command_to_frostbite`), with vehicle axes
  passed through for Naval / air domains or when a seat command is present.

## 1.7 Strengths

- Clean, small, deterministic, dependency-free; replay and state hashing already in place.
- The command surface (`AgentCommand`, `SeatCommand`, `VehicleControlAxes`, `HighLevelIntent`) already covers every
  multi-domain action a navigation plan needs to emit.
- Budgeted replanning and a per-tick work budget exist; path invalidation on world change exists (crudely).
- The learning layers are a real asset: they need a navigation layer that accepts per-area cost modifiers.
- 32-bit verified (`i686`), which matters because BFBC2Game.exe and its in-process host are 32-bit: a runtime
  causeway must also build and fit for `i686-pc-windows-msvc`.

## 1.8 Gaps (what causeway must supply)

1. **A build step.** Nothing turns level geometry into a navmesh; hosts must bring polygons. This is the whole of
   causeway's offline half.
2. **Scale.** O(n) point location and `BTreeMap` polygon storage do not scale to the 10^5-10^6 polygons a 0.2-0.3 m
   BFBC2 level produces (see doc 04). Tiles, a per-tile BV tree and flat arrays are needed.
3. **Agent classes.** One mesh with flags cannot express a 0.4 m soldier and a 2.5 m tank (different erosion,
   clearance, step, slope). Separate layers per class are required.
4. **Dynamic geometry.** Flags on whole polygons cannot open a new hole in a wall; destruction must rebuild tiles.
5. **Air and water.** No 3-D or water navigation; straight lines only.
6. **Transitions.** No notion of boarding, dismounting, ladders, jumps, beaching, take-off or parachuting as edges of
   one plan.
7. **Kinematics.** No heading-aware planning for cars, tanks, boats or aircraft.
8. **Tactical geometry.** Cover is derived from AABBs; there is no visibility or exposure data.

## 1.9 Overlaps with causeway (and who should own them)

| Concern | Nemesis today | Proposed owner |
|---|---|---|
| Graph search (A*), funnel | `nemesis-nav` | causeway (on its own data); nemesis-nav keeps its small backends for simple hosts and tests |
| Path following, stuck detection | `nemesis-nav::PathFollower` | nemesis (it owns the agent loop); causeway supplies richer paths (legs, link kinds, speed limits, headings) and local-avoidance velocities |
| Local avoidance | `compute_separation` | causeway (ORCA needs the navmesh boundary as obstacle lines) |
| Vehicle / aircraft control axes | `nemesis-ai::domains` | nemesis (decision + control), fed with causeway trajectories (Dubins / hybrid A* poses) instead of raw goals |
| Cover, flanks, perches | `nemesis-ai` from AABBs and influence maps | nemesis decides; causeway answers geometric queries (cover candidates, visibility, exposure) from its voxels |
| Learned costs | `TacticalMemory` -> grid A* | nemesis owns the memory; causeway's planner accepts a cost-modifier callback / sparse cost overlay |
| World changes | `ObstacleDelta` (AABBs) | host -> causeway events (part states, craters, vehicles); nemesis-proto gains a recorded nav-event so replays stay exact |
