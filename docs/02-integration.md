# 2. Integration design: causeway, nemesis, the suite and battlefield-opfor

Round CW0, 2026-12-03. Decisions taken by the user: MP bots are Nemesis simulated players (not DICE's campaign AI),
causeway is a new tool in its own repository written in Rust, offline only (in-process local host).

## 2.1 Recommendation in one paragraph

**causeway is a standalone, engine-agnostic Rust workspace that both builds navigation data offline and answers
multimodal navigation queries at run time; nemesis consumes it through a richer navigation trait that lives in
nemesis-nav, implemented by a thin bridge crate; nemesis never depends on causeway.** causeway does not replace
nemesis-nav's code: nemesis-nav keeps its small backends (grid, waypoint graph, simple mesh) for simple hosts and its
own tests, and gains a `NavWorld` trait (section 2.4) that causeway implements. The BFBC2-specific reading of
levels lives in the suite as a new crate (`bc2-causeway`), because the suite already owns every BFBC2 reader; the
run-time event feed lives in battlefield-opfor's host. Dependencies run in one direction only:

```
                 nemesis-proto <- nemesis-core <- nemesis-nav (trait NavWorld) <- nemesis-ai <- nemesis-sim / -ffi
                                                        ^
causeway-format <- causeway-build                       |
       ^                ^                               |
       |                |                       causeway-nemesis (bridge: impl NavWorld for causeway::World)
causeway-runtime <------+-------------------------------+
       ^                |
       |          bc2-causeway (suite: BFBC2 level -> causeway source scene -> bake)
       |
 opfor-host (battlefield-opfor: loads .cwnav, feeds events, links nemesis + causeway-nemesis)
```

No cycles: causeway knows nothing of nemesis, the suite or BFBC2; nemesis knows nothing of causeway; the bridge knows
both; the suite and battlefield-opfor sit on top.

## 2.2 Options considered

| Option | Verdict | Why |
|---|---|---|
| A. causeway implements today's `nemesis_nav::NavBackend` | Insufficient alone | Two methods, points only: no agent class, legs, link kinds, nearest-point, raycast, change notifications or costs. Kept as a compatibility shim (the bridge implements it too, so `&dyn NavBackend` callers in squad/influence code keep working). |
| B. nemesis depends on causeway | Rejected | Breaks nemesis's zero-dependency and engine-agnostic rules for every other host. |
| C. causeway *replaces* nemesis-nav | Rejected | nemesis must stay usable without a bake step (2-D games, tests, synthetic arenas); nemesis-nav's grid and waypoint graph are the right tools there. |
| D. **A richer trait in nemesis-nav, implemented by causeway through a bridge** | **Chosen** | Keeps both repos standalone; the trait is engine-agnostic and testable with nemesis-nav's own backends; causeway is one implementation. |
| E. Merge causeway into nemesis as `nemesis-nav2` | Not now | Possible later (the user owns both); a separate repo lets causeway carry build-time dependencies (rayon) that nemesis refuses, and serve non-nemesis users (the editor's path previews). Listed as an open question. |

## 2.3 The zero-dependency rule

nemesis keeps it untouched. causeway adopts it for its **run-time** crates (`causeway-format`, `causeway-runtime`):
they are linked into the 32-bit game host, must be auditable, deterministic and small, and need nothing beyond `std`
(we write our own LZ-style block codec, BV tree, heap, Dubins/Reeds-Shepp code). Its **build** crate may use `rayon`
(a bake of a 2 x 2 km level is embarrassingly parallel per tile; doc 04 measures it) behind a cargo feature, with a
single-threaded fallback that produces identical bytes. Any other dependency must be argued in a review; Recast /
Detour (zlib) are read as references and credited, not vendored (doc 03, section 3.0).

## 2.4 The trait nemesis-nav should grow (`NavWorld`) - a proposal for a nemesis round

All in nemesis's Z-up metric frame; all deterministic; no allocation-heavy return types on the per-tick paths.

```rust
pub struct AgentClassId(pub u16);           // host-declared: "infantry", "light_vehicle", "tank", "boat", "heli", "jet"
pub struct ModeSet(pub u32);                // which domains a plan may use (foot, ground vehicle, boat, air ...)

pub enum LinkKind { Walk, Ladder, JumpUp, Drop, Breach { part: PartRef }, Board { vehicle: EntityId, seat: u8 },
                    Dismount { seat: u8 }, Beach, Dock, TakeOff, Land, Parachute, Door { id: u32 } }

pub struct Leg {                            // one domain, one controller
    pub domain: LocomotionDomain, pub class: AgentClassId, pub vehicle: Option<EntityId>,
    pub points: Vec<Waypoint>,              // position + optional heading + speed limit + link kind on arrival
    pub end_link: LinkKind,
}
pub struct Plan { pub legs: Vec<Leg>, pub cost: f32, pub valid_while: VersionStamp }

pub trait NavWorld {
    fn plan(&self, req: &PlanRequest, cost: &dyn CostOverlay) -> PlanResult;     // budgeted, may return Partial
    fn nearest(&self, p: Vec3, class: AgentClassId, max_dist: f32) -> Option<NavPoint>;
    fn raycast(&self, from: NavPoint, to: Vec3, class: AgentClassId) -> RayResult;  // on-mesh straight move test
    fn still_valid(&self, stamp: VersionStamp) -> bool;                            // tile versions changed?
    fn avoid(&self, me: &AgentKinematics, neighbours: &[AgentKinematics], pref_vel: Vec3) -> Vec3; // ORCA
    fn cover(&self, q: &CoverQuery, out: &mut Vec<CoverPoint>);
    fn visible(&self, from: Vec3, to: Vec3) -> bool;                               // voxel line of sight
    fn reserve(&mut self, vehicle: EntityId, seat: u8, agent: AgentId, until: Tick) -> bool;
}
```

`TacticalAgentManager` then holds `Box<dyn NavWorld>` (with the existing grid / mesh wrapped as trivial `NavWorld`s),
and its path follower walks `Leg`s: at a `Board` link it emits `SeatCommand::Mount`, at `Ladder` it holds forward,
at `JumpUp` it sets `ActionFlags::JUMP`, at `Parachute` it sets `DEPLOY_CHUTE`, at `Breach` it switches to the
breaching behaviour of nemesis phase 11.2, at a leg boundary it swaps the domain controller (`drive_rotary_wing`
receives the leg's 3-D waypoints instead of a bare goal). `CostOverlay` is how the four learning layers reach the
planner (a callback over area ids / positions, quantised to integers for determinism).

As built (CW11), `cover` and `visible` are `causeway_runtime::tact::Tactical::cover` (a `CoverQuery`: centre, radius,
threat, kind, optional exact check against the threat's eye) and `Tactical::visible` (exact rays through the
part-tagged visibility field under the world's part states); alongside them `vantage_points` (role, team, the front's
objectives), `lane` / `lanes_for` / `lane_open`, `chokes_near`, `cluster_visibility` / `exposure_at`, and the cost
overlays `DangerCost` (CW9's danger term) and `LaneCost` (follow a lane). After `World::rebuild`, the bridge passes
the rebuilt tiles to `Tactical::refresh` so cover follows destruction (doc 03, 3.10.2).

The trait is nemesis's to design and own; causeway's bridge follows it. Until it exists, the bridge implements the
old `NavBackend` (single-domain, points only) so battlefield-opfor can switch from the flat grid to causeway at once.

**As built (CW12).** nemesis owns the trait (`nemesis_nav::NavWorld`, nemesis's INTEGRATION.md 2.4); the sketch above
became, in nemesis's words:

| Proposal | As built in nemesis |
|---|---|
| `plan(&self, ..) -> PlanResult` | `plan(&mut self, &NavPlanRequest, &dyn CostOverlay) -> Result<NavPlan, PlanError>` (mutable: the world keeps the plan and reserves its seats); `refine_leg(plan, leg, from)` fills lazy legs; `check_plan(plan, entity, now) -> Result<(), ReplanReason>` replaces `still_valid` |
| `Leg { domain, class, vehicle, points, end_link }` | `NavLeg { mode: LegMode, vehicle, seat, role, start, end, points: Vec<LegWaypoint>, refined, enter, exit: LegTransition, t_start_s, eta_s, danger, end_yaw }`; link kinds split into waypoint actions (ladder, jump up, drop, breach, door) and leg transitions (board, dismount, beach, dock, take off, land, parachute, swim) |
| `nearest`, `raycast`, `avoid`, `cover`, `visible`, `reserve` | the same, by nemesis domain instead of class, plus `release_seat`, `exposure`, `perches`, `perch_valid`, `lanes`, `observe` (vehicle poses per tick), `apply_event` (`NavEvent`, recorded in replays as `WorldEvent::Nav`, nemesis protocol 0.2), `version`, `capabilities` |

Only `is_traversable` and `find_path` are required; the rest default to "unsupported", and nemesis wraps any old
`NavBackend` as a single-leg world. `TacticalAgentManager::set_nav_world` takes a `Box<dyn NavWorld>`; without one
the manager behaves exactly as before. causeway-nemesis's `CausewayNav` answers all of it:

- **Plans**: CW9's `MmPlanner` with nemesis's `CostOverlay` as the `Danger` term (per mode and point, per mille of the
  time spent there; nemesis prices threats from each bot's beliefs, a helicopter 1000 per threat by default, set by
  the caller's `NavTuning`). Legs keep CW9's refinement: the first one refined, the rest by `refine_leg` from the
  agent's position (vehicle windows again near their end). Seat claims are reserved on planning; a seat the agent
  got into stops being a claim (the vehicle drives off without the plan failing).
- **Vehicles**: the host registers each vehicle entity's causeway description once (`VehicleTemplate`: class, kind,
  team, seats); poses come from nemesis's `observe`, occupancy and destruction from `SeatOccupancy` / `VehicleGone`
  events (so a replay rebuilds them).
- **Destruction**: part, collapse, door and blocker events go to `World::apply`; with a `TileBuilder` the whole
  queue is rebuilt at once and `Tactical::refresh` follows; the version moves and executors replan.
- **Tactics**: `Tactical` behind `cover`, `visible`, `exposure` (crouch exposure over the level's maximum),
  `perches` (`vantage_points`; the front's points name the objectives near them), `perch_valid` and `lanes`
  (`lanes_for` the spawn nearest the agent and the objective nearest the goal; `BridgeOptions::lanes` turns them off).
- **Lifetimes**: the world borrows `'static` bytes (the manager holds its world as `'static`): a host loads the
  `.cwnav` once per level and keeps it. An owned `World` would remove that (open for the user, docs/05 5.7).

The nemesis side (executor, anti-mobbing, perch use) is described in nemesis's own docs; doc 03 3.8 and 3.10.1 note
what it means for causeway.

## 2.5 What causeway emits: data formats

Two files, both versioned, little-endian, engine-agnostic, **Z-up metres** (the nemesis frame, so the run-time
bridge does no conversion; adapters convert once at bake time).

### Input: the source scene (`.cwscene`)
What an engine adapter writes and the baker reads; deliberately dumb so any engine can produce it:
- **Solids**: triangle soups grouped into *pieces*, each piece tagged `static`, `destructible(object, part, state)`,
  `walk_only` / `no_nav` / `ladder` / `water_blocker`, a material id (for area costs), and its body class (the BFBC2
  'h' / 'c' collision bodies the AI sees).
- **Heightfields**: regular grids (BFBC2 terrain) kept as grids, not triangles (cheaper to rasterise exactly).
- **Destruction graph**: objects -> parts -> states (health thresholds kept as data only), which piece each state
  shows, collapse rules (ruin part, percentage), part links. causeway bakes the *intact* state and records, per
  voxel, which parts produced it (doc 03, 3.4).
- **Water surfaces**: triangles with a body id (sea, river, pond), plus optional depth source.
- **Links**: ladders (bottom, top, width), authored jump / drop links, doors (hinge, swept volume, state).
- **Transition sites**: vehicle spawners (class, team, spawn pose, seat entry points and radii, exit points per
  seat), carrier decks / airstrips / helipads (polygons + headings), docks, parachute-capable seats.
- **Seeds**: soldier and vehicle spawns, objectives (for island pruning and validation; not for building).
- **Agent classes**: radius, height, crouch height, step, slope, fording depth / draft, turn radius, speed, and the
  domain set; plus bake settings (cell size, cell height, tile size) per class.

### Output: the navigation world (`.cwnav`)
A chunked container: a 64-byte header (`CWNV`, format major.minor, axis and unit tags, a 128-bit hash of the source
scene + settings + baker version) and a chunk table (`id`, `version`, `offset`, `size`, `checksum`); readers skip
unknown chunks, refuse a different major. Chunks:
- `CLAS` agent classes and settings; `TILE` per layer per tile: polygons (quantised to cell units, u16), detail
  triangles, a BV tree, off-mesh links, area ids, a tile version; `TCAC` the tile cache: compressed per-tile compact
  heightfield layers with per-span part tags (what the run time rebuilds from); `PART` the destruction graph;
  `WATR` water layer; `AIRF` the flight floor / ceiling fields; `XLNK` transition sites and cross-layer links; `HPA0`
  the abstract graph (tile portals, intra-tile costs per class); `TACT` cover points and visibility clusters;
  `META` provenance (inputs, settings, timings) for the ratchet.
- Bakes are **deterministic** (integer quantisation, fixed tile order, no hash-map iteration in outputs), so a
  `.cwnav` is reproducible byte for byte; goldens store hashes (doc 05).

## 2.6 The run-time update API

The host reports world changes to causeway directly (not through `ObstacleDelta` boxes); causeway answers with the
tiles it invalidated and rebuilds them under a per-tick time budget.

```rust
pub enum NavEvent {
    PartState { object: ObjectRef, part: u16, state: u8 },      // a wall part gone, a ruin down
    ObjectCollapsed { object: ObjectRef },
    Crater { centre: Vec3, radius: f32, depth: f32 },            // if terrain deformation is real (doc 04 open RE)
    LinkState { link: LinkRef, open: bool },                     // doors, gates, lifts
    DynamicBlocker { id: u32, shape: Shape, until: Option<Tick> }, // wrecks, bangers, parked vehicles
    VehiclePose { vehicle: EntityId, class: AgentClassId, pose: Pose, vel: Vec3 },
    SeatOccupancy { vehicle: EntityId, seat: u8, occupant: Option<EntityId> },
    VehicleGone { vehicle: EntityId },
}
impl World {
    pub fn apply(&mut self, ev: &NavEvent) -> Invalidation;    // cheap: marks tiles, updates transition sites
    pub fn rebuild(&mut self, budget: Duration) -> RebuildReport; // runs queued tile rebuilds in a fixed order
}
```

Every rebuilt tile bumps its version; plans carry the versions of the tiles they cross (`VersionStamp`), so an agent
replans only when its own corridor changed. For replay exactness the same events must reach nemesis's replay: the
proposal is a `WorldEvent::Nav(NavEventRecord)` variant in nemesis-proto (opaque bytes + a kind tag, so nemesis-proto
stays ignorant of causeway's types) - an open question for the user.

As built in CW3 (`causeway_runtime::World`): `apply` handles `PartState` (a part's breach links become usable at a
state above 0 and unusable again at 0), `ObjectCollapsed` (every part of the object breached) and `LinkState`
(doors), recomputes islands and the abstract graph around the affected links, and returns the tiles holding
polygons of the changed parts (for CW5's rebuilds, which also bring `rebuild(budget)`) and the tiles whose links
changed. `swap_tile` takes CW5's rebuilt tiles. Plans carry `VersionStamp`s; a time-sliced `Planner` restarts by
itself when the world changes between its steps. Changing a link's state does not invalidate stamps (existing plans
stay walkable; agents re-plan to profit from a new opening).

As built in CW5 (`causeway_runtime::dynamic`, `causeway_build::Rebuilder`):

```rust
impl World {
    pub fn apply(&mut self, ev: &NavEvent) -> Invalidation;          // marks tiles, no rebuild yet
    pub fn rebuild(&mut self, budget: RebuildBudget, b: &dyn TileBuilder) -> RebuildReport;
    pub fn next_job(&mut self) -> Option<RebuildJob>;                // for a host worker thread: build
    pub fn finish_job(&mut self, job: &RebuildJob, tile: Option<NavTile>) -> Result<Option<u32>, FormatError>;
    pub fn compact(&mut self);                                       // renumber polygons, drop dead slots
    pub fn part_index(&self, object: u32, part: u16) -> Option<u32>;
}
pub enum NavEvent { PartState {..}, ObjectCollapsed {..}, LinkState {..},
                    BlockerAdd { id: u32, shape: Shape }, BlockerRemove { id: u32 } }
pub struct RebuildBudget { pub tiles: u32, pub time: Option<Duration>, pub compact: bool }
```

- Events go through `World::part_index` (a sorted (object, part) index, binary search). A part's tiles come from
  the file's `PTIL` chunk (doc 06, 6.3.5): every tile-cache record holding its spans, including tiles where the
  part carries no polygon (a wall). The invalidation lists these tiles for every class whose cache record carries
  the part (the vehicle classes have their own coarse records over changed infantry tiles), plus the link tiles.
- `PartState` clamps the state to the part's state count; `ObjectCollapsed` puts every part at its last state (the
  ruin). Breach links become usable at once (as in CW3); the rebuild then places them as the bake would.
- `BlockerAdd` / `BlockerRemove` (wrecks, parked vehicles): cylinders and oriented boxes, carved after erosion
  (grown by the class radius). Only tiles with a cache record can be carved; the others are reported in
  `Invalidation::uncached` for the steering layer to avoid (decision: no full-cache fallback).
- `rebuild` takes jobs in tile-key order until the budget (tiles and / or time) runs out; islands and the abstract
  graph are recomputed once per call over the swapped tiles. Every swap bumps the tile's revision; `compact` (or
  `rebuild` with `compact` set; automatic when dead slots exceed live ones and 4,096) renumbers polygons and bumps
  the world's `generation`, which `VersionStamp` carries, so plans made before it see they are stale.
- A rebuilt tile equals a fresh bake of the same part states (`causeway_build::bake_states`): polygons, links
  (breach links placed from `BRCH`, doc 06, 6.3.6) and the abstract graph; `causeway_build::rebuild::compare_world`
  checks this (tests and `cwtool dynbench`).
- There is no `Crater` event: CW-RE1 (doc 07, 7.2) found craters are visual only (no collision change).

## 2.7 The BFBC2 adapter

**Offline half: the suite, new crate `bc2-causeway`** (depends on `bc2-scene`, `bc2-formats`, `bc2-navbuild`'s
readers, and `causeway-build`). Why the suite: it already reads every input (verified below), has the game-copy
plumbing, the editor (Sandtable) can bake in process and draw previews, and the suite's goldens / botmeasure
infrastructure is the obvious validation gate.

| causeway input | BFBC2 source (existing reader) |
|---|---|
| static solids, body letters | `bc2_navbuild::sampler::level::level_geometry` (Havok packfiles via `bc2-scene::collision`, objects.json + group_instances.json, bodies `h` / `c`) |
| destructible parts and states | `PartComponentData` / `HealthStateData` in each blueprint (`destroyed_parts`; spec `engine/destruction.md` DSTR-*), part words in the Havok wrapper (`havok::Parts`, VW1) |
| terrain | `bc2_formats::terrain::Heightfield` (`inputs::level_terrain`) |
| water | `bc2_formats::water::parse_mesh` on `<T>.Water.Mesh.res` |
| ladders | NavKit's `ladders.json` (`LadderEntityData` blueprints) |
| no-nav / exclude / forbid / stairs | NavKit's `forbid_tris`, `exclude_tris`, `stair_tris` (the `ExcludeFromPathfinding` / `ForbidPathfinding` rules, KYG-*) |
| vehicle spawners, seats, entry / exit points | the level XML + vehicle blueprints (`PlayerEntryComponentData`, `VehicleExitPointComponentData`), as BF1943's `vehicleclasses1943` read them |
| spawns, objectives | `soldier_spawns.json`, `order_points.json`, botmeasure's `Points` |
| agent classes | blueprints where the data has them (wheel slope grip, gear speeds, collision boxes), else measured in game |

Output: `<level>.cwnav` per level and mode-independent (one per level; modes only change seeds and validation).
Axis conversion Frostbite Y-up -> Z-up once, here.

**Run-time half: battlefield-opfor's `opfor-host`.** It loads `.cwnav` from its module data, builds
`causeway_runtime::World`, wraps it with `causeway-nemesis`, and feeds `NavEvent`s from the engine: part state
changes (the part damage paths the destruction spec cites, 0x722990 / 0x8D6730 / 0x6A19A0, need a hook or a poll -
static RE first), vehicle poses and seat occupancy (already read for the world snapshot), and vehicle destruction.
This replaces the HPD / traversal-v3 loaders and the flat-grid fallback.

## 2.8 Steering and control: where the line is

causeway produces *where and how to move geometrically* (legs, corridors, kinematically feasible poses, ORCA
velocities); nemesis produces *why and what* (goals, tactics, which vehicle, when to dismount) and turns the
geometric answer into `AgentCommand`s (move direction, axes, seat commands). The mapping from a desired trajectory
to BFBC2 input axes (how much throttle gives what speed, steering lag) is engine-specific calibration that belongs
in the host (battlefield-opfor), measured in game, passed to nemesis's controllers as parameters.

As built (CW10, doc 03, 3.9.1): causeway-steer emits a per-tick `SteerOutput` already in BFBC2 terms, which CW12 /
CW13 can use directly or as a reference: the world-frame intent nemesis's `AgentCommand` carries (`move_dir`,
`speed`, look angles) and the `EntryInputAction` axes and buttons the host writes for a virtual player
(`SteerOutput::eia_analogs`, `Buttons::eia`; throttle 0, strafe 1, brake 2, yaw 4, pitch 5, roll 6; jump 15, change
pose 26, interact 27, parachute 28, sprint 31). The input models behind the axes (`GroundParams`, `HeliParams`,
`PlaneParams`) are the calibration hook: measured in game and passed in.
