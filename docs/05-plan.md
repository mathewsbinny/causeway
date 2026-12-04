# 5. Plan: rounds, hours, retirement, risks, open questions

Round CW0, 2026-12-03. Hours are calibrated agent-hours as the suite's registry scores them. The rounds are
registered in the suite's `tasks/registry.toml` (branch `cw0`) with these codes.

## 5.1 Rounds

| Round | What | Repos | After | Hours | Lane |
|---|---|---|---|---|---|
| CW1 | Workspace (`causeway-format`, `-build`, `-runtime`, `-steer`, `-nemesis`), `.cwscene` / `.cwnav` containers, synthetic corpus (stairs, multi-storey house, bridge, destructible wall, pier, ladder, carrier deck), byte-identical bake goldens with a one-way ratchet, CI x86_64 + i686 | causeway | CW0 | 16 | next |
| CW2 | Ground voxel pipeline per agent class (doc 03, 3.2) with part tags, layer regions, shared rasterisation for vehicle classes, deterministic parallel tiles | causeway | CW1 | 40 | next |
| CW4 | `bc2-causeway` in the suite: BFBC2 level -> source scene (collision bodies, parts and states, terrain, water, ladders, exclusions, vehicle seats, spawns), `bfbc2 causeway bake`, the editor bakes in process; all 73 levels | suite, causeway | CW2 | 24 | next |
| CW3 | Run-time queries (tile mesh, BV tree, A* + funnel, nearest, raycast, cost overlays, version stamps) and HPA* over tile portals | causeway | CW2 | 30 | later |
| CW-RE1 | Static RE: where a destructible part changes state (host event site), whether craters deform collision | bfo, private | CW0 | 10 | later |
| CW5 | Dynamic layer: part-tagged tile cache, PartState / collapse / blocker events, budgeted rebuilds, breach links, crater patches if CW-RE1 says so (CW-RE1: craters are visual only, so none; doc 03, 3.4.1) | causeway | CW3, CW4 | 30 | done |
| CW6 | Ground vehicles: lattice hybrid A* (Rust port of the user's `rsnvhybrid`) + Reeds-Shepp shots in a corridor, receding horizon, speed profiles (built: doc 03, 3.6.1) | causeway | CW3 | 30 | done |
| CW7 | Boats: water layer (depth >= draft, waterline-band collision), beach / dock transitions, the boat hybrid kind; first, the vehicle layers' step rounding (built: doc 03, 3.6.2) | causeway, suite | CW4, CW6 | 16 | done |
| CW8 | Air: 2.5-D flight floor field, helicopter A* on altitude bands, Dubins-airplane fixed wing, take-off / landing lanes, landing spots, parachute links; SVO decided by measurement (built: doc 03, 3.7.1; SVO not needed) | causeway | CW3 | 36 | later |
| CW9 | Multimodal planner: transition nodes, (node, mode, vehicle) search on the abstract graphs, seat reservations, time-aware costs with a pluggable danger term, lazy legs, replanning (built: doc 03, 3.8.1) | causeway | CW5-CW8 | 36 | done |
| CW10 | Steering: ORCA with navmesh edges, pure pursuit / Stanley, aircraft trajectory tracking (built: doc 03, 3.9.1) | causeway | CW3 | 20 | later |
| CW11 | Tactical layer: cover points, visibility clusters, exposure; role-scored vantage points (sniper, MG overwatch, AT ambush) and baked spawn -> objective lanes (doc 03, 3.10.1); destruction-aware (built: doc 03, 3.10.2) | causeway | CW5 | 32 | done |
| CW12 | nemesis integration: `NavWorld` trait in nemesis-nav (a nemesis round, needs the user), bridge crate, leg executor, nav events in replays, nemesis-sim scenarios; anti-mobbing (objective slots, lane assignment, crowding overlay, seeded jitter) and perch use (reservation, relocation, seeding nemesis's perch learning) (doc 03, 3.10.1; built: doc 03, 3.10.3, doc 02 2.4) | causeway (+ nemesis) | CW9, CW10 | 30 | done |
| CW13 | battlefield-opfor host on causeway: load `.cwnav`, event feed (parts, vehicles, seats), replace HPD / traversal-v3 / flat grid; user-approved live run on 3 levels | bfo, causeway | CW12, CW-RE1 | 30 | later |
| CW14 | Validation gates: botmeasure on causeway for 73 levels vs NavKit's baseline and DICE, multimodal scenario gates, bake time / size budgets, determinism ratchet; tactical gates (lane spread, sniper holds a perch) once CW11 / CW12 land (built on the 20 levels prepared in NavKit's format: 5.9) | suite, causeway | CW4, CW9 | 22 | done |
| CW15 | Retire NavKit / k-navbuild from OPFOR's MP path; freeze the DICE-parity rounds | suite, bfo | CW13, CW14 | 8 | later |
| | **Total (CW1-CW15 + CW-RE1)** | | | **410** | |

The **critical path** to "bots walk a causeway navmesh in game" is CW1 -> CW2 -> CW3 -> CW4 -> (CW12's bridge on the
old `NavBackend`, ~8 of its 24 h) -> CW13's loading part: about 130 hours. Everything multimodal follows.

An early win worth taking before any of it (a bfo fix, ~2 h, not a causeway round): the host builds Nemesis's
fallback grid at Z = 0 with no obstacles and never uses the HPD graph it decodes (doc 01, 1.6). Giving the manager
that `WaypointGraph` (a small nemesis change: `TacticalAgentManager` holds only a grid or a `NavMesh` today), or at
least building the fallback grid at the level's ground height, would give the current bots real routes now.

## 5.2 Validation gates (the ratchet)

- **Goldens:** per synthetic scene and per BFBC2 level, the `.cwnav` hash and a summary (tiles, polygons, walkable
  m^2, islands, links per kind). A change that alters a golden must say why; improvements are re-recorded, never
  silently.
- **One-way bot gate:** the suite's botmeasure figures (routes found spawn -> objective, median detour, islands,
  main-island share, walkable area) computed on causeway's infantry layer for all 73 levels NavKit builds today;
  the stored baseline may only improve (BOTM-GATE-3's format). Start: NavKit's `navmp1_baseline.json`; causeway must
  meet or beat it before CW15.
- **Destruction scenarios:** per level, destroy a chosen set of parts (a wall, a house's 75 % collapse, a bridge
  part) and check the rebuilt tiles against a fresh bake of the same state (identical polygons), plus rebuild time
  under budget.
- **Multimodal scenarios** (nemesis-sim, headless): walk-to-jeep-drive-dismount; boat beach landing; helicopter
  pickup; breach a wall; parachute onto an objective. Deterministic replays, hashes recorded. As built (CW12):
  `causeway-nemesis`'s `tests/scenarios.rs` on synthetic scenes, replays verified through the binary format,
  hashes and measurements in `goldens/nemesis.txt`, equal on x86_64 and i686 (doc 03, 3.10.3).
- **Tactical scenarios** (after CW11 / CW12): squads sent to one objective spread over at least 2 distinct lanes
  (route overlap measured); a sniper bot reaches, reserves and holds a vantage point on test maps. As built (CW12)
  on `t_tactics`: 3 squads over 3 lanes, mean route overlap 0.161 (0.550 without lanes); two snipers on two perches,
  the hit one relocating. On BFBC2 levels with CW14.
- **Budgets:** bake time per level (doc 04's estimate x 1.5 as the ceiling), `.cwnav` size, run-time memory on i686,
  per-query and per-rebuild times.

## 5.3 Retiring NavKit and k-navbuild

- **Now (user's decision):** stop new DICE-parity work for the MP bot path: NKG-rest, NKM0-NKMn, A2-rest, A3 are
  candidates to drop or hold, since MP bots will not read `.hpd`. The stock-MP AI layer (`bfbc2 stockmp`, Kynapse
  AI spawners) is no longer the MP bot path either.
- **Keep until CW14 passes:** NavKit builds and botmeasure as the baseline causeway must beat; NavKit's readers and
  exclusion rules move into `bc2-causeway` (CW4) as shared code.
- **CW15:** remove the MP path's use (bfo's HPD and traversal-v3 loaders, stock-MP Kynapse layers for MP).
  `bc2-navbuild`'s builder and `k-navbuild` are **frozen**, not deleted: kept as-is for DICE's campaign and Onslaught
  AI (`.hpd`), with no further parity work (decision of 2026-12-03, 5.6).

## 5.4 Risks

| Risk | Effect | Mitigation |
|---|---|---|
| Destruction events are not observable cheaply in the host (CW-RE1 fails) | Rebuilds never fire; bots walk into rubble or miss openings | Fallback: poll part health of nearby objects every few seconds (the world snapshot), or detect by collision raycasts at part bounds; breach links still let bots open walls on purpose |
| Craters deform collision and are frequent | Many small rebuilds | Crater rebuild touches 1 tile; budget per tick; ignore craters shallower than step height |
| Infantry cell size too coarse for doorways / stairs | Missing connections in houses | 0.2 m cells everywhere (doc 04), checked by botmeasure; off-mesh stair links where risers exceed the step |
| Vehicle input response unknown (BFBC2 throttle / steer mapping) | Vehicles oscillate or crash | Per-vehicle input model identified in game (CW13), conservative pure-pursuit gains; BF1943 data as the start |
| Bake time or memory on the 15 GB PC | Slow iteration | Tiles stream (one tile's spans in memory per worker); doc 04's measured rates |
| 32-bit host memory | Large levels do not fit | u16 tiles, compressed tile cache, load only the classes a mode uses |
| nemesis trait change not approved or delayed | No legs / transitions in nemesis | The bridge implements today's `NavBackend` first (single-domain), multimodal waits |
| Scope creep (SVO, passengers' rides, learned costs) | Hours grow | Each is a later, separately scored round; SVO only with a measured need |

## 5.5 Open questions for the user

1. **Licence** for causeway: nemesis is "MIT OR Apache-2.0", the suite MIT. Recommendation: "MIT OR Apache-2.0"
   like nemesis (both bridge and runtime end up linked into the same host; dual licence is the Rust norm and keeps
   the option of merging causeway into nemesis later).
2. **Repository layout:** causeway stays its own repo (recommended), or becomes `nemesis-nav2` inside nemesis later?
   And does the BFBC2 adapter live in the suite as `bc2-causeway` (recommended) rather than in causeway or bfo?
3. **Crate names:** `causeway-format`, `causeway-build`, `causeway-runtime`, `causeway-steer`, `causeway-nemesis`
   (bridge) - or one `causeway` crate with features?
4. **NavKit's future:** freeze NavKit / k-navbuild for DICE's campaign and Onslaught AI (`.hpd` still needed there),
   or retire them entirely once CW14 passes? And drop / hold NKG-rest, NKM0-NKMn, A2-rest, A3 now?
5. **nemesis changes:** may CW12 add the `NavWorld` trait to nemesis-nav, make `TacticalAgentManager` hold a
   `dyn NavWorld`, and add a recorded nav-event variant to nemesis-proto (needed for exact replays)?
6. **Zero dependencies:** causeway's run-time crates follow nemesis's zero-dependency rule; may the offline build
   crate use `rayon` (behind a feature, identical bytes single-threaded)?
7. **The quick early fix:** let a bfo round hand the already-decoded HPD graph to Nemesis now (doc 01, 1.6)?

All seven are answered in 5.6.

## 5.6 Decisions (the user, 2026-12-03)

| # | Question | Decision |
|---|---|---|
| 1 | Licence | **MIT OR Apache-2.0** (`LICENSE-MIT`, `LICENSE-APACHE`, the workspace `license` field). |
| 2 | Repository layout | As proposed: causeway is its own repository; the `causeway-nemesis` bridge crate joins it to nemesis; the BFBC2 adapter is `bc2-causeway` in the suite; battlefield-opfor's host feeds the run-time events. |
| 3 | Crate names | As proposed: `causeway-format`, `causeway-build`, `causeway-runtime`, `causeway-steer`, `causeway-nemesis`. |
| 4 | NavKit's future | NavKit / k-navbuild are **frozen** for DICE's campaign and Onslaught AI (`.hpd`): kept as-is, no further parity work. The DICE-parity rounds are dropped in the suite's registry (A3 dropped; A2-rest and NKG-rest were already dropped; NKM0-NKMn was already done and gets no follow-up). CW15 removes only the MP bot path's use of them. |
| 5 | nemesis changes | Approved: CW12 may add the `NavWorld` trait to nemesis-nav, put `TacticalAgentManager` on it, and add a recorded nav-event variant to nemesis-proto. |
| 6 | Dependencies | Approved: `rayon` in the offline build crate (behind a feature, identical bytes single-threaded); the run-time crates stay dependency-free. |
| 7 | Early fix | Approved: the bfo bot-pathing fix (use the decoded HPD graph or a ground-height grid) runs as its own small round, outside causeway's plan. |

Recorded in the suite's `tasks/registry.toml` (`decisions` of CW0, CW1, CW12, CW15, A3, A2-rest, NKG-rest, NKM0-NKMn).

## 5.7 Open after CW12 (for the user)

1. **Owned world.** `CausewayNav` borrows `'static` `.cwnav` bytes because nemesis holds its world as
   `Box<dyn NavWorld>`. A host keeps one buffer per level (CW13); an owning `World` (or a `World` over an `Arc<[u8]>`)
   would remove the constraint. Recommendation: keep `'static` for CW13, revisit if levels are reloaded often.
2. **nemesis protocol 0.2.** `WorldEvent::Nav` bumps nemesis's protocol to 0.2 (replays of 0.1 still decode).
   battlefield-opfor pins nemesis by git revision, so nothing changes there until it moves to the new revision
   (CW13); its FFI checks its own ABI version, which CW12 did not change.
3. **Per-request planner set-up cache** (3.8.1: about half of a plan's time on BFBC2 levels): not done in CW12;
   cache it per world epoch in the bridge when CW13 measures plans per tick in game.

## 5.8 CW13 (offline part) notes

1. **Budgeted rebuilds in the bridge.** `BridgeOptions::rebuild_budget` (`None`: every touched tile at once, as
   before): with a budget, `apply_event` only queues tiles and `observe` rebuilds one slice per tick
   (`CausewayNav::rebuild_step`); `BridgeCounters::pending` counts what is queued. battlefield-opfor runs 2 tiles per
   tick by default (`[dev] causeway_rebuild_tiles`); MP_005: one destruction queued 4 tiles, done in one tick at 4.
2. **`Send` bounds (for the user).** `Box<dyn NavWorld>` (nemesis) and `Box<dyn TileBuilder>` carry no `Send` bound,
   so a host keeping the manager in a global asserts `Send` itself (battlefield-opfor's adapter slot). Proposal: add
   `+ Send` to both (each implementation then has to be `Send`; to check per crate when it is done).
3. **Frame.** The BFBC2 bake's frame `(x, z, y)` is a mirror of the host's Nemesis frame `(x, -z, y)`; the host
   mirrors at the `NavWorld` boundary. A bake option for the host's frame would remove the mirror; not needed now.
4. **Nemesis by git.** causeway depends on nemesis by git revision (2af9c0f); local work on both uses a gitignored
   `.cargo/config.toml` `[patch]`, never committed, and `Cargo.lock` is written without it.
5. **Still open for the live run** (battlefield-opfor `docs/plans/causeway-live-run.md`): doc 07's INF items, the
   vehicle input model (5.4), wreck detection (a wreck stays plannable until its entity goes), and the plan cache (5.7
   item 3).

## 5.9 CW14: the gates as built (2026-12-04)

| Gate | Where it runs | CW14 figures | Ratchet |
|---|---|---|---|
| Goldens (synthetic) | `cargo test` (`scripts\ci.ps1`, x86_64 and i686): corpus, queries, multimodal, water, vehicles, air, steering, hybrid, tactical, nemesis | re-recorded once, with the reason on each file's `# change:` line (below) | any change must say why |
| Bot gate (BFBC2) | suite: `bc2-causeway measure tests/botmeasure/causeway_plan.json --root <OPFOR> --bakes <folder> --baseline tests/botmeasure/causeway_baseline.json` | 22 rows (20 levels + Valparaiso Rush and Atacama Conquest from stock-MP configs): routes 2,379 / 2,396 (first CW14 run 1,171); against NavKit's work builds, same points: 1 better (mp_006cq 195 against 186), 20 equal, 1 worse (mp_012gr 176 / 178) | BOTM-GATE-3, one way |
| Against DICE | the same plan's `dice` meshes | Valparaiso Rush 80 / 80 routes (DICE 80), median length -14.1 %; Atacama Conquest 48 / 48 (DICE 48), -3.1 % | reported |
| Tactical, test maps | `causeway-nemesis` `tests/scenarios.rs` on `t_tactics` | `squads_lanes`: 3 squads over 3 lanes, mean route overlap 0.161 (0.550 without lanes); `sniper_perch`: perches held 1,247 and 1,460 ticks, the hit sniper relocating | `goldens/nemesis.txt` hashes |
| Tactical, BFBC2 | `measure`'s tactical summary (`--tactical-baseline tests/botmeasure/causeway_tactical.json`) | 84 objectives: 83 with >= 2 lanes from a spawn group (mp_006's objective seed 4 has one spawn group and one lane), 84 with a sniper perch within 150 m | counts may not fall |
| Multimodal scenarios | `causeway-nemesis` `tests/scenarios.rs`, `causeway-build` `tests/multimodal.rs` | walk-drive-dismount, boat beach landing, helicopter pickup, breach a wall, parachute onto an objective: hashes in the goldens, replays verified, equal on x86_64 and i686 | goldens |
| Determinism | `cwtool bake` / `tbench` | MP_002: 4 threads, 1 thread and i686 byte-identical (SHA-256 561a74fb...); MP_005's tactical bake identical over two runs | the `*_is_deterministic_*` golden tests |
| Destruction | `cwtool dynbench <scene> --nav <cwnav>` | MP_005, MP_002, MP_006: a wall, a house collapse, a bridge part rebuild to worlds equal to a fresh bake (MP_002's chosen collapse touches no tile) | identical or fail |
| Bake time | `bc2-causeway bake`, 4 threads | MP_005 36.8 s (ceiling 45), MP_002 19.0 s (45), MP_006 51.2 s (75); 20 levels 14.7-53.0 s, all under their ceilings (doc 04) | estimate x 1.5 |
| `.cwnav` size | the same bakes | 35-77 MB (MP_005 53.3 MB, MP_002 46.3 MB, MP_006 77.1 MB) | proposed: +10 % |
| Memory | `cwtool dynbench` | MP_005 world heap 21.2 MB on i686 (21.7 MB x86_64; 23.4 MB after 40 destruction toggles, 19.9 MB compacted); bake peaks 0.7-2.4 GB | reported |
| Queries | `cwtool qbench <cwnav>` (200 pairs, MP_005) | x86_64: nearest 2.4 us, A* 0.96 ms (p95 3.2), HPA* 0.85 ms (p95 2.3), raycast 1.8 us; i686: 3.5 us, 1.24 ms (4.4), 1.04 ms (3.1), 2.3 us | reported |
| Rebuilds | `cwtool dynbench` | per tile median 4.2-7.8 ms, p95 8.2-9.6 ms, max 10.2 ms (i686 13.6 ms); an event 3-14 tiles (doc 04) | reported |

**Fixes found by the gates** (each is a root cause of a level worse than NavKit in the first run, 18 of 22):

1. **Doors** (adapter, `bc2-causeway` scene-3): `DisablePathfinding = PdtWhenAlive` objects (every door and gate)
   are absent for pathfinding while alive, as DICE's flag says and as NavKit's level objects already drop them;
   the adapter kept their intact pieces solid, closing the houses that hold M-COMs (Valparaiso 19 -> 127 of 222).
2. **Step quantisation** (baker): the climb was rounded down to whole cell heights, so DICE's 0.28 m step read as
   0.2 m and a 0.28 m barrack threshold closed the barrack (Valparaiso 127 -> 218 of 222). Rounded up now (doc 03).
3. **Detail heights** (baker): edges were never sampled, samples on a triangle side were skipped and nothing was
   flipped, so a square polygon's fan diagonal stayed straight across slopes (`t_tactics`' mound: the ~2 m steps CW12
   saw, 3.0 m from the ground at worst; now 0.38 m). It also made tile portals disagree by 0.6-2.7 m and fail the
   climb check (1.5 % of portal length on MP_005 / MP_008 / MP_009GR). Fixed in the baker (doc 03, 3.2) and the
   runtime now also compares the detail heights at a portal before rejecting it.
4. **The join** (`measure`, not the mesh): a point joins as the runtime snaps it (within 15 m / 4 m, preferring a
   pair on one island), as NavKit's nearest-node join does, not to the nearest polygon alone (an M-COM in a storeroom
   behind closed destructible doors on MP_008). With fix 3: MP_008 64 -> 104 of 104.

**Golden changes** (all from fixes 2 and 3; reason recorded in each file): corpus (detail triangles and file
sizes; vehicle areas on `shore` +3.6 m^2 and `stairs` -1.1 m^2 from the climb round-up; infantry polygons, areas and
islands unchanged), queries (hashes; found counts unchanged), multimodal (`air_valley` hash), water (`beach`: 3
beach links, was 4), nemesis (hashes; helicopter and parachute scenarios one tick longer, the second sniper holds 28
ticks longer and relocates to perch 2).

**Open** (for the user):

- **53 of the 73 levels are not measured:** only 20 MP levels are prepared in NavKit's format in Project OPFOR's
  `work\levels`; the rest exist as editor-format levels (`_data\work\prepared-levels\bfo\editor`) that `bc2-causeway`
  does not read yet (BFO-DATA1, unmerged). Either prepare them with `bfbc2 navkit prepare` or teach the adapter the
  editor format.
- **mp_012gr, 2 routes:** spawn CF2BC21E stands on the 16.7 m floor of a destructible multi-storey building whose
  floors (12.7-20.7 m) form a 372 m^2 island without a walkable way down to the ground (8.9 m); NavKit reaches it.
  Not resolved: whether the stair is too steep, blocked by a closed part, or missing from the collision.
- **Diagonal edges:** an edge whose cell offsets are coprime takes no detail samples (0.38 m on the mound's foot);
  lifting it needs sub-cell detail vertices (a format change).
- **main_nodes_pct** in the causeway baseline is the polygon share of the largest island (by area); causeway keeps
  roofs, interiors and props as their own islands and its polygons are not NavKit's nodes, so the share is not
  comparable with NavKit's (MP_009GR 32.8 % against 64.0 %, while every route is found on both).
