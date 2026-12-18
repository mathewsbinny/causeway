---
title: Validation gates
type: reference
audience: developer
status: current
owner: nav
last-reviewed: 2026-12-17
---
# Validation gates

The checks that hold causeway's output steady. Every gate is a ratchet: a change that moves a recorded number must
say why, and a gate that compares against a baseline may only improve. `scripts\ci.ps1` runs all of the gates in this
repository on x86_64 and i686 ([CONTRIBUTING](../../CONTRIBUTING.md)).

## Goldens

Each golden file lives in `goldens/` and is checked by `cargo test`. Values are recorded on x86_64 and must match on
i686. Any change fails the tests until it is re-recorded with `CAUSEWAY_BLESS_REASON="<why>"`; the reason is kept
on the file's `# change:` line.

| File | Test | What it pins |
|---|---|---|
| `corpus.txt` | `causeway-build` `tests/goldens.rs` | per corpus scene: the `.cwscene` and `.cwnav` hashes and a bake summary |
| `queries.txt` | `tests/queries.rs` | fixed paths (3 classes x 25 start points), nearest points and raycasts per corpus scene |
| `vehicles.txt` | `tests/vehicles.rs` | fixed ground vehicle plans, with and without analytic shots |
| `water.txt` | `tests/water.rs` | the water layer's transition counts and fixed boat plans |
| `air.txt` | `tests/air.rs` | the air layer of each air scene and fixed helicopter and aeroplane plans |
| `hybrid.txt` | `tests/hybrid.rs` | hybrid helicopter flight with fixed threats |
| `multimodal.txt` | `tests/multimodal.rs` | the multimodal scenes' bakes and plans |
| `steer.txt` | `tests/steer.rs` | simulated agents on baked scenes, every state of every tick |
| `contract.txt` | `tests/format_contract.rs` | the `.cwnav` contract: file version, chunks and chunk versions, `META` keys per layer |
| `nemesis.txt` | `causeway-nemesis` `tests/scenarios.rs` | headless nemesis bot scenarios: final state hash and measurements |

## Determinism

- A bake writes the same bytes on any thread count and on i686. The `*_is_deterministic_*` tests bake twice and
  compare; `scripts\ci.ps1` runs the corpus, air and tactical tests again with the `parallel` feature.
- `cwtool tbench` reports whether repeated tactical bakes are byte-identical.

## Destruction

A rebuilt tile must equal a fresh bake of the same part states: polygons, links and the abstract graph
(`causeway_build::rebuild::compare_world`). The dynamic-layer tests check it on the corpus, and
`cwtool dynbench <scene> --nav <cwnav>` checks it on any baked level (a wall with a breach link, the largest
collapsing object, and the part carrying the most walkable area), with rebuild and swap times and memory.

## Bot scenarios

`causeway-nemesis` `tests/scenarios.rs` runs nemesis's `TacticalAgentManager` on causeway worlds without an engine:
walk to a vehicle, drive and dismount; a boat beach landing; a helicopter pickup; breaching a wall; a parachute drop
onto an objective; squads spreading over lanes; snipers holding perches. Each run records a replay, sends it
through nemesis's binary format, and verifies it against a fresh manager and bridge.

`tests/sim.rs` checks the public simulation host (`causeway_nemesis::sim`): CW12's kinematic fall unchanged, the
ballistic fall (a 105 m drop without a canopy kills; with the BFBC2 host's fall watch it lands at the canopy's sink),
a level opened from its bytes with the stale-bake check, and the level as nemesis-sim's `Terrain`. With
`CAUSEWAY_LEVELS` set it opens every real bake in the folder, drops each high spawn on a parachute and walks four
bots towards the nearest objective, one `cw-sim-level` line per level.

## Budgets and benchmarks

| Tool | Measures |
|---|---|
| `cwtool bench` | bake time per corpus scene |
| `cwtool qbench <cwnav>` | nearest, A*, HPA* and raycast times |
| `cwtool dynbench` | per-tile rebuild times and world memory |
| `cwtool tbench` | the tactical bake's time split and `TACT` size |
| `cwvbench`, `cwsbench`, `cwabench`, `cwmbench` | vehicle, steering, air and multimodal plans |

## On an engine's levels

Gates on real levels run where the engine's adapter lives. For BFBC2, the bfbc2-tool-suite runs a one-way bot gate
(routes from spawns to objectives on causeway's infantry layer against a stored baseline), the comparison with
DICE's own meshes, and the bake time and size budgets per level.
