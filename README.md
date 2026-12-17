# causeway

A navigation-data builder and multimodal navigation runtime, written in Rust: tiled voxel navmeshes per agent class,
destruction-aware rebuilds, vehicle, boat and aircraft planning, and one planner that joins them through transitions
(boarding, dismounting, beaching, take-off, landing, parachuting, ladders, breaches).

causeway is engine-agnostic. An engine adapter turns a level into a source scene, causeway bakes it into a navigation
world, and the game's host loads that world and reports changes to it. It plugs into the nemesis bot framework
through a bridge crate. Its first user is an offline Battlefield: Bad Company 2 host, where it is the path data for
the nemesis bots.

## Features
- **Ground navmeshes** per agent class (infantry, light and heavy vehicles), built with Recast-style voxel stages in
  causeway's own code, cut into tiles, with stand / crouch / prone areas, ladders, jumps and drops.
- **Queries:** nearest point, A* with off-mesh links and the funnel, raycasts, cost overlays, HPA* over tile portals,
  and a time-sliced planner.
- **Destruction:** a part-tagged tile cache; part-state, collapse, door and blocker events; budgeted tile rebuilds
  that equal a fresh bake; breach links that let bots open a wall on purpose.
- **Vehicles, boats and aircraft:** hybrid A* for ground vehicles, a water layer with beach and dock transitions,
  a 2.5-D flight field with helicopter and fixed-wing planning, landing spots and parachute links.
- **Multimodal planning:** one search over walking, driving, boats, aircraft, parachutes and swimming, with times,
  a pluggable danger term, seat reservations, lazy legs and replanning from any mode.
- **Steering:** an infantry follower, ORCA crowds with navmesh walls, ground and aircraft trackers.
- **Tactics:** cover points, visibility and exposure, role-scored perches, spawn-to-objective lanes and chokes.
- **Deterministic:** bakes are byte-identical on any thread count and on 32-bit hosts; goldens hold them steady.

## Quick start
Bake a synthetic scene and check it:

```powershell
cargo run --release -p causeway-build --bin cwtool -- corpus scenes
cargo run --release -p causeway-build --bin cwtool -- bake scenes/stairs.cwscene stairs.cwnav
cargo run --release -p causeway-build --bin cwtool -- check stairs.cwnav
```

The [tutorial](docs/tutorials/getting-started.md) goes on to query a path from Rust.

## Crates

| Crate | What | Dependencies |
|---|---|---|
| `causeway-format` | the on-disk containers, zero-copy views, the `CWLZ1` codec, JSON / OBJ debug export | none |
| `causeway-build` | the baker (`cwtool`), the synthetic corpora, the vehicle, water, air and tactical bakes, the goldens, the benchmark tools | `causeway-format`, `causeway-runtime`; `rayon` behind `parallel` |
| `causeway-runtime` | load a `.cwnav` in place; queries, HPA*, rebuilds, vehicles, boats, air, the multimodal planner, the tactical queries | `causeway-format` |
| `causeway-steer` | steering: infantry follower, ORCA, ground and aircraft trackers | `causeway-format`, `causeway-runtime` |
| `causeway-nemesis` | the bridge to nemesis: `CausewayNav` implements nemesis's `NavWorld`; headless bot scenarios; a headless game stand-in for offline host twins (`sim` feature) | the run-time crates; nemesis by git revision |

The run-time crates have no external dependencies and build for i686 as well as x86_64.

## Documentation
[docs/README.md](docs/README.md) lists every page: the tutorial, the file formats, the validation gates, how causeway
integrates with engines and nemesis, the techniques, and the decision records. To build, test or contribute, read
[CONTRIBUTING.md](CONTRIBUTING.md).

## Licence
MIT OR Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)).

## Credits
The voxel pipeline follows the ideas of Recast / Detour by Mikko Mononen (zlib licence); causeway's code is its own.
