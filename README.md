# causeway

A navigation-data builder and multimodal navigation runtime, written in Rust: tiled voxel navmeshes per agent
class, destruction-aware rebuilds, vehicle, boat and aircraft planning, and one graph that joins them through
transitions (boarding, dismounting, beaching, take-off, landing, parachuting, ladders, breaches).

It is engine-agnostic. Its first user is Project OPFOR's offline Battlefield: Bad Company 2 host, where it replaces the
legacy NavKit / k-navbuild path data for the Nemesis bots.

**Status** (2026-12-04): foundation (CW1: the workspace, the `.cwscene` / `.cwnav` formats, the tile-cache
rasterisation, a synthetic corpus and the golden ratchet), the ground navmesh pipeline (CW2), and the run-time
queries with HPA* (CW3: nearest polygon, A* with off-mesh links, the funnel, raycasts, cost overlays, version stamps,
the `HPA0` abstract graph and a time-sliced planner) and the dynamic layer (CW5: a part-tagged tile cache of the
tiles that can change, part-state / collapse / blocker events, budgeted rebuilds equal to a fresh bake) and the
tactical layer (CW11: cover points, observer clusters with part-aware visibility and exposure, role-scored perches,
spawn -> objective lanes and chokes in the `TACT` chunk; exact run-time lines of sight; a danger cost overlay), ground
vehicles (CW6), boats (CW7), air (CW8), the multimodal planner (CW9), steering (CW10), and (2026-12-04) the nemesis
bridge (CW12: nemesis's `NavWorld` over causeway, its leg executor, anti-mobbing and perch use, seven headless bot
scenarios with verified replays), the battlefield-opfor host's offline part (CW13: nemesis by git revision, budgeted
rebuilds in the bridge), and the validation gates (CW14, docs/05-plan.md 5.9: the suite's bot gate on 20 BFBC2 levels,
2,379 of 2,396 routes, 1 better / 20 equal / 1 worse than NavKit; bake time, size, memory, query and rebuild figures;
determinism across threads and i686; destruction rebuilds equal to fresh bakes on three levels). Next: retiring
NavKit from the MP path (CW15).

| Crate | What | Dependencies |
|---|---|---|
| `causeway-format` | the on-disk containers, zero-copy views, the `CWLZ1` codec, JSON / OBJ debug export | none |
| `causeway-build` | the baker (`cwtool`, `cwtool tbench`), the synthetic corpus, vehicle, water, steering, air, multimodal and tactical scenes, the water layer and its links (CW7), the air bake (CW8), the tactical bake (CW11), the goldens, `cwvbench`, `cwsbench`, `cwabench`, `cwmbench` | `causeway-runtime` (for `HPA0`), `rayon` behind `parallel` |
| `causeway-runtime` | load a `.cwnav` in place, tile revisions, hot-swap; nearest, A*, funnel, raycast, cost overlays, HPA*, time-sliced planner; ground vehicle planning (CW6: lattice hybrid A*, shots, receding horizon, speed profiles); boats on the water layer and its `WATR` transition links (CW7); air (CW8: flight field, helicopter A* on altitude bands, Dubins-airplane, lanes, parachute links); the multimodal planner (CW9: one search over walking, driving, boats, aircraft, parachutes and swimming with time and a pluggable danger term, seat reservations, lazy legs, replanning from any mode); the tactical layer's queries (CW11: `tact`) | none |
| `causeway-steer` | steering: infantry follower, ORCA crowd with navmesh walls, ground and aircraft trackers, `SteerOutput` (CW10) | `causeway-format`, `causeway-runtime` |
| `causeway-nemesis` | the bridge to nemesis (CW12): `CausewayNav` implements nemesis's `NavWorld` (multimodal plans with nemesis's threat costs as the danger term, seat reservations, vehicle registry, nav events with rebuilds, cover / sight / exposure / perches / lanes, avoidance); `Bridge` the single-domain `NavBackend`; headless bot scenarios (`tests/scenarios.rs`, goldens in `goldens/nemesis.txt`) | `causeway-format`, `causeway-runtime`, `causeway-steer`, nemesis's `nemesis-proto` and `nemesis-nav` (by git revision, pinned in the workspace `Cargo.toml`); tests add `causeway-build`, `nemesis-core`, `-ai`, `-sim` |

Checks: `powershell -File scripts\ci.ps1` (fmt, clippy `-D warnings`, tests on x86_64 and i686, `--locked`; the
toolchain is `rust-toolchain.toml`'s, Rust 1.100.0 as in battlefield-opfor; tests build optimised, `[profile.test]`
opt-level 2 with debug assertions). nemesis comes by git
revision (since CW13), so a clean clone builds alone. To work against a sibling `../nemesis` checkout, add a gitignored
`.cargo/config.toml` with `[patch."https://github.com/mathewsbinny/nemesis.git"]` entries (`nemesis-proto`, `-core`,
`-nav`, `-ai`, `-sim` = `{ path = "../nemesis/crates/<name>" }`); never commit it, nor a `Cargo.lock` written under it
(`cargo metadata --locked` in a clean clone must pass).

| Document | What |
|---|---|
| [docs/01-nemesis-analysis.md](docs/01-nemesis-analysis.md) | What the nemesis framework's navigation does and needs |
| [docs/02-integration.md](docs/02-integration.md) | The boundary between causeway and nemesis, the data formats, the run-time update API, the BFBC2 adapter |
| [docs/03-techniques.md](docs/03-techniques.md) | The techniques, component by component, with parameters |
| [docs/04-bfbc2-feasibility.md](docs/04-bfbc2-feasibility.md) | Measurements on real BFBC2 levels and build-time estimates |
| [docs/05-plan.md](docs/05-plan.md) | Phased rounds with hours, retirement of NavKit, risks, open questions |
| [docs/06-format.md](docs/06-format.md) | The on-disk formats as built (rounds CW1-CW11) |

Licence: MIT OR Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)); decided
2026-12-03 (docs/05-plan.md, 5.6).

Credits: the voxel pipeline follows the ideas of Recast / Detour by Mikko Mononen (zlib licence); causeway's code is
its own.
