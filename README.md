# causeway

A navigation-data builder and multimodal navigation runtime, written in Rust: tiled voxel navmeshes per agent
class, destruction-aware rebuilds, vehicle, boat and aircraft planning, and one graph that joins them through
transitions (boarding, dismounting, beaching, take-off, landing, parachuting, ladders, breaches).

It is engine-agnostic. Its first user is Project OPFOR's offline Battlefield: Bad Company 2 host, where it replaces the
legacy NavKit / k-navbuild path data for the Nemesis bots.

**Status:** foundation (round CW1, 2026-12-03): the workspace, the `.cwscene` / `.cwnav` formats, the tile-cache
rasterisation, a synthetic corpus and the golden ratchet. The navmesh pipeline (CW2) and the queries (CW3) are next.

| Crate | What | Dependencies |
|---|---|---|
| `causeway-format` | the on-disk containers, zero-copy views, the `CWLZ1` codec, JSON / OBJ debug export | none |
| `causeway-build` | the baker (`cwtool`), the synthetic corpus, the goldens | `rayon` behind `parallel` |
| `causeway-runtime` | load a `.cwnav` in place, tile revisions, hot-swap; queries from CW3 | none |
| `causeway-steer` | steering (CW10; stubs) | none |
| `causeway-nemesis` | the bridge to nemesis (CW12; stubs) | the two above |

Checks: `powershell -File scripts\ci.ps1` (fmt, clippy `-D warnings`, tests on x86_64 and i686).

| Document | What |
|---|---|
| [docs/01-nemesis-analysis.md](docs/01-nemesis-analysis.md) | What the nemesis framework's navigation does and needs |
| [docs/02-integration.md](docs/02-integration.md) | The boundary between causeway and nemesis, the data formats, the run-time update API, the BFBC2 adapter |
| [docs/03-techniques.md](docs/03-techniques.md) | The techniques, component by component, with parameters |
| [docs/04-bfbc2-feasibility.md](docs/04-bfbc2-feasibility.md) | Measurements on real BFBC2 levels and build-time estimates |
| [docs/05-plan.md](docs/05-plan.md) | Phased rounds with hours, retirement of NavKit, risks, open questions |
| [docs/06-format.md](docs/06-format.md) | The on-disk formats as built (round CW1) |

Licence: MIT OR Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)); decided
2026-12-03 (docs/05-plan.md, 5.6).

Credits: the voxel pipeline follows the ideas of Recast / Detour by Mikko Mononen (zlib licence); causeway's code is
its own.
