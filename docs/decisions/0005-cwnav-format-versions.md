---
title: 0005. The .cwnav format grows by minor versions and optional chunks
type: decision
audience: developer
status: accepted
owner: format
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0005. The .cwnav format grows by minor versions and optional chunks

## Context
A `.cwnav` is baked offline and loaded by hosts that may be built from an older or newer causeway. Each round of work
added a layer (the abstract graph, destruction indexes, air, water, tactics, concealment), and baked files are large
enough (tens of megabytes per level) that hosts should not have to re-bake for every change that does not touch the
data they use. At the same time, a host must never misread bytes it does not understand.

## Decision
- **One container** for both files: a 64-byte header (magic, major, minor, source hash) and a chunk table; each
  chunk has its own id and major.minor version ([file formats](../reference/file-formats.md) 6.1).
- **Majors break, minors append.** A reader refuses a different file major (`MajorVersion`) and reads a newer minor.
  It refuses a known chunk with a different chunk major (`ChunkVersion`) and reads a newer chunk minor; a chunk's
  minor revision may only append fields an older reader can ignore.
- **New layers are new chunks.** Readers skip chunks they do not know. Every chunk after `CLAS` is optional, so a
  reader takes any combination of them.
- **Every bake is written at the current minor.** The file minor names the newest chunk set the baker knows, not the
  chunks one file holds.
- **The source hash names the baker.** It covers the scene bytes, the settings and a baker version string of
  algorithm tags (`navmesh-2`, `hpa-1`, `cache-3`, `water-1`, and the air and concealment tags when they apply). A
  tag is bumped whenever the baker's output bytes change, so a stale bake is detectable.
- **The contract is pinned.** `goldens/contract.txt` records the file version, the chunks with their versions and
  the `META` keys per layer; changing it needs a recorded reason ([validation gates](../reference/validation-gates.md)).

The versions so far:

| `.cwnav` | Adds |
|---|---|
| 1.0 | the container, `CLAS`, `TILE`, `TCAC`, `PART`, `META` |
| 1.1 | `HPA0`, the abstract graph for HPA* |
| 1.2 | `PTIL` (part to cache records) and `BRCH` (breach candidates); tile-cache payload version 2 |
| 1.3 | `AIRF`, the air layer, written only for scenes with air classes |
| 1.4 | `WATR`, the water layer, for scenes with boat classes; coarse cache records keep the fine heights (`height_div`), which older readers refuse as a reserved field instead of misreading it |
| 1.5 | `TACT`, the tactical layer, for scenes with a foot class |
| 1.5 + `CONC` | the concealment layer, optional and additive, written when the scene has ground cover; the file stays 1.5 |
| 1.6 | `CONC` in every file, empty with its reason when the scene has no ground cover; a file without `CONC` is a stale bake (current) |

The current `.cwnav` is 1.6, with `CONC`; the `.cwscene` is at 1.0.

## Consequences
- An older host loads a newer file of the same major and ignores the layers it does not know.
- Making a chunk mandatory is a minor bump with a rule that a file at that minor without it is refused. The
  1.6 file (CONC-ALL) does this for `CONC`: every bake writes the concealment layer, empty with its reason when the
  scene has no ground cover, so a missing `CONC` always means a stale bake. 1.6 with `CONC` is the current version.
- A layout change that an older reader would misread needs a new chunk major or a new chunk.
- Re-baking is needed only when a host needs data the file lacks, or the stale-bake check says so.

## Alternatives considered
- A single version for the whole file, refused on any mismatch: rejected; every layer would force every host and
  every level to re-bake.
- Self-describing records (a schema in the file): rejected; the run time reads records in place with fixed layouts
  and no parser.
