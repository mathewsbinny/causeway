---
title: 0004. Tiled voxel navmeshes per agent class, with a part-tagged tile cache
type: decision
audience: developer
status: accepted
owner: nav
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0004. Tiled voxel navmeshes per agent class, with a part-tagged tile cache

## Context
Bots need walkable surfaces that respect each agent's size, step and slope, on levels a few kilometres wide with
stairs, multi-storey houses, bridges and hundreds to thousands of destructible objects. Destruction is per part: a
house is many wall parts, each with its own states. A level must bake in under a minute or so, the result must be
byte-identical on every machine, and the run time must fit a 32-bit host and rebuild what destruction changes within
a tick's budget.

## Decision
- **Voxels:** each agent class gets its own navmesh layer, built with Recast's stages (span heightfield, walkable
  filters, compact heightfield, distance field, watershed regions, contours, polygons, detail mesh, BV tree). The
  code is causeway's own, not a port ([techniques](../explanation/techniques.md) 3.0, 3.2).
- **Tiles:** the world is cut into fixed tiles, baked independently and merged in tile order, so a bake runs in
  parallel and the output does not depend on the thread count. Vertices are quantised to cells and stored as u16.
- **Shared rasterisation:** the finest ground class rasterises once (infantry: 0.2 m cells, 0.1 m cell height); a
  class whose cells are whole multiples (vehicles: 0.6 m / 0.2 m) reads the same cache tiles.
- **Part-tagged tile cache:** every cached span records the destructible part and state that produced it, and the
  spans of each part's later states are cached too, inactive. Destruction switches spans on and off in the tiles the
  part touches and rebuilds those tiles from the cache, without rasterising at run time
  ([techniques](../explanation/techniques.md) 3.4).
- **Breach links:** a part that separates two walkable regions gets an inactive breach link, so a planner can route
  through a wall the agent can destroy.

## Consequences
- A rebuilt tile must equal a fresh bake of the same part states; the destruction gate checks it
  ([validation gates](../reference/validation-gates.md)).
- The `.cwnav` carries the compressed tile cache and a part-to-tile index beside the navmesh tiles
  ([file formats](../reference/file-formats.md) 6.3.2, 6.3.5).
- HPA* runs over the tile portals for long routes ([techniques](../explanation/techniques.md) 3.3).
- Cell size sets the smallest doorway and step that are walkable; it is a per-class bake setting.

## Alternatives considered
- Pre-baked tile variants per destruction state: rejected. A tile with k independent parts has 2^k states; baking
  only "intact" and "destroyed" is wrong for every partial state, which are the ones that matter.
- A coarse sample grid with a finer pass for detailed sectors (the NavKit approach): rejected for one pipeline at the
  right resolution ([decision 0003](0003-navkit-retirement.md)).
- Vendoring or porting Recast line by line: rejected. Per-span part tags, integer-only outputs, Z-up, no `unsafe`,
  the i686 fit and the chunked format all cut across Recast's data layout.
- A sparse voxel octree for air: deferred; a 2.5-D flight field covers the measured levels
  ([techniques](../explanation/techniques.md) 3.7).
