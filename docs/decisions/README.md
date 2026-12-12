---
title: Decision records
type: readme
audience: developer
status: current
owner: docs
last-reviewed: 2026-12-12
---
# Decision records

Each record states one decision that shapes causeway: its context, the decision and its consequences. A decision
that is overturned keeps its record, marked superseded, and a new record states the new decision.

| Record | Decided | Status |
|---|---|---|
| [0001. causeway is MIT OR Apache-2.0](0001-mit-or-apache-2-licence.md) | 2026-12-03 | accepted |
| [0002. causeway is its own engine-agnostic repository, with dependency-free run-time crates](0002-engine-agnostic-scope.md) | 2026-12-03 | accepted |
| [0003. causeway replaces NavKit and k-navbuild for injected bots](0003-navkit-retirement.md) | 2026-12-03 | accepted |
| [0004. Tiled voxel navmeshes per agent class, with a part-tagged tile cache](0004-tiled-voxel-navmesh.md) | 2026-12-03 | accepted |
| [0005. The .cwnav format grows by minor versions and optional chunks](0005-cwnav-format-versions.md) | 2026-12-03 | accepted |
| [0006. One planner over every locomotion domain, joined by transitions](0006-multimodal-domains.md) | 2026-12-03 | accepted |

To add a record, copy the shape of an existing one, take the next free number, and add a row here.
