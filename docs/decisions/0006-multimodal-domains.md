---
title: 0006. One planner over every locomotion domain, joined by transitions
type: decision
audience: developer
status: accepted
owner: nav
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0006. One planner over every locomotion domain, joined by transitions

## Context
A soldier who walks 300 m to an objective may arrive sooner by running to a jeep, driving and dismounting; a squad may
land from a boat or jump from a helicopter. If each domain (foot, ground vehicle, boat, aircraft, parachute,
swimming) has its own planner, the choice between them is made by hand-written rules that cannot weigh time, danger
or seat availability together, and every switch between domains is a special case in the bot code.

## Decision
- **Layers per domain:** walking and driving use navmesh layers per agent class
  ([decision 0004](0004-tiled-voxel-navmesh.md)); boats use a water layer; aircraft use a 2.5-D flight field with
  helicopter search on altitude bands and Dubins-airplane curves for fixed wing.
- **Transitions join them:** board and dismount at vehicle seats, beach and dock, take off and land, parachute,
  ladders, jumps and drops, breaches and doors. Board nodes follow the vehicle's live pose.
- **One search** runs over (node, mode, vehicle) on the abstract graphs plus the transition nodes. Mode changes only
  on a transition edge, which has a time cost and a precondition checked at query time (seat free and not reserved,
  class allowed for the team).
- **Costs are times**, plus a pluggable danger term (nemesis supplies it from each bot's beliefs), so walking,
  driving and flying compete on one scale.
- **Seats are reserved** with a deadline; arbitration is deterministic.
- **Legs are refined lazily:** a plan is a list of legs, one mode and one controller each; only the current leg is
  refined to polygons or vehicle poses, the rest at execution time. A plan can be replanned from any mode.
- **Transitions are built per request** from the water and air layers and the live meshes, so no transition chunk
  is baked (`XLNK` stays a reserved id).

## Consequences
- nemesis's `NavWorld` speaks in legs and transitions ([integration](../explanation/integration.md) 2.4), and its
  leg executor swaps controllers at leg boundaries.
- A new domain is a new layer, its transitions and its controller; the search does not change.
- The multimodal scenarios (walk-drive-dismount, a boat beach landing, a helicopter pickup, a breach, a parachute
  drop) are goldens ([validation gates](../reference/validation-gates.md)).
- Part of a plan's time goes into per-request set-up; a cache per world epoch is the known next step if hosts plan
  often.

## Alternatives considered
- Separate planners per domain with rules to choose between them: rejected; the choice could not weigh time, danger
  and seats together.
- A baked cross-layer link chunk (`XLNK`): not needed. Transition points depend on live vehicle poses and seats, so
  they are built per request.
- One fine-grained search over every polygon of every layer: rejected; a cross-map plan would search millions of
  nodes. The abstract graphs keep it to a few thousand.
