---
title: 0002. causeway is its own engine-agnostic repository, with dependency-free run-time crates
type: decision
audience: developer
status: accepted
owner: workspace
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0002. causeway is its own engine-agnostic repository, with dependency-free run-time crates

## Context
The nemesis bot framework needs navigation data richer than its own grid and waypoint graph: agent classes,
vehicles, boats, aircraft, transitions between them, and destruction. The first user is an offline BFBC2 host, but
the navigation problem is not specific to BFBC2. Where the code lives decides who else can use it and what it may
depend on: nemesis has a zero-dependency, engine-agnostic rule, and the run time is linked into a 32-bit game host.

## Decision
- causeway is its own repository, written in Rust, with five crates: `causeway-format`, `causeway-build`,
  `causeway-runtime`, `causeway-steer` and `causeway-nemesis`.
- It knows no engine and no product. Engine adapters live with the engine's tools (for BFBC2, `bc2-causeway` in the
  bfbc2-tool-suite); hosts feed run-time events from their own code (for BFBC2, battlefield-opfor).
- nemesis never depends on causeway. nemesis owns the `NavWorld` trait in nemesis-nav, and the `causeway-nemesis`
  bridge implements it ([integration](../explanation/integration.md) 2.1, 2.4).
- The run-time crates (`causeway-format`, `causeway-runtime`, `causeway-steer`) have no external dependencies. The
  build crate may use `rayon`, behind its `parallel` feature, and must write the same bytes single-threaded.

## Consequences
- A new engine writes an adapter that produces a `.cwscene` and a host that feeds `NavEvent`s; causeway itself does
  not change.
- The docs hold no engine-specific facts. BFBC2 facts live in the suite's spec and battlefield-opfor's docs.
- causeway carries its own codec, BV tree, heap and curve code instead of crates.
- nemesis stays usable without a bake step: its own backends remain for 2-D games, tests and synthetic arenas.

## Alternatives considered
- causeway implements nemesis's old two-method `NavBackend` only: insufficient (no classes, legs, link kinds,
  raycasts, change notices or costs). The bridge still implements it, so old callers keep working.
- nemesis depends on causeway: rejected; it breaks nemesis's rules for every other host.
- causeway replaces nemesis-nav: rejected; nemesis must work without baked data.
- causeway inside nemesis as `nemesis-nav2`: not now. A separate repository may carry the build-time `rayon` that
  nemesis refuses, and serve users outside nemesis, such as an editor's path previews.
- The BFBC2 adapter inside causeway or in battlefield-opfor: rejected; the suite already owns every BFBC2 reader.
