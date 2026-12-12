---
title: Get started with causeway
type: tutorial
audience: developer
status: draft
owner: nav
last-reviewed: 2026-12-12
---
# Get started with causeway

In this tutorial you bake a navigation world from one of causeway's synthetic scenes, inspect it, time its queries,
and then find a path through it from Rust. It takes about 15 minutes, most of it the first build. At the end you will
have a `.cwnav` file and a small program that plans a path up a flight of stairs.

## What you need
- Windows, Linux or macOS with Rust. The repository's `rust-toolchain.toml` pins the version; `rustup` installs it
  on the first `cargo` command.
- A clone of causeway. nemesis comes by git revision, so the clone builds on its own.
- No game data: the synthetic corpus is built into `causeway-build`.

## 1. Write the synthetic scenes
The corpus is a set of small scenes that exercise the baker: stairs, a multi-storey house, a bridge, a destructible
wall, a ladder, a shore and a destructible bridge. Write them as `.cwscene` files:

```powershell
cargo run --release -p causeway-build --bin cwtool -- corpus scenes
```

The `scenes` folder now holds one `<name>.cwscene` per scene.

## 2. Bake one
Bake the stairs scene into a navigation world:

```powershell
cargo run --release -p causeway-build --bin cwtool -- bake scenes/stairs.cwscene stairs.cwnav
```

The baker voxelises the scene per agent class, builds the navmesh tiles, the tile cache and the abstract graph, and
writes them as one file ([integration](../explanation/integration.md) 2.5).

## 3. Inspect it
Validate the file and print a one-line summary:

```powershell
cargo run --release -p causeway-build --bin cwtool -- check stairs.cwnav
```

To look inside, export it as JSON, or as a Wavefront OBJ you can open in any 3-D viewer:

```powershell
cargo run --release -p causeway-build --bin cwtool -- json stairs.cwnav > stairs.json
cargo run --release -p causeway-build --bin cwtool -- obj stairs.cwnav > stairs.obj
```

## 4. Time the queries
`qbench` runs nearest-point, A*, HPA* and raycast queries between random pairs of points and prints their timings:

```powershell
cargo run --release -p causeway-build --bin cwtool -- qbench stairs.cwnav
```

## 5. Find a path from Rust
In a new binary crate, depend on `causeway-build` and `causeway-runtime` by path or by git, then bake and query in
one program. This follows the test `stairs_path_climbs_to_the_platform` in `crates/causeway-build/tests/queries.rs`:

```rust
use causeway_build::{BakeOptions, bake, corpus};
use causeway_runtime::{AgentClassId, World};

fn main() {
    let scene = corpus::scene("stairs").unwrap().to_bytes();
    let (nav, _report) = bake(&scene, BakeOptions::default()).unwrap();
    let world = World::load(&nav).unwrap();
    let infantry = AgentClassId(0);
    let path = world.find_path(infantry, [5.0, 13.0, 0.0], [15.0, 13.0, 2.0]).unwrap();
    println!("{} points, {:.1} m", path.points.len(), path.length());
}
```

The path starts on the ground, climbs the stairs and ends on the platform 2 m up. A host that loads a baked file
instead passes the file's bytes to `World::load`.

## What you built
You baked a source scene into a `.cwnav`, checked and exported it with `cwtool`, measured its queries, and planned a
path with `causeway_runtime::World`. Every engine uses the same steps: its adapter writes the `.cwscene`, the baker
writes the `.cwnav`, and the host loads it.

## Next steps
- [Integration](../explanation/integration.md): how an engine adapter, a host and nemesis use causeway.
- [Techniques](../explanation/techniques.md): how the bake and the planners work.
- [File formats](../reference/file-formats.md): the bytes of `.cwscene` and `.cwnav`.
