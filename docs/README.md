---
title: causeway documentation
type: readme
audience: developer
status: current
owner: docs
last-reviewed: 2026-12-12
---
# causeway documentation

Every page, by type. New to causeway? Start with the tutorial.

## Tutorials
- [Get started with causeway](tutorials/getting-started.md): bake a synthetic scene, inspect it, and find a path
  from Rust.

## Reference
- [File formats](reference/file-formats.md): the `.cwscene` and `.cwnav` containers, chunk by chunk, and the
  `CWLZ1` codec.
- [Validation gates](reference/validation-gates.md): the goldens, determinism, destruction and scenario checks, and
  the benchmark tools.

## Explanation
- [Integration](explanation/integration.md): the dependency direction, nemesis's `NavWorld` trait, the run-time
  update API, engine adapters and hosts, and where steering ends.
- [Techniques](explanation/techniques.md): the voxel pipeline, HPA*, destruction, vehicles, boats, air, the
  multimodal planner, steering and the tactical layer, with their parameters.

## Decisions
- [Decision records](decisions/README.md): licence, scope, the NavKit retirement, voxel tiles, the `.cwnav`
  versioning rule and multimodal planning.

## Elsewhere
- [README](../README.md): what causeway is, the crates, and the licence.
- [CONTRIBUTING](../CONTRIBUTING.md): build, checks, goldens and the docs rules.
