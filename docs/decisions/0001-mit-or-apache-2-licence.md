---
title: 0001. causeway is MIT OR Apache-2.0
type: decision
audience: developer
status: accepted
owner: workspace
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0001. causeway is MIT OR Apache-2.0

## Context
causeway's run-time crates and its nemesis bridge are linked into the same game host as nemesis, which is licensed
"MIT OR Apache-2.0". The bfbc2-tool-suite, which holds the first engine adapter, is MIT. A licence had to be chosen
before the first public push, and it had to leave open the option of merging causeway into nemesis later.

## Decision
- The workspace is licensed **MIT OR Apache-2.0**, at the licensee's option: `LICENSE-MIT`, `LICENSE-APACHE` and the
  workspace `license` field.
- Recast / Detour (zlib) are read for their ideas and credited in the README; no code is vendored.

## Consequences
- causeway and nemesis can be linked, mixed or merged without a licence question.
- The suite (MIT) and other MIT projects can depend on causeway.
- A new dependency must allow this dual licence; the run-time crates have none
  ([decision 0002](0002-engine-agnostic-scope.md)).

## Alternatives considered
- MIT only, like the suite: rejected. It would differ from nemesis, which shares the host, and drop Apache-2.0's
  patent grant.
- A copyleft licence: rejected. It would bind every engine host that links the run time.
