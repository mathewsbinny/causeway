---
title: 0003. causeway replaces NavKit and k-navbuild for injected bots
type: decision
audience: developer
status: accepted
owner: nav
last-reviewed: 2026-12-12
decided: 2026-12-03
---
# 0003. causeway replaces NavKit and k-navbuild for injected bots

## Context
Before causeway, bots in the offline BFBC2 host walked on path data rebuilt by NavKit and k-navbuild: a
reverse-engineered builder that aimed to reproduce DICE's Kynapse `.hpd` files byte for byte. Parity work cost months
and produced a format only Kynapse reads, with destruction left to a run-time obstacle layer and no vehicles, boats
or aircraft. [Techniques](../explanation/techniques.md) 3.12 lists the lessons.

## Decision
- Bots that a host injects (for BFBC2, multiplayer bots driven by nemesis) navigate on causeway data (`.cwnav`).
- The DICE-parity work on NavKit's builder stopped on 2026-12-03.
- DICE's own AI keeps DICE's `.hpd` data as shipped (the BFBC2 campaign and Onslaught).
- On 2026-12-04 this was extended: NavKit and k-navbuild retire altogether once causeway covers every path they
  served, and are archived in the bfbc2-tool-suite rather than deleted.

## Consequences
- causeway had to meet or beat NavKit on BFBC2 levels before the host switched. The suite's one-way bot gate
  measures it ([validation gates](../reference/validation-gates.md)).
- NavKit's BFBC2 readers and exclusion rules moved into the suite's `bc2-causeway` adapter as shared code.
- causeway's format is its own ([decision 0005](0005-cwnav-format-versions.md)) and owes nothing to `.hpd`.

## Alternatives considered
- Finish `.hpd` parity and drive injected bots through Kynapse data: rejected. The cost was high and the format has
  no place for vehicles, multimodal transitions or per-part destruction.
- Keep NavKit's builder frozen indefinitely beside causeway: the first plan (2026-12-03), replaced on 2026-12-04 by
  full retirement once causeway covers every path.
