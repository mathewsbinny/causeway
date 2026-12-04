# 7. BFBC2 run-time events for causeway's dynamic layer (CW-RE1)

Round CW-RE1, 2026-12-03. Static reading of `BFBC2Game.exe` (PC, build 795745) through the suite's decompiled
database and the executable's bytes. The game was not launched; nothing here has been confirmed in a live run.
Addresses are virtual addresses in that build. Status words: **observed** (read in the code), **inferred** (follows
from the code and the data but a link was not read directly), **open**.

Short answers:

1. Part state changes are already announced by the game: the server posts a **message on channel 0x23** for every
   destructible part that changes health state, for every object that is destroyed, and for model-group members.
   DICE's own AI listens to that channel. The host can register its own listener the same way, with no code patch.
2. **Craters do not deform collision.** A crater is a 2-D record (position, width, depth) sent from the server to the
   clients, where it goes to the visual terrain (the destruction mask) and to an effect. No physics or height-field
   code is on the path. `NavEvent::Crater` is not needed for BFBC2; craters change only the look (and cover, if
   wanted, from the same message).
3. **No openable doors, gates, lifts or moving bridges.** Walkability changes only by destruction, loose physics
   objects (bangers, debris) and vehicles (live or wrecked).
4. Vehicle pose: the entity's world matrix. Seats: the vehicle's entry components, each holding its occupant. Arrival
   and removal: the vehicle constructor and destructor; death: health 0.

## 7.1 Destructible parts: where the state changes

### The state change (observed)

| Step | Address | What |
|---|---|---|
| bullet hit (server) | 0x722990 | finds the hit entity's component for the hit physics part (entity vtable +0xD4), and if it is a `ServerComponent` calls its damage method (component vtable +0xD4) |
| contact damage (static model) | 0x70F720 | the same component call for collisions |
| part damage | 0x6F2C00 | `ServerPartComponent`'s damage (reached through vtable +0xD4 then +0x10C; also called by vehicle components). Returns at once if `Server.IsDestructionEnabled` is false |
| health | 0x6F2C00 | part health at component +0x5C, clamped to [0, the healthiest state's Health]; the state thresholds (each `HealthStateData.Health`) at +0x54 |
| **state byte** | **0x6F3051** | the new health-state index is written to component **+0x40** (signed byte; index into the part's `HealthStates`, lowest health first, DSTR-STATE-2), after the walk over the thresholds |
| state effects | 0x6F24F0 | explosion, effects and spawned banger of the new state |
| mesh / collision switch | 0x6F2C00 | the owner (component +0x3C) hides the old state's part (vtable +0xC8) and shows the new one (vtable +0xC4) |
| listener: damage | 0x6F2F13 | before the state walk, part listener (component +0x58) vtable +4, on every hit |
| **listener: state changed** | **0x6F33A5** | after the change, part listener vtable +0, only when the state index changed |

A part's **index** in its object is the word at component **+0x60**, written by 0x71EB50 (`ServerStaticModelEntity`):
it walks the object's components in order and numbers the `ServerPartComponent`s 0, 1, 2 ... (other component types
are skipped), storing each part in the object's part list (object +0x50 .. +0x54) and pointing its listener (+0x58) at
the object's sub-object +0x4C. So the index is the ordinal of the `PartComponentData` among the blueprint object's
`Components`, which is the order an offline baker reads (doc 04, DSTR-STATE-1). That the component list is built in
the data's `Components` order is inferred (the creation loop was not read).

### The object's handler (observed)

For a `ServerStaticModelEntity`, the part listener's state-changed slot is 0x722410, which calls **0x71EC60**
(object, part index, ..., the health delta, the maximum health, the new health). 0x71EC60:

1. builds the list of parts that changed with this one (0x71C110 / 0x718900 / 0x714020), then for each posts a
   **channel 0x23, type 0x10** message (built at 0x71EE51 - 0x71EED2; message vtable 0x1426940) and a score
   message (channel 0x2C, 0x54E8B0 with event 0x4B);
2. counts the object's parts (0x7A0740, 0x78F0B0, 0x78F0A0, 0x78F090, 0x7A07B0) and finds its ruin part (0x7A7EF0);
3. when every part that counts is gone and the object is not yet marked (object +0x6C bit 1): raises an entity event
   (hash 0x91E7C507), posts **channel 0x23, type 0x14** (object destroyed; built by 0x6F59D0 at 0x71F193, posted at
   0x71F1AF) and sets +0x6C bit 1; with no ruin part it also sets bit 2;
4. **collapse**: when the object has a ruin part still standing and (destroyed parts / counted parts) x 100 reaches
   `DestroyRuinPartPercentage` (data +0x140, read at 0x71F20B), or all counted parts are gone: raises an entity event
   (hash 0xD868EBD6), then either waits `AboutToBeDestroyedTime` (data +0xB8, at 0x71F2CA; a timer through 0x627640
   whose callback 0x7188E0 calls the collapse) or calls the collapse **0x714F20** at once. 0x714F20 posts the score
   event 0x42, sets +0x6C bit 2, and damages the ruin part (object +0x64) past its full health through the same part
   damage, so the ruin's own state change arrives as another type 0x10 message.

So DSTR-STATE-7 (the ruin at 75 %) is now observed: the collapse test is in 0x71EC60, not a separate system.
`ManyPartsDestroyedPercentage` (+0xBC) is not read on this path.

### The messages (observed)

The server's message manager is `*(0x547BF0() + 0x18)`: vtable +8 registers a listener for a channel
(`register(channel, listener)`), +0xC unregisters, +0x1C posts (`post(channel, message)`). A message's vtable +4
returns its type; its payload starts at +0x28. A listener is an object whose vtable +4 is
`onMessage(channel, type, message, extra)` (thiscall, returns 16 bytes of arguments). DICE's AI registers one at
0x59E610 for channels 0x11, 0x14, 0x15, 0x16, 0x1A, 0x22 and **0x23**; its handler 0x5AF790 reads types 0x10, 0x11,
0x13 and 0x14 of channel 0x23 (KYRT-DYN-3).

Channel 0x23 messages:

| Type | Posted by | When | Payload |
|---|---|---|---|
| 0x10 | 0x71EC60 (0x71EED2) | a static-model part changed health state | +0x28 part index; +0x2C part name (`GameObjectData.Name` of the `PartComponentData`, from 0x78ECE0); +0x30 / +0x40 the part's box min / max (world); +0x50 the object entity; +0x54 the damage giver's player; +0x58 the health delta; +0x5C the part's maximum health; +0x60 the new health (0 = destroyed); +0x64 the object's `DisablePathfinding` |
| 0x11 | 0x70AB60 (0x70AD63) | a list of part states applied to a static model in one go (through 0x6760A0, a method that dispatches to static models 0x70AB60 and effects 0x668C10; its class was not identified) | +0x28 object id (entity +8); +0x2C part index; +0x30 part name; +0x40 the part's centre; +0x50 destroyed (byte); +0x54 `DisablePathfinding` |
| 0x12 | 0x70AE10 (0x70AE99) | every damage to a static-model part (from the damage listener 0x70F910), then entity event 0xABF46ECB | not decoded |
| 0x13 | 0x70FD60 (0x70FFC6) | a **model-group member's** part changed state (from 0x718F60, called by `ServerStaticModelGroupEntity` 0x71C210, and 0x725340) | +0x28 the member's object id (0xAAE090 on the member's physics instance); +0x2C part index within the member; +0x30 part data; +0x40 / +0x50 box; +0x60 destroyed (byte) |
| 0x14 | 0x71EC60 (0x71F1AF) | a static-model object destroyed | built by 0x6F59D0: +0x28 type; +0x2C the object entity; +0x30 / +0x40 box; +0x50 transform; +0x90 `DisablePathfinding` |
| 0x15 | 0x70AB60 (0x70ADEF) | object flags applied with a state list | as 0x14 |
| 0x16 | 0x7043B0 (0x70444E) | a static model added to the world (its vtable +0x94, after the physics add 0x699120) | as 0x14 |

### Object identity (inferred, strong)

The id DICE's AI uses for an object is the entity's word at **+8** (type 0x10: `*(message+0x50)+8`; type 0x11:
message +0x28). The AI looks a part up with the key {part index, entity +8} (0x5AD8D0 -> 0xF24F00) in a table built
from the level's `DestructibleLocalPathfindingParts`, whose `DestructiblePartId` is {`PartIndex`, `ObjectEnumeration`}
(KYRT-DYN-3, typeinfo). DICE's own lookup therefore only works if entity +8 equals the `ObjectEnumeration` DICE's
tools wrote, and OPFOR's Nelson Bay cull work found that `ObjectEnumeration` follows the placed object's
`Enumeration` (its static cull slot, LEVEL-SLOT-1, CULL-SLOT-2). For model-group members the id is read from the
physics instance (0xAAE090); that it is the member's `SpawnDatas[].Enumeration` (the client cull-tree leaf,
CULL-SLOT-1) is inferred the same way. The physics add 0x699120 also stores entity +8 plus 1 in the physics body.
Where entity +8 is written was not found (the entity constructors set it to 0).

The offline baker can therefore key parts by **(placed object `Enumeration`, PartComponentData ordinal)** for placed
objects and **(member `Enumeration`, part ordinal)** for group members, with the part **name** (message +0x2C, type
0x10) and the object's position (the entity's matrix, 0x610A20) as a cross-check. A live check that entity +8 equals
`Enumeration` on one level is the first thing CW13 should do.

### The hook (recommendation)

- **Preferred: a channel-0x23 listener**, registered like DICE's AI (0x59E610): an object whose vtable +4 handles
  `(0x23, type, message)`. Type 0x10 gives `PartState { object: entity +8, part: +0x28, state }` and the destroyed
  flag (+0x60 == 0); type 0x13 the same for group members; type 0x14 gives `ObjectCollapsed`/destroyed (the ruin
  itself arrives as a type 0x10 for the ruin part). The new **state index** is not in the message: read it from the
  part component (+0x40) through the object's part list (+0x50, index +0x28), or take destroyed / not destroyed from
  +0x60 (84-86 % of parts are two-state, doc 04). No code is patched; the message manager calls the listener.
- Whether delivery is immediate or queued to the end of the frame was not read; either is fine for a nav rebuild.
- Fallback: a detour on 0x71EC60 (all static-model part changes and the collapse) and 0x718F60 (group members), or on
  the state write at 0x6F3051 (every `ServerPartComponent`, vehicles included).
- `DisablePathfinding` (`PdtNever` 0, `PdtWhenAlive` 1, `PdtWhenDestroyed` 2, `PdtWhenPartDestroyed` 3) is DICE's
  hint for their local-pathfinding layer, not a geometry fact: the host forwards every part change, whatever its
  value, and causeway rebuilds from its own part-tagged spans.

## 7.2 Craters (observed: no collision deformation)

- The server explosion 0x6A1B80 looks up the material relation of the explosion and the hit material (0x6E44A0). Only
  when the hit entity is the `ServerTerrainEntity` (class check at 0x6A1CB8) does it ask for the terrain-destruction
  relation (`MaterialRelationTerrainDestructionData`, Depth +0x10, Width +0x14; the only call site of 0x6E44A0 that
  asks for it is 0x6A1CEB), and then calls **0x6F7620**(position, Depth, Width).
- 0x6F7620 packs width x 10 and depth x 10 into two bytes (0x14D9408 = 10.0), builds a record with the position
  (0xBEEC40) and sends it to the clients through the terrain entity's network channel (0x66A9E0). When a server setting
  flag is set it also hands the same record to a local sink (0x623290: x, z, width, depth as a half float).
- The client handler 0x8F23C0 unpacks it (0x6124D0 width, 0x612500 depth) and passes it to the visual terrain entity
  (`VisualTerrainEntity`, created by the client terrain constructor 0x8D8F50; vtable +0x18 with a one-record list),
  to another client system (`+4 -> +0x94`, vtable +0xCC, with the position and width; not identified) and plays the
  terrain material's destruction effect (`EmitterParameter1`).
- Nothing on the server or client path calls physics, the Havok height-field shapes or the `TerrainHeightfield` data.
  The record is 2-D (x, z) and quantised to 0.1 m steps: it is the destruction-mask stamp of DSTR-TERR-2.

So BFBC2 has no run-time terrain or collision deformation: Destruction 2.0's "ground deformation" is visual (the
dynamic mask and decals). `NavEvent::Crater` stays in the API for other engines; the BFBC2 host never sends it.
(Craters could still be fed to the tactical layer as cosmetic cover hints; the 0x6F7620 call is the place.)

## 7.3 Doors, gates and other movers

- No openable doors or gates exist in the code or the data: the reflected classes have no door, gate, lift, elevator
  or moving-platform entity (`EventGateEntityData` is a logic gate for events), and doc 04's door- and gate-named
  objects are static models whose leaves are destructible parts. Doors open only by being destroyed (type 0x10).
- Things that change walkability at run time:
  - **destructible parts and collapses** (7.1), including fences, sandbags, walls and the `ruin_downed` state;
  - **bangers and loose parts** a state spawns (`SpawnedBanger`, `LoosePartPhysics`, 0x6F24F0; DSTR-PART-2): dynamic
    physics objects -> `DynamicBlocker`;
  - **dynamic props** (`DynamicModelEntityData`, `RigidModelEntityData`, `BangerEntityData`: oil drums, pallets, slot
    0 objects of CULL-SLOT-2) -> `DynamicBlocker`, from their entity transforms;
  - **vehicles**, live and destroyed (7.4).
- Animated static models (`StaticModelEntityData.Animation` / `AnimTrees`, visual transform modifiers such as
  rotation) exist in the data model; whether any placed one moves collision across walkable ground was not checked
  (CW4 can count them in the data).

## 7.4 Vehicles

| Need | Where | Status |
|---|---|---|
| list of vehicles | `ServerVehicleEntity` constructor 0x6B3160 and destructor 0x6A6D00 (hook both), or the engine's class query used by 0x728260 (`0x4FE190(0x1BF2400)` in an AABB) | observed (earlier research) |
| class | entity data +0xC, `NameSid` +0x210 (already used by battlefield-opfor) | observed |
| pose | world matrix 0x610A20(entity), translation +0x30 | observed (BOT-GS-2) |
| velocity | not located; take the difference of poses per tick | open |
| seats | vehicle +0x90: array of entry components, one per seat in `EntryOrderNumber` order (0x6979B0(seat)); an entry's occupant `ServerPlayer` at entry **+0xE8** (0 = empty; read by `enterEntry` 0x5725E0) | observed |
| seat changes | `ServerPlayer::enterEntry` 0x5725E0(vehicle, seat) -> 0x55B3C0 (sets the player's fields), exit 0x55B5F0 | observed |
| player side | while seated: `ServerPlayer` **+0xC5C** vehicle and **+0xC58** seat; +0xC6C the controlled entity and +0xC68 its entry index (the vehicle and seat, or the player's own soldier and 0 on a `ServerSoldierEntryComponent` seat); +0xC64 / +0xC60 the last vehicle and seat after leaving | observed |
| destroyed | health 0: getHealth 0x68ED20 -> 0x61A360 (minimum over the health zones), applied in 0x6BE4D0 through 0x6A77C0 | observed |
| gone | destructor 0x6A6D00 | observed |

`SeatOccupancy` can be produced by polling the entry array once a tick (cheap: a few pointers per vehicle) or by a
detour on 0x55B3C0 / 0x55B5F0. `VehicleGone` should fire on the destructor; between health 0 and the destructor the
wreck is a `DynamicBlocker` (how long wrecks stay was not read).

Note for battlefield-opfor: `opfor_nemesis.rs` names `ServerPlayer` +0xC68 "entity" and +0xC6C "vehicle" (unused
constants). In the server player, +0xC6C is the controlled entity and +0xC68 an entry index; the vehicle is +0xC5C.

## 7.5 What CW5 / CW13 take from this

- `PartState { object, part, state }`: object = entity +8 (= placed `Enumeration`, inferred), part = PartComponentData
  ordinal (+0x28; name at +0x2C), state = the component's +0x40 byte, or destroyed from +0x60.
- `ObjectCollapsed { object }`: type 0x14 (object destroyed) and the ruin part's type 0x10; the collapse decision is
  0x71EC60 (75 % rule) and 0x714F20.
- Group members: type 0x13 with the member's id and part ordinal.
- `Crater`: never sent by BFBC2.
- `LinkState`: never sent by BFBC2 (no doors).
- `VehiclePose`, `SeatOccupancy`, `VehicleGone`: 7.4.
- First live checks (CW13, user-approved run): entity +8 against `Enumeration` on one level; the 0x23 listener firing
  for a wall, a fence (group member) and a house collapse; whether message delivery is in-frame.
