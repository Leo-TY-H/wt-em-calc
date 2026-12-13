# Frame order, command commit and the dispenser gate

Continuation of the stopped recovery (rows CM-04, CM-05, LIVE-01 and the phase part of
LIVE-03 / CM-14). Authority: aces.exe 2.61.0.69 (`fe6c093c…f821d6`). Method: original
instructions and Ghidra exports of the named functions. It completes
`current-ir-ecs-phase.md`, `current-controls-recovery.md`, `current-ir-fm-integration.md`
and `current-radar-warnings.md`; where they left a question open the answer is here.

## 1. One rendered frame — `1402d2370`

`dt` is the frame duration, `t` the selected game clock (`world+0x2e0`, or the replay /
session clock when one is active). In this order:

1. `ActUpdateInput` (event `6123161e`, payload `t`, `dt`), profile name `ecs__act_input`.
   Scene subscriber `1402d5e00`: camera helper, `shortcuts_update 1402392d0`, then the
   human controller `140d6c080(controller = world+0x400, dt, …)`. Everything in
   `current-controls-recovery.md` and the automatic schedulers of
   `current-radar-warnings.md` run here, once per rendered frame, with the frame `dt`.
   They only write the **pending** flight-model controls (`FM+0x39e8…`): channel bits
   `+0x4268/+0x426c`, trigger bit `+0x423c`, latch `+0xa0e3`.
2. `dacoll__fetch_sim_res`.
3. `ecs__us_act`: stage 0 through `143431880` (unit updates), event `a45b5eec`, then for
   the normal session event `b293fb68`, the sensor pass `140f30f50` (it calls `140388a70`
   and then broadcasts the sensor event `1899739e`) and `140c795d0`.

So inside a frame: input and schedulers, then all unit physics and weapons, then the
warning receivers. A warning produced in frame N can change a command in frame N+1 at
the earliest.

## 2. Unit worker — `140391fc0`

For an aircraft (`unit+0x94` bits `0x8001`) with a valid id and none of the flags
`0x1000014`: `140de63a0`, the aircraft frame `140df52b0`, then `140e0cd90` (pose history).
Other aircraft states go to `140e60400`.

## 3. Aircraft frame — `140df52b0`

Two exclusive arms, selected by `unit+0x58 & 6`:

- **bits clear** (a unit this machine does not simulate): the frame-rate arm. The
  weapon controller `141489de0` is called once (`140dfad5b`, `dt` = frame, flag 1).
  The same test inside the controller reads a replicated byte instead of the flight
  model, which identifies this arm as the remote copy.
- **a bit set** (simulated here: the player's own aircraft offline or on the
  authority): the **tick loop** (`140dfb9xx…140dfc5xx`).
  - `step` = `FM+0x4ea8`; `tick` = `FM+0x15a8`; target = `trunc(t / step) + 1` minus a
    delay of `round(FM+0x4eac / step)` ticks; at most
    `round(max(1, world+0x1d4) × 1472bcb88 / step)` ticks per frame; a unit too far
    behind is moved forward ("leaping network unit").
  - per tick, in this order:
    1. **control commit**: with `FM+0x8270` clear, `memcpy(FM+0x2b08, FM+0x39e8, 0xee0)`
       (pending → committed; the virtual form of the same code is `143195320` /
       `143194f70`); otherwise the buffered controls of that tick (`143195410`).
       Then `FM+0x1860` bit 33 clear → reset `14385bad0` of the committed block
       (keeping `+0x2b34` and `+0x3320`); else bit 34 clear → triggers `+0x3324…`,
       the countermeasure words `+0x3388/+0x338c` and the listed fields are zeroed.
       `FM+0x4540 = 0`.
    2. `FM` virtual `+0x208(tick)`; event `9e2023e5` (tick, step) to the unit.
    3. the per-tick step `140e48740(unit, tick)` → `140e42db0`.
  - after the loop the remaining time is carried in `FM+0x4e9c` / `+0x4ea0`.

A frame shorter than a step runs no tick: nothing is committed and no weapon code runs
in that frame. A long frame runs several ticks, each committing the same pending block.

`140df52b0` also holds the client prediction arm (`unit+0x58 & 2` with `unit+0x90 &
0x100`): saved controls are replayed tick by tick (`143273ad0`, `143256c10`,
`1431a2930`). It is the network client's correction path, not a second weapon update.
`140e546a0` (the "Air virtual +0x130" of the earlier notes) takes a timed state record,
writes the unit pose and runs the controller twice with `dt = 0.01`; it applies a
received state and is not part of the recurring frame.

## 4. One tick — `140e42db0`

Call order (addresses ascending along the single path): `140ded420`, `140de8180`,
`140d09650`; flight-model step `143261d60` (`140e43f43`); `1431a2580`, `143270c20/c90`;
**mass refresh `1431a2930`** (`140e44851`, its own period and flags as recorded in
`current-ir-fm-integration.md`); `1431a83f0`, `143161790`; **weapon controller
`141489de0`** (`140e47e27`, `dt` = step, time, crew-modifier flag); `140de8820`;
`14147dcf0(controller, 7)`; **weapon update `1414c4e80`**, then the per-gun virtual
`+0x130` loop over the flat gun array with the seeds of `current-countermeasure-dispenser.md`
(`b = trunc(t / step) + 1`, array index `j`).

Consequences:

- A command written by the input update of frame N is committed by the first tick run
  afterwards and is seen by the weapon controller in that same tick.
- The mass refresh of a tick runs before that tick's releases; a release is reflected
  by the next refresh, not the current one.
- The release request, the gun update that turns it into a projectile and the
  synchronous count notification all happen inside the tick; the projectile's entity
  appears at the next creation drain (`current-ir-ecs-phase.md`).

## 5. Dispenser gate — trigger 14 in `141489de0`

Control interface (`controller+0x250`, vtable `146d971b0`, leaves in
`current-ir-fm-integration.md`): `+0x28(c)` committed trigger bit, `+0x30(c)` cached
trigger, `+0x38(c)` cache it; `+0x78(ch)` committed channel bit, `+0x80(ch)` cached,
`+0x88(ch)` cache it.

For the trigger loop entry `c = 14` (`14148be8x…`):

1. `pressed = +0x28(14)`, `was = +0x30(14)`.
2. For channel 0 then 1: if `+0x80(ch)` is clear, take `+0x78(ch)` into a 2-bit mask;
   then `+0x88(ch)`. The mask therefore holds the channels that **became** set.
3. `+0x38(14)`.
4. `fire = pressed && (was == 0 || mask != 0) && (unit+0xf68 bit 0x2000 clear)`.
   The flag bit is set by the race start hold and the player-swap action
   (`1412a53d0`, `1411a0980`) and cleared by the flight camera update; it is clear in
   ordinary flight.
5. Limits (`14147f7b0`): the next gun of the trigger (`14147f230`: pairs in array order,
   first pair with stock, fuller side, left on a tie) supplies virtuals `+0x1a8`,
   `+0x1b8`, `+0x1c0`, `+0x1c8`, `+0x1b0`; with no gun the defaults stay. The release is
   allowed when the flag is clear, `FM+0x8264 ≤` the first limit, `FM+0x8688 ≤` the
   second, the gear fraction and bay-door fraction (`FM+0x2b50`, `FM+0x2b64`, quantised
   to 1/255) lie in their ranges and the speed term lies in its range. The rocket-gun
   getters return the open sentinels (`current-cm-loadout.md`), so a countermeasure
   release passes for any finite state. The height check is skipped (`+0x230` false).
6. The paired selector then runs as recorded in `current-cm-loadout.md` (it reads
   `+0x78(0)` and `+0x78(1)` again for the flare and chaff passes).

So a release needs an edge: the trigger newly pressed, or a channel newly set while the
trigger is pressed.

## 6. Command words are bit histories — one point still open

The trigger and channel words are not plain flags:

- Input application `140deab90` (and the interface setter `14326d820`): triggers 0..2
  are only ORed with 1; triggers 3..15 use "pressed → `|= 1`; released → clear bit 0
  **only if bit 1 is set**"; the two channel words are only ORed with 1.
- The scripted setter `1411344f0` and interface slot `+0x20` (`14326d870`) write the
  committed word as `value + word × 2`.
- `143861810` merges two control records as `(A.word << n) | (B.word >> m)`.
- The program emit steps replace bit 0 (`1472d73b8/3c4` tables) and never clear it
  when idle; the AI program `1407f7e10` clears it itself.

These only make sense if bit 0 of each word moves to bit 1 once per tick (bit k = the
state k ticks ago), which is also what re-arms the edge gate of section 5 after the
key is released and between two program emits. That per-tick shift was **not located**:
it is not in the commit (`140dfbfc0…140dfc147`), not in `143193e60`, `140df4a20`,
`140e429a0` (a pending ← committed copy for carried units only) or the control-block
methods `14385bad0`, `14385c860`, `143195410`, and no instruction addresses the
pending words `FM+0x4204…+0x4270` with a shift. It is reached through a pointer. Until
it is found, the number of ticks a pressed bit stays visible, and therefore the exact
spacing of repeated releases, is not established.

## 7. Projectiles in the frame (LIVE-03, partly)

The stage-0 systems are registered in `1402d9280`. Three matter here:

- `main_update_tick_updater_es` (callback `1402d7300`, a jump to `140388f70` with the
  event's `dt`): the world update. Its profile sections run in this order: `ai_update`,
  `updateJetwash`, the unit-to-unit collision passes, `updateModels` (the unit workers
  of section 2, hence the aircraft ticks and their weapon updates),
  `updateMultipointVisibility`, **`projectilesMove`** (`1402fa580`: `moveBullets`,
  `moveRockets`, `moveBombs`, `moveTorpedoes`, `movePayloads`, each an entity query),
  `updatePlayers`, then the deferred queue flush.
- `main_update_tick_updater_always_es` (callback `1402d4350`, a jump to `140388db0`):
  **`projectilesInteract`** (`1402f9f20`: the interaction passes including
  `processAllRocketInteractions 1402fa1c0`, payload and jettisoned stores).
- `main_update_scene_tick_world_es` (`1402d6d50`): the interpolation tick.

After stage 0 the frame calls `140f30f50`: `140388a70` starts the queued projectile
trace jobs once per frame (pool `147b7a118`, the Rocket query pool of
`current-cm-recovery.md`) and updates the world object, then the sensor event runs.

So a countermeasure released in an aircraft tick of frame N is created during
`updateModels`, appears at the next creation drain, is moved by `projectilesMove`
(which queues its swept trace), has that trace run before the sensor pass of the same
frame, and has the result consumed by `projectilesInteract`.

**Open:** the position of `projectilesInteract` relative to the world update inside
stage 0 (the two systems are ordered by the entity-system scheduler from their
before/after lists, not by a direct call), i.e. whether a trace queued in frame N is
consumed at the end of N or the start of N+1.

## 8. Status

- CM-05 (paired selection, admission): **RECOVERED** — parent gate in section 5,
  mount settings in `recovery-cm-loadout-selection.md`, selector in `current-cm-loadout.md`.
- CM-04 (programs, timers, held input) and LIVE-01 (control sampling and per-tick
  order): **PARTIAL, narrowed to section 6**. Frame order, tick loop, commit, per-tick
  order and the consuming gate are recovered (sections 1 to 5) for the unit simulated
  on this machine; the network client's prediction arm is out of the simulator's scope.
  Open: the per-tick shift of the command words.

Not claimed: any port or numerical test of these paths.
