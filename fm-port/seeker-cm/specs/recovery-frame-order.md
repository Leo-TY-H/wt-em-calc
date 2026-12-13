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
in that frame. A long frame runs several ticks; with `FM+0x8270` clear each commits the
same pending block, with it set (the player's own aircraft, section 6) each takes the
control record in force at that tick.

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

- A command written by the input update of frame N is recorded with the tick index of
  that frame's clock (section 6) and is seen by the weapon controller in that tick,
  which runs in the same frame. Catch-up ticks before it use the previous record.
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

## 6. Command words are bit histories (settled)

The trigger and channel words are bit histories: bit k is the state k control records
ago. The shift is done by **`14385c660(block)`**, a leaf with no unwind entry (which is
why the function-based scans missed it), called at one place only, `140df90a9`, on the
pending block `FM+0x39e8`:

- `shl 1` on block `+0x81c … +0x888` (28 words: triggers 0..15 = `FM+0x4204…+0x4240`,
  nine further words, the two countermeasure channel words `FM+0x4268/+0x426c`, and
  `FM+0x4270`), on `+0xb24`, `+0xb28` and on three words of every engine record
  (`+0x458`, `+0x45c`, `+0x484`, stride 0x3c, count `+0x450`);
- then the 3-slot stick history: index `+0x2a` advances modulo 3 and the stick values
  `+0xc/+0x10/+0x14`, quantised to ±32767, are stored at `+0x18 + 6·index`; `+0xb58 = 0`.

So after the shift bit 0 of every command word is **clear** and bit 1 holds the state
just recorded.

**When it runs.** `FM+0x8270` is set at the top of `140df52b0` to 1 when `FM+0xa0c5` is
set, else to the owner virtual `+0x10` (`140fd7c60`): for a unit with flag
`unit+0x90 & 0x100` (the player's unit) it is 1 unless the unit is alive with
`unit+0x3258` non-zero. With `FM+0x8270 = 1` and `unit+0x58 & 2`, each frame, before
the tick loop (`140df5bbf…140df90ae`):

1. `n = trunc(t / step)` (`step = FM+0x4ea8`, the same clock as the tick loop).
2. If the control-record ring (`FM+0x48c8`, count `+0x48d8`, 0xee0 bytes a record) is
   empty or its last record's stamp (`+0x2c`) differs from `n`, **a new record is made**:
   - the weapon release limits are checked on the pending words, where "newly pressed"
     is bit 0 set and bit 1 clear, and a refused trigger has its bit 0 cleared;
   - the pending block is stamped (`+0x2c = n`, sequence `+0x30 = ++FM+0x48e0`) and
     copied to the end of the ring;
   - a network client (`unit+0x58 == 3`) serialises it (`14385c860`) and sends it;
   - `14385c660` shifts the pending words.
3. Otherwise only the stamp is refreshed (`FM+0x3a14 = n`) and nothing is shifted.

**Commit.** In the tick loop a unit with `FM+0x8270 = 1` does not copy the pending
block. `143195410(FM, tick, prune, 0, unit+0x60)` copies to the committed block the
last ring record whose stamp is ≤ the tick, and drops older records when `prune`
(`unit+0x58 & 4`) is set. The loop is also capped at the last record's stamp + 1.
The record was copied before the shift, so its bit 0 is the live state.

**Input side.** Input application `140deab90` and the interface setter `14326d820`:
triggers 0..2 are only ORed with 1; triggers 3..15 use "pressed → `|= 1`; released →
clear bit 0 only if bit 1 is set"; the two channel words are only ORed with 1. With the
shift this reads: a press stays in the pending word until a record has taken it, even
if the key is released first; after the record bit 0 is already clear and the input
sets it again in each frame the key is still held. The scripted setter `1411344f0`
and interface slot `+0x20` (`14326d870`, on the committed word) write `value + word × 2`,
the same history without the ring. `143861810` merges two records as
`(A.word << n) | (B.word >> m)`.

**What this fixes for countermeasures.**

- A program emit ORs bit 0 of trigger 14 and of the channel word (and never clears
  them). The record that follows carries the 1; the shift clears both. Unless the
  program emits again, the next record carries 0. One emit therefore gives exactly one
  record with the bits set.
- The gate of section 5 fires in the tick that commits that record (channel newly set,
  or trigger newly pressed) and cannot fire again until a record without the bit has
  been committed. Two emits in consecutive records give one release: the smallest
  spacing of repeated releases is two records, that is two frames in which the tick
  index advanced.
- A held manual key keeps bit 0 of trigger 14 set in every record; releases then come
  only from channels that become set again, which is the program's own period.
- With more than one frame inside a tick, presses accumulate in the pending word and
  are recorded once, at the first frame of the next tick index. With several ticks in
  a frame, all ticks from the record's stamp on see the same record; the cache bytes of
  section 5 keep that to one release.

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
frame, and has the result consumed by `projectilesInteract` of the next frame.

**Order inside stage 0 (settled).** The two are different kinds of system. A
descriptor is 0xc8 bytes: name `+0x40`, update callback `+0x48`, event callback
`+0x50`, stage mask `+0x80`, before list `+0xa0`, after list `+0xa8`, tags `+0xb0`,
file `+0xc0` (read against `input_update_scene_es`, the known `ActUpdateInput`
subscriber, and against `main_update_tick_updater_es`, whose lists are "before
`main_update_after_tick_updater_es`" and "after `main_update_before_tick_updater_es`,
camera, hero").

- `main_update_tick_updater_always_es` (`147b76110`) is an **update** system of stage 0
  (stage mask 1), before `main_update_pausable_es`.
- `main_update_pausable_es` (`147b765c0`, update callback `1402d5040`, after camera and
  hero) sends, immediately (`143101ae0`), `ActUpdatePausable` (`7c6de251`) when the
  time speed `world+0x1d4` is non-zero or `147baa34b` is set, else `ActUpdatePaused`
  (`5009baa8`).
- `main_update_tick_updater_es` (`147b77948`) is an **event** system for
  `ActUpdatePausable` (event set built by `1402d9020`).

Event names registered at the top of `1402d9280`: `ActUpdateAlways 876892a7`,
`ActUpdateInput 6123161e`, `ActUpdatePausable 7c6de251`, `ActUpdatePaused 5009baa8`,
`ActPostUpdate a45b5eec`, `ActBeforeParallelFrame b293fb68`.

So in every frame `projectilesInteract` runs **before** the world update. A swept
trace queued by `projectilesMove` in frame N is started after stage 0 of frame N
(`140388a70`) and its result is consumed by `projectilesInteract` at the start of
stage 0 of frame N+1, before the unit ticks of N+1. While the game is paused the
world update does not run and `projectilesInteract` still does.

## 8. Status

- CM-05 (paired selection, admission): **RECOVERED** — parent gate in section 5,
  mount settings in `recovery-cm-loadout-selection.md`, selector in `current-cm-loadout.md`.
- CM-04 (programs, timers, held input) and LIVE-01 (control sampling and per-tick
  order): **RECOVERED**. Frame order, tick loop, control records, the shift of the
  command words, per-tick order and the consuming gate (sections 1 to 6) for the unit
  simulated on this machine; the network client's prediction arm is out of the
  simulator's scope.
- LIVE-03: the projectile pass order is settled (section 7); the row stays PARTIAL on
  the points left open in CM-13.

Not claimed: any port or numerical test of these paths.
