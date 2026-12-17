# Stage 2 design: the aircraft-side core

Stage 2 of the port plan: flares and chaff you can drop in Fly it live. This file is the
working design for the code that does it, `fm-port/seeker-cm/core/`. It names, for every
step of the game's tick, the game function, the checked component that already ports it,
and what still has to be written. Authority throughout: `aces.exe` 2.61.0.69 and the
write-ups named in each row.

## 1. What the core is

One C++17 module, built natively and to wasm32 (`cm-core.wasm`) with
`-O2 -ffp-contract=off -fno-fast-math -fno-math-errno`. It runs in the flight-model
Worker, once per numbered tick, after `fm_step_record` of that tick. It reads the
aircraft through one imported function, `fm_read(address, out, n)` (bound to
`fm_sensor_read`), and never writes to the flight model.

Interface (C ABI, all little-endian packed blocks):

| Call | Purpose |
| --- | --- |
| `cm_start(settings, n)` | Unit, unit id, loadout rows, weapon preset, shared random start value, packets for the unit's launchers and decoys. Resets all state. |
| `cm_tick(tick, key_bits)` | One tick. `key_bits`: bit 0 flare key held, bit 1 chaff key held. Returns 0, or a dependency code when the game would take a branch that is not ported (the run stops with that code; nothing is approximated). |
| `cm_scene(out, cap)` | The scene packet of the tick just run. |
| `cm_counts(out)` | Remaining flares and chaff per gun and in total, for the page. |
| `cm_digest()` | 64-bit digest of the whole core state, for replay identity. |

## 2. Simulator frame model

The game samples input once per rendered frame and runs zero or more 48 Hz ticks in
that frame (`recovery-frame-order.md`). Fly it live already runs the flight model as
one input record per tick; the core does the same: **one input update, one control
record, one tick** per call, with the frame duration equal to the step. Under that
model the recovered rules read:

- a key held over several ticks gives one release, at the tick of the first record
  that carries it; a second release needs a record without the bit in between, so the
  smallest spacing of repeated releases is two ticks;
- R and T are the game's two separate held actions (`ID_COUNTERMEASURES_FLARES` 0x2a,
  mask 1, and `ID_COUNTERMEASURES_CHAFF` 0x2b, mask 2); both set trigger 14;
- the combined key, the mode cycle, the periodic program and the automatic programs
  are not bound (Leo's decision 4), so their timers stay at their start values.

## 3. Tick order and where each step comes from

Order inside `cm_tick`, which is the game's order from the input update of the frame
to the sensor pass (`recovery-frame-order.md` sections 1 to 7):

| # | Step | Game | Component (72/72 batch) | To write |
| --- | --- | --- | --- | --- |
| 1 | Held actions to the controller's trigger and channel bytes | `140233a30`, `1415d6ea0`, `1415eb330` | none | small: three bytes from two key bits |
| 2 | Input application to the pending words | `140deab90` | none | small: OR rules of `recovery-frame-order.md` section 6 |
| 3 | Control record: stamp, copy, shift | `140df5bbf..140df90ae`, `14385c660` | none | small: three words as bit histories, one-record ring |
| 4 | Commit the record of the tick | `143195410` | none | small |
| 5 | Flight-model step | `143261d60` | flight-model port | nothing (already run by the Worker) |
| 6 | Mass refresh on a refresh tick | `1431a2930`, `1431a06f0` | `cm_loadout_mass.h` (getters) | flight-model side, section 6 |
| 7 | Weapon controller, trigger 14: gate, limits, paired selector | `141489de0` | `cm_controller_select.h` (selector), `weapon_request.h` (admission, queue), `countermeasure_weapon.h` (availability) | the gate of section 5 of the frame-order write-up; binding the selector's services to the gun array |
| 8 | Per-gun update with the per-weapon seed | `140e4803f..140e48188`, `1413e6310`, `1413e7ba0` | `weapon_random.h` (seed), `countermeasure_weapon.h` (delay, completion, decrement), `weapon_dispersion.h` | **the gun update parent** `1413e7ba0`: request to shot, in its own order. Not ported as a whole |
| 9 | Release: record, factory, notification | `1414377e0`, `1414361b0`, `141439a30`, `141439410` | `launch_record.h`, `cm_record_body.h`, `cm_attachment*.h`, `cm_factory*.h`, `cm_release_event.h`, `cm_release_notify.h` | binding the owner pose, rates and gun matrices read from the flight model; the dispatcher's order |
| 10 | Creation drain: the decoy becomes active | `1405ee490`, `1406590e0`, `1405eddb0`, `1405f03d0` | `cm_lifecycle_grid.h` | small |
| 11 | Interaction pass (results of the last tick's traces) | `1402f9f20`, `14030c950` | `flat_world*.h` | flat-ground contact and retirement |
| 12 | Decoy movement: catch-up scheduler, forces, body, lifetime | `140308040`, `1414242e0`, `1414133b0`, `141412180`, `1414251a0`, `141413cc2` | `cm_motion_catchup.h`, `cm_motion.h`, `cm_motion_engine.h`, `projectile_lifetime.h`, `cm_lifecycle.h` | **force preparation and the common body** for the decoy domain; today they are typed callbacks with dependency returns |
| 13 | Scene packet | none (simulator boundary) | `cm_source.h`, `rocket_signature.h` (stage 3 consumers) | packet writer |

Steps 11 and 12 belong to the frame's world update, which in the game runs
`projectilesInteract` first, then the unit ticks, then `projectilesMove`. With one tick
per frame that is: interaction (11), then steps 1 to 10, then movement (12).

The two rows in bold are real porting work, not assembly: the gun update parent and
the decoy's force and body step. Everything else is binding of checked components.

## 4. Build order inside stage 2

Each slice ends in something that can be checked on its own.

1. **Command path** (steps 1 to 4 and 7): keys to records to the gate to the selector
   to queued requests. Check: scripted key sequences give the recovered timing.
2. **Shot path** (step 8, counts of step 9): requests become shots; stock and the
   synchronized count go down. Check: comparison of the ported parent with the game's
   instructions; counts over scripted sequences.
3. **Creation** (steps 9 and 10): launch record and decoy body from the aircraft's
   state. Check: record and body comparisons with flight-model inputs.
4. **Flight and expiry** (steps 11 and 12). Check: comparison of the force and body
   step; lifetime and ground contact over the flat ground.
5. **Packet, wasm build, native replay driver** (step 13). Check: same log, same
   digests, natively and in Node and Chromium; tick time.
6. **Mass** (step 6), with the Fly it live thread.

Slices 1 and 2 already give the page correct counts and release times. Slices 3 and 4
give the decoys to draw.

## 5. State

- **Controls:** controller bytes (trigger, two channels), pending words (trigger 14,
  channel 0, channel 1), the record in force, the gate's three cache bytes.
- **Guns:** the unit's countermeasure guns in assembled order with their flat array
  index (the per-weapon seed uses the index, so the weapon preset is a start setting):
  groups with counts and sequence, synchronized count, request queue, deadlines.
- **Shared random state:** the 32-bit word of `147b202b8`. Start value is a start
  setting; it is advanced only where the game advances it.
- **Decoys:** current and previous 124-byte bodies, birth, property id, expiry byte,
  grid node. Capacity is fixed at start from the stock, so nothing is allocated in a
  tick.

Start settings that the game takes from the scenario and that therefore are explicit
inputs: unit, unit id (`unit+8 & 0x7ff`; 1 for the base start and all 96 jets, per the
Fly it live thread on 2026-12-14), weapon preset name, the
six ammunition rows, the session option `world+0x480`. Defaults: `<unit>_default` and
the flare and chaff sliders, one value per launcher type, as in the game's hangar (Leo,
2026-12-15; `recovery-cm-slider.md`). Default half and half, which is also the hangar's.
With no rows at all the engine would load flares only.

## 6. Mass (with the Fly it live thread)

The game's collector `1431a06f0` asks each weapon for its mass and drag rows on a
refresh tick (every tick for the player's jet; `tick % 44 == id % 44` only for less detailed units); the dispenser's row is first-entry mass times
the synchronized count, plus the launcher's own mass, plus drag while external
(`current-cm-loadout.md`). In the flight-model port the collector is translated code
that reaches the weapons through guest virtual calls. The change is delivered as
run-tree Python plus a host input, as that thread asked: per tick the host supplies,
for each countermeasure gun, its synchronized count; the provider computes the rows as
the game's getters do. The count joins the FMIN record so the native driver replays it.
The run-tree Python is not on this PC; the form of the provider is agreed with that
thread before it is written.

## 7. Scene packet (first version, stage 2)

Header: tick, counts, number of decoys, core digest. Per decoy: id, kind (flare or
chaff), property id, birth time, position, velocity, quaternion, burning flag, cloud
radius. The aircraft's signature inputs join in stage 3. The page draws from it; the
missile side reads it from stage 3 on.

## 8. Builds, and what the core may read from the flight model

The flight-model port runs game build **2.59.0.92** (its snapshot carries that image:
PE timestamp `6ae21885`, version resource `2.59.0.92`). The missile engine is a port
of 2.59.0.34. The seeker and countermeasure recovery is 2.61.0.69, by Leo's earlier
instruction recorded in `README.md`. Consequences for the core:

- no 2.61 address or structure offset is valid in the port's memory. Through
  `fm_read` the core reads only quantities that do not depend on the build (pose,
  velocity, angular rates) and fields whose place in the 2.59.0.92 layout has been
  established (`fm_signature_source.h`);
- the port's unit has no weapons (its resource list is empty), so the core owns the
  whole weapon and control state, as section 5 lists it;
- the snapshot holds the complete 2.59.0.92 image, so any function can be compared
  between the two builds when the question "is this the same in both" matters.

## 9. Scenario invariants for the gun's state

The checked components take the gun's and the owner's state as explicit inputs. The
core fixes them from the state the game itself gives a freshly loaded countermeasure
gun on the player's own undamaged aircraft in a session without a network. Each value
is traced to its producer, never assumed. Traced so far (constructor `1413ddf20` over
`141447540`, status refresh `14144ad90`): see `recovery-gun-state.md` (in work).

## 10. Method for the shot path (slice 2)

The shot path is three nested game routines: the per-gun update `1413e34d0` (vtable
slot `+130`, about 11.8 KB of code), its body `1413e6310` (6.3 KB) and the shot
`1413e7ba0` (5.6 KB and more). They serve every weapon class, so most of their
branches are not a dispenser's. Two steps, both with tools that already exist here:

1. **Explore under emulation.** Run the game's own instructions for these routines
   (Unicorn, as the comparisons do) on a gun image made by the game's own constructor
   `1413ddf20`, with a pending request, and log every memory field read outside the
   mapped objects and every call target. That gives the path a dispenser takes, the
   owner and world fields it consumes, and the child calls, from the game itself
   instead of from a reading of 175 KB of decompiled text.
2. **Lower mechanically.** `tools/radar_observation_lift.py` already turns game
   instructions into labelled C++ over a machine model (`radar_observation_machine.h`;
   used for the radar ground kernel and the flat-ground terrain). The three routines
   are lowered the same way; calls become services (the checked components where one
   exists). The gun then lives in the core as the game's own byte image, and the
   lowered code is compared with the emulated original on the same sequences.

The command path of slice 1 keeps its checked components; its gun fields are copied
from and to the image around each call.

### Result of step 1 (2026-12-14)

The exploration reaches the whole chain from the per-gun update to the dispatcher
(`recovery-gun-state.md` section 4b). On the dispenser's path the game executes about
1,200 distinct instructions before the record builder: 443 in the update `1413e34d0`,
385 in the body `1413e6310`, 131 in the status refresh `14144ad90`, 36 in the send
`140fccd30`, 71 in the packet copy `14102d3c0`, 17 in the gun's `+90`, 26 in the gate
and 84 in the dispatcher (`tools/gun_explore.py --path` writes the listing).

That is small enough to port by hand from the executed listing instead of extending
the lowering tool to general integer code: each branch the dispenser does not take
becomes a dependency return, and the port is compared with the emulated original on
the gun, params and packet images over scripted sequences (several requests, both
groups, exhausted stock, key timing). The record builder, the factory and the
notification are the checked components; the shot routine's tail (reached through the
notification) is explored and ported the same way.

### Result of step 2 (2026-12-14): the routines are lowered and equal the original

The executed path was small enough to port by hand, but the existing lowering class
turned out to need only a thin extension, so the routines are translated by machine
after all and whole, every branch included. `tools/gun_lift.py` lowers 14 routines
(7,879 instructions) to `core/gun_lowered.cpp` (generated, not kept in git) over
`core/gun_machine.h`:

`1413e34d0` update, `1413e6310` body, `1413e7ba0` shot, `14144ad90` status refresh,
`14144b210`, `1413de930`, `1413e1f50`, `140fccd30` send, `14102d3c0` packet, `1413dee60`
gun `+90`, `141448850` gate, `1414377e0` dispatcher, `141000670` owner `+408`,
`141448a10` gun `+98`.

- Calls that leave the set are `service(m, target, site)`; calls through a register or
  a vtable slot run a lowered routine when the target is one, with the game's own
  return address on the stack. Jumps out of a routine are tail calls; the one jump
  table (`141000701`, four cases) is resolved.
- Locked operations are the plain ones (one thread runs the core). Four instructions
  are not modelled and stop the run if reached: the thread-local reads at `1413e7d70`,
  `1413e7d91`, `141448984` and `141448a38` (static-initialisation guards).
- **Comparison.** `tools/gun_lowered_batch.py` runs each scenario twice from the same
  start memory: the game's instructions in Unicorn (`gun_explore.py --dump`) and the
  lowered C++ (`core/gun_lowered_check.cpp`), with services answering 0 in both. Every
  memory region (objects, stack, the image pages touched) and the list of service calls
  must be identical. Seven scenarios, all equal: release, idle gun, empty stock,
  request not yet due, disabled gun, second group, and the direct shot path with
  `syncGunRocketLaunch` off; the last two stop at the same instruction in both runs.

What is left of slice 2 is the services: the record builder, the attachment getter,
the factory and the notification are checked components to bind at their call sites;
each remaining target is either bound, shown to have no effect on the modelled state,
or left as a dependency stop.

### Consequence: lowered game code for slices 2 to 4

`tools/gun_lift_probe.py` reports what lowering a further routine would involve. The
whole creation chain lowers cleanly: record builder `1414361b0` (976 instructions),
attachment `141436160` / `141448ff0` / `14144a020` (27, 803, 547), event builder
`1414374d0` (122), factory `141439a30` (530), setup `141437c10` (1,227), notification
`141439410` (347), count method `1413deea0` (151), registration `1405ee490` (318). The
only instructions missing from the model there are `popcnt` and `roundsd`.

So the core is built as **the game's own routines, lowered, running on the game's own
object images**, with services only at the real boundaries (allocator, entity and
component tables, events, effects and sound, world queries). The hand-ported, checked
components stay as an independent check of the same routines and are no longer what
the core executes. This removes most of the binding work of section 3's "To write"
column and the question of each field's value, because the game's code maintains its
own state; what remains explicit is the loader's result (the gun and its parameter
block as images) and every service's answer.

The command path of slice 1 is the exception until the weapon controller's trigger-14
branch is lowered or its struct fields are mapped onto the gun image.

### State on 2026-12-15

44 routines are lowered (registration, constructor, reset and property binding added).
Twelve scenarios equal the emulated original, among them a flare, a chaff round and the last
round with the game's loaded records. Allocator, `memset` and `memmove` are real services.
Services that still answer nothing on that path and need a binding or a proof of no effect:
setup children `14142ea50`, `141416040`, `141424cf0` (body, motor and frame state), terrain
height `140fba740`, event delivery and registration `1405ee490` (which lead to the count
notification and the active decoy), the delayed call `1430d6670`, dispersion `1413e1110`,
sine and cosine, and admission `1413e18f0` at the end of the body. The loader's parameter
block is still hand-set for the fields the run reads.

### State on 2026-12-16: the core runs whole ticks

Superseding sections 1 and 8 where they differ:

- **No hand-set state.** `tools/cm_unit_image.py` runs the game's own launcher, ammunition
  and gun loaders in Unicorn for each jet and saves the memory image (95 jets, one 45 KB
  pack, `tools/cm_pack_units.py`). Layout: `core/cm_layout.h`.
- **The engine** is `core/cm_engine.h`: keys and control records, the checked selector
  over a view of the image, then the lowered queue, admission, per-gun update and
  projectile pass (`140308040`). 89 routines are lowered.
- **Pose as input.** The host passes the 88-byte pose of the tick (FM `+1558`, `+15b0`,
  `+15e0`); the module imports nothing. `cm_live.mjs` reads it through `fm_sensor_read`.
- **Speed.** The lowered code keeps its registers in locals, builds executable constants
  in, and uses machine vectors. Same digests as the first version, four times faster.
- The first tick refreshes the guns after the keys are handled, so a key on tick 1 is
  ignored.
- The library math uses the game's branch for processors without FMA (`147b672f8` = 0).
  Wasm has no FMA. On a processor with it the game takes the other branch; results can
  differ in the last bit of a sine.
