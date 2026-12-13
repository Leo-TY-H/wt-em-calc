# Current launch, publication and frame phases

Recovery evidence is the current 2.61.0.69 executable, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
Addresses below are virtual addresses. The matching exports are retained in
`outputs/seeker-cm/decompile/<address>.c.gz`; their source ranges and hashes are
in `ghidra-current-index.json`. This document describes recovered mechanics,
not acceptance of the retained, unvalidated implementation drafts.

## Local firing and ammunition count

`1414377e0` invokes the owner's factory virtual+408 at `141437983`. Its
native early-return and factory-result branches remain significant. The
ordinary successful path builds header `0x1001c7ce29ccb` at `141437a05`:
event `7ce29ccb`, size 28, flags 1, named `EventOnUnitLaunchShell` by the
registration at `1405f1cd3`. It validates the owner's entity ID and generation
at `141437a50..141437a92`, then calls `1431017f0` at `141437aa0`.

`1431017f0` delivers this event synchronously. It finds the event's subscriber
list in manager+4c0/+4c8, executes the matching entity queries through
`1433fe870`, and directly invokes each subscriber's function at descriptor+50
(`143101959`). Manager+b8 changes nesting-counter handling; it does not turn
this call into deferred delivery. The separate `1405f1620` wrapper appends a
32-byte entry to manager+650's deferred event ring and is a distinct path.

The subscriber `on_shell_launched_es`, descriptor `147b99cc0`, is registered
at `1405f217a..1405f21e6` with callback `1405f07f0`. Its query components are
`unit` (hash `1b11a432`) and `active` boolean (hash `d975992f`, type
`c894953d`). It calls `141000790` only when the queried active byte equals 1.
The literal/hash pair for `active` is independently visible at
`1402fb980/1402fb98c` and `140fdc1d3/140fdc1df`. Unit publication `140fdbf60`
computes this component from the entity ID, kind and flags at `140fdc1ac`
through `140fdc2ac`; it is not an unconditional assumption for every owner.

`141000790` skips owner flags90 bit10, matches the packet's gun IDs against
controller+308/count318, applies its packet/type gates, and invokes gun+A0 at
`141000886`. RocketGun A0 is `141448b30`. Its initializer+10 call at
`141448b8f` selects the current ordinary Rocket initializer `146d9ebc8`,
whose +10 is **`141439410` directly**. The alternate `146d9eac8` /
`14143b8e0` wrapper is not the initializer selected by this current CM path.

Under the packet flags recovered in `current-countermeasure-release.md`, `141439410`
calls launcher+108 at `141439612`, resolving to `1413deea0`. Positive
synchronized count+2c0 decreases once, before reload-clock and pool notices.
The RocketGun completion branch does not perform the generic pending-count
decrement again. Another subscriber, `on_aimmem_shell_launched_es`
(`1405da060`, descriptor `147b97848`), is registered for the same event;
its aim-memory work must not be erased from a reconstructed event sequence.

## Entity creation, appearance and spatial publication

After synchronous launch notification, `1414377e0` calls `1405ee490` at
`141437ab5` unless the native factory result is 2. `1405ee490` sets body+148
to 2, invokes wrapper+28, requests entity creation through `14308a4b0`, and
marks wrapper+10 consumed. The current Rocket factory `141439a30` supplies
wrapper+0 as the body, +8 as descriptor `2c8f7a75`, +20 as the string
`rocket`, and +28 as `1406590c0`. That callback reaches `1406590e0`, moving
the existing body/type pair into component `rocket_component`, hash
`fe2545cd`. It does not replace the launched body with a fresh default body.

`14308a4b0` allocates the entity ID through `14308a5c0` and always appends a
creation request through `143099fa0`. Requests are 0x118-byte rows in the
manager+6f8 chunk sequence; manager+708 records mutation. Important row
fields are callback+d8, template name+f8, ID+110, template ID+114,
creation flag+116 and processing flags+117. The ID is reserved here, but
the entity's appearance handlers have not yet run.

`14308fc80` processes these chunks in their existing order. It validates
generation and prepares required resources through `143088810` /
`143087e40`. Resource-incomplete rows remain queued; a later ready row may
still be processed. Successful construction calls `143085ab0` at
`143090776`. Its final appearance dispatch performs `1433fe870` queries and
direct descriptor+50 calls before the completion callback and return; it
does not enqueue those callbacks as another assumed tick delay.
Processed rows become zero-ID tombstones; a chunk's read head
cannot pass the first retained row. Empty-chunk removal and nonempty-chunk
compaction preserve the remaining chunk order. Destruction requests are a
separate path, sorted by the native upper-word descending comparison in
`143094960`, not a replacement ordering for creation requests.

Creation drains are conditional. `143090fa0` requires mutation mismatch,
zero nesting and non-worker manager state; its repeat mode is bounded by
the native counter. `143091030` (`ecs_tick`) drains creation, deferred
events (`143091c20`), then creation again before later maintenance.
`143431880`, the stage dispatcher, also drains creation before the stage
at `143431925` and after it at `143432231`; it processes deferred events
between eligible handlers. These are the native publication boundaries.
There is no fixed one-tick creation delay.

The Rocket appearance callback `rocket_handle_appear_es` is `1405eb6a0`,
registered at `1405ed942..1405ed95b`. It fills the handle and calls
`1405eddb0`. For normal body state 2 and a valid ID, that function writes
body+48, marks the active component and immediately sends
`EventShellStarted` (`a41ed921`) at `1405ee05b`. Zero ID, delayed state 4
and ended state 5 have distinct recovered branches; none may be silently
treated as the normal activation path.

`handle_shell_start_es`, callback `1405f03d0`, is registered at
`1405f20bd..1405f20dd`; its event set is built by `1405ed500` at
`1405f2071`. It sets body+149/+14a from the actual optional query components
at `1405f0456/1405f0461`, derives radius as the native maximum of half the
maximum of caliber+150/length+180 and cloud radius+374, and publishes
current position+244 to grid `147b9a290` through `1405f11b0` at
`1405f04af`. Thus the synchronized count notification precedes queued
creation, and spatial availability begins at the actual appearance/start
delivery, not at an invented launch-time insertion.

## Input and frame boundaries

Outer frame `1402d2370` calls `1402d1c80` at `1402d320a`; the latter invokes
`ecs_tick` at `1402d1f9f`. The outer frame then immediately broadcasts
`ActUpdateInput` (`6123161e`) through `143101ae0` at `1402d3755`, before
dispatching stage index 0 through `143431880` at `1402d3935`. The event's
time and delta come from the native selected clock, not a newly invented
seeker clock.

The scene callback `input_update_scene_es` (`1402d5e00`) calls camera/input
helper `1402afde0` at `1402d5e6e`, shortcuts `1402392d0` at `1402d5eaf`,
then scheduler `140d6c080` on the global controller at `1402d5f2c`.
`1402afde0` does **not** invoke Air virtual+130: its recovered direct calls
are camera/math helpers. A separate Air virtual+130 (`140e546a0`, vtable
slot `146e65e70`) invokes the scheduler at `140e55ea2/140e55f2d` under
unit flags90 bit100 and a nonnull controller. Its enclosing lifecycle and
controller identity remain PARTIAL; these calls must not be conflated with
the scene-input callback or assumed to happen once per frame.

The scheduler writes the same pending FM4268/426c latches as manual input.
`143194f70` commits
39e8→2b08, length ee0, making those fields FM3388/338c; native inactive
control clearing still applies. The exact action and scheduler algorithms
are documented in the controls and warning recovery specifications.

`main_update_pausable_es` (`1402d5040`) is a stage-0 system, not an input
event subscriber. Its conditional `7c6de251` world event reaches
`main_update_scene_tick_world_es` (`1402d6d50`), which calls
`1403a9f70` under the native `interpolateTick` profile. That name alone
does not identify a physical FM integration step.

The local Air worker `140391fc0` gives an explicit per-unit sequence:
`140de63a0` at `14039222b`, `140df52b0` at `140392239`, then
`140e0cd90` at `140392247`. The last function publishes source pose
history at `140e0d704..140e0d782`; the unit-update event follows at
`140392355`. This orders the recovered source-history publication after
the Air frame, without assuming the history is published by the seeker.

The remaining mass-refresh cadence is documented separately in
`current-ir-fm-integration.md`; native parent conditionals, not the frozen
port's generated function names, determine when aggregation runs.

## Sensor pass and stopping-point boundaries

Normal outer frame `1402d2370` calls `140f30f50` at `1402d39a9`, after
the input broadcast and stage-0 dispatch described above. That wrapper first
calls `140388a70`, then broadcasts event `1899739e` through `143101ae0`
at `140f30ff6`. Its event payload has float time at +8, supplied float delta
at +c, and the float time widened to double at +10. These are supplied
outer-frame values; this recovery does not replace them with a constant
1/48 duration.

Initializer `140336210` registers `before_sensor_update_es`,
`update_hero_sensors_es` (`140334a70`, callback installed at `14033639e`),
and `update_unit_sensors_es` (`140334ca0`, installed at `140336490`) for
that event. Helper `1402bf720` inserts event hash `1899739e` at
`1402bf835`. The hero/unit callbacks reach detector wrappers `140335a90`
and `140335ed0`; those reach the native sensor-container methods documented
by the radar workstream. Consequently the scene-input scheduler consumes
state available before this later sensor pass; a newly detected warning is
not promised to trigger CM earlier in the same outer frame.

The user stopped research at this point. LIVE-01 and LIVE-03 remain PARTIAL:
the separate Air-input lifecycle, complete physical-substep/control-commit
ordering, sensor/collision completion boundaries and replay scheduling have
not been fully reconciled. No unavailable evidence has been identified.
Pending precise targets are `140e546a0` and its virtual+130 callers;
`140df52b0`'s later commit/substep loop, `143256c10`, `1431a2930` and
`140e42db0`; and the ordering obligations of `140388a70` relative to the
sensor event. Scripted designation records remain explicit input state;
the pending→committed→unit-span copy and consumers are recovered, while
their final host scheduling has not been accepted as a complete replay.
