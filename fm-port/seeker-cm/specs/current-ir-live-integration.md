# Connected current IR runtime

This document describes retained implementation drafts and their recovered
interfaces. The controlling milestone is now mechanics recovery only;
implementation, UI, numerical validation and live integration are stopped.
The drafts below are not accepted live functionality.

The current executable remains 2.61.0.69 with the SHA pinned in `tools/common.py`.
The user has fixed the simulation world to infinite flat ground at sea level
(`Y=0`) and otherwise empty space. That world scope does not alter seeker
thresholds, source eligibility, random draws, or the native query flags.

`ir_scene_runtime.h` connects the recovered parent/mode/observer chain.
`ir_scene_live.h` binds the shared `radar_world_live.h` registry, whose entries
hold actual `AircraftSceneSourceContext` and `CmSourceContext` objects.
`ir_scene_grid.h` adapts the original ordered grid collector into the optical
source span. Source signatures are evaluated from loaded data and current
engine/body/history state; this runtime does not substitute a fixture strength.

For each serialized observer query:

1. Save the shared scratch-arena position and construct `IrWorldGridServices`
   over the actual registry and its three grids.
2. Run the current native collection/eligibility port. Retain source order and
   source identities. Grow scratch storage explicitly; capacity exhaustion is
   dependency status 2, never truncation of candidates.
3. Bind each selected source to the current observer identity. Aircraft
   signature calls save/set/restore `observer_index` around that call, matching
   the native query-context argument. Other queries cannot inherit the prior
   observer's engine-observation policy.
4. Run finite candidates, band selection, part direction, visibility and
   aggregation through existing numerical ports, then the deferred Sun path.
5. Restore scratch storage after the query. Commit seeker state only when all
   required services succeeded. Unavailable data cannot become a no-lock result.

The parent runtime forwards orientation/guidance/propulsion to the existing
missile engine callbacks. It directly binds the recovered INS projection and
provider update helpers. The prelaunch adapter supports the selected optical
packet and native additional-source mask. The ordinary optical domain ignores
the transition-time argument only after the separate spiral branch is guarded;
it does not implement a replacement wide-scan law.

## Native initialization

`ir_manager_factory.h` provides `ir_prelaunch_factory` from
`14402a7f0..14402a9bb` and `ir_manager_factory` from
`14402c760..14402cb59`. The prelaunch constructor sets the game's initial
timers to negative maximum float, uses optical packet `+88`, and initializes
only fields the native constructor writes. The flight factory allocates the
logical `0x268` image, copies prelaunch optical/navigation state, selects its
parent mode and initializes the controller subobjects from their actual fields.
Opaque references are passed separately; they are not dereferenced as desktop
addresses in WASM.

`ir_manager_set_activation` is the exact shared `143668160` 16-byte packet
copy to parent `+8`. `ir_manager_launch` separately performs `14402d9f0`
jitter/RNG/controller resets. Their order remains a launcher/engine lifecycle
responsibility. The prelaunch command callbacks `14402add0/14402b030` are
recovered in `ir_manager_commands.h` and documented in
`current-ir-launch-admission.md`; a host must not manufacture a lock by setting
a mode directly. The optional negative-time cold-seeker preparation is a
retained integration draft, separate from the native command/timer recovery.

## Visibility-ray actor domain

`1413d97b0` calls `140f9bf30` with the actor branch enabled. The precise stack
slot at `1413d9933` is caller `+50`; the callee reads it at `+1a0`, tests it at
`140f9c3aa`, and calls `140fb74a0` at `140f9c442`. The ignored source unit is
passed through a one-element exclusion list. Therefore empty scenery alone
was insufficient evidence for removing the actor branch.

The actual registry domain resolves that question for supported aircraft.
`140fb74a0` queries `world[678]->a0` at `140fb7519..140fb752e`.
Aircraft constructor `140dbc56d..140dbc58c` instead binds unit `+148` to
`world[678]->98`. These are different grid allocations:
`14036f3b0` assigns manager `+98` and `14036f484` assigns manager `+a0`.
Normal aircraft movement updates the stored grid (`140e02d20..140e02d39`,
`140e12a1e..140e12a33`) rather than registering in the queried ground-unit
grid. Thus the aircraft entries in the defined live scene are not candidates
for this visibility-ray actor branch. No intuitive aircraft-versus-flare mesh
occlusion should be introduced in its place.

Within its actual registry, `140fb74a0` additionally checks activity/kind,
flags `1000014`, native collision-enable state and exclusions before invoking
`14045ae10`. This behavior remains relevant if ground actors are added later.

The ray still calls the separate static/render-instance and terrain services.
The root integration owns their exact flat-ground binding and the native timed
sphere visibility registry. Current ray conventions are clear-path true for
`1413d97b0`, veto true for `1405f4770`, an upper distance cap via
`MINSS(distance,99999)`, and the native fixed endpoint subtraction of 5. These
are not interchangeable with a single approximate line-of-sight function.

## Validation and evidence

Prepared original-instruction suites are listed in `tools/ir_scene_suites.json`.
All new numerical suites are deferred to a future validation milestone; they
are not work to run as part of the current recovery handoff. The separately
authorized collision input collection completed and retained 60,358 logical
bytes across its final/pilot compressed metadata and summaries; the Windows
file-size API reports the same compressed-file byte total. No full mesh or pack
copies were retained. Current live integration and browser tick-budget claims
remain unvalidated; component preparation alone is not acceptance.
