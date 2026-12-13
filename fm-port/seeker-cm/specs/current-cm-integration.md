# Countermeasure attachment, source, motion and retirement integration

Authority: current `aces.exe` 2.61.0.69, pinned by `tools/common.py`, and installed
resource data 2.61.0.71. These new files are independent modules. No existing
engine/UI/runtime source is edited here. Validation sources are prepared for
the root's coordinated batch; no result is claimed until its reports pass.

## Attachment chain

| Native operation | Implementation |
| --- | --- |
| `14144a020..14144ab98` | `cm_attachment.h`, generated `cm_attachment_basis.h`, `cm_attachment_math.h` |
| `141448ff0..14144a012` | `cm_attachment_getter.h`, generated `cm_attachment_composition.h` |
| `141436160..1414361ae` | `cm_launch_attachment` |
| Scalar cosine `146c70360..146c7085f` | `cm_attachment_cosine`, explicit finite magnitude <= 8 domain, SSE/AVX |
| Clock resolution `1414498a2..141449e57`, `141449f0b..141449f72` | `cm_attachment_clock` |

The five gun Mat34 fields are `+98,+c8,+f8,+128,+158`, in storage order. Their
composition order is `(+98 * +f8) * +128 * +c8 * +158`. The generated header
preserves every scalar SSE arithmetic operation and its instruction address;
it does not use a host matrix routine or reassociate translation terms.
Optional slot `+114` rotates the resulting Y/Z axes, calling native cosine
before sine when its absolute value is at least float32 `2^-23` (`1472a929c`).

The slot's authored producer is `rollOrientationDeg`, read at `1414bc04e` with
zero default set at `1414bc036`, multiplied by `0.01745329238474369` at
`1414bc053` (`1472aaed8`) and stored at `1414bc05b`. A read-only audit of every
supported vehicle definition found no occurrence of this key, including all
666 CM mount ancestor paths. This establishes the authored default; it does
not replace the remaining slot/constructor field-binding work.

Getter order:

1. If hook `gun+248` exists and the caller does not force the slot path, compose
   its Mat44 with the caller Mat34 and return. It bypasses the remaining paths.
2. Resolve the owner weapon-slot record using `gun+24`, owner `+10c0`, slot
   array `+1c8`, count `+1d8`, stride `0x3c0`. Apply the five-matrix helper.
3. Compose the caller frame and gun `+1b8` before any emitter/virtual branches.
4. Without emitter application, publish this core frame. An invalid/negative
   requested index uses default Mat34 `gun+188`. A valid index ordinarily uses
   the Mat34 array at `gun+1e8`, logical count `+1f8`. Default and indexed paths
   retain their distinct original scalar instruction association.
5. For valid indices, the optional interface `gun+4a0` virtual `+20` is queried
   before testing byte `+479`. The animated branch calls capacity `+d8` twice
   and selected availability `+b8(true)`, in that order. Its index is the native
   wrapping `requested - second_capacity + available`, clamped at zero.
   Index >= logical emitter count returns an all-zero Mat34, as the game does.
6. The animated frame is copied directly from that array. If timestamp `+30c`
   is later than selected world time, call availability again. Unless the
   requested index equals `first_capacity - 1 - availability`, interpolate only
   translation toward `min(first_capacity - 1, index + 1)`, using
   `float(double(rate4d4) * (world_time - double(stamp30c)) + 1)`.
   There is no guessed interpolation clamp. The native next-row read is not
   tested against logical count; the adapter therefore distinguishes actual
   supplied storage length from logical count and reports unavailable storage.

The launch provider always asks selected availability, even with an explicit
nonnegative context index. Otherwise it uses availability minus one, then
forces emitter/slot application and supplies identity `1472a91f4`.

The scalar cosine port follows the current constants and reduction branches,
not the old `.44` implementation or host cosine. Larger arguments remain an
explicit dependency. The prepared attachment suite executes the complete
original helper/getter/launch provider, native scalar sine/cosine dispatches,
virtual-call order and world-clock branches. It includes all 296 current
emitter-frame inputs; those inputs do not by themselves prove their placement
in live gun matrix fields.

## Native source binding

`cm_source.h` composes the current source-interface contract with
`ir_world_shell_pose.h` and `rocket_signature.h`:

- Pose history is body `+1c8` and `+244`. Body `+2c0` remains distinct and is
  never substituted into the signature-query interpolation.
- The common body record is `CmBody`, 124 bytes including retained padding and
  tail. Its first 56 bytes match `IrShellFrame`.
- Candidate bbox slot `+50` is the zero-return leaf `1402a5300`; extent slot
  `+60` is `14141d720`, using caliber `body+150` and length `body+180`.
- Signature forwarding `14141d0d0` reaches Rocket virtual `+160` / `1414158e0`.
  Source scale is passed unchanged; ordinary IR's initialized zero is not
  replaced with one. Projected extents, frame direction and cosine arguments
  are ignored by this source wrapper, and the projected multiplier is untouched.
- Signature age uses requested end time and birth; motor clocks, velocity and
  thermal altitude come from current body `+244`, separately from interpolated
  query pose. Optional attached-source input receives the original request.
- Native part count is zero (`1400ec570`), and source identity is `body+48`.

Every missing required producer sets a dependency latch exposed through
`IrSceneSource.status`. No unavailable motor, thermal, pose, attachment or
uncached body RCS is converted to zero signal/no lock. Radar cache readiness is
checked only when the current query actually needs the cache contribution.

## Ordinary motion order

`cm_factory_initialize.h` implements common initialization
`14142f3c0..14142f6d6`. It initializes elapsed `+710` separately from birth
`+384`, clock `+388` and lag `+38c`; resolves the native world/network clock;
preserves owner-flag suppression of lag; resets the correction records; and
copies owner side only when an owner exists. Optional guidance-provider
initialization preserves the two virtual calls and a single carried 56-byte
frame snapshot. The model lookup is the actual `p_brake` string at `14786603a`,
length seven and hash `cf6d97ac`. This is common initialization, not a claim that
the complete fresh Rocket allocator, property binding and scene registration
are already connected.

`cm_motion_catchup.h` implements the complete fixed-step scheduler
`1414242e0..141424600`, reached by Rocket virtual `+110` (`141412fb0`). It takes
`MINSS(current.time + .5, requested_time)` using `.5` at `146c7b504`; the default
step is float `0.02083333395421505` at `1472b92b4`, while a present physics object
provides `+3b0`. Every iteration first requests properties, reads current time,
checks the time gate, then increments the counter before comparing it with
global config `+1d84`. It copies all 124 bytes of current `+244` into previous
`+1c8` before virtual `+118`, whose Rocket implementation is `1414133b0`.
A false child return advances the then-current time by one step. Position
magnitude at least `1e6` (`1472b74c0`), velocity magnitude at least `3000`
(`1472b92e0`), or a NaN in either forces current time to the clamped target.
The final `141424600` child receives that target and actual elapsed time,
including possible fixed-step overshoot. Visual `+2c0` remains distinct.

`cm_motion_visual.h` carries this final child's timer/countdown/optional-helper
order, delegates record interpolation to its actual `143459340` boundary,
then replaces only the visual position using complete numeric
`141424910..141424c3e`. That helper selects a quadratic branch only for duration
above float `9.999999747378752e-05` (`1472aaed0`), positive old/new velocity dot,
and a displacement norm larger than the previous-velocity prediction residual.
Otherwise it uses the native linear fraction. The optional visual quaternion
roll calls sine then cosine with half of `+678`. Query-pose interpolation is
not used in place of this visual path. `cm_motion_interpolation.h` ports that
child (`143459340..1434597c1`) with the current scalar acos/sine leaves and
thresholds `1472bbcd4/d8`. Unlike the query-pose helper, it does **not** normalize
its quaternion. It writes only selected fields of the 124-byte destination:
seed/random, flags/padding, density/surface/immersion, and the final three tail
bytes remain untouched. The visual wrapper therefore takes an explicit caller
scratch preimage; it never reads uninitialized C++ storage or invents zeroes
for bytes that native code leaves untouched. These functions remain untested
until the coordinated suite runs.

`cm_motion.h` implements the non-operated route of
`1414133b0..14141398d`. Property byte `+84` is `operated`, default false at
`14141ac50..14141ac64`. All 24 current CM options lack this key and a guidance
block. A present owner plus that property's low bit identifies the separate
operated dependency, rather than silently approximating guided angular control.

The wrapper resolves a stale weak owner reference, calls force preparation
`141412180` with **target time minus body time**, performs the native conditional
assist call `1414282c0`, clears body immersion `+64`, and invokes common body
`1414251a0` with the separate caller timestep. On a nonzero returned byte, it
applies `endSpeed` using the native squared-speed expression and calls
`14143df10` with entity body `+244`, target-minus-birth age and caller dt.
This preserves the distinct body argument and entity body identities.

`14143df10` can change velocity and quaternion; it is not classified as a
visual-only callback. Its configuration is the `star` child: loader
`14140fda0` passes that child to `14143d250` at `14141111a`. The latter loads
`parachuteDelay`, `workingTime`, `fallingSpeed`, `fallingVisc`, `rotationVisc`,
and related illumination settings. The constructor `14140e320` zeros
`+9a4..9b3` at `14140e4cb` (zero register established `14140e383`), and the
loader returns unchanged on a missing child. All 24 CM options have no `star`
child, so working time `+9ac` remains zero. Current bind-properties
`1414174a0` therefore leaves the entity's `+7a8` config pointer null and this
post-body call returns immediately. This native/data-specific no-op must not
be generalized to illumination/parachute projectiles.

Force preparation and the existing body engine remain explicit typed callbacks
with exact argument/state order. Their complete connection and constructor
state must pass the root's combined validation before claiming live motion.

`cm_motion_engine.h` connects the existing read-only
`scripts/missile_native/body.h` `aero_forces` and `integrate_body` children.
It binds below `body_advance`, which would repeat propulsion and its RNG draws.
The established engine's pure-air, zero-wind/extra-Cx/lever/mass-term/angular-
environment domain is explicit; unsupported conditions return dependency
without state mutation. This child adapter preserves density, translation,
padding and tail fields outside the older engine ABI. It does not substitute
the child for all of `1414251a0`: current environmental sampling, correction,
water/collision and other caller branches remain to be bound.

## Retirement sequence

`cm_lifecycle.h` preserves the current Rocket scene-pass entry logic in
`140308040..1403097e9`:

1. Process only active byte == 1; clear the per-pass scene index to -1.
2. Raw control states 3/4 call `1405eeaf0` before ordinary processing.
3. The Rocket's virtual `+1c0` is the false leaf; `+120` reads body
   distance `+298`. Its arming test is therefore `arming378 <= distance`.
4. A previously set expiry byte `+758`, or the native armed/deep-water test,
   requests retirement before the later frame call. A flag newly set by frame
   `141413990` is not rechecked here in that same source pass.
5. Nonqueued mode calls `1402fde40` and then `1405ee9f0`. Queued mode writes a
   40-byte command with captured entity/position. Its vtable `146cb4b18` slot0
   is `1403097f0..140309839`, which performs those same calls later, with hit
   identity -1, null auxiliary pointer and zero vector `1472b9630`.

`cm_retire_now` preserves generation checks, event delivery, re-read registry
state, optional lock, and `1402ceba0`. `cm_remove_from_update` clears the active
byte before queuing native 12-byte records, re-reads ownership for the second
event, then writes ownership one. Native event headers are
`0x100089fc2abcf` and that value plus `0x4a37df02`; they are not renamed to
guessed UI/component labels. Queue allocation/flush and entity-manager services
remain explicit; queuing must not become synchronous deletion.

The outer dispatcher is `1402fa580..1402faf42`, which dispatches this worker at
`1402faa78`. Full dispatcher phase order, source membership publication, creation
and disposal services still require their complete root integration.

## Spatial membership and publication

`cm_lifecycle_grid.h` carries the actual logical 32-byte nodes, relative
next/previous indices, cells and actor bindings. Final projectile-grid
initialization at `14036f688` sets shift 11, mask 15, dimension 16 and span
30720 (`46f00000`); the earlier constructor shift five is overwritten.

- Bind/unbind/update is `1405f11b0..1405f14e7`, with insertion child
  `1405f14f0..1405f160f`. Removal places the freed index at the front of the
  sentinel's free list. New allocation reuses that index before appending.
- Cell insertion `140337490..14033758b` sorts by node address/index, **not** by
  actor identity or firing time. Unlink is `1403373f0..140337482`.
- Same-grid movement compares unmasked coarse X/Z indices before wrapping to
  the grid. Even a wrap back into the same cell unlinks and reinserts the node.
- Activation `1405f03d0` uses `max(max(caliber,length)*.5, cloud_radius)`.
  Periodic ECS callback `1405f2e20..1405f2f63` updates only active byte one and
  retains the old cached radius as a minimum. These cached positions/radii
  are the broad-phase query inputs, not freshly interpolated source poses.
- Maintenance after updates (`1405f28f0`) waits for mutation count at least
  16, then resets the count. Holes or fragmented links exceeding
  `(node_count >> 3) + 1` trigger compaction.
- Compaction `1405f2f70..1405f3364` walks cells 0–255 and each sorted chain,
  updates actor `+40` before copying, and assigns contiguous indices in that
  order. It recomputes maximum radius and may shrink storage. Consequently
  compaction can change the order seen by later seeker queries.
- Reset `1405f2cd0..1405f2e1c` unbinds actor references in node-index order and
  preserves a singleton sentinel. Reset does not delete the actors.

IR's world-grid consumer uses these shared types directly. Physical allocator
storage is an explicit service; its logical capacity, free-list and node order
remain model state. Full ECS activation/publication phase order is still open.

## Prepared verification

The root owns the coordinated final execution. The new suites have **not yet
run**; no pass claim is made here:

| Suite | Cases | Original boundary | Raw corpus estimate |
| --- | ---: | --- | ---: |
| `cm_attachment_validate.py` | 712 | Full matrix helper/getter/provider, actual scalar math | 603,776 bytes |
| `cm_lifecycle_grid_validate.py` | 64 sequences | Full bind and compaction with native link children | 601,600 bytes |
| `cm_factory_initialize_validate.py` | 256 | Complete common initializer with observed virtual services | 81,920 bytes |
| `cm_motion_catchup_validate.py` | 768 | Complete fixed-step/history scheduler, visual-position and body-interpolation children | 442,368 bytes |

Each suite records current instruction/source/input hashes, exact counters and
bounded failure summaries and compares native C++, Node WASM and Chromium.
The grid suite does not yet cover maintenance/reset/periodic ECS callbacks.
The catchup suite covers both interpolation children, not the outer visual wrapper.
The scheduler's supplied motion child is test infrastructure, never a physical
substitute. The shared 150 MB finite retained ceiling and its recorded reason
must be active before these suites run; temporary Ghidra limits are rejected.

## Remaining work

Selected presets, upgrade/modifier application, group merging, effective counts,
the complete paired-dispenser selector and event/key producers remain open.
Current authored counts are never treated as a selected live loadout. Dynamic
matrix producer binding, complete force/body preparation, scene registration,
source publication, command draining and FM mass effects also remain explicit
integration requirements. The global RNG state is not reset per launch.
