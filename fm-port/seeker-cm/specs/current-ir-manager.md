# Current IR parent, prelaunch and designation mechanics

Binary: 2.61.0.69, SHA-256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
All addresses in this document refer to that image. New parent/helper ports are
**binary-recovered, validation pending**. They do not prove a completed browser
engagement. Existing component evidence is recorded in its own specs.

## Main tracking parent

`ir_manager.h` translates `14402dc30..14402efeb`. Only the first `0x180`
parent bytes are portable state here. Controllers at `+180`, `+1d8`, `+230`
remain owned by the existing missile engine and are invoked through typed
services. The source packet is at parent `+c8`, embedded optical state at
`+e0`, mode at `+d0`, transition time at `+d4`, and signed selected-part byte
at `+d8`. These offsets supersede older-build layouts.

Per update:

1. Call provider virtual `+40` if a provider exists. Compute `dt` from the
   current/previous raw-body times. An inactive parent can update INS and
   orientation, then clears published strength, fins, report count and boundary.
2. An active mode below 2 enters mode 3 only after the configured delay and,
   where present, the native INS distance/cone gate. Mode 5 re-enters mode 3
   when the fractional part of current time wraps below the previous fraction.
3. Call provider readiness again; do not reuse the first result. Map parent
   modes through `[6,6,6,7,8,6]`, table `14734c4f0`. Outside this table the
   seeker receives mode zero.
4. If the provider is ready, INS is enabled and its valid byte is exactly 1,
   project the inertial point through `14550ab90`. Otherwise supply the native
   empty designation. Call optical mode updater `144151df0` with query false,
   context suppression, current transition time, and persistent part hint.
5. Update provider/INS when required. Preserve the native distinction between
   a raw nonzero validity byte and a byte exactly equal to 1. Zero angular rate
   after tracking-state changes, or after an untracked non-provider sample.
6. Apply the configured leading-angle adjustment during its configured window,
   then call orientation `14550c180`. Unless it overrides guidance, call
   `14550e570` and `14550f630` when tracking or INS is enabled. No seeker module
   invents replacement guidance, propulsion or motion.
7. Publish strength/boundary/auxiliary results, update parent mode on tracking
   or lock loss, copy the embedded direction/range/point-valid state, and
   produce the datalink notification through the original channel/type/tag
   gates. Reports retain their native order and limit of eight.

`ir_manager_provider.h` binds the raw provider interfaces. The pose getter at
virtual `+68` is called twice, once for position and once for quaternion;
velocity comes from `+80`. Position and velocity are converted double-to-float
in the caller. Optical updates pass range-valid false and zero range/radial
speed to the INS update. Explicit designation velocity is the twelve zero
bytes at `147334fb0`. Observer identity is not replaced with target identity.

## Prelaunch lock and launch state

`ir_manager_prelaunch.h` translates `14402b450..14402c755`. It retains the
launcher parent image independently from the flight parent and requires an
explicit active optical-packet offset (`+88` or `+140`). It selects designation
records, performs native cached-source eligibility, handles the enable/ready/
lock states, and supports dual-packet optical selection. Dual selection runs
both native mode-3 samples on the same evolving seeker state, chooses by the
native strength comparison, then publishes that packet's field of view and
configuration flags.

The lock state machine uses the flight packet's current fields `+24/+28/+2c`
for time gates, `+38` for launch mode, `+3c` for its persistent mode policy,
`+30/+31/+4d` for INS/tracking policy, and `+80/+81/+105/+13c` for launcher
features. The blk loader/property metadata must remain the provenance for
those fields; this module does not invent defaults or labels for them.

Predictive acquisition executes native mode 3 with translated previous/current
body positions, then native mode 2 at the unshifted positions. The translation
uses the game's launcher prediction fields and INS gating, including constant
`0.18260720372200012` at `14734c4d0`. This is game code, not a fitted intercept
approximation. The callbacks carry the exact packet and additional mask.

Runtime globals remain explicit settings: mask `147b29468`, additional time
`147b2946c`, lock hold `147b24674`, query options `147b2467c/147b2466c`.
File-image defaults are respectively 0, 0, -1, and the separately loaded/query
bytes. Runtime override producers are **UNVERIFIED**. Input-command `context
+cc`, active-packet initialization and provider/launcher bindings are supplied
state, not guessed player-control behavior. The full prelaunch port still
needs its original-instruction trace suite before a verified claim.

## Launch initialization and RNG consumption

`ir_manager_launch.h` translates `14402d9f0..14402dc28`:

1. Convert the raw body to the optical 11-float body and call `144151960`
   (`optical_point_jitter`). This consumes its already recovered hint/surface
   draws from the caller's seed.
2. Clear the exact orientation/guidance accumulator fields and set their
   current configuration flags. Do not replace or reconstruct controller state.
3. Advance the shared seed by three Weyl increments even when INS valid is not
   exactly 1. For valid INS, evaluate the three existing xor-fold/product
   random draws, map each with `(mantissa_float+mantissa_float)-3`, scale by
   flight `+34`, and add to the inertial point in X/Y/Z order.
4. If signed flight `+38` is positive, call `14067e2f0` with source tag and
   false, then set parent `+7d/+7e/+7f` notification state.

No new seed is selected by the port. Startup `1444e4b70..1444e4be7` seeds the
global launcher RNG from external startup inputs, while separately initializing
the INS noise tables with the fixed seed `42c5ffb1`. These are distinct random
sources. Exact replay must retain both the shared launch stream and the
per-instance state.

## Shared designation and inertial helpers

`ir_world_designation.h` translates:

| Function | Role |
| --- | --- |
| `143666d20..143666e81` | preferred then fallback designation-row selection |
| `143666960..143666d1d` | row to 92-byte aim descriptor |
| `14550b1f0..14550b4e4` | initialize/designate INS point and velocity |

Selection first looks for byte `+49 == 1` with preferred type mask, then the
first fallback-mask match. It does not add validity/channel gates. No-row output
preserves untouched bytes, supplies forward direction from the body quaternion,
and sets target ID -1. The record producer clamps lag to explicit global
`147b24688`, uses any nonzero record byte `+2` for alternate origin, and treats
point-valid `+10 == 1` distinctly. The point branch clamps range to at least 1;
the non-point branch reports range zero and preserves its own rate operation
order. Source tag, association and target ID are copied from the record.

`ir_world_inertial.h` translates projection `14550ab90..14550afd1`, update
`14550b4f0..14550bef7`, source selection `14550fba0..14550fc35`, and noise
initialization `143580e30..14358114c`. It retains the exact 44-byte navigation
payload, 80-byte rows and 20-byte property prefix (flight packet `+1f4`).

The update selects the first matching row subject to channel, source mask,
association/tag and validity checks. With seeker tracking it updates the native
point and range-dependent velocity, zeroes drift offsets, and preserves the
angle/rate output buffers. Without tracking it accepts designation/provider
updates, applies the original noise drift when GNSS is disabled, extrapolates
the point, then computes angles from the pre-update line of sight and rate from
the extrapolated point. These use different native quaternion reduction orders.

The noise tables have 514 entries for permutation, scalar, 2D and 3D gradients,
14,392 total bytes. Seed `42c5ffb1`, LCG multiplier `41c64e6d`, increment
`3039`, six gradient draws per row, descending shuffle and forward repetition
are taken from the instructions. Drift constants are 60 (`146ca5c80`),
0.30000001192092896 (`1472ab01c`) and 20.293798446655273 (`1473d4860`).

## Validation and remaining dependencies

Prepared end-batch suites: `ir_manager_validate.py` compares the entire main
parent with supplied seeker/controller results and absent external provider;
`ir_world_inertial_validate.py` compares original projection/update and complete
noise tables. Provider getter integration, full prelaunch traces, and the new
designation helper suite remain **UNVERIFIED validation** until executed.

The parent interfaces return dependency status 2 when a required service is
missing. They do not publish a synthetic miss/lost lock. External world,
controller, provider and channel mutations require the enclosing simulator's
transaction/replay snapshot. Missing engine integration, world visibility or
runtime input producers are not closed by these numerical ports alone.
