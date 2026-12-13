# Current IR parent properties and launch admission

Executable: 2.61.0.69, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
Installed data has its independent version and hashes in the retained metadata.
No engagement captures, real-world model or fitted constants are used.

## Full property loading

The parent is **0x480 bytes**, allocated by `1440293e0..144029606` and
loaded by `144029610..14402a565`. The previously retained 184-byte primary
optical packet is only the subobject at +88. Secondary optical starts at +140;
INS +1f4, orientation +20c, autopilot +260, loft +2f0 and propulsion +368.

| Mechanism | Original loader |
| --- | --- |
| Launch tables | `145508f40..145509e56` |
| Both optical heads | `14414ac50..14414b784` |
| INS | `14550a8e0..14550a9cc` |
| Orientation | `14550bf00..14550c17e` |
| Autopilot | `14550c860..14550da80` |
| Loft | `144160d70..1441612d3` |
| Propulsion | `14550efc0..14550f626` |

Out-of-line regions are +58 (12-byte rows), +68 (108-byte rows), and
+260/+270/+2b0/+310 (12-byte rows). Native sorting, conditioning, defaults,
units and scalar functions run as original instructions. Decoded DataBlock
lookup, memory allocation and formatted keys are explicit services. This
does not certify the raw binary BLK parser or unrelated wrong-type coercions.

The retained `ir-flight-properties.json` contains 135 keys and 218 exact
consumer return-address/path pairs, code hashes and per-source hashes.
Important top-level consumers include:

| Key | Return address after getter |
| --- | --- |
| orientationAutopilotLeadingMult | `144029642` |
| warmUpTime / workTime / acquisitionTime | `144029663` / `144029684` / `1440296a3` |
| inertialNavigation / inertialNavigationMandatory | `1440296c1` / `1440296dd` |
| designationError | `1440296fc` |
| lockAfterLaunch / lockMode | `14402971a` / `144029747` |
| permanentlyActivated | `1440297b3` |
| lockTimeOut / lockDistance | `1440297d2` / `1440297f3` |
| afterLaunchSpeedUp | `144029814` |
| reacquireTarget / uncageBeforeLaunch | `144029836` / `144029852` |
| launchAngleMax | `14402987d` |
| useTrippleClickLockInTpv | `1440298c4` |
| applyExtraDifficultyParameters / disableTOFInHud | `1440298e3` / `144029902` |

The original loader collection completed for all 169 current optical parent
definitions and both scalar dispatches: 338 packets, zero failures. Every
primary optical packet equals its independently collected existing packet.
This is input-loader evidence, not a claim of completed live engagement
validation. Canonical per-asset addresses identify relocated regions; the
opaque allocator identity is not a physical or numerical constant.

Final retained data is 374,640 binary bytes and 569,363 summary bytes;
the representative pilot retains another 26,994 bytes. The summary preserves
the initial scratch scalar-domain labeling failure and its binary-supported
correction. No model meshes, executable snapshots or full instruction traces
were retained for this collection.

## Launch order and rules

The guided branches of `141489de0` obtain/create the prelaunch object,
send request events through virtual +18 (`14402add0`), and update it through
virtual +28 (`14402b450`). The published result's +34 is prelaunch phase +3c.
The actual prelaunch constructor/commands and update are implemented in the
separate factory/commands/prelaunch modules.

Guidance property virtual +78 is `14402ac00`. It always writes angular limits
using the native MINSS operand order. If neither range-valid byte +28 nor
closure-valid byte +34 is set, it returns false without inventing an envelope.
Otherwise it computes the executable's atmosphere polynomial, native square
root/reciprocal scaling, own-axis velocity and target-relative inputs, then
calls `145509e60` on FlightProps +58. World values `147b23d00` and
`147b23cf8` are explicit inputs. The range-valid height input is exactly
`bodyY + 0.5 * (directionY * range)`; previous informal interpretations of
the decompiled expression must not replace this instruction order.

`145509e60` selects or interpolates the sorted table rows, evaluates the
27-coefficient expressions in native float order, writes all outputs, and
returns true only when the upper primary range exceeds both its lower range
and zero. A false return means no envelope from this helper, not automatic
launch denial. When an envelope and selected target exist, the caller applies
`143666e90`: native quaternion projection, azimuth atan2 test and elevation
squared-tangent test. `ir_manager_admission.h` implements these helpers.
`ir_manager_angular_math.h` supplies the actual 146c70e80 finite-angle
polynomial/reduction branches for current launch angles, with explicit SSE
versus FMA dispatch. Huge-angle reduction and exceptional error handling are
not replaced with a standard-library approximation; unsupported inputs return
a dependency status.

The final guided-channel gate at `1414904be` accepts a published signed phase
greater than 0x3f **or** common projectile `operated == 1`. Therefore phase
0x50 permits LOAL; requiring every missile to have a tracking lock would be
wrong. `operated` is a separate common projectile key, loaded at
`14141ac50..14141ac64`, default false. The gate next requires owner +16b0 bit4
when property virtual +38 flags intersect 0x6f, and requires the earlier fire
request still to be true. The flags helper is `14402ad70`, using current
parent fields and global warm-up flag `147b29470`.

The earlier input, selected weapon, aircraft release-limit/bay logic and the
following `141485310` / `1413e18f0` generic weapon request are separate stages.
The CM/weapon workstream owns the generic request implementation. These must
be composed; passing the final phase gate alone is not a complete launch.

The shared aircraft release gate is now implemented in
`ir_manager_release_limits.h`. Channels7–9 and14 enter the same generic branch
at `14148c230`, with its continuation at `14148d368`; none enters the separate
bomb/torpedo-specific branch. The exact `14147f7b0` getter order is selected
gun lookup, virtual+1a8, +1b8, +1c0, +1c8, +1b0. A failed initial selection
performs the native second lookup and preserves its distinct flag semantics.
The selected-gun lookup itself (`14147f230`) remains a precise service over
the actual loaded array; arbitrary first-gun substitution is not allowed.

`140e031c0(unit,false)` is also ported. It first queries each reached system
category12 component's virtual+D0(true), then reads the actual FM flags and
gear parameters. The false argument makes its optional UI-message branch
unreachable. Missing component records are a dependency, not an assumed
intact or damaged gear state.

The gate quantizes gear and bay fractions with native CVTTSS2SI/clamps and
the exact255/reciprocal constants, checks the current float field+8264 and
double field+8688, and evaluates the native atmospheric-speed expression
from double velocity+15b0 and unit height+cfc. It preserves the original
MINSS/MAXSS operand order and ordered/unordered comparisons. Runtime
atmosphere fields147b23d00/147b23cfc/147b23cec are explicit. RocketGun's
confirmed virtual+230=false excludes the later special height-bound branch.
This common numeric gate is shared by CM and missile launch integration.

## Preparing a cold seeker without advancing flight tick zero

All 66 optical missiles in the live catalogue match current parent packets;
all are ordinary family4, lockMode0, not permanently activated and without a
second head. Of these, 59 have warmUpTime1s and acquisitionTime/workTime20s.
The remaining seven have 2s and60s respectively: `atam_mistral`, `cn_ty_90`,
`su_9m336`, `su_9m342`, `su_9m39`, `us_aim92_stinger`, `us_fim-92b`.
Every one has lockTimeOut0. These values are original-loader outputs, not
inferred preparation durations.

AcquisitionTime is the search-window limit, not a mandatory lock dwell.
Ordinary optical mode4 reports tracking on the first accepted observation.
The cold-start helper `ir_manager_preroll.h` keeps baseline FM tick0 and missile
local time0 intact: it creates the native prelaunch object, calls the actual
enable callback at a negative timestamp, then executes every native prelaunch
update on a supplied48Hz schedule ending at time0. The scenario supplies the
initial launcher/aircraft snapshot or a deliberate prehistory. A static initial
snapshot is an initialization condition, not a claim that a flying aircraft's
earlier motion has been integrated.

The strict native warm-up comparison is elapsed>warmUpTime. The helper reports
the actual transition tick and timestamp; float32 rounding can put it one tick
before zero. Warm mode20 uses optical mode0/1 and does not observe targets.
Any reached active acquisition uses the actual bound scene; the initial
single-record aircraft history returns its stored pose exactly, as native
140e4b220 does. If acquisition fails, the native search phase remains and
launch must wait or fail admission. No ready phase, lock result or elapsed
timer is assigned by the scheduling helper. Resulting seeker state and all
external world-cache/random state must be retained by the root transaction.

## Source-channel mutation

Launch reset optionally invokes `14067e2f0`. The port in
`ir_world_source_channel.h` resolves the owner and linked root, visits the
root +848 owner first, then four handles at +2e0/+2f0/+300/+310, and calls
every eligible device's virtual +120 in order. The +848 handle is refreshed
in place; the four other handles are refreshed as copies. Duplicate owners
or devices are not removed. Their concrete generation/component registry and
device virtual operations remain explicit bindings. The root selection prefix
of `14067b740` is ported; its subsequent ECS component veto is not assumed
absent.

## Validation status and remaining dependencies

The full original-loader extraction passed. The port suite
`ir_manager_admission_validate.py` is prepared for the coordinated end batch:
all 338 current variants plus 256 edge cases, comparing original instruction
answers against native C++, WASM and Chromium. The512-case
`ir_manager_release_validate.py` additionally compares the original shared
release blocks, gear helper and exact getter callback trace. Neither has run.
The final
phase gate is statically traced; its complete upstream weapon-controller
composition still needs the shared integration checks. World atmosphere,
registry generations and reached device methods must be actual bound inputs.
Unbound dependencies return status2 rather than a fabricated launch outcome.
