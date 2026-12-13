# Current radar connection work

Authority: installed `aces.exe` 2.61.0.69, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
Resource definitions are the independently retained installed 2.61.0.71 assets.
Executable and resource versions are deliberately recorded separately. Old
research is a navigation aid only. All new modules below are **UNVERIFIED by
execution until their coordinated original-instruction checks pass**. Function
recovery is not equivalent to complete engagement verification.

## Properties and key consumers

| Current function | Role and relevant keys |
| --- | --- |
| `144154510` | Radar seeker root; `targetSignatureType`, `active`, `semiActive`, target classes, search/designation controls, filter coefficients, `scanHalfSector`, `scanPeriod`, prolongation/reset, shared head properties. Produces the `0x408` prefix consumed by the C++ view. |
| `14413ac20` | Mode frame; combines transmitter, receiver, frequency-band masks, per-band response, visibility and multipath inputs. |
| `14413a260`, `14413a5c0` | Transmitter/receiver property conversion. |
| `144139ae0` | Antenna property conversion; loaded beam thresholds, widths, exponents and sidelobe response. |
| `14413d250`, `14413b5a0` | Distance/Doppler gate and scalar-channel properties, ambiguity periods, reference widths, leakage, zero/main-beam notches, cross-coupling and angular resolution. |
| `144138b20` | `radarCommon` global overrides, including multipath, reference-width, chaff line-of-sight and angle-finder switches. |
| `1455205b0` | Owning radar guidance loader: `warmUpTime` at parent+24, `workTime`+28, `uncageBeforeLaunch`+2c, `inertialNavigation`+2d, `lockAfterLaunch`+2e, `permanentlyActivated`+2f, `lockTimeOut`+30, `lockDistance`+34, `reacquireTarget`+38, `useTargetVel`+39, `afterLaunchSpeedUp`+3c, inverted `disableTOFInHud`+48, `launchAngleMax`+4c/+50, `timeTableCorrection`+40/+44. Radar properties start+80, navigation+488. |

`tools/radar_properties_oracle.py` executes the current loaders with decoded
DataBlock services. `radar_properties_profiles.py` requests every one of the
179 installed root radar definitions, retaining two math-dispatch images each.
The raw parser and named global mode registry are outside that loader harness;
current retained definitions do not contain named/repeated mode entries.
The loaded image is the authority for the C++ runtime. `radar_properties.h`
does not reconstruct defaults or interpret missing keys itself.

Current band classes are initialized from
`sensorsConstants/radarFrequencyBandCrossSection0..4`, with legacy
`radarFrequencyBandsProperties0..4` fallback. Each record contains `band0..17`
and `crossSectionMult`. Current masks are `1c00,380,70,8,7`, with multipliers1.
The newer `radarCommon/frequencyBandsPropertiesN` override is absent from these
assets. The profile writer refuses unsupported authored overrides rather than
using a zero-filled global table. Tree attenuation requires the native derived
coefficient, not a guessed transparency interpretation.

## Per-tick numerical order

1. Parent `145524c20` advances activation phase. Before phase2, `lockTimeOut`
   is strict. If inertial navigation is valid, the point plus drift offset must
   additionally pass the signed head-angle-square and strict `lockDistance`
   tests. Phase4 retries at the native fractional-time wrap. Table `1473d4948`
   maps phases0..4 to seeker modes `5,6,7,8,6`.
2. Parent supplies its own transmitter frame or obtains an illumination frame
   through `1455218d0`. The latter selects the first eligible80-byte source
   record, respecting reconnect/source-tag and launch mode. An absent launcher
   or absent eligible record is a real source absence; no always-on transmitter
   is inserted.
3. `1441585e0` runs the selected mode. `radar_manager.h` preserves reset, slew,
   designation, repeated-channel observation, coast, timeout and filter order.
   Its scene observation and mode7 search services are required dependencies.
4. The per-target return `14413de20` starts with source availability, local
   bounds, current pose and water clipping. Its old/current finite-frame
   queries execute `14413b820`. Target-local incoming axes use the current
   quaternion convention, including the native all-zero-quaternion branch.
5. Bands are processed in their input order. Each native signature record is
   multiplied by source-class and frame response, then by all selected bit
   factors0..31 in that order. The minimum signal test precedes the gates.
6. `14413cd70` evaluates scalar ambiguity, gate overlap, leakage and reference
   response. `14413d810` composes range/Doppler coupling, beam-relative and
   absolute Doppler, notches, angular overlap and resolution. Overlapping
   notches use the native **intersection**, with native insertion order.
7. Weighted fields accumulate without normalization. Strictly greater weight
   owns source metadata. The two angular width fields have different multiply
   associations. Rotate the direction back to world, apply angle-finder alias,
   then visibility. Attenuation multiplies fields0,1,3..11, leaving field2.
8. `144145740` combines accepted returns. The first16 accepted sources are
   stably sorted for reporting; later sources still contribute to tracking but
   do not replace those report slots. Deviations use native four-lane reduction
   order and then the remainder. Ground returns enter only through the native
   clutter branch. `144146640` instead selects one independently admissible
   strongest source, with different output-preservation/normalization behavior.
9. `144157ee0` performs angular acceptance first, then scalar filtering.
   `1441584d0` coasts. Rejected scalar channels and accepted angular state must
   not be conflated. The shared angular AL result is compared directly.
10. Parent phase transitions depend on tracking and `reacquireTarget`. Shared
    `14550ab90`/`14550b4f0` navigation projection/update retain distinct receiver
    and provider position/velocity. Parent orientation/guidance/propulsion
    remain the existing workstream's engine-owned interfaces.

## Visibility cache

`radar_world_cache.h` ports `14413ffb0..144140313`. Cache keys are unsigned
`sourceIndex<<32 | targetId`; records remain sorted. Refresh occurs for negative
record time, or after the minimum interval when maximum interval, origin
displacement or direction-dot threshold triggers. Both ray output words and
the original result byte are replayed. The cache never guesses clear sight,
evicts a record, changes source order or drops work to meet storage capacity.
Caller storage exhaustion is an explicit dependency failure.

## Radar emission

`radar_support_emitter.h` ports `145523700..1455239e3` and guidance virtual+40
`1455261b0..145526275`. Phases2..4 emit the game radar-intercept signature;
family, semi-active, mode-active and global/mode band masks gate it. Head-angle
polynomials, normalization placement, antenna exponential, sidelobe minimum
and transmitter factors retain current operation order. Record+38 is opaque
metadata loaded from guidance property+20. Rocket `1414158e0` merges this
optional guidance source; it is not a separate invented projectile class.

## Implemented boundaries and remaining work

| Boundary | Status / required evidence or implementation |
| --- | --- |
| Filter/coast/designation numeric state | Written, original-instruction/native/WASM validator prepared; not run yet. |
| Scalar/combined gates | Written, validator prepared; not run yet. |
| Current property images | Original loaders completed179/179 seeker definitions and179/179 full0x710 parents, both SSE/AVX dispatches. Every parent inline0x408 image equals the separately loaded seeker image. Canonical pointers and named source identities remain explicit relocations; named integer tokens are not verified game IDs. |
| Per-target accumulation/alias | Written from current instructions. `radar_observation_source.h` now ports availability, bounds center, water clipping and historical/current finite-query construction. Requires a full original-instruction oracle and real source virtual/terrain bindings. |
| Aggregation | Both numerical paths written; supplied-producer oracle prepared. This does not certify source or clutter producers. |
| Visibility cache | Written;384-case original-consumer validator prepared. Current missile observer passesNULL cache in allthree arms, so14413ffb0 uses its direct1413d97b0 arm despite the initializedglobal cache policy. Actual flat terrain/ray service remains required. |
| Radar emitter | Both scalar and virtual wrapper written; 512-case original-instruction validator prepared, both exponential dispatches. |
| Complete observation `1441557d0` | Current group-collector orchestration is written in `radar_observation_world.h`, using shared exact ID/grid APIs and actual return/clutter callbacks. Numerical final acceptance/report/association updates are in `radar_observation_result.h`. Legacy collector branches and real producer integration remain. |
| Mode7 search | Range/Doppler scoring and1024-bin occupancy are written. Sorter`14415bd80..14415cd70` has990 instructions matching the retained native research listing after relocating code addresses; its new C++ port and128-case original-code checker are prepared. `radar_world_search_loop.h` connects shared ID lookup/eligibility/grid enumeration, actual pose, trials, sort and observation for the current no-angular-scan arm. Larger authored scan sectors remain an explicit dependency; all179 current definitions have sector0. Pose and complete observation bindings still need integration. |
| Ground clutter | The full sampled kernel and point child have a bounded mechanical labelled-C++ generator, runtime adapter and original-instruction validator prepared. Native legacy/common globals and reflectivity curves have an original-loader producer. `radar_observation_clutter.h` connects them to missile aggregation. All three missile observer arms explicitly force sampled mode at`14415677f/144156e08/1441574ae`; analytical ground is not substituted. Numerical and browser-cost checks remain required. See `current-radar-sampled-ground.md`. |
| SARH provider correction | Leaf `143666830..143666954` and wrapper`14067de90..14067e2e1` are ported. The latter preserves the direct-owner arm's modifier side effects followed by original-vector return. Actual ECS/cached-pointer resolution and sensor virtual+118 producers still need binding. |
| Full launcher/flight manager | `radar_manager_parent.h` ports complete145524c20 active/inactive chronology, controllers and tail display publication. Prelaunch/activation is in`radar_manager_prelaunch.h`. Full parent original-instruction/control-call validator is prepared but not yet run. Native param8 is missile age and param11 is separate scan epoch. Engine integration remains root-owned. |
| End-to-end browser/replay/performance | Requires all real producers bound, final engine patch and root-coordinated smoke/performance batch. No result claimed. |

No in-game engagement captures are assumed or requested. Remaining checks use
the executable and retained datamine. A supplied-service oracle proves only
the named consumer boundary, not the substituted producer.

## Concrete world and registry binding

The requested world is an infinite flat ground plane atY=0 with otherwise void
space. Sea level does not imply water. `radar_world_live.h` binds the actual
aircraft/CM source contexts, native metadata, shared spatial grids, per-source
returns, sampled clutter and mode/search runtime. `flat_world_terrain.h` executes
the current heightfield ray, four-triangle cell, height and normal bodies on
explicitly configured uniform-zero compressed data; no analytical ray/plane
division or manufactured upward normal replaces those functions. The world
owner selects a native tile covering the query and owns the top-level ray and
surface wrappers. Source virtual+20 is a team/side value, not source kind.

Mounted countermeasure creation is now closed for the current96-aircraft
documents. Loader`1430f7bf0..1430f8258` searches exact `counterMeasure` at
`147832462`, resolves the child's `blk`, dispatches its resource `type`, then
appends to the container at`1430f80be..1430f80c9`. Aircraft caller`140dc6e6b`
passes unit+1400 and its effective vehicle DataBlock (selected at
`140dc6c5f..140dc6c70`); common caller`1404747c6` uses the same unit container.
The count is unit+1410. All96 documents have zero exact `counterMeasure`
occurrences. Their22 lowercase `countermeasure` control-program blocks are a
different key. Raw byte hash`14021b670` and name lookup`1400ed210` do not fold
case. `radar_properties_mounted.py` retains this source-identity census at the
final batch and rejects any future matching child until its resource is read.

Radar type`ecm` is registered at`140c682ed..140c682fb` with factory`1440605b0`;
its instance factory`144060560` initially sets enabled+30=1 and registered+34=0.
Update`144060710` registers/removes each actual band through
`1405f8000`/`1405f83b0`, family1. IR type`ircm` is registered at
`140c6832c..140c6833a`; instance`14372d860` starts disabled, and
`14372db80` updates family4. Empty registries follow from absence of configured
instances, not from an assumption that enabled state defaults tofalse.

The extra veto`1405f4770` reads a timed smoke-sphere grid at`147b9bce0`; it is
not a water test. Producer`1405f5c30` is the ECS `smoke_add_to_grid_es` system
registered by`1405f68c0`, using `SmokeGridObject`/`smoke__grid_object`.
For the current24 disposable CM definitions, the CM workstream closed both
creation paths: calls`140bebda7`/`140bedaae` require auxiliary+ac==1 at
`140bebd1f`/`140beda31`; constructor`141405fca` zeros that byte and only an
`explosionSmoke` child (`147865e70`, lookup`140baeac0`) sets it at`140baec06`.
None of the13 complete CM launcher resources has that child. The alternate
`1405f45e0` path requires auxiliary+8c==1 at`140bebdc1`/`140bedab8`; all24 CM
definitions explicitly set `smokeShell=false`, loaded at`140bae92a`/`140bae92f`.
Thus this requested empty world plus these CM actions does not create veto
spheres. This proof excludes unrelated ordnance, smoke shells and aerobatic
smoke actions; they must not inherit an empty-grid answer.

## Original data recovery results

Root-authorized input recovery ran after bounded pilots. The standalone radar
loader produced358 images for179 definitions (`radar-properties.bin`,369,456
bytes). Full constructor145520410 and loader1455205b0 produced358 variants,
including launch/controller tables, in505,804 deduplicated bytes
(`radar-flight-properties.bin`). Reports retain executable/resource hashes and
lookup provenance. These results verify original loader execution and inline
agreement; they do not certify the new C++ per-tick ports.

Harness defects were corrected without changing game constants or acceptance:
the initial pilot name filter missed underscores, an image-base indexed scalar
table at146c7d408 was omitted from RIP-only mapping, and seven AIM-54 resources
had repeated `multipathEffect` vectors. Native1430a85b0..85c3 selects the first
matching parameter;1430a85fb checks Point4 tag6. The final179-resource run has
zero unresolved loader failures. Full-parent pilots and collection had no
additional failures.

All57 live radar catalogue entries load family1 (32 SARH,25 non-SARH). Across
all179 installed definitions,128 are family1 and51 family2. The aircraft sensor
aggregate1430fd120 uses mask0x94, excluding family1; that does not authorize
an empty sensor list for family2 or optical family4.

The first aircraft auxiliary container is the actual sensor collection,
loaded by1430f89b0 through140f83d8d. Exact `sensor`14777f1d4 children resolve
`blk`1477f2a04 and resource `type`147837c8c. Constructor dispatch is1430f8e5f,
instance dispatch1430f8ed4. The96 aircraft documents reference107 distinct
sensor resources; `radar_properties_sensors.py` retained all107 successfully
in513,123 compressed bytes, with per-resource hashes in
`radar-sensor-resources.json`. Types:64 radar,30 rwr,7 mlws,4 lws,2 lds.

Current RWR/MLWS/LWS instance vtables use signature leaf143705200 (zero
strength, negative incoming direction, zero tail). Radar instances use
1436ab0c0; LDS uses14405adb0. LDS accepts family4 and its two assets author
band15 or band16. Current optical queries use ordinary bits0..9 plus optional
aim-source bit10 (`14805f0e0`, current gameplay value1024), so the LDS mask
gate14405ae78..7f returns zero before any active-beam calculation.

Twenty-two radar assets have infrared transceivers with band1 and power50,
but the source classifier1436ab19b..1a1 requests class1 for family2 and
class−1 otherwise. Loader14413ac20 writes transceiver+124 only0..7, default1,
from `targetSignatureType` overriding `visibilityType`. Parent1436977b0
writes explicit transmitter+50 from the same0..7 classifier at14369a110;
illumination+50 copies transceiver+124 at14369c26d..273 or defaults1 at
14369c284. Therefore all three source masks are zero for ordinary family4;
1436ab2f6 returns without active emission. ContextID−1 arm1436ab645 also
writes the native zero record directly. `radar_support_sensor_source.h`
exposes this proof-gated branch and the original maximum leaves, preserving
nonempty sensor descriptors and actual activation state. This is not an empty
sensor list or a forced-disabled radar. Family2 active radar emission remains
an explicit dependency until its full actual radar state/pose chain is bound.

## Native global initialization and ray-cache ownership

The common globals producer executes static initializer144147740..1441478c4
(pointer at147a57d80) before the legacy slice and radarCommon overrides. It
is a leaf absent from unwind-only xrefs. Write1441478bb storesword0x0100 at
14808da4c, so useTraceCache14808da4d defaults true. Native recovery retains
1,424 bytes for both CPU dispatches and allfive reflectivity curves. Earlier
fresh-BSS values were explicitly unverified; that coverage failure is retained
with the corrected output. A missing stack live-in was fixed from140e97ea6,
which savesR12 toRSP+90 before140e98a04 reloads it betweenbandclasses.

Missile observation1441557d0 setsRSP+2f8=0 at1441567a3,144156e2c and
1441574d2. Its aggregate starts atRSP+180, so this is aggregate+178.
Ordinary144145969/970 and strongest1441467bb/c2 copy that field to their
sourcequery+168. Source14413fb39/fd90 passes it inRCX atcalls14413fb81/fdce
to14413ffb0. Therefore allcurrent missile observer arms use the null-cache
direct1413d97b0 path, independently of the true global cache default.
Cache object periods/displacement/cone settings are not inputs to this path.

The current default group-collector byte147b2466e is1 in file-backed data,
file offset129119854. Bytes147b2466c..147b24673 are0101010101010000.
The current direct-reference scan found no stores/address-taking to that byte.
The supported current default therefore uses collector1; changing this
development/configuration state would require the separately identified
legacy collector0 branch. Its absence from the new port does not create an
unavailable-evidence blocker for the current default scenario.

## Radar allocation, launch and engine hook

`radar_manager_factory.h` ports prelaunch factory145521420 (0x100 bytes),
flight factory145523240 (0x260 bytes), and launch reset145524af0. Constructors
preserve all bytes that native code leaves untouched. Flight initialization
inherits exactly76 seeker bytes and44 inertial bytes; it does not copy the
entire88-byte seeker record over the constructor's remaining defaults.
Launch consumes exactlyone sharedseed draw, stores the xor-fold high byte at
parent+d0, resets the original controller slots, and dispatches14067e2f0 only
when flight.lockAfterLaunch equals1. The full allocation/controller state is
available to the engine owner; no controller implementation is replaced.

`radar_manager_engine.h` binds the full parent145524c20 to the real seeker
runtime and the existing engine controller bridge. It copies literal old/new
float packets and publishes controls58..77 only on a successful update.
Provider/source-frame producers remain explicit. Full prelaunch145522850
orchestration and its final original comparison still require completion.
Factory/launch and fullparent validator sources are prepared; no C++ numeric
or browser checks have run yet.

## Current radar mount scope

Radar configuration virtual+10 is1436a2f10. It reads `turretIndex`
(1436a2f4f) and `designationTurretIndex` (1436a2f89), each default−1, plus
`designationFromBody` defaultfalse. It initializes instance40/48 to−1 and
only replaces them when a successful14144b850 result has the requested
turret ID. The96 retained vehicle sensor arrays author none of these three
keys. Helper14144b850 returnsfalse for gun24<0 (14144b8b8..bf); when it
returns true it writes that nonnegative ID to output0 at14144c768 and
returnsSETNS at14144d5f5. Therefore no successful result can match the
current requested−1 IDs, independently of the aircraft's gun count.

The initialized indices remain−1 for the current configuration. Runtime
1436a3e90 skips its turret-pose14144b850 arm and supplies the original zero
turret rotation term. This excludes only that runtime mount branch; radar
scan-pattern/frame transforms and provider correction remain applicable.
