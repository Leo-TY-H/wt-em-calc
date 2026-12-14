# Mechanics-recovery milestone

Status: **RESUMED 2026-12-13, IN PROGRESS** (continuation on branch `seeker-cm-recovery`).
Rows changed in the continuation cite a `recovery-*.md` document. Count now: 51 RECOVERED,
5 PARTIAL, 0 BLOCKED, 4 NOT APPLICABLE. Implementation, validation and live integration
remain separate milestones.

## Classification and stopping rule

- **RECOVERED**: all behavior required by the row is supported by direct current
  executable/datamine evidence, with its algorithm, inputs and conditions
  documented.
- **PARTIAL**: required behavior is unresolved and the available evidence can
  still be investigated. Unimplemented code alone does not make recovery partial.
- **BLOCKED**: specific necessary evidence is unavailable. The reason and what
  would supply that evidence must be documented. Lack of time, unfinished
  analysis or unrun tests is not a blocker.
- **NOT APPLICABLE**: a documented scope or native/data gate excludes the
  behavior from the supported simulator scenario.

Stop only when every row has a final classification and none is PARTIAL.
Any BLOCKED row makes the recovery milestone **incomplete**. At that point,
consolidate REPORT.md, coverage, the source patch and continuation prompt, then
return control immediately. Do not start the next milestone automatically.

## Scope and authority

The required fleet is the existing live catalogue: **96 aircraft and 123
missiles** (66 current family-4 optical/IR, 57 current family-1 radar). The data
inventory also retains non-live definitions; their presence is not a support
claim. Countermeasure coverage is at all **24 projectile options**, with
selected presets distinguished from 666 alternative authored mount entries.

The user-defined world is infinite flat ground at sea level, Y=0, and otherwise
empty space. Native queries still distinguish terrain, water, level objects,
aircraft, projectiles and timed visibility blockers. This scope does not justify
invented clear/zero answers for applicable mechanisms.

Current authority: executable 2.61.0.69,
SHA256 `fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`,
and installed datamine resources 2.61.0.71. Raw bytes, decoded instructions and
original-loader output are authoritative; decompiler expressions do not override
instruction ordering. Engagement captures are expressly excluded by the user.

## Comprehensive checklist

The entries below record the documented state at the user-directed stop.
Evidence paths are relative to this specification directory unless stated.

| ID | Original requested mechanism | Status | Evidence / remaining recovery question |
| --- | --- | --- | --- |
| SIG-01 | Engine state, throttle, synchronized/observer-dependent RPM and afterburner selection | RECOVERED | `current-aircraft-signatures.md`; 140e5c900 and engine-observation evidence |
| SIG-02 | Engine/turbine IR power and thrust, including lookup tables | RECOVERED | `current-aircraft-signatures.md`; 143165180,144c58a60,144c58560 |
| SIG-03 | Afterburner signature and engine/nozzle locations | RECOVERED | Same; 14411c5e0 engine/afterburner passes and native nozzle averaging |
| SIG-04 | Airframe thermal signature, altitude/Mach/background coefficients | RECOVERED | `current-aircraft-source-recovery.md`; original thermal curve builder and initialized globals, with actual atmosphere/Mach/altitude as native state inputs |
| SIG-05 | Aircraft IR aspect and loaded aircraft coefficients | RECOVERED | Same; 96 original-loader coefficient packets, ordered positive modification multiplier and current aspect consumer |
| SIG-06 | Range, finite size, angular response and candidate/source transformation | RECOVERED | `current-optical-mechanics.md`, finite-response/candidate evidence |
| SIG-07 | Sun signature, admission, occlusion and aggregation order | RECOVERED | `current-optical-sun.md`, `current-optical-modes.md`; native Sun-after-candidates order |
| SIG-08 | Ground/background and visibility queries in the flat/void scene | RECOVERED | `current-flat-world-recovery.md`, `current-radar-smoke.md`; native query/write order, flat terrain kernels, and current impact-smoke mask exclusion |
| SIG-09 | Aircraft radar cross-section by aspect and maximum-signature query | RECOVERED | Same; initialized RCS scale/exponent, aircraft/weapon aspect, full unit wrapper and distinct maximum-query order |
| SIG-10 | Unit-level weapons, fire and sensor/attachment signature composition | RECOVERED | `current-aircraft-source-recovery.md`, `current-radar-connected.md`; exact parent/weapon/fire/fuel-dump composition, current sensor class/mask gates and loaded coefficients; selected inventory is CM-01 |
| SIG-11 | Signatures/bounds/aim nodes for every supported aircraft | RECOVERED | `current-ir-aircraft-sources.md`;96/80 collision resources,141 aim entries, exact resource-default matrix ownership and source inputs |
| SIG-12 | Signature sampling time, pose histories and native order of source requests | RECOVERED | Same; native history publication and source sampling; enclosing ECS/world schedule is separately LIVE-03 |
| IR-01 | Current IR seeker keys, defaults and complete parent properties | RECOVERED | `current-ir-launch-admission.md`; 169 full parents/338 variants, current66 IDs resolved |
| IR-02 | FOV, angular sensitivity, finite-target/subpart admission | RECOVERED | Current optical candidate/band/frame specifications and native functions |
| IR-03 | Gimbal limits, slew/rate limits and measurement filter | RECOVERED | `current-optical-modes.md`; shared filter/designation/reseed evidence |
| IR-04 | Acquisition, lock, warmup and work/search timers | RECOVERED | `current-ir-manager.md`, `current-ir-launch-admission.md`; native prelaunch commands/update |
| IR-05 | Caged/uncaged state, enable/disable and launcher commands | RECOVERED | Same; 14402add0,14402b030,14402b450 |
| IR-06 | Launch permission, lock-before/after-launch and activation/reset | RECOVERED | `current-ir-recovery-audit.md`; native phase/envelope/factory/reset and selected weapon release gates |
| IR-07 | Every IRCCM form reached by the supported missile set | RECOVERED | Same; complete66-missile feature census, loaded rejection/gate masks and exclusions |
| IR-08 | Lock loss, coast/prolongation, reset and reacquisition | RECOVERED | Current optical filter/mode/parent specifications |
| IR-09 | Aircraft/decoy competition, grouping, weights, source order and ties | RECOVERED | Same; source/grid/band order, distinct band/subpart tie rules, weighted centroid and deferred Sun |
| RAD-01 | Current radar seeker keys, defaults and complete parent properties | RECOVERED | `current-radar-connected.md`; 179 full parents/358 variants; all live57 family1 |
| RAD-02 | SARH transmitter/receiver geometry and actual illumination provider | RECOVERED | `recovery-launcher-radar.md`: sensor step 1/48 s (1430fbf30), event machine (1436a3280), 62 actions (1436b1170), scan clock and raster, detection through the seeker cone query 1405fb4f0 and kernel 144145740 (analytical ground, packet+0x170 = 0), brightness test, measurement error, track records and filter 1436beb60, loss rule, track-while-scan matching and eviction, stabilised frame 1436a7110, illumination actions. Arithmetic checked against the original routines under emulation (19 checks, 3,000 cases each, `launcher_radar_check.py`). Outside: analytical ground 144144420/144144700 (RAD-08 family), display side, identity-matching arm and designation conversion read but not run |
| RAD-03 | ARH activation and pitbull transitions | RECOVERED | `current-radar-connected.md`; 145524c20 phase gates, no invented pitbull range |
| RAD-04 | Inertial midcourse, noise and prediction | RECOVERED | Current IR/radar inertial specifications; 14550ab90,14550b4f0,143580e30 |
| RAD-05 | Datalink channels, freshness, selection, reconnect and handoff | RECOVERED | `recovery-launcher-handover.md`: 80-byte row layout (reader 14410dcf0), local builder 140d878d0, radar descriptor 1436aa790/1436aa450/1436a9d10, publication gate, selection 14550fba0, lag clamp 147b24688 (designationLagCompensationMax 0.2), navigation keys 14550a8e0. Radar track record production is RAD-02 |
| RAD-06 | Beam/FOV/gimbal limits, scan, sidelobes and bistatic geometry | RECOVERED | Current radar frame/property/search specifications |
| RAD-07 | Doppler gates and notch behavior | RECOVERED | Current return/gate/tracking algorithms; exact gate intersection and native order |
| RAD-08 | Clutter, sampled ground return and suppression | RECOVERED | `current-radar-sampled-ground.md`; original sampled kernel and initialized reflectivity data |
| RAD-09 | Multipath and surface/water handling | RECOVERED | `current-radar-frame.md`, `current-flat-world-recovery.md`, `current-radar-smoke.md`; surface/water/multipath and exact applicable family masks |
| RAD-10 | Target/chaff association, competition, ordering and ray/cache ownership | RECOVERED | `current-radar-connected.md`; native collector1 initialization, first16 report retention, sorting and mandatory NULL-cache direct ray |
| RAD-11 | Lock loss, coast and reacquisition | RECOVERED | Current radar mode/tracking/full-parent evidence |
| RAD-12 | Source/name identities and label/metadata propagation | RECOVERED | `recovery-launcher-radar.md` section 9: names interned in 14805f008 (14074c990, load-order ids), emission name rule in 1436ab0c0 (signal, else transceiver, else radar; illumination and RC transmitter overrides); receiver side in `recovery-warnings.md` section 4 and `recovery-warning-display.md` section 6. A port compares names, not integers |
| CM-01 | Fully upgraded effective loadout, presets, modifications and available flare/chaff options | RECOVERED | `recovery-cm-loadout-selection.md`: preset assembly 140fed990, slot resolution and stable order sort, instantiation order, trigger-grouped gun array, six ammunition rows; preset and rows are scenario inputs |
| CM-02 | Counts, cartridge/group normalization, synchronized count and consumption | RECOVERED | `recovery-cm-loadout-selection.md` section 4: row search, set block, requested count, per-group allocation and leftover rule; the cartridge normalizer 1414a9450 is gated to ship classes and kinds 3/5, ratio 1 for aircraft |
| CM-03 | Combined/separate flare/chaff actions and the game's key mappings | RECOVERED | `current-controls-recovery.md`; native action IDs/held dispatch, exact current mouse-aim preset chain and inheritance source |
| CM-04 | Release programs, periodic/burst timers, state changes and held-input semantics | RECOVERED | `recovery-frame-order.md`: caller, frame order, commit and consuming edge gate; section 6: control records per tick index, shift routine 14385c660 (single call 140df90a9), record commit 143195410, one release per emit and the two-record minimum spacing |
| CM-05 | Paired dispenser selection, budgets, queues and native launch admission | RECOVERED | `recovery-frame-order.md` section 5 (parent gate, next-gun rule 14147f230, limits 14147f7b0) with `recovery-cm-loadout-selection.md` and `current-cm-loadout.md` |
| CM-06 | Ejection position/direction, attachment matrices and dispersion | RECOVERED | Current emitter/attachment/release specifications, exact tables and current model data |
| CM-07 | Countermeasure motors, drag, motion, interpolation and inherited velocity | RECOVERED | `current-cm-integration.md`, `current-cm-property-packets.md`, `current-flat-world-recovery.md`; native motor/drag/catchup/history/interpolation and no-water inputs; impact is CM-11 |
| CM-08 | Flare burn/emission and lifetime behavior | RECOVERED | Same and `current-rocket-signature.md`; all24 native-loaded emission/motor packets, exact burn envelope and ordinary time/range expiry; impact is CM-11 |
| CM-09 | Chaff bloom, radar signature and lifetime behavior | RECOVERED | Same; exact cloud-radius/bloom, initialized radar signature/cache and ordinary lifetime; impact is CM-11 |
| CM-10 | Fresh factory, property binding, launch record, event publication and owner effects | RECOVERED | `current-cm-recovery.md` and shared phase audit; factory, record/body setup, owner notification, synchronous release event and deferred registration prefix |
| CM-11 | Ground collision, impact, expiry, source retirement and spatial-grid lifecycle | RECOVERED | `current-cm-collision.md`; actual Rocket query/result chain, current nonterminal terrain contact, owner/projectile exclusions, exact depth/expiry/retirement and grid lifecycle |
| CM-12 | RNG arithmetic, tables and distributions | RECOVERED | Current weapon/seeker random specifications and original-instruction evidence |
| CM-13 | Seed initialization, ownership and complete reached draw order | RECOVERED | `recovery-rng-and-mass.md`: whole-program census of 147b202b8 (1,350 references, 457 functions, 4 address-taking); creation, flight, expiry and ground contact settled (flare ground contact advances four steps in 140300680, chaff none; both sites of 140beb830 excluded); per shot of the controlled unit the gun update tail 1413e8b40 advances two steps, executed once: the weapon update 1413e6310 returns after sending the release when the bullet has its rocket object and syncGunRocketLaunch is set, and the notification 141439410 runs the gun update with flag 1 |
| CM-14 | Ammunition/dispenser mass and drag effects on the flown aircraft | RECOVERED | `recovery-rng-and-mass.md` section 5: 1431a2930 once per tick before the weapon controller; collector every 44 ticks at phase unit id & 0x7ff, or every tick under the two flag conditions; getters in `current-cm-loadout.md` |
| LCH-01 | Shooting-aircraft release/envelope and gear/bay/flight constraints | RECOVERED | `current-ir-recovery-audit.md`; shared selected-weapon, gear/bay/count/flight gates; radar provider obligations remain LCH-02 |
| LCH-02 | What the scripted/AI launcher must maintain for SARH | RECOVERED | `recovery-launcher-handover.md` (rows, frame 1455218d0, beam 143666830, gimbal clamp 1436ad950) and `recovery-launcher-radar.md`: a track record (filtered state, id of the last accepted measurement, tag, weapon flag), illumination state from actions 0x2e/0x2f/0x30 driven by the launch notification 1436ade50 (event 18) and the file's illumination machine, designation inputs 1436aff60. Frame arithmetic is RAD-02. Ideal illuminator stand-in defined (Leo 2026-12-13) |
| WARN-01 | RWR detection, threat/lock/launch state and displayed warnings | PARTIAL | `recovery-warnings.md` section 4: receiver update 1440335f0 recovered (emitter order, search/track/launch levels by band masks, type-row recognition, sector and ray tests, record keeping, hold, tracked-target limit, priority, program index) with the loader key map and session switches; open: the display bridge 1418b7270/1418b8590 with the two sensor lists, the producers of three switch bytes, and the emitter-side signal method per emitter kind |
| WARN-02 | MAW detection, timing, warning state and aircraft availability | RECOVERED | `recovery-warnings.md`: loaded properties 144054a80, scan gate, candidate eligibility 1405fe590, closure/angle/signal/sector/ray tests, record association and the zero record timeout in 144055b40, publication 144056e50, frame timing |
| WARN-03 | MAW/RWR-linked automatic countermeasure commands | RECOVERED | `recovery-warnings.md` section 3 with `recovery-frame-order.md`: scheduler in the frame input update, detectors in the later sensor pass, commit and gate in the next tick; 140e546a0 is a state-apply method, not a second scheduler caller; scheduler and programs in `current-radar-warnings.md` and `current-cm-automatic-programs.md`; spacing of repeated releases inherits the open point of CM-04 |
| LIVE-01 | Countermeasure control sampling and native per-tick command order | RECOVERED | `recovery-frame-order.md` sections 1 to 6: frame 1402d2370, unit worker, tick loop, tick order 140e42db0, control-record ring (FM+0x48c8) stamped with trunc(t/step), shift 14385c660 after each record, commit of the record in force 143195410 |
| LIVE-02 | 3D decoy pose/lifetime/interpolation data and sound/render side effects that affect mechanics | PARTIAL | Visual pose algorithms recovered; applicable outer-wrapper/side-effect audit remains |
| LIVE-03 | Complete replay-relevant state, IDs, RNG, queues and asynchronous completion order | RECOVERED | `recovery-frame-order.md`: frame order, tick loop, control records and per-tick order (sections 1 to 6), projectile passes (section 7: projectilesInteract is a stage-0 update system placed before main_update_pausable_es, which sends ActUpdatePausable to the world update, so a trace queued in frame N is consumed at the start of frame N+1); creation drains in `current-ir-ecs-phase.md`; shared random stream in `recovery-rng-and-mass.md` |
| LIVE-04 | Native tick cadence, operation order and floating-point context | RECOVERED | `current-ir-fp-context.md`; startup/worker MXCSR, Rocket/collision worker linkage and inline fallback context; draft ports remain unvalidated |
| SCOPE-01 | Propeller signature contributions on the supported jet fleet | NOT APPLICABLE | All96 retained FM inputs have zero propeller count; no claim for other aircraft |
| SCOPE-02 | Terrain relief, buildings, trees, water and other scenery | NOT APPLICABLE | Explicit flat-ground/void scope; native absence paths documented, terrain remains applicable |
| SCOPE-03 | Mounted active ECM/IRCM resources on the current supported fleet | NOT APPLICABLE | Exact `counterMeasure` loader1430f7bf0; zero matching children in96 effective vehicle documents; lowercase automatic-CM blocks are distinct |
| SCOPE-04 | Non-live missile families/definitions in the wider installed inventory | NOT APPLICABLE | Scope is the existing123 live-catalogue missiles; broader inventory remains retained, not claimed supported |

## Milestone separation

Recovery classifications do not promote the new C++ code to validated status.
Implementation includes substantial unvalidated drafts and proposed patches.
Numerical validation, whole-engagement acceptance and the browser 20.8ms budget
remain future work. UI development, deployment, main/server changes and live
worktree edits are not authorized by this milestone. No numerical test batch or
performance job is to be started merely to finish this recovery handoff.
