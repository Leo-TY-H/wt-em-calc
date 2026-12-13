# Radar workstream — collect-and-stop handoff

The user explicitly requested collection of findings and a stop. Research,
exports, implementation, numerical validation, UI work and integration are
stopped. Existing code is preserved as unvalidated later-milestone work.
This audit does not edit or override the shared MECHANICS-RECOVERY checklist.

## Recovery classifications

RECOVERED means direct current binary/data evidence is available and the named
mechanism is documented. It does not mean the C++ port passed tests. PARTIAL
means actual source analysis remains unfinished. No item below is BLOCKED by
unavailable evidence, and no engagement capture is needed to continue.

| Shared row | Recommendation | Evidence and remaining boundary |
| --- | --- | --- |
|RAD-01|RECOVERED|179 original seeker and full0x710 parent loads, both CPU dispatches; live57 all family1. `current-radar-connected.md` and property manifests.|
|RAD-02|PARTIAL|SARH record selection/frame construction is recovered. Complete active-aircraft emission and device-correction audit remains unfinished; all requested source exports are available.|
|RAD-03|RECOVERED|145524c20 activation/pitbull phase conditions; native timeout, signed angular and distance gates, without an invented pitbull range.|
|RAD-04|RECOVERED|Shared14550ab90/14550b4f0 inertial projection/update and fixed noise initialization; refer to IR specifications.|
|RAD-05|PARTIAL, with a scope distinction|Record semantics, selection, freshness, reconnect, source-channel mutation and pending→committed publication are recovered. Choosing actual scripted-launcher records is a host input obligation, not an unknown physical law. The broader initial producer audit was not finalized; root may classify the scripted contract separately from RAD-02/LCH-02.|
|RAD-06|RECOVERED|Current receiver/transmitter/frame/property and search algorithms. All179 current radar definitions use the recovered zero-angular-scan sector branch.|
|RAD-07|RECOVERED|Native Doppler/angle/range gates, notch intersection and filter ordering;14413cd70/14413d810/144157ee0.|
|RAD-08|RECOVERED|Full sampled ground kernel144140320, point child1434ef7f0, current native startup/legacy/common globals and five reflectivity curves.|
|RAD-09|RECOVERED for current flat/void scope|Finite-return multipath and surface contracts; no water. `current-radar-smoke.md` proves applicable-family exclusion without assuming an empty smoke grid or reset.|
|RAD-10|RECOVERED for current default collector|Native association, scalar competition/order/ties, first16 report slots, search/sort and explicit NULL ray-cache ownership. Collector147b2466e defaults1.|
|RAD-11|RECOVERED|Current mode/filter/coast/parent loss/reacquire state transitions.|
|RAD-12|PARTIAL|Dynamic source-name interning and RWR table indexing identified; complete consumer/default/label audit not finalized. Current placeholder source IDs must not pass through unrelocated.|
|LCH-02|PARTIAL|Native SARH provider conditions/record API are recovered in parts. Complete device-emission/frame and applicable launcher-input lifecycle audit remains.|
|WARN-01|PARTIAL|Current30 RWR resources, loader/update/world-query/bridge and applicable GUI source are available. Final recognition, priority, publication and display audit is unfinished.|
|WARN-02|PARTIAL|Current7 MLWS resources, scan cadence, detector and publication algorithms substantially recovered. Complete query/bridge/view-order audit remains unfinished.|
|WARN-03|PARTIAL|Generic MAW scheduler and latches recovered. Root owns the slaving-toggle producer, CM sibling the later aircraft program stage, IR sibling execution phases. The separate Airvirtual130 lifecycle path remains a specific open question.|

SIG-08 and the applicable SIG-10 sensor contributions are supported by the
flat-world, smoke and sensor proofs below. They do not promote unrelated
aircraft weapon/fire composition or lifecycle rows. LIVE replay/cadence rows
remain subject to the root/IR/CM combined phase audit.

## Completed evidence

- Current executable2.61.0.69 SHA256
  `fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`;
  installed resource build2.61.0.71.
- `radar-properties.bin/json`:179 profiles,358 original-loader variants,
  369,456 packet bytes. All57 live radar missiles are family1:32 semi-active,
  25 non-semi-active. Wider inventory has128 family1 and51 family2 definitions;
  the51 non-live family2 missiles are not a support claim.
- `radar-flight-properties.bin/json`:179 full parents,358 variants,
  505,804 deduplicated bytes. Every inline0x408 seeker prefix equals the
  independently loaded original prefix. Out-of-line tables and pointer/name
  relocations are explicit. The only current parent source-name symbol is
  `weapon`; its temporary token is not a verified game integer ID.
- `radar-common-globals.bin/json`:1,424 bytes, both dispatches and allfive
  six-row ground curves. Native leaf initializer144147740 precedes legacy
  slice140e9899b and override loader144138b20. Its pointer is147a57d80;
  useTraceCache defaults true. Missile callers nevertheless pass NULL cache.
- `radar-sensor-resources.json`, `radar-sensors/*.json.gz`:107 exact resources,
  513,123 compressed bytes, per-source hashes and vehicle references.
- `current-radar-smoke.md`:110 live missiles author explosionSmoke, all with
  mask9 after the native blocksVisual/Optic/Thermal loader. Applicable family4,
  family1 and radio-intercept family2 masks are disjoint. This remains true
  with multiple smoke entities and no reset assumption.
- Radar/IRST sensor emission contributes native zero to ordinary family4
  signature queries because the requested class is−1 and current original
  loaders emit classes0..7. Passive receivers use the original zero leaf.
  Current LDS bands15/16 do not intersect IR query bits0..9 plus aim bit10.
  Real sensor counts and activation state are preserved.
- Current96 vehicle sensor rows omit turretIndex/designationTurretIndex;
  their default−1 values cannot match successful nonnegative14144b850 IDs.
  The runtime turret-pose branch is excluded; scan/frame correction is not.
- Root's recovery-source manifest contains the five core GUI files and exact
  24 applicable panel/dependency files (203,047 raw bytes), selected from18
  authored indicators. This is source evidence, not UI development.

All output paths in this section are under repository `outputs/seeker-cm/`.
Specifications are `current-radar-connected.md`,
`current-radar-sampled-ground.md`, `current-radar-smoke.md`, and
`current-radar-warnings.md`, supplemented by root/IR/CM recovery documents.

## Exact continuation targets

1. Finish the available active-source chain:1436ab0c0,1436977b0,
   1436ad950,1436a3e90,1436a7110,143668c80,14067b8d0,
   1436aab40,1436a5e90,1436a79e0; the small scalar children
   1436a3080 and1436ad120 are directly inspectable. Separate required emission
   mechanics from autonomous target-selection or UI policy outside scope.
2. Reconcile scripted record obligations with `current-ir-ecs-phase.md`:
   unit1420/count1428 publishes committed control33a4/count33a0 when
   unit16b0&4 is set (140dff501..55c), otherwise clears the span. Pending
   equivalents are4284/4280. No record value may be fabricated. Shared
   selectors and14067e2f0 source-channel mutation are already recovered.
3. Finish source-name/recognition audit: global14805f008 with14074c990,
   append helper1400ed100, radar parent name14552115b, and RWR14402fc70's
   40-byte table450/count458. MetadataRecord+38 is an index into that table,
   not a free-form opaque value. Preserve−1/−2 distinctions and rebuild every
   dependent table if IDs are relocated.
4. Finalize warning receiver/source ordering:1440335f0,144054a80,
   144055b40,144056e50; RWR query1405f8a00 with1405f8f30 and1405fed30,
   MAW query1405f90e0 with shared1405fe590 eligibility. RWR enumeration is
   stored unit-array order followed by its ECS query, not the missile grid.
5. Finalize native→GUI publication1418b7270 and1418b8590 against retained
   twsState/tws/rwrSetting and the24 panels. The bounded caller locations
   141856ef9/141856f8e/1418578f2/141857c62 avoid exporting unrelated HUD code.
   Resolve unit11a0/count11a8's HUD view versus1190/count1198 before claiming
   full publication equivalence.
6. Reconcile applicable input paths. Ordinary input_update_scene_es1402d5e00
   calls camera/math1402afde0, shortcuts1402392d0, then the global human
   controller140d6c080. It does not establish an Airvirtual130 call. Separate
   Air140e546a0 calls140e55ea2/55f2d require flags90&100 and a nonnull
   controller and use a constant dt source146ca04e4; the broader lifecycle
   caller/gates were not finalized at the stop. Do not infer a single
   automatic-program update per48Hz physics tick.

These are PARTIAL source-analysis boundaries with available evidence, not
BLOCKED items. The next milestone must not begin automatically.

## Retention, drafts and stopped execution

The last bounded retention measurement for this agent's original-input
artifacts was119 files and2,258,936 logical bytes, including107 compressed
sensor resources, main/pilot property packets/reports and common globals.
GetCompressedFileSize reported the same total; a separate NTFS cluster
allocation measurement was not retained. Shared Ghidra exports and root-owned
GUI recovery sources are additional shared evidence and are not charged again
as agent-owned copies. The root150MB workstream plan governs all retention.

Owned source families are the new radar_observation*, radar_tracking*,
radar_manager*, radar_world*, radar_support*, radar_properties* and
flat_world_* files under fm-port/seeker-cm and tools, plus the radar recovery
specifications. Existing radar_frame files and root-owned flat_world.h are not
claimed as this agent's work. No files in LIVE/PERF, scripts, baseline runtime,
.native_em, verified.json, main or the server were edited by this workstream.

Preserved drafts include complete parent/prelaunch/factory/launch adapters,
concrete aircraft/CM registry composition, strict-FP sampled-ground/heightfield
lowering, fixed-grid flat-world cover encoding, and bounded test sources.
They are **unvalidated**, and no new numerical port, browser, smoke or timing
suite was run. The suite manifest is a future plan only.

Original-loader recovery failures and corrections remain documented: pilot
name filtering, a missing indexed scalar table, repeated AIM-54 Point4 keys,
missing legacy stack live-in, and initially omitted static global initialization.
No outcome was fitted and no tolerance was relaxed. The informal all-seven
MLWS threatFlag and31-panel estimates were corrected by complete censuses.

No owned command sessions were running at the stop. Exact-file sensor staging
payloads were removed by their bounded writer; empty staging directories may
remain. No recursive cleanup, commit, push or deployment was performed.
