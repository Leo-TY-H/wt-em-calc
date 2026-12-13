# Countermeasure mechanics recovery audit

This is a mechanics-recovery document. New C++ modules and prepared comparison
suites are unvalidated drafts for a later milestone; no integrated simulator,
browser timing or whole-engagement acceptance is claimed. The current EXE and
installed-data identities are pinned in `tools/common.py` and the evidence JSON.

**Stopped at the user's request.** This document consolidates findings already
obtained. Remaining source work stays PARTIAL; it has not been relabelled as
BLOCKED or completed. No further implementation, exports, tests or research are
part of this handoff.

## Current classification

| Mechanism | Recovery status | Direct evidence and remaining question |
| --- | --- | --- |
| Authored aircraft/launcher/projectile inventory | RECOVERED | `cm-catalogue.json.gz`:96 aircraft,666 alternative mount entries,13 launcher assets,24 projectile options. Alternatives are not simultaneous equipment. |
| Effective selected preset/mount assembly | PARTIAL | Per-weapon loader14145ed70 and normalizer1414a9450 are available. Its sole direct caller1414aa8b0..1414c1a02, call1414b1462, owns the enclosing selected mount/preset assembly. Recover that caller's selection/ordering contract. |
| Modification resolution and normalization | RECOVERED | 1410abe00 vehicle-effects child wins whole, including empty; absent falls back toglobal.1414a9450 filters mounts, resolves cartridge and computes per-name GCD/ratio. `current-cm-loadout.md`. |
| Selected ammo rows/group merge | PARTIAL | Main14145ed70 row matching, default/named bullet sets and count allocation have been recovered in parts. Complete parser/default-row/remainder-group order is still being reconciled. |
| Inventory availability, cartridge count and per-update consumption leaves | RECOVERED | Existing inventory, request, timing/completion and classification specifications; current original instructions and retained component evidence. Actual outer publication order remains separately partial below. |
| Manual/periodic/automatic command phase | PARTIAL | Root and sibling input-phase audit owns this row. MAW140d6c080 writes the same4268/426c input latches; do not infer it bypasses the manual consumer. |
| Paired CM dispenser selection | RECOVERED | Actual category14 branch is inlined in141489de0; paired selection and mask/control query order in `current-cm-loadout.md`. Generic141485310 is a separate numerical counterpart, not proof of upstream gating. |
| Emitter frames and dynamic attachment arithmetic | RECOVERED | `current-countermeasure-release.md`, `current-cm-integration.md`. Current loaded RocketProps vtable146d9f428+20 returns false1400ec570, excluding emitter animation interpolation for these CM. This does not remove current owner/mount matrices. |
| Numeric Rocket properties, geometry, motors, signatures and RCS cache | RECOVERED | `current-cm-property-packets.md`; all24 profiles, both original scalar dispatches, exact current globals. `cm-rocket-properties*` and `ir-cm-inputs*`. |
| Motion/catchup/visual interpolation arithmetic | RECOVERED | 1414133b0,1414251a0,143456880,1414242e0,141424600,143459340; exact native child/order references in `current-cm-integration.md`. Ground interaction is a separate partial row below. |
| Fresh class/factory/binding and record/body setup | RECOVERED | 141437680→146d9ebc8;14143bf00→141439a30;14141d8e0/14141de80;1414174a0;141437c10;141416040;141424cf0. Dispatcher and owner-publication ordering are partially recovered below. |
| Flare emission/burn and ordinary expiry | RECOVERED | 1414158e0→143883000→1438824a0, exact motor/envelope packets; ordinary time/range gate141413cc2..d79. Expiry sets758; it does not imply immediate deletion in the same scene iteration. Impact termination remains partial. |
| Chaff bloom and signature | RECOVERED | Exact cloud-radius/signature/cache kernels and current packets; no invented damping from `speedViscosity` (the found consumer is a hangar camera). |
| Publication and synchronized count chronology | RECOVERED | Local ordering and activation chain are now documented in sibling `current-ir-ecs-phase.md`: synchronous launch event/count notification precedes deferred wrapper registration; appearance emits EventShellStarted and1405f03d0 binds the grid. Complete enclosing replay/mass-refresh cadence remains in the shared phase audit. |
| Ground collision and impact | PARTIAL | `current-cm-collision.md` now documents the ordinary current-CM terrain path, own-unit/projectile gates and retirement. Full impact/end-effect shared-state consequences are still under review; do not replace them with empty callbacks. |
| Spatial grid allocation/update/compaction and source retirement | RECOVERED | Current producer1405f28f0/1405f2e20 and unlink/bind/compaction/reset helpers; `current-cm-integration.md`. Native indexed chain order is retained. |
| RNG arithmetic/distributions/local seed producers | RECOVERED | Existing random, weapon update, dispersion and launch specs. Per-weapon local seed and shared147b202b8 are distinct. |
| Complete reached RNG draw schedule | PARTIAL | `cm-recovery-rng.json` indexes shared-state references; presentation/event/queued-effect applicability audit is still in progress. Exact exclusions and open edges below. |
| Dispenser/ammunition mass and drag consumers | RECOVERED | 1413ef750/1413ef900; loaded mass-bank values equal nested geometry mass for all24. Native FM1431a06f0→1431f3c70 and its phase are audited by the root/sibling. |

No item is BLOCKED merely because its code is unfinished or untested. The
current partial rows have available executable/data evidence.

## Creation, publication and count order

The current ordinary handler is vtable146d9ebc8. `141437680` checks, in order,
`bombGun`, `torpedoGun`, `boosterGun`, `airDropGun`, `fuelTankGun`,
`undercarriageGun`; the current CM use its final Rocket fallback. Its methods:

1. `+20=14143bec0`: call common record builder1414361b0, then set record+49=1.
2. `+18=141436160`: current attachment getter boundary.
3. `+30=14143bf00`: actual Rocket factory141439a30.
4. `+28=14143bee0`: event builder1414374d0, then set event byte3=3.
5. `+10=141439410`: release notification. The separate14143b8e0 drop wrapper
   is not the current CM handler.

Dispatcher1414377e0 initializes the0xf8 record's defined bytes, invokes+20,
initializes the resource wrapper and calls owner+408 unless gun+478 is nonzero.
Owner return byte1 skips publication. Otherwise it builds the20-byte event,
sets event byte5 from context48 only when context68 or event flag4 requires it,
then conditionally sends header0x1001c7ce29ccb through1431017f0 after the native
entity generation/slot checks. It calls1405ee490 unless owner return byte2,
then releases wrapper and record auxiliary allocations in reverse order.

Current aircraft+408 is141000670. It rejects owner flags90 bit10, missing
controller or no matching gun. Matching is ordered over controller308/318,
using record token+10 low word against gun18 and high word against gun10.
For record subtype1, field548==2 or vtable146da8458 admits gun+98=141448a10.
That chooses the special handler for recorde0==1, replacement538 ford8==1,
otherwise normal530; normal missing handler returns1. Handler+30 runs the
factory, and an unconsumed successful wrapper then enters141437c10 exactly once.

Initial synchronized count is params9c passed to1413deb50 at14146a16d..174.
Notification141439410 extracts group=packet[2]>>4. If live packet bit1 is clear,
it resolves/stores gun31c, calls owner+300, and, unless original packet bit20 is
set, invokes gun+108=1413deea0. That decrements positive signed gun2c0 by one,
then applies its native cartridge-boundary reload-clock/pool sequence. Group
remaining stock is updated by the separate firing completion, not decremented
again here. Later owner141017bb0, model availability14144ee60 and entity events
retain their own call sites.

The sibling audit subsequently proved synchronous1431017f0 delivery through
`on_shell_launched_es`1405f07f0→141000790→RocketGun+A0(141448b30)→initializer+10.
For the actual146d9ebc8 handler this is141439410 directly. The count decrement
therefore precedes1405ee490. Registration appends a pending-create row; wrapper
callback1406590c0→1406590e0 moves the Rocket into `rocket_component`, and
appearance1405eb6a0→1405eddb0 assigns body48/active before EventShellStarted.
See `current-ir-ecs-phase.md`; the broader per-frame activation/drain and mass
refresh audit must retain its own final status.

## Actual Rocket collision chain

The chain, established by direct current calls/vtables, is:

1. moveRockets140308040 advances a valid body and builds its query flags.
2. 14031c2e0..14031d25b normalizes the swept segment, copies the Rocket-specific
   fields and queues a0x90-byte request in pool147b7a118. For current CM,
   props945=0,a4c=0,9ac=0; these exclude special subpaths, not all terrain tests.
3. The pool's vtable146cb4b40 is installed at14031859e; virtual+8=140324a70
   schedules chunks with vtable146cbee80 (installed140305e05).
4. Chunk worker140305eb0 calls the already-exported batch query140318860 at
   140305efd. That function performs terrain/world rays and actor/projectile
   queries, including140fb6c10,140f2d480 and1432a31c0. Result+74 is a hit-distance
   field. The worker marks the ready byte from hit distances and result flags.
5. 1402fa1c0 is named `processAllRocketInteractions` by literal147740d98 and
   dispatches14030c950..14030d3a5. This consumes the queued index/ready byte and
   calls shared impact resolver140c0ab50 at14030cc13 before its state/retirement
   branches.

1403100c0 is the serial **Bomb** update alternative, selected by the same flag
that chooses the later moveBombs task; it is not a Rocket collision consumer.
The swept40-byte publication buffer147b99890 is distinct from the0x90 query
pool. Neither must be conflated with the seeker spatial grid147b9a290.

## RNG evidence and proven exclusions

`outputs/seeker-cm/cm-recovery-rng.json` retains a bounded current-PE index.
It has1,355 instruction starts validated within unwind-described functions and
103 explicit non-unwind candidates, including alternate-prefix candidates that
still require reachability/instruction-boundary confirmation. The scan includes
overlapping accesses and near-address LEAs; it is not a proof that every pointer
alias is safe. It also retains direct/indirect edges for21 relevant functions.

Known shared-stream consumers in the ordinary creation chain include the launch
record draw, base-constructor reset draw and successful-property-bind reset
draw. The record's saved seed is copied back into body45c before native setup.
Quaternion/velocity helpers use that local seed; their zero-seed fallback can
advance shared state and must not be ruled out by probability. Per-weapon
update seeds are recomputed from native time bucket/unit/weapon-array index;
one weapon's local mutation does not seed the next weapon.

Direct current exclusions:

- The supported aircraft constructor140db6500 passes EDX=0 at140db65b3 to
  base140fcfc50. Base saves it at140fcfc76/140fd1491 and writes kind8c at
  140fd24ec. Therefore the kind5 `rbuFire` voice path in141416f00 and the
  kind5 voice gate at141017df8 are NOT APPLICABLE to these aircraft.
- `rocketShakeCameraMassMin` (1477ce305) loads at140e92926/store140e9292b,
  default10. Current CM masses are at most1. This excludes the additional
  shared draw under the setup mass gate and the flying-sound allocation tail
  in141416f00 for the current definitions.
- 141ba9310 reaches141bed370→144075da0 only for nonnegative effectparams+1c.
  Current effectparams are RocketProps+8b8; offsets8d4/8d8 are−1 in every
  accepted packet. The shared draw in144075da0 is therefore excluded from
  this current-CM trail branch.

Still PARTIAL: current smoke effects instead use14154a7d0→141717980. The complete
direct-call work queue exhausted after248 targets without a shared writer;
indirect services and non-unwind leaves were reported separately. The current
FX data now resolve the effect classes rather than leaving them anonymous:

- `recovery-assets/config/fx.json.gz`: `misc_chaff` maps to
  `misc_chaff_cmps_fx`; `flare_fire` maps to `fires_flare_tail_cmps_fx`.
- In current `content/base/res/fx.grp`, these are resource class88b7a117,
  serialized `DafxCompound`: offset3715520/528 bytes and2344992/1040 bytes.
  Current `patch/content/base/res/fx.grp` contains neither resource.
- The GRP dependency rows resolve the flare compound's references to
  emmisive_smoke, smoke, emmisive, burn, sparks, smoke_base and light_cont_3m_a;
  the chaff compound references debris and sparks. Preserve the empty65535
  dependency slots and their native order rather than compacting them.
- Native factories identify LightFx, DafxSparks, DafxModFx and DafxCompound;
  object tables are146d9e428,146d9e4e8,146d9e5c8 and146d9e6a8. Compound name
  leaf1440b02e0 returns literal14787c296; factory1440b01e0 installs its table
  at1440b024c/253. Sparks and ModFx factories install theirs at1440a6cce and
  1440ad09c.
- A direct-call work queue rooted at all51 distinct methods in those four
  tables exhausted after335 targets with no shared writer. Standard allocator,
  resource-stream, graphics and child-effect indirect edges still need their
  applicable target/alias contracts recorded. This is a stronger bounded
  audit, but is not itself permission to declare all presentation seed-neutral.

A subsequent callback-address audit also followed LEA-to-code targets and
exhausted after680 targets, including32 materialized callback edges, with no
shared writer reached. The retained bundle `cm-recovery-fx.json/.bin` contains
11 resource variants, exact dependency rows and the earlier combined501-target
direct closure; it occupies208,449 bytes (16,576 binary,191,873 JSON). The
680-target extension was a read-only console audit, not a separately retained
full graph. Generic indirect services still need their applicability contracts
reconciled before claiming complete draw-schedule recovery.

The complete123-live-missile census found no nonempty `rocket.visual.tracer` or
`rocket.visual.trail`, the actual1445faaf0 keys for the specialized trail branch.
Thus that exclusion also applies to the incoming supported missiles. Their
larger masses can still reach the separate setup draw under owner90 bit100 and
mass>10; the condition must be retained rather than applying the CM mass exclusion.

The terminal effect path has unresolved, concrete shared-state sites in
140beb830: a three-Weyl-step advance at140bed084 and a single draw at
140bedc1f..140bedc63. Their current-CM applicability is not yet closed. The
parents1402fbd90/140be5370 are retained;140beb830 and wrapper1402fde40 were
requested for further recovery but were not reviewed before the stop.

Shared ECS/publication callbacks likewise require their actual delivery order.
The file initializer1234567 is not an instruction to reset the stream for each
engagement.

## Exact continuation targets and retained boundaries

1. Review the available140fed990 selected-loadout dispatcher and its remaining
   composition children14047c0b0,140feee80,140fe9c50,140feb3a0,140fe9760. Then
   reconcile1414aa8b0 mount order and14145ed70 selected ammo/group merge.
2. Review140beb830 and1402fde40 terminal-effect RNG gates, plus the remaining
   typed indirect services in the retained FX graph. Do not infer no draws from
   empty explosion-effect names or the absence of smoke entities.
3. Reconcile shared source activation/drain/retirement and FM resource-refresh
   cadence with `current-ir-ecs-phase.md` and `current-ir-fm-integration.md`.
4. Use the warning/control workstream's final automatic-enable/mode and flag
   identities with `current-cm-automatic-programs.md`; no fixed threat enum is
   invented. The two-of-seven MLWS authored-flag correction is recorded there.

No child jobs remained running when work stopped. Numerical port suites,
browser smoke checks and timing jobs were not run by this workstream during
this recovery phase. Prepared C++ headers/oracles/drivers remain unvalidated.

The six newly retained recovery evidence files total **794,957 logical bytes**:
`cm-recovery-rng.json`321,410; `cm-recovery-fx.json`191,873;
`cm-recovery-fx.bin`16,576; `cm-rocket-properties.json`136,074;
`cm-rocket-properties.bin`64,512; `cm-rocket-properties-mask.bin`64,512.
This excludes shared input corpora and prior evidence owned by the parent or
sibling workstreams. No owned temporary staging files remain.
