# Current warning and automatic-countermeasure recovery

Authority: current2.61.0.69 executable, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`,
installed2.61.0.71 resources. This document is recovery evidence, not a
claim that a warning/UI/runtime implementation has been validated.

Checkpoint: **stopped at the user's explicit collect-and-stop instruction**.
Unfinished source analysis remains PARTIAL. No missing engagement captures,
unimplemented code or unrun tests are being classified as BLOCKED.

## Resource and class dispatch

Retained evidence is at repository
`outputs/seeker-cm/radar-sensor-resources.json` and
`outputs/seeker-cm/radar-sensors/*.json.gz`, with per-resource raw/compressed
hashes and vehicle references. The96 supported aircraft reference107 resources:
64 `radar`,30 `rwr`,7 `mlws`,4 `lws`,2 `lds`.

Sensor loader1430f89b0 searches exact `sensor` children, resolves `blk` and
resource `type`, dispatches the registered property factory and instance
factory, and preserves vehicle sensor order. The MLWS property factory is
144055a60, property vtable146daabf0, loader144054a80, instance factory144055800,
and instance interface vtable146d95998. Type virtual+8 is1402d8db0 and returns2.
MLWS virtual+70 is144055b40; virtual+88 at144056e40 jumps to that same update.
Virtual+c0 at144056e50 publishes a selected warning record. Virtual+b8 at
144057000 checks presence of a requested target and family mask.

Passive RWR/MLWS/LWS signature virtual+108 is143705200, and maximum+100 is
1404994c0. Their zero emission does not disable their receivers or warnings.

## MLWS automatic-program loading — RECOVERED

Offsets below are relative to the sensor's property interface, the pointer
read from instance+38. The property allocation's base is8 bytes earlier.
The new key in each row uses the legacy getter result as its default.

| Property | Keys in native lookup order | Native default | Interface offset | Instructions |
| --- | --- | --- | --- | --- |
| Automatic enable | `automaticFlares`, `automaticCountermeasures` | false |4d0|1440556a2..1440556d3|
| Program selection | No key in this loader |0|4d4|1440556d9|
| Number per series | `numFlares`, `numCountermeasures` |4|4d8|1440556e3..144055717|
| Series interval | `flaresSeriesInterval`, `countermeasuresSeriesInterval` |2.0|4dc|14405571d..144055753|
| Intra-series interval | `flaresInterval`, `countermeasuresInterval` |0.1 (bits3dcccccd)|4e0|14405575b..144055791|

The seven installed MLWS resources resolve as follows. These are authored
values plus the original getter defaults, not fitted release programs.

| Resource stem | Auto | Count | Series interval | Intra-series interval | Signal hold |
| --- | --- | --- | --- | --- | --- |
|cn_j_16_mlws|true|4|1.0|0.1|3.0|
|cn_s740|true|4|1.0|0.1|3.0|
|cn_se_2_mlws|true|4|1.0|0.1|2.0|
|il_paws_2|false (absent keys)|4(default)|2.0(default)|0.1(default)|3.0|
|swd_paws_2_jas_39e|true|2|1.0|0.3|3.0|
|uk_praetorian_maw|true|4|1.0|0.1|3.0|
|us_an_aar_57_maw_300|true|4|1.0|0.1|3.0|

These enable values concern the per-sensor legacy program only. Separate
aircraft-level `countermeasure` programs can react to warning records even
when this flag isfalse. A complete census corrected an earlier informal
overgeneralization: `il_paws_2` and `swd_paws_2_jas_39e` explicitly author
`threatFlag = "MLWS MISSILE"`; the otherfive MLWS resources omit it.
The loader zeroes property-object4d4 and ORs authored flag bits into it;
the instance sees this as property-interface4cc. This is distinct from
interface4d4, the automatic channel selection default, which is object4dc.

Across the107 retained sensor resources and22 aircraft-level countermeasure
blocks, the reached threat-flag vocabulary has six names: `MLWS MISSILE`,
`RWR TRACK`, `RWR ARH LAUNCH`, `RWR SACLOS LAUNCH`, `RWR SARH LAUNCH`, and
`RWR SARH/IR LAUNCH`. Registry148076db0 uses1400ed4b0 interning; missing
names append through1400ed100, followed by hash/index insertion and map-count
increment at1400ed65b. These are not fixed integer enums. Actual registry
state/order must be retained; any alternative consistent bit relocation
needs its own proof that no reached numeric-ID consumer changes behavior.

Additional detection thresholds have direct current loader stores:
`closureRateMin` default100 at14405547a..496 →interface4c0;
`targetClosureRateMin` default bitscefffeab at14405549e..4ba →4c4;
`angularRateMax` default2 degrees, multiplied by the current radians constant
at1440554de →4c8. Their precise detector consumers remain part of the warning
update audit below.

## Actual automatic-command consumer — core RECOVERED

Function140d6c080..140d7035b contains the automatic scheduler. Its relevant
span is140d6edc7..140d6f0ed; it does not directly launch a projectile.

1. Require controller bytece1 exactly1 at140d6edc7. Obtain the selected game
   clock and convert its double time to float at140d6ee29..30. `dt` is the
   function's incoming XMM1, saved as XMM6 at140d6c0f7.
2. Visit the aircraft's unit1190 pointer array, count1198, in stored order.
   Skip null entries. Read each type using virtual+8.
3. For MLWS type2, require properties4d0 exactly1, then require
   `now - sensor488 < properties440` (signalHoldTime). These gates are
   140d6eef8..140d6ef18. An ineligible sensor does not advance this scheduler.
4. Select count/intra/series from properties4d8/4e0/4dc. The controller owns
   one shared countdown atcf0, series timer atcf4 and signed remaining count
   atcf8. These are not private per-sensor timers.
5. Subtract `dt` fromcf0. Subtract `dt` fromcf4 only when the oldcf8 is not
   positive. Determine `release = (new cf0 <= 0) && (old cf8 > 0)`.
   The original UCOMISS/SETBE also takes the unordered countdown arm;
   retained finite gameplay inputs do not exercise a NaN countdown.
6. If release, add the intra interval tocf0 and decrementcf8 once. There is
   no catch-up while-loop, even when the timer remains negative.
7. If the updated series timer is strictly below zero, setcf8 to the loaded
   count, cf0 to0 andcf4 to the series interval. Do not recompute the release
   decision: refilling an empty program does not emit immediately.
8. If release is still true, choose controllercdc when nonzero; otherwise
   choose MLWS properties4d4. Dispatch the command writes below.

This order is visible at140d6ef30..140d6f0ed. Multiple eligible sensors can
advance the same controller timers more than once in one enclosing update.
Later release decisions can replace earlier channel lowbits. Coalescing this
to one timer update per tick would change the game logic.

RWR type1 uses the same timer/command algorithm at140d6efb0..140d6f0a5.
It requires nonnegative sensor48c and selects a16-byte program from
properties480 +16*sensor48c: mode+0,count+4,series+8,intra+c. The producer of
that selected RWR program index and its threat classification remains in audit.

All30 current RWR resource documents have no `countermeasures` or
`modeCountermeasures` declarations, including their groups. Loader14402fc70
clears programcount488 and group-program-mapcount498;1440324ea initializes
default program indices4a0/4a4/4a8 to−1. Consequently the **per-RWR-owned
program branch** is not applicable to these resources. This does not exclude
RWR-linked automatic release through the separate aircraft-level programs.

That later stage is140d6f0f2..140d6fe12, still inside the controllerce1 gate.
It gathers native0x44-byte warning records, fuses them into0x18-byte
direction/time/angular-extent/type-flag records, then selects an ordered
aircraft program from unit4950's table. Its recovery belongs to the CM
workstream; it is not a physical dispenser-direction selector. It shares
cf0/cf4/cf8 with the generic scheduler and occurs after it.

### Command writes and channel selection

For modes0..2,140d6ee70..140d6eea0 clears and replaces bit0 of two command
words in the unit3228 object:

| Mode | Word4268 bit0 | Word426c bit0 |
| --- | --- | --- |
|0|1|1|
|1|1|0|
|2|0|1|

The exact tables are1472d73b8 `(1,1,0)` and1472d73c4 `(1,0,1)`.
All release modes then write bytea0e3=1 and ORbyte423c with1 at
140d6eeb3/140d6eeba. A mode above2 reaches those latch writes without
changing the two channel lowbits. The legacy name `automaticFlares` therefore
does not prove flare-only release: the current default program selection is0.
Downstream mapping to the existing dispenser/control interface is being
reconciled with `current-countermeasure-dispenser.md` and
`current-countermeasure-release.md`.

## Warning chronology still under recovery — PARTIAL

MLWS update cadence is an actual game setting: gameplay `mlws.scanPeriod`
is0.1, consumed by140e9b5b4 and stored at148077550 by140e9b5b9. When the
period is positive,144055b40 compares floored old/new period indices after
an owner-ID-derived phase shift. The phase uses unsigned32 owner ID times
9e3779b9 and float constant14734c75c (2^-32); this does not advance an RNG.
No scan occurs unless the new period index is greater. The native detector
must not be replaced by an unconditional once-per-physics-tick scan.

MLWS update144055b40 retains0x44-byte (68-byte) detection records. After pruning, it
resets latest-detection time atinstance488 to bitscefffeab at144056c0c and
reduces the retained records' timestamp fields to their maximum at
144056c67..144056d2e. Thus the automatic scheduler's hold gate uses the
detector's published latest timestamp, not simply a missile-presence Boolean.
Disabling the sensor through144055b10 clears recordcount40 and resets488
when the disabled byte transitions fromzero to nonzero.

Known detector details include signed-square relative/absolute closure tests,
the literal angular cross-product inequality, source-signature strength
thresholds, receiver-sector gates, a visibility ray, and stored-order contact
association. They have been inspected in144055b40 but the complete source,
query-order and display audit was not finalized before stopping.

The native detector records are68 bytes. MLWS association keeps the last
matching record by identity or match-sector direction, appends when none
matches, and shifts away the first entry when the16-entry capacity is full.
Receiver bits accumulate into record+4. Timestamp+8 is creation time,+c is
last update time; direction/elevation/range/flags are published separately.
These notes do not substitute for the remaining complete audit.

Remaining required recovery is specific and available in the current EXE:

- Complete144055b40 candidate eligibility, receiver sectors, closure/angular
  thresholds, signal strength, occlusion, association and record-pruning order.
- Finalize144056e50 warning-record publication and its display/sound consumers.
  The shared native HUD bridge is1418b7270, called for RWR at1418578f2 and
  MLWS at141857c62;1418b8590 invokes `updateRwrTargetShow`. All are exported.
  HUD enumeration uses unit11a0/count11a8, whereas the automatic scheduler
  reads unit1190/count1198; the view distinction was not fully audited.
- Recover RWR1440335f0 classification/hold/priority/selected-program production,
  including sensor48c and properties480's16-byte automatic-program rows.
- Reconcile controller inputs with root's recovered controls specification.
  Root recovered `ID_TOGGLE_MLWS_FLARES_SLAVING` (action2e), its
  141602100→140d710e0 producer, initialce1=1, and off/reset behavior. The
  final combined input/program ordering remains a shared audit item.
- Establish enclosing order between warning detection publication,
  140d6c080's automatic scheduler, command staging and141489de0 dispenser use.
  Current direct callers of140d6c080 are140e546a0 (calls140e55ea2/55f2d),
  1402d5cf0 and1402d5e00. IR recovery places ordinary ActUpdateInput before
  the later sensor-event pass; do not claim freshly detected same-frame
  release. A correction is essential:1402afde0 performs camera/math work
  and does **not** invoke Airvirtual130. The separate Air140e546a0 calls
  require unitflags90&100 and a nonnull controller; its broader lifecycle
  caller/gates remain unfinished. See `current-ir-ecs-phase.md`.

## Retained GUI evidence

Root retained the five core sources and24 applicable panel/dependency sources
in `outputs/seeker-cm/recovery-source.json`. The five are `planerwr.nut`,
`rwrsetting.nut`, `tws.nut`, `twsstate.nut`, and
`planestate/planetoolsstate.nut` under `reactivegui/`. The24-panel closure
comes from18 distinct authored rwrIndicator values on the96 aircraft and
recursive imports; it totals203,047 raw bytes. The directory contains36
panels overall; an earlier informal estimate of31 was corrected before the
applicable extraction was accepted.

The retained source specifies group-name order, localized direction/presence
mapping, hidden directions, default presence groups, age-based opacity and
panel-specific rendering. `twsstate.nut` defines native callback payloads:
index,x,y,first-age,last-age,enemy,track,launch,sector,group,relative-range,
priority,elevation. RWR GUI sorting uses priority, launch, track, then reversed
relative range in the source comparator. The shared native bridge produces
one GUI row per eligible indicating receiver, potentially multiple rows per
detector contact; it preserves separate first/last ages and selected status.
Complete bridge/panel audit remains PARTIAL at this stop. No UI development
or rendering validation was performed.

No row is blocked by unavailable captures. These remaining questions are
recoverable analysis, not implementation or numerical-validation tasks.
