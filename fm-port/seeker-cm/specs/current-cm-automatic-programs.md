# Automatic countermeasure programs selected from warnings

Current executable2.61.0.69 and installed resources2.61.0.71. This is recovery
documentation, not an implementation/validation claim. The consumer and loader
below are recovered. The user-control producer of automatic-enable `ce1` and
mode override `cdc` remains in the root/radar input audit.

## Current inputs and exact loader

22 of the96 effective aircraft documents contain a lowercase `countermeasure`
block. This is distinct from uppercase `counterMeasure`, the active ECM/IRCM
loader. Lowercase literal14783240a is consumed by140daafc0..140db0035, with
lookups at140dad53e/580/5a8. The loaded object is aircraft+4950.

| Key | Loaded state / behavior |
| --- | --- |
| `threatId` (`1478a386a`) / `name` (`147844efa`) | Ordered named combinations of warning flags |
| repeated `threatFlag` (`147810ef8`) | Interned through global name map148076db0; OR `1u << (index &31)` |
| `program` (`1477daead`) | Ordered32-byte rows at510, count518, capacity51c |
| repeated `threatIdCnf` (`14781271a`) / repeated `threatId` | Each clause ORs named threat-ID bits; the program requires every retained clause to intersect the observed mask |
| `flare` (`14783497d`) / `chaff` (`1478136ad`) | Row10/11; both defaultfalse |
| `seriesSize` (`147819686`) | Row14 signedint; default0 |
| `seriesInterval` (`1477ea7b5`) | Row18 float; default0 |
| `interval` (`1477ea6b6`) | Row1c float; default0 |
| `sensorsFusion` (`1477c8351`) | Object530; defaultfalse; getter140daf692/store140daf697 |
| `matchAngleByTimeDiff` (`1478131a5`) | Default four zeros at147334fb0; getter140daf6b8; times534/53c and cosines538/540 |
| `threatsTimeDiffMax` (`1476db961`) | Object544; default0; getter140daf73e/store140daf743 |

Angles in `matchAngleByTimeDiff` are multiplied by the native float degree
factor1472aaed8 (`0.01745329238474369`) before the original scalar cosine.
The consumer interpolates those **cosines**, not angles. It supports reversed
time endpoints by swapping endpoint roles exactly as the binary does.

Threat combinations are stored as distinct nonzero bitsets in declaration
order, with inline single-entry storage520/524 and indirect storage528 from
two entries. A duplicate bitset does not append another named identity.
Unknown program threat-ID names contribute zero; zero clauses are discarded.
A program with no retained clauses is not appended. Duplicate programs are
detected by exact clause-vector length and order; the first definition wins.
The runtime's empty-clause fallback exists but is not created by this loader
for current valid definitions. No sorted/canonicalized substitute is implied.

The interned warning-flag indices are shared with detector producers; they
must not be replaced with assumed enum values. Source flag/name registration
is owned by the warning-system recovery audit.

The complete current107-sensor plus22-aircraft census contains exactly six
flag names: `MLWS MISSILE`, `RWR TRACK`, `RWR ARH LAUNCH`,
`RWR SACLOS LAUNCH`, `RWR SARH LAUNCH`, `RWR SARH/IR LAUNCH`.
Thus a consistent one-to-one bit relocation preserves this closed domain's
OR/equality operations; the original intern order remains replay metadata.
MLWS property **object**4d4 is interface4cc, the warning flag word; it is
distinct from object4dc/interface4d4, the automatic channel mode. Only
`il_paws_2` and `swd_paws_2_jas_39e` of the seven current MLWS resources author
`MLWS MISSILE`; the other five retain the loader's zero flag word. An earlier
one-sample inference that all seven omitted it was incorrect and is superseded
by the complete census. No default flag has been invented.

## Per-tick chronology

The relevant parent is140d6c080, section140d6f0f2..140d6fe12, under controller
automatic-enable `ce1`. It runs **after** the generic MLWS automatic burst
stage. The two stages use the same controller state `cf0/cf4/cf8` and can both
advance it during a tick. Do not collapse them into a single scheduler call.

When aircraft4950+518 is nonzero, visit sensors in their actual1190 array order
(count1198). Admit these sensor collections only while their aggregate report
time remains within properties+440:

- RWR type1: `now - max(sensor494, sensor498) <= keepTime`.
- MLWS type2: `now - sensor488 <= keepTime`.
- LWS type3: `now - sensor490 <= keepTime`.

RWR/MLWS count is at sensor40 with first record44; LWS count48/first record4c.
Each warning record is **0x44 =68 bytes**. Walk it in supplied order and stop
at the first record for which `now - record.time > keepTime`. Copy these fields
into a24-byte aggregate record:

| Warning record | Aggregate |
| --- | --- |
| direction1c/20/24 | direction0/4/8 |
| timestamp0c | timestamp0c |
| angular extent38 | angular extent10 |
| type flags40 | type flags14 |

Without fusion, append each current record. With fusion and at least one
existing aggregate, search aggregates in insertion order. For each candidate:

1. Compute the absolute float timestamp difference and require it to be at
   most544.
2. Evaluate the native piecewise-linear cosine curve534..540 at that difference.
3. Compute the direction dot product in native operation order.
4. Let the angular threshold be the smaller of the curve value and
   `cos(max(existing.angular_extent, incoming.angular_extent))`.
5. Require the dot product to be strictly greater than both that threshold and
   the best dot selected so far (initialized−1). Equal-dot ties keep the first
   aggregate.

If none qualifies, append. Otherwise, replace direction and angular extent only
when the incoming angular extent is strictly smaller; store the later timestamp
and bitwise-OR the two type flags. No averaging is performed. Direction matching
therefore merges related warnings; it does not select a physical left/right
flare dispenser.

Build an observed threat-ID mask by comparing each aggregate's **entire** type
bitset for exact equality with each loaded combination at520/524/528. On the
first equality, set the corresponding bit and stop that aggregate's lookup.
Subset matches are not accepted.

Visit programs in authored order. A program matches when each of its retained
clause masks has a nonzero intersection with the observed threat mask. Select
only the first matching program. If both flare/chaff flags are false, it emits
nothing and does not advance the shared program step for that selected row.
Otherwise call140d70360 with `(interval,seriesInterval,seriesSize)`.
This stage does not store a selected-program identity or reset the timers when
the matching row changes. A selected no-release row freezes this stage's timer
updates; any earlier generic MLWS-stage updates in the tick have already happened.

The native step subtracts dt from cf0 and, only when the old remaining count is
nonpositive, from cf4. Determine one possible release using that old count,
advance cf0 by interval and decrement remaining once. Only afterward, if cf4<0,
reload remaining/interval/series state. A newly refilled series does not emit
immediately through the earlier decision.

On release, call140d703d0 with
`(((flare xor1)*2)+1) xor chaff`: both→0, flare-only→1, chaff-only→2. The native
tables1472d73b8/1472d73c4 set the low bits of FM4268/426c, then write a0e3=1 and
OR423c with1. A later emitting stage can overwrite channel low bits written by
an earlier stage in the same tick. The final command staging and weapon consumer
are shared with the manual controls, not a second direct-launch path.

## Remaining recovery boundary

The above loader, source order, fusion, exact-match classification, first-program
selection and timer/input algorithms are supported by the current full exports
`decompile/140daafc0.c.gz` and `decompile/140d6c080.c.gz`. The warning audit must
finish source flag/name identities and automatic-enable/mode producers; the
shared input audit must supply their downstream phase. No new numerical test,
benchmark or UI change was made for this recovery.
