# Current CM loadout, selection and physical payload

Authority: EXE 2.61.0.69 pinned by `tools/common.py`; current retained installed
data and their source hashes. No engagement captures or external physics are
used. The new suites listed below are prepared but **not yet run**; root owns
the coordinated execution. Native producer wiring that remains incomplete is
explicitly **UNVERIFIED**.

## Modification definitions and grouping

`1410abe00..1410ac538` clears its output, searches
`vehicle.modifications[name].effects`, and copies that entire child when found.
Only an absent effects child falls back to
`global.modifications[name].effects`. A present empty child suppresses fallback.
There is no merge or research/activation test in this helper. The two relevant
effect fields are `bulletMod` (`14787b2de`) and `additiveBulletMod`
(`14787b2e8`). `cm_resolve_modification_effects` reproduces this precedence for
the CM grouping inputs.

`1414a9450..1414aa7ce` produces one logical row for every child of the supplied
weapon collection, preserving order. `cm_loadout_groups.h` ports its grouping
algorithm:

1. Initialize rows to no name, zero count/divisor and ratio one.
2. Walk vehicle modification definitions in source child order. Resolve their
   effects using the helper above. Read `bulletMod`; only a missing/null string
   falls back to `additiveBulletMod`. A present empty string contributes nothing.
3. Consider children named exactly `Weapon` or `weapon`, excluding `dummy`
   (default false), `bulletSetAvailiable >= 0` (default -1), absent/empty `blk`,
   and `bullets <= 0` (default zero).
4. Load the weapon definition through `140ec7ab0` with its actual policy byte.
   A null native result acts like the empty block, whose `isBulletBelt` default
   is true. Belt weapons do not enter this grouping operation.
5. Choose the first collected modification name that names a child in the
   weapon definition. Resolve `bulletsCartridge`: root default one, then mount
   override, then clamp to at least one. Store signed integer
   `(bullets + cartridge - 1) / cartridge` with native 32-bit addition order.
6. For each distinct chosen name, compute Euclid's GCD over its cartridge
   counts and write that divisor and `count / divisor` to every matching row.

These ratios are inputs to the later weapon loader; they are **not** the chosen
live flare/chaff mix. Main loader `14145ed70..14146a52a` consumes selected
24-byte settings rows, modification names, quantities, cartridge sizes and the
normalizer's ratio (`param_21 + 10`). Its complete selected-group construction
and selected slot/preset producer remain **UNVERIFIED**.

The catalogue contains 666 authored CM mount alternatives. Only 253 match the
current `commonWeapons` references. 95 aircraft have matched common CM mounts;
Mirage 4000 requires an optional preset/pod path. Fully researched upgrades do
not imply that every optional BOL pod is installed. Explicit slot/preset and
ammunition selection must remain scenario state.

## Paired dispenser selector

The actual channel-14 CM path is embedded in `141489de0..141492249`; it does not
call `141485310` with a CM mask. All direct calls to that generic helper pass
mask zero. The generic helper contains the matching paired-selection algorithm
and is used by the prepared component oracle, not substituted as the input
producer.

`cm_controller_select.h` preserves the CM control query order: trigger virtual
`+28(14)`, `+30(14)`, then channel `+80`, conditional `+78`, `+88` for channel
zero and one, followed by trigger `+38(14)`. Actual selection queries `+78(0)`
and `+78(1)` again. The root is reconstructing their concrete input staging.
The common aircraft release-limit gate before this branch remains a required
producer; the selector does not invent permission to fire.

| Loaded selector field | Key and current consumer |
| --- | --- |
| Params `+4c8` | `external`, default false; getter call `141464315`, store `14146431a`; virtual `+158 = 1413ef8f0` |
| Params `+4c9` | `separate`, default `!external`; call `14146433b`, store `141464340`; virtual `+168 = 1413f0e40` |
| Params `+4ca` | `realisticGunnery`, default false; call `14146438e`, store `141464393`; virtual `+180 = 1413f0e50` |
| Params `+4cc` | `sizeSalvo`, default two for trigger 14; call `141464369`, store `14146436e`; virtual `+220 = 1413f0ea0` |
| Params `+4e4` | `gearLimit`; call `141464aaa`, store `141464ab7`; virtual `+1c0 = 1413dfaf0` |
| Params `+4ec` | `bayDoorLimit`; call `141464ae0`, store `141464aed`; virtual `+1c8 = 1413dfb10` |

All 666 authored mounts explicitly set external true. Separate is true for 316
and false for 350. None author sizeSalvo, realisticGunnery, gearLimit or
bayDoorLimit. The two latter defaults are the finite pair
`[-2147440000, 2147440000]`; RocketGun `+1a8/+1b8` return the positive sentinel,
and `+1b0` returns that pair. RocketGun `+230` is false, excluding the later
special height-limit branch. This does not replace the original finite FM
checks with unconditional permission.

Selection walks the loaded gun array in pairs. Each pass computes availability
using group weights and the native belt/synchronized-count rules, subtracting
applicable signed-byte pending requests. It selects the fuller side first,
left on ties, alternates the matched portion, then selects the surplus side
before proceeding to the next pair. Automatic mode retries only if the first
attempt selected nothing. Flare and chaff passes observe preceding request
mutations. Native tables at `1472e6a18` and `1472e6a20` are `[0,1]` and `[0,1]`.

Selected multigroup nonbelt weapons use `1413e13d0` with eligible group indices;
others use virtual `+120 = 1413e18f0`. CM request delay is zero; delta, now,
request list and force=false retain their native arguments. Selection does not
create a projectile immediately. The subsequent weapon update owns timing,
creation and completion. The network-force path calls virtual `+e0`, which is
count setter `1413deb50`, not merely an enable flag.

## Mass, drag and integration boundary

`cm_loadout_mass.h` ports RocketGun virtual zero
`1413ef750..1413ef8e2` and virtual `+8` `1413ef900..1413ef925`.

The mass getter uses **group zero, ammunition entry zero**, resolves override ID
before base ID through `147ba34f0/147ba3558`, and reads resource `+4` mass. It
multiplies that mass by signed synchronized count `gun+2c0` when `gun+5b9 == 1`,
otherwise by configured capacity `params+9c`. External launchers additionally
contribute `params+4a8`. Its CM offset transforms through gun matrix `+98` only;
the firing emitter matrix chain is not substituted. A dropped byte exactly one
or absent first ammunition yields zero mass/offset. Do not replace this with
a weighted real-world mass of the remaining flare/chaff mix.

Main loader `141464286..1414642a0` sets `gun+5b9 = 1` for trigger 14. The actual
post-shot producer of synchronized count must still be connected: stores
`1413e91b4/1413e9232` occur conditionally in `1413e7ba0`, and cannot be replaced
with an assumed subtraction of the group decrement.

Launcher `mass` loads at `1413f7308`, stores `params+4a8` at `1413f730d`.
Launcher `dragCx` loads at `1413f73b2`, stores `+4b8` at `1413f73b7`.
All 13 definitions author dragCx `5e-5` and recoilMultiplier zero; none of the
666 mounts override recoilMultiplier. Twelve launcher masses are zero; the
remaining chaff-only definition has mass `.15`. The original resource extraction
now confirms that all 24 mass-bank values equal the nested Rocket geometry mass;
the authored outer `bullet.mass` is not that bank value. Drag remains while external is one
and dropped byte is zero; zero ammunition does not itself remove drag.

Current FM resource producer `1431a06f0..1431a0cb3` resets FM `+54c0` count and
`+8248` drag. Its owner-interface virtual `+c0` supplies primary resource
pointers. It first calls virtual `+30(flag)` on all primary resources
(RocketGun's method is the `1400ecd60` return leaf), then calls each resource's
mass/position and drag getters in array order. A second optional owner `+b8`
list is gated by global `147b238f0` and FM `+82f8`.

Each 36-byte row stores mass at zero and CM position at `+14/+18/+1c`; other
bytes `0..1f` start zero, word `+20` is `ff00`, byte `+22` is zero, and final
byte `+23` is untouched padding. Drag accumulates separately into FM `+8248`.
The function calls current mass aggregation `1431f3c70` at `1431a0b98`.
The read-only transferred FM already implements the corresponding resource
aggregation over FM `+54b0` pointer/`+54c0` count. Root owns the current phase and
adapter patch; no baseline solver, stamped source or guard has been changed.

The frozen FM explicitly rejects weapon work in its D2 guard, including CM
category 14. Integration must port the recovered branch at its proper phase
and preserve guards for unported work. Simply forwarding keyboard bits or
loosening that guard would not establish exact flight.

## CM exclusion from the timed smoke-sphere grid

This is a separate mechanism from chaff's projectile signature/cloud radius.
Current CM expiration/end-effect runs through `1402fde40` to `1402fbd90`, which
calls `140beb830` at `1402fd5e3`. The latter resolves the auxiliary weapon
resource from `147ba3620/147ba3688` and retains it at stack `+78`
(`140beb918`). Its smoke-entity creation paths are guarded as follows:

- Direct calls `140bebda7` and `140bedaae` to `1405f34a0` require resource byte
  `+ac == 1`, checked at `140bebd1f` and `140beda31`. That byte is initialized
  to zero at `141405fca` before loader `140bae480`. The loader sets it at
  `140baec06` only when an `explosionSmoke` child exists (name `147865e70`,
  lookup beginning `140baeac0`). No such child occurs anywhere in the full 13
  current CM launcher definitions.
- Alternate calls to `1405f45e0` require byte `+8c == 1`, checked at
  `140bebdc1` and `140bedab8`. This is `smokeShell`, key `1477e5dc4`, default
  false at `140bae916`, getter `140bae92a`, store `140bae92f`. All 24 current
  CM Rocket options explicitly set it false.

`1413fdbf0` resolves the `rocket` child through name `14771f42f` for the relevant
projectile context. `1405f34a0` would create ECS template `smoke` via
`14308a4b0` at `1405f44f6` (name loaded at `1405f44e2`). Both native creation
routes above are excluded by the actual CM data, so these CM do not populate
the timed smoke-sphere veto grid in the specified initially empty flat/void
world. This does not certify other ordnance, smoke generators, aerobatic smoke
actions or pre-existing world entities. Visible CM particle smoke is not used
as an argument for or against grid membership.

## Prepared verification

- `cm_controller_select_validate.py`: 256 cases, 802,816 raw bytes; original
  paired-selector counterpart, actual queue and parameter leaves, supplied
  damage/admission/count-setter/pose/allocator services. Full bounded event
  sequence and queue state are compared. Upstream aircraft gating and actual
  selected loadouts are outside this suite.
- `cm_loadout_mass_validate.py`: 256 cases, 30,720 raw bytes; complete original
  mass/offset and drag getters, including first-entry storage and ID variants.
  Count production and FM phase order are outside this suite.
- `cm_loadout_groups_validate.py`: 192 cases, 178,176 raw bytes; full original
  grouping helper and modification resolver with supplied decoded DataBlock,
  string, resource and allocator services. Tests include absent versus empty
  effects, precedence, filters, cartridge ceiling and group GCD ratios.
- `cm_loadout_count_validate.py`: 512 cases, 26,624 raw bytes; unmodified
  `141466ba0..141466cfe` count-allocation slice. Preserves first-pattern-only
  writes, signed IDIV, unsigned replica branch, cartridge rounding and the
  conditional unlimited sentinel. Explicit parent fields; it does not certify
  the preceding selected-row parser.

`cm_loadout_count.h` also exposes the requested-count arithmetic after row
selection: a missing row gives -1; a disabled group gives zero; an empty
selection without the alternate flag uses available stock; otherwise native
uint32 multiplication uses the row's uint16 quantity, cartridge and grouping
ratio. It never treats fully researched aircraft as having every optional pod.

The synchronized-count producer has now been located: initialization at
`14146a16d..174` calls `1413deb50(params+9c)`, and event notification
`141439410` invokes launcher `+108` = `1413deea0` at `141439612` to decrement a
positive signed `+2c0` by one. `cm_release_notify.h` ports its numeric count,
reload-clock and pool ordering behind explicit services. Complete publication
caller/reload binding and portable comparison remain pending; see
`current-cm-property-packets.md` for the exact event guards.

Still **UNVERIFIED**: selected slot/preset collection, complete main-loader
settings/group merge, end-to-end queued request consumption, synchronized mass
count update, FM resource-provider/caller timing, and the integrated live path.
The new original-instruction suites have not yet run. These gaps must not be relabelled as verified because individual
consumers or authored inputs are available.
