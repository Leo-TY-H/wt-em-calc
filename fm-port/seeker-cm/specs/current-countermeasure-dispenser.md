# Current weapon state, random initialization and dispersion

Authority is EXE 2.61.0.69 and the installed datamine. These modules extend the
countermeasure path behind typed boundaries; they do not replace the missile
engine or apply changes to the live UI. Engagement captures are not required.

## Binary map and loaded keys

| Operation | Native instructions | Inputs |
| --- | --- | --- |
| Available-round getter | `1413de530..1413de677` | Damage getter `14144d6d0`; gun `+2c0`, `+62c`; params `+1a/+1b/+a8`; groups `+84` |
| Shot delay | `1413df120..1413df3d2` | Params `+90`, `+48c/+490/+494`, `+4fc`; gun `+4dc/+705`; selected ammunition `+2c`; caller flags, time and scale |
| Shot completion | `1413e80c8..1413e8118` | Gun `+500/+650/+528`; group `+88`; params `+a0` |
| Group count decrement | `1413e82ad..1413e857e` (branch-connected slice) | Group `+80/+84/+94/+98`, pattern count; params `+9c/+a0`; owner flags; global byte `147c043d8` |
| Aircraft per-weapon seed | `140e4803f..140e48188` | Owner identity word `+8`, FM `+4ea8`, current time, weapon array `owner+10c0 -> +308/+318`, threshold `owner+1030` |
| Dispersion parameter construction | `1413e1110..1413e13ce` | Crew/category, weapon load/curve, difficulty modifiers, ammunition angle overrides; static recovery only |
| Dispersion direction and RNG | `1437d95c0..1437d9a08` | Five gains/offsets, gun/ammunition angles, frame, seed, elevation bias, table `147b24800` |
| Scalar sine | `146c6fc60..146c70356` | Original SSE/AVX/FMA branches; port covers finite arguments with magnitude <= 8 |
| Request admission | `1413e18f0..1413e1f41` | Weapon flags/counts, requested count, delay, current time, charge, damage/owner services |
| Request queue | `1413e13d0..1413e18e3` | Gun `+630` count, `+634` storage, `+62c` selected group, `+528` pending count; admission callback |

The common gun loader `1413f6d40` reads `reloadTime` at `1413f6e53`,
`jammedReloadTime` at `1413f6e75`, and `changeBulletTypeReloadTime` at
`1413f6e9f`. Their stores are `+48c/+490/+494`. The latter two default to
`reloadTime`. `shotFreq` loads at `1413f6f41` to `+8c/+94`;
`alternativeShotFreq` loads at `1413f6f6d` to `+98`. `bulletsCluster` loads at
`1413f6f91` to `+a0`, `shotFreqRndK` at `1413f6fee` to `+90`, `bullets` at
`1413f7407` to `+9c`, and `allowUnitReloadMult` at `1413f744a` to `+4fc`.
Mount and ammunition overrides still require parent-loader composition.

## Available ammunition and completion order

`countermeasure_weapon.h` implements the available-round getter separately
from the existing flare/chaff count reducer. The native getter first asks the
damage predicate. A damaged weapon returns zero. An applicable belt/owner path
returns the signed 16-bit synchronized count. Otherwise it returns the selected
group count or wraps a 32-bit sum over every group, according to its argument.
The raw owner predicate remains explicit; no semantic class name is guessed.

After the firing parent reaches completion, it writes the supplied time to
gun `+500` and `+650`, increments the selected group's 16-bit sequence with
wraparound, then updates the signed-byte outstanding request count. A positive
request count subtracts the low byte of `bulletsCluster`; the signed-byte result
is clamped to zero if nonpositive. Nonpositive old requests remain untouched.

The group decrement slice has distinct negative-count handling. Certain owner
states preserve a negative count and return the native nonzero availability
marker. The explicit global byte can also preserve the count. Otherwise the
native 32-bit subtraction of the cluster count is clamped at zero and stored.
At an exact cartridge boundary the group `+98` flag is cleared. Cartridge size
must be positive, matching the native IDIV precondition. Later group switching,
reload notification and creation eligibility are outside this slice.

The firing parent selects ammunition from the old sequence before creation;
completion advances it. The subsequent delay routine therefore reads the
then-current sequence. It uses `sequence % max(pattern_count,1)` with the native
signed-count domain and the inline-versus-indirect storage boundary at nine.

## Shot-delay order and deterministic jitter

1. If `allowUnitReloadMult == 1` and an owner exists, call its reload getter
   (`vtable+4c8`) with the resolved crew channel. Otherwise the multiplier is one.
2. Read the selected ammunition interval; a strict-positive override wins over
   gun `+4dc`.
3. With an owner, derive a time bucket. The special owner-flag path uses the
   widened float32 value `0.02083333395421505` at `1472ba070`. Otherwise use the
   owner's optional interval getter (`vtable+140`) or fallback widened float32
   `0.0416666679084301` at `1472ba110`. These are not replaced by exact fractions.
4. Compute `bucket = trunc_i32(double(time)/period) + 1`, with native integer
   width/wrap. Hash `bucket*(unit_id & 0x7ff) + weapon_index*0x7ed + 0x9f6d1b76`.
   The hash is xor-with-right-shift-16, unsigned 64-bit multiplication by
   `0x21f0aaad`, then xor-fold of high/low halves. Construct float bits
   `0x3f800000 | (hash >> 9)`, double the float and subtract three, multiply by
   `shotFreqRndK`, then add one. This does not advance an external RNG state.
5. Select native reload/jammed/change-type or ordinary interval branches. Some
   branches apply the owner multiplier, and some do not; the port preserves
   their distinct multiplication order. The caller flags retain their raw ABI
   meaning until their complete producers are bound.
6. With an owner, call `1403b93b0(entity_id, weapon_index, group)` for the entity
   modifier. A nonmatching native class passes group zero. Finally multiply by
   the caller scale and then the entity modifier, in that order.

## Aircraft update seed ownership

`weapon_random.h` ports the aircraft update's initializer. For weapon-array
position `j`, all integer operations wrap at 32 bits:

```
b = (trunc_i32(double(time) / double(FM.step)) + 1)
base = ((unit_id & 0x7ff) + 1) * b + j * 0x3c6ef372
local_seed = hash(base + 0x9f6c7f32) >> 1
gate_sample = float_from_bits(0x3f800000 | (hash(base + 0x3da3f8eb) >> 9)) - 1
gate = gate_sample < owner.field1030
```

The array index differs from the weapon identifier used in shot-delay jitter.
The seed is a caller-local variable rewritten for each weapon and each update.
Native checks deliberately mutate it inside every weapon callback, confirming
the next weapon's initialization is independent of that mutation. The exact
game meaning/producer of field `+1030` remains UNVERIFIED; it is not silently
renamed to accuracy, misfire or hit probability. Frame/clock/identity and array
ordering must be carried explicitly by the live adapter and replay state.

The pointer passes through `1413e34d0` at `1413e6222`, `1413e6310` at
`1413e731b`, and `1413e7ba0` to the dispersion helper. It is not a guessed global
random stream or a once-per-tick draw added by the simulator.

## Dispersion order

`weapon_dispersion.h` implements the complete numeric helper:

1. From old seed `s`, store `next = s*0x41c64e6d + 0x62cb61fe`. Select table row
   `(next >> 23) & 255` and interpolation integer `(next >> 16) & 127`.
2. Independently hash `s + 0x9e3779b9` to construct a float in `[1,2)`. Multiply
   by native float32 `2*pi` and add native float32 `-2*pi`, in separate operations.
   The angular sine/cosine uses the original fast polynomial reduction.
3. Apply native gun/ammunition horizontal/vertical fallback rules. Scale the
   table sample `(slope*integer + intercept)` by the binary's degree multiplier.
   Apply the five supplied gains/offsets in native order.
4. Use the original scalar-sine arithmetic, clamp the frame's inclination input
   for native asin, and apply the original upper elevation-bias limit. Construct
   lateral/vertical components and the positive forward-root branch.
5. Transform by the supplied frame in the native association order, normalize
   with its threshold, and publish the direction and LCG seed.

`dispersion_table.h` holds the exact 512 float bit patterns read from
`147b24800..147b25000`, with the table and binary hashes. No analytic probability
distribution or fitted table replaces them. `release_math.h` rejects arguments
outside its documented scalar-sine domain, preserving outputs; a caller must
not interpret that as a zero direction or successful release.

## Targeted evidence and remaining boundaries

`weapon-validation.json`: 1,248 cases across available counts, shot delay,
sequence completion, group decrement and per-weapon seed initialization.
`dispersion-validation.json`: 1,312 cases, including all 256 table rows at both
interpolation extremes and both scalar CPU dispatches. Native C++, Node WASM
and Chromium match original numerical results with zero mismatches. Service
arguments and order are compared. The asin floating-status service is supplied;
native FP exception flags are not certified by numeric equality.

Initial emitter bone/frame construction and launch-record numerical inputs now
have separate current implementations and evidence; see
`current-countermeasure-release.md`. Still UNVERIFIED or unbound: full
preset/modifier/cartridge loading; the complete countermeasure trigger-to-weapon
path; crew/world modifier producers; dynamic attachment composition; parent
firing eligibility and later group switching; actual creation/registration,
subsequent projectile lifecycle, and the complete seeker scene connection.

The FM transfer was rechecked after the user's ready notice: 112 read-only
files, 20,922,368 bytes; all 77 `port/src.sha256` entries match. Evidence is
`fm-transfer-recheck.json`. The README lists the nine installed patches and
excludes the forthcoming aim-sensitivity patch; the baseline remains `099e5381`.

## Request admission and queue order

`weapon_request.h` preserves the control flow of `1413e18f0`. Offset-named
fields remain explicit where their complete producer/meaning is unresolved.
It checks the enabled/disabled flags first. Stop paths update flags/deadlines,
emit the native notification, and remove requests from the optional list.
The special owner metric branch retains both virtual calls when reached.
The group mask uses native BT index masking. An active request can accumulate
the low byte of a new count, with negative byte results changed to `0xff`.

New requests check the obstruction scalar, damage, group versus synchronized
counts, and native owner predicates. The damage getter can be called twice;
the implementation preserves this order rather than caching its first result.
The optional charge branch accumulates `shootingCharge * delta + old_charge`
with separate float operations before the original comparison/clamp. The
attachment and visual sub-block `1413e1cfa..1413e1e02` is a supplied service;
it is not certified by admission-control comparisons. `shootingCharge` is read
at `1413f7438`, stored at `+4f8` at `1413f743d`, with default bits `bf800000`.
Native charged requests that have not reached the threshold return without
publishing a pending shot.

Accepted requests store the low requested-count byte, update the deadline with
native MAXSS operand order, set `+52a`, clear `+705/+2c3`, and append to the
optional active list. Common completion clears `+2e0` only for nonzero pending
requests. Stop/early-return paths do not all run that completion step.

The queue has two distinct paths. A nonempty inline queue appends at most
`6 - old_count` entries and adds the appended count to the pending byte without
calling admission. An empty queue temporarily selects the first requested
group, calls admission, then copies the minimum of request length and the
sign-extended pending byte interpreted as unsigned. It restores the old group
only if no entries were copied. The port explicitly rejects requests outside
its six-entry inline domain before mutation. The native empty-queue allocation
branch exists for larger requests; six is not asserted as a gameplay limit.

The higher-level current CM selector is `141485310..141489846`; its category
14 branch uses phase words `[0,1]` at `1472e6a18`. The aircraft controller
`141489de0..141492249` obtains channel flags through control-interface method
`+78`. These parent algorithms remain unported. Their existence does not prove
any guessed simultaneous-dispenser or round-robin release rule.

`request-validation.json` records 1,750 admission cases and 294 inline-queue
cases, with zero mismatches in native C++, Node WASM and Chromium. It includes
byte overflow/sign boundaries, early returns, charge thresholds, unordered
float comparisons and service-call order. Admission's list/visual services
and queue's admission callback are explicit component boundaries. It also
records the root `shootingCharge` presence/value for all thirteen CM assets;
mount/override loading remains separate.
