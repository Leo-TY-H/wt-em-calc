# Current emitter geometry and launch records

Authority: EXE 2.61.0.69, installed resources 2.61.0.71. All addresses below
refer to that executable's image base `140000000`. Initial model geometry and
record construction are implemented; the complete live release chain is open.

## Resource and function map

| Mechanism | Current address | Source/input |
| --- | --- | --- |
| GeomNodeTree class identity | `14408c6a0`, `14408c6b0` | Class `56f81b6d`, name `GeomNodeTree` |
| Resource factory | `14408ccf0` | Calls tree loader then world-matrix update |
| Skeleton loader | `143400a50..1434012fd` | Current GRP stream; 160-byte records |
| Initial tree update | `1434006e0..143400a4f` | Local/world matrices, parent indices, valid-through index, generation |
| Weapon mount loader | `1414aa8b0..1414c1a02` | `emitter` at `1414ad7d4`, `emitterOffset` at `1414afbc3`, `parentNode` at `1414b0471` |
| Missing-name branch | `1414aff73..1414affaf` | Native identity basis and zero origin before offset |
| Mount normalization | `1414b0216..1414b0465` | Loaded emitter basis, exact cross-product/norm association |
| Launch attachment getter | `141436160..1414361ae` | Available count/index, identity matrix `1472a91f4`, forced slot path |
| Attachment composition | `141448ff0..14144a012`, `14144a020..14144ab98` | Gun matrices and current weapon-slot record; not yet ported |
| Builder selector | `141437680..1414377d6` | `bombGun`, `torpedoGun`, `boosterGun`, `airDropGun`, `fuelTankGun`, `undercarriageGun` |
| Record defaults | `1414377f6..14143791c` | Defined stores into 248-byte record; padding preserved |
| Common record builder | `1414361b0..1414374d0` | Resolved attachment, owner/context, ammunition registry, global seed |
| Rocket wrapper | `14143bec0..14143bed7` | Common record plus rocket type byte |
| Gun angular-rate provider | `1413efa20..1413efa2f` | Returns exact zero vector |
| Capacity getter | `1413f0e20..1413f0e36` | Loaded params `+9c` |

## Installed emitter inputs and transform order

`tools/cm_skeletons.py` reads only the required resource streams from eleven
installed GRP packs. It retains 375 node records/ancestors for 80 models used
by 96 aircraft, not copies of complete model packs. Raw stream and resource
hashes/offsets identify the input. Sixty-nine streams match historical retained
hashes and eleven differ; all computations use the installed streams.

Disk records contain local Mat44 at `+0`, cached world at `+64`, signed parent
offset at `+144`, and name offset at `+152`. The native loader constructs arrays
of local/world matrices and 16-bit parents. `emitter_geometry.h` implements the
current update's root copy, valid-through handling, generation wrap, parent
walk and exact four-lane affine operation order. Native full-tree results were
compared before validating the compact retained ancestor chains.

The mount loader tries the exact `<emitter>_real` name before case-folded base
lookup. The current required model set has no matching `_real` nodes. It finds
295 emitter names. One optional Mirage 2000 5Ei mount references `emtr_flare3`,
which the installed model lacks. The native missing-name branch supplies the
identity frame; this is implemented generally, with no aircraft-specific rule.
It is not a substitute for an unavailable input file.

`emitter_frame.h` uses the loaded X/Y axes to compute, in order:

1. Normalize `cross(original X, original Y)` for Z.
2. Normalize `cross(Z, original X)` for Y.
3. Normalize `cross(Y, Z)` for X.
4. Apply the native origin/offset path.

Each normalization retains its own instruction association. All 666 authored
CM mount entries lack `parentNode`, `emitterOffset`, turret, useEmitter,
invertedAxisEmitter and skipAxisEmitterCheck keys. This closes the current
initial mount-frame domain; dynamic firing attachment composition is separate.

## Launch-record order and RNG

`launch_record.h` initializes only the dispatcher's defined fields and preserves
opaque allocator/padding bytes. The current record is `0xf8` bytes; property ID
is at `+f0`, not the old `+ec` location. The common builder then:

1. Obtains the attachment and selected angular-rate inputs. Composes the body
   and attachment basis, tests the determinant, and runs the native sixteen
   sign candidates to construct/normalize the quaternion.
2. Transforms emitter position and adds inherited velocity and rotational
   velocity in native order. Adds gun mount velocity `+44c..454` transformed
   through the gun basis and owner basis. The actual Gun extra angular-rate
   virtual method returns zero; the oracle executes it.
3. Advances global seed `147b202b8` by `9e3779b9`, mixes with xor/shift and
   64-bit multiply `21f0aaad`, and stores the result shifted right once at `+c`.
   This is distinct from the per-weapon update/dispersion stream. Initial seed
   ownership and complete creation order are still UNVERIFIED.
4. Stores flags/time, normalized owner up vector, token and scalar, resolved
   surface velocity, current counts, and selected registry property ID. The
   token uses high-nibble group/low-nibble entry. Patterns switch from inline
   to indirect storage at nine entries. The Rocket wrapper sets its type byte.

The current owner model pointer for these rates is `owner+d08`. Plane rates
come from `model+15e0` or `+8870` according to `+a0bf/+8308`, narrowed from
doubles. Surface velocity has its own owner/model predicate. The component
takes resolved values; their equivalence to the transferred FM layout is not
assumed from a uniform offset shift. Optional context `+58` serialization is
absent from the compared boundary and must be bound or proven absent upstream.

## Evidence and open connections

`geometry-validation.json`: 176 cases, including all 80 model trees and 35,751
native full-tree nodes. `emitter-frame-validation.json`: 360 cases, including
296 current loaded/fallback frames. `launch-record-validation.json`: 424 cases,
including all 296 frames. Native C++, Node WASM and Chromium comparisons pass
with zero mismatches. These are component checks, not full engagement claims.

Current Rocket builder vtable is `146d9ebc8`. The selector's ordinary fallback
uses it; special flags select other builders. Gate `141448850` reaches
dispatcher `1414377e0`. The Rocket builder's `+30` method `14143bf00` calls
factory `141439a30`, which allocates **`0x808`**, calls base `14141d8e0` with
kind 3, installs vtable **`146d9b1c0`**, and uses descriptor **`2c8f7a75`**.
Its property getter `1414158d0` reads **`+750`** and its signature wrapper is
**`1414158e0`**, which calls `143883000` around the common provider.

Correction to the preceding checkpoint: constructor `14143a360` (`0x860`,
kind 2, vtable `146d9abc0`, descriptor `3178acb1`, property `+748`) belongs to
the **Bomb** class: `14143a396` loads the literal `bomb` at `1478c2d83`.
It was first labelled as the countermeasure Rocket constructor, then as a
guided projectile, before the actual class literal and factory edge were traced.
The now-traced edge above supersedes that mapping. No live creation code had
been implemented from the incorrect mapping. Generic bullet constructor
`1413dfd80` is a third, distinct path.
The Rocket class itself can own optional guidance at `+6b8`; current CM options
take its no-guidance/non-operated data path, not a separate unguided class.

Still open: full selector/controller and preset/group merging, attachment
composition at firing time, gate/factory/registration, projectile movement and
expiry, complete seed scheduling, possible aircraft mass effects and seeker
source insertion order. The authored chaff `speedViscosity` key has no confirmed
projectile consumer: the direct string consumer found is a hangar-camera loader
at `1406f0359`. No guessed chaff damping is implemented from that key.

## Lifetime gate and scene ownership

`projectile_lifetime.h` implements `141413cc2..141413d79` in the current Rocket
frame callback `141413990..141415675`. It adds lifetime `+75c` to birth time
`+384`; the native UCOMISS/JAE branch expires strictly after that deadline
(and takes the expiration branch for an unordered deadline). For a positive
distance limit `+784`, it compares the squared origin-to-current-position
distance in native Z/Y/X addition order with the squared limit. Equality expires.
Expiration writes one to byte `+758`; a passing query preserves its old value.
The 152-case native/Node/Chromium suite passes, including equality, byte
preservation, infinities and unordered time inputs.

This is a gate, not object deletion. The actual caller `140308040..1403097e9`
calls the frame callback at `140308756`. A false return with a zero `+758`
goes to removal service `1405eeaf0` at `140308919`; a false return with nonzero
`+758` continues through finite-state checks and subsequent processing. Other
branches can also remove the entity. The port does not erase a decoy merely
because this gate expires. Full scene membership/disposal remains open.

The launch-record global `147b202b8` has initial file bytes `87 d6 12 00`
(decimal 1,234,567). The indexed binary scan finds 1,350 references, including
many systems outside launch records. That file initializer is not the runtime
seed at a particular launch. Never reset it per engagement or infer its draw
schedule from the record helper alone; retain the explicit shared seed state.

Ghidra exports for `1434006e0`, `141485310`, and `1414361b0` are retained with
current binary and function hashes. Decompiler output does not establish float
association; original instructions remain authoritative. The historical shared
Ghidra project was not opened or changed.
