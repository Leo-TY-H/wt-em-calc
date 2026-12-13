# Current IR source collection and source interfaces

Binary: `aces.exe` 2.61.0.69, SHA-256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
The adjacent installed datamine is a distinct versioned input. Addresses below
belong only to this executable; a changed executable requires rediscovery.

Implementation is in `fm-port/seeker-cm/ir_scene.h`, `ir_world_grid.h`,
`ir_world_sources.h`, and `ir_world_shell_pose.h`. **Validation pending** the
coordinated end batch. Binary-recovered does not mean independently verified.

## Consumer chain and order

`14414c470..144150e7e` is the full optical observer. For the ordinary IR,
unclustered, non-surface branch with global byte `147b2466e == 1`, it calls
`1405fb4f0..1405fc390`, then each source through
`144150e80..14415186e` (band/part selection),
`14414ba40..14414c26c` (finite candidate), and the source signature interface.
The port composes the existing numerical kernels. It does not duplicate the
finite response, filtering, or observer aggregation equations.

The main query uses the observer body position and optical-frame forward axis.
The query cosine is `min(cosine * 0.9900000095367432,
0.9998477101325989)`, constants `1472aaee8` and `1472bbd7c`.
Minimum is zero, maximum is property `+3c`, time is the body's time, family is
4, and context identity is query-context word zero. Selection flags are
`(property[4e] ? 0x7c : 0x60) + property[4d] * 2`. Option 4 is global
`147b2467c`, option 5 is 1, option 6 is `147b2466c`, option 12 is the query
argument, option 13 is zero, and minimum target squared radius is property
`+50`. Existing optical-property specs identify the packet's blk keys.

`1405fb4f0` performs these operations:

1. If TLS `+128` has an override source, query its extent (`vtable+60`) and
   timed position (`+40`), apply the native range/cone test, append at most that
   source, and return. This bypasses unit ownership/team filters.
2. Resolve the observer unit from the world registry, using the raw context ID.
3. Build the conical query AABB, expanded by the constant 50 at `1472ab0a4` /
   `1472bf5c0`; the lower expansion is -50 at `1472ba094` / `1472bf5d0`.
4. Visit the aircraft grid `147b7c220` if flags include 2, the ground grid
   `147b80250` if flags include `0x1c`, then projectile grid `147b9a290` for
   the family-dependent class mask. Within each grid, X advances first, then Z,
   wrapping at 31 for units or 15 for projectiles. Cell head is native `+8`;
   next-node links are signed relative indices at node `+18`. Node zero is the
   shared sentinel. No distance, identity, or brightness sort is introduced.
5. Apply cached-node range/cone tests, then class/eligibility predicates, then
   append the source. Deduplication compares only the output prefix that existed
   on function entry. Newly appended entries do not enlarge that dedup prefix.

Grid selection uses floor, CVTTPS2DQ indefinite conversion, logical right shift,
and masks. The original SIMD reduction is `y + (z + x)` for squared norm and
dot product. AABB blends inspect sign bits, including negative zero. The
implementation preserves those operations rather than substituting a generic
cone/sphere test. Cached node position/radius must be actual producer state;
they are not replaced with a fresh interpolated pose.

`14036f1d0..140370463` initializes unit grid shift 11 and span 63488.
Projectile constructor values (shift 5/span 480) are subsequently overwritten
at `14036f688/693` with shift 11/span 30720. Span is `(dimension-1)*2048`.
The shared `CmSpatialGrid` producer implementation owns insertion, removal,
compaction, cached-radius growth and publication. Its node layout is consumed
directly, without copying or reordering.

## Eligibility and lookup

`1405fe590..1405fe788` resolves the projectile's owner handle before lifetime
checks. It reads elapsed age `body+710`, calls virtual `+1b0` for common
properties, and checks `lifeTime` at property `+110`. The getter is called
again. A nonzero virtual `+1c0` requires elapsed age strictly greater than
`armTime` at property `+114`; otherwise virtual `+120` must be at least arming
distance `body+378`. Age, pose time and query age are distinct state.

The loader keys are:

| Key | Destination/default | Loader evidence |
| --- | --- | --- |
| `armDistance` | common `+10c`, 0 | `14141b2f8/307/30c` |
| `lifeTime` | common `+110`, 300 | `14141b31c/32b/330` |
| `armTime` | common `+114`, 5 | `14141b340/34f/354` |

These common keys are not Rocket's separate `timeLife` expiry key. Rocket's
`+1b0` is `1414158d0` (body property pointer `+750`), `+1c0` is `1400ec570`
(false), and `+120` is `1413d4410` (current-body distance `+298`). The common
initializer `14142f3c0` zeros `+710`; `141424600` and catch-up path `141424cf0`
advance it. The factory writes `+378` from a positive launcher override or the
common property value.

Owner predicates, association `1405fe8e0`, visibility `140d14e70`, and team
flags are then evaluated in original order when the owner is active and an
observer exists. Size is
`max(max(length180,caliber150)*0.5,cloud374)^2`. Constant 0.5 is `146c7b504`.
Finally selection bit `0x80` or a false second virtual `+1c0` is required.

Unit eligibility uses current activity/kind, flags `0x1000014`, status `+f90`,
auxiliary dead state, optional unit predicate, visibility and team policy.
The grid path calls both `140d19f70` visibility providers; cached eligibility
uses `140d14e70`. They are deliberately distinct service contracts.

`1405fe400..1405fe58b` resolves a cached interface by its ID before applying
eligibility. Non-unit IDs are searched in the selected projectile registries
in `0x20`, `0x40`, `0x80` flag order. `1405fe790..1405fe8df` is basic ID lookup:
`ffffffff` is absent, IDs at least `ffff0000` use the unit registry, other IDs
use `1405ee0c0` and the lifetime gates. It does not add team/category/size tests.

## Source interfaces and pose

Rocket constructor `14141d8e0` installs interface table `146d97528` at body
`+470`, with a body backpointer at `+498`. Signature forwarder
`14141d0d0..14141d146` calls body virtual `+160`; Rocket uses `1414158e0`.
It preserves mask, source scale and incoming direction; its projected/frame
arguments are unused. Ordinary IR's source scale remains zero. Signature age
uses the query end time, not an invented current-world time.

| Interface slot | Current function | Meaning |
| --- | --- | --- |
| `+18` | `14141d150..157` | body `+48` identity |
| `+38` | `14141d250..663` | interpolated pose |
| `+40` | `14141d670..71f` | interpolated position |
| `+50` | `1402a5300..312` | six zero bbox values |
| `+58` | `1400ec570` | zero parts |
| `+60` | `14141d720..771` | caliber/length extent |

Pose interpolates body histories `+1c8` and `+244`, not visual `+2c0`.
Interpolation fraction is unclamped. The near-antipodal branch preserves
native sign with `(b+a)*fraction-a`. The generic branch uses the actual
`146c714f4..146c71720` acos rational and the previously ported sine dispatch.
Bounds are zero independently of the extent result. Extents are
`[-length/2,-caliber/2,-caliber/2,+length/2,+caliber/2,+caliber/2]`.

Aircraft uses interface `146d974a8` at unit `+1660`, backpointer `+1688`.
Signature forwarder `140fce050..140fce0e2` passes all candidate arguments to
unit virtual `+1c0` (`140e5ce70` for the aircraft table). Pose is `140fce150`,
position `140fce1b0`, bbox `140fce230`, parts `140fce3e0`, extent `140fce400`.
The aircraft wrapper and FM binding are owned by the integration workstream.

## Recovered globals and scoped world inputs

`singleTargetDetectionSensitivityMult` is loaded into `147b2982c` at
`140e9bfd0/5`, default 0.01 (`3c23d70a`). The key address is used at
`140e9bfc1`. The root is `config/gameplay.blk`: reload path140c9afd1..140c9aff2
constructs that block and passes it as RDX to140e90f00. Entry140e90f5e saves
the root at stack+68. `seeker` and `opticalSeeker` are **siblings**, not nested
blocks:140e9be5a calls1434ee860 for seeker, then140e9be6c independently looks
up opticalSeeker from the saved root. Current gameplay omits opticalSeeker,
so the original default0.01 applies. The unrelated radarCommon value0.5 must
not be substituted. Both band and Sun thresholds consume this global.

The collision wrapper1413d97b0 and visibility veto1405f4770 are recovered;
their flat-ground/void interpretation and output-write contracts are in
`current-flat-world-recovery.md` and `current-ir-live-integration.md`.
Source-ray actor enumeration reaches manager+a0, whereas aircraft use manager+98.
The distinct surface-height query140fab500 also calls that ground-actor
enumerator; it does not introduce an aircraft roof in the otherwise empty scene.
Implementation of browser bindings and their unrun checks are separate from
this recovered mechanism. Missing supplied inputs still propagate a dependency
in the retained draft rather than inventing a no-lock result.

The release image initializes collector147b2466e to1, query option147b2466c
to1, and147b24671 to1. The audit found no direct RIP-relative writers or
absolute-pointer references to those three bytes. The ordinary collector path
is therefore the recovered initialized path for the current scenario. The
alternate1405fa4f0 vector/cache path is separately recovered by the radar
workstream; lack of an IR draft implementation is not a recovery blocker.
All66 live optical packets have targetsResolution0, surfaceAsTarget0 and
scanHalfSector0. Their constructor/reset/ordinary modes do not create a cached
surface target. Grouped/surface/wide-scan branches are not applicable to this
supported set; the wider169-definition inventory is not a support claim.

Cloud visibility gate14805f06c is initialized from gameplay's
opticalCloudsTransparencyTreshold (140e97bc9..140e97bd5), then optional
targetSignature/Optic/cloudsTransparencyTreshold (14365402e..14365403a).
Both are absent from current gameplay, leaving0. Thus the conditional
140d19f70/140d14e70 cloud visibility queries are not reached by this current
setting. Optional unit predicate+1b0 starts null: CommonUnit constructor
140fcfe28 zeroes+1a8..1b7. The defined initially empty scripted scene does not
install a mission target predicate. These exclusions retain their actual native
conditions, rather than replacing any reached callback with an invented value.

Prepared original-instruction suites (not yet run):
`ir_world_shell_validate.py`, `ir_world_grid_validate.py`, and
`ir_scene_validate.py`. The scene suite compares the complete observer/band/
candidate chain and query/signature callback order with supplied source/world
inputs. It does not certify terrain, scene producers or an engagement.
