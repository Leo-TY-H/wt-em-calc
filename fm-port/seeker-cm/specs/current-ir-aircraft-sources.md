# Current aircraft source geometry and pose publication

Binary 2.61.0.69, SHA-256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
Installed source inputs are independently hashed. The aircraft source interface
is `146d974a8` at unit `+1660`, backpointer `+1688`.

## Exact collision inputs

The signature/query bbox is not the website's displayed model bbox. Aircraft
loader `140dc7cf1..140dc7d56` copies collision-resource sphere and bbox into
unit `+20c/+218/+21c/+228`. The source wrapper's bbox `140fce230→140fce250`
and extent `140fce400` consume the cached `+228` box. Aircraft constructor
`140db65b3` passes kind zero to CommonUnit; `140fd1491/140fd24ec` carry that
kind to unit `+8c`. The kind-3/kind-5 bbox offsets do not apply to this fleet.

`140ceaac0` builds `%s_collision` using string `1477cac16`, loads class
`ACE50000` at `140ceab39`, and assigns the result to unit-visual `+60` at
`140ceab69`. The collision factory table is `146fbbb68`; create `1440997a0`
calls resource constructor `144ca47a0` at `144099864`. Constructor version-3
loading calls decoded-stream loader `144ca5100..144ca5dc8`.

That loader reads an exact 108-byte header. Header bytes 32–55 are copied
unchanged to resource `+50/+60` at `144ca5d47..144ca5d52`, then to unit bbox.
The 11 section element widths at `147336ec0` are
`[64,48,48,48,1,1,2,28,16,1,1]`; disk node rows are 48 bytes and are expanded
to the 64-byte runtime form by `144ca7590..144ca7769`. Per-node state is an
8-byte disk record; byte4 is masked with `0x0f`, byte5 with `0x1b` on load.
Node `+24` is the loop index passed at `144ca56d0`, not disk node `+8`.

`tools/ir_world_aircraft_inputs.py` reads current GRP directories and bounded
collision streams in place. It preserves exact header/node/state/matrix bytes,
names, source spans, pack/stream hashes and current consumer hashes. It skips
mesh serialization using current `1451cabb0`, `1451cad50`, `1451cb540` rules,
with bounded recursion, declared sizes, index and triangle-count checks. Mesh
vertices, rendered meshes and whole packs are not retained.

The root-authorized pilot and fleet extraction completed:

| Input coverage | Result |
| --- | ---: |
| Supported aircraft | 96 |
| Distinct collision models | 80 |
| Native aim-part entries | 141 |
| Required node/dependency records | 221 |
| Mesh payloads omitted from retained evidence | 4,727 |
| Final metadata, raw JSON | 765,166 bytes |
| Final metadata, compressed | 55,602 bytes |
| Pilot metadata, compressed | 2,593 bytes |

Evidence is `outputs/seeker-cm/ir-world-aircraft-inputs.json.gz`, SHA-256
`9da8d1c4c1b2e968270e061d87bcf51c49ace7aed20cf0d6b30db1d0d6f9dadb`.
The summary and pilot files are in the same owned directory. There are no
extraction failures. This certifies collected input bytes and their consumers,
not a complete runtime engagement.

## Aim-part selection and bounds

The producer is `140474c68..140475199` in `1404711c0`. Explicit block
`aimNodesNames` (key at `14775225a`) uses exact case-sensitive matching via
`146bf1690`. If the block is absent, defaults use case-sensitive prefixes via
`146bf1710`. The outer configured-name loop and inner node loop preserve order;
duplicates remain. An explicitly empty block produces no parts.

Current `gameparams.blk` supplies `tankAimNodesNames` (19 entries) and
`shipAimNodesNames` (9). Loader `140ea716a..140ea73b7` stores the former at
global-object `+2af0`; the latter begins at `140ea742a` and is stored at
`+2b00`. Unit kind 5 selects ship defaults; the supported aircraft select the
other list. No aircraft override was found in the 96 current retained aircraft
definitions. Names are matched through runtime node `+24` and name offset `+3c`.

`ir_world_aircraft_geometry.h` implements bbox/extent/part-count and
`144153f10..1441541df` part direction. The scene interface now explicitly passes
observer origin to the part-direction callback. It queries pose before part
bounds, transforms the bbox center in native float order, subtracts observer
origin and normalizes with the game's threshold.

All 141 selected current aim entries are mesh type 0 with authored state byte5
equal to 17. `143634dc0` checks availability/active state/index/radius, calls
local bound helper `1432f4270`, and applies current instance matrix through
`1432f4650`. The local bbox uses minimum extent `0.00009999999747378752`
(`1472c4d90`), half `0.5` (`1472aaf50`), and relative expansion
`0.0000002399999914359796` (`1472d6e00`). Invalid native bounds use the exact
`7e7fffff/fe7fffff` sentinel, not a made-up zero box. The source wrapper falls
back to the cached unit box only on the original native fallback branches.

Collision constructor144ca491a stores the resource's self-pointer at+a0.
Loader `144ca5dd0` copies the resource section-1 matrices to
resource `+b0`, count `+b8` at144ca5ef5/144ca5f34. These belong to its embedded
default instance at+a0, whose matrix pointer/count are+10/+18.
The source wrapper explicitly follows unit+1098→visual+60 at140fce265, then
passes resource+a0 at140fce38d..140fce39d. It does not request a separate
aircraft animation-instance matrix buffer. Loader140ceab46..140ceab69 performs
resource+8 reference counting and assigns that collision resource to visual+60.

Current matrix setter `14363b9c0` copies 48-byte matrices at
`14363bb42..14363bb4e` and updates state flags. Its identified direct caller
is `141367b90`, a terrain-aligned skeleton/name publication path. Common-unit
calls `140fdfd57` and `140ff0bfa` gate that path with class bits `18100`, distinct
from the aircraft `8001` class. Thus the selected source geometry for this
fleet uses the loaded resource-default state and matrices; live rendering
animation-matrix publication was an unnecessary earlier binding requirement.
This is a statement about the actual signature-source pointer chain, not a
general claim that aircraft rendering or physical collision animation is static.

## Aircraft history and source precision

Aircraft constructor installs subobject vtable `146cd1370` at unit `+50`.
Source pose `140fce150` calls subobject virtual `+88`, `140e4b220..140e4bed8`.
The wrapper widens query time float to double and narrows returned position
double to float; velocity/quaternion are already float.

History records are exactly 64 bytes: double time at `+0`, three double
positions at `+8`, float velocity at `+20`, float quaternion at `+2c`, and four
preserved padding bytes. The source subobject's ring uses storage boundaries
`+4c38/+4c40`, logical first/end `+4e90/+4e98` and count `+4ea0`. One record
is copied directly. Multiple records are traversed in ring order; the native
pair selection extrapolates before/after the retained interval. The quotient
is computed in double, rounded to float, then widened for double-position
interpolation. Quaternion dot/norm reductions match the source-shell kernel
exactly: `(w*w+z*z)+(y*y+x*x)` at `140e4b551..593` and `140e4b6fb..725`.

`ir_world_aircraft_pose.h` implements that sampler and wrapper.
`ir_world_aircraft_history.h` implements publisher `140decb20..140dece85`.
Constructor `140dbb53c..140dbb57d` initializes nine slots (eight usable).
Publication rejects times older than the oldest entry, replaces equal times,
inserts corrected timestamps in order, and drops the oldest on exhaustion.
Record padding and the separate unit `+4ef8` vector are preserved as native.

Local-aircraft publication `140e0d704..140e0d782` uses unit byte `+58 & 6`:
`double(float(physics.tick15a8) * physics.step4ea8)`, position `+1558` doubles,
velocity `+15b0` doubles narrowed to float, quaternion `+1570` floats. Initial
and reset paths clear the ring then publish immediately at `140dec464` and
`140dec97d`. An initialized live source should follow that ordering.

The no-history branch reads current position and physics velocity, then uses
the game's matrix-to-quaternion routine inlined in `140e4b7c8..140e4be63`.
Those current instructions recover the no-history mechanism. The frozen FM contains
`native_frame_sync.matrix_to_quaternion_dfaadfaf`; equivalence of the frozen
callback is **unvalidated implementation**, not missing executable evidence.
No generic quaternion conversion is substituted. Initial/reset publication
and the exact current sampler define the source state for all96 aircraft.

## Additional interface getters and validation

Source ID `140fce0f0` is `ffff0000 | (unit.word8 & 7ff)`. Slot `+20`
`140fce110` is the side/team byte `+1010`; category is slot `+70`,
`140fce470`. Availability slot `+8` forwards through `140fce030` to aircraft
`140e5bf80`; integration owns that maximum-signature wrapper.

Surface slot `+68`, `140fce420`, reads physics `unit.d08+6afc` for aircraft
class `8001`. Other classes use `(bboxLowY-bboxHighY)*0.5 + unitY`. The scalar
is a native state input, not guessed terrain height.

Numerical suites are prepared but not run by this agent:
`ir_world_aircraft_geometry_validate.py`, `ir_world_aircraft_pose_validate.py`,
`ir_world_aircraft_history_validate.py`. The full prepared suite list is
`tools/ir_scene_suites.json`. Root coordinates the single grouped end batch.
