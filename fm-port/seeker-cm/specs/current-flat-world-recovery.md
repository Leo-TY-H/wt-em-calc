# Native environment queries in the requested flat world

Scope: infinite flat terrain at Y=0; no water, scenery, trees or ground actors.
Aircraft, missiles and countermeasures remain scene objects. This document
records current executable behavior; the existing flat-world code is an
unvalidated draft and its storage encoding is not a recovered game setting.

## Sensor obstruction query

`1413d97b0..1413d9bd4` is shared by optical and radar source queries. Its order:

1. TLS byte `+158` returns clear without output writes when set. Length at
   most 5 (`146ca4e28`) also returns clear without writing distance.
2. Length over 300000 (`1472e65c0`) returns blocked. If the original float
   reduction of origin squared exceeds `89999998976` (`1472c70fc`), return
   clear. Preserve unordered comparisons and branch order, not just equations.
3. Resolve the optional target source identity through virtual `+18`. Unit IDs
   use the world registry, with its lock gates; projectile IDs do not produce
   a unit exclusion pointer.
4. Write distance = length - 5 (`1472ab0a8`), query `140f9bf30`, then apply
   native MINSS(distance,99999), constant `1472bbd20`.
5. Query render instances `14349fc20`, then terrain `14360a350`, OR-ing hit
   results. Native reflected-world boundary flags apply before terrain. A
   covering flat tile has no such edge; do not replace this with periodic or
   reflecting scenery.
6. Only if all prior tests miss and tree scale is positive, call `1434951f0`
   on the remaining segment. Empty tree input cannot veto the ray. Return
   clear only when no reached query blocks it. Distance and the optional
   attenuation output retain each reached function's actual write footprint.

The solid helper's actor query `140fb74a0` uses spatial manager `+a0`, while
the ordinary aircraft constructor binds aircraft to manager `+98`. The sensor
call explicitly disables generic projectile sweeps: `1413d9900` writes caller
SP+90 zero; after the child frame adjustment it is child SP+1e0. Water and the
internal render-instance pass are also disabled at this call; the independent
render-instance pass in step 5 still occurs. Thus aircraft and CM existence
does not imply they obstruct this particular ray. These gates do not apply
automatically to a projectile's impact query.

All three current missile radar observer arms pass a NULL ray cache, at
`1441567a3`, `144156e2c`, and `1441574d2`. The value reaches `14413ffb0` through
aggregate +178 and source query +168. The direct ray is required even though
the native global cache initializer enables caching. See
`current-radar-connected.md`; do not fake global cache disablement.

## Terrain data and exact arithmetic

The native ray path is `143bf1b00 -> 143bf6b40 -> 14348d970 -> 14348de30`.
Its fifth and sixth arguments are normal pointer and culling byte, forwarded
at `143bf22dc..143bf22f0`; decompiler signatures can omit these stack arguments.
The height/normal path is `143bf1660 -> 143bf67e0/143bf6530`.

Heightfield header +68 supplies X/Z origin, +78 cell size, +84 height quantum,
+88/+8c sample dimensions, +d8/+e0 compressed block/data pointers, and +e8/+ea/
+eb/+ec block addressing parameters. The compressed header's low16 is base
height and high16 is range; zero headers/data encode the specified zero-height
surface. Header +f8 zero selects ordinary cell traversal without HLOD.
The native four-triangle cell traversal, reciprocal approximation, interpolation,
normalization, signed comparisons and culling must be preserved. A mathematical
plane intersection is not evidence of the same float result.

`tools/flat_world_lift.py` records the seven function boundaries and instruction
forms for this domain; the prepared lift comprises 2,022 instructions. No new
port generation, compile or numerical acceptance is claimed here. An infinite
scene storage adapter must supply a covering native representation for every
query, retain its encoding in replay state, and reject unrepresentable queries
explicitly. Cell size/origin/encoding are scene inputs, not tunable seeker
constants. The draft `flat_world_cover.h` must be reviewed and validated in the
later implementation milestone before its query-dependent tiles are accepted.

## The two countermeasure surface queries differ

`140fba170` initializes the primary request normal to (0,1,0), zeroes the
separate optional vector pointed to by request +10, and queries the terrain
vertical path `143609bc0`, with `143601be0` as fallback. It then evaluates water
and `140fab500` according to the original gates. In the stated world the
terrain remains present, water/level-object queries have no candidates, and the
separate +10 vector remains zero. It is **not** the returned surface normal.
The actor arm of `140fab500` again uses the ground-actor grid through
`140fb74a0`; this is a different query from Rocket collision processing.

`140fba740`, used during launch-record construction, queries level objects and
water only. It does not query terrain. With neither present, it returns the
native sentinel `1472c82a0`, bits `d01502f9` (-1e10), and flag zero. Substituting
ground height zero here changes the native launch behavior.

Water query `14348cf60` returns absent when its water object is absent and
leaves the output height untouched. Radar sampled-ground and multipath logic
still consume the applicable terrain/source surface contracts; lack of water
does not remove those mechanisms.

Scene scalar provenance is separate from terrain: constructor `140f9d9d0`
zeroes XMM6 at `140f9da0f` and stores 16 bytes at scene +470 at `140f9dccd`,
covering +478 and +47c. Level loader `140fa1320` reads `water_level` (literal
`1477e809e`), default zero at `140fa2ad0`, getter `140fa2af5`, store `140fa2afa`
to +478. Updater `140fbe0c0` returns without writing +47c if water object +4e0
is absent (`140fbe0ca/d2`); otherwise it obtains wave height from that object
and stores at `140fbe199`. Thus the requested sea-level datum uses the native
zero default and no water preserves zero wave height. Projectile depth guards
can still use these scalars even when the terrain-impact response does not
terminate the projectile. See the separate CM lifecycle audit.

## Timed visibility blockers

`1405f4770` consumes a separate timed-sphere registry `147b9bce0`.
Countermeasure auxiliary loader `140bae480` loads `smokeShell` at
`140bae92a/92f` and `explosionSmoke` at `140baeac0..140baec06`. Both are absent
or false for all 24 current CM options. Creation `140beb830` gates ordinary
smoke on auxiliary +ac and the alternate form on +8c; both exclude current CM.
The registry is populated by `smoke_add_to_grid_es`, `1405f5c30`.

Missile impact smoke is a separate path: 110 of 123 current missiles author
`explosionSmoke`. Loader `140baec82/9e/bd` reads `blocksVisual`, `blocksOptic`,
and `blocksThermal`, each defaulting true. Instructions `140baecb5` and
`140baecd4..d9` assemble visual + 8*optic + 16*thermal into auxiliary +bc.
All 110 current blocks explicitly disable thermal blocking, giving mask 9.
Call sites `140bebd47/87` and `140beda51/91` pass that field as creator
`1405f34a0` argument 6; component hash `0077d8cd` receives it at
`1405f41da/e1`. Query descriptor `1472bf4f4` identifies the mask column;
ECS insertion `1405f5e20` stores it at grid record +3c.

Every hit branch of `1405f4770` requires that record mask intersect the query's
family bit. Current IR family4 uses 16, radar family1 uses 2, and RWR family2
uses 4; none intersects mask9. Thus these smoke objects cannot veto those
queries, including subsequent or overlapping engagements. They are not absent
objects, and their creation/RNG/ID side effects remain separate lifecycle work.

Ground-impact processing, material response and source retirement are recorded
in `current-cm-recovery.md`. They must not inherit the sensor-ray exclusion
flags or the launch-height sentinel as collision behavior.
