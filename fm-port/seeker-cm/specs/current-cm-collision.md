# Current CM collision and retirement recovery

Authority: current2.61.0.69 instructions and the24 installed CM options. This
is static mechanics recovery; no new impact test or implementation is claimed.

## Query and impact pipeline

The complete current chain is `140308040 →14031c2e0 →140305eb0 →140318860
→14030c950 →140c0ab50 →140c05af0`. Queue construction/worker registration and
exact source files are listed in `current-cm-recovery.md`.

`14031c2e0` receives body+48, not the body base. For Rocket kind3 it uses current
position body244, supplied previous/query-start position, caliber150 and
length180. It normalizes the displacement in native float order, rejects the
native small segment domain, and applies the native length cap. It copies owner
identity/handle and timestamps into the query. The0x90 query has origin48,
direction54, length60, two time inputs68/6c, scalar hit distances70/74 and a
vector of0x100 detailed hit records at80/count88.

All24 current numeric packets have props945=0,a4c=0,9ac=0. Consequently their
ordinary post-frame query clears first-byte bit4; the batch's projectile tracing
arm requires that bit. A seeker may still observe a decoy through the separate
source grid; that does not make the decoy participate in projectile collisions.

The aircraft unit pass of14031d260 queries manager+98. It resolves the query
owner handle and excludes the exact same aircraft unless raw global byte
147bbd108 equals1 (current image byte0). See native14031f289 and the enclosing
comparison in the full export. The ground-unit pass(manager+a0) has its distinct
owner exception `query.flags4 &4`; the current CM flags clear it. The byte's
semantic name is not inferred, and arbitrary runtime changes to it must not be
silently ignored. The specified scene contains no other ground actors.

## Flat terrain contact: no invented bounce

The terrain arm of140318860 calls140fb6c10 and appends a detailed contact whose
type byte at+8 is1. It records segment origin/direction, distance+dc and normal
e4/e8/ec in native order. Terrain normals/material selection stay native inputs;
the user-defined plane supplies the root's recovered flat-heightfield ray.

For a normal fresh current CM, the relevant state is Rocket kind3, body78=1,
body74=0, no optional operated physics or guidance, and no splash/shatter-bank
membership. The latter absence is established by the original predicates in
`ir-cm-inputs.json`, not by calling an empty placeholder service.

In140c05af0's contact-type1 branch:

1. The bullet-only(kind1) ricochet probability, penetration and shared-RNG arms
   are skipped for kind3.
2. The current CM have no splash/shatter bank entries147bb0680/147bb0550, so
   the delayed penetration/fuze branch guarded by that membership is skipped.
3. The branch calls140300680 for impact presentation with classification3.
   That helper does not write body74. Its only direct projectile flag write
   (relative104) requires bullet kind1/classification4 and is excluded here.
4. With the normal segment's truncation flag clear, scalar distance74 still−1,
   and absent water contact70, the final stop-distance decision remains absent
   and returnsfalse. No ground restitution, friction or fitted chaff damping is
   introduced by this CM path.

Therefore an ordinary current CM terrain crossing alone does **not** justify a
physical bounce or immediate removal. It can produce impact presentation while
the body continues its native motion. This conclusion is deliberately specific
to current CM; explosive missiles have different resource-bank/fuze branches.

`14030c950` clears the consumed queued index before applying its result. If the
impact resolver returns true, its ordinary terminal path removes the source even
when the arming condition prevents an end-effect/explosion. The state78==4 plus
resource147bbfa68 branch is a separate reactivation path, not the fresh current
CM state. It must not be substituted for normal expiry or ground contact.

## Water datum and depth retirement

These inputs are separate from terrain height:

- Scene constructor140f9d9d0 zeroesXMM6 at140f9da0f and stores470..47f at
  140f9dccd, initializing478 and47c tozero.
- Scene loader140fa1320 reads `water_level` at literal1477e809e with default0
  (140fa2ad0), getter140fa2af5, store478 at140fa2afa.
- Wave updater140fbe0c0 returns without writing47c when water object4e0 isnull.
  Otherwise it gets the wave extent from water+58→78 or water+48→1a8, falling
  back tozero if the selected object is absent, and writes47c at140fbe199.
- 140fba740 is a water/level-object query, not a terrain query. With no water
  and no level objects it returns the native−1e10 sentinel and flag0. The root's
  `current-flat-world-recovery.md` records that separate contract.
- Gameparams2d20 is `rocketDetonationDepth`, literal1477fb46a. Getter140eab3fb
  and store140eab400 use default−1 from140eab3e4. Neither current gameplay nor
  gameparams authors the key, so the optional positive-depth detonation gate is
  disabled for these current inputs.

At each Rocket scene-pass entry, before advancing the frame, the native depth
is `surface478 - (physicalY + extent47c)`. Expired758 or an armed body beyond a
positive configured detonation depth schedules the existing end-effect/retire
path. A separate later armed-depth guard uses **100.0** at146ca4b54 and removes
the body through1405eeaf0 beyond that depth. It is not a half-meter ground
collision test. In the specified sea-level/no-water scene, initialized datum
and extent areboth0, while the surface query still returns its absence sentinel.

## Expiry and spatial ownership

The ordinary Rocket frame expiry is strict `now > birth384 + duration75c`, or
the inclusive configured origin-range-squared comparison. It sets758 and returns
false. The current scene caller does not immediately delete a body merely
because the frame returnedfalse when758 is set. That body completes the current
scene pass; the next entry sees the flag and queues retirement as above.

Creation's EventShellStarted subscriber `handle_shell_start_es` is1405f03d0,
registered at1405f20d6/dd with name147758c40. It sets source flags149/14a from
the actual query-component presence, binds body38 to147b9a290 at1405f04af with
radius `max(max(caliber150,length180)*0.5,cloud374)` and current244 position,
then performs owner/source registration. This follows appearance activation;
the shared ECS audit owns its deferred-create drain phase.

Grid update1405f2e20 retains cached radius as a floor and preserves native node
index ordering/compaction. Removal1405eeaf0 clears active before enqueueing its
retire/destroy events; immediate1405ee9f0 has separate ownership/generation
checks. The existing lifecycle/grid specification records these algorithms.
Effect/audio shared-seed consequences are audited separately in CM-13 and
must not be discarded just because the physical contact is nonterminal.
