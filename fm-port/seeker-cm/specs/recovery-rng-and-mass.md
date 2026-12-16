# Shared random stream on the countermeasure path, and the mass refresh

Continuation of the stopped recovery (rows CM-13 and CM-14). Authority: aces.exe
2.61.0.69 (`fe6c093c…f821d6`), installed data 2.61.0.71. It completes the RNG section of
`current-cm-recovery.md` and the phase notes of `current-ir-fm-integration.md`.

## 1. Whole-program census of the shared state `147b202b8`

Tool `tools/rng_census.py` (one pass over the code section, each hit confirmed by
disassembly): **1,350 references in 457 functions**; 695 writes, 648 reads, and only
**7 address-taken references in 4 functions** (`1402f2b90` game objects, `1403ac4b0`,
`14040e7f0`, `140415510`). The state is advanced inline everywhere else, so a routine
can only draw from it if it is one of those 457 functions or receives the pointer from
one of the four. Output: `outputs/seeker-cm-recovery/rng-census.txt`.

The stream is one global shared by weapons, damage, AI, effects and sound. Its absolute
value in a real session depends on everything else that runs. What can be reproduced is
the arithmetic and the draws made, in native order, by the mechanisms that are modelled.
The start value and any draws of unmodelled subsystems are scenario state.

Shared-state functions in the projectile, weapon and aircraft code and their role:

| Function | Role | On the countermeasure path? |
| --- | --- | --- |
| `1414361b0` | launch record builder | yes, one draw per shot (earlier spec) |
| `14141de80` | Rocket base reset | yes, in the constructor and again after a successful property bind (earlier spec) |
| `141416040` | Rocket setup | no: gated by owner flag and mass ≥ `rocketShakeCameraMassMin` 10 (earlier spec) |
| `1413e7ba0` | gun update / shot | **yes, see section 2** |
| `1413eb690` | gun light beam | no: called only when gun `+0x914` is 1 |
| `141413990` | Rocket per-tick update | no: one draw gated by `strikingPartsCnt` > 0 (`+0x898`), `separationTime` (`+0x890`) and sub-munition id `+0x940` ≠ −1; only `us_starstreak` and `fr_tba_multidart_ab` author them |
| `141412570` | fixed part damage at explosion | no: returns when `relativeDamage` (`+0x99c`) ≤ 0; the `fixedPartDamage` keys occur in none of the 714 retained weapon files |
| `140beb830` | end-of-life effect | no: see section 3 |
| `140300680` | impact presentation | **flares yes, chaff no: see section 4** |
| `140300250` | random effect frame, 3 draws | no: only on the state-4 reactivation branch of `14030c950`, and it returns for a negative effect id |
| `14030e240`, `14030f810` | payload and jettisoned-store interaction tasks | no (other object classes) |
| `1403100c0`, `140314110`, `14143a360` | bomb update | no |
| `140322470` | damage-model traces | only when a projectile damages a unit |
| `140e0cd90` | aircraft post-frame | aircraft damage and collision arms, not the release path |

## 2. Two draws at every shot of the controlled aircraft — `1413e7ba0`

At `1413e8b40`, after the shot has been processed: if the owner pointer (`r13`) is
non-null, the shot flag (tenth argument, `r15b`) is set and owner `+0x90` has bit
`0x100` (the locally controlled unit), the function advances the shared state twice
(`1413e8bd9…1413e8c2b` and `1413e8cb2…b7`, one Weyl step `0x9e3779b9` each). The first
value scales the camera shake by `0.8 + 0.2·x` (`x` in [1, 2)) times `gunShakeCamera`
(`world+0x1fa4`); the second step is taken on both branches that follow. There is no test of the weapon
type, so a flare or chaff released by the player's own aircraft costs these two steps.
They come after the launch-record draw and the Rocket resets of the same shot (the gun
update calls the gun's create method `141448850`, which jumps to the dispatcher
`1414377e0`).

Shot flag: in the weapon update `1413e6310` it is the incoming flag (stack argument
`+0x290`), cleared when owner `+0x58 & 5` equals 1 and the gun timers `+0x65c + +0x660`
exceed the time. The release notification `141439410` calls the same gun update with
the flag 1, step `1/48` and argument nine 0 when the game parameter
`syncGunRocketLaunch` (`world+0x245c`, loaded at `140ea2988`, **true** in the current
gameparams) is set, the gun is a RocketGun, the packet bit `0x20` is clear and the
entry's record in registry `147bac950` has a non-null `+0x160`.

**Both inputs settled: one execution per release, two steps.**

- *The incoming flag is 1.* The tick loop calls the per-tick step with its fifth
  argument 1 (`140dfc1ef: mov byte [rsp+0x20], 1` before `140e48740`); `140e48740`
  passes it unchanged as the fifth argument of `140e42db0` (`140e48ade`), which passes
  it as argument 11 of the gun virtual `+0x130` (`[rsp+0x290]` in `1413e6310`, register
  `bpl`), and that is argument 10 of `1413e7ba0` (`1413e7320`).
- *The tail runs once, not twice.* In `1413e6310`, after the bullet properties are
  resolved in registry `147bac950` and the release is sent (`140fccd30`), the code tests
  the same two conditions as the notification: properties `+0x160` non-null
  (`1413e72fd`) and `syncGunRocketLaunch` (`1413e730e`). When both hold it **returns**
  (`1413e7315 → 1413e7459`, the epilogue) without calling `1413e7ba0`; the notification
  `141439410` then calls it once, with the flag 1, step `1/48`, argument nine 0 and a
  zero seed word. Otherwise the weapon update calls it directly with the incoming flag.
  The two paths are exclusive.
- Properties `+0x160` is a pointer to a polymorphic sub-object of the bullet properties
  (`1413dfb40` calls its virtual `+0x38` for type flags). I read it as the object of the
  bullet's `rocket` block, which every flare and chaff bullet in the 44 retained countermeasure files authors (61 blocks); its store was not traced. The count does not
  depend on it: with it null the direct path runs once with the same flag.

So a flare or chaff released by the player's own aircraft advances the shared stream by
**two steps**, in the notification's call of the gun update, after the launch-record
draw and the Rocket resets of that shot. On the direct path only, the flag is cleared
when owner `+0x58 & 5` equals 1 and the gun timers exceed the time.

**Correction, 2026-12-15.** Properties `+0x160` is **null** for countermeasures: the game's
loader, run on all 24 flare and chaff definitions, leaves it zero
(`cm-rocket-properties.bin`). The reading above, that it stands for the `rocket` block, was
wrong. So `1413e6310` does not return after sending: it calls `1413e7ba0` itself, with the
incoming flag, and the notification's call is not taken. The draw count is unchanged. A whole
release run from the game's instructions advances the stream by five steps: record, constructor
reset, property bind reset, and the two of the tail.

## 3. End of life — `1402fde40` → `1402fbd90` → `140beb830`

Ordinary expiry (`moveRockets 140308040`, call `14030847a`) passes material −1 and the
zero vector `1472b9630` as surface normal. Both shared sites of `140beb830` are excluded:

- **three-step advance `140bed084`**: needs a non-zero surface normal (record `+0x140`
  set and `+0x114…` non-zero), a material entry with an effect index at `+0x4c`, and the
  weapon property `spawnExplosionFx` (`+0x887`, loader `141410345`, default false). The
  key occurs in none of the 714 retained weapon files, so it is false for every
  countermeasure and every catalogued missile. `spawnExplosionWreckage` (`+0x886`),
  which gates `1403931d0` (another shared-state function), is likewise never authored.
- **single draw `140bedc1f`** (voice message choice): needs projectile kind 2 at shell
  `+0x4c`. The Rocket factory `141439a30` passes kind 3 to the constructor
  (`141439c2c: mov dl, 3`), so no Rocket reaches it.

## 4. Ground contact — `140300680`, classification 3

`current-cm-collision.md` shows that a countermeasure crossing the terrain calls the
impact presentation and keeps flying. That call draws from the shared stream:

1. The effect entry is taken from the weapon's per-material table for classification 3
   (auxiliary resource `+0x38`, count `+0x48`), built by `140bae480` from the `collisions`
   block (`fx`, `ricochetFx`, `pierceFx` per material, `default` for the rest).
   A negative effect id returns before any draw.
2. A point lower than the water datum (`world+0x3d8 → +0x478`) minus the margin returns.
3. Otherwise: entry flag `copyBulletTm` clear → **four steps** (`+0x78dde6e4`): one value
   for the scale between resource `+0x84` and `+0x88`, three for a random frame; flag
   set → **one step** with no value used.

Data: every flare bullet authors `collisions` (`default` and `horLandMesh` with
`hit_5_7mm_dirt_he` and the ricochet/pierce variants) without `copyBulletTm`; every
chaff bullet authors `explosionEffect ""` and no `collisions`. So a **flare that reaches
the ground advances the stream by four steps; chaff does not**. The material id of the
flat ground is a scenario input, and with the `default` entry any material qualifies.

## 5. Mass refresh — `1431a2930` (CM-14)

Called once per tick from `140e42db0` (`140e44851`), before the weapon controller. Each
call clears the resource count `FM+0x54c0`; the collector `1431a06f0` (which calls the
aggregation `1431f3c70`) runs:

- every tick when `FM+0x8308` is set together with bit 21 of `FM+0xa0bc`, or when bit 24
  of `FM+0xa0bc` is set. Bit 21 is set only by the carried-unit functions
  (`140e423a0`, `140e429a0`, `140dd2920`); bit 24 only by `1405af4f0`. Both are clear
  for a free-flying aircraft simulated on this machine;
- otherwise only on ticks with `tick % 44 == id % 44`, where `tick` is `FM+0x15a8` and
  `id` is the owner interface method `+0x28` (`1404245d0`): `unit+8 & 0x7ff`, the same
  11-bit unit id used in the weapon seeds.

So the dispenser rows (mass from the synchronized count times the first entry's mass,
drag while external, as in `current-cm-loadout.md`) are refreshed every 44 ticks at a
phase fixed by the unit id. A release in tick T is first reflected at the next refresh
tick after T, because the refresh of a tick precedes its weapon controller.

## 6. Status

- CM-14: **RECOVERED** (section 5 with the getters of `current-cm-loadout.md`).
- CM-13: **RECOVERED.** Creation, flight, expiry, ground contact and the per-shot
  tail (section 2: one execution, two steps) are settled; the census bounds every
  other source.

Not claimed: any port or numerical test.
