# The countermeasure gun's state: start values and writers

Working recovery for stage 2 (slice 1 and 2 of `stage2-core-design.md`). Authority:
`aces.exe` 2.61.0.69. Method: Ghidra exports of the constructors and the status refresh
(`outputs/seeker-cm-recovery/decompile/`), read against the instructions, and a scan of
every store to the listed displacements in the gun code (`tools/scan_disp.py --write
--fn 1413dd000:14146c000`). Tool for the constructor tables: `tools/ctor_fields.py`.

The checked components (`weapon_request.h`, `cm_controller_select.h`,
`countermeasure_weapon.h`) take these fields as explicit inputs. This file is where
their values come from.

## 1. Class and construction

- Class: RocketGun. Primary vtable `146da8458` (slot 0 is the mass getter `1413ef750`,
  slot 8 the drag getter `1413ef900`; the same address is the class identity the
  selector compares).
- Constructor `1413ddf20(gun, a, b)`, called at one place, `1414626fa`, in the weapon
  loader `14145ed70`. It first calls the base constructor `141447540` (a leaf without
  an unwind entry, `141447540..141447a99`), then installs the vtable.

Start values written by the two constructors for the fields the components read:

| Field | Value | Meaning in the components |
| --- | --- | --- |
| `+298`, `+29c` | −1.0, −1.0 | `field298`, `field29c` (selector) |
| `+2a4` | −1 (short) | `pylon2a4` |
| `+2c0` | 0 | synchronized count (set to the capacity by the loader, `14146a16d`) |
| `+2c3` | 0 | `flag2c3` |
| `+2e0` | 1 | `flag2e0` |
| `+2e2`, `+2e3` | 0, 0 | `block2e2`, `flag2e3` |
| `+2e4` | 1 | `mask2e4` |
| `+324` … `+32a` | 0 | `enabled324`, `flag325`, `+326`, `+327`, `flag328`, `flag329`, `+32a` |
| `+4d8` | 0xff | `mask4d8` (the loader stores the mount's set mask at `141464277`) |
| `+4dc` | 0.0 | `interval4dc` |
| `+527` … `+52a` | 0 | `pending528`, `active52a` |
| `+52b` | 1 | not read by the components |
| `+548` | 0 | `mode548` (only `141448060` stores 1, 2 or 3) |
| `+5b9` | not set by the constructors | the loader stores 1 for trigger 14 (`1414642a0`) |
| `+62c`, `+62d` | 0, 0 | selected group, `group62d` |
| `+641`, `+642`, `+643`, `+644` | 0 | `flag641`, `flag642` |
| `+648` | 0.0 | `deadline648` |
| `+64c`, `+650` | 0, 0.0; `+654`, `+658` = −1.0 | `+650` is the last-shot time |
| `+250` … `+25f` | all bits set, so `+250` and `+256` are −1 (shorts) | pylon indices read by `14144b210`; no other store in the gun code range |
| `+705`, `+706` | 0, 0 | `flag705`, `flag706` |
| `+720`, `+724` | 0, 0.0 | `flag720`, `charge724` |
| `+8cc` | 0 | `disabled8cc` |

## 2. Status refresh `14144ad90(gun, time, seed*)`

Callers: the per-gun update `1413e34d0` (`1413e3d4d`), `1413e1f50`, `1413cdd20`,
`1413cdda0`, and two vtable slots. It returns at once while `time < gun+570`.

Rescheduling: for an owner with flag `owner+90 & 0x100` (the player's unit), or whose
`owner+fa0` unit has `+90 & 0x200`, `gun+570 = time` (it runs on every call). For any
other owner it draws from the passed seed (one Weyl step, hash, `[1,2)` float times 0.5
plus 0.5) and adds that to the time. With the session object `147b96d30` present and
its `+60 == 1`, `gun+570 = time + 0` and the owner checks are skipped.

Writes, in order:

1. `+32c` = `1403b5cf0(owner+88, gun+1c, group)`: a per-entity component lookup
   (entity id, gun index, selected group); −1 without an owner or a component.
2. `+324` = `(owner+f90 as u16) < 2`; false without an owner.
3. `+320` = virtual `+a8()`.
4. `+328` = `block | pylon`: `block` is `+2e2`, taken as 0 when `+298 <= 0` unless
   `(world.372 & +2e4) == 0`; `pylon` is set when (`world.373` or `+29c > 0`) and the
   pylon row `+2a4` of the table at `owner+1098` (`+690`, count `+698`, stride 0x14)
   starts with a zero word.
5. `+32a` = `14144b210(gun)`.
6. `+329`: 0 when `+32a` is 0; else, if `owner+ee8 == 0` and `owner+eb8 != 0`, 1;
   else from the weapon-slot record `gun+24` in `owner+10c0` (`+1c8`, count `+1d8`,
   stride 0x3c0): 0 only when the record passes its listed tests (`+346`, kind 3,
   `+80c`, `+119`, `+158 > 0x12`), otherwise 1.
7. `+325` = `1403b7cd0(owner+88, gun+1c, group)`; `+327` = `1403b82c0(owner+88, gun)`;
   `+326` = `1403b7e60(owner+88, gun)` when either of the two is set, else 0.
8. A bit set at `+338` over the gun's emitters from virtual `+1a0(index)`.

`1403b5cf0`, `1403b7cd0`, `1403b82c0` and `1403b7e60` read per-entity component
arrays (the tables at `148037638`, `148037730`, `148037740`, `1480377c8`): the damage
and state flags of the weapon. They are not flight-model state.

## 3. Runtime writers of the admission fields

From the store scan (addresses are the storing instructions):

| Field | Writers outside the constructors |
| --- | --- |
| `+2c3` | `1413e6310` (`1413e676a` = 1, `1413e7645`), `1413e7ba0` (`1413e8b2c`), `1413e34d0` (`1413e4f9f`, `1413e5d64` = 0), admission `1413e1eec` = 0, `1413deaa0`, `1413deb50`, `1413dec00` = 0, `1413ec9c0`, `1413ece40`, `1413f0960`, `1413f0eb0` = 1 |
| `+52a` | admission (`1413e1ede` = 1; `1413e1987`, `1413e1c3b` = 0), `1413e34d0` (`1413e4fa5`), `1413e6310` (`1413e764c`), `1413e7ba0` (`1413e8b32`), `1413dec00`, `1413ec9c0`, `1413ece40`, `1413f0960`, `1413f0eb0`, `1413fbb20`, loader |
| `+528` | queue `1413e1404`, admission (`1413e1be8`, `1413e1ec4`), completion `1413e8112`, `141448b30` (`141448c64`), `1413ec9c0`, `1413fbb20`, loader = 0 |
| `+705` | `1413e6310` (`1413e6763` = 1), `1413e34d0` (`1413e5d5d` = 0), admission `1413e1ee5` = 0, `1413dec00`, `1413ec9c0`, `1413ece40` |
| `+706` | admission `1413e1980` = 1 (the stop path), `1413e0c40` (`1413e0f74` = 1), `1413e34d0` (`1413e4d67` = 0) |
| `+2e0` | admission `1413e1f0c` = 0, `1413dec00` = 1 |
| `+2e3` | `1413e6310` (`1413e6baa` = 0, `1413e765a`), `1413ec9c0`, `1413dedf0`, `14144d670` = 0 |
| `+62c` | queue (`1413e1550`, `1413e17ac`), `1413e7ba0` (`1413e85ff`, `1413e867f`, `1413e88fa`), `1413dee60`, `1413e0c40`, `1413ec9c0` |
| `+62d` | `1413e0c40` (`1413e0cbb`) |
| `+642` | `1413ec9c0`, `1413ece40` = 1; admission `1413e1c42` = 0; loader = 0 |
| `+8cc` | `1413e1f50` (`1413e1fca`), `1413e34d0` (`1413e3dae`) |
| `+2c0` | count setter `1413deb50`, `1413deaa0`, `1413dec00`, notification `1413deea0`, `1413e7ba0` (`1413e91b4`, `1413e9232`), `1413ec9c0`, `1413ece40`, `1413fbb20`, loader |
| `+324`, `+325`, `+328`, `+329` | the status refresh of section 2 only (`+329` also `14144f3e0`) |

So the gun's own state is driven by three nested functions, which are the shot path:
the per-gun update `1413e34d0` (vtable slot `+130`), the update body `1413e6310`, and
the shot `1413e7ba0`; plus admission `1413e18f0`, the queue `1413e13d0`, the count
methods and the notification, which are ported and checked.

## 4. Values for the simulator's scenario

The simulator's aircraft is the player's own, alive and undamaged, in a session
without a network. For the status refresh this fixes:

- the refresh runs on every call (`owner+90 & 0x100`), so it never draws from the
  seed;
- admission `1413e18f0` returns without admitting unless `+324 == 1`, `+8cc == 0`,
  `+706 == 0`, `+328 == 0`, `+325 == 0` and `+329 != 0`. On an intact aircraft the
  game does release countermeasures, so these are the values the refresh produces
  there; the component lookups behind them are the weapon's damage state.

- `14144b210` returns true at once for `+250 < 0`, which is the constructor's value,
  so `+32a = 1` and `+329` is decided by step 6 of section 2.

- `+8cc` is written by `1413e1f50` (`1413e1fca`) and the per-gun update (`1413e3dae`):
  it is 0 whenever the world time speed `world+1d4` is non-zero (the test at
  `1413e1f84..1413e1fae`); only with a zero time speed does it become
  `!(owner+157c)`, or 1 without an owner. A running simulation has `+8cc = 0`.
- `+548` is set only by `141448060`, called once by the loader (`141469014`), from the
  launcher file's `torpedoGun` (1), `rocketGun` (2) or `bombGun` (3). None of the 13
  countermeasure launcher files has any of the three keys, so `+548 = 0`.
- `+641` has no writer besides the constructor: 0.
- The launcher files give, for all 13: `shotFreq` 100, `bullets` 90, `cannon` false,
  `bUseHookAsRel` true, `recoilMultiplier` 0; 12 of 13: `shotFreqRndK` 0, `reloadTime`
  48, `bulletsCluster` 1 (one has 0), `mass` 0 (one has 0.15); 11 of 13 are not belts.
  Corrected 2026-12-16: `shootingCharge` is present with value 0 in all 13 files (the
  catalogue used at first keeps a selection of keys). The start states are now loaded
  from the whole installed files, so admission sees 0, not the loader's default −1.

- `+4d8`: the loader stores 0xff (`141464270`) unless the mount lists
  `bulletSetAvailiable` values; no countermeasure mount does.
- `+3d0` (admission's obstruction pointer) is allocated only by `141448060` when the
  definition has `launchTime > 0` and `animLaunchTime > 0`; no countermeasure
  launcher has them, so it stays null and that test is skipped.
- Admission reads its owner inputs as: `owner+94 & 0x18020` (not all set for an
  aircraft, `0x8001`), `owner+58` compared with 1 (the unit simulated on this machine
  has bits 1 and 2 set), `params+1a` (`isBulletBelt`), `params+1b` (0 for aircraft),
  `params+4f8` (`shootingCharge`, −1), the group count `params+134 + 0xa0*group`.

## 4a. The gate and the selector's inputs (weapon controller `141489de0`)

Read from the instructions `14148be8a..14148bfab` and `14148c650..14148d5d1`:

- for trigger 14 the mask is bit 0 = channel 0 newly set, bit 1 = channel 1 newly
  set (`+80` clear then `+78`); `fire = pressed && (was == 0 || mask != 0)` and
  `owner+f69 & 0x20` clear;
- when it fires, the flare pass mask is `channel0_state & mask` and the chaff pass
  mask is `mask & ~1` when channel 1's state is set, else 0 (`14148c67b..14148c6a1`,
  `14148d4dc..14148d4f0`). This is `cm_countermeasure_effective_masks`;
- the gun list is the trigger's own list (`[[owner+10c0]+338]`, array `+150`, count
  `+158`); an empty list on the player's unit gives only the "no launchers" message;
- the salvo is the signed byte `FM+3628`, taken when positive. Its pending source
  `FM+4508` is written each input update by the controller from the shortcut byte
  `147b6f0db` (`140d6fe12`), which the countermeasure actions do not set; it is
  zeroed when the controller's weapon selector (`controller+cfe == 1`) holds a weapon
  whose type is not 14. With no salvo the limit is 1 release per pass, or the gun's
  `sizeSalvo` (2) when the gun is not `separate` and (`realisticGunnery` or
  `[147bbde80]+35 == 1`).

Open: what `[147bbde80]+35` is and its value in a session (it matters for the guns
that are not `separate`: 14 of the 253 common mounts); the two `+642` writers
(`1413ec9c0`, `1413ece40`, vtable slots `+18` and `+20`).

## 4b. The shot path as the game runs it (exploration, in work)

`tools/gun_explore.py` runs the game's constructor and then the per-gun update
`1413e34d0` in Unicorn on a gun with one pending request, skipping calls and logging
what is touched. What it has shown so far, each read from the instructions it reached:

- **Caller** (`140e4803f..140e4816f`): `update(gun, &a2, &a3, &a4, &a5, controller+2d0,
  dt, gate, time, &seed, flag, 1.0)`. `a3` holds doubles the update narrows to floats
  into `gun+690..698`; `a4` and `a5` are float triples read by the body. `gate` is
  `sample < owner+1030` with the per-weapon sample of `weapon_random.h`.
- **Update `1413e34d0`**: returns at once unless `flag` or `gun+5b9`; subtracts `dt`
  from `gun+8d0`; calls the status refresh; sets `gun+8cc` from the world time speed;
  cools `gun+314` by gameparams `tankGunTemperature.x * dt` (floor 0); reads
  gameparams `fieldRepairValue`. Globals: world `147bbe898` (`+1d4`), settings
  `147bbde80` (`+1b`, `+373`), gameparams `147bc0780`.
- **Deadline event**: when `time - dt <= gun+648 <= time` it allocates a 16-byte
  delayed call (vtable `146cd4e30`, the owner's entity id; source line "gun.cpp(1461)")
  and queues it at `148039368` (`1430d6670`). What that call does when the queue
  runs it is still to be followed.
- It then calls the damage getter `14144d6d0` twice, `14166e130`, `14144ee60` and the
  body `1413e6310`.
- **Body `1413e6310`**: for an aircraft owner it reads a float at `[owner+10a8]+cdc`
  (default 1.0 without an owner); returns unless `time >= gun+648`; skips the shot
  when `gun+328` is set or `gun+329` is clear; reads `owner+f90`, `owner+1098`,
  `params+24/+25`, the seed, `147bc86d3`; calls `14144d6d0` and `1404ecc60`
  (`out, a2, a3, scale`).
- **Ammunition entry** (`1413e71b5..1413e7285`): in the selected group
  (`params+b0 + 0xa0*group`) the entry index is `sequence(+88) % max(count(+0), 1)`;
  entries are 8-byte pointers inline at `+8` (a separate array from 9 entries on);
  an entry is `{base id, override id}` and the override is used unless it is −1.
  The id selects a property record in the registry `147bac950` (`147bac9b8` for a
  negative id): chunk `(id & 0x7fffffff) >> 27`, index `id & 0x7ffffff`, chunk size
  `0x80 << chunk`, bound `+60`.
- With a property record: `1413df650` (vtable `+a8`), then the release is sent:
  `140fccd30(owner, gun, a8, time, &frame, &velocity, seed*, token, result, float, 0, 0)`
  with `token = group << 4 | entry & 15`. When the record's `+160` is non-null and
  gameparams `+245c` (`syncGunRocketLaunch`) is set, the body returns after sending;
  otherwise it calls the shot `1413e7ba0(gun, &frame, &velocity, scale, time, dt, a8,
  float, gate, flag, seed*)` itself (`recovery-rng-and-mass.md` section 2).
- **The release chain, as run** (every link reached under emulation):
  1. `140fccd30` calls `14102d3c0(owner, record)`;
  2. `14102d3c0` copies the record into a launch packet and calls the gun's virtual
     `+90` (`1413dee60`), which sets the selected group from the packet's token and
     calls the gate;
  3. gate `141448850(gun, packet)`: with `owner+58 & 4` set and `gun+529` clear it
     needs the handler `gun+530` and either virtual `+d0(gun, 1)` (`1413de930`) true or
     packet `+68` set; then it jumps to the dispatcher with the handler;
  4. dispatcher `1414377e0`: handler `+20` (`14143bec0`, the record builder), the
     owner's virtual `+408` (`141000670`, which runs the factory through handler
     `+30`), handler `+28` (`14143bee0`, the event), `1405ee490` (registration),
     `143386740` (release of the wrapper).
  The handler is the object the loader stores at `gun+530` from `141437680`; for a
  countermeasure it is the Rocket builder, vtable `146d9ebc8`.
- In the shot routine, for reference: `gun+914 == 1` calls the light beam
  `1413eb690`; `gun+978 == 1` (set only by `1413f00d0`) runs the muzzle-effect calls
  `140c0e6b0` and `14154a7d0`; the generic bullet path uses `1413dfd80`. None of these
  is how a dispenser's decoy is created; that is the chain above.

Reproduce: `tools/gun_explore.py` with the arguments kept in
`outputs/seeker-cm-recovery/gun-explore-args.json`, plus
`--trace 140fccd30,14102d3c0,1413dee60,141448850,1414377e0 --execute 1413de930`.

Next: bind the checked record builder, factory and notification components at the
dispatcher's calls, follow the notification into the shot routine's tail, then lower
the routines.

## 4c. A whole release, with the game's loaded records (2026-12-15)

`1414cffc0(controller+2d0, trigger, kind, weapon index, ids, 3, gun)` registers the gun: it
fills the flat gun array and the per-trigger table and writes `gun+10` = trigger, `+14`, `+18` =
weapon index, `+1c` = flat index. Without it the owner's `+408` rejects the launch.

The bullet id of an ammunition entry is one id into parallel registries: Rocket properties
`147bac950`, geometry `147ba33c0`, mass `147ba34f0`.

With the registration and the real property, geometry and mass records (`gun_explore.py
--register 10,2 --create --real N`), one update runs the full chain: record, factory
(allocation, constructor, property binding), setup, event, shot tail. Observed: group count
10 to 9, sequence 0 to 1, pending and queue 1 to 0, last-shot time set, a Rocket object
with vtable `146d9b1c0` and kind 3 created, five shared random steps. The synchronized
count stays, because its decrement is in the notification, which the event delivers; event
delivery is still a service that answers nothing.

For countermeasures the property record's `+160` is null, so the body always calls the shot
routine itself (`recovery-rng-and-mass.md` section 2, correction).

## 4d. Values that decide launch direction and lifetime (2026-12-16)

- `[147bbde80]+0x35` is the realistic-gunnery switch of the difficulty settings. Inferred,
  not read from a writer: six consecutive floats `+0x74..+0x88` are used as scatter factors
  by vehicle kind in exactly the order of gameparams `bulletDeltaMultiplier`, `..Vert`,
  `..Air`, `..AirVert`, `..Tank`, `..TankVert`; `+0x35` scales rocket lifetime by
  `rocketArcadeTimeLifeMult` when clear and is the twin of the per-gun `realisticGunnery`.
  Presets: 0 in arcade, 1 in realistic and simulator. The core uses 1. The lifetime factor
  is 1.0 in the current gameparams anyway, so the switch only matters for `sizeSalvo` on
  guns that are not `separate` (14 of 253 mounts, two rounds per release).
- Scatter (`1413e1110`, `1437d95c0`): angle from the entry's `maxDeltaAngle` if positive,
  else the launcher's, which is 0.1 degrees in all 13 files. The entry reads the key from
  the `bullet` block (`1413ee974`), where no countermeasure has it; the 25 and 5 degrees in
  the files belong to the nested `rocket` block and are not used here. Times the setting
  above (1.0), the gun's `spread` (1.0) and the owner's factors `+0x18a0/+0x18a4` (1.0
  without modifications, `14049019e`).
- Update arguments (`140e4803f..140e4816f`): previous pose FM`+1580`, current pose `+1558`
  (each 40 bytes: position f64x3, attitude f32x4), previous velocity `+68`, current
  velocity `+15b0`, both narrowed to floats. The record also takes the body rates, from
  `+15e0` or `+8870` depending on `+a0bf` bit 0 and `+8308`. `+8870` is `+15e0` plus an extra term from
  `143189870`; the core uses `+15e0` for both (open: when the term is not zero).
  In the flight-model port (2.59.0.92) `+15e0` was checked against the change of attitude
  over a tick: equal to the body rate with the sign turned, to two digits.
- Mount frame: the loader's last store puts the mount's emitter frame in both gun `+98` and
  `+c8` (`14146a158`, `141464518`).

## 4e. Calls the core answers itself (2026-12-16)

| Call | Answer | Why |
| --- | --- | --- |
| allocator slot `+18`, `146c07c2c` | zeroed block; freed decoys are reused | memory |
| `1431017f0` | runs `141000790` on the owner at once | event `on_shell_launched`, synchronous |
| `1405ee490`, `1405eeaf0`, `1405ee9f0` | decoy enters or leaves the scene list | component storage |
| `140fba740` | −1e10, flag 0 | no water (`current-cm-collision.md`) |
| `1403b93b0` / `1403b5cf0` / `1403b63a0` | 1.0 / −1 / false | `ammo_stowage` component; an aircraft has none. These are the functions' own answers without it |
| `1403b7cd0`, `1403b82c0` | 0 | weapon damage components, intact |
| `14031c2e0` | nothing | collision query; a countermeasure's contact has no effect on it |
| `1430d6670` | nothing | at the deadline, queues message `404a1fd4` to the entity (weapon state changed) |
| `141017bb0`, `1430cbd30`, `1430d45a0`, owner slot `+300` | nothing | shot messages and script events; `141017bb0` writes owner `+189c` only |
| `14166db30`, `14166e130`, `141663630`, `140fdea70` | nothing | shot effects and sound, recoil (multiplier 0); gun fields `+54c`, `+664`, `+668`, `+8d0` are read by effect code only |
| `141c67480`, `141c67540`, `141416f00`, `14143d510` | nothing | trail effect objects, light, parachute (none) |
| `1430e72a0`, `144103ae0`, `143386740`, `141110570` | nothing | profiler, log, wrapper release, owner lookup (a countermeasure's `+84` is 0, so its frame takes the same path with or without the owner) |

Any other call stops the run with its address.

## 5. Status

Working notes; nothing here is a checklist row. The fields of section 1 are settled.
Section 4's remaining items are the next work.
