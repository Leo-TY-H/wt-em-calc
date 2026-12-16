# Countermeasure loadout: preset assembly, gun order, ammunition rows and counts

Continuation of the stopped recovery (rows CM-01 and CM-02 of MECHANICS-RECOVERY.md).
Authority: aces.exe 2.61.0.69, SHA256 `fe6c093c…f821d6`, installed data 2.61.0.71.
Method: original instructions (Capstone) and Ghidra 11.0.3 decompiler exports of the
functions named below, read against each other. No fitting, no captures.
This document supersedes the "UNVERIFIED" notes on selection in `current-cm-loadout.md`
and `current-countermeasure-loading.md`; their grouping/normalizer text needs the
scope correction in the section "Normalizer scope".

## 1. What the game is given (scenario state)

A unit is created from a spawn block. Two parts of it decide the weapons:

- `weapons` — the weapon preset name. `1412d0ff0` (reset to default) writes
  `"<unit>_default"` and removes the six ammunition rows.
- Six ammunition rows, keys `bulletsWeapon%i`, `bullets%i`, `bulletsCount%i`, i = 0..5.
  Reader `140cd53b0` (also `141198100`, `14128b8a0`, `1412bc020`, `1406bda80`, which
  allocates 0x90 bytes = 6 rows of 0x18) fills the unit creation parameters:
  vector at params `+0x190..+0x198`, row = `{+0 weapon name, +8 bullet (modification)
  name, +0x10 u16 count, +0x13 flags}`. Missing keys give empty names and count 0.

These are the player's choices (hangar weapon preset, countermeasure "belts" and their
counts). The executable does not invent them. They must be explicit inputs of the
simulator; the game's own default is `"<unit>_default"` with six empty rows.

## 2. Preset assembly — `140fed990`

Input: unit block, preset name, creation parameters. Strings resolved from the image.

1. `WeaponSlots` (or the file named by `WeaponSlotsBlk`) and `WeaponPilons` are fetched
   with `14047c0b0` (the file wins over an inline block, with a log line).
2. Custom slot selection carried in the creation parameters (`+0xbc/+0xbe` counts of the
   block at `+0xb0`) or the preset name `custom` (uid lookup `140969d20`) use the stored
   selection block. Otherwise the preset is the child of the unit's `weapon_presets`
   whose `name` equals the preset name; `140fe9760` loads the file named by its `blk`
   (errors: "No blk link specified…", "No name specified…", "Weapon preset '%s' not found").
3. `140feee80` copies the unit's `sensors`, `counterMeasures` and
   `ActiveProtectionSystem` blocks to the output.
4. `140fe9c50` **appends** every child of the unit's `commonWeapons` to the selection
   (`1430a9eb0` per child, in order) and copies the listed scalar keys
   (`targetingPodIdx`, `smokeScreen*`, `maxMissileSalvoTimeInterval`, …).
   So the selection is: preset file children first, common weapons after them.
5. `140feb3a0` resolves the selection against `WeaponSlots`:
   - every selection child carries `slot` and `preset`; a bit set (255 bits, `1402290c0`)
     makes the **first** child naming a slot win, later ones for that slot are skipped;
   - `140fecbf0`: the slot is the first `WeaponSlot` whose `index` equals `slot`; its
     `tier` (default −1) is read; the preset is the first `WeaponPreset` child whose
     `name` equals `preset`; no match skips the child;
   - each `Weapon` child of that preset gives a 0x18-byte record
     `{order, slot, tier, weapon}`; `order` = the weapon's `order`, default the
     preset's `order`, default −1;
   - `140fe9fb0` then merges that preset's own settings blocks;
   - after all children the records are sorted by `order` with `14102c770`, a merge
     sort with an insertion pass (`cmp r9d,[…-0x18]; jge`) — signed, ascending,
     **stable**; each record is appended to the output as a `Weapon` block with `tier`
     and `slot` written into it.
6. A global ban table (`world+0x1d40`, by weapon `type`) may remove entries afterwards.
   Not a countermeasure mechanism.

The `WeaponPilons` branch (`maxCntPerPilon`, `gunner%d`, `emitterGenRange`) needs a
non-empty pylon block and rows with counts; no supported aircraft has `WeaponPilons`.

## 3. Instantiation order and the gun array

`1414aa8b0` walks the children of the assembled block by index (`LAB_1414ad71b`:
index + 1 until the child count) and calls the weapon loader `14145ed70` once per
weapon (single call site `1414b1462`). The loader registers the new gun with
`1414cffc0(controller+0x2d0, trigger, …, gun)`: the flat array at `+0x38` of that
structure (controller `+0x308`, count `+0x318`) is kept **grouped by trigger**: the
insert position is the sum of the per-trigger counts (table `+0x68`, 0x18-byte
entries, count at `+8`) of triggers 0..trigger. A new gun therefore goes behind every
gun already loaded with the same or a lower trigger.

Consequences used later:

- Countermeasure guns (trigger 14) are contiguous and keep the order of their `Weapon`
  blocks in the assembled list. The paired dispenser selector walks them in that order.
- The flat index of a countermeasure gun = (number of guns with trigger < 14 in the
  chosen preset) + its position among the countermeasure guns. The per-weapon update
  seed uses that index, so the weapon preset is part of the replay state.

### Fleet result (tool `tools/cm_assembly.py`, 96 aircraft, common weapons only)

No `order` key exists in any common preset (all records −1), so the order is the
authored order. 253 countermeasure guns: 46 aircraft with 2, 27 with 4, 14 with 1,
5 with 6, 3 with 3, `mirage_4000` with none in the common weapons (its dispensers come
with an optional preset). All 253 have `bulletsCartridge` 1 (key absent or 1) and
`external` true; 239 have `separate` true, 14 false. Presets that add pods (BOL rails
and others) add further countermeasure guns in front of the common ones (their slot
children come first in the selection); they are scenario state, not a fixed inventory.
Output: `outputs/seeker-cm-recovery/cm-assembly-common.jsonl`.

## 4. Ammunition groups for one gun — loop in `14145ed70`

Per gun: capacity `params+0x9c` = mount `bullets` if > 0, else the launcher file's
value. `R` = remaining capacity, starts at the capacity. `mask` = bits of the mount's
repeated `bulletSetAvailiable` values, default all sets. `cart` = `bulletsCartridge`
read as mount value, default the set block's, default the launcher's, default 1.
`anyQty` = some row with a non-empty weapon or bullet name has a non-zero count.
`p1b` = `params+0x1b` = both bits 0x18000 of unit `+0x94` set. Set index `k` starts at 0.

For each pass:

1. Row search (unit block pointer `+0x10a0` non-null, the one `1410abe00` reads the
   modifications from; launcher is not a belt): from row `k`
   take the first row whose weapon name is empty or equals this launcher's name
   (`strcmp`); none ends the loop. With `p1b` the row is simply `k`.
2. Bullet name of the row empty → the set is the launcher file itself (its `bullet`
   children). Otherwise the modification's effects are resolved with `1410abe00`
   (vehicle effects win over global) and the set block is the launcher's child named
   by `bulletMod`, else `additiveBulletMod` (`1402e0620`). A name found only in another
   weapon of the collection skips the row; a name found nowhere logs
   "Cannot find modification block…" and ends the loop.
3. Requested count: 0 if the set's bit is clear in `mask`; else `R` when
   `!(p1b | anyQty)`; else `row.count × cart × ratio`.
4. A group record (0xa0 bytes, array `params+0xb0`, count `params+0xa8`) is opened;
   up to eight `bullet` children become its pattern entries (properties by name
   `<base>^<set>^<index>`, registry `147b749f0`).
5. Count, first pattern entry only (`141466ba0`): if `R < 0` the count is 0; a belt
   takes `R`; else `avail = R` rounded down to a multiple of `cart` when `R > cart`,
   `c = requested` (for `replicas > 1`: requested / replicas rounded up to a multiple
   of `cart`), `c = min(c, avail)`; `R = max(R − c, 0)`. A zero count with `p1b` set
   may become −1 (unlimited) under the listed owner conditions; without `p1b` it stays 0.
   The count is written to group `+0x80` and `+0x84`.
6. Leftover rule (`141466e99`): only when the group received less than requested and
   `R > 0`, i.e. when a partial cartridge is left: an empty group takes the leftover,
   otherwise a further group is opened for it unless this is the last row.
7. Next pass: `k + 1`; stop when there is no further row, when the next row names
   another weapon, or when the next row's count is 0.

### Normalizer scope (correction)

`1414a9450` (cartridge counts and their greatest common divisor per modification name)
is called behind the test at `1414ad529` only when unit `+0xf68` ("lowRateUnitFlags") has a bit of
`0x378000` or the unit kind is 3 or 5. The bits come from the experience-class table
`1472dc1b0` (set by `140fe67c0`): `0x8000` torpedo boat, `0x10000` gun boat, `0x20000`
torpedo gun boat, `0x80000` destroyer, `0x100000` ferry barge. `exp_fighter` is `0x8`,
`exp_assault` `0x40`, `exp_bomber` `0x10`; aircraft are kind 0. For every supported
aircraft the table is therefore empty and the loader receives the static default row
`147bcb4b8` (`ratio` at `+0x10` = 1; initialised next to the call). **ratio = 1 for
aircraft.** The ratio arithmetic of `cm_loadout_groups.h` is a ship mechanism.

### What this gives for the supported fleet

All countermeasure mounts have `cart` = 1, so step 6 never fires and counts are plain:

- no rows (game default): one group per gun, the launcher's default `bullet` list,
  count = capacity. For the split launchers that is flares only.
- rows `(launcher, "", a)` and `(launcher, <chaff modification>, b)`: every gun using
  that launcher file gets `min(a, capacity)` of the default set and
  `min(b, capacity − first)` of the second. The row count is **per gun**, not a total
  over the aircraft. Capacity not asked for stays empty.
- a row naming a different launcher file ends the passes for this gun; rows are
  consumed in order, so rows of one launcher must be adjacent.

The synchronized count `gun+0x2c0` still starts at the capacity (`14146a16d`), as
recorded in `current-cm-loadout.md`; it is the mass getter's input, not the stock.

## 5. Inputs that stay explicit

- `world+0x480` (`147bbe898`): with value 1 an absent `additiveBulletMod` defaults to
  the modification's own name and the name is kept for the group; otherwise the
  default is null. Both arms are in the loop; the value is a session option.
- `p1b` (unit `+0x94` bits 0x18000) and the unlimited-ammunition owner conditions
  (`unit+0x1542`, `unit+0xf98` state 6/7/8, `world+0xf3`).
- `replicas` (argument 20 of the loader), 1 for the ordinary single-emitter mounts.

## 6. Status

- CM-01 (effective loadout, presets, options): **RECOVERED**. The effective inventory
  is a function of the vehicle block, the preset name and the six rows; assembly,
  ordering and instantiation are documented above. "Fully upgraded" selects which
  modifications may be named in rows; it does not add pods.
- CM-02 (counts, cartridge, normalization, consumption): **RECOVERED**. Group counts
  per section 4; normalization does not apply to aircraft; the synchronous decrement
  of the synchronized count is in `current-cm-recovery.md`.

The hangar scripts that turn a slider position into rows are in `recovery-cm-slider.md`.
Not claimed: any numerical port. `cm_loadout_count.h` and `cm_loadout_groups.h` remain drafts.
