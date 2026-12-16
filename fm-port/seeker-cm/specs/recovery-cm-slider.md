# The hangar's flare and chaff slider

Leo chose the game's slider on 2026-12-15 ("use finer slider as in game"). Authority: the
installed scripts of `gui.vromfs.bin` 2.61.0.71, `scripts/weaponry/`: `bulletsinfo.nut`,
`unitbulletsgroup.nut`, `unitbulletsmanager.nut`, `weaponryvisual.nut`, `weaponryactions.nut`,
`unitweaponshandler.nut`; and the loader rules of `recovery-cm-loadout-selection.md` section 4.
This closes the point that document left open (how a slider position becomes rows).

## Rules

1. **One slider per launcher file.** Guns that use the same file are merged and only
   counted (`findIdenticalWeaponIdx`). A jet with two dispenser types has two sliders.
2. **Range** 0 to the capacity of the **first** gun with that file (`info.total`), in
   steps of one. A step changes one round in every dispenser of that launcher.
3. **Pair.** With exactly two sets (default flares, one chaff modification) on a launcher
   that is not a belt, the two halves are linked: flares `x`, chaff `max - x`
   (`isPairBulletsGroup`, `changeBulletsCount`). The load is always complete.
4. **Default** (no saved value): `max / 2` rounded down for the first half, the rest for
   the second (`validateBulletsCount`). So the hangar's default is half and half. The
   flares-only load recorded earlier is the engine's behaviour with no rows at all.
5. **Text** `guns * x / guns * (max - x)` (`getPairSliderBulletsCountText`).
6. **Handed to the engine** (`updateBulletCountOptions`): the launcher's name, the set's
   modification name ("" for the default) and `x` or `max - x`. The count is per
   dispenser. The loader gives each dispenser `min(x, capacity)` of the first set, then
   what still fits of the second.

## Consequence on four jets

The Gripens carry dispensers of unequal size on one slider (`saab_jas39c`,
`saab_jas39c_south_africa`, `saab_jas39d`: 20, 20, 20, 20, 6, 6; `saab_jas39e`: 40, 40, 6, 6).
At the default on the JAS 39C each small dispenser is asked for 10 flares and 10 chaff and,
having room for 6, loads 6 flares and no chaff. The hangar's text says 60 / 60; what is
loaded is 52 flares and 40 chaff. The simulator loads what the engine loads and should
show the loaded numbers.

## Fleet (`tools/cm_sliders.py`, common weapons, no optional pods)

96 jets: 84 have one or two working sliders (108 in all). Eleven killstreak variants use
"with_chaff" launchers with a fixed alternating flare and chaff pattern and no slider.
`mirage_4000` has no dispenser in its common weapons. Table: `deliver/stage2/cm_sliders.json`.

## Port

`core/cm_slider.h` (`slider_default`, `slider_clamp`, `slider_load`) uses the checked count
block `cm_loadout_count.h`. Run over every slider position of the fleet (7,601 dispenser
loads): counts follow rule 6 and every dispenser is full. The script rules were read, not
executed. Not traced: the native store behind `get_unit_option` for a saved value.
