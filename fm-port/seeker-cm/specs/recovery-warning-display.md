# Warning displays in third-person view: radar warning receiver and missile approach warner

Authority: installed `aces.exe` 2.61.0.69 (SHA256 `fe6c093c...f821d6`) and the game's
own interface scripts in `gui.vromfs.bin` 2.61.0.71. Continuation of the stopped
recovery, row WARN-01, on Leo's instruction of 2026-12-13 ("first finish rwr display in
third person view", "as well as maws"). It completes `recovery-warnings.md`, which
holds the detectors themselves.

Nothing here is ported or executed. It is a reading of the game code and scripts.

## 1. What draws the third-person display

The aircraft HUD (`reactivegui/aircrafthud.nut`) places `twsElement`
(`airhudcomponents.nut`) at a fixed size of 28 % by 50 % of the screen height. In this
build `twsElement` draws through **`twsDas`**, the daScript canvas `reactivegui/tws.das`
(`draw_hud`), not through the older `tws.nut` component. The per-aircraft cockpit
panels (`reactivegui/planerwrs/*.nut`) are multi-function-display pages and are not used
in third-person view.

`tws.das` reads everything from the native HUD object (`get_cur_hud()`, module
`TwsHud`):

| Script name | Native source (HUD state object `[147bcbb50]`, HUD `r13`) |
| --- | --- |
| `hud.rwrTargets` | vector `r13+0x4b0`, count `+0x4c0`, 0x28 bytes a row |
| `hud.mlwsTargets` | vector `r13+0x4c8` |
| `hud.lwsTargets` | vector `r13+0x4e0` |
| `hud.dircmTurrets` | vector `r13+0x4f8` |
| `hud.rwrTargetsPresence` | vector `r13+0x510`, count `+0x520`, 12 bytes a light |
| `hud.rwrTargetVisibility.targetShow` | byte vector `r13+0x528`, count `+0x538` |
| `hud.rwrHudProperties` | direction and presence maps loaded from the receiver file (the same rules as `rwrsetting.nut`) |
| `is_rwr_hud_visible()` | `+0x4e20` (`twsIsRwrHudVisibleUpdate`) |
| `is_tws_hud_visible()` | `+0x4eb0` (`twsIsMlwsLwsHudVisibleUpdate`) |
| `get_rwr_signal_hold_time_inv()` | `+0x4e50` |
| `get_rwr_new_target_hold_time_inv()` | `+0x4e80` |
| `get_mlws_lws_signal_hold_time_inv()` | `+0x4ee0` |
| (script state) `LastTargetAge`, `IsTwsActivated`, `IsTwsDamaged`, `CurrentTime`, `CollapsedIcon` | `+0x4f10`, `+0x4f40`, `+0x4f70`, `+0x4fa0`, `+0x4fd0` |

Row (`RwrHudTarget`, 0x28 bytes): `dirX +0`, `dirY +4`, `age0 +8`, `age +0xc`,
`enemy +0x10`, `track +0x11`, `launch +0x12`, `sector +0x14`, `groupId +0x18`,
`rangeRel +0x1c`, `priority +0x20`, `elev +0x24`.

## 2. Publication — HUD update `14184a660`

Runs once per rendered frame for the viewed aircraft.

1. **Off branch.** When the unit's warning-sensor list is empty (`unit+0x11a8 == 0`) or
   the view type `controller+0x470` is `0x13`, the visibility flags are cleared.
2. `clearMlwsTargets`, `clearLwsTargets`, `clearRwrTargets`.
3. First pass over the list `unit+0x11a0` (count `+0x11a8`), by sensor kind (virtual
   `+8`: 1 receiver, 2 missile warner, 3 laser warner). Records are 68 bytes at
   `sensor+0x44`, count `sensor+0x40`:
   - `LastTargetAge` = the smallest `now − last time` over all records of all kinds
     (2.1e9 when none or when the unit is not a live aircraft);
   - `RwrSignalHoldTimeInv` = smallest `1 / signalHoldTime` (`+0x444`) over receivers;
   - `RwrNewTargetHoldTimeInv` = smallest `1 / newTargetHoldTime` (`+0x44c`) over
     receivers; the loader default for the time is 4.7e-10, so an unset key gives 2.1e9
     and the script's "new target" ring (needs a value below 10) never shows;
   - `MlwsLwsSignalHoldTimeInv` = smallest `1 / signalHoldTime` over missile and laser
     warners;
   - `IsTwsDamaged` = any sensor's disabled byte `+0x34`;
   - `IsTwsActivated` = `LastTargetAge < lastTargetAgeDisplayTws` (game parameter
     `world+0x2cb0`, default **5.0 s**, not set in the installed files);
   - `CollapsedIcon` = game option byte `world+0x2c74`.
4. **Visibility.** `show` is 1 in every view except the cockpit camera (camera kind 2
   with sub-mode 0, or view type `0xe` with the gunner-sight case). There it is
   `not (the cockpit has its own receiver page, 1416371a0(unit+0x31a0, 6)) or option
   +0x385`. So in third-person view:
   - `IsRwrHudVisible` = the aircraft has a receiver;
   - `IsMlwsLwsHudVisible` = the aircraft has a missile or laser warner.
5. `CurrentTime` = time rounded to 0.25 s (used only by the older script; `tws.das`
   blinks on the exact time).
6. Second pass, rows: for a receiver `1418b7270(properties, records, priority index
   sensor+0x488, "updateRwrTarget", now, r13+0x4b0)`; for a missile warner the same call
   with priority −1, `"updateMlwsTarget"` and `r13+0x4c8`; for a laser warner (when
   enabled) `"updateLwsTarget"` and `r13+0x4e0`.
7. Presence lights (receiver only, after its rows): section 4.
8. `updateRwrTargetShow` (`1418b8590`) sends the `targetShow` bytes to the script side.

### Row builder `1418b7270`

Receiver records in the property block (`+0x18` count, `+0x1c`, 0x20 bytes each):
orientation quaternion from `azimuth`, `elevation`; `+0x10` half azimuth width in
radians; `+0x14`, `+0x18` the tangents of half the azimuth and elevation widths;
`+0x1c` **`angleFinder`**; `+0x1d` **`indicate`** (default true).

Gate: nothing is published unless some receiver is an angle finder or has a tangent
`+0x14` above 0 or below −0.1 (that is, anything except a width within about 11° of a
full circle).

For every record, in stored order:

1. `elev`: over the receivers that see the emitter (record bit mask) and do **not**
   indicate, the vertical component of the record's body direction (angle finder) or
   of the receiver's own axis.
2. One row for every receiver that sees the emitter and **does** indicate:
   - direction `d` = the record's body direction (angle finder) or the receiver's own
     axis (forward axis of its quaternion);
   - `dirX = −d.z / h`, `dirY = −d.x / h` with `h = sqrt(d.x² + d.z²)`; a vertical `d`
     gives (0, −1). Body axes: x forward, y up, z left. The mark is a unit direction
     in the aircraft's own plane, nose up on the display; it turns and rolls with the
     aircraft;
   - `sector` = record half width `+0x38` in degrees when the game parameter
     `tws/showReceierSector` is true (it is), else 0. Both detectors store there the
     receiver's half azimuth width for a receiver that is **not** an angle finder and 0
     for an angle finder, so an angle-finding receiver never draws a band;
   - `age0 = now − creation time`, `age = now − last time`;
   - `enemy`, `track`, `launch` = record bytes `+0x34`, `+0x2c`, `+0x2d`;
   - `groupId` = record `+0x30`, `rangeRel` = record `+0x28`;
   - `priority` = this record is the sensor's priority record.

Record layout (68 bytes, both detectors): identity `+0`, receiver bits `+4`, creation
time `+8`, last time `+0xc`, body direction `+0x10`, display direction `+0x1c`, range
fraction `+0x28`, track `+0x2c`, launch `+0x2d`, group id `+0x30`, enemy `+0x34`,
half width `+0x38`, row value `+0x3c`, flag word `+0x40`.

Missile warner records carry track = launch = 1, group −1, and `enemy` = (missile
virtual `+0x20` equals owner virtual `+0x30`), forced true by global `147b2626c`. The
"same side" wording in `recovery-warnings.md` §2 had the sense reversed; the display
treats the byte as hostile.

## 3. What `tws.das` draws

Canvas units: the element's shorter side is 1. Outer circle radius 0.5; the receiver
ring is the inner 0.75 of it. `fade(age, inv) = max(0, 1 − min(age × inv, 1))`.
Two blinkers on the game clock `t`: `blink4 = 0 if int(4 t) is even else 1` (2 Hz) and
`blink10 = floor(sin(10 t) + 0.5)` (on for about two thirds of a 0.63 s period).

**Frame.** The outer circle with 30° ticks is drawn (dimly filled) when a missile or
laser warner is fitted. The inner circle with ticks is drawn when a receiver is fitted,
filled only if the outer one is not. A small centre cross is always drawn; a centre
ring is drawn at the largest fade among all rows.

**Receiver rows.** For each row:

- opacity = `fade(age, RwrSignalHoldTimeInv)` × (`blink4` if `launch`) × (0.2 if
  `targetShow[i]` is false);
- radius = 0.13 … (0.5 − margin) of the inner ring, linear in `rangeRel`;
- **symbol**: looked up through the receiver file's `targetsDirectionGroups`:
  a mapped group shows its text; an unmapped group in a file that has direction groups
  shows `?`; a group listed in `noTargetsDirectionGroup` shows nothing; a file with no
  direction groups shows three arcs opening toward the centre;
- friendly (`enemy` false): a short bar above the text, or a bar across the arcs;
- `sector > 2`: a 35-pixel arc band of ± `sector` degrees at the row's radius, at the
  row's opacity squared (doubled for the priority row);
- `track` or `launch`: a dashed line from the centre ring to the symbol;
- new row (`age0 × RwrNewTargetHoldTimeInv < 1`, and that value below 10): a ring
  round the symbol;
- priority row: double line width, and a half ring at the centre, upper half for
  `elev > 0.1`, lower half for `elev < −0.1`.

**Receiver state box**, above the circle, centre: with `tMin` the smallest age among
rows with `track` or `launch`, it shows at `fade(tMin, inv)`; the text is the launch
text (`hud/rwr_launch`) and blinks at `blink4` while any `launch` row has
`age × inv < 1`, else the track text (`hud/rwr_track`).

**Presence lights**, below the circle, three to a row: one box for each
`targetsPresenceGroups` entry, at opacity 0.1 when absent, else
`max(0.1, fade(age, inv))`; double border when the priority row feeds it.

**Missile warner rows.** For each row: opacity = `fade(age, MlwsLwsSignalHoldTimeInv)`
× `blink10`; a small missile outline at radius 0.1 … 0.45 of the outer circle, linear
in `rangeRel`, pointing inward along the row direction; a circle round it when
friendly; with `sector > 2` an arc band of ± `sector` degrees in the outer ring at a
quarter of the opacity.

**Missile state box**, above the circle, right: text `hud/mlws_missile`, at
`fade(smallest age, inv)` × `blink4`, hidden below 0.01. The laser box is the same on
the left with `hud/lws_laser`. A "jam" box blinks above the missile box while a
directed infrared jammer turret is fitted.

**Whole element.** `airhudcomponents.nut`: with `IsTwsActivated` (a detection in the
last 5 s) or the collapse option off, the full element is drawn when a receiver or a
warner is fitted; otherwise only a small standby icon. The element is tinted with the
alert colour while `IsTwsDamaged`.

## 4. Presence lights — `1418578f7…141857c05`

For every row, the list of lights is the receiver file's `targetsPresenceGroups` map
for the row's group, or the `default` lights when the group is out of range. A light
is fed when: a search row and the light's `search` flag; a `track` row and its `track`
flag; and, for a `launch` row, additionally its `launch` flag. A fed light takes the
smallest age and becomes priority if the row is. This equals the script
`updateRwrTarget` in `twsstate.nut`.

## 5. Installed values

Receivers on the 96 aircraft (30 files): `targetHoldTime` 5 s (28 files, 1 s in two),
`signalHoldTime` 5 s (28; default 0.5 s in two), `newTargetHoldTime` 3 s (26), 2 s (2),
unset (2), `targetTracking` true in 28, `trackedTargetsMax` 12 in 25, a range finder in
all with `targetRange` 5 to 50 km in 27, `detectTracking` true, `detectLaunch` false at
sensor level (the type rows can still allow it). Most have two angle-finding receivers,
front and rear, 180° wide.

Missile warners (7 files): `signalHoldTime` 3 s (6), 2 s (1); `range` 5 km (4), 15 km
(2), 7 km (1); two angle-finding receivers; no range finder, so `rangeRel` is 1 and the
missile mark sits at 0.45 of the outer circle. With the zero record timeout of
`recovery-warnings.md` §2 a row lives for one scan (0.1 s), so its age stays below
0.1 s while the missile is seen and the mark is steady apart from the blink; when the
missile is lost the rows are cleared at once and the box and mark vanish, they do not
fade.

Game parameters (`config/gameplay`): `tws/showReceierSector` true, `detectOwnWeapon`
false, `detectFriendlies` true; `mlws/scanPeriod` 0.1.

## 6. Switches and signal classes

- The three receiver switch bytes `147b29484…86` are **never written**: no store and no
  pointer to them exists in the image. Their file values are fixed: use the receiver's
  own band mask = 1, hide unrecognised emitters = 1, apply friend-or-foe = 0.
- Signal class bits (static initialiser `1436568bc`, no `Rwr` block in the installed
  files): search `0x8000`, track `0x10000`, weapon radio command `0x20000`,
  illumination `0x40000` (and `0x80000`, `0x100000` at `14805f200/204`). Bits 0 to 14
  are frequency bands.
- **A missile's own radar seeker** emits its band with the **track** bit
  (`145523700`, `1455261b0`) from activation on. To the receiver an active radar
  missile is a tracking radar; it is a track row, recognised through the receiver's
  type rows. A semi-active missile emits nothing.
- **The launcher's radar** (`1436ab0c0`): search or track class through the main
  transceiver; illumination class when its illumination is on (radar `+0x85a9`, or a
  separate illumination transmitter `+0x85b8`); weapon radio command class through
  transmitter `+0x85bc`. The launch level of `recovery-warnings.md` §4 is the
  illumination or radio command class, so a launch warning from a semi-active shot
  comes from the launcher's illumination, not from the missile.

## 7. Open

- The producer of the `targetShow` bytes (`r13+0x528`). It is not the HUD update; the
  bytes are only read there. With no entry every mark is drawn at full strength.
- The launcher radar's emitted signal level and the states in which it radiates each
  class (RAD-02). For the ideal illuminator this is an input to define with the port:
  which class the stand-in radiates and when.
- Warning sounds (`signalSoundHoldTime`, `signalSfxName`) were not traced.
- Cockpit display pages are outside this document.
