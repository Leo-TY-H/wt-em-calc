# Missile approach warning and the order of automatic release

Continuation of the stopped recovery (rows WARN-02 and WARN-03; WARN-01 is in its own
section at the end). Authority: aces.exe 2.61.0.69 (`fe6c093c…f821d6`), installed data
2.61.0.71. It completes `current-radar-warnings.md`; offsets below are relative to the
sensor's property interface (instance `+0x38`), which is the property object plus 8.

## 1. Loaded properties — `144054a80`

| Interface | Key | Rule |
| --- | --- | --- |
| `+0x4b8` | `targetSignatureType` | visual 0, radar 1, radarIntercept 2, optic 3, infraRed 4, passiveSonar 5, activeSonar 6, activeSonarIntercept 7; absent or unknown → 4 |
| `+0x8` | none | 1.0 |
| `+0xc` | `range`, with `rcs` or `emission` | radar type: `rcs / range⁴`; others: `emission / range²`, `emission` default 24034.5 (bits `46bbc501`) |
| `+0x10` | `band0`…`band31` | bit mask of the true bands; radar type takes the global `14805f15c` |
| `+0x4bc` | `rangeMax` | default `2 × range` |
| `+0x18`, records at `+0x1c` | `receivers` | per receiver: orientation quaternion, half azimuth width in radians `+0x2c`, tangents of half the azimuth and elevation widths (`+0x30`, `+0x34`), `angleFinder` flag `+0x38`, `indicate` flag `+0x39` (default true) |
| `+0x420` | `matchSector` | cosine used to merge a detection into an existing record |
| `+0x42c`, `+0x430`, `+0x434` | `targetRangeFinder`, `targetRange` | flag, near range, `1 / (far − near)` |
| `+0x43c` | none | record timeout; the factory `144055a60` zero-fills the object and no loader store exists, so it is **0** |
| `+0x440`, `+0x444` | `signalHoldTime` | default 0.5; its reciprocal |
| `+0x4c0`, `+0x4c4`, `+0x4c8` | `closureRateMin`, `targetClosureRateMin`, `angularRateMax` | as in the earlier specification |
| `+0x4cc` | `threatFlag` | bits of the interned flag names |

## 2. Detector — `144055b40(sensor, owner, previous time, now)`

1. Return when the sensor is disabled (`+0x34`).
2. Scan gate (`mlws.scanPeriod`, 0.1): `phase = 2⁻³² × period × (owner id × 0x9e3779b9 mod 2³²)`;
   a scan runs only when `floor((now − phase) / period)` exceeds the same value for the
   previous time. No random draw.
3. Owner position, velocity and attitude at `now` (owner virtual `+0x88`).
4. Candidates from `1405f90e0` (the projectile grid `147b9a290`, cell order as in
   `current-ir-world.md`); each passes the eligibility leaf `1405fe590`:
   - time since launch `shell+0x710` ≤ properties `+0x110`; then, for a shell without
     guidance properties (virtual `+0x1c0` false), the scalar of virtual `+0x120` must be
     ≥ shell `+0x378`; for one with them, the time must exceed properties `+0x114`;
   - launcher unit present and valid; the visibility/team/ownership filters of the
     query record (own shells, same team byte `unit+0x1010`, the two global overrides
     in `147bc8514`);
   - size: `max(max(caliber, length) / 2, cloud radius)²` ≥ the query's minimum.
5. For each candidate, in list order, with `r` = candidate − owner, `v` = relative
   velocity, `d² = |r|²`:
   - closure: `sign(closureRateMin)·closureRateMin²·d² ≤ sign(c)·c²` with `c = −v·r`
     (closing speed at least `closureRateMin`, compared as signed squares);
   - the same test with the candidate's own velocity and `targetClosureRateMin`;
   - `|v × r|² ≤ angularRateMax² · |v|² · d²` (the relative velocity points at the
     owner within the angle whose sine is `angularRateMax`);
   - signal: candidate virtual `+0x10` with the signature type, band mask and the
     direction to the owner in the candidate's frame; detected when
     `d² × (type == radar ? d² : 1) × (+0xc) < (+0x8) × signal`;
   - direction to the candidate in the owner's body frame, then for each receiver in
     order: inside when `|x| < az × z` and `y² < el² × (x² + z²)` in the receiver frame;
   - on the first receiver that sees it: the line-of-sight ray `1413d97b0` must be
     clear and the signal test must still hold, otherwise the candidate is dropped;
   - record choice: the **last** existing record with the same identity (candidate
     virtual `+0x18`) or with `dot(record direction, direction) > matchSector`;
     otherwise a new record, the oldest being dropped when 16 exist;
   - record (68 bytes): identity, receiver bit mask (one bit per receiver that sees
     it), creation time (new records only), last time = `now`, body direction,
     display direction (world direction for an angle-finding receiver, else the receiver
     boresight in the world), range fraction (1, or `clamp((d − near) × scale, 0, 1)`
     with the range finder), flags word `0x101`, −1, a hostile byte (candidate
     virtual `+0x20` equal to owner virtual `+0x30`, or true under global `147b2626c`;
     the display treats it as "enemy"), the receiver's half width `+0x2c` for a receiver
     that is not an angle finder and 0 for an angle finder, 0, and the threat flags.
6. Records older than the timeout are removed. With the timeout 0, every record not
   refreshed in this scan is removed at once: the receiver has no memory between scans.
7. `sensor+0x488` = the newest record time, or the sentinel `cefffeab` when none.

`144056e50` returns one record by identity for the consumers: owner position, a
direction-valid flag, the display direction, last time, age fraction
`clamp((now − last) / signalHoldTime, 0, 1)`, the type bit and the identity.

## 3. Timing and the automatic release (WARN-03)

`recovery-frame-order.md` gives the frame: input and schedulers, unit ticks, then the
sensor pass (`140f30f50`: `140388a70` starts the queued projectile traces, then the
sensor event runs the detectors). Hence:

- a detection made in frame N sets `sensor+0x488` after that frame's scheduler ran;
- the scheduler `140d6c080` (frame N+1 and later, each frame with its `dt`) sees
  `now − (+0x488) < signalHoldTime` and steps the shared countdown as recovered in
  `current-radar-warnings.md`; an emit writes the pending command words;
- the next tick commits them and the weapon gate of `recovery-frame-order.md` §5 fires.

So the delay from a detection to the first automatic release is at least one frame plus
the wait for the next physics tick, and the programs keep emitting while the hold
(0.5 s after the last scan that saw the missile, or the resource's value) lasts.
`140e546a0`, listed earlier as a possible second caller of the scheduler, applies a
received state record and is not part of the recurring frame.

## 4. Radar warning receiver — `1440335f0` (WARN-01, native part)

For this class the property interface offsets equal the loader's (`14402fc70`).

Loaded keys: `receivers` (count `+0x18`, records `+0x1c`: orientation, `azimuthWidth`,
`elevationWidth`, `indicate`), `matchSector` `+0x420`, `detectTracking` `+0x424`,
`detectLaunch` `+0x425`, `targetTracking` `+0x426`, `targetSuperResolution` `+0x427`,
`trackedTargetsMax` `+0x428`, `targetRangeFinder` / `targetRange` `+0x42c…+0x434`,
`friendFoeId` `+0x438`, `targetHoldTime` `+0x43c`, `signalHoldTime` `+0x440` (reciprocal
`+0x444`), `signalSoundHoldTime` `+0x448`, `newTargetHoldTime` `+0x44c`, per-radar-type
rows `+0x450` (count `+0x458`; 0x28 bytes: three 12-byte triples for search / track /
launch = group id, value, threat-flag bits; `detectTracking` `+0x24`, `detectLaunch`
`+0x25`), group rows `+0x460` (count `+0x468`), `mandatoryRecognition` `+0x470`,
`priorityTargetSelection` `+0x471`, threat-flag words for search `+0x474`, track `+0x478`,
launch `+0x47c`, the per-group program map `+0x490` (count `+0x498`) and the default
programs `track` `+0x4a4`, `launch` `+0x4a8`.

Session switches: `Rwr.searchBandMask`, `trackBandMask`, `weaponRcBandMask`,
`illuminationBandMask` (`14805f1f0…fc`, loader `143653d70`); gameplay `detectFriendlies`
`147b29479`, `detectOwnWeapon` `147b2947a`, `unlimitedRwrFrequencyBandsMask` `147b2947c`,
`maxTargetAgeToTickMult` `147b29480` (2.0), `sensorsDetectDeadUnits` `147b26254`; player
options `rwrSensitivity` `147b29488`, `rwrFriendlyTargetsIndication` `147b2948c`; and
three bytes `147b29484…86` (use the receiver's own band mask, hide unrecognised
emitters, apply friend-or-foe), which are never written and keep their file values
1, 1 and 0 (`recovery-warning-display.md` §6).

Update, per call (owner alive, sensor enabled):

1. Receiver position = owner transform × mount offset (`+0x28…+0x30`).
2. Emitters from `1405f8a00` (class 2): world unit array `+0x320`, then array `+0x338`,
   each in stored order through eligibility `1405f8f30`, then the entity query
   `147b9bea8` (callback `1405fed30`). The owner itself is skipped by id.
3. Per emitter: antenna point (virtual `+0x38`, box centre from `+0x60`), distance `d`,
   threshold `d² × (+0xc) × rwrSensitivity`.
   - Query A (virtual `+0x10`, mask = bands | search | track): above threshold →
     detected; the track bit makes it **track** when `detectTracking` (sensor or type
     row) allows, else the bit is cleared.
   - Query B (mask = bands | weapon link | illumination): above threshold and
     `detectLaunch` (sensor or type row) → **launch**; the stronger of the two signals
     supplies the source point.
   - Neither → next emitter.
   - Recognition: the type row's triple for the level gives the group id, value and
     flag bits; a missing row or −1 falls back to the first group row whose bit is in
     the signal's flags; an unrecognised (−1 with `mandatoryRecognition` and rows) or
     −2 emitter is skipped when the hide switch is on.
   - A non-hostile emitter passes only by the `rwrFriendlyTargetsIndication` mode.
   - Receivers in order: azimuth/elevation test in the receiver frame. On the first
     that sees it: line of sight `1413d97b0` with the signal-class attenuation pair from
     table `14808d910` and the factor `146c6e9a0`; a blocked ray or a signal below the
     threshold after attenuation drops the emitter.
   - Record choice: with `targetTracking`, the first record of the same group whose
     display direction is within `matchSector` (or, with `targetSuperResolution`, the
     same identity); otherwise the first record of the same identity updated within
     `maxTargetAgeToTickMult × (now − previous time)`; otherwise a new record (oldest
     dropped at 16).
   - Record: identity, last time, body and display directions, range fraction, track
     byte, launch byte, group id, hostile byte, receiver bits, receiver value, the
     row's value, and the flag word (row bits with the track and launch words, or the
     search word when neither).
4. Records older than `targetHoldTime` are removed.
5. With `targetTracking` and more than `trackedTargetsMax` records: without
   `priorityTargetSelection` the lowest level (search < track < launch) is removed,
   the older update first; with it, the comparator at `144035050…` (unrecognised first,
   then level, then the row value, then range with a range finder) removes records and
   the priority index `+0x488` (first recognised record) is kept in step.
6. Newest update times: launch `+0x498`, track `+0x494`, search `+0x490`; newest
   creation `+0x49c`.
7. Program index `+0x48c`: the priority record's group through the program map; else
   the default launch program while `now − newest launch < signalHoldTime`; else the
   default track program while `now − newest track < signalHoldTime`; else −1. The 30
   current resources author no programs (earlier specification), so `+0x48c` stays −1
   and the receiver feeds the aircraft-level programs only through its records.

## 5. Status

- WARN-02: **RECOVERED** (sections 1 to 3; availability per aircraft is the retained
  `radar-sensor-resources.json`, seven resources).
- WARN-03: **RECOVERED** as a mechanism: scheduler and programs in the earlier
  specifications, their order here. It inherits the open point of
  `recovery-frame-order.md` §6 for the exact spacing of repeated releases.
- WARN-01: **RECOVERED for the third-person display.** The receiver's detection,
  levels, recognition, record keeping, limits and program selection are section 4; the
  publication to the display, the drawing rules, the switch bytes and the signal
  classes are `recovery-warning-display.md`. Left open there: the producer of the
  per-row dimming bytes, warning sounds, and the launcher radar's own emission, which
  belongs to RAD-02.

Not claimed: any port or numerical test.
