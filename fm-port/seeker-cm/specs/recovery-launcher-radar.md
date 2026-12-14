# Launching aircraft's radar: recovered model

Authority: installed `aces.exe` 2.61.0.69 (SHA256 `fe6c093c...f821d6`), installed
data 2.61.0.71. Addresses are virtual addresses in that build. Branch
`launcher-radar-recovery`, worktree `WT-FM-RADAR`. This file continues
`recovery-launcher-handover.md` (the missile's side of the hand-over) and covers the
launcher's side: RAD-02, RAD-12 and the rest of LCH-02.

Nothing here is ported. It is a reading of the game code, and since 2026-12-14 the
arithmetic of the reading has been checked against the game's own routines run under
emulation (section 11). Every statement names the routine it was read from; what was
not read or not checked is listed in section 10.

## 1. Shape of the model

The radar is a data-driven machine. Each radar file (`gamedata/sensors/*.blk`, 107
resources serve the 96-jet fleet) carries transceivers, signals, scan patterns and a
set of finite state machines (`fsms`). The executable supplies:

- a fixed-step scheduler that ticks every sensor of a unit (section 2);
- an event queue and a transition matcher (section 3);
- 62 built-in actions executed by one interpreter, `1436b1170` (section 4 onward);
- the shared detection kernels that missile seekers also use (already recovered for
  the seeker: `current-radar-connected.md`, `current-radar-sampled-ground.md`).

A faithful port is therefore: the scheduler, the event machine, the 62 actions, and the
radar files loaded as data. No per-radar code exists.

Radar instance vtable `146d954b8`. Loader of the radar file `1436977b0` (called from
`1436a2240`); FSM loader `14369f620`; action parameter parser `1436cfd60`; track filter
parameter loader `143695cb0`. Action names table `14733b140` (62 pointers, index =
action id).

## 2. Scheduler: 48 Hz fixed step, at most five steps a frame

Per outer frame the sensor pass (`140f30f50`, event `1899739e`) reaches the unit's
sensor container through `140335a90` / `140335ed0`, which call one of
`1430fbf30`, `1430fc220`, `1430fc510`, `1430fc800` with
`(container, owner context = unit+0x1648, now, step)`. The step is the constant
`1472b92b4` = **1/48 s** (0.020833334).

`1430fbf30(container, ctx, now, step)`:

1. `last = min(container+0xd0, now)`.
2. Up to **five** times: `next = last + step`; stop if `next > now`; call every sensor's
   virtual `+0x70 (ctx, last, next)` in container order (array `+0x50`, count `+0x58`);
   `last = next`.
3. If after five steps `last + step < now`, `last = now` (the backlog is dropped, the
   skipped interval is never simulated).

So a radar advances in whole 1/48 s steps on its own clock, independent of the unit's
physics tick loop, and a frame longer than 5/48 s loses radar time.

Radar virtual `+0x70` = `1436a3580(radar, ctx, t0, t1)` (section 3.3).

## 3. Event machine

### 3.1 Storage

| Radar field | Content |
| --- | --- |
| `+0x34` | byte: sensor switched off as a whole (tick and enable are skipped) |
| `+0x38` | pointer to the loaded radar config |
| `+0x40` | turret index (-1 none); start of the scan state block |
| `+0x4d` | byte: enabled (transmitting / scanning) |
| `+0x50` | current transceiver index (config `+8`, stride 0x150) |
| `+0x54` | current scan pattern index (config `+0x20`, stride 0x68) |
| `+0x58`, `+0x5c` | scan clock: time of the last phase update, phase |
| `+0x60` | current signal index (config `+0x38`, stride 0x9c) |
| `+0xb0` | pointer to per-FSM run state, stride 0x20: `+0` active byte, `+4` current state |
| `+0xc8` | number of queued events (max 128) |
| `+0xd0` | event queue, 0xa8 bytes a record: `+0` event type, `+8` owner context, payload |

Config: `+0x280` FSM array (stride 0xf0), `+0x290` FSM count, `+0x298` index of the FSM
activated after init, `+0x29c` index of an FSM that is switched off at the start of
every tick, `+0x2a4` `weaponTargetsMax`, `+0x2a8` a "has commands" byte.

FSM (0xf0): `+8` action templates (stride 0x48), `+0x20` transitions (stride 0x48),
`+0x30` transition count.

Transition (0x48): `+0` 64-bit mask of `stateFrom` states (0 = any state), `+8`
`stateTo` (negative = stay), `+0x10` event mask (bit = event type), `+0x18`/`+0x28`
list of template indices to run first, `+0x30`/`+0x40` action list (stride 0xc0: a
0xbc-byte action record, then at `+0xbc` a template index, negative = plain action).

Template (0x48): `+0`/`+0x10` item list, 8 bytes an item {byte is-template, u32 index};
`+0x18`/`+0x28` nested template indices; `+0x30`/`+0x40` action records (stride 0xbc).
`1436c3ff0` runs a template: items in order, nested templates recursively, actions
through the interpreter.

### 3.2 Dispatch

`1436a3280(radar, ctx, event, t0, t1, insertIndex)`:

1. `1436a56c0` turns the event record and the two times into the interpreter's
   frame argument.
2. For each FSM in file order: skipped unless the FSM is active, except event type 0
   (init), which reaches every FSM.
3. Transitions in file order; the **first** one whose `stateFrom` mask is 0 or holds
   the current state, and whose event mask holds the event type, runs
   (`1436a5a90`: templates, then actions, then `state = stateTo` if not negative).
   Later transitions of that FSM are not tried for this event.

Actions that raise events (`1436bce50`) insert the new record at the caller's insert
index and advance the index, so events raised by one action keep their order.

Event types seen so far: 0 init, 1 enable, 2 disable, 3 update, 0x12
sarhMissileLaunch, 19 fsmActivate, 20 fsmDeactivate. (Full table: section 9.)

`1436ae180(radar, ctx, t, fsmIndex, active)` = setFsmActive: when the flag changes, the
FSM's first transition matching its current state and event 19 (activate) or 20
(deactivate) runs.

### 3.3 The tick `1436a3580(radar, ctx, t0, t1)`

Runs only when the owner exists and `+0x34` is clear.

1. The FSM named by config `+0x29c`, if active, is made inactive.
2. If the radar is not enabled and a pattern is selected, the scan clock is
   re-anchored so that the phase stands still while off:
   `phase = frac(phase + (t0 - anchor) / period)`, `anchor = t1`
   (`anchor` = `+0x58`, `phase` = `+0x5c`, `period` = pattern `+0x54`, its reciprocal
   pattern `+0x58`).
3. An **update** event (type 3) is built by `1436a3880`: owner pose and velocity at
   `t0` and at `t1` (owner virtual `+0x88`), antenna position at both times
   (owner position + rotation x antenna offset `radar+0x28`), radar altitude
   (`1436a3080`), the two times, the owner's id, the turret angle. It is appended to
   the queue.
4. The queue is drained front to back: pop, dispatch (3.2), at most 127 records.
   Everything a tick does (scan, detection, track update, illumination) happens here,
   through transitions on `update` and on the events those transitions raise.
5. The antenna frame for display and emission is refreshed (`1436a3e90`,
   `1436a40e0`, fields `+0x86d0`).

Enable / disable is radar virtual `+0x58` = `1436a3160(radar, ctx, on, t0, t1)`:
dispatches event 1 (on) or 2 (off), then runs the tick once; switching off also clears
`+0x4d` and `+0x85a0`.

Lock-after-launch notification is radar virtual `+0x120` = `1436ade50(radar, tag, raise)`:
every track whose tag (`+0x88`) equals `tag` gets its weapon flag (`+0x89`) set; among
the other flagged tracks, when their number has reached `weaponTargetsMax`, the one
with the lowest tag loses the flag; with `raise` set an event 0x12
(sarhMissileLaunch) is queued.

Events raised while an event is being processed are inserted at the **front** of the
queue in the order raised (the drain loop passes insert index 0, `1436a378d`), so the
chain update -> targetInSight -> targetDetected -> track update completes inside one
tick before any older queued event.

### 3.4 Event and command numbers (`14369f620`)

A transition's `event` and `command` keys set bits in the same 64-bit mask.

| # | Event | # | Event | # | Command | # | Command |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | init | 11 | targetsOfInterestAdded | 21 | switch | 31 | designateTarget |
| 1 | enable | 12 | activeDetectedTargetChange | 22 | typeSwitch | 32 | undesignateTarget |
| 2 | disable | 13 | designationTypeEquals | 23 | modeSwitch | 33 | selectTarget |
| 3 | update | 14 | designationTypeNotEquals | 24 | acmSwitch | 34 | cueAxisX |
| 4 | scanFinished | 15 | raltCheckOk | 25 | scanPatternSwitch | 35 | cueAxisY |
| 5 | inScanDirectionPhase | 16 | tiltCheckOk | 26 | stabilizationSwitch | 36 | cueAxisZ |
| 6 | targetInSight | 17 | updateWeaponTracking | 27 | directionAxesReset | 37 | aim |
| 7 | targetDetected | 18 | sarhMissileLaunch | 28 | rangeSwitch | 38 | ping |
| 8 | targetNotDetected | 19 | fsmActivate | 29 | switchTarget | 39 | traceTarget |
| 9 | targetsOfInterestCleanup | 20 | fsmDeactivate | 30 | switchToTarget | 40 | setTargetsFilter |
| 10 | targetsOfInterestNotFound | | | | | | |

Commands arrive through radar virtual `+0x178` (`1436c8110` -> `1436c4240`,
`1436aff60`); a command record carries the designated target id (`radar+0x5538`) and a
flag (`radar+0x5528`).

## 4. The 62 actions

Interpreter `1436b1170(radar, ctx, action, insertIndex, frame)`; action record 0xbc
bytes, `+0` id. Parameter layout from the parser `1436cfd60`. Usage = number of
occurrences in the 64 radar files of the 96-jet fleet. Nine actions are never used by
the fleet: knowTarget, setScanDirectionPhase, checkInScanDirectionPhase,
updateTargetsOfInterest, setWeaponRcTransmissionTimeOut,
checkWeaponRcTransmissionTimeOut, undesignateTarget, checkRalt, checkTilt.

| Id | Name | What it does (state written) | Read |
| --- | --- | --- | --- |
| 0x00 | update | Queues another update event with a fresh owner snapshot (`1436a3880`). | full |
| 0x01 | scan | Advances the beam over the tick, enumerates candidates, queues targetInSight for each candidate the beam passes, queues scanFinished when the frame wraps. Section 5. | structure; beam box and in-sight rule full |
| 0x02 | detectTarget | Runs the detection kernel on the candidates and queues targetDetected or targetNotDetected. Section 6. | structure, test and outputs full |
| 0x03 | knowTarget | Unused by the fleet. | no |
| 0x04 | setEnabled | `+0x4d` = value; clears `+0x85a0`. | full |
| 0x05 | setTransiver | `+0x50`. | full |
| 0x06 | setScanPattern | `+0x54`. | full |
| 0x07 | resetScanPhase | `+0x58`, `+0x5c`. | full |
| 0x0a | setSignal | `+0x60`. | full |
| 0x0b / 0x0c | setScopeRangeSet / setNextScopeRange | `+0x80`, `+0x88` (display range). | skim |
| 0x0d / 0x0e | setScanPatternSet / setNextScanPattern | `+0x64`, `+0x68`, re-anchors `+0x54`, `+0x58`, `+0x5c`. | skim |
| 0x0f | setDesignationSourceType | `+0xa0` (the source type put in a target row). | full |
| 0x10 / 0x11 | addTarget / clearTargets | Display contact list `+0x7548` (count), `+0x754c` (0x38 bytes each). | skim |
| 0x12 | addTargetOfInterest | New track record; section 7.2. | full |
| 0x14 | clearTargetsOfInterest | Track deletion; section 7.5. | full, checked |
| 0x15 | updateActiveTargetOfInterest | Filter update of the active track; section 7.3. | full, checked |
| 0x16 | updateTargetOfInterest | Track-while-scan: associate one detection with a track and update it; section 7.8. | full; gate matching checked |
| 0x17 | extrapolateTargetsOfInterest | Coast every track to the tick time; section 7.4. | full, checked |
| 0x18 / 0x19 | addTargetOfInterestCandidate / matchTargetsOfInterest | Track-while-scan: candidate list `+0x6740`, `+0x6744` and matching of the whole list; section 7.8. | full; 0x19 gate matching checked |
| 0x1a | setLastTargetOfInterestActive | `+0x6738` = count - 1. | full |
| 0x1b | setTargetDesignationRange | Cue limits `+0x54d0..+0x5510`. | skim |
| 0x1c..0x1e | updateActiveDetectedTarget, setNext..., setDetectedTargetActive | Selected contact `+0x6738`, `+0x8558`. | skim |
| 0x1f..0x25 | setCue* | Cue block `+0x5568..+0x5584`. | skim |
| 0x26 / 0x27 | setCenterAzimuth / setCenterElevation | Scan centre `+0x553c`, `+0x5540`; sources 0 constant, 1 activeTargetOfInterest (filtered track angle), 2 activeDetectedTarget, 3 targetDesignation (`+0x5518`, `+0x551c`), 4 designationCue, 5 body. | 0x26 full except cue arithmetic; 0x27 skim |
| 0x28 | setCenterToAim | Scan centre from the aim direction (3 uses). | no |
| 0x29 | setDistGatePos | Range gate; section 6.2. | full; track source checked |
| 0x2a | setRelSpeedGatePos | Speed gate; section 6.2. | full; track source checked |
| 0x2b | setAngularSize | `+0x5560`, `+0x5564`: constant, or the active track's two angular widths (`track+0xc`, `+0x10`) x value; otherwise pi/2. | full |
| 0x2c | setWeaponDetectionAllowance | `+0x558c` = constant, or the command flag `+0x5528`. | full |
| 0x2d | setDesignatedTarget | `+0x5588` = `+0x5538` or -1; with `aiOnly` it is skipped for a human-flown owner. | full |
| 0x2e..0x30 | setIllumination, setIlluminationTimeOut, checkIlluminationTimeOut | Section 8. | full, checked |
| 0x31 / 0x32 | set/checkWeaponRcTransmissionTimeOut | `+0x55a8` = timeOut + t; `+0x55a4` = transmitter index while t < `+0x55a8`, else -1. Unused by the fleet. | full |
| 0x33 | checkDesignationTypeEquals | Queues event 13 or 14 from `+0x5514`. | skim |
| 0x34..0x37 | designate* / undesignateTarget | Publishes the unit's designation (`14067d180`, `1436c2510`, `1436c3030`). | no |
| 0x38 / 0x39 | checkRalt / checkTilt | Unused by the fleet. | no |
| 0x3a | setFsmActive | `1436ae180`. | full |
| 0x3b / 0x3c | setCustomActionTemplate / doCustomActionTemplate | Re-binds or runs a named template (`1436a21a0`, `1436c3ff0`). | full |
| 0x3d | setModeName | `+0x859c..+0x85a4`. | skim |

"Skim" means the fields touched were listed from the code but the arithmetic was not
read line by line.

## 5. Scan (action 1)

Parameters: `singleTargetScan` (`+4`, default = global `14805fdb8`), `ignoreOwnWeapon`
(`+5`), `periodMult` (`+8`, reciprocal `+0xc`), `scanPattern` (`+0x10`, -1 = current),
`targetsOfInterestFirst` (`+0x14`), `targetsOfInterest` (`+0x15`).

Runs only when `+0x35` is clear, the radar is enabled, and transceiver, signal and
pattern are selected; otherwise it only queues scanFinished.

1. Scan frame: `1436a7110(owner rotation, pattern, centre +0x553c, +0x5544, ...)`
   gives the stabilised frame; `1436af190` clamps the centre into the gimbal limits.
2. Candidates:
   - `targetsOfInterest` set, or `targetsOfInterestFirst` with tracks present: the
     tracked objects (registry lookup of each track id, `1405fe790`);
   - otherwise, with a designated target (`+0x5588`, AI only): that object, if eligible
     (`1405fe400`) and inside the transceiver's `rangeMax` (`trans+0x10c`);
   - otherwise, with `scanInScanZoneOnly` (installed true): the objects inside the
     azimuth/elevation box the beam sweeps during this tick (`1436bd190`, one call per
     raster segment from `1436a6370`; the whole pattern box from `1436bcf60` when the
     tick is longer than a frame); without it a range-only world query (`1405f90e0`).
     Both use the class filter of section 6.1. (`1436bd190` was read at its call
     sites only.)
3. Extra sources: when the transceiver is a radar (`trans+0x124` = 1) and its band list
   (`1436a8f10`) meets the global `ecmSourceMask` (`14805f1e8`), each candidate's
   signature in those bands is queried (source virtual `+0x10`) and, when it exceeds
   the receiver threshold (`trans+0x88`), its source position is tested as well.
4. In-sight test and event, by pattern type (pattern `+0`):
   - type 0 (no scan, the track patterns): every candidate is in sight
     (`1436bdcd0`), no angular test;
   - other types: the candidate's direction in the scan frame is turned into the
     raster phase at which the beam passes it (`1436aab40`, clamped to 0..1). For each
     entry `s` of the pattern's `phaseShift` list (pattern `+0x28` count, `+0x2c`
     values), `p = frac(s + phase)`; the candidate is in sight when `p` (or `p + 1`)
     lies in the phase interval swept this tick (`1436bd840`). When the tick covers a
     whole frame every candidate is in sight once per entry (`1436bd4b0`). There is no
     beam-width test at this stage; the antenna gain is applied in detection, for the
     beam direction `1436a5e90(pattern, centre, phase, frame number)` of the event,
     with the owner's pose at both tick times.
   Each hit queues targetInSight (6) carrying the owner snapshot, the centre, the
   pattern index, the phase and the frame number, range (wrapped by the signal's range
   ambiguity when negative), radial speed, the object id (-1 unless `singleTargetScan`) and the
   track index.
5. scanFinished (4) is queued when the phase wraps in this tick (every tick for
   type 0).

Scan clock. The scan action does not store a phase. The beam phase at time `t` is
`phase0 + (t - anchor) / (period x periodMult)` with `anchor` = `+0x58` and `phase0` =
`+0x5c`; the anchor moves only in resetScanPhase, setScanPatternSet and while the radar
is off (section 3.3). The integer part is the frame number, the fraction the position
in the frame.

Pattern record (0x68 bytes, loader `1436977b0`): `+0` type (0 none, 1 pyramide,
2 cylinder, 3 cone, 4 target), `+4`/`+0xc` azimuthLimits, `+8`/`+0x10`
elevationLimits, `+0x14` yawStabLimit, `+0x18` pitchStabLimit, `+0x1c` rollStabLimit,
`+0x20` pitchStabMandatory, `+0x28`/`+0x2c` phaseShift, `+0x54` period, `+0x58`
1/period, `+0x5c` centerElevation, `+0x60` track, `+0x61` indicate, `+0x62` tws,
`+0x63` hmd. Pyramide: `+0x40` width, `+0x44` barHeight, `+0x48` barsCount, `+0x4c`
rowMajor, `+0x4d` barsOneWay, `+0x4e` preciseMinor, `+0x4f` elevTriangle, `+0x50`
isSmoothMajor. Cylinder: `+0x40` barHeight, `+0x44` barsCount, flags from `+0x48`.
Cone: `+0x40` width.

Beam direction `1436a5e90(pattern, centre, phase, frame)` and beam box
`1436a6370(pattern, centre, phaseA, frameA, phaseB, frameB)` (the azimuth/elevation
box swept between two phases of one frame; `phaseB >= phaseA`, both in 0..1).

Pyramide, with `n` = barsCount and `x = phase x n`:

- bar `k = clamp(floor(x), 0, n - 1)`, fraction `f = x - k`; `f` becomes `1 - f` on
  odd bars, and again when `n` and the frame number are both odd;
- cross-bar coordinate `c = k`, or `c = x` with `isSmoothMajor` and `n > 1`; without
  `barsOneWay`, `c` becomes `(n - 1) - c` on odd frames;
- along the bar the beam is at `(2f - 1) x width`, across at `((n - 1)/2 - c) x
  barHeight`; `rowMajor` makes the bar the azimuth axis, otherwise the elevation
  axis; the centre and `centerElevation` are added and the angles wrapped to
  (-pi, pi];
- box: both ends on one bar give [min, max] along it; on adjacent bars the box runs
  to the turning edge (+width after an even bar, -width after an odd one); two or
  more bars apart give the full width. Across: [min, max] of the two ends.

Cone: the beam circles the centre once per frame at a radius of **sin(width)**
radians: azimuth = centre - r cos(2 pi phase), elevation = centre + centerElevation
- r sin(2 pi phase). Its box is the bounding box of the arc.

Raster phase of a direction `1436aab40(direction, pattern, centre, frame)`, the
inverse: pyramide takes the nearest bar (`floor(c + 0.5)`, or `floor(c)` with
`isSmoothMajor`), clamps the position along it to the bar, and returns `(k + f) / n`
with the same reversals; cone returns `(atan2(d_el, d_az) + pi) / (2 pi)`.

Keeping inside the gimbal (`off` = the yaw and pitch that stabilisation took out,
section 7.7): `1436af190(off, pattern, centre)` clamps the centre so that the whole
zone fits, azimuth to [azMin + half, azMax - half] and elevation to [elMin + half -
centerElevation, elMax - half - centerElevation], both measured after subtracting
`off`; `1436a79e0` clamps a single direction to the limits the same way. The
centre actions 0x26 and 0x27 each run `1436af190` after setting their angle, with
the owner's rotation at the tick time.

Cylinder and target patterns are not used by the fleet (682 pyramide, 54 cone, 152
none) and were not transcribed.

Globals (`config/gameplay.blk`, block `radar`, loader `143694530`; installed values):
`scanInScanZoneOnly` true (`14805fdb9`), `targetSearchBeamWidthMult` 2.0
(`14805fdbc`), `singleTargetScan` (`14805fdb8`).

## 6. Detection (action 2)

Parameters: `distGateRange` (`+4`, `+8`), `distGateNum` (`+0xc`, default 1),
`dopplerSpeedGateRange` (`+0x10`, `+0x14`), `dopplerSpeedGateNum` (`+0x18`, default 1),
`rangeMult` stored as `(1/rangeMult)^4` (`+0x1c`) and `rangeMult^4` (`+0x20`),
`ignoreOwnWeapon` (`+0x24`), `targetsOfInterestFirst` (`+0x25`).

Same run conditions as scan; otherwise targetNotDetected is queued.

### 6.1 What the radar can pick up

Class filter word, built from the active signal's flags (`signal+0x1c`, loader
`1436977b0`): `aircraftAsTarget` 2 (default true), `groundVehiclesAsTarget` 4,
`shipsAsTarget` 0x18, `detectWeapon` 0xe0 (default **true**). Then:

- bit 0x20 (rockets) survives only if the global `radarDetectRockets` (`14805fdb0`,
  installed true) and the radar's allowance byte `+0x558c` are both set;
- bit 0x40 (bombs) only if `radarDetectBombs` (`14805fdb1`, installed true) and the
  allowance are set;
- bit 0x80 is always cleared.

The allowance byte is **1 after reset** (`1436aeda0`); only 3 of the 64 fleet radars
ever change it. `detectWeapon` is false only in sea and passive (ESM, tracker)
signals; every air-to-air signal of the fleet leaves it true.

Candidates when the event names no object:

- designated target (AI): that object alone, as in scan;
- otherwise a cone query through the shared spatial grids, `1405fb4f0`, the same
  routine missile seekers use (`current-ir-world.md`): axis = beam direction
  (`1436a5e90` at the event's phases, or the centre `+0x553c` for a type-0 pattern),
  half-angle = beam width (`trans+0x5c`) x `targetSearchBeamWidthMult`, capped. It
  visits the aircraft grid for flag 2, the ground grid for flags 0x1c, and the
  projectile grid for class 3 (flag 0x20), class 2 (flag 0x40), class 4 (flag 0x80)
  (`1405fbf31`: class mask from the flag word, class = body `+0x4c`).
- ECM sources of the transceiver's bands are added through `1405fa4f0`.

**Countermeasures are rocket-class bodies (kind 3, `141439c2c`).** With the installed
defaults they are therefore inside every air-to-air cone query of the launcher's
radar, in search, acquisition and track, exactly as aircraft are. Missiles in flight
are too, unless `ignoreOwnWeapon` removes the radar's own.

With `targetsOfInterestFirst` and tracks present, the candidates are the tracked
objects instead.

### 6.2 Gates

Range gate: centre `+0x5548`, widths `+0x554c`, `+0x5550`; speed gate: centre
`+0x5554`, widths `+0x5558`, `+0x555c`; angular size `+0x5560`. For gate (i, j) of
`distGateNum` x `dopplerSpeedGateNum`:

    range centre = +0x5548 + signal[+0x80] * (+0x5554) + distGateRange[0] + i * (distGateRange[1] - distGateRange[0]) / distGateNum
    speed centre = +0x5554 + signal[+0x84] * (+0x5548) + dopplerSpeedGateRange[0] + j * (...)/dopplerSpeedGateNum

(`signal+0x80`, `+0x84` are the range/Doppler coupling terms of the signal.)

What the three numbers of a gate mean. The kernel receives, per channel, the triple
{centre, `+0x554c` / `+0x5558`, `+0x5550` / `+0x555c`} at packet `+0x150` (range) and
`+0x15c` (speed), and the angular size at `+0x168`. In the channel routine
`14413cd70` (seeker port `radar_observation_gates.h`, whose field names are used
here) they are the gate centre, a centre window and a width cap:

- gate width = max(the signal's own gate `width`, min(width cap, the return's own
  extent));
- with a centre window > 0 the gate centre may move, inside centre +- window/2, onto
  the return; with window 0 the centre stays where the action put it;
- a signal whose gate `width` is 0 has no gate: the whole channel between minValue
  and maxValue counts.

So the action's `width` is the window in which the gate may be placed (acquisition:
N019 2000 m around the designation; track: 0), and `widthRange` is the cap. In
single-target track the files set width 0 with source activeTargetOfInterest: the
range and speed gates sit on the filtered track with the signal's own width (N019
PD track: 500 m and 24 m/s), and a return outside them has no gate overlap.

Fleet values, 143 air-to-air track signals in the 64 radar files: speed gate width
20 m/s (56 signals) or 24 m/s (53), 90 to 120 m/s (5), no Doppler channel at all (29,
the pulse track signals); range gate width 500 m (61), 150 m (58), 250 m (19), 200 m
(5); `mainBeamNotchWidth` 40 m/s on 70 of them, 30 on one, none on 72;
`groundClutter` true on 73.

Signal gate blocks (loader `14413d250`): range at `signal+0x28` (presents `+0x28`,
minValue `+0x2c`, maxValue `+0x34`, width `+0x3c`), speed at `signal+0x4c` (presents
`+0x4c`, minValue `+0x50`, maxValue `+0x58`, width `+0x60`).

`setRelSpeedGatePos` (0x2a) mirrors the range action: width = action `width`; centre
by `source`: 0 = radial speed of the active track (`track+0x18`); 1 = speed of the
selected display contact; 2 = designated speed `+0x5524`, width = max((maxValue -
minValue) x `+0x550c`, `+0x5504`); 3, 4 = the signal's own speed gate limits; 5 =
action `pos`.

`setDistGatePos` (0x29): width = action `width`; centre by `source`:
0 activeTargetOfInterest = filtered range of the active track (`track+0x14`);
1 activeDetectedTarget = range of the selected display contact; 2 targetDesignation =
designated range `+0x5520`, width = max(scope range x `+0x5508`, `+0x5500`);
3 continuousScale and 4 discreteScale = the signal's own gate limits (4 snaps to a gate
cell); 5 constRange = action `pos`.

### 6.3 Kernel and test

For each gate the kernel `144145740` is called: the aggregation routine of the missile
radar seeker (`current-radar-connected.md` steps 4 to 8: per-source return, band
factors, range/Doppler gates, notches, angular weighting, ground clutter, summed
weighted fields, strongest source owns the identity). Inputs set here: transmitter and
receiver frames at both tick times (`1434f0430`), the candidate list, the band list,
the gates above, `rangeMult`, and the difficulty switches below. Unlike the missile, the aircraft radar passes
its own line-of-sight cache (`radar+0x85f8`): with one candidate the terrain ray
result is reused for `radarLosCheckTimeOut` (1 s, `14805fdb4`; fields `+0x85d8`,
`+0x85e0`, `+0x85e8`).

Difficulty switches. Ten bytes at `147b2626c..75` are read by the radar code. Their
use matches, in order, the ten keys of `difficulty_settings/sensor` in gameparams
(the key strings are not in the executable, so the naming rests on order and use):

| Byte | Key | Use seen | easy / medium / hard |
| --- | --- | --- | --- |
| `6c` | sensorDetectFriendlies | query filter, with a human-flown owner | 0 / 1 / 1 |
| `6d` | sensorMultUnitTrack | not seen in the radar code read | 0 / 1 / 1 |
| `6e` | sensorGroundClutter | clutter on, with the signal's `groundClutter` (`signal+0x18`); same byte with `groundAsTarget` (`+0x24`) | 0 / 1 / 1 |
| `6f` | sensorTrueTargetDesignation | not seen | 0 / 0 / 1 |
| `70` | sensorTrueTwsTargetMatching | gate matching instead of identity matching (section 7.8) | 0 / 1 / 1 |
| `71` | sensorSpecificDetectOwnWeapon | own-weapon filter unless the action's `ignoreOwnWeapon` | 0 / 0 / 1 |
| `72` | sensorAirborneMultipathEffect | multipath for an airborne owner (`*(radar+8)` = 1), with `groundMultipath` (`signal+0x19`) | 0 / 1 / 1 |
| `73`, `74` | sensorGroundMultipathEffect, sensorCompensateGroundMultipathEffect | multipath for other owners: `73` and not `74` | 0,0 / 1,1 / 1,0 |
| `75` | sensorSideLobes | passed to the kernel | 0 / 1 / 1 |

Ground clutter mode. The kernel takes the sampled ground routine `144140320` only when
packet byte `+0x170` is 1 (`144146516`); otherwise it runs the analytical pair
`144144420` / `144144700`. Missile seekers set that byte (`14415677f`); action 2 leaves
it **0**, so the aircraft radar always uses the analytical ground return. Packet
`+0x171` = sensorSideLobes, `+0x172` = the multipath switch above, `+0x178` = the
line-of-sight cache.

Kernel false -> targetNotDetected (8). Kernel true -> brightness test, read from the
instructions at `1436b969d..1436b9763`. With `S`, `C`, `I` the kernel's signal,
clutter and interference sums, `S_min` = `trans+0x88`, and the signal's `dynamicRange`
[D0, D1] (default [40, 3]) stored by the loader as `M = 10^(D0/10)` (`signal+4`),
`e = D1/D0` (`+8`), `g = 1 / (10^(D1/10) - 1)` (`+0xc`):

    q    = rangeMult^4 / (I + S_min)          (0 when the sum is 0)
    b(x) = (min(x * q + 1, M)^e - 1) * g
    detected  <=>  b(S) > 1.5 * b(C)

(1.5 = `146c7b50c`; power routine `146c6e9a0`.) Without clutter `b(C)` is 0 and any
positive signal passes. Failure -> targetNotDetected.

### 6.4 The detection record

On success a targetDetected (7) record is queued:

| Record | Content |
| --- | --- |
| `+0x10` | Object id: the **strongest return's** id (source virtual `+0x18`); the event's own id when the kernel reports no object |
| `+0x18` | Byte: not a friend (`friendFoeId` signals compare the team bit) |
| `+0x1c` | Target type id (`targetId` signals; tables config `+0x2b8..+0x2e0`) |
| `+0x20` | Brightness `b` |
| `+0x24`, `+0x28` | Azimuth, elevation of the **power-weighted centroid** + angle error |
| `+0x2c`, `+0x30` | Angular widths (beam widths added unless `signal+0x88`) |
| `+0x34` | Range = kernel range + range error - `signal+0x80` x speed |
| `+0x38` | Radial speed = kernel speed + `signal+0x84` x range |
| `+0x44` | Object class byte |
| `+0x48..` | Antenna pose and owner velocity of this tick |
| `+0x78..+0x80` | The three error values |
| `+0x84` | Pattern index |

Measurement error: 1-D gradient noise (permutation table `148053f60`, gradients
`148054770`; the engine tables with fixed seed `42c5ffb1`, generator `143580e30`,
recovered for the seeker work) evaluated at `(seed_k * 60 + t) * radarErrorSpeed` (0.15,
`14805fdc0`) for azimuth, elevation and range; amplitude `radarErrorGain` (7.5,
`14805fdc4`) x `angularAccuracy` (`signal+0x10`) or `distanceAccuracy`
(`signal+0x14`). The seeds come from the kernel result (per-object values).

## 7. Tracks ("targets of interest")

### 7.1 Record (0x8c bytes, array `radar+0x55b4`, at most 32, count `+0x55b0`)

| Offset | Content |
| --- | --- |
| `+4`, `+8` | Azimuth, elevation in the radar frame of the last update |
| `+0x14` | Range |
| `+0x18` | Radial speed |
| `+0x28` | Object id of the last accepted measurement |
| `+0x2c` | Time of the state |
| `+0x34` | Target type id |
| `+0x38`, `+0x44`, `+0x54` | Antenna position, frame quaternion, owner velocity at `+0x2c` |
| `+0x60` | Time the filter was started |
| `+0x64` | Time coasted since the last accepted measurement |
| `+0x68` | Byte: last measurement was rejected |
| `+0x6c..+0x74` | Error values of the last measurement |
| `+0x78`, `+0x7c` | Angular rates |
| `+0x80` | Range rate |
| `+0x84` | Radial-speed rate |
| `+0x88` | Tag (channel number) |
| `+0x89` | Weapon flag (a missile is assigned to this track) |

Active track index `+0x6738`; selected object id `+0x8558`; tag counter `+0x55ac`.

### 7.2 addTargetOfInterest (0x12)

Parameter `limit`. At the limit one track is evicted first (`1436be6a0` picks,
`1436be7c0` removes; the choice uses the detection's type and class, not read line by
line). The new record is initialised (`1436bea40`), gets the next tag
(`++(+0x55ac)`), and targetsOfInterestAdded (11) is queued with the detection.

### 7.3 updateActiveTargetOfInterest (0x15) -> `1436bfd10` -> `1436beb60`

Parameters: three filter blocks, `dirFilter` (`+4`), `distFilter` (`+0x2c`),
`dopplerSpeedFilter` (`+0x54`), 10 floats each (loader `143695cb0`): [0] `alpha` and
[1] `betta` (both capped at 1), [2] 1 / `dt`, [3] `rateLimTimeOut`, [4..5] `rateLim`
pair, [6] `accelLimTimeOut`, [7..8] `accelLim` pair, [9] 1 / `inertialTimeMax`
(`limTimeOut` is the fallback for both time-outs).

Gains depend on the interval, not on the step: with `n = min(elapsed x (1/dt), 10)`
(10 = `1472ab004`), `alpha_eff = 1 - (1 - alpha)^n` and
`betta_eff = 1 - (1 - betta)^(n^2)` (power routine `146c6e9a0`; note the square);
`n <= 0` gives gains of 1. A limit that is not yet active is 2.1e9 (`1472a92b4`).

1. A record whose start time is not before the measurement is **initialised** from
   the measurement: angles, range, speed, id, pose, start time. Its rates assume the
   target has no velocity across the line of sight: target velocity = (owner velocity
   . d - measured speed) x d, turned into rates by `1436d2350`.
2. Otherwise, with `compensateErrorForTracking` (`14805fee1`, installed true), the
   stored error values are first taken out of the record's angles and range and the
   new ones out of the measurement.
3. State at the record time, all relative to the antenna position `P0` stored in the
   record: line of sight `d`, target velocity `V` (from the rates), `Vr = V . d`,
   `Vt = V - Vr d`, target radial speed `s = speed - owner velocity . d`, its rate
   `a`. Measurement: world point `Pm` and target radial speed `sm` (`1436af3c0`
   with the measurement's own pose).
4. Interval `dt = measurement time - record time`. Unless the last measurement was
   rejected and `interpolationForSanityCheck` (`14805fee0`, installed true) is off,
   the state is first taken back by the coasted time `c`: `dt += c`, range
   `r0 = range - c Vr`, cross offset `T0 = -c Vt`, `s -= c a`. So the tests span the
   whole interval since the last accepted measurement.
5. Three tests in this order, each with `k = min(1, c x 1/inertialTimeMax)`,
   `limit = pair[0] + (pair[1] - pair[0]) x k`, a limit being active only once the
   filter is older than its time-out:
   - radial speed: `e = sm - (s + a dt)`, `da = betta_eff x e / dt`; needs
     `|da| < accelLim x dt` and `|a + da| < rateLim`;
   - range: `e = (Pm - P0) . d - (r0 + Vr dt)`, `dv = betta_eff x e / dt`; needs
     `|dv| < accelLim x dt` and `|Vr + dv| < rateLim`;
   - direction: `E = (Pm - P0) - ((Pm - P0) . d) d - (T0 + Vt dt)`,
     `dV = betta_eff x E / dt`; needs `|dV| < accelLim x r x dt` and
     `|Vt + dV| < rateLim x r`, with `r` the corrected range below (the direction
     limits are angular, so they are multiplied by range).
6. All pass: new range `r = r0 + Vr dt + alpha_eff x e_range`; new position
   `P0 + (T0 + Vt dt) + r d + alpha_eff x E`; new velocity `(Vt + dV) + (Vr + dv) d`;
   new radial speed `s + a dt + alpha_eff x e_speed`, rate `a + da`. The record takes
   the pose of the call, is rewritten from that world state (`1436afa70`), gets the
   measurement's widths and error values (added back to angles and range), **the
   measurement's id**, class and time; coasted time and the rejected byte are
   cleared.
7. Any test fails: the rejected byte is set, the error values are put back, nothing
   else changes, and the caller coasts the record instead (`1436bfe50`).

### 7.4 Coasting: extrapolateTargetsOfInterest (0x17), `1436bfe50`, `1436bff30`

World position = antenna position + range x direction(frame, azimuth, elevation);
world velocity from owner velocity, the angular rates and the range rate. The position
is advanced by `dt`, `+0x64 += dt`, the pose is replaced by the current one, and the
state is converted back (`1436afa70`); radial speed advances by its rate.

### 7.5 Loss: clearTargetsOfInterest (0x14)

Parameters `timeOut` (`+4`), `dirRateLim` (`+8`). A track is deleted when

    (t - track time) + coasted time >= timeOut,  or  |azimuth rate| > dirRateLim,  or  |elevation rate| > dirRateLim.

A negative `timeOut` deletes all tracks. The active index follows the deletions; if it
is lost the track holding the selected id becomes active. When the last track goes,
targetsOfInterestCleanup (9) is queued; in the radar files that event takes the main
machine back to search and switches the illumination machine off.

### 7.6 What this means for chaff and the notch

- In single-target track the radar files run, every tick: detectTarget with no named
  object (cone query along the track direction, gates centred on the filtered track),
  then on targetDetected the filter update, on targetNotDetected coast + loss check
  (N019: `timeOut` 3 s, `dirRateLim` 1 rad/s).
- The beam follows the filter, not the object: setCenterAzimuth / setCenterElevation
  with source activeTargetOfInterest copy the active track's filtered angles
  (`track+4`, `track+8`) into the centre `+0x553c`, `+0x5540` (skipped while the cue
  byte `+0x5584` is set), and the type-0 track pattern keeps the beam on that centre.
  The cone query is centred there.
- The gates are narrow in track (6.2). A bundle counts only while it is inside the
  range gate and the speed gate around the filtered track; a bundle that has slowed
  out of the speed gate no longer contributes on a Doppler signal. Signals without
  a Doppler channel (the pulse track signals) have no speed gate.
- A chaff bundle inside the cone and the gates adds to the same sum as the aircraft.
  The measured direction and range are the weighted centroid, and the reported id is
  the strongest return. If the centroid measurement passes the three rate tests the
  track accepts it and takes the bundle's id; if it fails, the track coasts on the old
  state. No separate "chaff decision" exists.
- The notch, the Doppler gate and ground clutter act inside the kernel exactly as for
  the seeker; a target whose return is rejected gives targetNotDetected and the track
  coasts until the time-out.
- The target row a missile reads (`recovery-launcher-handover.md` section 2) takes
  direction and range from the active track's filtered state and its velocity from the
  object named by the track's id. After a transfer to chaff, the row's velocity is the
  bundle's.
- Staleness. In track the record is either corrected or coasted on **every 1/48 s
  step**, and both paths set the record time to the step time. In track-while-scan
  the scanning machine runs extrapolateTargetsOfInterest on every update (all 61
  fleet machines that match tracks do), so between sweeps the record is dead-reckoned
  and its time is again the step time. A row is therefore never a sweep old in time;
  what ages between sweeps is the information (the coasted time `+0x64`). The 0.2 s
  lag clamp on the missile side only bridges the frame against the radar step.

Fleet values (64 radar files): track loss `timeOut` 3 s with `dirRateLim` 1 rad/s in
140 uses, track-while-scan time-outs 4 to 16 s; illumination `timeOut` 60 s in all 55
files that illuminate; `pauseMax` 20 s (66 uses) or 30 s (44).

### 7.7 Frames used by the track code

- Radar frame `1436a3e90(ctx, owner rotation, config, scan state, out)`: with no
  pattern selected the frame is the owner's rotation; otherwise
  `1436a7110(owner rotation, pattern, centre +0x553c, toggle +0x5544, owner flag
  14067b8d0, turret angle)`. The turret angle is 0 for the fleet (no radar has a
  turret index, `current-radar-connected.md`).
- `1436a7110`, with the owner's heading, pitch and roll (heading about the vertical,
  then pitch, then roll about the forward axis) and limits in degrees:
  - roll: always; `rollOut = clamp(roll, -rollStabLimit, +rollStabLimit)`;
  - pitch: only with the pilot's stabilisation toggle `+0x5544` or the pattern's
    `pitchStabMandatory`, and `pitchStabLimit` > 0.01:
    `pitchOut = clamp(pitch, centreEl - limit, centreEl + limit)`; when the owner
    flag is set and limit + elevation half-extent < 89.43 deg, `-pitchOut` is also
    kept inside [elMin + half - centerElevation - centreEl, elMax - half -
    centerElevation - centreEl];
  - frame = rotation(heading, pitch - pitchOut, roll - rollOut);
  - yaw: with `yawStabLimit` > 0.01, `yawOut = clamp(heading of that frame, -limit,
    +limit)`; when the owner flag is set and limit + azimuth half-extent < 179.43
    deg it is also kept inside [azMin + half - centreAz, azMax - half - centreAz];
    the frame is then turned by `-yawOut` about its own vertical axis;
  - outputs: the frame, and (`yawOut`, `pitchOut`) in radians for the clamps of
    section 5.
  The toggle `+0x5544` is 0 after reset and is flipped by the pilot command
  stabilizationSwitch (`1436aff60`, airborne owners only). So without that command
  the scan frame follows the aircraft's pitch and is levelled in roll only. In the
  fleet `pitchStabMandatory` is set on 9 patterns and `yawStabLimit` (180) on 9;
  `rollStabLimit` is 180 on 216 patterns, 70 on 170, 120 on 41, 90 on 37.
- `1436af3c0(pose, record)`: world point = antenna position + range x direction,
  direction = frame x (cos el cos az, sin el, -cos el sin az) with x forward, y up,
  z right; target radial speed = record speed - direction . owner velocity.
- Event records reach the actions through `1436a56c0`, which lays them out in the
  frame argument: an update event gives the owner pose at both tick times
  (`frame+0x10..` for t0 and t1, and the t1 pose again at `frame+0x7c..`, which is
  the block the track code reads); a detection carries the pose of its tick there.

### 7.8 Track-while-scan (actions 0x16, 0x18, 0x19)

Parameters (shared layout, `1436cfd60`; defaults in brackets): `limit` `+4` [1],
`onlyExisting` `+8`, `useTargetId` `+9`, `timeLimits` `+0xc`, `+0x10`
[`timeMin` 0.001, none], `posGateTimeInitial` `+0x14` and reciprocals `+0x18`, `+0x1c`
[2, 4], `posGateRangeInitial` `+0x20` [0], 1/`posGateMaxTime` `+0x24` [2],
`posGateRange` `+0x28`, `+0x2c` [0, min(`radius` 1000, `velMax` 1000 x posGateMaxTime)],
1/`dopplerSpeedGateMaxTime` `+0x30` [2], `dopplerSpeedGateRange` `+0x34`, `+0x38`
[0, `dopplerAccMax` 200 x dopplerSpeedGateMaxTime], `targetsOfInterestFirst` `+0x3c`,
three filter blocks `+0x40`, `+0x68`, `+0x90` (defaults from gameplay block `radar`:
`twsDirFilter` `14805fe48`, `twsDistFilter` `14805fe70`, `twsDopplerSpeedFilter`
`14805fe98`, loader `143694530`), `scanPattern` `+0xb8`. Action 0x15 takes its
defaults from `dirFilter` `14805fdc8`, `distFilter` `14805fdf0`, `dopplerSpeedFilter`
`14805fe18` of the same block.

With `normalizeTargetMatchingToScanPeriod` (`14805fec4`, installed true) and a pattern
selected, the gates are rescaled to the pattern period `P` clamped to `timeLimits`:
`posGateTimeInitial[0]`, `posGateMaxTime` and `dopplerSpeedGateMaxTime` all become
`P`; the initial ramp length and `posGateRangeInitial` are multiplied by
`P / posGateTimeInitial[0]`, `posGateRange` by `(P / posGateMaxTime)^2`, and
`dopplerSpeedGateRange` by `P / dopplerSpeedGateMaxTime`.

**How a detection finds its track**

- Identity matching: the detection goes to the track with the same object id, or
  starts a new track. Used when the owner is not human-flown, when
  `sensorTrueTwsTargetMatching` is off (Arcade), or when the action sets
  `useTargetId`; in all three only if `limit` > 1 and the detected object is not a
  rocket-class body. Rocket-class objects (missiles, countermeasures) are always
  matched by gates.
- Gate matching (human-flown owner in Realistic and Simulator). For each track, with
  `age = (t - track time) + coasted time` and the track state predicted to the
  detection time (`1436bff30`):
  - initial gate `gi = age x (1/posGateTimeInitial[0]) x posGateRangeInitial x w`,
    `w = 1` until the track is `posGateTimeInitial[0]` old, then falling linearly to 0
    at `posGateTimeInitial[1]`;
  - growing gate `gg = posGateRange[0] + (posGateRange[1] - posGateRange[0]) x
    clamp(age / posGateMaxTime, 0, 1)^2`;
  - position test: distance <= max(gg, gi, `targetMatchingMinDist`) (`14805fec0`,
    stored squared, installed 3 m);
  - speed test: |predicted radial speed - measured| <= `dopplerSpeedGateRange[0] +
    (range[1] - range[0]) x clamp(age / dopplerSpeedGateMaxTime, 0, 1)`;
  - the nearest track passing both wins (at equal distance the later track in 0x16;
    in 0x19 each track takes its nearest free candidate, the earlier one at equal
    distance).
- No match, and not `onlyExisting`: a new track, after eviction if the list holds
  `min(limit, 32)` tracks.

**Eviction** (`1436be6a0` scores the newcomer, `1436be7c0` picks the victim). Score =
`targetTypeIdPriority` of the type id (config `+0x2e8`) + `enemyPriority` (`+0x300`)
if not a friend + `weaponTargetPriority` (`+0x308`) if a missile is assigned (tracks
only) + `notPassingFilterPriority` (`+0x304`) if it fails the pilot's target filter
(`radar+0xa4..+0xac`). The lowest-scoring track other than the active one is removed,
and only if its score is below the newcomer's.

**The two ways the files use it**

- 0x16 updateTargetOfInterest, on each targetDetected: associate as above, then run
  the filter update of 7.3 with the action's three blocks; a rejected measurement
  coasts the track. If the track is the active one and its id changed,
  activeDetectedTargetChange (12) is queued (`1436bfbc0`).
- 0x18 addTargetOfInterestCandidate stores each detection (0x70-byte record, at most
  32, the oldest dropped; a detection of an id already in the list replaces it); 0x19
  matchTargetsOfInterest then walks the tracks in order, gives each its candidate
  (identity or nearest in gates among unassigned candidates), starts tracks for the
  unassigned ones, updates or coasts as above, and empties the list. A track whose
  id equals the selected id `+0x8558` becomes the active track.

A new track record starts with id -1, start time 2.1e9 and tag `++(+0x55ac)`; its first
update initialises it from the measurement (7.3 step 1).

For chaff this means: a bundle is a separate detection in a scanning mode. Under gate
matching it can capture a track if it lies inside that track's position and speed
gates and is nearer the prediction than the aircraft's own detection; under identity
matching it can only start its own track.

### 7.9 Designation (how a lock starts)

Commands enter through `1436aff60(radar, ctx, command, t, insertIndex)`. Command 10
(designateTarget, event 31) carries a designation type, a direction, range, radial
speed, a weapon flag and an object id; the routine turns the direction into
azimuth/elevation in the radar frame and stores `+0x5518` (azimuth), `+0x551c`
(elevation), `+0x5520` (range), `+0x5524` (speed), `+0x5514` (type), `+0x5528`
(flag), `+0x5538` (object id). Command 0x13 (setTargetsFilter, event 40) stores the
pilot's filter `+0xa4..+0xac`; command 5 (stabilizationSwitch) toggles `+0x5544`.
The radar files then move from search to acquisition (centre and gates with source
targetDesignation, a short pattern), and the first targetDetected enters track
(addTargetOfInterest, setLastTargetOfInterestActive, updateActiveTargetOfInterest).
The arithmetic of the direction conversion was not transcribed.

### 7.10 Display contacts and selection (summary)

addTarget (0x10) appends a detection to the display contact list (`+0x7548` count,
`+0x754c`, 0x38 bytes each); with its `targetsOfInterestFirst` flag only detections of
tracked ids are added. Contacts and tracks share one pointer list (`+0x8350` count,
`+0x8358`, at most 64, the oldest contact dropped first).

updateActiveDetectedTarget (0x1c) keeps the selected id `+0x8558` while its entry is
recent (`1436aa3c0`), passes the pilot's filter (`1436af0c0`), lies in the cue box
(`1436c0410`) and inside the pattern coverage (`1436a5bb0`); otherwise it picks a new
entry (`1436c0530`), queues activeDetectedTargetChange (12), and, when the entry is a
track, makes it the active track. With nothing to pick, the selection and the active
index are cleared. These routines were read at their call sites only.

## 8. Illumination and weapon channels

State: `+0x5594` byte, `+0x5598` transmitter index (illuminating when `+0x5598 >= 0`
or `+0x5594` set), `+0x559c` time-out, `+0x55a0` time of the last refresh. After reset
(`1436aeda0`): off, time-out 0.

- **setIllumination** (0x2e), parameter flag (`illumination` / `transiver`) and
  `transmitter`: flag set and the file has an `illuminationTransmitter` (config
  `+0x1a8 >= 0`) -> `+0x5594 = 0`, `+0x5598` = that transmitter; otherwise
  `+0x5594` = flag and `+0x5598` = the action's transmitter (-1 when none).
- **setIlluminationTimeOut** (0x2f): `+0x559c = t + timeOut`, `+0x55a0 = t`.
- **checkIlluminationTimeOut** (0x30), parameters flag, `transmitter`, `pauseMax`:
  if `t - (+0x55a0) >= pauseMax` or `t >= +0x559c` -> off (`+0x5594 = 0`,
  `+0x5598 = -1`); else on as in setIllumination, and `+0x55a0 = t`.

In the radar files (55 of 64 have an illumination machine) that machine is active only
in track: `sarhMissileLaunch` -> setIlluminationTimeOut(60 s, per file); `update` and
`fsmActivate` -> checkIlluminationTimeOut; `fsmDeactivate` -> setIllumination(false).
So the radar illuminates from a semi-active launch until the time-out, only while a
track exists, and resumes after a re-lock if less than `pauseMax` has passed since it
last illuminated.

The sarhMissileLaunch event comes from radar virtual `+0x120` (section 3.3), called
for every sensor of the launcher by `14067e2f0` at launch (missiles with
`lockAfterLaunch`). The same call sets the weapon flag on the track with the missile's
tag and enforces `weaponTargetsMax` (fleet values 1 to 12).

A snapshot for other sensors is taken by radar virtual `+0x140` (`1436aef90`):
enabled, illumination flag, transceiver, pattern, signal, illumination transmitter
(`+0x85b8`), RC transmitter (`+0x85bc`), scan clock, centre. The emission routine
`1436ab0c0` (what an RWR hears) works from that snapshot.

## 9. Source names (RAD-12)

Names are interned at load in the global string table `14805f008`
(`14074c990` = find or add; the id is the insertion index, so it depends on load
order). The radar stores: the file's `name` (config `+0`), each transceiver's name
(`trans+0x14c`), each signal's `name` (`signal+0x98`), each transmitter's and the
illumination transmitter's `name` (`+0x58`); -1 when absent.

The emission record's name (`1436ab0c0`): signal name if present, else transceiver
name, else radar name; overridden by the illumination transmitter's name while it
radiates and the query asks for `illuminationBandMask` (`14805f1fc`); overridden by
the RC transmitter's name for `weaponRcBandMask` (`14805f1f8`). RWR group rows are
keyed by the same table (class bits and the RWR side: `recovery-warning-display.md`
section 6 on branch `seeker-cm-recovery`). A port must compare names, not carry the integers across
builds.

## 10. Coverage and what is not finished

| Row | State (also written into `MECHANICS-RECOVERY.md` on this branch) |
| --- | --- |
| RAD-02 (launcher radar) | RECOVERED. Scheduler, event machine, action table, scan clock and raster, detection path, brightness test, measurement error, clutter mode, track records, filter, loss rule, track-while-scan matching and eviction, stabilised frame, designation inputs, illumination; the arithmetic checked against the game's routines (section 11). What stays outside is listed below. |
| RAD-12 (source names) | RECOVERED. Radar side in section 9; receiver side in the sibling thread's warning write-ups. |
| LCH-02 (what the launcher must maintain) | RECOVERED. A track, the illumination state and the published rows; sections 7 and 8 with `recovery-launcher-handover.md`. The frame arithmetic is counted under RAD-02. |

Not read to the end (addresses are the continuation targets):

1. Not checked under emulation, read only: the identity-matching arm of the
   track-while-scan actions, the designation direction conversion in `1436aff60`,
   the conversion between pattern frames `1436d27b0`, the turret arm of the frame,
   and the glue of action 2 around the kernel (candidate list, packet fields). The
   kernel `144145740` itself belongs to the seeker work.
2. Display side: contact list (actions 0x10, 0x11), selected contact (0x1c..0x1e),
   cue actions 0x1f..0x25, elevation centre 0x27 beyond its sources, designation
   publishing 0x34..0x37, mode-name and scope actions. They decide what the pilot
   sees and which contact a designation picks, not what a missile receives.
3. World query `1405f90e0`, zone query `1436bd190` and ECM path `1405fa4f0`: read
   only at the call sites. No fleet aircraft carries an `ecm` sensor, so jamming has
   no source in the 96-jet fleet; the path itself is not verified.
4. The analytical ground routines `144144420` / `144144700` themselves (the seeker
   work has them "ported and test-prepared separately"; they are the ones the
   aircraft radar uses).
5. The naming of the ten difficulty bytes (6.3) rests on order and use.
6. The model used for the checks is in double precision; the game computes in single
   precision with its own sine and cosine. Agreement is to rounding (section 11), not
   bit for bit. A port that must be bit-identical needs the instruction-level
   lifting the seeker work uses.

## 11. Checked against the game's own routines

Tools (this branch, `fm-port/seeker-cm/tools/`):

- `radar_emu.py`: maps the installed executable lazily into a private emulator and
  calls any routine of it; world services a routine reaches for (the owner object,
  the unit registry flag, radar altitude) are replaced by fixed answers. No game
  process is involved.
- `launcher_radar_model.py`: the reading of sections 5 to 8 written out as a
  reference model.
- `launcher_radar_check.py`: feeds the same random inputs to both and reports the
  largest difference. Run: `launcher_radar_check.py --n 3000 --json <file>`.

Batch of 2026-12-14, 3,000 cases per check, seed 1, all 19 checks without a
disagreement (summary in `outputs/launcher-radar/check-summary.json`, 6 kB, not in
git):

| Check | What ran in the emulator | Result |
| --- | --- | --- |
| point, state, set, coast | `1436af3c0`, `1436bff30`, `1436afa70`, `1436bfe50` | angles within 3e-5 rad, range within 3e-5 relative |
| filter | `1436beb60`, both switches in every combination | 3,000 accept / reject / start decisions identical; state within rounding |
| frame | `1436a7110`, all stabilisation combinations | quaternion within 1e-6 (also 20,000 cases) |
| beam, phase, clamp | `1436a5e90`, `1436a6370`, `1436aab40`, `1436af190`, `1436a79e0`; pyramide, cone, none | within 1e-6 rad |
| track | interpreter `1436b1170`: actions 0x15, 0x26, 0x27, 0x29, 0x2a, 0x17 on one track | outcome identical; centre and gates follow the track |
| tws | interpreter: action 0x16, gate matching, with and without period scaling | choice of track identical in 3,000 cases |
| tws_batch | interpreter: action 0x19 over a candidate list | assignment identical in 3,000 cases (7,600 candidates) |
| clear | interpreter: action 0x14 | kept tracks, active index, selected id and event identical |
| illumination | interpreter: actions 0x2e, 0x2f, 0x30 in random sequences | state identical in 6,000 steps |
| priority | `1436be6a0`, `1436be7c0` | score and victim identical |
| brightness | the display-test instructions of action 2 with supplied sums | decision identical; values within 2e-7 |
| noise | the measurement-error instructions of action 2 with the engine tables | within 5e-5 of the amplitude |
| steps | scheduler `1430fbf30` with a recording sensor | intervals and clock identical; never more than five steps |
| events | dispatch `1436a3280` and tick `1436a3580` on hand-built state machines | first matching transition only, templates before actions, inactive machines skipped except for init, raised events handled before waiting ones |

Rounding. Rates are differences of positions tens of kilometres from the origin
divided by a 1/48 s interval; in single precision that alone is worth up to 0.4 m/s
of range rate, which is the largest difference seen. Two candidates or tracks at
exactly the same distance are separated by that rounding, so the checks avoid exact
ties.

What the checks changed in this document: the betta gain uses the square of `n`
(7.3); a cone pattern's radius is sin(width) (5); a targetInSight event carries one
phase and a frame number, not two phases (5); the stabilisation rule, including that
pitch is levelled only with the pilot's toggle or a mandatory pattern (7.7); the
centre is clamped into the gimbal after each centre action (5).

