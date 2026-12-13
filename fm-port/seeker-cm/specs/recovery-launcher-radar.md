# Launching aircraft's radar: recovered model

Authority: installed `aces.exe` 2.61.0.69 (SHA256 `fe6c093c...f821d6`), installed
data 2.61.0.71. Addresses are virtual addresses in that build. Branch
`launcher-radar-recovery`, worktree `WT-FM-RADAR`. This file continues
`recovery-launcher-handover.md` (the missile's side of the hand-over) and covers the
launcher's side: RAD-02, RAD-12 and the rest of LCH-02.

Nothing here is ported or executed. It is a reading of the game code. Every statement
names the routine it was read from; items not read to the end are listed in the last
section.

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
2. If the radar is not enabled and a pattern is selected, the scan clock is carried
   forward so that the phase does not advance while off:
   `phase = ((phase - floor(dt*rate + phase)) * k + dt) * rate`, `+0x58 = t1`
   (`dt = t0 - (+0x58)`, `rate` = pattern `+0x58`, `k` = pattern `+0x54`).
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
| 0x01 | scan | Advances the beam over the tick, enumerates candidates, queues targetInSight for each candidate the beam passes, queues scanFinished when the frame wraps. Section 5. | structure |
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
| 0x14 | clearTargetsOfInterest | Track deletion; section 7.5. | full |
| 0x15 | updateActiveTargetOfInterest | Filter update of the active track; section 7.3. | full structure, numerics partly |
| 0x16 | updateTargetOfInterest | TWS: match one detection to the track list (374 lines). | no |
| 0x17 | extrapolateTargetsOfInterest | Coast every track to the tick time; section 7.4. | full |
| 0x18 / 0x19 | addTargetOfInterestCandidate / matchTargetsOfInterest | TWS candidate list `+0x6740`, `+0x6744` and frame-end matching (525 lines). | no (earlier build: radar document) |
| 0x1a | setLastTargetOfInterestActive | `+0x6738` = count - 1. | full |
| 0x1b | setTargetDesignationRange | Cue limits `+0x54d0..+0x5510`. | skim |
| 0x1c..0x1e | updateActiveDetectedTarget, setNext..., setDetectedTargetActive | Selected contact `+0x6738`, `+0x8558`. | skim |
| 0x1f..0x25 | setCue* | Cue block `+0x5568..+0x5584`. | skim |
| 0x26 / 0x27 | setCenterAzimuth / setCenterElevation | Scan centre `+0x553c`, `+0x5540`; sources 0 constant, 1 activeTargetOfInterest (filtered track angle), 2 activeDetectedTarget, 3 targetDesignation (`+0x5518`, `+0x551c`), 4 designationCue, 5 body. | 0x26 full except cue arithmetic; 0x27 skim |
| 0x28 | setCenterToAim | Scan centre from the aim direction (3 uses). | no |
| 0x29 | setDistGatePos | Range gate; section 6.2. | full |
| 0x2a | setRelSpeedGatePos | Speed gate, same sources. | skim |
| 0x2b | setAngularSize | `+0x5560`, `+0x5564`. | skim |
| 0x2c | setWeaponDetectionAllowance | `+0x558c` = constant, or the command flag `+0x5528`. | full |
| 0x2d | setDesignatedTarget | `+0x5588` = `+0x5538` or -1; with `aiOnly` it is skipped for a human-flown owner. | full |
| 0x2e..0x30 | setIllumination, setIlluminationTimeOut, checkIlluminationTimeOut | Section 8. | full |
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
   - other types: `1436bd4b0` when the tick covers a whole frame, else `1436bd840`
     for the part of the raster swept between the two phases of the tick (beam
     position `1436a6370`).
   Each hit queues targetInSight (6) carrying the owner snapshot, the centre, the
   pattern index, the phases, range, radial speed, the object id (-1 unless
   `singleTargetScan`) and the track index.
5. scanFinished (4) is queued when the phase wraps in this tick (every tick for
   type 0).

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
the gates above, `rangeMult`, and the difficulty switches (`147b2626e` with the
signal's `groundClutter` `signal+0x18` and `groundAsTarget` `+0x24`; `147b26272..75`
with `groundMultipath` `signal+0x19`). Unlike the missile, the aircraft radar passes
its own line-of-sight cache (`radar+0x85f8`): with one candidate the terrain ray
result is reused for `radarLosCheckTimeOut` (1 s, `14805fdb4`; fields `+0x85d8`,
`+0x85e0`, `+0x85e8`).

Kernel false -> targetNotDetected (8). Kernel true -> brightness test. With
`N = I + S_min` (`S_min` = `trans+0x88`) and the signal's three `dynamicRange`
constants (`signal+4` an upper clamp, `signal+8`, `signal+0xc`, all derived from
`dynamicRange` [D0, D1] in `1436977b0`):

    x = min(S / N * rangeMult^4 + 1, signal[+4])
    b = (f(x) + 1) * signal[+0xc]
    detected only if b > 1.5 * signal[+0xc] * (f(clutter term) + 1)

`f` is the two-argument power routine `146c6e9a0`; its second argument and the clutter
argument were not traced here (the earlier document, on build 2.59.0.86, gives a
log-compressed `S/N + 1` against `C/N + 1`). 1.5 = `146c7b50c`. Failure ->
targetNotDetected.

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
`148054770`) evaluated at `(seed_k * 146ca5c80 + t) * radarErrorSpeed` (0.15,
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

Gains are step-independent: with `n = min(elapsed x (1/dt), 10)` (10 = `1472ab004`),
`alpha_eff = 1 - (1 - alpha)^n` and `betta_eff = 1 - (1 - betta)^n` (power routine
`146c6e9a0`); `n <= 0` gives gains of 1. A limit that is not yet active is 2.1e9
(`1472a92b4`).

1. A record whose start time is not before the measurement is **initialised** from
   the measurement (angles, range, speed, id, pose, rates from `1436af3c0`) and the
   update succeeds.
2. Otherwise the state is predicted to the measurement time and three tests run in
   this order: radial speed, range, direction. For each, with
   `k = min(1, coasted time x 1/inertialTimeMax)` and `limit = pair[0] + (pair[1] -
   pair[0]) x k`, active only once the filter has run longer than its time-out:
   `d = betta_eff x innovation / elapsed` must satisfy `|d| < accelLim x elapsed`
   and `|rate + d| < rateLim`. (Direction uses the vector form of both; its limits
   are multiplied by the predicted range.)
3. All three pass: the state is corrected (alpha on the value, beta on the rate), the
   coasted time and the rejected byte are cleared, **the record's id becomes the
   measurement's id**, and the pose and time are refreshed.
4. Any test fails: the rejected byte is set, nothing else changes, and the caller
   coasts the record instead (`1436bfe50`).

`compensateErrorForTracking` (`14805fee1`, installed true) removes the stored error
values from the state before the update and adds the new ones after it;
`interpolationForSanityCheck` (`14805fee0`, installed true) selects how the coasted
time enters the tests.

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
  `1436a7110(owner rotation, pattern, centre +0x553c, +0x5544, owner stabilisation
  flag 14067b8d0, turret angle)`. The turret angle is 0 for the fleet (no radar has a
  turret index, `current-radar-connected.md`). `1436a7110` splits the owner rotation
  into heading, pitch and roll, holds the frame level within the pattern's
  `pitchStabLimit` / `rollStabLimit` / `yawStabLimit` (pattern `+0x14..+0x1c`,
  `pitchStabMandatory` `+0x20`) and returns the gimbal box; its arithmetic is
  vectorised and was not transcribed.
- `1436af3c0(pose, record)`: world point = antenna position + range x (frame rotated
  by azimuth then elevation); target radial speed = record speed - direction . owner
  velocity.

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

| Row | State after this pass |
| --- | --- |
| RAD-02 (launcher radar) | Scheduler, event machine, action table, detection path, track records, filter logic, loss rule, illumination: recovered. Open: items below. |
| RAD-12 (source names) | Radar side recovered (section 9). The RWR table side is WARN-01 (sibling thread). |
| LCH-02 (what the launcher must maintain) | Illumination states and the launch notification recovered (section 8). Open: stabilisation arithmetic inside `1436a7110`. |

Not read to the end (addresses are the continuation targets):

1. Scan geometry: beam position `1436a6370`, in-sight tests `1436bd4b0` /
   `1436bd840`, frame `1436a7110`, centre clamp `1436af190`, radar frame `1436a3e90`.
   Needed for search and acquisition timing; single-target track does not use them
   beyond the frame.
2. Filter arithmetic in `1436beb60`: gains and tests are in section 7.3; the
   operation order of the state correction, the back-conversion `1436afa70` and the
   initial rates `1436d2350` were not transcribed.
3. Track-while-scan: actions 0x16, 0x18, 0x19 and eviction `1436be6a0`. The earlier
   document describes action 0x19 on build 2.59.0.86; it has to be re-read here.
4. Centre and cue actions 0x26, 0x27, 0x1f..0x25, speed gate 0x2a, designation
   actions 0x34..0x37 and the command path `1436c4240` / `1436aff60`.
5. World query `1405f90e0` (scan candidates) and ECM path `1405fa4f0`: read only at
   the call sites. No fleet aircraft carries an `ecm` sensor, so jamming has no source
   in the 96-jet fleet; the path itself is not verified.
6. The compression function and clutter argument of the brightness test (6.3) and the kernel's clutter mode for the
   aircraft radar (sampled or analytical per signal).
7. Nothing was executed. Numerical identity needs the emulation oracles the seeker
   work uses.
