# Launcher hand-over to a radar missile, and the ideal illuminator stand-in

Authority: installed `aces.exe` 2.61.0.69 (SHA256 `fe6c093c...f821d6`), installed
data 2.61.0.71. Addresses are virtual addresses in that build. Continuation of the
stopped recovery; Leo decided on 2026-12-13 that Fly it live first uses an
**ideal illuminator** as a temporary stand-in for the launcher's radar, to be
replaced by the full radar model later (RAD-02, RAD-12).

Nothing here is ported or executed. It is a reading of the game code.

## 1. What the missile takes from its launcher

A radar missile reads four things from the launching unit and nothing else.
Transmitter power, band and beam shape are **not** among them: they are the
missile's own `radarSeeker/transmitter` block (AIM-7F: `power 200`, `band 8`,
`antenna/angleHalfSens 10`, `sideLobesSensitivity -30`), loaded by `14413a260`.

| Input | Where the missile reads it | Meaning |
| --- | --- | --- |
| Launcher handle | context `+8`, virtual `+0x40` non-null | Launcher exists. Null handle or null result = no launcher: no illumination frame, no datalink. |
| Launcher pose | handle virtual `+0x68`: position (3 doubles), quaternion (4 floats at `+0x18`) | Source of the illumination and origin of the beam. |
| Launcher velocity | handle virtual `+0x80` (3 doubles) | Source velocity for Doppler; added to the row velocity in datalink updates. |
| Target rows | context `+0x10` -> {pointer, count}; rows are 80 bytes | The launcher's published target list (section 2). |

Two integers also come from the host, context `+0xc0` and `+0xc4`: this
missile's order among the launcher's missiles in flight, counted from the first
and from the last. They are compared with `datalinkChannelsMax` (section 4).

## 2. The 80-byte target row

Layout from the network reader `14410dcf0` (called by the control packet reader
`140d9dbd0`, at most 8 rows, 4-bit count) and from the local builder
`140d878d0`:

| Offset | Type | Content |
| --- | --- | --- |
| `+0x00` | u8 | Designation source type of the sensor (sensor virtual `+0x40`). Radar: `6`. Names from `1434ee600`: dummy, crosshair 1, camera 2, helmet 3, ins 4, sensor 5, radar 6, radarSs 7, esm 8, shellFpv 9. Radar instance `1436a9b30`: byte `+0xa0`, else config `+0x2b1`; a config value 6 gives 6 for a radar-class transceiver, 8 for class 2, 5 otherwise. A point designation row uses `0xff`. |
| `+0x01` | u8 | 0 for sensor rows. |
| `+0x02` | bool | Row carries its own origin. Radar rows: 0. |
| `+0x04` | float3 | Origin, when `+0x02` is set. |
| `+0x10` | bool | Point valid (the sensor mode measures range). |
| `+0x14` | float | Time of the measurement. |
| `+0x18` | float3 | Target point, world, when point valid. |
| `+0x24` | float3 | Direction, when point not valid. |
| `+0x30` | bool | Radial speed measured (mode byte 2). |
| `+0x34` | float3 | Velocity **relative to the launcher** (point valid), or angular rate vector (not valid). |
| `+0x40` | bool | 1 only on the point designation row. |
| `+0x44` | float | -1 unless set (8-bit quantised on the wire). |
| `+0x48` | bool | **Illumination on.** |
| `+0x49` | bool | This is the sensor's selected target. |
| `+0x4a` | u8 | Channel tag of the target (radar target record `+0x88`). |
| `+0x4c` | u32 | Target id, -1 if none. |

### How the game fills a radar row

1. `140df9134` clears the pending count (FM `+0x4280`) every frame; for a locally
   controlled unit `140d878d0(unit, FM+0x39e8)` rebuilds the rows (block-relative
   count `+0x898`, rows `+0x89c`). The tick commit copies them to FM `+0x33a0/+0x33a4`.
2. The builder walks the unit sensor list (unit `+0x1190`, count `+0x1198`), asks
   each sensor for its target count (virtual `+0xd0`, radar `1436aa440` = radar
   `+0x55b0`) and for target k (virtual `+0xd8`, radar `1436aa790`), into a
   0x74-byte descriptor. At most 8 rows.
3. Radar descriptor (`1436aa790` -> `1436aa450` -> `1436a9d10`), from the radar's
   0x8c-byte target record (array at radar `+0x55b4`):
   - origin = launcher position at the request time + launcher rotation x antenna offset (radar `+0x28`);
   - direction = measured azimuth/elevation (record `+4`, `+8`) applied in the radar frame (`1436a3e90`, `143668c80`);
   - range = record `+0x14`, radial speed = record `+0x18`, time = record `+0x2c`, id = record `+0x28`;
   - three mode bytes from the current scan mode (config `+0x38`, stride 0x9c): usable, range measured, radial speed measured;
   - **velocity is taken from the tracked object itself**: registry `14805f060` lookup by id, virtual `+0x38` gives its position and velocity; the descriptor stores the transverse part of (object velocity - launcher velocity) divided by range, and the radial closing speed. Direction and range are radar measurements; velocity is not filtered;
   - `+0x70` selected: k equals radar `+0x6738`, or the id equals radar `+0x8558` when no index is selected;
   - `+0x71` illumination: radar `+0x5598 >= 0` or radar byte `+0x5594`;
   - `+0x72` tag = record `+0x88`.
4. Row admission (end of `140d878d0`): descriptor usable byte = 1, and
   (selected or byte `+0x73`), and not (flag bit 0x10 set while illumination on and not selected).
5. Row point = unit position at the measurement time (`140e4bf40`, history at unit `+0x50`)
   + direction x range. Row velocity = range x transverse rate + radial speed x direction,
   that is the relative velocity of the tracked object.
6. The committed rows reach missiles through unit `+0x1420` (pointer) and `+0x1428`
   (count) only while unit `+0x16b0` has mask 4 set (`140dff501`); otherwise both are zero.

### When the radar counts as illuminating

Radar `+0x5594` / `+0x5598` are written only by the radar's state-machine actions
(interpreter `1436b1170`): action `0x2e` sets them (illumination flag, or the
config's illumination transmitter index `+0x1a8`), action `0x2f` arms a time-out
(`+0x559c`, `+0x55a0`), action `0x30` refreshes or clears on time-out. The
serialiser `1436ae5c0` copies them. Which radar states run these actions is part
of the full radar model (RAD-02).

## 3. Semi-active illumination frame

Parent `145524c20`: when seeker property `+0x84` (semi-active) is set the
transmitter frame comes from `1455218d0`; otherwise from the missile's own pose.

`1455218d0(ctx, props, navState, time, reconnect, out)`:

1. Launcher must exist (section 1), else the frame is invalid.
2. Tag = missile tag (navigation state `+0x28`). It is forced to 0 when
   `reconnectDatalink` (props `+0x490` bit 0) is set or when not
   (`inertialNavigation` and `datalink`) (props `+0x2d`, `+0x48d`).
3. First row, in list order, that passes:
   - flight (`reconnect` = 0, as the parent passes): row `+0x48` set, and tag equal to row `+0x4a` when the tag is non-zero (then `+0x48` must be exactly 1);
   - `reconnect` = 1: row `+0x48` set, or (row `+0x00` not `0xff` and row `+0x49` set), with the same tag rule.
4. Beam direction (`143666830`): lag = clamp(time - row time, +-`designationLagCompensationMax`).
   The limit is global `147b24688`, loaded by `1434ee860` from `config/gameplay` `seeker`,
   installed value **0.2 s**. Point valid: normalise(point - origin + relative velocity x lag),
   origin = row origin if the row has one, else the launcher position. Not valid:
   normalise(direction + rate x lag).
5. Gimbal clamp (`14067de90`): the launcher's sensor whose type equals row `+0x00`
   corrects the direction through virtual `+0x118`. Radar `1436ad950`: convert to
   azimuth/elevation in the radar frame, clamp to the limits of the current scan
   pattern (config `+0x20`, stride 0x68, index radar `+0x54`; fields `+4`/`+0xc`
   azimuth, `+8`/`+0x10` elevation), convert back. No pattern selected: unchanged.
   The lookup resolves the launcher by id (registry `147bbe898 +0x350`), with a
   crew/owner indirection (`14067b740`).
6. Output (0x40 bytes): valid; beam direction `+4`; basis `+0x10..+0x24` built from
   the direction; source position `+0x28` (row origin or launcher position);
   source velocity `+0x34` (launcher velocity).
7. No row passes: valid 0, identity basis. The seeker then gets no illumination.

## 4. Datalink (inertial mid-course updates)

Navigation properties (props `+0x488`, loader `14550a8e0`): `inertialNavigationDriftSpeed`
`+0`, `gnss` `+4`, `datalink` `+5`, `reconnectDatalink` `+8`, `datalinkChannelsMax` `+0xc`,
`keepDatalinkChannelsForLast` `+0x10`, `indicateOnHud` `+0x14`. Source mask: seeker
`designationSourceTypeMask` (props `+0x45a`, a bit per source type of row `+0x00`).

Row selection (`14550fba0`, and inline in `14550b4f0`): `datalink` set, the missile's
order (context `+0xc4` if `keepDatalinkChannelsForLast`, else `+0xc0`) below
`datalinkChannelsMax`, then the first row whose type bit is in the mask, with point
valid, and row `+0x48` = 1 (`reconnectDatalink`) or row `+0x4a` = missile tag.

Update (`14550b4f0`, while the seeker is not tracking): point = row point +
(row velocity + launcher velocity) x lag, same lag clamp; velocity = row velocity +
launcher velocity. Projection `14550ab90` uses the row origin or the launcher
position as the provider position for a semi-active missile.

Launch notification `14067e2f0` (only when `lockAfterLaunch` = 1): every sensor of
the launcher gets virtual `+0x120(tag, flag)`.

## 5. The ideal illuminator stand-in

The stand-in replaces **only the row producer** (sections 2.3 to 2.6). Everything in
sections 1, 3 and 4 runs as the game runs it, so the full radar later replaces one
function and nothing downstream changes.

Per physics tick, for a scripted launcher engaging one aircraft:

| Field | Stand-in value |
| --- | --- |
| Launcher handle, pose, velocity | The scripted launcher's own state. |
| Rows published (unit `+0x16b0` mask 4) | Always, while the launcher exists. |
| Row count | 1. |
| `+0x00` type | 6 (radar). |
| `+0x02` origin | 0, no own origin. |
| `+0x10` point valid | 1. |
| `+0x14` time | Current time (lag 0). |
| `+0x18` point | True position of the engaged aircraft. |
| `+0x30` | 1. |
| `+0x34` velocity | True aircraft velocity minus launcher velocity (this is what the game stores too). |
| `+0x40`, `+0x44` | 0, -1. |
| `+0x48` illumination | 1. |
| `+0x49` selected | 1. |
| `+0x4a` tag | The missile's tag (0 with a single target). |
| `+0x4c` id | The aircraft's id. |
| Missile order `+0xc0` / `+0xc4` | Index of the missile among the launcher's missiles in flight. |
| Gimbal clamp | Applied when the launcher's radar limits are supplied; otherwise the beam points at the aircraft. |

What the stand-in leaves out, all of it on the launcher's side:

1. Whether the launcher's radar can detect and keep tracking the aircraft (range,
   Doppler notch, ground clutter, chaff and jamming acting on the launcher's radar).
2. The radar state machine that turns illumination on and off, with its time-out.
3. Track transfer: a real track can move to a chaff bundle, after which the row
   point, velocity and beam follow the chaff.
4. Measurement cadence: a real row holds the last measured direction and range,
   up to a scan period old, with lag compensation capped at 0.2 s.
5. Several targets and tags (track-while-scan launches).

The missile's own seeker, its receive chain, chaff, notch, clutter and multipath
are not affected: they run on the frame the stand-in supplies.

## 6. Open

- Radar target record production and the states that set illumination (RAD-02).
- Radar frame transform `1436a3e90` and the scan-pattern table used by the clamp.
- Sensor virtual `+0x120` body (radar `1436ade50`) for lock-after-launch.
- Producers of the missile order integers (context `+0xc0`, `+0xc4`).
- Source name and label identities (RAD-12).
