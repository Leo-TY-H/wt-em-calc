# Stage 2 delivery: flares and chaff in Fly it live

For the thread that owns the page and the flight model. Base: the camera-lag tree
(`fm-worker.js` as of 2026-12-14, `fm_page.cpp` blob ede906e). Nothing here edits a file of
that tree; the patches are for that thread to apply. No missile-engine change.

## What it is

`cm-core.wasm` is the game's own weapon, launch and projectile code for the flare and chaff
dispensers (aces.exe 2.61.0.69), translated to C++ by machine, on the game's own object
images. It runs in the flight-model Worker, once after each tick. It reads the aircraft's
pose and never writes to the flight model.

| File | Where | What |
| --- | --- | --- |
| `cm-core.wasm` | `app/live/cm/` | the core |
| `cm-units.bin.gz` | `app/live/cm/` | start state of the dispensers of 95 jets |
| `cm_core.mjs`, `cm_live.mjs` | `app/live/cm/` | host modules |
| `cm_sliders.json` | `app/live/cm/` | sliders of each jet for the setup page |
| `manifest.json` | `app/live/cm/` | SHA-256 of the files |
| `fm_sensor_export.patch` | `scripts/fm_live/` | read export for `fm.wasm` (needs a rebuild) |
| `fm-worker.patch` | `app/live/fm-worker.js` | loads the core and runs it each tick |

## Steps

1. **Flight model build.** Apply `fm_sensor_export.patch`, add `fm_sensor_roots` and
   `fm_sensor_read` to the export list of `build_fm.sh`, rebuild. The two functions only
   read; P2 must be unchanged on the gates.
2. **Worker.** Apply `fm-worker.patch`. The load message may carry
   `cm: {base, manifest, sliders, random}`; without it nothing changes. Each tick message
   may carry `cm`: bit 0 = R held (flares), bit 1 = T held (chaff). Each reply then has
   `cm: {counts, decoys}`.
3. **Keys.** R and T while the pointer is locked, sampled with the tick like the other
   keys. Send "held", not "pressed": the core applies the game's rules. One press gives one
   release, and the next needs a tick without the key.
4. **Log, version 4.** Two bits per tick, and in the header the random start value and the
   slider values. Old logs load with no keys. Same log, same digests: the digest reply
   carries the core's state digest in `cm`.
5. **Setup page.** One slider per entry of `cm_sliders.json` for the jet with `kind`
   "pair": 0 to `max`, step 1, start at `default_first`; left of the handle flares, right
   of it chaff. `fixed` entries have no slider. Pass `sliders: {launcher: value}`. Show the
   counts the core reports, not slider times dispensers: they differ on the Gripens.
6. **Drawing.** `decoys` is everything in the air: `position` and `velocity` in world axes
   of the flight model, `chaff` true or false, `birth` in seconds of flight, `lifetime`,
   `cloudRadius` (metres, chaff only). Interpolate between ticks for drawing only. A flare
   burns for its whole life. There is no ground contact in the game's code for these
   rounds: one that reaches flat ground keeps falling, so hide it below the surface.
7. **Mass.** See below. Until it is wired, the jet flies with constant mass.

The Mirage 4000 has no dispensers in its common weapons, so `create` returns null for it
and the reply's `cm` is null. `fm-worker.patch` uses `saab_jas39c` when no unit is named,
as the base snapshot does.

## Mass rows

In the game the flight model asks each weapon for its mass, position and drag
(`1431a06f0`) and then sums them (`1431f3c70`). For the player's jet this happens every tick;
`tick % 44 == unit id % 44` is the branch for less detailed units (corrected 2026-12-16 from
the 2.59.0.92 listing, project file `fm-port/cm2b/CM2B.md`). The
refresh runs inside the flight-model step, before the weapons fire in the same tick, so it
sees the state after the previous tick's weapons.

`CmLive.mass()` returns exactly what the game's getters return: `rows`, 36 bytes per
dispenser (mass f32 at 0, position f32x3 at 0x14, word 0xff00 at 0x20, the rest zero), and
`drag`, the sum for FM `+8248` in 2.61 numbering. It is summed as the game does: floats, from
zero, in the order of the weapon array. It equals the game's value as long as no other weapon
has rows; if other weapons are added, the drag must be added weapon by weapon instead. Host input needed: before
`fm_step_record` of each tick, the rows and the drag from after the previous tick. The
rows depend only on the log and the core, so a native replay can either run the core beside
the flight model or take them from the record. The size of the effect: a Gripen's standard
load is 92 rounds of 1 kg.

Form of the flight-model side (run-tree Python) is that thread's choice, as agreed on
2026-12-14.

## Checks done here

See `specs/stage2-results.md`. To try the core with the real flight model without the
page: `node tools/cm_live_node.mjs FM_DIR cm-core.wasm cm-units.bin.gz KEYS TICKS`.