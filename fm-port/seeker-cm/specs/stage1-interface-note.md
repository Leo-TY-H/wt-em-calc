# Interface note: engagement core and Fly it live

Status: **reviewed 2026-12-14**; the answers and the changes they cause are in section 8.
Written as a proposal for the thread that owns Fly it live
("Fly real jets in the live simulator"). This thread changes nothing in `WT-FM-LIVE`
or in the flight-model port. Per Leo's decision 5 it delivers a core and reviewed
patches; the Fly it live thread applies them.

Scope of the note: where the new code runs, the five connection points, what each side
owns, and the questions that need an answer before stage 2 (flares and chaff you can
drop) is built. The plan this belongs to is "Port plan: missiles, countermeasures and
warnings in Fly it live".

## 1. Fly it live today (read from `WT-FM-LIVE` at `c6e10091` plus its staged work)

- `app/live/fm-worker.js` runs `fm.wasm` in a Worker, one tick ahead of the missile.
  A tick message is `{tick, dx, dy, wheel, keys8, fl, hud}`; the reply is
  `{tick, state10, game_time, aim, look, throttle, p2, tick_ms}`.
- `app/missile-live-fm.js` runs the pipeline: at missile step k the page posts the
  inputs of tick k+1 and passes the state of tick k to `live_step_external(handle,
  state10, stop)` in `missile-engine.wasm` on the main thread. The engine receives
  the target as position, velocity and attitude only.
- The input log is `fm-input-log` version 2: per tick the mouse counts, the wheel, the
  8-key mask, `fl` and `hud`. A flight replays from it, natively too.
- The missile engine (`scripts/missile_model`, typed C++ from `scripts/missile_native`)
  is a port of client **2.59.0.34**. It already holds seeker managers from that build
  (`optical_manager*`, `optical_modes`, `optical_tracking`, `optical_prelaunch`,
  `radar_manager*`, `radar_modes`, `radar_search`, filters, illumination) and runs them
  with stand-in observation policies: `geometric_optical_observation.observe` and
  `geometric_radar.update`. `optical_observation.py` is the same build's clear
  point-target observation and is not connected to a scene.
- Any byte changed under `scripts/missile_model`, `scripts/missile_native` or the
  wrapper modules changes the engine fingerprint, so the native engine and
  `missile-engine.wasm` are both rebuilt (about 9 minutes) and the page reloaded.
- Keys: `KeyR` is "again" and only acts once a flight has ended. `KeyT` is free.

## 2. The engagement core (this thread)

`fm-port/seeker-cm/`: header-only C++17, no dependencies, built with
`-O2 -ffp-contract=off -fno-fast-math -fno-math-errno` natively (g++ 11.4) and with
clang to wasm32. Every component is compared with the game's own instructions
(`aces.exe` 2.61.0.69) byte for byte in the native build, Node and Chromium:
72 of 72 runnable comparisons pass (`specs/stage1-results.md`). Game data comes from
packets produced by the game's own loaders.

The core is two parts, because the aircraft runs in the Worker one tick ahead of the
missile on the main thread:

| Part | Runs | Steps | Needs | Produces |
| --- | --- | --- | --- | --- |
| Aircraft side | in the Worker, inside the FM tick | control record, release gate, decoy creation, decoy flight and burn, aircraft signature inputs, mass rows | the tick's countermeasure key bits; read access to the FM state | one **scene packet** per tick; remaining counts |
| Missile side | on the main thread, with the missile step | seeker step; launcher rows (ideal illuminator, later the radar); warning receivers | scene packets of ticks k-1 and k; the missile's body states | the seeker result for the engine; a display packet |

Nothing on the aircraft side depends on the missile, so running a tick ahead is safe.
The scene packet is a pure function of the input log and the start settings.

## 3. The five connection points

### 3.1 Flight-model export (FM port; applied by the Fly it live thread)

1. **Read.** `integration.patch`: one include of `fm_sensor_export.h` in
   `scripts/fm_live/fm_page.cpp` (the context lines still match today's file). It adds
   two read-only exports that use the runtime's own guest reader:
   `fm_sensor_roots(h, out[2])` gives the guest addresses of the unit and the FM, and
   `fm_sensor_read(h, address, out, n)` copies guest bytes. No store, nothing the P2
   stream covers changes. The signature adapter `fm_signature_source.h` lists every
   field it reads (engine, afterburner and nozzle state).
2. **Mass.** `ir_fm_integration_resources.patch` on the port's generated
   `src/gen/all_p01.cpp`: the countermeasure dispenser rows join the FM's resource
   collection, so a release lowers the aircraft's mass as in the game. The game
   refreshes those rows only on ticks with `tick % 44 == id % 44`
   (`specs/recovery-rng-and-mass.md` section 5). Not needed before decoys can be
   dropped; needed for stage 2's gate.

The two comparisons that check these (`fm_export_validate.py`, `fm_refresh_validate.py`)
build a patched `fm.wasm` from the port's source and compare it with the installed
module on all 96 jets. They need the port's source tree, so they run where that tree
is, with the Fly it live thread.

### 3.2 Seeker step (missile engine; applied by the Fly it live thread)

The game calls one seeker function per missile tick from the missile's guidance parent:
`144151df0` for infrared (called from the parent `14402dc30`), and the radar seeker
from its parent. Proposed seam: **that call**. The engine keeps launch, motor, body,
guidance law, fuze and its own parent; the call it makes for the observation goes to
the core instead of the geometric policy.

Contract of the call, as the game makes it (infrared; `ir_manager.h` documents every
argument and `tools/ir_manager_oracle.py` records the game's own argument order):

- in: the seeker's 104-byte state; the missile body at the old and the new tick
  (44 bytes each: position, quaternion, velocity, time); the seeker mode; the
  designation record (28 bytes); the query and suppress flags; one time value from
  the parent's state;
- out: the new seeker state; head angles; angular rate; the observation
  (measurement direction, strength, auxiliary vector, up to 8 reported sources);
  the tracking flag and the part index.

The scene the seeker looks at (aircraft, decoys, sun, ground) is given to the engine
before the step as two scene packets. The seeker state is an opaque block the engine
stores per missile.

See section 5 for the one open choice here.

### 3.3 Worker tick (page; applied by the Fly it live thread)

Per tick, in the game's order (`specs/recovery-frame-order.md`):

1. the tick's keys become one control record;
2. `fm_step_record` (unchanged);
3. the mass rows are refreshed on a refresh tick;
4. the release gate runs; a release creates decoys and draws from the shared random
   stream (two steps per release, `specs/recovery-rng-and-mass.md`);
5. decoys move and burn;
6. the aircraft's signature inputs are read through `fm_sensor_read`;
7. the scene packet is written and travels with the tick's reply.

The aircraft-side core is its own wasm module (`cm-core.wasm`, working name) with a C
interface of this shape: `cm_start(settings)`, `cm_tick(tick, key_bits)`,
`cm_scene(out)`, `cm_counts(out)`, `cm_digest()`. It imports one function,
`fm_read(address, out, n)`, which the Worker binds to `fm_sensor_read`. Target cost:
well under 1 ms a tick without decoys in the air; measured figures come with stage 2.

### 3.4 Input (page; applied by the Fly it live thread)

Two more keys while the pointer is locked: **R** releases flares and **T** releases
chaff (Leo's decision 4). They are not flight-model keys and do not enter `keys8`.
Each tick carries two bits, "flare key held" and "chaff key held", sampled with the
tick like the other inputs. `KeyR` keeps "again" after a flight has ended.

The log needs those two bits per tick and the start value of the shared random
stream, which means a new log version. Old logs replay as "no key pressed".

### 3.5 Page (page; applied by the Fly it live thread)

The page draws what the packets say and feeds nothing back: decoys (position, kind,
burning or not), remaining flare and chaff counts, later the two warning displays
(`specs/recovery-warning-display.md`). The export gains the countermeasure bits, the
random start value and a digest of the scene per tick.

## 4. Replay and identity

- One clock: the numbered 48 Hz tick. The page interpolates for drawing only.
- Same input log, same scene digests, natively and in the browser. This thread
  provides a native driver for the aircraft-side core that replays an exported log
  next to the native FM driver.
- The core has its own source hash, shown in the export next to the engine's
  fingerprint and the FM module hash.

## 5. Open choice: which seeker code runs

The engine's seeker modules are from build 2.59.0.34 and are verified by the engine's
own methods. The core's are checked against 2.61.0.69. Three ways to connect them:

| | What runs | Engine change | Risk |
| --- | --- | --- | --- |
| **A (proposed)** | Core seeker at the game's seeker call; the engine keeps its parent and controls | The observation call is redirected; the seeker state becomes an opaque block | Parent from one build, seeker from another. Covered by running the engine's parent against the core's 2.61 parent comparison |
| B | Core replaces parent and seeker; the engine's orientation, guidance and propulsion controls become services of the core's parent | Larger: the parent's state moves to the core | One build for the whole seeker chain, most work in the engine |
| C | The engine's own 2.59 seeker modules; the core supplies only the scene | Smallest | Two unlike observation models; the 2.59 one has no sun, background or finite-size handling |

A is proposed because it cuts at a call the game itself makes, keeps the engine's
flight code untouched, and leaves each side verifiable on its own. This choice does
not affect stage 2.

## 6. What stage 2 needs

Stage 2 is flares and chaff you can drop; the missile still sees through them.

- From the Fly it live thread: 3.1 (read export, then the mass patch), 3.3, 3.4 and
  the decoy and counter drawing of 3.5. No missile engine change, so no engine
  rebuild.
- From this thread: the aircraft-side core with its packets for the first jets, the
  scene packet layout, the native replay driver, and the stage's comparisons.

## 7. Questions for the Fly it live thread

1. Is a second wasm module in the Worker acceptable, with `fm_read` bound to
   `fm_sensor_read`, or should the aircraft-side core be linked into `fm.wasm`?
2. Can the read export go into the next `fm.wasm` build as it stands?
3. Can the mass patch be applied to the port's generated source, or does the
   translator have to produce it?
4. Does a new log version with two key bits per tick and one random start value fit
   the log's run-length form and the native replay driver?
5. For section 5: how does the typed engine bind its observation step, and is option
   A workable there?
6. Which unit id (`unit+8 & 0x7ff`) does the snapshot's aircraft carry? It sets the
   phase of the mass refresh and enters the per-shot seeds.

## 8. Answers from the Fly it live thread (2026-12-14) and what changes

Source: project file `fm-port/seeker-cm-answers.md`. Base for every patch from now on:
the camera-lag delivery `fm-port/camlag/deliver/` (page patch `C.patch` over the
flat-ground tree, `fm.wasm` f0a006f4, input log version 3 with the screen aspect).

1. **Second module: accepted.** `cm-core.wasm` in the Worker, `fm_read` bound to
   `fm_sensor_read`. `fm.wasm` is translator output gated on 96 jets and is not linked
   with anything else.
2. **Read export: accepted.** Rebased: `deliver/stage2/fm_sensor_export.patch` adds
   `scripts/fm_live/fm_sensor_export.h` and one include to the camera-lag
   `fm_page.cpp` (blob ede906e). It goes into the next `fm.wasm` build with a check
   that P2 is unchanged on the gates.
3. **Mass: not as a patch on generated source.** `src/gen` is never edited by hand.
   The change is delivered as run-tree Python plus a host-input specification; that
   thread runs the translator and re-gates all 96 jets. Because a release changes the
   FM's mass, the FM step itself must see it (FMIN bits or a host input), not only
   the core. `ir_fm_integration_resources.patch` is withdrawn.
4. **Log: version 4.** Two key bits per tick in the run-length rows, the random start
   value in the header, old logs load as "no key". The FMIN record is 88 bytes with
   flag bits 0 to 5 in use; whatever the FM step needs for item 3 goes into FMIN too
   so the native FM driver replays it.
5. **Seeker choice: not theirs to answer.** The missile engine belongs to the thread
   "Make launch envelope truly high fidelity". Option A is workable only if the
   seeker call's contract is shown to be identical in 2.59.0.34 and 2.61.0.69. Leo
   has not chosen between A, B and C. Stage 3 matter.
6. **Unit id:** answered later the same day: `unit+8 & 0x7ff` is 1 in the base Gripen
   start and in all 96 jets.

Consequences for stage 2: the core takes its key bits from the Worker and also hands
the FM step what item 3 needs; the mass change waits for the run-tree form; the unit
id is a start setting of the core, 1 for every jet today.

## 9. Addition 2026-12-15: the flare and chaff sliders

Leo chose the game's slider. For the setup page: one slider per entry of
`deliver/stage2/cm_sliders.json` for the chosen jet with `kind` "pair": range 0 to `max`,
step 1, start at `default_first`, left half flares, right half chaff. `fixed` entries show
their load without a slider. The page shows the numbers the core reports as loaded, not
`guns * x` (they differ on the Gripens; `specs/recovery-cm-slider.md`). The slider values
are start settings of the core and go into the input log's header, next to the random
start value.
