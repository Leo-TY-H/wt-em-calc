# Stage 3 design: infrared missiles that see the flares

Leo chose option B on 2026-12-17: the whole 2.61.0.69 seeker, parent included, replaces the
engine's 2.59.0.34 seeker chain in Fly it live. Motor, body, steering controllers and fuze
stay in the missile engine. First missiles: AIM-9L, AIM-9M, R-73. The launch envelope and the
missile simulator keep the engine's own seeker; only a live session with a scene uses this.

## 1. The seam

Engine side (read from `scripts/missile_native/typed/` of WT-FM-LIVE, not changed here):

- `flight_update` moves the body, then calls `optical_guidance_update(P.optical, S.optical,
  old, new, elapsed, clocks, target, context_value, ...)` and copies `fins`,
  `orientation_auxiliary` and `factors` into `S.controls` for the next body step.
- `optical_guidance_update` is the 2.59 form of the parent `14402dc30`. It calls three
  services of the engine: `orientation_service`, `guidance_service`, `propulsion_service`.

Core side: `ir_manager.h` is the same parent from 2.61 (384 of 384 comparisons equal in
stage 1) and leaves exactly those three as callbacks (`IrManagerServices::orientation`,
`guidance`, `propulsion`).

So B replaces that one call. Body packets in, eight control values out, three callbacks in
between. Nothing inside `flight_update` moves.

| Engine value | Core value |
| --- | --- |
| `old`, `new` (14 numbers: position, attitude, velocity, body rates, time) | `IrManagerContext::old_body`, `body` |
| `context_value` (surface depth) | `auxiliary_value` |
| `elapsed` | `elapsed` |
| `fins`, `orientation_auxiliary`, `factors` | state bytes `+58`, `+60`, `+68` |
| `Controllers` (PID records) | stay in the engine, changed by the callbacks |

**The three services are the same in both builds (2026-12-17).** Counterparts in 2.59.0.92:
`14550c180` = `1452bd550`, `14550e570` = `1452bf970`, `14550f630` = `1452c09a0`
(`tools/build_match.py`). Same stack arguments and the same structure offsets. Run on the
same random inputs (`tools/build_twin.py`, 600 each), every pair that returned gave the same
result bit for bit: 542, 526 and 600; the rest faulted in both builds on random pointers.
The executable of 2.59.0.34, which the engine was ported from, is not on this PC, so .92
stands in for it.

The seeker call itself did change: `144151df0` has one stack argument less than its 2.59.0.92
counterpart `14400b0f0` and reads its properties at other offsets. Option A as first proposed
would therefore not have fitted without an adapter.

The engine's extra inputs (`clocks`, `matrix_velocity_frame`) stay the engine's business.
## 2. What the seeker looks at

| Source | Producer | Component |
| --- | --- | --- |
| The jet | pose and engine state of the flight model at the tick | `aircraft_source.h`, `aircraft_max.h`, `thermal.h`, `ir_world_aircraft_*.h` |
| Flares, chaff | `cm-core.wasm` objects: pose, age, property record | `rocket_signature.h`, `ir_world_shell_pose.h` |
| Sun, sky, ground | scene settings | `optical_sun.h`, `flat_world.h` |

Enumeration order, grouping and sight lines: `ir_world_grid.h`, `ir_scene_grid.h`. The seeker
reads positions at its own time through history, so the packet carries the source poses of
the last ticks, not only the current one.

The jet's engine state must come from the flight model's memory. Its fields are known in the
2.59.0.92 layout (`fm_signature_source.h`); a field that is missing stops the run, it is not
estimated.

## 3. Modules

- **Aircraft side** (`cm-core.wasm`, Worker): adds the scene packet, i.e. the jet's
  signature inputs and the decoys' full source records for the tick.
- **Missile side** (new, main thread): seeker, scene and parent. The aircraft runs one tick
  ahead, so the packets of both body times exist when the missile steps.
- **Engine hook**: in a session started with `seeker: external`, the engine calls out
  instead of `optical_guidance_update`. Built into the engine or imported by its wasm: the
  engine's thread decides.

## 4. Start of a flight

As Leo set it: lock already established at launch. The state comes from the game's own
constructor and launch routine (`ir_manager_factory.h`, `ir_manager_launch.h`) after the
prelaunch lock ran on the real scene (`ir_manager_prelaunch.h`), not from a filled-in
"tracking" state. If the seeker cannot see the jet from the launch point, the page says so.

## 5. Slices

1. Seam: compare the three services' contracts across builds. **Done**, section 1.
2. Parent on the engine's controllers, native: same scene as the engine's point target, no
   decoys. Check: the flight stays close to the engine's own, and every difference is
   explained by a named 2.61 change.
3. Real scene: the jet's signature from the flight model, then decoys from `cm-core`.
4. Launch state.
5. Browser build, engine hook, log and digests.
6. One validation batch, delivery.

Data for the three missiles: `ir-flight-properties` packets, loaded by the original loaders.

## 6. What this does not include

Radar missiles and chaff against them (stage 4), the missile approach warning display
(drawn from this stage's missile state, later in stage 3 once missiles fly on it), data-link
missiles.