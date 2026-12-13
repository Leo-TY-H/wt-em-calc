# Current aircraft signature and engine calculations

Recovery update: `current-aircraft-source-recovery.md` supersedes the historical
loader/wrapper open questions below. The historical test counts retain their
original source and component boundaries; new drafts are not thereby validated.

Authority: installed aces.exe 2.61.0.69, SHA-256 in `tools/common.py`;
installed resource archives 2.61.0.71, individual inputs in
`outputs/seeker-cm/installed-assets.json`. Addresses below are virtual addresses
in that executable, not addresses in the port's guest memory layout.

## Implemented numerical boundaries

| Function | Address | Implementation and evidence |
| --- | --- | --- |
| Engine power/thrust/afterburner output | `0x143165180..0x143165445` | `engine_emission.h`; original instruction comparison includes both precise-table and fallback branches |
| Turbine mode lookup | `0x144c58a60..0x144c58c58` | Same module; native mode-index rows, five-float records, exact normalization threshold |
| Turbine density/speed table | `0x144c58560..0x144c5893d` | Same module; native bracketing, cached indices, four channels, native one-column padding |
| Aircraft FM signature provider | `0x14411c5e0..0x14411d7cb` | `aircraft_signature.h`; complete non-propeller branches, including full IR engine/nozzle admission and centroid |
| Engine observation state selector | `0x140e5c900..0x140e5cddc` | `engine_observation.h`; all three branches and observer cache selection compared; live producer binding remains open |
| Aircraft virtual scene provider | `0x140e5ce70..0x140e5dd5a` | Recovered assembly; port pending. Calls the FM provider and adds weapons, equipment and other sources |
| Maximum-signature helper | `0x14411c0a0..0x14411c5da` | Recovered assembly; port pending. This is not a substitute for the query-dependent provider |

`engine-validation.json`: 8,192 fixtures, zero mismatches in native C++, Node
WASM and Chromium WASM. Each fixture compares engine output, turbine output,
four-channel table output and retained lookup indices. No child calculations
are stubbed. Finite values, valid loaded grids and native padding are required.

`aircraft-validation.json`: 4,096 fixtures, zero mismatches in those three
targets, comparing all 60 result bytes and the API status. Original engine
instructions execute inside the reference. Both power dispatch paths are
covered; 510 calls execute the original AVX path in an isolated test process.
The wrapper, propeller contribution and complete engagement are not certified.

`engine-observation-validation.json`: 594 cases pass in native C++, Node WASM
and Chromium, including initial raw engine values from all 96 aircraft in each
of the three branches. The entire current selector executes in the reference;
only mutex side effects are supplied. Unused output bytes remain untouched.

## Engine observation selection

`engine_observation.h` preserves the native selector's mode and registry gates:

1. Absent global object `147b96d30`, copy engine `+28` and byte `+bc` directly.
2. With that object and no bits 1/2 in unit byte `+58`, read signed16 values at
   unit `+4220`, convert to float and multiply by bits `3dd67750`
   (`1472d9e70`, also all packed lanes at `1472da010`). Copy afterburner bytes
   from unit `+4284`.
3. Otherwise quantize raw omega: multiply by `9.549296379089355`
   (`1472b72ec`), native MINSS with 10000 (`1472a9240`), multiply by
   `0.025499999523162842` (`1472d9d30`), CVTTSS2SI and retain the low byte.
4. If network byte `+60 == 1` and global `147b2964c` is nonzero, optionally
   lock the unit registry, resolve the viewer index, unlock, and look up the
   source unit's registry index in that viewer's engine cache. A valid cache
   row replaces all sixteen quantized bytes; missing viewer/cache/index leaves
   the computed bytes intact. No cache fallback is invented.
5. Decode each unsigned byte with `39.2156867980957` (`1472d9d50`), truncate
   the float with ROUNDSS `0xb`, then multiply by `3dd67750`. Afterburner bytes
   still come from the current engines. This is not an exact inverse of the
   first quantization and cannot be replaced by a raw omega read.

The simulator still must bind the correct world mode, synchronized-field
producers and cache policy at its signature-query point. The port exposes those
inputs explicitly. The FM source uses a different unit layout from the current
executable; no constant blanket shift is introduced.

## Keys and binary consumers

Global keys below are in `config/gameplay.blk/sensorsConstants` unless specified.
The numeric functions consume initialized globals; PE/BSS defaults are not the
loaded game settings. `static/signature-loader-fragments.asm` retains the
loader instructions and references.

| Key | Loader use / destination | Numerical consumer |
| --- | --- | --- |
| `engineInfraRedBrightnessAspectMultFront` | `0x140e97cb9` -> `0x14805f090`; aircraft override at `0x140dad785` -> unit properties `+0x55c` | Engine aspect, `0x14411cb00..0x14411cb9e` |
| `engineInfraRedBrightnessAspectMultSide` | `0x140e97cdd` -> `0x14805f08c`; override `0x140dad7b1` -> `+0x558` | Same |
| `engineInfraRedBrightnessAspectMultRear` | `0x140e97d01` -> `0x14805f088`; override `0x140dad7dd` -> `+0x554` | Same; loaded array order is rear, side, front |
| `engineAfterburnerInfraRedBrightnessAspectMultFront/Side/Rear` | `0x140e97d25/0x140e97d49/0x140e97d6d` -> `0x14805f09c/098/094` | `0x14411cef0..0x14411cf8c` |
| `airframeInfraRedBrightnessMult` | `0x140e97d91` -> `0x14805f0a0`; override `0x140dad759` -> properties `+0x550` | `0x14411cfce`, `0x14411d632..640` |
| `airframeInfraRedTemperatureMachBase` | `0x140e97df9..0x140e97e2e` computes reciprocal reference temperature -> `0x14805f0a8` | `0x14411d61d` |
| `airframeInfraRedTemperatureRatioToBrightnessPwr` | `0x140e97e3e` -> `0x14805f0ac` | `0x14411d625..62d` |
| `airframeInfraRedTemperatureRatioToBrightnessMultN` | Altitude curve at global pointer/count `0x14805f0b8/0c0`; loader row construction still UNVERIFIED | `0x14411d044..0x14411d615` |
| `engineInfraRedBrightnessSourcesMask` | Store at `0x140e98271` -> `0x14805f0d0` | Engine admission pass |
| `engineAfterburnerInfraRedBrightnessSourcesMask` | `0x140e9827f` -> `0x14805f0d4` | Afterburner admission pass |
| `airframeInfraRedBrightnessSourcesMask` | Store at `0x140e97deb` -> `0x14805f0d8` | Airframe contribution |
| `targetSignature/Optic/InfraRed/emissionAimSourcesMask` | `0x143654aa0` -> `0x14805f0e0` | Weighted centroid/direction finalizer `0x14411d696..756` |
| `fmConstants/horsePowersToInfraRedBrightness` | `0x140e9ca01..a1d` -> `0x147b29640` | `0x14411c922` |
| `fmConstants/thrustKgsToInfraRedBrightness` | `0x140e9ca2d..a49` -> `0x147b29644` | `0x14411c930` |
| `fmConstants/afterburnerThrustKgsToInfraRedBrightness` | Global `0x147b29648`; exact key-to-store continuation needs retained trace | `0x14411cd28` |
| `airframeRadarCrossSectionSourcesMask` | `0x140e98920` -> `0x14805f15c` | Body radar branch |
| `propellersRadarCrossSectionSourcesMask` | `0x140e98942` -> `0x14805f160` | Propeller branch, dependency returned when a propeller is present |

Body radar scale/exponent (`0x14805f128/12c`), aircraft radar aspect overrides,
visual settings, engine property/table loaders and the temperature curve loader
need complete current loader traces. Their typed input fields are implemented;
configuration reconstruction remains UNVERIFIED until those traces are closed.

## Query order

1. Zero the record, negate incoming direction, set bounding-box center and copy
   the supplied projected extents. Dispatch by native signature family.
2. IR constructs the observer point from incoming direction, query distance and
   supplied origin. For engine then afterburner passes, iterate engines in their
   original order. Use engine position, or the sequential mean of nozzle
   positions when engine kind >= 2, nozzle flag == 1 and count != 0.
3. Apply the signed squared cone test. Accepted engines use the native axis
   projection and rear/side/front interpolation. Evaluate current engine output;
   multiply the exact power/thrust/afterburner terms, then accumulate signal,
   position times signal, and the full admitted source mask. Zero signal does
   not undo admission or its mask.
4. When selected, compute airframe temperature from the binary's atmosphere
   polynomial, Mach and reference-temperature ratio. Apply the native power
   routine, loaded altitude curve, aircraft coefficient and dimensions. Add
   signal and the bounding-box center contribution in native arithmetic order.
5. Only the emission-aim mask requests replacement of the record's center and
   direction with its signal-weighted centroid and normalized observer ray.
   Division guards are the native float32 `4e-19` comparisons.
6. Body radar uses the two loaded dimensions, native power and aspect factors;
   its source scaling and mask operations follow the original order. A selected
   nonempty propeller branch is explicitly unsupported, never silently omitted.
7. Visual and native family 6 retain their own formulas. Other family values
   return the initialized empty record as the function does.

## Live FM source and proposed interface

The originally accepted read-only reference is retained by its owner at
`D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/_cloud_transfer/fm-src-current.prev-FL/`.
It identifies the fleet/fuel/free-look source and installed WASM
`099e5381f7f8c41f155dbfc6e8bacd491444e66477cd563af9dfcb305a87d5f4`.
The owner has since replaced the current-copy path
`D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/_cloud_transfer/fm-src-current/`.
Its S2 patch level identifies WASM
`a38656b88cf149c9f1460c5ca8a688b6abea51c9c1edb77a4d60d8b5df0f6c77`.
Both source hash lists have been checked: 77/77 old and 79/79 new. Only
`hand/stage3/start_view.cpp`, `hand/stage3/rt/start_view_rt.cpp`, `runtime/rt.h`
and `runtime/src/fm_api.cpp` changed. `fm-source-refresh.json` records this.
The new isolated export build/parity check passes independently in a separate
hash-labelled artifact set: `fm-export-build-a38656b8.json`,
`fm-export-parity-a38656b8.json`, and `fm-export-browser-a38656b8.json`.
It calls the supplied page's `fm_set_view` defaults before tick zero and retains
that API. All 96 aircraft / 4,608 ticks and three Chromium aircraft / 144 ticks
pass with zero differences. Module `9b46fbc1...` and its exact live baseline
are retained compressed; all 42 new compiler outputs were removed after hash
and archive checks. The temporary 150 MB build exception is closed and the
normal 100 MB cap restored. The previous accepted pair remains available.

The existing page adapter resolves the port's FM at `unit+0x3030`; the current
game wrapper uses `unit+0x3228`. The port reads Mach at `FM+0x8464` (for example,
`port/src/gen/all_p01.cpp:232`); the current signature routine reads `+0x8264`.
Port span reads use `+0x7530`; current signature uses `+0x7330`. Never apply a
blanket offset correction. Each required field needs its own provenance.

`integration.patch` proposes one include in the owned page adapter. It exposes
`fm_sensor_roots` and `fm_sensor_read` through `fm_sensor_export.h`, reusing the
existing runtime reader. It exports guest bytes, introduces no physical formula
and writes no guest model state. This patch has not been applied to WT-FM-LIVE.
The original full isolated build passes the source's feature/opcode checker and all
96 aircraft compare exactly with the installed module across 4,608 Node WASM
ticks. The run performs 110,300 guest reads and checks both per-tick published
state and final full-state rows. It does not establish the signature scene's
read timing relative to the missile engine. Current-build static-field mapping,
scene composition and connected live/replay integration remain open. A missing
snapshot input must remain a failure; the bridge must never synthesize it.
