# Active implementation status

Recovery-only milestone update: `MECHANICS-RECOVERY.md` is authoritative for
current mechanics classification. This file preserves implementation and
historical test boundaries. No new numerical test batch, browser acceptance or
live integration is authorized by the recovery handoff. Native FP context is
now recovered in `current-ir-fp-context.md`; draft WASM equivalence remains
unvalidated.


The task remains active. Completion requires a connected live implementation of
game seeking, tracking and countermeasure behavior with explicit remaining gaps.
Passing a component comparison does not certify the entire engagement.

## Current authoritative inputs

- Installed executable 2.61.0.69, hash pinned in `tools/common.py`.
- Installed resources 2.61.0.71. `installed_index.py` reads the container index
  and verifies its checksum without dumping the archive. The index contains
  714 rocketgun definitions. `installed_assets.py` retains bounded compressed
  decoded inputs, including the live aircraft and associated flight models.
- The older 2.59.0.37 local references are catalogue seeds and historical context.
  Current authored values are read from the installed archives.
- The user excludes engagement captures from this task. The executable and
  datamine are the mechanics authority; targeted checks support implementation.
- The current FM source has arrived in the read-only reference folder
  `D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/_cloud_transfer/fm-src-current/`.
  Its current README identifies fleet, fuel, free-look and S2 aim-sensitivity
  changes, module `a38656b8`. Do not patch WT-FM-LIVE or
  modify this reference copy. Source-to-current-game layout mapping is explicit.
- The user-defined scene is infinite flat ground at Y = 0 with otherwise empty
  space. The exact native query wrappers and terrain primitives still apply.
- The active connected modules listed in REPORT.md have prepared original-code
  suites but are not yet numerically accepted. Earlier counts below remain
  acceptance boundaries for the earlier source versions; interface changes and
  new data-loader type fixes require the planned grouped replay.

## Implemented and compared with original instructions

| Component | Source | Cases | Evidence boundary |
| --- | --- | ---: | --- |
| Projectile signature provider | `signature.cpp` | 6,144 plus four errors | Loaded properties, explicit globals, thermal-disabled entry |
| Thermal signature extension | `thermal.h`, `power_tables.h` | 1,536 | SSE and AVX/FMA paths, supplied thermal settings/curve, ordinary positive power domain |
| Optical band/subpart/visibility state | `optical_band.h` | 4,096 | Full current function with explicit candidate and world services; exposed callback arguments/order |
| Finite target response | `finite_response.h`, `response_math.h` | 4,096 | Full current response with SSE and AVX exponential; diagnostic/FP-status services supplied |
| Candidate-to-signature connection | `optical_candidate.h` | 4,096 | Full current candidate and finite response; explicit pose/bounds/signature services, complete signature request |
| Shared measurement/coast filter | `seeker_filter.h`, `atan_table.h` | 8,192 | Full current numerical state transitions; finite caller domain and positive duration |
| Boresight and observation frame | `optical_frame.h` | 8,192 | Whole boresight function plus the exact frame-building prefix of the observer |
| Optical aggregation and rejection timer | `optical_observation.h` | 4,096 | Supplied ordered query/band services; no ambient/Sun object, resolution grouping or cached surface |
| Countermeasure inventory and mode setter | `countermeasure_inventory.h` | 8,192 | Full numeric count and mode routines; explicit class, damage and resolved projectile inputs |
| Countermeasure mixture classification | `countermeasure_classification.h` | 621 | Current weapon-loader slice, all loaded IR/radar bands and strict boundaries; no selected-loadout claim |
| Projectile geometry RCS cache | `projectile_rcs.h` | 2,048 | Current cache arithmetic with original SSE/AVX power; explicit resolved geometry and globals |
| Weapon count, delay, sequence, consumption and aircraft seed | `countermeasure_weapon.h`, `weapon_random.h` | 1,248 | Numeric leaves/slices and per-weapon initializer; explicit owner/world getters; excludes parent eligibility/creation and group switching |
| Weapon dispersion and scalar sine | `weapon_dispersion.h`, `release_math.h`, `dispersion_table.h` | 1,312 | Complete numeric dispersion helper, original table/seed transitions, scalar SSE/AVX domain; excludes parameter producers and projectile creation |
| Engine output and turbine tables | `engine_emission.h` | 8,192 | All three current numerical functions; actual original instructions without substituted services |
| Aircraft FM signature | `aircraft_signature.h` | 4,096 | Non-propeller branches, IR nozzle/FOV/centroid and body thermal/radar aspect; actual engine child instructions |
| Periodic countermeasure scheduler and trigger | `countermeasure_program.h` | 4,096 sequences / 262,144 ticks | Complete numerical scheduler/trigger leaves; every tick compared, 49,708 native trigger calls |
| Designation and reseed | `seeker_designation.h` | 8,192 | Both admission choices, angle clamp, distinct direction construction and rate rotation/clamp |
| Ordinary optical modes | `optical_modes.h` | 8,192 | Modes 0..8 and unknown-mode return, actual child instructions, supplied observer with full entry-state/argument trace; excludes surface and wide spiral scan |
| Chaff-cloud radius | `cloud_radius.h` | 8,192 | Complete current numeric radius slice, actual exp paths; supplied current body/atmosphere; excludes movement/expiry/world scheduling |
| Optical random hint/point jitter | `seeker_random.h` | 8,192 | Complete routine with external seed and ray service, 16,385 seed advances / 1,711 ray calls; seed creation and parent call schedule remain open |
| Finite radar return frame | `radar_frame.h` | 8,192 | Complete current numeric frame, original finite-response child; separate/co-located transmitter-receiver, multipath and optional Doppler-width branch; excludes association/clutter/manager |
| IR Sun prefix and aggregation | `optical_sun.h`, `optical_observation.h` | 8,192 | Complete ordinary IR observer with supplied weather/ray/candidate services; includes all 4,096 previous ordinary fixtures |
| Weapon state and update seed | `countermeasure_weapon.h`, `weapon_random.h` | 1,248 | Available count, shot delay, completion/decrement and per-update/per-weapon seed; resolved damage/owner modifiers |
| Dispersion and scalar sine | `weapon_dispersion.h`, `dispersion_table.h`, `release_math.h` | 1,312 | Native table/RNG/direction and bounded scalar sine; full caller parameter construction remains open |
| Initial skeleton update | `emitter_geometry.h` | 176 | 80 installed model trees, 35,751 full-tree native nodes, compact ancestry equality |
| Loaded emitter frames | `emitter_frame.h` | 360 | 296 current found/fallback frames; absent parentNode/offset/turret domain |
| Launch records | `launch_record.h` | 424 | Default/common/Rocket numeric record, resolved attachment/motion, absent auxiliary serialization |
| Admission and inline queue | `weapon_request.h` | 2,044 | 1,750 admission and 294 queue cases; damage/owner/list/visual services explicit; parent controller open |
| Connected Rocket signature and motor | `rocket_signature.h`, `projectile_motor.h` | 928 | Actual outer/motor/common path; 24 paired current CM signature/motor packets; explicit globals/flags and optional guidance source; thermal-disabled boundary |
| Engine observation selection | `engine_observation.h` | 594 | Raw, signed16 and byte/cache branches; source values for all 96 aircraft; mutex side effects supplied |
| Projectile lifetime gate | `projectile_lifetime.h` | 152 | Current deadline/range comparisons and sticky byte only; actual removal remains separate |

All listed final comparisons pass in native C++, Node WASM and Chromium WASM.
The proposed FM export patch applies cleanly. Its isolated full build passes the
supplied runtime's complete feature/opcode checker. A versioned Clang 18.1.8
driver and LLVM libraries resolve the earlier newer-compiler feature mismatch;
no guard was changed. All 96 aircraft pass a Node WASM comparison against the
installed module: 4,608 control ticks, 110,300 guest reads, 4,704 published-state
comparisons and 192 full-state row comparisons, with zero failures. These are
FM/export checks, not missile engagement or complete browser-tick acceptance.
The 39 compiler objects were removed after acceptance; both modules and compact
replay/validation evidence remain.
Chromium export smoke also passes three representative aircraft (one/two engines
and nine-nozzle geometry), 144 ticks, final full-state equality and invalid/freed
handle checks. This is not an integrated missile UI or timing result.
Case counts overlap in component coverage and are not engagement counts.
The filter initially had 30 coasting mismatches. The current binary adds the
three inverse-rotation terms in a different association from the historical
implementation. Restoring the current instruction order resolved all 30.
`filter-first-failure.json` preserves every mismatch and the prior source.

## Remaining connected work

1. Bind actual optical environment/rays and candidate ordering; complete
   surface/grouping/wide-scan and alternate query paths, then the launcher/lock
   manager. Ordinary IR Sun calculations and mode transitions are now compared.
2. Complete aircraft unit-wrapper contributions, loader mappings, engine state
   selection and the FM export adapter. `integration.patch` proposes a minimal
   read-only export include; it is not applied. The FM core calculations now
   pass comparisons; correct dynamic inputs and scene composition remain open.
3. Recover and port native dispenser selection/consumption, release/RNG ownership,
   movement and source lifetime; connect the verified inventory/program/radius
   components at their exact places in that schedule.
4. Complete current radar observation and state machines, including support,
   datalink and active transition. Reuse historical research only after current
   binary confirmation and comparisons.
5. Prepare minimal engine and UI integration patches, preserve exact replay
   state, exercise actual browser flight, and measure the complete tick budget.
6. Close the integrated call chain through executable/datamine evidence and
   targeted checks. Engagement captures are not a completion requirement.

The current optical property loader has also produced 169 complete loaded
184-byte packets from installed definitions for each of SSE and AVX/FMA. The
two paths produce identical packets for these definitions. Numeric loader,
designation masks/enums, strcmp and scalar math execute original instructions;
decoded DataBlock access, formatting and allocation are supplied services.
`optical-properties.json/.bin` retain the inputs and packets (62,192 bytes).
This is original-loader output, not an independent C++ loader comparison.

`fm-input-audit.json` confirms required engine/table inputs are readable in all
96 initial live snapshots (41 single-engine and 55 twin-engine aircraft).
All 96 have zero propellers. No snapshot copies were written. Later-tick state
maintenance and current-build field equivalence remain distinct integration gates.

`cm-catalogue.json.gz` indexes all 96 aircraft: 666 authored CM mount entries
across presets, 13 unique launcher assets and 24 projectile options, with no
missing referenced CM launcher input. Those are authored choices, not 666
simultaneously installed dispensers. Native selection/cartridge/group-count and
dynamic firing attachment remain open; no default mix is invented. Initial
emitter geometry and loaded mount frames are now compared for all 96 aircraft.

The original signature constructor/loader now produces all 24 CM option
packets, retained in `cm-properties.json/.bin`. Those 844-byte records preserve
the exact normalization and profiles, with constructor-zero body RCS cache.
The separately verified cache producer is not silently bound to guessed global
or resource state. See `current-countermeasure-loading.md` for keys, addresses,
load/classification order, test evidence and remaining parent-loader gates.
Current dispenser, timing and seed recovery is detailed in
`current-countermeasure-dispenser.md` and `current-countermeasure-release.md`.
Nine targeted continuation suites add 7,238 passing cases per target without
repeating the previous complete component batch. No integrated shot is claimed.

`cm-motors.json/.bin` now contain all 24 current original-loader motor packets,
identical across raw mode flags 0/4/8/12, plus three traced signature settings.
The connected signature test uses these packets together with the existing
signature-loader packets. `current-rocket-signature.md` records the exact chain
and remaining dynamic-source boundaries. The Rocket factory mapping was
corrected: the actual builder routes to `141439a30`, class `146d9b1c0`, not the
separate Bomb constructor (literal at `14143a396`). Rocket itself supports
optional guidance. No live factory code used the earlier
unconfirmed mapping.

The read-only FM transfer recheck confirms 112 files / 20,922,368 bytes, all
77 port source hashes matching. Selected current functions were also exported
using the local Ghidra 11.0.3 headless importer; the historical shared project
was untouched. Current function hashes and compressed exports are retained.
Automatic approval review blocked cleanup with only "blocked by policy";
owned cache/log files remain documented in `ghidra-current.json`. Later imports
reuse the verified empty owned project/cache and attempt no manual deletion.
The large controller exceeded the initial 200 KB C-export cap; a declared
400 KB per-function cap retained its 228,076 bytes without truncation. The
temporary imports were discarded and the normal 100 MB output cap restored.

The owner subsequently replaced the FM transfer with S2/a38656b8 and retained
the old tree as `fm-src-current.prev-FL`. Both source manifests match. The new
isolated export module `9b46fbc1...` independently passes the complete feature
check, 96-aircraft/4,608-tick parity and 3-aircraft/144-tick Chromium smoke with
the new view-start API exercised. Compressed new modules and the old accepted
pair are retained; 42 new compiler outputs / 23,989,023 bytes were removed after
verified acceptance. This adds no live missile/decoy performance claim.

`component-replay.json` records the grouped current-source rebuild and replay
against retained answers, with exact input hashes and source changes since each
original comparison. It includes all 19 listed component suites except the
original projectile-provider suite, whose separate executable-free replay is
recorded in `replay.json`. An incomplete replay report is never acceptance.

The source worktree remains isolated on `codex/seeker-cm`. The published site,
main branch, active live checkout, scripts/, verified runtime and server remain
unchanged. Generated evidence stays under `outputs/seeker-cm` with shared output
accounting. The report and patch describe an incomplete integration checkpoint;
the manifest records current source/evidence hashes and explicit remaining gaps.
