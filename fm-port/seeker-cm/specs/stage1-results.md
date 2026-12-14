# Stage 1 batch: the draft against the game

Every component comparison in `tools/*_validate.py`, run on 2026-12-14 (branch
`seeker-cm-recovery`). Each comparison executes the game's own instructions (`aces.exe`
2.61.0.69, Unicorn) on a seeded set of cases, then builds the draft natively (WSL g++ 11.4)
and to WebAssembly (clang) and compares byte for byte in the native build, Node and Chromium.
Runner: `tools/stage1_run.py`; inputs: `tools/stage1_setup.py`.

First run of the draft as imported: 61 pass, 11 fail, 2 skipped. After the fixes below, one
clean run of everything: **72 pass, 0 fail, 2 skipped** of 74.

Three of the eleven failures were errors in the draft (all floating-point operation order or
sign) and eight were faults in the comparisons themselves. One of those eight is general: the
comparisons mapped only 16 bytes of each game constant the code refers to, so longer text keys
and constant frames were cut. `tools/native_oracle.py` now maps the following bytes too.

| Comparison | Cases | Result | Before this batch | Note |
| --- | --- | --- | --- | --- |
| `fm_export` |  | skipped | never run | needs the flight-model source tree; runs with the Fly it live thread |
| `fm_refresh` |  | skipped | never run | needs the flight-model source tree; runs with the Fly it live thread |
| `cm_attachment` | 712 | pass | never run | test fixed: the game identity frame at 1472a91f4 was mapped 16 bytes short |
| `cm_factory_launch` | 768 | pass | never run | draft fixed: the world-to-local half of the launch velocity doubles with -2 (143c40407) |
| `cm_loadout_count` | 512 | pass | never run | test fixed: a faulting division stops the emulator without an error; now recognised at the three divisions |
| `cm_loadout_groups` | 192 | pass | never run | test fixed: text keys longer than 15 characters were cut; bulletSetAvailiable now varied on its own |
| `ir_manager_prelaunch` | 256 | pass | never run | test fixed: the 18-entry jump table at 14734c5d0 was not mapped |
| `ir_manager` | 384 | pass | never run | test fixed: the supplied seeker result wrote all eight report rows, the game writes the counted ones |
| `radar_manager_parent` | 256 | pass | never run | test fixed: a packing call in the case builder |
| `radar_observation_aggregate` | 288 | pass | never run | draft fixed: lane sum order, deviation scaled before its coefficient, determinant order (144146021..14414630b) |
| `radar_observation_sampled` | 96 | pass | never run | test fixed: the second profiler token (14808da50) reads as registered |
| `radar_observation_source` | 256 | pass | never run | draft fixed: one product frame*weight feeds both angular sums (14413f4c7) |
| `radar_support_sensor` | 512 | pass | never run | test fixed: the pages the test writes to were not mapped |
| `aircraft_auxiliary` | 384 | pass | never run |  |
| `aircraft_max` | 1024 | pass | never run |  |
| `aircraft_source` | 512 | pass | never run |  |
| `aircraft` | 4096 | pass | passed |  |
| `band` | 4096 | pass | passed, edited since |  |
| `candidate` | 4096 | pass | passed |  |
| `classification` | 621 | pass | passed |  |
| `cloud` | 8192 | pass | passed |  |
| `cm_controller_select` | 256 | pass | never run |  |
| `cm_factory_image` | 192 | pass | never run |  |
| `cm_factory_initialize` | 256 | pass | never run |  |
| `cm_lifecycle_grid` | 64 | pass | never run |  |
| `cm_loadout_mass` | 256 | pass | never run |  |
| `cm_motion_catchup` | 768 | pass | never run |  |
| `designation` | 8192 | pass | passed, edited since |  |
| `dispersion` | 1312 | pass | passed |  |
| `emitter_frame` | 360 | pass | passed |  |
| `engine_observation` | 594 | pass | passed |  |
| `engine` | 8192 | pass | passed |  |
| `filter` | 8192 | pass | passed, edited since |  |
| `finite` | 4096 | pass | passed, edited since |  |
| `flat_world` | 384 | pass | never run |  |
| `frame` | 8192 | pass | passed, edited since |  |
| `geometry` | 176 | pass | passed |  |
| `inventory` | 8192 | pass | passed |  |
| `ir_manager_admission` | 594 | pass | never run |  |
| `ir_manager_factory` | 256 | pass | never run |  |
| `ir_manager_launch` | 384 | pass | never run |  |
| `ir_manager_release` | 512 | pass | never run |  |
| `ir_scene` | 384 | pass | never run |  |
| `ir_world_aircraft_geometry` | 397 | pass | never run |  |
| `ir_world_aircraft_history` | 486 | pass | never run |  |
| `ir_world_aircraft_pose` | 384 | pass | never run |  |
| `ir_world_designation` | 384 | pass | never run |  |
| `ir_world_grid` | 384 | pass | never run |  |
| `ir_world_inertial` | 256 | pass | never run |  |
| `ir_world_shell` | 384 | pass | never run |  |
| `launch_record` | 424 | pass | passed |  |
| `lifetime` | 152 | pass | passed |  |
| `modes` | 8192 | pass | passed, edited since |  |
| `observation` | 4096 | pass | passed, edited since |  |
| `program` | 4096 | pass | passed |  |
| `projectile_max` | 672 | pass | passed |  |
| `radar_frame` | 8192 | pass | passed |  |
| `radar_manager_factory` | 256 | pass | never run |  |
| `radar_manager` | 128 | pass | never run |  |
| `radar_observation_gates` | 768 | pass | never run |  |
| `radar_observation_ground` | 256 | pass | never run |  |
| `radar_support_emitter` | 512 | pass | never run |  |
| `radar_support_trig` | 2436 | pass | never run |  |
| `radar_support` |  | pass | never run |  |
| `radar_tracking` | 640 | pass | never run |  |
| `radar_world_cache` | 384 | pass | never run |  |
| `radar_world_sort` | 128 | pass | never run |  |
| `random` | 8192 | pass | passed |  |
| `rcs` | 2048 | pass | passed, edited since |  |
| `request` | 2044 | pass | passed |  |
| `rocket_signature` | 928 | pass | passed |  |
| `sun` | 8192 | pass | passed, edited since |  |
| `thermal` | 1536 | pass | passed, edited since |  |
| `weapon` | 1248 | pass | passed |  |

Setup facts for a rerun: the comparisons check that the output plan names a 150 MB ceiling and
that the ledger agrees (the runner keeps the folder under 60 MB); `geometry` takes the game folder
as a third argument; `flat_world` and `radar_observation_sampled` need their generators
(`flat_world_lift.py`, `radar_observation_lift.py`) run once; `cm_attachment` reads a file that
`emitter_frame` writes; `sun` reads one that `observation` writes.
