# Stage 1 batch: the draft against the game

One batch of every component comparison in `tools/*_validate.py`, run on 2026-12-14 on the
draft as imported (branch `seeker-cm-recovery`). Each comparison executes the game's own
instructions (`aces.exe` 2.61.0.69, Unicorn) on a seeded set of cases, then builds the draft
natively (WSL g++ 11.4) and to WebAssembly (clang) and compares byte for byte in the native
build, Node and Chromium. Runner: `tools/stage1_run.py`; inputs: `tools/stage1_setup.py`.

Result: **61 pass, 11 fail, 2 skipped** of 74.

| Comparison | Cases | Result | Before this batch | Note |
| --- | --- | --- | --- | --- |
| `cm_attachment` | 712 | fail | never run | draft differs from the game in 171 of 712 cases |
| `cm_factory_launch` | 768 | fail | never run | draft differs in 384 of 768 cases (one field) |
| `cm_loadout_count` |  | fail | never run | harness: the game routine does not reach its end address |
| `cm_loadout_groups` | 192 | fail | never run | draft differs in 10 of 192 cases |
| `ir_manager_prelaunch` |  | fail | never run | harness: game code leaves the mapped range (0x14734c5d0) |
| `ir_manager` | 384 | fail | never run | draft differs in 307 of 384 cases |
| `radar_manager_parent` |  | fail | never run | harness: case builder packs the wrong number of values |
| `radar_observation_aggregate` | 288 | fail | never run | last-digit differences in 36 of 288 cases |
| `radar_observation_sampled` |  | fail | never run | harness: game code calls an unmapped profiling routine after 2 cases |
| `radar_observation_source` | 256 | fail | never run | last-digit difference in one value, 77 of 256 cases |
| `radar_support_sensor` |  | fail | never run | harness: write to unmapped memory |
| `fm_export` |  | skipped | never run | needs the flight-model source tree; run with the Fly it live thread |
| `fm_refresh` |  | skipped | never run | needs the flight-model source tree; run with the Fly it live thread |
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
