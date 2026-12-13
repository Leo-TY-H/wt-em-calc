# Live integration, controls, rendering and replay

Historical outline. Current recovery classifications are in
`MECHANICS-RECOVERY.md`; its linked current specifications supersede resolved
open questions here. Implementation/validation/integration remain separate.


Status: **not integrated**. The live checkout has active uncommitted FM and
camera work; the new branch starts at committed `live-missile` revision
`c6e10091a5c09a48817e9f054bb9863705628a51`. No files in that checkout, the engine
owner's checkout, scripts/, .native_em, the baseline or verified.json were edited.
No website, main branch, remote branch or server is changed.

## Module contract for engine-owner review

`wt_sensor::signature(properties,query,out)` takes actual current loaded
properties and a query-time scene snapshot. It returns the native 60-byte record
in caller-owned storage. Engine integration must install it at the recovered
candidate signature callback, not replace the final seeker decision or guidance
command. The singleton C exports are a small WASM test adapter; production may
call the reentrant C++ function for each object. There is no RNG or global
simulation state in that function.

**I1:** before an engine patch is valid, establish the current aircraft/decoy
record callbacks, time interval, body-local frame, input initialization, masks,
world insertion/removal and all seeker consumers. Missing thermal/configuration
dependencies must stop the exact simulation with a named gap. Preserve +Z left
wing; do not infer front/rear from world X or silently normalize directions.

## Proposed UI patch scope (not applied)

Only after C1/C2/C3 and I1 close, prepare the following against the UI owner's
then-current revision. A guessed executable patch is not supplied while these
interfaces remain unresolved.

| Owned UI file | Minimal proposed change |
| --- | --- |
| `app/live/fm-input.js` | Queue release/program/select events using the recovered action map and user-remappable game keys; clear held inputs on blur/pause through existing lifecycle |
| `app/live/fm-worker.js` | Pass ordered countermeasure events for the same numbered FM tick; record authoritative emitted IDs and state, without creating a separate browser timer |
| `app/missile-live-fm.js` | Receive inventory/warning/decoy state from the simulation result and include it in export |
| `app/missile-live.js` | Render authoritative decoy poses/lifetimes and warnings; interpolation must never feed back into seeker state |

No binding such as X is asserted as a universal game's key. Actual presets,
separate flare/chaff controls, mixed discharge, periodic release and user
remapping must be traced before implementing action semantics. Rendering smoke
or a bright dot does not prove a sensor source exists or remains active.

## Required replay additions

Record binary and asset manifests, module version/layout, fully upgraded
loadout/program, launch state, all FM/source state needed by signatures, full
RNG state and ownership, ordered per-tick input events, source registration and
removal, launcher support, and asynchronous environment completion events.
Retain native floating-point bit patterns and entity IDs. Preserve original
iteration order; do not sort or reseed to make a replay look deterministic.
Use tick numbers at the existing 48 Hz boundary, not wall-clock event times.

The existing replay export is not promoted to exact countermeasure replay. The
new test's fresh-instance replay establishes only stateless provider equivalence
for its retained fixtures. **V1:** recover complete replay state and native
call order from the executable/datamine, then check the integrated simulator's
repeatability. The user has excluded engagement captures from acceptance.

## Performance gate

The provider uses fixed 1/10/18-band loops and no per-call allocation. This says
nothing by itself about browser frame timing. The final checks exercise real
Chromium WASM, but a full 48 Hz FM+scene+seeker+decoy timing result remains open.
Run only one timing job on this PC and record whether the game is open. Never
claim the complete 20.8 ms tick gate from an isolated arithmetic measurement.
