# Current-build signature, seeker and countermeasure modules

Current milestone: **mechanics recovery**, tracked in
[MECHANICS-RECOVERY.md](specs/MECHANICS-RECOVERY.md). Implementation, validation
and live integration are separate milestones. Existing component acceptance
and unvalidated drafts below do not establish complete engagement equivalence.


The current component inventory and exact acceptance boundaries are in
`specs/IMPLEMENTATION-STATUS.md`. Implemented modules include projectile and
aircraft signatures, engine emission/turbine lookup, optical candidate/band/
aggregation/filter/frame calculations, and countermeasure inventory. Thermal
comparisons now cover both SSE and AVX/FMA paths in the documented power domain.
Each component's `*-validation.json` retains commands, cases and source hashes.

This extends the existing simulator with an isolated C++/WASM component. It is
**not a completed live seeker/countermeasure simulation**. It ports the loaded
mechanisms from the installed **2.61.0.69** executable. Whole seeker state
machines, decoy lifecycle/release, scene order, warnings and integrated live/
replay acceptance remain open. Passing child calculations does not close those
gaps. The user has excluded engagement captures from the task; closure relies
on executable/datamine recovery, implementation and targeted checks.

The user superseded the original .92 binary instruction with the newer installed
version. Its SHA-256 is
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
The game updated itself to 2.63.0.13 on 2026-12-16, so the installed file is no longer this
one. The pinned copy is `references/native/aces-2.61.0.69.exe` (133,183,056 bytes, same hash,
not in git), exported from the local Ghidra project with `tools/ExportOriginal.java`. Storage
over the 100 MB budget is for this input and the Ghidra project; remove both when the
recovery ends.
Recovery uses read-only PE bytes, unwind ranges and Capstone disassembly, plus
the locally available Ghidra 11.0.3 headless importer for selected current
functions. The separate historical Ghidra project is untouched. Original
instructions execute in Unicorn for comparisons. Decompiled C is a research
aid; floating-point association is taken from instructions, not pretty printing.

`signature.h` defines a 100-byte query, 840-byte loaded property input and 60-byte
output. `signature.cpp` has no allocator, engine dependency or per-case missile
rules. Compile with `-ffp-contract=off -fno-fast-math -fno-math-errno`.
Input numbers are float32; masks are uint32; payloads are little-endian. The
validated arithmetic mode is round-to-nearest with gradual underflow. The actual
game thread's FTZ/DAZ context is now recovered in
`specs/current-ir-fp-context.md`; propagation through draft WASM remains
unvalidated.

The API's three results are success, invalid input, and missing thermal dependency.
Errors leave the output unchanged. A caller must propagate the error; it must
never turn it into zero signal, no lock, a clear scene, or a successful miss.
The module is not wired to the existing ideal/geometric seeker, deliberately
avoiding an implicit claim that a signature alone decides seeker selection.

All property values and runtime globals must come from the matching loader/state.
The C++ component accepts the native loaded layout; it does **not** infer a live
configuration from PE defaults, old data or zero-filled BSS. Band emissions,
body RCS cache, masks and cloud state are supplied fields, not invented constants.

Specifications:

- `specs/signatures.md`: aircraft IR/radar provenance and current gaps.
- `specs/current-aircraft-signatures.md`: implemented current FM/engine logic,
  loader traces, comparison boundaries and read-only FM export proposal.
- `specs/seekers.md`: IR/radar state machine audit and required recovery.
- `specs/countermeasures.md`: implemented current signature arithmetic and open motion/RNG.
- `specs/current-countermeasure-loading.md`: native signature loader outputs,
  ammunition mixture classification, geometry-cache producer and parent gaps.
- `specs/current-countermeasure-dispenser.md`: count consumption, shot timing,
  per-weapon seed initialization, dispersion, request admission and queue.
- `specs/current-countermeasure-release.md`: installed emitter geometry, native
  frame normalization, launch records and remaining creation connections.
- `specs/current-rocket-signature.md`: connected countermeasure Rocket/motor/
  common signature chain and all current loaded motor packets.
- `specs/launcher-warnings.md`: illumination, datalink and warning boundaries.
- `specs/live-replay.md`: integration, controls, display and replay contract.

`tools/audit.py` writes bounded current-build key/function references and focused
assembly. `tools/coverage.py` enumerates every entry in the supplied live unit
list and launch-profile index. It never equates those historical catalogues to
every missile in the newest datamine. `tools/validate.py` compares original code,
native C++, Node WASM, Chromium WASM, instance restart, and explicit errors.
`--replay` checks retained answers without opening the game executable.

The research fixtures are numerical cases, not observed in-game engagements.
There is no new claim about hit, miss, decoying, reacquisition or warning behavior.
The workstream output directory is `outputs/seeker-cm`, ignored by Git. Required
source is under this directory, not in a snapshot of the repository. Shared
research, executable, datamine, FM assets and baselines are referenced in place.

See root `REPORT.md` for actual validation results, commands and artifact sizes.
