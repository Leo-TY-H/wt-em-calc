# Continuation prompt

Use this prompt to authorize a new milestone after reviewing the recovery
handoff. It does not authorize the current recovery session to continue.

---

Resume **mechanics recovery only** for the War Thunder game simulator from
the user-stopped, incomplete recovery handoff. Read the handoff before changing anything. The goal is to reproduce
the game's aircraft signatures, missile seeking/tracking and flare/chaff
behavior using only the executable and datamine. No real-world substitute,
fitting, guessed constants or missile-specific outcome rules are allowed.

Workspace and authority:

- Main repository, read-only for this work:
  `D:\Downloads\WT-FM-Reconstruction-Windows-2026-09-24\WT-FM-Reconstruction`.
- Owned worktree:
  `C:\Users\guowe\.codex\worktrees\seeker-cm\WT-FM-Reconstruction`, branch
  `codex/seeker-cm`, base `c6e10091a5c09a48817e9f054bb9863705628a51`.
  Its dirty source is intentional. Inspect status/ownership and preserve it.
- Read `REPORT.md`, `fm-port/seeker-cm/specs/MECHANICS-RECOVERY.md`,
  `outputs/seeker-cm/coverage-recovery.json`, and
  `outputs/seeker-cm/recovery-manifest.json`. The current source patch is
  `outputs/seeker-cm/handoff-recovery.patch`. Historical `handoff.patch` and
  `manifest.json` remain at their original paths with older acceptance bounds.
- Current recovered executable:
  `D:\New folder\Games\War Thunder\win64\aces.exe`, build 2.61.0.69,
  SHA256 `fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
  Installed resource archives used by recovery are 2.61.0.71. The manifests
  identify every archive/input hash. A newer build requires a fresh source
  audit; old addresses are not automatically valid for it.
- Read-only FM source:
  `D:\Downloads\WT-FM-Reconstruction-Windows-2026-09-24\_cloud_transfer\fm-src-current`.
  It includes fleet/fuel/free-look/S2 patches and identifies baseline WASM
  `a38656b88cf149c9f1460c5ca8a688b6abea51c9c1edb77a4d60d8b5df0f6c77`.
  Current executable and frozen FM layouts differ. Use documented per-field
  mappings, never a blanket address shift.

Milestone boundary:

The previous session stopped because the user said "collect findings and stop".
Its PARTIAL rows are unfinished analysis with available evidence, not BLOCKED
items. Resume those exact questions from REPORT and the mechanism checklist.
Do not redo completed recovery or treat untested draft implementation as missing
source evidence. Keep RECOVERED/PARTIAL/BLOCKED/NOT APPLICABLE classifications
honest and documented.

The authorized stopping condition for this continuation is: every original
mechanism is RECOVERED, demonstrably NOT APPLICABLE, or explicitly BLOCKED by
unavailable evidence. No PARTIAL or unclassified rows may remain. A BLOCKED row
makes the recovery milestone incomplete. At that point, consolidate REPORT,
coverage, the handoff patch and a continuation prompt, then return control.
Do not proceed automatically into implementation, validation or live integration.
If recovery has already been completed by someone else, return control rather
than treating this prompt as authorization for the next milestone.

Exact remaining recovery leads at this stop:

- Selected CM loadouts: `140fed990`, `14047c0b0`, `140feee80`, `140fe9c50`,
  `140feb3a0`, `140fe9760`; reconcile flattened mount instantiation
  `1414aa8b0` and ammunition/group loading `14145ed70`. These exports are
  retained; a completed export is not a completed analysis.
- Shared terminal-effect RNG: `140beb830` and wrapper `1402fde40` still need
  targeted recovery, including identified shared-seed advances. Finish the
  reached FX indirect-service contracts. The 680-target extended callback scan
  was console-only; its full graph was not retained, so do not cite it as
  durable acceptance evidence.
- Physical/input/sensor/mass cadence: `140e546a0` lifecycle/callers,
  `140df52b0`, `143256c10`, `1431a2930`, `140e42db0`, and `140388a70`.
  Scene input calls the global controller directly; the earlier camera-helper
  interpretation as Air virtual130 was corrected in `current-ir-ecs-phase.md`.
- Radar launcher/datalink provider production, consistent name-ID/RWR tables,
  and final native warning/automatic-CM ordering: follow the stopped radar
  recovery audit. The core and 24 applicable panel scripts are retained.

Scope and requirements:

- Existing live catalogue: 96 aircraft and 123 missiles (66 IR, 57 radar), plus
  24 distinct CM projectile options. Authored alternative mounts/presets are
  not simultaneous inventory. Fully upgraded does not mean all optional pods.
- World: infinite flat ground at sea level Y=0, otherwise void. Preserve native
  terrain, water, object, sensor-ray, impact and timed-blocker contracts.
  Source evidence distinguishes those queries; do not make them all return zero.
- Existing FM/Instructor and missile motor/guidance/fuze belong to other
  workstreams. Add independent modules and explicit interfaces. Existing engine
  changes must be a listed minimal proposed patch with an explanation.
- `WT-FM-LIVE` has another owner's work and preview on127.0.0.1:8799. Do not
  edit it. Do not edit `WT-FM-PERF`, website UI, shared server, `scripts/`,
  baseline runtime, `.native_em`, `verified.json`, or read-only source transfers.
  UI/live integration requires a separate milestone and proposed patches.
- No deployment, main push, release, shared history rewrite or AI git identity.
  Leo releases. Existing native FM and missile behavior must be preserved.
- Frame is left-handed: +Z is left wing; positive bank is a left turn.
- Preserve the native FTZ/DAZ and dispatch rules documented in
  `current-ir-fp-context.md`. Earlier fixture comparisons used their recorded
  FP domain; they do not certify current connected WASM behavior.
- Physics is48Hz, but native input events/program timers and queued creation
  have their own recovered call boundaries. Use actual supplied timestamps and
  ordering; do not invent a universal one-tick activation delay.
- No engagement captures exist or will be supplied. The user explicitly
  removed them as a requirement. Do not request them or use their absence as
  a blocker. The executable and datamine are the only mechanics authority.
- Browser tick budget is20.8ms; the existing FM uses roughly5ms according to
  the prior project context. No current connected timing claim exists.
  Validation and timing are separate milestones. When authorized, run required
  checks once together at the end, and only one benchmark job at a time.

Evidence and tooling:

Use the current mechanism specs linked from MECHANICS-RECOVERY.md. Current
Ghidra exports are compressed under `outputs/seeker-cm/decompile`, indexed and
hashed by `ghidra-current-index.json`; original instructions remain authority.
`tools/common.py` pins the EXE. Python is the main repository's
`.venv\Scripts\python.exe`, normally invoked with `-B`.
Installed GUI `.nut` files are direct game source, retained under
`outputs/seeker-cm/recovery-source`; their exact archive/span hashes are in
`recovery-source.json`. They were read for mechanics/control/warning recovery,
not applied as UI development. Do not rely on historical UNVERIFIED notes that
the newer controlling recovery specs explicitly supersede.

Follow AGENTS.md and BENCHMARK-OUTPUTS.md. Use bounded writers, retain compact
failure records and exact counters, and do not recursively copy references or
checkpoints. The explicit retained workstream ceiling is150MB in
`outputs/seeker-cm/connected-mechanisms-plan.json`; ordinary summary/diagnostic
limits remain1MB/25MB compressed. The recovery manifest records logical and
allocated bytes, preserved historical evidence, scratch and cleanup conditions.
Do not delete unknown files or bypass a cleanup rejection.

Return the recovery handoff when the stopping condition is reached, with exact
remaining evidence requirements for any BLOCKED item. Keep existing drafts and
historical reports, but do not claim current numerical/browser acceptance.
Do not begin implementation, validation, browser/live integration, UI development
or deployment in this continuation.
