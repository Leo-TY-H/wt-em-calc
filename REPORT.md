# Mechanics recovery — stopped handoff

**Stopped at the user's instruction: "collect findings and stop". Recovery is
incomplete.** The earlier completion condition (no PARTIAL items) was not met.
Unfinished analysis remains PARTIAL; it has not been relabelled BLOCKED or
RECOVERED to satisfy that condition. Implementation, validation and live
integration remain separate milestones.

The authoritative checklist is
[MECHANICS-RECOVERY.md](fm-port/seeker-cm/specs/MECHANICS-RECOVERY.md).
It covers the original signature, IR/radar seeker, countermeasure, launcher,
warning, control, display-state and replay mechanisms.
At this stop: **40 RECOVERED, 16 PARTIAL, 0 BLOCKED, 4 NOT APPLICABLE**. Current coverage is
96 aircraft, 123 catalogue missiles (66 IR, 57 radar), and24 CM projectile
options. The wider installed inventory is retained as reference, not claimed
as supported live engagements.

## Handoff files

- [Recovery checklist](fm-port/seeker-cm/specs/MECHANICS-RECOVERY.md).
- [Coverage table](outputs/seeker-cm/coverage-recovery.csv) and
  [classification/evidence metadata](outputs/seeker-cm/coverage-recovery.json).
- [Current source patch](outputs/seeker-cm/handoff-recovery.patch).
- [Source/evidence manifest](outputs/seeker-cm/recovery-manifest.json) and
  [packaging check results](outputs/seeker-cm/recovery-handoff-check.json).
- [Self-contained continuation prompt](fm-port/seeker-cm/specs/CONTINUATION.md).

The older `outputs/seeker-cm/handoff.patch`, `manifest.json` and coverage files
remain unchanged as historical checkpoints. Use the recovery files above for
this handoff. The patch includes existing unvalidated drafts as well as the
recovery documents and tools; applying it does not establish live equivalence.

## Recovered findings

Aircraft recovery includes current engine/afterburner/aspect/thermal/RCS
algorithms, unit source composition, original coefficient output for all96,
and collision-resource geometry for96 aircraft/80 models/141 aim entries.
The native source samples resource-default matrices, not arbitrary rendered
animation matrices. See
[current-aircraft-source-recovery.md](fm-port/seeker-cm/specs/current-aircraft-source-recovery.md)
and the current IR aircraft-source specifications.

The66 supported IR missiles have documented native properties, parent states,
commands, warmup/search/launch rules, IRCCM feature census, source ordering and
competition. Tracking uses native weighted measurements and exact ties; it is
not a generic brightest-object selector. See
[current-ir-recovery-audit.md](fm-port/seeker-cm/specs/current-ir-recovery-audit.md).

Radar recovery includes the loaded properties, return/gate/clutter/multipath
kernels, aggregation and tracking state. The current missile observer passes a
NULL ray cache even though the global cache setting is enabled. Full launcher
record production and the remaining warning/source-state connections still
need reconciliation; see [the stopped radar audit](fm-port/seeker-cm/specs/current-radar-recovery-audit.md) and
[current-radar-warnings.md](fm-port/seeker-cm/specs/current-radar-warnings.md).

All24 CM property options have original-code packets, including motor,
signature, geometry, mass and corrected RCS cache inputs. Motion, burn/bloom,
ordinary expiry and the current terrain/retirement rules are documented.
Ordinary current CM terrain contact is nonterminal in the recovered flat/no-
water branch; no bounce or immediate deletion was invented. See
[current-cm-collision.md](fm-port/seeker-cm/specs/current-cm-collision.md).

Launch notification/count consumption is synchronous for the applicable active
owner. Entity creation is queued; actual appearance/start callbacks assign
identity, activate the projectile and bind its spatial-grid entry. There is no
invented fixed one-tick activation delay. See
[current-ir-ecs-phase.md](fm-port/seeker-cm/specs/current-ir-ecs-phase.md).

Controls recovery covers actual held-action dispatch, periodic programs, mode
cycling and automatic-slaving toggles. The complete current mouse-aim preset
chain gives authored combined/mode-cycle bindings; separate flare/chaff and
periodic/slaving actions are unassigned in that chain. Native action IDs were
corrected from an earlier off-by-one table interpretation. See
[current-controls-recovery.md](fm-port/seeker-cm/specs/current-controls-recovery.md).

The world remains infinite flat ground atY=0, with no water/scenery. Native
query contracts remain distinct. Current impact smoke exists, but its mask9
does not block IR family4, radar family1 or RWR family2 queries. Native worker
FTZ/DAZ setup is recovered; draft WASM equivalence is unvalidated. See the
flat-world, radar-smoke and IR floating-point specifications.

## Unfinished recovery

The checklist retains row-level PARTIAL classifications. Main outstanding work:

- Effective CM preset/slot assembly and selected ammunition/group/count order:
  reconcile `140fed990` and its five retained child exports with
  `1414aa8b0`/`14145ed70`. The last already-running export batch finished during
  consolidation; those new exports have not been promoted to recovered logic.
- Complete reached shared RNG draw schedule, especially terminal effects in
  `140beb830` and `1402fde40`, plus remaining FX indirect-service contracts.
- SARH/ARH launcher/provider/datalink record production, metadata/name-ID tables,
  and final warning/automatic-command source and phase relationships.
- Complete physical/input/sensor/collision/replay chronology and conditional
  FM resource-mass refresh relative to release. Pending parents include
  `140e546a0`, `140df52b0`, `143256c10`, `1431a2930`, `140e42db0`, `140388a70`.

These are unfinished investigations with available evidence. No unavailable-
evidence blocker has been established. The phase audit corrects an earlier
misidentification: the scene-input camera helper does not call Air virtual130;
scene input directly calls the global controller. The separate Air input path
still needs reconciliation.

## Files and ownership

Owned changes are `REPORT.md`, source-only `.gitignore` allowances, and
`fm-port/seeker-cm/`: mechanism specs, isolated C++/WASM drafts, original-code
research/comparison tools, proposed interface patches and handoff tooling.
This stopped phase added/reconciled documentation and bounded recovery tools;
implementation was frozen when the milestone boundary changed.

The worktree is
`C:/Users/guowe/.codex/worktrees/seeker-cm/WT-FM-Reconstruction`, branch
`codex/seeker-cm`, base`c6e10091a5c09a48817e9f054bb9863705628a51`.
LIVE, PERF, website UI, server, main, stamped runtime and read-only FM sources
were not modified. No commit, push, deployment or release was performed.
The proposed FM export/resource patches remain unapplied.

Authority is current aces.exe2.61.0.69, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`,
with installed resource archives2.61.0.71. Addresses are build-specific.
The read-only S2 FM transfer and historical isolated export/parity evidence
remain identified by their own hashes. No engagement captures are required
or requested; the user explicitly excluded them.

## Checks, evidence and storage

Recovery used original instructions, loaded datamine packets and direct game
scripts. No new port comparison batch, browser smoke test or timing benchmark
was run in this recovery-only/stopped phase. Earlier component and FM tests
retain their exact historical source hashes and boundaries; they do not certify
the current connected drafts. Current browser20.8ms performance is unmeasured.

Consolidation checks only source syntax, input/source hashes, ownership and
patch integrity. Results and historical source drift are recorded in
`recovery-handoff-check.json`. Missing tests are later-milestone work, not a
reason to label a recovery question BLOCKED.

The final recovery manifest records every retained path/hash, exact logical and
allocated bytes, source bytes added, artifact growth and remaining scratch.
The declared retained workstream ceiling is150MB; summary and diagnostic limits
remain1MB/25MB compressed. Temporary Ghidra imports used the documented bounded
exception and discarded their projects natively. Small cache/log files remain:
an earlier automatic approval review rejected their cleanup as "blocked by
policy"; no bypass or alternative deletion was attempted.

Known evidence limits: full collision meshes/packs were not duplicated; original
packs remain referenced by path/hash. Runtime effect/name indices are explicit
relocations rather than asserted native-session numbers. The extended680-target
FX callback scan was console-only and its full graph was not retained; the
smaller retained graph/data bundle does not prove the remaining RNG closure.
Some loader reports reference tool revisions predating the current sources;
the exact hash drift is listed in the packaging checks. Those loader replays
were not rerun at this stop. There is no full-engagement acceptance or
connected timing evidence.

All parallel work is stopped after documentation consolidation. Continuing
requires a new instruction; the continuation prompt resumes recovery only.
