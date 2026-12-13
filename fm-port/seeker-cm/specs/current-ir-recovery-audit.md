# IR/source recovery audit

This audit is for the recovery-only milestone in MECHANICS-RECOVERY.md.
It does not promote retained implementation drafts, proposed patches or unrun
tests. Scope is the current66 live optical missiles and96 supported aircraft,
with the user's flat-ground/void scene and a scripted launcher.

Authority: executable2.61.0.69 SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`,
installed resources2.61.0.71 and the retained original-loader packets.

## Classification of owned mechanisms

| Checklist rows | Classification | Direct evidence and limits |
| --- | --- | --- |
| SIG-11 | RECOVERED | current-ir-aircraft-sources.md and current-aircraft-source-recovery.md:96/80 resources,141 aim entries; exact resource-default pointer chain, loaded node states/matrices, cached bbox/radius/center and source IDs |
| SIG-12 | RECOVERED for source sampling/history | Current pose140e4b220, wrapper140fce150, publisher140decb20, initial/reset publication140dec464/97d and local publication140e0d704..782; whole-world queue/publication phase is separately tracked by LIVE-03 |
| IR-01..05,IR-08 | RECOVERED | Current optical loaders/modes and current-ir-manager.md/current-ir-launch-admission.md; constructor, commands, prelaunch and flight parents, exact clocks and source/designation rules |
| IR-06,LCH-01 | RECOVERED | Current admission145509e60/14402ac00/14402ad70/143666e90, phase gate1414904be, weapon request1413e18f0, selection14147f230 and shared release14148c230/14148d368; algorithm details below |
| IR-07 | RECOVERED | Complete current66 feature census and native rejection/gate sequence below; no missile-name-specific rules |
| IR-09 | RECOVERED | Current14414c470→144150e80→14414ba40,1405fb4f0 grid order and deferred Sun; grouping exclusions and tie rules below |
| LIVE-04 | RECOVERED for FP/tick mechanisms | current-ir-fp-context.md; native48Hz/time inputs, per-worker FP setup, real Rocket/collision pool linkage and explicit inline/incoming-context boundary |
| Non-live TV/surface/grouped/wide-scan optical modes | NOT APPLICABLE | Current66 family4 packets all have surfaceAsTarget0,targetsResolution0,scanHalfSector0,boundaryTrack0. Broader169 packets are retained, not supported-family claims |
| IR source-channel launch mutation for current live missiles | NOT APPLICABLE | All66 full parent packets have lockMode0;14402d9f0 calls14067e2f0 only for signed lockMode>0. The shared dispatcher itself is recovered for radar/non-live consumers |

The full global event/scheduler chronology and automatic-warning command
production remain separate shared recovery rows. No missing test run or
unimplemented FM adapter is classified BLOCKED.

## Complete current IRCCM feature census

The census joins all66 live IDs to ir-flight-properties.json/.bin, taking the
loaded optical object at parent+88. No live ID is missing. Loaded values are
authoritative, not inferred from display labels:

- 53 masks are 0; 13 masks are 4 (band 2).
- 17 have minimum gate sine +5c smaller than full-FOV sine +34.
- All 66 have outGateTransparency 0.
- The union is 22 missiles: 9 with a narrower gate only, 5 with rejection only,
 and8 with both;44 have neither of those two loaded features.
- All 66 have surfaceAsTarget 0, targetsResolution 0, scanHalfSector 0 and
 boundaryTrack0. None has a second optical head.

The13 rejection-mask missiles are atam_mistral,cn_ty_90,il_pyton_4,jp_aam3,
su_9m336,su_9m342,su_9m39,swd_rb74m,us_aim92_stinger,
us_aim9l_i_1_sidewinder,us_aim9l_i_sidewinder,us_aim9m_sidewinder,us_fim-92b.
Four (swd_rb74m and the three listed AIM-9 variants) load relative threshold
0.10000000149011612 and reaction time0.019999999552965164. The other nine load
0.0010000000474974513 and0 respectively. These are native float32 values.

The17 narrower-gate missiles are atam_mistral,cn_pl8b,cn_ty_90,
fr_r_550_magic_2,il_pyton_4,su_9m336,su_9m342,su_9m39,su_pl5e2,
su_r_27et,su_r_27et1,su_r_27t,su_r_27t1,su_r_73,su_r_73e,
us_aim92_stinger,us_fim-92b. This list is an audit result, not an implementation
dispatch table. Generic loaded coefficients govern every missile.

The exact keys/consumers are gateWidth14414b2d1..2ef,
outGateTransparency14414b2fc..310,bandMaskToReject14414b31d..331,
repeated bandToReject14414b347..500,signalRelRejectedTreshold14414b553..567,
rejectionReactionTime14414b574..588,targetsResolution14414b592..5a6,
scanHalfSector/scanPeriod14414b5b1..5ee,boundaryTrack14414b5f8..60c.
Shared tracking/filter keys and strict gap/reseed/prolongation rules are in
current-optical-modes.md. No separate real-world IRCCM mechanism is added.

## Candidate competition, ordering and ties

For each source in the native grid order,144150e80 visits bands0..9 and skips
gain below4.999999873689376e-05. It calls the finite candidate response with
the band's bit plus optional emission-aim mask. Current emission-aim mask is
1024, from gameplay targetSignature/Optic/InfraRed/emissionAimSourcesMask,
consumer global14805f0e0. A candidate replaces the source's previous best band
only when its signal is strictly greater; equal signals keep the earlier band.

The cache/subpart branch preserves the existing part first, then the hinted
part, then the native part order. In the final part scan, score>best skips a
part; equality remains eligible and a successful ray can replace the previous
part. That tie behavior differs from the band tie. Visibility/background state
and cache time are carried in the original order.

Observation14414c470 transforms each accepted source into the head gate and
accumulates two weighted sums. Gate membership uses strict absolute-angle
comparisons. The inside sum receives full signal inside the gate and the
authored out-of-gate fraction outside it; the outside sum receives sources
outside the gate. All accumulation follows native source order without sorting
or replacing it by a brightest-aircraft/flare choice. Sun is queried and added
after all ordinary sources, with its own native projection operation order.

The inside aggregate is chosen only when its total is strictly above1;
otherwise the outside aggregate is chosen. Reported strength is the maximum
of both totals. Rejected-band weighted signal is compared using strict
`rejected > relative_threshold * selected_total`. The rejection timer adds
the actual supplied float duration on that condition, otherwise resets to0;
rejection occurs only after strict timer>reactionTime. Total-signal and finite
angular-size admission gates remain independent.

Accepted measurement is the native normalized weighted direction, not a
forced single-object winner. The ordinary unclustered state writes identity
ffffffff; optional reporting retains up to eight source IDs/weights in source
order. A new simulator label such as decoyed must not be invented as an
additional binary seeker state. The recovered measurement and subsequent
guidance/fuze behavior determine the engagement outcome.

## Higher-level launch and release selection

14147f230 reads the real channel array. For the aircraft branch it optionally
filters by the selected pylon's first matching-trigger projectile property.
When both property+80 values are nonnegative it compares those values;
otherwise it compares property identity. It visits array pairs in order,
tests virtual+D0(true), then virtual198 and virtual+B8(true), and chooses the
fuller positive side of the first available pair; ties choose the left side.
The non-aircraft branch returns the first available entry instead.

Current RocketGun virtual198 is the−1 leaf. Availability1413de930 first queries
damage14144d6d0, rejects flag705, queries damage again, then applies the native
selected/synchronized count rule and tests count!=0. This is not the later
pending-request/salvo availability rule. B8's count1413de530 uses one damage
query. The original method call ordering is part of recovery.

14147f7b0 reads1a8,1b8,1c0,1c8,1b0 in that order after selection. The common
release gate preserves native gear/bay quantization, signed count behavior,
float/double comparisons and atmospheric-speed polynomial. The prelaunch
phase/envelope rule is separate: phase>3f or operated1, followed by its native
flags/owner gate and the surviving request. Ordinary current IR uses LOBL;
the generic phase50 LOAL rule is recovered without requiring an invented lock.

## User-directed stopping-point handoff

Research stopped at the user's explicit request. No further implementation,
exports, tests or investigation are authorized by this handoff. Retained code
is a draft; the prepared numerical suites were not run by this workstream.

| Recovery item | Status | Evidence or exact remaining question |
| --- | --- | --- |
| IR-06 / IR-07 / IR-09 | RECOVERED | Current66 feature census, ordinary observation/IRCCM competition, lock/admission and exact property packets; this audit and current-ir-manager/world/launch-admission specifications |
| SIG-11 / SIG-12 | RECOVERED within source-method scope | current-ir-aircraft-sources.md: actual resource default matrices, histories and sampling; enclosing schedule remains LIVE-03 |
| LIVE-04 | RECOVERED | current-ir-fp-context.md: startup and actual physics/collision worker FP setup, explicit inline caller context |
| LIVE-01 | PARTIAL | current-ir-ecs-phase.md: manual/global scheduler ordering recovered; separate Air virtual130 lifecycle and final commit/substep placement need reconciliation |
| LIVE-03 | PARTIAL | Local synchronous event/count, deferred creation/resource-ready appearance and grid publication recovered; complete physical/sensor/collision/replay schedule not closed |
| CM-14 contribution | PARTIAL | current-ir-fm-integration.md: exact resource getters and conditional collector entry points recovered; all current frame branches versus release not reconciled |

No genuinely unavailable evidence was identified for these remaining items;
they are not BLOCKED. Pending native targets are140e546a0 and its virtual130
caller chain,140df52b0's later commit/substep loop,143256c10,1431a2930,
140e42db0 and140388a70's collision/sensor completion obligations. Scripted
launcher record contents remain explicit inputs; the native copy and selector
rules do not authorize inferred source records or an assumed host schedule.

The ownership set comprises the ir_scene*, ir_manager*, ir_world*,
ir_cm_inputs* and ir_fm_integration* files under fm-port/seeker-cm and its
tools directory, plus current-ir-*.md specifications. The only frozen-FM edit
proposal is ir_fm_integration_resources.patch; it remains unapplied. The
read-only FM transfer and LIVE/PERF trees were not modified. No commits,
pushes or deployment occurred.

Owned retained input evidence totals1,300,867 logical bytes across14 files:
aircraft geometry final/pilot pairs60,358; IR parent final/pilot pairs970,997;
CM input final/pilot and material pairs269,512. The measured CM subset uses
282,624 allocated bytes. Shared root-managed native exports are not included
in this ownership subtotal. Full mesh payloads, actual runtime effect indices
and numerical acceptance traces were not retained or claimed. Exact asset
identities, native-loader bytes, symbolic effect names, source hashes and
concise corrected extraction failures remain in their manifests.

There are no running jobs owned by this agent. The final documentation edits
record existing findings only; implementation and numerical validation remain
outside this stopped recovery milestone.
