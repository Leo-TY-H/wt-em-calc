# Seekers

Historical outline. Current recovery classifications are in
`MECHANICS-RECOVERY.md`; its linked current specifications supersede resolved
open questions here. Implementation/validation/integration remain separate.


Status: **UNVERIFIED current full seeker behavior**. Existing engine geometric
observations and historical accepted offline managers remain intact. No tuning,
invented notch, inverse-square signature law, or per-missile heuristic is added.

| Current key | Current candidate consumer(s), static xrefs | What is not established |
| --- | --- | --- |
| `bandMaskToReject` | `0x1415b5120`, `0x14414ac50` | Current IRCCM state update and rejection sequence |
| `angleMax` | `0x1434f0520`, `0x1455276c0`, `0x14633ab10` | Caller-specific meaning and units |
| `rateMax` | `0x14141aa10`, `0x1434f0520` | Head-rate application order |
| `lockTimeOut` | `0x144029610`, `0x1455205b0` | Timer transition order and reacquisition |
| `uncageBeforeLaunch`, `inertialNavigation` | `0x144029610`, `0x145519f60`, `0x14551cca0`, `0x1455205b0` (inertial also `0x1415b5120`) | Current launch/flight state machine |
| `lockAfterLaunch` | `0x144029610`, `0x1455205b0` | Activation and target handoff |
| `datalink` | `0x1415b5120`, `0x14550a8e0`, `0x1455276c0` | Message sampling, latency and ownership |
| `dopplerSpeed` | `0x1415b5120`, `0x1436cfd60`, `0x14405f3b0`, `0x14413d250` | Gate setup versus signal evaluation |
| `groundClutter` | `0x1436977b0`, `0x144154510` | General sampled clutter and aggregation |

The generated audit adds further exact-key matches and records absent strings.
An absent exact literal (for example `fov`) is not proof a mechanism is absent;
the key can be interned, formatted or resolved through another mapping.

Historical AIM-9M assets have `rangeBandN`, `rangeMax`, `fov`, `minAngleToSun`,
`lockAngleMax`, `angleMax` and `bandMaskToReject`. Their historical values are
not current-build defaults. Historical source includes optical scan/manager,
radar finite-frame/ground/associated-search and common guidance bindings. Those
are recovery starting points, not interchangeable with the current executable.

**S1 (IR):** recover current query scheduling, admission, angular response, band
selection, finite target/subparts, candidate iteration/grouping, Sun/background,
strength/range gates, IRCCM modes, gimbal/rate, caging, lock/launch, inertial
suppression and reacquisition. Preserve exact IDs and candidate tie ordering.

**S2 (radar):** recover current SARH/ARH observation, bistatic/source geometry,
beam/scan scheduling, channel/visibility filters, finite Doppler response,
ground aggregation, multipath, notch, candidate grouping, pitbull and loss/relock.
Do not substitute the historical sampled-clutter Unicorn backend into browser
code: it is an executable-dependent reference, not a portable algorithm.

**Per-tick order: UNVERIFIED.** The old offline adapter supplied ordered sources,
worker completions and scene responses to the manager, then fed its output to the
common guidance/body context. To recover the current order, trace the current
manager's parent, observation callbacks, worker queue consumption, controller and
integrator calls; retain writes and flags even on rejected observations. No
guessed ordered loop is presented as game logic here.

Required comparisons: original manager state before/after every tick, full
60-byte candidate records, candidate order and selected IDs, beam and inertial
state, all RNG consumption, lock-loss causes and relock timing. Separate numerical
provider acceptance from verified hit/miss/decoyed outcomes.
