# Launcher support and warnings

Historical outline. Current recovery classifications are in
`MECHANICS-RECOVERY.md`; its linked current specifications supersede resolved
open questions here. Implementation/validation/integration remain separate.


Status: **UNVERIFIED current behavior**. Current `datalink` xrefs are
`0x1415b5120`, `0x14550a8e0`, `0x1455276c0`. They are entry points for research,
not proof of illumination behavior. Current RWR/MAW loader keys and their
consumers have not been established; exact-string searches for `RWR`/`MAW`
were inconclusive. No default warning is invented.

Historical `radar_produced_scene_259080.py`, `radar_support_controller.py` and
`seeker_guidance_runtime.py` bind associated search, support and guidance at
explicit supplied scene/source boundaries. Their 208-byte common context must
not be assumed ABI-compatible with a newer engine or the current game.

**L1:** recover which launcher radar state, illumination/source channels,
antenna/beam geometry, target records and datalink state the current SARH/ARH
manager consumes, when it consumes them and what happens when each expires.
An AI/scripted shooter must run that recovered state machine. A permanent
"illuminated=true" boolean is not equivalent. Current per-tick ordering,
lock maintenance requirements and support-loss transitions are UNVERIFIED.

**L2:** identify each supported aircraft's installed RWR/MAW and upgrades from
matching assets. Trace detection bands, threat taxonomy, scan/track/launch
classification, update cadence, display/audio and suppression through their
native consumers. Require aircraft-specific equipment evidence rather than
infer a warning merely because the simulation knows a missile exists.

Recover the native branches for support present/interrupted, beam exit/re-entry,
radar mode changes, missile activation, receiver fits and no-warning cases.
Use targeted executable-derived checks. Retain warning events, timings and
threat IDs independently of seeker results. Whole-scene order remains open;
engagement captures are not required under the user's revised instructions.
