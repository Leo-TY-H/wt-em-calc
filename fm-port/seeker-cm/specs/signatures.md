# Aircraft signatures

Historical outline. Current recovery classifications are in
`MECHANICS-RECOVERY.md`; its linked current specifications supersede resolved
open questions here. Implementation/validation/integration remain separate.


Current implementation: see `current-aircraft-signatures.md` for the .69 FM
provider, engine emission/turbine ports, 12,288 combined reference fixtures and
the FM export proposal. The historical outline below does not supersede those
more specific results or close the remaining unit-wrapper/input-loader gates.

Status: **UNVERIFIED for 2.61.0.69 live flight**. The new projectile provider is
not an aircraft engine or aircraft RCS model. No aircraft row is promoted by its
tests. All 96 expected live units must be enumerated from the actual unit index;
the generated coverage report records the observed count without hardcoding 96.

Current exact-string xrefs are retained in `static-audit.json`. They identify
candidate consumers, not proved whole mechanisms. Keys recovered from current
binary strings include:

- `engineInfraRedBrightnessAspectMultFront/Side/Rear`,
  `engineAfterburnerInfraRedBrightnessAspectMultFront/Side/Rear`;
- `enginesInfraRedBrightnessMult`, `airframeInfraRedBrightnessMult`,
  `sunInfraRedBrightnessMult`;
- `engineInfraRedBrightnessSourcesMask`,
  `engineAfterburnerInfraRedBrightnessSourcesMask`,
  `airframeInfraRedBrightnessSourcesMask`;
- `radarCrossSectionAspectMultFront/Side/Rear`,
  `airframeRadarCrossSectionSourcesMask`;
- `airframeInfraRedTemperatureRatioToBrightnessPwr`,
  `airframeInfraRedTemperatureMachBase`.

Exact current consumer addresses are in the generated key-reference table;
per-key semantics, default values, loaded globals and their call order are
UNVERIFIED until their consumers and initialization are traced. Do not use
key names as a formula, or a static PE default as a loaded runtime value.

The reusable historical `.80` pipeline is documented in the shared research
`SEEKER-INTEGRATION.md` and these Python modules, which were not modified:

| Stage | Historical .80 address | Evidence boundary |
| --- | --- | --- |
| Engine state | `0x140eaf140` | Native 80-byte state; RPM/quantization/observer overrides |
| Engine emission | `0x142fad8d0` | Engine/turbine/mode state inputs |
| Loaded turbine table | `0x1449c9de0`, `0x1449ca2e0` | Grid and lookup state |
| FM signature | `0x143fbb940` | IR engine/afterburner/airframe, radar body/propeller, finite output |
| Aircraft wrapper | `0x140eaf540`, `0x140eb01f0` | Fire, attachments, unit scaling and auxiliary sums |

Historical order: refresh engine state; query FM family; compose aircraft-level
fire/auxiliary/attachment records in caller order; then seeker range/band/scene
response. Current tick ordering and whether each stage is sampled before/after
FM integration are **UNVERIFIED**. No current runtime implementation is claimed
from that historical outline.

**A1:** relocate/recover the current loaders, engine state, FM provider and
aircraft wrapper; connect live FM fields and fully upgraded assets. The live
state10 position/velocity/quaternion output is insufficient to infer turbine,
afterburner, thermal or attachment state. Extend the FM adapter only with its
owner's reviewable patch after exact fields and sample order are established.

**A2:** recover current visibility, terrain, cloud queues, Sun and ground
background generation and their observation timestamps. Sun/ground are not
aircraft-only constants. Historical offline tests supplied environmental
answers; a clear-scene assumption cannot establish live engagement parity.

Required acceptance: native-record bytes at all aspect endpoints and intermediate
directions, throttle transitions, afterburner states, engine combinations,
attachments and supplied scene intervals, prioritizing uncertain binary
boundaries for targeted checks. No engagement captures are required. Keep
positive/side/negative native ordering distinct from ambiguous
front/rear prose. The world frame remains left-handed (+Z left wing).
