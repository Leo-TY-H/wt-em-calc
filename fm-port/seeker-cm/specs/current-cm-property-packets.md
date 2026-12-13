# Current Rocket property packets and binding

Authority is the current `2.61.0.69` executable (SHA in `tools/common.py`) and
installed `2.61.0.71` resources. This page covers original-data extraction;
the new portable factory/controller modules have not yet run in the coordinated
port-validation batch.

`tools/cm_factory_properties.py` and `cm_factory_properties_oracle.py` now retain
all 24 complete **numeric-child** RocketProps allocation images, each `0xa80`
bytes, plus byte initialization masks. They execute the original constructors
`14140e320` and `14074bb10`, common loader `14141aa10`, specific loader
`14140fda0`, motor/signature loaders and applicable children. The bank wrapper
`141402700` allocates RocketProps in `0xa80` strides; this is separate from the
`0x808` live Rocket body allocation.

The exact decoded DataBlock, string, bounded allocation and logging services
are supplied. Named effect IDs are explicit symbolic relocations, not copied
IDs from a running process. The original binary performs scalar calculations,
child traversal, conditional defaults and operation ordering. All original
code/input hashes and getter keys are retained in `cm-rocket-properties.json`.

## Inputs and completed extraction

Geometry and mass/auxiliary data are owned by the sibling `ir_cm_inputs*`
collector. `ir-cm-inputs.json/.bin` retain all 24 loaded geometry128, mass72,
auxiliary200 and referenced vectors. The first 104 geometry bytes are the
exact block copied into the live body. All 24 current Cy vectors are empty;
all current smokeShell/explosionSmoke flags are false. The loaded mass bank
uses the nested Rocket geometry mass; outer `bullet.mass` is not its mass.

| Input | Current producer/consumer | Binding |
| --- | --- | --- |
| Geometry identity | `14140eaa0` writes property `+c` before virtual loader `+8` | Extraction-local ID 1 resolves the selected loaded geometry; live registry must relocate this ID |
| RCS coefficient/exponent | Original `140e98740..140e988a9`; getters `140e987dc`, `140e9888b` | `sensorsConstants.weaponCrossSectionParams0/1`; current absent keys give bits `3bb86968` and `3ff33333` |
| Geometry RCS cache | `14141c406..14141c42c` | `(length + caliber)` → original scalar power → multiplier; result `+5fc` |
| Cookoff default | `140e9c6f4` getter → `140e9c6f9` store at gameparams `+1da0`; consumed `141411205` | `gameplay.ammoCookOffThrustDeviation`, current `0.01`, fallback bits `3c23d70a`; Rocket `cookOffThrustDeviation` overrides it |
| Guidance mode suffix | `14141bfc6..14141bfee` → `143667780` | Explicit raw world byte `+35`; current CM omit `guidanceType` and `guidanceTypeInArcade` |
| Motor mode | `143c3dac0` | Current extraction raw flags 0; existing `cm-motors` corpus separately established equality for 0/4/8/12 |

The accepted extraction executes both original SSE and AVX/FMA scalar dispatch
paths for every profile, using the corresponding geometry variant. All 24
images are byte-identical across the two dispatches and therefore stored once.
The JSON retains both dispatch entries referencing that one packet.

Accepted files total **265,098 logical bytes**: 64,512 property bytes, 64,512
mask bytes and 136,074 JSON bytes. Each packet has 2,171 bytes written by the
native constructor/loader. Geometry RCS caches are
`7.914433081168681e-05` or `0.00040404030005447567` according to profile.
The one-profile pilot and all concise harness failures are retained in the
summary. No port numerical tests or benchmarks were run for this extraction.

Two earlier numeric-child runs are explicitly superseded: missing runtime RCS
globals produced a zero cache, and initial 16-byte RIP-data mappings could
truncate long getter keys. The corrected harness executes the original global
loader and retains 256-byte referenced data spans, matching the existing loader
harness. These were harness/input errors, not tuned changes to the simulation.

## Safe consumer boundary

`cm_factory_packet.h` validates the initialization mask before binding the
existing factory/source fields. It checks all consumed factory scalar flags,
the signature records/cache, and each live motor's start/count/used stages.
All such fields are native-initialized in all 24 accepted images. Six signature
padding bytes and unused motor stages/reserved words remain excluded from
semantic replay comparisons. The source adapter copies only used motor fields.

The following fields still have **constructor** values and must not be mistaken
for a complete post-wrapper state:

- `+40`: false; outer `14140eaa0` sets it true after virtual loading.
- `+48`: minus one; `141402700` installs the actual auxiliary resource pointer.
- `+8f8/+900/+908/+910`: null **sound-event** objects; the outer wrapper reads
  `sound_pathStudio` (`1477b625a`), `sound` (`14787b95e`), `sound_inside`
  (`14787101c`), formatted `%s_ai` (`1477f87cb`) and `soundFly` (`1476ce8ed`).
  These are not render-model pointers.
- `+918/+91c/+920/+924`: minus-one sound-event parameter IDs; the three shot
  sound objects resolve `on_shot` (`1477031a0`).

Separate resource registry `147bbd4e8` and model/auxiliary services used by
`cm_factory_reset.h` are separate dependencies. A constructor-null model is
not proof that the actual loaded model is absent. Complete wrapper applicability,
resource publication and the ground-collision path remain **UNVERIFIED** until
their actual producers/consumers are bound. These boundaries are retained in
the APIs and must not be converted into successful empty callbacks. Sound and
effect children also require the shared-RNG audit: presentation is not assumed
seed-neutral merely because it does not directly alter body kinematics.

## Load context and release count provenance

The RocketGun branch allocates the `0xa88` gun at `1414626c2..1414626ff` and
bypasses the unrelated `0x6a8` gun branch whose `1414632e0` reads `reloadTime`.
For CM, context `+18` remains 1 (constant `146c7caa4` at
`14145fe7d/feb9` or `141460758/793`, restored at `141460a60`, stored at
`141466122`); `+1c` is -1 at `141466049`. The appended-group context writes
the same 1/-1 pair at `141466f9a/fa4`. `1413fdbf0` selects the nested `rocket`
child when context `+40` is non-null and caches the result at `+70`.

Initial synchronized count is `params+9c` passed to `1413deb50` at
`14146a16d..14146a174`, after the native gun frame publication. Later count
decrement is launcher virtual `+108` = `1413deea0`, not an assumed subtraction
from every group update. `141439410` calls it at `141439612` when event packet
byte 0 bits 1 and 0x20 are clear; group is packet byte 2 shifted right four.
`cm_release_notify.h` preserves the count/reload/pool numeric order with explicit
clock and reload-duration services. Its caller/wrapper connection is pending.
