# Current CM geometry and auxiliary inputs

The input collector uses executable2.61.0.69 SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`
and the24 installed CM option definitions already identified by `cm-properties`.
The original code executes under bounded decoded-DataBlock/allocation services.
No values are fitted or taken from real-world mechanics.

## Geometry and global settings

`1437dbb90..1437dc0e6` loads the104 bytes copied into Rocket body+150, including
caliber, mass, aerodynamic-axis quaternion, inertia, length, areas and drag/lift
coefficients. It calls `143268f30..1432695c2` for `CyMachMult`, with the actual
`1432695d0` point/curve helper. Loaded Cy rows are12 bytes each; their original
pointer/count/capacity descriptor is at resource+68/+70/+74.

The loader's mutable defaults are initialized by `1437db870`, reached at
`140ea451a` from `gameparams.shellBallisticsParams`. Current data sets
`useCxiMach=true`, `applyWingAreaMultToCxAoA=false`, `maxAcceleration=6000`
and `props.CxAoA=9`; the original global loader applies those values before
collecting any geometry. The remaining defaults use current executable data.
Gravity147b23cf0 is an explicit initial-world input with image bits411cf5c3;
the collector does not assert it is identical in every possible mission.

The geometry bank is147ba33c0/147ba3428. Its registration path calls the loader
at141404bbf, then conditionally considers context+1c as a mass override.
Every current CM option explicitly supplies positive nested Rocket `mass`,
so the native getter/branch at141404bf1..141404bfc excludes that override.

## Separate mass resource

The72-byte resource in147ba34f0/147ba3558 is loaded by `1445fa130` at
141405b13. Its curve child is `141cf39c0`. The registration wrapper subsequently
copies matching registered geometry caliber/mass into+8/+4 at
141405b4c..141405b5b, and has a separate tiny/missing-mass fallback.
Outer `bullet.mass` must not be substituted automatically: the representative
chaff input has outer mass1 but both actual selected-rocket loaders return
0.009999999776482582. The collector retains the raw mass-loader record and
geometry record separately, with bank provenance, so the wrapper can be bound
without conflating resource types.

## Auxiliary effects and smoke

`140bae480..140bb004b` loads the complete200-byte auxiliary record, initialized
by the original fragment141405f5d..141405fed. Four vector descriptors at
+20/+38/+50/+68 own16-byte effect rows. All reachable rows are retained.
Opaque effect indices from14154a9d0 are represented by semantic relocations
and exact authored/default effect names; they are not claimed to be the game's
session-specific numeric resource IDs. The visual effect resource loader is
a separate consumer binding.

Ammo context+18 scales smokeTime. The CM RocketGun path skips the unrelated
gun branch that loads reloadTime. Its value1 comes from14145fe7d/feb9 or
141460758/793, is restored at141460a60 and stored at141466122; the appended
group path also explicitly supplies1. Context+1c is−1. The populated+70 cache
passed to1413fdbf0 identifies the actual selected nested Rocket block.

Auxiliary arrays require the real physical-material domain even in the flat
world. `140370470` loads `config/physmat.blk` at140370604..140370611.
Count is PhysMats child count minus one (1403708b4..1403708b9), and the loop
starts at child1 (14037107f), excluding the first default-parameters block.
Current installed data has86 material records, stride188. The auxiliary loader
uses each name and flags+a9/+aa; `140371e80` loads these from `isWater` and
`isUnit`, each default false, at140371f89/14037208d. The exact physmat input is
retained once as `ir-cm-inputs-physmat.json.gz`.

The auxiliary pierce fallback also depends on membership in splash/shatter
banks147bb0680/147bb0550. Rather than assume these banks empty, the collector
executes their original admission predicates14347eec0 and143629750, called
from1414007e0 and141400ba6 before auxiliary registration. Their results are
retained for each option and supplied as the exact queried membership.

## Evidence status

Full collection passes all24 options and48 dispatch variants, with zero
failures. `ir-cm-inputs.bin` retains12,808 bytes and its JSON manifest226,152
bytes. The binary SHA256 is
`e2b3bb9a85cb1a607bd6e57a6109bbb34d87e05025c50a9b311affab9d1b103c`.
Every smokeShell/explosionSmoke flag is zero, and both original splash/shatter
bank admission predicates return false for all24. Every raw mass-loader value
equals its geometry mass.

The representative chaff pilot retains3,152 binary bytes and22,016 summary
bytes. The physmat input and manifest retain5,384 bytes. Total retained CM
input evidence is269,512 logical bytes and282,624 allocated bytes across these
six files, measured with Windows FileStandardInfo. The exact owned staging
file was removed; empty staging directories remain.
The first pilot's missing-world read at140baed5d is recorded in failure history;
no incomplete packets were accepted. The coordinated numerical/runtime
validation remains a separate step; this collection certifies original-loader
inputs, not a completed live engagement.

Reproduction uses `tools/ir_cm_inputs_physmat.py --references <main-repo>
--game <installed-game>`, followed by `tools/ir_cm_inputs.py --references
<main-repo> --binary <current-aces.exe> --smoke-scale 1
--smoke-scale-provenance <the RocketGun producer addresses above>`.
The original current-input pilot adds `--pilot`; collection of all24 omits it.
Both writers enforce the shared retained plan and their documented finite caps.
