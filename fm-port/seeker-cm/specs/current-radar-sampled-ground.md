# Current sampled radar ground return

Authority is the current2.61.0.69 executable pinned by `tools/common.py`.
This work is **UNVERIFIED by execution** until the coordinated generation,
original-instruction comparison and browser budget check finish.

## Functions and algorithm boundary

- `144140320..144144420`: complete sampled-ground return,2,961 current
  instructions. This is the Doppler/range-conditioned quadrature used by the
  seeker aggregate. It is not the analytical ground approximation.
- `1434ef7f0..1434f00a8`: its complete point-response child.
- `14413d810`: the existing composed range/Doppler/angle gate child.
- `146c2f9a0`, `146c70c90`: original exponential and arcsine numerical children.
- `144144420`: separate analytical preparation, ported/test-prepared separately.
  `144144700` is the separate analytical evaluator; it must not replace sampled
  quadrature to obtain a convenient engagement outcome or faster timing.

The sampled kernel checks the active mode and radar frequency class, selects
the game's range/Doppler integration-area parameters, performs its early
range/Doppler feasibility tests, constructs its current receiver-relative
orientation, traverses the native integration samples in their original order,
evaluates point response and native gates, applies the selected ground
backscatter curve, and accumulates the return/reference/direction/range fields.
All detailed ordering, constants and branch predicates are retained at their
individual native instruction addresses in the generated C++.

`radar_observation_lift.py` lowers the two complete numerical bodies into
straight-line C++ with explicit labels and branches. There is no instruction
dispatch loop. Its supported instruction operations implement scalar/packed
float32 arithmetic, exact signed-bit operations, x86 unordered comparisons,
native rounding/conversion, register width rules and bounded guest memory.
Unknown instructions or child calls stop generation. Every instruction retains
its source VA; the manifest records both function hashes, instruction counts,
dynamic memory dependencies, generated-source hash and source byte ceiling.

The runtime uses explicit input/property/global/curve/stack regions. A missing
region or instruction limit produces a dependency failure, never an accepted
partial result. Output is published only after the complete original function
returns. Exponential dispatch remains explicit. Profiling registration and
callbacks are outside this numerical interface; the harness supplies an
initialized profiler tag and disabled profiling, without changing numerical
branches.

## Game keys and global producer

`radar_properties_common.py` executes the current original legacy initialization
slice `140e9899b..140e99490`, followed by `144138b20..144139914` and its child
`144139920..144139ae0`. This retains the game's legacy-then-override precedence.

The legacy slice consumes `sensorsConstants`:

- `radarFrequencyBandCrossSection0..4`, falling back to
  `radarFrequencyBandsProperties0..4`; each record contains `band0..17`,
  `crossSectionMult`, sequential `backScatteringN` Point2 values, and
  `treesNonTransparencyMult`.
- `monostaticRadarBackScatteringMult` and
  `bistaticRadarBackScatteringMult`, default1 at `140e99148`/`140e9916c`.
- For both `bistaticRadarRangeGate` and `bistaticRadarSpeedGate`:
  `BeamToAreaMult`, `AreaMin`, `AreaMax`, `BeamToSectorMult`, `SectorMin`,
  `SectorMax`, with native degree/radian conversion and native defaults.

The five32-byte frequency records start at `14808d910`. Each carries the mask,
cross-section factor, tree multiplier/derived coefficient, and a12-byte curve
row array. Ground curve values are produced by original exp2 and sine calls;
interval reciprocals are computed in the original insertion order. Current
assets have six rows per frequency class. The tree coefficient uses original
logarithm and the binary constant at `1472dada0`.

`radarCommon` overrides the shared sensitivity/multipath parameters, optional
frequency-band records, backscatter multiplier, integration-area parameters,
angle-finder/reference-width/chaff/cache flags. The existing current asset
contains no frequency-band overrides, so the original legacy curves persist.
Unwritten fresh-BSS fields are explicitly **UNVERIFIED as live defaults**;
the sampler's required legacy-written fields are retained separately from that
claim. Raw DataBlock Point2 type4 is checked by inline consumers at
`140e99084..140e99091`; it is not inferred from a supplied getter service.

The initialization slice's live-ins are recorded from its containing function:
R12 is the already resolved decoded `sensorsConstants` block; R14 is RSP+30 at
`140e988b8`; XMM8 is1 from `140e93a9a`; XMM9 is the degree conversion from
`140e91edc`; XMM10 is the native epsilon from `140e97e9d`. These are explicit
slice-boundary inputs, not a claim to have reconstructed the whole gameplay
loader.

## End-batch commands and evidence

Run the owned tools with the main reference repository and current executable
as their two positional arguments, after restoring the retained workstream
ceiling:

1. `radar_properties_profiles.py` for current radar mode/gate packets.
2. `radar_properties_common.py` for current ground globals/curves.
3. `radar_observation_lift.py` for the bounded labelled C++ source.
4. `radar_observation_sampled_validate.py` for96 current-profile numerical cases
   against original instructions, native C++, WASM/Node and Chromium.

The generated source is capped at1 MB and retained only under
`outputs/seeker-cm`. Its validation corpus is bounded at200 KB. Function/mode
inputs are retained once. These new tools have not yet been run. Integrated
browser timing remains required before claiming
the kernel fits the48 Hz live simulator budget; functional equivalence alone
does not establish that.
