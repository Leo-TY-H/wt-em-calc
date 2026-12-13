# Current infrared Sun observation

`optical_sun.h` and the optional Sun contribution in `optical_observation.h`
implement the current unclustered IR observer's solar prefix and aggregation.
Authority is `0x14414c470..0x144150e7e` in aces.exe 2.61.0.69. Surface targeting,
resolution grouping, alternate signature families and world query production
are separate mechanisms.

## Inputs and source addresses

| Input | Current use |
| --- | --- |
| Weather object | Global `0x147bcced0`; presence checked at `0x14414c62f` |
| Disabled flag | Object `+0x364`, checked at `0x14414c64b` |
| World Sun direction | Object `+0x310/+0x314/+0x318`; positive Y required, copied at `0x14414e04f..071` |
| Selected Sun bands | Global `0x14805f0e4`, reductions from `0x14414ebc4`; gameplay `sunInfraRedBrightnessSourcesMask`, optional `sunEmissionSourcesMask` override |
| Sun brightness | Global `0x14805f0c8`, used at `0x14414ec90`; gameplay `sunInfraRedBrightnessMult`, optional `sunEmissionMult` override |
| Loaded band gains | Properties `+4..+0x28`; original `rangeBandN` loader output |
| Angular spread | Properties `+0x44`, constructed by `minAngleToSun` loader at `0x14414b154..1ec` |
| Half-FOV cosine | Properties `+0x30`, from `fov` / `angleHalfSens` |
| Ray threshold | Global `0x147b2982c`, tested at `0x14414ecf1` |
| Ray parameter | Global `0x14805f068`, passed at `0x14414ed10..d5c`; exact world ray service is supplied |

## Order

1. Initialize the local Sun direction to [0,1,0] and strength to zero. A present,
   enabled weather object with positive Sun Y copies its direction. IR family 4
   then projects it on the current observation frame; nonpositive projection
   leaves zero strength.
2. Take the native maximum of selected band gains in ascending band order.
   Widen the projection using the two binary constants at `0x14734f5a0/a4`
   (0.9999619126319885 and 0.008726535364985466), capped at one.
3. Square it. Compute the spread exponential using property `+0x44` and
   `squared - 1`. The core is one strictly inside the native FOV test, otherwise
   the exponential with binary coefficient 1,000,000. Take the native maximum.
   Multiply gain, binary constant 24,034.501953125 (`0x1472e6730`), loaded Sun
   brightness and that response in the original order.
4. Only strength strictly above the supplied threshold calls the original ray
   interface. Preserve the 20,000 maximum-distance argument, 10,000 initial
   mutable distance, zero/null fixed arguments and loaded ray parameter. False
   ray result clears strength. Preserve any supplied direction mutation.
5. After ordinary source aggregation, only solar strength strictly above 0.1
   contributes. The Sun gate computes cofactor dot products before multiplying
   by inverse determinant; ordinary-source gates use a different association.
   Add the full strength inside the gate, otherwise its transparency-weighted
   amount inside and full amount outside. Preserve native source rejection bits.
6. Add the binary synthetic distance 1,000,000,000 (`0x1472c2780`) and extent
   8,726,535 (`0x14734f5a8`) times the corresponding weight. These are game
   constants, not an external model of the Sun. The common signal/IRCCM timer/
   size/finalization decisions then run, including ordinary target reports.
   The Sun has no fabricated entity report or selected-target identity.

## Evidence

`sun-validation.json` records 8,192 cases with zero mismatches in native C++,
Node WASM and Chromium WASM. The first 4,096 reproduce every previous ordinary
observer fixture and its retained original reference bytes. The other 4,096
exercise weather presence/disable, direction, band masks, spread, brightness,
ray threshold/results and ray direction changes. Comparisons include all state
and observation bytes, the prefix Sun record, ray call count and arguments.
There are 218 Sun ray calls, 188 original AVX exponential calls and 343 supplied
CRT diagnostic callbacks; diagnostics/FP status are not numerical acceptance.
5,022 observations accept and 3,170 reject.

Replay inputs and answers are retained as bounded gzip files, 1,734,715 bytes
combined; their original bytes and hashes are retained in the report. Native
drivers consume the same bytes decompressed into owned temporary files. The
Node/Chromium replay reader can use gzip directly. No case was removed to fit
storage limits.

Still required for live equivalence: actual game weather/Sun state, correct
world rays and their completion order, candidate eligibility/order, and the
remaining observer/manager branches. The current live catalogue's 66 IR
definitions all use the ordinary IR configuration; that fact does not certify
their complete engagements or every difficulty preset's query path.
