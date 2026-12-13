# Current optical mode transitions

Authority: aces.exe 2.61.0.69, exact executable hash in `tools/common.py`.
`optical_modes.h` implements `0x144151df0..0x144153f02` for ordinary modes,
with an explicit observation service. It excludes `surfaceAsTarget == 1` in
the observation modes and mode-7 wide scanning. Those return dependency status
2 without changing state/output. This is not the missile launch/lock manager.

## Functions and keys

| Function | Address | Inputs |
| --- | --- | --- |
| Optical loader | `0x14414ac50..0x14414b784` | Loaded fields in `current-optical-mechanics.md` and retained assembly |
| Shared property loader | `0x1434f0520..0x1434f0668` | `lockAngleMax`, `arretAngles`, `angleMax`, `rateMax`, `filterAlpha`, `filterBetta`, `angleGateRate` |
| Designation | `0x1434f14b0..0x1434f1761` | Requested direction/rate, current angles, `lockAngleMax`, prior-angle admission flag |
| Reseed | `0x1434f1770..0x1434f1add` | Requested direction/rate and `lockAngleMax` |
| Slew | `0x1434f1ae0..0x1434f1c58` | Desired body direction, duration, authored-rate flag, selected lock/gimbal limit |
| Measurement/coast | `0x1434f1c60..0x1434f2204`, `0x1434f2210..0x1434f2574` | Shared state/filter properties |
| Filter dispatcher | `0x144151870..0x14415195b` | Observation availability, angular sizes, lock-limit flag; updates widths and publishes angles/rate |
| Parent modes | `0x144151df0..0x144153f02` | Mode, designation, old/new body records, suppression/query flags, additional source mask |

Related loaded fields: sine half-FOV `+0x34`, half-FOV `+0x38`, minimum gate
sine `+0x5c`, ordinary/constant designation masks `+0x7e/+0x80`, shared
properties `+0x84`, `prolongationTimeMax +0xa8`, `trackResetTimeMax +0xac`,
`surfaceAsTarget +0x54`, `scanHalfSector +0x74` and `scanPeriod +0x78`.
The native authored-rate switch is global `0x147b2466d`; prediction-before-
observation is `0x147b24694`; cache timeout is `0x147b24680`. They are supplied
settings, not inferred from real-world missile types.

## Per-update order

1. Compute float32 duration as new body time minus old body time. Set part hint
   to low byte of state `+0x64` in mode 7, otherwise 255. Initialize published
   tracking/rate/strength/directional/count/auxiliary outputs; leave published
   angles and unused report slots unchanged.
2. Mode 0 or duration below float32 `1e-5` resets gap, head to parked angles,
   world boresight, rate, widths, range, cached-surface flag and target identity.
   Other state bytes remain as native leaves them.
3. Modes 1/2 use designation when the source bit is allowed, otherwise park.
   Designation admission tests the previous angles against strict lock limits;
   the new head angles are then clamped. The returned acceptance is not itself
   published as tracking in these modes.
4. Mode 3 invalidates the visibility cache, observes if not suppressed, then
   restores the 80-byte state span beginning at `+0x0c`. Later cache bytes and
   observation outputs survive this restoration.
5. Mode 6 designates or performs pre-slew plus coast; no observation is taken.
6. Modes 4/7 invalidate the cache. They designate when allowed; mode 4 otherwise
   parks, mode 7 otherwise pre-slews and coasts. An available observation reseeds
   and filters, sets widths and resets gap. Failure increments gap without
   declaring tracking. Mode 4 uses `.5/range` for width multiplication; mode 7
   uses the dispatcher order `(extent * (1/range)) * .5`.
7. Modes 5/8 expire the visibility cache and pre-slew. Allowed constant
   designation in mode 5 is a separate branch: it observes but does not run
   the regular filter dispatcher. Without that branch, optional prediction is
   temporary: restore the shared state after observation, preserving the
   observer's other state writes. An available observation reseeds only if old
   gap is strictly greater than reset time. Dispatch measurement or coast,
   update gap and retain tracking on failure only while gap is strictly below
   prolongation time, or when suppression requests it. The observation report
   collection flag differs between these branches and is preserved.
8. If tracking is false, set the selected part byte to -1. Unknown modes retain
   the entry initialization and this final behavior.

Designation/reseed are not interchangeable. Designation builds world direction
from the clamped boresight. Reseed rotates the supplied direction, even when its
head angles are clamped; it does not normalize or substitute the boresight.
Both rotate and clamp rates to native `[-10,10]`. Quaternion arithmetic retains
the current function's operation association.

## Evidence and limits

`designation-validation.json`: 8,192 fixtures; zero mismatches in native C++,
Node and Chromium; includes both admission options and reseed.
`modes-validation.json`: 8,192 fixtures; 1,033 observer calls and 1,034 tracking
outputs; zero mismatches in the same targets. Every comparison includes all
104 state bytes, published outputs and reports, selected part, callback count,
and the complete state/duration/flags at observer entry. The original parent
executes actual designation, reseed, boresight, slew and filtering instructions.
The observation service is supplied, not claimed recovered by this parent test.

The installed 169 optical definitions include 167 with no positive scan sector
and two with scan sector 30 degrees / half-FOV 7.5 degrees. Surface/environment/
grouping and the two wide-scan definitions retain separate open gates. Counted
definitions include aliases and non-air-to-air weapons.

## Loaded property packets

`tools/optical_profiles.py` executes the original numeric loader and its
designation enum/mask functions over the installed decoded configurations.
`optical-properties.bin` has 169 rows of 368 bytes: 184-byte SSE output followed
by 184-byte AVX/FMA output. All rows are identical across these two dispatches.
The index records exact asset/config hashes, JSON paths, byte offsets, math/code
hashes and every lookup key. Raw BLK parsing, wrong-type conversion and actual
global initialization order remain distinct from this decoded-service boundary.

Current supplied globals trace to gameplay keys and current stores:
`sunInfraRedBrightnessSourcesMask` -> `0x140e982d7` -> `0x14805f0e4` (optional
`targetSignature/Optic/InfraRed/sunEmissionSourcesMask` override at `0x143654ad8`);
sun brightness -> `0x140e98229` -> `0x14805f0c8` (optional `sunEmissionMult`
override at `0x1436549d4`); `seeker/trackResetTimeMax` -> `0x1434eea29` ->
`0x147b24698`. The installed values used are mask 4, brightness 0.0001 and reset
time 1.0. Every numerical sine/cosine/log evaluation executes the game code in
an isolated private test process, never host library approximations.
