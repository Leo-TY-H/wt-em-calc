# Countermeasures

Current authored signature loading and mixture classification are detailed in
[current-countermeasure-loading.md](current-countermeasure-loading.md). All 24
live-fleet CM options have original-loader packets; the C++ classification and
geometry-cache slices pass 621 and 2,048 comparisons respectively. Selected
loadout construction and actual dispenser consumption remain UNVERIFIED.

The signature continuation implements thermal-enabled SSE and AVX/FMA paths
with supplied native settings and curve rows. Original
power routine `0x146c6e9a0..0x146c6f866` has SHA-256
`2952ba227216de4df60693d120693102895f6f6b76a7fbb458dc170c8048231a`.
Reciprocal, logarithm and exponential tables are respectively at `0x146ca1650`
(257 doubles), `0x1476b8520` (257), and `0x146ca1e60` (64).
The current dispatch reads `0x147b672f8`. Zero selects the tested SSE path.
Both dispatch paths pass 1,536 combined reference cases. The missing-thermal notes
below still apply to the entry that receives no thermal state and to unsupported
power domains. See `thermal-validation.json` for complete-record comparisons.

`countermeasure_inventory.h` now ports counting at `0x14147cfb0..0x14147d319`
and mode assignment at `0x141c62180..0x141c621af`. All 8,192 reference cases pass
in native C++, Node and Chromium. Native class eligibility, damage predicate and
resolved projectile records are explicit inputs; integer division executes in
the original reference. This verifies counting, not ammunition consumption or
the release scheduler. See `inventory-validation.json`.

The producer of loaded flag `+0x1a` is now identified: `isBulletBelt` loads at
`0x1413f6fb0..fc4`, with a mount/config override at `0x14146497f..49bd`.
Flag `+0x1b` is set at `0x141464dca` from the owner's `flags94 & 0x18000`
predicate. Its semantic class name remains UNVERIFIED; the raw predicate is
retained. These are static producer findings, not a completed loadout loader.

`cm-catalogue.json.gz` contains authored CM mounts/options for every live
aircraft: 96 aircraft, 666 preset-relative mount entries, 13 distinct launcher
definitions and 24 embedded projectile variants, with no missing launcher
reference. Two launcher roots have `isBulletBelt=true`, eleven false; selected
overrides must still be applied natively. Global `additiveBulletMod` entries
identify chaff unlock options. The catalogue's `authored_common_bullets_sum`
is explicitly a data counter, not an effective in-game inventory. Native
selection/cartridge rules, emitter transforms, consumption/reload and possible
FM mass/inertia effects remain open. Fully upgraded means available upgrades;
it must not silently install every mutually exclusive preset together.

## Periodic program and trigger recovery

`countermeasure_program.h` ports the complete scheduler leaf
`0x140d70360..0x140d703ca` and trigger leaf `0x140d703d0..0x140d7042d`.
`program-validation.json` records 4,096 sequences of 64 updates: 262,144 ticks
and 49,708 trigger calls, with zero mismatches in native C++, Node and Chromium.
Every tick's timers, remaining count, return flag and trigger fields are retained.
Zero/equality/negative timers, overshooting durations and invalid mode codes are
included. This evidence does not certify the outer control update or dispenser.

The input program is `[release_period, series_period, series_count]`; state is
`[release_timer, series_timer, remaining]`. The player loader's
`countermeasuresPeriods`, `countermeasuresSeriesPeriods`, `countermeasuresSeries`
land at profile `+0x320`, `+0x328`, `+0x324` respectively. The current control
update at `0x140d6ed26..0x140d6ed87` copies those fields in that order, calls the
scheduler with its update duration and invokes the trigger only on true.

Order inside the leaf:

1. Subtract duration from release timer unconditionally. Remember whether the
   remaining count is positive. Subtract zero from series timer when positive,
   otherwise subtract duration.
2. Request one release exactly when the new release timer is <= 0 and the old
   remaining count is positive. Add one release period and decrement remaining.
3. If the series timer is strictly negative, replace remaining with configured
   series count, release timer with zero and series timer with configured series
   period. This reset does not recompute the request returned by step 2.

There is no catch-up loop. The toggle's admitted branch
`0x141601cc4..0x141601db4` starts at `[0, series_period, series_count]`; switching
off writes `[-1,-1,-1]`. This initialization is ported from static instructions;
its complete eligibility/UI callback path remains UNVERIFIED dynamically.

The trigger maps modes through `[1,1,0]` at `0x1472d73b8` and `[1,0,1]` at
`0x1472d73c4`, replacing bit 0 at FM `+0x4268/+0x426c` while preserving other
bits. It then sets byte `+0xa0e3` and ORs bit 0 at `+0x423c`. Mode >= 3 preserves
the channel bits but still sets those request flags. The downstream dispenser
must consume them; setting these bits is not equivalent to spawning a decoy.

Current GUI scripts name `ID_FLARES`, `ID_COUNTERMEASURES_FLARES`,
`ID_COUNTERMEASURES_CHAFF`, `ID_TOGGLE_PERIODIC_FLARES` and
`ID_TOGGLE_MLWS_FLARES_SLAVING`. Installed
`config/hotkeys/hotkey.base.keyboard.blk` has `ID_FLARES.keyboardKey=[56,18]`;
the keyboard mouse-aim base inherits that preset. Physical key-name decoding,
complete preset inheritance and per-user overrides remain open. No browser key
has been guessed or applied to the owned UI.

## Current implementation boundary

### Current chaff radius

`cloud_radius.h` ports `0x1414273b6..0x141427521` within
`0x1414251a0..0x1414276c3`. Inputs are the current projectile altitude at
`+0x248`, velocity `+0x260..268`, radius `+0x374`, loaded cloud flag at asset
`+0x5f4` and radius multiplier at asset `+0x5f8`. The caller's fourth argument
is preserved through XMM12 / stack `+0x70` into XMM10 before this slice; the
port takes that interval explicitly instead of inventing another clock.

The global keys load to `0x147b27868/6c/70/74`: respectively
`chaffDispersionFromSpeed`, `chaffDispersionFromAirViscosity`,
`chaffDispersionSpeedFromAirViscosity`, `chaffCloudMaxRadius`.
See `0x14387f158..0x14387f1ea` and `0x140e9ca7d..0x140e9cb05`.
The installed gameparams values are 0.05, 1.0, 0.02 and 80.0; PE initial values
for the last two are different and must not replace loaded settings.

Only cloud flag == 1 updates radius. Compute speed and the binary atmosphere
polynomial with loaded altitude cap/density scale. Compute the two exponential
gains, applying the native small-density mask. Current target order is
`((radius_multiplier * maximum_radius) * speed_gain) * density_gain`; take its
native MAXSS with old radius. When `density * speed_from_viscosity >= 1e-9`,
apply the exponential interpolation from old to target using the supplied
interval. Equality takes interpolation. Preserve the operation order: the
historical .75 source multiplies these terms in another association.

`cloud-validation.json` records 8,192 comparisons with zero mismatches in
native C++, Node and Chromium, including exact threshold neighbors and cloud
flag values 0/1/2. It executes 4,034 original AVX exponential calls. The 2,402
CRT diagnostic callbacks are supplied; their error-report side effects are not
numerical acceptance evidence. Movement, release, lifecycle, world admission
and removal remain separate gates.

Build 2.61.0.69, executable identity in ../README.md. Current static evidence:
`outputs/seeker-cm/static-audit.json` and `static/*.asm`. Numerical acceptance,
when present, is in `validation.json`, not implied by this specification.

| Mechanism | Current function/address | Keys or loaded fields |
| --- | --- | --- |
| Signature property loader | `0x14387f550..0x143881a92` | `visual`, `infraRed`, `radar`, `additionalBand`, `isCloud`, `cloudRadiusMult`; generic and numbered `multiplier`, `emission`, `addend`, `ownEmission`, `emissionProfile`, `profile`; `rocketEngineBand` |
| Cloud global settings loader | `0x14387efe0..0x14387f26d` | `chaffDispersionFromSpeed`, `chaffDispersionFromAirViscosity`, `chaffDispersionSpeedFromAirViscosity`, `chaffCloudMaxRadius`, `chaffCloudRcsMaxRadius`, `dopplerSpeedWidthMult` |
| Radar timed-band reduction | `0x143881b20..0x143881f6b` | 18 bands at property +`0x13c`, stride 28, each multiplier/emission/own/profile |
| Full common signature provider | `0x1438824a0..0x143882d69` | type 1 radar, 3 visual, 4 IR; query age/scale/direction; current geometry/velocity/radius; supplied globals |
| Aircraft counter counts (xref only) | `0x14288b4c0`, `0x1429875c0` | `flareCount`, `chaffCount`; roles and authoritative inventory update UNVERIFIED |

The current loaded property prefix is 840 bytes: visual band at 0, mask at
`0x1c`; ten IR bands at `0x20`, mask at `0x138`; eighteen radar bands at `0x13c`,
mask at `0x334`; cloud byte at `0x33c`; precomputed body RCS at `0x344`.
The loader's initialization, fallback blocks and cached body-RCS producer are
not ported. A caller must provide actual loaded properties, not reconstruct that
cache from a real-world area law. Only cloud byte **equal to one** enables the
cloud path; another nonzero byte does not.

## Exact provider order in the supported domain

This is a query-time provider, not a recovered 48 Hz world scheduler.

1. Initialize 60 bytes to zero, set output direction to negated incoming vector,
   and project geometry into three extents. Multiplications and additions keep
   native scalar order. No normalization or coordinate-frame conversion occurs.
2. For each selected band in increasing index order, evaluate its four-time
   envelope `[start,rise,fall,end]`. Negative age suppresses timed terms. Before
   start: zero. Before rise: `(age-start)/(rise-start)` only if absolute width
   exceeds float32 `4e-19` at `0x1472a9270`, otherwise zero. Past end: zero.
   Through fall: one. Thereafter: `1 + (fall-age)/(end-fall)` if width exceeds
   the same threshold, otherwise one. Do not reorder the subtraction, replace
   this with a generic interpolator, or sort malformed profile coordinates.
3. IR additive emission takes a maximum across ten selected emission bands.
   If `(property.additional | global.airframe_mask) & requested_mask` is nonzero,
   evaluate **maximum** timed multiplier over the union bits, compute the
   extra geometric term in native order, and **add** it to emission. Publish
   the union mask. With thermal enabled, the unresolved atmosphere/temperature
   calculation is required: return `thermal_dependency`, never use factor one.
   Factor one is valid only for the binary's thermal-disabled branch.
4. Visual uses only band zero: emission is clamped against zero in native MAXSS
   operand order. The admitted additional term similarly uses timed multiplier
   and adds to emission. Its mask is the full property/global union.
5. Radar reduces 18 bands to **three independent maxima**, initialized to zero:
   multiplier, emission and own emission. It initially publishes requested mask
   AND `0x3ffff`. Multiply emission by source scale. If additional/global union
   intersects the request, evaluate positive/side/negative aspect from incoming
   local X, then multiply by the loaded body RCS cache.
6. In that admitted radar path, if cloud byte equals one, cap supplied radius by
   loaded `chaffCloudRcsMaxRadius`, square, and MAXSS against geometric RCS. Write
   the supplied radius into all three extents. Width is float32 square root of
   `vz*vz + (vy*vy + vx*vx)` times loaded `dopplerSpeedWidthMult`.
7. Multiply reflected term by source scale, then by timed multiplier, and **add**
   it to emission. OR the full union mask. Finally add own emission only when the
   provider's explicit include-own flag is set. Preserve every output byte,
   including mask at +52 and metadata at +56.

All comparisons, signed-zero ties and float32 rounding must match original code.
The wrapper returns an error for nonfinite input rather than claiming NaN payload
or exception equivalence. Test fixtures exercise finite malformed profiles.

## Differences from historical research

The .75/.80 ten-band radar representation is incompatible with this build's
18-band representation. Historical reflected/emitted selection and products of
band multipliers cannot replace the current sums and independent maxima. The
falling profile expression must also retain the current instruction order.
These are binary findings, not fitted corrections. Historical tests remain
valid only for their original executable and domain.

## Open mechanisms

- **C1:** fully upgraded aircraft dispensers, preset choice, mixed flare/chaff
  counts, release programs, key bindings and reload state. Need matching-build
  vehicle/preset assets, loader links and input-to-release call chain.
- **C2:** native ejection, inherited velocity, drag, cloud growth, burn, expiry
  and committed world removal. Historical `.80` release `0x1414302d0`, signature
  virtual `0x14142fba0` and frame research are leads only; their current addresses
  and equivalence are UNVERIFIED. No ballistic approximation is introduced.
- **C3:** random generator, seed ownership, draw distribution, order/count of
  draws across releases and seekers, and native scene scheduling. Need the current
  callers, not a guessed seedable PRNG. C++ provider itself has no RNG.
- **C4:** current property-loader port, cached body-RCS producer, thermal mode and
  live initialized global values. Numerical provider fixtures supply these values
  explicitly and do not prove asset-loading equivalence.
- Decoy selection belongs to the seeker/scene update, not this emission provider.
  Exact aircraft-versus-decoy competition remains **S1/S2** in seekers.md.
