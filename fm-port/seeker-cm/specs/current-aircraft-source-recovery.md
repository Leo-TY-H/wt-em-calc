# Aircraft signature recovery: loaded inputs and composition

Authority is the current 2.61.0.69 executable and installed 2.61.0.71 resources.
This supplements `current-aircraft-signatures.md`; it closes the older document's
loader questions, without extending its historical numerical acceptance.

## Original loader output

`aircraft-properties.bin` and `aircraft-properties.json` retain the original
startup slices and all 96 aircraft coefficient packets. The packet is 4,824
bytes. The report records source, executable, input and instruction hashes.
Both scalar/power dispatch configurations execute the global loader. The unit
loader is `140dad74b..140dad8c8` within `140daafc0`, with its real source block
in R14 and destination property object in R12. It writes eleven floats from
property `+550` through `+578`. No simulated seeker output was used to obtain
these settings.

The eleven values for every current aircraft are, in stored order:
`200, 1, .06, .0006, 1, .12, .05, 1, 1.2, 1, 1`. These decimal labels denote
the exact float32 values in the packet. They are airframe IR, engine IR
rear/side/front, afterburner IR rear/side/front, radar front/side/rear, and
propeller scale. Unit afterburner coefficients copy the global triplet; they
are not separately invented aircraft overrides. The native sonar coefficient
at `+57c` is outside the supported seeker families.

The startup RCS pair is initialized at `140e983de/3e8` and read using
`aircraftRadarCrossSectionParams0/1` at `140e9847a/140e98529`. Destinations
`14805f128/12c` contain float bits `3c668499/3ff33333`. Global aircraft aspect
front/side/rear keys are loaded at `140e9855e/582/5a6` into
`14805f130/134/138`; the unit loader's stored order is front/side/rear.
The body consumer's interpolation selects by the incoming local X component,
so label ordering must not be inferred from an external coordinate convention.

FM brightness keys and original stores are:

| `fmConstants` key | Store | Current float32 value |
| --- | --- | --- |
| `horsePowersToInfraRedBrightness` | `140e9ca1d` to `147b29640` | .42 |
| `thrustKgsToInfraRedBrightness` | `140e9ca49` to `147b29644` | 1 |
| `afterburnerThrustKgsToInfraRedBrightness` | `140e9ca6d` to `147b29648` | 4.5 |

The last key is resolved at `140e9ca59`, getter `140e9ca68`; its native fallback
is 1, while the installed datamine supplies 4.5.

## Thermal curve and atmosphere boundary

`airframeInfraRedTemperatureMachBase` is fetched at `140e97e08`; the loader
squares it, multiplies by the original .17 constant, adds float 1, multiplies
by reference sea temperature `147b23ce8`, and divides 1 by the result. It stores
the reciprocal at `14805f0a8`. The current bits are `3b4d1ce7`.
`airframeInfraRedTemperatureRatioToBrightnessPwr` is fetched at `140e97e4d`
and stored at `14805f0ac` (current 10).

The indexed `airframeInfraRedTemperatureRatioToBrightnessMultN` reader is
`140e97e7e..140e9820d`, including the allocation tails
`140eafac3..140eafb26`. It searches N equal to the current accepted row count,
requires a Point2 parameter (type 4), stops at a missing index, and uses zero
for an invalid parameter type. Each accepted row stores height, reciprocal
spacing to the next row, and multiplier. A new height must exceed the previous
height by the comparison threshold at `1472a9270` (float32 4e-19); otherwise the row is not
appended. The loader does not sort the supplied rows. If no row is accepted,
the native fallback inserts `(0,1)` and `(5000,2.4)`, calculating the first
reciprocal spacing. The retained original result is:

| Height | Reciprocal next spacing | Multiplier |
| --- | --- | --- |
| 0 | float32 .0002 | 1 |
| 5000 | 0 | float32 2.4 |

`14411d044..14411d640` clamps altitude only for its atmosphere polynomial,
uses the original altitude for curve interpolation, and applies the native
power routine. Actual sea temperature, Mach and altitude are current simulation
inputs, distinct from the loader's reference temperature. The source adapter
must read their native FM/environment producers at the signature request phase;
sea-level *ground* does not set the aircraft's altitude or atmospheric state.

`targetSignature/Optic/InfraRed/emissionAimSourcesMask` is separately loaded
by `143654aa0` into `14805f0e0`; current datamine value is 1024. The retained
startup slice deliberately does not claim unwritten global bytes are live zero
defaults. The other current targetSignature entries are the IR and radar
countermeasure masks, documented in the seeker specifications.

## Unit composition in native order

The aircraft interface at unit `+1660`, table `146d974a8`, forwards through
`140fce050` to virtual `+1c0 = 140e5ce70`. This parent:

1. Copies loaded coefficients; multiplies all six engine/afterburner aspect
   coefficients by unit `+5b38`. The latter is the effective configuration's
   `enginesInfraRedBrightnessMult`: `140dc6318..140dc6413` multiplies repeated
   positive float values in source order, starting at 1, and stores at
   `140dc3a19`; absence stores 1 at `140dc3c93`.
2. Calls `140e5c900` for the observer-dependent engine state, obtains native
   bounds through the source interface, then calls `14411c5e0`. Writes the
   unit's opaque signature metadata `+1690` into record `+38`.
3. For body-radar queries, visits weapons in controller order. External weapons
   have weight 1. Internal weapons use the quantized bay fraction only when
   the native bay flag is set: truncate fraction times 255, clamp to [0,255],
   then multiply by float32 `1/255`. Weapon virtual `+258` supplies its RCS;
   dropped weapons return zero. The virtual methods are `1413ef8f0`
   (external property +4c8) and `1413ef930` (dropped flag +2c2 and RCS +4bc).
   Loader `1413f6d40` resolves key `rcs` at `1413f73c7`, default zero at
   `1413f73bf`, getter `1413f73d6`, store `1413f73db` to +4bc. Sum before
   adding to the aircraft result. The selected inventory is the loadout
   mechanism's output; no inventory is synthesized by this signature wrapper.
4. If the native fire flag `+1be8` is nonzero, sums the native stride-3 amounts
   and stride-7 capacities from the FM's +53e4/+5148 arrays with count +4fa0,
   retaining the two SIMD accumulators and scalar tail.
   Raise `min(amount, burningCapacityPercent*capacity)` to float32 .67 using
   the original power routine; apply the requested engine/body fire multipliers.
5. Divide the resulting body signal by the fourth power of unit `+1be0`.
   This field initializes to 1 at `140fd212c`; `140fe4a90` updates it from
   weighted damage-part state, with exact u16 normalization `1472ba154` and
   the event at `140fe4c20` before store `140fe4c2b`. It is a state input,
   not an adjustable signature fit.
6. Under the status/entity/flag gates, query sensor auxiliaries `1430fd120`,
   mounted countermeasure auxiliaries `1430f8260`, then special emission
   `140e5dd60`, in that order. The first two return already weighted vector
   fields; do not weight them again. Metadata replacement compares each new
   signal to the running sum, and the final normalization follows native order.

`140e5dd60` is the fuel-dumping signature path, not a generic guessed fire
source. `fuelDumpingSettings` is resolved at `140ddb4cd`; `maxEmission`,
`signal`, `offset`, and `losWidthIncrease` populate unit `+2460`, `+2464`,
`+2468`, and `+2474` at `140ddb819/83e/88a/8d4`. Emitters are resolved from
the `emitters` block at `140ddb9ad`. The consumer uses FM `+5360`, optional
active-part masks and native bone transforms. The current aircraft frame copies
unit `+43a8` to that FM flag at `140dfb8d9..8f9`. Signature sampling consumes
that state; it must not enable fuel dumping merely because a resource exists.

The maximum query is `140e5bf80` with child `14411c0a0` and auxiliary parent
`140fe1c10`. Its fire gate is equality to 1, it includes the special maximum,
and it does **not** divide by unit `+1be0`. It is not a substitute for the
query-dependent signature. Sensor and mounted-countermeasure applicability is
documented separately in `current-radar-connected.md`.

## Geometry and identity

The current installed collision resources, not visual meshes, supply cached
root bounds. `144ca5100` copies stream header bytes 0..11 to resource `+30/38`,
32..55 to `+50/60`, and 56..59 to `+68`. Aircraft initialization
`140dc7cf1..140dc7d56` copies these to unit center `+20c`, bounds `+228`, and
radius `+218`; `140dc7d1f/23` squares the radius into `+21c`.
`ir-world-aircraft-inputs.json.gz` covers all 96 aircraft, 80 models, 141 aim
entries and 221 retained nodes. Native part/pose queries and resource hashes
are documented in `current-ir-aircraft-sources.md` and `current-ir-world.md`.

Source identity is the leaf `140fce0f0..140fce103`:
`0xffff0000 | (unit.word8 & 0x7ff)`. This registry identity differs from record
`+38` metadata. The source surface-height getter `140fce420` uses physics
`+6afc` only when `(unit.flags94 & 0x8001) == 0x8001`; otherwise it returns
`(bounds.minY-bounds.maxY)*.5 + unit.positionY`, preserving the signed extent.

Recovery does not certify the new wrapper/adapter drafts or their state binding.
Their implementation, numerical tests and live integration remain separate.
