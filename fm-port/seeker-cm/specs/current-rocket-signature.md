# Current countermeasure Rocket signature chain

Authority is current EXE 2.61.0.69. The Rocket builder routes to the Rocket
class, vtable `146d9b1c0`, signature method `1414158e0`, property getter
`1414158d0` (`object+750`). The larger separate constructor is Bomb, as its
literal confirms. Rocket can contain optional guidance at `+6b8`. See the
explicit correction in `current-countermeasure-release.md`.

## Native order and interfaces

`rocket_signature.h` implements the outer source wrapper
`1414158e0..141415e47` and the motor wrapper `143883000..143883279`, using the
existing `signature.cpp` common provider `1438824a0`. It preserves this order:

1. Resolve age as query time minus `object+384`, cloud radius from `+374`, and
   own-emission inclusion as `(object[14b] & properties[8e]) xor 1`.
2. For native family bits in `0x1a`, call the motor wrapper. Other families
   initialize an empty record with negated incoming direction.
3. The motor wrapper first calls the common provider. For IR it selects the
   nonzero loaded signature `+338` mask or global `14805f0dc`, then unions
   loaded `+138`. If that union intersects the requested mask, call
   `143c3fe00` using current body altitude/speed, four clocks at `object+284`
   and motor limits at `object+3c4`. Multiply its force by `147b27880`, then
   by the maximum of the selected ten bands' native age envelope times their
   multiplier. Add to signal and union the full admitted mask.
4. The outer IR wrapper conditionally adds `147b2984c * 24034.501953125`.
   The global is now traced to `saclosMissileBeaconInfraRedBrightnessMult`;
   it is a beacon contribution, not a guessed extra flare burn term.
   Its gate is property byte `bc + 2*(world[35] xor 1) == 1`, property `11c`
   zero, incoming X negative, and requested bit `1 << property[c8]`. The
   meanings/producers of these raw fields remain explicit until traced; they
   are not labelled as guessed engine, smoke or background flags.
5. IR and the other native family bits in `0x94` query optional source
   `object+6b8`, virtual `+40`. A positive attached signal merges all twelve
   vector/extent fields by native signal weighting, unions masks, and uses the
   attached metadata only when it is stronger. Reciprocal normalization uses
   the native `4e-19` threshold. No strongest-source shortcut replaces this.

Failure of an explicit dependency leaves the published output unchanged.
The interface provides the common/thermal query and attached source through
typed services. The comparison driver connects the actual C++ common provider
and ordinary motor implementation; it does not supply their numerical answers.

## Ordinary motor evaluation

`projectile_motor.h` implements `143c3fe00..143c4037c` for up to four native
`0x68` motor slots and up to four ordinary stages in each. It rejects jet-table
stages instead of inventing their environment-dependent output. The stage
fields are duration, force, mass contribution, thrust-vectoring angle, and
`factorIndex`; those last names are now confirmed in the current loader.

Subtract start time from each motor clock. Find the first stage whose running
end time is strictly greater than the elapsed time. Sum completed stage masses
in native order. A selected stage contributes only when its local elapsed time
is strictly positive; apply native duration division guard, accumulate its
fractional mass, and return its force and vectoring angle. At/after the final stage,
force and vectoring angle are zero while completed mass remains. Sum each motor's three outputs
with the new contribution as the first operand, preserving signed-zero order.

The original current loader `143c3dac0..143c3e678` and slot loader
`143c3e680..143c3f7e4` now produce all 24 CM motor packets. Native parent selection
checks `propulsionFactor%d` and `propulsion%d`; a missing first propulsion block
loads one slot from the root. Each slot checks `impulse%d`, otherwise the
`timeFire`/`force`/`massEnd` legacy path and optional second stage. The stage
loader has an explicit four-stage limit; the parent limits motors to four.
`fireDelay`, `massLost`, `timeEnd`/`time`, `thrustVectoringAngle`, `factorIndex`,
`massFlow`, `isp`, and suffixed second-stage keys retain native precedence.
No independent fitted burn profile is created.

`cm-motors.json/.bin` retain 24 original-loader 496-byte packets (11,904 bytes).
They have one ordinary stage each and no propulsion factor tables. All packets
are identical across supplied raw world flag values 0, 4, 8 and 12. The original
loader's `arcadeProp` handling executes; labels for these world flags are not
inferred. Decoded key/name, formatting, allocation and TLS are supplied services.
The harness initially lacked repeated vector parameters and the two native
formatted propulsion keys; their failed option counts and fixes are retained.

The motor emission settings also have current key-to-store traces:
`config/gameplay.blk/sensorsConstants/rocketEngineInfraRedBrightnessSourcesMask`
loads at `140e982b0`, stores at `140e982b5` to `14805f0dc` (current value 4);
`fmConstants/thrustKgsToInfraRedBrightness` loads at `14387f255`, stores at
`14387f25a` to `147b27880` (current value 1); and
`sensorsConstants/saclosMissileBeaconInfraRedBrightnessMult` loads at
`140e9a283`, stores at `140e9a288` to `147b2984c` (current float32 0.1).
`cm-motors.json` retains the source hash, exact float/integer bits and paths.

Other global/flag producers, thermal-enabled source composition,
optional attached-source construction and world-query scheduling remain open.
The full jet-table branch and its interpolation service are outside this
ordinary motor implementation.

## Evidence

`rocket-signature-validation.json` records the current connected comparison
result and hashes. Its fixtures include all 24 actual signature-loader packets,
motor stage boundaries and synthetic family/mask/attachment branches. The
attached record is supplied; the original outer wrapper, motor wrapper, common
provider and ordinary motor execute their actual instructions. Numerical
fixture counts are not engagement counts or proof of a complete live source.
