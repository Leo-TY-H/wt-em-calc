# Current countermeasure signature loading and classification

Authority: installed EXE 2.61.0.69, hash in `tools/common.py`, and installed
resources 2.61.0.71. Addresses below belong only to that executable. Recovery
uses PE instructions and Capstone; no Ghidra review is claimed.

## Sources and boundaries

`cm-catalogue.json.gz` retains the exact slot/preset-relative mount entries for
96 aircraft and the 24 embedded projectile options in 13 launcher definitions.
`cm-properties.json/.bin` retain every signature configuration, source hash and
844-byte original constructor/loader output. The published numerical provider
consumes the first 840 bytes. The final four bytes include a constructor flag
and untouched padding; they are not extra radar bands.

| Mechanism | Current binary | Input keys or state |
| --- | --- | --- |
| Signature constructor | `14387f270..14387f543` | No BLK inputs; finite profile sentinel `0x4efffeab` |
| Signature loader | `14387f550..143881a92` | `signature.isCloud`, `cloudRadiusMult`; `visual`, `infraRed`, `radar` children |
| Each band's values | Same loader | `additionalBand`, `multiplier`, `emission`, `addend`, `ownEmission`, `emissionProfile`, `profile`, and numbered forms |
| Mixture classification | `1414665c4..1414667df` inside `14145ed70` | Ten loaded IR emissions, eighteen radar multipliers, cloud byte, current group weights |
| Geometry loader | `1437dbb90..1437dc0e6` | `caliber` to `+0`, `length` to `+0x30`; explicit length overrides default |
| Projectile body RCS cache | `14141c406..14141c42c` | Resolved geometry, globals `14805f148` and `14805f14c`; result to asset `+0x5fc` / signature `+0x344` |
| RCS global defaults/keys | `140e98740..140e98790` and optional target-signature overrides in `143653d70` | `sensorsConstants.weaponCrossSectionParams0/1`; default bits `0x3bb86968`, `0x3ff33333` |

Decoded DataBlock getters, name lookup, formatting and allocation are supplied
services. The original loader walks the nested dynamic block layout itself.
This establishes numeric loader outputs for the retained correctly typed data;
raw BLK parsing, malformed-type conversions and runtime initialization order
remain **UNVERIFIED**. Code hashes and queried keys are in `cm-properties.json`.

## Loading order

1. Construct one visual, ten IR and eighteen radar band records. Each record is
   seven floats: multiplier, emission, own emission, four profile coordinates.
   Defaults are `[1,0,0,0,0,sentinel,sentinel]`; `sentinel` is the finite float
   with bits `0x4efffeab`. Clear additional-band masks and the body RCS cache;
   set cloud radius multiplier to one and cloud flag to zero.
2. Load the root cloud flag and radius multiplier, then visit visual, IR and
   radar children in that order. Missing children receive native defaults.
3. Build each additional-band mask by walking repeated parameters. The original
   integer conversion and x86 shift instructions execute in the oracle; no
   portable-language shift semantics are substituted.
4. Read generic multiplier, emission, then addend with emission as its default;
   read own emission. Read the three-coordinate emission profile and use it as
   the last three coordinates of a zero-start four-coordinate profile. Read
   `profile` over that default.
5. For each band, resolve numbered overrides in the same order. `addendN`
   overrides `emissionN`; it is not an extra term added to it. IR's resulting
   emission is multiplied by float `24034.501953125` from `1472e6730` at
   `1438806b2`. `ownEmissionN` is stored directly at `1438807b9`. Resolve
   numbered three/four-coordinate profile overrides and store the record.
6. The later parent resource-resolution branch may compute the body RCS cache:
   float32 sum `length + caliber`, original scalar power with the loaded
   exponent, then float32 multiplication by the loaded coefficient. The cache
   port takes both globals explicitly and rejects unsupported power domains.

The retained loader packets stop before step 6. Their constructor-zero cache
must not be advertised as a complete radar-ready projectile signature. The
numeric cache producer is separately compared, but parent resource identity,
load ordering and actual globals must still be bound before using it live.

## Mixture-weight order

The weapon loader calls the constructor and signature loader at `1414665b4`
and `1414665bf`. Its zero comparison register is established at `141464e57`.
For finite loaded values:

1. OR together strict-positive tests of the ten IR emission fields.
2. Only when cloud byte equals exactly one, OR strict-positive tests of the
   eighteen radar multiplier fields.
3. Increment group `+0x8c` once if the IR predicate passed. Increment group
   `+0x90` once if the cloud/radar predicate passed. Multiple active bands do
   not multiply the increment. Both predicates may pass on a synthetic input.

`countermeasure_classification.h` implements that slice. All 621 cases match
the original instructions in native C++, Node and Chromium, including every
individual band, cloud flags 0/1/2, strict-zero boundaries, subnormals, multiple
active bands and wrapping integer increments. All 24 authored current options
produce either weights `(1,0)` or `(0,1)`. This is a loaded-entry classification,
not proof of a selected cartridge mix or remaining count.

`projectile_rcs.h` passes 2,048 cases on the same targets, with original SSE and
AVX/FMA power dispatch. Two geometry pairs come directly from all current CM
options: `.026/.08` and `.05/.2`. Other fixtures explore the numeric boundary;
they are not authored projectiles or engagement observations.

## Open integration gates

- **UNVERIFIED:** native preset/modification selection, `additiveBulletMod`
  application, per-group ordering and effective fully-upgraded inventory.
- **UNVERIFIED:** connection from a selected cartridge to the resolved geometry
  resource and the cache/global initialization order.
- **UNVERIFIED:** dispenser eligibility, consumption/reload, emitter bone/pose,
  ejection velocity, random seed owner/draw order, movement and expiration.
- **UNVERIFIED:** whether/how consumption updates FM mass or inertia.
- **UNVERIFIED:** complete seeker competition against those live decoys.

The loader harness initially failed before output at allocator read `143880507`:
mapping native BSS overwrote the supplied allocator pointer. Installing that
pointer after data mapping resolved all 24 failures. This changed only the test
service setup; no game instruction, authored number or tolerance changed.
