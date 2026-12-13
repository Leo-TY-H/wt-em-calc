# Current missile smoke and seeker visibility — RECOVERED

Authority is executable2.61.0.69 SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`
and installed2.61.0.71 resources. This proof covers the current96 aircraft,
123 live missiles and24 countermeasure projectile options. It does not assume
that the world resets between missiles.

## Actual authored impact smoke

The complete123 live missile documents are retained and hashed in repository
`outputs/seeker-cm/installed-assets.json`; IDs are in
`outputs/seeker-cm/live-missile-catalogue.json`. All123 omit `smokeShell`, whose
native default isfalse. However110 author a `rocket/explosionSmoke` child:
54 optical-family missiles and56 radar-family missiles.

| Exact authored block | Count |
| --- | --- |
|radius5, activateTime0, time3, blocksThermalfalse|49|
|radius6, activateTime0, time3, blocksThermalfalse|55|
|radius11, activateTime0, time3, blocksThermalfalse|6|

The remaining13 have no explosionSmoke child. The current24 CM projectiles
have no reached explosionSmoke/smokeShell creation path, as documented by the
CM workstream. Missile impact smoke therefore makes an **empty smoke grid**
an invalid general claim; the correct exclusion is the native family mask.

## Native mask production

The auxiliary resource loader140bae480 marks the explosionSmoke child present
at140baec06 and loads radius, activateTime and time at140baec25/4a/6f.
Its Boolean block selectors are:

| Key | Native default | Getter call | Mask contribution |
| --- | --- | --- | --- |
|blocksVisual (1477eae28)|true|140baec91|bit0|
|blocksOptic (1478b8c8e)|true|140baecad|bit3|
|blocksThermal (1477ec805)|true|140baeccc|bit4|

Instruction140baecb5 computes `visual + 8*optic`;140baecd4 shifts thermal
left4, and140baecd7/d9 OR and store the mask at auxiliary+bc. The110 authored
blocks consequently load mask9, regardless of radius or activation time.

The actual explosion paths140beb830 load auxiliary+bc at140bebd47 and
140beda51 and pass it on the stack at140bebd87/140beda91 to1405f34a0
(calls140bebda7/140bedaae). This is its sixth argument.

Producer1405f34a0 builds an ECS component with name hash0077d8cd
(1405f4061), integer type e9b20787, and copies that sixth argument into its
value at1405f41da/e1. No name guess is required for this identity mapping:
the same component hash/type occurs at query descriptor1472bf4f4.
Insertion1405f5c30 reads that query column and writes it to the timed-grid
record+3c at1405f5e20. The record also carries position, radius squared,
activation and expiry times and two further flags.

## Native consumer and scope conclusion

Timed sphere veto1405f4770 requires `(record.mask3c & query_mask) != 0` on
every successful hit arm. Direct tests occur at1405f4af2,1405f4b97,
1405f4e12 and1405f4fe8. Position/time/flag conditions do not bypass this mask
condition.

The current ordinary optical candidate uses `1 << signature_type` at
144150e80's visibility branch; every live optical missile has type4, giving
mask16. The current57 radar missiles have family1, giving mask2 in
14413de20's visibility consumer. RWR radio intercept family2 gives mask4.
Each is disjoint from9. Therefore these authored missile explosions cannot
veto the relevant seeker/warning family through1405f4770, even while other
seekers remain active and even with multiple retained smoke entities.

This is **NOT APPLICABLE** for the current timed-smoke veto contribution,
supported by recovered data and native mask operations. It is not a license
to ignore visual smoke, its ECS entities, or effect callbacks that consume
shared RNG/IDs. Those effects belong to the separate lifecycle/replay audit.
Any future missile resource with blocksThermaltrue, or a supported seeker of
family0/3, invalidates this exclusion and requires the full timed-sphere query.

Evidence exports: `outputs/seeker-cm/decompile/1405f34a0.c.gz`,
`1405f5c30.c.gz`, `1405f4770.c.gz`; current auxiliary-loader and caller
instructions at the addresses above. No new implementation or numerical
validation was performed for this recovery proof.
