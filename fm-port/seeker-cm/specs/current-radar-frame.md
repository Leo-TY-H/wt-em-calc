# Current radar return-frame calculation

`radar_frame.h` implements `0x14413b820..0x14413cd6c` from aces.exe 2.61.0.69.
It accepts a 336-byte loaded mode-property record, 216-byte query record and
96-byte initial/output record. The query's native pointer slot `+0x80` is the
separate property argument. The calculation calls the already compared current
finite sensor response at `0x1434eea60..0x1434ef7e6`.

The mode-property and seeker loaders are respectively `0x14413ac20` and
`0x144154510..0x144154f3f`; the latter also calls `0x14413d250` for another mode
property block. Those loaders and their dependent configuration producers remain
open. Current disassembly is retained, not promoted to a complete loader port.

## Loaded fields and inputs

| Record | Fields |
| --- | --- |
| Mode properties | Transmitter response coefficients `+0x00..0x30`, transmitted strength/scale `+0x34/+0x38`, active byte `+0x3c`, receiver response coefficients `+0x50..0x80`, receiver gain `+0x84` |
| Mode properties | Range-scaling byte `+0x110`, four range parameters `+0x114..0x120`, signature family `+0x124`, forced separate-leg byte `+0x130`, multipath curve `[height0,value0,height1,value1] +0x13c..0x148` |
| Query | Transmitter frame `+0`, velocity `+0x30`; receiver frame `+0x40`, velocity `+0x70`; target position `+0x88`, quaternion `+0x94`, centroid offset `+0xa4`, extent `+0xb0`, velocity `+0xbc` |
| Query | Surface height `+0xc8`, side-lobes/multipath bytes `+0xcc/+0xcd`, availability scale `+0xd0`, minimum signal `+0xd4` |

Global `0x14808da4c` selects size-dependent Doppler width only when equal to 1.
The loader at `0x14413988a..0x14413989e` reads the key
`sizeDependentDopplerSpeedWidth`. The numeric port requires that switch as an
input. It does not infer it from missile name, seeker generation or difficulty.

The generic property's `active` branch must not be equated with the complete
ARH/SARH manager state. The manager selects and supplies transmitter/receiver
frames and illumination. Those lifecycle decisions are outside this function.

## Native order

1. If the query requests multipath and signature family is 1 or 2, compute
   height above the supplied surface, apply the loaded bounded linear curve
   in native comparison/order, and alter the apparent target height. Keep the
   original target height for the finite-response horizon input and the true
   target centroid for its published result.
2. Form the transmitter-to-receiver baseline. Active properties use separate
   legs when squared baseline exceeds 1 or the force flag equals 1. Otherwise
   use the co-located path. Passive properties use the receiver path.
3. Construct the exact finite-response packets. The native packet constant
   `0x3faa9fbe` is loaded at `0x14413ba67` and equivalent branches. No external
   propagation model is substituted. Rejection preserves prior output except
   that the separate-leg branch publishes centroid before testing its receiver
   response; that partial write is preserved.
4. Publish transmit/receive strengths, lobe response, directions, ranges,
   inverse range, local direction and extents in the exact branch-specific
   multiplication/addition order. The separate-leg path includes the baseline
   corrections and averages that the binary computes.
5. Subtract target velocity from the supplied transmitter/receiver velocities.
   With size-dependent width, evaluate the two extent-offset directions and
   their native normalized dot products. Preserve the co-located branch's
   negative reciprocal and stores exactly; do not replace them with an inferred
   physical width formula. Without that option, preserve the native dot-product
   association and zero width store.

## Validation and open mechanisms

`radar-frame-validation.json`: 8,192 fixtures, 2,433 accepted and 5,759 rejected;
zero mismatches in native C++, Node WASM and Chromium WASM. It executes the
original full frame and finite-response functions, including 4,700 original
AVX exponential calls. Comparisons include all output bytes and partial writes
on rejection, different transmitter/receiver placements, signature families,
multipath curves, width settings and both math dispatch paths.

This is the return-frame calculation, not a lock outcome. Current signal
construction/selection, Doppler notch filters, ground clutter, association,
coast/reacquire, launcher illumination, datalink and pitbull transitions remain
open. The caller must supply the exact game scene and loaded mode properties.
