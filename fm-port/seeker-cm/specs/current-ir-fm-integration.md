# FM countermeasure integration: current working specification

This work uses the read-only current FM transfer and produces new modules plus
proposed patches. It does not modify the transfer, LIVE, baseline runtime or
verified stamp. Numerical and browser validation are reserved for the root's
coordinated batch.

## Resource and mass phase

Current collector1431a06f0 calls aggregation1431f3c70. Their frozen counterparts
already exist as collect_resources_b16c5cbf, collect_resources__append_da6f7cae
and aggregate_mass_0d29ef3d. The collector clears FM resource count54c0 and
drag8448 before querying resources; writing rows before the ordinary collector
would therefore be discarded. Current game drag is8248, while the frozen guest
uses8448. The36-byte resource row and FM54b0/54c0/54c4 descriptor are unchanged.

The frozen first provider14106cb40 (first_resource_list_03539880) reads
interface+1080, then controller+308/+318. Current equivalent14101cbb0 reads
interface+1070, then the same controller fields. The frozen interface is
unit+50. The representative baseline has a real weapon controller and an
empty resource list; the existing fm-resource-inputs audit reports zero
resource rows for all96 aircraft snapshots.

`ir_fm_integration_guest.cpp` publishes a complete supplied resource order
through that existing provider. Existing entries, nulls and duplicates must
retain their order. The CM order comes from the actual loaded controller list,
not a sort by mass, source ID or aircraft name. Root owns binding lifetime and
must reset/restore it with fm_start and replay state.

Current RocketGun vtable146da8458 has mass0=1413ef750, drag8=1413ef900 and
update30=1400ecd60 (RET). The existing collector's first-pass update calls
therefore do not fire or decrement CM. Its later mass/drag callbacks use the
CM workstream's exact cm_weapon_mass and cm_weapon_external_drag functions,
reading the current synchronized count on every call.

The proposed ir_fm_integration_resources.patch changes four collector virtual
wrappers to handle only explicitly registered CM resource keys, and replaces
the four reached reserve calls with the ported storage leaf. All other resource
calls retain the existing dispatch. Current reserve1404a03f0 corresponds to
frozen140495870:36-byte rows, count preserved, capacity updated. Runtime guest
allocation is explicit; in-place capacity-only resize is declined and the
original fallback is followed. No baseline runtime change is proposed.

The patch is4,479 bytes and was produced against frozen all_p01.cpp SHA256
`a8dad1cdcd76fce3d9a0a4b2ae44b2419a6eb7b300ae3d346c921d1aad3055a0`.
It is unapplied. Build inclusion of the new guest bridge and its include path
belongs to the root's isolated build/integration patch.

Successful release changes synchronized2c0 through launcher+108=1413deea0,
ported by cm_release_notify.h. The positive count decreases once before reload
clock/pool notifications. Caller141439410 invokes it at141439612 under its
packet flag condition. Current ordinary Rocket initializer146d9ebc8 calls
141439410 directly; the alternative14143b8e0 drop/count-zero arm is not
the initializer selected for this current CM path.
Generic firing completion must not subtract this count again. Exact placement
relative to all current FM aggregation branches remains PARTIAL at the user's
research stopping point; no further tracing is in progress.

Already recovered phase anchors: Air frame140df52b0 calls1431a2930 at
140df76e8 before its actual weapon-controller call141489de0 at140dfad5b.
143256c10, called earlier by several branches of that Air frame, also calls
1431a2930. The latter invokes collector1431a06f0 at1431a3209 or1431a32d3.
Its ordinary conditional path compares signed FM15a8 remainder modulo44
against the owner interface+28 result modulo44 (or0 without owner); a
separate flag-selected path collects without that comparison. The selection
uses FMa0bc bit24 or the conjunction of FM8308 bit0 and FMa0bc bit21.
These facts do not establish unconditional per-tick refresh or a universal
one-tick delay after release. The later frame commit/substep loop and
alternate140e42db0 parent still need reconciliation. CM-14 remains PARTIAL.

## Countermeasure control interface

Current FM+4f38 interface vtable146d971b0 implements:

| Slot | Current function | FM fields |
| --- | --- | --- |
|28|14326d8a0|committed trigger3324+4*category, bit0|
|30|14326d8c0|cached trigger a0f2+category|
|38|14326d8e0|cache current trigger bit0|
|78|14326d9c0|committed CM3388+4*channel, bit0|
|80|14326d9d0|cached CM a108+channel|
|88|14326d9e0|cache current CM bit0|

These exact leaves are implemented in IrFmCountermeasureControls<Memory> in
ir_fm_integration_controls.h. Slots38 and88 cache state; they do not clear
commands. The actual control commit143194f70 copies39e8→2b08 for ee0 bytes,
then uses FM1860 bits33/34 to retain or clear controls. Pending CM4268/426c
therefore maps to committed3388/338c. Inactive reset14385bad0 must also be
respected; CM inputs must be staged at the existing control phase.

## D2 remains protected

The frozen generated _d2_guards_737ec874 and hand frame_update_join.cpp reject
untranslated weapon work, including category14. Neither has been edited or
weakened. Clearing category14 to pass this guard would be wrong: the actual
trigger reset method merely updates its cache.

Current corresponding parent is140df52b0..140e02064. The relevant prefix starts
at140df7b03. It walks ten trigger categories from1472da240, sums each loaded
gun's virtual+B8(true) count, tests pending4204+4*category, and queries selected
weapon/external and14147f7b0 limits. It combines those limits in native
MINSS/MAXSS order. The later actual weapon controller141489de0 is called at
140dfad5b.

Category14's local byte at stack+13e is written but not read/passed onward in
140df7b03..140df90b3. The bomb/torpedo, overload, gear/bay and internal-bay
clearing masks target categories3/4/6/7/8/9/10/13, excluding14. CM can still
affect combined limits, internal-weapon and second-selection locals, so these
must be evaluated rather than omitted.

For current RocketGun, virtual198 is the−1 leaf, so the first versus second
selection cannot produce a counter-index-only difference. Current CM mounts
are external and load unbounded gear/bay limits; a missing selected gun instead
leaves native defaults0..1, also containing the quantized fractions. Further
proof of a distinct translated CM-only D2 path or equivalent external coupling
was deferred when the user stopped implementation. No implementation claims
to close that boundary; it is separate from the remaining recovery questions.
