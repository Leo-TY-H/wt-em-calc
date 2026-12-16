# Stage 2 results: flares and chaff, aircraft side (2026-12-16)

Core `core/cm_engine.h`, built as `cm-core.wasm` (sha256 b13d5380465388f72ffcb6000e19185430081e594afd6e787dec959a42380a3e).
Reference: the instructions of aces.exe 2.61.0.69, run in Unicorn.

## Checks

| Check | Result |
| --- | --- |
| Single routines and whole decoy flights, `tools/gun_lowered_batch.py` | 18 of 18 scenarios equal: memory, stack and call list byte for byte. Two of them (`registered`, `second_group`) end at the same fault in both runs, by design of the scenario |
| Whole ticks from a key script, `tools/cm_engine_check.py` | 12 of 12 jets equal byte for byte at the end: objects, decoys, stack, image pages; mass and drag too |
| Browser build against native build | same state digests on all 12 |
| With the real Gripen flight model (`fm.wasm` of Fly it live), `tools/cm_live_node.mjs` | 600 and 1,200 ticks, no stop |

The jets cover all twelve combinations of launcher files in the fleet: AV-8B+ (769 ticks,
until every decoy is gone), JAS39C, F-15C Baz, J-10A killstreak (fixed mix), F-16D Barak
II, J-11A, Tornado F.3 late (runs dispensers empty), Rafale C F3, and in shorter runs of
17 ticks F-16A ADF killstreak, EF-2000A, F/A-18C Finland and J-8F.
In the first run the first eight jets all differed in 12 bytes: the position answer of a
mass question that only the test program asked after the flight. The check now asks it on
both sides, which also compares the mass getters. The code under test did not change.

What the comparison does not cover: the selector and the key rules are hand-ported
(checked in stage 1), and their requests are replayed into the original; the answers at
the boundary (`recovery-gun-state.md` section 4e) are the same on both sides; jet images
are built by the game's loaders but with the mount loader's own stores applied by hand.

## Release timing (JAS39C, script `..R.R.T.B.RRR.TT.R`)

Releases at ticks 3, 5, 7, 9 (one flare, one chaff), 11, 15, 18: one per press, none while
a key stays held. A key on the very first tick of a flight is ignored.

## Speed (Node 24, this PC, with the Gripen flight model)

About 1.1 ms a tick on average and 2.8 ms at worst with up to 45 decoys in the air; 0.9
and 3.0 ms with up to 80. The flight model itself takes about 6 ms. `CmLive.create` flies a throwaway
flight first, otherwise the first ticks take about 50 ms while the code is compiled.

## Open

- Mass: the flight-model side is not built, so the jet's mass stays constant in flight.
- `+8870` against `+15e0` for the launch lever arm (`recovery-gun-state.md` section 4d).
- The library branch for processors with FMA is not used.
- The realistic-gunnery switch `+0x35` is inferred. It decides only the two-round release
  of the 14 mounts that are not `separate`.
- Not tried in the page: that needs the two patches and a rebuilt `fm.wasm`.