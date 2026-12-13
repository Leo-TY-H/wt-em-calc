# Current optical random hint and point jitter

`seeker_random.h` ports the complete current function
`0x144151960..0x144151de4` from aces.exe 2.61.0.69. Its caller-owned seed is an
explicit mutable uint32 input. There is no guessed initial seed or replacement
PRNG. The original routine's body, original designation/boresight/atan children,
and supplied ray callback are compared in `random-validation.json`.

For each draw, advance the seed modulo 2^32 by `0x9e3779b9`, xor with its own
logical right shift by 16, multiply the resulting uint32 by `0x21f0aaad` in
64 bits, then xor-fold the high and low uint32 halves. Instructions:
`0x1441519b6..0x1441519df`, `0x1441519f0..0x144151a9a`.

The first draw always stores the folded word's upper seven bits into byte
state `+0x64`, preserving the other three bytes of that word. If cached-surface
flag `+0x3c` is not exactly 1, return after this one advance. If it is 1, consume
three more draws. Convert each by constructing float bits
`0x3f800000 | (word >> 9)`, adding the float to itself and then adding -3. This
is the exact quantized mapping on the grid [-1,1) with spacing 2^-22; no
assumption about an ideal statistical distribution replaces the integer map.

Multiply the three samples by loaded `pointError` (`+0x58`, key read at
`0x14414b2b0`) and add them to the cached point. Zero point error still consumes
the same three draws. If distance from the supplied body origin is <= 1, return
with the updated point and seed. Otherwise normalize in native sum order and
invoke the ray service with the original distance, zero/null fixed arguments,
and global `0x14805f068`. A false service result replaces the cached point by
origin plus direction times the returned distance. Both service results then
continue to the native inverse rotation, motion-vector cross products using the
original inverse distance, and `0x1434f14b0` designation with prior-angle checking.
The returned admission flag is ignored by this routine, as in the binary.

The port returns dependency status 2 without changing state/seed if a required
ray service is absent. It does not turn missing world evidence into a clear ray.

Validation: 8,192 complete-state/next-seed/ray-argument comparisons, 16,385 seed
advances, 1,711 ray calls; zero mismatches in native C++, Node WASM and Chromium
WASM. Cases include wrapping seeds, cached-surface flag values other than 1, zero error,
the strict distance boundary, and preserved high bytes of state `+0x64`.

The direct caller `0x14402d9f0..0x14402dc28` passes its fourth argument as this
seed pointer at `0x14402da43..a46`. It subsequently reserves three more seed
increments at `0x14402daf0..af8`, including when its separate radar-point flag
is false. That parent and seed creation/ownership are not yet ported. The
invocation phase must be recovered before connecting this function: it must
not simply be called once per simulator tick. Countermeasure launch dispersion
may have a different stream and remains open.
