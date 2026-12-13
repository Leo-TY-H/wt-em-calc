# Current optical seeking and projectile signature mechanics

The objective is behavioral parity with the game for seeking, tracking and
countermeasures on the player-flown aircraft. This recovery uses executable
2.61.0.69 with SHA-256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
The findings below are confirmed by static instructions. Numerical and live
engagement validation of this current optical chain remains UNVERIFIED.

Full function assembly, hashes and caller references are retained under
`outputs/seeker-cm/optical-mechanics-static.json`. Roles are analyst descriptions.

## Recovered current call chain

| Function | Current address | Established relationship |
| --- | --- | --- |
| Optical property loader | `0x14414ac50` | Reads the authored keys and writes the loaded property layout below |
| Candidate wrapper/response | `0x14414b790`, `0x14414ba40` | Candidate wrapper calls the response routine |
| Cached surface-point query | `0x14414c270` | Called by the current mode updater; earlier initialization label corrected by body inspection |
| Observation parent | `0x14414c470` | Contains candidate aggregation and timed rejection branches |
| Band candidate service | `0x144150e80` | Calls candidate response |
| Mode updater | `0x144151df0` | Calls observation parent at multiple mode-specific sites |
| Projectile record virtual | `0x1414311d0` | Calls the already ported provider at `0x141431314` |
| Alternate projectile caller | `0x141445a90` | Calls the provider at `0x141445ba8` |

This closes the earlier address-location gap for the current optical observation
and update functions. It does not establish that their historical ports are
equivalent. Mode-specific acquisition, designation, suppression, candidate
enumeration and all environment callbacks still require complete tracing.

## Authored key to loaded property mapping

Offsets in this table are relative to the loaded optical property object.

| Key | Offset | Current instruction evidence |
| --- | --- | --- |
| `fov`, fallback `angleHalfSens` | `+0x38` | `0x14414b0cd..0x14414b10c` reads fallback then override and multiplies by float32 `0.008726646192371845` |
| `rangeMax` | `+0x3c` | `0x14414b0ac..0x14414b0c0` |
| `targetSizeToFovMax` | `+0x40` | `0x14414b133..0x14414b147` |
| `backGroundFactor` | `+0x48` | `0x14414b1fa..0x14414b20e` |
| `gateWidth` | `+0x5c` | `0x14414b2d1..0x14414b2ef` applies the same half-degree conversion and calls the sine routine |
| `outGateTransparency` | `+0x60` | `0x14414b2fc..0x14414b310` |
| `bandMaskToReject` | `+0x64` | `0x14414b31d..0x14414b331` |
| Repeated `bandToReject` | `+0x64` | Search from `0x14414b347`, bit insertion at `0x14414b500`; bits OR into the mask |
| `signalRelRejectedTreshold` | `+0x68` | `0x14414b553..0x14414b567`; preserve the game's spelling |
| `rejectionReactionTime` | `+0x6c` | `0x14414b574..0x14414b588` |
| `targetsResolution` | `+0x70` | `0x14414b592..0x14414b5a6` |
| `scanHalfSector`, `scanPeriod` | `+0x74`, `+0x78` | `0x14414b5b1..0x14414b5ee` |
| `boundaryTrack` | `+0x7c` | `0x14414b5f8..0x14414b60c` |
| `prolongationTimeMax` | `+0xa8` | `0x14414b6dd..0x14414b6f1` |
| `trackResetTimeMax` | `+0xac` | `0x14414b707..0x14414b71b` |

The earlier exact-string search missed `fov`. Its current loader reference above
establishes that it exists. Absence from that string scanner is not evidence of
absence from the binary.

## Observation rejection order

The branches at `0x14414f381..0x14414f3f6` and
`0x144150636..0x14415068a` establish the following finite-input decisions.
The aggregate values are outputs of the preceding observation logic. Their
complete source construction and every alternative path remain to be verified.

1. Multiply the chosen aggregate's total signal by property `+0x68`.
2. Compare accumulated rejected-band signal with that result using strict `>`.
3. When above the threshold, add this observation's duration to state `+0x54`
   using float32 arithmetic. When at or below it, reset that state field to zero.
4. Reject through this gate once the updated timer is strictly greater than
   property `+0x6c`. Equality does not take the timeout branch.
5. The accepted path also requires aggregate signal strictly greater than one.
6. Subsequent finite-target checks use property `+0x40` and the angular sine
   at `+0x34`. These gates remain distinct from the rejection timer.

At `0x14414f31a..0x14414f37c`, a strength comparison selects one of two accumulated
records, while the reported strength uses their maximum. This is direct evidence
that candidate composition and history must survive integration. Choosing one
object using an isolated brightness comparison does not implement this chain.
The complete identities of all aggregate branches remain UNVERIFIED here.

## Tracking history and timing

The updater calculates duration from the two timestamp fields at `+0x28` in
its supplied old and new records (`0x144151ea1..0x144151eb4`). Mode zero or a
duration below float32 `1e-5` follows its reset path (`0x144151efe..0x144151f09`).
Do not replace this with a wall-clock timer or assume every invocation has one
unconditional 1/48-second duration.

Successful observation paths compare state `+0x34` with property `+0xac` before
reseed (`0x144153be1..0x144153c16`, `0x144153caa..0x144153ce2`). Reseed is taken
on strict `>`. One success path clears the accumulated gap at `0x144153c16`.
Failure/suppression flow at `0x144153e2c..0x144153e35` adds duration to the gap.
The later prolongation comparison at `0x144153eee..0x144153ef5` uses `>=` for
its expiry branch. The destination also consumes a suppression flag, so this
comparison alone is not the complete returned lock rule. Full mode semantics,
all gap writes and parent-manager interpretation remain UNVERIFIED.

## Current projectile signature state

Both current projectile callers derive provider age from the virtual call's
entry-stack `+0x50` argument minus object birth field `+0x384`. This occurs at
`0x141431244..0x1414312a7` and `0x141445b05..0x141445b5b`. The caller obtains
current radius from object `+0x374`, geometry at `+0x150`, and body state at
`+0x244`. The signature properties start at asset `+0x2b8` in this build.

The include-own-emission flag is derived from object byte `+0x14b` and asset byte
`+0x8e`, followed by XOR with one (`0x141431292..0x1414312a0` and
`0x141445b47..0x141445b56`). It is not an unconditional fixture setting.
The semantic identity of both source flags remains UNVERIFIED.

The observation parent also forwards an interval derived by subtracting duration
from the supplied timestamp (`0x14414dc5c..0x14414dc5f`,
`0x14414e496..0x14414e49e`). The complete service chain must confirm which
timestamp reaches the virtual. The current caller's entry-stack argument is
established without relabelling it as display age or interval end.

Aircraft engine signature production, actual flare/chaff release programs,
ejection/movement, RNG ownership and source lifetime/removal remain open. The
current function/field map makes their next integration boundaries concrete.
