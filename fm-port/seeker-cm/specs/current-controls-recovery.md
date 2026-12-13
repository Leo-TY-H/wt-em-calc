# Countermeasure controls: source recovery

Current authority: aces.exe 2.61.0.69, installed aces/gui VROMFS 2.61.0.71.
This is input mechanics recovery, not UI development. Extracted native GUI
scripts are game source evidence; no public or live page has been edited.

## Action identities and dispatch

The indexed name table used by native dispatch is `1472b2d28`, read at
`14022c294..29b`. The matching switch table is `1472a96cc`, applied at
`14022e93c..94c`. Confirmed action IDs:

| Action | ID | Native path |
| --- | --- | --- |
| `ID_FLARES` | 0x29 | Held action `140233e17`; uses selected CM mode |
| `ID_COUNTERMEASURES_FLARES` | 0x2a | Held action `140233f27`; flare mask 1 |
| `ID_COUNTERMEASURES_CHAFF` | 0x2b | Held action `140233ed5`; chaff mask 2 |
| `ID_TOGGLE_PERIODIC_FLARES` | 0x2d | Press dispatcher `14022f60b -> 140231855 -> 141601c10` |
| `ID_TOGGLE_MLWS_FLARES_SLAVING` | 0x2e | Press dispatcher `14022f5c7 -> 1402308f9` |
| `ID_SWITCH_SHOOTING_CYCLE_COUNTER_MEASURE` | 0x228 | Press dispatcher `140231521 -> 141603480` |

Earlier research notes called these 28/29/2a/2c/227. That was an off-by-one
reading of the adjacent name/value pairs as value/name. The actual indexed
consumer above establishes the corrected IDs; never use the preceding pair's
integer as the action ID. This is an evidence correction, not an outcome fit.

`shortcuts_update`, `1402392d0`, constructs context with state pointer
`147b6f0cc` at `140239cf9`; initializer `140238970` stores it at context +8
(`14023898b`). The per-action loop runs in increasing action index. A changed
active state calls press dispatcher `14022c230` or release dispatcher
`1402371f0`, updates the saved action state, then calls held-state dispatcher
`140233a30` at `140239d6d`. This call occurs on each input update, including
unchanged action states; a held command is not reduced to a single keydown.

The held dispatcher honors its actual context availability, modal/input and
aircraft/helicopter gates before these branches. For the aircraft IDs above,
context +80 must be zero and the action active. Each admitted branch ORs
category-14 bit `0x4000` into state +8. Combined action reads controller +cdc:
0 ORs mask3, 1 ORs mask1, 2 ORs mask2, other values add no channel bit. The
separate actions OR mask1/2 independently. These are OR operations, so multiple
commands in an input update combine rather than overwrite one another.
Stores are `140233e60/e8e`, `1402340b3/b9`, `140233f17/1e`, and
`140233f69/70`. State +10 is the mask at global `147b6f0dc`.

After action enumeration, `14023a640` calls `1415d6ea0` with the category mask.
Its category14 branch sets controller +a12 (the trigger) and +a1a under the
native input/aircraft gates. It then processes channel mask bit1 through
`1415eb330(index0)` and bit2 through `1415eb330(index1)` at
`14023a656/66f`. That helper checks `1415d09f0`, active registered unit and
flags `1000014`, then writes controller +a17/+a18 to 1. The shortcut globals
are cleared at `14023a6c4..6df` after consumption.

Controller `140d6c080` calls aircraft input application `140deab90` at
`140d6e3b9`. Source bytes +4f/+50 of the input record at controller +9c8
OR the FM pending low bits +4268/+426c (`140deb7ba/7cb`). Category14 sets its
own pending trigger. The FM control commit and weapon-side cached/held readers
are documented in the CM and shared phase specifications. Preserve pending,
committed and previous-reader state separately.

The earlier press-dispatch observation of category14 passed to `1415d7ae0`
does not establish the CM input producer: that helper only accepts categories
0..2. The held-state and final mask-consumption paths above are the actual
applicable producer chain.

## Periodic programs and mode changes

`141603480` changes controller +cdc to the native signed remainder of
`(old+1)/3`, then issues the existing mode-change notification. Initial
constructor packed store `140d5aa08` sets +cdc to zero. No invented alternate
ordering of flare/chaff modes is introduced.

Periodic toggle `141601c10` first requires a current Air8001 unit. It checks
category14 group inventory using each gun's virtual +b8(false) in order. A
nonempty eligible group toggles controller +ce0; otherwise +ce0 becomes false.
When enabled, +ce4 burst timer becomes 0, +ce8 series timer receives native
settings +328, and +cec count receives settings +324. Disabling sets both
timers and count to -1. The exact stores are `141601d9e/da6/dae`.

The running program is `140d6ed26..ed87`, with shared scheduler leaf
`140d70360`. It receives the actual input-update duration, not an assumed
48Hz duration. It subtracts burst time every call, subtracts series time only
when the prior count is nonpositive, returns the due-shot predicate, then
reloads an expired series when its timer is strictly below zero. Thus a series
reload does not itself emit a shot retroactively in that same invocation.
An emitted shot calls `140d703d0`: mode table `1472d73b8/3c4` selects both,
flares, or chaff; pending channel bits are replaced at +4268/+426c, then the
CM latch +a0e3 and category14 pending trigger +423c are set. The full native
timer constants/settings loader is recorded in `countermeasures.md`,
periodic-program section.

The exact profile loader is `140f4f220`: it first reads legacy `flaresPeriods`
at `140f51961` with float bits `3dcccccd` (.1), then lets
`countermeasuresPeriods` override at `140f5197b`, store +320 at `140f51980`.
It similarly reads `flaresSeriesPeriods` then `countermeasuresSeriesPeriods`
at `140f5199f/b9`, store +328 at `140f519be`; and integer `flaresSeries` then
`countermeasuresSeries` at `140f519dd/f5`, store +324 at `140f519fa`, default5.
The global gameparams loader uses the modern keys at `140ea9482/94b0/94d4`,
storing +2bd0/+2bd4/+2bd8. Current gameparams explicitly author .1,5,.1.
These are settings, not universal intervals for every automatic aircraft or
MAW program; those separate loaded programs retain their own values.

The periodic parent also observes native activity/status and FM exclusion
flags. Automatic warning-linked programs follow later in the same input parent;
their conditional writes can supersede channel bits in native order. See
`current-radar-warnings.md` and the CM directional-program audit. Never combine
these paths into a single once-per-physics-tick boolean.

Automatic slaving's separate toggle is `141602100 -> 140d710e0`. The outer
requires an Air8001 current unit and nonnull unit +31a0, then reports the result
with existing inventory counts. The helper iterates sensors +1190/+1198 in
order, skips sensor byte +34 when nonzero, sums group14 gun +b8(false), and
requires nonzero available inventory and sensor type virtual +8 equal to 2 or
1. The first eligible sensor toggles controller +ce1. Enabling preserves the
existing +cf0/+cf4/+cf8 timers/count; disabling sets both timers and count to
-1. No eligible sensor writes the output missing byte to 1, clears +ce1 and
performs the same reset. Native stores are `140d711d1`, `140d711e4/ec`, and
`140d711fd..140d71204`. Constructor `140d5aa13` initially sets +ce1 true.
This eligibility does not imply that a type1 RWR has an automatic release
program; the current-data program exclusion is documented separately.

## Game preset source

Retained source is `recovery-source/gui.vromfs.bin/scripts/controls/`:
`controlspreset.nut`, `rawshortcuts.nut`, and
`shortcutslist/shortcutsgroupaircraft.nut`; archive/span/source hashes are in
`recovery-source.json`.

`ControlsPreset.loadFromBlk`, lines395..417, requires current preset version5,
loads bases before local hotkeys, and then loads axes/parameters/mapping.
`applyBasePreset`, lines514..523, accepts only group `default` and recursively
constructs/applies the base. `loadBasePresetsFromBlk`, lines547..570, preserves
the configured base order and applies its explicit compatibility mapping.
`loadHotkeysFromBlk`, lines573..605, visits blocks and their parameters in
source order. Valid integer keyboardKey values become STD_KEYBOARD_DEVICE_ID
entries; invalid devices/nonintegers/-1 are skipped. The first local block for
an action clears inherited alternatives; later same-name blocks append separate
shortcuts. Repeated keyboardKey parameters within one block form one shortcut.
An explicit empty block therefore clears inherited assignment.

The current mouse-aim chain starts `hotkey.keyboard_shooter_ver3.blk` ->
`hotkey.keyboard_shooter_ver2.blk` -> `hotkey.base.keyboard_ma.blk` ->
`hotkey.base.keyboard.blk` -> `hotkey.empty_ver1.blk` ->
`hotkey.event.human.blk`. The final file has version5, empty hotkeys/axes and no
further base. The entire chain is retained in hotkey-assets.json and
recovery-assets.json. Current overrides directly establish combined CM shortcut
[56,18] in base.keyboard and mode-cycle shortcut [56,5] in shooter_ver3.
Separate flare/chaff and periodic/slaving actions have no assigned shortcut in
this mouse-aim chain. Top-level source fallbacks (lines104..116,196..214) concern
human-UAV controls only; they do not add CM assignments.

The binary's key-name registration `1447ab642..65c` establishes key56 as LAlt.
Other displayed key names are supplied by the current keyboard interface;
retain numeric device/button identity rather than assuming a keyboard layout.
User remappings are scenario inputs; the datamine does not describe an
individual user's saved bindings.

No control-mechanism recovery question remains in this documented keyboard/
mouse-aim domain. Numerical port testing and browser key handling are later
milestones. Other input presets and user remappings are selected configuration,
not a reason to assign additional default shortcuts to these actions.
