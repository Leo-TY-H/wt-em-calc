# Changelog

## 2026.12.10.2

- **New Plane info page.** One sheet per aircraft, side by side for several: top speed, best climb, best sustained turn and stall speed, thrust and power at the best climb speed, masses, wing and angle-of-attack figures, and the limits (VNE, Mach, wing critical force and overload, gear, flaps). Every figure follows the aircraft settings popup.
- Charts under the sheet: flap speed limits with each aircraft's own flap settings marked, the altitude where each supercharger gear takes over against indicated airspeed, and the radiators' cooling factor and drag against opening.
- **New Drag polar page.** The whole aircraft's trimmed, power-off lift and drag coefficients at chosen Mach numbers, as a polar or against angle of attack, with the drag and lift of each part on a click.
- Plane info is listed first under Flight Model Calculator, and clicking that name opens it.
- The existing pages calculate exactly as before.

## 2026.12.10.1

- **A missile whose game file is renamed stays one missile.** Game build 2.62.0.29 renamed the files of Python 3 and Python 4. The newest build now serves them under the new file names with its own data, no longer as copies kept from the previous build.
- Saved links and requests that still use an old file name run the renamed missile. A row switched to another game build finds the missile under the name that build knows, and the version list and the What changed table show one history, with the build of the rename marked "file renamed".
- Python 3 and Python 4 fly exactly as before the rename. Every other missile and every aircraft is unchanged.

## 2026.12.06.1

- **The loadout dialog shows the game's own loadout pictures.** Every pylon and every pylon option carries the icon the game shows for it, and each preset has a row of pylon icons under it, as in the game's secondary weapons window.
- Aircraft without a pylon editor get the same rows, placed by the game's own rule, and their presets now use the whole dialog.
- Loadout masses, drag and charts are unchanged.

## 2026.12.05.2

- **The inertial IR missiles of game build 2.62 are modelled.** MICA-IR, AIM-9X, AIM-9X Block II, AIM-2000 (IRIS-T), AIM-132 (ASRAAM), PL-10, Python 5, R-74M2 and RB 98 are back in the missile list, in the simulator and in the launch envelope. Their launcher sequence, inertial navigation, lock after launch, datalink and loft follow the game's own code. A standard launch envelope takes about as long as for the older missiles.
- **Launch without lock.** AIM-9X Block II, PL-10 and R-74M2 can leave the rail before the seeker has locked. The simulator has a "Launch without lock" switch for them: the missile flies on inertial navigation and datalink, opens its seeker by the game's rule and locks in flight; the result says when the seeker locked. The other six lock before launch only, as in the game.
- In the current 2.62 development data seven of the nine share one placeholder body and motor; only PL-10 and R-74M2 have their own. Their ranges will change when the game's data does.
- **Radar missiles loft again on game build 2.62.** Build 2.62 moved the loft settings of radar missiles such as MICA-EM and AIM-120A into a new autopilot block. The model now takes the block the game's loader takes (selfHomingAutopilot, else guidanceAutopilot, else propNavGuidance), so on 2.62 these missiles loft as in the game instead of flying flat.
- On game builds up to 2.61 every missile is unchanged.

## 2026.12.05.1

- **New inertial IR missiles no longer end in an error.** Game build 2.62 adds heat-seeking missiles that fly on inertial navigation and can lock after launch: MICA-IR, AIM-9X, AIM-9X Block II, AIM-2000 (IRIS-T), AIM-132 (ASRAAM), PL-10, Python 5, R-74M2 and RB 98. The launch model does not cover that guidance yet, so the simulator and the launch envelope stopped with an internal error. They are left out of the missile list until they are modelled, and a request for one answers "This missile uses guidance that is not modelled yet."
- The list now asks the launch model itself whether it can start each missile, so any later missile it cannot start is handled the same way. Every other missile is unchanged, including the new AIM-9P-5, R-74M and RVV-MD.

## 2026.11.30.1

- **The throttle slider reads like the game's HUD.** Engines with no WEP system but extra throttle travel show their own top value in the game, and the slider now stops there: 112% for the Yak-23, Yak-30D, La-15 and La-174, 109% for the Meteor F Mk 3, 108% for the He 162 A-2, Me 262 C-2b and MiG-9 (l), 106% for the Kikka, 105% for the P-59A, 104% for the Su-25T, Su-25SM3 and Su-39, 102% for the SK60B, 101% for the G.91 R/1, R/3, R/4 and the B-66B. Values between 100% and the top are spread as the game spreads them.
- Other aircraft keep 100% or 110%. Thrust and every chart at full throttle are unchanged: full slider was already full lever.
- The engine page's legend and its SFC throttle axis use the same reading.

## 2026.11.21.1

- **The altitude envelope is about twice as fast**, two to three times for most aircraft. Each row is now marched with the EM chart's own compiled level-flight step. Examples at Smooth: Bf 109 F-4 2.2 s to 1.5 s, B-17G 7.8 s to 3.5 s, F-4E 9.4 s to 3.3 s, MiG-25PD 13.7 s to 4.9 s.
- **Altitude envelope edges** are placed where the limit is actually reached and no longer wobble by a km/h from row to row. Values next to the stall, which were several tolerances off for jets, are now within tolerance.
- **Where two propeller states exist at one speed, the altitude envelope takes the one with more thrust**, and contours run cleanly up to the line where the state changes instead of smearing across it (B-17G).
- **Propellers that cannot settle.** Where a governed propeller's blade section sits on a step of its lift curve, no pitch balances the shaft and the game's governor hunts across the step every frame. The solver now gives the average of that, as it already did for propellers on a pitch stop. The Do 17 Z-2 had no level flight between 200 and 259 km/h at about 4 km; its altitude envelope loses its notched slow edge, and its EM chart gains the missing speeds there.
- The control mode still decides the slow edge of the altitude envelope: Mouse aim ends at the Instructor's limit, Realistic and Full real at the stall.
- EM charts are unchanged except where a governed propeller had no state before.

## 2026.11.19.1

- **Engine performance is much faster.** A propeller aircraft's curve over speed is solved at every whole km/h and its curve over altitude at every whole metre, inside the compiled solver. Examples: Bf 109 G-2 over speed 2.9 s to about 0.1 s, B-17G 8 to 11 s to 0.2 s; over altitude Bf 109 G-2 about 3 s to 0.4 s, Tu-95M 37 s to under 3 s. SEP in level flight takes 0.2 to 0.7 s (was 1.3 to 4.4 s and more). Jet curves are several times faster too.
- **Where a propeller has two possible states at the same speed and altitude, the curve shows the one with more thrust**, as the EM chart does. Before, it showed whichever the sweep reached first: the B-17G at 2,471 m was 22% low between 157 and 178 km/h, the Tu-95M 12% low below about 70 km/h. A clicked point reports the same state as the curve.
- **Low throttle.** Below about 20% throttle the engine curves had gaps of 120 to 200 km/h, and SEP in level flight began far above the stall (Bf 109 G-2 at 20%: 371 km/h instead of 209). Both are complete now.
- **Ba.65 (K.14) L** has an EM chart, engine curves and SEP. Its propeller's two pitch stops are equal, so it is solved as the fixed-pitch propeller it is; before, the chart was empty.
- **H.P.12**: its default ammunition (24.9 kg) is counted in the weight.
- Other aircraft's EM charts and engine curves are unchanged.

## 2026.11.16.1

- **Engine performance, SEP in level flight** now ends at the real stall: level flight is solved with the Instructor off (autotrim on, as the EM page's Realistic mode), so the curve no longer stops early at the Instructor's AoA cap. Example: P-51H at 200 km/h TAS went from 3,238 m to 4,502 m, where the wing stalls at 152 km/h IAS. Points shown before keep the same SEP; the engine plots are unchanged.

## 2026.11.15.3

- The aircraft lists no longer tag the turboprops (A2D-1, IA.58A Pucara, Qing-6, Tu-95M, Wyvern S.4) and the FR-1 Fireball as Experimental, nor show the experimental note on hover for supported aircraft.
- The aircraft lists show the Mistel 2 once. The Ju 88 half (ju_88g_1_mistel) is a bomb plane the game only spawns under the Fw 190, so it is no longer offered on its own; the Mistel 2 with its Mistel loadout still flies on its flight model.

## 2026.11.15.2

- **Rocket boosters.** Booster weight follows the game: JATO/RATO pods bring their full propellant (Kitsuka 700 kg, Me 264 900, Tu-14T 760, B-66B 408, Il-28 380, Ar 234 250, Pucara 120, A-4 81), the Mirage SEPR store both of its tanks (1,080 kg), and the Me 262 C-1a/C-2b their full 1,700 kg of rocket propellant whatever the fuel load. Boosters the aircraft always carries (Kitsuka, A-4, Ar 234, B-66B, Il-28, Me 264, Tu-14T) are part of the default.
- **Booster on** (next to the throttle, EM and engine pages, shown only when a booster is fitted) lights the boosters as the game's ignite key does: full rated thrust at any speed and altitude, independent of the throttle, until the propellant runs out. The point details give the thrust, propellant and burn time.
- **Booster propellant** (next to the fuel load): 100% is the full load the game spawns with; less scales the booster propellant and its burn time; 0% is burnt out, when auto-dropping booster pods have left with their weight and drag.
- **Mistel 2.** With the Mistel loadout the chart flies the Ju 88 G-1 Mistel's own flight model, mass, fuel, engines and Instructor, as the game does while the two are joined; the Fw 190 adds no weight, drag or thrust there. With the stores released (or no loadout) it is the clean Fw 190 A-8. It was a Fw 190 with a 3,500 kg zero-drag bomb before.

## 2026.11.15.1

- With **Manual engine controls** on, every Fw 190 and Ta 152, the Bf 109 E-3 (Japan)/E-4/E-7/T-2/Z, Bf 110 C-4/C-6/F-2, Do 335 A-0/A-1/B-2, Me 210, Ju 388 J and Bv 155 B-1 offer **Automatic propeller control** again, on by default as in the game. The game allows automatic pitch on every blade-angle governor of this kind, whatever the FM's HasAutoPitchControl says; the calculator used that flag and forced a manual blade angle. Charts with manual engine controls off are unchanged.
- Copying settings from an aircraft without automatic pitch (for example a P-51) no longer turns automatic pitch off for the other entries, on the EM and engine pages. The engine page also updates the propeller setting when an entry changes game version.

## 2026.11.14.1

- The flight-model calculators accept altitudes up to 30,000 m (was 18,000 m) and true airspeeds up to 4,000 km/h (was 2,600 km/h). This applies to the EM chart, the altitude envelope, the engine page and clicked points. In the game's atmosphere the air thins only slowly above 18.3 km. The MiG-25PD's 1 g ceiling is about 25 km and its Mach limit is 3,240 km/h, and the F-15C, Su-27, Lightning and F-104S ceilings lie between 18.1 and 19.8 km. Default ranges are unchanged.
- The engine page now finds level flight that begins only at high speed, as at high altitude or past VNE at a fixed speed. If none of its usual starting points converges, it tries points spread over the requested range.
- Charts over the wider ranges put grid lines every 200 km/h and 2,000 m.

## 2026.11.11.5

- All FM versions use one shared HTTP service and the same compiled solver. Version inputs and catalogs are prepared ahead of use, with a bounded pool of warm calculation workers.
- Short calculations reach the final chart without downloading an unnecessary preview first. Completed charts and point details survive worker reuse and input updates.
- Newly built inputs become available after verification; fresh pages continue to default to the newest available version.

## 2026.11.11.4

- Short-release aircraft (release start at most 10 seconds) use the released Instructor pull boundary everywhere, without reapplying the wing-protection cap when the in-game release conditions are absent. Other limits and longer-release aircraft retain their existing behavior.


## 2026.11.11.3

- Aircraft added or duplicated in Engine Performance now keep valid, unique entry IDs when switching to EM or altitude diagrams, so those calculations accept the shared aircraft list.

## 2026.11.11.2

- Fresh pages default to the newest available game version. EM, engine, and missile calculators load that version's catalog and send calculations to its server.
- Manually selected historical versions keep their own data and calculation routes. A default version's server starts again when needed.
