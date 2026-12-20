# Extra features

These build on the main patches. **Live switches and the 95 / 99 maps are for LFJ1EE only.** The rest (per-firing dwell cut, flat-shift extras, shift controller, launch pops, drive control, heat guard, exhaust flames) work on LFJ1EE and the 43 other calibrations ported for them (each `patches/<cal>/PORT_REPORT.md` says, under "Ford-derived extras"). They are only car-tested on LFJ1EE. Calibrations with the two-path throttle software (LFLM\*, LFLP\*, LFGM\*, LF9HEE, ...) and LFDJEA / LFDKEB / LFDNEB don't get them. Where a calibration can't take a feature, NC Patcher doesn't show it. Tick them in tab 2, inside the section of the patch they need.

> **Most of these have not been tested on a car yet.** The table says which ones have. Every file is run through emulator tests before NC Patcher saves it, but that isn't the same as driving. Test one feature at a time, somewhere safe, with a datalog running.

| Feature | Needs | Tested on a car? |
|---|---|---|
| [Per-firing dwell cut](#per-firing-dwell-cut) | ignition cut | **Yes:** launch control held 2900–3000, 3900–4000 and 2400–2500 rpm |
| [Live switches](#live-switches) | ignition cut, rev-match, OBD live data | The switches work, with the engine off. Not driven with yet |
| [Shift controller](#shift-controller) | rev-match | No |
| [Launch pops](#launch-pops) | per-firing dwell cut, OBD live data | **Yes:** the pops work and sound as meant. The extra fuel is not tested yet |
| [Brap and smart flat shift](#brap-and-smart-flat-shift) | per-firing dwell cut, rev-match for smart flat shift | No |
| [Heat guard](#heat-guard) | rev-match | No |
| [95 / 99 octane maps](#95--99-octane-maps) | live switches | No |
| [Exhaust flames](#exhaust-flames) | a car with **no catalytic converter**; rev-match and the shift controller for standing flames; per-firing dwell cut for long orange; OBD live data for the Live card | No |

They use flash that romdrop also uses, so **romdrop files are not supported** here. If something you ticked can't go into your file, NC Patcher says so before saving.

## Per-firing dwell cut
Choose **Per-firing dwell** under **Cut method** in the ignition cut's section. The plain *Dwell* method shortens the coil charge time for all cylinders together. This one decides again for every firing, so single sparks can be dropped. Brap and launch pops need it.

## Live switches
Adds a **Live switches** tab. With the car connected and the engine running you can:
- switch autoblip, smart flat shift and launch control on and off;
- set the launch RPM.

The ECU remembers the choice when you switch the ignition off. A battery disconnect or a flash goes back to the settings in the file. Amber means the change waits until that feature is idle; autoblip changes when the clutch is up.

## Shift controller
One engine speed controller for the upshift hold, the downshift blip and the anti-stall. It **replaces rev-match's own three** in LFJ1EE files. The on/off boxes, clutch hold delay and braking limit in the rev-match section still apply.
- **Upshift, clutch in:** holds the RPM of the next gear up.
- **Downshift, clutch in while braking hard enough:** blips to the next gear down. Never from 2nd to 1st.
- **Pulling away without throttle:** the revs rise by about 150 rpm as the clutch bites, so the engine pulls the car away without stalling. **The car can move without your foot on the accelerator.** With the brake on there is no rise.
- It works out the pedal it needs from the engine's measured load and how fast the revs change, instead of a fixed pedal per rpm of error.
- **Anti-stall standing still:** for 2 seconds after it, a hold or a blip has acted, it doesn't learn the idle, doesn't look for the clutch biting, and catches the revs only once they are really low. The idle it learns is never above the ECU's own target idle + 100 rpm. (Fixes a loop seen on a car in 1.2: standing in neutral, the revs flared to 2000 again and again and the target crept up.)
- **Flat-foot upshift (off by default):** foot flat as you press the clutch, brake off, at least 20 km/h: the throttle shuts so the revs fall to the next gear about 2-3 times faster than with the spark cut alone, and opens again just before they get there. Once per clutch press, at most 1 second. A blip after the clutch is in, or the brake on (heel and toe), never shuts it. The flat-shift ignition cut keeps working. The ECU's throttle cross-check is relaxed while it is shut, as for a blip. **Not tested on a car:** try it somewhere safe first.
- The **3 brake taps** switch is not available with it. Use *Autoblip* on the Live switches tab.

## Launch pops
Holds the launch RPM by firing some cylinders and skipping others, 8 to 25 times a second, with late sparks. The unburnt fuel goes off in the exhaust, like the launch control of a tuned VW or Audi. Low numbers sound like a machine gun, high ones like popcorn. It stops after 5 seconds (adjustable) until you release the clutch, and then the plain launch cut takes over.

While it holds, it adds 10 % fuel (adjustable, 0-25 %), so the mixture runs a little rich (about lambda 0.91) and the pops are louder. It raises the ECU's own fuel multiplier only during the hold, so normal fueling is not changed.

## Brap and smart flat shift
- **Brap:** the first firings of each flat shift burn very late, for one short "brap" per shift.
- **Smart flat shift:** the cut follows the RPM the next gear needs at your speed, instead of a fixed RPM.

## Heat guard
Pops, burble and brap send heat and unburnt fuel into the **catalytic converter**. The heat guard gives them a shared allowance: 10 seconds in a row, then one second back for every 5 seconds of normal running. When it's used up they stop until some is back. The rev limiter, launch control and flat shift keep working. The Ford burble (drive control) counts half.

It is on by default. The numbers are estimates. It does **not** measure the catalyst's temperature, and it can't promise that the catalyst is safe.

## 95 / 99 octane maps
Keeps two sets of the 16 fuel and timing tables in one file. The normal tables are the 95 map. The second set starts as a copy and is under **99 octane map** in tab 3. Choose the map on the Live switches tab. The ECU remembers it until you change it, so **check that it matches the fuel in the tank**, above all after a flash. Use the 99 map only with 99 octane fuel.

## Exhaust flames
**Only for a car with no catalytic converter at all (full decat).** NC Patcher won't put it in a file until you tick **This car has no catalyst (full decat)**. Raw fuel burning in the exhaust would overheat and destroy a catalyst. Nothing extra is fitted: the engine lights the flames itself with very late sparks.

> Flames out of the exhaust are not allowed on public roads in the UK (and many other places). Use them for shows and on private ground. Keep the tips clear of anything that can burn.

The old overrun crackle (withdrawn) used the same places in the ECU: saving takes it out of a file that still has it.

Two styles, switchable on the Live tab without a reflash:
| | Clean blue | Long orange |
|---|---|---|
| Fuel | lambda 1.00 (0.95-1.05) | lambda 0.80 (0.70-0.90): rich |
| Extra retard | 35° | 25° |
| Skipped sparks | none | fire 1, skip 1 (skip 1-3) |
| Looks like | short blue flame, best at night | bigger orange flame, sooty, uses more fuel |

Long orange skips sparks, so it needs the cut method **Per-firing dwell**.

- **Lift-off flames:** press the pedal past 20 %, then lift to closed throttle between 2500 and 6500 rpm, clutch up (or clutch down below 3 km/h for a standing rev). It flames for 2 seconds (up to 4), once per lift.
- **Standing flames (show):** car stopped, **in NEUTRAL, clutch down and brake on**, then hold **Show** on the Live card. The show starts once the clutch has been down for half a second (or rev-match's clutch delay, if that is longer). The ECU holds 3000 rpm (up to 4000) through the shift controller and flames in bursts: 1.5 s on, 3 s rest, for up to 10 s per press (up to 20). It stops **at once**, and the throttle goes back to your foot, if you let go of Show, the clutch comes up, the brake is released, the car moves, you press the accelerator, the revs fall more than 400 rpm below the show RPM (a clutch that starts to bite), the app loses the link for 1.5 s, or the engine is too cold. After the revs fall like that, lift the clutch and press it again for a new show. It needs rev-match (with the shift controller); without it only lift-off flames are saved.
- **Limits:** the engine must be warm (70 °C, never below 60). Flames have their own allowance: 10 seconds in a row, then 1 second back for every 5 seconds without, and they start again only at 3 seconds. With the heat guard in the file, flames count there too.
- **Limits in the code**, whatever the tables say: lambda never below 0.70, retard never over 45°, never more than 3 of 4 sparks skipped, lift-off 4 s, show 4000 rpm, bursts 3 s, rests at least 2 s, 20 s per press.

**Not tested on a car.** It is tested in the emulator only. Test plan, on private ground with a datalog of RPM, ignition advance, lambda, coolant and the flames PIDs **7A and 7B only** (7C and 7D are commands: never put them in a logger; logging 7C ends every show):
1. Warm engine, clean blue, lift-off at 4000 rpm in neutral: check the advance drops by about 35° and lambda stays near 1.00 for 2 s.
2. Standing show, clean blue: in neutral, clutch down, brake on, hold Show. Check the revs settle near 3000, and that letting go of Show, lifting the clutch or pressing the accelerator each end it at once. Then, in gear with the brake held firmly, lift the clutch slowly during a show: it must end (the revs given back) before the car pushes against the brake.
3. Only then try long orange, short presses first.

## Not only for LFJ1EE
- **Remove the patches I untick** (tab 2, next to Save): unticking a patch takes it out of the file. Switch the box off to leave unticked patches as they are. With **nothing ticked**, saving always takes every patch out (even with the box off): you get the factory code back, with romdrop and your table edits kept.
- **Virtual dyno** (tab 4): works out torque and power from a full-throttle pull in one gear. The shape is good. The level depends on the weight, drag and losses you type in.
- **More adapters:** OBDX Pro over WiFi or Bluetooth, and ELM327-compatible adapters on a COM port. ELM327 adapters are slower, and their support has only been tested against a simulated one.

## Addresses
| Feature | Flash | RAM | OBD PIDs (mode $01) |
|---|---|---|---|
| Per-firing dwell cut | `FB400`–`FB47F` (`E3C00`–`E3C7F` on calibrations with factory data at `FB400`) | `FFFFACF2` | |
| Live switches | `FB480`–`FBBFF` | `FFFF3C00`–`3C31` | `81`–`9B`, `A1`–`B5`, `C1`–`CC`, `DE` |
| 95 / 99 maps | `FBC00`–`FBFFF`, `E8000`–`EAFFF` | `FFFF3C40`–`3C4B` | `CD` `CF` `D8` `D9` |
| Launch pops | `E7800`–`E7FFF` | `FFFF3C50`–`3C6F` | `9C`–`9F` `B6` `BF` `EE`–`F0` |
| Shift controller | `E6A00`–`E77FF`, `E3800`–`E3BFF` (flat-foot upshift) | `FFFF3C70`–`3CCF` | `71`–`75` |
| Heat guard | `E6600`–`E69FF` | `FFFF3CD0`–`3CDF` | `76` `77` |
| Brap, smart flat shift | `FD400`–`FD7FF` | `FFFFAC90`–`AC99`, `ACC4`–`ACC7` | |
| Exhaust flames | `E5000`–`E5BFF` | `FFFF3D00`–`3D3F` | `7A`–`7D` |

The code and its self-tests are in `app/` (`cutchain.py`, `livesw.py`, `multimap.py`, `lcpop.py`, `shiftctl.py`, `heatguard.py`, `fsplus.py`, `flames.py`). `python tests/addons.py stock.bin` builds every combination and tests it.
