# Extra features (LFJ1EE)

These build on the main patches and are for **LFJ1EE only**. On other calibrations NC Patcher doesn't show them. Tick them in tab 2, inside the section of the patch they need.

> **Most of these have not been tested on a car yet.** The table says which ones have. Every file is run through emulator tests before NC Patcher saves it, but that isn't the same as driving. Test one feature at a time, somewhere safe, with a datalog running.

| Feature | Needs | Tested on a car? |
|---|---|---|
| [Per-firing dwell cut](#per-firing-dwell-cut) | ignition cut | **Yes:** launch control held 2900–3000, 3900–4000 and 2400–2500 rpm |
| [Live switches](#live-switches) | ignition cut, rev-match, OBD live data | The switches work, with the engine off. Not driven with yet |
| [Shift controller](#shift-controller) | rev-match | No |
| [Launch pops](#launch-pops) | per-firing dwell cut, OBD live data | No |
| [Brap and smart flat shift](#brap-and-smart-flat-shift) | per-firing dwell cut, rev-match for smart flat shift | No |
| [Heat guard](#heat-guard) | rev-match | No |
| [95 / 99 octane maps](#95--99-octane-maps) | live switches | No |

They use flash that romdrop also uses, so **romdrop files are not supported** here. If something you ticked can't go into your file, NC Patcher says so before saving.

## Per-firing dwell cut
Choose **Per-firing dwell** under **Cut method** in the ignition cut's section. The plain *Dwell* method shortens the coil charge time for all cylinders together. This one decides again for every firing, so single sparks can be dropped. Brap, launch crackle and launch pops need it.

## Live switches
Adds a **Live switches** tab. With the car connected and the engine running you can:
- switch autoblip, smart flat shift, launch control and overrun crackle on and off;
- set the launch RPM, and how long and how strong the overrun crackle is.

The ECU remembers the choice when you switch the ignition off. A battery disconnect or a flash goes back to the settings in the file. Amber means the change waits until that feature is idle; autoblip changes when the clutch is up.

## Shift controller
One engine speed controller for the upshift hold, the downshift blip and the anti-stall. It **replaces rev-match's own three** in LFJ1EE files. The on/off boxes, clutch hold delay and braking limit in the rev-match section still apply.
- **Upshift, clutch in:** holds the RPM of the next gear up.
- **Downshift, clutch in while braking hard enough:** blips to the next gear down. Never from 2nd to 1st.
- **Pulling away without throttle:** the revs rise by about 150 rpm as the clutch bites, so the engine pulls the car away without stalling. **The car can move without your foot on the accelerator.** With the brake on there is no rise.
- It works out the pedal it needs from the engine's measured load and how fast the revs change, instead of a fixed pedal per rpm of error.
- The **3 brake taps** switch is not available with it. Use *Autoblip* on the Live switches tab.

## Launch pops
Holds the launch RPM by firing some cylinders and skipping others, 8 to 25 times a second, with late sparks. The unburnt fuel goes off in the exhaust, like the launch control of a tuned VW or Audi. Low numbers sound like a machine gun, high ones like popcorn. It stops after 5 seconds (adjustable) until you release the clutch, and then the plain launch cut takes over.

## Brap and smart flat shift
- **Brap:** the first firings of each flat shift burn very late, for one short "brap" per shift.
- **Smart flat shift:** the cut follows the RPM the next gear needs at your speed, instead of a fixed RPM.

## Heat guard
Pops, crackle and brap send heat and unburnt fuel into the **catalytic converter**. The heat guard gives them a shared allowance: 10 seconds in a row, then one second back for every 5 seconds of normal running. When it's used up they stop until some is back. The rev limiter, launch control and flat shift keep working. Overrun crackle counts half.

It is on by default. The numbers are estimates. It does **not** measure the catalyst's temperature, and it can't promise that the catalyst is safe.

## 95 / 99 octane maps
Keeps two sets of the 16 fuel and timing tables in one file. The normal tables are the 95 map. The second set starts as a copy and is under **99 octane map** in tab 3. Choose the map on the Live switches tab. The ECU remembers it until you change it, so **check that it matches the fuel in the tank**, above all after a flash. Use the 99 map only with 99 octane fuel.

## Not only for LFJ1EE
- **Remove the patches I untick** (tab 2, next to Save): unticking a patch takes it out of the file. Switch the box off to leave unticked patches as they are. With **nothing ticked**, saving always takes every patch out (even with the box off): you get the factory code back, with romdrop and your table edits kept.
- **Virtual dyno** (tab 4): works out torque and power from a full-throttle pull in one gear. The shape is good. The level depends on the weight, drag and losses you type in.
- **More adapters:** OBDX Pro over WiFi or Bluetooth, and ELM327-compatible adapters on a COM port. ELM327 adapters are slower, and their support has only been tested against a simulated one.

## Addresses
| Feature | Flash | RAM | OBD PIDs (mode $01) |
|---|---|---|---|
| Per-firing dwell cut | `FB400`–`FB47F` | `FFFFACF2` | |
| Live switches | `FB480`–`FBBFF` | `FFFF3C00`–`3C31` | `81`–`9B`, `A1`–`B5`, `C1`–`CC`, `DE` |
| 95 / 99 maps | `FBC00`–`FBFFF`, `E8000`–`EAFFF` | `FFFF3C40`–`3C4B` | `CD` `CF` `D8` `D9` |
| Launch pops | `E7800`–`E7FFF` | `FFFF3C50`–`3C6F` | `9C`–`9F` `B6` `BF` `EE`–`F0` |
| Shift controller | `E6A00`–`E77FF` | `FFFF3C70`–`3CCF` | `71`–`75` |
| Heat guard | `E6600`–`E69FF` | `FFFF3CD0`–`3CDF` | `76` `77` |
| Brap, smart flat shift | `FD400`–`FD7FF` | `FFFFAC90`–`AC99`, `ACC4`–`ACC7` | |

The code and its self-tests are in `app/` (`cutchain.py`, `livesw.py`, `multimap.py`, `lcpop.py`, `shiftctl.py`, `heatguard.py`, `fsplus.py`). `python tests/addons.py stock.bin` builds every combination and tests it.
