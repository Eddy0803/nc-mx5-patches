# Extra features

These build on the main patches. Tick them in tab 2, inside the patch they belong to. They go into the 76 calibrations there is a stock ROM of, from the first NC to the last; [calibrations.md](calibrations.md#manual-calibrations) lists them. NC Patcher only shows what your calibration can take.

> Every file is run through emulator tests before NC Patcher saves it, but that isn't the same as driving. Test one feature at a time, somewhere safe, with a datalog running.

| Feature | Needs |
|---|---|
| [Per-firing dwell cut](#per-firing-dwell-cut) | ignition cut |
| [Live switches](#live-switches) | ignition cut, rev-match, OBD live data |
| [Shift controller](#shift-controller) | nothing: it goes in with rev-match, which it runs on |
| [Drive control](#drive-control) | the shift controller |
| [Launch pops](#launch-pops) | per-firing dwell cut, OBD live data |
| [Brap and smart flat shift](#brap-and-smart-flat-shift) | per-firing dwell cut, rev-match for smart flat shift |
| [Heat guard](#heat-guard) | rev-match |
| [95 / 99 octane maps](#95--99-octane-maps) | live switches |
| [Exhaust flames](#exhaust-flames) | a car with **no catalytic converter**; rev-match and the shift controller for standing flames; per-firing dwell cut for long orange; OBD live data for the Live card |
| [Torque reserve and fast spark](#torque-reserve-and-fast-spark) | the ignition cut and the shift controller |
| [Engine care](#engine-care) | nothing (OBD live data for its log values) |
| [Fuel cutoff switch](#fuel-cutoff-switch) | OBD live data; per-firing dwell cut to cut the spark too |
| [Ghost cam](#ghost-cam) | OBD live data |
| [Radiator fan override](#radiator-fan-override) | OBD live data |
| [Temperature gauge scale](#temperature-gauge-scale) | nothing |
| [Live tuning](#live-tuning) | a tuning file on its own, with no other patch (Windows program) |
| [Injector learning](#injector-learning) | OBD live data |
| [ECU torque in the datalog](#ecu-torque-in-the-datalog) | OBD live data |
| [TC launch profile](#tc-launch-profile) | traction control |
| [Torque-demand pedal](#torque-demand-pedal) | nothing. A prototype, off by default |

**romdrop files:** most of these go in. The 95 / 99 octane maps, ghost cam, the temperature gauge scale and live tuning don't, and on some of the newest calibrations romdrop takes the place of more of them: see [romdrop.md](romdrop.md). If something you ticked can't go into your file, NC Patcher says so.

## Per-firing dwell cut
Choose **Per-firing dwell** under **Cut method** in the ignition cut's section. The plain *Dwell* method shortens the coil charge time for all cylinders together. This one decides again for every firing, so single sparks can be dropped. Brap and launch pops need it.

## Live switches
Adds a **Live switches** tab. The tab shows only what the file in the car has. With the car connected and the engine running you can:
- switch autoblip, smart flat shift and launch control on and off;
- set the launch RPM (2000 rpm or more);
- set how hard you must be braking for a downshift blip: 0-15 km/h/s, 0 = every braked downshift. It changes at once. Lower it if a blip is missing, raise it if it blips in gentle traffic braking.

The ECU remembers the choice when you switch the ignition off. A battery disconnect or a flash goes back to the settings in the file. Amber means the change waits until that feature is idle; autoblip changes when the clutch is up.

## Shift controller
One engine speed controller, after Ford's, for the upshift hold, the downshift blip and the anti-stall. It **replaces rev-match's own three** on every calibration that takes it. The on/off boxes, clutch hold delay and braking limit in its section are described in [rev-match.md](rev-match.md).
- **Upshift, clutch in:** holds the RPM of the next gear up. It only ever adds throttle: your own pedal always goes through in full.
- **Downshift, clutch in while braking hard enough:** blips to the next gear down. Never from 2nd to 1st.
- **Pulling away without throttle:** the revs rise by about 150 rpm as the clutch bites, so the engine pulls the car away without stalling. **The car can move without your foot on the accelerator.** With the brake on there is no rise.
- It works out the pedal it needs from the engine's measured load and how fast the revs change, instead of a fixed pedal per rpm of error.
- **Anti-stall standing still:** for 2 seconds after it, a hold or a blip has acted, it doesn't learn the idle, doesn't look for the clutch biting, and catches the revs only once they are really low. The idle it learns is never above the ECU's own target idle + 100 rpm.
- **Idle creep in gear (on by default):** copied from Ford's idle drive. In gear (the neutral switch), clutch up, rolling at 1-20 km/h with your foot off and the revs near idle, it fades in a little pedal (1.7 % warm, 2.5 % cold) plus more if the revs dip under the ECU's target idle (at most 5 %). The idle doesn't sag when the clutch is up and the car creeps smoothly. It fades out when you press the accelerator, go faster or the revs rise 300 above the target idle, and stops at once when the clutch goes down or you select neutral. The log's "Shift pedal asked" shows it. Calibrations whose neutral switch can't be found don't get it.
- **Flat-foot upshift (off by default):** foot flat as you press the clutch, brake off, at least 20 km/h: the throttle shuts so the revs fall to the next gear about 2-3 times faster than with the spark cut alone, and opens again just before they get there. Once per clutch press, at most 1 second. A blip after the clutch is in, or the brake on (heel and toe), never shuts it. The flat-shift ignition cut keeps working. The ECU's throttle cross-check is relaxed while it is shut, as for a blip. Try it somewhere safe first.

## Drive control
Goes in with the shift controller. Three things from a Ford Fiesta ST's ECU and one from Mazda's own later software, with their own numbers. Each can be switched off.
- **Burble:** a fast lift off the accelerator keeps the fuel on for a moment, with very late spark, so it burns into the exhaust. Then the factory fuel cut takes over. At most 0.5 s (0.25 s at 6000 rpm), at lambda 0.92 up to 3500 rpm and 1.0 from 4000. It needs a warm engine (70 °C).

  | Mode | It arms above |
  |---|---|
  | Off | never |
  | Normal | 7000 rpm and 90 % pedal |
  | Sport (to start with) | 2000 rpm and 30 % pedal |
  | Track | 3000 rpm and 30 % pedal |

- **Pedal smoothing:** Mazda's own from the last NCs (2010 on), with Mazda's numbers for your gearbox. When you press the accelerator the throttle first opens only as far as it takes to close the slack in the gearbox, shafts and diff, then the torque rises to what the pedal asks for. So the driveline doesn't clunk and shake. The full power arrives a little later (most in the low gears); the pedal never gives more than you ask for, and lifting off works at once. Clutch down or in neutral it does nothing, so blips go straight through. *Strength* sets how much: 1 = as Mazda's, lower = quicker. It takes the place of the anti-jerk of version 2.3 and older. Calibrations whose factory software already smooths the pedal don't get it.
- **Smooth fuel-cut return:** when the fuel comes back after coasting, the spark starts 10° late and comes back over 0.3 s, so the torque arrives as a ramp and not a step. Less in the higher gears.
- **Flat shift and launch spark targets:** while the ignition cut holds a flat shift, the spark goes to 25° after top dead centre. In a launch it slides there over the last 1000 rpm below the launch RPM.

The factory never lets the spark go below −13.5°. Drive control lowers that limit for the **whole engine**: to −20°, as Ford's, or to −25° while its flat shift or launch target is on (both are to start with). Taking it out puts Mazda's back. Standing still, the factory has another limit of −10°. That one stays, so a launch gets there and no later.

Late spark makes the exhaust hotter. The [heat guard](#heat-guard) counts the burble and stops it when the allowance is used up. **Check your local laws:** some places treat a deliberate burble as an illegal modification.

The mode, pedal smoothing and fuel-cut return can also be changed on the Live switches tab. The ECU keeps your choice until a battery disconnect or a file with other drive control settings. Log 61 (spark held back) and 62 (what is acting).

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

**Not for a romdrop file:** romdrop uses the same fuel and timing tables. With one open, the option is greyed out and says so in red.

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

Test plan, on private ground with a datalog of RPM, ignition advance, lambda, coolant and the flames PIDs **7A and 7B only** (7C and 7D are commands: never put them in a logger; logging 7C ends every show):
1. Warm engine, clean blue, lift-off at 4000 rpm in neutral: check the advance drops by about 35° and lambda stays near 1.00 for 2 s.
2. Standing show, clean blue: in neutral, clutch down, brake on, hold Show. Check the revs settle near 3000, and that letting go of Show, lifting the clutch or pressing the accelerator each end it at once. Then, in gear with the brake held firmly, lift the clutch slowly during a show: it must end (the revs given back) before the car pushes against the brake.
3. Only then try long orange, short presses first.

## Torque reserve and fast spark
Air is slow: the throttle and intake take 0.1-0.3 s to change the torque. The spark acts on the next firing. This uses both around the shift controller, like recent factory ECUs:
- **Pulling away** (clutch down, brake off, below 10 km/h, no accelerator): a little more air, with the spark held back so the revs stay at idle. As the clutch bites and the revs sag, the spark comes back at once. It ends when the clutch has bitten, or fades out after 8 s.
- **Upshift hold and downshift blip:** the spark brings the revs onto the target faster than the throttle alone. When the hold or blip ends, the spark comes back in step with the air left over (between 20° and 80° a second), so there is no push as the clutch comes up. *Upshift: air kept ready under the spark* is 0 (off) to start with.
- Limits: 20° held back (12° while the clutch bites), never more than 25°. Holding spark back makes the exhaust hotter, so it only does it for short times.

Log the shift controller PIDs (71-75) with 78 (spark held back) and 79 (reserve pedal) the first time.

## Engine care
Three things a modern ECU does that this one doesn't. Each has its own tick box.
- **Knock control at high revs:** the factory only pulls timing for knock up to 5250 rpm; above that the step is zero. This raises the limit (7000 rpm to start with) and limits the retard from 5500 rpm up to 5° (the factory table says 8°), because valve noise can pass for knock at high revs. The switch to the High Det maps and the fixed retard for a broken knock sensor stay as the factory has them. Log **Knock retard deg**: if it shows retard at the same revs on every pull with good fuel and safe timing, it is noise, so lower the rpm limit.
- **Full-throttle fuel trim:** at full throttle the factory doesn't use the lambda sensor. This corrects the fuel to the ECU's own target (+10 % / -5 % at most) and remembers the trim at six engine speeds between 2000 and 7000 rpm. It learns after about a second at full throttle, and not with the clutch down, during a fuel cut, while sparks are being skipped, with a cold or faulty sensor, or when the target is richer than the sensor can read (11.4:1). Changing the injector, MAF or fuel tables starts the trims at zero again. On LFGKEC, LFGMEC, LFGNEC, LFLME0, LFLMEA, LFLMEC, LFLMED, LFLNEC, LFLPE0, LFLPEA, LFLPEB, LFLPEC, LFLPED and LFLREA the memory that survives key-off is full, so there it learns from zero at every start. A trim that sits at a limit means the MAF or injector data needs fixing.
- **Smart alternator:** above 70 % pedal the charging voltage is lowered by 1.5 V (never under 13 V) for 15 s at most, then it charges normally for 30 s.

Log values: 63 (**Full-throttle fuel trim %**) and 64 (**ECU lambda aim**, the ECU's real target; the standard "Commanded lambda" stays at 1.00 at full throttle).

## Fuel cutoff switch
A switch on the Live tab that lets the engine crank without starting: for oil priming after an oil change, a compression test or checking the starter. It cuts every injector the way the factory's own fuel cuts do. With the per-firing dwell cut in the file the spark is cut too. The fuel pump keeps running.
- It only switches on with the engine stopped (under 400 rpm), and it **goes off with the ignition**. It stays on between cranks, so switch it off (or the ignition) when you are done.
- On needs two PIDs in one request, so a scan tool reading PIDs can't switch it on by accident.

## Ghost cam
A lumpy big-cam idle at a standstill: more intake cam advance, a slow spark swing and a slightly higher idle. It makes no coil or injector cuts.
- **Off until you switch it on** on the Live tab, where you also pick the chop, 1 to 5. The ECU remembers both at key-off. The five chops are set in the patch tab.
- It eases out as soon as you touch the pedal or move, and steps aside for the shift controller.
- **Bite-point idle comes with it and is always active** (set it to 0 to leave it out): while the clutch bites, under 10 km/h and with no pedal, the idle control holds 1200 rpm so the revs don't sag. **The car can move without your foot on the accelerator.** It sets the shift controller's own "revs go up by" to 0.

## Radiator fan override
A switch on the Live tab for the engine cooling fan. Off, the factory runs the fan as normal. On, it runs at the step you pick (1-3), and the factory can still go higher, never lower. The ECU remembers the switch at key-off, so switch it off when you are done.

## Temperature gauge scale
The factory needle hardly moves between about 69 and 110 °C. With this it moves evenly from the bottom temperature to the top one (50 and 127 °C to start with), so you can see the engine getting hotter.
- Only the dash changes. The ECU still uses the real temperature for the fan, fuel and spark, and OBD still reports it. Anything else that reads the temperature from CAN `0x420` sees the changed value.
- A warm engine still puts the needle near the middle, but now it goes up and down as the temperature does and the fan comes on. Learn how far it moves on a normal drive before you go by it.
- **The patch tab only turns it on or off.** Tick it, save, then set the numbers in **Edit tables**, under *Instrument Cluster - Temperature Gauge*. The top row is the needle position, 0 (bottom) to 17 (top), and is fixed. Below it you set the coolant temperature for each position. The temperatures must rise from left to right.
- Saving the patches again keeps your numbers. Unticking it brings the factory needle back, and your numbers are gone.
- NC Patcher tells you when saving the patches if the needle would stand lower than the factory's above 100 °C, because overheating is then harder to see.
- The dash's own needle positions are from romdrop's definitions, which use the same ones for every calibration.

## Live tuning
Change three tables while the engine runs: **VCT Target**, **Spark Target (High Fuel Demand, Low Det)** and the **full-throttle Fuel Target (Low Det)**. It is a **tuning file of its own**: ticking it unticks every other patch. Use it to find your values, then put them in your normal file.
1. Tick **Live tuning** in the patch tab, set the limits, save and flash the file.
2. Connect in tab 1. In **3. Edit tables**, open a table under "Live tuning parameters" and tick **Live**. Every edit goes to the car, and the cell the ECU is using is outlined.
3. **Save edited file** keeps your values. The car goes back to the flashed tables at every key-off; NC Patcher notices it and offers to send your values again. Flash the saved file to keep them in the car.

- The ECU checks every value against the limits you set and refuses the rest. **Inside those limits you can still damage an engine:** watch knock retard and lambda, and change a little at a time.
- When it hears knock the ECU can switch to its High Det tables. Live changes to spark and fuel do nothing there.
- Have a second person drive or use a dyno. Don't edit tables while driving.

## Injector learning
For new injectors. While you drive in closed loop, the ECU learns how far the injector flow (IPW Base) and dead time (Injector Battery Offset) are off. It learns from how the fuel trims change with the pulse width. NC Patcher reads what it learned over OBD, with the engine running or not, and writes corrected values into your file. It learns only when warm (70 °C), between 800 and 5000 rpm, at 12-15.5 V: ten samples a second, and it needs 5 to 10 minutes of mixed driving before it offers a change. It is best read with the key on and the engine off. The ECU never makes a pulse shorter than the file's minimum (IPW Min), so nothing is learned from pulses held there: with big injectors, lower IPW Min if idle stays rich. In files saved with 2.2.1 or older it never learned anything, and 2.3 read injectors as smaller than they are (too much fuel): save and flash the file again before you use it. NC Patcher refuses what those versions learned. A fuelling error that is the same at every pulse width (MAF scaling after an intake change, too) lands in IPW Base.

## ECU torque in the datalog
Three more OBD PIDs for the datalogger: E9 the engine torque the ECU calculates, EA the torque limit (DSC, traction control), EB the torque-demand pedal's target. It only adds answers. Tab 4 can put logged torque on an rpm × load map (**Torque map**), next to what the ECU calculates.

## TC launch profile
For the first seconds after a launch-control launch, the slip traction control allows follows a curve against time, instead of the fixed slip settings. Early on the tyres can be allowed more slip, then it tapers back to the normal TC settings. TC's own limits are unchanged. A bad table makes it go back to the normal TC values, never to a lower slip target.

## Torque-demand pedal
**A prototype, off by default.** The pedal asks for torque (a Nm table against pedal and rpm) instead of a throttle angle. It uses the factory torque model and torque limit, so DSC and traction control still work underneath. Log E9 and EA to see the engine torque and the torque limit in Nm.

## Also in NC Patcher
- **Remove the patches I untick** (tab 2, next to Save): unticking a patch takes it out of the file. Switch the box off to leave unticked patches as they are. With **nothing ticked**, saving always takes every patch out (even with the box off): you get the factory code back, with romdrop and your table edits kept.
- **Virtual dyno** (tab 4): works out torque and power from a full-throttle pull in one gear. The shape is good. The level depends on the weight, drag and losses you type in. The gearing comes from the file open in tab 2. Without the pedal in the log it takes 85 % throttle as wide open.
- **More adapters:** OBDX Pro over WiFi or Bluetooth, and ELM327-compatible adapters over USB or Bluetooth. They read, flash and log too, but more slowly.

## Addresses
These are LFJ1EE's. The other calibrations use the same places, except where their factory software is in the way: `patches/<cal>/addresses.json` has those (`extras`). `moved` there lists blocks as [usual address, real address, length]: 28 newer calibrations have most of `E3800`–`E7FFF` and RAM `FFFF3C00`–`3E9F` somewhere else ([placing.py](../scripts/placing.py)).

| Feature | Flash | RAM | OBD PIDs (mode $01) |
|---|---|---|---|
| Per-firing dwell cut | `FB400`–`FB47F` (`E3C00`–`E3C7F` on calibrations with factory data at `FB400`) | `FFFFACF2` | |
| Live switches | `FB480`–`FBBFF` (`F3000`–`F377F` in a romdrop file) | `FFFF3C00`–`3C31` | `81`–`9B`, `A1`–`B5`, `C1`–`CC`, `DE` |
| 95 / 99 maps | `FBC00`–`FBFFF`, `E8000`–`EAFFF` | `FFFF3C40`–`3C4B` | `CD` `CF` `D8` `D9` |
| Launch pops | `E7800`–`E7FFF` | `FFFF3C50`–`3C6F` | `9C`–`9F` `B6` `BF` `EE`–`F0` |
| Shift controller | `E6A00`–`E77FF`, `E3800`–`E3BFF` (flat-foot upshift), `E3C80`–`E3FFF` (idle creep) | `FFFF3C70`–`3CCF`, `FFFF3DF8`–`3DFF` | `71`–`75` |
| Drive control | `E4000`–`E4FFF` | `FFFF3D40`–`3D9F` | `61`–`6E` (`63` `64` are engine care's) |
| Pedal smoothing (drive control) | `EC000`–`ED1FF` | `FFFF3EA0`–`3EDF` | |
| Heat guard | `E6600`–`E69FF` | `FFFF3CD0`–`3CDF` | `76` `77` |
| Brap, smart flat shift | `FD400`–`FD7FF` | `FFFFAC90`–`AC99` | |
| Exhaust flames | `E5000`–`E5BFF` | `FFFF3D00`–`3D3F` | `7A`–`7D` |
| Torque reserve and fast spark | `E5C00`–`E65FF` | `FFFF3CE0`–`3CFF` | `78` `79` |
| Engine care | `E2000`–`E27FF` | `FFFF3E00`–`3E3F` | `63` `64` |
| Fuel cutoff switch | `E3400`–`E37FF` | `FFFFAC80`–`AC85` | `6F` `70` `7E` |
| Ghost cam | `E2C00`–`E33FF` | `FFFF3DA0`–`3DE3` | `DB` `DC` |
| Radiator fan override | `E2800`–`E2BFF` | `FFFF3DE8`–`3DF7` | `7F` |
| Temperature gauge scale | `E1000`–`E13FF`, or `F1000`–`F13FF` where the factory uses that | | |
| Live tuning (its own file) | `FB400`–`FBFFF` | `FFFF1800`–`1FF3`, `FFFFAC40`–`AC6F` | `B7`–`BE` `CE` `D0`–`D7` `DA`–`DD` `DF` |
| Injector learning | `FB000`–`FB3FF` | `FFFFAC9F`, `FFFF3E40`–`3E9B` | `EC` `ED` |
| ECU torque in the datalog | `FD020`–`FD0EF` | | `E9`–`EB` |
| TC launch profile | `FCC00`–`FCFFF` | `FFFFAC9A`–`AC9D`, `ACF4`–`ACFF` | |
| Torque-demand pedal | `FCB00`–`FCBFF`, `FDE00`–`FDFFF` | `FFFFAC9E`, `ACE4`–`ACE7` | |

The code and its self-tests are in `app/` (`cutchain.py`, `livesw.py`, `multimap.py`, `lcpop.py`, `shiftctl.py`, `drivectl.py`, `pedalsm.py`, `heatguard.py`, `fsplus.py`, `flames.py`, `sparkres.py`, `enginecare.py`, `tempgauge.py`, `ghostcam.py`, `fanctl.py`, `livetune.py`, `crankcut.py`, `injlearn.py`, `tqlog.py`, `tqmap.py`, `tcprof.py`, `tqdemand.py`). `python tests/addons.py stock.bin` builds every combination and tests it; `python tests/addons_extra.py stock.bin` does the same for the extras after them.
