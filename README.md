# NC MX-5 ECU Patches

> [!WARNING]
> **Disclaimer:** Any changes made to your ECU or vehicle using these patches are the sole responsibility of the user. These patches were made with the assistance of Claude Code and Cursor. While I have checked their work with my own knowledge of previous years ECU tuning other platforms, their results may not always be perfect. 

**Ignition-cut limiter · launch control · flat shift · Ford-style shift controller and burble · traction control · 95 / 99 maps · live switches · table editor · datalogger · ECU reader and flasher** for the 2006–2015 Mazda MX-5 (NC).

Extra ECU features for the manual NC, of the kind newer cars and aftermarket ECUs have. They patch the factory ECU software directly, so they work on a **stock** ROM. **NC Patcher**, for Windows and Android, does the whole job: read the ECU, tick what you want, edit the tables, flash and datalog.

## The patches
NC Patcher groups everything into six patches. Tick one and it ticks its main options; each option can also be switched on or off by itself.

### 1. Drivability, Launch Control and Multimap
| Option | What it does | For |
|---|---|---|
| **[Ignition-cut rev limiter](docs/ignition-cut.md)** | Holds the rev limit by cutting **spark** instead of fuel, with adjustable hysteresis. Optional: a lower limit when the coolant gets too hot | all 85 |
| **[Launch control](docs/ignition-cut.md)** | Clutch in while stopped: holds a set launch RPM | all 85 |
| **[Flat-foot shift](docs/ignition-cut.md)** | Clutch in at full throttle while moving: holds a set RPM, with no fuel cut | all 85 |
| **[OBD live data](docs/obd-live-data.md)** | The ECU also answers with the four wheel speeds, the clutch and brake switches and what every patch is doing | 76 confirmed |
| **[Shift controller](docs/extras.md#shift-controller)** | One controller after Ford's: downshift blip, upshift hold, anti-stall and idle creep in gear | 76 |
| **[Drive control](docs/extras.md#drive-control)** | Ford burble (Normal / Sport / Track), Mazda's later pedal smoothing, smooth fuel-cut return | 76 |
| **[Launch pops, brap, smart flat shift](docs/extras.md#launch-pops)** | Skipped and late sparks at launch, one "brap" per flat shift, and a flat shift RPM that follows the next gear | 76 |
| **[Heat guard](docs/extras.md#heat-guard)** | A shared time allowance for everything that heats the exhaust | 76 |
| **[Torque reserve and fast spark](docs/extras.md#torque-reserve-and-fast-spark)** | Uses the spark to steady the revs while pulling away and changing gear | 76 |
| **[Live switches](docs/extras.md#live-switches)** | Autoblip, launch RPM and more, changed while driving | 76 |
| **[95 / 99 octane maps](docs/extras.md#95--99-octane-maps)** | Two sets of fuel and timing tables in one file | 76 |
| **[Engine care](docs/extras.md#engine-care)** | Knock control above 5250 rpm, full-throttle fuel trim, smart alternator | 76 |

### 2. Traction control
Compares each rear wheel with the front on its side. When a rear spins more than allowed it holds the slip at the limit, gentlest first: timing retard, then throttle, then spark cuts. All 85 calibrations; needs the ignition cut. See [docs/traction-control.md](docs/traction-control.md). 76 calibrations also have a [launch profile](docs/extras.md#tc-launch-profile) and a [torque-demand pedal](docs/extras.md#torque-demand-pedal) prototype.

### 3. Live tab extras and datalog values
76 calibrations.
- **[Ghost cam](docs/extras.md#ghost-cam):** a lumpy big-cam idle at a standstill, five levels.
- **[Radiator fan override](docs/extras.md#radiator-fan-override):** run the fan at step 1–3.
- **[Fuel cutoff switch](docs/extras.md#fuel-cutoff-switch):** crank without starting.
- **[ECU torque in the datalog](docs/extras.md#ecu-torque-in-the-datalog).**

### 4. Exhaust flames
Clean blue or long orange, on lift-off or standing. **Only for a car with no catalytic converter.** 76 calibrations. See [docs/extras.md](docs/extras.md#exhaust-flames).

### 5. Injector learning
The ECU learns the flow and dead time of new injectors while you drive. 76 calibrations. See [docs/extras.md](docs/extras.md#injector-learning).

### 6. Temperature gauge scale
The dash needle moves evenly with the coolant temperature, instead of standing still from about 69 to 110 °C. 76 calibrations. See [docs/extras.md](docs/extras.md#temperature-gauge-scale).

**[Live tuning](docs/extras.md#live-tuning)** (76 calibrations, Windows) is a tuning file of its own: change cam timing, spark and full-throttle fuel while the engine runs.

## Download the app
Get it from **[Releases](https://github.com/Eddy0803/nc-mx5-patches/releases)**. *Version 2.4 is a beta.*

| | Windows | Android |
|---|---|---|
| **File** | `NCPatcher.exe`, nothing to install | `NCPatcher-<version>.apk` (Android 8 or later, 64-bit) |
| **Connects through** | any J2534 interface (Tactrix OpenPort 2.0, OBDX, ...), an OBDX Pro over WiFi or Bluetooth, or an ELM327 adapter | an OBDX Pro over WiFi or Bluetooth, or a USB ELM327 cable |

- **Check my car:** a guided check finds your clutch and brake switches.
- **Patch my ECU file:** open your file, tick the features and save a patched copy. Every file is run through emulator tests before it is saved.
- **Edit tables:** the factory tables and the patch tables, with compare, copy and paste.
- **Datalog:** gauges, charts, histograms and math channels. Standard OBD-II, Mazda's own values (knock retard, cam timing, injector pulse width, ...), misfire counts, wheel speeds and patch states.
- **Live:** switches and sliders for what the file in your car has.
- **Flash:** reads the whole ECU and flashes your file, only the blocks that changed or all of them, then checks every block. For the early ECUs (NC1) and the later ones (NC2 / NC3, from about 2009); version 2.3 and older can only flash the early ones. The boot loader is never written, so a flash that stops halfway can be repeated.

Both apps tell you when a newer version is out and update themselves when you say so. The full guide is [docs/app.md](docs/app.md).

## Supported calibrations
**85 manual-gearbox calibrations, ready to use.** 76 of them get every patch, from the first NC to the last. The other 9 get the ignition cut and traction control: there is no stock ROM of those to find the rest in. [docs/calibrations.md](docs/calibrations.md) lists them. On calibrations other than LFJ1EE, check the clutch and brake addresses on your car (NC Patcher tab 1) and test carefully. Automatics aren't supported.

A calibration that isn't in the list can still be ported:
- **`tools/port.py`** does it automatically from your stock ROM: it finds every address, builds and tests the patches, and writes a report. See [docs/porting.md](docs/porting.md).
- [docs/porting-with-claude.md](docs/porting-with-claude.md) walks you through doing it step by step with Claude Code, for when `port.py` stops or you want to check its work.

## Read this first

### **You use these patches entirely at your own risk, with no warranty of any kind.**

- **This modifies your engine computer.** A mistake can stop the car running, damage the engine or catalytic converter, or make it behave unexpectedly.
- **Some features open the throttle without your foot on the pedal** (the downshift blip, upshift hold, anti-stall, idle creep, ghost cam). With the anti-stall or ghost cam's bite-point idle **the car can move by itself as the clutch bites.** The limits are explained in [rev-match.md](docs/rev-match.md#safety-limits-and-why-theyre-set-where-they-are).
- **Keep a copy of your original ECU read** somewhere safe.
- **Test every feature yourself,** one at a time, in a safe place, with a datalog, before relying on it.
- **Exhaust heat:** ignition cuts, launch pops, brap and the burble send heat and unburnt fuel into the exhaust and the catalytic converter. Keep time on the limiter, launches and flat shifts short, and leave the heat guard on.
- Check your local laws on ECU modifications, noise and emissions.

## What you need
- An NC MX-5 manual with one of the [supported calibrations](docs/calibrations.md).
- NC Patcher, and one of the adapters above.
- A battery charger while flashing.

## Quick start
1. **Read your ECU** in the Flash tab and keep that file somewhere safe.
2. **Check my car** finds the clutch and brake switches.
3. **Patch my ECU file:** open the read, tick what you want and save.
4. **Flash** it: engine off, ignition on, charger connected. Use **Full Flash** the first time.
5. Test one feature at a time with a datalog running.

You can also use the scripts and NC Flash or EcuFlash: see [docs/installing.md](docs/installing.md). They need Python 3.8 or newer, and `tools/dis.py` also needs `capstone`.

**Using romdrop too?** The patches and most extras go into a romdrop file. The 95 / 99 octane maps, ghost cam, the temperature gauge scale and live tuning don't. See [docs/romdrop.md](docs/romdrop.md).

## Docs
- [NC Patcher app](docs/app.md)
- [Datalogger guide: channels, gauges, charts, histograms, math channels](docs/datalogger.md)
- [Supported calibrations](docs/calibrations.md)
- [Ignition-cut limiter, launch control and flat-foot shift](docs/ignition-cut.md)
- [Traction control](docs/traction-control.md)
- [Extras: shift controller, drive control, launch pops, live switches, engine care and the rest](docs/extras.md)
- [Rev-match: settings, gearing and safety limits](docs/rev-match.md)
- [OBD live data (wheel speeds and patch states while driving)](docs/obd-live-data.md)
- [Installing with the scripts, step by step](docs/installing.md)
- [Seeing and changing the settings in NC Flash / EcuFlash](docs/ncflash-ecuflash.md)
- [Using the patches with romdrop](docs/romdrop.md)
- [Porting to your ECU automatically (tools/port.py)](docs/porting.md)
- [Porting to your ECU with Claude, step by step](docs/porting-with-claude.md)
- [Overrun crackle (withdrawn)](docs/overrun.md)

## Repo layout
| Folder | Contents |
|---|---|
| `app/` | The NC Patcher Windows app and the extra features, one file each. The Flash tab's code and the Android app are not in this repository |
| `patches/<cal>/` | `addresses.json`, the port report and the table definitions of each calibration. LFJ1EE has its ignition cut as a `.patch` file |
| `scripts/` | The main patches: `build_igncut.py`, `build_revmatch.py`, `build_tc.py` and `build_obdpid.py` show exactly how each is assembled (`sh_asm.py` is the tiny assembler they use). `apply_patch.py` applies or removes a `.patch` file, `upgrade_igncut.py` installs the ignition cut or changes its settings. `layout.py` is the map of where every patch lives. `build_overrun.py` and `build_rotidle.py` are withdrawn features, kept to take them out of older files and for the code other patches share |
| `ncflash/` | Table definitions for NC Flash / EcuFlash |
| `tests/` | `run_all.py <rom.bin> ...` installs every patch the calibration supports (in memory) and runs every emulator on it. `factory_code.py` runs the factory's own code around some patches. `addons.py` and `addons_extra.py` do the same for the extras. They share one SH-2E emulator, `sh2emu.py`, and run the patch code from your ROM |
| `tools/` | `port.py` (ports the patches to another calibration), `add_definitions.py` (makes the new tables show up in NC Flash / EcuFlash), `make_update.py` (the signed update list of a release), disassembler, checksum checker, and a gear-ratio calculator from datalogs |

## Support
If you'd like to offer support, it can be done at [ko-fi.com/eddy0803](https://ko-fi.com/eddy0803). No payment is required to use these patches or to get support with them.

## Licence
All rights reserved: free to use, not to copy, change, take apart or sell. See [LICENSE](LICENSE); other people's parts are in [NOTICE.md](NOTICE.md). Releases up to 1.2.2 beta stay under the GPL-3.0 they were published with. Mazda's ECU software, NC Flash and EcuFlash belong to their respective owners.
