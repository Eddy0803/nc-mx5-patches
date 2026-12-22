# NC MX-5 ECU Patches

> [!WARNING]
> **Disclaimer:** Any changes made to your ECU or vehicle using these patches are the sole responsibility of the user. These patches were made with the assistance of Claude Code and Cursor. While I have checked their work with my own knowledge of previous years ECU tuning other platforms, their results may not always be perfect. 

**Ignition-cut limiter · launch control · flat shift · rev-match · Ford burble · traction control · OBD live data · table editor · datalogger** for the 2006–2015 Mazda MX-5 (NC).

Extra ECU features for the 2006–2015 Mazda MX-5 (NC) manual, of the kind newer cars and aftermarket ECUs have. They patch the factory ECU software directly, so they work on a **stock** ROM. Everything is set with tables in NC Flash or EcuFlash.

| Patch | Feature | What it does |
|---|---|---|
| **Ignition cut** | **Ignition-cut rev limiter** | Holds the rev limit by cutting **spark** instead of fuel (by shortening the coil charge time, plus a timing retard), with adjustable hysteresis (how far the revs drop before the sparks come back) |
| | **Launch control** | Clutch in while stopped: holds a set launch RPM on the ignition cut |
| | **Flat-foot shift** | Clutch in while moving at full throttle: holds a fixed RPM on the ignition cut, with no fuel cut |
| | **Overheat protection** | Optional: lowers the rev limit (and launch / flat-shift points) when the coolant gets too hot |
| **Rev-match** | **Downshift rev-match** | Clutch + brake: the ECU blips the throttle and holds the RPM the next gear down needs. Done by the shift controller (Ford logic) since 19 Dec 2026: NC Patcher offers rev-match only together with it, on the 44 calibrations that take it |
| | **Upshift hold** ("dashpot") | Clutch without brake: holds the next gear up's RPM so the revs don't drop too far |
| | **On/off switch** | Stopped, clutch down, 3 brake taps: turns downshift rev-match on or off without remapping (the revs confirm it) |
| | **Clutch hold delay** | Downshift rev-match and upshift hold wait until the clutch has been down for a set time (NC Patcher slider 50–400 ms; NC Flash 0–500 ms), so the throttle doesn't open while the clutch is still biting |
| | **Anti-stall** | Adds a little throttle if the revs dip below a set RPM at low speed |
| | **Clutch-slip protection** | Dropped (19 Dec 2026): saving switches it off in a file that has it |
| **Overrun crackle** | **Withdrawn** | Replaced by drive control's Ford burble (see Extras). Saving a file that still has the old crackle takes it out. Calibrations that can't take drive control have no burble |
| **Traction control** | **Wheel-slip traction control** | Compares each rear wheel with the front on its side (the ABS unit's wheel speeds over CAN); when a rear spins more than allowed, a closed-loop PID holds the slip at the limit in stages, gentlest first (timing retard, then throttle closing, then spark cuts) and releases as soon as grip returns. Needs the ignition cut |
| **OBD live data** | **Wheel speeds and patch states over OBD-II** | The ECU also answers extra OBD-II PIDs with the four wheel speeds, the clutch and brake switches, throttle added by the patches, and every patch's live state (auto-blip allowed and deceleration, rev-match gear, TC level and cuts, overrun on/armed, ignition-cut mode and cut RPM), so NC Patcher, an OpenPort's SD-card logging or any OBD app can log them with the engine running. Only adds answers |
| **Extras** | **Shift controller, drive control (Ford burble, anti-jerk, fuel-cut return), launch pops, brap, smart flat shift, heat guard, exhaust flames (full decat only); live switches, 95 / 99 octane maps, torque reserve and fast spark, fuel cutoff switch, injector learning, ECU torque PIDs, TC launch profile and a torque-demand pedal prototype (LFJ1EE only)** | LFJ1EE and 43 other calibrations. See [docs/extras.md](docs/extras.md) |

## Download the app
**NC Patcher** for Windows does it all in one place, through any J2534 interface (Tactrix OpenPort 2.0, OBDX, ...), an OBDX Pro over WiFi or Bluetooth, or an ELM327 adapter:
- **1. Check my car:** a guided check finds your clutch and brake switches.
- **2. Patch my ECU file:** drag in your ECU file, tick the features and save a patched file.
- **3. Edit tables:** every table from your NC Flash definition, plus the patch tables, edited in the same file.
- **4. Datalog:** a scan-tool style dashboard with the engine running: tick the channels to log, gauges, average histograms (e.g. timing by RPM and load), chart panes and your own math channels, then review the log with a cursor. Standard OBD-II and Mazda's own values (knock retard, cam timing, injector pulse width, ...) and misfire counts per cylinder on any NC ECU that reports them, plus wheel speeds and patch states with the OBD live data patch. It also writes a `logcfg.txt` for the OpenPort 2.0's own microSD-card logging.
- **Flash:** reads the whole ECU and flashes your file, only the blocks that changed or all of them, then checks every block.

 It recognises 85 manual calibrations out of the box, and shows and lets you edit the clutch, brake and TCS addresses the patches are built with. Download `NCPatcher.exe` from **Releases**, and see [docs/app.md](docs/app.md). There is also an **Android app** (`NCPatcher-<version>.apk` in the same release) that reads, patches, flashes and datalogs from a phone through an OBDX Pro (WiFi / Bluetooth) or a USB ELM327 cable. Both apps tell you when a newer version is out and update themselves when you say so. From 2.0 the patch tab has five patches, each with its options inside: **Drivability, Launch Control and Multimap** (ignition-cut rev limiter, launch control and flat shift, the Ford-style shift controller, launch pops, drive control, torque reserve, OBD live data, live switches, 95 / 99 maps, engine care), **Traction control**, **Live tab extras and datalog values**, **Exhaust flames** and **Injector learning**. *Version 2.1 is a beta.*

**Supported calibrations: 85 manual-gearbox calibrations, ready to use.** NC Patcher recognises your stock file and patches it with no porting needed: see [docs/calibrations.md](docs/calibrations.md) for the list (all 85 manuals get ignition cut, rev-match, overrun and traction control). On calibrations other than LFJ1EE, check the clutch and brake addresses on your car (NC Patcher tab 1) and test carefully. Automatics aren't supported.

A calibration that isn't in the list can still be ported:
- **`tools/port.py`** does it automatically from your stock ROM: it finds every address, builds and tests the patches, and writes a report. See [docs/porting.md](docs/porting.md).
- [docs/porting-with-claude.md](docs/porting-with-claude.md) walks you through doing it step by step with Claude Code, for when `port.py` stops or you want to check its work.

## Read this first

### **You use these patches entirely at your own risk, with no warranty of any kind.**

- **This modifies your engine computer.** A mistake can stop the car running, damage the engine or catalytic converter, or make it behave unexpectedly. Rev-match opens the throttle without your foot on the pedal (that's the point). It's fenced in by hard limits in the code (at most 40% throttle, 3.3 s per clutch press, your foot always wins), explained in [rev-match.md](docs/rev-match.md#safety-limits-and-why-theyre-set-where-they-are).
- **Keep a copy of your original ECU read** somewhere safe.
- **Tested on one car** (LFJ1EE, 5-speed). Test every feature yourself, in a safe place, with a datalog, before relying on it.
- **Exhaust heat:** ignition cut sends unburnt fuel into a hot exhaust, and overrun crackle burns fuel in the manifold. Keep time on the limiter, launches, flat shifts and overrun bursts short.
- Check your local laws on ECU modifications and emissions.

## What you need
- An NC MX-5 manual with one of the [supported calibrations](docs/calibrations.md), and a read of its ECU.
- **NC Flash**, or another flashing tool that recalculates the ROM checksums.
- **Python 3.8 or newer.** `tools/dis.py` also needs `capstone`.

## Quick start
Full instructions: [docs/installing.md](docs/installing.md).

```
python scripts/apply_patch.py stock.bin patches/lfj1ee/lfj1ee_igncut.patch
python scripts/upgrade_igncut.py "stock - igncut.bin" LAUNCH=4500 FS=5300 OHEN=1
python scripts/build_tc.py "stock - igncut - igncut.bin" EN=1   # traction control (optional; no .patch file)
python tools/add_definitions.py "%APPDATA%\NCFlash\metadata\lfj1ee.xml"   # makes the new tables show up in NC Flash
# then reopen NC Flash, check the tables, Save ROM As, and do a Full Flash
```

**Using romdrop too?** On LFJ1EE the patches work alongside romdrop's patch (NC Patcher 0.9.24 or later). Apply romdrop first, and use only one launch control and one flat shift. See [docs/romdrop.md](docs/romdrop.md).

The patches are independent: use any of them, in any order (traction control needs the ignition cut). `apply_patch.py` never changes its input file. Run it on a ROM that already has the patch and it removes it. It refuses to touch a ROM whose patch sites don't hold exactly the factory code or exactly this patch.

## Docs
- [NC Patcher app](docs/app.md)
- [Datalogger guide: channels, gauges, charts, histograms, math channels](docs/datalogger.md)
- [Supported calibrations](docs/calibrations.md)
- [Installing, step by step](docs/installing.md)
- [Seeing and changing the settings in NC Flash / EcuFlash](docs/ncflash-ecuflash.md)
- [Ignition-cut limiter, launch control and flat-foot shift](docs/ignition-cut.md)
- [Downshift rev-match, upshift hold and anti-stall](docs/rev-match.md)
- [Timed overrun crackle (withdrawn)](docs/overrun.md)
- [Traction control](docs/traction-control.md)
- [Extra features, virtual dyno, more adapters](docs/extras.md)
- [OBD live data (wheel speeds and patch states while driving)](docs/obd-live-data.md)
- [Using the patches with romdrop](docs/romdrop.md)
- [Porting to your ECU automatically (tools/port.py)](docs/porting.md)
- [Porting to your ECU with Claude, step by step](docs/porting-with-claude.md)

## Repo layout
| Folder | Contents |
|---|---|
| `patches/<cal>/` | Patch files: 1 MB each, a 6-byte calibration ID, then an XOR delta against the stock ROM. Ported calibrations also have `addresses.json` and `PORT_REPORT.md`. |
| `scripts/` | `apply_patch.py` applies or removes a patch. `upgrade_igncut.py` installs the ignition cut or changes its settings and keeps your values (rev-match and the overrun crackle are no longer separate patches: NC Patcher builds the shift controller). `build_tc.py` installs, updates or removes traction control, `build_rotidle.py` holds the per-cylinder COP coil hook that the ignition cut and TC cut with, and `build_obdpid.py` the OBD live data PIDs. `build_*.py` show exactly how each patch is assembled (`sh_asm.py` is the tiny assembler they use). `layout.py` is the map of where every patch lives (flash, RAM, and the addresses one patch uses to reach another); the other scripts take their addresses from it. |
| `app/` | The NC Patcher Windows app (GUI, J2534, build script) |
| `ncflash/` | Table definitions for NC Flash / EcuFlash |
| `tests/` | `run_all.py <rom.bin> ...` installs every patch the calibration supports (in memory) and runs every emulator on it. They share one SH-2E emulator, `sh2emu.py`, and run the patch code from your ROM: `igncut_emu.py`, `revemu.py` (includes closed-loop downshift, upshift and stall simulations), `overrun_emu.py`, `rotidle_emu.py` (the COP coil hook; synthetic ROM, no stock dump needed), `tc_emu.py` (includes a closed-loop wheelspin simulation) and `obdpid_emu.py` |
| `tools/` | `port.py` (ports the patches to another calibration), `add_definitions.py` (makes the new tables show up in NC Flash / EcuFlash), disassembler, checksum checker, and a gear-ratio calculator from datalogs |

## Support
If you'd like to offer support, it can be done at [ko-fi.com/eddy0803](https://ko-fi.com/eddy0803). No payment is required to use these patches or to get support with them.

## Licence
All rights reserved: free to use, not to copy, change, take apart or sell. See [LICENSE](LICENSE); other people's parts are in [NOTICE.md](NOTICE.md). Releases up to 1.2.2 beta stay under the GPL-3.0 they were published with. Mazda's ECU software, NC Flash and EcuFlash belong to their respective owners.
