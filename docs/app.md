# NC Patcher (Windows app)

A point-and-click way to use everything in this repo: open your ECU file, choose the features, save a patched file and flash it. It knows 85 manual calibrations out of the box (see [calibrations.md](calibrations.md)) and can find the pedal switch addresses on your car, with a guide for the first run.

The tabs are **1. Check my car**, **2. Patch my ECU file**, **3. Edit tables**, **4. Datalog**, **Live switches** and **Flash**. **Report a problem** and **Request a feature** are at the top. It works with any J2534 interface (Tactrix OpenPort 2.0, OBDX, ...), an OBDX Pro over WiFi or Bluetooth, or an ELM327 adapter. It writes to the ECU only from the **Flash** tab, and changes values in the running ECU only through **Live switches** and live tuning, if your file has them.

There is also an [Android app](#android-app).

**Version 2.4 is a beta.** Patching gives exactly the same results as the scripts, and every file is run through emulator tests before it is saved.

## Download and run
1. Go to the repo's **Releases** page and download `NCPatcher.exe` from the latest release.
2. Put it anywhere and double-click it. Nothing is installed.
   - **Windows SmartScreen** may warn that the app is unrecognised, because it isn't code-signed. Click **More info → Run anyway** if you trust the download. You can check it against the SHA-256 checksum listed on the release.
   - **Opening your ECU file:** drag it from Explorer and drop it **anywhere on the window** (it opens in tab 2), drop it onto **NCPatcher.exe's icon**, or click the drop box in tab 2 to browse. Windows normally blocks drops into programs run as administrator; NC Patcher tells Windows to let them through, but it's simplest not to run it as administrator.

## Updates
NC Patcher checks GitHub for a newer version when it starts (the strip above the bottom bar: **Check for updates**, and a tick box to switch the check at start off). When there is one, the strip says so; **Update** downloads it, checks it against the signed update list of the release, swaps the exe and restarts. **Later** leaves it for next time. It never updates while connected to the car: disconnect first. If NC Patcher sits in a folder it can't write to, the download page opens instead.

The Android app does the same from its **Car** tab (**Updates**): it downloads the new APK and Android's own installer asks you to confirm. The first time, Android asks you to allow NC Patcher to install apps.

**Requirements:** Windows 10 or 11. To connect to the car: a J2534 interface with its **32-bit** driver installed (OBDX Pro, Tactrix OpenPort 2.0 and most others install one), an OBDX Pro over WiFi or Bluetooth, or an ELM327 adapter (vLinker, OBDLink, ...) on a USB cable or paired over Bluetooth.

## Report a problem / Request a feature
Two buttons at the top right of the window, on every tab. They open a short form that goes to the project, so problems can be fixed and ideas considered:
- **Choose** *Report a problem* or *Request a feature*, then give it a **title** and a **description**.
- **Contact (optional):** only if you'd like a reply, e.g. a GitHub or forum username. It's sent exactly as you type it.
- **Include basic details** (on by default): the app and Windows version, the calibration of the file in tab 2 and its gearbox, which patches are ticked, and whether a car is connected.
- **Include the app's log** (on by default for problems): what the app has logged this session.

**What's sent, and what isn't:**
- The window shows **exactly** what will be sent, and **nothing is sent until you press Submit** (and confirm).
- **It never contains ROM data or file contents.**
- **Paths and file names are removed:** ECU file names often include names, plates or car details. The names of every file opened or saved in the session are replaced with `<file>`, any path with `<path>`, and your Windows user name is hidden. That applies to the log, the details and your own description.
- It goes to the project's Google Form. **Save to file...** keeps a copy instead (or as well), for example to post as a GitHub issue.

## Tab 1: Check my car
**Start here.** The patches need to know which RAM bytes your ECU uses for the **clutch and brake switches**. This tab finds them on your car, step by step. **This tab only reads.**

The first time you open the app, a **guide** at the top of this tab walks you through it. It shows one instruction at a time and highlights the button to press:
1. **Plug in your interface,** ignition ON, engine OFF. Choose the interface in the bar at the bottom of the window and click **Connect**. An ELM327 is listed as **ELM327 - USB (COM...)** or **ELM327 - Bluetooth (COM...)**. If a USB one is missing, install its driver. The app identifies the ECU by reading its calibration ID.
2. Feet off the pedals: **1. No pedals pressed**.
3. **Hold the brake** down: **2. HOLD the brake**.
4. Let go: **3. No pedals again**.
5. **Hold the clutch** down: **4. HOLD the clutch**.
6. Let go and click **Analyse**.
7. Check the result and click **Use these addresses**.

**What happens next:**
- **They're remembered** for that calibration (in `%APPDATA%\NCPatcher\settings.json`).
- **Tab 2** fills them into its **ECU addresses** box and builds the patches with them.
- **The guide then takes you on** to tab 2. For a calibration NC Patcher doesn't know, it points you to `tools/port.py` instead.
- **Next start:** the app opens on tab 2, and this tab shows what was checked. Run the steps again whenever you like.

**No interface?** **Skip - no interface** goes straight to tab 2. The patches then use the usual addresses for your calibration, and tab 2 shows that they weren't checked on your car.

**How it picks:**
- It lists the bytes that changed only with each pedal, ignoring any that change on their own between the two no-pedal captures.
- **Supported calibrations:** if the calibration's usual address is among the best candidates, that one is used, and it's reported as confirmed. If it isn't, the best candidate is used and you're told it's **not the usual address**, so you can capture again if in doubt.
- **Ranking:** loading this car's ECU file in tab 2 first (optional) ranks first the bytes the ECU's code actually reads. On a real LFJ1EE capture this put the true brake and clutch bytes at the top of about 650 changing bytes.

**The TCS button box** was for the overrun crackle's sport mode, which is withdrawn. You can skip it.

**To see that the addresses respond while you drive**, flash a file with **OBD live data** and watch its values in tab 4 (**Watch only** writes no file): the clutch and brake switches, the pedal and the speed.

It also shows the **four wheel speeds** the ABS unit sends the ECU over CAN (message `0x4B0`, front left, front right, rear left, rear right), and the **rear slip**: how much faster the rear wheels turn than the fronts. The factory software only uses the rear two; the fronts are received but unused. Traction control uses them to measure real wheelspin, so please check them on your car before turning it on:
- **Driving straight:** all four should match the speedo, and the slip should sit near 0%.
- **Wheelspin** (somewhere safe): the rears and the slip rise.
- **Hard braking:** the slip goes negative if the rears slow first.

If a wheel shows "-", the ECU hasn't received that wheel's speed (for example, ignition on but not moving yet on some cars).

## Tab 2: Patch my ECU file
1. **Drag your ECU file** (the 1 MB `.bin` you read with the Flash tab or another tool) onto the window (anywhere), or onto NCPatcher.exe's icon, or click the box to browse. The app identifies the calibration and shows whether the patches are already installed, with their current settings.
2. **Check the ECU addresses box** (clutch switch, brake switch, and optionally the TCS byte). See below.
3. **Tick the patches you want** and set the main options:

   | Patch | Options |
   |---|---|
   | Ignition cut | launch RPM, flat-shift RPM, retard, offset, flat-shift pedal threshold, split speed, hysteresis. **Cut method:** *Dwell*, or *Per-firing dwell* for brap and launch pops. See [ignition-cut.md](ignition-cut.md) |
   | Shift controller (with rev-match) | downshift blip, upshift hold and anti-stall, each on or off; how hard you must be braking for a blip; a slider for the clutch hold delay (recommended 50–400 ms). See [extras.md](extras.md#shift-controller) and [rev-match.md](rev-match.md) |
   | Traction control | on or off, **Slip allowed** (km/h, plus % of speed: how much faster a rear wheel may turn than the front on its side; raise it if it cuts too early), only above a pedal %. Needs the ignition cut. See [traction-control.md](traction-control.md) |
   | OBD live data | no settings: the ECU also answers extra OBD-II PIDs with the four wheel speeds and the patches' live states, so tab 4 and an OpenPort can log them while you drive. The Live switches tab needs it. See [obd-live-data.md](obd-live-data.md) |

   The other options (drive control, launch pops, heat guard, engine care, ghost cam and so on) are in [extras.md](extras.md). Fine tuning is done in tab 3.

   **Clutch hold delay slider:** how long the clutch must stay down before rev-match or upshift hold opens the throttle. If you let the clutch up sooner, nothing happens. Start at the default 150 ms. Raise it if the car jolts as you press the clutch (the throttle is opening while the clutch still bites); lower it if the revs are late on quick downshifts. The slider covers the recommended 50–400 ms: shorter is effectively no delay, and longer risks the blip starting as the clutch comes back up. The table in tab 3 accepts the full 0–500 ms the ECU code allows (0 = no delay). If your file has a value outside the slider's range, the app shows it with a `*` and keeps it unless you move the slider.

   **"Why these limits?"** in the rev-match box explains every rev-match limit: what it is, whether the code enforces it, and why it's set there. The same information, in more detail, is in [rev-match.md](rev-match.md#safety-limits-and-why-theyre-set-where-they-are).
4. **Click "Save patched file...".** The app patches a copy in memory with the addresses from the box, runs the emulator tests on it with the same addresses, and only lets you save if they pass. You choose the name; if you save over a file, its old version goes to the `backups` folder beside it. Changes you made in tab 3 go into the file too, and the settings on this tab follow the patch tables you changed there.
5. **Only if you also use NC Flash:** click **Show the new tables in NC Flash** the first time, and again after each NC Patcher update. Close NC Flash first. It backs up NC Flash's definition file for your calibration, then:
   - adds the patch tables, and updates ones an older version added;
   - removes old entries earlier versions added that are no longer used (only this project's own, matched by exact name and address; other patches' tables are left alone).
   
   It lists what it changed. See [ncflash-ecuflash.md](ncflash-ecuflash.md#what-the-script-does).
6. **Flash** the saved file in the [Flash tab](#flash-tab), or with NC Flash. Do a **Full Flash** the first time, then test one feature at a time with a datalog.

**ECU addresses box:** the RAM bytes the patches read, filled in when you drop a file. Each one says where its value came from:
- **Clutch and brake switches:** the addresses from the car check (tab 1) if you've done it; otherwise the calibration's usual addresses (on calibrations other than LFJ1EE, do the car check first).
- **TCS byte** (optional): it was for the overrun crackle's sport mode, which is withdrawn. Nothing uses it now, so leave it empty.
- **You can edit them** if you know your car's addresses (hex, in RAM `FFFF0000`–`FFFFBFFF`). A wrong entry is refused when you save, with the reason. The patches are built, and the emulator tests run, with exactly what's in the box, and the log lists them. Addresses you type in are remembered for that calibration and shown as *entered by hand*.

**Supported calibrations:** 85 manual calibrations are built in (see [calibrations.md](calibrations.md)), so most stock files are recognised straight away. 76 of them get every patch. The other 9 get the ignition cut and traction control.

**There are six patches, each a folder with its options inside:** Drivability, Launch Control and Multimap; Traction control; Live tab extras and datalog values; Exhaust flames; Injector learning; Temperature gauge scale. Click a title (the arrow) to open or shut it. A patch's box is ticked while any of its options is. Unticking it unticks them all; ticking it again puts them back, and on a file that has none of them it ticks the main ones. An option that needs another one is greyed out until that is ticked.

**Unticked patches are taken out:** with **Remove the patches I untick** on (next to Save, the default), saving removes everything you unticked. Switch it off to leave unticked patches in the file as they are.

**Edits you have not saved:** opening another file, closing the program or updating it asks first when tables changed in tab 3 are not saved yet. While the ECU is read or flashed the program can't be closed or disconnected.

**Unsupported calibration:** the app says so. A manual calibration that isn't built in can be ported with `tools/port.py` ([porting.md](porting.md)); NC Patcher then recognises it, and a port of your own is used instead of a built-in one for the same calibration.

**Automatic gearboxes:** the app reads the gear ratios from the file and refuses automatics. The patches are for manual gearboxes only.

## Tab 3: Edit tables
Edit any table in the ECU file loaded in tab 2.
- **Live:** with a live tuning file in the car, three tables can be changed while the engine runs. See [extras.md](extras.md#live-tuning).
- **Which tables:** it reads the NC Flash definition already on your PC for that calibration (`%APPDATA%\NCFlash\metadata\<cal>.xml`), so you see every factory table plus the patch tables. Tables of patches installed in your file that the definition doesn't have yet (for example after an update that added a patch) are added automatically, and the info line says how many; **Show the new tables in NC Flash** in tab 2 puts them in the definition for NC Flash too. **Load definition...** opens another NC Flash or EcuFlash definition file. Nothing from NC Flash is included in the app.
- **Navigator:**
  - **Search** at the top.
  - **★ Favourites:** click the star next to a table.
  - **Frequently accessed:** the tables you open most.
  - **Differs from compare:** while comparing.
  - **The categories.**
  - **Tick box:** each table also has one, used to copy ticked tables from a compare file.
  - **Click a category** to see its single values in one list, PCMtec-style: **Name | Value | Stock | (Compare) | Units | Description**.
    - **Stock:** when you load an ECU file and NC Patcher has no stock file for that calibration, it asks you to load a fully stock ROM of it for comparison; [romdroptuning.net](https://romdroptuning.net/) has the stock ROMs. The choice is remembered per calibration, and **Stock file...** changes it later.
    - **If you decline,** NC Patcher uses its built-in stock single values, which are LFJ1EE's (labelled **Stock (LFJ1EE)** on other calibrations, where they may differ). It doesn't ask again for that calibration.
    - **Values that differ from stock** get a red ◆. Values the patches add don't exist in stock and show "-".
    - **Descriptions:** most values the patches add have one. The others show whether it is a factory or a patch value, the category, units and range, because NC Flash's definitions don't include descriptions.
    - **Your own descriptions:** double-click a description to write your own. It's saved and replaces the built-in one. The full description of the selected value is shown under the grid.
- **Grid:** values are shown as a heat map (green to orange; untick **Heat map** for plain cells), with the axis names across the top and down the side. RPM always runs across the top, as in VersaTuner.
  - **Selecting:** click a cell, drag or Shift-click for a block, Ctrl-click to add cells.
  - **Changing:** type a number (or double-click) to set the selected cells, or type a number in the box and use **+ − × % =**.
  - **Interpolate:** select a block, then **↔ Across**, **↕ Down** or **Both** (keys **H**, **V**, **B**). The cells at the ends (with **Both**, the four corners) keep their values and the ones in between are filled in on a straight line, following the axis values. Two Ctrl-clicked ends are enough.
  - **3D view:** a table with two axes is also drawn as a surface under the grid, with the selected cells as white dots. Drag to turn it, use the wheel to zoom, double-click to reset. Drag the edge between the two to give one more room, or untick **3D view**.
  - **Copy and paste:** **Ctrl+C / Ctrl+V** or the **Copy** and **Paste** buttons, also to and from VersaTuner or Excel. A whole table goes over the whole table; a part goes to the selected cell; one number fills the selection. If the axes were copied too, they decide where the cells go, and a table with other axis values is refused.
  - **Revert table** puts the table back as it was loaded.
  - **Outside the range:** a value outside the table's range asks first.
  - **What's shown after an edit:** the value as actually stored (some tables store whole steps). Axes are read-only.
- **Compare:** **Compare with...** loads a second file of the same calibration.
  - **Differences:** cells that differ are **red** with white text, and the tables that differ are red in the navigator.
  - **Show:** switches the grid between this file, the compare file and the difference.
  - **Status line:** shows the compare value of the selected cell.
  - **Copy ticked from compare** copies the ticked tables (values and axes) into your file.
- **Only the cells you change are written.** Cells changed since the file was loaded have an amber border, and those tables are marked edited.
- **Saving:** **Save edited file...** suggests the open file's name; saving over it moves a copy of the old version into a `backups` folder beside it (named with the date and time, so earlier ones are kept), or type a new name. The edits are in the same file tab 2 patches, so **Save patched file** in tab 2 includes them too. Flash it from the Flash tab; the checksums are recalculated for you.

## Tab 4: Datalog
Logs from the car through the connection made in tab 1, **with the engine running**. Read-only, over OBD-II (standard mode $01 and Mazda's mode $22): the NC refuses memory (RAM) reads once the engine runs, so nothing is read by address.
- **Standard OBD-II**, any NC ECU: the values the ECU says it supports (RPM, speed, coolant, intake air, throttle, pedal, load, timing, fuel trims, MAF, manifold and barometric pressure, battery voltage, lambda).
- **With the OBD live data patch** flashed (tab 2), also: the **four wheel speeds** and **rear slip**, the **clutch and brake switches**, **throttle added** by the patches, and every patch's state (auto-blip allowed and deceleration, rev-match gear, TC level and cuts, overrun, ignition-cut mode and cut RPM). The app checks for the patch when you start, and greys out what this ECU doesn't answer. See [obd-live-data.md](obd-live-data.md).
- **Mazda's own values** (mode $22), any NC ECU, no patch: **knock retard**, cam timing (actual, error, solenoid duty), throttle plate angle and target, injector pulse width, target lambda trim, target idle RPM, EGR steps, generator voltage / target / field duty, sensor voltages, switches (clutch, brake, neutral, in gear, power steering, A/C) and outputs (fans, IMRC, IMTV, fuel pump relay, check-engine light, stored fault codes). Each was checked against the ECU's own table of these values; see the [Datalogger guide](datalogger.md#mazdas-own-values-mode-22).

The tab is laid out like a scan-tool dashboard (HP Tuners' VCM Scanner style). The step-by-step **[Datalogger guide](datalogger.md)** covers it all, with math-channel examples; the **Guide** button in the tab opens the same guide.

| Area | What it does |
|---|---|
| **Channels** (left) | Every channel, with its value. **Tick** the ones to log: fewer channels give more samples per second (up to 6 are read in one request). Greyed out = this ECU doesn't answer it. Right-click a channel to add it to a chart, set its range, change its **units** (speeds in km/h, mph or m/s; temperatures in °C, °F or K; deceleration, MAF, lambda as AFR, ...: display only, the log keeps the channel's own unit), or edit a math channel. Placing a channel on a gauge, chart or histogram ticks it for you. |
| **Gauges** (centre) | 6 dials and 8 bars. Click one to choose its channel, set its range, or clear it. |
| **Histograms** (top right) | A value averaged in an X-by-Y grid, e.g. timing by RPM and load, or STFT by RPM and load. **+** adds one: choose the value, the X and Y channels and their breakpoints (a list, or start:stop:step), and average, minimum, maximum or count. Each sample goes in the cell of its nearest breakpoints; cells are coloured blue (low) to red (high). **Reset** starts the counts again. |
| **Chart vs time** (bottom) | Stacked panes, each channel on its own scale, with its current value on the left. Right-click a pane to add or remove channels, set ranges, or add / remove panes. **+ / −** or the mouse wheel zoom (2 s to an hour). |
| **Math channels** | **+ Math channel**: a name and a formula over other channels, in {braces}, e.g. `{RPM} * {Load %} / 100`, `{Rear left km/h} - {Front left km/h}`, `1 if {Throttle %} > 85 else 0`. Arithmetic, comparisons, `a if condition else b`, and abs, min, max, round, sqrt, log, exp. They work in the list, gauges, charts and histograms, and are saved in the CSV. |

- **Start logging...** asks for a CSV file name (or tick **Watch only**). The CSV has one row per sample: time in seconds, then every ticked channel (and math channel). The rate depends on the interface and how many channels are ticked.
- **Reviewing:** when you stop, or after **Open log...**, click or drag along the chart or move the slider: a cursor shows that moment's values in the list, gauges and chart legends. The histograms cover the whole log.
- **Logs from other programs** open too: any CSV with a header row and the time in the first column (comma, semicolon or tab separated; decimal commas; time in s or ms). Common channel names are matched to NC Patcher's, with units converted (e.g. "Engine RPM" as RPM, "Vehicle speed (mph)" as Speed km/h, °F as °C), so your gauges, charts and histograms fill; the log's own columns are listed under "From the log file". Only true equivalents are matched (absolute load isn't calculated load); the app log says which column became which.
- Your layout (ticks, gauges, panes, histograms, math channels, ranges) is remembered.
- **OpenPort SD-card file (logcfg.txt)...** writes the configuration for the **Tactrix OpenPort 2.0's standalone logging**, with exactly the channels you pick. Copy it to the root of the cable's microSD card, named `logcfg.txt`; with the ignition on, it logs to the card by itself, no laptop. Three groups:
  - **Standard OBD-II:** works on any NC ECU. While connected, only the values your ECU supports are offered, because an unsupported one can stop the logging.
  - **OBD live data patch (PIDs E1-E8, F1-FF):** wheel speeds, the clutch and brake switches, throttle added by the patches, and the patches' states (rev-match, TC, overrun, ignition cut). Ticked by default when the car answers them (connected) or the file in tab 2 has the patch; greyed out if the connected ECU doesn't have it. With neither, they're offered but unticked: tick them only if the patch is flashed.
  - **Mazda (mode $22):** knock retard and most of Mazda's own values, on any NC ECU (the signed ones and the neutral switch are only in tab 4).

  **Defaults**, **All** and **None** set the ticks; fewer channels give more samples per second. Check a log appears and the values look right.

## Live switches tab
Switches and sliders that work with the engine running (the Android app calls it **Live**): autoblip, launch RPM and the braking limit for blips, the 95 / 99 maps, drive control's burble, heat guard, launch pops, flames, the fuel cutoff switch, ghost cam and the radiator fan. It shows **only what the file in the car has**. Each one is described in [extras.md](extras.md).

## Flash tab
Reads and flashes the ECU with NC Patcher's own loader, through the connection you made in tab 1. Engine **off**, ignition **on**, a battery charger connected.
- **Which cars:** 2006 to 2015. There are two ECU boot loaders, NC1 and NC2. NC1 is in the early cars and in a few later ones (LFDJEA), NC2 in most cars from about 2009, the 2013-2015 ones (NC3) included. NC Patcher asks the ECU which one it has and sends the loader that fits. **Version 2.3 and older can only do this with the NC1 boot loader.** The file you flash must have the same boot loader as the ECU, so start from your own read.
- **Fast read:** the whole 1 MB, saved in the Flash folder. That copy is replaced after each verified flash, so **keep your first read somewhere safe**.
- **Dynamic Flash:** only the blocks that differ from the file. **Full Flash:** every block from 0x2000. The boot loader below that is never erased or written, so a flash that stops halfway can be repeated: ignition off 10 s, on, connect, flash the same file again.
- After a flash every block is checked against the file, and the ECU restarts by itself. **Verify** repeats that check later.
- **Black box:** after a flash that stopped, says where it stopped. Use it before switching the ignition off.
- **Tests (optional):** the loader probe and the FWE test read registers and erase nothing.
- **ECU password:** the password that unlocks the ECU is in the file. You can change it in a copy of the file or put the stock one back. **If you change it, write it down:** other tools can't read or flash the ECU without it.

The Flash tab is in the released `NCPatcher.exe`. Its code is not in this repository, so a program you start from the source doesn't have it.

## Android app
`NCPatcher-<version>.apk` in the same release. Android 8 or later, 64-bit. It reads, patches, flashes and datalogs from a phone, and has the table editor and the Live tab. It connects through an OBDX Pro (WiFi / Bluetooth) or a USB ELM327 cable. Live tuning is only in the Windows program.

**Editing tables:** tap cells to select them, or hold one and drag for a block; the table scrolls along at its edges. **Copy table** copies the whole table and **Copy cells** the selected ones; **Paste** puts them into another table, or cells from another app into this one.

**A datalog keeps running** with the app closed or the phone locked. A notification shows that it runs, and has a **Stop logging** button. It ends by itself when the car hasn't answered for 10 minutes. If your phone still ends it, set NC Patcher's battery use to *Unrestricted* in Android's settings.

## How it reads memory
The NC's "read memory by address" request format isn't publicly documented. On connecting, the app **tries a few standard encodings** and keeps the one that returns the calibration ID out of ROM, so it checks itself. If every read is refused, it tries a standard (non-programming) diagnostic session once. If it can't connect on yours, the log shows each format's reply; please open an issue with it.

## Building it yourself
Use a **32-bit** Python 3.12 with tkinter (the python.org 32-bit installer), so the app can load 32-bit J2534 drivers:
```
<32-bit python> -m pip install pyinstaller
powershell -ExecutionPolicy Bypass -File app\build_exe.ps1 -Python <32-bit python>
```
The result is `dist\NCPatcher.exe`. Source:

| File | Contents |
|---|---|
| `app/ncpatcher.py` | the GUI |
| `app/core.py` | glue to the patch code |
| `app/ecu.py` | memory reading and the pedal analysis |
| `app/j2534.py` | the J2534 binding |
| `app/dragdrop.py` | file drops |
| `app/defs.py` | reads NC Flash / EcuFlash definitions and table values |
| `app/editor.py`, `app/surface.py` | tab 3, the table editor, and its 3D view |
| `app/logger.py` | tab 4, the datalog and the OpenPort `logcfg.txt` |
| `app/obdx.py`, `app/obdxwin.py`, `app/elm327.py` | OBDX Pro over WiFi / Bluetooth, and ELM327 adapters |
| `app/updater.py`, `app/updatebar.py` | the updater |
| `app/shiftctl.py`, `app/drivectl.py`, ... | the [extra features](extras.md#addresses), one file each |
| `app/theme.py` | the dark theme |
| `app/make_icon.py` | draws `app/ncpatcher.ico`, the app icon (needs Pillow; only to regenerate it) |

You can also run it from source with any Python 3.12 (`python app\ncpatcher.py`). Use 32-bit Python for J2534 with 32-bit drivers.
