# Datalogger guide

NC Patcher's **Datalog** tab (tab 4) logs your car with the engine running, shows it live on gauges, charts and histograms, and lets you look back through a log afterwards. It's laid out like a scan-tool dashboard (HP Tuners' VCM Scanner style). It only reads from the car: it never writes to the ECU.

## What it can log

- **Standard OBD-II**, any NC: RPM, speed, coolant, intake air, throttle, pedal, load, timing, short- and long-term fuel trim, MAF, **manifold pressure (MAP) and barometric pressure** (kPa), battery voltage, commanded and measured lambda (whichever your ECU supports).
- **With the OBD live data patch** flashed (tab 2): the four wheel speeds, the clutch and brake switches, throttle added by the patches, and every patch's live state: auto-blip allowed and deceleration, rev-match gear, traction-control level and cuts, overrun on / armed / time left / retard, ignition-cut mode and cut RPM. NC Patcher also works out **Rear slip** from the wheel speeds. See [obd-live-data.md](obd-live-data.md).
- **Mazda's own values**, any NC, no patch: **knock retard**, cam timing, throttle plate angle, injector pulse width, target idle, generator, sensor voltages, switches and outputs. See [Mazda's own values](#mazdas-own-values-mode-22) below.
- **Misfire counts per cylinder** (standard OBD-II mode $06), if your ECU reports them. See [Misfire counts](#misfire-counts-mode-06) below.

The NC refuses memory (RAM) reads once the engine runs, so everything is read over OBD-II.

## The layout

| Area | Where | What it's for |
|---|---|---|
| **Toolbar** | top | Start / stop logging, Watch only, Open log, + Math channel, the OpenPort SD-card file |
| **Channels** | left | Every channel and its value. Tick what to log |
| **Gauges** | centre | 6 dials and 8 bars |
| **Histograms** | top right | A value averaged in a grid, e.g. timing by RPM and load |
| **Chart vs time** | bottom | Stacked panes of traces against time |

Everything you set up (ticks, gauges, chart panes, histograms, math channels, ranges) is remembered for next time.

## 1. Connect

1. Plug in your J2534 interface (OBDX, Tactrix OpenPort 2.0, ...) and turn the ignition on.
2. In **tab 1**, connect to the car.
3. Go to **tab 4 (Datalog)**.

## 2. Choose your channels

- **Tick a channel** (click its box on the left) to log it. **Fewer channels = more samples per second**: up to 6 are read in one request, so 6 channels log about as fast as 1.
- When you start logging, channels your ECU **doesn't answer are greyed out** (for example the patch channels on a car without the OBD live data patch).
- **Right-click a channel** to log / stop logging it, add it to a chart pane, set its range, change its units, or edit / delete it (math channels).
- Putting a channel on a **gauge, chart or histogram ticks it for you**.

### Units
Channels that measure something with other common units can be shown in the one you prefer. **Right-click the channel → Units**, in the channel list, on a gauge, or on a chart pane (**Units**). Each channel only offers units that make sense for it:

| Channels | Units |
|---|---|
| Speed, the four wheel speeds, rear slip | km/h, mph, m/s |
| Coolant, intake air | °C, °F, K |
| Deceleration (rev-match) | km/h/s, mph/s, m/s², g |
| MAF | g/s, kg/h, lb/min |
| Commanded lambda, measured lambda | lambda, AFR petrol (× 14.7), AFR E85 (× 9.765) |
| Overrun time left | s, ms |
| MAP, baro | kPa, psi, bar, inHg |

- **One channel or all of them:** the top of the menu changes just that channel; **All speed channels in mph** (and so on) changes every channel that measures the same thing at once.
- The new unit is used everywhere you **see** the value: the channel list (its name changes too, e.g. *Speed mph*), gauges and their scales, chart panes, histogram axes and cells, and the ranges and histogram breakpoints you type.
- What's **logged** doesn't change: the CSV, math-channel formulas and the OpenPort file always use the channel's own unit (the one in its original name, e.g. `{Speed km/h}`), so changing units never breaks a formula or an old log.
- RPM, percentages, degrees, volts and the like have only one sensible unit, so they don't get the menu.

### Mazda's own values (mode $22)
Besides standard OBD-II, every NC ECU answers Mazda's own diagnostic values (OBD "mode $22"), the ones a dealer tool shows. They work with the engine running and need no patch. They're in the **Mazda (mode $22)** group, in sub-groups:

| Sub-group | Channels |
|---|---|
| **Knock** | **Knock retard deg** (how much timing the ECU is pulling for knock right now, 0.35° steps), High-det mode (the ECU's heavy-knock mode) |
| **Cam timing (VCT)** | Cam timing deg (actual intake cam advance), Cam timing error deg (actual - target), Cam solenoid duty % |
| **Throttle** | Throttle plate deg, Throttle plate target deg |
| **Fuel and idle** | Injector pulse width ms, Target lambda trim %, Target idle RPM, EGR valve steps |
| **Charging** | Generator voltage V, Generator target V, Generator field duty % |
| **Sensor voltages** | MAF, MAP, both throttle sensors, both pedal sensors, coolant, intake air, baro, rear O2 (volts) |
| **Switches** | Clutch, brake, neutral, in gear, power-steering pressure, A/C request, A/C cycling |
| **Outputs** | Cooling fans 1 and 2, intake runner valve (IMRC), intake tuning valve (IMTV), fuel pump relay, check-engine light, stored fault codes |

- **Knock retard** is the useful one for tuning: log it with RPM and load, or make a histogram of it (average or maximum by RPM and load) to see where the engine knocks.
- They're read after the OBD-II values, several per request if your ECU takes that (NC Patcher checks when you start), otherwise one at a time, so every Mazda channel you tick slows the log a little. Tick only what you need.
- What each one is was read from the ECU's own table of these values and the code behind each one, and checked against romdrop's definitions. The knock sensor's raw per-cylinder signal isn't among them, so it can't be logged.

### Misfire counts (mode $06)
The ECU's own misfire monitor reports how many misfires it has counted, per cylinder, through standard OBD-II "mode $06" (on-board test results). They're in the **Misfires (mode $06)** group:

| Channel | What it is |
|---|---|
| **Misfires cyl 1 … 4, this drive** | Misfires the ECU has counted on that cylinder in this drive cycle |
| **Misfires all cylinders, this drive** | The same, all cylinders together |
| **… 10-drive avg** | The ECU's running average over the last 10 drive cycles |

- They only appear if your ECU says it supports them (NC Patcher asks when you start logging). If they're greyed out, your ECU doesn't report misfires this way.
- The ECU only updates them now and then, so they're read **once a second** and don't slow the rest of the log.
- Useful for checking whether the ignition cut, launch or flat shift (which skip sparks on purpose) are counted as misfires: log them with **Ignition cut mode** and RPM, hold the limiter for a few seconds, and see whether the counts jump.
- Not available in the OpenPort SD-card file (it only logs modes $01 and $22).
- *Not yet tried on a car*: the first log will show whether the NC answers them.

## 3. Gauges

- **Click a gauge** (dial or bar) to choose its channel from the menu, set its range, or clear it.
- The two big dials and four small ones show a needle and the value; the bars fill from the bottom.
- **Range** (lowest and highest value) is shared by gauges and charts. Common channels have sensible defaults (RPM 0–8000, speed 0–240...); others scale to their data. Set your own with **Set range...** (empty = automatic).

## 4. Chart vs time

- **Right-click a pane** to:
  - **Add channel** / **Remove channel**,
  - **Set range of** a channel,
  - **Add pane** / **Remove this pane**.
- Each channel has its own scale and colour, with its name and value on the left of the pane.
- **Zoom** with **+ / −** under the chart or the **mouse wheel**: from a 2-second to a 1-hour window. While logging, the chart scrolls to show the latest part.

## 5. Histograms

A histogram shows a value **averaged in a grid**, for example the timing the ECU used at each RPM and load, or where the fuel trims are positive. Two come set up: **Timing** and **STFT**, by RPM (columns) and Load % (rows).

- **+** adds one, **Edit** (or double-click) changes the selected one, **−** deletes it, **Reset** clears the counts.
- In the editor:
  - **Value**: the channel averaged in the cells (e.g. Timing deg).
  - **Show**: Average, Minimum, Maximum or Count (number of samples).
  - **Columns (X axis) channel** and **breakpoints**, **Rows (Y axis) channel** and **breakpoints**.
- **Breakpoints**: a list (`1000, 1500, 2000`) or start:stop:step (`1000:7000:500`).
- Each sample goes in the cell of its **nearest** breakpoints.
- Cells are coloured **blue (low) to red (high)** within that histogram. Empty cells had no samples.
- When columns are narrow, large axis values are shown in thousands (the title says "x1000").
- Histograms fill while you log, and cover the whole log when you review one. **Reset** starts again (for example after changing a table and going for another run).

## 6. Math channels

A math channel is your own formula over other channels. It works everywhere: in the list, on gauges, charts and histograms, and it's saved in the log.

1. Click **+ Math channel**.
2. Give it a **name**.
3. Type the **formula**. Put channel names in **{braces}**, or pick one from **Insert channel**.
4. The line under the formula says **OK** (and the current value) or what's wrong. **Save**.

**What you can use:**

| | |
|---|---|
| Arithmetic | `+ - * / ** ( )` (and `//`, `%`) |
| Comparisons | `> < >= <= == !=` (true = 1, false = 0), `and`, `or`, `not` |
| Choice | `a if condition else b` |
| Functions | `abs`, `min`, `max`, `round`, `sqrt`, `log`, `exp` |

If any channel in the formula has no value at that moment (or it divides by zero), the math channel is blank there too.

**Examples:**

| Name | Formula | What it shows |
|---|---|---|
| AFR | `{Lambda (front O2)} * 14.7` | Air-fuel ratio from the measured lambda |
| Total fuel trim | `{STFT %} + {LTFT %}` | Overall fuel correction |
| Speed mph | `{Speed km/h} / 1.609` | Speed in mph |
| RPM per km/h | `{RPM} / max({Speed km/h}, 1)` | Steady in each gear: shows which gear you're in |
| WOT | `1 if {Throttle %} > 90 else 0` | 1 at full throttle |
| Airflow per rev | `{MAF g/s} / max({RPM}, 1) * 1000` | A load figure from the MAF |
| Vacuum kPa | `{Baro kPa} - {MAP kPa}` | Manifold vacuum (0 at full throttle, about 65 kPa at idle) |
| Left rear slip | `{Rear left km/h} - {Front left km/h}` | Needs the OBD live data patch |
| Rear vs front % | `({Rear left km/h} + {Rear right km/h}) / max({Front left km/h} + {Front right km/h}, 1) * 100 - 100` | Overall wheelspin %; needs the OBD live data patch |

A math channel can use other math channels. Right-click one in the list to **Edit formula...** or **Delete** it; renaming it updates its gauges, charts and ticks.

**Tip:** to see timing only at full throttle, make a histogram of Timing with rows = your **WOT** channel (breakpoints `0, 1`): the bottom row is full throttle.

## 7. Log

1. Tick your channels and set up your view.
2. Click **Start logging...** and choose where to save the CSV, or tick **Watch only (no file)** to just watch.
3. The status line shows the number of samples and samples per second.
4. Click **Stop**.

The CSV has one row per sample: the time in seconds, then every ticked channel and math channel. It opens in Excel or any log viewer.

## 8. Review a log

After you **Stop**, or with **Open log...**:

- **Click or drag along the chart**, or move the slider under it: a dashed cursor shows that moment, and the **channel list, gauges and chart legends** show the values there.
- Zoom in and out as while logging.
- The **histograms cover the whole log**.

### Logs from other programs

**Open log...** reads any CSV with a header row and the time in the first column: comma, semicolon or tab separated, decimal commas, time in seconds or milliseconds.

- **Common channel names are matched** to NC Patcher's, with units converted: for example "Engine RPM" as RPM, "Vehicle speed (mph)" as Speed km/h (converted), °F as °C. So your gauges, charts and histograms fill.
- The log's own columns are also listed, under **From the log file**.
- Only true equivalents are matched (for example "Absolute load" isn't calculated load, so it stays under its own name). The app log says which column became which.
- If something on screen isn't in the log, point it at the log's own channel (click the gauge, right-click the chart pane, or **Edit** the histogram).

## 9. OpenPort SD-card logging (no laptop)

A Tactrix OpenPort 2.0 can log by itself to its microSD card.

1. Click **OpenPort SD-card file (logcfg.txt)...**.
2. Tick the channels. **Standard OBD-II** and **Mazda (mode $22)** ones work on any NC; the **OBD live data patch** ones are ticked when the car (connected) or the file in tab 2 has the patch. A few Mazda values (the signed ones, and the neutral switch) are only in the Datalog tab, not in the SD-card file.
3. **Generate logcfg.txt...**, and copy it to the **root** of the OpenPort's microSD card, named exactly `logcfg.txt`.
4. With the cable plugged in and the ignition on, it logs to the card. Open its log afterwards with **Open log...**.

A value the ECU doesn't answer can stop the OpenPort logging, so only tick patch channels if the patch is flashed.

## Troubleshooting

| Problem | What to do |
|---|---|
| "Connect to the car in tab 1 first" | Connect in tab 1, then come back |
| A channel is greyed out | Your ECU doesn't answer it (patch channels need the OBD live data patch flashed) |
| A gauge or chart shows "-" | That channel isn't ticked, or (reviewing) isn't in this log |
| Few samples per second | Untick channels you don't need |
| A histogram stays empty | Its value or axis channels aren't being logged (or aren't in the log); check them with **Edit** |
| A math channel is blank | One of its channels has no value, or it divides by zero; check the line under the formula |
| A log won't open | It needs a header row and the time in the first column |
