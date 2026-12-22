# OBD live data (wheel speeds and patch states while driving)

The NC only lets a tester read the ECU's memory (RAM) with the **engine off**, so the wheel speeds and the patches' own states can't be read directly while you drive. This patch makes the ECU **answer a few extra OBD-II (mode $01) PIDs** with those values. Mode $01 requests are answered with the engine running, so they can be logged by:

- NC Patcher's datalogger (tab 4): it finds the patch by itself and adds the channels;
- a **Tactrix OpenPort 2.0 from its microSD card** (`logcfg.txt` from tab 4);
- any OBD-II app that lets you add a PID by number (see [Other OBD apps](#other-obd-apps)).

It **only adds answers**: it never changes how the engine runs, and the standard PIDs are answered exactly as before. None of the extra PIDs is listed in the ECU's "supported PIDs" bitmaps, so generic scan tools never ask for them. It works with or without the other patches: a patch that isn't installed reads 0.

## The PIDs

| PID | Value | Bytes | Decoding |
|---|---|---|---|
| `F1` | Overrun burst active: drive control's [burble](extras.md#drive-control) | 1 | 1 = on |
| `F2` | Overrun armed (the next fast lift will burble) | 1 | 1 = armed |
| `F3` | **Auto-blip allowed**: rev-match's deceleration gate is open | 1 | 1 = a braked downshift would blip now |
| `F4` | Deceleration, km/h/s | 1 | 0–255; 0 while accelerating |
| `F5` | Front-left wheel speed | 2 | km/h = (x − 10000) / 100 |
| `F6` | Front-right wheel speed | 2 | as F5 |
| `F7` | Rear-left wheel speed | 2 | as F5 |
| `F8` | Rear-right wheel speed | 2 | as F5 |
| `F9` | Traction-control intervention level | 1 | % = x × 100 / 255 (TC's stages: under 30% timing only, 30–65% throttle too, above 65% cutting) |
| `FA` | Which patches are installed | 1 | bit 0 rev-match, bit 1 TC, bit 2 overrun, bit 3 ignition cut |
| `FB` | Clutch switch | 1 | 1 = down |
| `FC` | Brake switch | 1 | 1 = on |
| `FD` | Throttle added by the patches (engine-side pedal − your pedal) | 1 | % = (x − 128) / 2; rev-match / anti-stall positive, TC throttle closing negative |
| `FE` | Rev-match remembered gear | 1 | 0–6 |
| `FF` | Downshift blip switched on (*Autoblip* on the Live tab) | 1 | 1 = on |
| `E1` | TC dropping this spark | 1 | 1 = cut |
| `E2` | TC resting (after Max Intervention Time) | 1 | 1 = resting |
| `E3` | Overrun burst time left | 1 | s = x / 10 |
| `E4` | Overrun retard | 1 | deg = x / 4 |
| `E5` | Overrun sport mode (from the withdrawn crackle) | 1 | 0 |
| `E6` | Ignition cut mode | 1 | 0 off, 1 rev limiter, 2 launch, 3 flat shift |
| `E7` | Ignition cut cutting now (limiter, launch or flat shift) | 1 | 1 = cutting |
| `E8` | Ignition cut RPM right now | 2 | rpm (after the overheat cap and, while cutting, the hysteresis; 0 when off) |

`FB`–`FF` and `E1`–`E8` were added in 0.9.52. A car flashed with 0.9.51's version answers only `F1`–`FA`. NC Patcher checks which version the car has and only asks for what it answers, so re-patch and flash to get the rest.

**The clutch and brake switches** are the patches' own inputs, which standard OBD-II doesn't have, so you can see exactly when the ECU thinks the clutch is down. **Throttle added** shows rev-match's blip, anti-stall, and TC's throttle closing in one trace. **The ignition-cut PIDs** (E6–E8) follow the ignition cut's own decision, read-only: the ignition-cut code itself isn't changed. The emulator test checks them against it on the same inputs.

NC Patcher's datalogger also adds a **Rear slip km/h** column, worked out from the four wheel speeds the way traction control measures it: the larger of rear-left minus front-left and rear-right minus front-right. Compare it with TC's allowed slip (km/h + % of speed) when tuning.

**Wheel speeds** are the words exactly as the ABS unit sends them on CAN `0x4B0`, the same ones traction control uses. `0xFFFE` means the ABS unit marked that wheel invalid (NC Patcher leaves the cell empty).

**Auto-blip allowed (F3)** is the same test rev-match makes before a downshift blip: the smoothed deceleration (F4) is at least the "Blip only above deceleration" setting (tab 2 slider / NC Flash). It's 1 whenever that setting is 0, since the gate is off then. It doesn't include the other conditions (clutch, brake, pedal, speed, the on/off switch); it answers "is this braking hard enough?". Log F3 and F4 together on a drive to see where to set the slider: F4 shows how hard your sporty braking and your normal braking actually are.

The [extras](extras.md#addresses) answer more PIDs of their own. **Some of those are commands** (the live switches, flames, fan, ghost cam and others), so only add the ones described as log values to another app.

## Other OBD apps

Any app that can add a custom mode 01 PID works. Ask for `01F5` and so on. For example, in Torque Pro (A = first byte, B = second):

| Name | Mode and PID | Equation |
|---|---|---|
| Front left km/h | `01F5` | `((A*256)+B-10000)/100` |
| Overrun burst | `01F1` | `A` |
| Auto-blip allowed | `01F3` | `A` |
| Deceleration km/h/s | `01F4` | `A` |
| TC level % | `01F9` | `A*100/255` |
| Throttle added % | `01FD` | `(A-128)/2` |
| Ignition cut RPM | `01E8` | `(A*256)+B` |

The ECU answers up to 6 PIDs in one request, as the standard allows; NC Patcher batches them that way.

## How it works

The ECU's mode $01 handler calls two routines, through literals in its code, for each requested PID: a **support check** (answer this PID?) and a **data routine** (fill in its bytes). The patch points both literals at two short routines in free flash (`0xFEC00`–`0xFEFFF`). Those routines answer E1–E8 and F1–FF themselves (through a jump table) and hand every other PID straight to the factory routines, whose addresses are saved at `0xFEC00`/`0xFEC04`. The values come from the patches' own RAM and tables, and the wheel speeds from the factory CAN receive buffer (the address in each calibration's address set; a port without one answers "invalid"). Updating from 0.9.51 refreshes the code in place and keeps the saved factory addresses.

The two call sites are found by **code signature**, not fixed addresses, so one patch covers several software generations. Three layouts are known, checked on LFJ1EE (stock and with romdrop), LFG3EE, LF9WEB and LFLPEA. On a calibration whose OBD-II code doesn't match one of them, tab 2 greys the patch out.

The literals are in checksummed code, as with the other patches' hooks: flash with a tool that recalculates the checksums (NC Patcher and NC Flash do). The routines themselves are in flash the ECU doesn't checksum.

## Testing

`tests/obdpid_emu.py` runs the two routines from the patched ROM in an SH-2E emulator. It checks:
- every PID 00–FF, passed both sign- and zero-extended because the software generations differ: E1–E8 and F1–FF are answered with 1–2 bytes and nothing written past them, and every other PID reaches the factory routine with its arguments untouched;
- the ignition-cut PIDs against the ignition cut's own code, run on the same inputs (256 cases: every mode, the overheat cap, cutting one rpm above the reported cut RPM and not one below);
- each value against the patches' RAM and tables, including not-installed patches, NaN and out-of-range values;
- reinstall and removal.

It passes on LFJ1EE, LFG3EE, LF9WEB and LFLPEA, alongside all the other patches.

After flashing, start a datalog in tab 4: the log line says whether the patch was found, and the wheel speeds should match the speedo at a steady speed.

## Command line

```
python scripts/build_obdpid.py "your.bin"          # -> "your - obd.bin"
python scripts/build_obdpid.py "your.bin" remove   # -> "your - no obd.bin"
```
