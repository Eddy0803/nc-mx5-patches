# OBD live data (wheel speeds and patch states while driving)

The NC only lets a tester read the ECU's memory (RAM) with the **engine off**, so the wheel speeds and the patches' own states can't be read directly while you drive. This patch makes the ECU **answer a few extra OBD-II (mode $01) PIDs** with those values. Mode $01 requests are answered with the engine running, so they can be logged by:

- NC Patcher's datalogger (tab 4): it finds the patch by itself and adds the channels;
- a **Tactrix OpenPort 2.0 from its microSD card** (`logcfg.txt` from tab 4);
- any OBD-II app that lets you add a PID by number (see [Other OBD apps](#other-obd-apps)).

It **only adds answers**: it never changes how the engine runs, and the standard PIDs are answered exactly as before. None of the extra PIDs is listed in the ECU's "supported PIDs" bitmaps, so generic scan tools never ask for them. It works with or without the other patches: a patch that isn't installed reads 0.

## The PIDs

| PID | Value | Bytes | Decoding |
|---|---|---|---|
| `F1` | Overrun crackling now (burst active) | 1 | 1 = on |
| `F2` | Overrun armed (the next lift-off will crackle) | 1 | 1 = armed |
| `F3` | **Auto-blip allowed**: rev-match's deceleration gate is open | 1 | 1 = a braked downshift would blip now |
| `F4` | Deceleration, km/h/s | 1 | 0–255; 0 while accelerating |
| `F5` | Front-left wheel speed | 2 | km/h = (x − 10000) / 100 |
| `F6` | Front-right wheel speed | 2 | as F5 |
| `F7` | Rear-left wheel speed | 2 | as F5 |
| `F8` | Rear-right wheel speed | 2 | as F5 |
| `F9` | Traction-control intervention level | 1 | % = x × 100 / 255 |
| `FA` | Which patches are installed | 1 | bit 0 rev-match, bit 1 TC, bit 2 overrun, bit 3 ignition cut |

**Wheel speeds** are the words exactly as the ABS unit sends them on CAN `0x4B0`, the same ones traction control uses. `0xFFFE` means the ABS unit marked that wheel invalid (NC Patcher leaves the cell empty).

**Auto-blip allowed (F3)** is the same test rev-match makes before a downshift blip: the smoothed deceleration (F4) is at least the "Blip only above deceleration" setting (tab 2 slider / NC Flash). It's 1 whenever that setting is 0, since the gate is off then. It doesn't include the other conditions (clutch, brake, pedal, speed, the on/off switch); it answers "is this braking hard enough?". Log F3 and F4 together on a drive to see where to set the slider: F4 shows how hard your sporty braking and your normal braking actually are.

## Other OBD apps

Any app that can add a custom mode 01 PID works. Ask for `01F5` and so on. For example, in Torque Pro (A = first byte, B = second):

| Name | Mode and PID | Equation |
|---|---|---|
| Front left km/h | `01F5` | `((A*256)+B-10000)/100` |
| Overrun crackling | `01F1` | `A` |
| Auto-blip allowed | `01F3` | `A` |
| Deceleration km/h/s | `01F4` | `A` |
| TC level % | `01F9` | `A*100/255` |

The ECU answers up to 6 PIDs in one request, as the standard allows; NC Patcher batches them that way.

## How it works

The ECU's mode $01 handler calls two routines, through literals in its code, for each requested PID: a **support check** (answer this PID?) and a **data routine** (fill in its bytes). The patch points both literals at two short routines in free flash (`0xFEC00`–`0xFEFFF`). Those routines answer F1–FA themselves and hand every other PID straight to the factory routines, whose addresses are saved at `0xFEC00`/`0xFEC04`. The values come from the patches' own RAM and tables, and the wheel speeds from the factory CAN receive buffer (the address in each calibration's address set).

The two call sites are found by **code signature**, not fixed addresses, so one patch covers several software generations. Three layouts are known, checked on LFJ1EE (stock and with romdrop), LFG3EE, LF9WEB and LFLPEA. On a calibration whose OBD-II code doesn't match one of them, tab 2 greys the patch out.

The literals are in checksummed code, as with the other patches' hooks: flash with a tool that recalculates the checksums (NC Flash does). The routines themselves are in flash the ECU doesn't checksum.

## Testing

`tests/obdpid_emu.py` runs the two routines from the patched ROM in an SH-2E emulator. It checks:
- every PID 00–FF, passed both sign- and zero-extended because the software generations differ: F1–FA are answered with 1–2 bytes and nothing written past them, and every other PID reaches the factory routine with its arguments untouched;
- each value against the patches' RAM and tables, including not-installed patches, NaN and out-of-range values;
- reinstall and removal.

It passes on LFJ1EE, LFG3EE, LF9WEB and LFLPEA, alongside all the other patches.

**Not yet tried on a car.** After flashing, start a datalog in tab 4: the log line says whether the patch was found, and the wheel speeds should match the speedo at a steady speed.

## Command line

```
python scripts/build_obdpid.py "your.bin"          # -> "your - obd.bin"
python scripts/build_obdpid.py "your.bin" remove   # -> "your - no obd.bin"
```
