# Installing

**The easy way is [NC Patcher](app.md)**, on Windows or Android: open your file, tick what you want, save it and flash it. It recognises all 85 [supported calibrations](calibrations.md) and is the only way to get the shift controller, drive control and the other [extras](extras.md).

The steps below use the command-line scripts instead, for the ignition cut, traction control and OBD live data on **LFJ1EE**.

## 1. Read your ECU and check the calibration
Read your ECU with NC Patcher's Flash tab or another tool. For another calibration get the `.patch` file with `tools/port.py` ([porting.md](porting.md)). The scripts refuse a ROM they don't recognise, but don't rely on that alone.

**Keep this original read safe.** It's your way back to stock.

**Already tuned?** You can patch your tuned ROM instead of a stock read, as long as nothing else uses the same places. The scripts check this and refuse if something does. In that case, if your tune already has its own launch control or flat-shift feature, **turn it off** so the two don't fight. **romdrop** on LFJ1EE has been checked and works alongside these patches: see [romdrop.md](romdrop.md).

## 2. Add the patches
Install Python 3.8+ and run these from the repo folder. Each command writes a new file; your input is never changed.

```
python scripts/apply_patch.py stock.bin patches/lfj1ee/lfj1ee_igncut.patch
```

Use any patch on its own, or several in any order.

**Traction control** (optional, needs the ignition cut) has no `.patch` file, because it shares the task slot with rev-match. Install it with NC Patcher or with:
```
python scripts/build_tc.py "stock - igncut.bin" EN=1
```
See [traction-control.md](traction-control.md).

**To remove a patch,** run the same command on the patched file. It refuses if the ROM holds a different version of the patch, because removing it with the wrong file would corrupt the ROM.

## 3. Choose your settings
Either edit the tables in NC Patcher (tab 3) or NC Flash (step 4), or set them with the scripts. These write another new file and keep every value you don't give:

```
python scripts/upgrade_igncut.py "stock - igncut.bin" LAUNCH=4500 FS=5300 OHEN=1
```

**Patch defaults:**
- **Ignition-cut limiter:** on, cutting 300 rpm below your **RPM Fuel Cut** table.
- **Launch control and flat-foot shift:** off (RPM 0).
- **Overheat protection** (part of the ignition cut): off. When on: the rev limit drops above 110 °C coolant, to 5000 rpm at 120 °C.
- **Traction control:** off. When on: cuts while a rear wheel turns more than 3 km/h + 10% faster than the front on its side, only above 20% pedal, 5 km/h and 2,000 rpm; never with the brake on, the clutch down (or 0.1 s after), or stale wheel-speed data.

Run any script with no arguments to see every option. They're described in [ignition-cut.md](ignition-cut.md) and [traction-control.md](traction-control.md).

## 4. Make the tables show up in NC Flash / EcuFlash
The new settings are in the ROM, but NC Flash and EcuFlash only show tables listed in their definition file. Add them once. Close NC Flash first, then:
```
python tools/add_definitions.py "%APPDATA%\NCFlash\metadata\lfj1ee.xml"
```
That's for Command Prompt; in PowerShell use `"$env:APPDATA\NCFlash\metadata\lfj1ee.xml"`. The script backs the file up first and skips anything already there.

Reopen NC Flash and open your patched ROM. The tables appear under:
- **Engine Limiter - RPM Ignition Cut** and **Engine Limiter - Overheat Protection**
- **Traction Control - Spark Cut**

For EcuFlash, adding by hand, and how to change and save the settings, see **[ncflash-ecuflash.md](ncflash-ecuflash.md)**.

## 5. Flash
- **Do a Full Flash the first time,** and again whenever anything else (another tuning tool, a dealer) has flashed the ECU since your last flash. NC Flash's quick ("Dynamic") flash only writes blocks that differ from *its own record* of the last flash. After another tool has flashed the ECU, it can leave a mix of old and new blocks. The symptoms are code P0601, no ignition cut, or a flashing immobiliser light. A Full Flash fixes it.
- Keep a battery charger connected while flashing.
- The patches change ROM blocks the ECU checksums. NC Patcher and NC Flash recalculate the checksums for you. If your flashing tool doesn't, you'll get P0601.

## 6. Test
Test one feature at a time, in a safe place, with a datalog running. What to look for is in each patch's doc:
- [ignition-cut.md](ignition-cut.md#testing)
- [traction-control.md](traction-control.md#testing-it-on-the-car)
- [rev-match.md](rev-match.md#testing)
