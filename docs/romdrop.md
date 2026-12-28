# Using the patches with romdrop

**Short answer:** NC Patcher's patches and romdrop's patch can be used together, as long as you use **NC Patcher 0.9.24 or later** and **don't run romdrop's launch control or flat shift at the same time as the ignition-cut patch's.** This covers the ignition cut, rev-match, traction control, OBD live data and most of the [extras](extras.md). **Four don't go into a romdrop file:** the 95 / 99 octane maps, ghost cam, the temperature gauge scale and live tuning. On 24 of the newer calibrations there are more, [listed below](#which-extras-go-in).

romdrop is a separate project with its own licence. Nothing from it is included in this repository or in NC Patcher.

## Which extras go in
| Extra | In a romdrop file |
|---|---|
| Per-firing dwell cut, shift controller, launch pops, brap and smart flat shift, heat guard, exhaust flames, drive control, torque reserve and fast spark | yes |
| Engine care, radiator fan override, fuel cutoff switch, injector learning, ECU torque in the datalog, TC launch profile, torque-demand pedal | yes |
| Live switches | yes: NC Patcher puts their code at `0xF3000`–`0xF377F` there, because romdrop's own code is in their usual place. |
| 95 / 99 octane maps | no: they use flash that romdrop's code is in, and romdrop has its own fuel and spark blends |
| Ghost cam | no: romdrop already changes the cam timing lookup it needs |
| Temperature gauge scale | no: romdrop has a gauge table of its own, which uses the same call |
| Live tuning | no: a tuning file must have no other patch in it |

**On these 24 newer calibrations romdrop's code sits where more of the extras go.** NC Patcher leaves those out and says so:

| Calibrations | Also left out |
|---|---|
| L862ED, LFFCED, LFFDED, LFGKEC, LFGMEC, LFGNEC | engine care |
| LFLGEC, LFLVEB, LFLWEB | engine care, radiator fan override |
| LFGJED, LFGKED, LFGMEE, LFGNEE, LFLEEC, LFLMEA, LFLMEC, LFLMED, LFLNEC, LFLPE0, LFLPEA, LFLPEB, LFLPEC, LFLPED, LFLREA | engine care, radiator fan override, shift controller (with rev-match), drive control, launch pops, exhaust flames, torque reserve and fast spark, live switches |

Every extra was built into a romdrop ROM of each of the 70 calibrations that have both a stock ROM and a romdrop patch. None of romdrop's bytes were changed, and the extras that can't go in are refused with the reason.

## What was checked
This part is about the ignition cut, rev-match, traction control and OBD live data. romdrop's own LFJ1EE patch was applied to a stock LFJ1EE ROM (as romdrop does), and the result was compared with what every patch here uses:

| Check | Result |
|---|---|
| Code romdrop changes vs. the code sites the patches hook | **No overlap.** romdrop changes 59 byte ranges; none touch the ignition-cut, rev-match or overrun hook sites, their literals, or the factory routines they rely on. |
| Free flash | **No overlap.** romdrop's added code is at `0xFB9D0`–`0xFC843`. The patches use `0xFD000`–`0xFD01F` (rev-match gearing), `0xFE000`–`0xFE19F`, `0xFE200`–`0xFEBFF` (ignition-cut overheat cap, rev-match, traction control), `0xFEC00`–`0xFEFFF` (OBD live data) and `0xFF000`–`0xFF3FF`. romdrop changes `0xF3E70`–`0xF3EA7`, `0xFB9D0`–`0xFC843` and 4 bytes at `0xFFC4C`, and nothing points into the patches' areas. |
| RAM | **No overlap** (from 0.9.24). romdrop uses `FFFFAB00`, `FFFFAC00`–`AC0D` (including the flex-fuel CAN buffer at `AC00`–`AC07`) and `FFFFAC18`–`AC3B`. The patches use `AC10`–`AC17`, `AC40`–`AC57` (traction control), `AC58` (ignition-cut hysteresis), `AC5C`–`AC6F` (rev-match) and `ACD0`–`ACE3`. Every way romdrop addresses its RAM was traced, including 16-bit addresses and moving pointers. |
| Installing | NC Patcher's installers accept a romdrop ROM for these patches. |
| Emulator tests | The ignition-cut, rev-match and overrun emulators all pass on the combined ROM. |
| Traction control (0.9.29+) | Hooks the same task slot as rev-match (checked above), uses only `AC40`–`AC4C` and `0xFE380`–`0xFE9FF`, and only reads the CAN wheel-speed buffer (romdrop's one CAN mailbox-table change, at `0x364D4`, is a different row from the wheel-speed row at `0x3644C`). Its emulator checks that it never writes romdrop's RAM. |

**Use 0.9.24 or later.** Up to 0.9.23, the rev-match on/off switch and clutch hold delay used RAM `AC18`–`AC21`, which romdrop also writes. On a romdrop ROM the two would have overwritten each other. If you saved a file with an older version, save it again with the current one. The rev-match emulator test now checks that the patch never writes to romdrop's RAM.

## Features that do the same job
| romdrop | Here | What to do |
|---|---|---|
| Launch control (Engine Limiter - Launch) | Ignition-cut launch control | Use **one**. romdrop's ships switched off (activation 8000 rpm). If you turn both on, two systems cut at once. |
| Flat shift (Engine Limiter - Flat Shift) | Ignition-cut flat-foot shift | Use **one**. romdrop's ships switched off (pedal threshold 200%). |
| Launch control spark retard | Ignition-cut timing retard | Only matters if romdrop's launch control is on. Ships at 0. |
| Speed limiter, RPM throttle cut | (none) | No interaction. |
| Flex fuel, speed density, fuel/spark blends | (none) | No interaction. |

## How to combine them
1. **Start from a stock read** and apply romdrop's patch first, the way romdrop does it.
2. **Then add the patches here** with NC Patcher (tab 2) or the scripts. They check every hook site holds the factory code before changing anything, and refuse otherwise.
3. **Flash with NC Patcher or NC Flash** (Full Flash the first time). Both recalculate the checksums.
4. **Add the tables** to your definition (NC Patcher's **Show the new tables in NC Flash**) so both sets of tables show up.
5. **Test each feature on its own** first, as described in each patch's doc.

## Limits of this check
- The table of checks above is for **LFJ1EE**. The extras were built into romdrop ROMs of 70 calibrations. Both used the romdrop patches that were available at the time: another romdrop version needs checking again.
- It's a code, flash and RAM comparison plus emulator tests. Test each feature carefully on your own car.
