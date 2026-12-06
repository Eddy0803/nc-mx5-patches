# Ignition-cut rev limiter, launch control and flat-foot shift (LFJ1EE)

Patch file: `patches/lfj1ee/lfj1ee_igncut.patch` (includes the shared COP coil trampoline at `0xFF400` when coil addresses are known). Settings: **Engine Limiter - RPM Ignition Cut** in NC Flash, or `scripts/upgrade_igncut.py`. Other calibrations get a `.patch` from `tools/port.py` / NC Patcher (not shipped in-tree).

## How the cut works
Above the cut point, **hard spark drops skip charging individual COP coils** through the shared coil-on-plug hook (same trampoline as [rotational idle](rotational-idle.md) / [traction control](traction-control.md) at `0xFF400`). While Enable > 0 and the cut’s hysteresis latch (`FFFFAC58`) is set, every firing’s coil charge is skipped so that cylinder misfires and RPM drops.
- **Fuel keeps flowing.** The factory fuel cut stays in place above it as a backstop.
- **Timing retard:** while cutting, spark advance on the cylinders that still fire is reduced by the retard table (existing RETARD path), which cuts torque further.
- **Factory behaviour kept:** the factory’s own short-dwell mode is left exactly as it was. Shared dwell is **not** shortened for the hard cut when coil addresses are known.
- **Status (0.9.66):** the COP coil-skip cut is emulator-tested but **not yet tested on a car**. Up to 0.9.65 the cut shortened the shared dwell instead, which is the method proven on an LFJ1EE car. Test the limiter, launch and flat shift on the car before relying on them. The factory itself skips the same coil routine per cylinder (from its own mask, and for every cylinder while ignition is disabled), so a skipped call is a state the ECU expects.
- **No coil addresses:** the nine manuals still waiting on a stock ROM for `coil_sched` / `coil_lit` keep the legacy shared-dwell shortening path (table `0xFE188`), for traction control's spark cuts too.

## Which cut point applies
| Situation | Cut point |
|---|---|
| **Clutch pressed, speed below the split speed** (stopped) and Launch RPM > 0 | **Launch RPM**: launch control |
| **Clutch pressed, speed at or above the split speed, pedal at or above the flat-shift minimum,** and Flat Shift RPM > 0 | **Flat Shift RPM**: flat-foot shift |
| Anything else | **RPM Fuel Cut** table (the factory rev limit, `0xC487C`) **+ Offset** |

- **Launch:** hold the clutch, floor it, and the revs hold at the launch RPM. Release the clutch and the normal limiter takes over.
- **Flat-foot shift:** keep your foot flat, clutch in, change gear, clutch out. While the clutch is in, the revs hold at the flat-shift RPM on the ignition cut alone. There's no fuel cut, even if you clutch in well above that RPM.
- **Normal shifts** (pedal below the flat-shift minimum) and **revving in neutral with the clutch up** use only the normal limiter.

### Overheat protection (optional)
If the coolant gets too hot, the cut point comes down so the engine can't be revved hard while overheating:
- **Below the start temperature** (110 °C by default) nothing changes.
- **Between the start and full temperatures** (110–120 °C) the cut point falls in a straight line from the cut point above to the **Limited RPM** (5000 by default).
- **At or above the full temperature** the cut point is the Limited RPM.
- It caps **every** cut point: the normal limiter, launch and flat shift. A lower launch or flat-shift RPM stays as it is.
- The code never lets it go below **3000 rpm**, so a bad table can't cut near idle.

It's **off by default** (Enable 0). Turn it on in NC Flash.

### Hysteresis (0.9.57)
Without hysteresis the cut switches off the moment RPM falls back below the cut point, so the limiter buzzes right on it. With **Hysteresis** set, once cutting has started it carries on until RPM falls that far **below** the cut point, then the sparks come back and it waits for the cut point again:
- **0 = off** (the default, and how it worked before 0.9.57).
- **Example:** limit 6700 rpm, Hysteresis 200: cutting starts above 6700 and stops below 6500, so the revs bounce between about 6500 and 6700 instead of sitting on 6700.
- It applies to **every** cut point: the normal limiter, launch and flat shift (and after the overheat cap).
- **At most 500 rpm**, enforced in the code too. A larger value doesn't make the limiter safer: each cut lasts longer, more unburnt fuel reaches the exhaust, and the bounce is harsher. 100–250 rpm is a sensible range to try.
- Traction control's spark cuts don't use it: TC makes its own cut decision. The coil hook uses this latch for ignition-cut hard COP skips (with Enable).

## Tables (`Engine Limiter - RPM Ignition Cut`)
| Address | Table | Default |
|---|---|---|
| `0xFE180` | Enable (0/1) | 1 |
| `0xFE184` | Offset from RPM Fuel Cut, rpm | −300 |
| `0xFE188` | Coil dwell while cutting, ms (legacy / no-coil fallback only; ignored when COP skips are used) | 0.3 |
| `0xFE18C` | Timing retard while cutting, degrees (0 = off) | 5 |
| `0xFE194` | Launch control RPM (0 = off) | 0 |
| `0xFE190` | Flat shift RPM (0 = off) | 0 |
| `0xFE198` | Launch / flat-shift split speed, km/h | 10 |
| `0xFE19C` | Flat shift minimum pedal, % | 80 |
| `0xFE1B0` | Hysteresis: keep cutting until RPM falls this far below the cut point, rpm (0 = off, 500 maximum in code) | 0 |

### Tables (`Engine Limiter - Overheat Protection`)
| Address | Table | Default |
|---|---|---|
| `0xFE1A0` | Enable (0/1) | 0 |
| `0xFE1A4` | Start temp, °C: the limit begins above this | 110 |
| `0xFE1A8` | Full temp, °C: Limited RPM at and above this | 120 |
| `0xFE1AC` | Limited RPM (3000 minimum in code) | 5000 |

**Why these defaults:**
- **Offset:** an ignition cut just below the fuel cut (−50 rpm) kept falling into the fuel cut's on/off band. −300 keeps them apart.
- **Dwell table:** kept for calibrations without COP coil addresses and for binary layout; with the shared coil hook it is unused.

**Rev limit:** to change it, change the factory **RPM Fuel Cut** table. The ignition cut follows it at the offset.

**Example:** launch 4,500, flat shift 5,300: `python scripts/upgrade_igncut.py your.bin LAUNCH=4500 FS=5300`.

## Testing
Somewhere safe, with a datalog running (RPM, speed, pedal, fuel pulse width, spark advance):
1. **Limiter:** in a low gear, rev to the limit. RPM should hold about 300 rpm below the RPM Fuel Cut value, with **fuel pulse width staying above 0** and spark advance dropping by the retard amount. Fuel pulse width at 0 means the fuel cut, not the ignition cut. With Hysteresis set, RPM should bounce between the cut point and that much below it.
2. **Launch** (stopped, clutch in, pedal floored): RPM holds at the launch RPM. Release the clutch and it's gone.
3. **Flat shift** (above the split speed, full throttle, clutch in): RPM falls to and holds at the flat-shift RPM, with no fuel-cut rows during the shift.

## Risks
- **Hot catalytic converter.** Fuel is still injected while cutting, so unburnt fuel reaches the exhaust: expect pops and bangs, and keep time on the limiter short. More retard makes it worse.
- **Overshoot.** The cut reacts slightly late, so RPM can overshoot once when the limit is first reached.

## How it's built
- **Overheat protection and hysteresis:** the shared cut check calls the routine at `0xFE200` just before comparing RPM with the cut point. That routine reads the coolant temperature (`FFFF6D44` on LFJ1EE) and lowers the cut point when it's hot (calibrations ported without a confident coolant-temperature address get the ignition cut without it). It then lowers the cut point by the Hysteresis if the cut was on last time, and records whether RPM is above the result in the latch byte `FFFFAC58` (1 = cutting). The cut check compares the same RPM with the same cut point, so the latch and the cut always agree. Updating from an earlier version rewrites this routine in place and keeps your settings, with Hysteresis 0.
- **Dwell hook:** the factory short-dwell flag test at `0x50D00` becomes a call (via literal `0x50DDC`) to the dwell routine at `0xFE000`. With COP, it still runs CUTCHK (to keep the latch current) but returns the normal dwell map; hard cuts are coil skips.
- **Spark hook:** the load of a factory spark-advance term (`FFFF7D68`) at `0x4DAE8` becomes a call (via literal `0x4DCC0`) to the retard routine, which returns that term minus the retard while cutting.
- **COP coil hook:** installing the ignition cut calls `ensure_coil_hook` so the trampoline at `0xFF400` is present when `coil_sched` / `coil_lit` are known (soft-fails otherwise — shared-dwell fallback, no fake addresses). While Enable > 0 and latch `FFFFAC58` is set, each coil-charge call skips that cylinder (highest priority on the shared hook; also drains one TC pending so stacked TC cuts do not burst after the limiter).
- **Fixed address:** the retard routine stays at `0xFE0AE` (with COP, the cut check is padded where the TC flag test is on calibrations without coil addresses). Traction control from 0.9.65 and earlier calls it there, so a file whose ignition cut is updated without refreshing TC keeps working.
- **Cut check:** one shared routine, used by dwell (latch update) and retard. It reads RPM, speed, pedal and the clutch switch. The only RAM it writes is the hysteresis latch, one byte at `FFFFAC58`, unused by the factory software and romdrop (every port checks it).
- **Checksums:** code `0xFE000`–`0xFE17F`, tables `0xFE180`–`0xFE1B3`, cut-point routine `0xFE200`–`0xFE2FF`, in flash the factory software doesn't use or checksum. The two hooks are in checksummed blocks, so the flashing tool must recalculate the checksums.

`scripts/build_igncut.py` contains the exact code. To check the logic, run `tests/igncut_emu.py` (synthetic LFJ1EE, or pass a patched ROM).
