# Rotational idle (lumpy / "big cam" idle)

**Status: emulator-tested, not yet tested on a car.** Off by default.

**Press the DSC/TCS button once** so DSC/TCS is off (TCS OFF light on — same latched TCS-off byte as overrun sport mode) and the ECU **skips charging individual coil-on-plug coils** on a rotating pattern while holding near **Target RPM** with **extra air**. **Press again** so DSC/TCS is back on and it stops. Fuel keeps flowing on the skipped cylinders, so keep bursts of testing short — sustained use heats the catalyst.

## How it works

### Activation
Engaged while DSC/TCS is **off** (TCS-off byte matches the overrun capture at `FF068`–`FF06D`). That byte is the ECU's latched view of the DSC button after a press (TCS OFF light on), not a hold-while-pressed or edge-only signal — so the patch gates on that state directly (no separate edge-detect latch). Press again so DSC/TCS is on and it stops at once. Holding the button also lights TCS OFF and counts as off, same as overrun. Also gated by Enable, Max Pedal, Max Speed, Max RPM, Min Coolant, and brake up.

### Per-cylinder COP hook (LFJ1EE)
The factory coil-charge scheduler at `0x9DD0` is called **once per firing** with `r4 = cylinder index 0..3`. It programs the ATU channel table at `0x10CDC` (four 24-byte records, bitmasks 1/2/4/8). Rotational idle replaces the task-list literal at `0x1A7C0` so that scheduler runs through our hook first:

1. Task (while DSC/TCS off): set engaged, raise engine-side pedal to **Air Pedal %**.
2. Coil hook (shared trampoline at `0xFF400`, priority **igncut → TC → rotidle**): if engaged and RPM is above **Target RPM** (or still in the 50 rpm anti-chatter band below Target once cutting has started), skip coil charge on a rotating pattern. Below that threshold, charge normally (air alone lifts rpm).
3. Pattern: a free-running counter cycles `0 .. Period-1`. While the counter is `< Cylinders per cut`, this firing’s coil charge is **skipped** (early return — no ATU program). Otherwise the factory scheduler runs as normal.
4. The cylinder index of the last cut is stored in RAM (as cyl+1; 0 = none yet) for checks and TC same-cylinder deferral.

**Period is always odd (3–15)** so cuts walk all four cylinders (default **5**). Even values are bumped up.

The shared dwell routine at `0x50CFA` only writes **one** dwell time for all coils — it is **not** per-cylinder — so cuts do **not** go through the ignition-cut dwell chain.

The same coil hook also services:
- **Ignition-cut** hard spark drops (highest priority): while igncut Enable > 0 and hysteresis latch `FFFFAC58` is set, every firing’s coil charge is skipped. One TC pending is drained per such firing so leftovers do not burst after the limiter releases. Does not touch rotidle’s cut-regime latch.
- **Traction-control** spark cuts: TC queues a pending count at `FFFFAC4E`; each consumed pending skips that firing’s cylinder. If this cylinder is the same as the last cut, the pending is deferred so cuts keep walking the firing order. Does not touch rotidle’s cut-regime latch.

### Air bump
When the calibration has a pedal-copy task slot (same as rev-match / TC), a second hook at `0xFC900` raises the engine-side pedal to **Air Pedal %** while DSC/TCS is off — more air than a stock idle at Target RPM. Hard-capped at 12% in code. **Max Time** stops air+cuts after N seconds (hard-capped at 30 s) until you turn DSC/TCS back on / blip / brake / move (lockout clears when gates fail). (`0xFD200`–`0xFD3FF` is rev-match clutch-slip protection.)

## Install

```
python scripts/build_rotidle.py stock.bin EN=1
python scripts/build_rotidle.py "stock - rotidle.bin" TARGET=1250 AIRPED=8 PERIOD=5 NCUT=1 MAXT=15
python scripts/build_rotidle.py "stock - rotidle.bin" remove
```

Needs `coil_sched` / `coil_lit` in the address set (built in for LFJ1EE), and the TCS byte set in NC Patcher tab 1 (same as overrun). Emulator: `python tests/rotidle_emu.py`.

## Tables (`Spark - Rotational Idle`)
| Address | Table | Default |
|---|---|---|
| `FF580` | Enable | 0 |
| `FF584` | Period (cut every N events, **odd** 3–15) | 5 |
| `FF588` | Cylinders per cut (1 or 2) | 1 |
| `FF58C` | Target RPM (hold near this; cuts when at/above) | 1250 |
| `FF590` | Max RPM | 2000 |
| `FF594` | Max Pedal % | 5 |
| `FF598` | Max Speed km/h | 10 |
| `FF59C` | Min Coolant °C | 70 |
| `FF5A4` | Air Pedal % (extra air while DSC/TCS off; hard cap 12) | 8 |
| `FF5B0` | Max Time, s (lockout; hard cap 30) | 15 |

## Always off when
- Enable 0, or DSC/TCS on (TCS OFF light off)
- Pedal above Max Pedal, speed above Max Speed, RPM above Max RPM
- Coolant below Min Coolant (when the port knows ECT)
- Brake pressed
- After Max Time until gates fail once (turn DSC/TCS back on)

## Flash / RAM
- Coil hook `0xFF400`–`0xFF57F`, tables `0xFF580`–`0xFF5BF`
- Air/gates task `0xFC900`–`0xFCAFF` (when available)
- `FF5A8` = pointer to the factory coil scheduler
- RAM `FFFFACE8`: counter, cut-regime latch (ACE9), engaged, lockout, engage-calls, last cut cylinder+1 (ACF0)
- TC pending cuts `FFFFAC4E` (written by TC, consumed here; also drained during igncut hard cuts)
- Ignition-cut hard cuts via Enable `FE180` + latch `FFFFAC58` (written by igncut, consumed here)
- Coil hook version byte `FF5AC` = 7 (priority + Target hysteresis + same-cyl TC defer)

## Testing
1. Install with Enable 0, Full Flash, confirm normal idle. Set the TCS byte in NC Patcher tab 1.
2. Enable 1, Target 1250, Period 5, Cylinders 1, Air Pedal 8. Parked, warm, feet off.
3. Press DSC/TCS once (TCS OFF light on): idle should rise with extra air and lope near 1250. Press again (DSC/TCS on): it must stop at once.
4. Datalog misfire counts per cylinder — all four should rise over time while engaged.
5. Leave it engaged past Max Time: it must lock out until you turn DSC/TCS back on and off again.

## Risks
- **Catalyst heat** from unburnt fuel on skipped sparks — do not leave it cracking for long.
- **Not car-proven.** Emulator pass means the pattern, DSC/TCS-off gates, air bump and lockout do what the tables say.
