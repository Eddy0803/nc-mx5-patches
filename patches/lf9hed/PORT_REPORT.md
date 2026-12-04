# Port report: LF9HED

Pre-ported and bundled with NC Patcher. Regenerated 2026-12-04 from a stock LF9HED ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.** **Not tested on a car.**

## Built
- ignition-cut limiter, launch control, flat-foot shift
- rev-match, upshift hold, anti-stall (factory pedal-override, alt instruction order)
- timed overrun crackle
- traction control: available (same task slot as rev-match; COP spark cuts via coil hook)
- rotational idle: full (COP rotating cuts + air bump at `0xFC900`)
- `addresses.json`; `lf9hed_custom_tables.xml`

## Warnings and what you still have to do
- Rev-match uses the factory pedal-override routine at `0x38E98` (calibration byte `0xBACA6`, currently 0). While that byte is 0, rev-match / TC / air bump run normally; if it is ever set, every call is handed back to the untouched factory routine.
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.
- overrun crackle: its duration is counted in calls of the decel fuel-cut task, assumed 90 per second (table "Overrun - Task calls per second"). Time a burst on the car and correct that table if it is off.

## Addresses
| Name | LF9HED | Notes |
|---|---|---|
| pedal_copy | `0x38E98` | factory override (alt shape) |
| pedal_override | `0xBACA6` | currently 0 |
| task_literals | `0x121B4`, `0x13BB0` | |
| coil_sched / coil_lit | `0x09F04` / `0x1AED0` | COP hook |
| wheel_speeds | `0xFFFF6A94` | CAN 0x4B0 |
| tc_ok | true | |

## Emulator output
- `igncut_emu.py`: ALL PASS
- `revemu.py`: ALL PASS
- `overrun_emu.py`: ALL PASS
- `tc_emu.py`: ALL PASS
- `rotidle_emu.py`: ALL PASS
