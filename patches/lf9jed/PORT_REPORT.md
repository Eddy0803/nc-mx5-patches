# Port report: LF9JED

Pre-ported and bundled with NC Patcher. Regenerated 2026-12-04 from a stock LF9JED ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.**

## Built
- ignition-cut limiter, launch control, flat-foot shift
- rev-match, upshift hold, anti-stall (factory pedal-override, alt instruction order)
- overrun crackle: withdrawn 19 Dec 2026 (drive control's Ford burble takes its place)
- traction control: available (same task slot as rev-match; COP spark cuts via coil hook)
- `addresses.json`; `lf9jed_custom_tables.xml`

## Warnings and what you still have to do
- Rev-match uses the factory pedal-override routine at `0x38E98` (calibration byte `0xBACA6`, currently 0). While that byte is 0, rev-match / TC / air bump run normally; if it is ever set, every call is handed back to the untouched factory routine.
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.

## Ford-derived extras

Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).

| Name | LFJ1EE | LF9JED |
|---|---|---|
| eng_load | `0xFFFF6F44` | `0xFFFF6F5C` |
| idle_target | `0xFFFF7130` | `0xFFFF714C` |
| lambda_meas | `0xFFFF6E34` | `0xFFFF6E4C` |
| lambda_want | `0xFFFF7880` | `0xFFFF7894` |
| fuel_gmul | `0xFFFF745C` | `0xFFFF746C` |
| dwell_ram | `0xFFFF4D98` | `0xFFFF4D94` |
| fuel_lit | `0x17C04` | `0x18304` |
| fuel_fn | `0x42D26` | `0x4364A` |
| sched_lit | `0x19E44` | `0x1A554` |
| sched | `0x9E4E` | `0x9F82` |
| per-firing dwell cut flash | `0xFB400` | `0xE3C00` |

## Live tab features, engine care and live tuning

- radiator fan override: available
- engine care: available
- 95 / 99 octane maps: available
- live switches: available
- ghost cam: available
- live tuning: available
- temperature gauge scale: available
- pedal smoothing (in drive control): available
- torque reserve and fast spark, ECU torque in the datalog, traction control through the ECU's torque limit: available
- torque-demand pedal: available
- fuel cutoff switch: available
- injector learning: available

## Addresses
| Name | LF9JED | Notes |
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
