# Port report: LF9HEE

Pre-ported and bundled with NC Patcher. Generated 2026-11-27 from a stock LF9HEE ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.**

## Built
- `lf9hee_igncut.patch` - ignition-cut limiter, launch control, flat-foot shift
- `lf9hee_downshift_revmatch.patch` - rev-match, upshift hold, anti-stall
- overrun crackle: withdrawn 19 Dec 2026 (drive control's Ford burble takes its place; the patch file is gone)
- traction control: available (installed with NC Patcher or `scripts/build_tc.py`; no .patch file)
- `addresses.json` - the addresses below; `lf9hee_custom_tables.xml` - NC Flash / EcuFlash table definitions

## Warnings and what you still have to do
- two-path throttle software: the engine-side pedal 0xFFFF6CCC is written by two copy routines, one per task list: 0x39024 copies the pedal stage 0xFFFF6CD0 (task literal 0x121c0), 0x3902E copies the processed value 0xFFFFA314 (task literal 0x13b74). Rev-match and traction control take over both (a second entry point each), so the throttle request is always max(that path, the rev-match blip). Test rev-match carefully.
- overrun RAM 0xFFFFACD0-E3 looks referenced at: 0xFFFFACD0 by mov.w at 0x943D2 - check with tools/dis.py whether that is real code (data tables can look like mov.w).
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.
- rev-match gearing (RPM per km/h) was calculated from this ROM's 6-speed manual ratios and final drive (122.3, 72.2, 50.7, 38.8, 33, 27.4) assuming stock tyre size - check it against a datalog (docs/rev-match.md) if you run different tyres.

## Ford-derived extras

Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).

| Name | LFJ1EE | LF9HEE |
|---|---|---|
| eng_load | `0xFFFF6F44` | `0xFFFF6F74` |
| idle_target | `0xFFFF7130` | `0xFFFF7164` |
| lambda_meas | `0xFFFF6E34` | `0xFFFF6E64` |
| lambda_want | `0xFFFF7880` | `0xFFFF78AC` |
| fuel_gmul | `0xFFFF745C` | `0xFFFF7484` |
| dwell_ram | `0xFFFF4D98` | `0xFFFF4D94` |
| fuel_lit | `0x17C04` | `0x18384` |
| fuel_fn | `0x42D26` | `0x4386A` |
| sched_lit | `0x19E44` | `0x1A654` |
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
| Name | LFJ1EE | LF9HEE | How found |
|---|---|---|---|
| rpm | `0xFFFF6D5C` | `0xFFFF6D88` | vote; 37/37 references agree |
| speed | `0xFFFF6D04` | `0xFFFF6D30` | vote; 36/36 references agree |
| pedal_in | `0xFFFF56C8` | `0xFFFF6CD0` | vote; 7/7 references agree |
| pedal_out | `0xFFFF6CA4` | `0xFFFF6CCC` | vote; 7/7 references agree |
| clutch | `0xFFFF7100` | `0xFFFF7130` | vote; 12/12 references agree |
| brake | `0xFFFF70EE` | `0xFFFF711E` | vote; 33/33 references agree |
| dwell_flag | `0xFFFF7346` | `0xFFFF7374` | site; 37/38 references agree |
| spark_term | `0xFFFF7D68` | `0xFFFF7D94` | site; 2/2 references agree |
| cruise_flag | `0xFFFF585E` | `0xFFFF5866` | site; 27/27 references agree |
| fuel_cut_rpm | `0xC487C` | `0xC49C4` | site; 1/1 references agree |
| factory_short_dwell | `0xBB9FC` | `0xBB5D4` | site; 1/1 references agree |
| ect | `0xFFFF6CC8` | `0xFFFF6CF4` | vote; 33/35 references agree |
| dfco_mult | `0xFFFF7560` | `0xFFFF7588` | site; 13/13 references agree |
| spark2_term | `0xFFFF9F74` | `0xFFFF9F38` | site (a term of the spark-advance sum) |
| dwell_site | `0x50D00` | `0x51858` | code site |
| spark_site | `0x4DAE8` | `0x4E640` | code site |
| pedal_copy | `0x387F8` | `0x39024` | code site |
| crosscheck_lit | `0xB61F0` | `0xB6314` | code site |
| spark2_site | `0x4DAF4` | `0x4E64C` | code site |
| dfco_routine | `0x45940` | `0x46380` | code site |
| dfco_lit | `0x1384C` | `0x13F60` | code site |
| pedal for the flat-shift check | `0xFFFF56C8` | `0xFFFF56C4` | vote (pedal sensor) |
| task_literals | `0x11B00`, `0x134D4` | `0x121C0` | literals pointing to the pedal copy |
| pedal stage (path 1 source) | - | `0xFFFF6CD0` | two-path software: what the first copy copies |
| pedal_copy2 | - | `0x3902E` | two-path software: second copy routine |
| pedal_in2 | - | `0xFFFFA314` | two-path software: processed value the second copy copies |
| task_literals2 | - | `0x13B74` | literal pointing to the second copy |
| id_offset | `0xB8046` | `0xB8046` | calibration ID string |

## Bytes the patches change
`121C1-121C3`, `13B75-13B77`, `13F61-13F62`, `4E642-4E653`, `4E818-4E823`, `51858-51871`, `51935-51937`, `B6316-B6317`, `FE000-FE117`, `FE180-FE1AF`, `FE201-FE26F`, `FE2FC-FE347`, `FE350-FE39E`, `FE3B8-FE3BF`, `FE400-FE773`, `FE7C0-FE7D3`, `FE800-FE977`, `FE9C0-FE9CB`, `FF000-FF037`, `FF040-FF06D`, `FF080-FF33B`, `FF3F0-FF3FB`

## Emulator output
- `igncut_emu.py`: ALL PASS
- `revemu.py`: ALL PASS
- `overrun_emu.py`: ALL PASS
- `tc_emu.py`: ALL PASS

## Next steps
1. Confirm the clutch and brake addresses on the car (RAM snapshots).
2. Set your gearing in the rev-match RPM-per-km/h table.
3. Add the table definitions to NC Flash / EcuFlash.
4. Apply the patches to your ROM.
5. Full Flash, then test one feature at a time with a datalog (docs/ignition-cut.md, docs/rev-match.md).

## Review of the RAM warnings
- overrun RAM 0xFFFFACD0 "referenced by mov.w at 0x943D2": checked by hand - that location is inside a table of 32-bit ROM addresses (data), so the "mov.w" is the low half of a stored address, not an instruction, and the value is never used as a RAM address. False alarm.
