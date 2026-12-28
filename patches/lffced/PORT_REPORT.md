# Port report: LFFCED

Pre-ported and bundled with NC Patcher. Generated 2026-11-27 from a stock LFFCED ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.**

## Built
- `lffced_igncut.patch` - ignition-cut limiter, launch control, flat-foot shift
- `lffced_downshift_revmatch.patch` - rev-match, upshift hold, anti-stall
- overrun crackle: withdrawn 19 Dec 2026 (drive control's Ford burble takes its place; the patch file is gone)
- traction control: available (installed with NC Patcher or `scripts/build_tc.py`; no .patch file)
- `addresses.json` - the addresses below; `lffced_custom_tables.xml` - NC Flash / EcuFlash table definitions

## Warnings and what you still have to do
- two-path throttle software: the engine-side pedal 0xFFFF6CF8 is written by two copy routines, one per task list: 0x39D8A copies the pedal stage 0xFFFF6CFC (task literal 0x16b00), 0x39D94 copies the processed value 0xFFFFA768 (task literal 0x186a4). Rev-match and traction control take over both (a second entry point each), so the throttle request is always max(that path, the rev-match blip). Test rev-match carefully. The pedal stage has a factory pedal override (calibration byte 0xBACA6, currently 0); while it is not 0, both copies run unchanged.
- overrun RAM 0xFFFFACD0-E3 looks referenced at: 0xFFFFACD0 by mov.w at 0x17B12 - check with tools/dis.py whether that is real code (data tables can look like mov.w).
- rev-match RAM 0xFFFFAC10-17 / AC50-59 appears to be referenced at: 0xFFFFAC58 by mov.w at 0x16786 - check with tools/dis.py whether that is real code (data tables can look like mov.w).
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.
- rev-match gearing (RPM per km/h) was calculated from this ROM's 6-speed manual ratios and final drive (122.3, 72.2, 50.7, 38.8, 33, 27.4) assuming stock tyre size - check it against a datalog (docs/rev-match.md) if you run different tyres.

## Ford-derived extras

Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).

| Name | LFJ1EE | LFFCED |
|---|---|---|
| eng_load | `0xFFFF6F44` | `0xFFFF6F9C` |
| idle_target | `0xFFFF7130` | `0xFFFF7020` |
| lambda_meas | `0xFFFF6E34` | `0xFFFF6E8C` |
| lambda_want | `0xFFFF7880` | `0xFFFF7988` |
| fuel_gmul | `0xFFFF745C` | `0xFFFF74D4` |
| dwell_ram | `0xFFFF4D98` | `0xFFFF41D0` |
| fuel_lit | `0x17C04` | `0x1D348` |
| fuel_fn | `0x42D26` | `0x44C52` |
| sched_lit | `0x19E44` | `0x20BA8` |
| sched | `0x9E4E` | `0x8B64` |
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
| Name | LFJ1EE | LFFCED | How found |
|---|---|---|---|
| rpm | `0xFFFF6D5C` | `0xFFFF6DB4` | vote; 36/36 references agree |
| speed | `0xFFFF6D04` | `0xFFFF6D5C` | vote; 32/33 references agree |
| pedal_in | `0xFFFF56C8` | `0xFFFF6CFC` | vote; 6/7 references agree |
| pedal_out | `0xFFFF6CA4` | `0xFFFF6CF8` | vote; 7/7 references agree |
| clutch | `0xFFFF7100` | `0xFFFF723E` | vote; 12/12 references agree |
| brake | `0xFFFF70EE` | `0xFFFF722E` | vote; 31/32 references agree |
| dwell_flag | `0xFFFF7346` | `0xFFFF73C4` | site; 35/36 references agree |
| spark_term | `0xFFFF7D68` | `0xFFFF7C0C` | site; 1/2 references agree |
| cruise_flag | `0xFFFF585E` | `0xFFFF522A` | site; 27/27 references agree |
| fuel_cut_rpm | `0xC487C` | `0xC49E0` | site; 1/1 references agree |
| factory_short_dwell | `0xBB9FC` | `0xBB5D4` | site; 1/1 references agree |
| ect | `0xFFFF6CC8` | `0xFFFF6D20` | vote; 33/34 references agree |
| dfco_mult | `0xFFFF7560` | `0xFFFF75CC` | site; 9/9 references agree |
| spark2_term | `0xFFFF9F74` | `0xFFFF7C38` | site (a term of the spark-advance sum) |
| dwell_site | `0x50D00` | `0x4F542` | code site |
| spark_site | `0x4DAE8` | `0x4FDE8` | code site |
| pedal_copy | `0x387F8` | `0x39D8A` | code site |
| crosscheck_lit | `0xB61F0` | `0xB63CC` | code site |
| spark2_site | `0x4DAF4` | `0x4FDF4` | code site |
| dfco_routine | `0x45940` | `0x476FC` | code site |
| dfco_lit | `0x1384C` | `0x18A90` | code site |
| pedal_override | - | `0xBACA6` | calibration byte of the factory pedal override in the pedal copy |
| pedal for the flat-shift check | `0xFFFF56C8` | `0xFFFF5318` | vote (pedal sensor) |
| task_literals | `0x11B00`, `0x134D4` | `0x16B00` | literals pointing to the pedal copy |
| pedal stage (path 1 source) | - | `0xFFFF6CFC` | two-path software: what the first copy copies |
| pedal_copy2 | - | `0x39D94` | two-path software: second copy routine |
| pedal_in2 | - | `0xFFFFA768` | two-path software: processed value the second copy copies |
| task_literals2 | - | `0x186A4` | literal pointing to the second copy |
| id_offset | `0xB8046` | `0xB8046` | calibration ID string |

## Bytes the patches change
`16B01-16B03`, `186A5-186A7`, `18A91-18A93`, `4F542-4F55B`, `4F625-4F627`, `4FDEA-4FDFB`, `4FFC4-4FFCF`, `B63CE-B63CF`, `FE000-FE117`, `FE180-FE1AF`, `FE201-FE26F`, `FE2FC-FE347`, `FE350-FE39E`, `FE3B8-FE3BF`, `FE400-FE787`, `FE7C0-FE7E7`, `FE800-FE977`, `FE9C0-FE9CB`, `FF000-FF037`, `FF040-FF06D`, `FF080-FF33B`, `FF3F0-FF3FB`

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
- overrun RAM 0xFFFFACD0 "referenced by mov.w at 0x17B12": checked by hand - that location is inside a table of 32-bit ROM addresses (data), so the "mov.w" is the low half of a stored address, not an instruction, and the value is never used as a RAM address. False alarm.
- rev-match RAM 0xFFFFAC58 "referenced by mov.w at 0x16786": checked by hand - that location is inside a table of 32-bit ROM addresses (data), so the "mov.w" is the low half of a stored address, not an instruction; the word it "loads" is the low half of the ROM address 0x000AAC58, not the RAM byte. Not a real reference.
