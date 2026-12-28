# Port report: LFG7EG

Pre-ported and bundled with NC Patcher. Generated 2026-11-27 from a stock LFG7EG ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.**

## Built
- `lfg7eg_igncut.patch` - ignition-cut limiter, launch control, flat-foot shift
- `lfg7eg_downshift_revmatch.patch` - rev-match, upshift hold, anti-stall
- overrun crackle: withdrawn 19 Dec 2026 (drive control's Ford burble takes its place; the patch file is gone)
- traction control: available (installed with NC Patcher or `scripts/build_tc.py`; no .patch file)
- `addresses.json` - the addresses below; `lfg7eg_custom_tables.xml` - NC Flash / EcuFlash table definitions

## Warnings and what you still have to do
- rev-match RAM 0xFFFFAC10-17 / AC50-59 appears to be referenced at: 0xFFFFAC14 by mov.w at 0x94C92 - check with tools/dis.py whether that is real code (data tables can look like mov.w).
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.
- rev-match gearing (RPM per km/h) was calculated from this ROM's 6-speed manual ratios and final drive (138.4, 82, 59.5, 42.7, 36.3, 30.2) assuming stock tyre size - check it against a datalog (docs/rev-match.md) if you run different tyres.
- traction-control RAM 0xFFFFAC40-4C appears to be referenced at: 0xFFFFAC48 by mov.w at 0x94CB6 - check with tools/dis.py whether that is real code (data tables can look like mov.w).

## Ford-derived extras

Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).

| Name | LFJ1EE | LFG7EG |
|---|---|---|
| eng_load | `0xFFFF6F44` | `0xFFFF6F44` |
| idle_target | `0xFFFF7130` | `0xFFFF7130` |
| lambda_meas | `0xFFFF6E34` | `0xFFFF6E34` |
| lambda_want | `0xFFFF7880` | `0xFFFF7880` |
| fuel_gmul | `0xFFFF745C` | `0xFFFF745C` |
| dwell_ram | `0xFFFF4D98` | `0xFFFF4D98` |
| fuel_lit | `0x17C04` | `0x17C04` |
| fuel_fn | `0x42D26` | `0x42D26` |
| sched_lit | `0x19E44` | `0x19E44` |
| sched | `0x9E4E` | `0x9E4E` |
| per-firing dwell cut flash | `0xFB400` | `0xFB400` |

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
| Name | LFJ1EE | LFG7EG | How found |
|---|---|---|---|
| rpm | `0xFFFF6D5C` | `0xFFFF6D5C` | vote; 40/40 references agree |
| speed | `0xFFFF6D04` | `0xFFFF6D04` | vote; 39/39 references agree |
| pedal_in | `0xFFFF56C8` | `0xFFFF56C8` | vote; 9/9 references agree |
| pedal_out | `0xFFFF6CA4` | `0xFFFF6CA4` | vote; 10/10 references agree |
| clutch | `0xFFFF7100` | `0xFFFF7100` | vote; 13/13 references agree |
| brake | `0xFFFF70EE` | `0xFFFF70EE` | vote; 34/34 references agree |
| dwell_flag | `0xFFFF7346` | `0xFFFF7346` | site; 40/40 references agree |
| spark_term | `0xFFFF7D68` | `0xFFFF7D68` | site; 2/2 references agree |
| cruise_flag | `0xFFFF585E` | `0xFFFF585E` | site; 28/28 references agree |
| fuel_cut_rpm | `0xC487C` | `0xC487C` | site; 1/1 references agree |
| factory_short_dwell | `0xBB9FC` | `0xBB9FC` | site; 1/1 references agree |
| ect | `0xFFFF6CC8` | `0xFFFF6CC8` | vote; 40/40 references agree |
| dfco_mult | `0xFFFF7560` | `0xFFFF7560` | site; 14/14 references agree |
| spark2_term | `0xFFFF9F74` | `0xFFFF9F74` | site (a term of the spark-advance sum) |
| dwell_site | `0x50D00` | `0x50D00` | code site |
| spark_site | `0x4DAE8` | `0x4DAE8` | code site |
| pedal_copy | `0x387F8` | `0x387F8` | code site |
| crosscheck_lit | `0xB61F0` | `0xB6204` | code site |
| spark2_site | `0x4DAF4` | `0x4DAF4` | code site |
| dfco_routine | `0x45940` | `0x45940` | code site |
| dfco_lit | `0x1384C` | `0x1384C` | code site |
| task_literals | `0x11B00`, `0x134D4` | `0x11B00`, `0x134D4` | literals pointing to the pedal copy |
| id_offset | `0xB8046` | `0xB8046` | calibration ID string |

## Bytes the patches change
`11B01-11B03`, `134D5-134D7`, `1384D-1384F`, `4DAEA-4DAFB`, `4DCC0-4DCCB`, `50D00-50D19`, `50DDD-50DDF`, `B6206-B6207`, `FE000-FE117`, `FE180-FE1AF`, `FE201-FE26F`, `FE2FC-FE347`, `FE350-FE39E`, `FE3BC-FE3BF`, `FE400-FE773`, `FE800-FE977`, `FF000-FF037`, `FF040-FF06D`, `FF080-FF33B`, `FF3F0-FF3FB`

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
- rev-match RAM 0xFFFFAC14 "referenced by mov.w at 0x94C92": checked by hand - that location is inside a table of 32-bit ROM addresses (data), so the "mov.w" is the low half of a stored address, not an instruction, and the value is never used as a RAM address. False alarm.
- traction-control RAM 0xFFFFAC48 "referenced by mov.w at 0x94CB6": checked by hand - that location is inside a table of 32-bit ROM addresses (data), so the "mov.w" is the low half of a stored address, not an instruction; the word it "loads" is the low half of the ROM address 0x000DAC48, not the RAM byte. Not a real reference.
