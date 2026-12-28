# Port report: LF9VEB

Pre-ported and bundled with NC Patcher. Generated 2026-11-27 from a stock LF9VEB ROM and the stock LFJ1EE reference.

**Emulators: ALL PASS.**

## Built
- `lf9veb_igncut.patch` - ignition-cut limiter, launch control, flat-foot shift
- `lf9veb_downshift_revmatch.patch` - rev-match, upshift hold, anti-stall
- overrun crackle: withdrawn 19 Dec 2026 (drive control's Ford burble takes its place; the patch file is gone)
- traction control: available (installed with NC Patcher or `scripts/build_tc.py`; no .patch file)
- `addresses.json` - the addresses below; `lf9veb_custom_tables.xml` - NC Flash / EcuFlash table definitions

## Warnings and what you still have to do
- the pedal copy has a factory pedal override, switched on by calibration byte 0xBAF9E (currently 0). Rev-match only runs while that byte is 0; when it is not 0 the factory routine runs unchanged.
- The clutch and brake addresses come from code similarity: CONFIRM on the car with RAM snapshots before relying on them.
- rev-match gearing (RPM per km/h) was calculated from this ROM's 6-speed manual ratios and final drive (138.4, 82, 59.5, 42.7, 36.3, 28.6) assuming stock tyre size - check it against a datalog (docs/rev-match.md) if you run different tyres.

## Ford-derived extras

Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).

| Name | LFJ1EE | LF9VEB |
|---|---|---|
| eng_load | `0xFFFF6F44` | `0xFFFF6F6C` |
| idle_target | `0xFFFF7130` | `0xFFFF715C` |
| lambda_meas | `0xFFFF6E34` | `0xFFFF6E5C` |
| lambda_want | `0xFFFF7880` | `0xFFFF78B0` |
| fuel_gmul | `0xFFFF745C` | `0xFFFF74BC` |
| dwell_ram | `0xFFFF4D98` | `0xFFFF4D94` |
| fuel_lit | `0x17C04` | `0x187D4` |
| fuel_fn | `0x42D26` | `0x442E6` |
| sched_lit | `0x19E44` | `0x1AA78` |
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
| Name | LFJ1EE | LF9VEB | How found |
|---|---|---|---|
| rpm | `0xFFFF6D5C` | `0xFFFF6D84` | vote; 36/36 references agree |
| speed | `0xFFFF6D04` | `0xFFFF6D2C` | vote; 32/33 references agree |
| pedal_in | `0xFFFF56C8` | `0xFFFF56C4` | vote; 8/8 references agree |
| pedal_out | `0xFFFF6CA4` | `0xFFFF6CCC` | vote; 8/8 references agree |
| clutch | `0xFFFF7100` | `0xFFFF7126` | vote; 13/13 references agree |
| brake | `0xFFFF70EE` | `0xFFFF7116` | vote; 30/32 references agree |
| dwell_flag | `0xFFFF7346` | `0xFFFF73AC` | site; 36/37 references agree |
| spark_term | `0xFFFF7D68` | `0xFFFF7C38` | site; 1/2 references agree |
| cruise_flag | `0xFFFF585E` | `0xFFFF5866` | site; 27/27 references agree |
| fuel_cut_rpm | `0xC487C` | `0xC4CD8` | site; 1/1 references agree |
| factory_short_dwell | `0xBB9FC` | `0xBB8CC` | site; 1/1 references agree |
| ect | `0xFFFF6CC8` | `0xFFFF6CF0` | vote; 35/35 references agree |
| dfco_mult | `0xFFFF7560` | `0xFFFF75B4` | site; 9/9 references agree |
| spark2_term | `0xFFFF9F74` | `0xFFFF7C5C` | site (a term of the spark-advance sum) |
| dwell_site | `0x50D00` | `0x528EC` | code site |
| spark_site | `0x4DAE8` | `0x4F5F4` | code site |
| pedal_copy | `0x387F8` | `0x397AE` | code site |
| crosscheck_lit | `0xB61F0` | `0xB62F4` | code site |
| spark2_site | `0x4DAF4` | `0x4F600` | code site |
| dfco_routine | `0x45940` | `0x46D90` | code site |
| dfco_lit | `0x1384C` | `0x14130` | code site |
| pedal_override | - | `0xBAF9E` | calibration byte of the factory pedal override in the pedal copy |
| task_literals | `0x11B00`, `0x134D4` | `0x1226C`, `0x13DC0` | literals pointing to the pedal copy |
| id_offset | `0xB8046` | `0xB8046` | calibration ID string |

## Bytes the patches change
`1226D-1226F`, `13DC1-13DC3`, `14131-14133`, `4F5F6-4F607`, `4F7D0-4F7DB`, `528EC-52905`, `529C9-529CB`, `B62F6-B62F7`, `FE000-FE117`, `FE180-FE1AF`, `FE201-FE26F`, `FE2FC-FE347`, `FE350-FE39E`, `FE3BC-FE3BF`, `FE400-FE787`, `FE800-FE977`, `FF000-FF037`, `FF040-FF06D`, `FF080-FF33B`, `FF3F0-FF3FB`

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
