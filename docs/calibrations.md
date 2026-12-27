# Supported calibrations

NC Patcher includes ready-made ports for **85 manual-gearbox calibrations**: drop your stock ECU file into tab 2 and it recognises it, with no porting needed. They were built and tested in the emulators from the stock ROMs of every calibration available (113 in total), using the same `tools/port.py` you can run yourself.

Every calibration other than LFJ1EE is a port: it passes all its emulator tests, but **check the clutch and brake addresses on your car** (NC Patcher tab 1) and test each feature carefully before relying on it. Each folder in `patches/<cal>/` has a `PORT_REPORT.md` with every address, how it was found, and the warnings for that calibration.

| Patches | Calibrations |
|---|---|
| Ignition cut + traction control | 85 (29 of them two-path, see below) |
| Shift controller with rev-match, drive control and the other Ford-derived extras, live switches, 95 / 99 octane maps, ghost cam | 44 (LFJ1EE and 43 others) |
| Engine care, radiator fan override, temperature gauge scale, live tuning | 76 (every one with a stock ROM to work from) |
| The LFJ1EE-only extras | 1, see [extras.md](extras.md) |
| None: automatic gearbox | 28 |

The `coil_sched` / `coil_lit` addresses (known for 76 of the 85) are only used by the old *Coil hook* cut method. The default *Dwell* method works without them.

## Manual calibrations

| Calibration | Gearbox | Ignition cut | Traction control | Shift controller, rev-match, live switches, 95 / 99 maps, ghost cam | Engine care, fan override, gauge scale, live tuning |
|---|---|---|---|---|---|
| L831ED | 5-speed manual | yes | yes | no | no |
| L831EE | 5-speed manual | yes | yes | no | no |
| L831EF | 5-speed manual | yes | yes | no | no |
| L831EG | 5-speed manual | yes | yes | no | no |
| L843EB | 5-speed manual | yes | yes | yes | yes |
| L843EC | 5-speed manual | yes | yes | yes | yes |
| L862ED | 5-speed manual | yes | yes (two-path) | no | yes |
| LF4XED | 6-speed manual | yes | yes | yes | yes |
| LF4XEE | 6-speed manual | yes | yes | yes | yes |
| LF4XEG | 6-speed manual | yes | yes | yes | yes |
| LF5AEE | 5-speed manual | yes | yes | yes | yes |
| LF5AEG | 5-speed manual | yes | yes | yes | yes |
| LF5CEG | 6-speed manual | yes | yes | yes | yes |
| LF5DEG | 5-speed manual | yes | yes | no | no |
| LF6JE0 | 6-speed manual | yes | yes | yes | yes |
| LF8HED | 6-speed manual | yes | yes | yes | yes |
| LF9HED | 6-speed manual | yes | yes | yes | yes |
| LF9HEE | 6-speed manual | yes | yes (two-path) | no | yes |
| LF9JED | 5-speed manual | yes | yes | yes | yes |
| LF9RED | 6-speed manual | yes | yes (two-path) | no | yes |
| LF9SED | 5-speed manual | yes | yes (two-path) | no | yes |
| LF9VEB | 6-speed manual | yes | yes | yes | yes |
| LF9WEB | 5-speed manual | yes | yes | yes | yes |
| LFAAEB | 6-speed manual | yes | yes | no | no |
| LFABEB | 5-speed manual | yes | yes | yes | yes |
| LFDJEA | 6-speed manual | yes | yes | no | yes |
| LFDKEB | 5-speed manual | yes | yes | no | yes |
| LFDMEA | 6-speed manual | yes | yes | no | no |
| LFDNEB | 5-speed manual | yes | yes | no | yes |
| LFFCED | 6-speed manual | yes | yes (two-path) | no | yes |
| LFFDED | 5-speed manual | yes | yes (two-path) | no | yes |
| LFG2EE | 6-speed manual | yes | yes | yes | yes |
| LFG2EF | 6-speed manual | yes | yes | yes | yes |
| LFG2EG | 6-speed manual | yes | yes | yes | yes |
| LFG2EJ | 6-speed manual | yes | yes | yes | yes |
| LFG2EL | 6-speed manual | yes | yes | yes | yes |
| LFG2EM | 6-speed manual | yes | yes | yes | yes |
| LFG2EP | 6-speed manual | yes | yes | yes | yes |
| LFG3EE | 5-speed manual | yes | yes | yes | yes |
| LFG3EF | 5-speed manual | yes | yes | yes | yes |
| LFG3EG | 5-speed manual | yes | yes | yes | yes |
| LFG3EK | 5-speed manual | yes | yes | yes | yes |
| LFG3EN | 5-speed manual | yes | yes | no | no |
| LFG7ED | 6-speed manual | yes | yes | yes | yes |
| LFG7EG | 6-speed manual | yes | yes | yes | yes |
| LFG8EF | 5-speed manual | yes | yes | yes | yes |
| LFG8EG | 5-speed manual | yes | yes | yes | yes |
| LFGJED | 6-speed manual | yes | yes (two-path) | no | yes |
| LFGKEC | 5-speed manual | yes | yes (two-path) | no | yes |
| LFGKED | 5-speed manual | yes | yes (two-path) | no | yes |
| LFGMEC | 6-speed manual | yes | yes (two-path) | no | yes |
| LFGMED | 6-speed manual | yes | yes (two-path) | no | yes |
| LFGMEE | 6-speed manual | yes | yes (two-path) | no | yes |
| LFGNEC | 5-speed manual | yes | yes (two-path) | no | yes |
| LFGNEE | 5-speed manual | yes | yes (two-path) | no | yes |
| LFH9EC | 6-speed manual | yes | yes | yes | yes |
| LFH9ED | 6-speed manual | yes | yes | yes | yes |
| LFH9EE | 6-speed manual | yes | yes | yes | yes |
| LFH9EF | 6-speed manual | yes | yes | yes | yes |
| LFJ1EC | 5-speed manual | yes | yes | yes | yes |
| LFJ1ED | 5-speed manual | yes | yes | yes | yes |
| LFJ1EE | 5-speed manual | yes | yes | yes | yes |
| LFJ1EF | 5-speed manual | yes | yes | yes | yes |
| LFLEEC | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLGEC | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLME0 | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLMEA | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLMEC | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLMED | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLNEC | 5-speed manual | yes | yes (two-path) | no | yes |
| LFLPE0 | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLPEA | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLPEB | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLPEC | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLPED | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLREA | 5-speed manual | yes | yes (two-path) | no | yes |
| LFLVEB | 6-speed manual | yes | yes (two-path) | no | yes |
| LFLWEB | 5-speed manual | yes | yes (two-path) | no | yes |
| LFN4EE | 6-speed manual | yes | yes | yes | yes |
| LFN4EK | 6-speed manual | yes | yes | yes | yes |
| LFN4EP | 6-speed manual | yes | yes | yes | yes |
| LFN5EN | 5-speed manual | yes | yes | yes | yes |
| LFZZE0 | 6-speed manual | yes | yes | yes | yes |
| LFZZEA | 6-speed manual | yes | yes | yes | yes |
| LSYAEA | 6-speed manual | yes | yes | no | no |

## Why rev-match isn't included on some

Rev-match runs only together with the shift controller. That needs a few more addresses, and one routine that copies the accelerator pedal to the throttle. A calibration without them gets no rev-match, and saving takes it out of a file that has it.

**The other 12 single-path calibrations** (L831ED, L831EE, L831EF, L831EG, LF5DEG, LFAAEB, LFDJEA, LFDKEB, LFDMEA, LFDNEB, LFG3EN, LSYAEA) don't have all of the addresses.

**Two-path software (29 calibrations, marked "two-path"):** the engine-side pedal is written by two copy routines, one per task list. One copies the pedal stage; the other copies a processed version of it made by extra routines in this newer software. The shift controller doesn't support that. Traction control does: it takes over both, with a second entry point (see [rev-match.md](rev-match.md#how-its-built)).

**Factory pedal override, alt shape (4: L843EB, L843EC, LF9HED, LF9JED):** these write the engine-side pedal from a factory override routine whose instruction order differs from the LF9WEB shape. `port.py` recognises both, so they get everything the other single-path manuals do.

**Traction control** runs from the same task slots, on all 85. Its RAM (`AC40`–`AC4E`) is free on every one and `tc_emu.py` passes. Spark cuts shorten the shared coil charge time, like the ignition cut.

**Idle creep in gear** (part of the shift controller) needs the neutral switch's address, which NC Patcher finds in the file on every calibration that has the shift controller (files saved with 2.2.1 or older lack it on L843EB, L843EC, LF9HED, LF9JED, LF9VEB, LF9WEB and LFABEB: save them again).

**Engine care, the fan override, the temperature gauge scale and live tuning** need nothing from rev-match. L831ED, L831EE, L831EF, L831EG, LF5DEG, LFAAEB, LFDMEA, LFG3EN and LSYAEA don't have them, because there is no stock ROM of those to find the addresses in.

## Automatic gearboxes (not supported)

The patches are for manual gearboxes only. NC Patcher refuses these: LF4WEG, LF5BEG, LF9KEC, LF9KEE, LF9TEC, LF9TEE, LF9XEB, LFACEB, LFAKEB, LFDLEC, LFDPEC, LFFEEC, LFFEEE, LFG1EH, LFG1EK, LFG1ER, LFG9EH, LFGLEF, LFGPEF, LFJ5EG, LFLXE0, LFLXEC, LFMAE0, LFMAEB, LFMAEC, LFMSEA, LFN3EG, LFN3ER.

## Notes

- **Gearing:** the final drive and gear ratios rev-match uses are read from each ROM. LF9HED/EE, LFFCED, LFH9EC-EF, LFLEEC and LFLGEC have a 6-speed with a lower first gear (3.709) and a 3.727 final drive; that is recognised too.
- **Factory pedal override:** some calibrations have a factory override in the pedal-copy routine (switched by a calibration byte that is 0 on all of them). Rev-match is built with a guard: if that byte is ever set, the factory routine runs untouched.
- **RAM warnings in some reports** (a `mov.w` that seems to load one of the patches' RAM addresses) were all checked by hand: they are inside tables of ROM addresses, not code. Each affected report says so.
- **Your own port wins:** if you port a calibration yourself (`tools/port.py`), NC Patcher uses yours instead of the bundled one.
