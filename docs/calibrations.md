# Supported calibrations

NC Patcher includes ready-made ports for **85 manual-gearbox calibrations**: drop your stock ECU file into tab 2 and it recognises it, with no porting needed. They were built and tested in the emulators from the stock ROMs of every calibration available (113 in total), using the same `tools/port.py` you can run yourself.

Every calibration other than LFJ1EE is a port: it passes all its emulator tests, but **check the clutch and brake addresses on your car** (NC Patcher tab 1) and test each feature carefully before relying on it. Each folder in `patches/<cal>/` has a `PORT_REPORT.md` with every address, how it was found, and the warnings for that calibration.

| Patches | Calibrations |
|---|---|
| Ignition cut + traction control | 85 (29 of them two-path, see below) |
| Shift controller with rev-match, drive control and the other Ford-derived extras | 44 (LFJ1EE and 43 others) |
| The LFJ1EE-only extras | 1, see [extras.md](extras.md) |
| None: automatic gearbox | 28 |

The `coil_sched` / `coil_lit` addresses (known for 76 of the 85) are only used by the old *Coil hook* cut method. The default *Dwell* method works without them.

## Manual calibrations

| Calibration | Gearbox | Ignition cut | Traction control | Shift controller, rev-match and Ford extras |
|---|---|---|---|---|
| L831ED | 5-speed manual | yes | yes | no |
| L831EE | 5-speed manual | yes | yes | no |
| L831EF | 5-speed manual | yes | yes | no |
| L831EG | 5-speed manual | yes | yes | no |
| L843EB | 5-speed manual | yes | yes | yes |
| L843EC | 5-speed manual | yes | yes | yes |
| L862ED | 5-speed manual | yes | yes (two-path) | no |
| LF4XED | 6-speed manual | yes | yes | yes |
| LF4XEE | 6-speed manual | yes | yes | yes |
| LF4XEG | 6-speed manual | yes | yes | yes |
| LF5AEE | 5-speed manual | yes | yes | yes |
| LF5AEG | 5-speed manual | yes | yes | yes |
| LF5CEG | 6-speed manual | yes | yes | yes |
| LF5DEG | 5-speed manual | yes | yes | no |
| LF6JE0 | 6-speed manual | yes | yes | yes |
| LF8HED | 6-speed manual | yes | yes | yes |
| LF9HED | 6-speed manual | yes | yes | yes |
| LF9HEE | 6-speed manual | yes | yes (two-path) | no |
| LF9JED | 5-speed manual | yes | yes | yes |
| LF9RED | 6-speed manual | yes | yes (two-path) | no |
| LF9SED | 5-speed manual | yes | yes (two-path) | no |
| LF9VEB | 6-speed manual | yes | yes | yes |
| LF9WEB | 5-speed manual | yes | yes | yes |
| LFAAEB | 6-speed manual | yes | yes | no |
| LFABEB | 5-speed manual | yes | yes | yes |
| LFDJEA | 6-speed manual | yes | yes | no |
| LFDKEB | 5-speed manual | yes | yes | no |
| LFDMEA | 6-speed manual | yes | yes | no |
| LFDNEB | 5-speed manual | yes | yes | no |
| LFFCED | 6-speed manual | yes | yes (two-path) | no |
| LFFDED | 5-speed manual | yes | yes (two-path) | no |
| LFG2EE | 6-speed manual | yes | yes | yes |
| LFG2EF | 6-speed manual | yes | yes | yes |
| LFG2EG | 6-speed manual | yes | yes | yes |
| LFG2EJ | 6-speed manual | yes | yes | yes |
| LFG2EL | 6-speed manual | yes | yes | yes |
| LFG2EM | 6-speed manual | yes | yes | yes |
| LFG2EP | 6-speed manual | yes | yes | yes |
| LFG3EE | 5-speed manual | yes | yes | yes |
| LFG3EF | 5-speed manual | yes | yes | yes |
| LFG3EG | 5-speed manual | yes | yes | yes |
| LFG3EK | 5-speed manual | yes | yes | yes |
| LFG3EN | 5-speed manual | yes | yes | no |
| LFG7ED | 6-speed manual | yes | yes | yes |
| LFG7EG | 6-speed manual | yes | yes | yes |
| LFG8EF | 5-speed manual | yes | yes | yes |
| LFG8EG | 5-speed manual | yes | yes | yes |
| LFGJED | 6-speed manual | yes | yes (two-path) | no |
| LFGKEC | 5-speed manual | yes | yes (two-path) | no |
| LFGKED | 5-speed manual | yes | yes (two-path) | no |
| LFGMEC | 6-speed manual | yes | yes (two-path) | no |
| LFGMED | 6-speed manual | yes | yes (two-path) | no |
| LFGMEE | 6-speed manual | yes | yes (two-path) | no |
| LFGNEC | 5-speed manual | yes | yes (two-path) | no |
| LFGNEE | 5-speed manual | yes | yes (two-path) | no |
| LFH9EC | 6-speed manual | yes | yes | yes |
| LFH9ED | 6-speed manual | yes | yes | yes |
| LFH9EE | 6-speed manual | yes | yes | yes |
| LFH9EF | 6-speed manual | yes | yes | yes |
| LFJ1EC | 5-speed manual | yes | yes | yes |
| LFJ1ED | 5-speed manual | yes | yes | yes |
| LFJ1EE | 5-speed manual | yes | yes | yes |
| LFJ1EF | 5-speed manual | yes | yes | yes |
| LFLEEC | 6-speed manual | yes | yes (two-path) | no |
| LFLGEC | 6-speed manual | yes | yes (two-path) | no |
| LFLME0 | 6-speed manual | yes | yes (two-path) | no |
| LFLMEA | 6-speed manual | yes | yes (two-path) | no |
| LFLMEC | 6-speed manual | yes | yes (two-path) | no |
| LFLMED | 6-speed manual | yes | yes (two-path) | no |
| LFLNEC | 5-speed manual | yes | yes (two-path) | no |
| LFLPE0 | 6-speed manual | yes | yes (two-path) | no |
| LFLPEA | 6-speed manual | yes | yes (two-path) | no |
| LFLPEB | 6-speed manual | yes | yes (two-path) | no |
| LFLPEC | 6-speed manual | yes | yes (two-path) | no |
| LFLPED | 6-speed manual | yes | yes (two-path) | no |
| LFLREA | 5-speed manual | yes | yes (two-path) | no |
| LFLVEB | 6-speed manual | yes | yes (two-path) | no |
| LFLWEB | 5-speed manual | yes | yes (two-path) | no |
| LFN4EE | 6-speed manual | yes | yes | yes |
| LFN4EK | 6-speed manual | yes | yes | yes |
| LFN4EP | 6-speed manual | yes | yes | yes |
| LFN5EN | 5-speed manual | yes | yes | yes |
| LFZZE0 | 6-speed manual | yes | yes | yes |
| LFZZEA | 6-speed manual | yes | yes | yes |
| LSYAEA | 6-speed manual | yes | yes | no |

## Why rev-match isn't included on some

Rev-match runs only together with the shift controller. That needs a few more addresses, and one routine that copies the accelerator pedal to the throttle. A calibration without them gets no rev-match, and saving takes it out of a file that has it.

**The other 12 single-path calibrations** (L831ED, L831EE, L831EF, L831EG, LF5DEG, LFAAEB, LFDJEA, LFDKEB, LFDMEA, LFDNEB, LFG3EN, LSYAEA) don't have all of the addresses.

**Two-path software (29 calibrations, marked "two-path"):** the engine-side pedal is written by two copy routines, one per task list. One copies the pedal stage; the other copies a processed version of it made by extra routines in this newer software. The shift controller doesn't support that. Traction control does: it takes over both, with a second entry point (see [rev-match.md](rev-match.md#how-its-built)).

**Factory pedal override, alt shape (4: L843EB, L843EC, LF9HED, LF9JED):** these write the engine-side pedal from a factory override routine whose instruction order differs from the LF9WEB shape. `port.py` recognises both, so they get everything the other single-path manuals do.

**Traction control** runs from the same task slots, on all 85. Its RAM (`AC40`–`AC4E`) is free on every one and `tc_emu.py` passes. Spark cuts shorten the shared coil charge time, like the ignition cut.

**Idle creep in gear** (part of the shift controller) needs the neutral switch's address, which isn't found on L843EB, L843EC, LF9HED, LF9JED, LF9VEB, LF9WEB and LFABEB. They get the rest.

## Automatic gearboxes (not supported)

The patches are for manual gearboxes only. NC Patcher refuses these: LF4WEG, LF5BEG, LF9KEC, LF9KEE, LF9TEC, LF9TEE, LF9XEB, LFACEB, LFAKEB, LFDLEC, LFDPEC, LFFEEC, LFFEEE, LFG1EH, LFG1EK, LFG1ER, LFG9EH, LFGLEF, LFGPEF, LFJ5EG, LFLXE0, LFLXEC, LFMAE0, LFMAEB, LFMAEC, LFMSEA, LFN3EG, LFN3ER.

## Notes

- **Gearing:** the final drive and gear ratios rev-match uses are read from each ROM. LF9HED/EE, LFFCED, LFH9EC-EF, LFLEEC and LFLGEC have a 6-speed with a lower first gear (3.709) and a 3.727 final drive; that is recognised too.
- **Factory pedal override:** some calibrations have a factory override in the pedal-copy routine (switched by a calibration byte that is 0 on all of them). Rev-match is built with a guard: if that byte is ever set, the factory routine runs untouched.
- **RAM warnings in some reports** (a `mov.w` that seems to load one of the patches' RAM addresses) were all checked by hand: they are inside tables of ROM addresses, not code. Each affected report says so.
- **Your own port wins:** if you port a calibration yourself (`tools/port.py`), NC Patcher uses yours instead of the bundled one.
