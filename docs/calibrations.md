# Supported calibrations

NC Patcher includes ready-made ports for **85 manual-gearbox calibrations**: drop your stock ECU file into tab 2 and it recognises it, with no porting needed. They were built and tested in the emulators from the stock ROMs of every calibration available (113 in total), using the same `tools/port.py` you can run yourself.

Every calibration other than LFJ1EE is a port: it passes all its emulator tests, but **check the clutch and brake addresses on your car** (NC Patcher tab 1) and test each feature carefully before relying on it. Each folder in `patches/<cal>/` has a `PORT_REPORT.md` with every address, how it was found, and the warnings for that calibration.

| Patches | Calibrations |
|---|---|
| Every patch and extra | 76 (every one with a stock ROM to work from) |
| Ignition cut and traction control | those and 9 others |
| None: automatic gearbox | 28 |

The `coil_sched` / `coil_lit` addresses (known for 76 of the 85) are only used by the old *Coil hook* cut method. The default *Dwell* method works without them.

## Manual calibrations

| Calibration | Gearbox | Ignition cut, traction control | Everything else |
|---|---|---|---|
| L831ED | 5-speed manual | yes | no |
| L831EE | 5-speed manual | yes | no |
| L831EF | 5-speed manual | yes | no |
| L831EG | 5-speed manual | yes | no |
| L843EB | 5-speed manual | yes | yes |
| L843EC | 5-speed manual | yes | yes |
| L862ED | 5-speed manual | yes (two-path) | yes |
| LF4XED | 6-speed manual | yes | yes |
| LF4XEE | 6-speed manual | yes | yes |
| LF4XEG | 6-speed manual | yes | yes |
| LF5AEE | 5-speed manual | yes | yes |
| LF5AEG | 5-speed manual | yes | yes |
| LF5CEG | 6-speed manual | yes | yes |
| LF5DEG | 5-speed manual | yes | no |
| LF6JE0 | 6-speed manual | yes | yes |
| LF8HED | 6-speed manual | yes | yes |
| LF9HED | 6-speed manual | yes | yes |
| LF9HEE | 6-speed manual | yes (two-path) | yes |
| LF9JED | 5-speed manual | yes | yes |
| LF9RED | 6-speed manual | yes (two-path) | yes |
| LF9SED | 5-speed manual | yes (two-path) | yes |
| LF9VEB | 6-speed manual | yes | yes |
| LF9WEB | 5-speed manual | yes | yes |
| LFAAEB | 6-speed manual | yes | no |
| LFABEB | 5-speed manual | yes | yes |
| LFDJEA | 6-speed manual | yes | yes |
| LFDKEB | 5-speed manual | yes | yes |
| LFDMEA | 6-speed manual | yes | no |
| LFDNEB | 5-speed manual | yes | yes |
| LFFCED | 6-speed manual | yes (two-path) | yes |
| LFFDED | 5-speed manual | yes (two-path) | yes |
| LFG2EE | 6-speed manual | yes | yes |
| LFG2EF | 6-speed manual | yes | yes |
| LFG2EG | 6-speed manual | yes | yes |
| LFG2EJ | 6-speed manual | yes | yes |
| LFG2EL | 6-speed manual | yes | yes |
| LFG2EM | 6-speed manual | yes | yes |
| LFG2EP | 6-speed manual | yes | yes |
| LFG3EE | 5-speed manual | yes | yes |
| LFG3EF | 5-speed manual | yes | yes |
| LFG3EG | 5-speed manual | yes | yes |
| LFG3EK | 5-speed manual | yes | yes |
| LFG3EN | 5-speed manual | yes | no |
| LFG7ED | 6-speed manual | yes | yes |
| LFG7EG | 6-speed manual | yes | yes |
| LFG8EF | 5-speed manual | yes | yes |
| LFG8EG | 5-speed manual | yes | yes |
| LFGJED | 6-speed manual | yes (two-path) | yes |
| LFGKEC | 5-speed manual | yes (two-path) | yes |
| LFGKED | 5-speed manual | yes (two-path) | yes |
| LFGMEC | 6-speed manual | yes (two-path) | yes |
| LFGMED | 6-speed manual | yes (two-path) | yes |
| LFGMEE | 6-speed manual | yes (two-path) | yes |
| LFGNEC | 5-speed manual | yes (two-path) | yes |
| LFGNEE | 5-speed manual | yes (two-path) | yes |
| LFH9EC | 6-speed manual | yes | yes |
| LFH9ED | 6-speed manual | yes | yes |
| LFH9EE | 6-speed manual | yes | yes |
| LFH9EF | 6-speed manual | yes | yes |
| LFJ1EC | 5-speed manual | yes | yes |
| LFJ1ED | 5-speed manual | yes | yes |
| LFJ1EE | 5-speed manual | yes | yes |
| LFJ1EF | 5-speed manual | yes | yes |
| LFLEEC | 6-speed manual | yes (two-path) | yes |
| LFLGEC | 6-speed manual | yes (two-path) | yes |
| LFLME0 | 6-speed manual | yes (two-path) | yes |
| LFLMEA | 6-speed manual | yes (two-path) | yes |
| LFLMEC | 6-speed manual | yes (two-path) | yes |
| LFLMED | 6-speed manual | yes (two-path) | yes |
| LFLNEC | 5-speed manual | yes (two-path) | yes |
| LFLPE0 | 6-speed manual | yes (two-path) | yes |
| LFLPEA | 6-speed manual | yes (two-path) | yes |
| LFLPEB | 6-speed manual | yes (two-path) | yes |
| LFLPEC | 6-speed manual | yes (two-path) | yes |
| LFLPED | 6-speed manual | yes (two-path) | yes |
| LFLREA | 5-speed manual | yes (two-path) | yes |
| LFLVEB | 6-speed manual | yes (two-path) | yes |
| LFLWEB | 5-speed manual | yes (two-path) | yes |
| LFN4EE | 6-speed manual | yes | yes |
| LFN4EK | 6-speed manual | yes | yes |
| LFN4EP | 6-speed manual | yes | yes |
| LFN5EN | 5-speed manual | yes | yes |
| LFZZE0 | 6-speed manual | yes | yes |
| LFZZEA | 6-speed manual | yes | yes |
| LSYAEA | 6-speed manual | yes | no |

## What differs between them

**9 calibrations get only the ignition cut and traction control** (L831ED, L831EE, L831EF, L831EG, LF5DEG, LFAAEB, LFDMEA, LFG3EN and LSYAEA). There is no stock ROM of those to find the other addresses in. If you have a stock read of one, [open an issue](https://github.com/Eddy0803/nc-mx5-patches/issues).

**Two-path software (29 calibrations, marked "two-path"):** the engine-side pedal is written by two copy routines. One runs while the engine starts, the other once it runs. The shift controller and traction control take over both (see [rev-match.md](rev-match.md#how-its-built)).

**Moved code and memory (28 of the newer calibrations):** their factory software uses the flash and RAM most extras sit in, so the extras are put in other places that are free there. NC Patcher does this by itself.

**Pedal smoothing** (in drive control) is Mazda's own from the later cars. 15 calibrations (LFLEEC, LFLGEC, LFLNEC, LFLREA, LFLVEB, LFLWEB and all LFLM* and LFLP*) already have it in the factory software, so it isn't offered there.

**Factory pedal override, alt shape (4: L843EB, L843EC, LF9HED, LF9JED):** these write the engine-side pedal from a factory override routine whose instruction order differs from the LF9WEB shape. `port.py` recognises both, so they get everything the other single-path manuals do.

**Traction control** runs from the same task slots, on all 85. Its RAM (`AC40`–`AC4E`) is free on every one and `tc_emu.py` passes. Spark cuts shorten the shared coil charge time, like the ignition cut.

**Idle creep in gear** (part of the shift controller) needs the neutral switch's address, which NC Patcher finds in the file on each of the 76 (files saved with 2.2.1 or older lack it on L843EB, L843EC, LF9HED, LF9JED, LF9VEB, LF9WEB and LFABEB: save them again).

## Automatic gearboxes (not supported)

The patches are for manual gearboxes only. NC Patcher refuses these: LF4WEG, LF5BEG, LF9KEC, LF9KEE, LF9TEC, LF9TEE, LF9XEB, LFACEB, LFAKEB, LFDLEC, LFDPEC, LFFEEC, LFFEEE, LFG1EH, LFG1EK, LFG1ER, LFG9EH, LFGLEF, LFGPEF, LFJ5EG, LFLXE0, LFLXEC, LFMAE0, LFMAEB, LFMAEC, LFMSEA, LFN3EG, LFN3ER.

## Notes

- **Gearing:** the final drive and gear ratios rev-match uses are read from each ROM. LF9HED/EE, LFFCED, LFH9EC-EF, LFLEEC and LFLGEC have a 6-speed with a lower first gear (3.709) and a 3.727 final drive; that is recognised too.
- **Factory pedal override:** some calibrations have a factory override in the pedal-copy routine (switched by a calibration byte that is 0 on all of them). Rev-match is built with a guard: if that byte is ever set, the factory routine runs untouched.
- **RAM warnings in some reports** (a `mov.w` that seems to load one of the patches' RAM addresses) were all checked by hand: they are inside tables of ROM addresses, not code. Each affected report says so.
- **Your own port wins:** if you port a calibration yourself (`tools/port.py`), NC Patcher uses yours instead of the bundled one.
