# Timed overrun crackle (withdrawn)

The overrun crackle was replaced by drive control's **Ford burble** in 1.3 beta: see [extras.md](extras.md#drive-control). NC Patcher no longer offers it, and there is no patch file.

- **A file that still has it:** open it in NC Patcher and save it. The crackle is taken out. On the 44 calibrations that take drive control, tick that for the burble.
- **Calibrations without drive control** have no burble. [calibrations.md](calibrations.md#manual-calibrations) shows which.
- **Sport mode with the TCS button** went with it.
- **The log values** `F1`, `F2`, `E3` and `E4` now show the burble.

## The places it used
Drive control and the exhaust flames use the same two places in the factory software, so `tools/port.py` still finds them:
- **Fuel:** the task-list entry (`0x1384C`) that calls the factory decel fuel-cut routine (`0x45940`). The routine runs first, unchanged. During a burst the fuel multiplier it produced (`FFFF7560`) is overwritten with 1 / lambda.
- **Spark:** in the spark-advance sum, the load of the factory term `FFFF9F74` (`0x4DAF4`) becomes a call that returns that term with the retard. The ignition cut uses a different term in the same sum, so the two don't touch each other.

The old code is in `scripts/build_overrun.py` (flash `0xFF000`–`0xFF3FF`, RAM `ACD0`–`ACE3`). It is kept so NC Patcher can take the crackle out of older files.
