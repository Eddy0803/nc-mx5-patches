# Traction control (wheel slip, closed-loop PID)

**Status: 🧪 emulator-tested, not yet tested on a car.** It passes the emulator tests (`tests/tc_emu.py`), including a closed-loop wheelspin simulation. Test it yourself, carefully, before relying on it.

## What it does
It compares each **rear** wheel with the **front** wheel on the same side. The fronts aren't driven, so they turn at road speed; a rear wheel turning faster than that is spinning. When a rear spins more than allowed, a **closed-loop PID controller** brings the torque down to hold the slip at the allowed amount, in stages, gentlest first: **timing retard**, then **throttle closing**, and only then **dropped sparks**. Because it is closed-loop, it eases off the moment grip returns instead of hanging on. **It never does a full cut** and never cuts two calls in a row.

**Where the wheel speeds come from:** the ABS unit sends all four wheel speeds to the ECU over CAN (message `0x4B0`: front left, front right, rear left, rear right, each km/h × 100 + 10000). The factory software copies all four into RAM but only uses the rears; TC reads all four there. This was checked in the code of all 113 NC stock ROMs. NC Patcher shows the four speeds live (tab 1), so you can check them on your car first.

**It needs the [ignition cut](ignition-cut.md)** for the timing-retard stage (TC's timing hook sits in front of the ignition cut's retard). **Dropped sparks** skip individual COP coil charges through the [rotational idle](rotational-idle.md) coil hook (pending count at `FFFFAC4E`), walking the firing order the same way rotational idle does — not the shared dwell. That hook is shared with ignition-cut hard cuts (Enable + latch `FFFFAC58`). Installing TC or the ignition cut installs the coil trampoline if it is missing. On the nine manuals without coil addresses there is no trampoline: the ignition cut shortens the shared dwell while TC's cut flag (`FFFFAC4B`) is set, as every calibration did up to 0.9.65. Without the ignition cut, NC Patcher and the installer refuse to install TC.

It works alongside every other patch, in any install order, and alongside romdrop (it uses none of romdrop's RAM).

## How it decides
Every task call (~5.5 ms):

1. **Slip, per side:** rear left − front left, and rear right − front right; the larger counts. Comparing per side means a corner (the outer wheels turn faster than the inner ones) doesn't look like wheelspin.
2. **Slip allowed** = **Slip Allowed km/h** + **Slip Allowed %** × road speed (the front-wheel average). With the defaults (3 km/h + 10%):

   | Road speed | 20 km/h | 50 km/h | 100 km/h | 150 km/h |
   |---|---|---|---|---|
   | Intervenes when a rear is faster by more than | 5 km/h | 8 km/h | 13 km/h | 18 km/h |

   Some slip is normal and gives the best acceleration, which is why it isn't zero.
3. **Intervention level, 0–100%, from a PID controller.** The error is how far the slip is over the allowed amount (as a fraction: 0 at the threshold, negative when gripping). While the error is positive the level is `Kp·error + integral + Kd·(rate of change)`, clamped to 0–100%:
   - **Kp** (proportional, default 1.0) sets how hard it reacts. At 1.0 a rear slipping about twice the allowed amount reaches full intervention.
   - **Ki** (integral, default 0.1 per call) slowly trims the level so the slip settles **onto** the target rather than hovering over it; it winds back down as grip returns, and is bounded so it can't run away.
   - **Kd** (derivative, default 0.5) reacts to how fast the slip is building — it catches a wheel breaking loose quickly, and backs off the instant the slip is falling. This is what gives the **fast release**: when grip returns the error goes negative and the proportional, derivative and unwinding integral terms all drive the level to 0 within a call or two, instead of a slow fixed ease-off.

   Below the allowed slip (error ≤ 0) the level is 0 — no intervention at all.
4. **What the level does: three stages, gentlest first.** Each one is used up before the next begins, so a small slip is handled with timing alone, and dropped sparks are the last resort:

   | Stage | Level (defaults) | Timing | Throttle | Sparks |
   |---|---|---|---|---|
   | 1. Timing retard | 0 → 30% | builds to the full 6° pulled | untouched | all fire |
   | 2. Throttle closing | 30 → 65% | 6° | closes, up to 25% less | all fire |
   | 3. Spark cuts | 65 → 100% | 6° | 25% less | dropped, up to 1 call in 2 |

   For example, at 15% it pulls 3° and does nothing else; at 50% it pulls 6° and closes the throttle about 14%; at 80% it pulls 6°, closes it 25% and drops about 1 call in 5.

   Timing is pulled through TC's own timing hook (**Timing Pull**, capped at 10° in code), reaching its full value at **Throttle Closing starts at** (30%). The throttle is closed by scaling the engine-side pedal, from there to the full **Throttle Reduction** (capped at 50% in code) at **Spark Cuts start at** (65%). Above that, sparks drop more and more often, spread out by a counter, so two calls are never cut in a row. Throttle Closing is never allowed above Spark Cuts start (it's pulled down to it), so the cuts always come last. Setting both to 0 puts everything on at once, as before 0.9.52.
5. **Backstop:** if TC has been intervening for **Max Intervention Time** without a break (180 calls, about 1 s), it stops completely for **Rest** (30 calls, about 165 ms). Spin that never ends, or a faulty wheel sensor that looks like spin, can never hold the power down for long.

### Always off
- **Brake pressed.**
- **Clutch down,** and for **Lockout** calls (~0.1 s) after it comes up. This keeps it out of launch control, flat-foot shifts and rev-match.
- **Fronts below Min Speed** (5 km/h). Wheel sensors read about 0 at walking pace, so a launch is controlled from just above that.
- **Below Min Pedal** (20%) or **Min RPM** (2,000 rpm).
- **Wheel speeds invalid,** or **not updated for ~0.55 s** (CAN lost). It never acts on stale data.
- **Overrun crackle** never overlaps it: the crackle needs a closed pedal.

When any of these applies, everything goes to zero at once: no timing pulled, no sparks dropped, throttle untouched.

## Settings
In NC Patcher (tab 2): **Install / keep**, **Traction control on**, **Slip allowed** (km/h), **plus** (% of speed) and **Only above pedal**. Everything is also in NC Flash, under **Traction Control - Spark Cut**:

| Address | Table | Default | Range |
|---|---|---|---|
| `FE380` | TC - Enable | 0 (off) | 0 / 1 |
| `FE384` | Slip Allowed, km/h (rear faster than front, per side) | 3 | 0–30 |
| `FE388` | Slip Allowed, plus % of road speed (the main "how much slip" knob) | 10 | 5–20 |
| `FE390` | Min Speed, front wheels km/h | 5 | 2–100 |
| `FE394` | Min Pedal % | 20 | 0–100 |
| `FE398` | Min RPM | 2000 | 1000–7500 |
| `FE39D` | Lockout after Clutch Release, calls | 20 (≈110 ms) | 0–255 |
| `FE38C` | Kp, proportional gain | 1.0 | 0.1–5 |
| `FE3B4` | Ki, integral gain per call | 0.1 | 0–2 |
| `FE3B8` | Kd, derivative gain | 0.5 | 0–5 |
| `FE3A4` | Timing Pull at full intervention, deg (limit 10 in code) | 6 | 0–10 |
| `FE3A8` | Throttle Closing starts at intervention % (end of stage 1) | 30 | 0–95, at most Spark Cuts start |
| `FE3AC` | Spark Cuts start at intervention % (end of stage 2) | 65 | 0–95 |
| `FE3B0` | Throttle Reduction at full intervention, % (limit 50 in code) | 25 | 0–50 |
| `FE3A0` | Max Intervention Time, calls ~5.5 ms | 180 (≈1 s) | 20–255 |
| `FE3A1` | Rest after Max Intervention Time, calls | 30 (≈165 ms) | 5–120 |
| `FD0F0` | Throttle Stage via ECU Torque Limit (LFJ1EE only, prototype): 0 = scale the pedal, 1 = factory torque limit | 0 | 0–1 |

### Throttle through the ECU torque limit (prototype, LFJ1EE only)
By default the throttle stage scales the engine-side pedal value. With **Throttle via the ECU torque limit** ticked in NC Patcher (or `FD0F0` = 1), it instead asks the factory torque control to close the throttle, the same way the DSC module's torque request does: when the throttle stage starts it takes the engine's current torque, and limits it to that times (1 − the throttle reduction). The factory then closes the throttle (and stays inside its own limits). It releases the moment TC does. The timing and spark stages are unchanged, so timing is still pulled first. This is newer than the pedal method and not yet tested on a car: log **Throttle plate deg** against **Pedal %** and **TC level %** to see it work. Untick it to go back to the pedal method.

**Hard limits in the code, whatever the tables say:** never two cut calls in a row, at most 10° pulled, at most 50% less throttle, at most 255 calls (1.4 s) of intervention without a rest. A missing or nonsense table value (erased flash) makes TC do less, never more.

## Tuning
- **It intervenes when you don't feel wheelspin:** raise Slip Allowed (km/h or %). Check the four wheel speeds in NC Patcher's live view first: they should match each other driving straight.
- **It lets too much spin through:** raise **Kp** (e.g. 1.5) so it reacts harder, or lower Throttle Closing starts / Spark Cuts start at so the stronger stages come in sooner. Raising **Kd** catches a fast break-loose sooner.
- **It feels too abrupt / grabby:** lower **Kp** or **Kd**, lower Timing Pull or Throttle Reduction, or raise Spark Cuts start at so cuts are needed less often.
- **Datalog it:** with the OBD live data patch, the TC level shows which stage it reached (under 30% = timing only, 30-65% = throttle too, above 65% = cutting).
- **The slip settles above the target (never quite reined in):** raise **Ki** a little (e.g. 0.2). **It oscillates / hunts:** lower **Ki** and/or **Kd**.
- **The power comes back too slowly:** that is mostly **Kd**'s job now (raise it); the closed loop already releases within a call or two of grip returning.
- **Different-size front and rear tyres** (staggered wheels) change the "no slip" reading: a smaller rear tyre turns faster all the time. Check the live slip driving straight and raise Slip Allowed km/h past it.
- **The dropped sparks** skip the next COP coil charge(s) via pending `FFFFAC4E` (rotating across cylinders). Timing retard still uses the ignition cut's retard path.

## Testing it on the car
1. **Check the wheel speeds first:** NC Patcher tab 1, Live values. Driving straight, all four should match the speedo, and rear slip should sit near 0%.
2. Install TC with **Traction control on** and the defaults, and datalog RPM, speed and pedal.
3. **Normal driving:** full-throttle pulls on a dry road, and hard corners. It must not cut. If it does, raise Slip Allowed before anything else.
4. **Then a controlled spin** in a safe, closed place, for example a wet surface in 2nd. It should cut, and the rears should come back towards the fronts.
5. If anything feels wrong, set Enable to 0 in NC Flash.

## Emulator results
- Grip (straight, and a corner with the outer wheels 8 km/h faster), and a rear 7.5 km/h faster when 8 is allowed: nothing.
- Slip over the allowed amount: the PID drives intervention; far over, it reaches full (1 call in 2 dropped, the most it ever does). Never two cut calls in a row, including 1,500 calls of random slip.
- Slip ends: the PID releases to 0 within a few calls (not a slow ease-off); the dropped sparks stop at once, then the throttle and timing come back.
- Pure PD (Ki 0): still intervenes and still releases. Bad gains (Kp/Ki/Kd NaN): still bounded.
- Slip that never ends: 180 calls of intervention, then 30 calls of nothing.
- Brake, clutch (and the lockout after it), low pedal, low rpm, fronts below 5 km/h, an invalid wheel speed, Enable 0: nothing, at once. Wheel data frozen: stops after 100 calls.
- Erased or nonsense tables, garbage RAM and PID state at power-up: still bounded (no NaN timing or pedal).
- **Simulated 1 s wet patch at full throttle (a rough model):** peak wheelspin 57 km/h without TC, about 8 km/h with it — held right at the allowed slip for that speed, releasing as soon as grip returns.

## How it hooks in
- **Task slot:** the task-list literals that call the factory pedal copy (on LFJ1EE `0x11B00` and `0x134D4`) point to TC at `0xFE800`. TC first calls whatever they used to call, through the ROM pointer `0xFE3BC`: the factory pedal copy, or rev-match at `0xFE400`. Rev-match, upshift hold and anti-stall run exactly as before.
- **Install order doesn't matter.** Installing (or updating) rev-match on a file with TC changes that pointer instead of the task literals, so TC stays in front.
- **No `.patch` file.** TC changes the same task literals as rev-match, so a fixed XOR file would be wrong in one of the two orders. Install it with NC Patcher, or with the script, which works out the chain itself:
  ```
  python scripts/build_tc.py your.bin EN=1                   # install / update, keeps your other settings; writes "your - tc.bin"
  python scripts/build_tc.py your.bin SLIPKMH=4 SLIPPCT=12    # change settings
  python scripts/build_tc.py your.bin remove                 # take it out again; writes "your - no tc.bin"
  ```
- **RAM:** `FFFFAC40`–`AC57`, zero and unused by stock and romdrop code (checked in RAM dumps, and in every calibration's code by `tools/port.py`): `AC40` wheel-data signature, `AC44` unchanged-calls counter, `AC46` intervention length, `AC47` rest, `AC48` spark-cut counter, `AC49` intervention level, `AC4A` lockout, `AC4B` **cut-queued this task (OBD live data)**, `AC4C` level for the timing hook, `AC4D` torque-limit armed (prototype), `AC4E` **pending COP cylinder cuts** (consumed by the rotational-idle coil hook, rotating across cylinders), `AC50` PID integral term (f32), `AC54` previous error (f32). The two PID floats are cleared whenever TC is off, so no windup carries over.
- **Timing hook:** the ignition cut's spark-advance literal points to TC's `0xFEA00`, which runs the ignition cut's retard and then takes TC's timing pull off. Reinstalling the ignition cut leaves it there; removing TC points it back.
- **COP coil hook:** `0xFF400` (shared with rotational idle / igncut; priority igncut → TC → rotidle). Each queued cut increments `AC4E`; the hook skips a firing and defers if that cylinder was the last cut so the walk stays 1-3-4-2. Igncut hard cuts drain one pending per firing so the queue does not burst after the limiter. On the nine manuals without coil addresses there is no trampoline — spark cuts use shared dwell while `AC4B` is set (as up to 0.9.65); no fake `coil_sched` / `coil_lit` addresses.
- **Flash:** code `0xFE800`–`0xFE9FF` and `0xFEA00`–`0xFEBFF`, tables `0xFE380`–`0xFE3BF` (`FE39E` holds the table layout version, 4). Outside the ROM checksums.
- **Calibrations:** available on the 85 calibrations with rev-match (same task slots; [calibrations.md](calibrations.md)). On the 29 two-path ones, the second task list calls TC's second entry `0xFE9C0`, which calls what that list ran before through `0xFE3B8`; both entries share the same state.

## Upgrading from 0.9.42–0.9.43 (open-loop scaled intervention)
Those versions set the intervention level straight from the instantaneous slip and gave it back at a fixed **Ease Off Rate**. Saving with 0.9.44 or later replaces that with the closed-loop **PID**: **all your settings are kept** (same addresses) — the **Full Intervention at Slip** and **Ease Off Rate** tables are gone, and the new **Kp / Ki / Kd** gains start at their defaults (1.0 / 0.1 / 0.5). Click **Show the new tables in NC Flash** again: it removes the two old tables and adds the three gains.

## Upgrading from 0.9.31–0.9.41
Those versions cut every spark for as long as the slip lasted. Saving with 0.9.44 or later replaces that with the closed-loop PID: **Enable, Slip Allowed, Min Speed, Min Pedal, Min RPM and Lockout are kept**, the old Cut Hold is removed, and the new settings start at their defaults. Click **Show the new tables in NC Flash** again to see them.

## Upgrading from 0.9.29–0.9.30
Those versions guessed at wheelspin from how fast the revs rose. Saving with 0.9.31 or later replaces that with wheel-slip detection: **Enable is kept**, a changed Min Pedal or Min RPM is kept, and the rest go to the new defaults (the old tables meant different things). Click **Show the new tables in NC Flash** again: it removes the old TC tables and adds the new ones.

## Not used
The factory TCS's own torque-reduction request to the ECU hasn't been identified, so TC doesn't use it.
