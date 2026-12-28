# Rev-match: downshift blip, upshift hold and anti-stall

Rev-match is the base the [shift controller](extras.md#shift-controller) runs on. Rev-match works out the gear and how hard you are braking, and holds the settings below. The shift controller does the driving: the downshift blip, the upshift hold and the anti-stall. NC Patcher installs the two together, on [76 calibrations](calibrations.md#manual-calibrations).

**Files from before 1.3 beta** had rev-match's own three controllers. Saving one in NC Patcher adds the shift controller in their place, or takes rev-match out on a calibration that can't have it. Their gains and offsets, the 3 brake taps switch and the clutch-slip protection are gone. To switch the blip on and off while driving, use *Autoblip* on the Live tab.

## What it does
- **Downshift blip:** clutch **and** brake pressed, accelerator released, above Min Speed, braking hard enough. The ECU opens the throttle to bring the engine to the RPM the **next gear down** needs at your speed. Never from 2nd to 1st. A skipped gear (4th to 2nd) is only matched for one gear.
- **Upshift hold:** clutch **without** the brake. The revs settle at the next gear up instead of dropping towards idle. It only ever adds throttle.
- **Anti-stall:** catches the revs as you pull away or crawl.

## Blip only above deceleration
So the blip comes when you are driving hard and not in gentle town braking, it waits until the car slows by more than this setting (km/h/s).
- **Default 12**, which is firm braking. Lower it if a blip is missing; 0 blips on every braked downshift.
- Set it in NC Patcher tab 2 or table `FE37C`. You can also change it while driving, 0–15 on the Live tab.
- It never affects the upshift hold or the anti-stall. The figure is a guide, so set it by feel. Log **Deceleration** (PID `F4`) to see how hard you really brake.

## Clutch hold delay
The clutch switch closes near the top of the pedal travel. Without a delay the throttle can open while the clutch is still partly engaged, which jolts the car. So the blip and the upshift hold wait until the clutch has been down for a set time. If you let the clutch up sooner, nothing happens.
- **Default 150 ms.** Raise it if it jolts as you press the clutch; lower it if the revs are late on quick downshifts.
- **Recommended 50–400 ms**, which is NC Patcher's slider. Below 50 ms is effectively no delay. Above 400 ms the blip could start as the clutch comes back up.
- The table accepts 0–500 ms, in steps of 5.5 ms. A larger value is used as 500.
- The anti-stall isn't delayed.

## Safety limits, and why they're set where they are
This opens the throttle without your foot on the pedal, so every way it can act is fenced in.

**In the code, whatever the tables say:**

| What | Limit | Why |
|---|---|---|
| Throttle it can add | **40% pedal** | Leaves room for fast blips, while capping what a fault (wrong gear table, stuck switch) could do. |
| Throttle anti-stall can add | **20% pedal** | Far more than a dip at idle needs. |
| Clutch hold delay | **0–500 ms** | A wrong value can't delay it far beyond a normal shift. |
| Gears | only gears with a ratio in the table, recognised within **±8%** above **10 km/h** | It stays off instead of aiming at a gear that doesn't exist. |
| Throttle plausibility check | relaxed **only while it's adding throttle** | The same way the factory does for cruise control. |

**Always:**
- **Your foot wins.** The ECU uses whichever is higher, your pedal or the controller's.
- **It stops at once** when you let the clutch up, release the brake (blip) or drop below Min Speed.
- **It lets go after a time limit** per clutch press: 2.5 s for a hold and 1.5 s for a blip, unless you change it (NC Patcher accepts up to 3 s). If the clutch switch sticks, or you sit with the clutch down, the revs fall back to idle.
- **It only adds throttle.** The one exception is the shift controller's flat-foot upshift option, which shuts it for 1 s at most. It is off by default.

## Tables
| Address | Table | Default |
|---|---|---|
| `FE300` | Downshift blip: Enable | 0 |
| `FE37C` | Blip only above deceleration, km/h/s | 12 |
| `FE368` | On/off state at start-up (1 = on) | 1 |
| `FE340` | Upshift hold: Enable | 0 |
| `FE350` | Anti-stall: Enable | 0 |
| `FE360` | Anti-stall: Max Speed, km/h | 20 |
| `FE304` | Max output pedal % (limit 40) | 30 |
| `FE308` | Max real pedal % allowed | 3 |
| `FE30C` | Min speed, km/h | 15 |
| `FE324` | Max target RPM: keep it below your rev limit | 6000 |
| `FE378` | Clutch hold delay, ms | 150 |
| `FE310` | Brake switch RAM address | `FFFF70EE` (LFJ1EE) |
| `FD000` | Gearing: final drive ratio | your ECU's factory value |
| `FD004` | Gearing: gear ratios, 1st–6th (0 = no such gear) | your ECU's factory values |
| `FD01C` | Gearing: RPM per km/h at a 1:1 overall ratio | 8.85 |

How hard and how long the controller pushes, its RPM offsets, the anti-stall RPM and idle creep are in the shift controller's own tables.

## Gearing: a different diff or gearbox
The ECU works out the RPM each gear needs as **gear ratio × final drive × 8.85 × speed**. The ratios start at your ECU's own factory values.
- Fitted a **different diff**? Change the final drive. A **different gearbox**? Change the gear ratios. Nothing else is needed.
- **Tyre size doesn't matter:** the ECU's own speed comes from wheel rotation too, so RPM and indicated speed change together.
- **RPM per km/h at 1:1** (8.85) is the speed calibration. Leave it unless the RPM is off by the same % in every gear. `python tools/gearcal.py your.bin your_log.csv` measures it from a datalog.

## Testing
Somewhere safe, with a datalog running (RPM, speed, pedal, throttle, and PIDs `71`–`75`):
1. **Downshift:** brake firmly, clutch in, select the lower gear. The revs should rise to the lower gear's RPM and hold while the clutch is in.
2. **Upshift:** lift off, clutch in without braking. The revs should settle at the next gear's RPM.
3. **Release:** let the clutch up, or release the brake during a downshift. It should stop at once.
4. **Anti-stall:** pull away gently. The revs should not sag. **With it on the car can move without your foot on the accelerator.**

**Braking to a stop** with the clutch down counts as a downshift while you brake hard enough and are above Min Speed.

## How it's built
- **Task hook:** the two task-list pointers at `0x11B00` and `0x134D4` normally call the stock pedal-copy routine `0x387F8`. They now call the rev-match routine at `0xFE400`, which does the same copy and more. With [traction control](traction-control.md) installed they call TC at `0xFE800` instead, and TC calls rev-match through its pointer at `0xFE3BC`, in either install order.
- **Shift controller:** rev-match leaves through one jump, which goes to the shift controller. Rev-match's own controllers are switched off there, while its gear detection and braking estimate keep running.
- **Two-path throttle software** (29 calibrations, e.g. LFLMED, LFLPEC, LFGMED, LF9HEE): the engine-side pedal is written by **two** copy routines, one in each task list: one runs while the engine starts, the other once it runs. Rev-match (with the shift controller behind it) and traction control hook both. Traction control's second entry is at `0xFE9C0`.
- **Factory pedal override:** some calibrations can force the engine-side pedal to a fixed value, switched by a calibration byte that is 0 on all of them. If it is ever set, every call goes straight back to the untouched factory routine.
- **Plausibility check:** literal `0xB61F0` points to a flag that's 1 only while throttle is being added.
- **RAM:** `FFFFAC10`–`AC17` and `FFFFAC5C`–`AC6F`, unused by the factory software and romdrop.

`scripts/build_revmatch.py` and `app/shiftctl.py` contain the exact code. `tests/revemu.py` runs rev-match from your ROM.
