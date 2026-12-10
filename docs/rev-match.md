# Downshift rev-match, upshift hold and anti-stall (LFJ1EE)

Patch file: `patches/lfj1ee/lfj1ee_downshift_revmatch.patch`. **Enable is 0 in the patch.** Turn it on in NC Flash when you're ready to test.

Every setting has a limit that the code enforces, so a wrong table value can't make it do anything dangerous. See [Safety limits, and why they're set where they are](#safety-limits-and-why-theyre-set-where-they-are).

## Downshift rev-match
- **When:** clutch **and** brake pressed, pedal released, above Min Speed.
- **What it does:** the ECU opens the throttle to hold the engine at the RPM the **next gear down** needs at your current speed (plus an offset). The target follows your speed as you brake.
- **Ends:** as soon as you release the clutch or the brake, press the accelerator, drop below Min Speed, or the hold time runs out.

### How it decides
- **Gear:** while the clutch is up, it learns the gear from RPM ÷ speed, matching the RPM-per-km/h table within ±8%.
- **Target:** speed × RPM-per-km/h of one gear lower + Offset, capped at Max Target RPM.
- **Throttle:** virtual pedal = Gain × (target − RPM) − Damping × (RPM change since the last call). It's clamped between 0 and Max Output Pedal (**40% hard limit in code**), and the ECU uses max(your pedal, virtual pedal), so your foot always wins.
- **Throttle-plausibility check:** relaxed **only while it's active**, the same way the factory does for cruise control.

## Deceleration gate (sporty-only blip)
So the blip fires when you're driving hard but not during gentle town or city braking, a downshift blip can be gated on how fast the car is slowing.

- **Setting:** *Blip only above deceleration* (km/h/s), NC Flash table `FE37C` / NC Patcher slider. **Default 12** (firm, sporty braking). `0` disables the gate, so it blips on every braked downshift (the old behaviour); lower it if you want the blip more often.
- **How it works:** every ECU call the patch takes the road speed (the ECU's own vehicle speed, from the front wheels) and tracks a smoothed rate of decrease in `FFFFAC6C`. A downshift blip is only allowed once that exceeds the threshold. It never affects upshift hold or anti-stall.
- **Approximate.** The km/h/s figure assumes a nominal ECU call rate, so the number is a guide, not a calibrated reading — set the slider by feel on the car. Typical sporty braking is well above gentle coasting, so there's a wide window to pick from.
- It only ever *withholds* a blip; it can't add throttle or change anything else.

## Clutch hold delay
**Emulator-tested, not yet on a car.**

The clutch switch closes near the top of the pedal travel, so without a delay the throttle can open while the clutch is still partly engaged, which jolts the car. The clutch hold delay makes downshift rev-match and upshift hold wait until the clutch has been **held down for a set time without coming up**:
- The timer starts when the clutch switch closes. If you let the clutch up before the time is reached, it starts again from zero on the next press, and nothing happens.
- Once the time is reached, rev-match starts as usual (the brake can be pressed before or after). Max Hold Time only starts counting after the delay.
- **Recommended 50–400 ms.** Below 50 ms it's effectively no delay. Above 400 ms the blip could start just as the clutch comes back up on a quick shift, which brings back the jolt at the other end, and the revs are late.
- **Allowed 0–500 ms, enforced in the code** (a larger value is used as 500 ms). 0 means no delay, the behaviour before this setting existed. The 500 ms cap means a wrong or corrupted value can't delay it far beyond a normal shift.
- **Default 150 ms.** Raise it if it still jolts as you press the clutch; lower it if the revs aren't up in time on quick downshifts.
- **Where to set it:**
  - NC Patcher's slider covers the recommended 50–400 ms in 10 ms steps. If your file already has a value outside that (set in NC Flash), NC Patcher shows it with a `*` and keeps it unless you move the slider.
  - NC Flash's *Clutch Hold Delay* table accepts the full 0–500 ms, in steps of 5.5 ms (one ECU call).
  - `upgrade_revmatch.py your.bin CLUTCHMS=200` accepts 0–500 ms.
- Anti-stall and the on/off gesture aren't delayed.

## On/off switch for downshift rev-match
**Emulator-tested, not yet on a car. Off by default** (On/Off Switch Enable = 0).

Turn downshift rev-match on or off from the driver's seat, without remapping:
1. **Stop the car** (below 3 km/h) and **hold the clutch down**.
2. **Tap the brake 3 times within 2 s** (Tap Window).
3. **Confirmation** (Confirm Time, default ~3 s), using the Confirm RPM tables (~2000 on / ~1500 off):
   - **Confirm via dash = 0 (default):** the **engine** holds that RPM with the rev-match controller (same as before). Real RPM may sit about 50–150 under the set value.
   - **Confirm via dash = 1:** the **tach shows** that RPM on the cluster (HS-CAN `0x201`) with **no throttle**. OBD / engine RPM stay near idle. Needs the calibration’s `0x201` TX buffer; if it isn’t found, confirmation stays engine-rev only.

How it behaves:
- **Clutch down the whole time.** The confirmation stops at once if you let the clutch up or the car moves. Pressing the accelerator still works as normal: your foot always wins.
- Confirm RPM is capped at 4000 and Confirm Time at 1100 calls (about 6 s). Leave Confirm via dash at **0 until you’ve car-validated** the tach cue (tach moves, OBD near idle, no DSC/network DTCs), then set it to 1.
- **It only switches downshift rev-match.** Upshift hold and anti-stall keep following their own Enable tables. The main Enable (`FE300`) stays the master switch: at 0, downshift rev-match is off whatever the switch says.
- **Every time the ECU powers up, the switch starts at On/Off Switch State at Start-up** (1 = on).
- Holding the brake down counts as one tap. Taps while the car is moving, or with the clutch up, don't count.

## Upshift hold
- **When:** clutch pressed **without** the brake, pedal released, Upshift Hold Enable on.
- **What it does:** if the revs fall below the RPM the **next gear up** needs, it adds just enough throttle to hold them there, so the revs settle where the next gear wants them.
- **Limit:** it can only *add* throttle. If the revs hang above the target, it can't pull them down.
- **Flat-foot shifts:** with your foot on the pedal it stays off, so it doesn't interfere with a flat-foot shift.

## Hold time
Up to **Max Hold Time** per clutch press: default 270 calls ≈ 1.5 s, limit 600 calls ≈ 3.3 s. It reloads when the clutch comes up, so every shift gets the full time.

## Anti-stall
**Working on a car. Off by default.**
- **When:** rev-match isn't active, speed ≤ Max Speed, the engine is running (> 300 rpm), and RPM is below the Anti-Stall RPM.
- **What it does:** adds Gain × (Anti-Stall RPM − RPM) of pedal, up to Max Pedal (**20% hard limit in code**).
- **Keep the Anti-Stall RPM below your idle target,** or it will raise your idle permanently.

## Safety limits, and why they're set where they are
Rev-match opens the throttle without your foot on the pedal, so every way it can act is fenced in. There are two kinds of limit:
- **Hard limits in the code.** They can't be exceeded by editing a table: a table value beyond one is quietly moved to the limit. They're there so that a typo, a corrupted table, or a value from another car can't make the engine do something dangerous.
- **Table settings with safe defaults.** You can change these in NC Flash or NC Patcher, within the hard limits, to suit your car and driving.

### Hard limits (in the code)
| What | Limit | Why |
|---|---|---|
| Throttle it can add (downshift and upshift) | **40% pedal** | A downshift blip needs much less: on the test car 15% pedal gave about 11% throttle above idle and the revs rose quickly. 40% leaves room for fast blips on any NC, while capping what a fault (wrong gear table, stuck switch) could do. |
| Throttle anti-stall can add | **20% pedal** | Anti-stall only needs to catch a dip at idle. 20% is far more than that, but low enough that it can never pull the car along on its own. |
| How long it holds per clutch press | **600 calls ≈ 3.3 s** | A downshift takes well under a second. If the clutch switch sticks, or you sit with the clutch down, the revs fall back to idle after this instead of being held indefinitely. |
| Clutch hold delay | **0–500 ms** (recommended 50–400) | 0 turns the delay off. The 500 ms cap stops a wrong or corrupted value from delaying it far beyond a normal shift. Inside that, under 50 ms is effectively no delay, so the throttle can open while the clutch is still biting (a jolt); over 400 ms, on a quick shift the blip could start just as the clutch comes back up (a jolt at the other end), and the revs would be late. That's why NC Patcher's slider stops at 50 and 400. |
| On/off confirmation RPM and time | **4000 rpm, 1100 calls ≈ 6 s** | The confirmation revs a stationary engine with no load. Keeping it to a mild, short hold avoids sitting at high revs in neutral. |
| Gears it will target | only gears with a non-zero RPM-per-km/h entry, **1st–6th** | No target from a gear that doesn't exist (6th on a 5-speed) or a nonsense gear value: it stays off instead. |
| Gear recognition | within **±8%** of a table entry, above **10 km/h** | Between gears, or with the clutch slipping, it keeps the last gear it was sure of rather than guess. |
| Engine running, for anti-stall | above **300 rpm** | So it never opens the throttle while cranking or after a stall. |
| Plausibility check | relaxed **only while it's adding throttle** | The ECU's throttle cross-check still protects you the rest of the time, exactly as with cruise control. |

### Built-in behaviour that always applies
- **Your foot always wins.** The ECU uses whichever is higher, your pedal or rev-match's, so pressing the accelerator is never blocked. Above Max Real Pedal (3%) rev-match stops altogether.
- **It stops at once** when you let the clutch up, release the brake (downshift), drop below Min Speed, or the hold time runs out.
- **It can only add throttle**, never cut it: it can't hold the revs down or stop the engine.

### Table settings with safe defaults
| Setting | Default | Why this default |
|---|---|---|
| Max Output Pedal | 30% (limit 40) | Fast enough for a crisp blip on the test car, with margin under the hard limit. |
| Max Real Pedal | 3% | Just above "foot off" so pedal noise doesn't switch it off, while any real throttle input hands control back to you. Also keeps it out of flat-foot shifts. |
| Min Speed | 15 km/h | Below this you're usually stopping, so it won't rev the engine while you brake to a halt with the clutch in. |
| Max Hold Time | 270 calls ≈ 1.5 s (limit 600) | Covers a normal downshift with time to spare. |
| Clutch Hold Delay | 150 ms (recommended 50–400, allowed 0–500) | Long enough for the pedal to be past the biting point on a normal press, short enough for the revs to be up before you release. |
| Max Target RPM | 6000 | Stops it chasing very high revs, e.g. 2nd→1st at speed (which would over-rev the engine when you let the clutch up). Keep it below your rev limit. |
| Anti-Stall Max Pedal | 10% (limit 20) | Enough to catch a bog on pull-away. |
| Anti-Stall RPM | 850 | Below the warm idle target, so it never raises your idle. |
| Anti-Stall Max Speed | 20 km/h | Pull-aways and crawling only. |

## Tables
### `DBW - Downshift Rev Match`
| Address | Table | Default |
|---|---|---|
| `FE300` | Enable | 0 |
| `FE320` | Target offset, rpm | +100 |
| `FE364` | On/off switch enable (stopped + clutch down + 3 brake taps) | 0 |
| `FE368` | On/off switch state at start-up (1 = on) | 1 |
| `FE374` | On/off switch tap window, calls of ~5.5 ms | 364 (2 s) |
| `FE328` | Confirm via dash (1 = tach cue, 0 = engine hold) | 0 |
| `FE36C` | Confirm RPM when switched on (limit 4000) | 2000 |
| `FE370` | Confirm RPM when switched off (limit 4000) | 1500 |
| `FE376` | Confirm time, calls of ~5.5 ms (limit 1100, 0 = no confirmation) | 545 (3 s) |

### `DBW - Upshift Hold`
| Address | Table | Default |
|---|---|---|
| `FE340` | Upshift hold enable | 0 |
| `FE344` | Upshift target offset, rpm | +150 |

### `DBW - Rev Match / Upshift Hold - Shared`
| Address | Table | Default |
|---|---|---|
| `FE304` | Max output pedal % (limit 40) | 30 |
| `FE308` | Max real pedal % allowed | 3 |
| `FE30C` | Min speed, km/h | 15 |
| `FE310` | Brake switch RAM address | `FFFF70EE` (LFJ1EE) |
| `FE316` | Max hold time, calls of ~5.5 ms (limit 600) | 270 |
| `FE378` | Clutch hold delay before it acts (u16 calls, shown in ms; 0–500 ms, 0 = no delay; 50–400 recommended) | 27 calls ≈ 150 ms |
| `FE318` | Gain, % pedal per rpm below target | 0.03 |
| `FE31C` | Damping, % per rpm rise per call | 0.3 |
| `FE324` | Max target RPM | 6000 |
| `FD000` | Gearing - Final drive ratio | your ECU's factory value (4.100) |
| `FD004` | Gearing - Gear ratios, 1st–6th (0 = no such gear) | your ECU's factory values (5-speed: 3.136, 1.888, 1.330, 1.000, 0.814, 0) |
| `FD01C` | Gearing - RPM per km/h at a 1:1 overall ratio (speed calibration) | 8.85 |

### `DBW - Anti-Stall`
| Address | Table | Default |
|---|---|---|
| `FE350` | Enable | 0 |
| `FE354` | Anti-stall RPM | 850 |
| `FE358` | Gain, % pedal per rpm below | 0.03 |
| `FE35C` | Max pedal % (limit 20) | 10 |
| `FE360` | Max speed, km/h | 20 |

## Gearing: a different diff or gearbox
Rev-match needs to know how many rpm each gear gives per km/h: to tell which gear you're in (when the clutch comes up) and what rpm the next gear down needs. It works that out in the ECU as **gear ratio × final drive × 8.85**, from three tables in NC Flash (or NC Patcher tab 3), under **DBW - Rev Match / Upshift Hold - Shared**:

- **Final drive ratio** and **Gear ratios, 1st–6th** start at **your ECU's own factory values** (a 6-speed gets its 6-speed ratios; a 5-speed has 0 for 6th).
- Fitted a **different diff** (e.g. a 4.30)? Change the final drive. A **different gearbox or gear set**? Change the gear ratios. Nothing else is needed, no re-patching.
- **Tyre size doesn't matter:** the ECU's own speed comes from wheel rotation too, so a bigger or smaller tyre changes rpm and indicated speed together.
- **RPM per km/h at 1:1** (8.85) is the speed calibration. Leave it unless gear detection is off by the same % in every gear (check with a datalog of RPM and Speed: measured rpm per km/h ÷ (ratio × final drive)). `python tools/gearcal.py your.bin your_log.csv` measures rpm per km/h per gear from a log.

Up to 0.9.54 this was one "RPM per km/h" table per gear (`FE328`). Re-patching with 0.9.55 or later works the ratios out of it, so the car behaves the same (within 0.2%; any values you'd tuned are kept exactly). The old table is removed from NC Flash when you click "Show the new tables in NC Flash".

## Tuning
| Symptom | Change |
|---|---|
| Revs fall short of the lower gear | Raise Offset or Gain |
| Revs overshoot or hunt | Raise Damping, or lower Gain |
| Hold ends too soon | Raise Max Hold Time |

Values that worked well on the test car for quicker downshifts: Max Output 35, Gain 0.04, Damping 0.15, Offset +200.

## Testing
Somewhere safe, with a datalog running (RPM, speed, pedal, throttle):
1. **Downshift:** brake, clutch in, select the lower gear. The revs should rise to the lower gear's RPM and hold while the clutch is in.
2. **Upshift** (if enabled): lift off, clutch in without braking. The revs should settle at the next gear's RPM instead of dropping to idle.
3. **Release:** let the clutch up, or release the brake during a downshift. It should stop at once.
4. **Anti-stall** (if enabled): pull away gently. If the revs dip below the anti-stall RPM, the throttle should open slightly.
5. **On/off switch** (if enabled), stopped in neutral: hold the clutch down and tap the brake 3 times.
   - Confirm via dash = 0: the engine holds about 1500 for 3 s (now off). Tap again: about 2000 (back on).
   - Confirm via dash = 1: the **tach** shows those RPMs with the engine near idle (check OBD). No DSC/network DTCs.
   Do a downshift while switched off: no blip. Let the clutch up during a confirmation: it should stop at once.

## Behaviour to know
- **Braking to a stop:** it holds the revs whenever the clutch and brake are down above Min Speed, including when you're just braking to a stop without changing gear. Keep Min Speed around 15 km/h for road use.
- **Skipped gears:** it targets **one** gear lower. A skipped-gear downshift (4th → 2nd) won't be fully matched.

## How it's built
- **Task hook:** the two task-list pointers at `0x11B00` and `0x134D4` normally call the stock pedal-copy routine `0x387F8`. They now call the rev-match routine at `0xFE400`, which does the same copy plus rev-match. With [traction control](traction-control.md) installed, they call TC at `0xFE800` instead, and TC calls rev-match through its pointer at `0xFE3BC`. Installing or updating rev-match on such a file changes that pointer, so TC stays in front, in either install order.
- **Two-path throttle software** (29 calibrations, e.g. LFLMED, LFLPEC, LFGMED, LF9HEE; from 0.9.32): the engine-side pedal is written by **two** copy routines, one in each of the two task lists that call the pedal copy on LFJ1EE.
  - List 1 copies the **pedal stage** (the pedal sensor, or a factory override constant).
  - List 2 copies a **processed** value of that stage, made by an extra routine this newer software has.
  - Rev-match takes over **both** copies. List 1 calls `0xFE400` and list 2 calls a short second entry at `0xFE7C0`, which loads list 2's value and runs the same code. With TC in front, TC's second entry `0xFE9C0` calls it through `0xFE3B8`.
  - It's one routine with one set of timers, so it still runs from both task lists at LFJ1EE's rate. The throttle request is always the larger of that path's value and the rev-match blip.
  - If the pedal stage's factory override byte is ever set, both entries hand straight back to the untouched factory copies.
  - **This layout isn't proven on a car yet.** It passes all the rev-match emulator tests through both entries.
- **Plausibility check:** literal `0xB61F0` points to a flag that's 1 only while rev-match is active.
- **Dash on/off confirmation (optional):** when Confirm via dash is 1 and the CAN `0x201` TX buffer is known, a post-pack stub at `0xFD840` (helper at `0xFD800`) writes confirm `rpm×4` into TX bytes 0–1 (the tach) after the factory packer; the rest of the message (bytes 2–3 are another value, 4–5 vehicle speed) and engine RPM `FFFF6D5C` are left alone. The factory packer address it hands back to is checked on every save: if it isn't valid, NC Patcher refuses rather than leave the dash message pointing at erased flash. Soft-fail: without TX/packer discovery, confirmation stays engine-rev only.
- **RAM:** `FFFFAC10`–`AC17` (hold timer, flag, gear, previous RPM) and `FFFFAC5C`–`AC6F` (on/off switch, taps, tap window, confirmation time, clutch hold delay, dash cue raw at `AC66`, deceleration estimate). `AC5C` holds the on/off switch: `5AA5` = on, `A55A` = off. Any other value means not set yet, so the start-up state is used.
  - Both areas are zero and unused by stock and romdrop code in RAM dumps.
  - Up to 0.9.23 the switch and delay used `AC18`–`AC21`. romdrop's own log definitions show it uses those bytes (VOLEFF, VOLFLOW, flat-shift and launch status), so on a romdrop ROM they would have clashed. They were moved in 0.9.24, and the emulator test now checks the patch never writes to romdrop's bytes.

`scripts/build_revmatch.py` contains the exact code. `tests/revemu.py` runs it against your ROM, including closed-loop simulations of a downshift, an upshift and a stall.

## Clutch-slip protection

**Off by default. Emulator-tested, not yet tested on a car.** It needs rev-match and the CAN wheel speeds. On a calibration whose wheel-speed address isn't known (LF9WEB and LFG3EE), rev-match installs without it and NC Patcher greys the box out.

With the clutch pedal up and a gear engaged, engine RPM should equal **rear wheel speed × gear ratio × final drive**
(the gearing tables above). If RPM stays well above that, the clutch is slipping. Rev-match then lowers the
engine-side pedal until the clutch grips again, and counts each slip event.

- **Wheelspin isn't clutch slip.** It compares RPM with the **rear** (driven) wheels. With wheelspin, RPM still
  matches the spinning rear wheels, so it only reacts when RPM runs ahead of them.
- **It ignores** slow driving and launches (below the minimum speed), the first moments after the clutch comes up
  (a normal shift taking up), a gear it isn't sure of, and missing wheel-speed data.
- **One event per slip:** a long slip counts once. The counter shows if the clutch starts slipping more often.
- **Never a full cut:** at most 50 % less pedal, whatever the table says. Your foot still sets the pedal; it is only
  reduced while slipping.

Switch it on in NC Patcher tab 2 with the **Clutch-slip protection** box in the rev-match section, or in NC Flash:

| Table (category "DBW - Clutch Slip Protection") | Default | Range |
|---|---|---|
| Enable | 0 (off) | 0 / 1 |
| Only above rear-wheel speed | 20 km/h | 5-80 |
| Slip threshold, RPM above the wheels | 300 rpm | 100-1500 |
| Confirm time | 55 calls (about 0.3 s) | 10-255 |
| Delay after clutch up | 90 calls (about 0.5 s) | 0-255 |
| Pedal cut while slipping | 30 % | 0-50 |

Tables at `0xFD200`-`0xFD217`, code at `0xFD240`-`0xFD3FF`, RAM `FFFFAC78`-`AC7F` (`AC7A` slipping, `AC7C` slip
events). The emulator tests are at the end of `tests/revemu.py`.
