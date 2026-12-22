# Porting the patches to your ECU with Claude

> **Try `tools/port.py` first.** It does all of this automatically (see [porting.md](porting.md)). Use this guide when it stops, to port by hand, or to understand and double-check what it did.
>
> This guide covers the **ignition cut** and **rev-match**. Rev-match is now only the base of the [shift controller](extras.md#shift-controller), which needs more addresses. `port.py` finds those, and the ignition cut's **overheat protection**. The sites are described in [overrun.md](overrun.md#the-places-it-used) and [ignition-cut.md](ignition-cut.md#how-its-built) if you need to check them by hand.

The patches here are built for **LFJ1EE**. Other NC calibrations run closely related Mazda software, but every routine, RAM variable and table sits at a different address. This guide shows how to use **Claude Code** (Anthropic's coding assistant) to find those addresses in *your* ROM, build the patch files for *your* calibration, and check them before you go near the car.

You don't need to read assembly yourself, but you do need to **check what Claude tells you**. Claude can be wrong, and a wrong address in an ECU patch can stop the car running. The guide builds in checks at every step for that reason.

## What you need
| | |
|---|---|
| **Claude Code** | The Code tab of the Claude desktop app, or the `claude` command-line tool. It works on files on your own computer. |
| **Python 3.8+** | For the scripts Claude writes and runs. |
| **This repository** | Cloned or downloaded. |
| **Your stock ROM** | A read of *your* ECU before any tuning, and its calibration ID. |
| **A stock LFJ1EE ROM** | The reference. Claude compares your ROM against it. Stock ROMs are shared in the NC tuning community. |
| **Your calibration's table definition** | Your NC Flash / EcuFlash definition XML. It tells Claude where tables such as **RPM Fuel Cut** are in your ROM. |
| **A way to read ECU RAM and log** | To confirm the clutch and brake switch addresses on the car (step 5), and to test. |

**Keep your ECU reads private.** They contain data specific to your car. Claude works with them on your computer; don't commit them or post them online. The repo's `.gitignore` already blocks `.bin` files.

## Set up
1. Clone or download this repository and open its folder in Claude Code.
2. Make a folder called `work` inside it, and put three files there:
   - `work/mine.bin`: your stock read;
   - `work/lfj1ee.bin`: the stock LFJ1EE reference;
   - `work/mine.xml`: your calibration's definition.

   The whole `work/` folder is in `.gitignore`, so none of it can be committed by accident.
3. Start Claude Code in the repo folder. Work through the steps below **in order**, pasting each prompt and reading the answer before moving on. If Claude's answer doesn't match what the step says to expect, stop and ask it why.

> **Tip:** use Claude Code's **plan mode** for steps 2–4. Claude only reads and reports, and doesn't change anything until you approve.

## Step 1: Orientation
> Read README.md, docs/ignition-cut.md, docs/rev-match.md and docs/porting-with-claude.md, then scripts/build_igncut.py and scripts/build_revmatch.py. Summarise in plain words what each patch changes in the ROM, and list every LFJ1EE address they depend on. Don't change any files.

**Expect:** a list that matches the [LFJ1EE reference sheet](#lfj1ee-reference-sheet) at the bottom of this page.

## Step 2: Identify your ROM
> work/mine.bin is my stock ECU read and work/lfj1ee.bin is a stock LFJ1EE. Find the calibration ID string in each (on LFJ1EE it is at 0xB8046) and tell me mine. Check both are 1 MB SH-2E (big-endian) images. Then check that every flash area the patches use in LFJ1EE (0xFE000–0xFE19F and 0xFE300–0xFE7FF) is erased (all 0xFF) in my ROM, and not covered by my ROM's checksum table (LFJ1EE's table is at 0xFF650: entries of start, end, value). Report, don't change anything.

**Expect:**
- **Your calibration ID.** It often appears twice (LFJ1EE has it at `0xB8000` and `0xB8046`), and it can sit somewhere else entirely: LFLPED keeps it at `0xC0046`. Note the offset; the scripts check it.
- **Free space:** "all 0xFF" for both areas, and not checksummed. This was true for every calibration tested.

If an area isn't free or is checksummed, ask Claude to find another free, unchecksummed area. Then every address in the patch code and tables moves, including the NC Flash definitions.

## Step 3: Find the hook sites
> For each code site in the LFJ1EE reference sheet in docs/porting-with-claude.md, find the same code in work/mine.bin. Method: take the reference instructions around the site, mask out the bits that legitimately change between software builds (the displacement of mov.l/mov.w @(disp,PC), mova, bt/bf/bt.s/bf.s, bra/bsr), and search my ROM for that pattern. Try a long window first, then shorter ones, and accept a match only if it is unique. Besides windows centred on the site, also try windows that START at the site and windows that END at it: a site at the start of a routine has another function's code in front of it, which differs between builds. For the pedal-copy routine, don't match its exact bytes. Identify it by what it does: a tiny routine that loads the real-pedal float and stores it to the engine-side pedal float, then returns. Then list every literal in my ROM that points to its start. For each site, show me the reference disassembly next to the disassembly of the match in my ROM (tools/dis.py can disassemble), and say how confident you are. Don't change any files.

**Expect** one unique match for each site:
- the factory short-dwell test;
- the spark-advance sum load;
- the pedal-copy routine and the task-list literals that point to it (two of them on LFJ1EE);
- the throttle cross-check selector.

The disassembly side by side should look the same apart from addresses.

**What testing on other calibrations showed:**
- **The dwell test can be missed** by windows centred on it. In LFLPED it's identical in shape but sits at the very start of its routine, so only a window starting at the site finds it. Another way in: it's always 18 bytes before the instruction that loads the factory short dwell, which step 4 finds.
- **The pedal-copy routine is compiled differently between builds:**

  | ROM | Routine |
  |---|---|
  | LFJ1EE | `D32A F338 D12A 000B F13A` |
  | LFZZE0 | `D328 D128 F338 000B F13A` |
  | LFLPED | `D32E D22F F338 000B F23A` |

  It's the same job each time; that's why you match it by what it does.
- **Count the task-list literals.** LFJ1EE and the closely related builds have **two**; LFLPED has **one**. A different count means the routine is called at a different rate. Rev-match's hold time, clutch hold delay, on/off switch timings and damping are counted in calls (about 5.5 ms on LFJ1EE), so with a different count, **measure the call rate before trusting rev-match's timings**. Ask Claude how to log it.

**If a site has no match, or several:** your software differs there. Ask Claude to show the surrounding code in both ROMs and explain the difference. Only carry on if the routine clearly does the same job.

## Step 4: Map the RAM and table addresses
> For each RAM and calibration address in the reference sheet, find every instruction in work/lfj1ee.bin that loads it (as a mov.l literal). Find the same instruction in work/mine.bin with the masked-pattern method from step 3, read which address my ROM loads there, and tally the votes per address. Show me a table: name, LFJ1EE address, my address, votes agreeing / references mapped. Also check the RPM Fuel Cut table address against work/mine.xml. Finally confirm that RAM 0xFFFFAC10–0xFFFFAC17 and 0xFFFFAC50–0xFFFFAC59 are not referenced anywhere in my ROM (as a 32-bit literal, or as a sign-extended 16-bit mov.w literal). Don't change any files.

**Expect:** each address has a clear winner, ideally with all mapped references agreeing.
- **One stray vote** among many (for example 29 of 30) is normal: one reference was mapped to a look-alike piece of code.
- **Read some values straight from the sites.** The spark term, dwell flag, cruise flag and fuel-cut table are loaded right at the step 3 sites. Their literals there are the authority, and should agree with the vote. In LFLPED the spark term had only 2 references, split 1–1; the site settled it.
- **A real split** (no clear majority): treat that address as unknown until step 5 or further digging settles it.
- **RAM in use:** if `0xFFFFAC10`–`AC17` or `AC50`–`AC59` *is* referenced in your ROM, the rev-match RAM must move. **Check every hit by disassembly first.** In LFJ1EF the only "reference" to `0xFFFFAC14` was inside a data table that happens to decode like a `mov.w` instruction: a false alarm.
- **Expect real differences.** Even close builds move things. In LFZZE0 the clutch is `0xFFFF70FA` and the brake `0xFFFF70EA` (LFJ1EE: `7100` / `70EE`). LFLPED moves almost every RAM address.

## Step 5: Confirm the clutch and brake on the car
Code similarity is strong evidence, but **don't skip this.** These two switch addresses differ between builds, and rev-match opens the throttle based on them.

1. Ignition on, engine off. Save a RAM snapshot (`0xFFFF0000` upward) with **no pedals** pressed, one with **the brake held**, and one with **the clutch held**. Save them as `work/ram_none.bin`, `work/ram_brake.bin` and `work/ram_clutch.bin`.
2. Then ask:
> Compare work/ram_none.bin, work/ram_brake.bin and work/ram_clutch.bin (RAM starting at 0xFFFF0000). List the bytes that change only with the brake and only with the clutch, especially ones that go 0 → 1. Does that agree with the clutch and brake addresses from step 4?

**Expect:** one byte that's 0 normally and 1 with the brake, and the same for the clutch. These should match step 4.

## Step 6: Build your patches
> Make a copy of scripts/build_igncut.py and scripts/build_revmatch.py for my calibration (name them after it), using the addresses we found: replace every LFJ1EE code site, literal, RAM and calibration address, and set the calibration ID and its offset. Keep the patch code itself unchanged. Rebuild the dwell and spark hooks from MY ROM's factory code: the branch targets, literal positions and delay-slot instruction must come from my code, not be copied from LFJ1EE. Some addresses are hidden inside byte ranges, and those need changing too. For example, `rom[0x387F8:0x38802]` (pedal-copy check), `rom[0xB8046:0xB804C]` (calibration ID check) and `rom[0xBB9FC:0xBBA00]` (in the ignition-cut emulator) each end in a second LFJ1EE address. When you've finished, list EVERY hex constant left in the copied scripts and say for each one what it is: an address of mine, derived from one (such as start + length), owned by the patch (0xFB000 and above, or 0xFFFFAC00–0xFFFFACFF), or only in a comment. Fix anything else. Then build both patch files from work/mine.bin into patches/<my calibration>/, show me a list of every byte range each patch changes, and disassemble each changed hook site before and after.

**Check:**
- **The changed byte ranges** should be only:
  - **Ignition cut:** the dwell hook (13 instructions) and its literal; the spark hook (4 instructions) and its literal; the code and tables in free flash.
  - **Rev-match:** the two task-list literals; the cross-check literal; the code and tables in free flash.
- **The hooks:** after patching, each one should call the new code and otherwise keep the factory flow. The dwell hook's branches should land where the factory branches did.

## Step 7: Test in the emulators
> Adapt tests/igncut_emu.py and tests/revemu.py to my calibration's addresses (RAM addresses, the RPM Fuel Cut table, and how they find the code), apply my patches to a copy of work/mine.bin with scripts/apply_patch.py (extended for my calibration), and run both emulators. Show me the full output.

**Expect:** `ALL PASS` from both. **Don't flash anything that fails.**

**What a pass does and doesn't prove:** the emulators show the patch code works with the addresses you gave it. They can't show that those addresses are the right ones for your car; that's what steps 3–5 are for. A pass on top of clean steps 3–5 is what you want.

## Step 8: Table definitions
> Write NC Flash / EcuFlash table definitions for my patched ROM, based on ncflash/lfj1ee_custom_tables.xml, with addresses changed only where my build moved them. Save them as ncflash/<my calibration>_custom_tables.xml.

Then add them to your definition file with `python tools/add_definitions.py <your definition file> --cal <your ID> --source ncflash/<your calibration>_custom_tables.xml`. See [ncflash-ecuflash.md](ncflash-ecuflash.md).

## Step 9: Flash and test on the car
Follow [installing.md](installing.md) from step 4 onwards.
- **Do a Full Flash.**
- **Keep your stock read** to hand.
- **Test one feature at a time,** in a safe place, with a datalog, as described in [ignition-cut.md](ignition-cut.md#testing) and [rev-match.md](rev-match.md#testing).
- **Ignition cut first:** start with only the rev limiter, then launch and flat shift. Turn on rev-match last.

## How this guide was tested
On LFJ1EE itself, steps 2–4 return every address exactly, with unanimous votes. Four other calibrations, picked at random from a set of stock ROMs, were then run through the guide:

| Calibration | Steps 2–4 | Steps 6–7 |
|---|---|---|
| **LFJ1EF** | All sites and addresses found, unanimous votes; the `AC14` "use" was a data-table false alarm | Built; both emulators `ALL PASS`; only the expected bytes changed |
| **LFZZE0** | All found once the pedal copy was matched by behaviour; clutch, brake and several other RAM addresses differ from LFJ1EE | Built; both emulators `ALL PASS`; only the expected bytes changed |
| **LFN4EP** | Same results as LFZZE0 | Not built |
| **LFLPED** | Different layout (ID at `0xC0046`, most RAM moved). Everything found with the advice above, but the pedal copy has only **one** task-list literal (call-rate warning) | Not built |

None of these ports has been flashed to a car. Steps 5 and 9 are still yours to do.

## Share it (optional)
If it works on your car, consider opening a pull request with your calibration's build scripts, patch files, test changes and table definitions. **No ROMs or RAM snapshots.** Say which features you used.

## Good habits when working with Claude
- **Ask it to show evidence,** such as disassembly, byte dumps or vote counts, rather than accepting a bare answer.
- **Ask "how could this be wrong?"** at each step. It's good at finding holes in its own work when asked.
- **Keep the reference sheet below in the conversation;** it's what makes the search concrete.
- **If you get stuck,** open an issue with your calibration ID, model year, gearbox, and what step 3 or 4 reported. Leave out the ROM itself.

---

## LFJ1EE reference sheet
Everything both patches depend on, with the factory code at each site.

### Code sites
| Name | Address | Factory code (hex) | What it is / how the patch uses it |
|---|---|---|---|
| Dwell short-dwell test | `0x50D00` | `D035 6000 C820 0029 70FF 600B 8801 8F04 0009 D332 F338 A00B FE3A` | Inside the coil-dwell routine. Loads flag `0xFFFF7346`, tests bit 5. If set, loads the factory short dwell (`mov.l` → literal `0x50DDC` = table `0xBB9FC`) and branches to where the dwell is stored (`bra` to `0x50D30`, store in the delay slot). Otherwise `bf/s` to the normal dwell map (`0x50D1A`). **Patch:** replaced by `mov.l` (literal `0x50DDC` now = `0xFE000`), `jsr`, `nop`, `bf 0x50D1A`, `bra 0x50D30`, `FE3A`, then nops. The new routine returns T=1 + dwell in fr3 for "use this short dwell". |
| Spark-advance sum load | `0x4DAE8` | `D175 F230 D275 F118` | In the spark-advance sum (routine starts `0x4DA9C`): `mov.l` → literal `0x4DCC0` (= RAM `0xFFFF7D68`, an additive spark term), `fadd fr3,fr2`, `mov.l`, `fmov.s @r1,fr1`. **Patch:** `mov.l` (literal now = retard routine), `jsr @r1`, `fadd` in the delay slot, `mov.l`. The routine returns fr1 = term − retard while cutting. r0 is free here; the caller reloads fr0/fr3/fr5. |
| Pedal-copy routine | `0x387F8` | `D32A F338 D12A 000B F13A` | Copies real pedal `0xFFFF56C8` → engine-side pedal `0xFFFF6CA4`. Called from two task lists (about every 5.5 ms) through the literals below. |
| Task-list literals | `0x11B00`, `0x134D4` | value `0x000387F8` | **Patch:** both point to the rev-match routine (`0xFE400`), which does the pedal copy itself plus rev-match. |
| Throttle cross-check selector | `0xB5FF0` (the `mov.l` at `0xB5FDC`+0x14) | routine starts `2FE6 2FD6 FFFB 4F22 D4.. D3.. 430B 0009 DD.. DE.. D4.. D2.. 420B FF0C 600C 8801` | Chooses the throttle plausibility thresholds. The first `mov.l` loads RPM. The `mov.l` at `0xB5FF0` loads literal `0xB61F0` = cruise flag `0xFFFF585E`, used only here. **Patch:** that literal points to `0xFFFFAC12`, which rev-match sets to 1 only while it's opening the throttle. |

### RAM
| Name | LFJ1EE | Type / meaning |
|---|---|---|
| RPM | `0xFFFF6D5C` | float |
| Vehicle speed | `0xFFFF6D04` | float, km/h |
| Real pedal | `0xFFFF56C8` | float, % |
| Engine-side pedal | `0xFFFF6CA4` | float, % (written by the pedal copy) |
| Clutch switch | `0xFFFF7100` | byte, 1 = pressed (confirmed by RAM snapshots) |
| Brake switch | `0xFFFF70EE` | byte, 1 = pressed (confirmed by RAM snapshots) |
| Short-dwell flag | `0xFFFF7346` | byte, bit 5 |
| Spark term | `0xFFFF7D68` | float, degrees |
| Cruise flag | `0xFFFF585E` | byte |
| Rev-match state (patch's own) | `0xFFFFAC10`–`0xFFFFAC17`, `0xFFFFAC50`–`0xFFFFAC59` | must be unused by the factory software. `AC10`: hold timer, flag, gear, previous RPM. `AC50`: on/off switch, clutch hold delay counter. (romdrop uses `AC08`–`AC0B` and `AC18`–`AC21`, so those are avoided.) |

### Calibration tables
| Name | LFJ1EE | |
|---|---|---|
| RPM Fuel Cut | `0xC487C` | float. The ignition cut's normal cut point = this + offset. Loaded by the factory fuel-cut routine at `0x41432`. |
| Factory short dwell | `0xBB9FC` | float. Found from the dwell site. |

### Patch layout (in free, unchecksummed flash)
| Area | Contents |
|---|---|
| `0xFE000`–`0xFE17F` | Ignition-cut code: dwell routine at `0xFE000`, cut check, retard routine |
| `0xFE180`–`0xFE19F` | Ignition-cut tables |
| `0xFE300`–`0xFE37F` | Rev-match tables |
| `0xFE400`–`0xFE7FF` | Rev-match code |
| `0xFF650` | Checksum table (35 entries of start, end, value; block sum + value = `0x5AA5A55A`). `0xFB000`–`0xFF7FF` isn't covered. |
