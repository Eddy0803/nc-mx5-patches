"""Exhaust flames (LFJ1EE, and every calibration ported for the Ford-derived extras; the addresses below are LFJ1EE's), for cars with no catalyst at all (full decat).

Two situations, one style picked in the app:
  lift-off   arm by pressing the pedal past Arm %, then lift to closed throttle: Duration seconds of flames, one burst a lift
  show       standing still in neutral, clutch down and brake on, the Show button held in the Live tab: the shift controller holds
             Show RPM and it flames in bursts (Burst on, Rest off, at most Show time a press)
  clean blue    lambda 1.00, 35 deg extra retard, no skipped firings
  long orange   lambda 0.80, 25 deg extra retard, fire one skip one (needs the cut method Per-firing dwell)

Nothing is written unless the file says "no catalyst" (table DECAT = 1), and the code does nothing while DECAT != 1. In
a file it is either the overrun crackle (for cars with a catalyst) or flames, never both.

Hard limits in the code, whatever the tables say (CAPS): lambda at least 0.70, extra retard at most 45 deg, at most 3 of
4 firings skipped, lift-off at most 4 s, show RPM at most 4000, show burst at most 3 s, show rest at least 2 s, show time
at most 20 s a press, coolant at least 60 C, the show ends 1.5 s after the app stops re-arming it.

Flash 0xE5000-0xE5BFF:
  +0x00..+0x18  the old value of each literal we hook (0xFFFFFFFF = not hooked), +0x1C version 'FLM1'
  +0x20..       tables (f32, see TBL), code from +0x80
RAM FFFF3D00-3D3F (keep-alive): +0 u8 0x5F (anything else = memory lost: start clean), +1 u8 state (0 off, 1 lift-off,
2 show burst, 3 show rest), +2 u8 armed, +3 u8 locked (bit 0 the budget used up, until 3 s are back; bit 1 heat guard
is used up), +4 f32 lift-off time left (s), +8 f32 heat budget: seconds of flames left (0-10, PID 7B's second byte),
+0xC f32 extra retard now, +0x10 u8 firings to skip now (0 = clean blue), +0x11 u8 firings skipped in a row so far
(0xFF = fire next), +0x12 u16 the normal coil charge time from before our skips, +0x14 u32 TCNT0 at the last DFCO call,
+0x18 f32 show time used in this press (s), +0x1C f32 left of this burst / rest (s), +0x20 u16 0x5F5F + u16 Show RPM:
the shift controller's request (0 = none), +0x24 u32 TCNT0 at the last "Show held", +0x28 u32 TCNT0 when the request was
written (the shift controller takes it for 0.1 s only), +0x2C u8 the button (1 held), +0x2D u8 1 = this press's show is
over (until the button is let go), +0x2E u8 0x5A-0x5E = the PID after 1-5 7As is a command, +0x30 u8 the style
switched live (0x6A clean blue, 0x6B long orange), +0x31 u8 lift-off switched live (0x6C on, 0x6D off): any other value,
or the memory lost (cleared to 0), = the file's table. +0x34 u32 TCNT0 at the last 7A (it arms for 50 ms only).
PIDs (private mode $01, in front of the OBD live data patch's pointers, the launch pops' way; decode() reads 7A + 7B +
7D):
  7A  2 bytes: the state (0 off, 1 lift-off, 2 show burst, 3 show rest), then the lock bits (bit 0 own budget used up,
      bit 1 heat guard used up) + flags in the high nibble (0x10 Show button held, 0x20 show over for this press, 0x40
      the shift controller asked). It arms the next PID, for 50 ms only (the PIDs of one request come microseconds
      apart; a logger's next request later finds it disarmed); 7As in a row count up (1-5).
  7B  2 bytes: seconds left of the running lift-off / show x 10 (u8), then the heat budget left x 10 (u8). Disarms.
  7C  right after exactly one 7A = "Show held" (refreshes the keep-alive), any other way = "Show off" (the request
      cleared at once); answers the state. Any other PID disarms.
  7D  the live switches (no reflash; kept in the keep-alive RAM). Right after n 7As a command: 1 clean blue, 2 long
      orange, 3 lift-off on, 4 lift-off off, 5 both back to the file's settings. 1 byte: bits 0-1 the style switched
      live (0 none, 1 blue, 2 long orange, 3 long orange asked but the per-firing dwell cut is not in the file: clean
      blue), bits 2-3 lift-off switched live (0 none, 1 off, 2 on), bit 4 long orange possible, bit 5 long orange in
      effect, bit 6 lift-off flames on in effect. Disarms.
So a request ending in 7A arms: the app's hold is 01 7A 7C, its release 01 7B 7C, its status 01 7A 7B 7D, a switch
01 + n x 7A + 7D (at most 6 PIDs).

Standing flames (show): while the Show button is held (the app re-arms it at least every second; 1.5 s without = let go),
show mode on, DECAT = 1, the shift controller in the file, standing still (< 1 km/h), clutch down, brake on, real pedal at
most MaxPedal (rev-match's, 5 % at most), coolant over max(Coolant at least, 60): the shift controller is asked to hold Show RPM (at
most 4000). It takes it only once the clutch has been down for its clutch delay and 0.5 s; flames run only while it holds
the revs (its state 4, FFFF3C71), in bursts: Burst s (at most 3) of state 2 (the style's retard, skips, and in long orange
the fuel), Rest s (at least 2) of state 3 (nothing), from the start for Show time s (at most 20). Any stop ends it in that
DFCO call (the request cleared) and the show stays over until the button is let go and pressed again. The shift
controller checks the same conditions itself every call, and the request's age, so either one alone lets go; it also
ends it when the revs fall 400 rpm under Show RPM after reaching it (a clutch that bites), and flames follow the next call.

Heat budget (BUDGET, fixed in the code): 10 s of flames in a row (lift-off and show bursts count, show rests don't), 1 s
back per 5 s without, time from TCNT0. Used up: flames stop in that call (lift-off disarmed, a show over and the throttle
back to the driver) and stay off until 3 s are back. Memory lost: full; a budget that is not a number or out of 0-10 with
the memory good: empty and locked. Heat guard in the file: it counts flames (state 1 or 2) at 1 s per s as its other
parts, and while it is used up flames stop as at the end of their own budget (they read its lock).

Where it hooks in (all put back on removal, from the slots):
  - the DFCO task literal 0x1384C (factory DFCO routine 0x45940) -> FUEL: the old routine first, then while lift-off
    flames run the DFCO multiplier FFFF7560 = 1 / lambda. Lift-off works as the overrun crackle's: pedal past Arm arms it
    and sets Duration; at Closed throttle, in the rpm window, coolant warm, it runs until the time is used up, then
    waits for the next press past Arm. Clutch pressed: only below 3 km/h (a standing free-rev). Time from TCNT0.
  - the spark-sum load of the factory term FFFF9F74 at 0x4DAF4 becomes a call through literal 0x4DCC8 to SPK (as the
    overrun crackle does): fr3 = the term + the style's extra retard while state is 1 or 2 (the term is a retard).
  - the cut chain, in front of launch pops (or of the ignition cut's coil hook without them), on the literal launch
    pops use: SKIP. While flames run in long orange it fires one firing and skips 1-3 (skip = return, the per-firing
    dwell cut then cuts it; fire = the chain's pass exit 0xFF538) and writes the coil charge time FFFF4D98 in the same
    call, as launch pops do. Otherwise every firing goes straight on to what was there (launch pops keep working).
    Long orange needs the per-firing dwell cut (cutchain) in the file: install refuses it otherwise. A charge time put
    back after our skips is never more than 10 ms (garbage in the memory).
  - the DFCO hook (FUEL) runs the heat budget first (BUDG), then the show (SHOW), then lift-off.
  - the fuel loop's literal 0x17C04, behind what was there (launch pops' extra fuel, or the factory 0x42D26): FUEL2.
    In a show burst in long orange it multiplies the global fuel multiplier FFFF745C by 1 / lambda.
  - the OBD live data patch's SUP / DATA pointers: SUP / DATA (PIDs 7A-7C), in front of what answers now.
Standing flames need the shift controller (and rev-match): without it they go in with show mode off (a note says so).
In NC Patcher's save (attach_core) flames replace the overrun crackle: one or the other in a file.
Every table the code reads is clamped to its range (inside CAPS) in the code, and one that is not a number reads as
its default; STYLE / OSKIP / LEN are rounded. DECAT must be exactly 1, or nothing runs.
"""
import os, struct

import core as _core
import sh2text
import lcpop as LP
import cutchain as CC
import heatguard as HG

FX, AD, LY, OB, IG, OV = LP.FX, LP.AD, LP.LY, LP.OB, LP.IG, HG.OV
SH = HG.SH

AREA, AREA_END = 0xE5000, 0xE5C00
SLOTS = ('PREV_DFCO', 'PREV_SPARK', 'PREV_CHAIN', 'HOOK', 'PREV_SUP', 'PREV_DATA', 'PREV_FUEL')    # +0x00..+0x18
PREV_DFCO, PREV_SPARK, PREV_CHAIN, HOOK, PREV_SUP, PREV_DATA, PREV_FUEL = (AREA + 4 * i for i in range(len(SLOTS)))
VER = AREA + 0x1C
VERSION = 0x464C4D31                        # 'FLM1'
KEYS = ('DECAT', 'STYLE', 'LEN', 'LDUR', 'LRMIN', 'LRMAX', 'ARM', 'CLOSED', 'TMIN', 'BLAM', 'BRET', 'OLAM', 'ORET', 'OSKIP',
        'SHEN', 'SRPM', 'SBURST', 'SREST', 'STIME')
TBL = {k: AREA + 0x20 + 4 * i for i, k in enumerate(KEYS)}
CODE = AREA + 0x80                          # (tables end at +0x6C)
STYLES = ('blue', 'orange')                 # STYLE table: 0 = clean blue, 1 = long orange
DEFAULTS = {'DECAT': 0.0, 'STYLE': 0.0, 'LEN': 1.0, 'LDUR': 2.0, 'LRMIN': 2500.0, 'LRMAX': 6500.0, 'ARM': 20.0,
            'CLOSED': 2.0, 'TMIN': 70.0, 'BLAM': 1.00, 'BRET': 35.0, 'OLAM': 0.80, 'ORET': 25.0, 'OSKIP': 1.0,
            'SHEN': 1.0, 'SRPM': 3000.0, 'SBURST': 1.5, 'SREST': 3.0, 'STIME': 10.0}
LIMITS = {'DECAT': (0.0, 1.0), 'STYLE': (0.0, 1.0), 'LEN': (0.0, 1.0), 'LDUR': (0.5, 4.0), 'LRMIN': (1500.0, 7000.0),
          'LRMAX': (2000.0, 7500.0), 'ARM': (5.0, 80.0), 'CLOSED': (0.0, 10.0), 'TMIN': (60.0, 110.0),
          'BLAM': (0.95, 1.05), 'BRET': (0.0, 45.0), 'OLAM': (0.70, 0.90), 'ORET': (0.0, 45.0), 'OSKIP': (1.0, 3.0),
          'SHEN': (0.0, 1.0), 'SRPM': (1500.0, 4000.0), 'SBURST': (0.5, 3.0), 'SREST': (2.0, 10.0), 'STIME': (2.0, 20.0)}
WHOLE = ('DECAT', 'STYLE', 'LEN', 'OSKIP', 'SHEN')
NAMES = {'DECAT': 'This car has no catalyst (full decat)', 'STYLE': 'Style (0 clean blue, 1 long orange)',
         'LEN': 'Lift-off flames on', 'LDUR': 'Lift-off duration (s)', 'LRMIN': 'Lift-off from RPM',
         'LRMAX': 'Lift-off up to RPM', 'ARM': 'Arm above pedal %', 'CLOSED': 'Closed throttle below pedal %',
         'TMIN': 'Coolant at least (C)', 'BLAM': 'Clean blue lambda', 'BRET': 'Clean blue extra retard (deg)',
         'OLAM': 'Long orange lambda', 'ORET': 'Long orange extra retard (deg)', 'OSKIP': 'Long orange skipped firings',
         'SHEN': 'Show mode on', 'SRPM': 'Show RPM', 'SBURST': 'Show burst (s)', 'SREST': 'Show rest (s)',
         'STIME': 'Show time a press (s)'}
# the code's own limits: never passed whatever the tables hold
CAPS = {'LAM_MIN': 0.70, 'RET_MAX': 45.0, 'SKIP_MAX': 3, 'LDUR_MAX': 4.0, 'SRPM_MAX': 4000.0, 'SBURST_MAX': 3.0,
        'SREST_MIN': 2.0, 'STIME_MAX': 20.0, 'TMIN_FLOOR': 60.0, 'KEEPALIVE': 1.5}
S = 0xFFFF3D00                              # keep-alive RAM, 0x40 bytes (layout under "RAM" in the docstring)
S_END = S + 0x40
MAGIC = 0x5F                                # S+0: anything else = memory lost, start clean
TCNT0 = SH.TCNT0                            # free-running timer, 4 MHz
FL_REQ, FL_STAMP = S + 0x20, S + 0x28        # show mode: the request and when it was written (layout in the docstring)
KEEP_TICKS = round(CAPS['KEEPALIVE'] * 4e6)  # no "Show held" for 1.5 s: the show is over
ARM_TICKS = round(0.05 * 4e6)               # a 7A arms the next PID for 50 ms only (one request's PIDs: microseconds)
BUDGET = {'FULL': 10.0, 'EARN': 5.0, 'RESUME': 3.0}         # heat budget: 10 s of flames in a row, 1 s back per 5 s
                                                            # without, allowed again at 3 s (S+8, the lock at S+3)
DW_MAX = 2500                               # a coil charge time put back after our skips: never over 10 ms (4 us counts)
PIDS = (0x7A, 0x7B, 0x7C, 0x7D)             # status / state, seconds left, show request / keep-alive, live switches
PID_LEN = {0x7A: 2, 0x7B: 2, 0x7C: 1, 0x7D: 1}
LIVE = S + 0x30                             # u8 style switched live (STY_*), +1 u8 lift-off switched live (LIFT_*);
STY_BLUE, STY_ORANGE, LIFT_ON, LIFT_OFF = 0x6A, 0x6B, 0x6C, 0x6D   # any other value (or the memory lost): the file
CMDS = ('blue', 'orange', 'lift on', 'lift off', 'file')     # 7D after 1-5 7As: this command (CMDS[n - 1])
CC_LIT, CC_ADAPT = CC.SCHED_LIT, CC._L['ADAPT']             # the per-firing dwell cut is in the file: this literal
assert (SH.FL_VER, SH.FL_VERSION, SH.FL_REQ, SH.FL_STAMP, SH.FL_RPM_MAX) == (VER, VERSION, FL_REQ, FL_STAMP, CAPS['SRPM_MAX'])
assert SH.FL_FRESH == 400000 and PIDS == tuple(range(PIDS[0], PIDS[0] + len(PIDS))) and set(PID_LEN) == set(PIDS)
assert (STY_BLUE, STY_ORANGE, LIFT_ON, LIFT_OFF) == tuple(range(STY_BLUE, STY_BLUE + 4)) and LIFT_OFF < 0x80 and MAGIC < STY_BLUE  # (7D: S+0x30 + n // 2 = 0x6A + n)
assert (HG.FL_VER, HG.FL_VERSION, HG.FL_S, HG.FL_MAGIC) == (VER, VERSION, S, MAGIC)      # heat guard counts flames from these
USED_PIDS = set(range(0x71, 0x7A)) | {0x9C, 0x9D, 0x9E, 0x9F, 0xB6, 0xBF, 0xCD, 0xCF, 0xD8, 0xD9} | set(range(0xE1, 0x100))

assert set(TBL) == set(DEFAULTS) == set(LIMITS) == set(NAMES) and max(TBL.values()) + 4 <= CODE
assert all(LIMITS[k][0] <= v <= LIMITS[k][1] for k, v in DEFAULTS.items())
assert LIMITS['BLAM'][0] >= CAPS['LAM_MIN'] and LIMITS['OLAM'][0] >= CAPS['LAM_MIN'] and LIMITS['BRET'][1] <= CAPS['RET_MAX'] \
    and LIMITS['ORET'][1] <= CAPS['RET_MAX'] and LIMITS['OSKIP'][1] <= CAPS['SKIP_MAX'] and LIMITS['LDUR'][1] <= CAPS['LDUR_MAX'] \
    and LIMITS['SRPM'][1] <= CAPS['SRPM_MAX'] and LIMITS['SBURST'][1] <= CAPS['SBURST_MAX'] \
    and LIMITS['SREST'][0] >= CAPS['SREST_MIN'] and LIMITS['STIME'][1] <= CAPS['STIME_MAX'] and LIMITS['TMIN'][0] >= CAPS['TMIN_FLOOR']
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'flames flash overlaps a public patch'
assert AREA_END <= HG.AREA and AREA_END <= SH.AREA and AREA_END <= LP.AREA
assert S >= HG.S_END and S >= SH.S_END and S >= LP.S + 0x20
assert not set(PIDS) & (USED_PIDS | set(SH.PIDS) | set(HG.PIDS) | set(LP.HZ_PIDS) | {LP.PID})
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)

u32, f32 = LP.u32, LP.f32


def supported(A):
    """the brap's calibrations that also have the fuel-cut (DFCO) and spark-sum sites flames hook"""
    return FX.supported(A) and bool(A.get('dfco_lit')) and bool(A.get('spark2_site'))


# ---------------------------------------------------------------- ECU code
def _fpu(src):
    """lcpop's FPU words, plus fcmp/eq FRm,FRn (F n m 4)"""
    import re
    src = re.sub(r'fcmp/eq\s+fr(\d+),\s*fr(\d+)', lambda m: f'.word {0xF004 | int(m[2]) << 8 | int(m[1]) << 4:#x}', src)
    return LP._fpu(src)


def _tv(key, fr='fr0'):
    """fr0 = table `key`, not a number -> its default, clamped to its range (inside CAPS) in code. Uses r1, r2, fr1"""
    return f'    li r1,T_{key}\n    li r2,K_{key}\n    bsr TV\n    nop\n' + (f'    fmov fr0,{fr}\n' if fr != 'fr0' else '')


def _back(lbl):
    """r3 = firings skipped in a row before this one: 1-3 -> the normal coil charge time (S+0x12) back, so our last
    skip doesn't cost this firing; never more than 10 ms (garbage in the memory). r6 = S+0x10; uses r0, r1"""
    return f'''    mov r3,r0
    add #-1,r0
    mov #{CAPS['SKIP_MAX']},r1
    cmp/hs r1,r0
    bt {lbl}
    mov.w @(2,r6),r0
    extu.w r0,r0
    tst r0,r0
    bt {lbl}
    li r1,{DW_MAX}
    cmp/hi r1,r0
    bf {lbl}m
    mov r1,r0                   ; never longer than 10 ms
{lbl}m:
    li r1,DWELL_RAM
    mov.w r0,@r1
{lbl}:
'''


def _x10(lbl):
    """r0 = fr0 x 10 as a byte: not a number or below 0 -> 0, over 25.5 -> 255. Uses r1, fr0, fr1, fpul"""
    return f'''    li r1,C_10
    fmov.s @r1,fr1
    fmul fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt {lbl}1
    fmov fr1,fr0
{lbl}1:
    li r1,C_255
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf {lbl}2
    fmov fr1,fr0
{lbl}2:
    ftrc fr0,fpul
    sts fpul,r0
'''


def _src():
    t, back = _tv, _back
    n = [0]
    def far(cond, to):
        """go to `to` when T == cond (any distance)"""
        n[0] += 1
        return f'    {"bf" if cond else "bt"} z{n[0]}\n    bra {to}\n    nop\nz{n[0]}:\n'
    def carry():
        """fr5 = what the last burst / rest overran by, -0.1..0 s (else 0): taken off the next, so the times don't drift"""
        n[0] += 1
        return (f'    li r1,C_M01\n    fmov.s @r1,fr1\n    fcmp/gt fr1,fr5\n    bf y{n[0]}\n    fldi0 fr1\n    fcmp/gt fr1,fr5\n'
                f'    bf v{n[0]}\ny{n[0]}:\n    fldi0 fr5\nv{n[0]}:\n')
    L_STY, L_LIFT = LIVE - S, LIVE + 1 - S
    return f'''
; =============== FUEL: the DFCO task slot. The previous routine (the factory DFCO) first, then lift-off flames:
; while they run, the DFCO multiplier = 1 / lambda. Uses r0-r4, r7, fr0-fr7, fpul (caller-saved only)
FUEL:
    sts.l pr,@-r15
    li r1,PREV_DFCO
    mov.l @r1,r0
    jsr @r0
    nop
    li r7,S
    li r1,TCNT0
    mov.l @r1,r3                ; r3 = now (4 MHz)
    mov.b @r7,r0
    cmp/eq #{MAGIC},r0
    bt f_warm
    mov #0,r0                   ; memory lost (power-up, garbage): start clean
    mov.b r0,@(1,r7)
    mov.b r0,@(2,r7)
    mov.b r0,@(3,r7)            ; not locked
    mov.l r0,@(4,r7)
    mov.l r0,@(12,r7)
    mov.l r0,@(24,r7)           ; +0x18..+0x2F show mode: none, the shift controller not asked, the button let go
    mov.l r0,@(28,r7)
    mov.l r0,@(32,r7)
    mov.l r0,@(36,r7)
    mov.l r0,@(40,r7)
    mov.l r0,@(44,r7)
    mov.l r0,@(48,r7)           ; +0x30 / +0x31 the live switches: the file's settings
    mov r7,r1
    add #16,r1
    mov.b r0,@r1
    mov.w r0,@(2,r1)            ; +0x12 normal coil charge time: none kept
    mov #-1,r0
    mov.b r0,@(1,r1)            ; +0x11 skip pattern: fire first
    mov.l r3,@(20,r7)
    li r1,C_FULL
    fmov.s @r1,fr0
    mov #8,r0
    fmov.s fr0,@(r0,r7)         ; the heat budget: full
    mov #{MAGIC},r0
    mov.b r0,@r7
f_warm:
    mov.l @(20,r7),r0
    mov.l r3,@(20,r7)
    sub r0,r3                   ; ticks since the last call
    li r1,80000                 ; never more than 20 ms
    cmp/hi r1,r3
    bf f_dt
    mov r1,r3
f_dt:
    lds r3,fpul
    float fpul,fr7
    li r1,C_TICK
    fmov.s @r1,fr0
    fmul fr0,fr7                ; fr7 = seconds since the last call
    bsr BUDG                    ; the heat budget (the state still the last call's): S+3 = 0 when flames may run
    nop
    bsr SHOW                    ; standing flames first: T = 1 while a show runs (state 2 / 3 set there)
    nop
    bf f_lift
    bra f_out
    nop
f_lift:
    mov #0,r0
    mov.b r0,@(1,r7)            ; state 0 unless lift-off flames run in this call
    li r1,T_DECAT
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/eq fr0,fr1             ; "no catalyst" ticked: exactly 1
    bf f_dis
    mov.b @(3,r7),r0
    tst r0,r0                   ; heat budget used up, or heat guard's
    bf f_dis
    bsr LENX                    ; lift-off flames on (switched live, else the table)
    nop
    bf f_dis
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bf f_nocl
    li r1,SPEED
    fmov.s @r1,fr0
    li r1,C_CLV
    fmov.s @r1,fr1
    fcmp/gt fr0,fr1             ; clutch pressed: only below 3 km/h (a standing free-rev)
    bf f_dis
f_nocl:
    li r1,PEDAL
    fmov.s @r1,fr6              ; fr6 = pedal %
    fcmp/eq fr6,fr6
    bf f_out                    ; unreadable: nothing
{t('ARM')}    fcmp/gt fr6,fr0             ; Arm > pedal ?
    bt f_noarm
    mov #1,r0
    mov.b r0,@(2,r7)            ; on the pedal: armed, time left = Duration
{t('LDUR')}    mov #4,r0
    fmov.s fr0,@(r0,r7)
    bra f_out
    nop
f_noarm:
{t('CLOSED')}    fcmp/gt fr0,fr6             ; pedal > Closed: part throttle, keep armed
    bt f_out
    mov.b @(2,r7),r0
    cmp/eq #1,r0
    bf f_out
    bra f_go
    nop
f_dis:
    mov #0,r0
    mov.b r0,@(2,r7)            ; disarmed until the pedal goes past Arm again
f_out:
    lds.l @r15+,pr
    rts
    nop
    .pool
f_go:
    li r1,RPM
    fmov.s @r1,fr5
{t('LRMIN')}    fcmp/gt fr0,fr5             ; rpm > from  (not a number: no)
    bf f_dis
{t('LRMAX')}    fcmp/gt fr5,fr0             ; up to > rpm (from > up to: never)
    bf f_dis
    li r1,ECT
    fmov.s @r1,fr5
{t('TMIN')}    fcmp/gt fr0,fr5             ; coolant > Coolant at least (60 C floor: its range starts there)
    bf f_dis
    mov #4,r0
    fmov.s @(r0,r7),fr5         ; time left
    fldi0 fr1
    fcmp/gt fr1,fr5
    bf f_dis
    li r1,C_LDURMAX
    fmov.s @r1,fr1
    fcmp/gt fr1,fr5             ; more than the cap: not ours (garbage), end
    bt f_dis
    fsub fr7,fr5
    fmov.s fr5,@(r0,r7)
    bsr STYX                    ; long orange (switched live, else the table)
    nop
    bt f_orange
{t('BLAM', 'fr6')}{t('BRET')}    mov #0,r4                   ; clean blue: no skipped firings
    bra f_set
    nop
f_orange:
{t('OSKIP')}    li r1,C_HALF
    fmov.s @r1,fr1
    fadd fr1,fr0
    ftrc fr0,fpul
    sts fpul,r4                 ; r4 = skipped firings, 1-3 (rounded)
{t('OLAM', 'fr6')}{t('ORET')}f_set:
    mov #12,r0
    fmov.s fr0,@(r0,r7)         ; retard now
    mov r7,r1
    add #16,r1
    mov.b r4,@r1                ; skipped firings now
    fldi1 fr1
    fdiv fr6,fr1                ; 1 / lambda
    li r1,MULT
    fmov.s fr1,@r1
    mov #1,r0
    bra f_out
    mov.b r0,@(1,r7)            ; state 1: lift-off flames
    .pool

; =============== SKIP: in the cut chain, once per firing, in front of what was there (launch pops, or the ignition
; cut's coil hook). r4 = cylinder and pr kept; free: r0-r3, r5-r7, fr0-fr1, fpul. While flames run (state 1, or 2 = show
; burst) in long orange (skip count S+0x10 = 1-3, 0 = clean blue): fire one, skip that many. Skip = return (the
; per-firing dwell cut cuts this firing), fire = the chain's own pass exit. The coil charge time FFFF4D98 is written
; here too, in the same call, as launch pops do: a skip or a spark is never one firing late. Otherwise: on to the next.
; S+0x11 u8 = skipped in a row so far (0xFF: fire next), S+0x12 u16 = the normal charge time from before our skips
SKIP:
    li r7,S
    mov.b @r7,r0
    cmp/eq #{MAGIC},r0
    bf c_next                   ; memory lost: touch nothing
    mov.b @(1,r7),r0
    cmp/eq #1,r0
    bt c_st
    cmp/eq #2,r0
    bf c_end
c_st:
    li r1,LATCH
    mov.b @r1,r0
    tst r0,r0
    bf c_end                    ; the plain cut (rev limiter) is on: it decides
    li r1,T_DECAT
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/eq fr0,fr1
    bf c_end
    li r1,RPM
    fmov.s @r1,fr0
    li r1,C_RUN
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0             ; keep-alive memory: never while cranking
    bf c_end
    mov r7,r6
    add #16,r6                  ; r6 = S+0x10
    mov.b @r6,r0
    extu.b r0,r2                ; r2 = firings to skip
    tst r2,r2
    bt c_end                    ; clean blue: none
    mov #{CAPS['SKIP_MAX']},r0
    cmp/hi r0,r2
    bf c_n
    mov r0,r2                   ; never more than 3 of 4
c_n:
    li r1,T_DW
    fmov.s @r1,fr0
    li r1,C_MINDW
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bt c_dw
    fmov fr1,fr0                ; at least 0.2 ms (not a number: 0.2)
c_dw:
    li r1,C_250
    fmov.s @r1,fr1
    fmul fr1,fr0
    ftrc fr0,fpul
    sts fpul,r5                 ; r5 = the cut charge time, 4 us counts (the per-firing dwell cut's own)
    mov.b @(1,r6),r0
    extu.b r0,r3                ; r3 = skipped in a row so far
    cmp/hs r2,r3
    bt c_fire
    tst r3,r3                   ; ---- this one is skipped
    bf c_have                   ; the last one was skipped too: the value there is ours
    li r1,DWELL_RAM
    mov.w @r1,r0
    extu.w r0,r0
    mov r5,r1
    shll r1
    cmp/hi r1,r0
    bf c_have
    mov.w r0,@(2,r6)            ; the normal charge time
c_have:
    add #1,r3
    mov r3,r0
    mov.b r0,@(1,r6)
    li r1,DWELL_RAM
    rts
    mov.w r5,@r1
c_fire:                         ; ---- this one fires
    mov #0,r0
    mov.b r0,@(1,r6)
{back('c_f')}    li r1,PASS_LIT
    mov.l @r1,r1
    jmp @r1
    nop
c_end:                          ; ---- not running: the next firing starts the pattern again
    mov r7,r6
    add #16,r6
    mov.b @(1,r6),r0
    extu.b r0,r3
    mov #-1,r0
    mov.b r0,@(1,r6)
    li r1,LATCH
    mov.b @r1,r0
    tst r0,r0
    bf c_next                   ; the plain cut is on: leave it
{back('c_e')}c_next:
    li r1,PREV_CHAIN
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== SHOW: standing flames, from FUEL (r7 = S, fr7 = seconds since the last call). -> T = 1: a show runs in
; this call (state 2 burst / 3 rest set, the shift controller asked to hold Show RPM, with the time). T = 0: none, and the
; request is cleared in this call. Uses r0-r6, fr0-fr6, fpul. r6 = S+0x20 (request, keep-alive, stamp, button, latch)
SHOW:
    sts.l pr,@-r15
    li r1,TCNT0
    mov.l @r1,r5                ; r5 = now
    mov r7,r6
    add #32,r6
    mov.b @(12,r6),r0
    cmp/eq #1,r0
    bf w_rel
    mov.l @(4,r6),r0
    mov r5,r1
    sub r0,r1                   ; ticks since the app last said "held"
    li r2,{KEEP_TICKS}
    cmp/hs r2,r1
    bf w_held
w_rel:                          ; let go (or the link lost): the next press starts a new show
    mov #0,r0
    mov.b r0,@(12,r6)
    mov.b r0,@(13,r6)
    bra w_stop
    nop
w_held:
    mov.b @(13,r6),r0
    tst r0,r0
{far(0, 'w_stop')}    mov.b @(3,r7),r0
    tst r0,r0                   ; heat budget used up, or heat guard's: over
{far(0, 'w_end')}    li r1,T_DECAT
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/eq fr0,fr1             ; "no catalyst": exactly 1
{far(0, 'w_end')}{t('SHEN')}    li r1,C_HALF
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0             ; show mode on (rounded)
{far(0, 'w_end')}    li r1,SH_VER
    mov.l @r1,r0
    li r1,SH_VERSION
    cmp/eq r1,r0                ; the shift controller is in the file (it holds the revs)
{far(0, 'w_end')}    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0                ; clutch down
{far(0, 'w_end')}    li r1,T_BRK
    mov.l @r1,r1
    li r2,0xFFFF0000
    cmp/hs r2,r1
{far(0, 'w_end')}    mov.b @r1,r0
    cmp/eq #1,r0                ; brake on
{far(0, 'w_end')}    li r1,SPEED
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/gt fr0,fr1             ; 1 km/h > speed (not a number: no)
{far(0, 'w_end')}    li r1,PEDAL
    fmov.s @r1,fr0
    li r1,T_PMAX
    fmov.s @r1,fr1
    li r1,C_PEDMAX
    fmov.s @r1,fr2
    fcmp/gt fr1,fr2
    bt w_pm
    fmov fr2,fr1                ; MaxPedal never more than 5 % here (not a number: 5)
w_pm:
    fcmp/gt fr0,fr1             ; MaxPedal > real pedal
    bt w_ped
    fcmp/eq fr0,fr1             ; or the same (not a number: no)
{far(0, 'w_end')}w_ped:
    li r1,ECT
    fmov.s @r1,fr5
{t('TMIN')}    fcmp/gt fr0,fr5             ; coolant > Coolant at least (60 C floor)
{far(0, 'w_end')}    li r1,SH_ST                 ; ---- the shift controller holds the revs (its state 4: the clutch down
    mov.b @r1,r0                ; long enough, the revs not pulled down): flames. Not (yet): ask it, no flames
    cmp/eq #4,r0
    bt w_go
    mov.b @(1,r7),r0
    add #-2,r0
    mov #2,r1
    cmp/hs r1,r0                ; T = not running (state 2 / 3)
{far(0, 'w_end')}    mov #0,r0                   ; a running show it let go of is over; else wait for it, asking
    mov.b r0,@(1,r7)
    bra w_req
    nop
w_go:
    mov.b @(1,r7),r0            ; ---- the time a press
    cmp/eq #2,r0
    bt w_on
    cmp/eq #3,r0
    bt w_on
    fldi0 fr0                   ; a new show: from 0 s
    mov #24,r0
    fmov.s fr0,@(r0,r7)
w_on:
    mov #24,r0
    fmov.s @(r0,r7),fr5
    fadd fr7,fr5
    fmov.s fr5,@(r0,r7)
    fldi0 fr1
    fcmp/gt fr5,fr1             ; below 0 (garbage): over
{far(1, 'w_end')}{t('STIME', 'fr6')}    fcmp/gt fr5,fr6             ; Show time > time used (not a number: over)
{far(0, 'w_end')}    mov #28,r0                  ; ---- burst / rest
    fmov.s @(r0,r7),fr5
    fsub fr7,fr5                ; fr5 = what is left of this burst / rest
    mov.b @(1,r7),r0
    cmp/eq #2,r0
    bt w_inb
    cmp/eq #3,r0
    bt w_inr
    fldi0 fr5                   ; a new show starts with a whole burst
    bra w_tob
    nop
w_inb:
{t('SBURST')}    fcmp/gt fr0,fr5             ; more than Burst (garbage): end it
    bt w_tor
    fldi0 fr1
    fcmp/gt fr1,fr5
    bf w_tor
    mov #2,r4
    bra w_set
    nop
w_inr:
{t('SREST')}    fcmp/gt fr0,fr5
    bt w_tob
    fldi0 fr1
    fcmp/gt fr1,fr5
    bf w_tob
    mov #3,r4
    bra w_set
    nop
w_tor:
{carry()}{t('SREST')}    fadd fr0,fr5
    mov #3,r4
    bra w_set
    nop
w_tob:
{carry()}{t('SBURST')}    fadd fr0,fr5
    mov #2,r4
w_set:
    mov #28,r0
    fmov.s fr5,@(r0,r7)
    mov r4,r0
    mov.b r0,@(1,r7)            ; state 2 burst / 3 rest
    mov #0,r0
    mov.b r0,@(2,r7)            ; lift-off disarmed (no lift-off right after a show)
    bsr STYX                    ; long orange (switched live, else the table)
    nop
    bt w_or
{t('BRET')}    mov #0,r3                   ; clean blue: no skipped firings
    bra w_sty
    nop
w_or:
{t('OSKIP')}    li r1,C_HALF
    fmov.s @r1,fr1
    fadd fr1,fr0
    ftrc fr0,fpul
    sts fpul,r3                 ; skipped firings, 1-3 (rounded)
{t('ORET')}w_sty:
    mov #12,r0
    fmov.s fr0,@(r0,r7)         ; retard (SPK adds it in a burst only)
    mov r7,r1
    add #16,r1
    mov.b r3,@r1                ; skipped firings (SKIP skips in a burst only)
w_req:
{t('SRPM')}    ftrc fr0,fpul               ; Show RPM, 1500-4000
    sts fpul,r0
    extu.w r0,r0
    li r1,0x5F5F0000
    or r1,r0
    mov.l r5,@(8,r6)            ; the time it is written
    mov.l r0,@r6                ; the request: one write
    lds.l @r15+,pr
    rts
    sett
w_end:                          ; a stop: a show that ran is over until the button is let go
    mov.b @(1,r7),r0
    cmp/eq #2,r0
    bt w_latch
    cmp/eq #3,r0
    bf w_stop
w_latch:
    mov #1,r0
    mov.b r0,@(13,r6)
w_stop:
    mov #0,r0
    mov.l r0,@r6                ; the shift controller lets go
    lds.l @r15+,pr
    rts
    clrt
    .pool

; =============== BUDG: the heat budget, from FUEL (r7 = S, fr7 = seconds since the last call; the state S+1 is still the
; last call's). S+8 = seconds left: -1 s per s while the state was 1 (lift-off) or 2 (show burst), else +1 s per EARN s,
; never over FULL. At 0: locked (S+3 bit 0) until RESUME s are back. Not a number / below 0 / over FULL (garbage): 0 and
; locked (the safe side). S+3 bit 1: heat guard is in the file and locked. Uses r0-r2, r4, fr0-fr2, fr6
BUDG:
    mov #8,r0
    fmov.s @(r0,r7),fr6         ; fr6 = seconds left
    mov.b @(3,r7),r0
    and #1,r0
    mov r0,r4                   ; r4 = locked
    li r1,C_FULL
    fmov.s @r1,fr1
    fldi0 fr0
    fcmp/gt fr6,fr0             ; below 0: garbage
    bt b_bad
    fcmp/gt fr1,fr6             ; over full: garbage
    bt b_bad
    fcmp/eq fr6,fr6
    bt b_ok                     ; (not a number: garbage)
b_bad:
    fldi0 fr6
    mov #1,r4
b_ok:
    mov.b @(1,r7),r0
    cmp/eq #1,r0
    bt b_spend
    cmp/eq #2,r0
    bt b_spend
    li r1,C_EARN
    fmov.s @r1,fr0
    fmov fr7,fr2
    fdiv fr0,fr2
    fadd fr2,fr6                ; none: 1 s back per EARN s
    fcmp/gt fr1,fr6
    bf b_lim
    bra b_lim
    fmov fr1,fr6                ; never over full
b_spend:
    fsub fr7,fr6                ; flames ran: 1 s per s
b_lim:
    fldi0 fr0
    fcmp/gt fr0,fr6
    bt b_some
    fmov fr0,fr6
    mov #1,r4                   ; used up: locked
b_some:
    tst r4,r4
    bt b_keep
    li r1,C_RESUME
    fmov.s @r1,fr0
    fcmp/gt fr6,fr0             ; RESUME > left: still locked
    bt b_keep
    mov #0,r4
b_keep:
    mov #8,r0
    fmov.s fr6,@(r0,r7)
    li r1,HG_VER                ; heat guard in the file, its memory good, and locked: flames wait too
    mov.l @r1,r0
    li r1,HG_VERSION
    cmp/eq r1,r0
    bf b_out
    li r1,HG_S
    mov.l @r1,r0
    li r2,0xFF0000FF
    and r2,r0
    li r2,0x480000B7
    cmp/eq r2,r0
    bf b_out
    mov.b @(1,r1),r0
    tst r0,r0
    bt b_out
    mov #2,r0
    or r0,r4
b_out:
    mov r4,r0
    rts
    mov.b r0,@(3,r7)
    .pool

; =============== FUEL2: the fuel loop's call (literal 0x17C04), behind what was there (launch pops' extra fuel, or the
; factory 0x42D26 that sets the global fuel multiplier FFFF745C before the pulse widths use it): in a show burst in long
; orange, FFFF745C x 1 / lambda (0.70 at least). Clean blue changes nothing. Uses r0, r1, fr0, fr1 only
FUEL2:
    sts.l pr,@-r15
    li r1,PREV_FUEL
    mov.l @r1,r0
    jsr @r0
    nop
    lds.l @r15+,pr
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    bf o_out
    mov.b @(1,r1),r0
    cmp/eq #2,r0                ; show burst only
    bf o_out
    li r1,T_DECAT
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/eq fr0,fr1
    bf o_out
    li r1,RPM
    fmov.s @r1,fr0
    li r1,C_RUN
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0             ; keep-alive memory: never while cranking
    bf o_out
    sts.l pr,@-r15
    bsr STYX                    ; long orange (switched live, else the table; not a number: blue)
    nop
    lds.l @r15+,pr
    bf o_out
    li r1,T_OLAM
    fmov.s @r1,fr0
    li r1,K_OLAM
    fcmp/eq fr0,fr0
    bt o_1
    fmov.s @r1,fr0              ; not a number: the default
o_1:
    add #4,r1
    fmov.s @r1,fr1
    fcmp/gt fr0,fr1
    bf o_2
    fmov fr1,fr0
o_2:
    add #4,r1
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf o_3
    fmov fr1,fr0
o_3:
    li r1,C_LAMMIN
    fmov.s @r1,fr1
    fcmp/gt fr0,fr1
    bf o_4
    fmov fr1,fr0                ; never below 0.70
o_4:
    fldi1 fr1
    fdiv fr0,fr1
    li r1,GMUL
    fmov.s @r1,fr0
    fmul fr1,fr0
    fmov.s fr0,@r1
o_out:
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours (7A-7D)
SUP:
    extu.b r5,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS)},r1
    cmp/hs r1,r0
    bt p_pass
    rts
    mov #0,r0
p_pass:
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, fr0, fr1, fpul. 7A: state, then the lock bits
; (1 own budget used up, 2 heat guard used up) + flags x 16 (0x10 the button held, 0x20 this press's show over, 0x40 the
; shift controller asked), and arms the next PID; 7B: seconds left of the running lift-off / show x 10, then the heat
; budget left x 10; 7C right after 7A = "Show held" (the keep-alive), 7C any other way = "Show off" at once (the request
; cleared here too); 7C answers the state. Any other PID disarms and goes on
DATA:
    li r3,S+32
    extu.b r4,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS)},r1
    cmp/hs r1,r0
    bf q_ours
    mov #0,r0
    mov.b r0,@(14,r3)
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
q_ours:
    mov r0,r2                   ; 0 7A, 1 7B, 2 7C, 3 7D
    li r1,TCNT0
    mov.l @r1,r1
    mov.l @(20,r3),r0           ; when the last 7A came (S+0x34)
    sub r0,r1
    li r0,{ARM_TICKS}
    cmp/hs r0,r1
    bf q_new
    mov #0,r0
    mov.b r0,@(14,r3)           ; that 7A was 50 ms ago or more (another request): not armed, 7C / 7D answer only
q_new:
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    mov #0,r0
    bf q_st
    mov.b @(1,r1),r0
q_st:
    mov.b r0,@r5                ; the state (0: memory lost)
    mov r2,r0
    tst r0,r0
    bt q_7a
    cmp/eq #1,r0
    bt q_7b
    cmp/eq #3,r0
    bf q_7c
    bra q_7d
    nop
q_7c:
    mov.b @(14,r3),r0           ; ---- 7C
    cmp/eq #0x5A,r0
    bf q_off
    mov #1,r0
    mov.b r0,@(12,r3)           ; Show held
    li r1,TCNT0
    mov.l @r1,r0
    mov.l r0,@(4,r3)            ; the keep-alive's time
    bra q_dis
    nop
q_off:
    mov #0,r0
    mov.b r0,@(12,r3)           ; Show off
    mov.l r0,@r3                ; and the shift controller lets go now
q_dis:
    mov #0,r0
    mov.b r0,@(14,r3)
    rts
    mov #1,r0
q_7a:
    mov.b @(12,r3),r0
    cmp/eq #1,r0
    movt r2
    mov.b @(13,r3),r0
    cmp/eq #1,r0
    movt r1
    shll r1
    or r1,r2
    mov.w @r3,r0
    extu.w r0,r0
    li r1,0x5F5F
    cmp/eq r1,r0
    movt r1
    shll2 r1
    or r1,r2
    shll2 r2
    shll2 r2                    ; the flags x 16
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    bf q_a1                     ; memory lost: no lock bits
    mov.b @(3,r1),r0
    and #3,r0
    or r0,r2                    ; the lock bits
q_a1:
    mov r2,r0
    mov.b r0,@(1,r5)
    mov.b @(14,r3),r0           ; armed: the next PID may be a command. 7As in a row count up (0x5A, 0x5B ... 0x5E):
    extu.b r0,r0                ; the command 7D gives
    add #-0x5A,r0
    mov #4,r1
    cmp/hs r1,r0
    bf q_a2
    mov #-1,r0                  ; not armed, or the 5th already: a first one
q_a2:
    add #0x5B,r0
    mov.b r0,@(14,r3)
    li r1,TCNT0
    mov.l @r1,r0
    mov.l r0,@(20,r3)           ; when (the next PID of the same request comes microseconds later)
    rts
    mov #2,r0
q_7b:
    mov #0,r0
    mov.b r0,@(14,r3)
    mov.b @r5,r0
    cmp/eq #1,r0
    bt q_lift
    cmp/eq #2,r0
    bt q_show
    cmp/eq #3,r0
    bt q_show
    fldi0 fr0
    bra q_sec
    nop
q_lift:
    li r1,S+4
    fmov.s @r1,fr0              ; lift-off time left
    bra q_sec
    nop
q_show:
    sts.l pr,@-r15
{t('STIME')}    lds.l @r15+,pr
    li r1,S+24
    fmov.s @r1,fr1
    fsub fr1,fr0                ; Show time - time used
q_sec:
{_x10('q_s')}    mov.b r0,@r5                ; seconds left x 10
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    fldi0 fr0
    bf q_bud                    ; memory lost: 0
    li r1,S+8
    fmov.s @r1,fr0              ; the heat budget left
q_bud:
{_x10('q_b')}    mov.b r0,@(1,r5)            ; budget left x 10
    rts
    mov #2,r0
    .pool

; =============== 7D (from DATA; r3 = S+32, r5 = buffer): right after n = 1-5 7As a command (CMDS: 1 blue, 2 long
; orange, 3 lift-off on, 4 lift-off off: S+0x30 + (n-1) // 2 = 0x69 + n; 5 both back to the file's settings), then
; disarmed; any other way only the answer. Answers 1 byte: bits 0-1 the style switched live (LSTY: 0 the file, 1 blue,
; 2 long orange, 3 long orange asked but no per-firing dwell cut: blue), bits 2-3 lift-off switched live (LLIFT: 0 the
; file, 1 off, 2 on), bit 4 long orange possible (CHN), bit 5 long orange in effect (STYX), bit 6 lift-off flames on
; in effect (LENX). Uses r0-r2, fr0, fr1
q_7d:
    mov.b @(14,r3),r0
    extu.b r0,r0
    add #-0x5A,r0
    mov #5,r1
    cmp/hs r1,r0
    bt q_dans                   ; not right after 7As: the answer only
    li r1,S+{L_STY}
    cmp/eq #4,r0
    bt q_d4
    mov r0,r2
    shlr r2
    add r2,r1                   ; style / lift-off byte
    add #{STY_BLUE},r0
    bra q_dans
    mov.b r0,@r1
q_d4:
    mov #0,r0
    mov.b r0,@r1
    mov.b r0,@(1,r1)            ; both: the file
q_dans:
    mov #0,r0
    mov.b r0,@(14,r3)           ; disarmed
    sts.l pr,@-r15
    bsr LENX
    nop
    movt r2
    bsr STYX
    nop
    movt r0
    shll r2
    or r0,r2
    bsr CHN
    nop
    movt r0
    shll r2
    or r0,r2
    bsr LLIFT
    nop
    shll2 r2
    or r0,r2
    bsr LSTY
    nop
    shll2 r2
    or r0,r2
    lds.l @r15+,pr
    mov r2,r0
    mov.b r0,@r5
    rts
    mov #1,r0

; =============== STYX: T = long orange in effect: switched live (LSTY 2; 1 or 3 = blue), else the table STYLE above
; one half (not a number: blue). Uses r0, r1, fr0, fr1
STYX:
    sts.l pr,@-r15
    bsr LSTY
    nop
    lds.l @r15+,pr
    cmp/eq #2,r0
    bt x_y
    tst r0,r0
    bf x_n
    li r1,T_STYLE
    fmov.s @r1,fr0
x_half:
    li r1,C_HALF
    fmov.s @r1,fr1
    rts
    fcmp/gt fr1,fr0
x_n:
    rts
    clrt
x_y:
    rts
    sett

; =============== LENX: T = lift-off flames on in effect: switched live (LLIFT 2 on, 1 off), else the table LEN above
; one half (not a number: its default, on). Uses r0, r1, fr0, fr1
LENX:
    sts.l pr,@-r15
    bsr LLIFT
    nop
    lds.l @r15+,pr
    cmp/eq #2,r0
    bt x_y
    tst r0,r0
    bf x_n
    li r1,T_LEN
    fmov.s @r1,fr0
    fcmp/eq fr0,fr0
    bf x_y
    bra x_half
    nop

; =============== LSTY: r0 = the style switched live: 0 none (the file's), 1 clean blue, 2 long orange, 3 long orange
; asked but the per-firing dwell cut is not in the file (so clean blue). Memory lost: 0. Uses r0, r1
LSTY:
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    bf l_0
    li r1,S+{L_STY}
    mov.b @r1,r0
    cmp/eq #{STY_BLUE},r0
    bt l_1
    cmp/eq #{STY_ORANGE},r0
    bf l_0
    sts.l pr,@-r15
    bsr CHN
    nop
    lds.l @r15+,pr
    bf l_3
    rts
    mov #2,r0
l_3:
    rts
    mov #3,r0
l_1:
    rts
    mov #1,r0
l_0:
    rts
    mov #0,r0

; =============== LLIFT: r0 = lift-off switched live: 0 none (the file's), 1 off, 2 on. Memory lost: 0. Uses r0, r1
LLIFT:
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    bf l_0
    li r1,S+{L_LIFT}
    mov.b @r1,r0
    cmp/eq #{LIFT_OFF},r0
    bt l_1
    cmp/eq #{LIFT_ON},r0
    bf l_0
    rts
    mov #2,r0

; =============== CHN: T = 1 when the per-firing dwell cut is in the file (its literal at CC_LIT) and SKIP is in the
; cut chain (HOOK set): long orange can skip. Uses r0, r1
CHN:
    li r1,HOOK
    mov.l @r1,r0
    cmp/eq #-1,r0
    bt h_no
    li r1,CC_LIT
    mov.l @r1,r0
    li r1,CC_ADAPT
    rts
    cmp/eq r1,r0
h_no:
    rts
    clrt
    .pool

; =============== TV: fr0 = [r1], not a number -> [r2], then clamped to [r2+4] .. [r2+8]. Uses r2, fr1
TV:
    fmov.s @r1,fr0
    fcmp/eq fr0,fr0
    bt v_1
    fmov.s @r2,fr0
v_1:
    add #4,r2
    fmov.s @r2,fr1
    fcmp/gt fr0,fr1
    bf v_2
    fmov fr1,fr0
v_2:
    add #4,r2
    fmov.s @r2,fr1
    fcmp/gt fr1,fr0
    bf v_3
    fmov fr1,fr0
v_3:
    rts
    nop

; =============== SPK: the spark-sum site calls this instead of loading the factory term: fr3 = the term (the previous
; hook's, or the factory RAM value), + the style's extra retard while flames run (state 1 lift-off, 2 show burst).
; Only r0, r1, r3, fr0, fr1, fr3 are free there (and the stack)
SPK:
    li r1,PREV_SPARK
    mov.l @r1,r0
    li r1,0xFFFF0000
    cmp/hs r1,r0
    bf k_call
    fmov.s @r0,fr3              ; the factory term (RAM)
    bra k_have
    nop
k_call:
    sts.l pr,@-r15
    jsr @r0                     ; another hook in front: it leaves the term in fr3
    nop
    lds.l @r15+,pr
k_have:
    li r1,S
    mov.b @r1,r0
    cmp/eq #{MAGIC},r0
    bf k_out
    mov.b @(1,r1),r0
    cmp/eq #1,r0
    bt k_on
    cmp/eq #2,r0
    bf k_out
k_on:
    li r1,T_DECAT
    fmov.s @r1,fr0
    fldi1 fr1
    fcmp/eq fr0,fr1
    bf k_out
    li r1,RPM
    fmov.s @r1,fr0
    li r1,C_RUN
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0             ; keep-alive memory: never while cranking
    bf k_out
    li r1,S+12
    fmov.s @r1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0             ; > 0 (not a number: none)
    bf k_out
    li r1,C_RETMAX
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf k_ok
    fmov fr1,fr0                ; never more than 45
k_ok:
    fadd fr0,fr3                ; the term is a retard: more = later spark
k_out:
    rts
    nop
    .pool
    .align 4
'''


CONSTS = {'C_LAMMIN': CAPS['LAM_MIN'], 'C_RETMAX': CAPS['RET_MAX'], 'C_LDURMAX': CAPS['LDUR_MAX'],
          'C_SRPMMAX': CAPS['SRPM_MAX'], 'C_SBURSTMAX': CAPS['SBURST_MAX'], 'C_SRESTMIN': CAPS['SREST_MIN'],
          'C_STIMEMAX': CAPS['STIME_MAX'], 'C_TMIN': CAPS['TMIN_FLOOR'], 'C_KEEP': CAPS['KEEPALIVE'],
          'C_TICK': 2.5e-7, 'C_HALF': 0.5, 'C_CLV': 3.0, 'C_RUN': 1000.0, 'C_MINDW': IG.MIN_DWELL, 'C_250': 250.0,
          'C_10': 10.0, 'C_255': 255.0, 'C_M01': -0.1, 'C_PEDMAX': SH.FL_PEDAL_MAX,
          'C_FULL': BUDGET['FULL'], 'C_EARN': BUDGET['EARN'], 'C_RESUME': BUDGET['RESUME']}
TV_KEYS = ('ARM', 'LDUR', 'CLOSED', 'LRMIN', 'LRMAX', 'TMIN', 'BLAM', 'BRET', 'OSKIP', 'OLAM', 'ORET',
           'SHEN', 'SRPM', 'SBURST', 'SREST', 'STIME')
assert LIMITS['TMIN'][0] >= CAPS['TMIN_FLOOR']          # the code's 60 C floor is K_TMIN's low end
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE
    sym = dict(S=S, TCNT0=TCNT0, CLUTCH=A['clutch'], SPEED=A['speed'], PEDAL=A.get('igncut_pedal') or A['pedal_in'],
               RPM=A['rpm'], ECT=A['ect'], MULT=A['dfco_mult'], T_DW=IG.TBL['DW'], DWELL_RAM=LP.dwell_ram(A),
               PASS_LIT=LP.PASS_LIT, LATCH=IG.RAM_LATCH, GMUL=LP.gmul(A), SH_VER=SH.VER, SH_VERSION=SH.VERSION, SH_ST=SH.S + 1,
               T_BRK=SH.RV.TBL['BRK'], T_PMAX=SH.RV.TBL['PMAX'], HG_VER=HG.VER, HG_VERSION=HG.VERSION, HG_S=HG.S,
               CC_LIT=CC.sched(A)[0], CC_ADAPT=CC.labels(A)['ADAPT'],
               **{'T_' + k: a for k, a in TBL.items()}, **{k: a for k, a in zip(SLOTS, range(AREA, VER, 4))})
    key = tuple(sorted(sym.items()))                       # (the addresses differ per calibration and file)
    if key in _CACHE: return _CACHE[key]
    fl = lambda v: f'{u32(struct.pack(">f", v), 0):#x}'
    consts = ''.join(f'{k}:\n    .long {fl(v)}\n' for k, v in CONSTS.items())
    consts += ''.join(f'K_{k}:\n    .long {fl(DEFAULTS[k])},{fl(LIMITS[k][0])},{fl(LIMITS[k][1])}\n' for k in TV_KEYS)
    code, L = sh2text.assemble(_fpu(_src()) + '\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'flames code ends 0x{CODE + len(code):05X}'
    _CACHE[key] = (code, L)
    return code, L


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    return len(rom) >= AREA_END and u32(rom, VER) == VERSION


def read_tables(rom):
    """the tables, an FF (NaN) or out-of-range one as its default"""
    out = {}
    for k, a in TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else DEFAULTS[k]
    return out


def overrun_in(rom, A):
    """the overrun crackle is in the file (the test core.state uses)"""
    return bool(A.get('dfco_lit')) and u32(rom, A['dfco_lit']) == OV.CODE


def _hooks(rom, A):
    """(slot, literal address) of every literal this can hook"""
    out = [(PREV_DFCO, A['dfco_lit']), (PREV_SPARK, OV.spark2_lit(A)), (PREV_SUP, OB.ORIG_SUP),
           (PREV_DATA, OB.ORIG_SUP + 4), (PREV_FUEL, LP.fuel(A)[0])]
    hook = u32(rom, HOOK)
    if hook != 0xFFFFFFFF: out.append((PREV_CHAIN, hook))
    return out


def chain_wanted(rom, A):
    """the per-firing dwell cut will be in the file: it is in it now, or NC Patcher is building it with it (its core
    wrapper takes it out of the file before the add-ons inside it go in, so the file alone can't tell)"""
    if CC.installed(rom, A): return True
    st = CC._CORE_ST
    if not st: return False
    return bool(st['want'] if st['want'] is not None else st.get('had'))


def shift_wanted(rom, A):
    """the shift controller (which holds the revs for standing flames) will be in the file: it is in it now, or NC
    Patcher is building it with it (as chain_wanted)"""
    if SH.installed(rom, A): return True
    st = SH._CORE_ST
    if not st: return False
    want = st['want'] if st['want'] is not None else st.get('had')
    return bool(want is not None and want is not False and SH.revmatch_in(rom, A))


def igncut_in(rom, A):
    """the ignition cut is in the file (either cut method)"""
    try: return bool(_core.is_this_igncut(rom, A))
    except Exception: return False


def _obd(rom):
    """the OBD live data patch is in the file (our PIDs chain in front of its pointers)"""
    sites = OB.find_sites(rom)
    return bool(sites) and u32(rom, sites[0]) == OB.CODE


def _chain_site(rom, A):
    """the cut chain literal flames go in front of: launch pops' hook when they are in, else the one launch pops would
    take (fsplus's jump to the coil hook, or the COP coil literal). None: no COP coil hook to chain in front of"""
    if LP.installed(rom, A):
        lit = u32(rom, LP.HOOK)
        return lit if lit < 0x100000 and u32(rom, lit) == LP.assemble(A)[1]['POP'] else None
    lit = FX.assemble(A)[1]['P_RICOIL'] if FX.installed(rom, A) else LP.RI.coil_addrs(A)[1]
    return lit if lit and u32(rom, lit) == LP.RI.COIL else None


NO_DECAT = 'flames are only for a car with no catalyst: tick "This car has no catalyst (full decat)"'
ORANGE_CUT = 'Long orange needs the cut method Per-firing dwell'                     # (the ignition cut is in)
ORANGE_IGN = 'Long orange needs the ignition cut with the cut method Per-firing dwell'


def install(rom, A, vals=None, chain=None, shift=None):
    """tables + version + code -> notes. AssertionError with the reason (and the file untouched) if it can't go in.
    chain: the per-firing dwell cut will be in the file (None: ask chain_wanted); shift: the shift controller will be
    (None: ask shift_wanted). Show mode asked for without the shift controller: it goes in with show mode off (a note)"""
    assert supported(A), 'flames: not ported to this calibration'
    keep = read_tables(rom) if installed(rom, A) else dict(DEFAULTS)
    keep.update(vals or {})
    assert keep.get('DECAT') == 1.0, NO_DECAT
    assert not overrun_in(rom, A), 'flames can\'t go in a file with the overrun crackle: take the crackle out first'
    orange = max(0.0, min(1.0, float(keep['STYLE']))) > 0.5        # as the code rounds it
    dl, sl, site = A['dfco_lit'], OV.spark2_lit(A), A['spark2_site']
    orig, hook = bytes.fromhex(A['spark2_orig']), OV.spark2_hook(A)
    r = bytearray(rom); remove(r, A)                            # (checked on a copy: a refusal changes nothing)
    assert all(b == 0xFF for b in r[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    assert bytes(r[site:site + 8]) == orig and u32(r, sl) == A['spark2_term'], \
        f'flames: the spark code at 0x{site:X} is not the factory one (another patch there)'
    assert not AREA <= u32(r, dl) < AREA_END and u32(r, dl) < 0x100000, f'flames: the DFCO task literal holds 0x{u32(r, dl):X}'
    at = _chain_site(r, A)
    if orange:
        assert at and (chain if chain is not None else chain_wanted(rom, A)), ORANGE_CUT if igncut_in(r, A) else ORANGE_IGN
    pre = []
    if max(0.0, min(1.0, float(keep['SHEN']))) > 0.5 and not (shift if shift is not None else shift_wanted(rom, A)):
        keep['SHEN'] = 0.0                                      # lift-off still goes in; the Show button does nothing
        pre.append('Standing flames left off: they need rev-match and the shift controller')
    lpf = LP.assemble(A)[1]['FUEL'] if LP.installed(r, A) else None
    FUEL_LIT, FUEL_FN = LP.fuel(A)
    fuel = u32(r, FUEL_LIT) in (FUEL_FN, lpf)                   # the factory call, or launch pops' extra fuel on it
    obd = _obd(r)
    rom[:] = r
    code, L = assemble(A)
    rom[AREA:VER] = b'\xFF' * (VER - AREA)
    rom[PREV_DFCO:PREV_DFCO + 4] = rom[dl:dl + 4]               # what was there: chained to, and put back on removal
    rom[PREV_SPARK:PREV_SPARK + 4] = rom[sl:sl + 4]
    rom[VER:VER + 4] = struct.pack('>I', VERSION)
    for k, a in TBL.items():
        lo, hi = LIMITS[k]; rom[a:a + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    rom[CODE:CODE + len(code)] = code
    rom[dl:dl + 4] = struct.pack('>I', L['FUEL'])
    rom[site:site + 8] = hook                                   # load of the term -> call through its literal
    rom[sl:sl + 4] = struct.pack('>I', L['SPK'])
    if at:                                                      # in front of launch pops / the coil hook (any style:
        rom[PREV_CHAIN:PREV_CHAIN + 4] = rom[at:at + 4]         # it only skips while long orange runs)
        rom[HOOK:HOOK + 4] = struct.pack('>I', at)
        rom[at:at + 4] = struct.pack('>I', L['SKIP'])
    if fuel:                                                    # behind it (long orange's show fuel; blue: nothing)
        rom[PREV_FUEL:PREV_FUEL + 4] = rom[FUEL_LIT:FUEL_LIT + 4]
        rom[FUEL_LIT:FUEL_LIT + 4] = struct.pack('>I', L['FUEL2'])
    if obd:                                                     # the PIDs, in front of what answers now
        rom[PREV_SUP:PREV_SUP + 8] = rom[OB.ORIG_SUP:OB.ORIG_SUP + 8]
        rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    v = read_tables(rom)
    style = 'long orange' if v['STYLE'] == 1.0 else 'clean blue'
    lift = f'lift-off {v["LDUR"]:g} s' if v['LEN'] else 'no lift-off'
    show = f'show {v["SRPM"]:g} rpm' if v['SHEN'] else 'no show'
    notes = [f'flames: {style}, {lift}, {show}'] + pre
    if v['SHEN'] and not obd: notes.append('flames: the Show button needs OBD live data in the file')
    if not fuel: notes.append(f'flames: long orange show fuel not added (0x{FUEL_LIT:X} holds 0x{u32(rom, FUEL_LIT):X})')
    return notes


def remove(rom, A=None):
    """put every hooked literal back and erase the area. -> True if it was there"""
    if not installed(rom, A): return False
    A = A or AD.LFJ1EE
    site, sl = A['spark2_site'], OV.spark2_lit(A)
    if AREA <= u32(rom, sl) < AREA_END and u32(rom, PREV_SPARK) >= 0xFFFF0000 and bytes(rom[site:site + 8]) == OV.spark2_hook(A):
        rom[site:site + 8] = bytes.fromhex(A['spark2_orig'])     # we turned the factory load into the call: undo it
    for slot, lit in _hooks(rom, A):
        if AREA <= u32(rom, lit) < AREA_END: rom[lit:lit + 4] = rom[slot:slot + 4]
    if CC.installed(rom, A):                                    # the per-firing cut took our coil literal into its own
        cl = CC.org(A) + CC._LIT['chain']                       # pool (no fsplus): it must not go on to erased flash
        if AREA <= u32(rom, cl) < AREA_END and u32(rom, HOOK) != 0xFFFFFFFF: rom[cl:cl + 4] = rom[PREV_CHAIN:PREV_CHAIN + 4]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    return True


def _fmt(k, v):
    return f'{v:.2f}' if k in ('BLAM', 'OLAM') else f'{v:g}'


def check_form(d):
    """the settings typed in (any of KEYS), as numbers. ValueError with the field and its range if one is wrong"""
    out = {}
    for k, raw in d.items():
        if k not in TBL: continue
        lo, hi = LIMITS[k]
        if k == 'STYLE' and isinstance(raw, str) and not raw.strip().replace('.', '').isdigit():
            if raw.strip().lower() not in STYLES: raise ValueError(f'Flames: {NAMES[k]} must be blue or orange')
            out[k] = float(STYLES.index(raw.strip().lower())); continue
        try: v = float(str(raw).replace(',', '.')) if not isinstance(raw, bool) else float(raw)
        except ValueError: raise ValueError(f'Flames: {NAMES[k]} must be a number')
        if v != v or not lo <= v <= hi: raise ValueError(f'Flames: {NAMES[k]} must be {_fmt(k, lo)}-{_fmt(k, hi)}')
        if k in WHOLE and v != int(v): raise ValueError(f'Flames: {NAMES[k]} must be a whole number')
        out[k] = v
    return out


# ---------------------------------------------------------------- app side: the Show button
def parse(reply):
    """a mode $01 reply -> {pid: bytes} for flames' PIDs in it (stops at the first PID it doesn't know)"""
    r, out, i = bytes(reply or b''), {}, 1
    if not r or r[0] != 0x41: return out
    while i < len(r) and r[i] in PID_LEN:
        n = PID_LEN[r[i]]
        if i + 1 + n > len(r): break
        out[r[i]] = r[i + 1:i + 1 + n]; i += 1 + n
    return out


STATES = ('off', 'lift-off', 'show burst', 'show rest')


LIVE_STYLES = (None, 'blue', 'orange', 'orange refused')     # 7D bits 0-1
LIVE_LIFTS = (None, False, True, None)                       # 7D bits 2-3


def decode_live(v):
    """7D's byte -> {'live_style': None (the file's) / 'blue' / 'orange' / 'orange refused' (asked, but no per-firing
    dwell cut in the file: clean blue), 'live_lift': None (the file's) / False / True, 'orange_ok', 'orange' (long orange
    in effect), 'lift' (lift-off flames on in effect)}"""
    return {'live_style': LIVE_STYLES[v & 3], 'live_lift': LIVE_LIFTS[v >> 2 & 3], 'orange_ok': bool(v & 0x10),
            'orange': bool(v & 0x20), 'lift': bool(v & 0x40)}


def decode(b):
    """7A's two bytes (state, lock bits + flags x 16), optionally followed by 7B's two (seconds left x 10, budget left
    x 10) and 7D's one -> {'state', 'text', 'locked', 'budget_out', 'heat_guard_out', 'held', 'over', 'asked', 'left',
    'budget'} ('left' / 'budget' in seconds, None without 7B's bytes), + decode_live()'s keys with 7D's byte (else None)"""
    b = bytes(b)
    if len(b) not in (2, 4, 5): raise ValueError(f'flames status: {b.hex(" ")}')
    st, f = b[0], b[1]
    out = {'state': st, 'text': STATES[st] if st < len(STATES) else f'state {st}', 'locked': bool(f & 3),
           'budget_out': bool(f & 1), 'heat_guard_out': bool(f & 2), 'held': bool(f & 0x10), 'over': bool(f & 0x20),
           'asked': bool(f & 0x40), 'left': None, 'budget': None}
    if len(b) >= 4: out.update(left=b[2] / 10, budget=b[3] / 10)
    out.update(decode_live(b[4]) if len(b) == 5 else dict.fromkeys(('live_style', 'live_lift', 'orange_ok', 'orange', 'lift')))
    return out


class ShowClient:
    """the Live tab's hold-to-run Show button. request_fn(payload) -> reply bytes; lock = the link's lock.
    hold(): "Show held" (7A then 7C in one request): call it at least once a second while the button is down, the ECU
    ends the show 1.5 s after the last one. release(): "Show off" at once (7B first, so the 7C is never taken as held).
    Both -> {'state', 'held', 'over', 'asked'} (as they were just before this request's 7C; release() only 'state'), or
    None when flames' PIDs don't answer (not in the file). status(): 7A + 7B + 7D (nothing armed after it) -> decode()'s
    dict, or None. set_style('blue' / 'orange'), set_lift(True / False), use_file(): the live switches (7D after 1-5
    7As), checked from 7D's answer -> status(). Each first sends 01 7B, under the same lock: a request ending in 7A
    left before it would shift the count (and give another command)."""
    STATES = STATES

    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload):
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (flames)')
        p = parse(r)
        if 0x7C not in p: return None
        s = {'state': p[0x7C][0]}
        if 0x7A in p: f = p[0x7A][1]; s.update(held=bool(f & 0x10), over=bool(f & 0x20), asked=bool(f & 0x40))
        return s

    def _r(self, payload):
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        if not r: raise ValueError('no answer from the ECU (flames)')
        return parse(bytes(r))

    def status(self):
        p = self._r(bytes([0x01, 0x7A, 0x7B, 0x7D]))
        return decode(p[0x7A] + p[0x7B] + p.get(0x7D, b'')) if 0x7A in p and 0x7B in p else None

    def _switch(self, cmd, ok):
        n = CMDS.index(cmd) + 1
        def go():
            self.req(bytes([0x01, 0x7B]))                       # disarmed first: nothing left armed shifts the count
            return self.req(bytes([0x01] + [0x7A] * n + [0x7D]))
        if self.lock is None: r = go()
        else:
            with self.lock: r = go()
        if not r: raise ValueError('no answer from the ECU (flames)')
        p = parse(bytes(r))
        if 0x7D not in p: raise ValueError('flames live switches are not in the file on this ECU')
        if not ok(decode_live(p[0x7D][0])): raise ValueError('the ECU did not take the change. Try again.')
        return self.status()

    def set_style(self, style):
        if style not in STYLES: raise ValueError(f'style must be one of {STYLES}')
        return self._switch(style, lambda d: d['live_style'] == style or style == 'orange' and d['live_style'] == 'orange refused')

    def set_lift(self, on):
        return self._switch('lift on' if on else 'lift off', lambda d: d['live_lift'] is bool(on))

    def use_file(self):
        return self._switch('file', lambda d: d['live_style'] is None and d['live_lift'] is None)

    def hold(self):
        s = self._do(bytes([0x01, 0x7A, 0x7C]))
        if s is None: raise ValueError('flames are not in the file on this ECU')
        return s

    def release(self):
        return self._do(bytes([0x01, 0x7B, 0x7C]))


# ---------------------------------------------------------------- emulator: the code against simple inputs
class Emu:
    """runs this file's DFCO task hook (FUEL) and spark-sum hook (SPK), one task call at a time. The factory DFCO
    routine can't run here: a plain return stands in for it, and the multiplier it would leave is `fmult`."""
    SP, RET = 0xFFFFE000, 0xDEAD0
    DT = 0.01                                   # seconds between two DFCO task calls

    def __init__(self, rom, A, fmult=0.0, fterm=10.0):
        import livesw
        self.X, self.rom, self.A, self.ram = livesw._cpu(), bytearray(rom), A, bytearray(0x10000)
        self.L, self.t, self.fmult, self.fterm = assemble(A)[1], 0, fmult, fterm
        stub = next(a for a in range(0x1000, len(self.rom) - 4, 2) if u32(self.rom, a) == 0x000B0009)
        self.rom[PREV_DFCO:PREV_DFCO + 4] = struct.pack('>I', stub)
        self.site = A['spark2_site']
        self.mult, self.ret = fmult, 0.0
        self.inputs(rpm=800.0, pedal=0.0, clutch=0, speed=0.0, brake=0, coolant=85.0)
        # the cut chain's next hop and pass exit (stand-ins in a file without the chain, so any file tests the skips)
        self.next = u32(self.rom, PREV_CHAIN)
        if self.next == 0xFFFFFFFF: self.next = 0xDEA00; self.rom[PREV_CHAIN:PREV_CHAIN + 4] = struct.pack('>I', self.next)
        self.pass_ = u32(self.rom, LP.PASS_LIT)
        if self.pass_ in (0xFFFFFFFF, self.next): self.pass_ = 0xDEA80; self.rom[LP.PASS_LIT:LP.PASS_LIT + 4] = struct.pack('>I', self.pass_)
        self.DW = LP.dwell_ram(A)
        self.ram[self.DW - 0xFFFF0000:self.DW - 0xFFFF0000 + 2] = struct.pack('>H', 800)
        # the PIDs: where they go on to (stand-ins in a file without OBD live data)
        for slot, v in ((PREV_SUP, 0xDEB00), (PREV_DATA, 0xDEB80)):
            if u32(self.rom, slot) == 0xFFFFFFFF: self.rom[slot:slot + 4] = struct.pack('>I', v)
        # the fuel loop: the factory routine can't run here; launch pops' extra fuel (if flames are behind it) can
        lpf = LP.assemble(A)[1]['FUEL'] if LP.installed(self.rom, A) else None
        self.lp_fuel = lpf is not None and u32(self.rom, PREV_FUEL) == lpf
        at = LP.PREV_FUEL if self.lp_fuel else PREV_FUEL
        self.rom[at:at + 4] = struct.pack('>I', stub)

    def f(self, a, v):
        d = struct.pack('>f', v)
        if a >= 0xFFFF0000: self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + 4] = d
        else: self.rom[a:a + 4] = d

    def rf(self, a): return f32(self.ram, a - 0xFFFF0000)
    def b(self, off): return self.ram[S + off - 0xFFFF0000]
    def put(self, off, *v): self.ram[S + off - 0xFFFF0000:S + off - 0xFFFF0000 + len(v)] = bytes(v)
    def table(self, k, v): self.f(TBL[k], v)

    def inputs(self, rpm=None, pedal=None, clutch=None, speed=None, brake=None, coolant=None):
        A = self.A
        for a, v in ((A['rpm'], rpm), (A.get('igncut_pedal') or A['pedal_in'], pedal), (A['speed'], speed), (A['ect'], coolant)):
            if v is not None: self.f(a, v)
        for a, v in ((A['clutch'], clutch), (A['brake'], brake)):
            if v is not None: self.ram[a - 0xFFFF0000] = v

    def dwell(self): return struct.unpack_from('>H', self.ram, self.DW - 0xFFFF0000)[0]
    def latch(self, v): self.ram[IG.RAM_LATCH - 0xFFFF0000] = v

    def fire(self, cyl=2):
        """one firing through flames' cut-chain entry -> 'cut' (returned: the dwell cut skips it), 'spark' (the chain's
        pass exit) or 'next' (on to what was there before: launch pops / the coil hook)"""
        c = self._run(self.L['SKIP'], (self.RET, self.next, self.pass_), r4=cyl)
        assert c.r[4] == cyl and c.PR == self.RET and not c.tr & set(range(8, 15)) and c.tf <= {0, 1}, \
            ('chain registers', c.tr, c.tf)
        return 'cut' if c.pc == self.RET else 'spark' if c.pc == self.pass_ else 'next'

    def _run(self, pc, stop, **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; n = 0
        for k, v in regs.items(): c.r[int(k[1:])] = v
        while pc not in stop:
            pc = c.step(pc); n += 1
            assert n < 3000, 'no end'
        assert c.r[15] == self.SP, 'stack'
        c.pc = pc
        return c

    def clock(self, dt=None):
        """the free-running timer, dt seconds on"""
        self.t = (self.t + round((dt or self.DT) * 4e6)) & 0xFFFFFFFF
        self.ram[TCNT0 - 0xFFFF0000:TCNT0 - 0xFFFF0000 + 4] = struct.pack('>I', self.t)

    def call(self, dt=None):
        """one DFCO task call, dt seconds after the last"""
        self.clock(dt)
        self.dfco()

    def dfco(self):
        """the DFCO task hook, at the timer as it is"""
        self.f(self.A['dfco_mult'], self.fmult)
        c = self._run(u32(self.rom, self.A['dfco_lit']), (self.RET,))
        assert not c.tr & set(range(8, 15)) and not c.tf & set(range(8, 16)), ('DFCO hook registers', c.tr, c.tf)
        self.mult = self.rf(self.A['dfco_mult'])

    def spark(self):
        """the hooked spark-sum site -> extra retard (term out - factory term)"""
        self.f(self.A['spark2_term'], self.fterm)
        c = self._run(self.site, (self.site + 8, self.RET))
        assert c.tr <= {0, 1, 2, 3} and c.tf <= {0, 1, 2, 3}, ('spark hook registers', c.tr, c.tf)
        self.ret = c.fr[3] - self.fterm
        return self.ret

    def secs(self, t, pedal=None, rpm=None, clutch=None, speed=None, brake=None, coolant=None):
        """run t seconds of task calls with these inputs -> seconds in lift-off flames (state 1)"""
        self.inputs(rpm, pedal, clutch, speed, brake, coolant)
        on = 0.0
        for _ in range(max(1, round(t / self.DT))):
            self.call()
            if self.state == 1: on += self.DT
        self.spark()
        return on

    def request(self, payload):
        """a mode $01 request through this file's PID entries -> the reply (only flames' PIDs answer here)"""
        out = b'\x41'
        for pid in payload[1:]:
            c = self._run(self.L['SUP'], (self.RET, u32(self.rom, PREV_SUP)), r4=1, r5=pid)
            mine = c.pc == self.RET and c.r[0] == 0
            c = self._run(self.L['DATA'], (self.RET, u32(self.rom, PREV_DATA)), r4=pid, r5=Emu.BUF)
            assert mine == (c.pc == self.RET) and not c.tr & set(range(4, 15)) and c.tf <= {0, 1}, ('PID registers', c.tr, c.tf)
            if mine: o = Emu.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        return out

    def fuel(self, g=1.0):
        """one pass of the fuel loop's hooked call (literal 0x17C04), the factory leaving g in FFFF745C -> FFFF745C"""
        self.f(LP.gmul(self.A), g)
        c = self._run(u32(self.rom, LP.fuel(self.A)[0]), (self.RET,))
        assert c.tr <= {0, 1, 15} and c.tf <= {0, 1}, ('fuel loop registers', c.tr, c.tf)
        return self.rf(LP.gmul(self.A))

    BUF = 0xFFFFE100

    @property
    def state(self): return self.b(1) if self.b(0) == MAGIC else 0
    @property
    def left(self): return self.rf(S + 4)
    @property
    def lam(self): return 1 / self.mult if self.mult else float('inf')
    @property
    def skip(self): return self.b(0x10)
    @property
    def req(self): return u32(self.ram, FL_REQ - 0xFFFF0000)
    @property
    def budget(self): return self.rf(S + 8)
    @property
    def locked(self): return self.b(3)


class ShowEmu(Emu):
    """flames' hooks and the shift controller (rev-match + its SHIFT) on one RAM and one timer: standing flames"""
    def __init__(self, rom, A):
        sh = SH.Emu(rom, A)                                     # rev-match / shift controller tables as its tests have them
        super().__init__(sh.rom, A, fmult=1.0)
        sh.rom, sh.ram = self.rom, self.ram
        self.sh = sh
        sh.inputs(rpm=900.0, speed=0.0, pedal=0.0, clutch=1, brake=1, load=0.2, fuel=1.0); sh.switch(True)
        self.inputs(coolant=85.0)
        self.pedal_out = 0.0

    def tick(self, dt=0.01, fuel=True, **kw):
        """dt seconds on: the DFCO task (flames), then rev-match (the shift controller) -> pedal out"""
        self.inputs(**{k: v for k, v in kw.items() if k in ('rpm', 'pedal', 'clutch', 'speed', 'brake', 'coolant')})
        self.clock(dt)
        if fuel: self.dfco()
        self.sh.t = self.t
        self.pedal_out = self.sh.call(dt=0.0, load=0.2, fuel=1.0)
        return self.pedal_out

    def hold(self): return self.request(bytes([1, 0x7A, 0x7C]))
    def release(self): return self.request(bytes([1, 0x7B, 0x7C]))

    def run(self, t, dt=0.01, every=0.5, **kw):
        """t seconds of ticks, the app re-arming Show every `every` s (None: never) -> [(time, flames state, shift state, pedal)]"""
        out, n, k = [], max(1, round(t / dt)), max(1, round((every or 1) / dt))
        for i in range(n):
            if every is not None and i % k == 0: self.hold()
            p = self.tick(dt, **kw)
            out.append(((i + 1) * dt, self.state, self.sh.state, p))
        return out

    @property
    def target(self): return self.sh.rf(SH.S + SH.O['tgt'])


def _selftest_liftoff(rom, A, check):
    """lift-off flames on the emulator. rom: a file with flames in it (the defaults, decat ticked)"""
    near = lambda a, b, t=1e-4: abs(a - b) < t
    def fresh(**tables):
        e = Emu(rom, A)
        for k, v in {**DEFAULTS, 'DECAT': 1.0, **tables}.items(): e.table(k, v)
        e.secs(0.05, pedal=0.0, rpm=800.0)
        return e
    def lift(e, rpm=4000.0, **kw):
        """arm at 30 % pedal, then the first call at closed throttle"""
        e.secs(0.3, pedal=30.0, rpm=rpm, **kw); return e.secs(0.01, pedal=0.0)
    e = fresh()
    check('at idle: nothing', e.state == 0 and e.mult == e.fmult and near(e.ret, 0.0))
    e.secs(0.3, pedal=30.0, rpm=4000.0)
    check('on the pedal: armed, no flames yet', e.state == 0 and e.b(2) == 1 and e.mult == e.fmult and near(e.ret, 0.0))
    on = e.secs(0.01, pedal=0.0)
    check('lift-off: flames (state 1)', e.state == 1 and on > 0, f'state {e.state}')
    check('  clean blue: fuel multiplier 1 / 1.00', near(e.mult, 1 / 1.00), f'{e.mult}')
    check('  clean blue: spark term + 35 deg of retard', near(e.ret, 35.0, 1e-3), f'{e.ret}')
    check('  no skipped firings', e.skip == 0)
    on += e.secs(3.0)
    check(f'  lasts the duration (2 s +- 1 call)', abs(on - 2.0) <= Emu.DT + 1e-6, f'{on:.3f}')
    check('  then off: the factory multiplier, no retard', e.state == 0 and e.mult == e.fmult and near(e.ret, 0.0))
    e.secs(0.5, pedal=10.0); on = e.secs(1.0, pedal=0.0)
    check('a second lift without pressing past Arm: no flames', on == 0 and e.state == 0, f'{on}')
    e.secs(0.3, pedal=30.0); on = e.secs(1.0, pedal=10.0)
    check('part throttle: no flames', on == 0)
    on = e.secs(3.0, pedal=0.0)
    check('  and the lift after it still gets them', abs(on - 2.0) <= Emu.DT + 1e-6, f'{on:.3f}')
    e = fresh(LDUR=9.0); lift(e); on = 0.01 + e.secs(6.0)
    check('Duration table 9: stops at 4 s', abs(on - 4.0) <= Emu.DT + 1e-6, f'{on:.3f}')
    e = fresh(); lift(e); e.secs(0.5)
    e.secs(0.05, clutch=1, speed=20.0)
    check('clutch down above 3 km/h: ends', e.state == 0 and e.mult == e.fmult and near(e.ret, 0.0))
    check('  and stays off with the clutch up again', e.secs(1.0, clutch=0) == 0)
    e = fresh(); e.secs(0.01, clutch=1, speed=0.0); lift(e)
    check('clutch down standing still: a free-rev gets flames', e.state == 1 and e.secs(3.0) > 1.9)
    e = fresh(); lift(e, rpm=2000.0)
    check('rpm 2000 (below 2500): nothing', e.state == 0 and e.mult == e.fmult and e.secs(1.0) == 0)
    e = fresh(); lift(e, rpm=7000.0)
    check('rpm 7000 (above 6500): nothing', e.state == 0 and e.secs(1.0) == 0)
    e = fresh(LRMIN=5000.0, LRMAX=3000.0); lift(e)
    check('an empty rpm window: never', e.state == 0 and e.secs(1.0) == 0)
    e = fresh(TMIN=40.0); lift(e, coolant=55.0)
    check('coolant 55 with Coolant at least 40: nothing (60 C floor)', e.state == 0 and e.secs(1.0) == 0)
    e = fresh(TMIN=40.0); lift(e, coolant=65.0)
    check('  coolant 65 with it: flames', e.state == 1)
    e = fresh(); lift(e, coolant=float('nan'))
    check('coolant unreadable: nothing', e.state == 0)
    e = fresh(STYLE=1.0); lift(e)
    check('long orange: multiplier 1 / 0.80', e.state == 1 and near(e.mult, 1 / 0.80), f'{e.mult}')
    check('  25 deg of retard, 1 skipped firing', near(e.ret, 25.0, 1e-3) and e.skip == 1, f'{e.ret} {e.skip}')
    e = fresh(STYLE=1.0, OLAM=0.5); lift(e)
    check('Long orange lambda 0.5: held at 0.70', near(e.mult, 1 / 0.70), f'{e.lam}')
    e = fresh(STYLE=1.0, OSKIP=9.0, ORET=80.0); lift(e)
    check('skipped firings 9: 3, retard 80: 45', e.skip == 3 and near(e.ret, 45.0, 1e-3), f'{e.skip} {e.ret}')
    e = fresh(STYLE=1.0, OSKIP=2.4); lift(e)
    check('skipped firings 2.4: 2 (whole numbers)', e.skip == 2)
    e = fresh(BRET=60.0); lift(e)
    check('Clean blue extra retard 60: 45', near(e.ret, 45.0, 1e-3), f'{e.ret}')
    e = fresh(BLAM=0.5); lift(e)
    check('Clean blue lambda 0.5: 0.95', near(e.lam, 0.95, 1e-4), f'{e.lam}')
    for k, v in (('STYLE', 0.7), ('STYLE', 37.0), ('STYLE', -5.0)):
        e = fresh(**{k: v}); lift(e)
        check(f'{k} {v:g}: a known style', e.state == 1 and (near(e.mult, 1.0) or near(e.mult, 1.25)), f'{e.mult}')
    e = fresh(); [e.table(k, float('nan')) for k in TBL if k != 'DECAT']; lift(e)
    check('FF tables (decat ticked): the defaults', e.state == 1 and near(e.mult, 1.0) and near(e.ret, 35.0, 1e-3))
    check('  for 2 s', abs(0.01 + e.secs(3.0) - 2.0) <= Emu.DT + 1e-6)
    big = dict(LDUR=float('inf'), BLAM=float('-inf'), OLAM=float('-inf'), BRET=float('inf'), ORET=float('inf'), OSKIP=float('inf'))
    for style in (0.0, 1.0):
        e = fresh(STYLE=style, **big); lift(e)
        check(f'style {style:g}, tables at +-infinity: every cap holds', e.state == 1 and e.lam >= 0.70 - 1e-6
              and e.ret <= 45.0 + 1e-3 and e.skip <= 3, f'{e.lam} {e.ret} {e.skip}')
        check('  and at most 4 s', 0.01 + e.secs(6.0) <= 4.0 + Emu.DT + 1e-6)
    for v in (0.0, 0.5, 2.0, float('nan')):
        e = fresh(DECAT=v); lift(e)
        check(f'decat table {v:g}: nothing ever', e.state == 0 and e.mult == e.fmult and e.secs(2.0) == 0 and near(e.ret, 0.0))
        e.put(1, 1); e.put(0xC, *struct.pack('>f', 35.0))
        check(f'  decat {v:g}, memory says flames: no retard', near(e.spark(), 0.0))
    e = fresh(LEN=0.0); lift(e)
    check('lift-off flames off: nothing', e.state == 0 and e.secs(1.0) == 0)
    e = fresh(); lift(e); e.inputs(rpm=250.0)
    check('engine cranking, memory says flames: no retard', near(e.spark(), 0.0))
    for fill in (0x5A, 0x01, 0xFF, 0x00):
        e = fresh(); e.ram[S - 0xFFFF0000:S_END - 0xFFFF0000] = bytes([fill]) * (S_END - S); e.inputs(pedal=0.0, rpm=4000.0)
        check(f'{fill:02X} in the memory: no flames until armed', e.secs(1.0) == 0 and near(e.ret, 0.0))
        check('  then normal', lift(e) > 0 and abs(0.01 + e.secs(3.0) - 2.0) <= Emu.DT + 1e-6)
    e = fresh(); e.put(1, 1); e.put(2, 1); e.put(4, *struct.pack('>f', 1e9)); e.inputs(pedal=0.0, rpm=4000.0)
    check('time left garbage (1e9 s): ends at once', e.secs(0.05) == 0)
    e = fresh(); e.put(0xC, *struct.pack('>f', 500.0)); e.put(1, 2); e.inputs(rpm=3000.0)
    check('spark: retard in memory 500, state 2: held at 45', near(e.spark(), 45.0, 1e-3), f'{e.ret}')
    e.put(1, 3); check('  state 3 (show rest): none', near(e.spark(), 0.0))
    e = fresh(); lift(e); e.inputs(pedal=float('nan'))
    check('pedal unreadable: no flames', e.secs(0.05) == 0 and e.state == 0)


def _cut_counts(rom):
    """the short coil charge time a skipped firing gets (4 us counts), as the code works it out"""
    dw = f32(rom, IG.TBL['DW'])
    dw = struct.unpack('>f', struct.pack('>f', dw if dw == dw and dw > IG.MIN_DWELL else IG.MIN_DWELL))[0]
    return int(struct.unpack('>f', struct.pack('>f', dw * 250.0))[0])


def _chain_on(e, on=True):
    """the emulated file with (or without) the per-firing dwell cut and SKIP in its chain: what CHN tests"""
    if on:
        if u32(e.rom, HOOK) == 0xFFFFFFFF: e.rom[HOOK:HOOK + 4] = struct.pack('>I', 0xDEA40)
    (cl, sc), ad = CC.sched(e.A), CC.labels(e.A)['ADAPT']
    if on:
        e.rom[cl:cl + 4] = struct.pack('>I', ad)
    else: e.rom[cl:cl + 4] = struct.pack('>I', sc)


def _selftest_live(rom, A, check):
    """the live switches (7D): style and lift-off without a reflash, on the emulator. rom: a file with flames in it"""
    near = lambda a, b, t=1e-4: abs(a - b) < t
    def fresh(chain=True, **tables):
        e = Emu(rom, A); _chain_on(e, chain)
        for k, v in {**DEFAULTS, 'DECAT': 1.0, **tables}.items(): e.table(k, v)
        e.secs(0.05, pedal=0.0, rpm=800.0)
        return e
    def lift(e):
        e.secs(0.3, pedal=30.0, rpm=4000.0); e.secs(0.01, pedal=0.0); return e
    cmd = lambda e, c: e.request(bytes([1] + [0x7A] * (CMDS.index(c) + 1) + [0x7D]))[-1]
    live = lambda e: decode_live(e.request(bytes([1, 0x7D]))[-1])
    orange = lambda e: e.state == 1 and near(e.mult, 1 / 0.80) and near(e.ret, 25.0, 1e-3) and e.skip == 1
    blue = lambda e: e.state == 1 and near(e.mult, 1.0) and near(e.ret, 35.0, 1e-3) and e.skip == 0
    e = fresh(); d = live(e)
    check('live: nothing switched, the file\'s (clean blue, lift-off on)', d['live_style'] is None and d['live_lift'] is None
          and not d['orange'] and d['lift'] and d['orange_ok'], str(d))
    v = decode_live(cmd(e, 'orange'))
    check('7A 7A 7D: long orange switched on, answered, disarmed', v['live_style'] == 'orange' and v['orange']
          and e.b(0x30) == STY_ORANGE and e.b(0x31) == 0 and e.b(0x2E) == 0, str(v))
    check('  the next lift-off: long orange (1 / 0.80, 25 deg, skip 1)', orange(lift(e)), f'{e.mult} {e.ret} {e.skip}')
    cmd(e, 'blue'); e.secs(0.01)
    check('  clean blue while flaming: the next call (1 / 1.00, 35 deg, no skips)', blue(e), f'{e.mult} {e.ret} {e.skip}')
    e = fresh(STYLE=1.0); cmd(e, 'blue')
    check('file long orange, clean blue live: blue', blue(lift(e)) and not live(e)['orange'])
    cmd(e, 'file'); e.secs(0.01)
    check('  "use the file": long orange again, the next call', orange(e) and e.b(0x30) == e.b(0x31) == 0 and live(e)['orange'],
          f'{e.mult} {e.skip}')
    e = fresh(); v = decode_live(cmd(e, 'lift off'))
    check('lift-off switched off live: no flames', v['live_lift'] is False and not v['lift'] and lift(e).state == 0
          and e.secs(1.0) == 0)
    cmd(e, 'lift on'); check('  on again: flames', lift(e).state == 1)
    cmd(e, 'lift off'); e.secs(0.01); check('  off while flaming: they end the next call', e.state == 0)
    e = fresh(LEN=0.0); check('file lift-off off: none', lift(e).state == 0)
    v = decode_live(cmd(e, 'lift on')); check('  switched on live: flames', v['live_lift'] is True and v['lift'] and lift(e).state == 1)
    e.secs(3.0); cmd(e, 'file'); check('  "use the file": none again', lift(e).state == 0 and not live(e)['lift'])
    e = fresh(LEN=float('nan')); check('lift-off table not a number: its default (on)', lift(e).state == 1 and live(e)['lift'])
    e = fresh(chain=False); v = decode_live(cmd(e, 'orange'))
    check('long orange live without the per-firing dwell cut: clean blue', blue(lift(e)), f'{e.mult} {e.ret} {e.skip}')
    check('  says so', v['live_style'] == 'orange refused' and not v['orange'] and not v['orange_ok'], str(v))
    e = fresh(OLAM=0.5, ORET=80.0, OSKIP=9.0); cmd(e, 'orange'); lift(e)
    check('caps hold live: lambda 0.70, 45 deg, 3 skipped', near(e.mult, 1 / 0.70) and near(e.ret, 45.0, 1e-3) and e.skip == 3,
          f'{e.lam} {e.ret} {e.skip}')
    e = fresh(STYLE=1.0); cmd(e, 'blue'); cmd(e, 'lift off'); e.ram[S - 0xFFFF0000] = 0; lift(e)
    check('memory lost: the switches cleared, the file\'s settings', orange(e) and e.b(0x30) == e.b(0x31) == 0)
    for g in (0x01, 0x5A, 0x69, 0x6E, 0xFF):
        e = fresh(STYLE=1.0); e.put(0x30, g, g)
        check(f'{g:02X} in the switch bytes: the file\'s settings', orange(lift(e)) and live(e)['live_style'] is None)
    e = fresh()
    for q in ((1, 0x7D), (1, 0x7B, 0x7D), (1, 0x7A, 0x7B, 0x7D), (1, 0x0C, 0x7D), (1, 0x7A, 0x7C, 0x7D)):
        e.request(bytes(q))
    check('7D not right after 7As: answers only, nothing switched', e.b(0x30) == e.b(0x31) == 0)
    e.request(bytes([1, 0x7A, 0x7A, 0x7C])); check('7C after two 7As: not "Show held"', e.b(0x2C) == 0)
    e.put(0x30, STY_ORANGE, LIFT_OFF); sw = []                  # (switched live: a stray "use the file" would show too)
    for n in range(1, 6):                                       # a logger: 7As in one request, 7D in the next, 60 ms later
        e.request(bytes([1] + [0x7A] * n)); e.clock(0.06); e.request(bytes([1, 0x7D])); sw.append((e.b(0x30), e.b(0x31)))
    check('7A (1-5 of them), then 7D 60 ms later (another request): answers only, nothing switched',
          set(sw) == {(STY_ORANGE, LIFT_OFF)} and e.b(0x2E) == 0, f'{sw} {e.b(0x2E)}')
    cmd(e, 'file')
    e.request(bytes([1, 0x7A])); e.clock(0.06); e.request(bytes([1, 0x7A, 0x7D]))
    check('  a stale 7A then 7A 7D: counts as one (clean blue), not two', e.b(0x30) == STY_BLUE, str(e.b(0x30)))
    cmd(e, 'file'); e.request(bytes([1, 0x7A])); e.clock(0.01); e.request(bytes([1, 0x7D]))
    check('  7A, then 7D 10 ms later: within the 50 ms (one request\'s PIDs come microseconds apart)', e.b(0x30) == STY_BLUE)
    cmd(e, 'file'); e.request(bytes([1, 0x7A])); e.clock(0.06); e.request(bytes([1, 0x7C]))
    check('7A, then 7C 60 ms later: not "Show held"', e.b(0x2C) == 0)
    cl = ShowClient(e.request)
    st = cl.set_style('orange'); check('ShowClient.set_style(): long orange in effect', st['orange'] and st['live_style'] == 'orange', str(st))
    st = cl.set_lift(False); check('  set_lift(False)', st['live_lift'] is False and not st['lift'] and st['orange'])
    st = cl.use_file(); check('  use_file()', st['live_style'] is None and st['live_lift'] is None and st['lift'] and not st['orange'])
    e.request(bytes([1, 0x7A]))                                 # a request ending in 7A: left armed
    st = cl.set_style('orange'); check('  left armed before: still exactly that command', st['live_style'] == 'orange'
                                       and e.b(0x31) == 0, f'{st} {e.b(0x31)}')
    try: ShowClient(lambda q: b'\x41').set_lift(True); check('  no flames on the ECU: an error', False)
    except ValueError as ex: check('  no flames on the ECU: an error', 'not in the file' in str(ex), str(ex))


def _selftest_skip(rom, A, check):
    """the long orange skip pattern in the cut chain, on the emulator. rom: a file with flames in it"""
    def fresh(**tables):
        e = Emu(rom, A)
        for k, v in {**DEFAULTS, 'DECAT': 1.0, 'STYLE': 1.0, **tables}.items(): e.table(k, v)
        e.secs(0.05, pedal=0.0, rpm=800.0)
        return e
    def lift(e, rpm=4000.0):
        e.secs(0.3, pedal=30.0, rpm=rpm); e.secs(0.01, pedal=0.0)
        return e
    seq = lambda e, n=8: [e.fire(i % 4) for i in range(n)]
    SP_, CUT_, NX = 'spark', 'cut', 'next'
    cutn, n0 = _cut_counts(rom), 800
    e = fresh()
    check('chain, flames not running: every firing on to the next', seq(e) == [NX] * 8)
    lift(e)
    s = [(e.fire(i % 4), e.dwell()) for i in range(8)]
    check('long orange, skip 1: fire, skip, fire, skip', e.state == 1 and [w for w, _ in s] == [SP_, CUT_] * 4, str(s))
    check('  skipped: the short charge time, fired: the normal one, in the same call',
          all(d == (cutn if w == CUT_ else n0) for w, d in s), f'{s} cut {cutn}')
    e = lift(fresh(OSKIP=3.0))
    check('skip 3: fire one, skip three', seq(e) == [SP_, CUT_, CUT_, CUT_] * 2)
    e = lift(fresh(OSKIP=2.0))
    check('skip 2: fire one, skip two', seq(e, 6) == [SP_, CUT_, CUT_] * 2)
    e = lift(fresh(OSKIP=9.0))
    check('skip table 9: capped at 3', seq(e) == [SP_, CUT_, CUT_, CUT_] * 2)
    e = lift(fresh()); e.put(0x10, 9)
    check('skip count 9 in the memory: never more than 3 of 4', seq(e) == [SP_, CUT_, CUT_, CUT_] * 2)
    e.put(0x10, 0xFF); check('  0xFF in the memory: the same', seq(e) == [SP_, CUT_, CUT_, CUT_] * 2)
    e = lift(fresh(STYLE=0.0))
    check('clean blue: never skips', e.state == 1 and seq(e) == [NX] * 8)
    e = lift(fresh()); e.fire(); e.fire(); e.secs(3.0)
    check('flames end right after a skip: on to the next', e.state == 0 and e.fire() == NX)
    check('  and that firing gets the normal charge time back', e.dwell() == n0, f'{e.dwell()}')
    check('  the next lift starts with a firing', lift(e).fire() == SP_)
    e = lift(fresh()); e.fire(); e.fire(); e.put(0x12, 0xFF, 0xFF)
    check('normal charge time garbage (0xFFFF) put back after a skip: at most 10 ms', e.fire() == SP_ and e.dwell() == DW_MAX, f'{e.dwell()}')
    e = lift(fresh()); e.fire(); e.fire(); e.put(0x12, 0xFF, 0xFF); e.secs(3.0)
    check('  and when flames end right after a skip', e.state == 0 and e.fire() == NX and e.dwell() == DW_MAX, f'{e.dwell()}')
    e = lift(fresh()); e.fire(); e.fire(); e.latch(1)
    check('the plain cut (rev limiter) on: it decides, flames stay out', seq(e, 4) == [NX] * 4 and e.dwell() == cutn)
    e.latch(0)
    e = lift(fresh()); e.put(1, 2)
    check('state 2 (show burst): the same pattern', seq(e, 4) == [SP_, CUT_] * 2)
    e.put(1, 3); check('state 3 (show rest): on to the next', seq(e, 4) == [NX] * 4)
    e = lift(fresh()); e.inputs(rpm=250.0)
    check('cranking, memory says flames: on to the next', seq(e, 4) == [NX] * 4)
    for v in (0.0, 0.5, float('nan')):
        e = lift(fresh()); e.table('DECAT', v)
        check(f'decat table {v:g}, memory says flames: on to the next', seq(e, 4) == [NX] * 4)
    for fill in (0x5A, 0x01, 0xFF, 0x00):
        e = fresh(); e.ram[S - 0xFFFF0000:S_END - 0xFFFF0000] = bytes([fill]) * (S_END - S); before = bytes(e.ram)
        check(f'{fill:02X} in the memory: on to the next, nothing written', seq(e, 4) == [NX] * 4 and bytes(e.ram) == before)
    e = lift(fresh()); e.fire(); e.fire()
    e.ram[S - 0xFFFF0000] = 0
    check('memory lost right after a skip: nothing written', e.fire() == NX and e.dwell() == cutn)
    e.secs(0.01); check('  the next task call starts clean', e.b(0x11) == 0xFF and e.fire() == NX)


def _show_file(plain, A):
    """plain (no flames) with rev-match, OBD live data and the shift controller added where missing (in memory)"""
    s = bytearray(plain)
    if not SH.installed(s, A):
        if not SH.revmatch_in(s, A): _core.RV.install(s, {'EN': 1.0, 'UPEN': 1.0}, A=A)
        sites = OB.find_sites(s)
        if not (sites and u32(s, sites[0]) == OB.CODE) and _core.obdpid_available(s, A): OB.install(s, A)
        hg = HG.read_tables(s) if HG.installed(s, A) else None  # heat guard sits on rev-match's exit: the shift
        if hg: HG.remove(s, A)                                  # controller goes in under it, as NC Patcher does
        SH.install(s, A)
        if hg: HG.install(s, A, hg)
    return s


def _selftest_show(rom, A, check):
    """standing flames on the emulator: flames + the shift controller. rom: a file with both in it (show on)"""
    near = lambda a, b, t=1e-4: abs(a - b) < t
    DT = 0.01
    def fresh(**tables):
        e = ShowEmu(rom, A)
        for k, v in {**DEFAULTS, 'DECAT': 1.0, 'SHEN': 1.0, **tables}.items(): e.table(k, v)
        e.run(0.6, every=None, rpm=900.0, pedal=0.0, clutch=1, speed=0.0, brake=1, coolant=85.0)
        return e
    def going(**tables):
        """a show running for 1 s at 1500 rpm, the driver's foot resting at 1 % on the pedal"""
        e = fresh(**tables); e.run(1.0, rpm=1500.0, pedal=1.0); return e
    e = fresh()
    check('show: nothing before the button', e.state == 0 and e.sh.state == 0 and e.req == 0 and e.pedal_out == 0.0)
    r = e.run(0.05, rpm=1500.0)
    check('show held, standing, clutch + brake, warm: the shift controller holds the revs (state 4)',
          e.sh.state == 4 and e.state == 2, f'{e.state} {e.sh.state}')
    check('  target 3000', near(e.target, 3000.0, 0.5), f'{e.target}')
    check('  pedal asked for, at most 40 %', 0 < e.pedal_out <= 40.0 + 1e-3, f'{e.pedal_out}')
    check('  burst: clean blue retard, no skips', near(e.spark(), 35.0, 1e-3) and e.skip == 0, f'{e.ret} {e.skip}')
    e.run(1.6, rpm=1500.0)
    check('  rest: no retard', e.state == 3 and e.sh.state == 4 and near(e.spark(), 0.0), f'{e.state} {e.ret}')
    e.sh.f(SH.RV.TBL['MAXPCT'], 90.0); e.run(0.1, rpm=900.0)
    check('  MaxPct 90: never over 40 %', 0 < e.pedal_out <= 40.0 + 1e-3, f'{e.pedal_out}')
    # ---- timing: 1.5 s on, 3 s off, 10 s a press
    e = fresh(); r = e.run(12.0, dt=0.02, rpm=3000.0)
    on = [t for t, s, *_ in r if s == 2]; held = [t for t, s, h, _ in r if h == 4]
    check('show: bursts 1.5 s on, 3 s off: 4 s of flames in 10 s', abs(len(on) * 0.02 - 4.0) <= 0.05, f'{len(on) * 0.02:.2f}')
    edges = [round(t, 2) for (t, s, *_), (_, s0, *_) in zip(r[1:], r) if s != s0]
    check('  burst at 0, rest at 1.5, burst at 4.5, rest at 6, burst at 9, off at 10',
          len(edges) == 6 and edges[0] <= 0.05 and all(abs(a - edges[0] - b) <= 0.05 for a, b in zip(edges[1:], (1.5, 4.5, 6.0, 9.0, 10.0))),
          str(edges))
    check('  the revs held the whole 10 s, then let go', abs(max(held, default=0) - 10.0) <= 0.05 and abs(len(held) * 0.02 - 10.0) <= 0.05
          and r[-1][2] == 0 and e.req == 0, f'{max(held, default=0)} {len(held)}')
    r = e.run(2.0, rpm=900.0); check('  still held after the time: stays off', all(s == 0 and h == 0 for _, s, h, _ in r))
    e.release(); e.tick(); r = e.run(0.1, rpm=900.0)
    check('  let go and pressed again: a new show', r[-1][1] == 2 and r[-1][2] == 4, str(r[-1]))
    # ---- every stop: the throttle back to the driver in the same call
    stops = (('clutch up', dict(clutch=0), 1.0), ('brake off', dict(brake=0), 1.0), ('speed 2 km/h', dict(speed=2.0), 1.0),
             ('real pedal 5 %', dict(pedal=5.0), 5.0), ('coolant 55', dict(coolant=55.0), 1.0),
             ('speed not a number', dict(speed=float('nan')), 1.0))
    for what, kw, real in stops:
        e = going(); ok = e.sh.state == 4 and e.state in (2, 3)
        p = e.tick(DT, rpm=1500.0, **kw)
        check(f'show: {what} -> state 0 and pedal out = the real pedal, same call', ok and e.sh.state == 0 and p == real
              and e.state == 0 and e.req == 0, f'{ok} {e.state} {e.sh.state} {p}')
        if what != 'coolant 55':                                # the shift controller's own check, flames' task not run yet
            e = going(); p = e.tick(DT, fuel=False, rpm=1500.0, **kw)
            check(f'  {what}, the shift controller on its own (request still there): over, the real pedal', e.req >> 16 == 0x5F5F
                  and e.sh.state == 0 and p == real, f'{e.sh.state} {p}')
        e.run(0.05, rpm=1500.0, every=None)
        e.inputs(clutch=1, brake=1, speed=0.0, pedal=0.0, coolant=85.0); r = e.run(1.0, rpm=1500.0)
        check(f'  {what}: over until the button is let go', all(s == 0 and h == 0 for _, s, h, _ in r))
    e = going(); e.release()
    check('show: button off -> the request is gone at once', e.req == 0)
    p = e.tick(DT, rpm=1500.0)
    check('  and state 0, pedal out = the real pedal, in the next call', e.sh.state == 0 and e.state == 0 and p == 1.0, f'{p}')
    e = going(); e.hold(); r = e.run(2.0, dt=DT, every=None, rpm=1500.0)
    end = next((t for t, s, h, _ in r if h != 4), None)
    check('show: no keep-alive for 1.5 s -> over', end is not None and 1.5 - DT <= end <= 1.5 + 2 * DT, f'{end}')
    check('  flames off too, the request gone', r[-1][1] == 0 and e.req == 0)
    e = going(); r = e.run(3.0, every=0.9, rpm=1500.0)
    check('  re-armed every 0.9 s: keeps going', all(h == 4 for _, _, h, _ in r))
    e = going(); r = [(i * DT, e.tick(DT, fuel=False, rpm=1500.0), e.sh.state) for i in range(1, 30)]
    end = next((t for t, p, h in r if h != 4), None)
    check('show: flames\' task stops writing the request: the shift controller lets go within 0.1 s', end is not None and
          end <= 0.1 + DT and r[-1][1] == 1.0, f'{end}')
    e = going(); e.request(bytes([1, 0x7A, 0x0C, 0x7C])); e.tick(DT, rpm=1500.0)
    check('show: another PID between 7A and 7C: that is "off"', e.sh.state == 0 and e.state == 0)
    e = going(); e.request(bytes([1, 0x7A])); e.request(bytes([1, 0x7B])); e.request(bytes([1, 0x7C])); e.tick(DT, rpm=1500.0)
    check('  status, seconds left, then 7C alone: "off"', e.sh.state == 0)
    # ---- the 7A arm lasts 50 ms: a logger's 7A, then 7C in a later request, is never "Show held"
    e = going(); e.request(bytes([1, 0x7A])); e.clock(0.06); e.request(bytes([1, 0x7C]))
    check('show: 7A, then 7C 60 ms later: not held, "Show off" (the request gone)', e.b(0x2C) == 0 and e.req == 0, f'{e.b(0x2C)} {e.req:#x}')
    e.tick(DT, rpm=1500.0); check('  and over in the next call', e.sh.state == 0 and e.state == 0)
    e = going(); e.request(bytes([1, 0x7A])); e.clock(0.03); e.request(bytes([1, 0x7C]))
    check('  7A, then 7C 30 ms later: held (one request\'s PIDs come microseconds apart)', e.b(0x2C) == 1)
    e = fresh(); r = []
    for i in range(30):
        e.request(bytes([1, 0x7A])); e.tick(0.06, rpm=900.0); r.append((e.state, e.sh.state))
        e.request(bytes([1, 0x7C])); e.tick(0.04, rpm=900.0); r.append((e.state, e.sh.state))
    check('show: a logger polling 7A then 7C (separate requests), no button: never a show', all(x == (0, 0) for x in r)
          and e.b(0x2C) == 0 and e.req == 0, str(set(r)))
    # ---- the clutch: down for at least the clutch delay and 0.5 s before a show starts
    e = fresh(); e.run(0.1, every=None, rpm=900.0, clutch=0); e.inputs(clutch=1)
    r = e.run(0.45, rpm=900.0)
    check('show: clutch just pressed, Show held: no revs and no flames for 0.45 s (the request is there)',
          all(s == 0 and h == 0 for _, s, h, _ in r) and e.req >> 16 == 0x5F5F, str(r[-1]))
    r = e.run(0.1, rpm=900.0); t4 = next((t for t, s, h, _ in r if h == 4), None); t2 = next((t for t, s, h, _ in r if s == 2), None)
    check('  from 0.5 s: the shift controller holds the revs, flames the call after', t4 is not None and t2 is not None
          and t4 <= 0.06 and t2 > t4, f'{t4} {t2}')
    e = fresh(); e.rom[SH.RV.TBL['CDLY']:SH.RV.TBL['CDLY'] + 2] = struct.pack('>H', SH.RV.CD_MAX)
    e.run(0.1, every=None, rpm=900.0, clutch=0); e.inputs(clutch=1); r = e.run(0.49, rpm=900.0)
    check(f'  clutch delay at its most ({SH.RV.CD_MAX * SH.RV.CALL_MS:.0f} ms): nothing before it', all(h == 0 for _, _, h, _ in r))
    r = e.run(0.06, rpm=900.0); check('    then the show', r[-1][2] == 4)
    e = fresh(); e.ram[SH.S + SH.O['el'] - 0xFFFF0000:SH.S + SH.O['el'] - 0xFFFF0000 + 4] = struct.pack('>f', float('nan'))
    r = e.run(0.3, rpm=900.0); check('  clutch time not a number: no show', all(s == 0 and h == 0 for _, s, h, _ in r))
    # ---- the revs pulled down after reaching Show RPM (clutch bites while its switch reads down): over
    e = fresh(); e.run(0.3, rpm=3000.0)
    ok = e.sh.state == 4 and e.state in (2, 3) and e.sh.ram[SH.S + 2 - 0xFFFF0000] & 16
    e.tick(DT, rpm=2700.0); check('show at 3000: revs 2700 (300 under): goes on', ok and e.sh.state == 4, f'{ok} {e.sh.state}')
    p = e.tick(DT, rpm=2550.0, pedal=0.0)
    check('  revs 2550 (450 under): the shift controller lets go that call, pedal out = the real pedal', e.sh.state == 0 and p == 0.0, f'{e.sh.state} {p}')
    e.tick(DT, rpm=2550.0); check('  flames over the next call, the request gone', e.state == 0 and e.req == 0 and e.b(0x2D) == 1)
    r = e.run(1.0, rpm=2500.0); check('  over while the clutch stays down (Show held)', all(s == 0 and h == 0 for _, s, h, _ in r))
    e.release(); e.tick(DT, rpm=900.0); e.hold(); r = e.run(1.0, rpm=900.0)
    check('  let go and pressed again, clutch still down: still over (the shift controller waits for the clutch)', all(s == 0 and h == 0 for _, s, h, _ in r))
    e.release(); e.run(0.1, every=None, rpm=900.0, clutch=0); e.inputs(clutch=1); r = e.run(0.7, rpm=900.0)
    check('  clutch up and down again: a new show (after 0.5 s)', r[-1][2] == 4 and r[-1][1] == 2, str(r[-1]))
    e = going(); r = e.run(0.5, rpm=1000.0)
    check('show that never reached Show RPM (1500 -> 1000): the drop rule doesn\'t end it', all(h == 4 for _, _, h, _ in r))
    # ---- caps
    e = fresh(SRPM=6000.0); e.run(0.1, rpm=1500.0)
    check('Show RPM table 6000: 4000', e.sh.state == 4 and near(e.target, 4000.0, 0.5) and e.req & 0xFFFF == 4000, f'{e.target}')
    e.ram[FL_REQ - 0xFFFF0000:FL_REQ - 0xFFFF0000 + 4] = struct.pack('>HH', 0x5F5F, 9000)
    e.ram[FL_STAMP - 0xFFFF0000:FL_STAMP - 0xFFFF0000 + 4] = struct.pack('>I', e.t)
    e.tick(DT, fuel=False, rpm=1500.0)
    check('  the request says 9000: the shift controller holds at most 4000', near(e.target, 4000.0, 0.5), f'{e.target}')
    e = fresh(SBURST=9.0); r = e.run(5.0, dt=0.02, rpm=3000.0); on = [t for t, s, *_ in r if s == 2]
    check('Show burst table 9: 3 s', abs(max(on, default=0) - 3.0) <= 0.05, f'{max(on, default=0)}')
    e = fresh(SREST=0.0, SBURST=0.5); r = e.run(5.0, dt=0.02, rpm=3000.0)
    edges = [round(t, 2) for (t, s, *_), (_, s0, *_) in zip(r[1:], r) if s != s0][1:]
    check('Show rest table 0: 2 s', len(edges) >= 2 and abs(edges[1] - edges[0] - 2.0) <= 0.05, str(edges))
    e = fresh(STIME=60.0); r = e.run(22.0, dt=0.02, rpm=3000.0); held = [t for t, s, h, _ in r if h == 4]
    check('Show time table 60: 20 s', abs(max(held, default=0) - 20.0) <= 0.05, f'{max(held, default=0)}')
    e = fresh(); e.put(0x18, *struct.pack('>f', -1e9)); e.put(1, 2); r = e.run(0.1, rpm=1500.0)
    check('  time used garbage (-1e9): over', all(h == 0 for _, _, h, _ in r))
    e = fresh(); e.run(0.1, rpm=1500.0); e.put(0x1C, *struct.pack('>f', 1e9)); r = e.run(3.6, dt=0.02, rpm=1500.0)
    check('  burst time left garbage (1e9): at most 3 s more', [s for _, s, *_ in r].count(2) * 0.02 <= 3.0 + 0.05)
    # ---- what has to be there
    e = fresh(TMIN=40.0); r = e.run(0.5, rpm=900.0, coolant=55.0)
    check('show: coolant 55 (60 C floor): nothing', all(s == 0 and h == 0 for _, s, h, _ in r))
    for k, v in (('SHEN', 0.0), ('DECAT', 0.0), ('DECAT', float('nan'))):
        e = fresh(**{k: v}); r = e.run(0.5, rpm=900.0)
        check(f'show: table {k} {v:g}: nothing', all(s == 0 and h == 0 for _, s, h, _ in r) and e.req == 0)
    e = fresh(); r = e.run(0.5, rpm=900.0, pedal=5.0)
    check('show: foot on the pedal (5 %): nothing', all(s == 0 and h == 0 for _, s, h, _ in r))
    e = fresh(); e.inputs(pedal=0.0); e.ram[A['clutch'] - 0xFFFF0000] = 0; r = e.run(0.5, rpm=900.0)
    check('show: clutch up: nothing', all(s == 0 and h == 0 for _, s, h, _ in r))
    e = fresh(); e.ram[A['clutch'] - 0xFFFF0000] = 1; r = e.run(0.5, rpm=900.0, brake=0)
    check('show: brake off: nothing', all(s == 0 and h == 0 for _, s, h, _ in r))
    e = fresh(); r = e.run(0.5, rpm=900.0, brake=1, speed=0.5)
    check('show: 0.5 km/h: runs (under 1 km/h)', r[-1][2] == 4)
    e = going(); e.sh.f(SH.RV.TBL['PMAX'], 50.0); r = e.run(0.2, rpm=1500.0, pedal=4.0)
    check('MaxPedal table 50, real pedal 4 %: the show goes on', all(h == 4 for _, _, h, _ in r) and e.state in (2, 3))
    p = e.tick(DT, rpm=1500.0, pedal=10.0)
    check('  real pedal 10 %: over that same call, pedal out = the driver\'s', e.sh.state == 0 and e.state == 0 and p == 10.0, f'{e.sh.state} {p}')
    e = going(); e.sh.f(SH.RV.TBL['PMAX'], 50.0); p = e.tick(DT, fuel=False, rpm=1500.0, pedal=10.0)
    check('  the shift controller on its own: the same', e.sh.state == 0 and p == 10.0, f'{e.sh.state} {p}')
    e = going(); e.sh.f(SH.RV.TBL['PMAX'], float('nan')); r = e.run(0.2, rpm=1500.0, pedal=1.0)
    check('  MaxPedal not a number: 5 % (1 % goes on)', all(h == 4 for _, _, h, _ in r))
    p = e.tick(DT, fuel=False, rpm=1500.0, pedal=6.0); check('    6 %: over', e.sh.state == 0 and p == 6.0)
    e = fresh(); e.rom[SH.VER:SH.VER + 4] = b'\xFF' * 4; r = e.run(0.5, rpm=900.0, speed=0.0)
    check('show: no shift controller in the file: nothing, no request', all(s == 0 for _, s, *_ in r) and e.req == 0)
    for fill in (0x5A, 0x5F, 0xFF, 0x00):
        e = fresh(); e.ram[S - 0xFFFF0000:S_END - 0xFFFF0000] = bytes([fill]) * (S_END - S)
        r = e.run(0.3, every=None, rpm=900.0)
        check(f'{fill:02X} in the memory: no show, the shift controller does nothing', all(s == 0 and h == 0 for _, s, h, _ in r),
              str(r[:3]))
        if fill == MAGIC:                                       # the magic is right but the budget is garbage:
            r = e.run(0.1, rpm=900.0)                           # empty and locked until 3 s are back
            check('  the budget is garbage: locked, no show', e.locked == 1 and all(h == 0 for _, _, h, _ in r))
            e.release(); e.run(15.0, dt=0.02, every=None, rpm=900.0)
        r = e.run(0.1, rpm=900.0); check('  then the button works', r[-1][2] == 4)
    # ---- the shift controller on its own: a request in the memory without flames in the file is never taken
    e = going(); e.rom[VER:VER + 4] = b'\xFF' * 4
    for i in range(30):
        e.ram[FL_REQ - 0xFFFF0000:FL_REQ - 0xFFFF0000 + 4] = struct.pack('>HH', 0x5F5F, 3000)
        e.ram[FL_STAMP - 0xFFFF0000:FL_STAMP - 0xFFFF0000 + 4] = struct.pack('>I', e.t)
        p = e.tick(DT, fuel=False, rpm=1500.0)
    check('shift controller, flames not in the file: a request in its memory does nothing', e.sh.state == 0 and p == 1.0, f'{e.sh.state} {p}')
    e = going()
    e.ram[FL_STAMP - 0xFFFF0000:FL_STAMP - 0xFFFF0000 + 4] = struct.pack('>I', (e.t - 440000) & 0xFFFFFFFF)
    p = e.tick(DT, fuel=False, rpm=1500.0)
    check('  a request older than 0.1 s: over, the real pedal', e.sh.state == 0 and p == 1.0, f'{e.sh.state} {p}')
    # ---- orange fuel: the global multiplier, only in a burst
    lp = 1.0
    e = going(STYLE=1.0)
    if e.lp_fuel: e.ram[LP.S + 5 - 0xFFFF0000] = 0              # launch pops not holding: their extra fuel stays out
    check('orange burst: FFFF745C x 1 / 0.80', e.state == 2 and near(e.fuel(1.0), 1 / 0.80), f'{e.state} {e.fuel(1.0)}')
    check('  and the burst skips (fire 1, skip 1), 25 deg retard', e.skip == 1 and near(e.spark(), 25.0, 1e-3))
    e.put(1, 3); check('  rest: unchanged', near(e.fuel(1.0), 1.0))
    e.put(1, 1); check('  lift-off (state 1): unchanged (the DFCO multiplier does it)', near(e.fuel(1.0), 1.0))
    e.put(1, 2); e.table('OLAM', 0.5); check('  Long orange lambda 0.5: x 1 / 0.70', near(e.fuel(1.0), 1 / 0.70, 1e-3))
    e.table('OLAM', float('nan')); check('  not a number: the default 0.80', near(e.fuel(1.0), 1 / 0.80))
    e.table('DECAT', 0.0); check('  decat 0: unchanged', near(e.fuel(1.0), 1.0)); e.table('DECAT', 1.0)
    e.inputs(rpm=250.0); check('  cranking: unchanged', near(e.fuel(1.0), 1.0)); e.inputs(rpm=1500.0)
    e.ram[S - 0xFFFF0000] = 0; check('  memory lost: unchanged', near(e.fuel(1.0), 1.0))
    e = going(); check('blue burst: FFFF745C unchanged', e.state == 2 and near(e.fuel(1.0), 1.0))
    if e.lp_fuel:
        e = going(STYLE=1.0); e.ram[LP.S + 5 - 0xFFFF0000] = 1; e.inputs(rpm=3000.0)
        x = 1 + f32(e.rom, LP.TBL['FUEL']) / 100
        check('behind launch pops\' extra fuel: both', near(e.fuel(1.0), x / 0.80, 1e-3), f'{e.fuel(1.0)} {x}')
    # ---- PIDs
    e = going(); s = e.request(bytes([1, 0x7A, 0x7B]))
    check('PIDs: 7A state + lock bits (flags above), 7B seconds left + budget left', len(s) == 7 and s[:2] == b'\x41\x7A'
          and s[2] == 2 and s[3] & 3 == 0 and s[3] & 0x50 == 0x50 and s[4] == 0x7B and 80 <= s[5] <= 90
          and abs(s[6] - int(e.budget * 10)) <= 1 and 90 <= s[6] <= 100, s.hex(' '))
    d = decode(s[2:4] + s[5:7])
    check('  decode(): the state, the locks, the seconds', d['state'] == 2 and d['text'] == 'show burst' and not d['locked']
          and not d['budget_out'] and not d['heat_guard_out'] and d['held'] and d['asked'] and not d['over']
          and 8.0 <= d['left'] <= 9.0 and 9.0 <= d['budget'] <= 10.0, str(d))
    check('  decode(): 7A alone', decode(s[2:4]).get('left') is None and decode(bytes([1, 3]))['locked'] and
          decode(bytes([0, 2]))['heat_guard_out'] and decode(bytes([0, 1]))['budget_out'])
    try: decode(b'\x01'); check('  decode(): too short refused', False)
    except ValueError: pass
    check('  ShowClient.status(): both PIDs, nothing armed', ShowClient(e.request).status()['state'] == 2
          and e.b(0x2E) != 0x5A, str(e.b(0x2E)))
    check('  other PIDs are not answered here', e.request(bytes([1, 0x0C, 0x79, 0x7E])) == b'\x41')
    # ---- the app's side
    e = fresh(); cl = ShowClient(e.request)
    h = cl.hold(); r = e.run(0.05, every=None, rpm=1500.0)
    check('ShowClient.hold(): a show starts', h['state'] == 0 and not h['held'] and r[-1][2] == 4, f'{h} {r[-1]}')
    h = cl.hold(); check('  hold() again: held, the shift controller asked', h == {'state': 2, 'held': True, 'over': False, 'asked': True}, str(h))
    h = cl.release(); p = e.tick(DT, rpm=1500.0)
    check('  release(): over at once', h['state'] == 2 and e.sh.state == 0 and e.state == 0 and p == 0.0, f'{h} {e.sh.state}')
    check('  no flames on the ECU: hold() says so, release() gives None', cl.release() is not None and
          ShowClient(lambda q: b'\x41').release() is None)
    try: ShowClient(lambda q: b'\x41').hold(); check('  hold() without flames: an error', False)
    except ValueError as ex: check('  hold() without flames: an error', 'not in the file' in str(ex), str(ex))
    # ---- the live style switch in a show
    e = going(); _chain_on(e); e.request(bytes([1, 0x7A, 0x7A, 0x7D])); e.run(0.02, rpm=1500.0)
    check('live long orange in a show burst: FFFF745C x 1 / 0.80, skips, 25 deg', e.state == 2 and near(e.fuel(1.0), 1 / 0.80)
          and e.skip == 1 and near(e.spark(), 25.0, 1e-3), f'{e.state} {e.fuel(1.0)} {e.skip}')
    _chain_on(e, False); e.run(0.02, rpm=1500.0)
    check('  the per-firing dwell cut not in the file: clean blue', e.state == 2 and near(e.fuel(1.0), 1.0) and e.skip == 0
          and near(e.spark(), 35.0, 1e-3), f'{e.fuel(1.0)} {e.skip}')
    e = going(STYLE=1.0); _chain_on(e); e.request(bytes([1, 0x7A, 0x7D])); e.run(0.02, rpm=1500.0)
    check('  file long orange, live clean blue: FFFF745C unchanged, no skips', near(e.fuel(1.0), 1.0) and e.skip == 0)


def _selftest_budget(rom, A, check):
    """the heat budget: flames' own (10 s in a row, 1 s back per 5 s, again at 3 s) and heat guard's when it is in the
    file. rom: a show file with flames in it"""
    DT, FULL, EARN, RESUME = 0.01, BUDGET['FULL'], BUDGET['EARN'], BUDGET['RESUME']
    near = lambda a, b, t=0.02: abs(a - b) < t
    base = bytearray(rom); HG.remove(base, A)                   # flames' own budget first: heat guard out
    def fresh(r=base, **tables):
        e = ShowEmu(r, A)
        for k, v in {**DEFAULTS, 'DECAT': 1.0, 'SHEN': 1.0, **tables}.items(): e.table(k, v)
        e.run(0.3, every=None, rpm=900.0, pedal=0.0, clutch=0, speed=0.0, brake=0, coolant=85.0)
        return e
    def go(e, t, every=None, **kw):
        """t seconds of ticks -> [(flames state, shift state, pedal out, budget, lock)]"""
        out, n, k = [], max(1, round(t / DT)), max(1, round((every or 1) / DT))
        for i in range(n):
            if every is not None and i % k == 0: e.hold()
            p = e.tick(DT, **kw)
            out.append((e.state, e.sh.state, p, e.budget, e.locked))
        return out
    lift = lambda e, t=2.5: go(e, 0.3, rpm=4000.0, pedal=30.0, clutch=0, brake=0) + go(e, t, rpm=4000.0, pedal=0.0)
    show = lambda e, t: go(e, t, every=0.5, rpm=1500.0, pedal=0.0, clutch=1, brake=1, speed=0.0)
    rest = lambda e, t: go(e, t, rpm=900.0, pedal=0.0, clutch=1, brake=1, speed=0.0)
    e = fresh()
    check('budget: memory lost -> full (10 s), not locked', e.budget == FULL and e.locked == 0, f'{e.budget} {e.locked}')
    # ---- lift-off and show mixed until it runs out
    e = fresh(SBURST=3.0, SREST=2.0, STIME=20.0)
    r = lift(e) + lift(e); e.release(); r += go(e, DT, clutch=1, brake=1) + show(e, 12.0)
    worst, prev_st, prev_b = 0.0, 0, FULL
    for st, _, _, b, _ in r:
        want = prev_b - DT if prev_st in (1, 2) else min(FULL, prev_b + DT / EARN)
        worst = max(worst, abs(b - max(0.0, want))); prev_st, prev_b = st, b
    check('budget: -1 s per s of flames (lift-off or show burst), +1 s per 5 s without', worst < 1e-4, f'{worst}')
    stop = next((i for i, x in enumerate(r) if x[4]), None)
    on = sum(DT for x in r[:stop or 0] if x[0] in (1, 2))
    check('  10 s of flames (and what came back in the gaps): stops', stop is not None and 10.0 <= on <= 12.0
          and r[stop - 1][0] == 2, f'{stop} {on:.2f}')
    if stop is not None:
        st, sh, p, b, lk = r[stop]
        check('  used up: flames off, the shift controller lets go, pedal = the real pedal, in that same call',
              st == 0 and sh == 0 and p == 0.0 and b == 0.0 and lk == 1, str(r[stop]))
        check('  and the rest of that press: nothing', all(x[0] == 0 and x[1] == 0 for x in r[stop:]))
        s = e.request(bytes([1, 0x7A, 0x7B])); d = decode(s[2:4] + s[5:7])
        check('  PIDs: own budget used up (7A bit 0), the budget coming back (7B)', d['budget_out'] and not d['heat_guard_out']
              and d['budget'] < RESUME and abs(d['budget'] - int(e.budget * 10) / 10) < 0.15, f'{s.hex(" ")} {e.budget}')
    e.release(); b0 = e.budget; r = rest(e, 5.0)
    check('budget: 5 s without flames gives 1 s back', near(e.budget - b0, 1.0, 0.005) and e.locked == 1, f'{b0} {e.budget}')
    r = show(e, 0.5); check('  still locked: Show does nothing', all(x[0] == 0 and x[1] == 0 for x in r))
    e.release(); r = lift(e); check('  and lift-off does nothing', all(x[0] == 0 for x in r))
    r = rest(e, 20.0); i = next((i for i, x in enumerate(r) if not x[4]), None)
    check('  allowed again at 3 s, not before', i is not None and r[i][3] >= RESUME and r[i - 1][3] < RESUME and r[i - 1][4] == 1,
          str(r[i - 1:i + 1]) if i else '')
    r = show(e, 0.1); check('  then Show works', r[-1][0] == 2 and r[-1][1] == 4, str(r[-1]))
    e = fresh(); e.put(8, *struct.pack('>f', 0.0)); e.put(3, 1); r = rest(e, 5.0)
    check('from 0: 5 s gives 1 s', near(e.budget, 1.0, 0.005) and e.locked == 1, f'{e.budget}')
    # ---- garbage
    for bad in (float('nan'), -3.0, 1e30, float('inf'), 10.5):
        e = fresh(); e.put(8, *struct.pack('>f', bad)); e.put(3, 0); r = lift(e)
        check(f'budget {bad} in the memory: empty and locked (the safe side), no flames', e.locked == 1 and
              all(x[0] == 0 for x in r) and 0.0 <= e.budget < 1.0, f'{e.budget} {e.locked}')
    e = fresh(); e.ram[S - 0xFFFF0000:S_END - 0xFFFF0000] = bytes([MAGIC]) * (S_END - S); r = rest(e, 0.1)
    check(f'{MAGIC:02X} in all the memory: locked, nothing', e.locked and all(x[0] == 0 and x[1] == 0 for x in r), f'{e.budget}')
    # ---- heat guard in the file: flames count there too, 1 s per s, and its lock stops them
    hs = bytearray(base)
    try: HG.install(hs, A)
    except AssertionError as ex: check('heat guard goes in with flames', False, str(ex)); return
    check('heat guard knows flames are in the file', HG.u32(hs, HG.INST) & 16 and HG.parts_in(hs, A) & 16)
    hg_left = lambda e: e.rf(HG.S + 8)
    hg_set = lambda e, v: e.f(HG.S + 8, v)
    e = fresh(hs, SBURST=1.5, SREST=3.0); hg_set(e, 6.0)
    r = show(e, 1.0)
    check('heat guard: a show burst counts as running', e.ram[HG.S + 2 - 0xFFFF0000] == 16 and r[-1][0] == 2)
    r += show(e, 3.5); n_on = sum(1 for x in r if x[0] in (1, 2))
    check('  its allowance falls 1 s per s of flames', near(hg_left(e), 6.0 - n_on * DT + (len(r) - n_on) * DT / 5, 0.03),
          f'{hg_left(e):.3f} on {n_on * DT:.2f}')
    e.release(); h0 = hg_left(e); r = lift(e); n_on = sum(1 for x in r if x[0] == 1)
    check('  lift-off the same', n_on and near(hg_left(e), h0 - n_on * DT + (len(r) - n_on) * DT / 5, 0.03),
          f'{h0:.2f} {hg_left(e):.3f} {n_on * DT:.2f}')
    e = fresh(hs); rest(e, 0.6); hg_set(e, 0.3); e.put(8, *struct.pack('>f', FULL)); r = show(e, 1.0)   # (clutch down 0.5 s first)
    i = next((i for i, x in enumerate(r) if x[0] == 0 and i), None)
    check('heat guard used up: flames stop within 2 calls, the throttle back to the driver', i is not None and
          e.ram[HG.S + 1 - 0xFFFF0000] == 1 and 0.28 <= i * DT <= 0.33 and r[i][1] == 0 and r[i][2] == 0.0 and e.req == 0,
          f'{i} {r[i] if i else ""}')
    check('  flames\' own budget not locked (heat guard\'s lock only)', e.locked == 2 and e.budget > 9.0, f'{e.locked} {e.budget}')
    s = e.request(bytes([1, 0x7A, 0x7B])); d = decode(s[2:4] + s[5:7])
    check('  PIDs: heat guard used up (7A bit 1), own budget left', d['heat_guard_out'] and not d['budget_out']
          and d['budget'] >= 9.0, s.hex(' '))
    e.release(); r = lift(e); check('  lift-off waits for heat guard too', all(x[0] == 0 for x in r))
    rest(e, 16.0); r = lift(e)
    check('  heat guard allowed again: flames again', e.ram[HG.S + 1 - 0xFFFF0000] == 0 and any(x[0] == 1 for x in r))
    e = fresh(hs); hg_set(e, 5.0); e.put(1, 2)
    for _ in range(100): e.put(1, 2); e.tick(DT, fuel=False, rpm=3000.0, clutch=0, brake=0)
    check('heat guard: flames\' state 2 costs (control)', near(hg_left(e), 4.0, 0.02), f'{hg_left(e)}')
    e.rom[VER:VER + 4] = b'\xFF' * 4; hg_set(e, 5.0)
    for _ in range(100): e.put(1, 2); e.tick(DT, fuel=False, rpm=3000.0, clutch=0, brake=0)
    check('  flames taken out of the file (a stale state in the memory): no cost', near(hg_left(e), 5.2, 0.02), f'{hg_left(e)}')
    e = fresh(); e.ram[HG.S - 0xFFFF0000:HG.S + 12 - 0xFFFF0000] = bytes([0x48, 1, 0, 0xB7, 0, 0, 0, 0, 0, 0, 0, 0])
    r = lift(e); check('heat guard not in the file (its memory says locked): flames run', any(x[0] == 1 for x in r) and not e.locked)
    c = bytearray(hs); HG.remove(c, A); check('heat guard removed: the exact file back', c == base)


class _PopEmu(LP.Emu):
    """launch pops' emulator, but every firing goes in through flames' entry in front of them"""
    def __init__(self, rom, A):
        super().__init__(rom, A)
        self.entry = assemble(A)[1]['SKIP']

    def fire(self, cyl=2):
        c = self.run(self.entry, stop=self.passes | {LP.RI.COIL}, r4=cyl)
        assert c.r[4] == cyl and c.PR == self.RET and not c.tr & set(range(8, 15)) and not c.tf & set(range(9, 16)), (c.tr, c.tf)
        return 'cut' if c.pc == self.RET else 'prev' if c.pc == LP.RI.COIL else 'spark'


def _selftest_pops(rom, A, check):
    """a file with launch pops and flames in front of them: launch pops still hold the launch RPM"""
    alone, front = LP.Emu(rom, A), _PopEmu(rom, A)
    for e in (alone, front):
        for k, v in LP.DEFAULTS.items(): e.table(k, v)
    o = S - 0xFFFF0000
    front.ram[o:o + 2] = bytes([MAGIC, 0])                      # flames' memory good, not running
    t0 = LP.simulate(alone, 3000.0, 3.0, noise=8.0); t1 = LP.simulate(front, 3000.0, 3.0, noise=8.0)
    s = LP.hold_stats(t1)
    check('launch pops behind flames: hold 3000 rpm +- 150', abs(s['mean'] - 3000.0) < 150 and s['lo'] > 2850,
          str({a: round(b) for a, b in s.items()}))
    check('  every firing decided as without flames', t0 == t1)
    front.ram[o:o + 2] = bytes([0, 0])
    check('  flames\' memory lost: the same', LP.simulate(front, 3000.0, 3.0, noise=8.0) == t0)


# ---------------------------------------------------------------- self-test
def selftest(rom, A):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Works on any LFJ1EE file, with or without flames in it."""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    try:
        start = bytes(rom)
        c = bytearray(rom)
        if installed(c, A): remove(c, A)
        on = dict(DEFAULTS, DECAT=1.0, SHEN=1.0 if shift_wanted(c, A) else 0.0)
        if overrun_in(c, A):
            d = bytearray(c)
            try: install(d, A, on); check('overrun crackle in the file: refused', False)
            except AssertionError as ex: check('overrun crackle in the file: refused, says why', 'overrun crackle' in str(ex), str(ex))
            check('  and the file is not changed', d == c)
            import patchrm
            patchrm.remove_overrun(c, A)
        else:
            d = bytearray(c); d[A['dfco_lit']:A['dfco_lit'] + 4] = struct.pack('>I', OV.CODE)
            e = bytearray(d)
            try: install(e, A, on); check('overrun crackle in the file: refused', False)
            except AssertionError as ex: check('overrun crackle in the file: refused, says why', 'overrun crackle' in str(ex), str(ex))
            check('  and the file is not changed', d == e)
        plain = bytes(c)
        lits = [i for i, (v,) in enumerate(struct.iter_unpack('>I', plain)) if S <= v < S_END and not AREA <= 4 * i < AREA_END
                and not (SH.AREA <= 4 * i < SH.AREA_END and v in (FL_REQ, FL_REQ + 2, FL_STAMP))    # (the shift controller reads the request,
                and not (HG.AREA <= 4 * i < HG.AREA_END and v == S)]                               #  heat guard the state)
        check('nothing else in the file points into its RAM', not lits, [hex(4 * i) for i in lits[:4]])
        # ---- round trip, as NC Patcher does it: the per-firing dwell cut out around it, then back in
        def put(r, vals, **kw):
            had = CC.unchain(r, A)
            try: return install(r, A, vals, **({'chain': True} if had else {}), **kw)
            finally:
                if had: CC.chain(r, A)
        def take(r):
            had = CC.unchain(r, A)
            try: return remove(r, A)
            finally:
                if had: CC.chain(r, A)
        u = bytearray(plain); chained = CC.unchain(u, A); hook = _chain_site(u, A)
        orange = dict(on, STYLE=1.0)
        put(c, orange if hook and (chained or chain_wanted(plain, A)) else on)
        check('installed', installed(c, A) and u32(c, VER) == VERSION)
        r32 = lambda v: struct.unpack('>f', struct.pack('>f', v))[0]
        want = orange if f32(c, TBL['STYLE']) == 1.0 else on
        check('tables written', read_tables(c) == {k: r32(v) for k, v in want.items()}, str(read_tables(c)))
        code, L = assemble(A)
        check('code written', bytes(c[CODE:CODE + len(code)]) == code)
        dl, sl, site = A['dfco_lit'], OV.spark2_lit(A), A['spark2_site']
        check('DFCO task literal hooked, the old one kept', u32(c, dl) == L['FUEL'] and u32(c, PREV_DFCO) == u32(plain, dl)
              == A['dfco_routine'], f'{u32(c, dl):X} {u32(c, PREV_DFCO):X}')
        check('spark-sum literal and site hooked, the old one kept', u32(c, sl) == L['SPK'] and u32(c, PREV_SPARK) ==
              u32(plain, sl) == A['spark2_term'] and bytes(c[site:site + 8]) == OV.spark2_hook(A))
        hooked = set(range(dl, dl + 4)) | set(range(sl, sl + 4)) | set(range(site, site + 8))
        if hook:
            at = CC.org(A) + CC._LIT['chain'] if chained and hook == LP.RI.coil_addrs(A)[1] else hook
            check('cut chain hooked in front of what was there, the old one kept', u32(c, at) == L['SKIP'] and
                  u32(c, HOOK) == hook and u32(c, PREV_CHAIN) == u32(u, hook) and u32(u, hook) in (
                      LP.RI.COIL, LP.assemble(A)[1]['POP'] if LP.installed(u, A) else LP.RI.COIL),
                  f'{at:X} {u32(c, at):X} {u32(c, PREV_CHAIN):X}')
            hooked |= set(range(at, at + 4))
        else:
            check('no COP coil hook in the file: the chain slots stay empty', u32(c, HOOK) == u32(c, PREV_CHAIN) == 0xFFFFFFFF)
        sites = OB.find_sites(plain)
        if sites and u32(plain, sites[0]) == OB.CODE:
            check('PIDs hooked in front of what was there', c[OB.ORIG_SUP:OB.ORIG_SUP + 8] == struct.pack('>2I', L['SUP'], L['DATA'])
                  and c[PREV_SUP:PREV_SUP + 8] == plain[OB.ORIG_SUP:OB.ORIG_SUP + 8])
            hooked |= set(range(OB.ORIG_SUP, OB.ORIG_SUP + 8))
        else:
            check('no OBD live data: the PID slots stay empty', u32(c, PREV_SUP) == u32(c, PREV_DATA) == 0xFFFFFFFF)
        lpf = LP.assemble(A)[1]['FUEL'] if LP.installed(plain, A) else None
        fl_, ff_ = LP.fuel(A)
        check('fuel loop hooked behind what was there (launch pops\' extra fuel or the factory)', u32(c, fl_) == L['FUEL2']
              and u32(c, PREV_FUEL) == u32(plain, fl_) in (ff_, lpf), f'{u32(c, PREV_FUEL):X}')
        hooked |= set(range(fl_, fl_ + 4))
        check('only its own area and the hooks changed', all(c[i] == plain[i] for i in range(len(c))
                                                              if not AREA <= i < AREA_END and i not in hooked))
        check('not taken for the overrun crackle', not overrun_in(c, A))
        _selftest_liftoff(bytes(c), A, check)
        _selftest_skip(bytes(c), A, check)
        _selftest_live(bytes(c), A, check)
        if hook and LP.installed(c, A): _selftest_pops(bytes(c), A, check)
        again = bytearray(c); put(again, want); check('installing again changes nothing', again == c)
        if chained:
            d = bytearray(c)
            check('removed straight from the finished file (per-firing cut left in): the exact file back',
                  remove(d, A) and bytes(d) == plain, [hex(i) for i in range(len(d)) if d[i] != plain[i]][:4])
        check('removed', take(c) and not installed(c, A))
        check('removal gives back the exact file', bytes(c) == plain)
        check('removing again: nothing to do', not take(c) and bytes(c) == plain)
        # ---- long orange needs the per-firing dwell cut (it is what skips the firings)
        if not chained and not chain_wanted(plain, A):
            d = bytearray(plain)
            try: install(d, A, orange); check('long orange without the per-firing cut: refused', False)
            except AssertionError as ex: check('long orange without the per-firing cut: refused, says why',
                                               str(ex) == ('Long orange needs the cut method Per-firing dwell' if igncut_in(plain, A)
                                                           else 'Long orange needs the ignition cut with the cut method Per-firing dwell'),
                                               str(ex))
            check('  the file is not changed', bytes(d) == plain)
            if hook:
                install(d, A, orange, chain=True)
                check('  with the per-firing cut on its way: goes in, hooked', read_tables(d)['STYLE'] == 1.0
                      and u32(d, hook) == L['SKIP'])
                check('  and comes out to the exact file', remove(d, A) and bytes(d) == plain)
            else:
                try: install(d, A, orange, chain=True); check('long orange, no COP coil hook: refused', False)
                except AssertionError as ex: check('long orange, no COP coil hook: refused, says why',
                                                   'Per-firing dwell' in str(ex), str(ex))
        if hook and LP.installed(u, A):                         # the same file without launch pops: straight in front
            d = bytearray(u); LP.remove(d, A); lp_out = bytes(d)
            install(d, A, orange, chain=True)
            check('without launch pops: in front of the coil hook', u32(d, PREV_CHAIN) == LP.RI.COIL
                  and u32(d, u32(d, HOOK)) == L['SKIP'])
            _selftest_skip(bytes(d), A, check)
            check('  removed: the exact file back', remove(d, A) and bytes(d) == lp_out)
        # ---- standing flames: the shift controller holds the revs
        if not shift_wanted(plain, A):
            d = bytearray(plain); n = install(d, A, dict(on, SHEN=1.0))
            check('show mode without the shift controller: goes in with show mode off, says why', installed(d, A)
                  and read_tables(d)['SHEN'] == 0.0 and 'Standing flames left off: they need rev-match and the shift controller'
                  in n, str(n))
            check('  lift-off still on', read_tables(d)['LEN'] == 1.0)
            check('  and comes out to the exact file', remove(d, A) and bytes(d) == plain)
            install(d, A, dict(on, SHEN=1.0), shift=True)
            check('  with the shift controller on its way: goes in', read_tables(d)['SHEN'] == 1.0)
            e = Emu(d, A)
            for k, v in dict(on, SHEN=1.0).items(): e.table(k, v)
            e.inputs(rpm=900.0, pedal=0.0, clutch=1, speed=0.0, brake=1, coolant=85.0)
            for i in range(50):
                if i % 20 == 0: e.request(bytes([1, 0x7A, 0x7C]))
                e.call()
            check('  but while it is not in the file: no show, no request', e.state == 0 and e.req == 0, f'{e.state} {e.req:X}')
            check('  and comes out to the exact file', remove(d, A) and bytes(d) == plain)
        try: s = _show_file(plain, A)
        except Exception as ex: s = None; check('a test file with the shift controller', False, str(ex))
        if s is not None:
            s0 = bytes(s); put(s, dict(on, SHEN=1.0))
            check('show file: in, show on', installed(s, A) and read_tables(s)['SHEN'] == 1.0)
            _selftest_show(bytes(s), A, check)
            _selftest_budget(bytes(s), A, check)
            check('  removed: the exact file back', take(s) and bytes(s) == s0)
        # ---- refusals
        for what, v in (('no catalyst ticked (0)', 0.0), ('decat box missing', None)):
            d = bytearray(plain)
            try: install(d, A, dict(DEFAULTS, DECAT=v) if v is not None else dict(DEFAULTS)); check(f'{what}: refused', False)
            except AssertionError as ex: check(f'{what}: refused, says why', 'no catalyst' in str(ex), str(ex))
            check(f'  {what}: the file is not changed', bytes(d) == plain)
        d = bytearray(plain); install(d, A, on); keep = bytes(d)
        try: install(d, A, dict(on, DECAT=0.0)); check('flames in the file, decat untick: refused', False)
        except AssertionError: check('flames in the file, decat untick: the file is not changed', bytes(d) == keep)
        # ---- tables: FF or out of range read as the default, values clamped on the way in
        d = bytearray(plain); install(d, A, on)
        for k, a in TBL.items(): d[a:a + 4] = b'\xFF' * 4
        check('FF tables read as their defaults', read_tables(d) == DEFAULTS, str(read_tables(d)))
        check('  so an FF decat table reads as "has a catalyst"', read_tables(d)['DECAT'] == 0.0)
        for k, a in TBL.items(): d[a:a + 4] = struct.pack('>f', LIMITS[k][1] * 10 + 100)
        check('out-of-range tables read as their defaults', read_tables(d) == DEFAULTS)
        d = bytearray(plain); install(d, A, dict(on, OLAM=0.5, BRET=60.0, SRPM=6000.0, SREST=0.0, OSKIP=9.0))
        t = read_tables(d)
        check('values past the limits are clamped', (t['OLAM'], t['BRET'], t['SRPM'], t['SREST'], t['OSKIP']) == (
            r32(0.70), 45.0, 4000.0, 2.0, 3.0), str(t))
        put(d, {'LDUR': 3.0}); t = read_tables(d)
        check('a new setting keeps the others', t['LDUR'] == 3.0 and t['BRET'] == 45.0 and t['DECAT'] == 1.0)
        # ---- the settings form
        for form, word in (({'OLAM': '0.5'}, '0.70'), ({'BRET': '50'}, '45'), ({'SRPM': '4500'}, '4000'),
                           ({'OSKIP': '1.5'}, 'whole'), ({'LDUR': 'x'}, 'number'), ({'STYLE': 'green'}, 'blue')):
            try: check_form(form); check(f'form {form}: refused', False)
            except ValueError as ex: check(f'form {form}: refused, says {word!r}', word in str(ex), str(ex))
        check('form: numbers back', check_form({'OLAM': '0,85', 'STYLE': 'orange', 'DECAT': True, 'SRPM': 3500})
              == {'OLAM': 0.85, 'STYLE': 1.0, 'DECAT': 1.0, 'SRPM': 3500.0})
        check('the file given is never changed', bytes(rom) == start)
    except Exception as ex:
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex}')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- NC Flash tables
CAT = 'Exhaust - Flames'
_NCF = {  # key: (table name, units, format, step)
    'DECAT': ('No Catalyst (1 = full decat; 0 = nothing runs)', 'on / off', '%0.0f', 1),
    'STYLE': ('Style (0 = clean blue, 1 = long orange)', 'style', '%0.0f', 1),
    'LEN': ('Lift-off Flames On', 'on / off', '%0.0f', 1), 'LDUR': ('Lift-off Duration', 's', '%0.1f', 0.1),
    'LRMIN': ('Lift-off From RPM', 'rpm', '%0.0f', 50), 'LRMAX': ('Lift-off Up To RPM', 'rpm', '%0.0f', 50),
    'ARM': ('Arm Above Pedal', '% pedal', '%0.0f', 1), 'CLOSED': ('Closed Throttle Below Pedal', '% pedal', '%0.1f', 0.5),
    'TMIN': ('Coolant At Least', 'C', '%0.0f', 1), 'BLAM': ('Clean Blue Lambda', 'lambda', '%0.2f', 0.01),
    'BRET': ('Clean Blue Extra Retard', 'deg', '%0.0f', 1), 'OLAM': ('Long Orange Lambda', 'lambda', '%0.2f', 0.01),
    'ORET': ('Long Orange Extra Retard', 'deg', '%0.0f', 1), 'OSKIP': ('Long Orange Skipped Firings', 'firings', '%0.0f', 1),
    'SHEN': ('Show Mode On', 'on / off', '%0.0f', 1), 'SRPM': ('Show RPM', 'rpm', '%0.0f', 50),
    'SBURST': ('Show Burst', 's', '%0.1f', 0.1), 'SREST': ('Show Rest', 's', '%0.1f', 0.1),
    'STIME': ('Show Time a Press', 's', '%0.0f', 1)}
assert set(_NCF) == set(TBL)
SCALINGS = ''.join(f'<scaling name="flm_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="{f}" min="{LIMITS[k][0]:g}" '
                   f'max="{LIMITS[k][1]:g}" inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (_, u, f, i) in _NCF.items())
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Flames - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="flm_{k.lower()}"/>\n' for k, (n, _, _, _) in _NCF.items())


# ---------------------------------------------------------------- core
_CORE_ST = None
BOTH = "Flames and the overrun crackle can't be used together"


def attach_core():
    """wrap core.patch / state / emulate / defs_source. Attach after launch pops and the shift controller (flames chain
    in front of launch pops' hooks and ask what the shift controller put in), BEFORE heat guard (it counts flames only if
    it goes in after them) and the per-firing dwell cut. st['want']: None = keep what the file has, dict = these
    settings, False = take it out. st['strict'] True: a refused install raises ValueError instead of a note (the save
    stops, nothing is written).
    In a file it is flames or the overrun crackle: flames wanted -> the core gets overrun=None (both asked for in one
    save: ValueError BOTH), then flames go in on a copy with the crackle taken out; if install refuses (decat not ticked,
    long orange without the per-firing cut, ...) the file stays as a save without flames, crackle and all, with a note.
    Flames not wanted -> they come out and the crackle goes in only if the caller asks for it."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    assert HG._CORE_ST is None and CC._CORE_ST is None, 'flames must attach before heat guard and the per-firing dwell cut'
    core = _core
    LP.attach_core(); SH.attach_core()                          # inside flames
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        ov = a[2] if len(a) > 2 else kw.get('overrun')          # (core.patch: rom, A, igncut, revmatch, overrun, ...)
        had = read_tables(rom) if installed(rom, A) else None
        want = st['want'] if st['want'] is not None else (had if had else False)
        pre = []
        if want is not False and not supported(A):
            pre.append('flames not added: not ported to this calibration'); want = False
        if want is not False and ov is not None and getattr(core, 'OV_ON', True): raise ValueError(BOTH)   # (crackle withdrawn: never)
        remove(rom, A)
        notes = pre + _patch(rom, A, *a, **kw)                  # (flames wanted: overrun is None, a crackle stays as it is)
        if want is not False:
            import patchrm
            c = bytearray(rom)                                  # tried on a copy: refused (decat not ticked, long orange
            gone = patchrm.remove_overrun(c, A)                 # without the per-firing cut...) -> the file stays exactly as
            try:                                                # a save without flames, the crackle kept
                n = install(c, A, {**(had or {}), **want})
            except AssertionError as ex:
                if st.get('strict'): raise ValueError(f'Flames not added: {ex}')    # (the PC app: nothing saved)
                notes.append(f'flames not added: {ex}' + (' (the overrun crackle kept)' if gone else ''))
            else:
                rom[:] = c
                notes += (['overrun crackle removed (flames replace it)'] if gone else []) + n
        elif had: notes.append('flames removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['flames'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)          # (launch pops' and the shift controller's own tests
        if installed(rom, A): res['flames'] = selftest(rom, A)  #  see their hooks without flames in front)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_flames.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- exhaust flames -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('flames', [CAT])
    return st


# ---------------------------------------------------------------- NC Patcher: the Live card
def status_text(s, err=None, holding=False):
    """one line for the Live card from decode()'s dict (or the hold reply merged into it)"""
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    left, bud = s.get('left'), s.get('budget')
    tail = f' Heat allowance {bud:.1f} s left.' if bud is not None else ''
    if s.get('heat_guard_out'): return 'Heat guard used up: flames wait. Drive normally to cool the exhaust.'
    if s.get('budget_out'):
        return 'Heat allowance used up: flames wait until 3 s are back.' + (f' ({bud:.1f} s now)' if bud is not None else '')
    secs = f': {left:.1f} s left' if left is not None else ''
    if s['state'] == 1: return f'Lift-off flames{secs}.' + tail
    if s['state'] in (2, 3): return f'Show {"burst" if s["state"] == 2 else "rest"}{secs} of this show.' + tail
    if s.get('over'): return 'Show over for this press: let go and press again.' + tail
    if holding: return ('Holding: waiting for car stopped, in neutral, clutch down (0.5 s) and brake on, foot off the pedal.'
                        + tail)
    return 'Ready.' + tail


def live_text(s):
    """the live switches' line on the Live card"""
    style = 'Long orange' if s['orange'] else 'Clean blue'
    lift = 'lift-off flames on' if s['lift'] else 'lift-off flames off'
    if s['live_style'] is None and s['live_lift'] is None: how = ' (the file\'s settings)'
    else: how = ' (switched here)' if s['live_style'] is not None and s['live_lift'] is not None else ' (partly switched here)'
    out = f'{style}, {lift}{how}.'
    if s['live_style'] == 'orange refused': out += ' Long orange needs the cut method "Per-firing dwell" in the file: clean blue.'
    return out


class FlameCard:
    """the Flames card on the Live switches tab: state, seconds left and heat allowance (7A + 7B, read with the tab's
    other switches), and the hold-to-run Show button. ShowClient.hold() goes at once and every HOLD_EVERY s while the
    mouse button is down; release() on let-go, the pointer leaving the button, the window losing focus or being
    minimised, a disconnect, and any error. It never holds without a live press: a stuck hold would start a show at the
    next standing stop. One sender thread sends them in order, so a release is never overtaken by a hold.
    Below it the live switches (7D, no reflash): style clean blue / long orange (only offered with the per-firing dwell
    cut in the file), lift-off flames on / off, and "Use the file" (both back to the saved settings); lit from what is
    in effect."""
    HOLD_EVERY = 0.8
    IDLE_TEXT = 'HOLD FOR SHOW'

    def __init__(self, live):
        import queue, threading
        from tkinter import ttk
        self.live, self.app = live, live.app
        self.state, self.err, self.holding, self._job, self._busy = None, None, False, None, False
        make, sub = live.add_card('Flames', button=False)
        self.button = b = make(self.IDLE_TEXT, 16); b.pack(side='right')
        b.bind('<ButtonPress-1>', self.on_press); b.bind('<ButtonRelease-1>', self.on_release); b.bind('<Leave>', self.on_leave)
        self.app.bind('<FocusOut>', self.on_focus_out, add='+'); self.app.bind('<Unmap>', self.on_unmap, add='+')
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel'); self.text.pack(anchor='w')
        row = ttk.Frame(sub, style='Live.TFrame'); row.pack(anchor='w', pady=(live.T.px(4), 0))
        self.sw = {}
        for i, (k, txt) in enumerate((('blue', 'Clean blue'), ('orange', 'Long orange'), ('lift on', 'Lift-off on'),
                                      ('lift off', 'Lift-off off'), ('file', 'Use the file'))):
            if i in (0, 2): ttk.Label(row, text='Style' if i == 0 else 'Lift-off flames', style='Live.TLabel').pack(
                side='left', padx=(live.T.px(12) if i else 0, live.T.px(6)))
            b = ttk.Button(row, text=txt, style='Live.TButton', command=lambda k=k: self.switch(k))
            b.pack(side='left', padx=(live.T.px(12) if k == 'file' else 0, live.T.px(4))); b.state(['disabled']); self.sw[k] = b
        self.row = row
        self.sw_text = ttk.Label(sub, text='', style='Live.TLabel'); self.sw_text.pack(anchor='w')
        ttk.Label(sub, text='Standing flames: car stopped, in NEUTRAL, clutch down and brake on, foot off the pedal, then hold '
                            'the button (at most the show time a press). It ends if the revs drop (a clutch that bites). The '
                            'style and lift-off switched here are kept until a battery disconnect or a flash; "Use the file" '
                            'goes back to the settings saved in the file.',
                  style='Live.TLabel', wraplength=live.T.px(700)).pack(anchor='w')
        self.q = queue.Queue(); threading.Thread(target=self._sender, daemon=True).start()
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = ShowClient(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def switch(self, cmd):
        """a live switch (CMDS), read back from the ECU"""
        pt = self.app.pt
        if not self.state or pt is None: return
        cl = ShowClient(pt.request, getattr(self.app, 'lock', None))
        fn = {'blue': lambda: cl.set_style('blue'), 'orange': lambda: cl.set_style('orange'), 'lift on': lambda: cl.set_lift(True),
              'lift off': lambda: cl.set_lift(False), 'file': cl.use_file}[cmd]

        def done(st, err):
            if err: self.err = str(err)
            elif st: self.state, self.err = dict(st), None
            self.show()
        self.app.work(fn, done=done)

    def _sender(self):                                          # worker thread: the hold / release requests, in order
        while True:
            what, pt = self.q.get()
            if what == 'hold' and not self.holding:             # let go while it waited: never a hold after the release
                self._busy = False; continue
            try:
                cl = ShowClient(pt.request, getattr(self.app, 'lock', None))
                s = cl.hold() if what == 'hold' else cl.release()
                if what == 'hold': self.app.ui(self._held, s, None)
            except Exception as e:
                if what == 'hold': self.app.ui(self._held, None, e)
            finally:
                if what == 'hold': self._busy = False

    def _ready(self):
        return self.app.pt is not None and self.state is not None and str(self.button.cget('state')) != 'disabled'

    def _send_hold(self):
        pt = self.app.pt
        if pt is None: self.let_go(); return
        if self._busy: return                                   # the last one is still going: no pile-up
        self._busy = True; self.q.put(('hold', pt))

    def on_press(self, e=None):
        if self.holding or not self._ready(): return
        self.holding, self.err = True, None
        self._send_hold(); self.show()
        if self.holding: self._job = self.app.after(int(self.HOLD_EVERY * 1000), self._tick)

    def _tick(self):
        self._job = None
        if not self.holding: return
        if self.app.pt is None: self.let_go(); return
        self._send_hold()
        if self.holding: self._job = self.app.after(int(self.HOLD_EVERY * 1000), self._tick)

    def let_go(self, e=None):
        if not self.holding: return
        self.holding = False
        if self._job is not None:
            try: self.app.after_cancel(self._job)
            except Exception: pass
            self._job = None
        pt = self.app.pt
        if pt is not None: self.q.put(('release', pt))
        self.show()

    on_release = on_leave = let_go

    def on_focus_out(self, e=None):
        if self.holding: self.app.after(60, self._focus_check)  # (focus moving inside the window: still ours)

    def _focus_check(self):
        try: f = self.app.focus_displayof()
        except Exception: f = None
        if f is None: self.let_go()

    def on_unmap(self, e=None):
        if self.holding and getattr(e, 'widget', None) in (self.app, self.live.frame, self.button): self.let_go()

    def _held(self, s, err):
        if err is not None:
            self.state, self.err = None, str(err); self.let_go(); self.show(); return
        if self.state and s['state'] != self.state.get('state'): self.state = dict(self.state, left=None)
        self.state = dict(self.state or {}, **s)
        self.show()

    def show(self):
        on = self.app.pt is not None
        if not on and self.holding: self.let_go(); return
        s = self.state if on else None
        if not s: self.live._paint(self.button, None, 'Not in this file' if on and not self.err else 'Not connected' if not on else 'ERROR')
        elif self.holding:
            self.live._paint(self.button, 'wait' if s.get('over') else 'on', 'LET GO' if s.get('over') else 'SHOWING')
        else: self.live._paint(self.button, 'off', self.IDLE_TEXT)
        T = self.live.T
        self.text.config(text=status_text(s, self.err, self.holding) if on else 'Not connected',
                         foreground=T.ERR if on and (self.err or (s or {}).get('locked')) else T.TEXT2)
        have = bool(s) and s.get('orange') is not None
        lit = {'blue': have and not s['orange'], 'orange': have and s['orange'], 'lift on': have and s['lift'],
               'lift off': have and not s['lift'], 'file': have and s['live_style'] is None and s['live_lift'] is None}
        for k, b in self.sw.items():
            b.state(['!disabled'] if have and (k != 'orange' or s['orange_ok']) else ['disabled'])
            b.config(style='Accent.TButton' if lit[k] else 'Live.TButton')
        self.sw_text.config(text=live_text(s) if have else '')
        if s:                                                   # what this file can't do isn't shown
            if have: self.row.pack(anchor='w', pady=(T.px(4), 0), after=self.text)
            else: self.row.pack_forget()
            if s['orange_ok']: self.sw['orange'].pack(side='left', padx=(0, T.px(4)), after=self.sw['blue'])
            else: self.sw['orange'].pack_forget()


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.flames = FlameCard(app.live)


# ---------------------------------------------------------------- NC Patcher: the patch tab
SHOW_NEEDS = 'Needs rev-match and the shift controller'
_TIPS = {'LDUR': 'seconds of flames a lift-off', 'ARM': 'press past this first', 'CLOSED': 'counts as lifted off',
         'BLAM': '1.00 = no extra fuel', 'OLAM': 'lower = richer', 'OSKIP': 'sparks skipped after each one fired',
         'SRPM': 'revs held while standing', 'SBURST': 'flames on', 'SREST': 'flames off between bursts',
         'STIME': 'then let go and press again'}
HINT = ('Lift-off: press the pedal past "Arm above pedal", then lift off: flames for the set time, once a lift. Standing: '
        'car stopped, in neutral, clutch down and brake on, hold the Show button on the Live switches tab: the revs are held at Show RPM '
        'and it flames in bursts. Clean blue: lambda 1.00 and late spark, no misfires. Long orange: richer and skips sparks; '
        'needs the cut method "Per-firing dwell". The Show button needs OBD live data in the file. At most 10 s of flames '
        'in a row (then a rest), and hard limits in the ECU code. Only for a car with no catalytic converter.')


def attach(app):
    """the Flames folder on the patch tab (top level, after the overrun crackle). Attach after shiftctl.attach and
    before heatguard.attach (attach_core checks it)"""
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'overrun' not in app.sections: return
    app.fl_on, app.fl_decat = tk.BooleanVar(value=False), tk.BooleanVar(value=False)
    app.fl_style, app.fl_len, app.fl_show = tk.StringVar(value=STYLES[0]), tk.BooleanVar(value=True), tk.BooleanVar(value=True)
    entries = ('LDUR', 'LRMIN', 'LRMAX', 'ARM', 'CLOSED', 'TMIN', 'BLAM', 'BRET', 'OLAM', 'ORET', 'OSKIP', 'SRPM', 'SBURST', 'SREST', 'STIME')
    app.fl_vars = {k: tk.StringVar(value=_fmt(k, DEFAULTS[k])) for k in entries}
    sec = app.make_section('flames', 'Exhaust flames - only for a car with no catalytic converter (full decat)', app.fl_on,
                           check_text='On')
    ov = app.sections['overrun']
    near = ov if ov.winfo_manager() else app.sections['revmatch']                      # after the overrun crackle, or rev-match while that is hidden
    if near.master is sec.master: sec.pack_configure(after=near)                    # (when they are in the same patch)
    fr = sec.content
    app.fl_decat_chk = ttk.Checkbutton(fr, text=NAMES['DECAT'], variable=app.fl_decat)
    app.fl_decat_chk.grid(row=0, column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    app.fl_widgets, app.fl_show_widgets, app.fl_style_rb = [], [], {}
    r = [1]

    def head(text):
        ttk.Label(fr, text=text).grid(row=r[0], column=0, columnspan=3, sticky='w', padx=4, pady=(6, 0)); r[0] += 1

    def entry(k, show=False):
        lo, hi = LIMITS[k]
        ttk.Label(fr, text=NAMES[k]).grid(row=r[0], column=0, sticky='w', padx=(16, 4))
        e = ttk.Entry(fr, textvariable=app.fl_vars[k], width=7); e.grid(row=r[0], column=1, sticky='w')
        tip = f'{_fmt(k, lo)}-{_fmt(k, hi)}' + (f', {_TIPS[k]}' if k in _TIPS else '')
        ttk.Label(fr, text=tip, style='Hint.TLabel').grid(row=r[0], column=2, sticky='w', padx=4)
        app.fl_widgets.append(e)
        if show: app.fl_show_widgets.append(e)
        r[0] += 1

    sf = ttk.Frame(fr); sf.grid(row=r[0], column=0, columnspan=3, sticky='w', padx=4, pady=(2, 0)); r[0] += 1
    ttk.Label(sf, text='Style').pack(side='left', padx=(0, 8))
    for k, txt in zip(STYLES, ('Clean blue', 'Long orange')):
        rb = ttk.Radiobutton(sf, text=txt, value=k, variable=app.fl_style); rb.pack(side='left', padx=(0, 10))
        app.fl_style_rb[k] = rb; app.fl_widgets.append(rb)
    ttk.Label(sf, text='long orange needs the cut method "Per-firing dwell"', style='Hint.TLabel').pack(side='left')
    head('Lift-off')
    c = ttk.Checkbutton(fr, text=NAMES['LEN'], variable=app.fl_len); c.grid(row=r[0], column=0, columnspan=3, sticky='w', padx=(16, 4))
    app.fl_widgets.append(c); r[0] += 1
    for k in ('LDUR', 'LRMIN', 'LRMAX', 'ARM', 'CLOSED', 'TMIN'): entry(k)
    head('Clean blue')
    for k in ('BLAM', 'BRET'): entry(k)
    head('Long orange')
    for k in ('OLAM', 'ORET', 'OSKIP'): entry(k)
    head('Standing flames (the Show button)')
    c = ttk.Checkbutton(fr, text=NAMES['SHEN'], variable=app.fl_show); c.grid(row=r[0], column=0, sticky='w', padx=(16, 4))
    app.fl_widgets.append(c); app.fl_show_widgets.append(c)
    app.fl_show_note = ttk.Label(fr, text=SHOW_NEEDS, style='Hint.TLabel')
    app.fl_show_note.grid(row=r[0], column=1, columnspan=2, sticky='w', padx=4); r[0] += 1
    for k in ('SRPM', 'SBURST', 'SREST', 'STIME'): entry(k, show=True)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=700).grid(row=r[0], column=0, columnspan=3, sticky='w', padx=4, pady=(4, 4))

    def refresh(*_):
        ok, rv = app.fl_decat.get(), app.rv_on.get()
        if not ok and app.fl_on.get(): app.fl_on.set(False)     # no catalyst not ticked: never flames
        if sec.chk is not None: sec.chk.state(['!disabled'] if ok else ['disabled'])
        for w in app.fl_widgets: w.state(['!disabled'] if ok and (rv or w not in app.fl_show_widgets) else ['disabled'])
        if rv: app.fl_show_note.grid_remove()
        else: app.fl_show_note.grid()
    app.fl_decat.trace_add('write', refresh); app.rv_on.trace_add('write', refresh)
    refresh()
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('flames')
        if app.A and not supported(app.A): v = None
        d = v or DEFAULTS
        for k, var in app.fl_vars.items(): var.set(_fmt(k, d[k]))
        app.fl_style.set(STYLES[int(d['STYLE'] > 0.5)]); app.fl_len.set(d['LEN'] > 0.5); app.fl_show.set(d['SHEN'] > 0.5)
        decat = bool(v) and v['DECAT'] == 1.0
        app.fl_decat.set(decat); app.fl_on.set(decat)
        refresh()

    def form():
        """the settings as tables, or ValueError: anything install() would refuse is refused here first"""
        if not app.fl_decat.get(): raise ValueError(NO_DECAT[:1].upper() + NO_DECAT[1:] + '.')
        if app.fl_style.get() == STYLES[1]:
            if not app.ig_on.get(): raise ValueError(ORANGE_IGN + '.')
            if hasattr(app, 'cut_method') and app.cut_method.get() != 'chain': raise ValueError(ORANGE_CUT + '.')
        d = check_form({**{k: v.get() for k, v in app.fl_vars.items()}, 'DECAT': 1.0, 'STYLE': app.fl_style.get(),
                        'LEN': 1.0 if app.fl_len.get() else 0.0,
                        'SHEN': 1.0 if app.fl_show.get() and app.rv_on.get() else 0.0})     # no rev-match: show mode 0
        if d['LRMIN'] >= d['LRMAX']: raise ValueError(f'Flames: "{NAMES["LRMIN"]}" must be below "{NAMES["LRMAX"]}"')
        if d['CLOSED'] >= d['ARM']: raise ValueError(f'Flames: "{NAMES["CLOSED"]}" must be below "{NAMES["ARM"]}"')
        return d

    def save_patched():
        want = False
        if app.fl_on.get() and app.A and supported(app.A):
            try:
                want = form()
            except ValueError as e:
                messagebox.showerror('NC Patcher', str(e)); return
        st['want'], st['strict'] = want, want is not False      # strict: a refusal stops the save, never a silent drop
        try:
            _save()
        finally:
            st['want'], st['strict'] = None, False

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
