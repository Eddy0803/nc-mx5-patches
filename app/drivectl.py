"""Drive control (goes in with the shift controller; LFJ1EE and every calibration ported for the
Ford-derived extras, the addresses below are LFJ1EE's).

Pedal smoothing, Mazda's own from the 2010 on cars (pedalsm.py; not on calibrations whose factory software has it), and these
from the Ford Fiesta ST's Bosch MG1 (N1B1-14C204-EC), with Ford's own numbers where it has them:

  Fuel-cut return  coasting with the fuel cut, then the fuel comes back: the spark starts FRMAX degrees late and comes back
                   over FRT seconds, so the torque arrives as a ramp, not a step. Less in the higher gears (FRG), not with
                   the accelerator past FRPED, the clutch down, or in a shift.
  Burble           Ford's (cVcDtcTc_*Burble*), in place of the overrun crackle: armed over ARMR rpm with the pedal
                   over ARMP % (by mode: Normal 7000 / 90, Sport 2000 / 30, Track 3000 / 30). A fast lift (pedal rate
                   under BRATE = -50 %/s) down to under BSTART = 5 % starts it: fuel stays on at lambda LAM (0.92 up
                   to 3500 rpm, 1.0 from 4000) and the spark goes to the torque ratio CLS / CLN (Sport and Track 0.01,
                   Normal 0.4 up to 1500 rpm -> 0.01 at 3000), ramped in at TRDN and out at TRUP per second, for at most
                   MAXT (0.5 s up to 4000 rpm, falling to 0.25 s at 6000). Then the factory fuel cut. Not under BMIN
                   rpm, under BECT coolant, or while the shift controller blips or catches a stall (its upshift hold
                   may burble, as Ford's upshifts do). The spark aims at an absolute target, as Ford's: torque ratio
                   0.01 = BTGT degrees before TDC (default -20, Ford's lowest spark). Between: retard = (spark without us - BTGT) x 1.91 u / (1 + 0.9 u),
                   u = 1 - ratio (the torque reserve's curve). 'Spark without us' comes from the factory spark sum's
                   own RAM (base - every retard + the two adders, our own retard taken back out), never under 0.
  Lowest spark     the factory clips the final spark at -13.5 (two flash values, the same on every NC calibration); Ford
                   clips at -20 (spksaf_sa_min_s). Drive control writes SFLOOR (default -20) into both and puts Mazda's
                   back when it comes out. It is for the whole engine: every retard can now go that low. With the
                   flat-shift target on, the clip is the lower of the two (Ford: -25 in a shift's torque cut,
                   spksaf_sa_min_tq_s).
  Flat shift spark while the ignition cut's flat shift is on (its latch set, clutch down, at or over its split speed):
                   enough retard on top of the cut's own (and the brap's) to put the spark on FSTGT (default -25).
  Launch spark     clutch down, under the ignition cut's split speed, pedal at least LCPED, its Launch RPM set (the live
                   switches' copy counts): from LCRAMP rpm under the Launch RPM the spark slides from normal down to LCTGT
                   (default -25), there from the Launch RPM up. On top of the cut's and the launch pops' own retard.
                   Ford's catalyst temperature limit (850 C) is the heat guard here: the burble uses the overrun
                   crackle's state block, so the heat guard counts and stops it, and the F1 F2 E3 E4 log values work.

Hooks: the fuel-cut task's literal (whatever it calls now is called first), the second spark term's load (as the overrun
crackle; chained if something is there), the mode $01 PID routines. Removing it puts them back.

PIDs: 61 spark held back (x4), 62 status (1 pedal smoothing, 2 fuel-cut return, 4 burble armed, 8 burble, 16 flat shift spark, 32 launch spark),
65 switches (burble mode | pedal smoothing << 2 | fuel-cut return << 3 | 0x10 pedal smoothing is in the file | 0x80). 63 and 64 (the old lean guard's) answer 0.
Commands (answer as 65): 66-69 burble off / Normal / Sport / Track, 6A 6B pedal smoothing off / on,
6C 6D fuel-cut return off / on (6E does nothing now).
The burble's tables are Ford's, point for point: lambda over 4 engine speeds (2000 / 3500 / 4000 / 5000), the spark torque
ratio over 5 (0 / 1500 / 3000 / 4500 / 6000, one table for Normal and one for Sport and Track), the longest time over 16
(0-7500 in 500s). Each has its own engine speed axis, both editable; flat outside, a straight line between points.
Flash 0xE4000-0xE4FFF. RAM FFFF3D40-3D93, keep-alive: the switches stay as set over key-off.
"""
import os, struct, zlib

import core as _core
import sh2text
import lcpop as LP
import pedalsm as PS
import shiftctl as SH

FX, AD, LY, OB, RV = LP.FX, LP.AD, LP.LY, LP.OB, SH.RV
OV = FX._load('scripts/build_overrun.py', 'build_overrun')
IG = FX._load('scripts/build_igncut.py', 'build_igncut')

AREA, AREA_END = 0xE4000, 0xE5000
VER, PREV_DFCO, PREV_SPARK, PREV_SUP, PREV_DATA, OWN_SITE = (AREA + 4 * i for i in range(6))
VERSION = 0x44525636                        # 'DRV6'
OLD_VERSIONS = (0x44525631, 0x44525632, 0x44525633, 0x44525634, 0x44525635)   # DRV1: its four packed burble tables are not carried over;
                                            # DRV1-3: BTGT's slot held the lean guard switch / degrees of retard: BTGT starts at its default
                                            # DRV1-4: the flat shift slots held the lean guard's: FSEN / FSTGT start at theirs
                                            # DRV1-5: anti-jerk in place of the pedal smoothing (its switch is the smoothing's now)
SCALARS = ('FREN', 'FRMAX', 'FRT', 'FRCUT', 'FRPED', 'PSEN', None, None, None, None, None, None, None,
           'BTGT', 'SFLOOR', 'FSEN', 'FSTGT', None, 'BMODE',       # (unused slots: kept so nothing moves)
            'BRATE', 'BSTART', 'BMIN', 'BECT', 'TRDN', 'TRUP')
ARRAYS = {'FRG': 6, 'ARMR': 3, 'ARMP': 3, 'LAMX': 4, 'LAM': 4, 'CLNX': 5, 'CLN': 5, 'CLSX': 5, 'CLS': 5,
          'MAXTX': 16, 'MAXT': 16}
AXIS_OF = {'LAM': 'LAMX', 'CLN': 'CLNX', 'CLS': 'CLSX', 'MAXT': 'MAXTX'}
TBL = {k: AREA + 0x40 + 4 * i for i, k in enumerate(SCALARS) if k}
ARR, _a = {}, AREA + 0x40 + 4 * len(SCALARS)
for _k, _n in ARRAYS.items():
    if _k == 'ARMR': _a += 36                                # (nine numbers of older versions were here)
    ARR[_k] = _a; _a += 4 * _n
LC_KEYS = ('LCEN', 'LCTGT', 'LCRAMP', 'LCPED')              # after the arrays (erased in older files: their defaults)
for _i, _k in enumerate(LC_KEYS): TBL[_k] = _a + 4 * _i
_a += 4 * len(LC_KEYS)
CODE = AREA + 0x200
assert _a <= CODE
DEFAULTS = {'FREN': 1.0, 'FRMAX': 10.0, 'FRT': 0.3, 'FRCUT': 0.3, 'FRPED': 20.0,
            'PSEN': 1.0, 'BTGT': -20.0, 'SFLOOR': -20.0, 'FSEN': 1.0, 'FSTGT': -25.0,
            'LCEN': 1.0, 'LCTGT': -25.0, 'LCRAMP': 1000.0, 'LCPED': 50.0,
            'BMODE': 2.0, 'BRATE': -50.0, 'BSTART': 5.0, 'BMIN': 1000.0, 'BECT': 70.0, 'TRDN': 10.0, 'TRUP': 100.0}
LIMITS = {'FREN': (0, 1), 'FRMAX': (0, 15), 'FRT': (0.05, 1), 'FRCUT': (0.05, 5), 'FRPED': (0, 100),
          'PSEN': (0, 1), 'BTGT': (-30, 40), 'SFLOOR': (-30, -13.5), 'FSEN': (0, 1), 'FSTGT': (-30, 40),
          'LCEN': (0, 1), 'LCTGT': (-30, 40), 'LCRAMP': (100, 4000), 'LCPED': (0, 100),
          'BMODE': (0, 3), 'BRATE': (-1000, -1), 'BSTART': (0.5, 50),
          'BMIN': (600, 6000), 'BECT': (-40, 120), 'TRDN': (0.5, 1000), 'TRUP': (0.5, 1000)}
#   Ford, point for point: fnol_burblerpm_norm + fnol_burble_lam, fntr_clip_burble_normal / _sport, mVcDtcTc_t_MaxBurble (_r)
ARR_DEFAULTS = {'FRG': [1.0, 1.0, 0.7, 0.4, 0.0, 0.0],
                'ARMR': [7000.0, 2000.0, 3000.0], 'ARMP': [90.0, 30.0, 30.0],
                'LAMX': [2000.0, 3500.0, 4000.0, 5000.0], 'LAM': [0.92, 0.92, 1.0, 1.0],
                'CLNX': [0.0, 1500.0, 3000.0, 4500.0, 6000.0], 'CLN': [0.4, 0.4, 0.01, 0.01, 0.01],
                'CLSX': [0.0, 1500.0, 3000.0, 4500.0, 6000.0], 'CLS': [0.01, 0.01, 0.01, 0.01, 0.01],
                'MAXTX': [500.0 * i for i in range(16)],
                'MAXT': [0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.44, 0.38, 0.32, 0.25, 0.25, 0.25, 0.25]}
ARR_LIMITS = {'FRG': [(0, 1)] * 6, 'ARMR': [(500, 9000)] * 3, 'ARMP': [(1, 100)] * 3,
              'LAM': [(0.85, 1.1)] * 4, 'CLN': [(0.01, 1)] * 5, 'CLS': [(0.01, 1)] * 5, 'MAXT': [(0, 5)] * 16,   # (Ford: 0.5 s at most)
              **{x: [(0, 9000)] * ARRAYS[x] for x in AXIS_OF.values()}}
MODES = ('Off', 'Normal', 'Sport', 'Track')
D = 0xFFFF3D40
#  +0 u8 0xD7  +1 u8 burble mode 0-3  +2 u8 switches (1 pedal smoothing, 2 fuel-cut return)  +3 u8 0x2B  +4 u32 timer
#  +8 u8 FILE_ID of the file these settings are from  +9 u8 status  +A u8 burble phase (0, 1 armed, 2 armed + fast lift seen, 3 burbling)
O = {'pp': 0x0C, 'pr': 0x10, 'none': 0x14, 'frr': 0x28, 'tot': 0x2C, 'ct': 0x30,
     'lt': 0x34, 'lw': 0x38, 'be': 0x3C, 'tr': 0x40, 'brr': 0x44, 'used': 0x54, 'fsr': 0x58, 'lcr': 0x5C}
D_DUMMY = 0x48                              # 12 bytes written in place of the overrun block while the burble is off
D_LEN = 0x60                                # (+0x54 f32: what the spark hook added at its last call; +0x58 flat shift retard)
D_END = D + D_LEN
SIG, SIG2 = 0xD7, 0x2B
PIDS = tuple(range(0x61, 0x6F))
PID_RET, PID_STAT, PID_LEANS, PID_WORST, PID_SW = PIDS[:5]
CMD_PS, CMD_FR, CMD_RESET = (0x6A, 0x6B), (0x6C, 0x6D), 0x6E
LAMM, LAMW = 0xFFFF6E34, 0xFFFF7880         # lambda measured (PID 34's source), lambda asked for (PID 44's source)
GEAR = LY.RAM_REVMATCH[0] + 3               # rev-match's remembered gear (0 = none)
KR = 1.891 / 0.99                           # 1 / (u / (1 + 0.9 u)) at u = 0.99: the target is reached at ratio 0.01
SPK_PTRS = AREA + 0x18                      # 4 pointers to the factory spark sum's RAM (base, all retard, adder 1, adder 2)
LA_SLOT = AREA + 0x38                       # where the ignition cut's literal for its Launch RPM is (0: no launch target)
FILE_ID, OTHER = AREA + 0x3C, AREA + 0x3D    # u8 changes with the file, u8 1 = other code owns the overrun block (flames): the burble stays off
FLOOR_SAVE = AREA + 0x28                    # the factory's lowest-spark clips: address 1, Mazda's value, address 2, Mazda's value
RET_CAP = 60.0                              # what the spark hook adds, all together, at most
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'flash overlaps a public patch'
assert D >= 0xFFFF3D40 and not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES) and all(p & 0x1F for p in PIDS)

u32, f32 = LP.u32, LP.f32


def supported(A):
    return SH.supported(A) and OV.available(A)


def lam(A=None):
    """-> (lambda measured, lambda asked for) for a calibration (LFJ1EE: LAMM, LAMW)"""
    A = A or AD.LFJ1EE
    return A.get('lambda_meas') or LAMM, A.get('lambda_want') or LAMW


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    ld = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s @(r0,r7),{fr}\n'
    st = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s {fr},@(r0,r7)\n'
    go, least, most = LP._snips()                                          # branch any distance; clamp to a constant
    s8 = lambda v: v - 256 if v > 127 else v
    return f'''
; =============== TASK: in place of the fuel-cut task's routine. Calls what was there, then ours.
; Uses r0-r7, fr0-fr11, fpul
TASK:
    sts.l pr,@-r15
    li r1,PREV_DFCO
    mov.l @r1,r0
    jsr @r0
    nop
    li r7,D
    mov.b @r7,r0
    cmp/eq #{s8(SIG)},r0
    bf t_init
    mov.b @(3,r7),r0
    cmp/eq #{SIG2},r0
    bf t_init
    li r1,FILE_ID
    mov.b @r1,r1
    mov.b @(8,r7),r0
    cmp/eq r1,r0
    bt t_run
t_init:                         ; memory not set up, or set up by a file with other settings: clear it, the file's switches, out
    mov #0,r0
    mov #{D_LEN // 4},r2
    mov r7,r1
ti_1:
    mov.l r0,@r1
    add #4,r1
    dt r2
    bf ti_1
{k('T_BMODE', 'fr0')}
    ftrc fr0,fpul
    sts fpul,r0
    and #3,r0
    mov.b r0,@(1,r7)
    mov #0,r2
    fldi0 fr1
{k('T_PSEN', 'fr0')}
    fcmp/gt fr1,fr0
    bf ti_2
    mov #1,r2
ti_2:
{k('T_FREN', 'fr0')}
    fcmp/gt fr1,fr0
    bf ti_3
    mov #2,r0
    or r0,r2
ti_3:
    mov r2,r0
    mov.b r0,@(2,r7)
    li r1,FILE_ID
    mov.b @r1,r0
    mov.b r0,@(8,r7)
    fldi1 fr0
{st('tr', 'fr0')}
{k('RPM', 'fr0')}
{least('fr0', 'ZERO', 'fr1')}
{most('fr0', 'C_12000', 'fr1')}
{k('PEDAL', 'fr0')}
{least('fr0', 'ZERO', 'fr1')}
{most('fr0', 'C_100', 'fr1')}
{st('pp', 'fr0')}
    li r1,TCNT0
    mov.l @r1,r3
    mov.l r3,@(4,r7)
    mov #{s8(SIG)},r0
    mov.b r0,@r7
    mov #{SIG2},r0
    mov.b r0,@(3,r7)
    bra t_out
    nop
    .pool
t_run:
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(4,r7),r2
    mov.l r3,@(4,r7)
    sub r2,r3
    li r1,200000                ; never more than 50 ms
    cmp/hi r1,r3
    bf a_1
    mov r1,r3
a_1:
    li r1,400                   ; called again within 0.1 ms: nothing to do
    cmp/hi r1,r3
{go(0, 't_out')}
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr0')}
    fmul fr0,fr7                ; fr7 = seconds since the last call
{k('RPM', 'fr8')}
{least('fr8', 'ZERO')}
{most('fr8', 'C_12000')}
{k('PEDAL', 'fr9')}
{least('fr9', 'ZERO')}
{most('fr9', 'C_100')}
{k('SPEED', 'fr10')}
{least('fr10', 'ZERO')}
{most('fr10', 'C_400')}
{k('DFCO', 'fr11')}
{least('fr11', 'ZERO')}
{most('fr11', 'C_2')}
    li r1,GEAR
    mov.b @r1,r0
    extu.b r0,r6                ; r6 = gear
    li r1,CLUTCH
    mov.b @r1,r0
    extu.b r0,r4                ; r4 = clutch down
    li r1,SS
    mov.b @r1,r0
    mov #0,r5
    cmp/eq #{s8(0x5C)},r0
    bf a_2
    mov.b @(1,r1),r0
    extu.b r0,r5                ; r5 = the shift controller's state (0: not working)
a_2:
; ---- pedal rate, %/s (20 ms filter)
{ld('pp', 'fr0')}
{st('pp', 'fr9')}
    fmov fr9,fr1
    fsub fr0,fr1
    fdiv fr7,fr1
{ld('pr', 'fr2')}
    fsub fr2,fr1
{k('C_002', 'fr0')}
    fadd fr7,fr0
    fmov fr7,fr3
    fdiv fr0,fr3
    fmul fr3,fr1
    fadd fr1,fr2
{st('pr', 'fr2')}
    bra b_0
    nop
    .pool
; ---- fuel-cut return
b_0:
    fldi0 fr0
    fcmp/gt fr0,fr11
    bt b_on
{ld('ct', 'fr1')}
    fadd fr7,fr1
{most('fr1', 'C_10')}
{st('ct', 'fr1')}
    fldi0 fr1
{st('frr', 'fr1')}
    bra b_end
    nop
b_on:
{ld('ct', 'fr1')}
    fldi0 fr2
{st('ct', 'fr2')}
{ld('frr', 'fr3')}
{k('T_FRCUT', 'fr0')}
    fcmp/gt fr1,fr0             ; cut for less than FRCUT: no new start
    bt b_dec
    mov.b @(2,r7),r0
    tst #2,r0
    bt b_dec
    mov r6,r0
    add #-1,r0
    mov #5,r1
    cmp/hi r1,r0
    bt b_dec                    ; no known gear
    shll2 r0
    li r1,T_FRG
    fmov.s @(r0,r1),fr3
{k('T_FRMAX', 'fr0')}
    fmul fr0,fr3
b_dec:
{k('T_FRMAX', 'fr0')}
    fmul fr7,fr0
{k('T_FRT', 'fr1')}
    fdiv fr1,fr0
    fsub fr0,fr3
{least('fr3', 'ZERO')}
{most('fr3', 'C_15')}
{k('T_FRPED', 'fr0')}
    fcmp/gt fr0,fr9
    bt b_zero
    tst r4,r4
    bf b_zero
    tst r5,r5
    bt b_st
b_zero:
    fldi0 fr3
b_st:
{st('frr', 'fr3')}
b_end:
    bra e_0
    nop
    .pool
; ---- burble (Ford): r2 = mode, r3 = phase, r6 = the overrun state block (a dummy while off). r4 and r5 (clutch, shift
; state) are read for the last time before the first look-up, which takes them
e_0:
    li r1,OTHER                 ; the overrun block belongs to other code in this file: the burble stays off
    mov.b @r1,r0
    cmp/eq #1,r0
    bf e_00
    mov #0,r0
    mov.b r0,@(1,r7)
e_00:
    mov.b @(10,r7),r0
    extu.b r0,r3
    mov.b @(1,r7),r0
    and #3,r0
    mov r0,r2
    li r6,OVS
    tst r2,r2
    bf e_on
    tst r3,r3
    bt e_off
    mov #0,r0                   ; switched off while armed or burbling: give the block back empty
    mov.l r0,@r6
    mov.l r0,@(4,r6)
    mov.l r0,@(8,r6)
e_off:
    mov r7,r6
    add #{D_DUMMY},r6
    mov #0,r3
    bra e_done
    nop
e_on:
    tst r3,r3
    bt e_arm
    mov.b @(4,r6),r0
    tst r0,r0
    bf e_arm
    mov #0,r3                   ; the heat guard took it
e_arm:
    mov r2,r0
    add #-1,r0
    shll2 r0
    li r1,T_ARMP
    fmov.s @(r0,r1),fr1
    li r1,T_ARMR
    fmov.s @(r0,r1),fr2
    mov r3,r0
    cmp/eq #3,r0
{go(1, 'e_act')}
    fcmp/gt fr1,fr9
    bf e_low
    fcmp/gt fr2,fr8
    bf e_low
    mov #1,r3                   ; armed (again): a lift has to be fast from here
    bra e_done
    nop
e_low:
    tst r3,r3
{go(1, 'e_done')}
{ld('pr', 'fr1')}
{k('T_BRATE', 'fr0')}
    fcmp/gt fr1,fr0
    bf e_l1
    mov #2,r3
    bra e_l2
    nop
e_l1:
{k('C_REST', 'fr0')}
    fcmp/gt fr0,fr1
    bf e_l2
    mov #1,r3                   ; the pedal came to rest: the next lift has to be fast as well
e_l2:
{k('T_BMIN', 'fr0')}
    fcmp/gt fr0,fr8
{go(0, 'e_drop')}
{k('T_BSTART', 'fr0')}
    fcmp/gt fr9,fr0
{go(0, 'e_done')}
    mov r3,r0
    cmp/eq #2,r0
{go(0, 'e_drop')}
{k('ECT', 'fr1')}
{k('T_BECT', 'fr0')}
    fcmp/gt fr1,fr0
{go(1, 'e_drop')}
    mov #2,r0                   ; the upshift hold (state 1) may burble, as on the Ford; a blip or anti-stall not
    cmp/hs r0,r5
{go(1, 'e_drop')}
    mov #3,r3
    fldi0 fr0
{st('be', 'fr0')}
    bra e_act
    nop
    .pool
e_drop:
    mov #0,r3
    bra e_done
    nop
e_act:
{ld('be', 'fr5')}
    fadd fr7,fr5
{most('fr5', 'C_10')}
{st('be', 'fr5')}
{k('T_BSTART', 'fr0')}
    fcmp/gt fr9,fr0
    bf e_drop
{k('T_BMIN', 'fr0')}
    fcmp/gt fr0,fr8
    bf e_drop
    mov #2,r0
    cmp/hs r0,r5
    bt e_drop
    fmov fr8,fr4
    li r1,T_MAXTX
    li r4,T_MAXT
    mov #{4 * (ARRAYS['MAXT'] - 1)},r5
    bsr LINN
    nop
    fcmp/gt fr5,fr0
    bf e_drop
    fsub fr5,fr0
    fmov.s fr0,@r6              ; time left
    li r1,T_LAMX
    li r4,T_LAM
    mov #{4 * (ARRAYS['LAM'] - 1)},r5
    bsr LINN
    nop
{least('fr0', 'C_085', 'fr1')}
{most('fr0', 'C_11', 'fr1')}
    fldi1 fr1
    fdiv fr0,fr1
    li r1,DFCO
    fmov.s fr1,@r1              ; fuel on: 1 / lambda
    fldi0 fr0
{st('ct', 'fr0')}
e_done:
    mov r3,r0
    mov.b r0,@(10,r7)
    tst r3,r3
    movt r0
    xor #1,r0
    mov.b r0,@(4,r6)            ; armed
    mov r3,r0
    cmp/eq #3,r0
    bt e_a5
    mov #0,r0
    mov.b r0,@(5,r6)
    fldi0 fr0
    fmov.s fr0,@r6
    fldi1 fr6
    bra e_tr
    nop
e_a5:
    mov #0x5A,r0
    mov.b r0,@(5,r6)            ; burbling
    fmov fr8,fr4
    li r1,T_CLSX
    li r4,T_CLS
    mov r2,r0
    cmp/eq #1,r0
    bf e_c
    li r1,T_CLNX
    li r4,T_CLN
e_c:
    mov #{4 * (ARRAYS['CLS'] - 1)},r5
    bsr LINN
    nop
    fmov fr0,fr6
e_tr:                           ; the torque ratio moves to fr6: down at TRDN, up at TRUP per second
{ld('tr', 'fr1')}
    fcmp/gt fr6,fr1
    bf e_up
{k('T_TRDN', 'fr0')}
    fmul fr7,fr0
    fsub fr0,fr1
    fcmp/gt fr1,fr6
    bf e_ts
    fmov fr6,fr1
    bra e_ts
    nop
e_up:
{k('T_TRUP', 'fr0')}
    fmul fr7,fr0
    fadd fr0,fr1
    fcmp/gt fr6,fr1
    bf e_ts
    fmov fr6,fr1
e_ts:
{least('fr1', 'ZERO')}
{most('fr1', 'C_1')}
{st('tr', 'fr1')}
    fldi1 fr2
    fsub fr1,fr2                ; u = 1 - ratio
{k('C_09', 'fr0')}
    fmul fr2,fr0
    fldi1 fr3
    fadd fr3,fr0
    bsr S0
    nop
{k('T_BTGT', 'fr1')}
    fsub fr1,fr3                ; degrees over the target
{least('fr3', 'ZERO', 'fr1')}
{most('fr3', 'C_CAP', 'fr1')}
{k('C_KR', 'fr1')}
    fmul fr1,fr3
    fmul fr3,fr2
    fdiv fr0,fr2                ; degrees = (spark - BTGT) x 1.91 u / (1 + 0.9 u): the target at ratio 0.01
{least('fr2', 'ZERO')}
{most('fr2', 'C_CAP')}
{st('brr', 'fr2')}
    mov #8,r0
    fmov.s fr2,@(r0,r6)
    bra f_0
    nop
    .pool
; ---- flat shift: the ignition cut's flat shift on -> enough retard to put the spark on FSTGT
f_0:
    fldi0 fr5
{k('T_FSEN', 'fr0')}
    fcmp/gt fr5,fr0
    bf x_set
    li r1,LATCH
    mov.b @r1,r0
    tst r0,r0
    bt x_set
    li r1,CLUTCH
    mov.b @r1,r0
    tst r0,r0
    bt x_set
{k('SPEED', 'fr1')}
{k('IG_SPLIT', 'fr0')}
    fcmp/gt fr1,fr0             ; under the split speed: launch, not a flat shift
    bt x_set
    bsr S0                      ; fr3 = the spark without our retard (the cut's and the brap's are in it)
    nop
{k('T_FSTGT', 'fr1')}
    fsub fr1,fr3                ; degrees over the target
    fmov fr3,fr5
{least('fr5', 'ZERO', 'fr1')}
{most('fr5', 'C_CAP', 'fr1')}
x_set:
{st('fsr', 'fr5')}
; ---- launch: from LCRAMP under the Launch RPM the spark slides down to LCTGT
    fldi0 fr5
{k('T_LCEN', 'fr0')}
    fcmp/gt fr5,fr0
    bf l_set
    li r1,LA_SLOT
    mov.l @r1,r1
    tst r1,r1
    bt l_set
    mov.l @r1,r1
    fmov.s @r1,fr6              ; fr6 = Launch RPM
    fcmp/gt fr5,fr6
    bf l_set
{k('C_12000', 'fr0')}
    fcmp/gt fr6,fr0             ; (not a number / silly: no)
    bf l_set
    li r1,CLUTCH
    mov.b @r1,r0
    tst r0,r0
    bt l_set
{k('SPEED', 'fr1')}
{k('IG_SPLIT', 'fr0')}
    fcmp/gt fr1,fr0             ; split speed over the speed: a launch
    bf l_set
{k('PEDAL', 'fr1')}
{k('T_LCPED', 'fr0')}
    fcmp/gt fr1,fr0
    bt l_set
{k('RPM', 'fr2')}
{k('T_LCRAMP', 'fr4')}
    fmov fr6,fr1
    fsub fr4,fr1
    fsub fr1,fr2                ; rpm - (Launch RPM - ramp)
    fcmp/gt fr5,fr2
    bf l_set
    fdiv fr4,fr2
{most('fr2', 'C_1', 'fr1')}
    bsr S0
    nop
{k('T_LCTGT', 'fr1')}
    fsub fr1,fr3                ; degrees over the target
{least('fr3', 'ZERO', 'fr1')}
    fmul fr2,fr3                ; x the share of the ramp
{most('fr3', 'C_CAP', 'fr1')}
    fmov fr3,fr5
l_set:
{st('lcr', 'fr5')}
; ---- what the spark hook adds; status
{ld('frr', 'fr1')}
{ld('brr', 'fr3')}
    fcmp/gt fr1,fr3
    bf f_1
    fmov fr3,fr1
f_1:
{ld('fsr', 'fr3')}
    fcmp/gt fr1,fr3
    bf f_1b
    fmov fr3,fr1
f_1b:
{ld('lcr', 'fr3')}
    fcmp/gt fr1,fr3
    bf f_1c
    fmov fr3,fr1
f_1c:
{least('fr1', 'ZERO')}
{most('fr1', 'C_CAP')}
{st('tot', 'fr1')}
    mov #0,r2
    fldi0 fr3
    li r1,PS_FLAGS              ; the pedal smoothing is holding torque back
    mov.b @r1,r0
    tst #{PS.F_LAG | PS.F_LAG2},r0
    bt g_1
    mov #1,r0
    or r0,r2
g_1:
{ld('frr', 'fr1')}
    fcmp/gt fr3,fr1
    bf g_2
    mov #2,r0
    or r0,r2
g_2:
{ld('fsr', 'fr1')}
    fcmp/gt fr3,fr1
    bf g_2b
    mov #16,r0
    or r0,r2
g_2b:
{ld('lcr', 'fr1')}
    fcmp/gt fr3,fr1
    bf g_2c
    mov #32,r0
    or r0,r2
g_2c:
    mov.b @(10,r7),r0
    tst r0,r0
    bt g_4
    cmp/eq #3,r0
    bt g_3
    mov #4,r0
    or r0,r2
    bra g_4
    nop
g_3:
    mov #8,r0
    or r0,r2
g_4:
    mov r2,r0
    mov.b r0,@(9,r7)
t_out:
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== LINN (fr4 = x, r1 -> axis, r4 -> values, r5 = 4 x (points - 1)) -> fr0: the first value up to the first
; axis point, the last from the last, a straight line between two points. Uses r0, fr0-fr3
S0:                             ; -> fr3 = the spark without our retard: base - all retard + what we added + the adders. r1, fr1
    li r1,P_BASE
    mov.l @r1,r1
    fmov.s @r1,fr3
    li r1,P_RET
    mov.l @r1,r1
    fmov.s @r1,fr1
    fsub fr1,fr3
    li r1,P_AD1
    mov.l @r1,r1
    fmov.s @r1,fr1
    fadd fr1,fr3
    li r1,P_AD2
    mov.l @r1,r1
    fmov.s @r1,fr1
    fadd fr1,fr3
    li r1,P_USED
    fmov.s @r1,fr1
    rts
    fadd fr1,fr3
LINN:
    mov #0,r0
    fmov.s @(r0,r1),fr1
    fcmp/gt fr1,fr4
    bt n_lp
    fmov.s @(r0,r4),fr0         ; at or under the first point (or not a number)
    rts
    nop
n_lp:                           ; x is over point r0 (its axis value in fr1)
    cmp/eq r5,r0
    bt n_last
    add #4,r0
    fmov.s @(r0,r1),fr2
    fcmp/gt fr2,fr4
    bf n_mid
    fmov fr2,fr1
    bra n_lp
    nop
n_last:
    fmov.s @(r0,r4),fr0
    rts
    nop
n_mid:                          ; between point r0 - 4 (fr1) and point r0 (fr2): fr2 > fr1 here
    fmov.s @(r0,r4),fr3
    add #-4,r0
    fmov.s @(r0,r4),fr0
    fsub fr0,fr3
    fsub fr1,fr2
    fdiv fr2,fr3
    fmov fr4,fr2
    fsub fr1,fr2
    fmul fr2,fr3
    fadd fr3,fr0
    rts
    nop

; =============== SPK: called from the spark sum in place of the second term's load -> fr3 = the term + ours.
; r0, r1, r3, fr0, fr1, fr3 only (as the overrun crackle's)
SPK:
    li r1,PREV_SPARK
    mov.l @r1,r0
    tst r0,r0
    bt s_own
    sts.l pr,@-r15
    jsr @r0
    nop
    lds.l @r15+,pr
    bra s_add
    nop
s_own:
    li r1,TERM2
    fmov.s @r1,fr3
s_add:
    li r1,D
    mov.b @r1,r0
    cmp/eq #{s8(SIG)},r0
    bf s_out
    mov.b @(3,r1),r0
    cmp/eq #{SIG2},r0
    bf s_out
    mov #{O['tot']},r0
    fmov.s @(r0,r1),fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf s_none
    li r3,C_CAP
    fmov.s @r3,fr1
    fcmp/gt fr1,fr0
    bt s_none                   ; more than the cap: not ours
    fadd fr0,fr3
    bra s_used
    nop
s_none:
    fldi0 fr0
s_used:
    mov #{O['used']},r0
    fmov.s fr0,@(r0,r1)         ; what was added, for the burble's 'spark without us'
s_out:
    rts
    nop
STUB:
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    extu.b r5,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS) - 1},r1
    cmp/hi r1,r0
    bf q_y
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
q_y:
    rts
    mov #0,r0

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, fr0, fr1, fpul
DATA:
    extu.b r4,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS) - 1},r1
    cmp/hi r1,r0
    bf d_own
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_own:
    mov r0,r2
    li r3,D
    mov.b @r3,r0
    cmp/eq #{s8(SIG)},r0
    bf d_zero
    mov.b @(3,r3),r0
    cmp/eq #{SIG2},r0
    bf d_zero
    mov r2,r0
    cmp/eq #0,r0
    bt d_ret
    cmp/eq #1,r0
    bt d_stat
    cmp/eq #2,r0
    bt d_cnt
    cmp/eq #3,r0
    bt d_worst
    cmp/eq #4,r0
    bt d_sw
    cmp/eq #13,r0
    bt d_reset
    cmp/eq #9,r0
    bt f_aj0
    cmp/eq #10,r0
    bt f_aj1
    cmp/eq #11,r0
    bt f_fr0
    cmp/eq #12,r0
    bt f_fr1
    add #-5,r0                  ; 5-8: burble mode 0-3
    mov.b r0,@(1,r3)
    bra d_sw
    nop
f_aj0:
    mov.b @(2,r3),r0
    and #0xFE,r0
    bra f_w
    nop
f_aj1:
    mov.b @(2,r3),r0
    or #1,r0
    bra f_w
    nop
f_fr0:
    mov.b @(2,r3),r0
    and #0xFD,r0
    bra f_w
    nop
f_fr1:
    mov.b @(2,r3),r0
    or #2,r0
f_w:
    mov.b r0,@(2,r3)
d_sw:
    mov.b @(2,r3),r0
    and #3,r0
    shll2 r0
    mov r0,r1
    mov.b @(1,r3),r0
    and #3,r0
    or r1,r0
    li r1,PS_BIT
    or r1,r0
    bra d_put
    nop
d_stat:
    mov.b @(9,r3),r0
    bra d_put
    nop
d_cnt:
    mov #0,r0
    bra d_put
    nop
d_reset:
    fldi0 fr0
    mov #{O['lw']},r0
    fmov.s fr0,@(r0,r3)
    bra d_sw
    nop
d_ret:
    mov #{O['tot']},r0
    li r1,C_4
    bra d_f
    nop
d_worst:
    mov #{O['lw']},r0
    li r1,C_400
d_f:
    fmov.s @(r0,r3),fr0
    fmov.s @r1,fr1
    fmul fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt d_1
    fmov fr1,fr0
d_1:
    li r1,C_255
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf d_2
    fmov fr1,fr0
d_2:
    ftrc fr0,fpul
    sts fpul,r0
d_put:
    mov.b r0,@r5
    rts
    mov #1,r0
d_zero:
    bra d_put
    mov #0,r0
    .pool
'''


CONSTS = {'C_TICK': 2.5e-7, 'C_REST': -5.0, 'C_12000': 12000.0, 'C_100': 100.0, 'C_400': 400.0, 'C_2': 2.0, 'C_002': 0.02, 'C_10': 10.0,
          'C_15': 15.0, 'C_60': 60.0,
          'C_06': 0.6, 'C_105': 1.05, 'C_001': 0.01, 'C_085': 0.85, 'C_11': 1.1, 'C_1': 1.0, 'C_09': 0.9, 'C_KR': 1.91010101010101,
          'C_CAP': RET_CAP, 'C_4': 4.0, 'C_255': 255.0, 'ZERO': 0.0}
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE
    lamm, lamw = lam(A)
    sym = dict(D=D, FILE_ID=FILE_ID, OTHER=OTHER, SS=SH.S, TCNT0=SH.TCNT0, RPM=A['rpm'], SPEED=A['speed'], PEDAL=A.get('igncut_pedal') or A['pedal_in'],
               DFCO=A['dfco_mult'], LOAD=SH.ram(A)[0], CLUTCH=A['clutch'], ECT=A['ect'], GEAR=GEAR, OVS=OV.RAM_STATE, LAMM=lamm,
               LAMW=lamw, TERM2=A['spark2_term'], PREV_DFCO=PREV_DFCO, PREV_SPARK=PREV_SPARK, PREV_SUP=PREV_SUP,
               PREV_DATA=PREV_DATA, P_BASE=SPK_PTRS, P_RET=SPK_PTRS + 4, P_AD1=SPK_PTRS + 8, P_AD2=SPK_PTRS + 12,
               P_USED=D + O['used'], LA_SLOT=LA_SLOT, LATCH=IG.RAM_LATCH, IG_SPLIT=IG.TBL['VSPLIT'],
               PS_FLAGS=PS.where(A).S + 1 if PS.supported(A) else D + O['none'], PS_BIT=0x90 if PS.supported(A) else 0x80,
               **{'T_' + k: a for k, a in {**TBL, **ARR}.items()})
    key = tuple(sorted(sym.items()))                       # (the addresses differ per calibration and file)
    if key in _CACHE: return _CACHE[key]
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n    .align 4\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'code ends 0x{CODE + len(code):05X}'
    _CACHE[key] = (code, L)
    return code, L


# ---------------------------------------------------------------- install / remove
def spark_ram(rom, A):
    """-> (base, all retard, adder 1, adder 2) RAM of the factory spark sum, or None. Found from the second term's literal
    pool: all retard is its literal + 0x0C (+ 0x10 where one more term comes after that, stored right below it), base + 0x3C, base - retard + 0x40; the routine that adds the last to the two
    adders is the only other literal of that value close by (the same layout on all 44 ported calibrations)"""
    L = OV.spark2_lit(A)
    if not L or L + 0x44 > len(rom): return None
    ret, base, pre = u32(rom, L + 0x0C), u32(rom, L + 0x3C), u32(rom, L + 0x40)
    if u32(rom, L + 0x10) == ret - 4: ret -= 4
    xs = [a for a in range(max(8, L - 0x800), min(len(rom) - 4, L + 0x800), 4) if a != L + 0x40 and u32(rom, a) == pre]
    if len(xs) != 1: return None
    out = (base, ret, u32(rom, xs[0] - 8), u32(rom, xs[0] - 4))
    return out if all(0xFFFF0000 <= v < 0xFFFFC000 for v in out + (pre,)) and len(set(out)) == 4 else None


def spark_floors(rom, A):
    """-> the two flash addresses of the factory's lowest final spark (-13.5 on every NC calibration), or None. Literals 0x14
    and 0x20 before the one spark_ram finds (LFJ1EE: 0xCE210 normal, 0xCE218 in another mode)"""
    L = OV.spark2_lit(A)
    if not spark_ram(rom, A): return None
    pre = u32(rom, L + 0x40)
    x = [a for a in range(max(8, L - 0x800), min(len(rom) - 4, L + 0x800), 4) if a != L + 0x40 and u32(rom, a) == pre][0]
    out = (u32(rom, x - 0x14), u32(rom, x - 0x20))
    ok = all(0x1000 <= a < len(rom) - 4 and not (AREA <= a < AREA_END) and -40.0 <= f32(rom, a) <= 0.0 for a in out)
    return out if ok and out[0] != out[1] else None


def installed(rom, A=None):
    return len(rom) >= AREA_END and u32(rom, VER) in (VERSION,) + OLD_VERSIONS


def read_tables(rom, A=None):
    """-> {table: value(s)}; with A also the pedal smoothing's: 'PSTR' its strength, 'PSM' everything (pedalsm.read_tables)"""
    out = {}
    for k, a in TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else DEFAULTS[k]
    if u32(rom, VER) in OLD_VERSIONS:                       # these slots held other things
        for k_ in (('BTGT', 'SFLOOR') if u32(rom, VER) != 0x44525634 else ()) + ('FSEN', 'FSTGT'): out[k_] = DEFAULTS[k_]
    old = u32(rom, VER) == 0x44525631                       # DRV1: its burble tables were packed differently, elsewhere
    for k, a in ARR.items():
        v = [f32(rom, a + 4 * i) for i in range(ARRAYS[k])]
        if k == 'LAM': v = [max(0.85, min(1.1, x)) if 0.69 < x < 1.31 else x for x in v]    # (the ECU code's own limits)
        ok = all(x == x and lo - 1e-6 <= x <= hi + 1e-6 for x, (lo, hi) in zip(v, ARR_LIMITS[k]))
        if old and (k in AXIS_OF or k in AXIS_OF.values()): ok = False
        out[k] = v if ok else list(ARR_DEFAULTS[k])
    for k, x in AXIS_OF.items():                            # an axis has to rise: if not, Ford's table
        if any(b <= a_ for a_, b in zip(out[x], out[x][1:])): out[x], out[k] = list(ARR_DEFAULTS[x]), list(ARR_DEFAULTS[k])
    if A and PS.installed(rom, A): out['PSM'] = PS.read_tables(rom, A); out['PSTR'] = out['PSM']['STR']
    return out


def other_burble(rom, A):
    """'overrun crackle' / 'flames' when one of them holds the fuel-cut task, else None"""
    if A.get('dfco_lit') and u32(rom, A['dfco_lit']) == OV.CODE: return 'overrun crackle'
    try:
        import flames as FL
        if FL.installed(rom, A): return 'exhaust flames'
    except ImportError:
        pass
    return None


def lowest_spark(rom):
    """the whole engine's lowest spark these tables ask for: the flat shift's / launch's target if lower"""
    lo = f32(rom, TBL['SFLOOR'])
    for en, tg in (('FSEN', 'FSTGT'), ('LCEN', 'LCTGT')):
        if f32(rom, TBL[en]) > 0: lo = min(lo, f32(rom, TBL[tg]))
    return max(LIMITS['SFLOOR'][0], min(LIMITS['SFLOOR'][1], lo))


def follow_tables(rom, floors):
    """what is worked out from the tables: the factory's two lowest-spark values and the file's mark"""
    for a in floors: rom[a:a + 4] = struct.pack('>f', lowest_spark(rom))
    rom[FILE_ID] = zlib.crc32(bytes(rom[AREA + 0x40:CODE])) & 0xFF


def after_edit(rom, A):
    if supported(A) and installed(rom, A) and u32(rom, VER) == VERSION: follow_tables(rom, struct.unpack_from('>IfI', rom, FLOOR_SAVE)[::2])


def install(rom, A, vals=None):
    assert supported(A), 'drive control: not ported to this calibration'
    keep = read_tables(rom, A) if installed(rom, A) else {**DEFAULTS, **{k: list(v) for k, v in ARR_DEFAULTS.items()}}
    remove(rom, A)
    keep.update(vals or {})
    smooth = {**(keep.get('PSM') or {}), **({'STR': keep['PSTR']} if 'PSTR' in keep else {})}
    assert SH.installed(rom, A), 'drive control needs the shift controller (rev-match)'
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    notes = []
    other = other_burble(rom, A)
    if other and keep['BMODE'] > 0:
        keep['BMODE'] = 0.0; notes.append(f'drive control: burble left off, the {other} is in this file')
    dl, sl, site = A['dfco_lit'], OV.spark2_lit(A), A['spark2_site']
    orig, hook = bytes.fromhex(A['spark2_orig']), OV.spark2_hook(A)
    cur = bytes(rom[site:site + 8])
    assert cur in (orig, hook), 'the spark code (second term) holds something unexpected'
    own = cur == orig
    assert not own or u32(rom, sl) == A['spark2_term'], 'the spark code (second term) holds something unexpected'
    sites = OB.find_sites(rom); obd = bool(sites) and u32(rom, sites[0]) == OB.CODE
    try: ig = _core.is_this_igncut(rom, A)
    except Exception: ig = False
    if not ig: keep['FSEN'] = keep['LCEN'] = 0.0     # no ignition cut: its latch is not ours to trust, nothing to follow
    la = 0
    if ig:
        try: la = LP._lit(rom, FX._ig_la(rom))
        except Exception: la = 0
    if not la: keep['LCEN'] = 0.0
    sr, fl = spark_ram(rom, A), spark_floors(rom, A)
    assert sr and fl, 'drive control: the spark sum of this file is not where it should be'
    code, L = assemble(A)
    rom[AREA:AREA + 24] = struct.pack('>6I', VERSION, u32(rom, dl), 0 if own else u32(rom, sl),
                                      *(struct.unpack_from('>2I', rom, OB.ORIG_SUP) if obd else (0, 0)), int(own))
    rom[SPK_PTRS:SPK_PTRS + 16] = struct.pack('>4I', *sr)
    rom[LA_SLOT:LA_SLOT + 4] = struct.pack('>I', la)
    rom[FLOOR_SAVE:FLOOR_SAVE + 16] = struct.pack('>IfIf', fl[0], f32(rom, fl[0]), fl[1], f32(rom, fl[1]))
    for k, ad in TBL.items():
        lo, hi = LIMITS[k]; rom[ad:ad + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    for k, ad in ARR.items():
        for i, (lo, hi) in enumerate(ARR_LIMITS[k]):
            rom[ad + 4 * i:ad + 4 * i + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k][i]))))
    rom[CODE:CODE + len(code)] = code
    rom[OTHER] = 1 if other else 0
    follow_tables(rom, fl)
    rom[dl:dl + 4] = struct.pack('>I', L['TASK'])
    if own: rom[site:site + 8] = hook
    rom[sl:sl + 4] = struct.pack('>I', L['SPK'])
    if obd: rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    _heat_bit(rom, A)
    if PS.supported(A):
        try: PS.install(rom, A, smooth)
        except AssertionError as ex: notes.append(f'pedal smoothing not added: {ex}')
    v = read_tables(rom)
    on = lambda k: v[k] > 0
    parts = (['fuel-cut return'] if on('FREN') else []) + (['pedal smoothing'] if on('PSEN') and PS.installed(rom, A) else []) \
        + [f'Ford burble {MODES[int(v["BMODE"])]}' + (f' (spark to {v["BTGT"]:g} deg)' if int(v['BMODE']) and abs(v['BTGT'] - DEFAULTS['BTGT']) > 0.05 else '')]
    return notes + ['drive control: ' + ', '.join(parts) + ('' if obd else '; no log values or switches (needs OBD live data)')]


def remove(rom, A=None):
    """put every pointer back and erase the area. -> True if it was there"""
    if not installed(rom, A): return False
    A = A or AD.LFJ1EE
    PS.remove(rom, A)
    dl, sl, site = A['dfco_lit'], OV.spark2_lit(A), A['spark2_site']
    rom[dl:dl + 4] = rom[PREV_DFCO:PREV_DFCO + 4]
    if u32(rom, OWN_SITE):
        rom[site:site + 8] = bytes.fromhex(A['spark2_orig']); rom[sl:sl + 4] = struct.pack('>I', A['spark2_term'])
    else:
        rom[sl:sl + 4] = rom[PREV_SPARK:PREV_SPARK + 4]
    if u32(rom, PREV_DATA): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV_SUP:PREV_SUP + 8]
    if u32(rom, VER) == VERSION:                                       # Mazda's lowest spark back
        for a, v in (struct.unpack_from('>If', rom, FLOOR_SAVE), struct.unpack_from('>If', rom, FLOOR_SAVE + 8)):
            if 0x1000 <= a < len(rom) - 4 and -40.0 <= v <= 0.0: rom[a:a + 4] = struct.pack('>f', v)
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    _heat_bit(rom, A)
    return True


# ---------------------------------------------------------------- switches (the apps)
def cmd_mode(mode):
    """the PID to ask for a burble mode: 'Off' / 'Normal' / 'Sport' / 'Track' or 0-3"""
    return 0x66 + (MODES.index(mode) if isinstance(mode, str) else int(mode))


def parse_sw(b):
    """a 65-6E answer byte -> {'mode': 0-3, 'smooth': bool (None: not in the file), 'fuelreturn': bool} or None if the
    memory isn't set up"""
    b = b[0] if isinstance(b, (bytes, bytearray)) else b
    if not b & 0x80: return None
    return {'mode': b & 3, 'smooth': bool(b & 4) if b & 0x10 else None, 'fuelreturn': bool(b & 8)}


# ---------------------------------------------------------------- emulator
class Emu:
    """the task, the spark hook and the PID routines, one call at a time"""
    SP, RET, BUF = 0xFFFFE000, 0xDEAD0, 0xFFFFE100

    def __init__(self, rom, A, dt=0.011):
        import livesw
        self.X = livesw._cpu(); self.rom, self.A, self.ram, self.dt = self.X.Rom(rom), A, bytearray(0x10000), dt
        self.L, self.t = assemble(A)[1], 0
        self.rom[PREV_DFCO:PREV_DFCO + 4] = struct.pack('>I', self.L['STUB'])      # the factory routine: the test sets the fuel
        if u32(self.rom, PREV_SPARK): self.rom[PREV_SPARK:PREV_SPARK + 4] = bytes(4)
        for p in (PREV_DATA, PREV_SUP):                 # a file without OBD live data: the PID routines are there, not hooked
            if not u32(self.rom, p): self.rom[p:p + 4] = struct.pack('>I', 0xDEAD4)
        self.ram[SH.S - 0xFFFF0000] = 0x5C
        self.sr = struct.unpack_from('>4I', self.rom, SPK_PTRS)      # the factory spark sum (spark() plays it: no other retard)
        self.set(rpm=800, speed=0, pedal=0, clutch=0, fuel=1.0, load=0.2, ect=90.0, gear=0, lamw=1.0, lamm=1.0, shift=0,
                 base=30.0, ad1=0.0, ad2=0.0)

    def f(self, a, v):
        d = struct.pack('>f', v)
        if a >= 0xFFFF0000: self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + 4] = d
        else: self.rom[a:a + 4] = d

    def rf(self, a): return f32(self.ram, a - 0xFFFF0000)
    def b(self, off): return self.ram[D + off - 0xFFFF0000]
    def v(self, name): return self.rf(D + O[name])

    def set(self, **kw):
        A = self.A
        lamm, lamw = lam(A)
        for k, a in (('rpm', A['rpm']), ('speed', A['speed']), ('pedal', A.get('igncut_pedal') or A['pedal_in']), ('load', SH.ram(A)[0]),
                     ('fuel', A['dfco_mult']), ('ect', A['ect']), ('lamw', lamw), ('lamm', lamm)):
            if kw.get(k) is not None: self.f(a, kw[k])
        if kw.get('lrpm') is not None and u32(self.rom, LA_SLOT):
            self.f(u32(self.rom, u32(self.rom, LA_SLOT)), kw['lrpm'])
        for k, a in zip(('base', 'ad1', 'ad2'), (self.sr[0], self.sr[2], self.sr[3]) if hasattr(self, 'sr') else ()):
            if kw.get(k) is not None: self.f(a, kw[k])
        for k, a in (('clutch', A['clutch']), ('gear', GEAR), ('shift', SH.S + 1)):
            if kw.get(k) is not None: self.ram[a - 0xFFFF0000] = kw[k]

    def _run(self, pc, r4=0, r5=0, stop=None):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; c.r[4], c.r[5] = r4, r5
        pc = c.run(pc, (self.RET, stop), 4000)
        assert c.r[15] == self.SP, 'stack'
        self.steps = c.n
        return c, pc

    def call(self, dt=None, **kw):
        """one task call, dt seconds after the last -> degrees the spark hook adds"""
        self.set(**kw)
        self.t = (self.t + round((dt or self.dt) * 4e6)) & 0xFFFFFFFF
        self.ram[SH.TCNT0 - 0xFFFF0000:SH.TCNT0 - 0xFFFF0000 + 4] = struct.pack('>I', self.t)
        c, _ = self._run(self.L['TASK'])
        assert not c.tr & set(range(8, 15)) and not c.tf & set(range(12, 16)), (c.tr, c.tf)
        return self.spark() - 5.0

    def spark(self, term=5.0):
        self.f(self.A['spark2_term'], term)
        c, _ = self._run(self.L['SPK'])
        assert not c.tr - {0, 1, 3} and not c.tf - {0, 1, 3}, (c.tr, c.tf)
        self.f(self.sr[1], c.fr[3])                                 # all retard = the terms (only this one here)
        return c.fr[3]

    @property
    def final(self):
        """the spark the factory sum gives now: base - all retard + the adders"""
        return self.rf(self.sr[0]) - self.rf(self.sr[1]) + self.rf(self.sr[2]) + self.rf(self.sr[3])

    def ask(self, pid):
        prev = u32(self.rom, PREV_DATA) or 0xDEAD4
        c, pc = self._run(self.L['DATA'], pid, self.BUF, stop=prev)
        s, pc2 = self._run(self.L['SUP'], 1, pid, stop=u32(self.rom, PREV_SUP) or 0xDEAD4)
        assert (pc == self.RET) == (pc2 == self.RET and s.r[0] == 0)
        return None if pc != self.RET else bytes(self.ram[self.BUF - 0xFFFF0000:self.BUF - 0xFFFF0000 + c.r[0]])

    @property
    def phase(self): return self.b(10)
    @property
    def status(self): return self.b(9)
    @property
    def fuel(self): return self.rf(self.A['dfco_mult'])
    @property
    def ov(self):
        o = OV.RAM_STATE - 0xFFFF0000
        return {'left': f32(self.ram, o), 'armed': self.ram[o + 4], 'on': self.ram[o + 5] == 0x5A, 'ret': f32(self.ram, o + 8)}


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines])"""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    try:
        code, L = assemble(A)
        # the user's tables only have to be in range: the ECU code is tested with the defaults, on a copy
        raw = {k: f32(rom, a) for k, a in TBL.items()}; raw.update({k: [f32(rom, a + 4 * i) for i in range(ARRAYS[k])] for k, a in ARR.items()})
        out = [k for k in TBL if not (raw[k] == raw[k] and LIMITS[k][0] - 1e-6 <= raw[k] <= LIMITS[k][1] + 1e-6)] + \
              [k for k in ARR if not all(x == x and lo - 1e-6 <= x <= hi + 1e-6 for x, (lo, hi) in zip(raw[k], ARR_LIMITS[k]))]
        check('the file\'s tables are in range', not out, ', '.join(f'{_AN[k][0] if k in _AN else k}' for k in out))
        fl = spark_floors(rom, A); sv = struct.unpack_from('>IfIf', rom, FLOOR_SAVE)
        want_lo = lowest_spark(rom)
        check('the lowest spark is the file\'s table (or the flat shift\'s, if lower), Mazda\'s kept', fl and all(abs(f32(rom, a) - want_lo) < 1e-4 for a in fl)
              and (sv[0], sv[2]) == fl and all(-40 <= x <= 0 for x in (sv[1], sv[3])), f'{fl} {sv}')
        rom = bytearray(rom); rom[OTHER] = 0                                 # (its own check further down)
        for k, a in TBL.items(): struct.pack_into('>f', rom, a, DEFAULTS[k])
        for k, a in ARR.items():
            for i, x in enumerate(ARR_DEFAULTS[k]): struct.pack_into('>f', rom, a + 4 * i, x)
        T = read_tables(rom)
        check('hooks in place', u32(rom, A['dfco_lit']) == L['TASK'] and u32(rom, OV.spark2_lit(A)) == L['SPK']
              and bytes(rom[A['spark2_site']:A['spark2_site'] + 8]) == OV.spark2_hook(A) and bytes(rom[CODE:CODE + len(code)]) == code)
        def fresh(mode=2, **tb):
            e = Emu(rom, A)
            for k, v in tb.items():
                if k in TBL: e.f(TBL[k], v)
                else:
                    for i, x in enumerate(v): e.f(ARR[k] + 4 * i, x)
            e.f(TBL['BMODE'], float(mode))
            e.call(); return e
        def run(e, n, **kw): return [e.call(**kw) for _ in range(n)]
        cruise = dict(rpm=3000.0, speed=60.0, pedal=15.0, gear=3, fuel=1.0, load=0.4)
        # ---- set-up
        e = fresh(); check('first call sets the memory up, the file\'s switches', e.b(0) == SIG and e.b(3) == SIG2 and e.b(1) == 2 and e.b(2) == 3)
        run(e, 80, **cruise); check('  steady: nothing added', all(r == 0 for r in run(e, 20, **cruise)))
        e = fresh(); e.ask(cmd_mode('Track')); e.ask(CMD_PS[0]); e.call(); kept = (e.b(1), e.b(2))
        e.rom[FILE_ID] ^= 1; e.call()
        check('another file flashed: its own switches again', kept == (3, 2) and (e.b(1), e.b(2)) == (2, 3), (kept, e.b(1), e.b(2)))
        e.rom[OTHER] = 1; e.ask(cmd_mode('Sport')); e.call()
        check('with exhaust flames in the file the burble can\'t be switched on', e.b(1) == 0 and parse_sw(e.ask(PID_SW))['mode'] == 0)
        for fill in ((0x5A, 0xA5, 0xFF, 0x00, 0x7F, SIG) if full else (0xFF, 0x00)):
            e = Emu(rom, A); e.ram[D - 0xFFFF0000:D_END - 0xFFFF0000] = bytes([fill]) * D_LEN
            sp = e.spark(); r = run(e, 3, **cruise)
            check(f'power-up with {fill:02X} in its memory: nothing odd', sp == 5.0 and max(r) == 0 and e.fuel == 1.0, f'{sp} {r}')
        if full:
            for what in ('rpm', 'pedal', 'speed', 'fuel', 'load', 'ect', 'lamm', 'lamw'):
                e = fresh(); run(e, 30, **cruise); r = run(e, 60, **{**cruise, what: float('nan')}) + run(e, 60, **cruise)
                check(f'{what} unreadable: 0-{RET_CAP:g} deg, then normal again', all(0 <= x <= RET_CAP for x in r) and r[-1] == 0, f'{max(r)} {r[-1]}')
        # ---- fuel-cut return
        def coast(e, gear, secs=1.0, **kw):
            c = dict(rpm=2500.0, speed=40.0, pedal=0.0, gear=gear, load=0.15, **kw)
            run(e, 60, **{**c, 'pedal': 10.0, 'fuel': 1.0}); run(e, round(secs / e.dt), **c, fuel=0.0); return run(e, 60, **c, fuel=1.0)
        e = fresh(); r = coast(e, 2)
        check('fuel back after a cut in 2nd: starts at FRMAX, gone in FRT', abs(r[0] - T['FRMAX']) < 0.6 and r[0] >= r[5] >= r[15] > 0
              and r[round(T['FRT'] / e.dt) + 2] == 0 and e.status == 0, f'{r[0]:.1f} {r[15]:.1f}')
        if full:
            for g, f_ in zip(range(1, 7), T['FRG']):
                r = coast(fresh(), g); check(f'  gear {g}: x{f_:g}', abs(r[0] - max(0.0, T['FRMAX'] * f_ - T['FRMAX'] * 0.011 / T['FRT'])) < 0.05, f'{r[0]:.2f}')
            check('  a cut shorter than FRCUT: nothing', max(coast(fresh(), 2, secs=0.15)) == 0)
            check('  no known gear: nothing', max(coast(fresh(), 0)) == 0)
            check('  clutch down: nothing', max(coast(fresh(), 2, clutch=1)) == 0)
            check('  in a shift: nothing', max(coast(fresh(), 2, shift=1)) == 0)
            e = fresh(); run(e, 60, **cruise); run(e, 60, rpm=2500.0, speed=40.0, pedal=0.0, gear=2, fuel=0.0)
            r = run(e, 3, rpm=2500.0, speed=40.0, pedal=0.0, gear=2, fuel=1.0); f1 = e.v('frr'); run(e, 1, rpm=2500.0, speed=40.0, pedal=40.0, gear=2, fuel=1.0)
            check('  accelerator past FRPED: gone at once', r[1] > 0 and f1 > 0 and e.v('frr') == 0, (r, f1, e.v('frr')))
            e = fresh(); e.ask(CMD_FR[0]); check('  switched off: nothing', max(coast(e, 2)) == 0 and parse_sw(e.ask(PID_SW))['fuelreturn'] is False)
        # ---- flat shift spark target
        def fsh(e, n=5, latch=1, clutch=1, speed=60.0, **kw):
            e.ram[IG.RAM_LATCH - 0xFFFF0000] = latch
            return run(e, n, rpm=6500.0, speed=speed, pedal=90.0, gear=3, clutch=clutch, load=0.9, **kw)
        e = fresh(); struct.pack_into('>f', e.rom, IG.TBL['VSPLIT'], 10.0); r = fsh(e)
        check('flat shift: the spark lands on the target (-25)', abs(e.final - T['FSTGT']) < 0.05 and abs(r[-1] - 50.0) < 0.05
              and e.status & 16, f'{e.final:.2f} {r[-1]:.2f} {e.status}')
        r = fsh(e, latch=0); check('  cut over: spark back at once', r[0] == 0 and not e.status & 16, r[:2])
        e = fresh(); struct.pack_into('>f', e.rom, IG.TBL['VSPLIT'], 10.0)
        fs0 = lambda e_: e_.v('fsr') == 0 and not e_.status & 16
        fsh(e, clutch=0); check('  clutch up (the limiter): nothing', fs0(e))
        fsh(e, speed=5.0); check('  under the split speed (launch): nothing', fs0(e))
        e2 = fresh(FSEN=0.0); struct.pack_into('>f', e2.rom, IG.TBL['VSPLIT'], 10.0); fsh(e2); check('  switched off: nothing', fs0(e2))
        e2 = fresh(FSTGT=30.0); struct.pack_into('>f', e2.rom, IG.TBL['VSPLIT'], 10.0); fsh(e2); check('  a target over the spark: nothing', fs0(e2))
        e2 = fresh(); struct.pack_into('>f', e2.rom, IG.TBL['VSPLIT'], 10.0); r = fsh(e2, base=40.0, ad1=-3.0)
        check('  the factory moves its spark: still on the target', abs(e2.final - T['FSTGT']) < 0.05, f'{e2.final:.2f}')
        # ---- launch spark target
        if u32(rom, LA_SLOT):
            def lc(e, rpm, n=4, **kw):
                e.ram[IG.RAM_LATCH - 0xFFFF0000] = 0
                kw = {'lrpm': 4000.0, 'speed': 0.0, 'pedal': 80.0, 'clutch': 1, **kw}
                return run(e, n, rpm=rpm, gear=1, load=0.3, **kw)
            def lcf(**tb):
                e_ = fresh(**tb); struct.pack_into('>f', e_.rom, IG.TBL['VSPLIT'], 10.0); return e_
            e = lcf(); lc(e, 4000.0)
            check('launch: at the launch RPM the spark is on the target (-25)', abs(e.final - T['LCTGT']) < 0.05 and e.status & 32, f'{e.final:.2f}')
            lc(e, 3500.0); check('  half way up the ramp (500 under): half way down', abs(e.final - (25.0 + T['LCTGT']) / 2) < 0.05, f'{e.final:.2f}')
            lc(e, 2900.0); check('  under the ramp: nothing', e.v('lcr') == 0 and not e.status & 32)
            lc(e, 4300.0); check('  over the launch RPM: on the target', abs(e.final - T['LCTGT']) < 0.05)
            e = lcf(LCRAMP=2000.0); lc(e, 3500.0); check('  ramp 2000: 500 under = three quarters down', abs(e.final - (25.0 + 3 * T['LCTGT']) / 4) < 0.05, f'{e.final:.2f}')
            e = lcf(); lc(e, 4000.0, clutch=0); check('  clutch up: nothing', e.v('lcr') == 0)
            e = lcf(); lc(e, 4000.0, speed=20.0); check('  over the split speed: nothing', e.v('lcr') == 0)
            e = lcf(); lc(e, 4000.0, pedal=30.0); check('  under its pedal: nothing', e.v('lcr') == 0)
            e = lcf(); lc(e, 4000.0, lrpm=0.0); check('  no launch RPM set: nothing', e.v('lcr') == 0)
            e = lcf(LCEN=0.0); lc(e, 4000.0); check('  switched off: nothing', e.v('lcr') == 0)
            e = lcf(); lc(e, 4000.0, base=38.0, ad2=2.0); check('  the factory moves its spark: still on the target', abs(e.final - T['LCTGT']) < 0.05)
        # ---- burble
        def lift(e, rpm=4500.0, top=60.0, secs=0.05, hold=1.2, to=0.0, **kw):
            """on the pedal, then off it in `secs` -> [(t since the pedal was under 5 %, retard, fuel, phase, final spark)]"""
            c = dict(rpm=rpm, speed=70.0, gear=3, load=0.5, **kw); run(e, 40, pedal=top, fuel=1.0, **c)
            n = max(1, round(secs / e.dt)); out = []; t = None
            for i in range(n + round(hold / e.dt)):
                p = max(to, top - (top - to) * (i + 1) / n); e.set(fuel=0.0 if p < 2 else 1.0)      # the factory wants its cut
                r = e.call(pedal=p, **c)
                if t is None and p < T['BSTART']: t = 0.0
                if t is not None: out.append((t, r, e.fuel, e.phase, e.final)); t += e.dt
            return out
        def length(o): return sum(e_.dt for e_, x in ((e, x) for x in o) if x[3] == 3)
        e = fresh(); o = lift(e, 4500.0); on = [x for x in o if x[3] == 3]
        def curve(xs, ys, x):
            if x <= xs[0]: return ys[0]
            for a_, b, ya, yb in zip(xs, xs[1:], ys, ys[1:]):
                if x <= b: return ya + (yb - ya) * (x - a_) / (b - a_)
            return ys[-1]
        mt = lambda rpm: curve(ARR_DEFAULTS['MAXTX'], ARR_DEFAULTS['MAXT'], rpm)
        check('burble, Sport, fast lift at 4500: starts under 5 % pedal', o[0][3] == 3 and len(on) > 5, o[:2])
        check('  lasts Ford\'s time for 4500 rpm (0.44 s)', mt(4500) == 0.44 and abs(len(on) * e.dt - 0.44) <= 2 * e.dt, f'{len(on) * e.dt:.2f}')
        check('  fuel on at lambda 1.0 (over 4000 rpm)', all(abs(x[2] - 1.0) < 1e-4 for x in on), on[3][2])
        check('  ratio 0.01: the spark lands on the target (-20)', abs(on[-1][4] - T['BTGT']) < 0.05 and abs(on[-1][1] - 45.0) < 0.05,
              f'{on[-1][4]:.2f} {on[-1][1]:.2f}')
        e2 = fresh(BTGT=5.0); o2 = [x for x in lift(e2, 4500.0) if x[3] == 3]
        check('  target 5: 20 deg back from 25', o2 and abs(o2[-1][4] - 5.0) < 0.05 and abs(o2[-1][1] - 20.0) < 0.05, o2[-1] if o2 else None)
        e2 = fresh(BTGT=0.0, CLS=[0.2] * 5); o2 = [x for x in lift(e2, 4500.0) if x[3] == 3]
        check('  target 0 and ratio 0.2: 25 x 1.91 x 0.8 / 1.72', o2 and abs(o2[-1][1] - 25 * KR * 0.8 / 1.72) < 0.05, o2[-1][1] if o2 else None)
        e2 = fresh(BTGT=30.0); o2 = lift(e2, 4500.0); o3 = [x for x in o2 if x[3] == 3]
        check('  a target over the spark: nothing held back, fuel still on', o3 and max(x[1] for x in o3) == 0 and o3[-1][2] > 0.9, o3[-1] if o3 else None)
        e2 = fresh(); o2 = lift(e2, 4500.0, hold=0.2, base=40.0, ad1=2.0, ad2=-1.0)
        check('  the factory moves its spark and adders: still on the target', o2[-1][3] == 3 and abs(o2[-1][4] - T['BTGT']) < 0.05, o2[-1])
        e2 = fresh(); lift(e2, 4500.0, hold=0.2); e2.set(base=float('nan'))
        r2 = [e2.call(rpm=4500.0, speed=70.0, gear=3, pedal=0.0, fuel=0.0) for _ in range(3)]
        check('  the spark sum unreadable (NaN): 0-60 deg', all(0 <= x <= RET_CAP for x in r2), r2)
        check('  spark ramps in at 10 /s to ratio 0.01', 0 < on[0][1] < on[3][1] < on[-1][1] and abs(on[-1][1] - 45.0) < 0.05
              and abs(on[-1][1] - on[0][1]) > 15, f'{on[0][1]:.1f} {on[-1][1]:.1f}')
        after = o[len(on):]
        check('  then the factory fuel cut, spark back within 3 calls', all(x[2] == 0 for x in after) and all(x[1] == 0 for x in after[3:]) and e.phase == 0)
        check('  the heat guard and the log see it as the overrun crackle', not e.ov['on'] and e.ov['left'] == 0)
        e = fresh(); run(e, 40, rpm=4500.0, speed=70.0, gear=3, pedal=60.0); check('  armed on the pedal', e.phase == 1 and e.ov['armed'] == 1 and e.status & 4)
        e.set(fuel=0.0); run(e, 3, rpm=4500.0, speed=70.0, gear=3, pedal=0.0)
        check('  burbling: block says on, time left, retard', e.ov['on'] and 0.3 < e.ov['left'] < 0.45 and e.ov['ret'] > 2 and e.status & 8, e.ov)
        for rpm in ((2200.0, 3000.0, 3500.0, 3750.0, 4000.0, 4250.0, 5000.0, 5500.0, 6000.0, 6800.0) if full else (3000.0, 5500.0)):
            e = fresh(); o = lift(e, rpm); on = [x for x in o if x[3] == 3]
            lam = 0.92 if rpm <= 3500 else 1.0 if rpm >= 4000 else 0.92 + 0.08 * (rpm - 3500) / 500
            check(f'  at {rpm:g} rpm: {mt(rpm):.2f} s, lambda {lam:.2f}', on and abs(len(on) * e.dt - mt(rpm)) <= 2 * e.dt
                  and abs(on[2][2] - 1 / lam) < 1e-3, f'{len(on) * e.dt:.2f} {1 / on[2][2] if on else 0:.3f}')
        e = fresh(); part = dict(rpm=3000.0, speed=60.0, gear=3, load=0.4); run(e, 40, pedal=60.0, **part)
        for i in range(10): e.call(pedal=60.0 - 3.5 * i, **part)
        run(e, 40, pedal=25.0, **part); o = [e.call(pedal=25.0 - 25.0 * i / 200, **part) for i in range(201)] + run(e, 10, pedal=0.0, **part)
        check('  a fast lift to 25 %, held, then eased off: no burble', e.phase != 3 and max(o) == 0, max(o))
        e = fresh(); o = lift(e, 4500.0, secs=1.5); check('  a slow lift (40 %/s): no burble, fuel cut as the factory\'s', all(x[3] != 3 and x[1] == 0 for x in o) and e.fuel == 0)
        if full:
            e = fresh(); o = lift(e, 4500.0, top=25.0); check('  from under 30 % pedal: no', all(x[3] != 3 for x in o))
            e = fresh(); o = lift(e, 1800.0); check('  from under 2000 rpm in Sport: no', all(x[3] != 3 for x in o))
            e = fresh(); o = lift(e, 2500.0); check('  from 2500 rpm in Sport: yes', o[0][3] == 3)
            e = fresh(mode=3); o = lift(e, 2500.0); check('  from 2500 rpm in Track (3000): no', all(x[3] != 3 for x in o))
            e = fresh(mode=3); o = lift(e, 3500.0); check('  from 3500 rpm in Track: yes', o[0][3] == 3)
            e = fresh(mode=1); o = lift(e, 4500.0, top=95.0); check('  Normal: not at 4500 rpm (7000 / 90 %)', all(x[3] != 3 for x in o))
            e = fresh(mode=1); o = lift(e, 7100.0, top=95.0); on = [x for x in o if x[3] == 3]
            check('  Normal at 7100 rpm and 95 %: yes, Ford\'s Normal spark (ratio 0.01 over 3000)', len(on) > 5 and on[-1][1] > 25)
            e = fresh(mode=1, ARMR=[1200.0, 2000.0, 3000.0], ARMP=[30.0, 30.0, 30.0]); o = lift(e, 1400.0); on = [x for x in o if x[3] == 3]
            check('  Normal\'s spark at 1400 rpm: ratio 0.4 = 45 x 1.91 x 0.6 / 1.54', on and abs(on[-1][1] - 45.0 * KR * 0.6 / 1.54) < 0.05, on[-1][1] if on else None)
            e = fresh(mode=0); o = lift(e, 4500.0); check('  Off: no', all(x[3] == 0 and x[1] == 0 for x in o) and e.ov == {'left': 0, 'armed': 0, 'on': False, 'ret': 0})
            e = fresh(); o = lift(e, 4500.0, ect=60.0); check('  coolant under 70: no', all(x[3] != 3 for x in o))
            e = fresh(); o = lift(e, 4500.0, shift=1); check('  in the upshift hold: yes, as on the Ford', any(x[3] == 3 for x in o))
            for s_ in (2, 3):
                e = fresh(); o = lift(e, 4500.0, shift=s_); check(f'  the shift controller in state {s_} (blip, anti-stall): no', all(x[3] != 3 for x in o))
            e = fresh(); o = lift(e, 4500.0, to=8.0); check('  pedal held at 8 %: waits, no burble', all(x[3] != 3 for x in o))
            e = fresh(); o = lift(e, 4500.0, hold=0.1); r = run(e, 5, rpm=4400.0, speed=70.0, gear=3, pedal=30.0, fuel=1.0)
            check('  back on the pedal: over at once, spark back in 2 calls, fuel the factory\'s', e.phase != 3 and r[2] == 0 and e.fuel == 1.0, r)
            e = fresh(); o = lift(e, 4500.0, hold=0.1); r = run(e, 5, rpm=900.0, speed=70.0, gear=3, pedal=0.0, fuel=0.0)
            check('  revs under BMIN: over', e.phase == 0 and e.fuel == 0)
            e = fresh(); run(e, 40, rpm=4500.0, speed=70.0, gear=3, pedal=60.0); e.ram[OV.RAM_STATE + 4 - 0xFFFF0000] = 0
            o = [e.call(rpm=4500.0, speed=70.0, gear=3, pedal=0.0, fuel=0.0)]; check('  the heat guard disarmed it: no burble', e.phase == 0 and e.fuel == 0)
            e = fresh(); lift(e, 4500.0, hold=0.1); e.ram[OV.RAM_STATE - 0xFFFF0000:OV.RAM_STATE - 0xFFFF0000 + 6] = bytes(6)
            e.call(rpm=4500.0, speed=70.0, gear=3, pedal=0.0, fuel=0.0); check('  the heat guard stops a running one', e.phase == 0 and e.fuel == 0)
            e = fresh(); lift(e, 4500.0, hold=0.1); e.ask(cmd_mode('Off')); e.call(rpm=4500.0, speed=70.0, gear=3, pedal=0.0, fuel=0.0)
            check('  switched off while burbling: over, the block given back empty', e.phase == 0 and e.ov == {'left': 0, 'armed': 0, 'on': False, 'ret': 0})
            e = fresh(); o = lift(e, 4500.0, hold=0.2); o2 = lift(e, 4500.0); check('  again at the next lift', o2[0][3] == 3)
        # ---- switches and log values
        has = True if PS.supported(A) else None
        e = fresh(); run(e, 5, **cruise)
        check('switches: as the file', parse_sw(e.ask(PID_SW)) == {'mode': 2, 'smooth': has, 'fuelreturn': True}, e.ask(PID_SW))
        for i, m in enumerate(MODES):
            check(f'  burble {m}', parse_sw(e.ask(cmd_mode(m)))['mode'] == i and e.b(1) == i)
        if has: check('  pedal smoothing off / on', parse_sw(e.ask(CMD_PS[0]))['smooth'] is False and parse_sw(e.ask(CMD_PS[1]))['smooth'] is True)
        if PS.installed(rom, A):
            def smoothing(cmd):                              # with the switch as this task keeps it, both on the same memory
                e_ = fresh(); e_.ask(cmd); p = PS.Emu(rom, A); p.ram[:] = e_.ram; e_.ram = p.ram
                for _ in range(8): p.step(torque=-12.0, ivs=1)
                o_ = [p.step(torque=80.0, thr=25.0) for _ in range(20)]; e_.call(); return o_, e_.status & 1
            on_, off = smoothing(CMD_PS[1]), smoothing(CMD_PS[0])
            check('  it works with the switch on, not with it off; the status says so', max(on_[0]) < 80 and on_[1] and off == ([80.0] * 20, 0), (on_, off))
        check('  fuel-cut return off / on', parse_sw(e.ask(CMD_FR[0]))['fuelreturn'] is False and parse_sw(e.ask(CMD_FR[1]))['fuelreturn'] is True)
        e.ask(cmd_mode('Track')); e.ask(CMD_PS[0]); run(e, 50, **cruise)
        check('  kept while the memory is (key-off)', parse_sw(e.ask(PID_SW)) == {'mode': 3, 'smooth': has and False, 'fuelreturn': True})
        e = fresh(); o = lift(e, 4500.0, hold=0.1)
        check('  retard and status log values', e.ask(PID_RET) == bytes([int(e.v('tot') * 4)]) and e.ask(PID_STAT) == bytes([e.status]) and e.status & 8)
        e2 = Emu(rom, A); check('  memory not set up: every one answers 0', all(e2.ask(p) == b'\x00' for p in PIDS) and e2.b(1) == 0)
        check('  other PIDs go on', all(e.ask(p) is None for p in (0x0C, 0x60, 0x6F, 0x71, 0x76, 0x78, 0x7A, 0xBF, 0xF6)))
        c = bytearray(rom); remove(c, A)
        check('removal puts every pointer back', not installed(c, A) and not PS.installed(c, A) and u32(c, A['dfco_lit']) == u32(rom, PREV_DFCO)
              and all(b == 0xFF for b in c[AREA:AREA_END])
              and (bytes(c[A['spark2_site']:A['spark2_site'] + 8]) == bytes.fromhex(A['spark2_orig']) if u32(rom, OWN_SITE)
                   else u32(c, OV.spark2_lit(A)) == u32(rom, PREV_SPARK))
              and all(abs(f32(c, a) - v) < 1e-6 for a, v in ((sv[0], sv[1]), (sv[2], sv[3]))))
    except Exception as ex:
        import traceback
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})')
    if PS.installed(rom, A): fails += PS.selftest(rom, A, full)[1]
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


def _clean(rom, A):
    r = bytearray(rom); remove(r, A); return r


# ---------------------------------------------------------------- app side
LOG = [(PID_RET, 'Drive control spark held back deg', 1, 'x,4,/', 'drv_q', 0, True),
       (PID_STAT, 'Drive control status', 1, 'x', 'drv_n', 0, True)]
CAT = 'Rev Match - Drive Control'
_TN = {'FREN': ('Fuel-Cut Return On', '0/1', 1), 'FRMAX': ('Fuel-Cut Return Spark', 'deg', 1), 'FRT': ('Fuel-Cut Return Time', 's', 0.05),
       'FRCUT': ('Fuel-Cut Return after a Cut of', 's', 0.05), 'FRPED': ('Fuel-Cut Return Not over Pedal', '%', 1),
       'PSEN': ('Pedal Smoothing On', '0/1', 1),
       'BTGT': ('Burble Spark Target (deg before TDC, at torque ratio 0.01)', 'deg', 0.5),
       'SFLOOR': ('Lowest Final Spark, Whole Engine (Ford -20, Mazda -13.5)', 'deg', 0.5),
       'FSEN': ('Flat Shift Spark Target On', '0/1', 1),
       'FSTGT': ('Flat Shift Spark Target (deg before TDC)', 'deg', 0.5),
       'LCEN': ('Launch Spark Target On', '0/1', 1), 'LCTGT': ('Launch Spark Target (deg before TDC)', 'deg', 0.5),
       'LCRAMP': ('Launch Spark Ramp from below Launch RPM', 'rpm', 50), 'LCPED': ('Launch Spark Target Pedal at least', '%', 1),
       'BMODE': ('Burble Mode (0 Off 1 Normal 2 Sport 3 Track)', 'mode', 1), 'BRATE': ('Burble Fast Lift Pedal Rate', '%/s', 1),
       'BSTART': ('Burble Starts under Pedal', '%', 0.5), 'BMIN': ('Burble Minimum', 'rpm', 100), 'BECT': ('Burble Minimum Coolant', 'C', 1),
       'TRDN': ('Burble Torque Ratio Ramp In', '/s', 1), 'TRUP': ('Burble Torque Ratio Ramp Out', '/s', 1)}
_AN = {'FRG': ('Fuel-Cut Return Share by Gear', 'x', 0.1), 'ARMR': ('Burble Arm RPM (Normal, Sport, Track)', 'rpm', 100),
       'ARMP': ('Burble Arm Pedal (Normal, Sport, Track)', '%', 1), 'LAM': ('Burble Lambda', 'lambda', 0.01),
       'CLN': ('Burble Spark Torque Ratio Normal', 'ratio', 0.01),
       'CLS': ('Burble Spark Torque Ratio Sport and Track', 'ratio', 0.01),
       'MAXT': ('Burble Longest Time', 's', 0.01)}
_fmt = lambda i: '%0.0f' if i >= 1 else '%0.1f' if i >= 0.1 else '%0.2f'
SCALINGS = ''.join(f'<scaling name="drv_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="{_fmt(i)}" min="{LIMITS[k][0]:g}" '
                   f'max="{LIMITS[k][1]:g}" inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (_, u, i) in _TN.items()) \
    + ''.join(f'<scaling name="drv_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="{_fmt(i)}" '
              f'min="{min(lo for lo, _ in ARR_LIMITS[k]):g}" max="{max(hi for _, hi in ARR_LIMITS[k]):g}" inc="{i:g}" storagetype="float" '
              f'endian="big"/>\n' for k, (_, u, i) in _AN.items()) \
    + '<scaling name="drv_rpm" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="0" max="9000" inc="100" storagetype="float" endian="big"/>\n'
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Drive Control - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="drv_{k.lower()}"/>\n' for k, (n, _, _) in _TN.items()) \
    + ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Drive Control - {n} (custom patch)" '
              f'address="{ARR[k]:x}" elements="{ARRAYS[k]}" scaling="drv_{k.lower()}"/>\n' for k, (n, _, _) in _AN.items() if k not in AXIS_OF) \
    + ''.join(f'<table level="4" type="2D" category="{CAT}" swapxy="true" name="Drive Control - {n} (custom patch)" '
              f'address="{ARR[k]:x}" elements="{ARRAYS[k]}" scaling="drv_{k.lower()}">\n'
              f'  <table type="Y Axis" name="Engine Speed" address="{ARR[AXIS_OF[k]]:x}" elements="{ARRAYS[k]}" scaling="drv_rpm"/>\n</table>\n'
              for k, (n, _, _) in _AN.items() if k in AXIS_OF)
NAMES = {'MODE': 'Burble (Ford)', 'PS': 'Pedal smoothing (Mazda, 2010 on)', 'PSTR': 'Pedal smoothing: strength (1 = Mazda\'s)', 'FR': 'Smooth fuel-cut return',
         'FRMAX': 'Fuel-cut return: spark held back at the start (deg)',
         'BTGT': 'Burble: spark target (deg before TDC)', 'FS': 'Flat shift spark target (with the ignition cut\'s flat shift)',
         'FSTGT': 'Flat shift: spark target (deg before TDC)', 'LC': 'Launch spark target (with the launch control)',
         'LCTGT': 'Launch: spark target (deg before TDC)', 'LCRAMP': 'Launch: slide down from this far under the launch RPM (rpm)'}
FORM_DEFAULTS = {'MODE': 'Sport', 'PS': True, 'PSTR': 1.0, 'FR': True, 'FRMAX': DEFAULTS['FRMAX'],
                 'BTGT': round(DEFAULTS['BTGT'], 1), 'FS': True, 'FSTGT': round(DEFAULTS['FSTGT'], 1),
                 'LC': True, 'LCTGT': round(DEFAULTS['LCTGT'], 1), 'LCRAMP': round(DEFAULTS['LCRAMP'])}
FORM_LIMITS = {**LIMITS, 'PSTR': PS.STR_RANGE}
_CORE_ST = None
_HAVE = {'on': False}


def form_of(v):
    """the tables (read_tables) -> what the apps show"""
    v = v or DEFAULTS
    return {'MODE': MODES[int(v['BMODE']) & 3], 'PS': v['PSEN'] > 0, 'PSTR': round(v.get('PSTR', 1.0), 2), 'FR': v['FREN'] > 0,
            'FRMAX': round(v['FRMAX'], 2), 'BTGT': round(v['BTGT'], 1),
            'FS': v.get('FSEN', DEFAULTS['FSEN']) > 0, 'FSTGT': round(v.get('FSTGT', DEFAULTS['FSTGT']), 1),
            'LC': v.get('LCEN', DEFAULTS['LCEN']) > 0, 'LCTGT': round(v.get('LCTGT', DEFAULTS['LCTGT']), 1),
            'LCRAMP': round(v.get('LCRAMP', DEFAULTS['LCRAMP']))}


def check_form(d):
    """what the apps show -> table values. ValueError with the reason if one is wrong"""
    m = d.get('MODE', 'Sport')
    if m not in MODES: raise ValueError(f'Drive control: the burble mode must be one of {", ".join(MODES)}')
    out = {'BMODE': float(MODES.index(m)), 'PSEN': float(bool(d.get('PS', FORM_DEFAULTS['PS']))), 'FREN': float(bool(d.get('FR'))),
           'FSEN': float(bool(d.get('FS', FORM_DEFAULTS['FS']))), 'LCEN': float(bool(d.get('LC', FORM_DEFAULTS['LC'])))}
    for k in ('FRMAX', 'BTGT') + tuple(k_ for k_ in ('PSTR', 'FSTGT', 'LCTGT', 'LCRAMP') if k_ in d):
        lo, hi = FORM_LIMITS[k]
        try: v = float(str(d[k]).replace(',', '.'))
        except (KeyError, ValueError): raise ValueError(f'Drive control: {NAMES[k]} must be a number')
        if not lo <= v <= hi: raise ValueError(f'Drive control: {NAMES[k]} must be {lo:g} to {hi:g}')
        out[k] = v
    return out


def _heat_bit(rom, A):
    """tell the heat guard (already in the file, installed before us) whether the burble is one of its parts"""
    try:
        import heatguard as HG
    except ImportError:
        return
    assert (HG.DRV_VER, HG.DRV_VERSION >> 8) == (VER, VERSION >> 8)
    if HG.installed(rom, A):                                # only its 'overrun crackle' bit: the others are as the heat guard saw them
        on = rom[OV.CODE] != 0xFF or installed(rom, A)       # (off in the file too: it can be switched on from the Live tab)
        rom[HG.INST:HG.INST + 4] = struct.pack('>I', u32(rom, HG.INST) & ~2 | 2 * on)


def attach_core():
    """wrap core.patch / state / emulate / defs_source, and add the log channels. Attach after
    flames, the heat guard and the overrun crackle inside core, before livesw.
    st['want']: None = keep what the file has, dict = these settings, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    SH.attach_core()
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def patch(rom, A, *a, **kw):
        had = read_tables(rom, A) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False and supported(A) and SH.installed(rom, A):
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'drive control not added: {ex}')
        elif want is not False and st['want'] is not None: notes.append('drive control not added: it needs the shift controller (rev-match)')
        elif had: notes.append('drive control removed')
        return notes

    def state(rom, A):
        s = _state(_clean(rom, A), A)
        s['drivectl'] = read_tables(rom, A) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(_clean(rom, A)), A, which)
        if installed(rom, A): res['drive control'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_drivectl.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- drive control -->\n' + SCALINGS + TABLES + (PS.tables_xml(A) if PS.supported(A) else ''))
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.AFTER_EDIT.append(after_edit)
    core.DEFS.GROUPS.setdefault('drivectl', [CAT, PS.CAT])
    if not any(p == PID_RET for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
        _dec = core.decode_patch
        core.decode_patch = lambda kind, b: b[0] / 4 if kind == 'drv_q' else b[0] if kind == 'drv_n' else _dec(kind, b)
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels
        log_pids = {p for p, *_ in LOG}

        def probe_patch(pt):
            res = _probe(pt); _HAVE['on'] = False
            if res[0] is not None:
                try:
                    r = LG.ask(pt, bytes([0x01, PID_SW]))
                    _HAVE['on'] = bool(r) and len(r) >= 3 and r[0] == 0x41 and r[1] == PID_SW
                except Exception:
                    pass
            return res

        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['on'] or c[1] not in log_pids]
        LG.probe_patch, LG.patch_channels = probe_patch, patch_channels
    except Exception:
        pass
    return st


# ---------------------------------------------------------------- the switches, from the apps
def decode(r):
    """a 41 65 xx / 41 6n xx answer -> {'mode', 'smooth', 'fuelreturn'}; None: not in the file on this ECU"""
    r = bytes(r or b'')
    if not r: raise ValueError('no answer from the ECU (drive control)')
    if r[0] == 0x7F or len(r) < 3 or r[0] != 0x41 or r[1] not in PIDS: return None
    return parse_sw(r[2]) or {'mode': None, 'smooth': None, 'fuelreturn': None, 'wait': True}


class Client:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, pid):
        if self.lock is None: return bytes(self.req(bytes([1, pid])) or b'')
        with self.lock: return bytes(self.req(bytes([1, pid])) or b'')

    def _byte(self, pid):
        r = self._do(pid)
        return r[2] if len(r) >= 3 and r[0] == 0x41 and r[1] == pid else None

    def status(self):
        """-> the switches + what it is doing now, or None: not in the file on this ECU"""
        r = self._do(PID_SW)
        if not r: raise ValueError('no answer from the ECU (drive control)')
        s = decode(r)
        if not s: return None
        s.update(bits=self._byte(PID_STAT) or 0)
        return s

    def _cmd(self, pid, key, val):
        s = decode(self._do(pid))
        if s is None: raise ValueError('drive control is not in the file on this ECU')
        if s.get('wait'): raise ValueError('the ECU is not ready yet (engine just switched on). Try again.')
        if s[key] != val: raise ValueError('the ECU did not take the change. Try again.')
        return self.status()

    def set_mode(self, mode):
        i = MODES.index(mode) if isinstance(mode, str) else int(mode)
        if not 0 <= i <= 3: raise ValueError(f'burble mode must be one of {", ".join(MODES)}')
        return self._cmd(0x66 + i, 'mode', i)

    def set_smooth(self, on): return self._cmd(CMD_PS[bool(on)], 'smooth', bool(on))
    def set_fuelreturn(self, on): return self._cmd(CMD_FR[bool(on)], 'fuelreturn', bool(on))


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    if s.get('wait'): return 'Waiting for the ECU (it sets up on the first engine task after power-up).'
    now = [n for b, n in ((8, 'burbling'), (4, 'burble armed'), (16, 'flat shift spark'), (32, 'launch spark'), (1, 'smoothing the pedal'), (2, 'easing the fuel back in')) if s['bits'] & b]
    return f'Burble {MODES[s["mode"]]}.' + (' ' + ', '.join(now).capitalize() + '.' if now else '')


class LiveCard:
    """the Drive control card on the Live switches tab"""
    def __init__(self, live):
        from tkinter import ttk
        self.live, self.app = live, live.app
        self.state, self.err = None, None
        make, sub = live.add_card('Drive control: burble (Ford), pedal smoothing, fuel-cut return', button=False)
        self.buttons = {}
        for key, text, w in (('fr', 'Fuel return', 11), ('ps', 'Pedal smoothing', 15)) + tuple((m, m, 6) for m in reversed(MODES)):
            b = make(text, w); b.config(command=lambda key=key: self.press(key))
            b.pack(side='right', padx=(live.T.px(4), 0)); self.buttons[key] = b
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel'); self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = Client(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def press(self, key):
        pt, s = self.app.pt, self.state
        if not s or s.get('wait') or pt is None: return
        cl = Client(pt.request, getattr(self.app, 'lock', None))
        f = (lambda: cl.set_smooth(not s['smooth'])) if key == 'ps' else (lambda: cl.set_fuelreturn(not s['fuelreturn'])) if key == 'fr' \
            else (lambda: cl.set_mode(key))

        def done(st, err):
            if err: self.state, self.err = None, str(err)
            else: self.state, self.err = st, None
            self.show()
        self.app.work(f, done=done)

    def show(self):
        s = self.state if self.app.pt is not None else None
        ok = bool(s) and not s.get('wait')
        ps, there = self.buttons['ps'], not ok or s['smooth'] is not None                 # (a file without it: no button)
        if there != bool(ps.winfo_manager()): ps.pack(side='right', padx=(self.live.T.px(4), 0), after=self.buttons['fr']) if there else ps.pack_forget()
        for key, b in self.buttons.items():
            on = ok and (s['smooth'] if key == 'ps' else s['fuelreturn'] if key == 'fr' else MODES[s['mode']] == key)
            self.live._paint(b, None if not ok else 'on' if on else 'off', {'ps': 'Pedal smoothing', 'fr': 'Fuel return'}.get(key, key))
        self.text.config(text=status_text(s, self.err) if self.app.pt is not None else 'Not connected',
                         foreground=self.live.T.ERR if self.err else self.live.T.TEXT2)


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.drive = LiveCard(app.live)


HINT = ('Burble: Ford\'s Fiesta ST logic and numbers. It arms on the pedal at speed (Sport over 2000 rpm, Track over 3000, both '
        'over 30 % pedal; Normal only over 7000 rpm and 90 %), a fast lift to under 5 % pedal starts it, and it lasts at most '
        '0.5 s (0.25 s at 6000 rpm) before the normal fuel cut. It takes the place of the overrun crackle. Pedal smoothing is '
        'Mazda\'s own from the 2010 on cars, with their numbers for your gearbox: when you open the pedal, a moment of only a little torque '
        'takes up the slack in the driveline, then the rest comes in over about 0.1 to 0.3 s, slower in the low gears. Less pedal acts at once, and '
        'with the clutch down it does nothing. Strength 1 is Mazda\'s, 0.5 half the time, 0 none. Fuel-cut return brings the '
        'torque back as a ramp when the fuel comes on after coasting. Spark target: where the burble takes the spark at Ford\'s '
        'torque ratio 0.01, in degrees before TDC (Ford: -20). Drive control also lowers the engine\'s lowest spark from '
        'Mazda\'s -13.5 to Ford\'s -20 (table "Lowest Final Spark"); taking drive control out puts Mazda\'s back. Standing still '
        'the factory\'s own limit of -10 stays. '
        'Flat shift spark target: during the ignition cut\'s flat shift the spark is taken to this (default -25, Ford\'s '
        'shift clip); the lowest spark then follows it down. Launch spark target: holding a launch, the spark slides from '
        'normal down to this over the last part of the climb to the launch RPM (default from 1000 rpm under it) and stays '
        'there. '
        'More settings: the table editor, "Rev Match - Drive Control".')


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'shiftctl' not in app.sections: return
    import sys
    mod = sys.modules.get(type(app).__module__)
    if mod is not None and 'drivectl' not in getattr(mod, 'ADDON_SECTIONS', ('drivectl',)):
        mod.ADDON_SECTIONS = mod.ADDON_SECTIONS + ('drivectl',)           # hidden for other calibrations, like the other add-ons
    app.drv_on = tk.BooleanVar(value=False)
    app.dep_rules = getattr(app, 'dep_rules', []) + [('drv_on', 'drivectl', ('rv_on',))]      # patchrm greys it out without rev-match
    app.drv_mode = tk.StringVar(value=FORM_DEFAULTS['MODE'])
    app.drv_flags = {k: tk.BooleanVar(value=True) for k in ('PS', 'FR', 'FS', 'LC')}
    app.drv_vars = {k: tk.StringVar(value=f'{FORM_DEFAULTS[k]:g}') for k in ('PSTR', 'FRMAX', 'BTGT', 'FSTGT', 'LCTGT', 'LCRAMP')}
    fr = app.make_section('drivectl', 'Drive control: Ford burble, pedal smoothing, smooth fuel-cut return (needs the shift controller)',
                          app.drv_on, parent=app.sections['revmatch'].sub).content
    ttk.Label(fr, text=NAMES['MODE']).grid(row=0, column=0, sticky='w', padx=4)
    ttk.Combobox(fr, textvariable=app.drv_mode, values=MODES, state='readonly', width=8).grid(row=0, column=1, sticky='w')
    ttk.Label(fr, text='replaces the overrun crackle; also on the Live switches tab', style='Hint.TLabel').grid(row=0, column=2, sticky='w', padx=4)
    for i, (flag, k) in enumerate((('MODE', 'BTGT'), ('PS', 'PSTR'), ('FR', 'FRMAX'), ('FS', 'FSTGT'), ('LC', 'LCTGT')), 0):
        row = [ttk.Checkbutton(fr, text=NAMES[flag], variable=app.drv_flags[flag])] if i else []
        if i: row[0].grid(row=2 * i + 1, column=0, columnspan=3, sticky='w', padx=4)
        lo, hi = FORM_LIMITS[k]
        row += [ttk.Label(fr, text='    ' + NAMES[k].split(': ')[1]), ttk.Entry(fr, textvariable=app.drv_vars[k], width=7),
                ttk.Label(fr, text=f'{lo:g} to {hi:g}', style='Hint.TLabel')]
        for c, w in enumerate(row[-3:]): w.grid(row=2 * i + 2, column=c, sticky='w', padx=0 if c == 1 else 4)
        if flag == 'PS': ps_row = row
    ttk.Label(fr, text='    ' + NAMES['LCRAMP'].split(': ')[1]).grid(row=11, column=0, sticky='w', padx=4)
    ttk.Entry(fr, textvariable=app.drv_vars['LCRAMP'], width=7).grid(row=11, column=1, sticky='w')
    ttk.Label(fr, text=f"{LIMITS['LCRAMP'][0]:g} to {LIMITS['LCRAMP'][1]:g}", style='Hint.TLabel').grid(row=11, column=2, sticky='w', padx=4)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=700).grid(row=12, column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def form():
        return {'MODE': app.drv_mode.get(), **{k: v.get() for k, v in app.drv_flags.items()}, **{k: v.get() for k, v in app.drv_vars.items()}}

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('drivectl'); f = form_of(v) if v else FORM_DEFAULTS
        app.drv_mode.set(f['MODE'])
        for k, var in app.drv_flags.items(): var.set(bool(f[k]))
        for k, var in app.drv_vars.items(): var.set(f'{f[k]:g}')
        app.drv_on.set(bool(v))
        for w in ps_row: w.grid() if app.A and PS.supported(app.A) else w.grid_remove()       # (its own software may have it)

    def save_patched():
        want = False
        if app.drv_on.get() and app.rv_on.get() and app.A and supported(app.A):
            try:
                want = check_form(form())
            except ValueError as e:
                messagebox.showerror('NC Patcher', str(e)); return
            if want['BMODE'] > 0 and hasattr(app, 'ov_on') and app.ov_on.get():
                if not messagebox.askokcancel('NC Patcher', 'The Ford burble takes the place of the overrun crackle.\n\n'
                                              'OK: the overrun crackle is taken out of this file.'): return
                app.ov_on.set(False)
        st['want'] = want
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass


import descriptions as _descriptions
_descriptions.EXTRA['drivectl'] = ('Pedal smoothing after Mazda\'s own from the 2010 on cars, and two things from the Ford Fiesta ST: its burble (a short one '
                                   'after a fast lift-off, in place of the overrun crackle) and a smooth return of the fuel after coasting.')


_core.PL.wrap(globals())
