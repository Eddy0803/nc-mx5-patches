"""Engine care: three things a modern Ford ECU does that this one doesn't.

Knock control at high revs. The factory only listens for knock up to 5250 rpm (0xBBCC4): above it the retard step is
  0xBBCB0 = 0.0 deg, so knock there pulls no timing. This raises the limit. Data only:
  - the most retard at 5500 rpm and up is lower than the factory's 8 deg (valve noise can pass for knock up there). It is
    in a table of our own, read through literal 0x4F860. The factory's table 0xBBD20 stays: it is also the fixed retard
    for a broken knock sensor (0x4FA9E).
  - the same rpm limit also gates the count that switches to the High Det maps for the rest of the drive (0x4FCE6). Its
    threshold table 0xBBDF0 is put out of reach from the factory's limit up, so that stays as the factory has it. The
    look-up (0x4FED4) takes the last point at or under the engine speed, so the table's 5500 rpm point moves to 5250.

Full-throttle fuel trim. At full throttle the factory runs open loop: the front lambda sensor is not used. This trims the
  fuel to the ECU's own target there and remembers the trim at 6 engine speeds (2000-7000 rpm).
  Target: FFFF773C, the target AIR/FUEL RATIO (14.7 in closed loop; FFFF75E8 = 1 then). PID 44 stays 1.00 at full
  throttle. Hook: the fuel loop's literal 0x17C04, outside launch pops and flames; it multiplies FFFF745C.
  The remembered trim is used whenever: open loop, target richer than 14.3, pedal at or over FTPED, 2000 rpm or more,
  clutch up (it comes in over 0.2 s). It learns only when, on top of that, for 1 s (0.7 s from 3000 rpm):
  - the sensor is ready (FFFF6E3C = 1, as the factory's closed loop needs): a cold or dead one reads exactly 1.000
  - no spark is being skipped by the ignition cut or traction control (a skipped spark reads lean), no fuel cut
  - lambda reads 0.65-1.15, and the target is not richer than the sensor can read (0.76): over 11.4
  - the target has not jumped by more than 0.3
  The trims belong to the fuel data in the file: other injector, MAF or fuel tables start them at 0
  (the stamp is made when the patches are saved).

Smart alternator. The factory holds about 14 V all the time. Flat out this lowers the target by ALDROP (never under ALMIN,
  and for ALTMAX seconds at most, then normal charging for ALREST).
  The target FFFF67C0 is worked out in 0x2FA06 and ramped from its own last value, so nothing is added to it. That routine
  has a cap (0xD82B8 = 14.3 V, used only while FFFF8F92 = 1): its two literals now point at a cap of our own (RAM) and at
  a byte that is always 1. Our cap is 99 V, or the factory's when that applies, or the lowered voltage. The routine's
  first look-up (literal 0x2FC20, the base voltage table 0x949C4) is where we work it out.

PIDs 63 and 64 (the old lean guard's, which drive control answers with 0), for the datalog:
  63  2 bytes  fuel trim in use now (0.1 %, + 32768)      64  2 bytes  target lambda (x 1000)

RAM, 64 bytes (LFJ1EE FFFF3E00; calibrations with no room in the keep-alive RAM use FFFF1680: there the trims start
  over at every key-on): +0 u32 the file's stamp  +4 u32 tick (fuel)  +8 f32 steady s  +C f32 trim in use
  +10 6 x f32 trims  +28 f32 alternator seconds used  +2C f32 seconds of normal charge left  +30 u32 tick (alternator)
  +34 f32 the last target  +38 f32 the voltage cap
Flash 0xE2000-0xE27FF, or 0xF1400-0xF1BFF where the factory uses that. The addresses above are LFJ1EE's; the other
calibrations' are in scripts/addrs.py ('care').
"""
import os, struct, zlib
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD, LY, OB, IG = LP.AD, LP.LY, LP.OB, LP.IG

VERSION = 0x454E4331                    # 'ENC1'
KEYS = ('FTPED', 'FTUP', 'FTDN', 'FTKI', 'ALPED', 'ALDROP', 'ALMIN', 'ALTMAX', 'ALREST', 'KNMAX', 'KNCAP')
DEFAULTS = {'FTPED': 50.0, 'FTUP': 10.0, 'FTDN': 5.0, 'FTKI': 1.0, 'ALPED': 70.0, 'ALDROP': 1.5, 'ALMIN': 13.0, 'ALTMAX': 15.0,
            'ALREST': 30.0, 'KNMAX': 7000.0, 'KNCAP': 5.0}
LIMITS = {'FTPED': (30.0, 100.0), 'FTUP': (0.0, 15.0), 'FTDN': (0.0, 10.0), 'FTKI': (0.1, 2.0), 'ALPED': (50.0, 100.0),
          'ALDROP': (0.0, 2.0), 'ALMIN': (12.5, 13.8), 'ALTMAX': (3.0, 30.0), 'ALREST': (10.0, 120.0),
          'KNMAX': (5250.0, 7500.0), 'KNCAP': (0.0, 8.0)}
NAMES = {'KNMAX': 'Listen for knock up to (rpm)', 'KNCAP': 'Most timing pulled from 5500 rpm up (deg)',
         'FTUP': 'Most fuel added (%)', 'FTDN': 'Most fuel taken away (%)', 'FTPED': 'Only above pedal (%)',
         'ALDROP': 'Lower the voltage by (V)', 'ALMIN': 'Never under (V)', 'ALTMAX': 'For at most (s)', 'ALPED': 'Only above pedal (%)'}
FLAGS = ('KN', 'FT', 'AL')              # the parts, in PARTS bit order
TITLES = {'KN': 'Knock control at high revs', 'FT': 'Full-throttle fuel trim', 'AL': 'Smart alternator'}
OF = {'KN': ('KNMAX', 'KNCAP'), 'FT': ('FTUP', 'FTDN', 'FTPED'), 'AL': ('ALDROP', 'ALMIN', 'ALTMAX', 'ALPED')}

HD_OFF = 9999.0
HD_RPM = 5500.0                         # the factory's rpm point our High Det cells start at
TCNT0 = 0xFFFFF430
TC_CUT = LY.RAM_TC[0] + 9               # traction control's level: not 0 for as long as it steps in
CELLS = 6
PIDS = (0x63, 0x64)
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)

u32, f32 = LP.u32, LP.f32


def supported(A):
    return AD.extra(A, 'care') is not None


def _where(A):
    x = AD.extra(A, 'care'); a = x['area']
    assert not any(b < a + 0x800 and a < e for b, e in LY.FLASH.values()), 'engine care flash overlaps a public patch'
    N = SimpleNamespace(**{k.upper(): v for k, v in x.items()}, AREA_END=a + 0x800, S=x['ram'], S_END=x['ram'] + 0x40)
    N.VER, N.PREV_FUEL, N.PREV_LOOK, N.PREV_SUP, N.PREV_DATA, N.PARTS = (a + 4 * i for i in range(6))    # PARTS: bit 0 knock, 1 fuel, 2 alternator
    N.TBL = {k: a + 0x20 + 4 * i for i, k in enumerate(KEYS)}
    N.SAVED = a + 0x60                  # factory values the knock part replaced: the rpm limit, 3 High Det threshold cells
                                        # (and the first one's rpm, HD_RPM: the same on every calibration)
    N.STAMP, N.ONE = a + 0x70, a + 0x74     # the file's fuel data; a byte that is 1
    N.MY_CAP, N.MY_CAPY = a + 0x78, a + 0x84    # our cap table: its descriptor, its 13 values
    N.CODE = a + 0xC0
    N.KN_HDX, N.KN_HDY = N.KN_HD - 0x34, N.KN_HD    # High Det threshold table; its cells at 5500, 6000, 6500 rpm:
    N.KN_HD = tuple(N.KN_HDY + 4 * i for i in (10, 11, 12))
    N.KN_HDX10 = N.KN_HDX + 40
    return N


where = AD.by_extra('care', _where)             # this calibration's addresses (scripts/addrs.py)


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    return f'''
; =============== INIT: r7 = S; memory lost, or other fuel data -> trims 0, alternator rested. Uses r0-r3
INIT:
    li r7,S
    mov.l @r7,r0
    li r1,STAMP
    mov.l @r1,r1
    cmp/eq r1,r0
    bt n_out
    mov r7,r2
    mov #16,r3
    mov #0,r0
n_1:
    mov.l r0,@r2
    add #4,r2
    dt r3
    bf n_1
    mov.l r1,@r7
n_out:
    rts
    nop

; =============== DT (r4 = where the last tick is, r5 = the most ticks) -> fr7 = seconds since then. Uses r0, r1, r3, fr0
DT:
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @r4,r0
    mov.l r3,@r4
    sub r0,r3
    cmp/hi r5,r3
    bf d_ok
    mov r5,r3
d_ok:
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr0')}
    rts
    fmul fr0,fr7
    .pool

; =============== TRIM: the fuel loop's call; whatever was there first, then FFFF745C x (1 + trim)
TRIM:
    sts.l pr,@-r15
    li r1,PREV_FUEL
    mov.l @r1,r0
    jsr @r0
    nop
    bsr INIT
    nop
    mov r7,r4
    add #4,r4
    li r5,400000
    bsr DT
    nop
    li r1,CLOSED                ; closed loop: the factory's own trims work
    mov.b @r1,r0
    cmp/eq #1,r0
    bt.far t_no
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt.far t_no
{k('AFR', 'fr4')}
{k('C_14_3', 'fr0')}
    fcmp/gt fr4,fr0             ; target richer than 14.3 (a NaN: no)
    bf.far t_no
{k('C_8', 'fr0')}
    fcmp/gt fr0,fr4
    bf.far t_no
{k('PEDAL', 'fr1')}
{k('T_FTPED', 'fr0')}
    fcmp/gt fr1,fr0
    bt.far t_no
{k('RPM', 'fr5')}
{k('C_2000', 'fr0')}
    fcmp/gt fr5,fr0
    bt.far t_no
    fsub fr0,fr5
{k('C_1000', 'fr0')}
    fdiv fr0,fr5                ; fr5 = 0..5, the cell
{k('C_4_999', 'fr0')}
    fcmp/gt fr0,fr5
    bf t_c
    fmov fr0,fr5
t_c:
    ftrc fr5,fpul
    sts fpul,r2                 ; r2 = the lower cell, 0-4
    float fpul,fr0
    fsub fr0,fr5                ; fr5 = share of the upper one
    fldi1 fr6
    fsub fr5,fr6                ; fr6 = share of the lower one
    shll2 r2
    mov r7,r5
    add #16,r5
    add r2,r5                   ; r5 -> the two trims
    mov.l @r5,r0
    bsr GOOD
    nop
    fmov fr0,fr8
    mov.l @(4,r5),r0
    bsr GOOD
    nop
    fmov fr0,fr9
    fmov fr8,fr2
    fmul fr6,fr2
    fmov fr9,fr0
    fmul fr5,fr0
    fadd fr0,fr2                ; fr2 = the trim here, %
    mov #12,r0
    fmov.s @(r0,r7),fr1         ; it comes in at 50 % a second
{k('C_25', 'fr0')}
    fcmp/gt fr1,fr0             ; outside +-25 or not a number: from 0
    bf t_rz
    fneg fr0
    fcmp/gt fr0,fr1
    bt t_r0
t_rz:
    fldi0 fr1
t_r0:
{k('C_50', 'fr0')}
    fmul fr7,fr0
    fadd fr1,fr0
    fcmp/gt fr0,fr2
    bf t_r1
    fmov fr0,fr2
    bra t_r2
    nop
t_r1:
{k('C_50', 'fr0')}
    fmul fr7,fr0
    fsub fr0,fr1
    fcmp/gt fr2,fr1
    bf t_r2
    fmov fr1,fr2
t_r2:
    mov #12,r0
    fmov.s fr2,@(r0,r7)
{k('C_100', 'fr0')}
    fdiv fr0,fr2
    fldi1 fr0
    fadd fr0,fr2
    li r1,GMUL
    fmov.s @r1,fr0
    fmul fr2,fr0
    fmov.s fr0,@r1
    mov #52,r0                  ; ---- learn: the target steady
    fmov.s @(r0,r7),fr1
    fmov.s fr4,@(r0,r7)
    fsub fr4,fr1
{k('C_0_3', 'fr0')}
    fcmp/gt fr1,fr0
    bf.far t_wait
    fneg fr1
    fcmp/gt fr1,fr0
    bf.far t_wait
{k('C_11_4', 'fr0')}
    fcmp/gt fr0,fr4             ; and not richer than the sensor can read
    bf.far t_wait
    li r1,READY                 ; the sensor ready, no spark skipped, no fuel cut, lambda sane
    mov.b @r1,r0
    cmp/eq #1,r0
    bf.far t_wait
    li r1,LATCH
    mov.b @r1,r0
    tst r0,r0
    bf.far t_wait
    li r1,TCCUT
    mov.b @r1,r0
    tst r0,r0
    bf.far t_wait
    li r1,MODE                  ; the factory's fuel mode: 0x40 the rev limiter cuts, 0x20 a cut with the short coil charge
    mov.b @r1,r0
    tst #0x60,r0
    bf.far t_wait
{k('DFCO', 'fr0')}
{k('C_0_99', 'fr1')}
    fcmp/gt fr1,fr0
    bf.far t_wait
{k('LAM', 'fr3')}
{k('C_0_65', 'fr0')}
    fcmp/gt fr0,fr3
    bf.far t_wait
{k('C_1_15', 'fr0')}
    fcmp/gt fr3,fr0
    bf.far t_wait
    mov #8,r0
    fmov.s @(r0,r7),fr1
    fldi1 fr0                   ; all that for 1 s, or 0.7 s from 3000 rpm
{k('RPM', 'fr2')}
{k('C_3000', 'fr3')}
    fcmp/gt fr2,fr3
    bt t_w
{k('C_0_7', 'fr0')}
t_w:
{k('LAM', 'fr3')}
    fcmp/gt fr0,fr1
    bt t_learn
    fldi0 fr0
    fcmp/gt fr1,fr0             ; below 0: put right
    bt.far t_wait
    fadd fr7,fr1
    fcmp/gt fr0,fr1             ; a NaN too
    bf.far t_wait
    mov #8,r0
    bra t_out
    fmov.s fr1,@(r0,r7)
    .pool
t_learn:
{k('C_14_7', 'fr0')}
    fmul fr0,fr3
    fdiv fr4,fr3
    fldi1 fr0
    fsub fr0,fr3                ; fr3 = measured / target - 1: + = lean
{k('C_100', 'fr0')}
    fmul fr0,fr3
{k('T_FTKI', 'fr0')}
    fmul fr0,fr3
    fmul fr7,fr3                ; % this call
    fmul fr3,fr6
    fadd fr8,fr6
    fmul fr3,fr5
    fadd fr9,fr5
    fmov fr6,fr0
    bsr CLIP
    nop
    fmov.s fr0,@r5
    fmov fr5,fr0
    bsr CLIP
    nop
    add #4,r5
    bra t_out
    fmov.s fr0,@r5
t_no:
    mov #0,r0
    mov.l r0,@(12,r7)
t_wait:
    mov #0,r0
    mov.l r0,@(8,r7)
t_out:
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== GOOD (r0 = a trim's bits) -> fr0 kept inside the limits; CLIP: the same for fr0. Uses r1, fr1
GOOD:
    lds r0,fpul
    fsts fpul,fr0
CLIP:
{k('T_FTUP', 'fr1')}
    fcmp/gt fr0,fr1             ; under the top (a NaN: no)
    bt g_1
    fcmp/gt fr1,fr0
    bt g_top
    fcmp/eq fr1,fr0
    bt g_1
    fldi0 fr0                   ; not a number
    rts
    nop
g_top:
    rts
    fmov fr1,fr0
g_1:
{k('T_FTDN', 'fr1')}
    fneg fr1
    fcmp/gt fr0,fr1
    bf g_2
    fmov fr1,fr0
g_2:
    rts
    nop
    .pool

; =============== LOOK (r4 = 2D table, fr4 = x) -> fr0, always the factory's. On the base voltage's look-up: our cap
LOOK:
    li r1,BASE_V
    li r0,PREV_LOOK
    mov.l @r0,r0
    cmp/eq r1,r4
    bt l_ours
    jmp @r0
    nop
l_ours:
    sts.l pr,@-r15
    jsr @r0
    nop
    fmov fr0,fr10               ; fr10 = what the factory gets back
    bsr INIT
    nop
    mov r7,r4
    add #48,r4
    li r5,4000000               ; it runs less often than the fuel loop: up to 1 s
    bsr DT
    nop
    mov #40,r0
    fmov.s @(r0,r7),fr8         ; fr8 = seconds used
{k('T_ALTMAX', 'fr1')}
    bsr RANGE
    fmov fr8,fr0
    fmov fr0,fr8
    mov #44,r0
    fmov.s @(r0,r7),fr9         ; fr9 = seconds of normal charge left
{k('T_ALREST', 'fr1')}
    bsr RANGE
    fmov fr9,fr0
    fmov fr0,fr9
{k('C_99', 'fr11')}
    li r1,CAPF                  ; fr11 = the cap: the factory's while it uses it
    mov.b @r1,r0
    cmp/eq #1,r0
    bf l_0
{k('CAP_FAC', 'fr11')}
l_0:
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt.far l_norm
{k('RPM', 'fr0')}
{k('C_1500', 'fr1')}
    fcmp/gt fr1,fr0
    bf.far l_norm
{k('PEDAL', 'fr0')}
{k('T_ALPED', 'fr1')}
    fcmp/gt fr0,fr1
    bt.far l_norm
    fldi0 fr1
    fcmp/gt fr1,fr9             ; still charging
    bt.far l_norm
{k('VOLTS', 'fr0')}
{k('C_12', 'fr3')}
    fcmp/gt fr1,fr8             ; it starts from a charged battery (13 V); once lowered, stops under 12
    bt l_2
{k('C_13', 'fr3')}
l_2:
    fcmp/gt fr3,fr0
    bf.far l_norm
    fadd fr7,fr8
{k('T_ALTMAX', 'fr1')}
    fcmp/gt fr8,fr1
    bt l_low
{k('T_ALREST', 'fr9')}
    fldi0 fr8
    bra l_store
    nop
    .pool
l_low:
{k('WISH', 'fr0')}
    fcmp/gt fr11,fr0            ; what it would be: the last pass's, capped
    bf l_3
    fmov fr11,fr0
l_3:
{k('T_ALDROP', 'fr1')}
    fsub fr1,fr0
{k('T_ALMIN', 'fr1')}
    fcmp/gt fr1,fr0             ; (a NaN: the lowest allowed)
    bt l_4
    fmov fr1,fr0
l_4:
    fcmp/gt fr0,fr11
    bf l_5
    fmov fr0,fr11
l_5:
    li r1,VDOWN                 ; and there quickly
    fmov.s @r1,fr0
{k('C_FAST', 'fr1', 'r2')}
    fcmp/gt fr0,fr1
    bf l_store
    bra l_store
    fmov.s fr1,@r1
l_norm:
    fldi0 fr1                   ; not lowered: the used seconds come back at half speed, the normal charge runs out
{k('C_HALF', 'fr0')}
    fmul fr7,fr0
    fsub fr0,fr8
    fcmp/gt fr1,fr8
    bt l_6
    fldi0 fr8
l_6:
    fsub fr7,fr9
    fcmp/gt fr1,fr9
    bt l_store
    fldi0 fr9
l_store:
    mov #40,r0
    fmov.s fr8,@(r0,r7)
    mov #44,r0
    fmov.s fr9,@(r0,r7)
    mov #56,r0
    fmov.s fr11,@(r0,r7)
    fmov fr10,fr0
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== RANGE: fr0 not in 0..fr1 -> 0. Uses fr2
RANGE:
    fldi0 fr2
    fcmp/gt fr0,fr2
    bt r_0
    fcmp/gt fr1,fr0
    bt r_0
    fcmp/eq fr0,fr0
    bt r_out
r_0:
    fldi0 fr0
r_out:
    rts
    nop

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    extu.b r5,r0
    cmp/eq #0x63,r0
    bt s_y
    cmp/eq #0x64,r0
    bt s_y
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
s_y:
    rts
    mov #0,r0
    .pool

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, r7, fr0, fr1, fpul
DATA:
    extu.b r4,r0
    cmp/eq #0x63,r0
    bt a_trim
    cmp/eq #0x64,r0
    bt a_lam
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
a_trim:
    li r2,32768
    li r1,PARTS                 ; not in this file: 0
    mov.l @r1,r0
    tst #2,r0
    bt a_put
    li r7,S
    mov.l @r7,r0
    li r1,STAMP
    mov.l @r1,r1
    cmp/eq r1,r0
    bf a_put
    mov #12,r0
    fmov.s @(r0,r7),fr0
{k('C_10', 'fr1')}
    fmul fr1,fr0
    ftrc fr0,fpul
    sts fpul,r0
    bra a_put
    add r0,r2
a_lam:
{k('AFR', 'fr0')}
{k('C_LAMK', 'fr1')}
    fmul fr1,fr0
    ftrc fr0,fpul
    sts fpul,r2
a_put:
    mov r2,r0
    shlr8 r0
    mov.b r0,@r5
    mov r2,r0
    mov.b r0,@(1,r5)
    rts
    mov #2,r0
    .pool
'''


CONSTS = {'C_TICK': 2.5e-7, 'C_14_3': 14.3, 'C_14_7': 14.7, 'C_8': 8.0, 'C_2000': 2000.0, 'C_1000': 1000.0, 'C_4_999': 4.999,
          'C_100': 100.0, 'C_0_99': 0.99, 'C_0_65': 0.65, 'C_1_15': 1.15, 'C_0_3': 0.3, 'C_0_7': 0.7, 'C_3000': 3000.0, 'C_11_4': 11.4, 'C_25': 25.0, 'C_50': 50.0, 'C_99': 99.0, 'C_HALF': 0.5, 'C_1500': 1500.0,
          'C_12': 12.0, 'C_13': 13.0, 'C_FAST': 0.03, 'C_10': 10.0, 'C_LAMK': 1000 / 14.7}


def _fpu(src):
    """LP._fpu, and what it doesn't know: fneg, fsts, fcmp/eq, and bt.far / bf.far (a branch of any distance)"""
    import re
    out = []
    for i, raw in enumerate(src.splitlines()):
        s = raw.split(';')[0].strip()
        far = re.match(r'(bt|bf)\.far\s+(\w+)$', s)
        if far:
            out += [f'    {"bf" if far[1] == "bt" else "bt"} x_far{i}', f'    bra {far[2]}', '    nop', f'x_far{i}:']; continue
        m = re.match(r'fneg\s+fr(\d+)$', s); q = re.match(r'fsts\s+fpul,fr(\d+)$', s); e = re.match(r'fcmp/eq\s+fr(\d+),fr(\d+)$', s)
        if m: raw = f'    .word {0xF04D | int(m[1]) << 8:#x}'
        elif q: raw = f'    .word {0xF00D | int(q[1]) << 8:#x}'
        elif e: raw = f'    .word {0xF004 | int(e[2]) << 8 | int(e[1]) << 4:#x}'
        out.append(raw)
    return LP._fpu('\n'.join(out))


def _assemble(A):
    N = where(A)
    sym = dict({k: getattr(N, k) for k in ('S', 'STAMP', 'PARTS', 'READY', 'WISH', 'CAPF', 'CAP_FAC', 'PREV_FUEL', 'PREV_LOOK', 'PREV_SUP', 'PREV_DATA',
                                           'CLOSED', 'AFR', 'LAM', 'DFCO', 'VOLTS', 'VDOWN', 'BASE_V')}, TCNT0=TCNT0, GMUL=N.FUEL_GMUL,
               CLUTCH=A['clutch'], PEDAL=A.get('igncut_pedal') or A['pedal_in'], RPM=A['rpm'], LATCH=IG.RAM_LATCH, TCCUT=TC_CUT, MODE=A['dwell_flag'],
               **{'T_' + n: a for n, a in N.TBL.items()})
    consts = ''.join(f'{n}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for n, v in CONSTS.items())
    code, L = sh2text.assemble(_fpu(_src()) + '\n    .align 4\n' + consts, N.CODE, sym)
    assert N.CODE + len(code) <= N.AREA_END, f'engine care code ends 0x{N.CODE + len(code):05X}'
    return code, L


assemble = AD.by_extra('care', _assemble)


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).VER) == VERSION


def read_tables(rom, A=None):
    out = {}
    for k, a in where(A or AD.bundled(rom)).TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else DEFAULTS[k]
    return out


def read_state(rom, A=None):
    """-> settings + which parts are on (KN, FT, AL). The rpm limit as it is in the factory table now: it can be edited there"""
    A = A or AD.bundled(rom); N = where(A)
    p = u32(rom, N.PARTS)
    out = {**read_tables(rom, A), **{k: bool(p >> i & 1) for i, k in enumerate(FLAGS)}}
    v = f32(rom, N.KN_RPM); lo, hi = LIMITS['KNMAX']
    if out['KN'] and lo <= v <= hi: out['KNMAX'] = v
    return out


def hd_from(rom, N):
    """the engine speed our High Det cells start at: the factory's knock limit, between that table's neighbouring points"""
    return max(5000.0, min(HD_RPM, f32(rom, N.SAVED)))


def stamp(rom, A=None):
    """a word that changes with the fuel data the trims were learned on"""
    N = where(A or AD.bundled(rom))                 # (on some calibrations the range goes round our own area)
    v = zlib.crc32(b''.join(bytes(rom[a:min(e, N.AREA)]) + bytes(rom[max(a, N.AREA_END):e]) if a < N.AREA < e else bytes(rom[a:e]) for a, e in N.FUEL_DATA))
    return v if v not in (0, 0xFFFFFFFF) else VERSION


def _follow(r, A, N, kn):
    """what is worked out from the tables: the fuel data's stamp and our knock cap table"""
    r[N.STAMP:N.STAMP + 4] = struct.pack('>I', stamp(r, A))
    if kn: r[N.MY_CAPY:N.MY_CAPY + 52] = bytes(r[N.KN_CAP:N.KN_CAP + 40]) + bytes(r[N.TBL['KNCAP']:N.TBL['KNCAP'] + 4]) * 3


def after_edit(rom, A):
    if installed(rom, A): _follow(rom, A, where(A), read_state(rom, A)['KN'])


def install(rom, A, vals=None):
    """vals: settings and KN / FT / AL (on or off). -> notes. AssertionError with the reason (file untouched) if it can't go in"""
    assert supported(A), 'engine care: not available for this calibration'
    N, r = where(A), bytearray(rom)
    v = {**DEFAULTS, **{k: True for k in FLAGS}, **(read_state(r, A) if installed(r, A) else {}), **(vals or {})}
    remove(r, A)
    if not any(v[k] for k in FLAGS): rom[:] = r; return []
    assert all(b == 0xFF for b in r[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    fuel_lit = N.FUEL_LIT
    need = ([(N.KN_LIT, N.KN_DESC), (N.KN_HDX10, u32(struct.pack('>f', HD_RPM), 0))] if v['KN'] else []) + ([(N.LOOK_LIT, N.LOOK_FN), (N.CAP_LIT, N.CAP_FAC), (N.CAPF_LIT, N.CAPF)] if v['AL'] else [])
    for at, want in need: assert u32(r, at) == want, f'engine care: 0x{at:X} holds 0x{u32(r, at):X}, not 0x{want:X}'
    code, L = assemble(A)
    sites = OB.find_sites(r); obd = bool(sites) and u32(r, sites[0]) == OB.CODE
    parts = sum(bool(v[k]) << i for i, k in enumerate(FLAGS))
    r[N.AREA:N.AREA + 24] = struct.pack('>6I', VERSION, u32(r, fuel_lit), N.LOOK_FN,
                                    *(struct.unpack_from('>2I', r, OB.ORIG_SUP) if obd else (0, 0)), parts)
    for k, a in N.TBL.items():
        lo, hi = LIMITS[k]; r[a:a + 4] = struct.pack('>f', max(lo, min(hi, float(v[k]))))
    r[N.ONE:N.ONE + 4] = b'\1' * 4
    _follow(r, A, N, v['KN'])
    r[N.CODE:N.CODE + len(code)] = code
    notes, t = [], read_tables(r, A)
    if v['KN']:
        r[N.SAVED:N.SAVED + 16] = b''.join(bytes(r[a:a + 4]) for a in (N.KN_RPM,) + N.KN_HD)
        r[N.MY_CAP:N.MY_CAP + 12] = struct.pack('>2H2I', 13, 0, N.KN_CAPX, N.MY_CAPY)
        r[N.KN_RPM:N.KN_RPM + 4] = r[N.TBL['KNMAX']:N.TBL['KNMAX'] + 4]
        for a in N.KN_HD: r[a:a + 4] = struct.pack('>f', HD_OFF)
        r[N.KN_HDX10:N.KN_HDX10 + 4] = struct.pack('>f', hd_from(r, N))
        r[N.KN_LIT:N.KN_LIT + 4] = struct.pack('>I', N.MY_CAP)
        notes.append(f'knock control up to {t["KNMAX"]:g} rpm (factory {f32(r, N.SAVED):g}), at most {t["KNCAP"]:g} deg from 5500 rpm up')
    if v['FT']:
        r[fuel_lit:fuel_lit + 4] = struct.pack('>I', L['TRIM'])
        notes.append(f'full-throttle fuel trim +{t["FTUP"]:g} / -{t["FTDN"]:g} % above {t["FTPED"]:g} % pedal')
    if v['AL']:
        r[N.LOOK_LIT:N.LOOK_LIT + 4] = struct.pack('>I', L['LOOK'])
        r[N.CAP_LIT:N.CAP_LIT + 4] = struct.pack('>I', N.S + 0x38)
        r[N.CAPF_LIT:N.CAPF_LIT + 4] = struct.pack('>I', N.ONE)
        notes.append(f'smart alternator: -{t["ALDROP"]:g} V above {t["ALPED"]:g} % pedal, never under {t["ALMIN"]:g} V, {t["ALTMAX"]:g} s at most')
    if obd: r[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    rom[:] = r
    return ['engine care: ' + '; '.join(notes)]


def remove(rom, A=None):
    """every pointer and factory value back, area erased -> True if it was there. False, and nothing changed, if something
    else has been put on top of one of our hooks since (it still needs our code)"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    ours = lambda a: N.AREA <= u32(rom, a) < N.AREA_END
    fuel_lit = N.FUEL_LIT; p = u32(rom, N.PARTS)
    if (p & 2 and not ours(fuel_lit)) or (p & 4 and not ours(N.LOOK_LIT)) or (u32(rom, N.PREV_SUP) and not ours(OB.ORIG_SUP)): return False
    if p & 2: rom[fuel_lit:fuel_lit + 4] = rom[N.PREV_FUEL:N.PREV_FUEL + 4]
    if p & 4:
        for at, was in ((N.LOOK_LIT, N.LOOK_FN), (N.CAP_LIT, N.CAP_FAC), (N.CAPF_LIT, N.CAPF)): rom[at:at + 4] = struct.pack('>I', was)
    if u32(rom, N.PREV_SUP): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    if p & 1:
        rom[N.KN_LIT:N.KN_LIT + 4] = struct.pack('>I', N.KN_DESC)
        for i, a in enumerate((N.KN_RPM,) + N.KN_HD): rom[a:a + 4] = rom[N.SAVED + 4 * i:N.SAVED + 4 + 4 * i]
        rom[N.KN_HDX10:N.KN_HDX10 + 4] = struct.pack('>f', HD_RPM)
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


# ---------------------------------------------------------------- emulator
class Emu:
    """runs this file's own code; what was behind the fuel hook is a stub that sets the multiplier to 1.1, the OBD live
    data patch behind the PIDs a stub that answers nothing; the factory's 2D look-up is worked out here"""
    SP, RET, BUF, STUB, ramp = 0xFFFFE000, 0xDEAD0, 0xFFFFE100, 0xDEA00, 0.005

    def __init__(self, rom, A=None, fill=0):
        import livesw
        self.X, self.A = livesw._cpu(), A or AD.bundled(rom)
        A = self.A; N = self.N = where(A)
        if A['cal'] != 'LFJ1EE':
            self.F32 = dict(rpm=A['rpm'], pedal=A.get('igncut_pedal') or A['pedal_in'], afr=N.AFR, lam=N.LAM, dfco=N.DFCO, volts=N.VOLTS, wish=N.WISH)
            self.U8 = {**self.U8, 'clutch': A['clutch'], 'closed': N.CLOSED, 'ready': N.READY, 'capf': N.CAPF, 'mode': A['dwell_flag']}
        self.rom, self.ram, self.t = self.X.Rom(rom), bytearray([fill]) * 0x10000, 0
        self.L = assemble(self.A)[1]
        self.rom[N.PREV_FUEL:N.PREV_FUEL + 4] = struct.pack('>I', self.STUB)
        self.rom[N.PREV_SUP:N.PREV_SUP + 8] = struct.pack('>2I', self.STUB + 4, self.STUB + 8)
        self.inputs(rpm=3000, pedal=0, clutch=0, afr=14.7, closed=1, lam=1.0, dfco=1.0, latch=0, tc=0, volts=14.0, ready=1, capf=0, wish=14.0)
        self.wf(N.VDOWN, 0.005); self.clock(0.01)

    def wr(self, a, b): o = a - 0xFFFF0000; self.ram[o:o + len(b)] = b
    def wf(self, a, v): self.wr(a, struct.pack('>f', v))
    def rf(self, a): return f32(self.ram, a - 0xFFFF0000)

    # LFJ1EE's written out, not taken from the address set: a wrong address there must fail the test
    F32 = {'rpm': 0xFFFF6D5C, 'pedal': 0xFFFF56C8, 'afr': 0xFFFF773C, 'lam': 0xFFFF6E34, 'dfco': 0xFFFF7560, 'volts': 0xFFFF6798, 'wish': 0xFFFF67B4}
    U8 = {'clutch': 0xFFFF7100, 'closed': 0xFFFF75E8, 'latch': LY.IGNCUT_LATCH, 'tc': 0xFFFFAC49, 'ready': 0xFFFF6E3C, 'capf': 0xFFFF8F92, 'mode': 0xFFFF7346}

    def inputs(self, **k):
        for n, v in k.items():
            if n in self.F32: self.wf(self.F32[n], v)
            else: self.wr(self.U8[n], bytes([v]))

    def clock(self, dt):
        self.t = (self.t + round(dt * 4e6)) & 0xFFFFFFFF; self.wr(TCNT0, struct.pack('>I', self.t))

    def run(self, pc, stop=(), **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET
        for i in range(8, 15): c.r[i] = 0x11110000 + i
        for i in range(12, 16): c.fr[i] = 100.0 + i
        for k, v in regs.items(): (c.fr if k[0] == 'f' else c.r)[int(k[1:])] = v
        c.stubs = {self.STUB: self._fuel, self.N.LOOK_FN: self._look}
        pc = c.run(pc, (self.RET, *stop))
        assert c.r[15] == self.SP and all(c.r[i] == 0x11110000 + i for i in range(8, 15)) and \
            all(c.fr[i] == 100.0 + i for i in range(12, 16)), 'a register the factory needs was changed'
        c.pc = pc
        return c

    def _back(self, c, v=0.0):
        """from a factory routine: every register it may use is changed"""
        c.r[0:8] = [0x5A5A5A5A] * 8
        for i in range(12): c.fr[i] = -777.0 if i else v
        return c.PR
    def _fuel(self, c): self.wf(self.N.FUEL_GMUL, 1.1); return self._back(c)
    def _look(self, c): return self._back(c, _look2d(self.rom, c.r[4], c.fr[4]))

    def fuel(self, dt=0.01, **k):
        """one pass of the fuel loop's call -> the factor put on what was there"""
        self.clock(dt); self.inputs(**k); self.run(self.L['TRIM'])
        return self.rf(self.N.FUEL_GMUL) / 1.1

    def volts(self, dt=0.02, x=10.0, **k):
        """one pass of the base voltage look-up at battery temperature x -> the target after our cap, V"""
        self.clock(dt); self.inputs(**k); self.wf(self.N.VDOWN, self.ramp)     # (0x32500 sets the ramp before every pass)
        v = self.run(self.L['LOOK'], r4=self.N.BASE_V, f4=x).fr[0]
        assert abs(v - _look2d(self.rom, self.N.BASE_V, x)) < 1e-6, 'the factory\'s base voltage was changed'
        return min(self.rf(self.N.WISH), self.rf(self.N.S + 0x38))

    def ask(self, pid):
        c = self.run(self.L['SUP'], stop=(self.STUB + 4,), r4=1, r5=pid)
        if c.pc != self.RET: return None
        assert c.r[0] == 0
        c = self.run(self.L['DATA'], r4=pid, r5=self.BUF); o = self.BUF - 0xFFFF0000
        return bytes(self.ram[o:o + c.r[0]])


def _look2d(rom, table, x):
    """a factory 2D table's value at x: straight lines between the points"""
    n = struct.unpack_from('>H', rom, table)[0]; px, py = struct.unpack_from('>2I', rom, table + 4)
    X, Y = struct.unpack_from(f'>{n}f', rom, px), struct.unpack_from(f'>{n}f', rom, py)
    if x <= X[0]: return Y[0]
    for i in range(n - 1):
        if x <= X[i + 1]: return Y[i] + (Y[i + 1] - Y[i]) * (x - X[i]) / (X[i + 1] - X[i])
    return Y[-1]


WOT = dict(rpm=4500, pedal=100, clutch=0, afr=12.6, closed=0, lam=12.6 / 14.7)


def _engine(e, off, secs, rpm=4500, delay=0.2, lag=0.15, afr=12.6, spike=0.0, start=1.0, dt=0.01):
    """an engine whose fuel is `off` x too lean, its sensor `delay` s late and `lag` s slow -> [fuel factor each call]"""
    line, sens, out = [start] * round(delay / dt), start, []
    for i in range(round(secs / dt)):
        f = e.fuel(dt=dt, rpm=rpm, pedal=100, clutch=0, afr=afr, closed=0, lam=max(0.759, sens)); out.append(f)
        line.append(afr / 14.7 * off / f * (1 + spike * max(0.0, 1 - i * dt / 0.3))); sens += (line.pop(0) - sens) * dt / lag
    return out


def selftest(rom, A=None, full=False):
    """-> [(ok, what)]"""
    A = A or AD.bundled(rom); N = where(A); out = []
    check = lambda what, ok, info='': out.append((bool(ok), what + (f' ({info})' if info != '' and not ok else '')))
    near = lambda a, b, t=0.003: abs(a - b) <= t
    L = assemble(A)[1]; st = read_state(rom, A); fuel_lit = N.FUEL_LIT
    check('hooks in place', (u32(rom, fuel_lit) == L['TRIM']) == st['FT'] and
          [u32(rom, a) for a in (N.LOOK_LIT, N.CAP_LIT, N.CAPF_LIT)] == ([L['LOOK'], N.S + 0x38, N.ONE] if st['AL'] else [N.LOOK_FN, N.CAP_FAC, N.CAPF]))
    check('the fuel data\'s stamp', u32(rom, N.STAMP) not in (0, 0xFFFFFFFF))     # (tables edited since: a new one at the next save)
    if st['KN']:
        d = u32(rom, N.KN_LIT); n, ty, px, py = struct.unpack_from('>2H2I', rom, d); cap = [f32(rom, py + 4 * i) for i in range(13)]
        check('knock: our cap table', d == N.MY_CAP and (n, ty, px) == (13, 0, N.KN_CAPX) and cap[:10] == [f32(rom, N.KN_CAP + 4 * i) for i in range(10)]
              and cap[10:] == [f32(rom, N.TBL['KNCAP'])] * 3, cap)
        check('  the limit, and High Det left as the factory has it from its limit up', 5250 <= f32(rom, N.KN_RPM) <= 7500 and
              [f32(rom, N.KN_HDX + 4 * i) for i in (9, 10, 11, 12)] == [5000, hd_from(rom, N), 6000, 6500] and [f32(rom, N.KN_HDY + 4 * i) for i in (10, 11, 12)] == [9999] * 3
              and f32(rom, N.KN_HDY + 36) < 100)
    # the tests run on the default settings, all parts on: the file's own only have to be inside their limits
    base = bytearray(rom)
    for k, a in N.TBL.items(): base[a:a + 4] = struct.pack('>f', DEFAULTS[k])
    base[N.PARTS:N.PARTS + 4] = b'\0\0\0\7'
    E = lambda fill=0: Emu(base, A, fill)
    own = struct.pack('>I', u32(base, N.STAMP)); cells = lambda e: [e.rf(N.S + 0x10 + 4 * i) for i in range(6)]

    def with_trims(*v):
        e = E(); e.wr(N.S, own)
        for i, x in enumerate(v): e.wf(N.S + 0x10 + 4 * i, x)
        return e

    def settled(e, **k):
        """the factor after the trim has come in, nothing learned (a spark is being skipped)"""
        for _ in range(30): x = e.fuel(**{**WOT, 'latch': 1, **k})
        return x

    # ---- fuel: what it learns
    for fill in (0x00, 0xFF, 0x5A):
        e = E(fill); e.inputs(rpm=3000, pedal=0, clutch=0, afr=14.7, closed=1, dfco=1.0, latch=0, tc=0, ready=1)
        check(f'memory left at {fill:02X}: nothing added', all(near(e.fuel(**WOT), 1, 1e-6) for _ in range(5)))
    for rpm, t in ((2500, 1.0), (2950, 1.0), (3050, 0.7), (5000, 0.7)):
        e = E(); r = [e.fuel(**{**WOT, 'rpm': rpm, 'lam': 1.0}) for _ in range(130)]; first = next((i for i, x in enumerate(r) if x > 1 + 1e-6), 999) * 0.01
        check(f'{rpm} rpm: starts to learn after {t:g} s', near(first, t, 0.05), first)
    for rpm, at in ((2250, (0, .75)), (2750, (0, .25)), (4500, (2, .5)), (6900, (4, .1))):
        e = E(); [e.fuel(**{**WOT, 'rpm': rpm, 'lam': 0.9}) for _ in range(200)]; c = cells(e); i, w = at
        check(f'{rpm} rpm: learned in its own two cells, by their share', near(c[i] / (c[i] + c[i + 1]), w, 0.02) and sum(map(abs, c)) == abs(c[i]) + abs(c[i + 1]), c)
    e = E(); [e.fuel(**{**WOT, 'rpm': 3000, 'lam': 0.9}) for _ in range(71)]; a = cells(e)[1]; [e.fuel(**{**WOT, 'rpm': 3000, 'lam': 0.9}) for _ in range(100)]
    check('5 % lean: 5 % a second', near(cells(e)[1] - a, 5.0, 0.3), cells(e)[1] - a)
    e = E()
    for _ in range(3000): x = e.fuel(**{**WOT, 'lam': 1.1})
    check('never more than the limit up', near(x, 1.10) and max(cells(e)) <= 10.0001, x)
    check('  the log value', e.ask(0x63) in (struct.pack('>H', 32768 + 100), struct.pack('>H', 32768 + 99)), e.ask(0x63).hex())
    check('  target lambda in the log', near(int.from_bytes(e.ask(0x64), 'big') / 1000, 12.6 / 14.7, 0.002))
    check('foot off: the factory fuel at once', near(e.fuel(pedal=0, afr=14.7, closed=1), 1, 1e-6))
    x = e.fuel(**WOT); check('  back at full throttle: comes in at 50 % a second', near(x, 1.005, 1e-4), x)
    check('  and it is remembered', near(settled(e), 1.10)); e.fuel(pedal=0, afr=14.7, closed=1)
    e.clock(100); check('  key off and on (memory kept): remembered', near(settled(e), 1.10))
    e.rom[N.STAMP:N.STAMP + 4] = b'\x12\x34\x56\x78'; check('  other fuel data flashed: starts at 0', near(settled(e), 1, 1e-6))
    e = E()
    for _ in range(3000): x = e.fuel(**{**WOT, 'lam': 0.76})
    check('rich: takes fuel away, never more than the limit down', near(x, 0.95) and min(cells(e)) >= -5.0001, x)
    # ---- fuel: engines with a late, slow sensor
    r = _engine(E(), 1.06, 12); check('an engine 6 % short: ends on target', near(r[-1], 1.06, 0.005), r[-1]); check('  without going far over', max(r) < 1.08, max(r))
    r = _engine(E(), 1.06, 12, rpm=2100, delay=0.35, lag=0.2); check('  the same at 2100 rpm, slower sensor', near(r[-1], 1.06, 0.008) and max(r) < 1.085, (r[-1], max(r)))
    for rpm, delay, secs in ((2500, 0.3, 0.8), (4000, 0.2, 0.8), (6000, 0.12, 0.6)):
        e = E()
        for _ in range(12):
            _engine(e, 1.0, secs, rpm=rpm, delay=delay, spike=0.1); [e.fuel(pedal=5, afr=14.7, closed=1, lam=1.0) for _ in range(50)]
        check(f'a good engine, 12 short stabs at {rpm} rpm: under 1 % learned', max(map(abs, cells(e))) < 1.0, cells(e))
    # ---- fuel: when it must not work
    for name, k in (('clutch down (launch control, flat shift)', {'clutch': 1}), ('closed loop', {'closed': 1}), ('pedal at 49 %', {'pedal': 49}),
                    ('1990 rpm', {'rpm': 1990}), ('target 14.4', {'afr': 14.4}), ('target 7.9', {'afr': 7.9}), ('target not a number', {'afr': float('nan')})):
        e = with_trims(4, 4, 4, 4, 4, 4); r = [e.fuel(**{**WOT, 'lam': 1.0, **k}) for _ in range(150)]
        check(f'{name}: fuel left alone', all(near(x, 1, 1e-6) for x in r) and cells(e) == [4] * 6, r[-1])
    for name, k in (('pedal at 51 %', {'pedal': 51}), ('2010 rpm', {'rpm': 2010}), ('target 14.2', {'afr': 14.2})):
        check(f'{name}: the trim is used', near(settled(with_trims(4, 4, 4, 4, 4, 4), **k), 1.04))
    for name, k in (('a cold or dead sensor (reads 1.000)', {'ready': 0, 'lam': 1.0}), ('ignition cut skipping sparks', {'latch': 1}), ('traction control in action', {'tc': 1}),
                    ('fuel cut', {'dfco': 0.0}), ('the rev limiter cutting', {'mode': 0x40}), ('a cut with the short coil charge', {'mode': 0x20}), ('lambda reads 1.16 (a misfire)', {'lam': 1.16}), ('lambda reads 0.64', {'lam': 0.64}), ('lambda reads 0', {'lam': 0.0}),
                    ('lambda not a number', {'lam': float('nan')}), ('target richer than the sensor can read (11.3)', {'afr': 11.3})):
        e = E(); r = [e.fuel(**{**WOT, 'lam': 1.0, **k}) for _ in range(200)]
        check(f'{name}: learns nothing', cells(e) == [0] * 6, cells(e))
    for name, k in (('target 11.5', {'afr': 11.5, 'lam': 0.9}), ('lambda 1.14', {'lam': 1.14}), ('lambda 0.66', {'lam': 0.66})):
        e = E(); [e.fuel(**{**WOT, **k}) for _ in range(200)]; check(f'{name}: learns', any(cells(e)))
    for name, k in (('a skipped spark', {'latch': 1}), ('the target moving by 0.5', {'afr': 13.1}), ('the foot off', {'pedal': 10}), ('traction control', {'tc': 1}), ('the rev limiter', {'mode': 0x40})):
        e = E(); [e.fuel(**{**WOT, 'lam': 0.9}) for _ in range(150)]; e.fuel(**{**WOT, 'lam': 0.9, **k}); a = cells(e)
        more = k if 'afr' in k else {'latch': 0, 'tc': 0, 'mode': 4}
        [e.fuel(**{**WOT, 'lam': 0.9, **more}) for _ in range(66)]; b = cells(e); [e.fuel(**{**WOT, 'lam': 0.9, **more}) for _ in range(20)]
        check(f'after {name}: 0.7 s before it learns again', a == b != cells(e), (a, b))
    got = [settled(with_trims(0, 1, 2, 3, 4, 5), rpm=r) for r in (2000, 2500, 3000, 5000, 6500, 7000, 7600)]
    check('trims by engine speed', all(near(a, 1 + b / 100, 2e-4) for a, b in zip(got, (0, .5, 1, 3, 4.5, 5, 5))), got)
    for bad in (float('nan'), 1e9, -1e9, float('inf')):
        x = settled(with_trims(*[bad] * 6)); check(f'a trim of {bad} in memory: inside the limits', 0.9499 <= x <= 1.1001, x)
        e = with_trims(4, 4, 4, 4, 4, 4); e.wf(N.S + 0x0C, bad); x = e.fuel(**WOT); check('  the one in use too', 0.94 <= settled(e) <= 1.1001 and near(settled(e), 1.04), x)
    e = with_trims(4, 4, 4, 4, 4, 4); settled(e); e.rom[N.PARTS + 3] = 5; check('fuel trim not in the file: the log says 0', e.ask(0x63) == b'\x80\0', e.ask(0x63).hex())

    # ---- alternator
    others = [t for t in (N.BASE_V + 12 * i for i in range(1, 9)) if 2 <= struct.unpack_from('>H', base, t)[0] <= 32 and all(0xB0000 <= u32(base, t + i) < 0xF4000 for i in (4, 8))]
    flat = dict(pedal=100, rpm=5000)
    e = E(); check('normal driving: no cap', near(e.volts(pedal=20), 14.0, 1e-4) and e.rf(N.S + 0x38) == 99)
    check('  the factory\'s 14.3 V cap while it uses it', near(E().volts(pedal=20, wish=14.8, capf=1), f32(base, N.CAP_FAC), 1e-4) and near(E().volts(pedal=20, wish=14.8), 14.8, 1e-4))
    check('the other look-ups pass through', others and all(near(e.run(L['LOOK'], r4=t, f4=30.0).fr[0], _look2d(base, t, 30.0), 1e-6) for t in others))
    e = E(); x = e.volts(**flat, wish=14.8); check('flat out: 1.5 V lower', near(x, 13.3, 1e-3), x); check('  with the fast ramp', near(e.rf(N.VDOWN), 0.03, 1e-6))
    e = E(); e.ramp = 0.2; e.volts(**flat); check('  a faster factory ramp stays', near(e.rf(N.VDOWN), 0.2, 1e-6))
    check('  never under 13 V', near(E().volts(**flat, wish=14.0), 13.0, 1e-3) and near(E().volts(**flat, wish=14.4), 13.0, 1e-3))
    check('  a target already under that stays', near(E().volts(**flat, wish=12.7), 12.7, 1e-3))
    for name, k in (('pedal at 69 %', {'pedal': 69}), ('1490 rpm', {'rpm': 1490}), ('clutch down', {'clutch': 1}), ('battery at 12.9 V', {'volts': 12.9})):
        check(f'{name}: normal', near(E().volts(**{**flat, 'wish': 14.8, **k}), 14.8, 1e-4))
    for name, k in (('pedal at 71 %', {'pedal': 71}), ('1510 rpm', {'rpm': 1510}), ('battery at 13.1 V', {'volts': 13.1})):
        check(f'{name}: lowered', near(E().volts(**{**flat, 'wish': 14.8, **k}), 13.3, 1e-3))
    for dt in (0.02, 0.4):
        e = E(); n = m = 0
        while e.volts(dt=dt, **flat, wish=14.8) < 14 and n < 5000: n += 1
        while e.volts(dt=dt, **flat, wish=14.8) > 14 and m < 5000: m += 1
        check(f'15 s at most, then 30 s normal ({dt:g} s a pass)', near(n * dt, 15, 2.1 * dt) and near(m * dt, 30, 2.1 * dt), (n * dt, m * dt))
    e = E(); [e.volts(dt=0.1, **flat) for _ in range(100)]; [e.volts(dt=0.1, pedal=10) for _ in range(100)]; n = 0
    while e.volts(dt=0.1, **flat, wish=14.8) < 14 and n < 500: n += 1
    check('10 s used, 10 s normal: 10 s to go', near(n * 0.1, 10, 0.3), n * 0.1)
    e = E(); e.volts(**flat, wish=14.8); check('once lowered it goes on at 12.6 V', e.volts(**flat, wish=14.8, volts=12.6) < 14); check('  and stops under 12 V', near(e.volts(**flat, wish=14.8, volts=11.9), 14.8, 1e-4))
    for fill in (0xFF, 0x5A):
        e = E(fill); e.inputs(rpm=3000, pedal=20, clutch=0, volts=14.0, capf=0, wish=14.0); check(f'memory left at {fill:02X}: normal', near(e.volts(), 14.0, 1e-4))
    for bad in (float('nan'), 1e9, -5.0):
        e = E(); e.volts(); e.wf(N.S + 0x28, bad); e.wf(N.S + 0x2C, bad); x = e.volts(**flat, wish=14.8); check(f'{bad} in its memory: put right', near(x, 13.3, 1e-3), x)
    check('other PIDs go on to the OBD live data patch', all(E().ask(p) is None for p in (0x0C, 0x61, 0x62, 0x65, 0x7F)))
    # ---- tables changed by hand in the table editor (core.after_edit)
    c = bytearray(rom); after_edit(c, A); was = bytes(c); after_edit(c, A); check('nothing edited: nothing changes', c == was)
    for a in range(N.KN_CAP, N.KN_CAP + 52, 4): c[a:a + 4] = struct.pack('>f', 3.0)
    c[N.TBL['KNCAP']:N.TBL['KNCAP'] + 4] = struct.pack('>f', 2.0); after_edit(c, A)
    check('KR Max and the high-rev limit edited: used', not st['KN'] or [f32(c, N.MY_CAPY + 4 * i) for i in range(13)] == [3.0] * 10 + [2.0] * 3)
    a = N.FUEL_DATA[0][0]; c[a] ^= 1; after_edit(c, A); check('fuel data edited: the trims start over', u32(c, N.STAMP) != u32(was, N.STAMP))
    c = bytearray(rom); gone = remove(c, A)
    check('removal puts every pointer and value back', gone and not installed(c, A) and not N.AREA <= u32(c, fuel_lit) < N.AREA_END and
          [u32(c, a) for a in (N.LOOK_LIT, N.CAP_LIT, N.CAPF_LIT, N.KN_LIT)] == [N.LOOK_FN, N.CAP_FAC, N.CAPF, N.KN_DESC] and f32(c, N.KN_HDX10) == HD_RPM and max(f32(c, a) for a in N.KN_HD) < 100)
    return out


def selftest_result(rom, A=None):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save."""
    try:
        fails = [f'FAIL  {what}' for ok, what in selftest(rom, A) if not ok]
    except Exception as ex:
        import traceback
        fails = [f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})']
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- app side
LOG = [(0x63, 'Full-throttle fuel trim %', 2, 'x,32768,-,10,/', 'enc_t', 0, True),
       (0x64, 'ECU lambda aim', 2, 'x,1000,/', 'enc_l', 0, True)]
CAT = 'Engine Care'
_FULL = {'FTPED': ('Fuel Trim Only above Pedal', '%', 1), 'FTUP': ('Most Fuel Added at Full Throttle', '%', 0.5),
         'FTDN': ('Most Fuel Taken Away at Full Throttle', '%', 0.5), 'FTKI': ('Fuel Trim Learning Speed', '1/s', 0.1),
         'ALPED': ('Alternator Lowered above Pedal', '%', 1), 'ALDROP': ('Alternator Voltage Lowered by', 'V', 0.1),
         'ALMIN': ('Alternator Voltage Never under', 'V', 0.1), 'ALTMAX': ('Alternator Lowered for at Most', 's', 1),
         'ALREST': ('Normal Charging after That', 's', 1)}
SCALINGS = ''.join(f'<scaling name="enc_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="%0.1f" min="{LIMITS[k][0]:g}" max="{LIMITS[k][1]:g}" '
                   f'inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (_, u, i) in _FULL.items())


def tables_xml(A):
    return ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Engine Care - {n} (custom patch)" '
                 f'address="{where(A).TBL[k]:x}" elements="1" scaling="enc_{k.lower()}"/>\n' for k, (n, _, _) in _FULL.items())


_CORE_ST = None
_HAVE = {'on': False}


def attach_core():
    """wrap core.patch / state / emulate / defs_source, and add the log channels. Attach after every other add-on (it goes
    round launch pops' and flames' fuel hooks and in front of the PIDs). st['want']: None = keep what the file has, dict =
    these settings, False = take it out"""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = read_state(rom, A) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False and supported(A) and any({**{k: True for k in FLAGS}, **(had or {}), **want}[k] for k in FLAGS):
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'engine care not added: {ex}')
        elif had: notes.append('engine care removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['enginecare'] = read_state(rom, A) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['engine care'] = selftest_result(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_enginecare.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- engine care -->\n' + SCALINGS + tables_xml(A))
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.AFTER_EDIT.append(after_edit)
    core.DEFS.GROUPS.setdefault('enginecare', [CAT])
    if not any(p == PIDS[0] for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
        _dec = core.decode_patch
        core.decode_patch = lambda kind, b: (int.from_bytes(b[:2], 'big') - 32768) / 10 if kind == 'enc_t' else \
            int.from_bytes(b[:2], 'big') / 1000 if kind == 'enc_l' else _dec(kind, b)
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels

        def probe_patch(pt):
            res = _probe(pt); _HAVE['on'] = False
            if res[0] is not None:
                try:                                            # (drive control alone answers 63 with zeros)
                    r = bytes(LG.ask(pt, bytes([0x01, PIDS[0]])) or b'')
                    _HAVE['on'] = len(r) >= 4 and r[0] == 0x41 and r[1] == PIDS[0] and r[2] in (0x7F, 0x80)
                except Exception:
                    pass
            return res

        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['on'] or c[1] not in PIDS]
        LG.probe_patch, LG.patch_channels = probe_patch, patch_channels
    except Exception:
        pass
    return st


def check_form(d):
    """{KN, FT, AL: on or off, settings as typed} -> the same as numbers. ValueError with the reason if one is wrong"""
    out = {k: bool(d.get(k)) for k in FLAGS}
    for part, keys in OF.items():
        for k in keys:
            lo, hi = LIMITS[k]; what = f'Engine care, {TITLES[part].lower()}: "{NAMES[k]}"'
            try: v = float(str(d[k]).replace(',', '.'))
            except (KeyError, ValueError): raise ValueError(f'{what} must be a number')
            if not lo <= v <= hi: raise ValueError(f'{what} must be {lo:g} to {hi:g}')
            out[k] = v
    return out


HINTS = {'KN': 'The factory stops reacting to knock above 5250 rpm. This keeps pulling timing up there when the knock sensor hears it.',
         'FT': 'The factory does not use the lambda sensor at full throttle. This corrects the fuel to the ECU\'s own target there and '
               'remembers it. It does not learn while sparks are being skipped (launch control, flat shift, rev limiter).',
         'AL': 'Lowers the charging voltage flat out, so the alternator takes less power, then charges normally again.'}


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.enc_on = tk.BooleanVar(value=False)
    app.enc_flags = {k: tk.BooleanVar(value=True) for k in FLAGS}
    app.enc_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in NAMES}
    fr = app.make_section('enginecare', 'Engine care: knock control at high revs, full-throttle fuel trim, smart alternator', app.enc_on).content
    row = 0
    for part, keys in OF.items():
        ttk.Checkbutton(fr, text=TITLES[part], variable=app.enc_flags[part]).grid(row=row, column=0, columnspan=3, sticky='w', padx=4, pady=(6, 0))
        ttk.Label(fr, text=HINTS[part], style='Hint.TLabel', wraplength=760).grid(row=row + 1, column=0, columnspan=3, sticky='w', padx=(26, 4))
        row += 2
        for k in keys:
            ttk.Label(fr, text=NAMES[k]).grid(row=row, column=0, sticky='w', padx=(26, 4))
            ttk.Entry(fr, textvariable=app.enc_vars[k], width=7).grid(row=row, column=1, sticky='w')
            ttk.Label(fr, text=f'{LIMITS[k][0]:g} to {LIMITS[k][1]:g}', style='Hint.TLabel').grid(row=row, column=2, sticky='w', padx=4)
            row += 1
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('enginecare')
        for k, var in app.enc_vars.items(): var.set(f'{round((v or DEFAULTS)[k], 3):g}')
        for k, var in app.enc_flags.items(): var.set(v[k] if v else True)
        app.enc_on.set(bool(v))

    def save_patched():
        want = False
        if app.enc_on.get() and app.A and supported(app.A):
            try:
                want = check_form({**{k: v.get() for k, v in app.enc_vars.items()}, **{k: v.get() for k, v in app.enc_flags.items()}})
            except ValueError as e:
                messagebox.showerror('NC Patcher', str(e)); return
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


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['enginecare'] = ('Pulls timing for knock above 5250 rpm too (the factory stops there), corrects the fuel at full throttle '
                                     'with the lambda sensor, and lowers the alternator\'s load when you are flat out.')


_core.PL.wrap(globals())
