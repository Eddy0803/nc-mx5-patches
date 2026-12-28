"""Launch pops (LFJ1EE, and every calibration ported for the Ford-derived extras; the addresses below are LFJ1EE's): launch control that holds like a tuned VW / Audi.

The plain launch cut drops every spark above Launch RPM and brings them all back 100 rpm lower: a slow bounce. Near the
launch RPM this fires a few cylinders, skips a few, over and over, at a set number of pops a second, and picks how many
fire so the revs stand still. The sparks that fire get extra retard, so the exhaust stays hot and the skipped
cylinders' fuel goes off in it.

Each pop is a block of P firings (P = rpm / 30 / pops a second). At the start of a block:
    e = rpm - Launch RPM + lead * (rpm - rpm one block ago)
    share -= KI * the last block's sum of (rpm - Launch RPM)   (kept between 2 and 80 %)
    fire = share * P - e * KF + what rounding left over
The first `fire` firings of the block spark, the rest are skipped.

It runs while: ignition cut on, Launch RPM set (the live switches' value counts), clutch in, slower than the split speed,
pedal at or above the pops pedal %, coolant not over 110 C, rpm above Launch RPM - window, and less than the time limit
so far in this clutch press. Otherwise everything goes on to what was there before (the plain launch cut). Above
Launch RPM + ceiling every firing is skipped.

Where it hooks in (all put back on removal):
  - the cut chain, just before the ignition cut's coil hook: fsplus's jump to 0xFF400, or the COP coil literal without
    fsplus. Skipping = return (the per-firing dwell cut then cuts this firing); firing = the chain's own pass exit.
    It needs the per-firing dwell cut (cutchain): on this ECU the COP literal itself never runs.
  - the coil charge time FFFF4D98 (u16, 4 us) is also written here, in the same call that plans the firing, so a skip
    or a spark is never one firing late.
  - the spark-sum literal: the previous hook runs first, then the extra retard is added while the pops run.
  - private mode $01 PIDs in front of the OBD live data patch's pointers: BF = status, and arms the PID right after it;
    9C 9D 9E 9F B6 EE EF F0 = pops off, 8, 10, 12, 15, 18, 21, 25 a second.
  - the fuel loop's call to 0x42D26 (literal 0x17C04), which sets the global fuel multiplier FFFF745C from the file
    just before the three pulse-width routines (0x42D38, 0x42D9E, 0x42E04) multiply by it: while the pops hold, the
    multiplier is raised by the extra fuel %, so the mixture runs a little rich. Nothing else reads FFFF745C.
It took the place of fsplus's launch crackle (skip 1 in N, which couldn't hold the revs): that is withdrawn.

Flash 0xE7800-0xE7FFF. RAM FFFF3C50-3C6F (keep-alive, behind multimap's): +0 u32 the chosen pops a second
(0x50, file's default, Hz, ~Hz; anything else = the file's default), the rest is working data set up at each start.
"""
import os, re, struct

import core as _core
import sh2text
import fsplus as FX

SA, AD, IG, RI, LY = FX.SA, FX.AD, FX.IG, FX.RI, FX.LY
OB = FX._load('scripts/build_obdpid.py', 'build_obdpid')

AREA, AREA_END = 0xE7800, 0xE8000
PREV_CHAIN, PREV_SPARK, PREV_SUP, PREV_DATA, SLOT_LA, SLOT_EN, HOOK, VER = (AREA + 4 * i for i in range(8))
TBL = {'HZ': AREA + 0x20, 'RET': AREA + 0x24, 'PED': AREA + 0x28, 'TMAX': AREA + 0x2C, 'WIN': AREA + 0x30,
       'CEIL': AREA + 0x34, 'FF0': AREA + 0x38, 'KF': AREA + 0x3C, 'KI': AREA + 0x40, 'TD': AREA + 0x44,
       'FUEL': AREA + 0x48}
PREV_FUEL = AREA + 0x4C                 # the fuel loop's routine (0x42D26); 0xFFFFFFFF in files without extra fuel
FUEL_LIT, FUEL_FN, GMUL = 0x17C04, 0x42D26, 0xFFFF745C
CODE = AREA + 0x60
VERSION = 0x4C435031                    # 'LCP1'
HZS = (0, 8, 10, 12, 15, 18, 21, 25)
HZ_PIDS = (0x9C, 0x9D, 0x9E, 0x9F, 0xB6, 0xEE, 0xEF, 0xF0)
PID = 0xBF
DEFAULTS = {'HZ': 15.0, 'RET': 25.0, 'PED': 60.0, 'TMAX': 5.0, 'WIN': 300.0, 'CEIL': 150.0,
            'FF0': 0.25, 'KF': 0.010, 'KI': 0.00008, 'TD': 0.5, 'FUEL': 10.0}
LIMITS = {'HZ': (8.0, 25.0), 'RET': (0.0, 30.0), 'PED': (30.0, 100.0), 'TMAX': (1.0, 10.0), 'WIN': (100.0, 600.0),
          'CEIL': (100.0, 400.0), 'FF0': (0.05, 0.8), 'KF': (0.001, 0.03), 'KI': (0.0, 0.001), 'TD': (0.0, 2.0),
          'FUEL': (0.0, 25.0)}
NAMES = {'HZ': 'Pops a second', 'RET': 'Extra retard (deg)', 'PED': 'Only above pedal %', 'TMAX': 'Stops after (seconds)',
         'FUEL': 'Extra fuel (%)'}
S = 0xFFFF3C50
DWELL_RAM = 0xFFFF4D98                  # coil charge time, u16 x 4 us (written by 0x50D40, read by the scheduler 0x9E4E)
PASS_LIT = 0xFF538                      # the coil hook's pass exit: 0x9DD0, or the per-firing dwell cut's PASS
LA_TBL, EN_TBL = IG.TBL['LAUNCH'], IG.TBL['EN']
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'launch pops flash overlaps a public patch'
assert not any(lo <= p <= hi for p in HZ_PIDS + (PID,) for lo, hi in OB.RANGES)

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]
f32 = lambda b, a: struct.unpack_from('>f', b, a)[0]


def supported(A):
    return FX.supported(A)


def fuel(A=None):
    """-> (the fuel loop's literal, the factory routine it calls), per calibration (LFJ1EE: 0x17C04, 0x42D26)"""
    A = A or AD.LFJ1EE
    return A.get('fuel_lit') or FUEL_LIT, A.get('fuel_fn') or FUEL_FN


def gmul(A=None):
    """the global fuel multiplier (LFJ1EE FFFF745C)"""
    return (A or AD.LFJ1EE).get('fuel_gmul') or GMUL


def dwell_ram(A=None):
    """the coil charge time, u16 x 4 us (LFJ1EE FFFF4D98)"""
    return (A or AD.LFJ1EE).get('dwell_ram') or DWELL_RAM


# ---------------------------------------------------------------- ECU code
def _fpu(src):
    """the FPU instructions sh2text doesn't know -> .word"""
    R = r'r(\d+)'; Fr = r'fr(\d+)'
    two = {'fadd': 0, 'fsub': 1, 'fmul': 2, 'fdiv': 3, 'fcmp/gt': 5, 'fmov': 0xC}
    pats = [(rf'fmov\.s\s+@{R},{Fr}$', lambda m, n: 0xF008 | n << 8 | m << 4),
            (rf'fmov\.s\s+@\(r0,{R}\),{Fr}$', lambda m, n: 0xF006 | n << 8 | m << 4),
            (rf'fmov\.s\s+{Fr},@{R}$', lambda m, n: 0xF00A | n << 8 | m << 4),
            (rf'fmov\.s\s+{Fr},@\(r0,{R}\)$', lambda m, n: 0xF007 | n << 8 | m << 4),
            (rf'fldi0\s+{Fr}$', lambda n: 0xF08D | n << 8), (rf'fldi1\s+{Fr}$', lambda n: 0xF09D | n << 8),
            (rf'float\s+fpul,{Fr}$', lambda n: 0xF02D | n << 8), (rf'ftrc\s+{Fr},fpul$', lambda n: 0xF03D | n << 8),
            (rf'lds\s+{R},fpul$', lambda n: 0x405A | n << 8), (rf'sts\s+fpul,{R}$', lambda n: 0x005A | n << 8)]
    pats += [(rf'{re.escape(k)}\s+{Fr},{Fr}$', lambda m, n, v=v: 0xF000 | v | n << 8 | m << 4) for k, v in two.items()]
    out = []
    for raw in src.splitlines():
        s = raw.split(';')[0].strip()
        for p, f in pats:
            m = re.match(p, s)
            if m: raw = f'    .word {f(*map(int, m.groups())):#x}'; break
        else:
            assert not re.match(r'(f[a-z]|lds\s.*fpul|sts\s+fpul)', s), f'FPU instruction not handled: {s}'
        out.append(raw)
    return '\n'.join(out)


def _k(name, fr, via='r1'):
    """load a float from an address symbol"""
    return f'    li {via},{name}\n    fmov.s @{via},{fr}\n'


def _snips(tag='x'):
    """text helpers for one assembly source (own label counter) -> (go, least, most):
    go(cond, to): go to `to` when T == cond, any distance;  least(fr, c) / most(fr, c): fr = max / min(fr, the float at
    symbol c), NaN -> c, by way of tmp"""
    n = [0]
    def go(cond, to):
        n[0] += 1
        return f'    {"bf" if cond else "bt"} {tag}{n[0]}\n    bra {to}\n    nop\n{tag}{n[0]}:\n'
    def least(fr, c, tmp='fr0'):
        n[0] += 1
        return f'{_k(c, tmp)}    fcmp/gt {tmp},{fr}\n    bt y{n[0]}\n    fmov {tmp},{fr}\ny{n[0]}:\n'
    def most(fr, c, tmp='fr0'):
        n[0] += 1
        return f'{_k(c, tmp)}    fcmp/gt {fr},{tmp}\n    bt y{n[0]}\n    fmov {tmp},{fr}\ny{n[0]}:\n'
    return go, least, most


def _src():
    go = _snips()[0]
    off = lambda cond, to='p_off': go(cond, to)
    cmds = ''.join(f'    cmp/eq #{p - 256},r0\n    bt s_y\n' for p in HZ_PIDS + (PID,))
    return f'''
; =============== RATE -> r0 = pops a second asked for (0 = off). Uses r0-r3, fr0, fpul
RATE:
{_k('T_HZ', 'fr0')}
    ftrc fr0,fpul
    sts fpul,r2                 ; r2 = the file's default
    li r3,S
    mov.b @(0,r3),r0
    cmp/eq #0x50,r0
    bf r_def
    mov.b @(1,r3),r0
    extu.b r0,r0
    cmp/eq r2,r0
    bf r_def                    ; chosen under a file with another default: the new file's counts
    mov.b @(3,r3),r0
    not r0,r0
    extu.b r0,r1
    mov.b @(2,r3),r0
    extu.b r0,r0
    cmp/eq r1,r0
    bf r_def
    tst r0,r0
    bt r_ok
    mov #8,r1
    cmp/hs r1,r0
    bf r_def
    mov #25,r1
    cmp/hi r1,r0
    bt r_def
r_ok:
    rts
    nop
r_def:
    rts
    mov r2,r0
    .pool

; =============== POP: in the cut chain, once per firing. r4 = cylinder (kept). Free: r0-r3, r5-r7, fr0-fr8, fpul
POP:
    sts.l pr,@-r15
    bsr RATE
    nop
    lds.l @r15+,pr
    li r7,S
    tst r0,r0
{off(1)}
    mov r0,r6                   ; r6 = pops a second
    li r1,SLOT_EN
    mov.l @r1,r1
    mov.l @r1,r1                ; where the ignition cut reads its Enable
    fmov.s @r1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
{off(0)}
    li r1,SLOT_LA
    mov.l @r1,r1
    mov.l @r1,r1                ; ... and its Launch RPM (the live switches' copy when they are in)
    fmov.s @r1,fr2              ; fr2 = Launch RPM
    fcmp/gt fr1,fr2
{off(0)}
{_k('C_MAXLA', 'fr0')}
    fcmp/gt fr0,fr2
{off(1)}
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt p_clin
    mov #12,r0                  ; clutch up: the time limit starts again
    fmov.s fr1,@(r0,r7)
    mov.b @(5,r7),r0
    cmp/eq #1,r0
    bf p_up1
    li r1,LATCH                 ; launching: the plain cut's latch is from holding, don't lose two sparks to it
    mov #0,r0                   ; (it sets itself again within a firing if the normal limit is reached)
    mov.b r0,@r1
p_up1:
    bra p_off
    nop
p_clin:
{_k('SPEED', 'fr3')}
{_k('T_SPLIT', 'fr0')}
    fcmp/gt fr3,fr0             ; split > speed: standing
{off(0)}
{_k('PEDAL', 'fr3')}
{_k('T_PED', 'fr0')}
    fcmp/gt fr3,fr0             ; pedal below the minimum
{off(1)}
{_k('ECT', 'fr3')}
{_k('C_HOT', 'fr0')}
    fcmp/gt fr3,fr0             ; 110 > coolant
{off(0)}
{_k('T_OHEN', 'fr0')}
    fcmp/gt fr1,fr0
    bf p_cool
{_k('T_OHT1', 'fr0')}
    fcmp/gt fr0,fr3             ; overheat protection is lowering the limit: the plain cut knows it
{off(1)}
p_cool:
{_k('RPM', 'fr1')}
{_k('T_WIN', 'fr0')}
    fmov fr2,fr3
    fsub fr0,fr3
    fcmp/gt fr3,fr1             ; rpm > Launch RPM - window
{off(0)}
    mov #12,r0
    fmov.s @(r0,r7),fr0
{_k('T_TMAX', 'fr3')}
    fcmp/gt fr0,fr3             ; time limit > time so far
{off(0)}
{_k('C_30', 'fr3')}
    fdiv fr1,fr3                ; seconds per firing (4 cylinders)
    fadd fr3,fr0
    fmov.s fr0,@(r0,r7)
    bra p_go
    nop
    .pool
p_go:
    mov.b @(5,r7),r0
    cmp/eq #1,r0
    bt p_run
    mov #0,r0                   ; ---- start: block 0, share = its start value, no rounding carried
    mov.l r0,@(8,r7)
    mov.b r0,@(7,r7)
    mov.l r0,@(0x18,r7)
    mov #1,r0
    mov.b r0,@(5,r7)
    fcmp/gt fr3,fr0             ; held before in this clutch press (time so far > this firing): keep the share and the error sum
    bt p_kept
    mov #0,r0
    mov.l r0,@(0x1C,r7)
{_k('T_FF0', 'fr0')}
    mov #0x10,r0
    fmov.s fr0,@(r0,r7)
p_kept:
    mov #0x14,r0
    fmov.s fr1,@(r0,r7)
p_run:
{_k('T_DW', 'fr0')}
{_k('C_MINDW', 'fr3')}
    fcmp/gt fr3,fr0
    bt p_dw
    fmov fr3,fr0                ; at least 0.2 ms
p_dw:
{_k('C_250', 'fr3')}
    fmul fr3,fr0
    ftrc fr0,fpul
    sts fpul,r5                 ; r5 = cut charge time, 4 us counts
    mov.b @(9,r7),r0
    tst r0,r0
    bf p_nonorm                 ; the last firing was skipped: the value there may be ours
    li r1,DWELL_RAM
    mov.w @r1,r0
    extu.w r0,r0
    mov r5,r1
    shll r1
    cmp/hi r1,r0
    bf p_nonorm
    mov.w r0,@(10,r7)           ; the normal charge time
p_nonorm:
    mov #0x1C,r0
    fmov.s @(r0,r7),fr0
    fadd fr1,fr0
    fsub fr2,fr0
    fmov.s fr0,@(r0,r7)         ; sum of (rpm - Launch RPM) over this block
    mov.b @(7,r7),r0
    tst r0,r0
    bt p_new
    bra p_in
    nop
p_new:                          ; ---- a new block: P firings
    lds r6,fpul
    float fpul,fr4
{_k('C_30', 'fr0')}
    fmul fr0,fr4                ; rpm for one firing a block
    fmov fr1,fr5
    fdiv fr4,fr5
{_k('C_HALF', 'fr8')}
    fadd fr8,fr5
    ftrc fr5,fpul
    sts fpul,r3
    mov #3,r0
    cmp/ge r0,r3
    bt p_p1
    mov r0,r3
p_p1:
    mov #40,r0
    cmp/gt r0,r3
    bf p_p2
    mov r0,r3
p_p2:
    lds r3,fpul
    float fpul,fr5              ; r3, fr5 = P
    mov #0x14,r0
    fmov.s @(r0,r7),fr0
    fmov.s fr1,@(r0,r7)
    fmov fr1,fr6
    fsub fr0,fr6                ; rpm gained over the last block
{_k('T_TD', 'fr0')}
    fmul fr0,fr6
    fadd fr1,fr6
    fsub fr2,fr6                ; fr6 = e
{_k('T_KI', 'fr0')}
    mov #0x1C,r0
    fmov.s @(r0,r7),fr7
    fmul fr7,fr0
    fldi0 fr7
    fmov.s fr7,@(r0,r7)
    mov #0x10,r0
    fmov.s @(r0,r7),fr7
    fsub fr0,fr7
{_k('C_FMIN', 'fr0', 'r2')}
    fcmp/gt fr0,fr7
    bt p_f1
    fmov fr0,fr7
p_f1:
{_k('C_FMAX', 'fr0', 'r2')}
    fcmp/gt fr7,fr0
    bt p_f2
    fmov fr0,fr7
p_f2:
    mov #0x10,r0
    fmov.s fr7,@(r0,r7)         ; share
    fmul fr5,fr7
{_k('T_KF', 'fr0')}
    fmul fr6,fr0
    fsub fr0,fr7
    mov #0x18,r0
    fmov.s @(r0,r7),fr0
    fadd fr0,fr7                ; fr7 = firings wanted
    fmov fr7,fr0
    fadd fr8,fr0
    ftrc fr0,fpul
    sts fpul,r2
    bra p_clamp
    nop
    .pool
p_clamp:
    mov #0,r0
    cmp/ge r0,r2
    bt p_c1
    mov r0,r2
p_c1:
    cmp/gt r3,r2
    bf p_c2
    mov r3,r2
p_c2:
    lds r2,fpul
    float fpul,fr0              ; r2, fr0 = firings with spark
    fsub fr0,fr7                ; rounding left over, -1 .. 1
    fldi1 fr3
    fcmp/gt fr3,fr7
    bf p_c3
    fmov fr3,fr7
p_c3:
    fldi0 fr4
    fsub fr3,fr4
    fcmp/gt fr7,fr4
    bf p_c4
    fmov fr4,fr7
p_c4:
    mov #0x18,r0
    fmov.s fr7,@(r0,r7)
    mov r2,r0
    mov.b r0,@(8,r7)
    mov r3,r0
    mov.b r0,@(7,r7)
    fmov fr5,fr4
    fsub fr0,fr4
    fdiv fr5,fr4
{_k('C_100', 'fr0')}
    fmul fr0,fr4
    ftrc fr4,fpul
    sts fpul,r0
    mov.b r0,@(6,r7)            ; % skipped, for the app
p_in:
    mov.b @(7,r7),r0
    add #-1,r0
    mov.b r0,@(7,r7)
{_k('T_CEIL', 'fr0')}
    fadd fr2,fr0
    fcmp/gt fr0,fr1             ; over the ceiling: always skip
    bt p_cut
    mov.b @(8,r7),r0
    tst r0,r0
    bt p_cut
    add #-1,r0
    mov.b r0,@(8,r7)
    mov #0,r0                   ; ---- this one sparks
    mov.b r0,@(9,r7)
    mov.w @(10,r7),r0
    extu.w r0,r0
    tst r0,r0
    bt p_pass
    li r1,DWELL_RAM
    mov.w r0,@r1
p_pass:
    li r1,PASS_LIT
    mov.l @r1,r1
    jmp @r1
    nop
p_cut:                          ; ---- this one is skipped
    mov #1,r0
    mov.b r0,@(9,r7)
    li r1,DWELL_RAM
    rts
    mov.w r5,@r1
p_off:                          ; ---- not holding: everything as before
    mov #0,r0
    mov.b r0,@(5,r7)
    mov.b r0,@(6,r7)
    mov.b @(9,r7),r0
    tst r0,r0
    bt p_prev
    mov #0,r0
    mov.b r0,@(9,r7)
    li r1,LATCH
    mov.b @r1,r0
    tst r0,r0
    bf p_prev                   ; the plain cut is on: leave it
    mov.w @(10,r7),r0
    extu.w r0,r0
    tst r0,r0
    bt p_prev
    li r1,DWELL_RAM
    mov.w r0,@r1                ; our last skip must not cost the first firing after the hold
p_prev:
    li r1,PREV_CHAIN
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== RETARD: in front of the spark-sum hook; fr1 += extra retard while holding. r0, r1, fr0, fr3, fr5 only
RETARD:
    sts.l pr,@-r15
    li r1,PREV_SPARK
    mov.l @r1,r0
    jsr @r0
    nop
    lds.l @r15+,pr
    li r1,S
    mov.b @(5,r1),r0
    cmp/eq #1,r0
    bf t_out
{_k('RPM', 'fr0')}
{_k('C_1500', 'fr3')}
    fcmp/gt fr3,fr0             ; keep-alive RAM: never while cranking
    bf t_out
{_k('T_RET', 'fr0')}
    fldi0 fr3
    fcmp/gt fr3,fr0
    bf t_out
{_k('C_30', 'fr3')}
    fcmp/gt fr3,fr0
    bf t_ok
    fmov fr3,fr0
t_ok:
    fadd fr0,fr1
t_out:
    rts
    nop
    .pool

; =============== FUEL: instead of 0x42D26 in the fuel loop; FFFF745C *= 1 + extra fuel % while holding. r0, r1, fr0, fr1
FUEL:
    sts.l pr,@-r15
    li r1,PREV_FUEL
    mov.l @r1,r0
    jsr @r0
    nop
    lds.l @r15+,pr
    li r1,S
    mov.b @(5,r1),r0
    cmp/eq #1,r0
    bf g_out
{_k('RPM', 'fr0')}
{_k('C_1500', 'fr1')}
    fcmp/gt fr1,fr0             ; keep-alive RAM: never while cranking
    bf g_out
{_k('T_FUEL', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0             ; nothing (or NaN): leave it
    bf g_out
{_k('C_FUELMAX', 'fr1')}
    fcmp/gt fr1,fr0
    bf g_ok
    fmov fr1,fr0
g_ok:
{_k('C_100', 'fr1')}
    fdiv fr1,fr0
    fldi1 fr1
    fadd fr1,fr0                ; 1 + extra / 100
    li r1,GMUL
    fmov.s @r1,fr1
    fmul fr0,fr1
    fmov.s fr1,@r1
g_out:
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    exts.b r5,r0
{cmds}
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
s_y:
    rts
    mov #0,r0
    .pool

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, r6, r7, fr0, fpul
DATA:
    li r7,S
    exts.b r4,r0
    cmp/eq #{PID - 256},r0
    bt d_arm
    li r2,PIDTAB
    mov #8,r3
    extu.b r0,r1
d_1:
    mov.b @r2+,r0
    extu.b r0,r0
    cmp/eq r1,r0
    bt d_cmd
    add #1,r2
    dt r3
    bf d_1
    mov #0,r0
    mov.b r0,@(4,r7)            ; any other PID disarms
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_arm:
    mov #0x5A,r0
    bra d_st
    mov.b r0,@(4,r7)
d_cmd:
    mov.b @(4,r7),r0
    cmp/eq #0x5A,r0
    bf d_dis
    mov.b @r2,r1                ; r1 = pops a second
{_k('T_HZ', 'fr0', 'r2')}
    ftrc fr0,fpul
    sts fpul,r2
    extu.b r2,r2
    mov #0x50,r0
    shll8 r0
    or r2,r0
    shll8 r0
    extu.b r1,r2
    or r2,r0
    shll8 r0
    not r2,r2
    extu.b r2,r2
    or r2,r0
    mov.l r0,@r7                ; one write: the firing routine reads it any time
d_dis:
    mov #0,r0
    mov.b r0,@(4,r7)
d_st:
    sts.l pr,@-r15
    mov r5,r6
    bsr RATE
    nop
    lds.l @r15+,pr
    mov.b r0,@(1,r6)
    mov.b @(5,r7),r0
    mov #0x10,r1                ; version 1
    cmp/eq #1,r0
    bf d_s1
    add #1,r1
d_s1:
    mov #12,r0
    fmov.s @(r0,r7),fr0
{_k('T_TMAX', 'fr1', 'r2')}
    fcmp/gt fr0,fr1
    bt d_s2
    add #2,r1                   ; time used up in this clutch press
d_s2:
    mov.b r1,@r6
    mov.b @(6,r7),r0
    mov.b r0,@(2,r6)
    li r1,SLOT_LA
    mov.l @r1,r1
    mov.l @r1,r1
    fmov.s @r1,fr0
{_k('C_100', 'fr1', 'r2')}
    fdiv fr1,fr0
    ftrc fr0,fpul
    sts fpul,r0
    mov.b r0,@(3,r6)
    rts
    mov #4,r0
    .pool
PIDTAB:
    .byte {','.join(f'{p},{h}' for p, h in zip(HZ_PIDS, HZS))}
    .align 4
'''


CONSTS = {'C_MAXLA': 7000.0, 'C_HOT': 110.0, 'C_30': 30.0, 'C_250': 250.0, 'C_HALF': 0.5, 'C_100': 100.0, 'C_1500': 1500.0,
          'C_FMIN': 0.02, 'C_FMAX': 0.8, 'C_MINDW': IG.MIN_DWELL, 'C_FUELMAX': 25.0}
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE
    sym = dict(S=S, SLOT_LA=SLOT_LA, SLOT_EN=SLOT_EN, PREV_CHAIN=PREV_CHAIN, PREV_SPARK=PREV_SPARK, PREV_SUP=PREV_SUP,
               PREV_DATA=PREV_DATA, CLUTCH=A['clutch'], SPEED=A['speed'], PEDAL=A.get('igncut_pedal') or A['pedal_in'],
               ECT=A['ect'], RPM=A['rpm'], T_SPLIT=IG.TBL['VSPLIT'], T_OHEN=IG.OH_TBL['OHEN'], T_OHT1=IG.OH_TBL['OHT1'], T_DW=IG.TBL['DW'], DWELL_RAM=dwell_ram(A),
               PASS_LIT=PASS_LIT, LATCH=IG.RAM_LATCH, PREV_FUEL=PREV_FUEL, GMUL=gmul(A),
               **{'T_' + k: a for k, a in TBL.items()})
    key = tuple(sorted(sym.items()))                # (the addresses differ per calibration)
    if key in _CACHE: return _CACHE[key]
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    code, L = sh2text.assemble(_fpu(_src()) + '\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'launch pops code ends 0x{CODE + len(code):05X}'
    _CACHE[key] = (code, L)
    return code, L


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    return len(rom) >= AREA_END and u32(rom, VER) == VERSION


def read_tables(rom):
    out = {}
    for k, a in TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else DEFAULTS[k]
    return out


def _lit(rom, value):
    hits = [i for i in range(IG.CODE, IG.CODE_END, 4) if u32(rom, i) == value]
    assert len(hits) == 1, f'the ignition cut has {len(hits)} pointers to 0x{value:X}'
    return hits[0]


def install(rom, A, vals=None):
    assert supported(A), 'launch pops: the COP ignition cut on a calibration ported for them only'
    FUEL_LIT, FUEL_FN = fuel(A)
    keep = read_tables(rom) if installed(rom, A) else dict(DEFAULTS)
    remove(rom, A)
    keep.update(vals or {})
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    sites = OB.find_sites(rom)
    assert sites and u32(rom, sites[0]) == OB.CODE, 'launch pops need the OBD live data patch'
    hook = FX.assemble(A)[1]['P_RICOIL'] if FX.installed(rom, A) else RI.coil_addrs(A)[1]
    assert u32(rom, hook) == RI.COIL, 'the ignition cut COP coil hook is not installed'
    la, en = _lit(rom, FX._ig_la(rom)), _lit(rom, FX._ig_en(rom))
    sp = AD.spark_info(A)['term_lit']
    code, L = assemble(A)
    rom[AREA:AREA + 32] = struct.pack('>8I', RI.COIL, u32(rom, sp), u32(rom, OB.ORIG_SUP), u32(rom, OB.ORIG_SUP + 4),
                                      la, en, hook, VERSION)
    for k, a in TBL.items():
        lo, hi = LIMITS[k]; rom[a:a + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    rom[CODE:CODE + len(code)] = code
    rom[hook:hook + 4] = struct.pack('>I', L['POP'])
    rom[sp:sp + 4] = struct.pack('>I', L['RETARD'])
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    notes = []
    if u32(rom, FUEL_LIT) == FUEL_FN:
        rom[PREV_FUEL:PREV_FUEL + 4] = struct.pack('>I', FUEL_FN)
        rom[FUEL_LIT:FUEL_LIT + 4] = struct.pack('>I', L['FUEL'])
    else:
        notes.append(f'launch pops: extra fuel not added (0x{FUEL_LIT:X} holds 0x{u32(rom, FUEL_LIT):X}, not 0x{FUEL_FN:X})')
    v = read_tables(rom)
    fuel_s = f', +{v["FUEL"]:g} % fuel' if u32(rom, FUEL_LIT) == L['FUEL'] else ''
    return [f'launch pops: {v["HZ"]:g} a second, +{v["RET"]:g} deg{fuel_s}, above {v["PED"]:g} % pedal, '
            f'stops after {v["TMAX"]:g} s'] + notes


def remove(rom, A=None):
    """put every pointer back and erase the area. -> True if it was there. Exhaust flames chained in front of us (fuel
    loop, cut chain or PIDs) come out first: they would call erased flash (NC Patcher's order never gets here with them)"""
    if not installed(rom, A): return False
    A = A or AD.LFJ1EE
    try: import flames as FL
    except ImportError: FL = None
    if FL and FL.installed(rom, A) and any(AREA <= u32(rom, s) < AREA_END for s in (FL.PREV_FUEL, FL.PREV_CHAIN, FL.PREV_SUP, FL.PREV_DATA)):
        FL.remove(rom, A)
    hook, sp = u32(rom, HOOK), AD.spark_info(A)['term_lit']
    FUEL_LIT = fuel(A)[0]
    rom[hook:hook + 4] = rom[PREV_CHAIN:PREV_CHAIN + 4]
    rom[sp:sp + 4] = rom[PREV_SPARK:PREV_SPARK + 4]
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV_SUP:PREV_SUP + 8]
    if AREA <= u32(rom, FUEL_LIT) < AREA_END:                       # extra fuel (files made before it: not there)
        rom[FUEL_LIT:FUEL_LIT + 4] = rom[PREV_FUEL:PREV_FUEL + 4]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    return True


# ---------------------------------------------------------------- emulator: the code against a simple engine
class Emu:
    """runs this file's firing routine, spark hook and PIDs"""
    SP, RET, BUF = 0xFFFFE000, 0xDEAD0, 0xFFFFE100

    def __init__(self, rom, A):
        import livesw
        self.X = livesw._cpu(); self.rom, self.A, self.ram = self.X.Rom(rom), A, bytearray(0x10000)
        self.L = assemble(A)[1]
        self.passes = {u32(self.rom, PASS_LIT)}
        self.la_at = u32(self.rom, u32(self.rom, SLOT_LA))
        self.en_at = u32(self.rom, u32(self.rom, SLOT_EN))
        if self.en_at >= 0xFFFF0000: self.w(self.en_at, 1.0)
        self.inputs(rpm=800, clutch=0, pedal=0, speed=0, ect=85)
        self.DW = dwell_ram(A)
        self.ram[self.DW - 0xFFFF0000:self.DW - 0xFFFF0000 + 2] = struct.pack('>H', 800)

    def w(self, a, v):
        d = struct.pack('>f', v)
        if a >= 0xFFFF0000: self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + 4] = d
        else: self.rom[a:a + 4] = d

    def launch(self, rpm): self.w(self.la_at, rpm)

    def table(self, k, v): self.w(TBL[k], v)
    def r(self, a): return f32(self.ram, a - 0xFFFF0000)

    def b(self, off): return self.ram[S + off - 0xFFFF0000]

    def dwell(self): return struct.unpack_from('>H', self.ram, self.DW - 0xFFFF0000)[0]

    def inputs(self, rpm=None, clutch=None, pedal=None, speed=None, ect=None):
        A = self.A
        for a, v in ((A['rpm'], rpm), (A.get('igncut_pedal') or A['pedal_in'], pedal), (A['speed'], speed), (A['ect'], ect)):
            if v is not None: self.w(a, v)
        if clutch is not None: self.ram[A['clutch'] - 0xFFFF0000] = clutch

    def run(self, pc, stop=(), **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET
        for k, v in regs.items(): (c.fr if k[0] == 'f' else c.r)[int(k[1:])] = v
        c.pc = c.run(pc, (self.RET, *stop))
        assert c.r[15] == self.SP, 'stack'
        return c

    def fire(self, cyl=2):
        """-> 'cut', 'spark' (the chain's pass exit) or 'prev' (on to the plain launch cut)"""
        c = self.run(self.L['POP'], stop=self.passes | {RI.COIL}, r4=cyl)
        assert c.r[4] == cyl and c.PR == self.RET and not c.tr & set(range(8, 15)) and not c.tf & set(range(9, 16)), (c.tr, c.tf)
        self.steps = c.n
        return 'cut' if c.pc == self.RET else 'prev' if c.pc == RI.COIL else 'spark'

    def request(self, payload):
        out = b'\x41'
        for pid in payload[1:]:
            c = self.run(self.L['SUP'], stop=(u32(self.rom, PREV_SUP),), r4=1, r5=pid)
            mine = c.pc == self.RET and c.r[0] == 0
            c = self.run(self.L['DATA'], stop=(u32(self.rom, PREV_DATA),), r4=pid, r5=self.BUF)
            assert mine == (c.pc == self.RET)
            if mine: o = self.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        return out


def simulate(e, launch=3000.0, secs=3.0, up=7000.0, down=1150.0, k=0.5, delay=1, noise=0.0, pedal=100.0, seed=1, hyst=100.0):
    """free-revving engine, floored from 1000 rpm. up / down = rpm a second with every / no cylinder firing (from the
    log); k = what the retarded sparks are worth; delay = firings between the decision and its effect.
    -> [(time, rpm, what)]"""
    import random
    rnd = random.Random(seed); rpm, t, out, pend, latch = 1000.0, 0.0, [], [True] * delay, False
    e.launch(launch); e.inputs(rpm=800, clutch=0); e.fire(); e.inputs(clutch=1, pedal=pedal, speed=0)
    while t < secs:
        seen = rpm + rnd.gauss(0, noise)
        e.inputs(rpm=seen); w = e.fire(len(out) % 4)
        if w == 'prev':                                                 # the plain launch cut
            latch = seen > launch - (hyst if latch else 0); spark = not latch
        else: spark = w == 'spark'; latch = False
        pend.append((1.0 if w == 'prev' else k) if spark else 0.0); g = float(pend.pop(0))
        dt = 30.0 / rpm
        rpm += dt * ((up + down) * g * rnd.uniform(0.9, 1.1) - down); t += dt
        out.append((t, rpm, w))
    return out


def hold_stats(tr, t0=0.8, t1=99.0):
    r = [x[1] for x in tr if t0 <= x[0] <= t1]
    m = sum(r) / len(r)
    w = [x[2] for x in tr if t0 <= x[0] <= t1]
    pops = sum(1 for a, b in zip(w, w[1:]) if a != 'spark' and b == 'spark') / (min(t1, tr[-1][0]) - t0)
    return dict(mean=m, lo=min(r), hi=max(r), peak=max(x[1] for x in tr), pops=pops, cut=100 * w.count('cut') / len(w))


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save."""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    FUEL_LIT, FUEL_FN = fuel(A); GMUL, DWELL_RAM = gmul(A), dwell_ram(A)
    try:
        code, L = assemble(A); sp = AD.spark_info(A)['term_lit']
        check('hooks in place', u32(rom, u32(rom, HOOK)) == L['POP'] and u32(rom, sp) == L['RETARD']
              and bytes(rom[CODE:CODE + len(code)]) == code)
        check('extra fuel hook in place', u32(rom, FUEL_LIT) == L['FUEL'] and u32(rom, PREV_FUEL) == FUEL_FN)
        e = Emu(rom, A)
        for k, v in DEFAULTS.items(): e.table(k, v)
        hold = lambda **kw: (e.inputs(**{**dict(rpm=2980, clutch=1, pedal=100, speed=0, ect=85), **kw}), e.fire())[1]
        up = lambda: hold(clutch=0)
        # ---- when it runs
        e.launch(3000.0); up()
        check('holding near the launch RPM: takes over', hold() in ('spark', 'cut') and e.b(5) == 1)
        for what, kw in (('clutch up', dict(clutch=0)), ('moving', dict(speed=15)), ('pedal 50 %', dict(pedal=50)),
                         ('below the window', dict(rpm=2600)), ('coolant 115 C', dict(ect=115)), ('coolant unreadable', dict(ect=float('nan'))),
                         ('rpm unreadable', dict(rpm=float('nan')))):
            check(f'{what}: the plain cut decides', hold(**kw) == 'prev' and e.b(5) == 0)
        for v in (0.0, float('nan'), 7400.0):
            e.launch(v); check(f'Launch RPM {v:g}: the plain cut decides', hold(rpm=7390 if v > 7000 else 2980) == 'prev')
        e.launch(3000.0); en = f32(e.ram if e.en_at >= 0xFFFF0000 else e.rom, e.en_at & 0xFFFF if e.en_at >= 0xFFFF0000 else e.en_at)
        e.w(e.en_at, 0.0); check('ignition cut off: the plain path', hold() == 'prev'); e.w(e.en_at, 1.0)
        up(); [hold(rpm=2900) for _ in range(40)]; share = e.r(S + 0x10); hold(rpm=2600); hold(rpm=2900)
        check('out of the window and back in the same clutch press: the share it had found', share - 0.01 < e.r(S + 0x10) < share + 0.06 and share > f32(e.rom, TBL['FF0']) + 0.02, f'{share:.3f} {e.r(S + 0x10):.3f}')
        up(); hold(); check('  the next clutch press starts afresh', abs(e.r(S + 0x10) - f32(e.rom, TBL['FF0'])) < 0.03)
        for k, v in (('OHEN', 1.0), ('OHT1', 95.0)): e.w(IG.OH_TBL[k], v)
        check('overheat protection lowering the limit: the plain cut decides', hold(ect=96) == 'prev' and e.b(5) == 0)
        check('  not below its start temperature', hold(ect=94) != 'prev'); e.w(IG.OH_TBL['OHEN'], 0.0); check('  nor switched off', hold(ect=96) != 'prev')
        up(); hold(); check('over the ceiling: always skipped', all(hold(rpm=3160) == 'cut' for _ in range(40)))
        # ---- coil charge time
        n0 = 800; e.ram[DWELL_RAM - 0xFFFF0000:DWELL_RAM - 0xFFFF0000 + 2] = struct.pack('>H', n0); up()
        cutn = int(max(f32(e.rom, IG.TBL['DW']), IG.MIN_DWELL) * 250)
        seq = [(hold(rpm=2990), e.dwell()) for _ in range(60)]
        check('skipped: short charge, sparked: the normal one, same firing',
              {w for w, _ in seq} == {'cut', 'spark'} and all(d == (cutn if w == 'cut' else n0) for w, d in seq), str(seq[:8]))
        while hold(rpm=2990) != 'cut': pass
        check('clutch up right after a skip: next firing has its spark', up() == 'prev' and e.dwell() == n0)
        # ---- retard
        def ret(rpm=2990.0):
            e.inputs(rpm=rpm)
            c = e.run(L['RETARD']); check('spark hook registers', c.tr <= {0, 1, 15} and c.tf <= {0, 1, 2, 3, 5}, f'{c.tr} {c.tf}')
            return c.fr[1]
        e.w(A['spark_term'], 4.0); e.ram[IG.RAM_LATCH - 0xFFFF0000] = 0; up(); e.inputs(rpm=2990.0); base = ret()
        hold(); on = ret()
        check('extra retard while holding', abs(on - base - DEFAULTS['RET']) < 0.01, f'{base} -> {on}')
        e.ram[S + 5 - 0xFFFF0000] = 1; check('none while cranking, whatever the RAM holds', abs(ret(250.0) - base) < 0.01)
        e.table('RET', 90.0); hold(); check('extra retard never over 30', abs(ret() - base - 30.0) < 0.01); e.table('RET', 25.0)
        # ---- extra fuel (stand-in routine sets the multiplier to 1.0)
        stub = next(a for a in range(0x1000, len(e.rom) - 4, 2) if u32(e.rom, a) == 0x000B0009)
        e.rom[PREV_FUEL:PREV_FUEL + 4] = struct.pack('>I', stub)
        def gm(rpm=2990.0):
            e.inputs(rpm=rpm); e.w(GMUL, 1.0)
            c = e.run(L['FUEL']); check('fuel hook registers', c.tr <= {0, 1, 15} and c.tf <= {0, 1}, f'{c.tr} {c.tf}')
            return f32(e.ram, GMUL - 0xFFFF0000)
        up(); check('no extra fuel when not holding', abs(gm() - 1.0) < 1e-6)
        hold(); check('extra fuel while holding', abs(gm() - (1 + DEFAULTS['FUEL'] / 100)) < 1e-5, str(gm()))
        e.ram[S + 5 - 0xFFFF0000] = 1; check('no extra fuel while cranking, whatever the RAM holds', abs(gm(250.0) - 1.0) < 1e-6)
        hold(); e.table('FUEL', 90.0); check('extra fuel never over 25 %', abs(gm() - 1.25) < 1e-5)
        e.table('FUEL', 0.0); check('extra fuel 0: none', abs(gm() - 1.0) < 1e-6)
        e.table('FUEL', float('nan')); check('extra fuel unreadable: none', abs(gm() - 1.0) < 1e-6)
        e.table('FUEL', DEFAULTS['FUEL']); up(); check('  and none once the clutch is up', abs(gm() - 1.0) < 1e-6)
        # ---- the PIDs
        st = lambda r: decode(r[r.index(PID) + 1:][:4])
        check('status', st(e.request(b'\x01\xBF'))['hz'] == 15)
        for hz, p in zip(HZS, HZ_PIDS):
            e.request(bytes([1, PID, p])); check(f'{hz} a second chosen', st(e.request(b'\x01\xBF'))['hz'] == hz)
            check(f'  {hz}: pops {"run" if hz else "are off"}', (hold() != 'prev') == bool(hz))
        e.request(bytes([1, PID, 0x0C, 0x9D])); check('another PID in between: no change', st(e.request(b'\x01\xBF'))['hz'] == 25)
        e.request(bytes([1, 0x0C])); e.request(bytes([1, 0x9D])); check('not armed: no change', st(e.request(b'\x01\xBF'))['hz'] == 25)
        e.ram[S - 0xFFFF0000:S + 32 - 0xFFFF0000] = b'\x5A' * 32
        check('garbage in the memory: the file\'s value', st(e.request(b'\x01\xBF'))['hz'] == 15)
        up(); check('  and a clean start', hold() in ('cut', 'spark'))
        # ---- holding the revs (save: one launch RPM and strength per rate; full: all nine)
        for n_, hz in enumerate(HZS[1:]):
            e.request(bytes([1, PID, HZ_PIDS[HZS.index(hz)]]))
            for la in (2500.0, 3000.0, 4000.0) if full else ((2500.0, 3000.0, 4000.0)[n_ % 3],):
                for k in (0.35, 0.5, 0.8) if full else ((0.35, 0.5, 0.8)[(n_ // 3 + n_) % 3],):
                    s = hold_stats(simulate(e, la, 3.0, k=k, noise=8.0))
                    lim = 200 if hz < 12 or k > 0.6 else 130
                    check(f'{hz} a second at {la:g}, spark strength {k}: steady', abs(s['mean'] - la) < 25 and s['lo'] > la - lim
                          and s['hi'] < la + 220, str({a: round(b) for a, b in s.items()}))
                    most = la / 30 * (100 - s['cut']) / 100               # at least one spark a pop
                    check(f'{hz} a second at {la:g}, k {k}: that many pops (or as many as the revs allow)',
                          0.6 * min(hz, most) < s['pops'] < 1.25 * hz, f'{s["pops"]:.1f} of {most:.1f}')
        e.request(bytes([1, PID, 0xB6]))
        tr = simulate(e, 3000.0, 7.0)
        first = next(x[0] for x in tr if x[2] != 'prev'); last = max(x[0] for x in tr if x[2] != 'prev')
        check('stops after 5 seconds of holding', 4.8 < last - first < 5.3, f'{last - first:.2f}')
        check('  and starts again after the clutch was up', (up(), hold())[1] != 'prev')
        c = bytearray(rom); remove(c, A)
        check('removal puts every pointer back', not installed(c, A) and u32(c, u32(rom, HOOK)) == RI.COIL
              and u32(c, sp) == u32(rom, PREV_SPARK) and c[OB.ORIG_SUP:OB.ORIG_SUP + 8] == rom[PREV_SUP:PREV_SUP + 8]
              and u32(c, FUEL_LIT) == FUEL_FN)
    except Exception as ex:
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex}')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- app side
def decode(b):
    b = bytes(b)
    if len(b) < 4 or b[0] >> 4 != 1: raise ValueError(f'launch pops status: {b.hex(" ")}')
    return {'active': bool(b[0] & 1), 'used_up': bool(b[0] & 2), 'hz': b[1], 'cut': b[2], 'launch': b[3] * 100}


class PopClient:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload):
        """-> status, or None: not in the file on this ECU"""
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (launch pops)')
        if r[0] == 0x7F or len(r) < 6 or r[1] != PID: return None
        if len(payload) == 2: return decode(r[2:6])
        if len(r) < 11 or r[6] != payload[2]: raise ValueError(f'launch pops: unexpected answer {r.hex(" ")}')
        return decode(r[7:11])

    def status(self): return self._do(bytes([1, PID]))

    def set_hz(self, hz):
        if hz not in HZS: raise ValueError(f'pops a second must be one of {HZS} (got {hz})')
        s = self._do(bytes([1, PID, HZ_PIDS[HZS.index(hz)]]))
        if s is None: raise ValueError('launch pops are not in the file on this ECU')
        if s['hz'] != hz: raise ValueError('the ECU did not take the change. Try again.')
        return s


CAT = 'Engine Limiter - Launch Pops'
SCALINGS = ''.join(f'<scaling name="lcp_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="{f}" min="{LIMITS[k][0]:g}" '
                   f'max="{LIMITS[k][1]:g}" inc="{i}" storagetype="float" endian="big"/>\n'
                   for k, u, f, i in (('HZ', 'pops a second', '%0.0f', 1), ('RET', 'deg extra retard', '%0.0f', 1),
                                      ('PED', '% pedal', '%0.0f', 5), ('TMAX', 's', '%0.1f', 0.5),
                                      ('WIN', 'rpm below Launch RPM', '%0.0f', 50), ('CEIL', 'rpm above Launch RPM', '%0.0f', 25),
                                      ('FUEL', '% extra fuel', '%0.0f', 1)))
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Launch Pops - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="lcp_{k.lower()}"/>\n'
                 for k, n in (('HZ', 'Pops a Second'), ('RET', 'Extra Retard'), ('PED', 'Minimum Pedal'), ('TMAX', 'Time Limit'),
                              ('WIN', 'Starts Below Launch RPM'), ('CEIL', 'Full Cut Above Launch RPM'), ('FUEL', 'Extra Fuel')))
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate / defs_source. Attach after fsplus, before cutchain.
    st['want']: None = keep what the file has, dict = these settings, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    FX.attach_core()
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = read_tables(rom) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False:
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'launch pops not added: {ex}')
        elif had: notes.append('launch pops removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['lcpop'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['launch pops'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_lcpop.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- launch pops -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('lcpop', [CAT])
    return st


# ---------------------------------------------------------------- NC Patcher
class PopCard:
    """the Launch pops card on the Live switches tab: pops a second, read back from the ECU"""
    def __init__(self, live):
        from tkinter import ttk
        self.live, self.app = live, live.app
        self.state, self.err = None, None
        make, sub = live.add_card('Launch pops a second', button=False)
        self.buttons = {}
        for hz in reversed(HZS):
            b = make('Off' if hz == 0 else str(hz), 4); b.config(command=lambda hz=hz: self.press(hz))
            b.pack(side='right', padx=(live.T.px(4), 0)); self.buttons[hz] = b
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel'); self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = PopClient(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def press(self, hz):
        pt = self.app.pt
        if not self.state or pt is None: return
        cl = PopClient(pt.request, getattr(self.app, 'lock', None))

        def done(st, err):
            if err: self.state, self.err = None, str(err)
            else: self.state, self.err = st, None
            self.show()
        self.app.work(lambda: cl.set_hz(hz), done=done)

    def show(self):
        s = self.state if self.app.pt is not None else None
        for hz, b in self.buttons.items():
            self.live._paint(b, None if not s else 'on' if s['hz'] == hz else 'off', 'Off' if hz == 0 else str(hz))
        self.text.config(text=status_text(s, self.err) if self.app.pt is not None else 'Not connected',
                         foreground=self.live.T.ERR if self.err else self.live.T.TEXT2)


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    if s['hz'] == 0: return 'Off: launch control uses the plain cut.'
    if s['used_up']: return 'Time limit reached: release the clutch to use it again.'
    if s['active']: return f'Holding, {s["cut"]} % of the sparks skipped.'
    return 'Low = machine gun, high = popcorn. Launch control must be on.'


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.pops = PopCard(app.live)


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'igncut' not in app.sections: return
    app.pop_on = tk.BooleanVar(value=False)
    app.pop_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in NAMES}
    fr = app.make_section('lcpop', 'Launch pops, VW / Audi style launch control - needs the per-firing dwell cut and OBD live data',
                          app.pop_on, parent=app.sections['igncut'].sub, check_text='On').content
    for i, (k, tip) in enumerate((('HZ', '8-25 (low = machine gun, high = popcorn); also on the Live switches tab'), ('RET', '0-30'),
                                  ('PED', '30-100'), ('TMAX', '1-10, then the plain cut until the clutch is up'),
                                  ('FUEL', '0-25, only while holding (10 = about lambda 0.91)'))):
        ttk.Label(fr, text=NAMES[k]).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.pop_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr, text=tip, style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr, text='Holds the launch RPM steady by firing a few cylinders and skipping a few, many times a second, with late '
                       'sparks. The unburnt fuel goes off in the exhaust: hard on the catalytic converter, keep holds short.', style='Hint.TLabel', wraplength=700).grid(
        row=5, column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('lcpop')
        app.pop_on.set(bool(v))
        for k, var in app.pop_vars.items(): var.set(f'{(v or DEFAULTS)[k]:g}')

    def save_patched():
        want = False
        if app.pop_on.get() and app.ig_on.get():
            if hasattr(app, 'cut_method') and app.cut_method.get() != 'chain':
                messagebox.showerror('NC Patcher', 'Launch pops need the cut method "Per-firing dwell".'); return
            try:
                want = check_form({k: var.get() for k, var in app.pop_vars.items()})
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


def check_form(d):
    """the settings typed in, as numbers. ValueError with the reason if one is wrong"""
    out = {}
    for k in NAMES:
        lo, hi = LIMITS[k]
        try: v = float(str(d[k]).replace(',', '.'))
        except (KeyError, ValueError): raise ValueError(f'Launch pops: {NAMES[k]} must be a number')
        if not lo <= v <= hi: raise ValueError(f'Launch pops: {NAMES[k]} must be {lo:g}-{hi:g}')
        out[k] = v
    return out


_core.PL.wrap(globals())
