"""Pedal smoothing, part of drive control (LFJ1EE and the ported calibrations whose own software hasn't got it).

Mazda's own from the 2010 on cars (LFL** / LFM** software), in our code, with Mazda's numbers for each gearbox. Between the
torque the pedal asks for and the throttle:
  Take-up   the pedal opens over 8 km/h (over 5 once it was over 8): for HOLD seconds only about the torque that turns the
            driveline over without pushing (TAKEUP: throttle by engine speed and pedal speed; the A/C on and a fuel cut just before
            have tables of their own). The slack in the gearbox, shafts and diff closes softly.
  Rise      then the torque goes to what the pedal asks for with a lag of TAU seconds: by how far it has got, by the pedal
            speed and position (MODE), more in the low gears (GEAR). Over at END by gear, or after 2 s.
  More      already pulling (over PULL Nm) and more pedal: 30 ms of the old torque, then a shorter lag (TAU2, END2, 1 s).
  Never     more torque than asked for. Less pedal: at once. Clutch down or out of gear: nothing, and everything starts again,
            so blips go straight through (Mazda lets a lag that is running go on).
Compared in tests with the routine of LFLREA (5-speed) and LFLPEA (6-speed), step for step.

STR scales every time: 1 = Mazda's, 0 = nothing left. The switch is drive control's (Live tab, bit 1 of its switches).

Hook: the literal through which the torque chain (every 5 ms) calls its last shaping routine. Ours puts the smoothed torque in the
place of the asked one, calls that routine and puts the asked one back, for the others that read it.
Flash EC000-ED1FF (the 99 octane maps end before it, RomDrop's code starts after it); RAM FFFF3EA0-3EDF; both can sit elsewhere (extras 'smooth' in the calibration's addresses).
"""
import struct
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD = LP.AD
u32, f32 = LP.u32, LP.f32
VERSION = 0x50534D31                        # 'PSM1'
SIZE, RAM_LEN = 0x1200, 0x40
SW = (0xFFFF3D40, 0xD7, 0x2B)               # drive control's RAM: +0 and +3 say it is set up, +2 bit 1 = smoothing on
SIG, SIG2 = 0x9D, 0x62
#   RAM: +0 mark  +1 flags  +2 what the pedal speed / position is over (as LIMS)  +3 steps of take-up left  +4 fuel cut lately (steps)
#   +5 pedal-speed class  +6 the highest in this lag  +7 steps the old torque is held  +8 u16 steps of lag left  +A same, second lag  +F mark
HOLD, FC, CLS, MX, H2, T1, T2, M2 = 3, 4, 5, 6, 7, 8, 10, 15
X1, Y1, U1, V1, W1, HIST = 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24     # last steps: in / out of both lags, torque asked; 6 pedal positions
F_SPEED, F_LATCH, F_SHUT, F_OPEN, F_CUT, F_LAG, F_LAG2, F_PULL = (1 << i for i in range(8))
SETS = {
    '5MT': {
        'mode': '0 1 3 4 1 2 3 4 2 3 4 5 3 3 4 5 3 3 5 5',
        'tau': '.25*11 .125625 .125625 .12625 .15 .175 .1875*4 .18 .18 .0634375 .0634375 .064375 .1 .1375 .15625*4 .145 '
               '.145 .03234375 .03234375 .0334375 .075 .11875 .140625*3 .133125 .1275 .1275 .00125 .00125 .0025 .05 .1 '
               '.125*3 .11*3 .00125 .00125 .0025 .05 .09*7',
        'gf': '0 1.75 1.05 .8 .6 .5*3 0 1.75 1.05 .9 .6 .5*3 0 1.75 .975 .9 .6 .5*3 0 1.5 .9 .8 .59 .5 .6 .6 0 1.5 .865 '
              '.63 .58 .5 .6 .6 0 1.5 .75 .6 .58 .5 .6 .6',
        't2': '0*11 .125*11 .0375*4 .04 .055 .07 .08 .085 .09 .1 .005*4 .0075 .015 .03 .05 .06 .065 .07 .004*4 .00575 '
              '.01125 .0207 .0389 .0499 .0564 .0596 .00125*4 .0025 .005 .01 .02 .0331 .04 .04 .00125*4 .0025 .005 .01 '
              '.02 .0331 .04 .04 .00125*4 .0025 .005 .01 .02 .0331 .04 .04',
        'a0': '3*3 4 4.5 5 6*4 6.5 7 8 8 3*3 4 4.5 5*6 7 8 8 3 3 4 4 5.5 5.5 6*5 7 8 8 3 3 4 4 6*3 7 7.5*3 8*3 5 5 8 10 '
              '12 12 15 18 18 20*5',
        'a1': '1 1 3 3 4 5*6 6.5*3 1.5 1.5 2 4 5*7 6.5*3 1.5 1.5 3 4.5 5.5 6.5 7 8 7 6.5 6.5 7*3 2 2 3 5 7 7 7.5 10 10 '
              '9*5 5 5 8 10 12 12 15 18 18 20*5',
        'b0': '3 3 3.5 3.5 4.5 5 6*4 6.5 7 8 8 3 3 3.5 4.5 4.5 5*6 7 8 8 3 3 3.5 5 5.5 5.5 6*5 7 8 8 3 3 3.5 5.5 6*3 7 '
              '7.5*3 8*3 5 5 8 10 12 12 15 18 18 20*5',
        'b1': '2*3 6 7 7 9 10.5 11 11 12 13*3 2 2 3.5 6 6.5 8 9 11 11 12 12 13*3 3.5 3.5 4 7 8 9 9.5 11 11 12 12 13*3 5 '
              '5 6 7.5 8.5 11.5 11.5 12 12 13*5 5 5 8 10 12 12 15 18 18 20*5',
        'tx': '0*60',
        'h': '.075*14',
        'hf': '.075 .075 .065 .065 .075*10',
        'e1': '.97 .97 .94 .92 .87 .85 .84 .84',
        'e2': '.97 .97 .98 .96 .94 .91 .87 .84',
        'up': '80 80 70*9',
        'lims': '20 50 85 80'},
    '6MT': {
        'mode': '0 1 1 2 1 1 2 3 2 2 3 4 3 3 4 5 3 3 5 5',
        'tau': '.7 .7 .668 .617 .525 .46 .397 .372 .352*3 .53 .527 .491 .435 .375 .314 .289 .274*4 .335775 .31581 .29403 '
               '.2505 .1995 .1725 .15*5 .222 .2088 .1944 .16038 .141426 .13122 .11664 .110079 .10935*3 .1776 .16704 '
               '.15552 .128304 .1131408 .104976 .09331202 .0880632 .08748*3 .1443 .13572 .12636 .104247 .09192689 '
               '.08529301 .07581601 .07155135 .0710775*3',
        'gf': '0 1.25 .75 .5 .35 .325 .33 .33 0 2.25 .6 .45 .85 .75 .7 .7 0 1.67 .7 .6 .708 .625 .54 .54 0 1.25 .85 .78 '
              '.625 .583 .5 .5 0 1.25 .875 .755 .695 .563 .417 .417 0 1.04 1.175 .9 .755 .57 .417 .417',
        't2': '.125*22 .058125*4 .062 .08525 .1085 .124 .13175 .1395 .155 .005*4 .0075 .015 .03 .05 .06 .065 .07 .004*4 '
              '.00575 .01125 .0207 .0389 .0499 .0564 .0596 .00125*4 .0025 .005 .01 .02 .0331 .04 .04 .0001*4 .0002 '
              '.0004 .0008 .0016 .002648 .0032 .0032 0*11',
        'a0': '2*3 3.2 3.5*3 4 3.5 4.5 5.5 6 8 9.5 2 2.5 2.5 3.7 4*3 4.2 5 4.5 6 6.5 8.5 10.5 3.5 3 2.5 4 5 5 4.5 6 6 '
              '5.5 7 7.5 9 11 5 3 2.7 4.7 6.2*3 7 8.5 7.5 7.8 8 10.5 12 6 6 8 8 10 12 12 16 18*6',
        'a1': '1 1 1.5 2.75 4 5 5.5 6 6.5 7 6.75 7 9 11.5 1.5*3 3.25 5.25 5.25 5.5 6 6.5 7 6.75 7 9 11.5 1.5 1.5 2.5 '
              '3.75 5.75 6.75 7 7.5 7.5 8 8.25 8.5 10.5 13 2 2 2.5 4.75 7 7.25 8 9 9 9.5 10 10.5 12.5 15 6 6 8 8 10 12 '
              '12 16 18*6',
        'b0': '2.75*4 3 4.5 5*3 4.5 6.5 7*3 3.75 3.75 4.5 5.5*4 5*3 6.5 7*3 5 5 6 5.75 6.5*3 6.25 6 6 8*4 6 6 6.25 6.25 '
              '7 6.75 7.25 7.5 7.25 7 10*4 6 6 8 8 10 12 12 16 18*6',
        'b1': '2.5*3 3 4 6 6.75 7 7.5 7.75 7.75 8 9 10 3.5*3 4.25 5.5 6 6.5 7 7 6.5*3 9 10 3.75*3 5.5 6 7.25 8 8 9.5 10 '
              '10.5 10.5 12 14 6*3 7 6.75 8.75 10 10 10.5 11 11.5 12 14 16 6 6 8 8 10 12 12 16 18*6',
        'tx': '0*16 .0075 .01 .015 .05 0*3 -0.01 0 0 -0.01 -0.005 .015 .05 0*3 -0.01 .02 0 -0.007 -0.01 -0.01 .005 0*3 '
              '-0.01 -0.01 0 -0.007 -0.01 -0.01 -0.005 0*3 -0.01 0 0 -0.007 -0.005*3',
        'h': '.05*3 .075*3 .064 .056 .05 .045 .041 .038 .035 .032',
        'hf': '.12 .1 .08*3 .075 .057 .05 .045 .04 .035 .03*3',
        'e1': '.9 .9 .94 .85 .875*3 .85',
        'e2': '.9 .9 .825 .925 .925 .95 .98 .98',
        'up': '80 80 70*6 80*3',
        'lims': '30 60 80 70'},
    '6MT low 1st': {
        'mode': '0 1 3 4 1 2 3 4 2 3 4 5 3 3 4 5*5',
        'tau': '.25*11 .125625 .125625 .12625 .15 .175 .1875*4 .18 .18 .0634375 .0634375 .064375 .1 .1375 .15625*4 .145 '
               '.145 .0323475 .0323475 .0334375 .075 .11875 .140625*3 .133125 .1275 .1275 .0323475 .0323475 .0334375 '
               '.075 .11875 .140625*3 .133125 .1275 .1275 .00125 .00125 .0025 .05 .1 .125*3 .11*3',
        'gf': '0 2 1.1 .975 .7 .575 .6 .5 0 2 1.125 .975 .7 .575 .6 .5 0 2 1.15 .975 .675 .575 .6 .5 0 1.75 1.15 .925 '
              '.675 .625 .6 .6 0 1.5 1 .85 .65 .625 .6 .6 0 1.5 .65 .5 .675 .6 .525 .6',
        't2': '.125*22 .0375*4 .04 .055 .07 .08 .085 .09 .1 .00725*4 .010875 .02175 .0435 .0725 .087 .09425 .1015 '
              '.0058*4 .0083375 .0163125 .030015 .056405 .072355 .08178 .08642 .001875*4 .00375 .0075 .015 .03 .04965 '
              '.06 .06 .001375*4 .00275 .0055 .011 .022 .03641 .044 .044 0*11',
        'a1': '3 3 3.5 3.5 4.5 5 6*4 6.5 7 8 8 3 3 3.5 4.5 4.5 5*6 7 8 8 3 3 3.5 5 5.5 5.5 6*5 7 8 8 3 3 3.5 5.5 6*3 7 '
              '7.5*3 8*3 5 5 8 10 12 12 15 18 18 20*5',
        'b0': '3*4 4.5 5 6*4 6.5 7 8 8 3*3 4 4.5 5 6*4 6.5 7 8 8 3*3 4.5 5.5 5.5 6*4 6.5 7 8 8 3 3 3.5 5.5 6*3 7 7.5*3 '
              '8*3 5 5 8 10 12 12 15 18 18 20*5',
        'b1': '3 3 3.5 3.5 4.5 5 6*4 6.5 7 8 8 3 3 3.5 4.5 4.5 5*6 7 8 8 3 3 3.5 5 5.5 5.5 6*5 7 8 8 3 3 3.5 5.5 6*3 7 '
              '7.5*3 8*3 5 5 8 10 12 12 15 18 18 20*5',
        'tx': '0*47 -0.0025 -0.01 -0.015 0*10',
        'e1': '.97 .97 .98*3 .85 .84 .84',
        'e2': '.97 .97 .98 .9 .87*3 .84'},
}
_RPM14 = [500.0 * i for i in range(1, 15)]
_PROG, _N = [i / 10 for i in range(11)], lambda n: [float(i) for i in range(n)]
AXES = {'rpm': _RPM14, 'prog': _PROG, 'rpmx': [750.0 + 250 * i for i in range(10)], 'rpmp': _RPM14[:11], 'n': _N(8)}
#   name: (rows' axis, rows, columns' axis, columns); columns None: one row of numbers. Values: all rows of the first column, ...
SHAPE = {'mode': ('n', 4, 'n', 5), 'tau': ('prog', 11, 'n', 6), 'tx': ('rpmx', 10, 'n', 6), 'gf': ('n', 8, 'n', 6), 't2': ('prog', 11, 'n', 8),
         'a0': ('rpm', 14, 'n', 5), 'a1': ('rpm', 14, 'n', 5), 'b0': ('rpm', 14, 'n', 5), 'b1': ('rpm', 14, 'n', 5),
         'h': ('rpm', 14, None, 1), 'hf': ('rpm', 14, None, 1), 'e1': ('n', 8, None, 1), 'e2': ('n', 8, None, 1), 'up': ('rpmp', 11, None, 1)}
RANGE = {'mode': (0, 5), 'tau': (0, 2), 'tx': (-0.1, 0.1), 'gf': (0, 4), 't2': (0, 1), 'a0': (0, 30), 'a1': (0, 30), 'b0': (0, 30), 'b1': (0, 30),
         'h': (0, 0.3), 'hf': (0, 0.3), 'e1': (0.5, 1), 'e2': (0.5, 1), 'up': (0, 200)}
STR_RANGE = (0.0, 2.0)
O_VER, O_PREV, O_STR, O_LIMS = 0, 4, 8, 0x10                # offsets in the area; LIMS: 8 pairs (value, less by this to fall back)
_o = O_LIMS + 64
O_AXIS, O_DATA, O_DESC = {}, {}, {}
for _k, _v in AXES.items(): O_AXIS[_k] = _o; _o += 4 * len(_v)
for _k, (_, _r, _, _c) in SHAPE.items(): O_DATA[_k] = _o; _o += 4 * _r * _c
for _k in SHAPE: O_DESC[_k] = _o; _o += 20
O_CODE = 0xC00
assert _o <= O_CODE and O_DESC['a1'] - O_DESC['a0'] == 20 and O_DESC['b0'] - O_DESC['a0'] == 40


def _nums(s):
    out = []
    for t in s.split():
        v, _, n = t.partition('*'); out += [float(v)] * int(n or 1)
    return out


def values(gearbox):
    """Mazda's numbers for a gearbox: '5MT', '6MT' (3.815 first gear), '6MT low 1st' (3.709)"""
    return {k: _nums(SETS[gearbox].get(k) or SETS['5MT'][k]) for k in SETS['5MT']}


def gearbox_of(rom):
    g = AD.gearbox(rom) or {'type': '5MT', 'ratios': [3.136]}
    return '5MT' if g['type'] == '5MT' else '6MT low 1st' if abs(g['ratios'][0] - 3.709) < 0.01 else '6MT'


def supported(A):
    return AD.extra(A, 'smooth') is not None


def _where(A):
    x = dict(AD.extra(A, 'smooth')); a = x['area']
    return SimpleNamespace(A=A, x=x, AREA=a, AREA_END=a + SIZE, CODE=a + O_CODE, STR=a + O_STR, S=0xFFFF0000 | x['ram'],
                           DATA={k: a + o for k, o in O_DATA.items()}, AXIS={k: a + o for k, o in O_AXIS.items()})


where = AD.by_extra('smooth', _where)


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    ld = lambda off, fr: f'    mov #{off},r0\n    fmov.s @(r0,r14),{fr}\n'
    st = lambda off, fr: f'    mov #{off},r0\n    fmov.s {fr},@(r0,r14)\n'
    s8 = lambda v: v - 256 if v > 127 else v
    far = lambda t, to, n: f'    {"bf" if t else "bt"} {n}\n    bra {to}\n    nop\n{n}:\n'
    mark, sw = s8(SIG), s8(SW[1])
    return f'''
PSM:
    mov.l r14,@-r15
    mov.l r13,@-r15
    mov.l r12,@-r15
    mov.l r11,@-r15
    mov.l r10,@-r15
    mov.l r9,@-r15
    mov.l r8,@-r15
    sts.l pr,@-r15
    .word 0xFFCB,0xFFDB,0xFFEB,0xFFFB       ; fr12-fr15 -> stack
    li r14,S
    li r1,WANT
    fmov.s @r1,fr12             ; fr12 = torque asked for
    li r1,THR
    fmov.s @r1,fr14             ; fr14 = throttle asked for
    li r1,SW
    mov.b @r1,r0
    cmp/eq #{sw},r0
    bf p_clr
    mov.b @(3,r1),r0
    cmp/eq #{SW[2]},r0
    bf p_clr
    mov.b @(2,r1),r0
    tst #1,r0
    bt p_clr
    li r1,DEC
    mov.b @r1,r0
    tst r0,r0
    bf p_clr
    mov.b @r14,r0
    cmp/eq #{mark},r0
    bf p_clr
    mov.b @({M2},r14),r0
    cmp/eq #{SIG2},r0
    bf p_clr
    bra p_run
    nop
    .pool
p_clr:                          ; off, clutch down or first call: as if the pedal had been where it is for a while
    mov #0,r0
    mov #{X1 // 4},r2
    mov r14,r1
p_c0:
    mov.l r0,@r1
    add #4,r1
    dt r2
    bf p_c0
    mov #5,r2
p_c1:
    fmov.s fr12,@r1
    add #4,r1
    dt r2
    bf p_c1
    mov #6,r2
p_c2:
    fmov.s fr14,@r1
    add #4,r1
    dt r2
    bf p_c2
    li r1,IVS
    mov.b @r1,r0
    tst r0,r0
    mov #{F_OPEN},r0
    bt p_c3
    or #{F_SHUT},r0
p_c3:
    or #{F_PULL},r0
    mov.b r0,@(1,r14)
    mov #{SIG2},r0
    mov.b r0,@({M2},r14)
    mov #{mark},r0
    mov.b r0,@r14
    fmov fr12,fr4
    bra p_put
    nop
    .pool
; ---- pedal speed, % per 0.1 s over the last 30 ms
p_run:
    li r12,LOOK3
    li r11,LOOK2
    mov.b @(1,r14),r0
    extu.b r0,r10               ; r10 = the flags of the last step, r9 = the new ones
    mov #0,r9
    li r1,RPM
    fmov.s @r1,fr13             ; fr13 = rpm
{ld(HIST, 'fr0')}
    fmov fr14,fr15
    fsub fr0,fr15
{k('C_003', 'fr0')}
    fdiv fr0,fr15
{k('C_01', 'fr0')}
    fmul fr0,fr15               ; fr15 = pedal speed
    mov r14,r1
    add #{HIST},r1
    mov #5,r2
p_h:
    mov.l @(4,r1),r0
    mov.l r0,@r1
    add #4,r1
    dt r2
    bf p_h
    fmov.s fr14,@r1
    mov.b @(2,r14),r0           ; what it is over: speed 4 x, position 4 x -> r8
    extu.b r0,r2
    mov #0,r8
    mov #1,r4
    li r5,LIMS
    mov #8,r6
    fmov fr15,fr2
p_l:
    mov r6,r0
    cmp/eq #4,r0
    bf p_l1
    fmov fr14,fr2
p_l1:
    fmov.s @r5,fr0
    add #4,r5
    tst r4,r2
    bt p_l2
    fmov.s @r5,fr1
    fsub fr1,fr0
p_l2:
    add #4,r5
    fcmp/gt fr2,fr0
    bt p_l3
    or r4,r8
p_l3:
    shll r4
    dt r6
    bf p_l
    mov r8,r0
    mov.b r0,@(2,r14)
    li r1,FUEL                  ; the fuel cut, kept for 20 ms
    fmov.s @r1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf p_f1
    mov.b @({FC},r14),r0
    tst r0,r0
    bt p_f2
    add #-1,r0
    bra p_f2
    nop
p_f1:
    mov #4,r0
p_f2:
    mov.b r0,@({FC},r14)
{k('SPEED', 'fr0')}
{k('C_8', 'fr1')}
    mov r10,r0
    tst #{F_SPEED},r0
    bt p_s1
{k('C_5', 'fr1')}
p_s1:
    fcmp/gt fr1,fr0
    bf p_s2
    mov #{F_SPEED},r0
    or r0,r9
p_s2:
    mov.b @({HOLD},r14),r0      ; (kept as it was while the take-up runs)
    tst r0,r0
    bt p_s3
    mov r10,r0
    and #{F_LATCH},r0
    bra p_s4
    nop
p_s3:
    mov r9,r0
    and #{F_SPEED},r0
    shll r0
p_s4:
    or r0,r9
    li r1,IVS
    mov.b @r1,r0
    tst r0,r0
    bt p_i1
    mov #{F_SHUT},r0
    or r0,r9
p_i1:
    fldi0 fr1
    mov r10,r0
    tst #{F_OPEN},r0
    bt p_i2
{k('C_M05', 'fr1')}
p_i2:
    fcmp/gt fr1,fr14
    bf p_i3
    mov #{F_OPEN},r0
    or r0,r9
p_i3:
    bra p_t0
    nop
    .pool
; ---- the pedal just opened? r7
p_t0:
    mov #0,r7
    mov r9,r0
    tst #{F_SHUT},r0
    bf p_t1
    mov r10,r0
    tst #{F_SHUT},r0
    bf p_t2
p_t1:
    mov r9,r0
    tst #{F_OPEN},r0
    bt p_t3
    mov r10,r0
    tst #{F_OPEN},r0
    bf p_t3
    mov.b @({HOLD},r14),r0
    tst r0,r0
    bf p_t3
p_t2:
    mov #1,r7
p_t3:
    mov #0,r13                  ; r13: nonsense from the pedal
{k('C_120', 'fr0')}
    fcmp/gt fr0,fr14
    bt p_d1
{k('C_300', 'fr0')}
    fcmp/gt fr0,fr15
    bf p_d2
p_d1:
    mov #1,r13
p_d2:
    mov #0,r0
    tst r13,r13
    bf p_h9
    tst r7,r7
    bt p_h5
    mov r9,r0
    tst #{F_LATCH},r0
    mov #0,r0
    bt p_h9
    li r4,D_h
    mov.b @({FC},r14),r0
    tst r0,r0
    bt p_h2
    li r4,D_hf
p_h2:
    fmov fr13,fr4
    jsr @r11
    nop
{k('C_200', 'fr1')}
    bsr STEPS
    nop
    bra p_h9
    nop
p_h5:
    mov.b @({HOLD},r14),r0
    tst r0,r0
    bt p_h9
    add #-1,r0
p_h9:
    mov.b r0,@({HOLD},r14)
    tst r0,r0
    bf p_hold
    bra p_free
    nop
; ---- take-up: a little torque only
p_hold:
    mov r8,r0
    mov #0,r2
    tst #1,r0
    bt p_k1
    mov #1,r2
    tst #2,r0
    bt p_k1
    mov #2,r2
    tst #4,r0
    bt p_k1
    mov #3,r2
    and #0x18,r0
    cmp/eq #0x18,r0
    bf p_k1
    mov #4,r2
p_k1:
    mov.b @({CLS},r14),r0
    cmp/hi r2,r0
    bf p_k2
    mov r0,r2
p_k2:
    mov r2,r0
    mov.b r0,@({CLS},r14)
    mov.b @({MX},r14),r0
    cmp/hi r0,r2
    bf p_k3
    mov r2,r0
    mov.b r0,@({MX},r14)
p_k3:
    mov.b @({FC},r14),r0
    tst r0,r0
    mov #{F_CUT},r0
    bf p_k4
    mov r10,r0
    and #{F_CUT},r0
p_k4:
    or r0,r9
    mov #{F_LAG},r0
    or r0,r9
    mov #100,r0
    shll2 r0
    mov.w r0,@({T1},r14)        ; the lag after it: at most 400 steps
    li r4,D_a0
    mov r9,r0
    tst #{F_CUT},r0
    bt p_k5
    add #40,r4
p_k5:
    li r1,AC
    mov.b @r1,r0
    tst r0,r0
    bt p_k6
    add #20,r4
p_k6:
    lds r2,fpul
    float fpul,fr5
    fmov fr13,fr4
    jsr @r12
    nop
{k('ADD', 'fr5')}
    fadd fr0,fr5
    li r4,TMAP
    fmov fr13,fr4
    jsr @r12
    nop
{k('C_TQ', 'fr1')}
    fmul fr1,fr0
    fmov fr0,fr15               ; fr15 = the torque the lag starts from
    fcmp/gt fr15,fr12
    bt p_k7
    fmov fr12,fr15
p_k7:
    fmov fr15,fr14
    bra p_two
    nop
    .pool
; ---- after it: the lag. fr14 = its answer
p_free:
    mov #0,r0
    mov.b r0,@({CLS},r14)
    mov r10,r0
    tst #{F_LAG},r0
    bt p_none
    mov.w @({T1},r14),r0
    tst r0,r0
    bt p_none
    add #-1,r0
    mov.w r0,@({T1},r14)
    tst r0,r0
    bt p_none
    mov #{Y1},r0
    bsr PROG
    nop
    fmov fr0,fr15               ; fr15 = how far it has got, 0-1
    bsr GEARF
    nop
    li r4,D_e1
    jsr @r11
    nop
    fcmp/gt fr15,fr0
    bt p_lag
p_none:
    mov #0,r0
    mov.b r0,@({MX},r14)
    fmov fr12,fr14
    bra p_nx
    nop
p_lag:
    mov #{F_LAG},r0
    or r0,r9
    mov #0,r2
    mov r8,r0
    tst #0x20,r0
    bt p_m1
    mov #1,r2
    tst #0x40,r0
    bt p_m1
    mov #2,r2
    tst #0x80,r0
    bt p_m1
    mov #3,r2
p_m1:
    lds r2,fpul
    float fpul,fr4
    mov.b @({MX},r14),r0
    lds r0,fpul
    float fpul,fr5
    li r4,D_mode
    jsr @r12
    nop
    fmov fr0,fr14               ; fr14 = mode
    fmov fr15,fr4
    fmov fr14,fr5
    li r4,D_tau
    jsr @r12
    nop
    fmov fr0,fr15
    fmov fr13,fr4
    fmov fr14,fr5
    li r4,D_tx
    jsr @r12
    nop
    fadd fr0,fr15
    bsr GEARF
    nop
    fmov fr14,fr5
    li r4,D_gf
    jsr @r12
    nop
    fmul fr0,fr15
    fmov fr15,fr7
{ld(X1, 'fr5')}
{ld(Y1, 'fr6')}
    bsr LAG
    nop
    fmov fr0,fr14
p_nx:
    fmov fr12,fr15
; ---- more pedal while it pulls already
p_two:
{st(X1, 'fr15')}
{st(Y1, 'fr14')}
    li r4,D_up
    fmov fr13,fr4
    jsr @r11
    nop
    mov r9,r0
    tst #{F_SHUT},r0
    bf p_u0
{k('C_5', 'fr1')}
    fmov fr0,fr2
    fsub fr1,fr2
    fcmp/gt fr12,fr2
    bt p_u0
    fcmp/gt fr0,fr12
    mov #{F_PULL // 2},r0
    shll r0                     ; (T goes, the next line asks again)
    fcmp/gt fr0,fr12
    bt p_u1
    mov r10,r0
    and #{F_PULL},r0
p_u1:
    or r0,r9
p_u0:
    bra p_v0
    nop
    .pool
p_v0:
    mov r9,r0
    tst #{F_PULL},r0
    bt p_v5
    tst #{F_SPEED},r0
    bt p_v5
    mov r10,r0
    tst #{F_PULL},r0
    bf p_v5
    mov.b @({HOLD},r14),r0
    tst r0,r0
    bf p_v5
    fldi1 fr0
{k('C_6', 'fr1')}
    bsr STEPS
    nop
    bra p_v9
    nop
p_v5:
    mov.b @({H2},r14),r0
    tst r0,r0
    bt p_v9
    add #-1,r0
p_v9:
    mov.b r0,@({H2},r14)
    tst r0,r0
    bt p_w1
{ld(U1, 'fr14')}
    mov #{F_LAG2},r0
    or r0,r9
    mov #50,r0
    shll2 r0
    mov.w r0,@({T2},r14)
    bra p_w5
    fmov fr14,fr15
p_w1:
    fmov fr12,fr14              ; fr14 = in, fr15 = out of the second lag
    mov r10,r0
    tst #{F_LAG2},r0
    bt p_w4
    mov.w @({T2},r14),r0
    tst r0,r0
    bt p_w4
    add #-1,r0
    mov.w r0,@({T2},r14)
    tst r0,r0
    bt p_w4
    mov #{V1},r0
    bsr PROG
    nop
    fmov fr0,fr15
    bsr GEARF
    nop
    li r4,D_e2
    jsr @r11
    nop
    fcmp/gt fr15,fr0
    bf p_w4
    mov #{F_LAG2},r0
    or r0,r9
    bsr GEARF
    nop
    fmov fr4,fr5
    fmov fr15,fr4
    li r4,D_t2
    jsr @r12
    nop
    fmov fr0,fr7
{ld(U1, 'fr5')}
{ld(V1, 'fr6')}
    bsr LAG
    nop
    bra p_w5
    fmov fr0,fr15
p_w4:
    fmov fr12,fr15
p_w5:
{st(U1, 'fr14')}
{st(V1, 'fr15')}
{st(W1, 'fr12')}
    mov r9,r0
    mov.b r0,@(1,r14)
    fmov fr12,fr4
    tst #{F_LAG2},r0
    bt p_o1
    fmov fr15,fr4
p_o1:
    tst #{F_LAG},r0
    bt p_put
{ld(Y1, 'fr4')}
; ---- on to the factory's last shaping, with ours in place of the torque asked for
p_put:
    fcmp/gt fr4,fr12
    bt p_p1
    fmov fr12,fr4               ; never more than asked (or not a number)
p_p1:
    li r1,WANT
    fmov.s fr4,@r1
    li r1,PREV
    mov.l @r1,r0
    jsr @r0
    nop
    li r1,WANT
    fmov.s fr12,@r1
    .word 0xFFF9,0xFEF9,0xFDF9,0xFCF9
    lds.l @r15+,pr
    mov.l @r15+,r8
    mov.l @r15+,r9
    mov.l @r15+,r10
    mov.l @r15+,r11
    mov.l @r15+,r12
    mov.l @r15+,r13
    rts
    mov.l @r15+,r14
    .pool
STEPS:                          ; fr0 x fr1 x STR, to the nearest -> r0 (over 100: 0)
    fmul fr1,fr0
{k('STR', 'fr1')}
    fmul fr1,fr0
{k('C_05', 'fr1')}
    fadd fr1,fr0
    ftrc fr0,fpul
    sts fpul,r0
    mov #100,r1
    cmp/hi r1,r0
    bf e_1
    mov #0,r0
e_1:
    rts
    nop
GEARF:                          ; -> fr4 = gear
    li r1,GEAR
    mov.b @r1,r0
    extu.b r0,r0
    lds r0,fpul
    rts
    float fpul,fr4
PROG:                           ; r0 = a lag's last answer -> fr0 = its share of the torque asked for then, at most 1
    fmov.s @(r0,r14),fr0
{k('C_TINY', 'fr1')}
    fcmp/gt fr1,fr0
    bt g_1
    fmov fr1,fr0
g_1:
{ld(W1, 'fr2')}
    fcmp/gt fr1,fr2
    bt g_2
    fmov fr1,fr2
g_2:
    fcmp/gt fr0,fr2
    bt g_3
    rts
    fldi1 fr0
g_3:
    rts
    fdiv fr2,fr0
LAG:                            ; fr12 in, fr5 / fr6 = in / out a step ago, fr7 = seconds -> fr0
{k('STR', 'fr0')}
    fmul fr0,fr7
    fldi0 fr1
    fcmp/gt fr1,fr7
    bt j_1
    rts
    fmov fr12,fr0
j_1:
{k('C_0005', 'fr0')}
    fcmp/gt fr7,fr0
    bf j_2
    fmov fr0,fr7
j_2:
{k('C_2000', 'fr1')}
    fmul fr7,fr1
{k('C_5', 'fr2')}
    fadd fr2,fr1
    fdiv fr1,fr2                ; 5 / (5 + 2000 T)
    fmov fr12,fr0
    fadd fr5,fr0
    fmul fr2,fr0
    fadd fr2,fr2
    fldi1 fr1
    fsub fr1,fr2
    fmul fr6,fr2
    rts
    fsub fr2,fr0
    .pool
STUB:
    rts
    nop
'''


CONSTS = {'C_003': 0.03, 'C_01': 0.1, 'C_8': 8.0, 'C_5': 5.0, 'C_M05': -0.5, 'C_120': 120.0, 'C_300': 300.0, 'C_200': 200.0, 'C_6': 6.0,
          'C_05': 0.5, 'C_TQ': 1998 / (2000 * 3.1416 * 2), 'C_TINY': 1e-9, 'C_0005': 0.005, 'C_2000': 2000.0}
_CACHE = {}


def assemble(A):
    if A['cal'] in _CACHE: return _CACHE[A['cal']]
    N, x = where(A), AD.extra(A, 'smooth')
    sym = dict(S=N.S, WANT=x['want'], THR=x['thr'], ADD=x['add'], RPM=x['rpm'], TMAP=x['map'], GEAR=x['gear'], DEC=x['dec'], IVS=x['ivs'], AC=x['ac'],
               LOOK2=x['look2'], LOOK3=x['look3'], SPEED=A['speed'], FUEL=A['dfco_mult'], SW=SW[0], PREV=N.AREA + O_PREV, STR=N.STR, LIMS=N.AREA + O_LIMS,
               **{'D_' + k: N.AREA + o for k, o in O_DESC.items()})
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n    .align 4\n' + consts, N.CODE, sym)
    assert N.CODE + len(code) <= N.AREA_END, f'code ends 0x{N.CODE + len(code):05X}'
    _CACHE[A['cal']] = code, L
    return code, L


# ---------------------------------------------------------------- install / remove
def installed(rom, A):
    return supported(A) and len(rom) >= where(A).AREA_END and u32(rom, where(A).AREA) == VERSION


def read_tables(rom, A):
    """-> {'STR': x, table: [values]}; one out of range: Mazda's"""
    N, own, out = where(A), values(gearbox_of(rom)), {}
    v = f32(rom, N.STR); out['STR'] = v if STR_RANGE[0] <= v <= STR_RANGE[1] else 1.0
    for k, (lo, hi) in RANGE.items():
        v = list(struct.unpack_from(f'>{len(own[k])}f', rom, N.DATA[k])); out[k] = v if all(lo - 1e-6 <= x <= hi + 1e-6 for x in v) else own[k]
    return out


def install(rom, A, vals=None, gearbox=None):
    """vals: what read_tables gave before, or some of it. The factory's own numbers for the rest"""
    N, x = where(A), AD.extra(A, 'smooth')
    remove(rom, A)
    head = u32(rom, x['lit'])
    assert head == x['fn'], f'the torque chain (0x{x["lit"]:X}) calls 0x{head:X}, not the factory\'s routine'
    assert all(b == 0xFF for b in rom[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    v = {'STR': 1.0, **values(gearbox or gearbox_of(rom)), **(vals or {})}
    put = lambda a, xs: struct.pack_into(f'>{len(xs)}f', rom, a, *xs)
    struct.pack_into('>2If', rom, N.AREA, VERSION, head, v['STR'])
    r1, r2, r3, k3 = v['lims']
    put(N.AREA + O_LIMS, [10, 3, r1, 3, r2, 3, r3, 2, 40, 2, 15, 2, 35, 2, k3, 2])
    for k, ax in AXES.items(): put(N.AXIS[k], ax)
    for k, (ra, r, ca, c) in SHAPE.items():
        put(N.DATA[k], v[k])
        d = struct.pack('>2H4I', r, c, N.AXIS[ra], N.AXIS[ca], N.DATA[k], 0) if ca else struct.pack('>2H4I', r, 0, N.AXIS[ra], N.DATA[k], 0, 0)
        rom[N.AREA + O_DESC[k]:N.AREA + O_DESC[k] + 20] = d
    code, L = assemble(A)
    rom[N.CODE:N.CODE + len(code)] = code
    struct.pack_into('>I', rom, x['lit'], L['PSM'])


def remove(rom, A):
    if not installed(rom, A): return False
    N = where(A)
    struct.pack_into('>I', rom, AD.extra(A, 'smooth')['lit'], u32(rom, N.AREA + O_PREV))
    rom[N.AREA:N.AREA_END] = b'\xFF' * SIZE
    return True


# ---------------------------------------------------------------- the table editor
CAT = 'Rev Match - Pedal Smoothing'
_X = {'rpm': ('Engine Speed', 'ps_rpm'), 'rpmp': ('Engine Speed', 'ps_rpm'), 'prog': ('Share of the Torque Reached', 'ps_share')}
_XN = {'mode': 'Throttle (0 under 15 %, 1 to 35, 2 to 80, 3 over)', 'gf': 'Gear', 'e1': 'Gear', 'e2': 'Gear'}
_YN = {'mode': 'Pedal Speed (0 slow, 4 fastest)', 'tau': 'Mode', 'gf': 'Mode', 't2': 'Gear', **{k: 'Pedal Speed (0 slow, 4 fastest)' for k in ('a0', 'a1', 'b0', 'b1')}}
_TN = {'h': ('Take-Up Time', 's', 0.005), 'hf': ('Take-Up Time after a Fuel Cut', 's', 0.005),
       'a0': ('Take-Up Throttle', '%', 0.5), 'a1': ('Take-Up Throttle with A/C', '%', 0.5), 'b0': ('Take-Up Throttle after a Fuel Cut', '%', 0.5),
       'b1': ('Take-Up Throttle after a Fuel Cut with A/C', '%', 0.5), 'mode': ('Rise Mode', 'mode', 1), 'tau': ('Rise Time by Mode', 's', 0.01),
       'gf': ('Rise Time Factor by Gear', 'x', 0.05), 'e1': ('Rise Ends at', 'share', 0.01), 't2': ('More Pedal While Pulling - Rise Time', 's', 0.005),
       'e2': ('More Pedal While Pulling - Ends at', 'share', 0.01), 'up': ('More Pedal While Pulling - Counts from', 'Nm', 5)}


def tables_xml(A):
    N = where(A); fmt = lambda i: '%0.0f' if i >= 1 else '%0.1f' if i == 0.5 else '%0.3f' if i == 0.005 else '%0.2f'
    sc = lambda n, u, i, lo, hi: (f'<scaling name="{n}" units="{u}" toexpr="x" frexpr="x" format="{fmt(i)}" min="{lo:g}" max="{hi:g}" inc="{i:g}" '
                                  f'storagetype="float" endian="big"/>\n')
    head = lambda kind, n, a, cnt, s: f'<table level="4" type="{kind}" category="{CAT}" swapxy="true" name="Pedal Smoothing - {n} (custom patch)" address="{a:x}" elements="{cnt}" scaling="{s}"'
    axis = lambda kind, n, a, cnt, s: f'  <table type="{kind} Axis" name="{n}" address="{a:x}" elements="{cnt}" scaling="{s}"/>\n'
    out = sc('ps_rpm', 'rpm', 100, 0, 9000) + sc('ps_share', 'share', 0.05, 0, 1) + sc('ps_n', '', 1, 0, 7) + sc('ps_str', 'x', 0.05, *STR_RANGE)
    out += head('1D', 'Strength (1 Mazda, 0 none)', N.STR, 1, 'ps_str') + '/>\n'
    for k, (n, u, i) in _TN.items():
        ra, r, ca, c = SHAPE[k]; name, s = _X.get(ra) or (_XN[k], 'ps_n')
        out += sc(f'ps_{k}', u, i, *RANGE[k]) + head('3D' if ca else '2D', n, N.DATA[k], r * c, f'ps_{k}') + '>\n'
        if ca: out += axis('X', _YN[k], N.AXIS[ca], c, 'ps_n')
        out += axis('Y', name, N.AXIS[ra], r, s) + '</table>\n'
    return out


# ---------------------------------------------------------------- emulator, self-test
class Emu:
    SP, RET = 0xFFFFBF00, 0xDEAD0

    def __init__(self, rom, A):
        self.X = _core._load('tests/sh2emu.py', 'sh2emu'); self.rom, self.A, self.ram = self.X.Rom(rom), A, bytearray(0x10000)
        self.L, self.N, self.x = assemble(A)[1], where(A), AD.extra(A, 'smooth')
        self.rom[self.N.AREA + O_PREV:self.N.AREA + O_PREV + 4] = struct.pack('>I', self.L['STUB'])
        self.switch(True)

    def b(self, a, v): self.ram[a & 0xFFFF] = v & 0xFF
    def f(self, a, v): struct.pack_into('>f', self.ram, a & 0xFFFF, v)
    def rf(self, a): return f32(self.ram, a & 0xFFFF)
    def switch(self, on): self.b(SW[0], SW[1]); self.b(SW[0] + 3, SW[2]); self.b(SW[0] + 2, on)

    def step(self, torque, thr=0.0, add=0.0, rpm=3000.0, speed=60.0, gear=3, ivs=0, dec=0, ac=0, fuel=1.0):
        """5 ms -> the torque handed on"""
        x, A = self.x, self.A
        for a, v in ((x['want'], torque), (x['thr'], thr), (x['add'], add), (x['rpm'], rpm), (A['speed'], speed), (A['dfco_mult'], fuel)): self.f(a, v)
        for a, v in ((x['gear'], gear), (x['ivs'], ivs), (x['dec'], dec), (x['ac'], ac)): self.b(a, v)
        c = self.X.CPU(self.rom, self.ram); c.r[15], c.PR = self.SP, self.RET
        for i in range(8, 15): c.r[i] = 0x100 + i
        for i in range(12, 16): c.fr[i] = float(i)
        pc = c.run(self.L['PSM'], (self.L['STUB'], self.RET), 4000); assert pc == self.L['STUB'], hex(pc)
        out = self.rf(x['want']); c.run(pc, (self.RET,), 4000); self.steps = c.n
        assert c.r[15] == self.SP and c.r[8:15] == [0x100 + i for i in range(8, 15)] and list(c.fr[12:16]) == [12.0, 13.0, 14.0, 15.0], 'registers'
        assert u32(self.ram, x['want'] & 0xFFFF) == u32(struct.pack('>f', torque), 0), 'the torque asked for was not put back'
        return out

    @property
    def flags(self): return self.ram[(self.N.S + 1) & 0xFFFF]
    def dump(self): o = self.N.S & 0xFFFF; return self.ram[o:o + 16].hex() + ' ' + ' '.join(f'{f32(self.ram, o + i):.3f}' for i in range(16, RAM_LEN, 4))


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines])"""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  pedal smoothing: {what} {info}')
    try:
        N, x, own = where(A), AD.extra(A, 'smooth'), values(gearbox_of(rom)); code, L = assemble(A)
        check('hook and code in place', u32(rom, x['lit']) == L['PSM'] and bytes(rom[N.CODE:N.CODE + len(code)]) == code)
        raw = {k: struct.unpack_from(f'>{len(own[k])}f', rom, N.DATA[k]) for k in RANGE}
        bad = [k for k, (lo, hi) in RANGE.items() if not all(lo - 1e-6 <= v <= hi + 1e-6 for v in raw[k])]
        check('the tables are in range', not bad and STR_RANGE[0] <= f32(rom, N.STR) <= STR_RANGE[1], bad)
        rom = bytearray(rom); struct.pack_into('>f', rom, N.STR, 1.0)                    # the ECU code: with Mazda's numbers, on a copy
        for k in RANGE: struct.pack_into(f'>{len(own[k])}f', rom, N.DATA[k], *own[k])
        shut = dict(torque=-12.0, thr=0.0, ivs=1)
        def fresh(on=True, **kw):
            e = Emu(rom, A); e.switch(on)
            for _ in range(8): e.step(**{**shut, **kw})
            return e
        def tip(e, n=140, torque=80.0, thr=25.0, **kw): return [e.step(torque=torque, thr=thr, ivs=0, **kw) for _ in range(n)]
        t90 = lambda o, top=80.0: next((i for i, v in enumerate(o) if v >= 0.9 * top), len(o)) * 5
        o = tip(fresh()); n = round(own['h'][5] * 200)
        check('pedal opened at 60 km/h: a little torque first, then up to all of it', max(o[:n]) < 25 and o[-1] == 80.0 and 60 < t90(o) < 600
              and all(b >= a - 1e-3 for a, b in zip(o[n:], o[n + 1:])), (max(o[:n]), t90(o), o[-1]))
        e = fresh(); o = tip(e, 40); back = [e.step(torque=30.0, thr=9.0, ivs=0) for _ in range(3)]
        check('less pedal: at once', back == [30.0] * 3 or o[-1] < 30 and max(back) <= 30, back)
        check('clutch down: straight through', tip(fresh(), 5, dec=1) == [80.0] * 5)
        e = fresh(); tip(e, 25); check('  also when it goes down on the way', tip(e, 2, dec=1) == [80.0] * 2 and tip(e, 30) == [80.0] * 30)
        check('standing still: straight through', tip(fresh(speed=3.0), 5, speed=3.0) == [80.0] * 5)
        check('switched off: straight through', tip(fresh(on=False), 5) == [80.0] * 5)
        e = fresh(); e.b(SW[0], 0); check('drive control\'s memory not set up yet: straight through', tip(e, 3) == [80.0] * 3)
        for fill in (0x00, 0xFF, 0x5A) if full else (0xFF,):
            e = Emu(rom, A); o0 = N.S & 0xFFFF; e.ram[o0:o0 + RAM_LEN] = bytes([fill]) * RAM_LEN
            check(f'power-up with {fill:02X} in its memory: straight through', tip(e, 5) == [80.0] * 5)
        if full:
            nan = float('nan'); v = {g: t90(tip(fresh(gear=g), gear=g)) for g in range(1, 6)}
            check('slower in the lower gears', v[1] > v[2] > v[3] >= v[5], v)
            e = fresh(thr=12.0, torque=45.0, ivs=0); o = tip(e, 60, torque=150.0, thr=45.0)
            check('more pedal while pulling: the old torque for 30 ms, then a short lag', o[:6] == [45.0] * 6 and 45 < o[8] < 150 and o[-1] == 150.0, o[:9])
            for what in ('thr', 'rpm', 'speed', 'fuel', 'add'):
                e = fresh(); a = tip(e, 60, **{what: nan}) if what != 'thr' else [e.step(torque=80.0, thr=nan, ivs=0) for _ in range(60)]
                b_ = tip(e, 450); check(f'{what} not a number: never more than asked for, all of it at the latest 2 s after', all(q <= 80.0 for q in a + b_) and b_[-1] == 80.0, (a[-1], b_[-1]))
            e = fresh(); check('the torque asked for not a number: handed on as it is', all(q != q for q in tip(e, 3, torque=nan)))
            check('  and normal again after it', tip(e, 450)[-1] == 80.0)
            e = Emu(rom, A); e.f(N.STR, 0.0) if N.STR >= 0xFFFF0000 else struct.pack_into('>f', e.rom, N.STR, 0.0)
            for _ in range(8): e.step(**shut)
            check('strength 0: straight through', tip(e, 5) == [80.0] * 5)
            e = Emu(rom, A); struct.pack_into('>f', e.rom, N.STR, 2.0)
            for _ in range(8): e.step(**shut)
            check('strength 2: slower', t90(tip(e, 400)) > 1.6 * t90(tip(fresh())))
    except Exception as ex:
        import traceback
        fails.append(f'FAIL  pedal smoothing: self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


_core.PL.wrap(globals())
