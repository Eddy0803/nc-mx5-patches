"""Torque reserve and fast spark (LFJ1EE, needs the ignition cut and the shift controller).

Air is slow (the throttle and the intake take 0.1-0.3 s), spark acts on the next firing. Recent factory ECUs use both: air
for the torque that's needed soon, spark (held back from its best) for the torque needed now. This does the same around the
shift controller (shiftctl.py):

  Torque reserve   clutch down, brake off, below 10 km/h, no accelerator: a little more air (RES Nm when the spark is
                   back), with the spark held back so the revs stay at the idle. The air is trimmed until the measured
                   load shows the reserve. As the clutch bites and the revs sag the spark comes back at once. When the
                   shift controller feels the bite the reserve is over; after RT seconds it fades out.
  Fast spark       upshift hold: the revs fall faster and land without dipping under. Downshift blip: only what is
                   still over the target; the blip itself pushes for longer (Ease Off Early STOP here, not
                   shiftctl's).
  How much spark   wanted / available torque = e, from the shift controller's own engine model (load x A = torque in
                   rpm/s). Retard = 56 u / (1 + 0.9 u), u = 1 - e: the factory torque model's curve (1 - c x^2 about
                   15 deg from best). The shift controller's model is told the retard (its A is A x efficiency), so its
                   learning stays right.
  Never            with the accelerator over 2 % (over the controller's own ask), in a fuel cut, below 500 rpm, more than
                   RMAXA / RMAXS / 25 deg, or while shiftctl's memory isn't set up.

The factory pedal map gives no throttle below 1.5 % pedal and the idle mode ends at 2.3 %: the reserve's pedal starts at 1.5 %.
Hooks: in shiftctl's code, its way out (-> POST here, then on), the A literal of its torque estimate (-> RAM AE) and its
Ease Off Early literal (-> STOP here); the spark-sum hook (-> RET here, then on). Removing it puts them back.

Flash 0xE5C00-0xE65FF. RAM FFFF3CE0-3CFF. PIDs 78 retard (x4), 79 reserve air (pedal % x50).
"""
import os, struct

import core as _core
import sh2text
import lcpop as LP
import shiftctl as SH

FX, AD, LY, OB, RV = LP.FX, LP.AD, LP.LY, LP.OB, SH.RV

AREA, AREA_END = 0xE5C00, 0xE6600
VER, AT_OUT, AT_A, AT_STOP, AT_SP, PREV_SP, PREV_SUP, PREV_DATA, OUTP = (AREA + 4 * i for i in range(9))
OUT_PTR = AREA + 0x24                       # what shiftctl's way out reads now: POST
AT_BITE = AREA + 0x28                       # where shiftctl's BITE literal is (it reads RAM R_BITE now); FFFFFFFF: not hooked
AT_MIG, MIG = AREA + 0x2C, 0x48523021       # 'HR0!': written from 21 Dec on. An older file's HRES 5 (the default then) -> 0: that
                                            # air, unseen by the shift controller's model, was the push at the clutch (21 Dec logs)
FADE_T, FADE_R = 1.25, 80.0                  # after a hold or blip the held-back spark comes back at most 80 deg/s for 0.35 s:
FADE_MIN = 20.0                             # (21 Dec: as the air the shift left goes: retard for the steady load of the pedal now
                                            # against the measured load, between 20 and 80 deg/s back, for at most FADE_T s)
                                            # the air it was trimming is still in the intake (19 Dec: a push at the clutch)
BITE_RES = 1.5                              # while the reserve runs a bite must be over BITE + 1.5 x the reserve's torque
VERSION = 0x53524531                        # 'SRE1'
NAMES_T = ('RES', 'RT', 'RMAXA', 'RMAXS', 'RMAXB', 'KS', 'KSB', 'LEAD', 'KI', 'RDEC', 'STOP', 'HRES', 'KSU')
TBL = {k: AREA + 0x40 + 4 * i for i, k in enumerate(NAMES_T)}
CODE = AREA + 0x80
DEFAULTS = {'RES': 10.0, 'RT': 8.0, 'RMAXA': 20.0, 'RMAXS': 20.0, 'RMAXB': 12.0, 'KS': 8.3, 'KSB': 45.0, 'LEAD': 0.03, 'KI': 0.006,
            'RDEC': 8.0, 'STOP': 0.04, 'HRES': 0.0, 'KSU': 25.0}   # 19 Dec: KSU 25 (was KS 8.3), KSB 25 -> 45, STOP 0.08 -> 0.04; 21 Dec HRES 5 -> 0
LIMITS = {'RES': (0.0, 20.0), 'RT': (1.0, 20.0), 'RMAXA': (0.0, 25.0), 'RMAXS': (0.0, 25.0), 'RMAXB': (0.0, 25.0), 'KS': (2.0, 30.0),
          'KSB': (5.0, 60.0), 'LEAD': (0.0, 0.15), 'KI': (0.0, 0.03), 'RDEC': (1.0, 40.0), 'STOP': (0.0, 0.3), 'HRES': (0.0, 10.0), 'KSU': (2.0, 40.0)}
NAMES = {'RES': 'Torque reserve pulling away (Nm, 0 = off)', 'RT': 'Reserve held for at most (s)',
         'RMAXA': 'Most spark held back, pulling away (deg)', 'RMAXS': 'Most spark held back in a shift (deg, 0 = off)',
         'STOP': 'Downshift: ease off early (s)', 'HRES': 'Upshift: air kept ready under the spark (% pedal, 0 = off)'}
SR = 0xFFFF3CE0
#  +0 u8 0x53  +1 u8 mode (1: reserve / its fade)  +3 u8 0xC5
R_RET, R_AE, R_TP, R_HOLD, R_BITE, R_SF = 4, 8, 0xC, 0x10, 0x14, 0x18
SR_END = SR + 0x20
PIDS = (0x78, 0x79)
NM = 56.0                                   # rpm/s per Nm (shiftctl's engine model, 0.17 kg m2)
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'flash overlaps a public patch'
assert AREA_END <= 0xE6600 and SR >= 0xFFFF3CE0 and not set(PIDS) & (set(SH.PIDS) | {0x76, 0x77})
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)

u32, f32 = LP.u32, LP.f32


def supported(A):
    return SH.supported(A) and A.get('cal') == 'LFJ1EE'      # built on LFJ1EE's addresses (SH.LOAD, SH.DFCO)


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    O = SH.O
    ld = lambda base, off, fr: f'    mov #{off},r0\n    fmov.s @(r0,{base}),{fr}\n'
    st = lambda off, fr: f'    mov #{off},r0\n    fmov.s {fr},@(r0,r7)\n'
    sh = lambda name, fr: ld('r6', O[name], fr)
    go, least, most = LP._snips()                                          # branch any distance; clamp to a constant
    return f'''
; =============== POST: shiftctl's way out. fr3 = outgoing pedal, fr7 = seconds since its last call.
; Uses r0-r3, r5-r7, fr0-fr2, fr4-fr11 (what shiftctl may use); fr3 may grow. Goes on to where shiftctl went.
POST:
    li r7,SR
    li r6,SS
    mov.l @r6,r0
    li r1,0xFF0000FF
    and r1,r0
    li r1,0x5C0000A3
    cmp/eq r1,r0
{go(0, 'z_off')}
    mov.l @r7,r0
    li r1,0xFF0000FF
    and r1,r0
    li r1,0x530000C5
    cmp/eq r1,r0
    bt p_sig
    mov #0,r0                   ; memory lost: the shift controller starts again too (its model may have read garbage)
    mov.b r0,@r6
    bra z_off
    nop
p_sig:
{k('RPM', 'fr4')}
{k('C_500', 'fr0')}
    fcmp/gt fr0,fr4
    bt p_run
z_off:                          ; not running, or memory lost: all off
    li r0,0x530000C5
    mov.l r0,@r7
    fldi0 fr0
{st(R_RET, 'fr0')}
{st(R_TP, 'fr0')}
{st(R_HOLD, 'fr0')}
{st(R_SF, 'fr0')}
{k('T_A', 'fr0')}
{st(R_AE, 'fr0')}
{k('T_SBITE', 'fr0')}
{st(R_BITE, 'fr0')}
    bra p_out
    nop
    .pool
p_run:
{k('SPEED', 'fr5')}
    mov #0,r5                   ; r5 = 1: no accelerator, fuel on
{k('PEDAL', 'fr0')}
{k('C_2', 'fr1')}
    fcmp/gt fr0,fr1
    bf p_1
    mov #1,r5
p_1:
{k('DFCO', 'fr0')}
{k('C_HALF', 'fr1')}
    fcmp/gt fr0,fr1
    bf p_2
    mov #0,r5                   ; fuel cut
p_2:
{k('LOAD', 'fr6')}
{least('fr6', 'C_008')}
{most('fr6', 'C_1P2')}
{k('T_A', 'fr0')}
    fmul fr0,fr6                ; fr6 = torque available at full spark, rpm/s
{sh('ril', 'fr9')}
{least('fr9', 'C_800')}
{most('fr9', 'C_6000')}
    mov r6,r1
    add #{SH.AS_ON},r1
    mov.b @r1,r3                ; r3 = anti-stall running
    bra w_0
    nop
    .pool
w_0:                            ; ---- r2 = the reserve wanted
    mov #0,r2
    tst r5,r5
{go(1, 'w_no')}
{sh('arm', 'fr0')}
{k('C_HALF', 'fr1')}
    fcmp/gt fr1,fr0
{go(0, 'w_no')}
    li r1,T_BRK
    mov.l @r1,r1
    mov r1,r0
    shlr16 r0
    li r2,0xFFFF
    cmp/eq r2,r0
    mov #0,r2
{go(0, 'w_no')}
    mov.b @r1,r0
    cmp/eq #1,r0
{go(1, 'w_no')}
{k('C_10', 'fr0')}
    fcmp/gt fr5,fr0
{go(0, 'w_no')}
    mov.b @(1,r6),r0
    tst r0,r0
{go(0, 'w_no')}
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
{go(0, 'w_no')}
{k('T_RT', 'fr0')}
{ld('r7', R_HOLD, 'fr1')}
    fcmp/gt fr1,fr0
{go(0, 'w_no')}
{k('T_RES', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
{go(0, 'w_no')}
    mov #1,r2
w_no:                           ; ---- how long it has been held
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt h_1
    tst r3,r3
    bf h_1
    fldi0 fr0
{st(R_HOLD, 'fr0')}
    bra h_2
    nop
h_1:
    tst r2,r2
    bt h_2
{ld('r7', R_HOLD, 'fr0')}
    fadd fr7,fr0
{st(R_HOLD, 'fr0')}
h_2:                            ; ---- the reserve's air (pedal %)
    tst r3,r3
{go(0, 't_zero')}
{k('C_2', 'fr0')}
    fcmp/gt fr0,fr5
{go(1, 't_zero')}
    tst r2,r2
{go(1, 't_dec')}
    fmov fr9,fr0
{k('T_RES', 'fr1')}
{k('C_NM', 'fr2')}
    fmul fr2,fr1
    fadd fr1,fr0
    fsub fr6,fr0
{k('T_KI', 'fr1')}
    fmul fr1,fr0                ; fr0 = (idling losses + reserve - available) x KI
{ld('r7', R_RET, 'fr1')}
{k('T_RMAXA', 'fr2')}
{k('C_HALF', 'fr8')}
    fsub fr8,fr2
    fcmp/gt fr1,fr2
    bt t_1
{sh('idl', 'fr1')}
{k('C_20', 'fr2')}
    fadd fr2,fr1
    fcmp/gt fr1,fr4
    bf t_1
{most('fr0', 'C_MHALF', 'fr1')}
t_1:                            ; (no spark left and still over the idle: less air)
{least('fr0', 'C_M2', 'fr1')}
{most('fr0', 'C_P2', 'fr1')}
    fmul fr7,fr0
{ld('r7', R_TP, 'fr1')}
    fadd fr0,fr1
{least('fr1', 'ZERO')}
{most('fr1', 'C_4')}
{st(R_TP, 'fr1')}
    bra t_end
    nop
    .pool
t_dec:
{ld('r7', R_TP, 'fr1')}
    fmov fr7,fr0
    fadd fr0,fr0
    fsub fr0,fr1
{least('fr1', 'ZERO')}
{st(R_TP, 'fr1')}
    bra t_end
    nop
t_zero:
    fldi0 fr0
{st(R_TP, 'fr0')}
    mov #0,r0
    mov.b r0,@(1,r7)
t_end:                          ; ---- fr10 = wanted / available, fr11 = most retard
    fldi1 fr10
{k('T_RMAXA', 'fr11')}
    tst r5,r5
{go(1, 'e_done')}
    mov.b @(1,r6),r0
    cmp/eq #1,r0
{go(1, 'e_shift')}
    cmp/eq #2,r0
{go(1, 'e_shift')}
    tst r3,r3
{go(0, 'e_stall')}
{ld('r7', R_TP, 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt e_res
    mov.b @(1,r7),r0
    tst r0,r0
{go(1, 'e_done')}
{ld('r7', R_RET, 'fr0')}
    fcmp/gt fr1,fr0
{go(0, 'e_done')}
e_res:                          ; keep the idle: losses + KS x (idle - rpm 0.1 s ahead)
{sh('idl', 'fr0')}
    fsub fr4,fr0
{sh('acc', 'fr1')}
{k('C_01', 'fr2')}
    fmul fr2,fr1
    fsub fr1,fr0
{k('T_KS', 'fr1')}
    fmul fr1,fr0
    fadd fr9,fr0
    bra e_div
    nop
    .pool
e_stall:                        ; the shift controller's anti-stall: only over its target, only while the clutch is down
{sh('tgt', 'fr0')}
    fcmp/gt fr4,fr0             ; under the target: no spark held back (the revs need all of it; at idle the spark is
    bt s_0                      ; already far from its best, so each degree costs more than the model says)
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt s_1
s_0:
    fldi0 fr11
    bra s_2
    nop
s_1:
{most('fr11', 'T_RMAXB')}
s_2:
{sh('tgt', 'fr0')}
    fsub fr4,fr0
{sh('acc', 'fr1')}
{k('C_005', 'fr2')}
    fmul fr2,fr1
    fsub fr1,fr0
{k('T_KS', 'fr1')}
    fmul fr1,fr0
{sh('asl', 'fr1')}
    fadd fr1,fr0
    bra e_div
    nop
e_shift:                        ; hold / blip (r2 = state)
    mov r0,r2
{k('T_RMAXS', 'fr11')}
{sh('tgt', 'fr8')}
{sh('dv', 'fr2')}
    fmul fr8,fr2
    fmov fr5,fr1
{least('fr1', 'C_5', 'fr0')}
    fdiv fr1,fr2
{least('fr2', 'C_M400', 'fr0')}
{most('fr2', 'ZERO', 'fr0')}
{sh('res', 'fr0')}
{least('fr0', 'C_800', 'fr1')}
{most('fr0', 'C_3000', 'fr1')}
    fadd fr2,fr0                ; losses + the target's own rate
    fmov fr8,fr1
    fsub fr4,fr1                ; fr1 = target - rpm
    mov r2,r0
    cmp/eq #2,r0
    bt e_b
    fmov fr1,fr8
{sh('acc', 'fr1')}
    fsub fr2,fr1
{k('T_LEAD', 'fr2')}
    fmul fr2,fr1
    fsub fr1,fr8
{k('T_KSU', 'fr1')}
    fmul fr1,fr8
    fadd fr8,fr0
    bra e_div
    nop
e_b:
{k('T_KSB', 'fr2')}
    fmul fr2,fr1
    fadd fr1,fr0
e_div:
    fdiv fr6,fr0
    fmov fr0,fr10
e_done:                         ; ---- retard = 56 u / (1 + 0.9 u), u = 1 - e
{most('fr10', 'C_1')}
{least('fr10', 'C_03')}
    fldi1 fr0
    fsub fr10,fr0
    fmov fr0,fr1
{k('C_09', 'fr2')}
    fmul fr2,fr1
    fldi1 fr2
    fadd fr2,fr1
{k('C_NM', 'fr2')}
    fmul fr2,fr0
    fdiv fr1,fr0
    fcmp/gt fr11,fr0
    bf r_1
    fmov fr11,fr0
r_1:
{most('fr0', 'C_25', 'fr1')}
{least('fr0', 'ZERO', 'fr1')}
    fmov fr0,fr8                ; fr8 = retard this law wants
    bra m_0
    nop
    .pool
m_0:                            ; ---- mode: the reserve or its fade, standing, no shift, no anti-stall, no accelerator
    mov #0,r2
    tst r5,r5
    bt m_1
    tst r3,r3
    bf m_1
    mov.b @(1,r6),r0
    tst r0,r0
    bf m_1
{k('C_2', 'fr0')}
    fcmp/gt fr0,fr5
    bt m_1
    mov.b @(1,r7),r0
    tst r0,r0
    bf m_y
{ld('r7', R_TP, 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf m_1
m_y:
    mov #1,r2
m_1:
    mov r2,r0
    mov.b r0,@(1,r7)
{k('T_SBITE', 'fr0')}
    tst r2,r2
    bt b_1
{k('T_RES', 'fr1')}
{k('C_BRES', 'fr2')}
    fmul fr2,fr1
    fadd fr1,fr0                ; the reserve on: its air (and a spark model that may be off) is no bite
b_1:
{st(R_BITE, 'fr0')}
    tst r2,r2
    bt m_3
{ld('r7', R_TP, 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt m_3
{ld('r7', R_RET, 'fr0')}
{k('T_RDEC', 'fr1')}
    fmul fr7,fr1
    fadd fr1,fr0                ; the reserve is over: the retard grows no faster than RDEC deg/s
    fcmp/gt fr8,fr0
    bt m_3
    fmov fr0,fr8
m_3:
{least('fr8', 'ZERO', 'fr1')}
    mov.b @(1,r6),r0            ; ---- after a hold or blip: the spark comes back slowly while its air is still there
    cmp/eq #1,r0
    bt f_s
    cmp/eq #2,r0
    bf f_n
f_s:
{k('C_FADET', 'fr0')}
{st(R_SF, 'fr0')}
    bra f_e
    nop
f_n:
{ld('r7', R_SF, 'fr0')}
    fsub fr7,fr0
{least('fr0', 'ZERO', 'fr1')}
{st(R_SF, 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf f_e
; the air the shift left: the steady load for the pedal now (the shift controller's model) against the measured load
{k('T_KP', 'fr9')}
    fmul fr3,fr9
{k('T_IDLE', 'fr0')}
    fadd fr0,fr9
{k('T_TZ', 'fr0')}
    fsub fr0,fr9                ; throttle - TZ
    fmov fr4,fr10
{least('fr10', 'C_700', 'fr0')}
{k('C_001', 'fr0')}
    fmul fr0,fr10               ; q = rpm / 1000
{k('T_L0', 'fr2')}
    fdiv fr10,fr2               ; L0 / q
    fmov fr10,fr1
    fldi1 fr0
    fadd fr0,fr10
    fadd fr0,fr0
    fdiv fr0,fr10
    fmov fr1,fr11
    fdiv fr10,fr11
    fadd fr11,fr10
    fdiv fr0,fr10
    fmov fr1,fr11
    fdiv fr10,fr11
    fadd fr11,fr10
    fdiv fr0,fr10               ; sqrt(q)
{k('T_K', 'fr0')}
    fmul fr0,fr9
    fdiv fr10,fr9
    fadd fr2,fr9
{least('fr9', 'C_008', 'fr0')}
{most('fr9', 'C_LMAX', 'fr0')}
{k('LOAD', 'fr0')}
{least('fr0', 'C_008', 'fr1')}
    fdiv fr0,fr9                ; e = that / measured
    fldi1 fr0
    fsub fr9,fr0                ; u = 1 - e
{least('fr0', 'ZERO', 'fr1')}
{most('fr0', 'C_07', 'fr1')}
    fmov fr0,fr1
{k('C_09', 'fr2')}
    fmul fr2,fr1
    fldi1 fr2
    fadd fr2,fr1
{k('C_NM', 'fr2')}
    fmul fr2,fr0
    fdiv fr1,fr0                ; the retard that air wants
    fcmp/gt fr8,fr0
    bf f_a
    fmov fr0,fr8
f_a:
{ld('r7', R_RET, 'fr0')}
{k('C_FADER', 'fr1')}
    fmul fr7,fr1
    fsub fr1,fr0                ; the last retard - 80 deg/s: no quicker
    fcmp/gt fr8,fr0
    bf f_b
    fmov fr0,fr8
f_b:
{ld('r7', R_RET, 'fr0')}
{k('C_FADEM', 'fr1')}
    fmul fr7,fr1
    fsub fr1,fr0                ; the last retard - 20 deg/s: no slower
    fcmp/gt fr0,fr8
    bf f_e
    fmov fr0,fr8
f_e:
{st(R_RET, 'fr8')}
    fmov fr8,fr1                ; ---- the controller's model: A x efficiency
{k('C_09', 'fr0')}
    fmul fr0,fr1
{k('C_NM', 'fr0')}
    fsub fr1,fr0
    fdiv fr0,fr8
    fldi1 fr0
    fsub fr8,fr0
{k('T_A', 'fr1')}
    fmul fr1,fr0
{st(R_AE, 'fr0')}
                                ; ---- upshift hold near its target: HRES more pedal, the spark above trims it, so a dip
    tst r5,r5                   ; under the next gear is caught by the spark at once instead of the slow air
    bt h_x
    mov.b @(1,r6),r0
    cmp/eq #1,r0
    bt hr_1
    cmp/eq #2,r0                ; (a blip too, once it is within 250 rpm of its target)
    bf h_x
{sh('tgt', 'fr0')}
    fsub fr4,fr0
{k('C_250', 'fr1')}
    fcmp/gt fr1,fr0
    bt h_x
hr_1:
{sh('tgt', 'fr0')}
    fmov fr4,fr1
    fsub fr0,fr1
{k('C_250', 'fr0')}
    fcmp/gt fr0,fr1             ; still more than 250 rpm above: the revs must fall, no extra air
    bt h_x
{k('C_HALF', 'fr0')}
    fcmp/gt fr0,fr3             ; only on top of throttle the controller asks for (it needs torque now)
    bf h_x
{k('T_HRES', 'fr0')}
    fadd fr0,fr3
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1
h_x:
                                ; ---- the reserve's pedal (and the anti-stall's, through the factory map's dead zone)
    tst r5,r5
    bt p_out
    mov.b @(1,r6),r0
    tst r0,r0
    bf p_out
{ld('r7', R_TP, 'fr0')}
    tst r3,r3
    bf q_1
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf p_out
q_1:
{k('T_KP', 'fr1')}
    fmul fr3,fr1
    fadd fr1,fr0                ; x = reserve + the model's throttle for the asked pedal
{k('C_214', 'fr1')}
    fcmp/gt fr0,fr1
    bf q_2
{k('C_07', 'fr1')}
    fmul fr1,fr0
{k('C_15', 'fr1')}
    fadd fr1,fr0
    bra q_3
    nop
q_2:
{k('C_095', 'fr1')}
    fmul fr1,fr0
{k('C_097', 'fr1')}
    fadd fr1,fr0
q_3:
{most('fr0', 'C_12', 'fr1')}
    fcmp/gt fr3,fr0
    bf p_out
    fmov fr0,fr3
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1                ; the throttle cross-check follows, as in rev-match
p_out:
    li r1,OUTP
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== RET: in front of the spark-sum hook; fr1 += retard. r0, r1, fr0, fr3, fr5 only
RET:
    sts.l pr,@-r15
    li r1,PREV_SP
    mov.l @r1,r0
    jsr @r0
    nop
    lds.l @r15+,pr
    li r1,SR
    mov.b @r1,r0
    cmp/eq #0x53,r0
    bf r_out
    mov.b @(3,r1),r0
    cmp/eq #-59,r0
    bf r_out
    mov #{R_RET},r0
    fmov.s @(r0,r1),fr0
    fldi0 fr3
    fcmp/gt fr3,fr0
    bf r_out
{k('C_25', 'fr3')}
    fcmp/gt fr3,fr0
    bf r_ok
    fmov fr3,fr0
r_ok:
    fadd fr0,fr1
r_out:
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    extu.b r5,r0
    cmp/eq #{PIDS[0]},r0
    bt q_y
    cmp/eq #{PIDS[1]},r0
    bt q_y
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
    cmp/eq #{PIDS[0]},r0
    bt d_ret
    cmp/eq #{PIDS[1]},r0
    bt d_tp
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_ret:
    li r1,SR
    mov #{R_RET},r0
    li r2,C_4
    bra d_byte
    nop
d_tp:
    li r1,SR
    mov #{R_TP},r0
    li r2,C_50
d_byte:                         ; byte = [r1 + r0] * [r2], 0-255; 0 if the memory isn't set up
    fmov.s @(r0,r1),fr0
    mov.b @r1,r0
    cmp/eq #0x53,r0
    bt d_1
    fldi0 fr0
d_1:
    fmov.s @r2,fr1
    fmul fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt d_2
    fmov fr1,fr0
d_2:
    li r1,C_255
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf d_3
    fmov fr1,fr0
d_3:
    ftrc fr0,fpul
    sts fpul,r0
    mov.b r0,@r5
    rts
    mov #1,r0
    .pool
'''


CONSTS = {'C_500': 500.0, 'C_2': 2.0001, 'C_HALF': 0.5, 'C_008': 0.08, 'C_1P2': 1.2, 'C_800': 800.0, 'C_6000': 6000.0, 'C_10': 10.0,
          'C_NM': NM, 'C_20': 20.0, 'C_MHALF': -0.5, 'C_M2': -2.0, 'C_P2': 2.0, 'C_4': 4.0, 'C_01': 0.1, 'C_005': 0.05, 'C_5': 5.0,
          'C_M400': -400.0, 'C_3000': 3000.0, 'C_1': 1.0, 'C_03': 0.3, 'C_09': 0.9, 'C_25': 25.0, 'C_214': 2.14, 'C_07': 0.7,
          'C_15': 1.5, 'C_250': 250.0, 'C_FADET': FADE_T, 'C_FADER': FADE_R, 'C_FADEM': FADE_MIN, 'C_700': 700.0, 'C_001': 0.001, 'C_LMAX': SH.LMAX, 'C_BRES': BITE_RES * NM, 'C_095': 0.95, 'C_097': 0.97, 'C_12': 12.0, 'C_50': 50.0, 'C_255': 255.0, 'ZERO': 0.0}
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE
    if 'c' in _CACHE: return _CACHE['c']
    sym = dict(SR=SR, SS=SH.S, RPM=A['rpm'], SPEED=A['speed'], PEDAL=A['pedal_in'], DFCO=SH.DFCO, LOAD=SH.LOAD, CLUTCH=A['clutch'],
               T_BRK=RV.TBL['BRK'], T_A=SH.TBL['A'], T_SBITE=SH.TBL['BITE'], T_KP=SH.TBL['KP'],
               T_IDLE=SH.TBL['IDLE'], T_TZ=SH.TBL['TZ'], T_K=SH.TBL['K'], T_L0=SH.TBL['L0'], FLAG=RV.RAM_FLAG, OUTP=OUTP, PREV_SP=PREV_SP,
               PREV_SUP=PREV_SUP, PREV_DATA=PREV_DATA, **{'T_' + k: a for k, a in TBL.items()})
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'code ends 0x{CODE + len(code):05X}'
    _CACHE['c'] = (code, L)
    return code, L


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    return len(rom) >= AREA_END and u32(rom, VER) == VERSION


def read_tables(rom):
    out = {}
    for k, a in TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else DEFAULTS[k]
    if installed(rom) and u32(rom, AT_MIG) != MIG and abs(out['HRES'] - 5.0) < 1e-4:
        out['HRES'] = 0.0                       # a file from before 21 Dec: its HRES 5 was the default then (see AT_MIG)
    return out


def _sites(rom):
    """in the shift controller's code: its way-out literal, the first A literal (the torque estimate), the STOP literal and
    the BITE literal"""
    L = SH.assemble()[1]; lo, hi = SH.CODE, SH.AREA_END
    find = lambda v, a=lo, b=hi: [i for i in range(a, b, 4) if u32(rom, i) == v]
    out = find(SH.OLD_CS) + find(SH.OLD_CS, SH.FT_CODE, SH.FT_END) + find(SH.OLD_CS, SH.IC_CODE, SH.IC_END)   # (its way out:
    # the flat-foot block, now the idle creep block after it)
    stop, bite = find(SH.TBL['STOP']), find(SH.TBL['BITE'])
    a = find(SH.TBL['A'], lo, L['s_sig'])
    assert len(out) == 1 and len(a) == 1 and len(stop) == 1 and len(bite) == 1, \
        f'shift controller code not as expected ({len(out)} {len(a)} {len(stop)} {len(bite)})'
    return out[0], a[0], stop[0], bite[0]


def install(rom, A, vals=None):
    assert supported(A), 'torque reserve: LFJ1EE only'
    keep = read_tables(rom) if installed(rom, A) else dict(DEFAULTS)
    remove(rom, A)
    keep.update(vals or {})
    assert SH.installed(rom, A), 'torque reserve and fast spark need the shift controller'
    # (the ignition cut turns the factory's spark-term read into a call; without it that literal is data, not code)
    assert bytes(rom[A['spark_site']:A['spark_site'] + 8]) == AD.spark_hook(A), \
        'it needs the ignition cut (tick the ignition cut too: launch control or flat shift may stay off)'
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    out, a, stop, bite = _sites(rom)
    sp = AD.spark_info(A)['term_lit']
    sites = OB.find_sites(rom); obd = bool(sites) and u32(rom, sites[0]) == OB.CODE
    code, L = assemble(A)
    rom[AREA:AREA + 36] = struct.pack('>9I', VERSION, out, a, stop, sp, u32(rom, sp),
                                      *(struct.unpack_from('>2I', rom, OB.ORIG_SUP) if obd else (0, 0)), u32(rom, SH.OLD_CS))
    for k, ad in TBL.items():
        lo, hi = LIMITS[k]; rom[ad:ad + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    rom[CODE:CODE + len(code)] = code
    rom[OUT_PTR:OUT_PTR + 4] = struct.pack('>I', L['POST'])
    rom[AT_BITE:AT_BITE + 4] = struct.pack('>I', bite)
    rom[AT_MIG:AT_MIG + 4] = struct.pack('>I', MIG)
    rom[bite:bite + 4] = struct.pack('>I', SR + R_BITE)
    rom[out:out + 4] = struct.pack('>I', OUT_PTR)
    rom[a:a + 4] = struct.pack('>I', SR + R_AE)
    rom[stop:stop + 4] = struct.pack('>I', TBL['STOP'])
    rom[sp:sp + 4] = struct.pack('>I', L['RET'])
    if obd: rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    v = read_tables(rom)
    return [f'torque reserve {v["RES"]:g} Nm pulling away (spark up to {v["RMAXA"]:g} deg), fast spark in shifts up to {v["RMAXS"]:g} deg'
            + ('' if obd else '; no log values (needs OBD live data)')]


def remove(rom, A=None):
    """put every pointer back and erase the area. -> True if it was there"""
    if not installed(rom, A): return False
    out, a, stop, sp = (u32(rom, x) for x in (AT_OUT, AT_A, AT_STOP, AT_SP))
    if SH.installed(rom, A):
        rom[out:out + 4] = struct.pack('>I', SH.OLD_CS); rom[a:a + 4] = struct.pack('>I', SH.TBL['A'])
        rom[stop:stop + 4] = struct.pack('>I', SH.TBL['STOP'])
        bite = u32(rom, AT_BITE)
        if bite != 0xFFFFFFFF and SH.CODE <= bite < SH.AREA_END: rom[bite:bite + 4] = struct.pack('>I', SH.TBL['BITE'])
    rom[sp:sp + 4] = rom[PREV_SP:PREV_SP + 4]
    if u32(rom, PREV_DATA): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV_SUP:PREV_SUP + 8]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    return True


# ---------------------------------------------------------------- emulator: the whole chain against an engine model with spark
class Emu(SH.Emu):
    """rev-match -> shift controller -> this, one task call at a time; the spark hook on its own"""
    def __init__(self, rom, A):
        super().__init__(rom, A); self.S2 = assemble(A)[1]
        X0 = self.X

        class X(X0):                                                        # what the factory's spark hooks before ours use
            def decode(self, op):
                n, m = (op >> 8) & 15, (op >> 4) & 15
                if op & 0xF00F == 0xF00B:                                   # fmov.s frm,@-rn
                    def h(c, pc, slot): c.setr(n, c.r[n] - 4); c.wmem(c.r[n], struct.pack('>f', c.fr[m])); return pc + 2
                elif op & 0xF00F == 0xF009:                                 # fmov.s @rm+,frn
                    def h(c, pc, slot): c.setf(n, struct.unpack('>f', c.mem(c.r[m], 4))[0]); c.setr(m, c.r[m] + 4); return pc + 2
                else:
                    return super().decode(op)
                return h
        self.X = X
        for k, v in DEFAULTS.items(): self.f(TBL[k], v)
        self.f(RV.TBL['ASEN'], 1.0)

    @property
    def ret(self):
        return self.rf(SR + R_RET) if self.ram[SR - 0xFFFF0000] == 0x53 else 0.0

    @property
    def tp(self): return self.rf(SR + R_TP)

    def spark(self, base=10.0):
        """the spark hook as the factory calls it: fr1 = what the previous hooks returned (here: the term = base)"""
        self.f(self.A['spark_term'], base); self.ram[LP.IG.RAM_LATCH - 0xFFFF0000] = 0
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; pc = self.S2['RET']; n = 0
        while pc != self.RET:
            pc = c.step(pc); n += 1
            assert n < 3000
        assert c.r[15] == self.SP, c.r[15]
        return c.fr[1]

    def ask(self, pid):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; c.r[4], c.r[5] = pid, self.BUF; pc = self.S2['DATA']
        prev = u32(self.rom, PREV_DATA)
        while pc not in (self.RET, prev): pc = c.step(pc)
        return None if pc == prev else bytes(self.ram[self.BUF - 0xFFFF0000:self.BUF - 0xFFFF0000 + c.r[0]])


def _eta(x, x0=15.0, c=0.00045):
    return max(0.2, 1 - c * x * x) / (1 - c * x0 * x0)


def _tpm(u):
    """the factory pedal map (LFJ1EE 0x93994): throttle % added for a pedal %"""
    return 0.0 if u <= 1.5 else (u - 1.5) * 1.427 if u < 3 else 2.14 + (u - 3) * 1.43 if u < 5 else u


def pull_away(e, bite=50.0, over=2.0, pedal=0.0, brake=0, idle=1000.0, secs=3.2, grade=0.0, switch=0.15, var=None, noise=3.0,
              wait=2.5, spark=True):
    """the clutch comes up in 1st from a standstill; the engine idles with a slow idle valve and idle spark, the idle mode
    ends over 2.3 % pedal (spark +8 deg). spark False: no retard is applied (= without this).
    -> [(time, rpm, km/h, pedal, retard, anti-stall)]"""
    import random
    D = SH.DEFAULTS; v_ = {'k': 1.0, 'c': 1.0, 'a': 1.0, 'drag': 1.0, 'x0': 15.0, 'f': 1.0, 'jump': 8.0, **(var or {})}
    G = RV.GTBL; g1 = f32(e.rom, G['GR']) * f32(e.rom, G['FD']) * f32(e.rom, G['KC']); J = NM
    a = D['A'] * v_['a']; loss = lambda R: a * 0.12 + v_['drag'] * (600 + 330 * R / 1000)
    js = 0.0; R, v, t, th, lock, out = idle, 0.0, 0.0, D['IDLE'], False, []
    idl = th_i = SH.throttle_for(loss(idle) / a, idle, v_['k'])
    l = loss(idle) / a; h = [th_i] * 85; rnd = random.Random(1); dis = [0.0] * 20
    while t < secs + wait:
        te = t - wait; cl = int(0.3 < t and te < switch); n = R + rnd.gauss(0, noise)
        u = e.call(rpm=n, speed=v, pedal=pedal, clutch=cl, brake=int(brake > 0), load=l, fuel=1.0)
        r = e.ret if spark else 0.0
        fs = max(-6.0, min(4.0, (idle - R) * 0.05)) if u <= 2.3 else 0.0
        for _ in range(11):
            q = 0.0005
            if u <= 2.3: idl += (idle - R) * 0.04 * q
            js += ((v_['jump'] if u > 2.3 else 0.0) - js) * q / 0.05
            idl = max(th_i - 1.5, min(th_i + 2.5, idl)); dis.append(r - fs - js); x = v_['x0'] + dis[-20]
            th += (idl + _tpm(u) * v_['f'] - th) * q / 0.035; h.append(th)
            ls = SH.load_ss(h[-85], max(R, 400), v_['k'])
            l += (ls - l) * q / (D['CA'] * v_['c'] * 1000 / max(R, 400))
            cap = 0.0 if te < 0 else bite * min(2.0, te / over)
            Te = a * l * _eta(x) / _eta(v_['x0']) - loss(R) - max(0.0, 600 - R) * 4; hold_ = grade + brake
            if lock:
                acc = (Te / J - hold_) / (1 / J + 1 / 15.3); Tc = Te / J - acc / J; R = max(0.0, R + acc * q); v = R / g1
                if abs(Tc) > cap: lock = False
            else:
                Tc = cap if R > v * g1 else -cap; R = max(0.0, R + (Te - Tc * J) * q); v = max(0.0, v + (Tc - hold_) * 15.3 / g1 * q)
                if cap > 0 and abs(R - v * g1) < 5: lock = True
            t += q
        out.append((te, R, v, u, r, e.stalling))
        if R < 250: break
    return out


def shift(e, gear, v0, dec, down, secs=1.6, var=None, cutfuel=True, spark=True):
    """an upshift (down False) or a braked downshift against shiftctl's engine model with spark.
    -> [(time since the clutch, rpm - the next gear's rpm, pedal, retard, state)]"""
    D = SH.DEFAULTS; v_ = {'k': 1.0, 'c': 1.0, 'a': 1.0, 'drag': 1.0, 'dl': 0.0, 'tz': 0.0, 'x0': 15.0, **(var or {})}
    G = RV.GTBL; g = [f32(e.rom, G['GR'] + 4 * i) * f32(e.rom, G['FD']) * f32(e.rom, G['KC']) for i in range(6)]
    kg = g[gear - 1 + (-1 if down else 1)]; R, v, th, l, cut = v0 * g[gear - 1], v0, D['IDLE'] + 3, 0.14, False
    for i in range(60):
        s = v0 + dec * (60 - i) * 0.0055; e.call(rpm=s * g[gear - 1], speed=s, pedal=0.0, clutch=0, brake=int(down), load=l, fuel=1.0)
    n_ = int((0.0424 + v_['dl']) / 0.0005); h = [th] * (n_ + 1); out = []; t = 0.0; dis = [0.0] * 20
    while t < secs:
        u = e.call(rpm=R, speed=v, pedal=0.0, clutch=1, brake=int(down), load=l, fuel=0.0 if cut else 1.0); r = e.ret if spark else 0.0
        for _ in range(11):
            q = 0.0005; th += (D['IDLE'] + D['KP'] * u - th) * q / 0.035; h.append(th); x = h[-1 - n_]; dis.append(r); a = D['A'] * v_['a']
            ls = SH.load_ss(x, max(R, 600), v_['k'], v_['tz'])
            l += (ls - l) * q / (D['CA'] * v_['c'] * 1000 / max(R, 600))
            cut = cutfuel and th < D['IDLE'] + 0.4 and R > 1900 and t > 0.12
            R = max(700.0, R + q * ((a * 0.12 - 500 if cut else a * l * _eta(v_['x0'] + dis[-20]) / _eta(v_['x0'])) - a * 0.12
                                    - v_['drag'] * (600 + 330 * R / 1000)))
            v -= dec * q; t += q
        out.append((t, R - v * kg, u, r, e.state))
    return out


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save; full = more engines (tests)."""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    try:
        code, L = assemble(A); out, a, stop = (u32(rom, x) for x in (AT_OUT, AT_A, AT_STOP))
        check('hooks in place', u32(rom, out) == OUT_PTR and u32(rom, OUT_PTR) == L['POST'] and u32(rom, a) == SR + R_AE
              and u32(rom, stop) == TBL['STOP'] and u32(rom, u32(rom, AT_SP)) == L['RET'] and bytes(rom[CODE:CODE + len(code)]) == code
              and u32(rom, u32(rom, AT_BITE)) == SR + R_BITE)
        check('goes on to where the shift controller went', u32(rom, OUTP) == u32(rom, SH.OLD_CS) == RV.CS_CODE)
        def fresh(**tb):
            e = Emu(rom, A)
            for k, v in tb.items(): e.f(TBL[k], v)
            return e
        def base():                                                          # the shift controller alone
            e = SH.Emu(_clean(rom, A), A); e.f(RV.TBL['ASEN'], 1.0); e.ret = 0.0; return e
        def idle(e, n, rpm=1000.0, **kw): return [e.call(**{**dict(rpm=rpm, speed=0.0, pedal=0.0, clutch=1, brake=0, load=0.2, fuel=1.0), **kw}) for _ in range(n)]
        # ---- the reserve, call by call
        e = fresh(); idle(e, 200, clutch=0, brake=1)
        check('idling, brake on: nothing', e.ret == 0.0 and e.tp == 0.0 and e.spark() == 10.0)
        idle(e, 150, load=0.2); idle(e, 5, load=0.27); r1, tp1 = e.ret, e.tp                   # the reserve's air arrives
        check('clutch down, brake off: air added, spark held back', tp1 > 0.1 and 0 < r1 <= 20.0 and abs(e.spark() - 10.0 - r1) < 1e-4, f'{tp1:.2f} {r1:.1f}')
        p = idle(e, 1)[0]; check('  the pedal starts past the dead zone, cross-check told', 1.5 <= p < 4.0 and e.flag == 1, f'{p:.2f}')
        idle(e, 1, pedal=5.0); check('accelerator: no spark held back', e.ret == 0.0 and e.spark() == 10.0)
        e = fresh(); idle(e, 300); t0 = e.tp; idle(e, 5, brake=1); check('brake: the reserve goes', 0 < t0 and e.tp < t0 - 0.04, f'{t0:.2f} {e.tp:.2f}')
        e = fresh(); idle(e, 300); idle(e, 2, rpm=300.0); check('engine stalled: all off', e.ret == 0.0 and e.tp == 0.0)
        e = fresh(); idle(e, 300); idle(e, 60, speed=12.0); check('rolling at 12 km/h: no reserve', e.tp == 0.0)
        e = fresh(RES=0.0); idle(e, 300); check('reserve 0 Nm: off', e.tp == 0.0 and e.ret == 0.0)
        e = fresh(RT=1.0); idle(e, 600); check('held no longer than RT', e.tp < 0.05, f'{e.tp:.2f}')
        idle(e, 300, clutch=0); idle(e, 300); check('  again at the next press', e.tp > 0.1)
        e = fresh(); idle(e, 300); idle(e, 3, fuel=0.0); check('fuel cut: no spark held back', e.ret == 0.0)
        for what in ('load', 'rpm', 'pedal', 'speed'):
            e = fresh(); idle(e, 300); r = [idle(e, 1, **{what: float('nan')})[0] for _ in range(50)]
            ok = all(x != x for x in r) if what == 'pedal' else all(0 <= x <= 12.01 for x in r)       # (an unreadable pedal goes through rev-match as it is)
            check(f'{what} unreadable: retard 0-25, pedal 0-12', 0 <= e.ret <= 25 and ok and e.spark() <= 35.0, f'{e.ret} {r[-1]}')
        for fill in (0x5A, 0xA5, 0xFF, 0x00, 0x7F, 0x53):
            e = fresh(); e.ram[SR - 0xFFFF0000:SR_END - 0xFFFF0000] = bytes([fill]) * (SR_END - SR)
            sp = e.spark(); p = idle(e, 1)[0]
            check(f'power-up with {fill:02X} in its memory: no retard, nothing odd', sp == 10.0 and e.ret == 0.0 and 0 <= p <= 12, f'{sp} {e.ret} {p}')
        e = fresh(); e.ram[SH.S - 0xFFFF0000] = 0; check('shift controller not set up: nothing', idle(e, 1)[0] == 0.0 and e.ret == 0.0 and e.spark() == 10.0)
        # ---- pull-aways: the dip is smaller, nothing worse
        cases = [('gentle', {}), ('uphill', dict(grade=15.0)), ('quicker clutch', dict(bite=70.0, over=0.7)), ('brake on', dict(brake=5.0))]
        if full: cases += [('fast clutch', dict(bite=70.0, over=0.35)), ('weak throttle', dict(var=dict(f=0.6))), ('strong engine', dict(var=dict(k=1.25, a=1.1))),
                           ('weak engine', dict(var=dict(k=0.82, c=1.3, a=0.85, drag=1.2))), ('waited 12 s', dict(wait=12.0)),
                           ('clutch up in neutral', dict(bite=0.0)), ('no idle spark jump', dict(var=dict(jump=0.0)))]
        at12 = lambda o_: next(x[2] for x in o_ if x[0] >= 1.2)          # speed while both still pull (21 Dec: at the end it
        for nm, kw in cases:                                                # favoured an anti-stall flare past its target)
            o = pull_away(fresh(), **kw); o0 = pull_away(base(), spark=False, **kw)
            low, low0 = min(x[1] for x in o if x[0] >= 0), min(x[1] for x in o0 if x[0] >= 0)
            pre, pre0 = [x[1] for x in o if -0.6 < x[0] < 0], [x[1] for x in o0 if -0.6 < x[0] < 0]
            dip, dip0 = sum(pre) / len(pre) - low, sum(pre0) / len(pre0) - low0                  # from each one's own idle
            check(f'pulling away, {nm}: no deeper dip, idle held before', dip <= dip0 + 25 and max(pre) - min(pre) < 120 and max(pre) < 1130
                  and at12(o) >= at12(o0) - 0.6 and o[-1][1] > 400, f'dip {dip:.0f} (without {dip0:.0f}), {min(pre):.0f}..{max(pre):.0f}, {o[-1][2]:.1f} km/h')
            if nm == 'gentle': check('  gentle: the dip at least a third smaller', dip < dip0 * 0.67, f'{dip:.0f} {dip0:.0f}')
            check(f'  {nm}: never past the limits', max(x[4] for x in o) <= 20.01 and max(x[3] for x in o) <= 12.01)
            moving = [x[4] for x in o if x[2] > 3.0]
            check(f'  {nm}: no retard once moving', not moving or max(moving) == 0.0, max(moving or [0]))
        # ---- shifts
        V = (None, dict(k=1.18, c=0.8, a=1.15, drag=0.85), dict(k=0.82, c=1.3, a=0.85, drag=1.2, dl=0.02)) + ((dict(tz=-0.6, a=1.15), dict(dl=0.04, c=1.3)) if full else ())
        for var in V:
            for gear, v, f_ in ((2, 60.0, True), (3, 90.0, False)) + (((2, 80.0, True), (1, 45.0, False)) if full else ()):
                o = shift(fresh(), gear, v, 2.0, False, var=var, cutfuel=f_); b = shift(base(), gear, v, 2.0, False, var=var, cutfuel=f_, spark=False)
                hit = next((x[0] for x in o if x[1] <= 60), 9); hb = next((x[0] for x in b if x[1] <= 60), 9)
                late = [x[1] for x in o if x[0] > hit + 0.25]
                check(f'hold {gear}>{gear + 1} at {v:g}, engine {var}: no later, no lower', hit <= hb + 0.03 and late and min(late) > -190 and max(late) < 130,
                      f'{hit:.2f} (without {hb:.2f}) {min(late or [0]):.0f}..{max(late or [0]):.0f}')
            for gear, v, dec in ((4, 90.0, 25.0), (3, 60.0, 15.0)) + (((3, 70.0, 20.0), (5, 110.0, 20.0)) if full else ()):
                o = shift(fresh(), gear, v, dec, True, var=var); b = shift(base(), gear, v, dec, True, var=var, spark=False)
                hit = next((x[0] for x in o if x[1] > -60), 9); hb = next((x[0] for x in b if x[1] > -60), 9)
                over = max(x[1] for x in o if x[4] == 2) if any(x[4] == 2 for x in o) else 999
                check(f'blip {gear}>{gear - 1} at {v:g}, engine {var}: not later, overshoot small', hit <= hb + 0.03 and over < 120, f'{hit:.2f} (without {hb:.2f}) +{over:.0f}')
        # ---- log values
        # ---- landing exactly on the next gear (19 Dec: the car felt pushed as the clutch came up)
        for nm, g_, v_, dec, down, by in (('upshift 3>4', 3, 70.0, 0.0, False, 0.65), ('blip 4>3', 4, 70.0, 20.0, True, 0.7)):
            o = shift(fresh(), g_, v_, dec, down, secs=1.2)
            # (21 Dec: no hidden reserve air any more, HRES 0: a little under after landing is allowed, over is not: over pushes)
            t25 = next((y[0] for i, y in enumerate(o) if all(-60 < z[1] < 25 for z in o[i:i + 40])), 9.9)
            low = min(y[1] for y in o if y[0] > 0.15) if not down else min(y[1] for y in o if y[0] > t25)
            check(f'{nm}: within 25 rpm of the next gear by {by} s, never more than 30 over or 60 under after',
                  t25 < by and low > -60 and max(y[1] for y in o if y[0] > t25) < 30, f'{t25:.2f} s, {low:+.0f}')
        e = fresh(); o = shift(e, 3, 70.0, 0.0, False, secs=0.32); r0 = e.ret
        fade = [e.call(rpm=2400.0, speed=70.0, pedal=20.0, clutch=1, brake=0, load=0.3, fuel=1.0) and e.ret for _ in range(10)]
        check('the hold ends with the spark held back: it comes back at most 80 deg/s', r0 > 5 and e.state == 0 and
              all(a_ - b_ <= FADE_R * 0.0056 + 1e-3 for a_, b_ in zip([r0] + fade, fade)) and fade[-1] < r0, f'{r0:.1f} -> {fade[-1]:.1f}')
        # 21 Dec: the clutch up with the shift's air still in (load over what the pedal now gives): the spark follows the air
        def after(load, pedal=0.0, n=40):
            x = fresh(); shift(x, 3, 70.0, 0.0, False, secs=0.32); r_ = x.ret
            return r_, [(x.call(rpm=2400.0, speed=70.0, pedal=pedal, clutch=0, brake=0, load=load, fuel=1.0), x.ret)[1] for _ in range(n)]
        r0, hi = after(0.45); _, lo = after(0.12); _, ped = after(0.45, pedal=25.0)
        steps = list(zip([r0] + hi, hi))
        check('  the shift\'s air still in: the spark comes back between 20 and 80 deg/s', r0 > 5 and
              all(FADE_MIN * 0.0055 - 1e-3 <= a_ - b_ <= FADE_R * 0.0056 + 1e-3 for a_, b_ in steps if a_ > 0.5), f'{r0:.1f} -> {hi[10]:.1f} {hi[-1]:.1f}')
        check('    slower than with the air gone', hi[15] > lo[15] + 4, f'{hi[15]:.1f} {lo[15]:.1f}')
        check('    the driver on the pedal: at once (80 deg/s)', ped[8] <= lo[8] + 0.1, f'{ped[8]:.1f} {lo[8]:.1f}')
        x = fresh(); shift(x, 3, 70.0, 0.0, False, secs=0.32)
        gone = [(x.call(rpm=2400.0, speed=70.0, pedal=0.0, clutch=0, brake=0, load=0.6, fuel=1.0), x.ret)[1] for _ in range(round(FADE_T / 0.0055) + 5)]
        check('    all back within FADE_T, whatever the air', gone[-1] == 0.0, f'{gone[-1]:.1f}')
        if u32(rom, PREV_DATA):
            e = fresh(); idle(e, 300)
            r, t = e.ask(PIDS[0]), e.ask(PIDS[1])
            check('log values', r == bytes([min(255, int(e.ret * 4))]) and t == bytes([min(255, int(e.tp * 50))]), f'{r} {t}')
            check('other PIDs go on', all(e.ask(p) is None for p in (0x0C, 0x71, 0x76, 0x77, 0xBF, 0xF6)))
        c = bytearray(rom); remove(c, A)
        check('removal puts every pointer back', not installed(c, A) and u32(c, out) == SH.OLD_CS and u32(c, a) == SH.TBL['A']
              and u32(c, stop) == SH.TBL['STOP'] and c[u32(rom, AT_SP):u32(rom, AT_SP) + 4] == rom[PREV_SP:PREV_SP + 4]
              and u32(c, u32(rom, AT_BITE)) == SH.TBL['BITE'])
    except Exception as ex:
        import traceback
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


def _clean(rom, A):
    r = bytearray(rom); remove(r, A); return r


# ---------------------------------------------------------------- app side
LOG = [(0x78, 'Spark held back deg', 1, 'x,4,/', 'quarter', 0, True),
       (0x79, 'Torque reserve air %', 1, 'x,50,/', 'fiftieth', 0, True)]
CAT = 'Rev Match - Torque Reserve and Fast Spark'
_FULL = {'RES': ('Torque Reserve Pulling Away', 'Nm', 1), 'RT': ('Reserve Held for at Most', 's', 0.5),
         'RMAXA': ('Most Spark Held Back Pulling Away', 'deg', 1), 'RMAXS': ('Most Spark Held Back in a Shift', 'deg', 1),
         'RMAXB': ('Most Spark Held Back as the Clutch Bites', 'deg', 1), 'KS': ('Spark Gain', 'rpm/s per rpm', 0.1),
         'KSB': ('Spark Gain in a Blip', 'rpm/s per rpm', 0.5), 'LEAD': ('Upshift Look Ahead (spark)', 's', 0.01),
         'KI': ('Reserve Air Trim Speed', '% per rpm/s per s', 0.001), 'RDEC': ('Spark Back after the Reserve', 'deg/s', 1),
         'STOP': ('Downshift Ease Off Early (replaces the shift controller\'s)', 's', 0.01),
         'HRES': ('Upshift Air Kept Ready under the Spark', '% pedal', 0.5),
         'KSU': ('Spark Gain in an Upshift', 'rpm/s per rpm', 0.5)}
SCALINGS = ''.join(f'<scaling name="srs_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="%0.{0 if i >= 1 else 1 if i >= 0.1 else 3}f" '
                   f'min="{LIMITS[k][0]:g}" max="{LIMITS[k][1]:g}" inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (_, u, i) in _FULL.items())
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Torque Reserve - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="srs_{k.lower()}"/>\n' for k, (n, _, _) in _FULL.items())
_CORE_ST = None
_HAVE = {'on': False}


def attach_core():
    """wrap core.patch / state / emulate / defs_source, and add the log channels. Attach after heatguard and cutchain,
    before livesw. st['want']: None = keep what the file has, dict = these settings, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    SH.attach_core()
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def patch(rom, A, *a, **kw):
        had = read_tables(rom) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False and supported(A) and SH.installed(rom, A):
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'torque reserve not added: {ex}')
        elif want is not False and st['want'] is not None: notes.append('torque reserve not added: it needs the shift controller (rev-match)')
        elif had: notes.append('torque reserve and fast spark removed')
        return notes

    def state(rom, A):
        s = _state(_clean(rom, A), A)
        s['sparkres'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(_clean(rom, A)), A, which)
        if installed(rom, A): res['torque reserve and fast spark'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_sparkres.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- torque reserve and fast spark -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('sparkres', [CAT])
    if not any(p == PIDS[0] for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
        _dec = core.decode_patch
        core.decode_patch = lambda kind, b: b[0] / 4 if kind == 'quarter' else b[0] / 50 if kind == 'fiftieth' else _dec(kind, b)
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels

        def probe_patch(pt):
            res = _probe(pt); _HAVE['on'] = False
            if res[0] is not None:
                try:
                    r = pt.request(bytes([0x01, PIDS[0]]))
                    _HAVE['on'] = bool(r) and r[0] == 0x41 and PIDS[0] in LG._parse_patch(r)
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
    """the settings typed in, as numbers. ValueError with the reason if one is wrong"""
    out = {}
    for k in NAMES:
        lo, hi = LIMITS[k]
        try: v = float(str(d[k]).replace(',', '.'))
        except (KeyError, ValueError): raise ValueError(f'Torque reserve: {NAMES[k]} must be a number')
        if not lo <= v <= hi: raise ValueError(f'Torque reserve: {NAMES[k]} must be {lo:g} to {hi:g}')
        out[k] = v
    return out


HINT = ('Pulling away: clutch down, brake off, a little more air with the spark held back, so the torque is there the moment the '
        'clutch bites. In shifts the spark does the fast part: upshift revs drop quicker, the blip overshoots less. Your own '
        'accelerator always wins.')


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'shiftctl' not in app.sections: return
    import sys
    mod = sys.modules.get(type(app).__module__)
    if mod is not None and 'sparkres' not in getattr(mod, 'ADDON_SECTIONS', ('sparkres',)):
        mod.ADDON_SECTIONS = mod.ADDON_SECTIONS + ('sparkres',)           # hidden for other calibrations, like the other add-ons
    app.srs_on = tk.BooleanVar(value=False)
    app.dep_rules = getattr(app, 'dep_rules', []) + [('srs_on', 'sparkres', ('rv_on', 'ig_on'))]      # patchrm greys it out without these
    app.srs_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in NAMES}
    fr = app.make_section('sparkres', 'Torque reserve and fast spark (needs the ignition cut and the shift controller)', app.srs_on,
                          parent=app.sections['revmatch'].sub).content
    for i, (k, n) in enumerate(NAMES.items()):
        ttk.Label(fr, text=n).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.srs_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr, text=f'{LIMITS[k][0]:g} to {LIMITS[k][1]:g}', style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=700).grid(row=len(NAMES), column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('sparkres')
        for k, var in app.srs_vars.items(): var.set(f'{round((v or DEFAULTS)[k], 3):g}')
        app.srs_on.set(bool(v))

    def save_patched():
        want = False
        if app.srs_on.get() and app.rv_on.get() and app.A and supported(app.A):
            try:
                want = check_form({k: var.get() for k, var in app.srs_vars.items()})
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
_descriptions.EXTRA['sparkres'] = 'Keeps some spark held back while the clutch is down, so torque comes faster when you need it, and lets the shift controller use spark for the quick part of a blip or hold.'
