"""Ghost cam: a lumpy big-cam idle at a stop, switched on and off and its chop level changed from the apps'
Live tab only (never the DSC / TCS button). It does not touch the coils or the injectors.

While it is on and the car idles (0 km/h, no pedal, revs near the factory's target idle):
  cam    the intake cam is asked for more advance than the factory's VCT Target table gives (more valve overlap: the
         rough, rocking idle of a big cam), blended in and back out at BLEND deg/s.
  swing  the spark goes up and down by +-SWING deg, HZ times a second (a triangle wave): the "lump... lump" rhythm.
  raise  the factory's target idle goes up by RAISE rpm, so the overlap doesn't stall it.
No engine temperature limit: it runs from a cold start. Cold, the factory may not move the cam (oil cold), so then only
the swing and the raise act. The revs window follows the factory's target idle (higher when cold), not a fixed number.
It steps aside (blends out) while the shift controller holds or catches a stall, below the target idle - 300 rpm and
over the target + RAISE + 300.

Chop level 1-5 = a preset (CAM deg, SWING deg, HZ), all five set in NC Patcher; the factory table's own highest value
(25 deg on LFJ1EE) caps CAM.

Hooks (LFJ1EE addresses, the others' are in scripts/addrs.py; each keeps what was there and goes on to it):
  - the VCT Target lookup call (literal 0x59E60, the factory 3D lookup 0x20DC) -> VCT: after the lookup the table value
    becomes stock + (CAM - stock) x blend (only ever more advance). It also runs the gate and the blend (TICK).
  - the spark-sum hook -> SPK: fr1 += the swing (in the RAM, worked out by TICK).
  - the factory's target-idle task (task-table entry 0x147E4 -> 0x3EDCE; it writes the target idle FFFF7130) -> IDLE:
    the raise it added last time is taken back off first (the task rate-limits from the target it left last time, so an
    addition left in would be added again at every run and the target would climb without end), the task runs, then
    RAISE x blend is added to what it wrote.
  - the OBD live data patch's SUP / DATA pointers (PIDs, below).

PIDs (mode $01; the only free pair left):
  DB  status, 4 bytes: blend % (0-100), flags (0x40 | on 1 | idling with it now 2 | shift controller seen 4), chop level,
      spark added + 128. Each DB arms the next PID for 5 ms and counts up (the PIDs of one request come microseconds
      apart, the app's requests tens of ms apart).
  DC  right after n DBs (1-5): ON at chop n. Any other way (not armed): OFF. Answers the status.
So: status 01 DB; on at chop 3 = 01 DB DB DB DC; off = 01 DC DC (the first DC takes any arming left, the second is
always off). Any other PID disarms.

Keep-alive RAM FFFF3DA0-3DC3 (the switch and the chop level survive key-off; a file with other settings, or memory
lost, starts OFF at the starting chop level):
  +0 u8 0x47  +1 u8 on  +2 u8 chop 1-5  +3 u8 0xB8  +4 u8 DBs counted  +5 u8 idling with it now  +8 u32 TCNT0 at the
  last tick  +C f32 blend 0-1  +10 f32 phase 0-1  +14 f32 spark added  +18 f32 rpm added  +1C u32 TCNT0 at the last DB
  +20 u32 the file's stamp  +24 f32 the raise in the target now  +28 f32 the target as IDLE left it
Flash 0xE2C00-0xE33FF (just below the fuel cutoff switch).
"""
import struct, zlib
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD, LY, OB = LP.AD, LP.LY, LP.OB

AREA, AREA_END = 0xE2C00, 0xE3400       # on LFJ1EE: where(A) has this calibration's
VERSION = 0x47484331                    # 'GHC1'
NLEV = 5
_TBL = {'RAISE': 0x6C, 'PEDAL': 0x70, 'BLEND': 0x74, 'START': 0x78, 'CAMMAX': 0x7C, 'BITE': 0x24}      # from AREA
OLD_LIT, OLD_FN = 0x3F168, 0x7B770      # LFJ1EE: where the first ghost cam hooked (its raise was fed back: removal puts it back)
TCNT0 = 0xFFFFF430
SH_S, SH_MAGIC, SH_STATE, SH_ASON = 0xFFFF3C70, 0x5C, 1, 0x4C       # the shift controller's RAM (shiftctl.py)
S = 0xFFFF3DA0
S_END = S + 0x44
PID_ST, PID_CMD = 0xDB, 0xDC
ARM_TICKS = 20000                       # 5 ms of TCNT0 (4 MHz)
PIDS = (PID_ST, PID_CMD)
LEVELS = ((10.0, 3.0, 1.0), (15.0, 4.0, 1.2), (20.0, 6.0, 1.5), (25.0, 8.0, 1.8), (25.0, 10.0, 2.2))   # chop 1-5: CAM, SWING, HZ
DEFAULTS = {'RAISE': 125.0, 'PEDAL': 0.5, 'BLEND': 20.0, 'START': 3.0, 'BITE': 1200.0}
LIMITS = {'RAISE': (0.0, 300.0), 'PEDAL': (0.0, 2.0), 'BLEND': (5.0, 60.0), 'START': (1.0, 5.0), 'BITE': (0.0, 1600.0),
          'CAM': (0.0, 25.0), 'SWING': (0.0, 10.0), 'HZ': (0.5, 4.0)}
NAMES = {'RAISE': 'Idle raise while on (rpm)', 'START': 'Chop level after a new file (1-5)', 'BITE': 'Bite-point idle (rpm, 0 = off)'}
BITE_V, BITE_UP, BITE_DN = 10.0, 2.0, 1.0   # the bite-point idle: below this km/h; blends in / out at this many x a second
BITE_LM, BITE_REL = 0.04, 1.0           # biting: the engine load this much over the free idle's; over when back within half
                                        # of it for this many s (the clutch pushed down again)
BITE_FT, BITE_LT = 7.0, 0.5             # load smoothing (1/s, ~0.15 s) and the free idle's load learning (1/s, ~2 s)
DT = 0.025                              # the hooked tasks' rate
BITE_ACH, BITE_LF = 1.5, 4.0            # the A/C switching (request or compressor), an engine start: no bite for this long, learning at this rate
BITE_CLH = 0.6                          # the same after the clutch goes down
PNAMES = ('Cam advance (deg)', 'Timing swing (+- deg)', 'Swings a second')
OTHER_PIDS = set(range(0x61, 0x7F)) | set(range(0x81, 0xA0)) | set(range(0xA1, 0xC0)) | set(range(0xC1, 0xDB)) | {0xDE, 0xDF} | set(range(0xE1, 0x100))
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'ghost cam flash overlaps a public patch'
assert not set(PIDS) & OTHER_PIDS and not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)
assert S >= 0xFFFF3D94 and S_END <= 0xFFFF3E00

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]
f32 = lambda b, a: struct.unpack_from('>f', b, a)[0]


def supported(A):
    return AD.extra(A, 'ghost') is not None


# this calibration's addresses (scripts/addrs.py): the VCT Target lookup's call literal, routine and table, the target-idle
# task's entry and routine, the target idle, u8 1 = A/C requested (mode 22 DID 1104), its cycling switch on (DID 1101 bit 0)
def _where(A):
    x = dict(AD.extra(A, 'ghost')); a = x.setdefault('area', AREA)
    N = SimpleNamespace(IDLT=A['idle_target'], AREA_END=a + AREA_END - AREA, **{k.upper(): v for k, v in x.items()})
    N.VER, N.PREV_VCT, N.PREV_SP, N.AT_SP, N.PREV_IDLE, N.PREV_SUP, N.PREV_DATA, N.INST, N.STAMP = (a + 4 * i for i in range(9))
    N.OLD_ASU = a + 0x28                # the shift controller's "Pulling away" rise before the bite-point idle set it to 0
    N.PRE, N.CODE = a + 0x30, a + 0x80  # 5 x (f32 CAM, SWING, HZ)
    N.TBL = {k: a + o for k, o in _TBL.items()}
    return N


where = AD.by_extra('ghost', _where)
CODE, TBL = AREA + 0x80, {k: AREA + o for k, o in _TBL.items()}


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    go, least, most = LP._snips('g')
    return f'''
; =============== VCT: instead of the 3D lookup for the VCT Target table. r4 / fr4 / fr5 go on to it; fr0 = the value
VCT:
    sts.l pr,@-r15
    li r1,PREV_VCT
    mov.l @r1,r1
    jsr @r1
    nop
    bsr TICK
    fmov fr0,fr8                ; (slot) fr8 = the table's value
    fmov fr8,fr0
    li r7,S
    mov #12,r0
    fmov.s @(r0,r7),fr2         ; fr2 = blend
    fldi0 fr1
    fcmp/gt fr1,fr2
    bf v_out
    mov.b @(2,r7),r0            ; the chop level's CAM
    bsr LEVEL
    nop
    fmov.s @r2,fr3              ; fr3 = CAM, at most CAMMAX
    li r1,T_CAMMAX
    fmov.s @r1,fr1
    fcmp/gt fr1,fr3
    bf v_c
    fmov fr1,fr3
v_c:
    fcmp/gt fr8,fr3             ; CAM > the table: more advance
    bf v_out
    fsub fr8,fr3
    fmul fr2,fr3
    fadd fr3,fr0
v_out:
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== LEVEL: r0 = chop 1-5 -> r2 = &its CAM (SWING +4, HZ +8). Uses r0-r2
LEVEL:
    extu.b r0,r0
    add #-1,r0
    mov #4,r1
    cmp/hi r1,r0
    bf l_ok
    mov #2,r0                   ; anything else: chop 3
l_ok:
    mov r0,r1
    shll2 r1
    mov r1,r2
    add r1,r1
    add r2,r1                   ; r1 = 12 x (chop - 1)
    li r2,PRE
    rts
    add r1,r2
    .pool

; =============== TICK: the gate, the blend, the swing. Uses r0-r7, fr1-fr7, fr9-fr11, fpul; fr0 and fr8 kept
TICK:
    sts.l pr,@-r15
    li r7,S
    mov.l @r7,r0
    li r3,0xFF0000FF
    and r3,r0
    li r3,0x470000B8
    cmp/eq r3,r0
    bf t_new
    mov.l @(32,r7),r0
    li r1,STAMP
    mov.l @r1,r1
    cmp/eq r1,r0
    bt t_ok
t_new:                          ; memory lost or made for another file: off, the starting chop level
    li r1,T_START
    fmov.s @r1,fr1
    ftrc fr1,fpul
    sts fpul,r0
    mov #0,r2
    mov.l r2,@r7
    mov.b r0,@(2,r7)
    mov #0x47,r0
    mov.b r0,@r7
    mov #-72,r0                 ; 0xB8
    mov.b r0,@(3,r7)
    mov.l r2,@(8,r7)
    mov.l r2,@(12,r7)
    mov.l r2,@(16,r7)
    mov.l r2,@(20,r7)
    mov.l r2,@(24,r7)
    mov.l r2,@(28,r7)
    mov.l r2,@(36,r7)
    mov.l r2,@(40,r7)
    mov.l r2,@(44,r7)
    mov #-1,r0                  ; (the load words: NaN = start again)
    mov.l r0,@(52,r7)
    mov.l r0,@(56,r7)
    mov.l r2,@(60,r7)
    mov r7,r1
    add #64,r1
    mov.l r2,@r1
    li r1,TCNT0
    mov.l @r1,r1
    mov.l r1,@(48,r7)
    li r1,STAMP
    mov.l @r1,r1
    mov.l r1,@(32,r7)
    li r1,TCNT0
    mov.l @r1,r1
    mov.l r1,@(8,r7)
t_ok:
    li r1,TCNT0                 ; ---- dt
    mov.l @r1,r3
    mov.l @(8,r7),r0
    mov.l r3,@(8,r7)
    sub r0,r3
    li r1,800000                ; never more than 0.2 s (the VCT task's rate isn't known)
    cmp/hi r1,r3
    bf t_dt
    mov r1,r3
t_dt:
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr1')}
    fmul fr1,fr7                ; fr7 = seconds since the last tick
    mov #12,r0                  ; ---- blend: a NaN or out of 0-1 starts from 0
    fmov.s @(r0,r7),fr9
    fldi0 fr1
    fcmp/gt fr1,fr9
    bt t_b1
    fmov fr1,fr9
t_b1:
    fldi1 fr1
    fcmp/gt fr9,fr1
    bt t_b2
    fmov fr1,fr9
    fcmp/gt fr1,fr9             ; (it was > 1 or NaN)
    bf t_b2
    fldi0 fr9
t_b2:
    mov.b @(2,r7),r0            ; ---- the level's numbers
    bsr LEVEL
    nop
    fmov.s @r2,fr10             ; fr10 = CAM
{k('T_CAMMAX', 'fr1')}
    fcmp/gt fr1,fr10
    bf t_c1
    fmov fr1,fr10
t_c1:
    mov.b @(1,r7),r0            ; ---- the gate: r6 = 1 idling with it
    mov #0,r6
    cmp/eq #1,r0
{go(False, 't_gate')}
{k('SPEED', 'fr1')}
{k('C_HALF', 'fr2')}
    fcmp/gt fr2,fr1             ; moving
{go(True, 't_gate')}
{k('PEDAL', 'fr1')}
{k('T_PEDAL', 'fr2')}
    fcmp/gt fr2,fr1             ; the pedal
{go(True, 't_gate')}
{k('RPM', 'fr1')}
{k('C_400', 'fr2')}
    fcmp/gt fr2,fr1
{go(False, 't_gate')}
{k('IDLT', 'fr3')}
    bsr RAISED
    nop
    fsub fr4,fr3                ; fr3 = the factory's own target (without our raise)
{k('C_300', 'fr4')}
    fmov fr3,fr5
    fsub fr4,fr5                ; target - 300
    fcmp/gt fr1,fr5
{go(True, 't_gate')}
{k('T_RAISE', 'fr5')}
    fadd fr5,fr3
    fadd fr4,fr3                ; target + RAISE + 300
    fcmp/gt fr3,fr1
{go(True, 't_gate')}
    li r1,INST
    mov.l @r1,r0
    tst #1,r0
    bt t_g1
    li r1,SH_S                  ; the shift controller holding or catching a stall
    mov.b @r1,r0
    cmp/eq #{SH_MAGIC},r0
    bf t_g1
    mov.b @({SH_STATE},r1),r0
    tst r0,r0
    bf t_gate
    add #{SH_ASON},r1
    mov.b @r1,r0
    tst r0,r0
    bf t_gate
t_g1:
    mov #1,r6
t_gate:
    mov r6,r0
    mov.b r0,@(5,r7)
    fldi1 fr1                   ; ---- blend toward r6 at BLEND / CAM a second
{k('T_BLEND', 'fr2')}
    fmov fr10,fr3
{k('C_1', 'fr4')}
    fcmp/gt fr3,fr4
    bf t_r1
    fmov fr4,fr3                ; (CAM under 1 deg: 1)
t_r1:
    fdiv fr3,fr2
    fmul fr7,fr2                ; fr2 = the step
    tst r6,r6
    bt t_down
    fadd fr2,fr9
    fcmp/gt fr1,fr9
    bf t_bl
    fmov fr1,fr9
    bra t_bl
    nop
t_down:
    fsub fr2,fr9
    fldi0 fr1
    fcmp/gt fr9,fr1
    bf t_bl
    fmov fr1,fr9
t_bl:
    mov #12,r0
    fmov.s fr9,@(r0,r7)
    mov #16,r0                  ; ---- the swing's phase, 0-1
    fmov.s @(r0,r7),fr3
    fldi0 fr1
    fcmp/gt fr1,fr3
    bt t_p1
    fmov fr1,fr3
t_p1:
    fldi1 fr1
    fcmp/gt fr3,fr1
    bt t_p2
    fldi0 fr3
t_p2:
    mov r2,r1
    add #8,r1
    fmov.s @r1,fr4              ; HZ
    fmul fr7,fr4
    fadd fr4,fr3
    fcmp/gt fr3,fr1
    bt t_p3
    fsub fr1,fr3
    fcmp/gt fr3,fr1
    bt t_p3
    fldi0 fr3
t_p3:
    mov #16,r0
    fmov.s fr3,@(r0,r7)
{k('C_HALF', 'fr4')}             ; triangle: 4 x |phase - 0.5| - 1, -1 .. 1
    fsub fr4,fr3
    fldi0 fr5
    fcmp/gt fr3,fr5
    bf t_p4
    fsub fr3,fr5
    fmov fr5,fr3
t_p4:
    fadd fr3,fr3
    fadd fr3,fr3
    fldi1 fr4
    fsub fr4,fr3
    mov r2,r1
    add #4,r1
    fmov.s @r1,fr4              ; SWING
    fmul fr4,fr3
    fmul fr9,fr3
    mov #20,r0
    fmov.s fr3,@(r0,r7)         ; spark added
{k('T_RAISE', 'fr3')}
    fmul fr9,fr3
    mov #24,r0
    fmov.s fr3,@(r0,r7)         ; rpm added
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== SPK: in front of the spark-sum hook; fr1 += the swing. r0, r1, fr0, fr3, fr5 only
SPK:
    sts.l pr,@-r15
    li r1,PREV_SP
    mov.l @r1,r0
    jsr @r0
    nop
    lds.l @r15+,pr
    li r1,S
    mov.b @r1,r0
    cmp/eq #0x47,r0
    bf k_out
    mov.b @(3,r1),r0
    cmp/eq #-72,r0
    bf k_out
    mov #20,r0
    fmov.s @(r0,r1),fr0
{k('C_M10', 'fr3')}
    fcmp/gt fr3,fr0
    bf k_out                    ; (also a NaN)
{k('C_10', 'fr3')}
    fcmp/gt fr0,fr3
    bf k_out
    fadd fr0,fr1
k_out:
    rts
    nop
    .pool

; =============== RAISED: r7 = S, fr3 = FFFF7130 -> fr4 = the raise in it (0 unless it still holds what IDLE left
; and the raise is 0-600). Uses r0, r1, fr4, fr5 (fr3 kept)
RAISED:
    fldi0 fr4
    mov #40,r0
    fmov.s @(r0,r7),fr5
    .word 0xF354                ; fcmp/eq fr5,fr3: still what IDLE left?
    bf r_out
    mov #36,r0
    fmov.s @(r0,r7),fr5
    fcmp/gt fr4,fr5
    bf r_out                    ; (also a NaN)
{k('C_600', 'fr4')}
    fcmp/gt fr4,fr5
    fldi0 fr4
    bt r_out
    fmov fr5,fr4
r_out:
    rts
    nop
    .pool

; =============== IDLE: instead of the factory's target-idle task: our last raise off, the task, the raise on again
IDLE:
    sts.l pr,@-r15
    li r7,S
    li r2,IDLT
    fmov.s @r2,fr3
    bsr RAISED
    nop
    fsub fr4,fr3
    fmov.s fr3,@r2              ; the target the task left last time
    fldi0 fr0
    mov #36,r0
    fmov.s fr0,@(r0,r7)         ; nothing added (until below)
    li r1,PREV_IDLE
    mov.l @r1,r1
    jsr @r1
    nop
    li r7,S
    mov.b @r7,r0
    cmp/eq #0x47,r0
{go(False, 'i_out')}
    mov.b @(3,r7),r0
    cmp/eq #-72,r0
{go(False, 'i_out')}
    li r1,TCNT0                 ; ---- seconds since the last run, 0.2 at most
    mov.l @r1,r3
    mov.l @(48,r7),r0
    mov.l r3,@(48,r7)
    sub r0,r3
    li r1,800000
    cmp/hi r1,r3
    bf i_dt
    mov r1,r3
i_dt:
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr1')}
    fmul fr1,fr7
    mov #0,r6                   ; ---- the bite-point gate: r6 = 1 the clutch biting (see BITE in the notes)
    li r1,LOAD                  ; the engine load, smoothed (~0.15 s): +56
    fmov.s @r1,fr1
{k('C_BFT', 'fr2')}
    fmul fr7,fr2
    mov #56,r0
    fmov.s @(r0,r7),fr3
    .word 0xF334                ; fcmp/eq fr3,fr3 (a NaN: start from the load now)
    bt i_f0
    fmov fr1,fr3
i_f0:
    fsub fr3,fr1
    fmul fr2,fr1
    fadd fr1,fr3
    fmov.s fr3,@(r0,r7)         ; fr3 = load, smoothed
    mov #52,r0
    fmov.s @(r0,r7),fr4         ; fr4 = the free idle's load, learned (+52)
    .word 0xF444                ; fcmp/eq fr4,fr4
    bt i_f1
    fmov fr3,fr4
i_f1:
    li r1,ACREQ                 ; ---- the A/C: its request and its cycling switch (+7 u8: both as last seen). The load can come
    mov.b @r1,r0                ; before the second of them. A change of either: for BACH s nothing is a bite, and the free load is learned again fast
    cmp/eq #1,r0
    movt r2
    li r1,ACCYC
    mov.b @r1,r0
    cmp/eq #1,r0
    movt r0
    add r2,r2
    or r0,r2
    mov.b @(7,r7),r0
    cmp/eq r2,r0
    bt i_a1
    mov r2,r0
    mov.b r0,@(7,r7)
{k('C_BACH', 'fr1')}
    mov #64,r0
    fmov.s fr1,@(r0,r7)
i_a1:
    mov #64,r0                  ; fr5 = the A/C hold left (+64), 0 .. BACH
    fmov.s @(r0,r7),fr5
    fsub fr7,fr5
    fldi0 fr1
    fcmp/gt fr1,fr5
    bt i_a2
    fmov fr1,fr5
i_a2:
{k('C_BACH', 'fr1')}
    fcmp/gt fr1,fr5
    bf i_a3
    fmov fr1,fr5
i_a3:
    mov #64,r0
    fmov.s fr5,@(r0,r7)
{k('T_BITE', 'fr1')}             ; ---- not for us at all: BITE off, clutch up, a pedal, moving, stopped engine -> r6 0, unlatched
{k('C_400', 'fr2')}
    fcmp/gt fr2,fr1
    bf i_no
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bf i_nc
{k('SPEED', 'fr1')}
{k('C_BV', 'fr2')}
    fcmp/gt fr1,fr2
    bf i_nc
{k('PEDAL', 'fr1')}
{k('T_PEDAL', 'fr2')}
    fcmp/gt fr2,fr1
    bt i_no
{k('RPM', 'fr1')}
{k('C_400', 'fr2')}
    fcmp/gt fr2,fr1
    bf i_ns
    mov.b @(6,r7),r0            ; ---- clutch down, slow, no pedal: latched (biting)?
    tst r0,r0
    bf i_lat
    fldi0 fr1
    fcmp/gt fr1,fr5
    bt i_learnf                 ; the A/C just switched: its load is no bite
    fmov fr4,fr1                ; not yet: the load over the free idle's by BLM -> biting
{k('C_BLM', 'fr2')}
    fadd fr2,fr1
    fcmp/gt fr1,fr3
    bf i_learn
    mov #1,r0
    mov.b r0,@(6,r7)
    fldi0 fr1
    mov #60,r0
    fmov.s fr1,@(r0,r7)         ; +60 seconds back near the free load: 0
    bra i_g
    mov #1,r6
i_lat:                          ; latched: over when the load is back within BLM/2 of the free idle's for BREL s (clutch down again)
    mov #1,r6
    fldi0 fr1
    fcmp/gt fr1,fr5
    bt i_l0                     ; (the A/C just switched: not now)
    fmov fr4,fr1
{k('C_BLM2', 'fr2')}
    fadd fr2,fr1
    mov #60,r0
    fmov.s @(r0,r7),fr2
    fcmp/gt fr1,fr3
    bt i_l1
    fadd fr7,fr2
    bra i_l2
    nop
i_l0:
    mov #60,r0
i_l1:
    fldi0 fr2
i_l2:
    fmov.s fr2,@(r0,r7)
{k('C_BREL', 'fr1')}
    fcmp/gt fr1,fr2
    bf i_g
    mov #0,r6
    mov #0,r0
    bra i_g
    mov.b r0,@(6,r7)
i_learn:                        ; not biting, standing still, the bite-point idle's raise all gone: learn the free idle's load (~2 s)
{k('SPEED', 'fr1')}
    fldi1 fr2
    fcmp/gt fr1,fr2
    bf i_g
    mov #44,r0
    fmov.s @(r0,r7),fr1
    fldi0 fr2
    fcmp/gt fr2,fr1
    bt i_g
{k('C_BLT', 'fr2')}
    fmul fr7,fr2
    fsub fr4,fr3
    fmul fr2,fr3
    fadd fr3,fr4
    mov #52,r0
    bra i_g
    fmov.s fr4,@(r0,r7)
i_learnf:                       ; the A/C just switched: learn the free load again, fast
{k('C_BLF', 'fr2')}
    fmul fr7,fr2
    fsub fr4,fr3
    fmul fr2,fr3
    fadd fr3,fr4
    mov #52,r0
    bra i_g
    fmov.s fr4,@(r0,r7)
i_nc:                           ; clutch up or rolling: the free load may be another one by now (lights, rear heater, warmer), so
{k('C_CLH', 'fr1')}
    fcmp/gt fr1,fr5             ; it is learned fast for CLH s once the clutch is down (a longer A/C hold stays)
    bt i_no
    bra i_ar
    nop
i_ns:                           ; the engine stopped: the same for BACH s after the start
{k('C_BACH', 'fr1')}
i_ar:
    mov #64,r0
    fmov.s fr1,@(r0,r7)
i_no:
    mov #0,r0
    mov.b r0,@(6,r7)
i_g:
    mov #44,r0                  ; ---- its blend toward r6 (a NaN or out of 0-1: 0)
    fmov.s @(r0,r7),fr9
    fldi0 fr1
    fcmp/gt fr1,fr9
    bt i_b1
    fmov fr1,fr9
i_b1:
    fldi1 fr1
    fcmp/gt fr1,fr9
    bf i_b2
    fldi0 fr9
i_b2:
    tst r6,r6
    bt i_dn
{k('C_BUP', 'fr2')}
    fmul fr7,fr2
    fadd fr2,fr9
    fldi1 fr1
    fcmp/gt fr1,fr9
    bf i_bl
    bra i_bl
    fmov fr1,fr9
i_dn:
{k('C_BDN', 'fr2')}
    fmul fr7,fr2
    fsub fr2,fr9
    fldi0 fr1
    fcmp/gt fr9,fr1
    bf i_bl
    fmov fr1,fr9
i_bl:
    mov #44,r0
    fmov.s fr9,@(r0,r7)
    li r2,IDLT                  ; ---- the raise: the larger of the bite-point idle's and ghost cam's, 0-600
    fmov.s @r2,fr0              ; the factory's own target
{k('T_BITE', 'fr5')}
    fsub fr0,fr5
    fmul fr9,fr5                ; (BITE - target) x blend
    mov #24,r0
    fmov.s @(r0,r7),fr1         ; ghost cam's rpm added, 0-300 (else 0)
    fldi0 fr2
    fcmp/gt fr2,fr1
    bt i_g1
    fmov fr2,fr1
i_g1:
{k('C_300', 'fr2')}
    fcmp/gt fr2,fr1
    bf i_g2
    fldi0 fr1
i_g2:
    fcmp/gt fr1,fr5
    bf i_g3
    fmov fr5,fr1
i_g3:
{k('C_600', 'fr2')}
    fcmp/gt fr2,fr1
    bf i_g4
    fmov fr2,fr1
i_g4:
    fldi0 fr2
    fcmp/gt fr2,fr1
    bf i_out
    fadd fr1,fr0
    fmov.s fr0,@r2
    mov #36,r0
    fmov.s fr1,@(r0,r7)
    mov #40,r0
    fmov.s fr0,@(r0,r7)
i_out:
    lds.l @r15+,pr
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    exts.b r5,r0                ; (cmp/eq #imm sign-extends: compare sign-extended)
    cmp/eq #{PID_ST - 256},r0
    bt s_y
    cmp/eq #{PID_CMD - 256},r0
    bt s_y
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
s_y:
    rts
    mov #0,r0
    .pool

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, r6, r7, fr0, fr1, fpul
DATA:
    li r7,S
    exts.b r4,r0
    cmp/eq #{PID_ST - 256},r0
    bt d_st
    cmp/eq #{PID_CMD - 256},r0
    bt d_cmd
    mov #0,r0
    mov.b r0,@(4,r7)            ; any other PID disarms
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_st:                           ; DB: count up if the last DB was under 5 ms ago, else start at 1
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(28,r7),r0
    mov.l r3,@(28,r7)
    sub r0,r3
    li r1,ARMT
    cmp/hi r1,r3
    bt d_one
    mov.b @(4,r7),r0
    extu.b r0,r0
    mov #5,r1
    cmp/hs r1,r0
    bt d_ans
    add #1,r0
    bra d_ans
    mov.b r0,@(4,r7)
d_one:
    mov #1,r0
    bra d_ans
    mov.b r0,@(4,r7)
d_cmd:
    mov.b @(4,r7),r0
    extu.b r0,r6
    mov #0,r0
    mov.b r0,@(4,r7)            ; a command disarms
    tst r6,r6
    bt d_off
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(28,r7),r0
    sub r0,r3
    li r1,ARMT
    cmp/hi r1,r3
    bt d_off                    ; armed too long ago: off
    mov r6,r0
    mov.b r0,@(2,r7)
    mov #1,r0
    bra d_ans
    mov.b r0,@(1,r7)
d_off:
    mov #0,r0
    mov.b r0,@(1,r7)
d_ans:                          ; the status (zeros when the memory is not set up)
    mov.b @r7,r0
    cmp/eq #0x47,r0
    bt d_a1
    mov #0,r0
    mov.b r0,@r5
    mov.b r0,@(1,r5)
    mov.b r0,@(2,r5)
    mov.b r0,@(3,r5)
    rts
    mov #4,r0
d_a1:
    sts.l pr,@-r15
    mov #12,r0
    fmov.s @(r0,r7),fr0
{k('C_100', 'fr1', 'r2')}
    fmul fr1,fr0
    bsr BYTE
    nop
    mov.b r0,@r5
    mov.b @(1,r7),r0
    and #1,r0
    mov r0,r6
    mov.b @(5,r7),r0
    tst r0,r0
    bt d_a2
    add #2,r6
d_a2:
    li r1,INST
    mov.l @r1,r0
    and #1,r0
    shll2 r0
    add r0,r6
    mov #0x40,r0
    or r6,r0
    mov.b r0,@(1,r5)
    mov.b @(2,r7),r0
    mov.b r0,@(2,r5)
    mov #20,r0
    fmov.s @(r0,r7),fr0
{k('C_128', 'fr1', 'r2')}
    fadd fr1,fr0
    bsr BYTE
    nop
    mov.b r0,@(3,r5)
    lds.l @r15+,pr
    rts
    mov #4,r0
BYTE:                           ; r0 = fr0 + 0.5 as a byte, 0-255 (a NaN: 0). Uses fr0, fr1, r2
{k('C_HALF', 'fr1', 'r2')}
    fadd fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt b_1
    fmov fr1,fr0
b_1:
{k('C_255', 'fr1', 'r2')}
    fcmp/gt fr1,fr0
    bf b_2
    fmov fr1,fr0
b_2:
    ftrc fr0,fpul
    rts
    sts fpul,r0
    .pool
'''


CONSTS = {'C_TICK': 2.5e-7, 'C_HALF': 0.5, 'C_400': 400.0, 'C_300': 300.0, 'C_600': 600.0, 'C_BV': BITE_V, 'C_BUP': BITE_UP,
          'C_BDN': BITE_DN, 'C_BLM': BITE_LM, 'C_BLM2': BITE_LM / 2, 'C_BREL': BITE_REL, 'C_BFT': BITE_FT, 'C_BLT': BITE_LT, 'C_BACH': BITE_ACH, 'C_CLH': BITE_CLH, 'C_BLF': BITE_LF, 'C_1': 1.0, 'C_10': 10.5, 'C_M10': -10.5,
          'C_100': 100.0, 'C_128': 128.0, 'C_255': 255.0}


def _assemble(A):
    N = where(A)
    sym = dict(S=S, TCNT0=TCNT0, STAMP=N.STAMP, INST=N.INST, PRE=N.PRE, PREV_VCT=N.PREV_VCT, PREV_SP=N.PREV_SP, PREV_IDLE=N.PREV_IDLE,
               PREV_SUP=N.PREV_SUP, PREV_DATA=N.PREV_DATA, SPEED=A['speed'], PEDAL=A['pedal_in'], RPM=A['rpm'], IDLT=N.IDLT,
               CLUTCH=A['clutch'], BRAKE=A['brake'], LOAD=__import__('shiftctl').ram(A)[0], ACREQ=N.ACREQ, ACCYC=N.ACCYC,
               SH_S=SH_S, ARMT=ARM_TICKS, **{'T_' + k: a for k, a in N.TBL.items()})
    consts = ''.join(f'{n}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for n, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n    .align 4\n' + consts, N.CODE, sym)
    assert N.CODE + len(code) <= N.AREA_END, f'ghost cam code ends 0x{N.CODE + len(code):05X}'
    return code, L


assemble = AD.by_extra('ghost', _assemble)


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).VER) == VERSION


def _cap(rom, A):
    """the factory VCT Target table's highest value (the cam is never asked for more)"""
    v = [x for x in struct.unpack_from(f'>{where(A).VCT_CELLS}f', rom, where(A).VCT_DATA) if x == x]
    return max(0.0, min(LIMITS['CAM'][1], max(v) if v else 25.0))


def read_tables(rom):
    """-> {'levels': [(CAM, SWING, HZ) x 5], RAISE, PEDAL, BLEND, START}; anything not a number or out of its limits: the default"""
    ok = lambda k, v: v == v and LIMITS[k][0] - 1e-6 <= v <= LIMITS[k][1] + 1e-6; N = where(AD.bundled(rom))
    out = {k: (f32(rom, a) if ok(k, f32(rom, a)) else DEFAULTS[k]) for k, a in N.TBL.items() if k in DEFAULTS}
    lv = []
    for i in range(NLEV):
        t = struct.unpack_from('>3f', rom, N.PRE + 12 * i)
        lv.append(tuple(t[j] if ok(n, t[j]) else LEVELS[i][j] for j, n in enumerate(('CAM', 'SWING', 'HZ'))))
    out['levels'] = lv
    return out


def check(vals):
    """settings -> the same, clamped and whole where they must be; ValueError with the reason if one is wrong"""
    out = dict(DEFAULTS); out['levels'] = [tuple(x) for x in LEVELS]
    for k in DEFAULTS:
        if k in vals:
            v = float(vals[k]); lo, hi = LIMITS[k]
            if not lo <= v <= hi or v != v: raise ValueError(f'Ghost cam: {NAMES.get(k, k)} must be {lo:g} to {hi:g}')
            out[k] = float(round(v)) if k == 'START' else v
    if 'levels' in vals:
        lv = list(vals['levels'])
        if len(lv) != NLEV: raise ValueError('Ghost cam: 5 chop levels are needed')
        for i, t in enumerate(lv):
            t = tuple(float(x) for x in t)
            for j, n in enumerate(('CAM', 'SWING', 'HZ')):
                lo, hi = LIMITS[n]
                if not lo <= t[j] <= hi or t[j] != t[j]:
                    raise ValueError(f'Ghost cam: chop {i + 1} {PNAMES[j]} must be {lo:g} to {hi:g}')
            lv[i] = t
        out['levels'] = lv
    return out


def stamp(rom):
    """a word that changes with the file (all but our own area and the checksum table): the switch's memory made for
    another file starts off"""
    N = where(AD.bundled(rom)); b = bytes(rom[:N.AREA]) + bytes(rom[N.AREA_END:0xFF650]) + bytes(rom[0xFF650 + 12 * 35:])
    v = zlib.crc32(b)
    return v if v not in (0, 0xFFFFFFFF) else 0x47484331


def install(rom, A, vals=None):
    """-> notes. AssertionError with the reason (file untouched) if it can't go in"""
    import shiftctl as SH
    assert supported(A), 'ghost cam: not available for this calibration'
    N = where(A)
    r = bytearray(rom)
    keep = read_tables(r) if installed(r, A) else None
    remove(r, A)
    v = check({**(keep or {}), **(vals or {})})
    assert all(b == 0xFF for b in r[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    assert u32(r, N.VCT_LIT) == N.VCT_FN, f'ghost cam: the VCT lookup literal 0x{N.VCT_LIT:X} holds 0x{u32(r, N.VCT_LIT):X}'
    assert u32(r, N.IDLE_LIT) == N.IDLE_FN, f'ghost cam: the idle-target task entry 0x{N.IDLE_LIT:X} holds 0x{u32(r, N.IDLE_LIT):X}'
    assert A['cal'] != 'LFJ1EE' or u32(r, OLD_LIT) == OLD_FN, f'ghost cam: the idle-target filter literal 0x{OLD_LIT:X} holds 0x{u32(r, OLD_LIT):X}'
    sites = OB.find_sites(r)
    assert sites and u32(r, sites[0]) == OB.CODE, 'ghost cam needs the OBD live data patch (its switch is a PID)'
    sp = AD.spark_info(A)['term_lit']
    code, L = assemble(A)
    cap = _cap(r, A); st = stamp(r)
    inst = 1 if SH.installed(r, A) else 0
    r[N.AREA:N.AREA + 36] = struct.pack('>9I', VERSION, N.VCT_FN, u32(r, sp), sp, N.IDLE_FN, *struct.unpack_from('>2I', r, OB.ORIG_SUP),
                                    inst, st)
    for i, t in enumerate(v['levels']):
        r[N.PRE + 12 * i:N.PRE + 12 * i + 12] = struct.pack('>3f', min(t[0], cap), t[1], t[2])
    for k in DEFAULTS: r[N.TBL[k]:N.TBL[k] + 4] = struct.pack('>f', v[k])
    r[N.TBL['CAMMAX']:N.TBL['CAMMAX'] + 4] = struct.pack('>f', cap)
    r[N.CODE:N.CODE + len(code)] = code
    notes = []
    if inst and v['BITE'] > 400 and f32(r, SH.TBL['ASU']) != 0.0:     # the shift controller's own pull-away rise would fight it
        r[N.OLD_ASU:N.OLD_ASU + 4] = r[SH.TBL['ASU']:SH.TBL['ASU'] + 4]
        r[SH.TBL['ASU']:SH.TBL['ASU'] + 4] = struct.pack('>f', 0.0)
        notes.append('bite-point idle: the shift controller\'s "Pulling away: revs go up by" set to 0 (the factory idle control holds the bite)')
    r[N.VCT_LIT:N.VCT_LIT + 4] = struct.pack('>I', L['VCT'])
    r[N.IDLE_LIT:N.IDLE_LIT + 4] = struct.pack('>I', L['IDLE'])
    r[sp:sp + 4] = struct.pack('>I', L['SPK'])
    r[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    rom[:] = r
    lv = v['levels'][int(v['START']) - 1]
    return [f'ghost cam: switch on the Live tab (off until then); starts at chop {int(v["START"])} '
            f'(cam {min(lv[0], cap):g} deg, swing +-{lv[1]:g} deg x {lv[2]:g}/s), idle +{v["RAISE"]:g} rpm',
            (f'bite-point idle {v["BITE"]:g} rpm while the clutch bites (under {BITE_V:g} km/h, no pedal)' if v['BITE'] > 400
             else 'bite-point idle off')] + notes


def remove(rom, A=None):
    """every pointer back, area erased -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    ours = lambda a: N.AREA <= u32(rom, a) < N.AREA_END      # (any build of it: an older one's code sits elsewhere in the area)
    if ours(N.VCT_LIT): rom[N.VCT_LIT:N.VCT_LIT + 4] = rom[N.PREV_VCT:N.PREV_VCT + 4]
    if A['cal'] == 'LFJ1EE' and ours(OLD_LIT): rom[OLD_LIT:OLD_LIT + 4] = struct.pack('>I', OLD_FN)
    if ours(N.IDLE_LIT): rom[N.IDLE_LIT:N.IDLE_LIT + 4] = struct.pack('>I', N.IDLE_FN)
    sp = u32(rom, N.AT_SP)
    if sp < 0x100000 and ours(sp): rom[sp:sp + 4] = rom[N.PREV_SP:N.PREV_SP + 4]
    if ours(OB.ORIG_SUP): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    import shiftctl as SH
    old = f32(rom, N.OLD_ASU)
    if old == old and 0.0 < old <= 400.0 and SH.installed(rom, A) and f32(rom, SH.TBL['ASU']) == 0.0:
        rom[SH.TBL['ASU']:SH.TBL['ASU'] + 4] = rom[N.OLD_ASU:N.OLD_ASU + 4]     # its "Pulling away" rise back as it was
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


# ---------------------------------------------------------------- emulator
class Emu:
    """runs this file's code; what it calls (the factory lookup, the target-idle task, the spark hooks behind it, the
    OBD live data patch) are stubs that answer as set here. The task stub works like the factory's: it moves the target
    FFFF7130 from what it holds toward idle_out by at most idle_step a run"""
    SP, RET, BUF, STUB = 0xFFFFE000, 0xDEAD0, 0xFFFFE100, 0xDEA00

    def __init__(self, rom, A=None):
        import livesw
        self.X, self.A, self.ram = livesw._cpu(), A or AD.bundled(rom), bytearray(0x10000)
        self.N = N = where(self.A)
        self.rom = self.X.Rom(rom)
        self.stubs = {self.STUB: self._lookup, self.STUB + 4: self._idle, self.STUB + 8: self._sparks}
        self.L = assemble(self.A)[1]
        self.t, self.table, self.idle_out, self.idle_step, self.base = 0, 0.0, 800.0, 2.0, 10.0
        self.rom[N.PREV_VCT:N.PREV_VCT + 4] = struct.pack('>I', self.STUB)
        self.rom[N.PREV_IDLE:N.PREV_IDLE + 4] = struct.pack('>I', self.STUB + 4)
        self.rom[N.PREV_SP:N.PREV_SP + 4] = struct.pack('>I', self.STUB + 8)
        self.rom[N.PREV_SUP:N.PREV_SUP + 8] = struct.pack('>2I', self.STUB + 12, self.STUB + 16)
        self.inputs(rpm=800.0, speed=0.0, pedal=0.0, idlt=800.0, clutch=0, brake=0, load=0.2)

    def rd(self, a, n=1): o = a - 0xFFFF0000; return bytes(self.ram[o:o + n])

    def wr(self, a, b): o = a - 0xFFFF0000; self.ram[o:o + len(b)] = b

    def f(self, a, v):
        if a >= 0xFFFF0000: self.wr(a, struct.pack('>f', v))
        else: self.rom[a:a + 4] = struct.pack('>f', v)

    def rf(self, a): return struct.unpack('>f', self.rd(a, 4))[0]

    def inputs(self, rpm=None, speed=None, pedal=None, idlt=None, clutch=None, brake=None, load=None, ac=None):
        if ac is not None: self.wr(self.N.ACREQ, bytes([ac[0]])); self.wr(self.N.ACCYC, bytes([ac[1]]))
        import shiftctl
        for v, a in ((rpm, self.A['rpm']), (speed, self.A['speed']), (pedal, self.A['pedal_in']), (idlt, self.N.IDLT),
                     (load, shiftctl.ram(self.A)[0])):
            if v is not None: self.f(a, v)
        for v, a in ((clutch, self.A['clutch']), (brake, self.A['brake'])):
            if v is not None: self.wr(a, bytes([v]))

    def clock(self, dt):
        self.t = (self.t + round(dt * 4e6)) & 0xFFFFFFFF
        self.wr(TCNT0, struct.pack('>I', self.t))

    def run(self, pc, stop=(), **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET
        for k, v in regs.items():
            if k.startswith('fr'): c.fr[int(k[2:])] = v
            else: c.r[int(k[1:])] = v
        c.stubs = self.stubs
        c.pc = c.run(pc, (self.RET, *stop), 5000)
        return c

    def _lookup(self, c):                                                   # the factory lookup
        self.got = (c.r[4], c.fr[4], c.fr[5]); c.fr[0] = self.table; return c.PR

    def _idle(self, c):                                                     # the target-idle task
        p = self.rf(self.N.IDLT); self.f(self.N.IDLT, min(max(self.idle_out, p - self.idle_step), p + self.idle_step))
        c.r[0:8] = [0x5A5A5A5A] * 8
        for i in range(12): c.fr[i] = 123.0
        return c.PR

    def _sparks(self, c): c.fr[1] = self.base; return c.PR                  # the spark hooks behind

    def vct(self, dt=0.01, desc=None, x=800.0, y=0.2):
        """one VCT Target lookup, dt s after the last -> the value the factory gets"""
        self.clock(dt)
        c = self.run(self.L['VCT'], r4=desc or self.N.VCT_DESC, fr4=x, fr5=y)
        assert c.pc == self.RET and c.r[15] == self.SP
        assert not set(c.tr) & set(range(8, 15)) and not set(c.tf) & set(range(12, 16)), (c.tr, c.tf)
        return c.fr[0]

    def spark(self):
        c = self.run(self.L['SPK'])
        assert c.pc == self.RET and c.r[15] == self.SP and not set(c.tr) - {0, 1, 15} and not set(c.tf) - {0, 1, 3, 5}, (c.tr, c.tf)
        return c.fr[1]

    def idle(self):
        c = self.run(self.L['IDLE'])
        assert c.pc == self.RET and c.r[15] == self.SP and not set(c.tr) & set(range(8, 15)) and not set(c.tf) & set(range(12, 16))
        return self.rf(self.N.IDLT)

    def request(self, payload, gap=0.00002, before=0.03):
        """one mode $01 request, `before` s after the last (the app's requests are tens of ms apart)"""
        self.clock(before)
        out = b'\x41'
        for pid in payload[1:]:
            self.clock(gap)
            c = self.run(self.L['SUP'], stop=(self.STUB + 12,), r4=1, r5=pid)
            mine = c.pc == self.RET and c.r[0] == 0
            c = self.run(self.L['DATA'], stop=(self.STUB + 16,), r4=pid, r5=self.BUF)
            assert mine == (c.pc == self.RET) and c.r[15] == self.SP
            if mine: o = self.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        return out

    def secs(self, t, dt=DT, **inp):
        """t seconds of VCT lookups, every dt (the factory's rate for these tasks) -> [(VCT value, spark, idle target)]"""
        out = []
        for _ in range(max(1, round(t / dt))):
            if inp: self.inputs(**inp)
            out.append((self.vct(dt), self.spark(), self.idle()))
        return out

    @property
    def on(self): return self.rd(S + 1)[0]

    @property
    def chop(self): return self.rd(S + 2)[0]

    @property
    def blend(self): return self.rf(S + 12)


def selftest(rom, A=None, full=False):
    """-> [(ok, what)]"""
    A = A or AD.bundled(rom)
    N, out = where(A), []
    check = lambda what, ok, info='': out.append((bool(ok), what + (f' ({info})' if info and not ok else '')))
    near = lambda a, b, t=0.05: abs(a - b) < t
    L = assemble(A)[1]; v = read_tables(rom); cap = f32(rom, N.TBL['CAMMAX'])
    check('hooks in place', u32(rom, N.VCT_LIT) == L['VCT'] and u32(rom, N.IDLE_LIT) == L['IDLE'] and u32(rom, u32(rom, N.AT_SP)) == L['SPK']
          and u32(rom, OB.ORIG_SUP) == L['SUP'] and u32(rom, OB.ORIG_SUP + 4) == L['DATA'] and u32(rom, N.PREV_VCT) == N.VCT_FN
          and u32(rom, N.PREV_IDLE) == N.IDLE_FN)
    for fill in (0x00, 0xFF, 0x5A, 0x47):
        e = Emu(rom, A); e.wr(S, bytes([fill]) * (S_END - S)); r = e.secs(0.5)
        check(f'memory left at {fill:02X}: off, the factory values', e.on == 0 and all(x == (0.0, 10.0, 800.0) for x in r)
              and e.chop == int(v['START']))
    e = Emu(rom, A); e.secs(0.2)
    r = e.request(bytes([1, PID_ST]))
    check('status: off, chop as the file starts, 4 bytes', r[:2] == bytes([0x41, PID_ST]) and len(r) == 6 and r[3] & 0x41 == 0x40
          and r[4] == int(v['START']))
    e.request(bytes([1, PID_CMD]))
    check('DC alone: stays off', e.on == 0)
    e.request(bytes([1, PID_ST])); e.request(bytes([1, PID_CMD]), before=0.006)
    check('DC 6 ms after a DB (another request): off', e.on == 0)
    e.request(bytes([1, PID_ST])); e.request(bytes([1, PID_CMD, PID_CMD]), before=0.001)
    check('off (DC DC) right after a status poll: off', e.on == 0)
    e.request(bytes([1, PID_ST, 0x0C, PID_CMD]))
    check('another PID between: off', e.on == 0)
    r = e.request(bytes([1, PID_ST, PID_ST, PID_ST, PID_CMD]))
    check('DB DB DB DC: on at chop 3', e.on == 1 and e.chop == 3 and r[-3] == 0x40 | 1 | (u32(rom, N.INST) & 1) << 2 and r[-2] == 3, r.hex())
    # ---- warm idle, each chop level
    for n in range(1, NLEV + 1):
        e = Emu(rom, A); e.secs(0.05); e.request(bytes([1] + [PID_ST] * n + [PID_CMD]))
        cam, sw, hz = v['levels'][n - 1]; cam = min(cam, cap)
        t_in = cam / v['BLEND'] if cam >= 1 else 1 / v['BLEND']
        e.secs(t_in + 0.1); r = e.secs(2.0 / hz + 0.02)
        vct = [x[0] for x in r]; spk = [x[1] - 10.0 for x in r]; idl = [x[2] for x in r]; ups = sum(1 for a, b in zip(spk, spk[1:]) if a < 0 <= b)
        spk = [x[1] - 10.0 for x in e.secs(2.0 / hz + 0.02, 0.01)]       # (fine steps: the peaks are short)
        check(f'chop {n}: cam {cam:g} deg', all(near(x, max(cam, 0.0)) for x in vct))
        check(f'  swing +-{sw:g} deg', near(max(spk), sw, 0.1 + sw * 0.03) and near(min(spk), -sw, 0.1 + sw * 0.03))
        check(f'  {hz:g} swings a second', sw == 0 or ups == 2, f'{ups}')
        check(f'  idle +{v["RAISE"]:g}', all(near(x, 800.0 + v['RAISE'], 0.1) for x in idl))
        check('  status: on, idling with it, blend 100', e.request(bytes([1, PID_ST]))[2:5] == bytes([100, 0x43 | (u32(rom, N.INST) & 1) << 2, n]))
    e = Emu(rom, A); e.secs(0.05); e.request(bytes([1, PID_ST, PID_ST, PID_ST, PID_CMD]))
    e.table = 30.0; r = e.secs(1.5)
    check('the table already over CAM: left as it is', all(x[0] == 30.0 for x in r))
    e.table = 0.0
    # ---- leaving it
    def going(n=3, **inp):
        e = Emu(rom, A); e.secs(0.05); e.request(bytes([1] + [PID_ST] * n + [PID_CMD])); e.secs(2.0, **inp); return e
    cam3 = min(v['levels'][2][0], cap)
    for what, inp in (('pedal 5 %', dict(pedal=5.0)), ('moving 3 km/h', dict(speed=3.0)), ('revs over target + raise + 300', dict(rpm=1300.0)),
                      ('revs under target - 300', dict(rpm=450.0)), ('engine stopped', dict(rpm=0.0))):
        e = going(); r = e.secs(cam3 / v['BLEND'] + 0.1, **inp); vct = [x[0] for x in r]
        check(f'{what}: blends back to the factory value', near(vct[-1], 0.0, 0.01) and near(r[-1][1], 10.0, 0.01)
              and near(r[-1][2], 800.0, 0.01) and all(a >= b - 1e-6 for a, b in zip(vct, vct[1:])), f'{vct[-1]} {r[-1]}')
        check('  status: not idling with it now', e.request(bytes([1, PID_ST]))[3] & 2 == 0)
        e.secs(1.5, pedal=0.0, speed=0.0, rpm=800.0); check('  and back on after', near(e.secs(0.01)[0][0], cam3))
    e = Emu(rom, A); e.inputs(idlt=1600.0, rpm=1600.0); e.idle_out = 1600.0; e.secs(0.05); e.request(bytes([1, PID_ST, PID_ST, PID_CMD]))
    r = e.secs(2.0)
    check('cold start (target idle 1600): on all the same', near(r[-1][0], min(v['levels'][1][0], cap)) and near(r[-1][2], 1600.0 + v['RAISE'], 0.1))
    if u32(rom, N.INST) & 1:
        for what, b in (('holding', (SH_STATE, 1)), ('catching a stall', (SH_ASON, 1))):
            e = going(); e.wr(SH_S, bytes([SH_MAGIC])); e.wr(SH_S + b[0], bytes([b[1]])); r = e.secs(cam3 / v['BLEND'] + 0.1)
            check(f'the shift controller {what}: it steps aside', near(r[-1][0], 0.0, 0.01))
    e = going(); r = e.request(bytes([1, PID_CMD, PID_CMD])); r2 = e.secs(cam3 / v['BLEND'] + 0.1)
    check('off (DC DC): off at once, blends out', e.on == 0 and r[3] & 1 == 0 and near(r2[-1][0], 0.0, 0.01) and near(r2[-1][2], 800.0, 0.01))
    e = going(); e.request(bytes([1, PID_ST, PID_ST, PID_ST, PID_ST, PID_ST, PID_CMD]))
    check('5 DBs: chop 5; it changes while on', e.chop == 5 and e.on == 1)
    e = going(); e.request(bytes([1, PID_ST, 0x0C])); e.request(bytes([1, PID_CMD]))
    check('another PID disarms', e.on == 0)
    for bad in (float('nan'), 1e30, -1e30):
        e = going(); e.f(S + 12, bad); e.f(S + 20, bad); e.f(S + 24, bad); e.f(S + 36, bad); e.f(S + 40, bad); e.inputs(idlt=800.0)
        sk, il = e.spark(), e.idle(); r = e.secs(0.02)
        check(f'{bad} in its memory: nothing wild', sk == 10.0 and il == 800.0 and -0.01 <= e.blend <= 1.0 and abs(r[-1][1] - 10.0) <= 10.5)
    # ---- the raise must never be fed back into the factory's target (the first build's fault: the target climbed)
    for step in (2.0, 50.0):
        e = going(); e.idle_step = step; r = e.secs(20.0)
        check(f'on for 20 s (factory step {step:g}): the target stays at factory + raise', max(x[2] for x in r) <= 800.0 + v['RAISE'] + 0.1
              and near(r[-1][2], 800.0 + v['RAISE'], 0.1), f'{max(x[2] for x in r)} {r[-1][2]}')
    e = going(); e.idle_out = 950.0; r = e.secs(3.0, rpm=950.0)
    check('  the factory target moves: it follows', near(r[-1][2], 950.0 + v['RAISE'], 0.1), f'{r[-1][2]}')
    e.request(bytes([1, PID_CMD, PID_CMD])); r = e.secs(cam3 / v['BLEND'] + 3.0, rpm=950.0)
    check('  switched off: back to the factory target exactly', r[-1][2] == 950.0, f'{r[-1][2]}')
    e = going(); e.inputs(idlt=1000.0); e.idle_out = 1000.0; r = e.secs(0.5)
    check('  a target it did not leave (written by the factory at key-on): not taken from', near(r[-1][2], 1000.0 + v['RAISE'], 0.1), f'{r[-1][2]}')
    # ---- the bite-point idle: only while the clutch bites (the engine load up over the free idle's, the clutch switch down)
    bite = v['BITE']
    if bite > 400:
        def held(e, secs=4.0, **kw): return e.secs(secs, **{'clutch': 1, 'load': 0.2, **kw})
        e = Emu(rom, A); e.idle_step = 20.0; r = held(e, 20.0)
        check('bite-point idle: clutch just held down (no bite) for 20 s: the factory target', all(x[2] == 800.0 for x in r), f'{max(x[2] for x in r)}')
        r = held(e, 0.4, load=0.205); r += held(e, 0.4, load=0.215)
        check('  the load wandering a little: nothing', all(x[2] == 800.0 for x in r))
        r = held(e, 10.0, load=0.28)
        up_ = next((i for i, x in enumerate(r) if x[2] > 800.0 + 0.9 * (bite - 800.0)), 9999) * DT
        check(f'  the clutch bites (load +0.08): the target goes to {bite:g} within a second and stays', up_ < 1.0 and near(r[-1][2], bite, 0.5)
              and max(x[2] for x in r) <= bite + 0.5, f'{up_:.2f} s, {r[-1][2]}')
        r = held(e, 3.0, load=0.24); check('  the bite easing off a little (load +0.04): it holds', near(r[-1][2], bite, 0.5), f'{r[-1][2]}')
        r = held(e, 3.0); check('  the clutch pushed down again (free load): back to the factory target', r[-1][2] == 800.0, f'{r[-1][2]}')
        r = held(e, 3.0); check('    and it stays there', all(x[2] == 800.0 for x in r))
        for what, kw in (('clutch up', dict(clutch=0)), (f'over {BITE_V:g} km/h', dict(speed=12.0)), ('pedal', dict(pedal=5.0))):
            e = Emu(rom, A); e.idle_step = 20.0; held(e); held(e, 2.0, load=0.28); r = held(e, 2.0, load=0.28, **kw)
            check(f'  biting, then {what}: back to the factory target', r[-1][2] == 800.0, f'{r[-1][2]}')
        e = Emu(rom, A); e.idle_step = 20.0; held(e, brake=1); r = held(e, 2.0, load=0.28, brake=1)
        check('  biting with the brake on (a hill start): held too', near(r[-1][2], bite, 0.5), f'{r[-1][2]}')
        e = Emu(rom, A); e.idle_step = 20.0; r = []
        for i in range(40): r += held(e, 0.5, load=0.20 + 0.03 * i / 40)
        check('  the free load creeping up slowly (warming, ghost cam): learned, nothing', all(x[2] == 800.0 for x in r), f'{max(x[2] for x in r)}')
        # the A/C: its compressor's load comes and goes with the clutch down; that is no bite (request + cycling switch flags)
        e = Emu(rom, A); e.idle_step = 20.0; held(e, ac=(0, 0)); r = []
        for _ in range(3):
            r += held(e, 4.0, load=0.27, ac=(1, 1)); r += held(e, 4.0, load=0.20, ac=(1, 0))      # the compressor cycling
        r += held(e, 4.0, load=0.20, ac=(0, 0)); r += held(e, 4.0, load=0.26, ac=(1, 1))
        check('  the A/C switched on and off, its compressor cycling (load +0.06/0.07): nothing', all(x[2] == 800.0 for x in r),
              f'{max(x[2] for x in r)}')
        r = held(e, 3.0, load=0.34, ac=(1, 1))
        check('  the clutch bites with the A/C running: held', near(r[-1][2], bite, 0.5), f'{r[-1][2]}')
        r = held(e, 3.0, load=0.40, ac=(1, 0)); check('    the compressor cycling while biting: still held', near(r[-1][2], bite, 0.5), f'{r[-1][2]}')
        r = held(e, 4.0, load=0.20, ac=(1, 0)); check('    clutch down again: back to the factory target', r[-1][2] == 800.0, f'{r[-1][2]}')
        e = Emu(rom, A); e.idle_step = 20.0; held(e, ac=(0, 0)); r = held(e, 0.4, load=0.26, ac=(0, 1)) + held(e, 4.0, load=0.27, ac=(1, 1))
        check('  the A/C switch a moment before its relay, the load up at once: nothing', all(x[2] == 800.0 for x in r), f'{max(x[2] for x in r)}')
        free = lambda what, r: check(f'  the free load higher than last time, {what}: learned, nothing', all(x[2] == 800.0 for x in r), f'{max(x[2] for x in r)}')
        e = Emu(rom, A); e.idle_step = 20.0; held(e); e.secs(5.0, clutch=0, load=0.26); free('from while the clutch was up', held(e, 10.0, load=0.26))
        e = Emu(rom, A); e.idle_step = 20.0; held(e); e.secs(1.0, clutch=1, rpm=0.0, load=0.9); free('after a new start', held(e, 10.0, rpm=800.0, load=0.26))
        e = Emu(rom, A); e.idle_step = 20.0; held(e); e.secs(3.0, clutch=0, speed=30.0, load=0.26); e.secs(2.0, clutch=1, speed=15.0)
        free('rolling to a stop', held(e, 5.0, load=0.26, speed=6.0) + held(e, 5.0, load=0.26, speed=0.0))
        e = Emu(rom, A); e.idle_step = 20.0; held(e); e.secs(2.0, clutch=0); held(e, 0.8); r = held(e, 2.0, load=0.28)
        check('  the clutch bites 0.8 s after it went down: held', near(r[-1][2], bite, 0.5), f'{r[-1][2]}')
        e = Emu(rom, A); e.idle_step = 20.0; held(e); r = held(e, 3.0, load=0.28, ac=(1, 1))
        check('  (known: a bite in the very moment the A/C switches is taken as the A/C\'s load; the anti-stall catch stays)', r[-1][2] == 800.0)
        e = Emu(rom, A); e.inputs(idlt=1400.0); e.idle_out = 1400.0; held(e); r = held(e, 3.0, load=0.28)
        check('  cold (factory target 1400 over it): left as it is', r[-1][2] == 1400.0, f'{r[-1][2]}')
        e = going(); held(e); r = held(e, 3.0, load=0.28); check('  with ghost cam on: the larger of the two', near(r[-1][2], max(bite, 800.0 + v['RAISE']), 0.5), f'{r[-1][2]}')
        e = Emu(rom, A); e.f(N.TBL['BITE'], 0.0); held(e); r = held(e, 2.0, load=0.28); check('  BITE 0: off', r[-1][2] == 800.0)
        for bad in (float('nan'), 1e30, -1e30):
            e = Emu(rom, A); held(e); held(e, 1.0, load=0.28)
            for o in (44, 52, 56, 60): e.f(S + o, bad)
            r = held(e, 0.5, load=0.28)
            check(f'  {bad} in its memory: nothing wild', all(800.0 <= x[2] <= bite + 0.5 for x in r), f'{min(x[2] for x in r)} {max(x[2] for x in r)}')
    e = going(); e.clock(1000.0); r = e.secs(0.01)
    check('a long gap: one 0.2 s step at most', near(r[0][0], cam3, 0.01) and 0.0 <= e.rf(S + 16) < 1.0)
    check('other PIDs go on to the OBD live data patch', Emu(rom, A).request(bytes([1, 0x0C, 0x6F, 0xDA, 0xDD])) == b'\x41')
    e = Emu(rom, A); e.vct(0.01, x=812.5, y=0.1875)
    check('the factory lookup gets its descriptor and inputs as they were', e.got == (N.VCT_DESC, 812.5, 0.1875), f'{e.got}')
    c = bytearray(rom); remove(c, A)
    check('removal puts every pointer back', u32(c, N.VCT_LIT) == N.VCT_FN and u32(c, N.IDLE_LIT) == N.IDLE_FN
          and u32(c, u32(rom, N.AT_SP)) == u32(rom, N.PREV_SP) and all(b == 0xFF for b in c[N.AREA:N.AREA_END]) and not installed(c, A))
    return out


def selftest_result(rom, A=None):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]), as the other add-ons give it. Run before every save."""
    try:
        fails = [f'FAIL  {what}' for ok, what in selftest(rom, A) if not ok]
    except Exception as ex:
        import traceback
        fails = [f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})']
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- client (apps)
def decode(b):
    b = bytes(b)
    if len(b) < 4 or b[1] & 0xC0 != 0x40: raise ValueError(f'ghost cam status: {b.hex(" ")}')
    return {'blend': b[0], 'on': bool(b[1] & 1), 'idling': bool(b[1] & 2), 'shiftctl': bool(b[1] & 4), 'chop': b[2],
            'spark': b[3] - 128}


class Client:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload, quiet=False):
        """-> status after the request, or None: not in the file on this ECU. quiet: first 6 ms with nothing sent, so a
        status poll just before (its DB arms for 5 ms) can't add to the command's count"""
        import time
        def go():
            if quiet: time.sleep(0.006)
            return self.req(payload)
        if self.lock is None: r = go()
        else:
            with self.lock: r = go()
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (ghost cam)')
        if r[0] == 0x7F: return None
        i = r.rfind(bytes([payload[-1]]), 1)
        if i < 1 or len(r) < i + 5: return None
        return decode(r[i + 1:i + 5])

    def _send(self, payload):
        """a command. The answer can get lost on the link: ask once more (it names the whole state, so twice does no harm)"""
        try: return self._do(payload, quiet=True)
        except ValueError: return self._do(payload, quiet=True)

    def status(self): return self._do(bytes([1, PID_ST]))

    def set(self, on, chop=None):
        """on at chop 1-5 (None: the chop it has), or off"""
        if on:
            if chop is None:
                s = self.status()
                if s is None: raise ValueError('ghost cam is not in the file on this ECU')
                chop = s['chop'] if 1 <= s['chop'] <= NLEV else 3
            if chop not in range(1, NLEV + 1): raise ValueError(f'chop must be 1-5 (got {chop})')
            s = self._send(bytes([1] + [PID_ST] * chop + [PID_CMD]))
        else:
            s = self._send(bytes([1, PID_CMD, PID_CMD]))
        if s is None: raise ValueError('ghost cam is not in the file on this ECU')
        if s['on'] != bool(on) or (on and s['chop'] != chop): raise ValueError('the ECU did not take the change. Try again.')
        return s


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    if not s['on']: return f'Off (chop {s["chop"]} when switched on)'
    if s['idling']: return f'ON, chop {s["chop"]}: lumpy idle now ({s["blend"]} %)'
    return f'ON, chop {s["chop"]}: waiting for a standstill idle' + (f' (easing out, {s["blend"]} %)' if s['blend'] else '')


# ---------------------------------------------------------------- the settings form (both apps)
FORM_KEYS = [f'{p}{i}' for i in range(1, NLEV + 1) for p in 'CSH'] + ['RAISE', 'START', 'BITE']


def form_of(v):
    """read_tables() (or None) -> flat form values: C1 S1 H1 ... C5 S5 H5, RAISE, START"""
    v = v or check({})
    f = {'RAISE': round(v['RAISE'], 3), 'START': int(v['START']), 'BITE': round(v.get('BITE', DEFAULTS['BITE']))}
    for i, t in enumerate(v['levels']):
        f[f'C{i + 1}'], f[f'S{i + 1}'], f[f'H{i + 1}'] = (round(x, 3) for x in t)
    return f


def check_form(d):
    """flat form values -> install() settings; ValueError with the reason if one is wrong"""
    def num(k, what):
        try: return float(str(d[k]).replace(',', '.'))
        except (KeyError, ValueError): raise ValueError(f'Ghost cam: {what} must be a number')
    lv = [tuple(num(f'{p}{i}', f'chop {i} {PNAMES[j]}') for j, p in enumerate('CSH')) for i in range(1, NLEV + 1)]
    out = {'levels': lv, 'RAISE': num('RAISE', NAMES['RAISE']), 'START': num('START', NAMES['START'])}
    if 'BITE' in d: out['BITE'] = num('BITE', NAMES['BITE'])
    return check(out)


# ---------------------------------------------------------------- NC Patcher (core wrap, Patch tab, Live switches card)
LOG = [(PID_ST, 'Ghost cam blend %', 4, 'x,16777216,/', 'num', 0, False)]
_CORE_ST = None
_HAVE = {'on': False}


def attach_core():
    """wrap core.patch / state / emulate. Attach after crankcut (outermost of all). st['want']: None = keep what the
    file has, dict = these settings, False = take it out"""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = read_tables(rom) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False and supported(A):
            try:
                notes += install(rom, A, want)
            except AssertionError as ex:
                notes.append(f'ghost cam not added: {ex}')
        elif had: notes.append('ghost cam removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['ghostcam'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['ghost cam'] = selftest_result(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    if not any(p == PID_ST for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels

        def probe_patch(pt):
            res = _probe(pt); _HAVE['on'] = False
            if res[0] is not None:
                try:
                    r = LG.ask(pt, bytes([0x01, PID_ST]))
                    _HAVE['on'] = bool(r) and r[0] == 0x41 and PID_ST in LG._parse_patch(r)
                except Exception:
                    pass
            return res

        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['on'] or c[1] != PID_ST]
        LG.probe_patch, LG.patch_channels = probe_patch, patch_channels
    except Exception:
        pass
    return st


class Card:
    """the Ghost cam card on the Live switches tab: On / Off, chop 1-5"""
    def __init__(self, live):
        self.live, self.app = live, live.app
        self.state, self.err, self.pick = None, None, None
        from tkinter import ttk
        make, sub = live.add_card('Ghost cam (lumpy idle)', button=False)
        self.b_off = make('Off', 6); self.b_off.config(command=lambda: self.press(False)); self.b_off.pack(side='right', padx=(live.T.px(4), 0))
        self.b_on = make('On', 6); self.b_on.config(command=lambda: self.press(True)); self.b_on.pack(side='right', padx=(live.T.px(4), 0))
        self.chops = [None] * NLEV                             # chop 1-5, left of On / Off
        for lv in range(NLEV, 0, -1):
            b = make(str(lv), 3); b.config(command=lambda lv=lv: self.press_chop(lv))
            b.pack(side='right', padx=(live.T.px(4) if lv < NLEV else live.T.px(16), 0)); self.chops[lv - 1] = b
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel', wraplength=live.T.px(760))
        self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = Client(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def _send(self, on, chop):
        pt = self.app.pt
        if not self.state or pt is None: return
        cl = Client(pt.request, getattr(self.app, 'lock', None))

        def done(st, err):
            if err: self.err = str(err)
            else: self.state, self.err = st, None
            self.show()
        self.app.work(lambda: cl.set(on, chop), done=done)

    def press(self, on):
        if not self.state: return
        self._send(on, (self.pick or self.state['chop']) if on else None)

    def press_chop(self, lv):
        """on: changes it now; off: the chop it switches on at"""
        if not self.state: return
        if self.state['on']: self._send(True, lv)
        else: self.pick = lv; self.show()

    def show(self):
        s = self.state if self.app.pt is not None else None
        self.live._paint(self.b_on, None if not s else 'on' if s['on'] else 'off', 'On')
        self.live._paint(self.b_off, None if not s else 'off' if s['on'] else 'on', 'Off')
        cur = None if not s else (s['chop'] if s['on'] else self.pick or s['chop'])
        for i, b in enumerate(self.chops):
            self.live._paint(b, None if not s else 'on' if cur == i + 1 else 'off', str(i + 1))
        self.text.config(text=status_text(s, self.err) if self.app.pt is not None else 'Not connected',
                         foreground=self.live.T.ERR if self.err else self.live.T.TEXT2)


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.ghostcam = Card(app.live)


HINT = ('A lumpy big-cam idle at a standstill: more intake cam advance, a slow spark swing and a little more idle. Switch it '
        'on and off, and change the chop, on the Live switches tab (it starts off). It eases out the moment you touch the '
        'pedal or move, and steps aside for the shift controller. Cam advance is capped at the factory cam table\'s highest '
        'value (25 deg). Bite-point idle (always on with this box, 0 = off): while the clutch bites (the engine load rises '
        'with the clutch switch still down), under 10 km/h and no pedal, the factory idle control holds this rpm, so the '
        'revs stay put at the bite point. With the clutch pushed right down it idles as normal, and the A/C coming on or its '
        'compressor cycling is not taken for a bite. It sets the '
        'shift controller\'s "Pulling away: revs go up by" to 0 so the two don\'t fight.')


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.gc_on = tk.BooleanVar(value=False)
    app.dep_rules = getattr(app, 'dep_rules', []) + [('gc_on', 'ghostcam', ('ob_on',))]      # patchrm greys it out without OBD live data
    app.gc_vars = {k: tk.StringVar(value=str(v)) for k, v in form_of(None).items()}
    fr = app.make_section('ghostcam', 'Ghost cam (lumpy idle, switched on the Live tab) and bite-point idle - needs OBD live data', app.gc_on).content
    ttk.Label(fr, text='Chop').grid(row=0, column=0, sticky='w', padx=4)
    for j, n in enumerate(PNAMES):
        lo, hi = LIMITS[('CAM', 'SWING', 'HZ')[j]]
        ttk.Label(fr, text=f'{n}  {lo:g}-{hi:g}', style='Hint.TLabel').grid(row=0, column=1 + j, sticky='w', padx=4)
    for i in range(1, NLEV + 1):
        ttk.Label(fr, text=str(i)).grid(row=i, column=0, sticky='w', padx=4)
        for j, p in enumerate('CSH'):
            ttk.Entry(fr, textvariable=app.gc_vars[f'{p}{i}'], width=7).grid(row=i, column=1 + j, sticky='w', padx=4)
    for r, k in enumerate(('RAISE', 'START', 'BITE'), start=NLEV + 1):
        ttk.Label(fr, text=NAMES[k]).grid(row=r, column=0, columnspan=2, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.gc_vars[k], width=7).grid(row=r, column=2, sticky='w', padx=4)
        ttk.Label(fr, text=f'{LIMITS[k][0]:g} to {LIMITS[k][1]:g}', style='Hint.TLabel').grid(row=r, column=3, sticky='w', padx=4)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=760).grid(row=NLEV + 4, column=0, columnspan=4, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('ghostcam')
        for k, x in form_of(v).items(): app.gc_vars[k].set(f'{x:g}' if isinstance(x, float) else str(x))
        app.gc_on.set(bool(v))

    def save_patched():
        want = False
        if app.gc_on.get() and app.A and supported(app.A):
            try:
                want = check_form({k: var.get() for k, var in app.gc_vars.items()})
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
_descriptions.EXTRA['ghostcam'] = ('A lumpy, big-cam idle at a standstill: more intake cam advance, a slow spark swing and a '
                                   'little more idle. Switched on and off, and its chop (1-5) changed, on the Live tab.')


_core.PL.wrap(globals())
