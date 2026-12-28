"""Live tuning. Standalone: a tuning file with no other patches.

Three tables are tuned while the car runs (LFJ1EE addresses here, the others' in scripts/addrs.py), through RAM copies the ECU uses instead of flash:
  VCT Target                                     data 0xBADC4, descriptor 0x92DC0 (13 x 15)
  Spark Target | High Fuel Demand, Low-Det       data 0xCF3D4, descriptor 0x9408C (14 x 15)
  Fuel Target OL | APP Above WOT Threshold, Low Det   data 0xCD330, descriptor 0x93F1C (13 x 8), stored 100/lambda - 100

How:
  - TASK (in the pedal-copy task chain): after every power-up (flag at STATE not set) copy the three flash tables
    to RAM FFFF1800-1FF3, bump the epoch, then set the flag.
  - WRAP replaces the 3D-lookup routine literal (0x20DC) at the three call sites: when r4 is one of our descriptors and
    the flag is set, r4 -> our flash copy of that descriptor whose data pointer is the RAM table; it also records the
    lookup inputs fr4 / fr5 (the live cell). Until the copy is done the ECU reads flash as before.
  - SUP / DATA (the mode $01 handler's literals, as build_obdpid): private PIDs write / read / revert cells, with the
    limits checked here in the ECU. Values reset to the flashed tables at every power-up.
"""
import re, struct, zlib
from collections import namedtuple
from types import SimpleNamespace

import core as _core


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


AD = _load('scripts/addrs.py', 'addrs')
OB = _load('scripts/build_obdpid.py', 'build_obdpid')

Table = namedtuple('Table', 'name data desc lit rows cols ram fmt site')
NAMES = {'vct': 'VCT Target', 'spark': 'Spark Target | High Fuel Demand, Low-Det',
         'fuel': 'Fuel Target OL | APP Above WOT Threshold, Low Det'}
FMT = {'vct': 'deg', 'spark': 'deg', 'fuel': 'lambda'}
ORDER = ('vct', 'spark', 'fuel')              # table ids 0, 1, 2 on the wire
RAM1 = 0xFFFF2000
STATE = 0xFFFFAC40                            # +0 u16 flag 'LT' (cleared by the factory at power-up), more in Task 2


def supported(A):
    return AD.extra(A, 'tune') is not None


FLAG = 0x4C54                                 # 'LT' at STATE once the RAM copies are made (after each power-up)
VERSION = 1
LIM_KEYS = ('SPK_MIN', 'SPK_MAX', 'SPK_OVER', 'VCT_MIN', 'VCT_MAX', 'LAM_MIN', 'LAM_MAX')
LIM_DEFAULTS = {'SPK_MIN': -10.0, 'SPK_MAX': 50.0, 'SPK_OVER': 8.0, 'VCT_MIN': 0.0, 'VCT_MAX': 25.0,
                'LAM_MIN': 0.72, 'LAM_MAX': 0.95}
ARM_CALLS = 90                                # ~0.5 s at the pedal-copy task rate: a half-sent command is then dropped
PID_START, PID_CONT, PID_STATUS, PID_LIVE0 = 0xDF, 0xCE, 0xDD, 0xDA
NIBPID = [0xD0 + i for i in range(8)] + [0xB7 + i for i in range(8)]   # nibbles 0-15: PIDs no logger, dashboard or patch uses
CMD_LEN = {1: 8, 2: 4, 3: 2}                  # command nibbles (the command nibble included); then 2 checksum nibbles
RES = {0: 'ok', 1: 'outside the limits', 2: 'not a finite number', 3: 'bad table or cell',
       4: 'the ECU has not copied the tables yet', 5: 'checksum wrong (the command was garbled)'}
LIM_BOUNDS = {'SPK_MIN': (-20.0, 20.0), 'SPK_MAX': (0.0, 55.0), 'SPK_OVER': (0.0, 10.0), 'VCT_MIN': (0.0, 30.0),
              'VCT_MAX': (0.0, 30.0), 'LAM_MIN': (0.6, 1.0), 'LAM_MAX': (0.6, 1.05)}
KIND = {'spark': 0, 'vct': 1, 'fuel': 2}
COLSCALE = {'vct': 1000.0, 'spark': 1000.0, 'fuel': 100.0}
EPOCH = 0xFFFF1FF4                            # u8, after the tables: NOT cleared at power-up, so it changes each start
SIG = STATE + 0x10                            # u32 'LT' + file id + version: set when the RAM copies are made for THIS file
INPUTS = STATE + 0x18                         # 3 x (f32 fr4, f32 fr5): the last lookup inputs per table


def _where(A):
    x = AD.extra(A, 'tune'); a, ram = x['area'], x['ram']
    N = SimpleNamespace(LOOKUP=x['lookup'], RAM0=ram, AREA=a, AREA_END=a + 0xC00, TABLES={})
    for k in ORDER:
        data, desc, lit, rows, cols, site = x[k]
        N.TABLES[k] = Table(NAMES[k], data, desc, lit, rows, cols, ram, FMT[k], site); ram += 4 * rows * cols
    assert ram <= EPOCH
    N.PREV_TASK, N.ORIG_SUP, N.ORIG_DATA = a, a + 4, a + 8      # what the hooked literals held
    N.FILEID, N.VER = a + 0x0C, a + 0x0D
    N.LIM = a + 0x10                    # 7 x f32: spark min, max, over-flash; VCT min, max; lambda min, max
    N.PREV_TASK2 = a + 0x2C             # two-path throttle software: the second task list's pedal routine
    N.NEWDESC = a + 0x30                # 3 x 20-byte descriptors (data -> RAM)
    N.DLIST = a + 0x70                  # 3 x (original descriptor, new descriptor, inputs RAM)
    N.TLIST = a + 0x98                  # 3 x (flash data, RAM copy, words) + 0
    N.TINFO = a + 0xC0                  # 3 x (RAM copy, flash data, cells, kind 0 spark / 1 VCT / 2 lambda)
    N.CSCALE = a + 0xF0                 # 3 x f32: live-cell column input scale (load x1000, TP x100)
    N.CONST = a + 0x100                 # f32 100, 10000, 0.5
    N.CODE = a + 0x110
    return N


where = AD.by_extra('tune', _where)     # this calibration's addresses (scripts/addrs.py)

f32 = lambda r, a: struct.unpack_from('>f', r, a)[0]
u32 = lambda r, a: struct.unpack_from('>I', r, a)[0]

SRC = r'''
TASK:                           ; in the pedal-copy task chain: our part first, then on to what was there (tail jump)
    li    r2,STATE
    mov.l @(16,r2),r0
    li    r1,SIGV
    cmp/eq r1,r0
    bt    TARM
    li    r2,TLIST              ; power-up: copy every flash table into its RAM copy
TL: mov.l @r2+,r1               ; flash data (0 = end)
    tst   r1,r1
    bt    TDONE
    mov.l @r2+,r3               ; RAM copy
    mov.l @r2+,r0               ; words
TC: mov.l @r1+,r4
    mov.l r4,@r3
    add   #4,r3
    dt    r0
    bf    TC
    bra   TL
    nop
TDONE:
    li    r1,EPOCH
    mov.b @r1,r0
    add   #1,r0
    mov.b r0,@r1                ; epoch + 1: the app sees the ECU started again
    li    r2,STATE
    mov   #0,r0
    mov.b r0,@(3,r2)
    mov.b r0,@(4,r2)
    mov.b r0,@(5,r2)
    li    r0,SIGV
    mov.l r0,@(16,r2)           ; signature last (32 bits, with this file's id): only now may the lookups use RAM
    bra   TNEXT
    nop
TARM:                           ; arm timer: counts down every call; at 0 a half-sent command is dropped
    mov.b @(3,r2),r0
    extu.b r0,r0
    tst   r0,r0
    bt    TNEXT
    add   #-1,r0
    mov.b r0,@(3,r2)
    tst   r0,r0
    bf    TNEXT
    mov.b r0,@(4,r2)
TNEXT:
    li    r1,PREV_TASK
    mov.l @r1,r1
    jmp   @r1
    nop

WRAP:                           ; in place of the 3D lookup at our three call sites: r4 = descriptor, fr4 / fr5 = inputs
    li    r1,STATE
    mov.l @(16,r1),r0
    li    r2,SIGV
    cmp/eq r2,r0
    bf    WGO                   ; RAM not copied yet: the flash table, as the factory would
    li    r2,DLIST
    mov   #3,r3
W1: mov.l @r2+,r0
    cmp/eq r4,r0
    bt    WHIT
    add   #8,r2
    dt    r3
    bf    W1
    bra   WGO
    nop
WHIT:
    mov.l @r2+,r4               ; our descriptor: same axes, data in RAM
    mov.l @r2,r1
    .word 0xF14A                ; fmov.s fr4,@r1   (the live cell's inputs)
    add   #4,r1
    .word 0xF15A                ; fmov.s fr5,@r1
WGO:
    li    r0,LOOKUP
    jmp   @r0
    nop
    .pool

; ======================================================= mode $01: SUP(r4 = 1, r5 = pid) -> r0 = 0 answers it
SUP:
    mov   r5,r0
    exts.b r0,r0
    cmp/eq #-33,r0              ; DF start
    bt    SYES
    cmp/eq #-35,r0              ; DD status
    bt    SYES
    mov   #-38,r1               ; DA-DC live cell
    cmp/ge r1,r0
    bf    SNIB
    mov   #-36,r1
    cmp/ge r0,r1
    bt    SYES
SNIB:
    li    r2,STATE
    mov   r0,r3
    mov.b @(3,r2),r0
    tst   r0,r0
    bt    SORIG                 ; not armed: every other PID is the factory's
    mov   r3,r0
    cmp/eq #-50,r0              ; CE continue (only while armed)
    bt    SYES
    mov   #-48,r1               ; D0-D7: nibbles 0-7
    cmp/ge r1,r0
    bf    SNB
    mov   #-41,r1
    cmp/ge r0,r1
    bt    SYES
SNB:
    mov   #-73,r1               ; B7-BE: nibbles 8-15
    cmp/ge r1,r0
    bf    SDIS
    mov   #-66,r1
    cmp/ge r0,r1
    bt    SYES
SDIS:
    mov   #0,r0                 ; armed but another PID: disarm, drop the half command
    mov.b r0,@(3,r2)
    mov.b r0,@(4,r2)
SORIG:
    li    r1,ORIG_SUP
    mov.l @r1,r1
    jmp   @r1
    nop
SYES:
    rts
    mov   #0,r0

; ======================================================= DATA(r4 = pid, r5 = buffer) -> r0 = bytes written
DATA:
    mov   r4,r0
    exts.b r0,r0
    cmp/eq #-33,r0
    bt    DSTART
    cmp/eq #-35,r0
    bt    DSTAT
    mov   #-38,r1
    cmp/ge r1,r0
    bf    DNIB
    mov   #-36,r1
    cmp/ge r0,r1
    bt    DLIVE
DNIB:
    li    r2,STATE
    mov   r0,r3
    mov.b @(3,r2),r0
    tst   r0,r0
    bt    DORIG
    mov   r3,r0
    cmp/eq #-50,r0
    bt    DCONT
    mov   #-48,r1
    cmp/ge r1,r0
    bf    DNB
    mov   #-41,r1
    cmp/ge r0,r1
    bf    DNB
    mov   r3,r1
    add   #48,r1                ; nibble 0-7
    bra   DNIBL
    nop
DNB:
    mov   #-73,r1
    cmp/ge r1,r0
    bf    DORIG
    mov   #-66,r1
    cmp/ge r0,r1
    bf    DORIG
    mov   r3,r1
    add   #81,r1                ; nibble 8-15
    bra   DNIBL
    nop
DORIG:
    li    r1,ORIG_DATA
    mov.l @r1,r1
    jmp   @r1
    nop

DSTART:                         ; DF: a new command starts: anything half-sent is dropped; armed for ARM_CALLS task calls
    li    r2,STATE
    mov   #ARMC,r0
    mov.b r0,@(3,r2)
    mov   #0,r0
    mov.b r0,@(4,r2)
    mov.b r0,@(6,r2)
    mov.b r0,@(12,r2)
    mov.b r0,@(13,r2)
    mov.l r0,@(8,r2)
    mov.b r0,@r5
    rts
    mov   #1,r0

DCONT:                          ; CE: the same command goes on (pairs framing); answers the nibbles collected so far
    li    r2,STATE
    mov   #ARMC,r0
    mov.b r0,@(3,r2)
    mov.b @(4,r2),r0
    mov.b r0,@r5
    rts
    mov   #1,r0

DSTAT:                          ; DD: valid, epoch, tables changed (bits), file id
    li    r2,STATE
    mov.l @(16,r2),r0
    li    r1,SIGV
    cmp/eq r1,r0
    movt  r0
    mov.b r0,@r5
    li    r1,EPOCH
    mov.b @r1,r0
    mov.b r0,@(1,r5)
    mov.b @(5,r2),r0
    mov.b r0,@(2,r5)
    li    r1,FILEID
    mov.b @r1,r0
    mov.b r0,@(3,r5)
    rts
    mov   #4,r0

DLIVE:                          ; DA-DC: the last lookup inputs of that table: row (rpm) u16, column x scale u16
    add   #38,r0
    mov   r0,r6
    shll2 r0
    shll  r0
    li    r1,INPUTS
    add   r0,r1
    .word 0xF018                ; fmov.s @r1,fr0
    .word 0xF03D                ; ftrc fr0,fpul
    .word 0x005A                ; sts fpul,r0
    mov   r0,r3
    shlr8 r0
    mov.b r0,@r5
    mov   r3,r0
    mov.b r0,@(1,r5)
    add   #4,r1
    .word 0xF018                ; fmov.s @r1,fr0
    li    r2,CSCALE
    mov   r6,r0
    shll2 r0
    add   r0,r2
    .word 0xF128                ; fmov.s @r2,fr1
    .word 0xF012                ; fmul fr1,fr0
    .word 0xF03D
    .word 0x005A
    mov   r0,r3
    shlr8 r0
    mov.b r0,@(2,r5)
    mov   r3,r0
    mov.b r0,@(3,r5)
    rts
    mov   #4,r0

.pool

DNIBL:                          ; a nibble (r1 = 0-15)
    sts.l pr,@-r15
    li    r2,STATE
    mov   #ARMC,r0
    mov.b r0,@(3,r2)
    mov.b @(4,r2),r0
    add   #1,r0
    mov.b r0,@(4,r2)
    extu.b r0,r6                ; r6 = nibbles so far
    mov   r6,r0
    cmp/eq #1,r0
    bf    DN2
    mov   r1,r0
    mov.b r0,@(6,r2)            ; the first nibble is the command
DN2:
    mov.b @(6,r2),r0
    extu.b r0,r0
    mov   #8,r7
    cmp/eq #1,r0
    bt    DN3
    mov   #4,r7
    cmp/eq #2,r0
    bt    DN3
    mov   #2,r7
    cmp/eq #3,r0
    bt    DN3
    mov   #3,r7                 ; unknown command
    mov   #0,r3
    bra   DRES
    nop
DN3:                            ; r7 = command nibbles; 2 checksum nibbles follow
    cmp/hs r6,r7
    bf    DCS
    mov.l @(8,r2),r0            ; a command nibble: into the accumulator and the sum
    shll2 r0
    shll2 r0
    or    r1,r0
    mov.l r0,@(8,r2)
    mov.b @(12,r2),r0
    add   r1,r0
    mov.b r0,@(12,r2)
    bra   DPART
    nop
DCS:                            ; a checksum nibble
    mov.b @(13,r2),r0
    shll2 r0
    shll2 r0
    or    r1,r0
    mov.b r0,@(13,r2)
    mov   r7,r0
    add   #2,r0
    cmp/eq r6,r0
    bf    DPART
    mov.b @(13,r2),r0           ; complete: the checksum must match the sum of the command nibbles
    extu.b r0,r3
    mov.b @(12,r2),r0
    extu.b r0,r0
    cmp/eq r3,r0
    bt    DEXEC
    mov   #5,r7
    mov   #0,r3
    bra   DRES
    nop
DPART:
    mov   r6,r0                 ; not complete yet: answer the count
    mov.b r0,@r5
    lds.l @r15+,pr
    rts
    mov   #1,r0
    .pool

DEXEC:
    mov   #0,r3
    mov   #4,r7
    mov.l @(16,r2),r0
    li    r1,SIGV
    cmp/eq r1,r0
    bf    DRES                  ; tables not copied yet
    mov.b @(6,r2),r0
    cmp/eq #1,r0
    bt    DWRITE
    cmp/eq #2,r0
    bt    DREAD
    bra   DREVERT
    nop

DWRITE:                         ; c t i i v v v v
    mov.l @(8,r2),r0
    extu.w r0,r3                ; wire value
    shlr16 r0
    extu.b r0,r6                ; cell index
    shlr8 r0
    and   #15,r0
    mov   r0,r1                 ; table
    mov   r1,r0
    mov.b r0,@(7,r2)
    bsr   CELL
    nop
    bf    DBAD
    mov.l @(12,r1),r0           ; kind
    mov   r0,r6
    mov   r3,r0
    exts.w r0,r0
    .word 0x405A                ; lds r0,fpul
    .word 0xF12D                ; float fpul,fr1   (wire value)
    li    r0,CONST
    mov   r6,r0
    cmp/eq #2,r0
    bt    DWLAM
    li    r0,CONST
    .word 0xF208                ; fmov.s @r0,fr2   (100)
    .word 0xF123                ; fdiv fr2,fr1     (degrees)
    li    r0,LIM
    mov   r6,r7
    mov   r7,r0
    cmp/eq #1,r0
    bt    DWVCT
    li    r0,LIM                ; spark: min, max, and at most SPK_OVER above the flash cell
    .word 0xF208                ; fr2 = SPK_MIN
    .word 0xF215                ; fcmp/gt fr1,fr2  (min > v)
    bt    DLIM
    add   #4,r0
    .word 0xF208                ; fr2 = SPK_MAX
    .word 0xF125                ; fcmp/gt fr2,fr1  (v > max)
    bt    DLIM
    add   #4,r0
    .word 0xF208                ; fr2 = SPK_OVER
    mov.l @r1,r0                ; RAM base
    mov   r4,r6
    sub   r0,r6
    mov.l @(4,r1),r0            ; flash base
    add   r0,r6
    .word 0xF368                ; fmov.s @r6,fr3   (flash cell)
    .word 0xF230                ; fadd fr3,fr2
    .word 0xF125                ; v > flash + over
    bt    DLIM
    bra   DWSTORE
    nop
DWVCT:
    li    r0,LIM + 12
    .word 0xF208                ; VCT_MIN
    .word 0xF215
    bt    DLIM
    add   #4,r0
    .word 0xF208                ; VCT_MAX
    .word 0xF125
    bt    DLIM
    bra   DWSTORE
    nop
DWLAM:                          ; lambda = wire / 10000; stored = 100 / lambda - 100
    li    r0,CONST + 4
    .word 0xF208                ; fr2 = 10000
    .word 0xF123                ; fr1 = lambda
    li    r0,LIM + 20
    .word 0xF208                ; LAM_MIN
    .word 0xF215
    bt    DLIM
    add   #4,r0
    .word 0xF208                ; LAM_MAX
    .word 0xF125
    bt    DLIM
    li    r0,CONST + 8
    .word 0xF208                ; fr2 = 0.5: never divide by a lambda this small (or zero), whatever the limits say
    .word 0xF125                ; fcmp/gt fr2,fr1  (lambda > 0.5)
    bf    DNAN
    li    r0,CONST
    .word 0xF208                ; fr2 = 100
    .word 0xF308                ; fr3 = 100
    .word 0xF213                ; fdiv fr1,fr2     (100 / lambda)
    .word 0xF231                ; fsub fr3,fr2
    .word 0xF22C                ; fmov fr2,fr2
    .word 0xF12C                ; fmov fr2,fr1     (store fr1 below)
DWSTORE:                        ; finite and sane: -1e6 < v < 1e6 (NaN and inf fail both)
    li    r0,CONST + 12
    .word 0xF208                ; fr2 = 1e6
    .word 0xF215                ; fcmp/gt fr1,fr2  (1e6 > v)
    bf    DNAN
    .word 0xF24D                ; fneg fr2
    .word 0xF125                ; fcmp/gt fr2,fr1  (v > -1e6)
    bf    DNAN
    .word 0xF41A                ; fmov.s fr1,@r4   (one 32-bit store: a lookup never sees half a value)
    mov.b @(7,r2),r0
    mov   r0,r1
    mov   #1,r0
    tst   r1,r1
    bt    DWD
DWS:
    shll  r0
    dt    r1
    bf    DWS
DWD:
    mov   r0,r1
    mov.b @(5,r2),r0
    or    r1,r0
    mov.b r0,@(5,r2)            ; that table now differs from flash
    mov   #0,r7
    bra   DRES
    nop
DLIM:
    mov   #1,r7
    bra   DRES
    nop
DNAN:
    mov   #2,r7
    bra   DRES
    nop
DBAD:
    mov   #3,r7
    mov   #0,r3
    bra   DRES
    nop

    .pool
DREAD:                          ; c t i i
    mov.l @(8,r2),r0
    extu.b r0,r6
    shlr8 r0
    and   #15,r0
    mov   r0,r1
    bsr   CELL
    nop
    bf    DBAD
    mov.l @(12,r1),r0
    .word 0xF148                ; fmov.s @r4,fr1
    cmp/eq #2,r0
    bt    DRLAM
    li    r0,CONST
    .word 0xF208                ; fr2 = 100
    .word 0xF122                ; fmul fr2,fr1
    bra   DRRND
    nop
DRLAM:
    li    r0,CONST
    .word 0xF208                ; fr2 = 100
    .word 0xF120                ; fr1 = stored + 100
    .word 0xF38D                ; fldi0 fr3
    .word 0xF135                ; fcmp/gt fr3,fr1  (stored + 100 > 0, else no divide)
    bf    DNAN
    .word 0xF308                ; fr3 = 100
    .word 0xF313                ; fr3 = 100 / (stored + 100)  (lambda)
    add   #4,r0
    .word 0xF208                ; fr2 = 10000
    .word 0xF322                ; fr3 *= 10000
    .word 0xF13C                ; fmov fr3,fr1
DRRND:                          ; round half away from zero, then to an int
    li    r0,CONST + 8
    .word 0xF208                ; fr2 = 0.5
    .word 0xF38D                ; fldi0 fr3
    .word 0xF135                ; fcmp/gt fr3,fr1  (v > 0)
    bt    DRP
    .word 0xF24D                ; fneg fr2
DRP:
    .word 0xF120                ; fadd fr2,fr1
    .word 0xF13D                ; ftrc fr1,fpul
    .word 0x035A                ; sts fpul,r3
    mov   #0,r7
    bra   DRES
    nop

DREVERT:                        ; c t   (t = 3: all)
    mov.l @(8,r2),r0
    and   #15,r0
    cmp/eq #3,r0
    bt    DRVALL
    mov   r0,r1
    mov   #0,r6
    bsr   CELL
    nop
    bf    DBAD
    bsr   COPYT
    nop
    mov.l @(8,r2),r0
    and   #15,r0
    mov   r0,r1
    mov   #1,r0
    tst   r1,r1
    bt    DRV2
DRV1:
    shll  r0
    dt    r1
    bf    DRV1
DRV2:
    not   r0,r1
    mov.b @(5,r2),r0
    and   r1,r0
    mov.b r0,@(5,r2)
    bra   DROK
    nop
DRVALL:
    mov   #0,r1
    mov   #0,r6
    bsr   CELL
    nop
    bsr   COPYT
    nop
    mov   #1,r1
    mov   #0,r6
    bsr   CELL
    nop
    bsr   COPYT
    nop
    mov   #2,r1
    mov   #0,r6
    bsr   CELL
    nop
    bsr   COPYT
    nop
    mov   #0,r0
    mov.b r0,@(5,r2)
DROK:
    mov   #0,r7
    mov   #0,r3

DRES:                           ; answer: result, epoch, value (u16); the command is done: disarm
    mov   #0,r0
    mov.b r0,@(3,r2)
    mov.b r0,@(4,r2)
    mov.l r0,@(8,r2)
    mov   r7,r0
    mov.b r0,@r5
    li    r1,EPOCH
    mov.b @r1,r0
    mov.b r0,@(1,r5)
    mov   r3,r0
    shlr8 r0
    mov.b r0,@(2,r5)
    mov   r3,r0
    mov.b r0,@(3,r5)
    lds.l @r15+,pr
    rts
    mov   #4,r0

CELL:                           ; r1 = table, r6 = cell -> T = valid; r1 = TINFO entry, r4 = RAM cell. Uses r0
    mov   #3,r0
    cmp/hs r0,r1
    bt    CBAD
    li    r4,TINFO
    mov   r1,r0
    shll2 r0
    shll2 r0
    add   r0,r4
    mov   r4,r1
    mov.l @(8,r1),r0
    cmp/hs r0,r6
    bt    CBAD
    mov   r6,r0
    shll2 r0
    mov.l @r1,r4
    add   r0,r4
    rts
    sett
CBAD:
    rts
    clrt

COPYT:                          ; r1 = TINFO entry: flash -> RAM for the whole table. Uses r0, r4, r6
    mov.l @(4,r1),r4
    mov.l @r1,r6
    mov.l @(8,r1),r0
CP1:
    mov.l r0,@-r15
    mov.l @r4+,r0
    mov.l r0,@r6
    add   #4,r6
    mov.l @r15+,r0
    dt    r0
    bf    CP1
    rts
    nop
    .pool
'''


def _syms(N, sigv=0):
    return dict({k: getattr(N, k) for k in ('ORIG_SUP', 'ORIG_DATA', 'FILEID', 'CSCALE', 'CONST', 'LIM', 'TINFO', 'TLIST', 'DLIST', 'PREV_TASK', 'PREV_TASK2', 'LOOKUP')},
                STATE=STATE, FLAG=FLAG, SIGV=sigv, EPOCH=EPOCH, ARMC=ARM_CALLS, INPUTS=INPUTS)


def _task2():
    """TASK again for the second task list of two-path throttle software: it goes on to that list's own pedal routine"""
    t = SRC[SRC.index('TASK:'):SRC.index('WRAP:')].replace('PREV_TASK', 'PREV_TASK2')
    return re.sub(r'\b(TASK|TL|TC|TDONE|TARM|TNEXT)\b', r'\1_2', t) + '    .pool\n'


FAR = ('DRES', 'DLIM', 'DNAN', 'DBAD', 'DEXEC', 'DREAD', 'DWRITE', 'DNIBL', 'DSTART', 'DSTAT', 'DLIVE', 'DORIG', 'DWLAM', 'DWVCT', 'DWSTORE')   # always taken long


def _far(src):
    """bt/bf to a far exit -> the inverse branch over a bra (bt/bf reach only +-256 bytes)"""
    out, k = [], 0
    for line in src.split('\n'):
        w = line.split(';')[0].split()
        if len(w) == 2 and w[0] in ('bt', 'bf') and w[1] in FAR:
            k += 1; inv = 'bf' if w[0] == 'bt' else 'bt'
            out += [f'    {inv}    _F{k}', f'    bra   {w[1]}', '    nop', f'_F{k}:']
        else:
            out.append(line)
    return '\n'.join(out)


def sig_value(fid):
    return 0x4C540000 | (fid & 0xFF) << 8 | VERSION


def assemble(A, fid=0):
    import sh2text
    N = where(A)
    code, labels = sh2text.assemble(_far(SRC + (_task2() if A.get('pedal_copy2') else '')), N.CODE, _syms(N, sig_value(fid)))
    assert N.CODE + len(code) <= N.AREA_END, hex(N.CODE + len(code))
    return code, labels


def _tasks(A):
    """[(literals, the factory's pedal routine there, our entry, where that routine's address is kept)]"""
    N = where(A)
    t = [(A.get('task_literals') or [], A['pedal_copy'], 'TASK', N.PREV_TASK)]
    return t + ([(A['task_literals2'], A['pedal_copy2'], 'TASK_2', N.PREV_TASK2)] if A.get('pedal_copy2') else [])


def _sites(rom, A):
    """the literals we take over -> what the factory has there"""
    s = {t.site: where(A).LOOKUP for t in where(A).TABLES.values()}
    for lits, was, _, _ in _tasks(A):
        for lit in lits: s[lit] = was
    return s


def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).TABLES['vct'].site) == assemble(A)[1]['WRAP']


def outdated(rom, A):
    """live tuning is in the file, put in by an earlier version that took other tables for some calibrations"""
    if not installed(rom, A): return False
    N = where(A)
    return any(u32(rom, N.DLIST + 12 * i) != N.TABLES[k].desc for i, k in enumerate(ORDER))


def _other_patches(rom, A):
    """why this isn't a clean file for live tuning, or None"""
    LY = _load('scripts/layout.py', 'layout')
    N, st = where(A), _core.state(bytes(rom), A)
    on = [k for k in ('igncut', 'revmatch', 'overrun', 'tc', 'rotidle', 'obdpid') if st.get(k)]
    if on: return 'it has ' + ', '.join(on)
    areas = list(LY.FLASH.values()) + [(0xFCB00, 0xFD800), (0xFDE00, 0xFE000)] + ([(0xFB000, 0xFB400)] if N.AREA == 0xFB400 else [])
    used = [f'0x{a:05X}' for a, e in areas if any(b != 0xFF for b in rom[a:e])]
    if used: return 'patch flash is in use at ' + ', '.join(used)
    for lit, want in _sites(rom, A).items():
        if u32(rom, lit) != want: return f'0x{lit:05X} is already changed by another patch'
    if any(b != 0xFF for b in rom[N.AREA:N.AREA_END]): return f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is in use (a test adapter or another patch)'
    if A.get('sched_lit') and u32(rom, A['sched_lit']) != A['sched']: return f'the per-firing pointer 0x{A["sched_lit"]:05X} is taken (a cut test adapter)'
    return None


def check_limits(lim):
    """finite, inside hard bounds, min below max: else ValueError"""
    for k, (lo, hi) in LIM_BOUNDS.items():
        v = float(lim[k])
        if not (v == v and lo <= v <= hi):
            raise ValueError(f'live tuning: {LIM_NAMES[k]} must be {lo:g} to {hi:g} (got {lim[k]})')
    for a, b in (('SPK_MIN', 'SPK_MAX'), ('VCT_MIN', 'VCT_MAX'), ('LAM_MIN', 'LAM_MAX')):
        if not float(lim[a]) < float(lim[b]): raise ValueError(f'live tuning: {LIM_NAMES[a]} must be below {LIM_NAMES[b]}')


def file_id(rom, A):
    """one byte that changes with the file (everything outside our area): the app checks the car runs this file"""
    N = where(A)
    return (zlib.crc32(bytes(rom[:N.AREA]) + bytes(rom[N.AREA_END:])) & 0xFF) or 1


def read_limits(rom, A=None):
    N = where(A or AD.bundled(rom))
    v = {k: f32(rom, N.LIM + 4 * i) for i, k in enumerate(LIM_KEYS)}
    return {k: (x if x == x else LIM_DEFAULTS[k]) for k, x in v.items()}


def install(rom, A=None, limits=None):
    A = A or AD.bundled(rom)
    if not supported(A): raise ValueError('live tuning is not available for this calibration')
    N = where(A)
    if any(b != 0xFF for b in rom[0xFC000:0xFC844]): raise ValueError('live tuning: this is a romdrop file - not supported')
    lim = dict(LIM_DEFAULTS)
    if installed(rom, A):
        lim.update(read_limits(rom, A)); remove(rom, A)
    why = _other_patches(rom, A)
    if why: raise ValueError(f'live tuning is a standalone tuning file: {why}. Use a clean copy of the file.')
    lim.update(limits or {})
    check_limits(lim)
    for k, t in N.TABLES.items():                        # the descriptors are what this code was written for
        rows, cols = struct.unpack_from('>HH', rom, t.desc)
        if (rows, cols) != (t.rows, t.cols) or u32(rom, t.desc + 12) != t.data or u32(rom, t.desc + 16) != 0 \
                or u32(rom, t.lit) != t.desc:
            raise ValueError(f'live tuning: the {t.name} descriptor at 0x{t.desc:05X} is not the expected one')
    code, L = assemble(A)
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    for lits, _, _, prev in _tasks(A): rom[prev:prev + 4] = struct.pack('>I', u32(rom, lits[0]))
    for i, k in enumerate(LIM_KEYS): rom[N.LIM + 4 * i:N.LIM + 4 * i + 4] = struct.pack('>f', float(lim[k]))
    for i, k in enumerate(ORDER):
        t = N.TABLES[k]; nd = N.NEWDESC + 20 * i
        rom[nd:nd + 20] = rom[t.desc:t.desc + 12] + struct.pack('>II', t.ram, 0)
        rom[N.DLIST + 12 * i:N.DLIST + 12 * i + 12] = struct.pack('>III', t.desc, nd, INPUTS + 8 * i)
        rom[N.TLIST + 12 * i:N.TLIST + 12 * i + 12] = struct.pack('>III', t.data, t.ram, t.rows * t.cols)
    rom[N.TLIST + 36:N.TLIST + 40] = bytes(4)
    for i, k in enumerate(ORDER):
        t = N.TABLES[k]
        rom[N.TINFO + 16 * i:N.TINFO + 16 * i + 16] = struct.pack('>IIII', t.ram, t.data, t.rows * t.cols, KIND[k])
        rom[N.CSCALE + 4 * i:N.CSCALE + 4 * i + 4] = struct.pack('>f', COLSCALE[k])
    rom[N.CONST:N.CONST + 16] = struct.pack('>4f', 100.0, 10000.0, 0.5, 1e6)
    sites = OB.find_sites(rom)
    if not sites: raise ValueError('live tuning: the mode $01 handler is not one NC Patcher knows')
    rom[N.ORIG_SUP:N.ORIG_SUP + 8] = struct.pack('>II', u32(rom, sites[0]), u32(rom, sites[1]))
    rom[N.CODE:N.CODE + len(code)] = code
    for lits, _, entry, _ in _tasks(A):
        for lit in lits: rom[lit:lit + 4] = struct.pack('>I', L[entry])
    for t in N.TABLES.values(): rom[t.site:t.site + 4] = struct.pack('>I', L['WRAP'])
    rom[sites[0]:sites[0] + 4] = struct.pack('>I', L['SUP']); rom[sites[1]:sites[1] + 4] = struct.pack('>I', L['DATA'])
    rom[N.VER] = VERSION
    rom[N.FILEID] = file_id(rom, A)
    code, L = assemble(A, rom[N.FILEID])                 # the power-up signature carries this file's id
    rom[N.CODE:N.CODE + len(code)] = code
    return [f'live tuning (standalone): VCT, spark (high load, low det), WOT fuel live from NC Patcher; '
            f'limits spark {lim["SPK_MIN"]:g}..{lim["SPK_MAX"]:g} deg (+{lim["SPK_OVER"]:g} over flash), '
            f'VCT {lim["VCT_MIN"]:g}..{lim["VCT_MAX"]:g}, lambda {lim["LAM_MIN"]:g}..{lim["LAM_MAX"]:g}']


def remove(rom, A=None):
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    for lits, _, _, prev in _tasks(A):
        for lit in lits: rom[lit:lit + 4] = rom[prev:prev + 4]
    for t in N.TABLES.values(): rom[t.site:t.site + 4] = struct.pack('>I', N.LOOKUP)
    if u32(rom, N.ORIG_SUP) != 0xFFFFFFFF:
        s = OB.find_sites(rom)
        if s:
            rom[s[0]:s[0] + 4] = rom[N.ORIG_SUP:N.ORIG_SUP + 4]; rom[s[1]:s[1] + 4] = rom[N.ORIG_DATA:N.ORIG_DATA + 4]
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True




# ---------------------------------------------------------------- emulator (tests, selftest, EmuEcu)
class Emu:
    """runs the installed code (and the factory 3D lookup) in the SH-2E emulator"""
    def __init__(self, rom, A):
        import livesw
        self.X = livesw._cpu()
        self.rom, self.A, self.N = self.X.Rom(rom), A, where(A)
        self.ram = bytearray(0x10000)
        self.L = assemble(A)[1]
        self.auto_task = True                            # one task call after each request

    def _run(self, a, stop_at=None, r=None, f=None, steps=400000):
        c = self.X(self.rom, self.ram); c.r[15] = 0xFFFFE000
        for k, v in (r or {}).items(): c.r[k] = v & 0xFFFFFFFF
        for k, v in (f or {}).items(): c.fr[k] = v
        c.PR = 0xDEAD0; c.stopped = c.run(a, (0xDEAD0, stop_at), steps) != 0xDEAD0
        return c

    def ram_write(self, a, b): self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + len(b)] = b
    def ram_read(self, a, n): return bytes(self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
    def ram_u16(self, a): return struct.unpack('>H', self.ram_read(a, 2))[0]

    def power_cycle(self):
        self.ram_write(STATE, bytes(0x30))              # the factory clears this area at power-up 

    def task(self, second=False):
        return self._run(self.L['TASK_2' if second else 'TASK'], stop_at=u32(self.rom, self.N.PREV_TASK2 if second else self.N.PREV_TASK))

    def pids(self, pids):
        """one mode $01 request as the ECU's handler runs it: for each PID SUP, then DATA. -> [(pid, reply bytes or
        None if the factory routine takes it)]. One task call after the request."""
        out, buf = [], 0xFFFFE100
        osup, odat = u32(self.rom, self.N.ORIG_SUP), u32(self.rom, self.N.ORIG_DATA)
        for p in pids:
            c = self._run(self.L['SUP'], stop_at=osup, r={4: 1, 5: p})
            if c.stopped: out.append((p, None)); continue
            c = self._run(self.L['DATA'], stop_at=odat, r={4: p, 5: buf})
            out.append((p, None) if c.stopped else (p, self.ram_read(buf, c.r[0])))
        if self.auto_task: self.task()
        return out

    def lookup(self, desc, in0, in1, wrap=True):
        c = self._run(self.L['WRAP'] if wrap else self.N.LOOKUP, r={4: desc}, f={4: in0, 5: in1})
        return c.fr[0]


def cell_index(k, r, c, A=AD.LFJ1EE):
    """the data index of row r (the fr4 input, RPM) and column c (fr5): the factory tables are column-major"""
    return c * where(A).TABLES[k].rows + r


# ---------------------------------------------------------------- host side: the client the app uses
class TuneError(Exception):
    pass


class LimitError(TuneError):
    pass


def command_pids(nibs):
    """[START, nibble PIDs..., 2 checksum nibble PIDs] for one command"""
    cs = sum(nibs) & 0xFF
    return [PID_START] + [NIBPID[n & 15] for n in list(nibs) + [cs >> 4, cs & 15]]


def wire(k, value):
    """real units -> the 16-bit value sent (deg x 100 signed, lambda x 10000)"""
    v = round(float(value) * (10000 if FMT[k] == 'lambda' else 100))
    if not -32768 <= v <= 65535: raise LimitError(f'{value:g} is outside the limits')
    return v & 0xFFFF


def unwire(k, w):
    if FMT[k] == 'lambda': return w / 10000
    return (w - 65536 if w & 0x8000 else w) / 100


def to_real(k, stored):
    """a table cell as stored -> real units (fuel is stored 100/lambda - 100)"""
    return 100.0 / (stored + 100.0) if FMT[k] == 'lambda' else stored


def from_real(k, value):
    return 100.0 / value - 100.0 if FMT[k] == 'lambda' else float(value)


class LiveTuneClient:
    """request_fn(payload) -> reply bytes (mode $01 over the app's link); lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock
        self.framing = 'multi'                 # up to 6 PIDs per request; 'pairs' = [START / CONT, n] per request
        self.epoch = None; self._sync = None
        self.wrote = set()                     # tables changed in the ECU by us since the last revert / send_all
        self.cells = {}                        # (table, index) -> the value we wrote there: the others are as flashed
        self.last = ''

    def restarted(self, st):
        """the ECU started again since we wrote (new epoch, or our changes are gone): it runs the flashed tables"""
        return (self._sync is not None and st['epoch'] != self._sync) or bool(self.wrote - st['dirty'])

    @property
    def synced(self):
        return self._sync is not None and self._sync == self.epoch

    def _ask(self, pids):
        """one request; the caller holds the link lock"""
        payload = bytes([0x01] + list(pids))
        try: r = self.req(payload)
        except Exception as e: raise TuneError(f'the connection to the car failed ({e})') from e
        self.last = f'{payload.hex(" ").upper()} -> {bytes(r).hex(" ").upper() if r else "no answer"}'
        return bytes(r or b'')

    @staticmethod
    def _parse(r, pids, lens):
        """'41 pid data pid data ...' -> [data] in request order, or None if a PID is missing / short"""
        if r[:1] != b'\x41': return None
        i, out = 1, []
        for p, n in zip(pids, lens):
            if i >= len(r) or r[i] != p or i + 1 + n > len(r): return None
            out.append(r[i + 1:i + 1 + n]); i += 1 + n
        return out

    def _locked(self, fn):
        if self.lock is None: return fn()
        with self.lock: return fn()            # the whole command: no other request can land in the middle

    def _run(self, nibs):
        return self._locked(lambda: self._run_unlocked(nibs))

    def _run_unlocked(self, nibs):
        """START + nibbles + checksum -> the 4 answer bytes (result, epoch, value hi, lo)"""
        seq = command_pids(nibs)
        lens = [1] * (len(seq) - 1) + [4]
        if self.framing == 'multi':
            ans = None
            for i in range(0, len(seq), 6):
                ch, ln = seq[i:i + 6], lens[i:i + 6]
                got = self._parse(self._ask(ch), ch, ln)
                if got is None or (i == 0 and got[0] != b'\x00'): break
                ans = got[-1]
            else:
                return ans
            self._ask([0x00])                  # a stray PID disarms: the half command is dropped
            self.framing = 'pairs'
        ans = None
        for k, p in enumerate(seq[1:]):
            head = PID_START if k == 0 else PID_CONT
            got = self._parse(self._ask([head, p]), [head, p], [1, lens[k + 1]])
            if got is None:
                self._ask([0x00]); raise TuneError(f'no answer from live tuning ({self.last})')
            ans = got[-1]
        return ans

    def _result(self, a):
        self.epoch = a[1]
        if a[0] == 1: raise LimitError(RES[1])
        if a[0]: raise TuneError(RES.get(a[0], f'error {a[0]}'))
        if len(a) != 4: raise TuneError(f'a garbled answer ({self.last})')
        return a[2] << 8 | a[3]

    def status(self):
        got = self._parse(self._locked(lambda: self._ask([PID_STATUS])), [PID_STATUS], [4])
        if got is None: raise TuneError(f'live tuning is not in this car\'s file ({self.last})')
        b = got[0]; self.epoch = b[1]
        return {'valid': bool(b[0]), 'epoch': b[1], 'dirty': {k for i, k in enumerate(ORDER) if b[2] >> i & 1},
                'file_id': b[3], 'synced': self.synced}

    def write(self, k, index, value):
        t = ORDER.index(k); w = wire(k, value)
        v = self._result(self._run([1, t, index >> 4 & 15, index & 15, w >> 12, w >> 8 & 15, w >> 4 & 15, w & 15]))
        if self._sync is None: self._sync = self.epoch
        self.wrote.add(k); self.cells[k, index] = unwire(k, v)
        return unwire(k, v)

    def read(self, k, index):
        t = ORDER.index(k)
        return unwire(k, self._result(self._run([2, t, index >> 4 & 15, index & 15])))

    def revert(self, k='all'):
        self._result(self._run([3, 3 if k == 'all' else ORDER.index(k)]))
        self.wrote = set() if k == 'all' else self.wrote - {k}
        self.cells = {c: v for c, v in self.cells.items() if k != 'all' and c[0] != k}

    def live(self):
        pids = [PID_LIVE0 + i for i in range(3)]
        got = self._parse(self._locked(lambda: self._ask(pids)), pids, [4, 4, 4])
        if got is None: raise TuneError(f'no live cell answer ({self.last})')
        return {k: (b[0] << 8 | b[1], (b[2] << 8 | b[3]) / COLSCALE[k]) for k, b in zip(ORDER, got)}

    def send_all(self, grid, base=None, progress=None):
        """the app's working tables (real units) into the ECU: Revert all, then every cell that differs from `base`
        (the flash tables, real units; None = send every cell). -> cells sent"""
        self.revert('all')
        todo = [(k, i, v) for k in ORDER for i, v in enumerate(grid[k]) if base is None or abs(v - base[k][i]) > 1e-6]
        for n, (k, i, v) in enumerate(todo):
            self.write(k, i, v)
            if progress: progress(n + 1, len(todo))
        self._sync = self.epoch
        return len(todo)


class EmuEcu:
    """an emulated ECU with live tuning installed: request(payload) -> reply, like the J2534 / OBDX links (tests)"""
    def __init__(self, rom, A, max_pids=6):
        self.E = Emu(rom, A); self.E.task(); self.max_pids = max_pids

    def version(self): return 'emulated ECU'
    def power_cycle(self): self.E.power_cycle(); self.E.task()

    def request(self, payload, timeout_ms=500):
        payload = bytes(payload)
        if payload[:1] != b'\x01': return None
        out = b'\x41'
        for p, b in self.E.pids(list(payload[1:1 + self.max_pids])):
            if b is not None: out += bytes([p]) + b
        return out


# ---------------------------------------------------------------- self-test (core.emulate runs it before every save)
def selftest(rom, A):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]): the installed code, run in the emulator"""
    fails = []
    def check(ok, what):
        if not ok: fails.append('FAIL  ' + what)
    try:
        N, L = where(A), assemble(A)[1]
        check(installed(rom, A) and all(u32(rom, t.site) == L['WRAP'] for t in N.TABLES.values()), 'lookup hooks in place')
        s = OB.find_sites(rom)
        check(bool(s) and u32(rom, s[0]) == L['SUP'] and u32(rom, s[1]) == L['DATA'], 'mode $01 hooks in place')
        check(all(u32(rom, lit) == L[entry] for lits, _, entry, _ in _tasks(A) for lit in lits), 'task hook in place')
        if fails: return 'SOME FAILED', fails
        E = Emu(rom, A)
        E.ram_write(N.RAM0, bytes((i * 37 + 11) & 0xFF for i in range(RAM1 - N.RAM0)))
        t = N.TABLES['spark']; i = cell_index('spark', 5, 7, A)
        rows = [f32(rom, u32(rom, t.desc + 4) + 4 * k) for k in range(t.rows)]
        cols = [f32(rom, u32(rom, t.desc + 8) + 4 * k) for k in range(t.cols)]
        flash = f32(rom, t.data + 4 * i)
        check(abs(E.lookup(t.desc, rows[5], cols[7]) - flash) < 1e-4, 'before the copy: the flash table')
        E.task()
        check(all(E.ram_read(x.ram, 4 * x.rows * x.cols) == bytes(rom[x.data:x.data + 4 * x.rows * x.cols])
                  for x in N.TABLES.values()), 'after power-up: RAM copies = flash')
        if A.get('pedal_copy2'):
            e2 = Emu(rom, A); e2.task(second=True)
            check(all(e2.ram_read(x.ram, 4 * x.rows * x.cols) == bytes(rom[x.data:x.data + 4 * x.rows * x.cols]) for x in N.TABLES.values()),
                  'the second task list makes the copies too')
        cl = LiveTuneClient(lambda p: _emu_request(E, p))
        new = min(flash + 2.0, read_limits(rom, A)['SPK_MAX'])
        check(abs(cl.write('spark', i, new) - new) < 0.006, 'a spark write is stored')
        check(abs(E.lookup(t.desc, rows[5], cols[7]) - round(new * 100) / 100) < 1e-3, 'and the ECU looks it up')
        try:
            cl.write('spark', i, read_limits(rom, A)['SPK_MAX'] + 1.0); check(False, 'over the limit refused')
        except LimitError:
            pass
        cl.revert('all')
        check(abs(E.lookup(t.desc, rows[5], cols[7]) - flash) < 1e-4, 'revert: back to flash')
        c = bytearray(rom); remove(c, A)
        check(not installed(c, A) and all(u32(c, x.site) == N.LOOKUP for x in N.TABLES.values()), 'removal puts the hooks back')
    except Exception as e:
        fails.append(f'FAIL  self-test raised {type(e).__name__}: {e}')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


def _emu_request(E, payload):
    out = b'\x41'
    for p, b in E.pids(list(bytes(payload)[1:7])):
        if b is not None: out += bytes([p]) + b
    return out


# ---------------------------------------------------------------- NC Patcher (local build only)
_CORE_ST = None
LIM_NAMES = {'SPK_MIN': 'Spark min (deg)', 'SPK_MAX': 'Spark max (deg)', 'SPK_OVER': 'Spark max above the flash cell (deg)',
             'VCT_MIN': 'VCT min (deg)', 'VCT_MAX': 'VCT max (deg)', 'LAM_MIN': 'WOT lambda min (richest)',
             'LAM_MAX': 'WOT lambda max (leanest)'}
GROUP = 'Live tuning parameters'


def attach_core():
    """wrap core.patch / state / emulate. st['want'] = the limits (dict, {} = defaults) to install, None = keep what the
    file has; st['drop'] = take it out. Safe to call twice."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A); lim = read_limits(rom, A) if had else None
        remove(rom, A)
        want = st['want']
        if want is None and had and not st.get('drop'): want = lim       # not set from the UI: keep it
        if want is not None:
            why = None
            try:
                tmp = bytearray(rom); _patch(tmp, A, *a, **kw); why = _other_patches(tmp, A)
            except Exception:
                pass
            if why: raise ValueError(f'live tuning is a standalone tuning file: {why}. Untick the other patches, '
                                     f'or use a clean copy of the file.')
        notes = _patch(rom, A, *a, **kw)
        if want is not None and supported(A): notes += install(rom, A, want or None)
        elif had: notes.append('live tuning removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['ltune'] = read_limits(rom, A) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['livetune'] = selftest(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


def _key(name):
    return next((k for k, n in NAMES.items() if n == name), None)


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    core = __import__('core')

    known = {'rom': None, 'has': False, 'A': None}                  # asked at every redraw, and slow to find out

    def file_has(rom):
        if rom is not known['rom'] or rom is None:                 # an opened file is a new object, and an edit can't change the answer
            known.update(rom=rom, has=False, A=None)
            try:
                A = core.guess_cal(rom)[1]
                known.update(A=A, has=bool(A) and supported(A) and installed(rom, core.with_switches(A)[0]))
            except Exception:
                pass
        return known['has']

    def here():
        """the loaded file's address set"""
        file_has(app.rom); return known['A']

    # ---- Patch tab
    app.ltune_on = tk.BooleanVar()
    app.ltune_lim = {k: tk.StringVar(value=f'{LIM_DEFAULTS[k]:g}') for k in LIM_KEYS}
    if hasattr(app, 'make_section'):
        fr = app.make_section('ltune', 'Live tuning (standalone): VCT, spark (high load, low det), WOT fuel',
                              app.ltune_on, check_text='On').content
        for i, k in enumerate(LIM_KEYS):
            ttk.Label(fr, text=LIM_NAMES[k]).grid(row=i // 2, column=(i % 2) * 2, sticky='w', padx=4, pady=1)
            ttk.Entry(fr, textvariable=app.ltune_lim[k], width=7).grid(row=i // 2, column=(i % 2) * 2 + 1, sticky='w')
        ttk.Label(fr, text='A tuning file: on its own, with no other patch. The three tables are then under "Live tuning '
                           'parameters" in 3. Edit tables, where they can be changed while the engine runs (tick Live there). '
                           'The car checks every value against these limits and refuses the rest. Values go back to the '
                           'flashed tables at every key-off; Save the file and flash it to keep them.',
                  style='Hint.TLabel', wraplength=700).grid(row=4, column=0, columnspan=4, sticky='w', padx=4, pady=(2, 4))

    def standalone(*_):
        """Live tuning is a file on its own: ticking it unticks every other patch"""
        if not app.ltune_on.get(): return
        for key, sec in getattr(app, 'sections', {}).items():
            chk = getattr(sec, 'chk', None)
            if key != 'ltune' and chk is not None and str(chk.cget('variable')):
                app.setvar(str(chk.cget('variable')), 0)
    app.ltune_on.trace_add('write', standalone)

    def other_ticked():
        """and ticking another patch unticks it"""
        def follow(var): return lambda *_: var.get() and app.ltune_on.get() and app.ltune_on.set(False)
        for key, sec in getattr(app, 'sections', {}).items():
            if key != 'ltune' and sec.var is not None: sec.var.trace_add('write', follow(sec.var))
    app.after(0, other_ticked)                                     # every section is there by then

    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('ltune')
        app.ltune_on.set(v is not None)
        for k in LIM_KEYS: app.ltune_lim[k].set(f'{(v or LIM_DEFAULTS)[k]:g}')

    def save_patched():
        try:
            lim = {k: float(app.ltune_lim[k].get()) for k in LIM_KEYS}
        except ValueError:
            messagebox.showerror('NC Patcher', 'Live tuning: the limits must be numbers'); return
        if app.ltune_on.get(): st['want'] = lim
        else: st['want'] = None; st['drop'] = True
        try:
            _save()
        finally:
            st['want'] = None; st.pop('drop', None)

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass

    # ---- 3. Edit tables
    ed = getattr(app, 'editor', None)
    if ed is None: return
    names = list(NAMES.values())
    app.ltune_live = tk.BooleanVar(value=False)
    bar = ttk.Frame(ed.extra_bar)
    ttk.Checkbutton(bar, text='Live: send edits in "Live tuning parameters" to the car', variable=app.ltune_live,
                    command=lambda: ed.draw()).pack(side='left')
    ttk.Button(bar, text='Send all to car', command=lambda: ed.ltune_send_all()).pack(side='left', padx=6)
    ttk.Button(bar, text='Car back to flash', command=lambda: ed.ltune_revert()).pack(side='left')
    lt_status = ttk.Label(bar, text='', style='Hint.TLabel'); lt_status.pack(side='left', padx=8)
    note = ttk.Label(ed.extra_bar, text='On knock the ECU uses the high-det tables: live changes to spark and WOT fuel do not '
                                        'apply there. Values reset to the flashed tables at every key-off.', style='Hint.TLabel')
    state = {'cell': None, 'poll': None}
    flashed = {}                                                    # this file's id -> its three tables, for every version of it seen since it was opened

    def tables(rom):
        return {k: [to_real(k, f32(rom, t.data + 4 * i)) for i in range(t.rows * t.cols)] for k, t in where(here()).TABLES.items()}

    def remember():
        """a file was opened: the car may run it as it is now"""
        if app.rom_path != state.get('path'): flashed.clear()       # the same file again (saved over): the car may still run the version before
        state.update(path=app.rom_path, unsure=False, asked=False)
        if file_has(app.rom):
            i = app.rom[where(here()).FILEID]; flashed[i] = tables(app.rom); state['unsure'] = i != file_id(app.rom, here())

    def after_edit(rom, A):
        """an edited file is saved: it gets an id of its own (the car still runs the one before, until this one is flashed)"""
        if rom is not app.rom or not file_has(rom): return
        if rom[where(A).FILEID] != file_id(rom, A):
            try: install(rom, A)
            except ValueError: return                               # an old file with other patches in it: left as it is
        i, now = rom[where(A).FILEID], tables(rom)
        if flashed.get(i, now) != now: state['unsure'] = True       # one byte: another version can have the same
        flashed[i] = now
    core.AFTER_EDIT.append(after_edit)

    def client():
        """one client per connection: it remembers what we wrote, so it can tell when the car started again"""
        pt = getattr(app, 'pt', None)
        if pt is None: state['cl'] = state['pt'] = None; return None
        if state.get('pt') is not pt:
            state['pt'], state['cl'] = pt, LiveTuneClient(pt.request, getattr(app, 'lock', None))
        return state['cl']

    def say(msg):
        lt_status.config(text=msg)

    def ready(sending=False):
        """-> the client if live tuning may write now, else None (and the reason shown). sending: all of it is sent next anyway"""
        if app.running(): messagebox.showerror('NC Patcher', f'Live tuning: not now, {app.running()} is running on the ECU.'); return None
        if outdated(app.rom, here()):
            messagebox.showerror('NC Patcher', 'Live tuning: an earlier version put it into this file, and there it works on another spark table. '
                                 'Save the file again in tab 2 and flash it first.'); return None
        cl = client()
        if cl is None: messagebox.showerror('NC Patcher', 'Live tuning: connect to the car in tab 1 first.'); return None
        try:
            s = cl.status()
        except TuneError as e:
            messagebox.showerror('NC Patcher', f'Live tuning: {e}'); return None
        if s['file_id'] not in flashed or (state['unsure'] and not messagebox.askyesno(
                'NC Patcher', 'Live tuning: tables of this file were changed after live tuning was put in, so NC Patcher can\'t tell '
                              'whether the car runs exactly this file. Did you flash exactly this file?')):
            messagebox.showerror('NC Patcher', 'Live tuning: the car runs a different file. Flash this one first.'); return None
        state['unsure'] = False; state['base'] = flashed[s['file_id']]
        if cl.restarted(s): cl.cells = {}                           # back on the flashed tables
        same = not cl.restarted(s) and not s['dirty'] - {k for k, _ in cl.cells} and not differs(cl, tables(app.rom))
        if not same and not state['asked'] and not sending:
            state['asked'] = True
            if messagebox.askyesno('NC Patcher', 'Live tuning: the car does not hold the same values as this file (it was '
                                   'switched off and on, so it is back on the flashed tables, or changes were made with Live off). '
                                   'Send the changes in this file to the car now?'):
                send_all(cl)
            cl.wrote = {k for k, _ in cl.cells}; cl._sync = s['epoch']
        elif same: state['asked'] = False
        say(f'connected: epoch {s["epoch"]}, ' + ('changed: ' + ', '.join(sorted(s['dirty'])) if s['dirty'] else 'car = flash'))
        return cl

    def sent(k, v): return round(v * (10000 if FMT[k] == 'lambda' else 100))       # a value as the car gets it

    def differs(cl, want):
        """the car holds another value than want in some cell"""
        return any(sent(k, v) != sent(k, cl.cells.get((k, i), state['base'][k][i])) for k in ORDER for i, v in enumerate(want[k]))

    def before_write(table, new):
        if table.name not in names or not app.ltune_live.get() or not file_has(app.rom): return new
        cl = ready()
        if cl is None: return {}
        k = _key(table.name)
        xs, ys = table.grid(app.rom)[0], table.grid(app.rom)[1]
        ok = {}
        want = tables(app.rom)
        for (r, c), v in new.items(): want[k][table.cell_index(r, c, len(xs), len(ys))] = v
        if len(new) > 1 and [sent(k, v) for v in want[k]] == [sent(k, v) for v in state['base'][k]]:       # all as flashed: one command
            try:
                cl.revert(k); say(f'{table.name}: car back to flash'); return new
            except TuneError as e:
                messagebox.showerror('NC Patcher', f'Live tuning: {e}'); return {}
        for (r, c), v in sorted(new.items()):
            idx = table.cell_index(r, c, len(xs), len(ys))
            try:
                ok[(r, c)] = cl.write(k, idx, v)
            except LimitError:
                lim = read_limits(app.rom, here())
                messagebox.showerror('NC Patcher', f'Live tuning: {v:g} refused by the car (outside the limits: spark '
                                     f'{lim["SPK_MIN"]:g} to {lim["SPK_MAX"]:g} deg and at most +{lim["SPK_OVER"]:g} over the '
                                     f'flash cell, VCT {lim["VCT_MIN"]:g} to {lim["VCT_MAX"]:g}, lambda {lim["LAM_MIN"]:g} to '
                                     f'{lim["LAM_MAX"]:g}). That cell is unchanged.')
                break
            except TuneError as e:
                messagebox.showerror('NC Patcher', f'Live tuning: {e}'); break
        if ok: say(f'sent {len(ok)} cell(s) to the car')
        return ok

    def looked_up():
        """what the ECU looked up last (PIDs), or None. From the poll it runs on a worker: the link may be slow or taken"""
        cl = client()
        try: return cl.live() if cl else None
        except TuneError: return None

    def cell_of(t, seen):
        """the (row, col) of the table t for it, or None"""
        if t is None or t.name not in names or not seen: return None
        rpm, col = seen[_key(t.name)]
        xs, ys = t.grid(app.rom)[0], t.grid(app.rom)[1]
        near = lambda axis, v: min(range(len(axis)), key=lambda i: abs(axis[i] - v))
        return near(ys, rpm), near(xs, col)

    def after_draw():
        if app.rom is not None and file_has(app.rom):
            if not bar.winfo_ismapped(): bar.pack(fill='x', pady=(2, 0)); note.pack(fill='x')
        else:
            bar.pack_forget(); note.pack_forget(); return
        cv = ed.cv; cv.delete('ltcell')
        cell = state['cell']
        if app.ltune_live.get() and cell and ed.table is not None and ed.table.name in names and hasattr(ed, 'x0'):
            r, c = ed.table.view_cell(*cell)
            x, y = ed.x0 + c * ed.cell_w, ed.y0 + r * ed.cell_h
            cv.create_rectangle(x + 1, y + 1, x + ed.cell_w - 1, y + ed.cell_h - 1, outline=getattr(ed.T, 'ACCENT', '#e33'),
                                width=3, tags='ltcell')

    def poll():
        state['poll'] = None
        t = ed.table
        if not (app.ltune_live.get() and getattr(app, 'pt', None) is not None and t is not None and t.name in names
                and file_has(app.rom) and not app.running()):
            state['poll'] = app.after(250, poll); return
        def got(seen, err):
            try:
                cell = cell_of(t, seen) if t is ed.table and file_has(app.rom) else None
                if cell != state['cell']: state['cell'] = cell; after_draw()
            finally:
                state['poll'] = app.after(250, poll)
        app.work(looked_up, done=got)

    def send_all(cl=None):
        cl = cl or ready(sending=True)
        if cl is None: return
        try:
            n = cl.send_all(tables(app.rom), state['base'])
            say(f'sent {n} changed cell(s) to the car')
        except TuneError as e:
            messagebox.showerror('NC Patcher', f'Live tuning: {e}')

    def revert():
        cl = ready(sending=True)
        if cl is None: return
        try:
            cl.revert('all'); say('car back to the flashed tables')
        except TuneError as e:
            messagebox.showerror('NC Patcher', f'Live tuning: {e}')

    ed.extra_groups = lambda: [(GROUP, names)] if app.rom is not None and file_has(app.rom) else []
    ed.before_write = before_write
    ed.after_draw = after_draw
    _loaded = ed.rom_loaded
    def rom_loaded(): _loaded(); remember()
    ed.rom_loaded = rom_loaded; remember()
    ed.ltune_live_cell = lambda: (state.__setitem__('cell', cell_of(ed.table, looked_up())) or state['cell'])
    ed.ltune_send_all, ed.ltune_revert = (lambda: send_all()), revert
    state['poll'] = app.after(500, poll)


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['ltune'] = 'Change cam timing, high-load spark and full-throttle fuel from the app while the engine runs, then save what you found into the file.'


_core.PL.wrap(globals())
