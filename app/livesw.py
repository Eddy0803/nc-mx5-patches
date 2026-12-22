"""Live switches.

Switch installed patches on and off from NC Patcher while the car runs, and set the launch RPM. The choice is kept in keep-alive RAM (KAM): it survives key-off; a battery
disconnect, a flash or a bad checksum falls back to the flashed settings.

  autoblip   downshift rev-match only (rev-match's own switch word AC5C, the one the brake-tap gesture toggles).
             Upshift hold and anti-stall follow rev-match's master Enable and are never touched.
             How hard you must be braking for a blip (MinDecel) is set here too: 0-15 km/h/s, 0 = every braked downshift.
  rotidle    (rotational idle is withdrawn: never offered) its engage trigger only. Its RPM and chop commands and their
             place in the KAM block are MinDecel's now.
  ffs        flat-foot shift; with fsplus Smart on it is the smart flat shift (next gear's RPM).
  lc         launch control, at the RPM set from the app.

Talking to it: private mode $01 PIDs, chained in front of the OBD live data patch's pointers .
  DE        arm: the PID right after it may change something (it expires after ~0.1 s, and any other PID disarms)
  C1        status (4 bytes, below)
  C2 / C3   autoblip off / on        C4 / C5 rotidle off / on       C6 / C7 FFS off / on       C8 / C9 LC off / on
  81-8B     LC RPM 2000, 2500 ... 7000 (refused at or above the fuel cut + the ignition cut's offset)
  8C-9B     autoblip MinDecel 0, 1 ... 15 km/h/s
  CA / CB   overrun crackle off / on      CC overrun status (4 bytes: on | installed << 1, time x10, strength %)
  A1-AA     overrun time after lift-off 0.5, 1.0 ... 5.0 s      AB-B5 overrun strength 0, 10 ... 100 %
  Every command answers the status after it.
  status    b0 = requested on/off bits 0-3 (autoblip, rotidle, ffs, lc) | installed bits << 4
            b1 = pending bits 0-3 (waiting for that feature to be idle) | KAM valid << 4 | 7 << 5 (b3 is MinDecel; 1-5 = an older file)
            b2 = LC RPM / 100          b3 = MinDecel x 5

How it applies them: a task hook runs in front of rev-match in the pedal-copy chain (every ~5.5 ms). It keeps RAM
copies the patches read instead of their flashed settings (every literal that held the setting's flash address is
redirected to the copy; removal puts each back from a list kept in flash):
  Launch RPM -> LA copy (KAM RPM or 0)   Flat Shift RPM (fsplus / OBD) -> FS copy (flashed value or 0)
  MinDecel (shift controller, rev-match, OBD) -> its copy    rotidle's TCS slots -> our slots: a RAM byte = the switch
A change waits while that feature is busy: autoblip while the clutch is down; LC while the ignition cut is
cutting or the clutch is in at a standstill; FFS while cutting or the clutch is in. MinDecel changes at once.

Flash 0xFB480-0xFBBFF, or 0xF2000-0xF277F where the factory uses that. In a file with romdrop's code (it uses both of those)
0xF3000-0xF377F: free in every stock ROM and every romdrop patch (see placed). KAM block and RAM copies at FFFF3C00-FFFF3C31, in a part
of the keep-alive RAM (FFFF2000-3FFF) that no factory code references.
"""
import struct
from types import SimpleNamespace

import core as _core


_load = _core._load


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
IG = _load('scripts/build_igncut.py', 'build_igncut')
RV = _load('scripts/build_revmatch.py', 'build_revmatch')
RI = _load('scripts/build_rotidle.py', 'build_rotidle')
OV = _load('scripts/build_overrun.py', 'build_overrun')
OB = _load('scripts/build_obdpid.py', 'build_obdpid')
TC = _load('scripts/build_tc.py', 'build_tc')
LY = _load('scripts/layout.py', 'layout')
import sh2text                                              # noqa: E402

VERSION = 3                                 # 2: overrun crackle switch, duration, strength (KAM +30/+31); 3: MinDecel
REDIR_MAX = 24
K = 0xFFFF3C00                          # KAM block (+0..+0B) and RAM copies
KAM_SIG = 0x4C53
#  +0 u16 sig  +2 u8 ver  +3 u8 flags  +4 u16 LC rpm  +6 u16 MinDecel x 50  +8 u8 7  +9 file id  +A u16 checksum
#  +C u8 applied (bit 7 = force all copies this call)  +D u8 pending  +E u8 arm  +F u8 arm timer  +10 u16 AC5C mirror
#  +13 u8 rotidle trigger  +14 f32 LA  +18 f32 FS  +1C f32 MinDecel  (+20-2B free)
#  +30 u8 overrun duration x10  +31 u8 overrun strength %   (KAM, in the checksum; flags bit 4 = overrun on)
#  +34 f32 OV enable  +38 f32 OV strength  +3C f32 OV duration   (RAM copies the overrun patch reads)
RI_TCS = K + 0x13
ARM_CALLS = 20                          # ~0.11 s at the pedal-copy task rate
DECELS = tuple(range(16))               # MinDecel from the apps, km/h/s (hard braking on the road is 5-15)
DECEL_X, DECEL_MARK = 50, 7             # stored x 50 (sent / 10 = x 5); the mark in the old chop byte: b3 is MinDecel
NAMES = ('autoblip', 'rotidle', 'ffs', 'lc')
PID_OV = 0xCC                           # overrun status: b0 = on | installed << 1, b1 = duration x10, b2 = strength %
# (A0 / C0 are the standard 'PIDs supported' queries: never ours)
OV_DURS = tuple(x / 10 for x in range(5, 51, 5)); OV_STRS = tuple(range(0, 101, 10))
LABELS = {'autoblip': 'Autoblip (downshift)', 'rotidle': 'Rotational idle', 'ffs': 'Flat-foot shift (smart)',
          'lc': 'Launch control'}
TBL_LA, TBL_FS, TBL_DEC = IG.TBL['LAUNCH'], IG.TBL['FS'], RV.TBL['MINDEC']
DEC_AREAS = ((RV.CODE, RV.CODE_END), (0xE6A00, 0xE7800), (0xE3800, 0xE4000))      # rev-match, the shift controller and its blocks: MinDecel only
SW = LY.RAM_REVMATCH_SW[0]                              # AC5C switch word
SW_ON, SW_OFF = RV.SW_ON, RV.SW_OFF
PID_ARM, PID_STATUS = 0xDE, 0xC1
LC_RPMS = tuple(range(2000, 7001, 500))


def supported(A):
    return AD.extra(A, 'switches') is not None


def _where(A):
    a = AD.extra(A, 'switches')['area']         # (LFJ1EE: FB400-FB47F below it is the TCNR cut test adapter's)
    assert not any(b < a + 0x780 and a < e for b, e in LY.FLASH.values()), 'live switches flash overlaps a public patch'
    return SimpleNamespace(
        AREA=a, AREA_END=a + 0x780, PREV_SUP=a, PREV_DATA=a + 4, PREV_TASK=a + 8,
        DEF_KAM=a + 0x10,                       # 14 bytes: the KAM block (12) + overrun duration / strength (2)
        SLOT_TCSA=a + 0x20, SLOT_TCSM=a + 0x24, SLOT_TCSV=a + 0x25, INST=a + 0x26,
        REDIR_N=a + 0x50, REDIR=a + 0x54,       # u32 count, then (u32 literal address, u32 original) pairs
        CODE=a + 0x120)


where = AD.by_extra('switches', _where)         # this calibration's flash (scripts/addrs.py)
ROMDROP_CODE, ROMDROP_AREA = (0xFC000, 0xFC844), 0xF3000


def romdrop_in(rom):
    """romdrop's own code is in the file (every calibration's romdrop patch has code there; no stock ROM has anything)"""
    a, e = ROMDROP_CODE
    return bytes(rom[a:e]) != b'\xFF' * (e - a)


def placed(rom, A):
    """A with the switches' flash for this file: another place when romdrop's code sits in the usual one"""
    if not supported(A) or not romdrop_in(rom): return A
    return dict(A, extras=dict(A['extras'], switches=dict(A['extras']['switches'], area=ROMDROP_AREA)))


# ---------------------------------------------------------------- host side: requests and answers
def cmd_switch(name, on):
    return 0xC2 + 2 * NAMES.index(name) + (1 if on else 0)


def cmd_lc_rpm(rpm):
    if rpm not in LC_RPMS: raise ValueError(f'launch RPM must be 2000-7000 in 500 rpm steps (got {rpm})')
    return 0x81 + LC_RPMS.index(rpm)


def cmd_decel(v):
    if v not in DECELS: raise ValueError(f'the braking for a blip must be 0-15 km/h/s in whole steps (got {v})')
    return 0x8C + DECELS.index(v)


def cmd_ov(on):
    return 0xCB if on else 0xCA


def cmd_ov_dur(sec):
    v = round(float(sec) * 10)
    if v not in [round(d * 10) for d in OV_DURS]: raise ValueError(f'overrun time must be 0.5-5.0 s in 0.5 s steps (got {sec})')
    return 0xA1 + [round(d * 10) for d in OV_DURS].index(v)


def cmd_ov_str(pct):
    if int(pct) not in OV_STRS: raise ValueError(f'overrun strength must be 0-100 % in 10 % steps (got {pct})')
    return 0xAB + OV_STRS.index(int(pct))


def decode_ov(b):
    b = bytes(b)
    if len(b) < 4: raise ValueError(f'overrun status: {b.hex(" ")}')
    return {'on': bool(b[0] & 1), 'installed': bool(b[0] & 2), 'dur': b[1] / 10, 'str': b[2]}


def encode_request(cmds, arm=True):
    """mode $01 request: [DE, cmd] for a command (one per request), or just [C1] for the status"""
    return bytes([0x01] + ([PID_ARM] if arm else []) + list(cmds))


def decode_status(b):
    b = bytes(b)
    if len(b) < 4: raise ValueError(f'live switches status: {b.hex(" ")}')
    st = {n: bool(b[0] >> i & 1) for i, n in enumerate(NAMES)}
    st.update(installed={n for i, n in enumerate(NAMES) if b[0] >> (4 + i) & 1},
              pending={n for i, n in enumerate(NAMES) if b[1] >> i & 1}, kam_valid=bool(b[1] & 0x10),
              lc_rpm=b[2] * 100,
              decel=b[3] / 5 if b[1] >> 5 == DECEL_MARK else None)      # None: a file from before this setting
    return st


class NotInFile(ValueError):
    """the ECU answered: it has no live switches (no answer at all is a plain ValueError)"""


def parse_reply(r, cmd):
    """the 4 status bytes after `cmd` in a 41 ... reply (overrun commands answer the overrun status)"""
    r = bytes(r or b'')
    if r[:1] != b'\x41': raise (NotInFile if r[:1] == b'\x7F' else ValueError)(f'no answer from the live switches ({r.hex(" ") or "nothing"})')
    i = r.find(bytes([cmd]), 1)
    while i > 0 and i + 5 > len(r): i = -1
    if i < 0: raise NotInFile(f'live switches: PID {cmd:02X} missing in {r.hex(" ")}')
    ov = cmd == PID_OV or cmd in (0xCA, 0xCB) or 0xA1 <= cmd <= 0xB5
    return {'ov': decode_ov(r[i + 1:i + 5])} if ov else decode_status(r[i + 1:i + 5])


class LiveClient:
    """request_fn(payload) -> reply bytes (mode $01 over the app's link); lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    last = ''                                  # 'sent -> reply' of the last exchange, for the Live tab

    def _do(self, payload, cmd):
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        LiveClient.last = f'{bytes(payload).hex(" ").upper()} -> {bytes(r).hex(" ").upper() if r else "no answer"}'
        st = parse_reply(r, cmd)
        st['raw'] = LiveClient.last
        return st

    def status(self):
        st = self._do(encode_request([PID_STATUS], arm=False), PID_STATUS)
        try:
            st['ov'] = self._do(encode_request([PID_OV], arm=False), PID_OV)['ov']
        except ValueError:
            st['ov'] = None                    # a file from before the overrun switch
        return st

    def _cmd(self, c):
        return self._do(encode_request([c]), c)

    def set_switch(self, name, on): return self._cmd(cmd_switch(name, on))
    def set_lc_rpm(self, rpm): return self._cmd(cmd_lc_rpm(int(rpm)))
    def set_decel(self, v): return self._cmd(cmd_decel(v))
    def set_ov(self, on): return self._cmd(cmd_ov(bool(on)))
    def set_ov_dur(self, sec): return self._cmd(cmd_ov_dur(sec))
    def set_ov_str(self, pct): return self._cmd(cmd_ov_str(pct))


# ---------------------------------------------------------------- ECU code
def _ours(p):
    """inline: T = 1 if r0 (pid, 0-255) is one of ours. Uses r1, r3."""
    return f'''
    li     r1,0x81
    mov    r0,r3
    sub    r1,r3
    mov    #27,r1
    cmp/hs r1,r3
    bf     {p}_y
    li     r1,0xA1
    mov    r0,r3
    sub    r1,r3
    mov    #21,r1
    cmp/hs r1,r3
    bf     {p}_y
    li     r1,0xC1
    mov    r0,r3
    sub    r1,r3
    mov    #12,r1
    cmp/hs r1,r3
    bf     {p}_y
    li     r1,0xDE
    bra    {p}_e
    cmp/eq r1,r0
{p}_y:
    .word  0x0018
{p}_e:
'''


def _range(p, first, count, miss):
    """inline: r3 = pid - first; branch to `miss` unless 0 <= r3 < count. r0 = pid. Uses r1, r3."""
    return f'''
    li     r1,{first}
    mov    r0,r3
    sub    r1,r3
    mov    #{count},r1
    cmp/hs r1,r3
    bt     {miss}
'''


def _src(A):
    return f'''
; =============== SUP3 (r4 = mode, r5 = pid) -> r0 = 0 for ours, else on to what the pointer held
SUP3:
    mov    r5,r0
    extu.b r0,r0
{_ours('s')}
    bf     s_no
    rts
    mov    #0,r0
s_no:
    li     r1,PREV_SUP
    mov.l  @r1,r1
    jmp    @r1
    nop
    .pool

; =============== DATA3 (r4 = pid, r5 = buffer) -> r0 = bytes written
DATA3:
    mov    r4,r0
    extu.b r0,r0
    mov    r0,r6
{_ours('d')}
    bt     d_ours
    li     r2,K
    mov    #0,r0
    mov.b  r0,@(14,r2)          ; any other PID disarms
    li     r1,PREV_DATA
    mov.l  @r1,r1
    jmp    @r1
    nop
d_ours:
    sts.l  pr,@-r15
    stc    sr,r0                ; interrupts off while the block is read / written (the engine task writes it too)
    mov.l  r0,@-r15
    or     #0xF0,r0
    ldc    r0,sr
    li     r2,K
    mov    r6,r0
    li     r1,0xDE
    cmp/eq r1,r0
    bf     d_notarm
    mov    #0x5A,r0
    mov.b  r0,@(14,r2)
    mov    #ARM_CALLS,r0
    mov.b  r0,@(15,r2)
    mov    #1,r0
    mov.b  r0,@r5
    mov.l  @r15+,r1
    ldc    r1,sr
    lds.l  @r15+,pr
    rts
    mov    #1,r0
d_notarm:
    mov.b  @(14,r2),r0
    extu.b r0,r0
    mov    r0,r7                ; r7 = arm
    mov    #0,r0
    mov.b  r0,@(14,r2)          ; disarm
    mov    r6,r0
    li     r1,0xC1
    cmp/eq r1,r0
    bf     d_n1
    bra    d_status
    nop
d_n1:
    li     r1,0xCC
    cmp/eq r1,r0
    bf     d_n0
    bra    d_ovst
    nop
d_n0:
    mov.b  @(15,r2),r0
    tst    #0xFF,r0
    bf     d_n2
    bra    d_which          ; arm expired
    nop
d_n2:
    mov    r7,r0
    cmp/eq #0x5A,r0
    bt     d_n3
    bra    d_which          ; not armed: status only
    nop
d_n3:
    mov    r6,r0
{_range('dw', 0xC2, 8, 'd_notsw')}
    mov    r3,r0
    shlr   r0                   ; r0 = feature, T = on
    movt   r7
    mov    #1,r1
d_sh:
    tst    r0,r0
    bt     d_shd
    shll   r1
    bra    d_sh
    add    #-1,r0
d_shd:
    mov    r7,r0
    tst    r0,r0
    bt     d_off
    mov    r1,r0
    cmp/eq #4,r0
    bf     d_on
    li     r3,FS_TBL            ; FFS on needs a flashed Flat Shift RPM
    .word  0xF038               ; fmov.s @r3,fr0
    .word  0xF18D               ; fldi0  fr1
    .word  0xF015               ; fcmp/gt fr1,fr0
    bt     d_on
    bra    d_status
    nop
d_on:
    mov.b  @(3,r2),r0
    or     r1,r0
    bra    d_setf
    nop
d_off:
    not    r1,r1
    mov.b  @(3,r2),r0
    and    r1,r0
d_setf:
    mov.b  r0,@(3,r2)
    bsr    KWRITE
    nop
    bra    d_status
    nop
d_notsw:
    mov    r6,r0
{_range('do', 0xCA, 2, 'd_notov')}
    mov.b  @(3,r2),r0
    and    #0xEF,r0
    tst    r3,r3
    bt     d_ovw
    or     #0x10,r0
d_ovw:
    mov.b  r0,@(3,r2)
    bsr    KWRITE
    nop
    bra    d_ovst
    nop
d_notov:
    mov    r6,r0
{_range('dl', 0x81, 11, 'd_notlc')}
    li     r1,2000
    li     r0,500
d_lcm:
    tst    r3,r3
    bt     d_lcd
    add    r0,r1
    bra    d_lcm
    add    #-1,r3
d_lcd:
    .word  0x415A               ; lds r1,fpul
    .word  0xF22D               ; float fpul,fr2
    li     r3,FCUT
    .word  0xF038               ; fr0 = fuel cut rpm
    li     r3,IG_OFS
    .word  0xF138               ; fr1 = the ignition cut's offset
    .word  0xF010               ; fadd fr1,fr0
    .word  0xF025               ; fcmp/gt fr2,fr0 : limit > rpm (NaN: refused)
    bt     d_lcok
    bra    d_status
    nop
d_lcok:
    mov    r1,r0
    mov.w  r0,@(4,r2)
    bsr    KWRITE
    nop
    bra    d_status
    nop
d_notlc:
    mov    r6,r0
{_range('dr', 0x8C, 16, 'd_notch')}
    mov    #0,r1
    mov    #DECEL_X,r0
d_rim:
    tst    r3,r3
    bt     d_rid
    add    r0,r1
    bra    d_rim
    add    #-1,r3
d_rid:
    mov    r1,r0
    mov.w  r0,@(6,r2)           ; MinDecel x 50
    bsr    KWRITE
    nop
    bra    d_status
    nop
d_notch:
    mov    r6,r0
{_range('dd', 0xA1, 10, 'd_notdur')}
    mov    r3,r0
    add    #1,r0
    mov    r0,r1
    shll2  r0
    add    r1,r0                ; (index + 1) x 5 = seconds x 10
    mov    r2,r1
    add    #0x30,r1
    mov.b  r0,@r1
    bsr    KWRITE
    nop
    bra    d_ovst
    nop
d_notdur:
    mov    r6,r0
{_range('dt', 0xAB, 11, 'd_status')}
    mov    r3,r0
    shll   r0
    mov    r0,r1
    shll2  r0
    add    r1,r0                ; index x 10 = %
    mov    r2,r1
    add    #0x31,r1
    mov.b  r0,@r1
    bsr    KWRITE
    nop
    bra    d_ovst
    nop
d_which:                        ; an unarmed / expired command answers its own kind of status
    mov    r6,r0
    li     r1,0xCA
    cmp/hs r1,r0
    bt     d_ovst
    li     r1,0xA1
    cmp/hs r1,r0
    bf     d_status
    li     r1,0xB6
    cmp/hs r1,r0
    bf     d_ovst
d_status:
    bsr    STATUS
    nop
d_exit:
    mov.l  @r15+,r1
    ldc    r1,sr
    lds.l  @r15+,pr
    rts
    mov    #4,r0
d_ovst:                         ; overrun status: b0 = on | installed << 1, b1 = duration x10, b2 = strength %, b3 = 0
    mov.b  @(3,r2),r0
    shlr2  r0
    shlr2  r0
    and    #1,r0
    mov    r0,r3
    li     r1,INST
    mov.b  @r1,r0
    shlr2  r0
    shlr   r0
    and    #2,r0
    or     r3,r0
    mov.b  r0,@r5
    mov    r2,r1
    add    #0x30,r1
    mov.b  @r1+,r0
    mov.b  r0,@(1,r5)
    mov.b  @r1,r0
    mov.b  r0,@(2,r5)
    mov    #0,r0
    bra    d_exit
    mov.b  r0,@(3,r5)
    .pool

; =============== STATUS (r2 = K, r5 = buffer): 4 bytes. Uses r0, r1, r3, r4
STATUS:
    sts.l  pr,@-r15
    li     r1,INST
    mov.b  @r1,r1
    extu.b r1,r1
    shll2  r1
    shll2  r1
    mov.b  @(3,r2),r0
    and    #0x0F,r0
    or     r1,r0
    mov.b  r0,@r5
    bsr    KCHECK
    nop
    movt   r4
    mov.b  @(12,r2),r0
    tst    #0x40,r0
    movt   r0
    and    r0,r4
    shll2  r4
    shll2  r4
    mov.b  @(13,r2),r0
    and    #0x0F,r0
    or     r0,r4
    mov.b  @(8,r2),r0
    and    #7,r0
    shll2  r0
    shll2  r0
    shll   r0
    or     r4,r0
    mov.b  r0,@(1,r5)
    mov.w  @(4,r2),r0
    extu.w r0,r0
    bsr    DIV
    mov    #100,r1
    mov    r3,r0
    mov.b  r0,@(2,r5)
    mov.w  @(6,r2),r0
    extu.w r0,r0
    bsr    DIV
    mov    #10,r1
    mov    r3,r0
    mov.b  r0,@(3,r5)
    lds.l  @r15+,pr
    rts
    nop
DIV:                            ; r3 = r0 / r1, 8-bit (255 if larger). r0, r1, r7 destroyed
    mov    r1,r3
    shll8  r3
    cmp/hs r3,r0
    bf     dv0
    rts
    mov    #-1,r3
dv0:
    mov    r3,r1
    mov    #0,r3
    mov    #8,r7
dv1:
    shlr   r1
    shll   r3
    cmp/hs r1,r0
    bf     dv2
    sub    r1,r0
    add    #1,r3
dv2:
    dt     r7
    bf     dv1
    rts
    nop

; =============== KAM block helpers (r2 = K). Use r0, r1, r3 only
KSUM:                           ; r3 = ~(sum of bytes +0..+9, +30, +31) & 0xFFFF
    mov    #0,r3
    mov    r2,r1
ks1:
    mov.b  @r1+,r0
    extu.b r0,r0
    add    r0,r3
    mov    r2,r0
    add    #10,r0
    cmp/hs r0,r1
    bf     ks1
    mov    r2,r1
    add    #0x30,r1
    mov.b  @r1+,r0
    extu.b r0,r0
    add    r0,r3
    mov.b  @r1,r0
    extu.b r0,r0
    add    r0,r3
    not    r3,r3
    rts
    extu.w r3,r3
KCHECK:                         ; T = block valid
    sts.l  pr,@-r15
    bsr    KSUM
    nop
    lds.l  @r15+,pr
    mov.w  @(10,r2),r0
    extu.w r0,r0
    cmp/eq r3,r0
    bf     kc_no
    mov.w  @(0,r2),r0
    extu.w r0,r0
    li     r1,KAM_SIG
    cmp/eq r1,r0
    bf     kc_no
    mov.b  @(2,r2),r0
    cmp/eq #VERSION,r0
    bf     kc_no
    li     r1,DEF_ID
    mov.b  @r1,r1
    mov.b  @(9,r2),r0
    rts
    cmp/eq r1,r0                ; made for this file?
kc_no:
    rts
    .word  0x0008
KWRITE:                         ; checksum last; a change means the settings are the user's again
    mov.b  @(12,r2),r0
    and    #0xBF,r0
    mov.b  r0,@(12,r2)
    sts.l  pr,@-r15
    bsr    KSUM
    nop
    lds.l  @r15+,pr
    mov    r3,r0
    rts
    mov.w  r0,@(10,r2)
    .pool

; =============== TASK3: in the pedal-copy chain in front of rev-match. Uses r0-r3, fr0-fr3
TASK3:
    sts.l  pr,@-r15
    bsr    APPLY
    nop
    lds.l  @r15+,pr
    li     r1,PREV_TASK
    mov.l  @r1,r1
    jmp    @r1
    nop
APPLY:
    sts.l  pr,@-r15
    stc    sr,r0
    mov.l  r0,@-r15
    or     #0xF0,r0
    ldc    r0,sr
    li     r2,K
    mov.b  @(15,r2),r0          ; arm timer
    extu.b r0,r0
    tst    r0,r0
    bt     ap_t0
    add    #-1,r0
    mov.b  r0,@(15,r2)
ap_t0:
    bsr    KCHECK               ; junk / torn KAM at any time (RAM can outlive a flash): the file's settings
    nop
    bf     ap_load
    li     r1,SW
    mov.w  @r1,r0
    extu.w r0,r0
    li     r3,SW_ON
    cmp/eq r3,r0
    bt     ap_run
    li     r3,SW_OFF
    cmp/eq r3,r0
    bt     ap_run
    ; ---- first call after power-up (rev-match's switch word not set yet), KAM valid
    bra    ap_valid
    nop
ap_load:
    li     r1,DEF_KAM           ; KAM invalid, or made for another file: this file's settings
    mov.l  @r1,r0
    mov.l  r0,@r2
    mov.l  @(4,r1),r0
    mov.l  r0,@(4,r2)
    mov.l  @(8,r1),r0
    mov.l  r0,@(8,r2)
    mov.w  @(12,r1),r0
    mov    r2,r3
    add    #0x30,r3
    mov.w  r0,@r3
    bra    ap_bv
    mov    #-64,r0              ; 0xC0: force every copy + the file's settings are in use
ap_valid:
    mov    #-128,r0             ; 0x80: force every copy this call
ap_bv:
    mov.b  r0,@(12,r2)
    mov    #0,r0
    mov.b  r0,@(13,r2)
    mov.b  r0,@(14,r2)
    mov.b  @(3,r2),r0
    tst    #1,r0
    li     r3,SW_OFF
    bt     ap_bsw
    li     r3,SW_ON
ap_bsw:
    li     r1,SW
    mov    r3,r0
    mov.w  r0,@r1
    mov.w  r0,@(16,r2)
    bra    ap_feat
    nop
ap_run:
    ; brake-tap gesture changed the switch? -> KAM follows
    mov    r0,r3
    mov.w  @(16,r2),r0
    extu.w r0,r0
    cmp/eq r3,r0
    bt     ap_ab
    mov    r3,r0
    mov.w  r0,@(16,r2)
    li     r1,SW_ON
    cmp/eq r1,r3
    mov.b  @(3,r2),r0
    bt     ap_tpon
    and    #0xFE,r0
    bra    ap_tpw
    nop
ap_tpon:
    or     #1,r0
ap_tpw:
    mov.b  r0,@(3,r2)
    bsr    KWRITE
    nop
ap_ab:
    li     r1,SW
    mov.w  @r1,r0
    extu.w r0,r0
    li     r3,SW_ON
    cmp/eq r3,r0
    movt   r3                   ; r3 = on now
    mov.b  @(3,r2),r0
    and    #1,r0
    cmp/eq r3,r0
    bt     ap_abok
    li     r1,CLUTCH            ; clutch down: a blip or hold may be running, wait
    mov.b  @r1,r0               ; (not AC10: rev-match refills that timer on every call with the clutch up)
    cmp/eq #1,r0
    bt     ap_abpend
    mov.b  @(3,r2),r0
    tst    #1,r0
    li     r3,SW_OFF
    bt     ap_abw
    li     r3,SW_ON
ap_abw:
    li     r1,SW
    mov    r3,r0
    mov.w  r0,@r1
    mov.w  r0,@(16,r2)
ap_abok:
    mov.b  @(13,r2),r0
    and    #0xFE,r0
    bra    ap_feat
    mov.b  r0,@(13,r2)
ap_abpend:
    mov.b  @(13,r2),r0
    or     #1,r0
    mov.b  r0,@(13,r2)
ap_feat:
    ; ---- launch control
    mov.b  @(3,r2),r0
    tst    #8,r0
    .word  0xF08D               ; fldi0 fr0
    bt     ap_lcd
    mov.w  @(4,r2),r0
    extu.w r0,r0
    .word  0x405A               ; lds r0,fpul
    .word  0xF02D               ; float fpul,fr0
ap_lcd:
    mov    #0x14,r0
    .word  0xF126               ; fmov.s @(r0,r2),fr1
    .word  0xF104               ; fcmp/eq fr0,fr1
    bt     ap_lcok
    bsr    BUSYLC
    nop
    bt     ap_lcpend
    mov    #0x14,r0
    .word  0xF207               ; fmov.s fr0,@(r0,r2)
ap_lcok:
    mov.b  @(13,r2),r0
    and    #0xF7,r0
    bra    ap_ffs
    mov.b  r0,@(13,r2)
ap_lcpend:
    mov.b  @(13,r2),r0
    or     #8,r0
    mov.b  r0,@(13,r2)
ap_ffs:
    ; ---- flat-foot shift
    mov.b  @(3,r2),r0
    tst    #4,r0
    .word  0xF08D
    bt     ap_fsd
    li     r1,FS_TBL
    .word  0xF018               ; fmov.s @r1,fr0
ap_fsd:
    mov    #0x18,r0
    .word  0xF126
    .word  0xF104
    bt     ap_fsok
    bsr    BUSYFS
    nop
    bt     ap_fspend
    mov    #0x18,r0
    .word  0xF207
ap_fsok:
    mov.b  @(13,r2),r0
    and    #0xFB,r0
    bra    ap_ri
    mov.b  r0,@(13,r2)
ap_fspend:
    mov.b  @(13,r2),r0
    or     #4,r0
    mov.b  r0,@(13,r2)
ap_ri:
    ; ---- rotational idle's trigger, and the autoblip's MinDecel (at once)
    mov.b  @(3,r2),r0
    shlr   r0
    and    #1,r0
    li     r1,RI_TCS
    mov.b  r0,@r1
    mov.w  @(6,r2),r0
    extu.w r0,r0
    .word  0x405A               ; lds r0,fpul
    .word  0xF02D               ; float fpul,fr0
    mov    #DECEL_X,r1
    .word  0x415A
    .word  0xF12D               ; fr1 = 50
    .word  0xF013               ; fdiv fr1,fr0
    mov    #0x1C,r0
    .word  0xF207               ; MinDecel, km/h/s
    ; ---- overrun crackle (at once; a lift-off already running keeps its own timer)
    mov.b  @(3,r2),r0
    tst    #0x10,r0
    .word  0xF08D               ; fldi0 fr0
    bt     ap_ove
    .word  0xF09D               ; fldi1 fr0
ap_ove:
    mov    #0x34,r0
    .word  0xF207               ; enable
    mov    r2,r1
    add    #0x31,r1
    mov.b  @r1,r0
    extu.b r0,r0
    .word  0x405A
    .word  0xF02D               ; fr0 = strength %
    mov    #0x38,r0
    .word  0xF207
    mov    r2,r1
    add    #0x30,r1
    mov.b  @r1,r0
    extu.b r0,r0
    .word  0x405A
    .word  0xF02D               ; fr0 = seconds x 10
    mov    #10,r1
    .word  0x415A
    .word  0xF12D               ; fr1 = 10
    .word  0xF013               ; fdiv fr1,fr0
    mov    #0x3C,r0
    .word  0xF207               ; duration
    mov.b  @(12,r2),r0
    and    #0x7F,r0
    mov.b  r0,@(12,r2)
    mov.l  @r15+,r0
    ldc    r0,sr
    lds.l  @r15+,pr
    rts
    nop
BUSYLC:                         ; T = busy: cutting, or clutch in at a standstill (not when forced). r0, r1, fr2, fr3
    mov.b  @(12,r2),r0
    tst    #0x80,r0
    bf     by_no
    li     r1,LATCH
    mov.b  @r1,r0
    tst    r0,r0
    bf     by_yes
    li     r1,CLUTCH
    mov.b  @r1,r0
    cmp/eq #1,r0
    bf     by_no
    li     r1,VSS
    .word  0xF218               ; fr2 = speed
    li     r1,VSPLIT
    .word  0xF318               ; fr3 = launch / flat-shift split
    rts
    .word  0xF325               ; fcmp/gt fr2,fr3 : split > speed
BUSYFS:                         ; T = busy: cutting, or clutch in (not when forced). r0, r1
    mov.b  @(12,r2),r0
    tst    #0x80,r0
    bf     by_no
    li     r1,LATCH
    mov.b  @r1,r0
    tst    r0,r0
    bf     by_yes
    li     r1,CLUTCH
    mov.b  @r1,r0
    rts
    cmp/eq #1,r0
by_yes:
    rts
    .word  0x0018
by_no:
    rts
    .word  0x0008
    .pool
'''


def _syms(A):
    N = where(A)
    return dict(PREV_SUP=N.PREV_SUP, PREV_DATA=N.PREV_DATA, PREV_TASK=N.PREV_TASK, K=K, ARM_CALLS=ARM_CALLS,
                FS_TBL=TBL_FS, FCUT=A['fuel_cut_rpm'], IG_OFS=IG.TBL['OFS'], INST=N.INST, KAM_SIG=KAM_SIG,
                VERSION=VERSION, DEF_KAM=N.DEF_KAM, DEF_ID=N.DEF_KAM + 9, SW=SW, SW_ON=SW_ON, SW_OFF=SW_OFF, RI_TCS=RI_TCS,
                DECEL_X=DECEL_X, LATCH=IG.RAM_LATCH, CLUTCH=A['clutch'],
                VSS=A['speed'], VSPLIT=IG.TBL['VSPLIT'])


def assemble(A):
    N = where(A)
    code, labels = sh2text.assemble(_src(A), N.CODE, _syms(A))
    assert N.CODE + len(code) <= N.AREA_END, f'live switches code too long (ends 0x{N.CODE + len(code):05X})'
    return code, labels


# ---------------------------------------------------------------- what gets redirected
def redirect_areas():
    """code areas whose literals may point at a setting we take over"""
    out = [(IG.CODE, IG.CODE_END), LY.OBDPID, LY.COIL, LY.ROTIDLE_AIR, (0xFD440, 0xFD800), (0xFCC90, 0xFD000),
           (OV.CODE, OV.CODE_END)]
    return [(a, e) for a, e in out]


def _redirect_map(A):
    N = where(A)
    m = {TBL_LA: K + 0x14, TBL_FS: K + 0x18, TBL_DEC: K + 0x1C,
         OV.TBL['EN']: K + 0x34, OV.TBL['STR']: K + 0x38, OV.TBL['DUR']: K + 0x3C}
    tcs = {OV.TCS['TCSA']: N.SLOT_TCSA, OV.TCS['TCSM']: N.SLOT_TCSM, OV.TCS['TCSV']: N.SLOT_TCSV}
    return m, tcs


def _task_pointers(rom, A):
    """the pointers in the pedal-copy chain that call rev-match"""
    cands = list(A.get('task_literals') or []) + [TC.TBL['NEXT'], RI.TASK_NEXT, 0xFCC70]
    return [p for p in cands if struct.unpack_from('>I', rom, p)[0] == LY.REVMATCH_CODE]


# ---------------------------------------------------------------- install / remove
def _f(rom, a): return struct.unpack_from('>f', rom, a)[0]


def obd_installed(rom):
    s = OB.find_sites(rom)
    return bool(s) and struct.unpack_from('>I', rom, s[0])[0] == OB.CODE


def installed(rom, A=None):
    A = placed(rom, A or AD.bundled(rom))
    if not supported(A): return False
    N = where(A)
    if not all(b == 0xFF for b in [rom[N.AREA]]) and struct.unpack_from('>I', rom, OB.ORIG_SUP)[0] != 0xFFFFFFFF:
        try:
            return struct.unpack_from('>I', rom, OB.ORIG_SUP)[0] == assemble(A)[1]['SUP3']
        except Exception:
            return False
    return False


def remove(rom, A=None):
    """put back every pointer and literal; erase the area. -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(placed(rom, A))
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    n = struct.unpack_from('>I', rom, N.REDIR_N)[0]
    for k in range(min(n, REDIR_MAX)):
        at, orig = struct.unpack_from('>2I', rom, N.REDIR + 8 * k)
        rom[at:at + 4] = struct.pack('>I', orig)
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


def rotidle_in(rom):
    """rotational idle installed (its air / gate task) and enabled. Optional: without it that switch shows 'not in
    this file' (e.g. the dwell-cut method, which has no COP coil hook for it)"""
    v = _f(rom, RI.TBL['EN'])
    return rom[LY.ROTIDLE_AIR[0]] != 0xFF and v == v and v > 0


def smart_ffs_in(rom):
    """the flat-shift extras (fsplus) with Smart on. Optional, like rotational idle"""
    v = _f(rom, 0xFD40C)
    return rom[0xFD440] != 0xFF and v == v and v > 0


def overrun_in(rom):
    """the overrun crackle patch is in the file (its code)"""
    return rom[OV.CODE] != 0xFF


def g_ok(rpm, limit):
    return limit == limit and rpm < limit


def file_id(rom, A):
    """one byte that changes with the file (everything outside our own area and the checksum table): KAM made for
    another file is not used"""
    import zlib
    N = where(placed(rom, A))
    b = bytes(rom[:N.AREA]) + bytes(rom[N.AREA_END:0xFF650]) + bytes(rom[0xFF650 + 12 * 35:])
    return (zlib.crc32(b) & 0xFF) or 1


def defaults(rom, A):
    """the KAM block made from the flashed settings (what a cleared KAM falls back to)"""
    def snap(v, grid, dflt):
        if v != v or v <= 0: return dflt
        return min(grid, key=lambda g: abs(g - v))
    limit = _f(rom, A['fuel_cut_rpm']) + _f(rom, IG.TBL['OFS'])
    flags = 0
    if _f(rom, RV.TBL['TDEF']) > 0: flags |= 1
    if _f(rom, TBL_FS) > 0 and smart_ffs_in(rom): flags |= 4
    if _f(rom, TBL_LA) > 0: flags |= 8
    if overrun_in(rom) and _f(rom, OV.TBL['EN']) > 0: flags |= 16
    la = _f(rom, TBL_LA)
    ok = [g for g in LC_RPMS if g < limit and (la != la or la <= 0 or g <= la)]
    lc = max(ok) if ok else LC_RPMS[0]
    if not ok or not g_ok(lc, limit): flags &= ~8
    dec = _f(rom, TBL_DEC); dec = RV.DEFAULTS['MINDEC'] if dec != dec else max(0.0, min(40.0, dec))
    b = bytearray(struct.pack('>HBBHHBB', KAM_SIG, VERSION, flags, lc, round(dec * DECEL_X), DECEL_MARK, file_id(rom, A)))
    d, t = _f(rom, OV.TBL['DUR']), _f(rom, OV.TBL['STR'])
    dur = round(snap(d, OV_DURS, 2.0) * 10); stp = snap(t, OV_STRS, 0) if t == t and t > 0 else 0
    return bytes(b) + struct.pack('>H', (~(sum(b) + dur + stp)) & 0xFFFF) + bytes([dur, stp])


def install(rom, A, vals=None):
    assert supported(A), 'live switches: not available for this calibration'
    A = placed(rom, A); N = where(A)
    remove(rom, A)
    assert obd_installed(rom), 'live switches need the OBD live data patch'
    assert RV.installed(rom, A) if hasattr(RV, 'installed') else True, 'live switches need rev-match'
    assert bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A), 'live switches need the ignition cut'
    ptrs = _task_pointers(rom, A)
    assert ptrs, 'live switches need rev-match in the pedal-copy chain'
    assert all(b == 0xFF for b in rom[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    code, L = assemble(A)
    m, tcs = _redirect_map(A)
    redir = [(p, LY.REVMATCH_CODE, L['TASK3']) for p in ptrs]
    for a0, a1 in redirect_areas():
        for at in range(a0, a1, 4):
            v = struct.unpack_from('>I', rom, at)[0]
            if v in m: redir.append((at, v, m[v]))
            elif v in tcs and (a0, a1) == LY.ROTIDLE_AIR: redir.append((at, v, tcs[v]))
    redir += [(at, TBL_DEC, m[TBL_DEC]) for a0, a1 in DEC_AREAS for at in range(a0, a1, 4) if struct.unpack_from('>I', rom, at)[0] == TBL_DEC]
    assert len(redir) <= REDIR_MAX, 'too many literals to redirect'
    inst = (1 if _f(rom, RV.TBL['EN']) > 0 else 0) | (2 if rotidle_in(rom) else 0) | \
           (4 if smart_ffs_in(rom) and _f(rom, TBL_FS) > 0 else 0) | (8 if _f(rom, IG.TBL['EN']) > 0 else 0) | \
           (16 if overrun_in(rom) else 0)
    rom[N.PREV_SUP:N.PREV_SUP + 8] = rom[OB.ORIG_SUP:OB.ORIG_SUP + 8]
    rom[N.PREV_TASK:N.PREV_TASK + 4] = struct.pack('>I', LY.REVMATCH_CODE)
    rom[N.DEF_KAM:N.DEF_KAM + 14] = defaults(rom, A)
    rom[N.SLOT_TCSA:N.SLOT_TCSA + 4] = struct.pack('>I', RI_TCS)
    rom[N.SLOT_TCSM], rom[N.SLOT_TCSV], rom[N.INST] = 0x01, 0x01, inst
    rom[N.REDIR_N:N.REDIR_N + 4] = struct.pack('>I', len(redir))
    for k, (at, orig, new) in enumerate(redir):
        rom[N.REDIR + 8 * k:N.REDIR + 8 * k + 8] = struct.pack('>2I', at, orig)
        rom[at:at + 4] = struct.pack('>I', new)
    rom[N.CODE:N.CODE + len(code)] = code
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP3'], L['DATA3'])
    on = [n for i, n in enumerate(NAMES) if inst >> i & 1] + (['overrun'] if inst & 16 else [])
    return [f'live switches: {", ".join(on)} switchable from the apps; {len(redir)} literals redirected']


_CPU = []


def _cpu():
    """the SH-2E emulator with the instructions the live switches code uses (one class, made once)"""
    if _CPU: return _CPU[0]
    E = _load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b, b2f = E.CPU, E.f2b, E.b2f

    class X(CPU):
        FPUL = 0
        def decode(self, op):
            n, m, d, x = (op >> 8) & 15, (op >> 4) & 15, op & 0xFF, op & 15
            if op & 0xF0FF == 0x4022:
                def h(c, pc, slot): c.setr(n, c.r[n] - 4); c.wmem(c.r[n], struct.pack('>I', c.PR)); return pc + 2
            elif op & 0xF0FF == 0x4026:
                def h(c, pc, slot): c.PR = struct.unpack('>I', c.mem(c.r[n], 4))[0]; c.setr(n, c.r[n] + 4); return pc + 2
            elif op & 0xF0FF == 0x400B:
                def h(c, pc, slot): t = c.r[n]; c.PR = pc + 4; c.step(pc + 2, True); return t
            elif op >> 12 == 0xB:
                dd = op & 0xFFF; dd = (dd - 4096 if dd & 0x800 else dd) * 2 + 4
                def h(c, pc, slot): c.PR = pc + 4; c.step(pc + 2, True); return pc + dd
            elif op >> 8 == 0xC8:
                def h(c, pc, slot): c.T = int((c.r[0] & d) == 0); return pc + 2
            elif op >> 8 == 0xC9:
                def h(c, pc, slot): c.setr(0, c.r[0] & d); return pc + 2
            elif op >> 8 == 0xCB:
                def h(c, pc, slot): c.setr(0, c.r[0] | d); return pc + 2
            elif op & 0xF00F == 0xF004:
                def h(c, pc, slot): c.T = int(c.fr[n] == c.fr[m]); return pc + 2
            elif op & 0xF00F == 0xF006:
                def h(c, pc, slot): c.setf(n, b2f(c.mem(c.r[0] + c.r[m], 4))); return pc + 2
            elif op & 0xF00F == 0xF007:
                def h(c, pc, slot): c.wmem(c.r[0] + c.r[n], f2b(c.fr[m])); return pc + 2
            elif op in (0x0018, 0x0008):
                t = int(op == 0x0018)
                def h(c, pc, slot): c.T = t; return pc + 2
            elif op & 0xF0FF == 0x0029:
                def h(c, pc, slot): c.setr(n, c.T); return pc + 2
            elif op & 0xF0FF == 0x4000:
                def h(c, pc, slot): c.setr(n, c.r[n] << 1); return pc + 2
            elif op & 0xF0FF == 0x4001:
                def h(c, pc, slot): c.T = c.r[n] & 1; c.setr(n, c.r[n] >> 1); return pc + 2
            elif op & 0xF0FF == 0x4009:                                                      # shlr2
                def h(c, pc, slot): c.setr(n, c.r[n] >> 2); return pc + 2
            elif op & 0xF00F == 0xF003:                                                      # fdiv FRm,FRn
                def h(c, pc, slot): c.setf(n, c.fr[n] / c.fr[m] if c.fr[m] else float("inf")); return pc + 2
            elif op & 0xF0FF == 0x4008:
                def h(c, pc, slot): c.setr(n, c.r[n] << 2); return pc + 2
            elif op & 0xF0FF == 0x4018:
                def h(c, pc, slot): c.setr(n, c.r[n] << 8); return pc + 2
            elif op & 0xF0FF == 0x4010:
                def h(c, pc, slot): c.setr(n, c.r[n] - 1); c.T = int(c.r[n] == 0); return pc + 2
            elif op & 0xF00F == 0x6007:
                def h(c, pc, slot): c.setr(n, ~c.r[m]); return pc + 2
            elif op & 0xF00F == 0x3008:
                def h(c, pc, slot): c.setr(n, c.r[n] - c.r[m]); return pc + 2
            elif op & 0xF00F == 0x2009:
                def h(c, pc, slot): c.setr(n, c.r[n] & c.r[m]); return pc + 2
            elif op & 0xF00F == 0x200B:
                def h(c, pc, slot): c.setr(n, c.r[n] | c.r[m]); return pc + 2
            elif op & 0xF00F == 0x2006:
                def h(c, pc, slot): v = c.r[m]; c.setr(n, c.r[n] - 4); c.wmem(c.r[n], struct.pack('>I', v)); return pc + 2
            elif op & 0xF00F == 0x6006:
                def h(c, pc, slot):
                    v = struct.unpack('>I', c.mem(c.r[m], 4))[0]
                    if n != m: c.setr(m, c.r[m] + 4)
                    c.setr(n, v); return pc + 2
            elif op & 0xF0FF == 0x0002:
                def h(c, pc, slot): c.setr(n, getattr(c, 'SR', 0)); return pc + 2
            elif op & 0xF0FF == 0x400E:
                def h(c, pc, slot): c.SR = c.r[n] & 0x3F3; return pc + 2
            elif op & 0xF00F == 0x2002:
                def h(c, pc, slot): c.wmem(c.r[n], struct.pack('>I', c.r[m])); return pc + 2
            elif op >> 12 == 0x1:
                def h(c, pc, slot): c.wmem(c.r[n] + x * 4, struct.pack('>I', c.r[m])); return pc + 2
            elif op >> 12 == 0x5:
                def h(c, pc, slot): c.setr(n, struct.unpack('>I', c.mem(c.r[m] + x * 4, 4))[0]); return pc + 2
            elif op & 0xF00F == 0x6004:
                def h(c, pc, slot):
                    c.setr(n, c.sx8(c.mem(c.r[m], 1)[0]))
                    if n != m: c.setr(m, c.r[m] + 1)
                    return pc + 2
            elif op & 0xF0FF == 0x405A:
                def h(c, pc, slot): c.FPUL = c.r[n]; return pc + 2
            elif op & 0xF0FF == 0xF02D:
                def h(c, pc, slot): c.setf(n, float(c.s32(c.FPUL))); return pc + 2
            else:
                return super().decode(op)
            return h
    _CPU.append(X); return X


def selftest(rom, A):
    E = _load('tests/sh2emu.py', 'sh2emu'); f2b, b2f = E.f2b, E.b2f
    A = placed(rom, A); X, N = _cpu(), where(A)

    rom = bytearray(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    R = lambda a, n: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
    fails = []
    def check(name, ok, info=''):
        if not ok: fails.append(f'FAIL  {name} {info}')
    code, L = assemble(A)
    psup, pdata = struct.unpack_from('>2I', rom, N.PREV_SUP)
    prev_task = struct.unpack_from('>I', rom, N.PREV_TASK)[0]
    BUF = 0xFFFFE100
    def data(pid):
        """-> ('pass', None) handed on, or ('here', bytes)"""
        S(BUF, b'\xAA' * 8)
        c = X(rom, ram); c.r[4], c.r[5], c.r[15] = pid, BUF, 0xFFFFE000
        c.call(L['DATA3'], stop_at=pdata)
        assert c.r[15] == 0xFFFFE000, 'stack'
        if c.stopped: return 'pass', None
        return 'here', R(BUF, c.r[0])
    def sup(pid):
        c = X(rom, ram); c.r[4], c.r[5], c.r[15] = 1, pid, 0xFFFFE000
        c.call(L['SUP3'], stop_at=psup)
        return 'pass' if c.stopped else c.r[0]
    def task(n=1, sp=0xFFFFE000):
        for _ in range(n):
            c = X(rom, ram); c.r[15] = sp
            c.call(L['TASK3'], stop_at=prev_task)
            assert c.r[15] == sp and c.tr <= {0, 1, 2, 3, 15} and c.tf <= set(range(4)), (c.tr, c.tf)
    def cmd(pid):
        data(PID_ARM); return decode_status(data(pid)[1])
    st = lambda: decode_status(data(PID_STATUS)[1])
    kam = lambda: R(K, 12)
    def kam_ok():
        b = kam(); x = R(K + 0x30, 2)
        return struct.unpack('>H', b[:2])[0] == KAM_SIG and struct.unpack('>H', b[10:12])[0] == (~(sum(b[:10]) + sum(x))) & 0xFFFF
    sw = lambda: struct.unpack('>H', R(SW, 2))[0]
    fl = lambda off: b2f(R(K + off, 4))
    def setf(a, v): rom[a:a + 4] = f2b(v)
    setf(A['fuel_cut_rpm'], 7200.0); setf(IG.TBL['OFS'], -300.0); setf(TBL_FS, 6000.0); setf(IG.TBL['VSPLIT'], 10.0)

    # ---- hooks
    check('hooks in place', struct.unpack_from('>2I', rom, OB.ORIG_SUP) == (L['SUP3'], L['DATA3'])
          and all(struct.unpack_from('>I', rom, p)[0] == L['TASK3'] for p in _task_pointers_any(rom, A, L)))
    # ---- PIDs
    check('SUP answers ours, passes others', sup(0xC1) == 0 and sup(0xDE) == 0 and sup(0x85) == 0 and sup(0x9B) == 0
          and sup(0xCA) == 0 and sup(0xCC) == 0 and sup(0xA1) == 0 and sup(0xB5) == 0
          and sup(0x0C) == 'pass' and sup(0xE9) == 'pass' and sup(0x80) == 'pass' and sup(0xA0) == 'pass' and sup(0xC0) == 'pass'
          and sup(0x9C) == 'pass' and sup(0xB6) == 'pass' and sup(0xCD) == 'pass')
    check('unknown PIDs reach the next handler (other add-ons, the factory)', data(0x0C)[0] == 'pass' and data(0xEC)[0] == 'pass')
    # ---- fresh RAM: power-up
    task()
    check('power-up with an empty KAM: flashed settings, KAM valid', kam_ok() and kam()[:12] == bytes(rom[N.DEF_KAM:N.DEF_KAM + 12]))
    s0 = st()
    check('status: installed bits; "file settings in use" after a reset', not s0['kam_valid'] and s0['installed'] >= {'lc'}, str(s0))
    # ---- arming
    before = kam()
    data(0xC3); data(0xC9); data(0x85)
    check('commands without DE change nothing', kam() == before)
    for pid in range(1, 256):
        data(pid)
    for a in range(1, 256, 6):
        for pid in range(a, min(a + 6, 256)): data(pid)
    check('a sweep of every PID (one at a time and ascending in sixes) changes nothing', kam() == before)
    data(PID_ARM); data(0x0C); data(0xC3)
    check('DE then another PID then a command: disarmed', kam() == before)
    data(PID_ARM); task(ARM_CALLS + 1); data(0xC3)
    check('DE expires after ~0.1 s', kam() == before)
    # ---- switches
    s = cmd(0xC2); task()
    check('autoblip off: KAM bit 0, rev-match switch word off', not s['autoblip'] and sw() == SW_OFF and kam_ok())
    check('  after a change the status says the settings are the user\'s (valid)', st()['kam_valid'])
    en_up = bytes(rom[RV.TBL['EN']:RV.TBL['EN'] + 4]) + bytes(rom[RV.TBL['UPEN']:RV.TBL['UPEN'] + 4])
    check('  rev-match master Enable and upshift hold untouched', en_up == bytes(rom[RV.TBL['EN']:RV.TBL['EN'] + 4]) +
          bytes(rom[RV.TBL['UPEN']:RV.TBL['UPEN'] + 4]))
    s = cmd(0xC3); task()
    check('autoblip on', s['autoblip'] and sw() == SW_ON)
    S(SW, struct.pack('>H', SW_OFF)); task()
    check('brake-tap gesture switches it off: KAM follows', not st()['autoblip'] and kam_ok())
    S(LY.RAM_REVMATCH[0], struct.pack('>H', 270))               # the hold timer as rev-match leaves it with the clutch up
    S(A['clutch'], b'\x01'); cmd(0xC3); task()
    check('autoblip change waits while the clutch is down', sw() == SW_OFF and 'autoblip' in st()['pending'])
    S(A['clutch'], b'\x00'); task()
    check('  and applies when the clutch comes up', sw() == SW_ON and not st()['pending'])
    # LC
    s = cmd(0x86); cmd(0xC9); task()
    check('LC 4500 on: the Launch RPM copy = 4500', s['lc_rpm'] == 4500 and fl(0x14) == 4500.0, f'{fl(0x14)}')
    check('LC 7000 refused (fuel cut 7200 - 300 = 6900)', cmd(0x8B)['lc_rpm'] == 4500)
    S(A['clutch'], b'\x01'); S(A['speed'], f2b(0.0)); cmd(0x87); task()
    check('LC RPM change waits while launch is held (clutch in, standing)', fl(0x14) == 4500.0 and 'lc' in st()['pending'])
    S(A['clutch'], b'\x00'); task()
    check('  and applies at clutch-up', fl(0x14) == 5000.0 and not st()['pending'])
    cmd(0xC8); task()
    check('LC off: copy 0', fl(0x14) == 0.0 and not st()['lc'])
    # FFS
    cmd(0xC7); task()
    check('FFS on: Flat Shift RPM copy = flashed 6000', fl(0x18) == 6000.0 and st()['ffs'])
    S(IG.RAM_LATCH, b'\x01'); cmd(0xC6); task()
    check('FFS change waits while the ignition cut is cutting', fl(0x18) == 6000.0 and 'ffs' in st()['pending'])
    S(IG.RAM_LATCH, b'\x00'); task()
    check('  then off: copy 0', fl(0x18) == 0.0)
    setf(TBL_FS, 0.0); cmd(0xC7); task()
    check('FFS on refused while the flashed Flat Shift RPM is 0', not st()['ffs'] and fl(0x18) == 0.0); setf(TBL_FS, 6000.0)
    # how hard you brake for a blip
    s0 = st(); want = max(0.0, min(40.0, _f(rom, TBL_DEC)))
    check('MinDecel: the file\'s own at first', s0['decel'] is not None and abs(s0['decel'] - want) <= 0.2 and abs(fl(0x1C) - want) < 0.02, f"{s0['decel']} {fl(0x1C)} {want}")
    for v in DECELS:
        s = cmd(cmd_decel(v)); task()
        if s['decel'] != v or abs(fl(0x1C) - v) > 1e-5 or not kam_ok(): check(f'MinDecel {v}: read back, in the copy, KAM valid', False, f"{s['decel']} {fl(0x1C)}")
    s1 = cmd(cmd_decel(6)); task()
    check('  the other settings are left alone', {k: v for k, v in s1.items() if k not in ('decel', 'kam_valid')} == {k: v for k, v in s0.items() if k not in ('decel', 'kam_valid')}, f'{s0} {s1}')
    data(cmd_decel(9)); task(); check('  unarmed command: no change', st()['decel'] == 6 and fl(0x1C) == 6.0)
    cmd(0xC5); task(); check('rotational idle trigger on', R(RI_TCS, 1) == b'\x01'); cmd(0xC4); task(); check('  and off', R(RI_TCS, 1) == b'\x00')
    # ---- overrun crackle: switch, time after lift-off, strength (status PID C0; commands answer it)
    if overrun_in(rom):
        ov = lambda: decode_ov(data(PID_OV)[1])
        def ovcmd(pid): data(PID_ARM); return decode_ov(data(pid)[1])
        o0 = ov()
        check('overrun: installed, the file\'s settings', o0['installed'] and o0['dur'] == round(_f(rom, OV.TBL['DUR']) * 2) / 2, o0)
        task(); check('  copies the overrun patch reads = the KAM values', fl(0x3C) == o0['dur'] and fl(0x38) == o0['str']
                      and fl(0x34) == (1.0 if o0['on'] else 0.0), f'{fl(0x34)} {fl(0x38)} {fl(0x3C)}')
        o = ovcmd(0xCA); task(); check('  off: enable copy 0', not o['on'] and fl(0x34) == 0.0 and kam_ok())
        o = ovcmd(0xCB); task(); check('  on: enable copy 1', o['on'] and fl(0x34) == 1.0 and kam_ok())
        o = ovcmd(cmd_ov_dur(4.5)); task(); check('  time 4.5 s', o['dur'] == 4.5 and abs(fl(0x3C) - 4.5) < 1e-6 and kam_ok(), o)
        o = ovcmd(cmd_ov_dur(0.5)); task(); check('  time 0.5 s', o['dur'] == 0.5 and abs(fl(0x3C) - 0.5) < 1e-6)
        o = ovcmd(cmd_ov_str(100)); task(); check('  strength 100 %', o['str'] == 100 and fl(0x38) == 100.0 and kam_ok(), o)
        o = ovcmd(cmd_ov_str(0)); task(); check('  strength 0 %', o['str'] == 0 and fl(0x38) == 0.0)
        o = decode_ov(data(cmd_ov_str(70))[1]); check('  unarmed command: no change', o['str'] == 0, o)
        st0 = st(); ovcmd(cmd_ov_str(60)); check('  overrun commands leave the other switches alone', st() == st0)
        keep2 = bytes(R(K, 0x40))
        ram2 = bytearray(0x10000); ram2[K - 0xFFFF0000:K - 0xFFFF0000 + 0x40] = keep2; ram[:] = ram2; task()
        o = ov(); check('  key-off and on: overrun settings kept', o['str'] == 60 and o['dur'] == 0.5 and o['on'], o)
        S(K + 0x31, bytes([33])); task(); check('  a changed byte at +31 breaks the checksum: the file\'s settings', not st()['kam_valid'], ov())
    # ---- the car : KAM full of junk and rev-match's switch word already set (RAM kept through the flash)
    keep_ram = bytes(ram)
    kk = K - 0xFFFF0000
    ram[kk:kk + 0x30] = bytes([0xA3, 0x5A, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x08, 0xA5, 0xF9, 0x58]) + bytes(0x24)
    S(SW, struct.pack('>H', SW_ON)); task()
    j = st()
    check('junk KAM with the switch word already set: the file\'s settings load', kam() == bytes(rom[N.DEF_KAM:N.DEF_KAM + 12])
          and j['lc_rpm'] == rom[N.DEF_KAM + 4] << 8 | rom[N.DEF_KAM + 5], j)
    cmd(0x82); task(); task()
    check('junk KAM: a change then sticks', kam_ok() and st()['lc_rpm'] == 2500, st())
    ram[:] = keep_ram
    # ---- KAM: key-off and corruption (+0..+0B and +30 +31 are all in the checksum)
    keep = kam()
    KL = 0x32
    ram2 = bytearray(0x10000); ram2[K - 0xFFFF0000:K - 0xFFFF0000 + KL] = ram[K - 0xFFFF0000:K - 0xFFFF0000 + KL]; ram[:] = ram2     # power cycle: KAM kept
    task()
    check('key-off and on: KAM kept, every switch restored', kam() == keep and sw() == (SW_ON if keep[3] & 1 else SW_OFF)
          and fl(0x14) == (keep[4] << 8 | keep[5] if keep[3] & 8 else 0) and fl(0x1C) == (keep[6] << 8 | keep[7]) / DECEL_X and st()['kam_valid'])      # kept, not reloaded from flash
    ram2 = bytearray(0x10000); ram2[K - 0xFFFF0000:K - 0xFFFF0000 + KL] = ram[K - 0xFFFF0000:K - 0xFFFF0000 + KL]; ram2[K - 0xFFFF0000 + 0x0A] ^= 0x55; ram[:] = ram2
    task()
    check('a torn / corrupt KAM block: back to the flashed settings', kam() == bytes(rom[N.DEF_KAM:N.DEF_KAM + 12])
          and not st()['kam_valid'])
    cmd(0xC8); cmd(0x82)
    keep = kam(); old_id = rom[N.DEF_KAM + 9]; rom[N.DEF_KAM + 9] = (old_id % 255) + 1          # another file flashed
    ram2 = bytearray(0x10000); ram2[K - 0xFFFF0000:K - 0xFFFF0000 + KL] = ram[K - 0xFFFF0000:K - 0xFFFF0000 + KL]; ram[:] = ram2
    task()
    check('KAM made for a different file: the new file\'s settings, not the old ones', kam() == bytes(rom[N.DEF_KAM:N.DEF_KAM + 12])
          and kam() != keep); rom[N.DEF_KAM + 9] = old_id
    # ---- preemption: the engine task (with a brake-tap) interrupting a command at every instruction
    def preempt_sweep(pid):
        bad = []
        for k in range(1, 400):
            data(0xC3 if pid != 0xC3 else 0xC2); task(); S(SW, struct.pack('>H', SW_ON)); task()   # known start
            data(PID_ARM)
            c = X(rom, ram); c.r[4], c.r[5], c.r[15] = pid, BUF, 0xFFFFE000; c.PR = 0xDEAD0
            pc, n = L['DATA3'], 0
            while pc != 0xDEAD0 and n < k: pc = c.step(pc); n += 1
            if pc == 0xDEAD0: break
            tapped = (getattr(c, 'SR', 0) >> 4) & 0xF != 15              # interrupts open here: the task may run now
            if tapped:
                S(SW, struct.pack('>H', SW_OFF)); task(sp=c.r[15] - 0x100)   # brake taps switch autoblip off (its own stack below)
            while pc != 0xDEAD0: pc = c.step(pc)
            if not tapped: S(SW, struct.pack('>H', SW_OFF))                  # masked: the tap comes right after
            task()
            if not kam_ok() or sw() != SW_OFF or st()['autoblip']: bad.append(k)
        return bad
    bad = preempt_sweep(0x85)
    check('a brake-tap during an LC RPM command, at every instruction: KAM stays valid and the tap holds', not bad, str(bad[:5]))
    # ---- redirected literals
    m, tcs = _redirect_map(A)
    la = [at for a0, a1 in redirect_areas() for at in range(a0, a1, 4) if struct.unpack_from('>I', rom, at)[0] == TBL_LA]
    check('no literal in the patches still reads the flashed Launch RPM', not la, str([hex(x) for x in la]))
    de = [at for a0, a1 in DEC_AREAS for at in range(a0, a1, 4) if struct.unpack_from('>I', rom, at)[0] == TBL_DEC]
    n = sum(struct.unpack_from('>I', rom, at)[0] == K + 0x1C for a0, a1 in DEC_AREAS for at in range(a0, a1, 4))
    check('MinDecel is read from the copy, nowhere from the file', not de and n >= 1, f'{[hex(x) for x in de]} {n}')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


def _task_pointers_any(rom, A, L):
    cands = list(A.get('task_literals') or []) + [TC.TBL['NEXT'], RI.TASK_NEXT, 0xFCC70]
    return [p for p in cands if struct.unpack_from('>I', rom, p)[0] == L['TASK3']]


# ---------------------------------------------------------------- wiring into the app
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate (outermost: attach after every other add-on). st['want'] = {} to
    install (or keep), None = keep what the file has, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A)
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want']
        if want is None: want = {} if had else None
        if want is not None and want is not False and supported(A):
            try:
                notes += install(rom, A, want)
            except AssertionError as e:
                notes.append(f'live switches not installed: {e}')
        elif had:
            notes.append('live switches removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['livesw'] = installed(rom, A)
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['live switches'] = selftest(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


# ---------------------------------------------------------------- an emulated ECU for the app tests
class EmuEcu:
    """answers mode $01 requests by running the installed live-switches code (and one task call per request) in the
    emulator. request(payload) -> reply bytes, like the J2534 / OBDX links. For tests only."""
    def __init__(self, rom, A):
        A = placed(rom, A); self.rom, self.A = bytearray(rom), A
        self.X = _cpu(); self.ram = bytearray(0x10000)
        N, self.L = where(A), assemble(A)[1]
        self.psup, self.pdata = struct.unpack_from('>2I', self.rom, N.PREV_SUP)
        self.prev_task = struct.unpack_from('>I', self.rom, N.PREV_TASK)[0]
        self.task()

    def version(self): return 'emulated ECU'

    def task(self):
        c = self.X(self.rom, self.ram); c.r[15] = 0xFFFFE000
        c.call(self.L['TASK3'], stop_at=self.prev_task)

    def _data(self, pid):
        buf = 0xFFFFE100
        c = self.X(self.rom, self.ram); c.r[4], c.r[5], c.r[15] = pid, buf, 0xFFFFE000
        c.call(self.L['DATA3'], stop_at=self.pdata)
        if c.stopped: return None
        return bytes(self.ram[buf - 0xFFFF0000:buf - 0xFFFF0000 + c.r[0]])

    def request(self, payload, timeout_ms=500):
        payload = bytes(payload)
        if payload[:1] != b'\x01': return None
        out = b'\x41'
        for pid in payload[1:]:
            b = self._data(pid)
            if b is not None: out += bytes([pid]) + b
        self.task()
        return out


# ---------------------------------------------------------------- Windows tab
class _Slider:
    """a themed slider (ttk.Scale, like the Patch tab's) that snaps to `res`, with its value shown beside it.
    set / get / config(state=) / bind / has_focus, as the Live tab needs"""
    def __init__(self, parent, lo, hi, res, unit, length, fmt='{:g}'):
        import tkinter as tk
        from tkinter import ttk
        import theme as T
        self.lo, self.hi, self.res, self.fmt, self.unit = lo, hi, res, fmt, unit
        self.var = tk.DoubleVar(value=lo)
        self.frame = ttk.Frame(parent, style='Live.TFrame')
        self.scale = ttk.Scale(self.frame, from_=lo, to=hi, variable=self.var, orient='horizontal', length=length,
                               command=lambda v: self._snap())
        self.scale.pack(side='left')
        self.val = ttk.Label(self.frame, text='-', style='LiveVal.TLabel', width=8)
        self.val.pack(side='left', padx=(T.px(10), 0))
        self.scale.state(['disabled'])

    def _snap(self):
        v = round((self.var.get() - self.lo) / self.res) * self.res + self.lo
        v = min(self.hi, max(self.lo, round(v, 3)))
        if abs(self.var.get() - v) > 1e-9: self.var.set(v)
        self.val.config(text=self.fmt.format(v) + ' ' + self.unit)

    def set(self, v): self.var.set(v); self._snap()
    def say(self, text): self.val.config(text=text)               # until it is moved
    def get(self): return self.var.get()
    def bind(self, *a): self.scale.bind(*a)
    def grid(self, **kw): self.frame.grid(**kw)
    def has_focus(self, app): return app.focus_get() is self.scale

    def config(self, state=None, **kw):
        if state is not None: self.scale.state(['!disabled'] if state == 'normal' else ['disabled'])
    configure = config


class LiveTab:
    try:
        import theme as _T
        GREEN, GREY, AMBER, OFF = _T.ACCENT, _T.RAISED, _T.EDITED, _T.SURFACE  # on / off / waiting / not in the file
    except ImportError:
        GREEN = GREY = AMBER = OFF = ''

    def __init__(self, app):
        import tkinter as tk
        from tkinter import ttk
        import theme as T
        self.T = T
        self.app, self.status, self.busy = app, None, False
        st = ttk.Style(app)
        st.configure('Live.TFrame', background=T.SURFACE)
        st.configure('Live.TLabel', background=T.SURFACE, foreground=T.TEXT2)
        st.configure('LiveVal.TLabel', background=T.SURFACE, foreground=T.TEXT, font=('Segoe UI Semibold', 10))
        st.configure('LiveTitle.TLabel', background=T.SURFACE, foreground=T.TEXT, font=('Segoe UI Semibold', 12))
        st.configure('Live.TButton', padding=(T.px(10), T.px(4)))
        st.configure('LiveOn.TButton', padding=(T.px(10), T.px(4)))
        f = ttk.Frame(app.nb); app.nb.add(f, text=' Live switches ')
        self.frame = f
        ttk.Label(f, text='Switch patches while the car runs. The ECU remembers them in keep-alive RAM (a battery '
                          'disconnect or a flash goes back to the file\'s settings). Only what the file in the car '
                          'has is shown.', style='Hint.TLabel', wraplength=T.px(820)
                  ).pack(anchor='w', padx=T.px(12), pady=(T.px(10), T.px(6)))
        body = ttk.Frame(f); body.pack(fill='x', padx=T.px(12))
        L = T.px(360)

        def card(title, button=True):
            c = tk.Frame(body, bg=T.SURFACE, highlightbackground=T.BORDER, highlightthickness=1)
            c.pack(fill='x', pady=(0, T.px(8)))
            hdr = tk.Frame(c, bg=T.SURFACE); hdr.pack(fill='x', padx=T.px(12), pady=T.px(8))
            ttk.Label(hdr, text=title, style='LiveTitle.TLabel').pack(side='left')
            def make(text='-', width=18):
                return tk.Button(hdr, text=text, width=width, font=('Segoe UI Semibold', 11), relief='flat', bd=0, cursor='hand2',
                                 bg=self.OFF, fg=T.MUTED, activebackground=T.HOVER, activeforeground=T.TEXT,
                                 disabledforeground=T.MUTED, state='disabled', padx=T.px(10), pady=T.px(6))
            if button: b = make(); b.pack(side='right')
            else: b = make                                # the caller makes its own buttons (multimap)
            sub = ttk.Frame(c, style='Live.TFrame'); sub.pack(fill='x', padx=T.px(12), pady=(0, T.px(8)))
            self.cards.append(c); c.pack_forget()     # shown once the ECU says it has it
            return b, sub
        self.cards, self.have_, self.absent, self.shown, self._pt = [], {}, {}, [], None      # see _have / _layout
        self.add_card = card
        self.parts = []                               # the other add-ons' cards, see add_part

        def row(sub, r, label, slider):
            t = ttk.Label(sub, text=label, style='Live.TLabel', width=24); t.grid(row=r, column=0, sticky='w', pady=T.px(2))
            slider.grid(row=r, column=1, sticky='w'); return t

        self.buttons, self.card_of = {}, {}
        for n in NAMES:
            if n == 'rotidle': continue                   # withdrawn
            b, sub = card(LABELS[n]); b.config(command=lambda n=n: self.press(n)); self.buttons[n] = b; self.card_of[n] = sub.master
            if n == 'autoblip':
                self.dec_scale = _Slider(sub, 0, 15, 1, 'km/h/s', L, '{:.0f}')
                self.dec_row = (row(sub, 0, 'Blip only when braking over', self.dec_scale), self.dec_scale.frame); self.dec_scale.bind('<ButtonRelease-1>', lambda e: self.apply_decel())
                self.dec_note = ttk.Label(sub, text='', style='Live.TLabel'); self.dec_note.grid(row=1, column=0, columnspan=2, sticky='w')
            if n == 'lc':
                self.lc_scale = _Slider(sub, 2000, 7000, 500, 'rpm', L, '{:.0f}')
                row(sub, 0, 'Launch RPM', self.lc_scale); self.lc_scale.bind('<ButtonRelease-1>', lambda e: self.apply_lc())
        # overrun crackle: on / off, how long after lifting off, how hard
        self.ov_button, sub = card('Overrun crackle'); self.ov_button.config(command=self.press_ov)
        self.ov_dur = _Slider(sub, 0.5, 5.0, 0.5, 's', L, '{:.1f}')
        row(sub, 0, 'Time after lift-off', self.ov_dur); self.ov_dur.bind('<ButtonRelease-1>', lambda e: self.apply_ov_dur())
        self.ov_str = _Slider(sub, 0, 100, 10, '%', L, '{:.0f}')
        row(sub, 1, 'Strength', self.ov_str); self.ov_str.bind('<ButtonRelease-1>', lambda e: self.apply_ov_str())
        self.card_of['ov'] = sub.master
        self.msg = ttk.Label(f, text='Not connected (connect in tab 1).', style='Hint.TLabel', wraplength=T.px(820))
        self.msg.pack(anchor='w', padx=T.px(12), pady=(T.px(2), T.px(8)))
        app.after(1000, self._tick)

    def add_part(self, card, sub):
        """another add-on's card: card.poll(request, lock) after each read (worker thread) sets card.state (None: not in
        the file on this ECU) and card.err; card.show() after each redraw; sub: the frame add_card gave"""
        self.parts.append((card, sub.master))

    GONE = 3                                          # this many "not in the file" answers in a row hide a card again

    def _have(self, c, has):
        """has: True / False (the ECU says it hasn't got it) / None (no answer: the card stays as it is)"""
        if has: self.have_[c], self.absent[c] = True, 0
        elif has is False:
            self.absent[c] = self.absent.get(c, 0) + 1
            if self.absent[c] >= self.GONE: self.have_[c] = False

    def _layout(self):
        """only the cards of what the file in the car has, always in the same order"""
        want = [c for c in self.cards if self.have_.get(c)]
        if want == self.shown: return
        for c in self.shown: c.pack_forget()
        for c in want: c.pack(fill='x', pady=(0, self.T.px(8)))
        self.shown = want

    def _paint(self, b, state, text):
        """state: 'on' / 'off' / 'wait' / None (not in the file or not connected)"""
        T = self.T
        bg, fg = {'on': (self.GREEN, '#1F1E1D'), 'off': (self.GREY, T.TEXT), 'wait': (self.AMBER, '#1F1E1D')}.get(state, (self.OFF, T.MUTED))
        b.config(state='normal' if state else 'disabled', bg=bg, fg=fg, text=text,
                 activebackground={'on': T.ACCENT_HOVER, 'wait': self.AMBER}.get(state, T.HOVER),
                 activeforeground=fg if state in ('on', 'wait') else T.TEXT)

    def _client(self):
        pt = self.app.pt
        return LiveClient(pt.request, getattr(self.app, 'lock', None)) if pt else None

    def _run(self, fn):
        cl = self._client()
        if cl is None: self.show(None, None); return
        self.busy = True
        def done(st, err):
            self.busy = False; self.show(st, err)
        def job():
            try:
                return fn(cl)
            finally:
                for c, _ in self.parts: c.poll(cl.req, cl.lock)
        self.app.work(job, done=done)

    def refresh_now(self):
        def read(cl):
            try: return cl.status()
            except NotInFile: return False
        self._run(read)

    def _tick(self):
        try:
            visible = str(self.app.nb.select()) == str(self.frame)
            if not self.busy and (visible or self.status is not None and not self.app.pt): self.refresh_now()
        finally:
            self.app.after(1000, self._tick)

    def press(self, n):
        if not self.status: return
        on = not self.status[n]
        self._run(lambda cl: cl.set_switch(n, on))

    def apply_lc(self): v = int(self.lc_scale.get()); self._run(lambda cl: cl.set_lc_rpm(v))
    def apply_decel(self): v = int(round(self.dec_scale.get())); self._run(lambda cl: cl.set_decel(v))

    def press_ov(self):
        ov = (self.status or {}).get('ov')
        if not ov: return
        on = not ov['on']; self._run(lambda cl: cl.set_ov(on))

    def apply_ov_dur(self): v = round(float(self.ov_dur.get()) * 2) / 2; self._run(lambda cl: cl.set_ov_dur(v))
    def apply_ov_str(self): v = int(round(float(self.ov_str.get()) / 10) * 10); self._run(lambda cl: cl.set_ov_str(v))

    def show(self, st, err):
        """st: the live switches' status, False: not in the file on this ECU, None: not read (err says why)"""
        none, st = st is False, st or None
        if self.app.pt is not self._pt: self._pt = self.app.pt; self.have_.clear(); self.absent.clear(); self.status = None
        if st is not None and 'autoblip' not in st:          # an overrun command answers the overrun status only
            if self.status: self.status = dict(self.status, ov=st.get('ov'), raw=st.get('raw'))
            st = None
        if st is not None and 'ov' not in st and self.status: st = dict(st, ov=self.status.get('ov'))   # keep the last one
        if st is not None: self.status = st
        if self.app.pt is None: self.status = None
        for n, c in self.card_of.items():
            if none: self._have(c, False)
            elif st is None or self.status is None: continue
            elif n == 'ov': self._have(c, bool(_core.OV_ON and (st.get('ov') or {}).get('installed')))
            else: self._have(c, n in st['installed'])
        if none and not any(self.have_.get(c) for c in self.card_of.values()): self.status = None
        st = self.status
        for n, b in self.buttons.items():
            if not st or n not in st['installed']:
                self._paint(b, None, 'Not in this file' if st else 'Not connected'); continue
            pend = n in st['pending']
            self._paint(b, 'wait' if pend else 'on' if st[n] else 'off', 'WAITING' if pend else 'ON' if st[n] else 'OFF')
        live = bool(st)
        self.lc_scale.config(state='normal' if live else 'disabled')
        dec = (st or {}).get('decel') if 'autoblip' in (st or {}).get('installed', ()) else None
        self.dec_scale.config(state='disabled' if dec is None else 'normal')
        self.dec_note.config(text='0 = every braked downshift. Lower = blips with gentler braking.')
        if st:                                        # a file from before this setting: no slider
            for w in self.dec_row + (self.dec_note,): w.grid() if dec is not None else w.grid_remove()
        if dec is not None and not self.busy and not self.dec_scale.has_focus(self.app):
            self.dec_scale.set(dec)
            if dec > DECELS[-1]: self.dec_scale.say(f'{dec:g}: too high')
        if st:
            if not self.busy and not self.lc_scale.has_focus(self.app): self.lc_scale.set(st['lc_rpm'])
        ov = (st or {}).get('ov')
        if not st or not ov or not ov['installed']:
            self._paint(self.ov_button, None, 'Not in this file' if st else 'Not connected')
            for w in (self.ov_dur, self.ov_str): w.config(state='disabled')
        else:
            self._paint(self.ov_button, 'on' if ov['on'] else 'off', 'ON' if ov['on'] else 'OFF')
            for w in (self.ov_dur, self.ov_str): w.config(state='normal')
            if not self.busy and not self.ov_dur.has_focus(self.app): self.ov_dur.set(ov['dur'])
            if not self.busy and not self.ov_str.has_focus(self.app): self.ov_str.set(ov['str'])
        raw = f'   [{LiveClient.last}]' if LiveClient.last else ''
        on = self.app.pt is not None
        for c, card in self.parts:
            c.show()
            if on: self._have(card, True if c.state else None if c.err else False)
        self._layout()
        # a card not shown can't say its own error (a version this app doesn't know)
        hid = next((c.err for c, card in self.parts if c.err and not self.have_.get(card)), None) if on and not err else None
        self.msg.config(foreground=self.T.ERR if err or hid else self.T.MUTED,
                        text=(f'Error: {err or hid}{raw}' if err or hid else
                              'Not connected (connect in tab 1).' if not on else
                              'Nothing in the car\'s file can be switched from here. Live switches and the other extras are in '
                              '2. Patch my ECU file.' if not self.shown else
                              'Connected. ' + ('' if not st or st['kam_valid'] else 'ECU memory was reset: the file\'s settings are in use. ')
                              + ('Amber = waiting until that feature is idle.' if st and st['pending'] else '') + (raw if st else '')))


def attach(app):
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()
    if not hasattr(app, 'nb'): return
    app.live = LiveTab(app)
    if not hasattr(app, 'make_section'): return
    # ---- Patch tab: install / keep it in the file
    app.lsw_on = tk.BooleanVar(value=False)
    fr = app.make_section('livesw', 'Live switches from the apps - needs OBD live data, rev-match, the ignition '
                          'cut and smart flat shift', app.lsw_on).content
    ttk.Label(fr, text='Switch autoblip (and how hard you must brake for it), smart flat-foot shift, launch '
                       'control (with its RPM) and overrun crackle (with its time and strength) from the Live switches tab while the car runs. The '
                       'ECU remembers them in keep-alive RAM; a battery disconnect or a flash goes back to this file\'s '
                       'settings.', style='Hint.TLabel', wraplength=760).grid(
        row=0, column=0, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def ri_note(*_):
        if not hasattr(app, 'ri_note'): return
        app.ri_note.config(text=('Switched on and off from the Live switches tab: no TCS byte needed. ' if app.lsw_on.get() else '') + app.ri_note_default)
    app.lsw_on.trace_add('write', ri_note)

    def set_defaults(stt=None):
        _set_defaults(stt)
        app.lsw_on.set(bool((stt or {}).get('livesw')))
        ri_note()

    def save_patched():
        st['want'] = {} if app.lsw_on.get() else False
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
