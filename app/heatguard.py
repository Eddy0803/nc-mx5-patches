"""Heat guard (LFJ1EE, and every calibration ported for the Ford-derived extras; the addresses below are LFJ1EE's): one shared allowance, in seconds, for everything that burns fuel late or
sends it unburnt into the exhaust.

It does not guess a catalyst temperature: the factory model (FFFF7768) doesn't see skipped sparks and takes an overrun with
crackle for a fuel cut, and it is made for the stock exhaust. It only limits how much heat-making there is in a row:
  running    each second costs: launch pops 1, flat-shift brap 1, Ford burble 0.5, flames 1
  otherwise  one second comes back for every EARN seconds with the engine running and the ignition cut not cutting
  used up    those four stop until RESUME seconds are back. The rev limiter, launch control and flat shift keep working
The weights and times are estimates, not measurements.

How it stops them (it writes their own state, every task call while locked; nothing of theirs is redirected):
  launch pops      time used in this clutch press = 99 s: the plain launch cut takes over, as at its own time limit
  brap             firings left = 0
  overrun crackle  disarmed, no time left
  flames           they read the lock themselves (flames.py) and stop, as at the end of their own budget

Where it hooks in: rev-match's exit literal (whatever it points to now: the shift controller or the clutch-slip code) ->
HEAT, which goes on to there. Time comes from TCNT0 (4 MHz), as in shiftctl.

PIDs: 76 seconds left (x10, for the datalog), 77 status for the apps: running | locked << 7, left x10, full x10.
Flash 0xE6600-0xE69FF. RAM FFFF3CD0-3CDF, keep-alive: switching the ignition off and on does not refill it.
"""
import os, struct

import core as _core
import sh2text
import lcpop as LP
import shiftctl as SH

FX, AD, LY, OB, RV = LP.FX, LP.AD, LP.LY, LP.OB, SH.RV
IG = LP.IG
OV = FX._load('scripts/build_overrun.py', 'build_overrun')

AREA, AREA_END = 0xE6600, 0xE6A00
VER, AT_CS, OLD_CS, PREV_SUP, PREV_DATA, INST = (AREA + 4 * i for i in range(6))       # INST: u32, which of them are in the file (bits as PARTS)
VERSION = 0x48454731                        # 'HEG1'
TBL = {k: AREA + 0x20 + 4 * i for i, k in enumerate(('FULL', 'EARN', 'RESUME', 'WPOP', 'WOV', 'WBRAP'))}
CODE = AREA + 0x40
DEFAULTS = {'FULL': 10.0, 'EARN': 5.0, 'RESUME': 3.0, 'WPOP': 1.0, 'WOV': 0.5, 'WBRAP': 1.0}
LIMITS = {'FULL': (3.0, 25.0), 'EARN': (1.0, 30.0), 'RESUME': (0.5, 10.0), 'WPOP': (0.1, 4.0), 'WOV': (0.1, 4.0),
          'WBRAP': (0.1, 4.0)}
NAMES = {'FULL': 'Heat-making allowed in a row (s)', 'EARN': 'Normal running to earn back 1 s (s)',
         'RESUME': 'Allowed again after earning back (s)', 'WOV': 'Ford burble counts as (x)'}
PARTS = ('launch pops', 'Ford burble', 'flat-shift brap', None, 'flames')         # INST / running bits 0-4 (bit 3 unused)
FL_VER, FL_VERSION, FL_S, FL_MAGIC = 0xE501C, 0x464C4D31, 0xFFFF3D00, 0x5F   # flames' version word and RAM (flames.py checks)
DRV_VER, DRV_VERSION = 0xE4000, 0x44525631    # drive control's Ford burble: it uses the overrun crackle's state block
S = 0xFFFF3CD0                              # +0 u8 0x48  +1 u8 locked  +2 u8 running bits  +3 u8 0xB7  +4 u32 tick  +8 f32 seconds left
S_END = S + 0x10
PIDS = (0x76, 0x77)
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'heat guard flash overlaps a public patch'
assert AREA_END <= SH.AREA and SH.S_END <= S and not set(PIDS) & set(SH.PIDS)

u32, f32 = LP.u32, LP.f32


def supported(A):
    return SH.supported(A)


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    def part(bit, at, test, w):
        """in the file and running -> fr9 += its cost, r6 |= bit"""
        return f'''    mov r5,r0
    tst #{1 << bit},r0
    bt p_{bit}
    li r1,{at}
{test}    bf p_{bit}
{k(w, 'fr0')}
    fadd fr0,fr9
    mov #{1 << bit},r0
    or r0,r6
p_{bit}:
'''
    b = lambda off, v: f'    mov.b @({off},r1),r0\n    cmp/eq #{v},r0\n'
    FLAMES_ON = f'''    li r3,FL_VER
    mov.l @r3,r0
    li r3,FL_VERSION
    cmp/eq r3,r0
    bf p_4
    mov.b @r1,r0
    cmp/eq #{FL_MAGIC},r0
    bf p_4
    mov.b @(1,r1),r0
    add #-1,r0
    extu.b r0,r0
    mov #2,r3
    cmp/hs r3,r0
    movt r0
    tst r0,r0
'''                                                     # flames in the file, memory good, state 1 (lift-off) or 2 (show burst)
    def stop(bit, at, body):
        return f'''    mov r5,r0
    tst #{1 << bit},r0
    bt s_{bit}
    li r1,{at}
{body}s_{bit}:
'''
    return f'''
; =============== HEAT: rev-match's way out. fr3, fr4 (rpm), fr5, fr8, r2 and PR are kept. Uses r0, r1, r3, r5-r7, fr0, fr1, fr6, fr7, fr9
HEAT:
    li r7,S
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(4,r7),r0
    mov.l r3,@(4,r7)
    sub r0,r3
    li r1,80000                 ; never more than 20 ms
    cmp/hi r1,r3
    bf h_dt
    mov r1,r3
h_dt:
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr0')}
    fmul fr0,fr7                ; fr7 = seconds since the last call
{k('T_FULL', 'fr1')}
    mov.l @r7,r0
    li r3,0xFF0000FF
    and r3,r0
    li r3,0x480000B7
    cmp/eq r3,r0
    bt h_ok
    mov.l r3,@r7                ; memory lost: full, not locked
h_full:
    fmov fr1,fr6
    bra h_have
    nop
h_ok:
    mov #8,r0
    fmov.s @(r0,r7),fr6
    fldi0 fr0
    fcmp/gt fr6,fr0             ; below 0
    bt h_zero
    fcmp/gt fr6,fr1             ; full > left (not a number: full)
    bf h_full
    bra h_have
    nop
h_zero:
    fmov fr0,fr6
h_have:                         ; fr6 = seconds left
    mov #0,r6
    fldi0 fr9
    li r1,INST
    mov.l @r1,r5
{k('C_500', 'fr0')}
    fcmp/gt fr0,fr4
    bt h_run
    bra h_lock                  ; engine not running: nothing changes
    nop
    .pool
h_run:
{part(0, 'POPS', b(5, 1), 'T_WPOP')}
{part(1, 'OVER', b(5, 0x5A), 'T_WOV')}
    bra h_run2
    nop
    .pool
h_run2:
{part(2, 'BRAPS', '    mov.b @(6,r1),r0' + chr(10) + '    tst r0,r0' + chr(10) + '    movt r0' + chr(10) + '    tst r0,r0' + chr(10), 'T_WBRAP')}
{part(4, 'FLS', FLAMES_ON, 'C_ONE')}
    tst r6,r6
    bt h_rest
    fmul fr7,fr9
    fsub fr9,fr6
    fldi0 fr0
    fcmp/gt fr0,fr6
    bt h_lock
    fmov fr0,fr6
    bra h_lock
    nop
h_rest:
    li r1,LATCH                 ; the limiter / launch cut is cutting: nothing comes back
    mov.b @r1,r0
    tst r0,r0
    bf h_lock
{k('T_EARN', 'fr0')}
    fdiv fr0,fr7
    fadd fr7,fr6
{k('T_FULL', 'fr1')}
    fcmp/gt fr1,fr6
    bf h_lock
    fmov fr1,fr6
h_lock:
    mov r6,r0
    mov.b r0,@(2,r7)
    mov #8,r0
    fmov.s fr6,@(r0,r7)
    fldi0 fr0
    fcmp/gt fr0,fr6
    bt h_some
    mov #1,r0                   ; used up
    mov.b r0,@(1,r7)
h_some:
    mov.b @(1,r7),r0
    tst r0,r0
    bt h_out
{k('T_RESUME', 'fr0')}
{k('T_FULL', 'fr1')}
    fcmp/gt fr1,fr0
    bf h_least
    fmov fr1,fr0                ; never more than the whole allowance
h_least:
    fcmp/gt fr6,fr0             ; RESUME > left: still locked
    bt h_stop
    mov #0,r0
    mov.b r0,@(1,r7)
h_out:
    li r1,OLD_CS
    mov.l @r1,r1
    jmp @r1
    nop
    .pool
h_stop:
{stop(0, 'POPS', f"""{k('C_99', 'fr0', 'r3')}    mov #12,r0
    fmov.s fr0,@(r0,r1)
""")}
{stop(1, 'OVER', """    mov #0,r0
    mov.b r0,@(4,r1)
    mov.b r0,@(5,r1)
    mov.l r0,@r1
""")}
{stop(2, 'BRAPS', """    mov #0,r0
    mov.b r0,@(6,r1)
""")}
    bra h_out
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

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, r6, fr0, fr1, fpul
DATA:
    extu.b r4,r0
    cmp/eq #{PIDS[0]},r0
    bt q_left
    cmp/eq #{PIDS[1]},r0
    bt q_stat
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
q_left:
    sts.l pr,@-r15
    li r1,S+8
    bsr TENTH
    nop
    mov.b r0,@r5
    lds.l @r15+,pr
    rts
    mov #1,r0
q_stat:
    sts.l pr,@-r15
    li r3,S
    mov.b @(1,r3),r0
    mov r0,r6
    mov.b @(2,r3),r0
    tst r6,r6
    bt q_s1
    or #0x80,r0
q_s1:
    mov.b r0,@r5
    li r1,S+8
    bsr TENTH
    nop
    mov.b r0,@(1,r5)
    li r1,T_FULL
    bsr TENTH
    nop
    mov.b r0,@(2,r5)
    lds.l @r15+,pr
    rts
    mov #3,r0
TENTH:                          ; r0 = [r1] x 10 as a byte, 0-255
    fmov.s @r1,fr0
{k('C_10', 'fr1', 'r2')}
    fmul fr1,fr0
{k('C_HALF', 'fr1', 'r2')}
    fadd fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt t_1
    fmov fr1,fr0
t_1:
{k('C_255', 'fr1', 'r2')}
    fcmp/gt fr1,fr0
    bf t_2
    fmov fr1,fr0
t_2:
    ftrc fr0,fpul
    sts fpul,r0
    rts
    nop
    .pool
'''


CONSTS = {'C_TICK': 2.5e-7, 'C_500': 500.0, 'C_99': 99.0, 'C_10': 10.0, 'C_HALF': 0.5, 'C_255': 255.0, 'C_ONE': 1.0}
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE
    if 'c' in _CACHE: return _CACHE['c']
    sym = dict(S=S, TCNT0=SH.TCNT0, INST=INST, OLD_CS=OLD_CS, PREV_SUP=PREV_SUP, PREV_DATA=PREV_DATA, POPS=LP.S, OVER=OV.RAM_STATE,
               BRAPS=FX.RAM, FLS=FL_S, FL_VER=FL_VER, FL_VERSION=FL_VERSION, LATCH=IG.RAM_LATCH, **{'T_' + k: a for k, a in TBL.items()})
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'heat guard code ends 0x{CODE + len(code):05X}'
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
    return out


def parts_in(rom, A):
    """which of them are in this file (bits as in PARTS)"""
    on = lambda a: f32(rom, a) > 0                                          # an erased table is not a number: False
    drv = u32(rom, DRV_VER) >> 8 == DRV_VERSION >> 8                        # 'DRV' + any version digit; off in the file, it can still be switched on live
    return (1 if LP.installed(rom, A) else 0) | (2 if rom[OV.CODE] != 0xFF or drv else 0) | \
           (4 if FX.installed(rom, A) and on(FX.TBL['BEN']) else 0) | \
           (16 if len(rom) > FL_VER + 4 and u32(rom, FL_VER) == FL_VERSION else 0)


def _exit_lit(A):
    """where rev-match's code keeps the address it leaves to"""
    c = RV.assemble(A); hits = [i for i in range(0, len(c) - 3, 4) if u32(c, i) == RV.CS_CODE]
    assert len(hits) == 1
    return RV.CODE + hits[0]


def install(rom, A, vals=None):
    assert supported(A), 'heat guard: not ported to this calibration'
    keep = read_tables(rom) if installed(rom, A) else dict(DEFAULTS)
    remove(rom, A)
    keep.update(vals or {})
    assert SH.revmatch_in(rom, A), 'the heat guard needs the rev-match patch'
    inst = parts_in(rom, A)
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    sites = OB.find_sites(rom); obd = bool(sites) and u32(rom, sites[0]) == OB.CODE
    cs = _exit_lit(A); code, L = assemble(A)
    rom[AREA:AREA + 24] = struct.pack('>6I', VERSION, cs, u32(rom, cs), *(struct.unpack_from('>2I', rom, OB.ORIG_SUP) if obd else (0, 0)), inst)
    for k, a in TBL.items():
        lo, hi = LIMITS[k]; rom[a:a + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    rom[CODE:CODE + len(code)] = code
    rom[cs:cs + 4] = struct.pack('>I', L['HEAT'])
    if obd: rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    v = read_tables(rom)
    return [f'heat guard: {v["FULL"]:g} s in a row for {", ".join(p for i, p in enumerate(PARTS) if p and inst >> i & 1) or "whatever makes extra heat"}; '
            f'1 s back per {v["EARN"]:g} s of normal running']


def remove(rom, A=None):
    """put every pointer back and erase the area. -> True if it was there"""
    if not installed(rom, A): return False
    i = u32(rom, AT_CS); rom[i:i + 4] = rom[OLD_CS:OLD_CS + 4]
    if u32(rom, PREV_DATA): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV_SUP:PREV_SUP + 8]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    return True


# ---------------------------------------------------------------- emulator test
class Emu(SH.Emu):
    """rev-match with this behind it, one task call at a time (SH.Emu), and the features' state bytes"""
    def __init__(self, rom, A):
        super().__init__(rom, A); self.H = assemble(A)[1]
        self.rom[INST:INST + 4] = struct.pack('>I', 7)                      # the first three, whatever the file has
        for k, v in DEFAULTS.items(): self.f(TBL[k], v)

    def put(self, a, *b): self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + len(b)] = bytes(b)
    def get(self, a, n=1): return bytes(self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
    @property
    def left(self): return self.rf(S + 8)
    @property
    def locked(self): return self.get(S + 1)[0]

    def part(self, i, on):
        """set a feature's state as its own code would while it runs"""
        if i == 0: self.put(LP.S + 5, int(on))
        if i == 1: self.put(OV.RAM_STATE + 4, int(on), 0x5A * on); self.f(OV.RAM_STATE, 4.0 * on)
        if i == 2: self.put(FX.RAM + 6, 20 * on)

    def stopped(self, i):
        return (self.rf(LP.S + 12) == 99.0 if i == 0 else self.get(OV.RAM_STATE, 6) == bytes(6) if i == 1 else
                self.get(FX.RAM + 6) == b'\0')

    def secs(self, t, part=None, rpm=3000.0, dt=0.0199):
        """run for t seconds with that feature running (its own code keeps setting its state)"""
        for _ in range(round(t / dt)):
            if part is not None: self.part(part, True)
            r = self.call(dt=dt, rpm=rpm, speed=0.0, pedal=12.5, clutch=0)
        return r

    def ask(self, pid):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; c.r[4], c.r[5] = pid, self.BUF
        prev = u32(self.rom, PREV_DATA); pc = c.run(self.H['DATA'], (self.RET, prev))
        assert pc == prev or c.r[15] == self.SP
        return None if pc == prev else self.get(self.BUF, c.r[0])


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save."""
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    near = lambda a, b, t=0.06: abs(a - b) < t
    try:
        code, L = assemble(A); cs = u32(rom, AT_CS)
        check('hook in place', cs == _exit_lit(A) and u32(rom, cs) == L['HEAT'] and bytes(rom[CODE:CODE + len(code)]) == code)
        check('knows what is in the file', u32(rom, INST) == parts_in(rom, A))
        e = Emu(rom, A)
        check('memory lost: full, the pedal passes through', e.secs(0.1) == 12.5 and near(e.left, 10.0) and not e.locked)
        for i, (n, w) in enumerate(zip(PARTS, ('WPOP', 'WOV', 'WBRAP'))):
            e = Emu(rom, A); e.secs(0.1); e.secs(4.0, i)
            check(f'{n}: 4 s cost {4 * DEFAULTS[w]:g}', near(e.left, 10 - 4 * DEFAULTS[w]) and not e.locked, f'{e.left:.2f}')
            check('  running bit', e.get(S + 2)[0] == 1 << i)
            e.f(S + 8, 0.3); e.secs(1.0, i)
            check('  used up: locked and stopped', e.locked and e.stopped(i), f'{e.left}')
            e.part(i, False)
            if full or i == 0:                     # (at a save: the wait for the first part; they share the code)
                t = 0
                while e.locked and t < 40: e.secs(0.5); t += 0.5
                check('  allowed again after 15 s', near(t, 15.0, 1.1), f'{t}')
            else:
                e.secs(15.5)
                check('  allowed again after 15 s', not e.locked)
            e.put(LP.S + 12, 0, 0, 0, 0); e.part(i, True); e.secs(0.1); check('  and really left alone then', not e.stopped(i) and not e.locked)
        e = Emu(rom, A); e.f(TBL['FULL'], 3.0); e.f(TBL['RESUME'], 5.0); e.secs(0.1); e.f(S + 8, 0.01); e.secs(0.1, 0); lk = e.locked; e.part(0, False)
        e.f(S + 8, 2.95); e.secs(0.5); check('allowed again when full, also with a wait longer than the allowance', lk and not e.locked, f'{e.left:.2f}')
        e = Emu(rom, A); e.secs(0.1); e.f(S + 8, 5.0); e.secs(10.0); check('1 s back per 5 s', near(e.left, 7.0), f'{e.left:.2f}')
        e.secs(60.0 if full else 20.0); check('never over full', near(e.left, 10.0, 0.01))
        e.f(S + 8, 5.0); e.secs(5.0, rpm=0.0); check('engine off: nothing comes back', near(e.left, 5.0, 0.01))
        e.secs(5.0, 0, rpm=0.0); check('  and a stale running byte costs nothing', near(e.left, 5.0, 0.01))
        e.part(0, False); e.put(IG.RAM_LATCH, 1); e.secs(5.0); check('limiter cutting: nothing comes back', near(e.left, 5.0, 0.01)); e.put(IG.RAM_LATCH, 0)
        e = Emu(rom, A); e.secs(0.1); e.rom[INST:INST + 4] = struct.pack('>I', 2); e.f(S + 8, 0.1); before = [e.get(LP.S, 16), e.get(FX.RAM, 10)]
        e.secs(0.5, 1); check('never writes to a feature that is not in the file', e.locked and before == [e.get(LP.S, 16), e.get(FX.RAM, 10)])
        for bad in (float('nan'), -3.0, 1e30, float('inf')):
            e = Emu(rom, A); e.secs(0.1); e.f(S + 8, bad) if bad < 1e31 or bad != bad else e.put(S + 8, 0x7F, 0x80, 0, 0); e.secs(0.1)
            check(f'left = {bad}: put right', 0 <= e.left <= 10.0, f'{e.left}')
        for fill in (0x5A, 0xA5, 0x00, 0xFF):
            e = Emu(rom, A); e.put(S, *([fill] * 16)); e.secs(0.1); check(f'{fill:02X} in the memory: full', near(e.left, 10.0) and not e.locked)
        if u32(rom, PREV_DATA):
            e = Emu(rom, A); e.secs(0.1); e.secs(2.5, 0)
            check('log value', e.ask(0x76) == bytes([75]), e.ask(0x76)); check('status', decode(e.ask(0x77)) == {'locked': False, 'running': ['launch pops'], 'left': 7.5, 'full': 10.0})
            e.f(S + 8, 0.1); e.secs(0.5, 0); check('  locked', decode(e.ask(0x77))['locked'])
            check('other PIDs go on', all(e.ask(p) is None for p in (0x0C, 0x71, 0x75, 0x78, 0xBF, 0xF6)))
        c = bytearray(rom); remove(c, A); check('removal puts every pointer back', not installed(c, A) and c[cs:cs + 4] == rom[OLD_CS:OLD_CS + 4])
    except Exception as ex:
        import traceback
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- app side
def decode(b):
    b = bytes(b)
    if len(b) < 3: raise ValueError(f'heat guard status: {b.hex(" ")}')
    return {'locked': bool(b[0] & 0x80), 'running': [p for i, p in enumerate(PARTS) if p and b[0] >> i & 1], 'left': b[1] / 10, 'full': b[2] / 10}


def read_status(request_fn, lock=None):
    """-> the status, or None: not in the file on this ECU"""
    if lock is None: r = request_fn(bytes([1, PIDS[1]]))
    else:
        with lock: r = request_fn(bytes([1, PIDS[1]]))
    r = bytes(r or b'')
    if not r: raise ValueError('no answer from the ECU (heat guard)')
    if r[0] == 0x7F or len(r) < 5 or r[1] != PIDS[1]: return None
    return decode(r[2:5])


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    if s['locked']: return f'USED UP ({s["left"]:.1f} s back so far): pops, burble, brap and flames wait. Drive normally to cool the exhaust.'
    return f'{s["left"]:.1f} of {s["full"]:g} s left' + (f' - running: {", ".join(s["running"])}' if s['running'] else '')


LOG = [(0x76, 'Heat allowance left s', 1, 'x,10,/', 'tenth', 0, True)]
CAT = 'Exhaust - Heat Guard'
_FULL = {'FULL': ('Allowed in a Row', 's', 1), 'EARN': ('Normal Running to Earn Back 1 s', 's', 1), 'RESUME': ('Allowed Again after Earning Back', 's', 0.5),
         'WPOP': ('Cost of Launch Pops', 's per s', 0.1), 'WOV': ('Cost of Ford Burble', 's per s', 0.1),
         'WBRAP': ('Cost of Flat-Shift Brap', 's per s', 0.1)}
SCALINGS = ''.join(f'<scaling name="heg_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="%0.1f" min="{LIMITS[k][0]:g}" max="{LIMITS[k][1]:g}" '
                   f'inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (_, u, i) in _FULL.items())
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Heat Guard - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="heg_{k.lower()}"/>\n' for k, (n, _, _) in _FULL.items())
_CORE_ST = None
_HAVE = {'on': False}


def attach_core():
    """wrap core.patch / state / emulate / defs_source, and add the log channel. Attach after shiftctl, before livesw.
    st['want']: None = keep what the file has, dict = these settings, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    SH.attach_core()
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = read_tables(rom) if installed(rom, A) else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is not False and supported(A) and SH.revmatch_in(rom, A):
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'heat guard not added: {ex}')
        elif had: notes.append('heat guard removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['heatguard'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['heat guard'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_heatguard.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- heat guard -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('heatguard', [CAT])
    if not any(p == 0x76 for p, *_ in core.PATCH_LOG):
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
                    r = LG.ask(pt, bytes([0x01, 0x76]))
                    _HAVE['on'] = bool(r) and r[0] == 0x41 and 0x76 in LG._parse_patch(r)
                except Exception:
                    pass
            return res

        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['on'] or c[1] != 0x76]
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
        except (KeyError, ValueError): raise ValueError(f'Heat guard: {NAMES[k]} must be a number')
        if not lo <= v <= hi: raise ValueError(f'Heat guard: {NAMES[k]} must be {lo:g} to {hi:g}')
        out[k] = v
    if out['RESUME'] > out['FULL']: raise ValueError('Heat guard: "Allowed again after" can\'t be more than the whole allowance')
    return out


HINT = ('Launch pops, brap and flames count in full. Used up = they stop until some is earned back; the rev limiter, launch control '
        'and flat shift keep working. These are estimates, not a measured catalyst temperature.')


class HeatCard:
    """what is left, on the Live switches tab"""
    def __init__(self, live):
        from tkinter import ttk
        self.live, self.app, self.state, self.err = live, live.app, None, None
        _, sub = live.add_card('Heat guard', button=False)
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel'); self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = read_status(req, lock), None
        except Exception as e: self.state, self.err = None, str(e)

    def show(self):
        T = self.live.T; on = self.app.pt is not None
        self.text.config(text=status_text(self.state, self.err) if on else 'Not connected',
                         foreground=T.ERR if on and (self.err or (self.state or {}).get('locked')) else T.TEXT2)


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.heat = HeatCard(app.live)


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'revmatch' not in app.sections: return
    app.heg_on = tk.BooleanVar(value=True)
    app.heg_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in NAMES}
    fr = app.make_section('heatguard', 'Heat guard: limits pops, burble, brap and flames in a row - needs rev-match',
                          app.heg_on, check_text='On').content
    for i, (k, n) in enumerate(NAMES.items()):
        ttk.Label(fr, text=n).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.heg_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr, text=f'{LIMITS[k][0]:g} to {LIMITS[k][1]:g}', style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=700).grid(row=len(NAMES), column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('heatguard')
        for k, var in app.heg_vars.items(): var.set(f'{round((v or DEFAULTS)[k], 3):g}')
        app.heg_on.set(stt is None or bool(v or stt.get('revmatch')))       # protection: on with rev-match unless it is unticked for this save

    def save_patched():
        want = False
        if app.heg_on.get() and app.rv_on.get() and app.A and supported(app.A):
            try:
                want = check_form({k: var.get() for k, var in app.heg_vars.items()})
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


_core.PL.wrap(globals())
