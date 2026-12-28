"""Fuel cutoff (crank without starting). The addresses below are LFJ1EE's; where(A) has each calibration's.

A switch in the apps (Live tab) that stops the engine from starting, so it can be cranked: oil priming after an oil
change, a compression test, checking the starter. While it is on:
  - Injectors: the factory's own reason to cut them all, "ignition off" (FFFF72C9, written every 5 ms at 0x40CD4 and read
    only by 0x44AAA), is set just before 0x44AAA runs, at all three places it runs (task literals 0x13858, 0x17C30,
    0x17FF0). That routine then sets the "cut every injector" flag FFFF74C1 (and FFFF74C0) and the injector bitmap. The
    per-cylinder routine 0x4863A turns it into each cylinder's cut bit (FFFF76FF + cylinder, 0x80), and 0x42F24 then
    writes a pulse width of 0 for every cylinder, in every mode, cranking included. The same path the factory uses for
    its own fuel cuts (decel, rev limit).
  - Spark: when the per-firing dwell cut (cutchain) is in the file, every firing is cut: this sits at the head of the
    cut chain (the chain pointer in cutchain's own pool) and returns at once, so the chain's CUT byte stays set and
    the firing gets the short cut dwell. Without the per-firing cut only the injectors are cut (a note says so).
  - The fuel pump is NOT switched (the pump relay's output pin is not known yet).

Safety:
  - It only switches on with the engine stopped (under 400 rpm); asked while running, it refuses and says so.
  - Off again as soon as the ignition switch is off (FFFF70EA). The engine stopping after a crank leaves it on. The switch is
    plain RAM (not keep-alive) and needs a 32-bit magic word, so leftover memory can't switch it on.
  - On needs two PIDs in one request (6F arms 70 for 5 ms), so a scan tool reading PIDs can't switch it on. Off (7E)
    works on its own.

PIDs (mode $01, in front of the OBD live data patch's pointers): 6F status (4 bytes), 70 on (after 6F), 7E off.
Status: b0 = 0x30 | on (1) | refused, engine running (2) | injectors being cut now (4) | spark cut in the file (8);
b1 = rpm / 50; b2, b3 = 0.

Flash 0xE3400-0xE37FF. RAM FFFFAC80-AC8B (not keep-alive): +0 u32 magic when on, +4 u8 armed (0x5A), +5 u8 refused, +8 u32 when armed.
Outermost add-on: taken out before every other patch runs and put back last, so the other add-ons never see its hooks.
"""
import os, struct
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD, LY, OB = LP.AD, LP.LY, LP.OB

AREA, SIZE = 0xE3400, 0x400
VERSION = 0x43435431                    # 'CCT1'
S = 0xFFFFAC80
TCNT0, ARM_TICKS = 0xFFFFF430, 20000    # 4 MHz: 5 ms
MAGIC = 0x43435554                      # 'CCUT'
PID_ST, PID_ON, PID_OFF = 0x6F, 0x70, 0x7E
RUN_RPM = 400.0
assert not any(a < AREA + SIZE and AREA < e for a, e in LY.FLASH.values()), 'fuel cutoff flash overlaps a public patch'
assert not any(lo <= p <= hi for p in (PID_ST, PID_ON, PID_OFF) for lo, hi in OB.RANGES)

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]


def _cc():
    import cutchain
    return cutchain


def supported(A):
    return AD.extra(A, 'cutoff') is not None


def _where(A):
    x = AD.extra(A, 'cutoff'); a = x['area']
    N = SimpleNamespace(AREA=a, AREA_END=a + SIZE, CODE=a + 0x40, FCUT_FN=x['fn'], FCUT_LITS=tuple(x['lits']), INIT_FN=x['init_fn'],
                        INIT_LIT=x['init_lit'], FALL=x['all'], FANY=x['any'], IGN=x['ign'], OFF_CUT=x['off'], BITMAP=x['bitmap'], IMMO=x['immo'])
    N.VER, N.PREV_FCUT, N.PREV_INIT, N.PREV_CHAIN, N.HOOK, N.PREV_SUP, N.PREV_DATA = (a + 4 * i for i in range(7))
    return N


where = AD.by_extra('cutoff', _where)


# ---------------------------------------------------------------- ECU code
def _src():
    k = LP._k
    return f'''
; =============== FCUT: instead of 0x44AAA (three task literals). On: the factory's own reason to cut every injector is set just
; before its routine reads it. The ignition switch off takes the switch back.
FCUT:
    li r1,S
    mov.l @r1,r0
    li r2,MAGIC
    cmp/eq r2,r0
    bf f_go
    li r2,IGN
    mov.b @r2,r0
    tst r0,r0
    bf f_on
    bra f_go
    mov.l r0,@r1
f_on:
    mov #1,r0
    li r1,OFF_CUT
    mov.b r0,@r1
f_go:
    li r1,PREV_FCUT
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== SPK: head of the per-firing cut chain. On: return (the firing is cut). r4 kept; r0-r2 only
SPK:
    li r1,S
    mov.l @r1,r0
    li r2,MAGIC
    cmp/eq r2,r0
    bt k_cut
    li r1,PREV_CHAIN
    mov.l @r1,r1
    jmp @r1
    nop
k_cut:
    rts
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    extu.b r5,r0
    cmp/eq #{PID_ST},r0
    bt s_y
    cmp/eq #{PID_ON},r0
    bt s_y
    cmp/eq #{PID_OFF},r0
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
    li r7,S
    extu.b r4,r0
    cmp/eq #{PID_ST},r0
    bt d_arm
    cmp/eq #{PID_ON},r0
    bt d_on
    cmp/eq #{PID_OFF},r0
    bt d_off
    mov #0,r0
    mov.b r0,@(4,r7)            ; any other PID disarms
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_arm:
    li r1,TCNT0
    mov.l @r1,r0
    mov.l r0,@(8,r7)
    mov #0x5A,r0
    bra d_st
    mov.b r0,@(4,r7)
d_on:
    mov.b @(4,r7),r0
    cmp/eq #0x5A,r0
    bf d_dis                    ; not armed by 6F in the same request: nothing
    li r1,TCNT0
    mov.l @r1,r0
    mov.l @(8,r7),r1
    sub r1,r0
    li r1,ARMT
    cmp/hi r1,r0
    bt d_dis
{k('RPM', 'fr0')}
{k('C_RUN', 'fr1')}
    fcmp/gt fr1,fr0             ; rpm > 400: the engine runs, refuse
    bt d_ref
    li r0,MAGIC
    mov.l r0,@r7
    mov #0,r0
    bra d_dis
    mov.b r0,@(5,r7)
d_ref:
    mov #1,r0
    bra d_dis
    mov.b r0,@(5,r7)
d_off:                          ; off: always, no arming needed
    mov #0,r0
    mov.l r0,@r7
    mov.b r0,@(5,r7)
d_dis:
    mov #0,r0
    mov.b r0,@(4,r7)
d_st:
    mov #0x30,r3
    mov.l @r7,r0
    li r2,MAGIC
    cmp/eq r2,r0
    bf d_s1
    add #1,r3
d_s1:
    mov.b @(5,r7),r0
    tst r0,r0
    bt d_s2
    add #2,r3
d_s2:
    li r1,FALL
    mov.b @r1,r0
    cmp/eq #1,r0
    bf d_s3
    add #4,r3
d_s3:
    li r1,HOOK
    mov.l @r1,r0
    cmp/eq #-1,r0
    bt d_s4
    add #8,r3
d_s4:
    mov.b r3,@r5
{k('RPM', 'fr0')}
{k('C_50TH', 'fr1')}
    fmul fr1,fr0
    ftrc fr0,fpul
    sts fpul,r0
    mov #0,r1
    cmp/ge r1,r0
    bt d_r1
    mov r1,r0
d_r1:
    mov #-1,r1
    extu.b r1,r1
    cmp/gt r1,r0
    bf d_r2
    mov r1,r0
d_r2:
    mov.b r0,@(1,r5)
    mov #0,r0
    mov.b r0,@(2,r5)
    mov.b r0,@(3,r5)
    rts
    mov #4,r0
    .pool
'''


CONSTS = {'C_RUN': RUN_RPM, 'C_50TH': 1 / 50.0}
_CACHE = {}


def assemble(A=None):
    A = A or AD.LFJ1EE; N = where(A)
    sym = dict(S=S, MAGIC=MAGIC, FALL=N.FALL, FANY=N.FANY, RPM=A['rpm'], PREV_FCUT=N.PREV_FCUT, IGN=N.IGN, OFF_CUT=N.OFF_CUT, TCNT0=TCNT0,
               ARMT=ARM_TICKS, PREV_CHAIN=N.PREV_CHAIN, HOOK=N.HOOK, PREV_SUP=N.PREV_SUP, PREV_DATA=N.PREV_DATA, CODE=N.CODE)
    key = tuple(sorted(sym.items()))
    if key in _CACHE: return _CACHE[key]
    consts = ''.join(f'{n}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for n, v in CONSTS.items())
    code, L = sh2text.assemble(LP._fpu(_src()) + '\n    .align 4\n' + consts, N.CODE, sym)
    assert N.CODE + len(code) <= N.AREA_END, f'fuel cutoff code ends 0x{N.CODE + len(code):05X}'
    _CACHE[key] = (code, L)
    return code, L


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).VER) == VERSION


def _chain_lit(rom, A):
    """the per-firing cut's chain pointer (in its own pool), or None: no per-firing cut in the file"""
    CC = _cc()
    if not CC.installed(rom, A): return None
    return CC.org(A) + CC._LIT['chain']


def install(rom, A, vals=None):
    """-> notes. AssertionError with the reason (file untouched) if it can't go in"""
    assert supported(A), 'fuel cutoff: not ported to this calibration'
    N = where(A)
    r = bytearray(rom); remove(r, A)
    assert all(b == 0xFF for b in r[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    for lit in N.FCUT_LITS:
        assert u32(r, lit) == N.FCUT_FN, f'fuel cutoff: the fuel-cut task literal 0x{lit:X} holds 0x{u32(r, lit):X}'
    assert u32(r, N.INIT_LIT) == N.INIT_FN, f'fuel cutoff: the start-up literal 0x{N.INIT_LIT:X} holds 0x{u32(r, N.INIT_LIT):X}'
    sites = OB.find_sites(r)
    assert sites and u32(r, sites[0]) == OB.CODE, 'fuel cutoff needs the OBD live data patch (the switch is a PID)'
    cl = _chain_lit(r, A)
    code, L = assemble(A)
    rom[:] = r
    rom[N.AREA:N.CODE] = b'\xFF' * (N.CODE - N.AREA)
    rom[N.VER:N.VER + 4] = struct.pack('>I', VERSION)
    rom[N.PREV_FCUT:N.PREV_FCUT + 4] = struct.pack('>I', N.FCUT_FN)
    rom[N.PREV_SUP:N.PREV_SUP + 8] = rom[OB.ORIG_SUP:OB.ORIG_SUP + 8]
    rom[N.CODE:N.CODE + len(code)] = code
    for lit in N.FCUT_LITS: rom[lit:lit + 4] = struct.pack('>I', L['FCUT'])
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    notes = []
    if cl:
        rom[N.PREV_CHAIN:N.PREV_CHAIN + 4] = rom[cl:cl + 4]
        rom[N.HOOK:N.HOOK + 4] = struct.pack('>I', cl)
        rom[cl:cl + 4] = struct.pack('>I', L['SPK'])
        notes.append('fuel cutoff switch: injectors and spark cut while it is on (Live tab), off again with the ignition')
    else:
        notes.append('fuel cutoff switch: injectors cut while it is on (Live tab), off again with the ignition. Spark not cut: '
                     'that needs the ignition cut with the cut method "Per-firing dwell"')
    return notes


def remove(rom, A=None):
    """every pointer back, area erased -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    ours = lambda at: N.AREA <= u32(rom, at) < N.AREA_END                   # (an older version's code sits elsewhere in it)
    for lit in N.FCUT_LITS:
        if ours(lit): rom[lit:lit + 4] = rom[N.PREV_FCUT:N.PREV_FCUT + 4]
    if ours(N.INIT_LIT): rom[N.INIT_LIT:N.INIT_LIT + 4] = rom[N.PREV_INIT:N.PREV_INIT + 4]     # (only older versions change this one)
    if ours(OB.ORIG_SUP): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    cl = u32(rom, N.HOOK)
    if cl < 0x100000 and ours(cl): rom[cl:cl + 4] = rom[N.PREV_CHAIN:N.PREV_CHAIN + 4]
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


# ---------------------------------------------------------------- emulator
class Emu:
    """runs this file's code: the fuel-cut wrapper, the start-up wrapper, the chain head and the PIDs"""
    SP, RET, BUF, STUB = 0xFFFFE000, 0xDEAD0, 0xFFFFE100, 0xDEA00

    def __init__(self, rom, A=None):
        import livesw
        self.X, self.A, self.ram = livesw._cpu(), A or AD.bundled(rom), bytearray(0x10000); self.N = where(self.A)
        self.rom = self.X.Rom(rom)
        self.L = assemble(self.A)[1]
        self.wr(self.N.IGN, b'\1'); self.wr(self.N.IMMO, b'\1'); self.t = 0; self.gap = 0         # ignition on, the immobiliser content
        for p in (self.N.PREV_SUP, self.N.PREV_DATA, self.N.PREV_CHAIN):
            if u32(self.rom, p) == 0xFFFFFFFF: self.rom[p:p + 4] = struct.pack('>I', self.STUB + 8)

    def rd(self, a, n=1): o = a - 0xFFFF0000; return bytes(self.ram[o:o + n])

    def wr(self, a, b): o = a - 0xFFFF0000; self.ram[o:o + len(b)] = b

    def rpm(self, v): self.wr(self.A['rpm'], struct.pack('>f', v))

    def run(self, pc, stop=(), **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET
        for k, v in regs.items(): (c.fr if k[0] == 'f' else c.r)[int(k[1:])] = v
        c.pc = c.run(pc, (self.RET, *stop))
        return c

    def fcut(self):
        """one pass of the fuel-cut task, the factory's part included -> (cut all, any cut, the injector bitmap)"""
        self.wr(self.N.OFF_CUT, b'\0')                                            # (the factory writes its own answer every 5 ms)
        c = self.run(self.L['FCUT'])
        assert c.r[15] == self.SP and c.pc == self.RET
        return self.rd(self.N.FALL)[0], self.rd(self.N.FANY)[0], struct.unpack('>H', self.rd(self.N.BITMAP, 2))[0]

    def fire(self, cyl=2):
        """-> 'cut' or 'chain' (went on down the chain)"""
        c = self.run(self.L['SPK'], stop=(u32(self.rom, self.N.PREV_CHAIN),), r4=cyl)
        assert c.r[4] == cyl and c.r[15] == self.SP
        return 'cut' if c.pc == self.RET else 'chain'

    def request(self, payload):
        out = b'\x41'; self.t += 4000000                                  # a second after the last request
        for pid in payload[1:]:
            self.t += 200 + self.gap; self.wr(TCNT0, struct.pack('>I', self.t & 0xFFFFFFFF))
            c = self.run(self.L['SUP'], stop=(u32(self.rom, self.N.PREV_SUP),), r4=1, r5=pid)
            mine = c.pc == self.RET and c.r[0] == 0
            c = self.run(self.L['DATA'], stop=(u32(self.rom, self.N.PREV_DATA),), r4=pid, r5=self.BUF)
            assert mine == (c.pc == self.RET) and c.r[15] == self.SP
            if mine: o = self.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        return out

    def on(self): return u32(self.ram, S - 0xFFFF0000) == MAGIC


def selftest(rom, A=None, full=False):
    """-> [(ok, what)]"""
    A = A or AD.bundled(rom); N = where(A)
    out = []
    check = lambda what, ok: out.append((bool(ok), what))
    L = assemble(A)[1]
    check('hooks in place', all(u32(rom, l) == L['FCUT'] for l in N.FCUT_LITS) and u32(rom, N.INIT_LIT) == N.INIT_FN
          and u32(rom, OB.ORIG_SUP) == L['SUP'] and u32(rom, OB.ORIG_SUP + 4) == L['DATA'])
    e = Emu(rom, A)
    for fill in (0x00, 0xFF, 0x5A):
        e.ram[S - 0xFFFF0000:S - 0xFFFF0000 + 8] = bytes([fill]) * 8
        check(f'memory left at {fill:02X}: off, the injectors as the factory says', not e.on() and e.fcut() == (0, 0, 0)
              and e.fire() == 'chain')
    e.ram[S - 0xFFFF0000:S - 0xFFFF0000 + 8] = bytes(8)
    e.rpm(0.0)
    r = e.request(bytes([1, PID_ON]))
    check('PID 70 alone (not armed) does nothing', not e.on() and r[:2] == bytes([0x41, PID_ON]) and r[2] & 1 == 0)
    e.request(bytes([1, PID_ST])); e.request(bytes([1, PID_ON]))
    check('6F and 70 in two requests (a tool reading every PID): not switched on', not e.on())
    e.gap = 24000; e.request(bytes([1, PID_ST, PID_ON])); e.gap = 0; check('  nor 6 ms apart', not e.on())
    r = e.request(bytes([1, PID_ST, PID_ON]))
    check('6F + 70, engine stopped: on', e.on() and r[1] == PID_ST and r[6] == PID_ON and r[7] & 1 == 1)
    check('on: every injector cut (74C1 = 74C0 = 1)', e.fcut() == (1, 1, 0xFFFF))
    check('on: the firing is cut', e.fire() == 'cut')
    r = e.request(bytes([1, PID_ST]))
    check('status says on and cutting', r[2] & 0x35 == 0x35)
    r = e.request(bytes([1, PID_OFF]))
    check('7E alone: off', not e.on() and r[2] & 1 == 0)
    check('off: injectors as the factory says, firing goes on down the chain', e.fcut() == (0, 0, 0) and e.fire() == 'chain')
    e.rpm(850.0)
    r = e.request(bytes([1, PID_ST, PID_ON]))
    check('engine running: refused, stays off, says so', not e.on() and r[7] & 3 == 2 and r[8] == 17)
    e.rpm(250.0)
    e.request(bytes([1, PID_ST, PID_ON]))
    check('cranking speed (250 rpm): on', e.on())
    e.request(bytes([1, PID_ST, 0x0C, PID_ON]))
    check('another PID between 6F and 70 disarms (stays as it was)', e.on())
    e.rpm(250.0); e.fcut(); e.rpm(0.0); e.fcut(); check('the starter let go: still on', e.on() and u32(rom, N.INIT_LIT) == N.INIT_FN and e.fcut()[0] == 1)
    e.wr(N.IGN, b'\0'); e.fcut(); e.wr(N.IGN, b'\1'); check('ignition off: the switch goes off', not e.on() and e.fcut() == (0, 0, 0))
    e.request(bytes([1, PID_ST, 0x0C, PID_ON]))
    check('another PID between 6F and 70: not switched on', not e.on())
    check('other PIDs go on to the OBD live data patch', e.request(bytes([1, 0x0C, 0x6E, 0x71])) == b'\x41')
    c = bytearray(rom); c[N.INIT_LIT:N.INIT_LIT + 4] = struct.pack('>I', N.CODE + 8); c[N.PREV_INIT:N.PREV_INIT + 4] = struct.pack('>I', N.INIT_FN)
    for l in N.FCUT_LITS: c[l:l + 4] = struct.pack('>I', N.CODE + 4)
    remove(c, A); check('an older version of it is taken out whole as well', u32(c, N.INIT_LIT) == N.INIT_FN and all(u32(c, l) == N.FCUT_FN for l in N.FCUT_LITS))
    c = bytearray(rom); remove(c, A)
    check('removal puts every pointer back', all(u32(c, l) == N.FCUT_FN for l in N.FCUT_LITS) and u32(c, N.INIT_LIT) == N.INIT_FN
          and all(b == 0xFF for b in c[N.AREA:N.AREA_END]) and not installed(c, A)
          and (u32(rom, N.HOOK) == 0xFFFFFFFF or u32(c, u32(rom, N.HOOK)) == u32(rom, N.PREV_CHAIN)))
    return out


def selftest_result(rom, A=None):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]), as the other add-ons give it. Run before every save."""
    try:
        fails = [f'FAIL  {what}' for ok, what in selftest(rom, A) if not ok]
    except Exception as ex:
        fails = [f'FAIL  self-test raised {type(ex).__name__}: {ex}']
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- client (apps)
def decode(b):
    b = bytes(b)
    if len(b) < 2 or b[0] >> 4 != 3: raise ValueError(f'fuel cutoff status: {b.hex(" ")}')
    return {'on': bool(b[0] & 1), 'refused': bool(b[0] & 2), 'cutting': bool(b[0] & 4), 'spark': bool(b[0] & 8),
            'rpm': b[1] * 50}


class Client:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload):
        """-> status after the request, or None: not in the file on this ECU"""
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (fuel cutoff)')
        if r[0] == 0x7F: return None
        pid = payload[-1]
        i = r.rfind(bytes([pid]), 1)
        if i < 1 or len(r) < i + 5: return None
        return decode(r[i + 1:i + 5])

    def status(self): return self._do(bytes([1, PID_ST]))

    def set(self, on):
        s = self._do(bytes([1, PID_ST, PID_ON]) if on else bytes([1, PID_OFF]))
        if s is None: raise ValueError('the fuel cutoff switch is not in the file on this ECU')
        if on and s['refused']: raise ValueError('The engine is running: switch it off first (fuel cutoff only switches on '
                                                 'with the engine stopped).')
        if s['on'] != bool(on): raise ValueError('the ECU did not take the change. Try again.')
        return s


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    if s['on']:
        what = 'injectors and spark' if s['spark'] else 'injectors (no spark cut in this file)'
        return f'ON: the engine will crank but not start ({what} cut). Off again with the ignition.'
    if s['refused']: return 'Refused: the engine was running. Stop it, then switch on.'
    return 'Off: the engine starts normally.'


# ---------------------------------------------------------------- NC Patcher (core wrap, Patch tab, Live switches card)
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate. Attach LAST (outermost). st['want']: None = keep what the file has,
    True = put it in, False = take it out"""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A)
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else had
        if want:
            try:
                notes += install(rom, A)
            except AssertionError as ex:
                notes.append(f'fuel cutoff switch not added: {ex}')
        elif had: notes.append('fuel cutoff switch removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['crankcut'] = installed(rom, A)
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['fuel cutoff'] = selftest_result(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


class Card:
    """the Fuel cutoff card on the Live switches tab"""
    def __init__(self, live):
        self.live, self.app = live, live.app
        self.state, self.err = None, None
        from tkinter import ttk
        make, sub = live.add_card('Fuel cutoff (crank without starting)', button=False)
        self.b_off = make('Off', 6); self.b_off.config(command=lambda: self.press(False)); self.b_off.pack(side='right', padx=(live.T.px(4), 0))
        self.b_on = make('On', 6); self.b_on.config(command=lambda: self.press(True)); self.b_on.pack(side='right', padx=(live.T.px(4), 0))
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel', wraplength=live.T.px(760))
        self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = Client(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def press(self, on):
        pt = self.app.pt
        if not self.state or pt is None: return
        cl = Client(pt.request, getattr(self.app, 'lock', None))

        def done(st, err):
            if err: self.err = str(err)
            else: self.state, self.err = st, None
            self.show()
        self.app.work(lambda: cl.set(on), done=done)

    def show(self):
        s = self.state if self.app.pt is not None else None
        self.live._paint(self.b_on, None if not s else 'on' if s['on'] else 'off', 'On')
        self.live._paint(self.b_off, None if not s else 'off' if s['on'] else 'on', 'Off')
        self.text.config(text=status_text(s, self.err) if self.app.pt is not None else 'Not connected',
                         foreground=self.live.T.ERR if self.err else self.live.T.TEXT2)


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.crankcut = Card(app.live)


def attach(app):
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.ccut_on = tk.BooleanVar(value=False)
    app.dep_rules = getattr(app, 'dep_rules', []) + [('ccut_on', 'crankcut', ('ob_on',))]      # patchrm greys it out without OBD live data
    fr = app.make_section('crankcut', 'Fuel cutoff switch, crank without starting - needs OBD live data', app.ccut_on).content
    ttk.Label(fr, text='A switch on the Live switches tab (and the phone\'s Live tab) that cuts every injector, and the spark '
                       'when the ignition cut uses the per-firing dwell cut, so the engine cranks but does not start: oil '
                       'priming, a compression test. It only switches on with the engine stopped, and goes off with the '
                       'ignition. The fuel pump still runs.', style='Hint.TLabel', wraplength=760).grid(
        row=0, column=0, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        app.ccut_on.set(bool((stt or {}).get('crankcut')))

    def save_patched():
        st['want'] = bool(app.ccut_on.get())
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
_descriptions.EXTRA['crankcut'] = ('A switch on the Live tab that lets the engine crank without starting (oil priming, compression test). '
                                   'Only switches on with the engine stopped, and goes off with the ignition.')


_core.PL.wrap(globals())
