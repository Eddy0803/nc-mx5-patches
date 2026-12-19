"""
The per-firing dwell cut (LFJ1EE). Proven on a car in December 2026: launch control held 2900-3000, 3900-4000 and
2400-2500 rpm, no stall.

The COP coil literal 0x1A7C0 is only used by a rare special-mode loop on LFJ1EE, so the cut chain hanging off it
(fsplus BRAPCOIL -> the ignition cut / TC coil hook at 0xFF400) never ran on the car. This runs that
same chain once per firing and cuts by shortening the shared dwell:
  ADAPT   (pointer 0x19E44, was 0x9E4E: called once per firing, r4 = cylinder): CUT = 1, ask the chain; its pass
          exits (pool literals that held 0x9DD0) go to PASS, which sets CUT = 0. Then on to 0x9E4E untouched.
  DWFRONT (the ignition cut's dwell literal): calls the ignition cut's DWELL (its latch stays current), then while
          CUT = 1 returns T = 1 and fr3 = the cut dwell (floor 0.2 ms).
  0x1A7C0 goes back to the factory 0x9DD0.
Flash 0xFB400-0xFB47F. RAM: CUT byte FFFFACF2.

Patch tab: the ignition cut's "Cut method" = "Per-firing dwell" builds the file with the COP chain (and
fsplus) and adds this on top. Removed (file back to the plain COP build) before any other patch runs.
"""
import struct, importlib.util, os
import core as _core
REPO = _core.BASE


def _load(rel, name):
    s = importlib.util.spec_from_file_location(name, os.path.join(REPO, rel))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
IG = _load('scripts/build_igncut.py', 'build_igncut')
RI = _load('scripts/build_rotidle.py', 'build_rotidle')

ORG, ORG_END = 0xFB400, 0xFB480
SCHED_LIT, SCHED = 0x19E44, 0x9E4E
COIL_LIT, FACT = 0x1A7C0, 0x9DD0
FACT_LITS = (0xFF538, 0xFD724)          # RICOIL and fsplus BRAPCOIL pass exits (pool literals = 0x9DD0)
CUT = 0xFFFFACF2
U32 = lambda rom, a: struct.unpack_from('>I', rom, a)[0]


def supported(A):
    return bool(A) and A.get('cal') == 'LFJ1EE'


def dw_lit(A):
    return AD.dwell_info(A)['dwell_lit']


def assemble(chain, prev_dwell):
    a = SA.Asm(ORG); W = a.w
    a.L('ADAPT')
    W(0x4F22); W(0x2F46); W(0xFF4B)                         # push pr, r4, fr4
    a.lit('movl', 1, 'P_CUT'); W(0xE001); W(0x2100)         # CUT = 1
    a.lit('movl', 1, 'P_CHAIN'); W(0x410B); W(0x0009)       # ask the cut chain (r4 = cyl)
    W(0xF4F9); W(0x64F6); W(0x4F26)                         # pop fr4, r4, pr
    a.lit('movl', 1, 'P_SCHED'); W(0x412B); W(0x0009)       # on to the factory scheduler
    a.L('PASS')
    a.lit('movl', 1, 'P_CUT'); W(0xE000); W(0x000B); W(0x2100)   # CUT = 0
    a.L('DWFRONT')
    W(0x4F22)
    a.lit('movl', 0, 'P_PREV'); W(0x400B); W(0x0009)        # the ignition cut's DWELL (latch stays current)
    W(0x4F26); W(0x0029)                                    # pop pr ; movt r0 (keep its T)
    a.lit('movl', 1, 'P_CUT'); W(0x6110); W(0x2118); a.br('bt', 'KEEP')   # CUT == 0 -> keep
    a.lit('movl', 1, 'P_DW'); W(0xF318)                     # fr3 = cut dwell
    a.lit('mova', 0, 'C_MIN'); W(0xF208); W(0xF235); a.br('bf', 'OK'); W(0xF32C)   # floor 0.2 ms
    a.L('OK'); W(0x000B); W(0x0018)                         # rts ; sett
    a.L('KEEP'); W(0x000B); W(0x4001)                       # rts ; shlr r0 (T back)
    P = lambda v: struct.pack('>I', v)
    a.pool([('P_CUT', P(CUT)), ('P_CHAIN', P(chain)), ('P_SCHED', P(SCHED)), ('P_PREV', P(prev_dwell)),
            ('P_DW', P(IG.TBL['DW'])), ('C_MIN', struct.pack('>f', IG.MIN_DWELL))])
    code = a.assemble()
    assert ORG + len(code) <= ORG_END, hex(ORG + len(code))
    return code, a.labels


_L = assemble(0, 0)[1]
_LIT = {k: assemble(0x12345678 if k == 'chain' else 0, 0x12345678 if k == 'prev' else 0)[0].find(struct.pack('>I', 0x12345678))
        for k in ('chain', 'prev')}


def installed(rom, A=None):
    """0x19E44 -> our adapter, and the whole adapter is ours (the TCNR test adapter shares the pointer and its first
    instructions)"""
    if U32(rom, SCHED_LIT) != _L['ADAPT']: return False
    code = assemble(U32(rom, ORG + _LIT['chain']), U32(rom, ORG + _LIT['prev']))[0]
    return bytes(rom[ORG:ORG + len(code)]) == code


def unchain(rom, A=None):
    """back to the plain COP build -> True if it was there"""
    if not installed(rom, A): return False
    chain, prev = U32(rom, ORG + _LIT['chain']), U32(rom, ORG + _LIT['prev'])
    A = A or AD.LFJ1EE
    for l in FACT_LITS:
        if U32(rom, l) == _L['PASS']: rom[l:l + 4] = struct.pack('>I', FACT)
    rom[COIL_LIT:COIL_LIT + 4] = struct.pack('>I', chain)
    rom[SCHED_LIT:SCHED_LIT + 4] = struct.pack('>I', SCHED)
    if U32(rom, dw_lit(A)) == _L['DWFRONT']: rom[dw_lit(A):dw_lit(A) + 4] = struct.pack('>I', prev)
    rom[ORG:ORG_END] = b'\xFF' * (ORG_END - ORG)
    return True


def chain(rom, A):
    """the plain COP build -> per-firing dwell cut. AssertionError if the file can't take it."""
    assert supported(A), 'per-firing dwell cut: LFJ1EE only'
    assert U32(rom, SCHED_LIT) == SCHED, 'schedule pointer 0x19E44 not stock'
    head = U32(rom, COIL_LIT)
    assert head != FACT, 'no COP coil hook (cut chain) in this file'
    prev = U32(rom, dw_lit(A))
    assert 0xFE000 <= prev < 0x100000, f'dwell literal holds 0x{prev:X}: no ignition cut'
    assert all(b == 0xFF for b in rom[ORG:ORG_END]), 'flash 0xFB400-0xFB47F not empty'
    code, L = assemble(head, prev)
    rom[ORG:ORG + len(code)] = code
    for l in FACT_LITS:
        if U32(rom, l) == FACT: rom[l:l + 4] = struct.pack('>I', L['PASS'])
    rom[COIL_LIT:COIL_LIT + 4] = struct.pack('>I', FACT)
    rom[SCHED_LIT:SCHED_LIT + 4] = struct.pack('>I', L['ADAPT'])
    rom[dw_lit(A):dw_lit(A) + 4] = struct.pack('>I', L['DWFRONT'])
    return ['per-firing dwell cut: cut chain runs every firing, cuts by short dwell']


# ---------------------------------------------------------------- self-test (emulator)
def _cpu():
    import livesw
    E = _load('tests/sh2emu.py', 'sh2emu')

    class X(livesw._cpu()):
        def step(self, pc, slot=False):
            op = struct.unpack_from('>H', self.rom, pc)[0] if pc < len(self.rom) else 0; n = (op >> 8) & 15; m = (op >> 4) & 15
            if op == 0x0008: self.T = 0; return pc + 2
            if op == 0x0018: self.T = 1; return pc + 2
            if op & 0xF0FF == 0x0029: self.setr(n, self.T); return pc + 2
            if op & 0xF0FF == 0x4001: self.T = self.r[n] & 1; self.setr(n, self.r[n] >> 1); return pc + 2
            if op & 0xF0FF == 0x4022: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
            if op & 0xF0FF == 0x4026: self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x400B: t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
            if op >> 12 == 0xB:
                d = op & 0xFFF; d = d - 4096 if d & 0x800 else d; self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
            if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2
            if op & 0xF00F == 0xF00B: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], E.f2b(self.fr[m])); return pc + 2
            if op & 0xF00F == 0x2006: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x6006:
                self.setr(n, struct.unpack('>I', self.mem(self.r[m], 4))[0]); self.setr(m, self.r[m] + 4); return pc + 2
            if op & 0xF00F == 0x000D:
                a = (self.r[0] + self.r[m]) & 0xFFFFFFFF; v = struct.unpack('>h', self.mem(a, 2))[0]; self.setr(n, v); return pc + 2
            if op & 0xF00F == 0x200B: self.setr(n, self.r[n] | self.r[m]); return pc + 2
            if op & 0xF00F == 0x2009: self.setr(n, self.r[n] & self.r[m]); return pc + 2
            if op & 0xF00F == 0x6007: self.setr(n, ~self.r[m]); return pc + 2
            if op & 0xF0FF == 0x4000: self.T = self.r[n] >> 31; self.setr(n, self.r[n] << 1); return pc + 2
            return super().step(pc, slot)
    return X


def selftest(rom, A):
    """-> 'ALL PASS' or 'FAIL ...' (the str form the app's emulate() reports)"""
    import lcpop
    X = _cpu(); ram = bytearray(0x10000); fails = []
    rom = bytearray(rom)                                        # the same test whatever the settings: 100 rpm hysteresis, and
    rom[IG.OH_TBL['HYST']:IG.OH_TBL['HYST'] + 4] = struct.pack('>f', 100.0)      # without the launch pops (they have their own)
    if lcpop.installed(rom, A): rom[lcpop.TBL['HZ']:lcpop.TBL['HZ'] + 4] = struct.pack('>f', 0.0)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    RB = lambda a: ram[a - 0xFFFF0000]
    L = assemble(U32(rom, ORG + _LIT['chain']), U32(rom, ORG + _LIT['prev']))[1]
    def check(name, ok):
        if not ok: fails.append(name)
    def run(pc, cyl=0, stop=(0xDEAD0,)):
        c = X(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = cyl; c.fr[4] = 12.5; c.PR = 0xDEAD0; c.r[14] = 0x1234; k = 0
        while pc not in stop and k < 6000: pc = c.step(pc); k += 1
        return c, pc
    def fire(cyl):
        c, pc = run(L['ADAPT'], cyl, (SCHED, FACT, 0xDEAD0))
        return pc == SCHED and c.r[4] == cyl and c.PR == 0xDEAD0 and c.r[15] == 0xFFFFE000 and c.r[14] == 0x1234
    f = lambda v: struct.pack('>f', v)
    try:
        S(CUT, b'\x01')
        check('idle: every firing on to 0x9E4E, nothing cut', all(fire(c) and RB(CUT) == 0 for c in range(4)))
        c, pc = run(L['DWFRONT']); check('no cut: dwell answer is the ignition cut\'s', pc == 0xDEAD0 and c.T == 0)
        S(0xFFFFAC58, b'\x01')
        check('ignition-cut latch: every firing cut', all(fire(c) and RB(CUT) == 1 for c in (0, 2, 3, 1)))
        c, pc = run(L['DWFRONT'])
        dw = max(struct.unpack('>f', rom[IG.TBL['DW']:IG.TBL['DW'] + 4])[0], IG.MIN_DWELL)
        check('cutting: T = 1, short dwell', pc == 0xDEAD0 and c.T == 1 and abs(c.fr[3] - dw) < 1e-6)
        S(0xFFFFAC58, b'\x00')
        check('latch released: sparks come back next firing', fire(0) and RB(CUT) == 0)
        # launch: clutch in, stopped, over the launch RPM -> the chain's latch comes on, then off below the hysteresis
        lc = U32(rom, 0xFE0F0); lc_v = struct.unpack('>f', bytes(ram[lc - 0xFFFF0000:lc - 0xFFFF0000 + 4]) if lc >= 0xFFFF0000
                                                       else rom[lc:lc + 4])[0]
        if lc_v == lc_v and lc_v > 1000:
            S(A['clutch'], b'\x01'); S(A['speed'], f(0.0)); S(A['pedal_in'], f(90.0))
            seq = []
            for rpm in (lc_v - 500, lc_v + 100, lc_v - 50, lc_v - 400):
                S(A['rpm'], f(rpm)); run(L['DWFRONT']); fire(0); seq.append(RB(CUT))
            check(f'launch at {lc_v:g}: cut above, hysteresis, released below {seq}', seq == [0, 1, 1, 0])
    except Exception as e:
        fails.append(f'emulator: {e}')
    return 'ALL PASS' if not fails else 'FAIL ' + '; '.join(fails)


# ---------------------------------------------------------------- wiring into the app
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate. st['want'] = True (add it) / False (take it out) / None (keep what the file had).
    Attach after fsplus (it owns the coil literal) and before livesw (outermost)."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); unchain(r, A); return r

    def patch(rom, A, *a, **kw):
        had = unchain(rom, A)
        st['had'] = had                     # add-ons inside (flames' long orange) ask what will be in the file
        try:
            notes = _patch(rom, A, *a, **kw)
        finally:
            st.pop('had', None)
        want = st['want'] if st['want'] is not None else had
        if want and supported(A) and A.get('coil_lit') and _state(rom, A)['igncut']:
            try:
                notes += chain(rom, A)
            except AssertionError as e:
                notes.append(f'per-firing dwell cut not added: {e}')
        elif had:
            notes.append('per-firing dwell cut removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['cutchain'] = installed(rom, A)
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A):
            r = selftest(rom, A); res['per-firing dwell cut'] = (r, [] if r == 'ALL PASS' else [r])
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


def attach(app):
    app.cutchain_st = attach_core()
