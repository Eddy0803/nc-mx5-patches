"""Temperature gauge scale: the dash needle moves evenly with the coolant temperature.

The needle follows byte 0 of CAN 0x420 (coolant in C + 40) through the cluster's own curve (CURVE: what the cluster needs
for each of its 18 needle positions). That curve is almost flat from about 69 to 110 C, so the needle hardly moves there.

Hook: the routine that fills the byte reads the temperature through a small float-read helper (on LFJ1EE literal 0x357C0,
used only there). That call goes to GAUGE:
  1. temperature -> needle position 0-17, from the table (18 temperatures, 18 positions, straight lines between them)
  2. needle position -> what the cluster needs for it (CURVE)
Under the first or over the last temperature the difference is added, so the needle goes on to its stops. A table that
can't be used gives the real temperature, as the factory does. The factory's own handling of a failed sensor comes after
this and is not changed. Only the byte for the dash changes: fan, fuel, spark and OBD use the real temperature. Anything else
that reads the temperature from CAN 0x420 sees the changed value.

Flash 0xE1000-0xE13FF (0xF1000-0xF13FF where the factory uses that). No RAM. Not for a file with RomDrop's changes: its own
gauge table hooks the same call.
"""
import os, struct
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD, LY = LP.AD, LP.LY

VERSION = 0x54475331                    # 'TGS1'
N = 18
TICKS = [float(i) for i in range(N)]
CURVE = [50.0, 55.0, 55.0, 57.8, 61.1, 64.0, 65.5, 68.9, 110.5, 112.0, 114.0, 115.0, 117.0, 118.8, 120.0, 120.5, 123.8, 127.0]
DEFAULTS = {'LO': 50.0, 'HI': 127.0}
T_LIM, V_LIM = (-40.0, 150.0), (0.0, float(N - 1))          # what the form takes

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]
floats = lambda b, a, n=N: list(struct.unpack_from(f'>{n}f', b, a))
pack = lambda v: struct.pack(f'>{len(v)}f', *v)


def supported(A):
    return AD.extra(A, 'gauge') is not None


def _where(A):
    x = AD.extra(A, 'gauge')
    a = x['area']
    assert not any(b < a + 0x400 and a < e for b, e in LY.FLASH.values()), 'temperature gauge flash overlaps another patch'
    return SimpleNamespace(AREA=a, AREA_END=a + 0x400, VER=a, GX=a + 0x10, GV=a + 0x58, CURVE_AT=a + 0xA0, C_17=a + 0xE8, CODE=a + 0x100,
                           LIT=x['lit'], HELPER=x['fn'])


where = AD.by_extra('gauge', _where)            # this calibration's addresses (scripts/addrs.py)


# ---------------------------------------------------------------- ECU code
_SRC = '''
; =============== GAUGE: r4 = where the temperature is -> fr0 = what the cluster gets. Uses r0-r3, fr0-fr7, fpul
GAUGE:
    fmov.s @r4,fr0
    fmov fr0,fr6                ; the real temperature
    fldi0 fr7                   ; how far it is outside the table
    li r1,GX
    fmov.s @r1,fr1
    fcmp/gt fr0,fr1             ; under the first one
    bf g_in
    fmov fr0,fr7
    fsub fr1,fr7
    mov #72,r0                  ; (the positions are 72 bytes behind the temperatures)
    fmov.s @(r0,r1),fr0
    bra g_tick
    nop
g_in:
    mov #17,r3
g_l:
    fmov.s @r1,fr1
    add #4,r1
    fmov.s @r1,fr2
    fcmp/gt fr2,fr0
    bf g_seg                    ; between these two
    dt r3
    bf g_l
    fmov fr0,fr7                ; over the last one
    fsub fr2,fr7
    mov #72,r0
    fmov.s @(r0,r1),fr0
    bra g_tick
    nop
g_seg:
    fsub fr1,fr2
    fldi0 fr3
    fcmp/gt fr3,fr2
    bf g_next                   ; no distance between them: the second one's position
    mov #68,r0
    fmov.s @(r0,r1),fr4
    mov #72,r0
    fmov.s @(r0,r1),fr5
    fsub fr4,fr5
    fsub fr1,fr0
    fmul fr5,fr0
    fdiv fr2,fr0
    fadd fr4,fr0
    bra g_tick
    nop
g_next:
    mov #72,r0
    fmov.s @(r0,r1),fr0
g_tick:                         ; fr0 = needle position: 0 to 17
    fldi0 fr1
    fcmp/gt fr0,fr1
    bf g_t1
    fmov fr1,fr0
g_t1:
    li r1,C_17
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf g_t2
    fmov fr1,fr0
g_t2:
    fcmp/eq fr0,fr0
    bf g_real                   ; not a number (erased table)
    ftrc fr0,fpul
    sts fpul,r0
    cmp/eq #17,r0
    bf g_k
    mov #16,r0
g_k:
    lds r0,fpul
    float fpul,fr1
    fsub fr1,fr0
    shll2 r0
    li r1,CURVE
    add r0,r1
    fmov.s @r1,fr2
    add #4,r1
    fmov.s @r1,fr3
    fsub fr2,fr3
    fmul fr3,fr0
    fadd fr2,fr0
    fadd fr7,fr0
    fcmp/eq fr0,fr0
    bt g_out
g_real:
    fmov fr6,fr0
g_out:
    rts
    nop
    .pool
'''


def _assemble(A):
    N = where(A)
    src = '\n'.join('    .word 0xF004' if s.split(';')[0].strip() == 'fcmp/eq fr0,fr0' else s for s in _SRC.splitlines())
    code, L = sh2text.assemble(LP._fpu(src), N.CODE, dict(GX=N.GX, CURVE=N.CURVE_AT, C_17=N.C_17))
    assert N.CODE + len(code) <= N.AREA_END, f'temperature gauge code ends 0x{N.CODE + len(code):05X}'
    return code, L


assemble = AD.by_extra('gauge', _assemble)


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).VER) == VERSION


def blocked(rom, A):
    """the calibration can take it, but this file can't: the call is changed already (RomDrop's gauge table)"""
    return bool(rom) and supported(A) and not installed(rom, A) and u32(rom, where(A).LIT) != where(A).HELPER


def even(lo, hi):
    """18 temperatures, the same distance apart"""
    return [lo + (hi - lo) * i / (N - 1) for i in range(N)]


def read_state(rom, A=None):
    """-> {LO, HI: the first and last temperature, GX, GV: the table}"""
    G = where(A or AD.bundled(rom)); x, v = floats(rom, G.GX), floats(rom, G.GV)
    return {'LO': x[0], 'HI': x[-1], 'GX': x, 'GV': v}


def edited(s):
    """is the table something else than even steps from LO to HI"""
    return any(abs(a - b) > 0.02 for a, b in zip(s['GX'] + s['GV'], even(s['LO'], s['HI']) + TICKS))


def needle(t, x, v):
    """where the needle stands at t C with this table (the factory's: CURVE, TICKS)"""
    if t <= x[0]: return v[0]
    i = next((i for i in range(N - 1) if t <= x[i + 1]), None)
    if i is None: return v[-1]
    d = x[i + 1] - x[i]
    return v[i] + (t - x[i]) * (v[i + 1] - v[i]) / d if d > 0 else v[i + 1]


def low_when_hot(x, v):
    """the first temperature from 100 C up at which the needle stands clearly lower than the factory's, or None"""
    return next((t for t in range(100, 131) if needle(t, x, v) < needle(t, CURVE, TICKS) - 0.7), None)


def install(rom, A, vals=None):
    """vals: GX, GV (18 temperatures, 18 needle positions; left out = as in the file, or even steps from LO to HI). -> notes.
    AssertionError with the reason (file untouched) if it can't go in"""
    assert supported(A), 'temperature gauge: not available for this calibration'
    G, r, v = where(A), bytearray(rom), dict(vals or {})
    had = read_state(r, A) if installed(r, A) and not {'LO', 'HI'} & set(v) else {}
    x, t = v.get('GX') or had.get('GX') or even(v.get('LO', DEFAULTS['LO']), v.get('HI', DEFAULTS['HI'])), v.get('GV') or had.get('GV') or TICKS
    remove(r, A)
    assert all(b == 0xFF for b in r[G.AREA:G.AREA_END]), f'flash 0x{G.AREA:05X}-0x{G.AREA_END - 1:05X} is not empty'
    assert not blocked(r, A), 'this file has RomDrop in it, which has a gauge table of its own in the same place'
    code, L = assemble(A)
    r[G.VER:G.VER + 4] = struct.pack('>I', VERSION)
    for a, d in ((G.GX, x), (G.GV, t), (G.CURVE_AT, CURVE), (G.C_17, [17.0])): r[a:a + 4 * len(d)] = pack(d)
    r[G.CODE:G.CODE + len(code)] = code
    r[G.LIT:G.LIT + 4] = struct.pack('>I', L['GAUGE'])
    rom[:] = r
    notes = [f'temperature gauge: {x[0]:g} to {x[-1]:g} C' + (' (your own table)' if edited(read_state(r, A)) else ', even steps')]
    low = low_when_hot(x, t)
    if low: notes.append(f'temperature gauge: at {low} C the needle stands LOWER than the factory one would, so overheating is harder to see')
    return notes


def remove(rom, A=None):
    """the factory's pointer back, area erased -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    G = where(A)
    if G.AREA <= u32(rom, G.LIT) < G.AREA_END: rom[G.LIT:G.LIT + 4] = struct.pack('>I', G.HELPER)
    rom[G.AREA:G.AREA_END] = b'\xFF' * (G.AREA_END - G.AREA)
    return True


# ---------------------------------------------------------------- self-test
def expected(t, x, v, curve=None):
    """what the cluster should get at t C, worked out here"""
    curve = curve or CURVE
    if t < x[0]: pos, off = v[0], t - x[0]
    elif t > x[-1]: pos, off = v[-1], t - x[-1]
    else:
        off = 0.0; i = next(i for i in range(N - 1) if t <= x[i + 1]); d = x[i + 1] - x[i]
        pos = v[i] + (t - x[i]) * (v[i + 1] - v[i]) / d if d > 0 else v[i + 1]
    pos = min(17.0, max(0.0, pos)); k = min(int(pos), 16)
    return curve[k] + (pos - k) * (curve[k + 1] - curve[k]) + off


class Emu:
    SP, RET, TEMP = 0xFFFFE000, 0xDEAD0, 0xFFFF6CC8         # (TEMP: any RAM does)

    def __init__(self, rom, A):
        import livesw
        X0 = livesw._cpu()

        class X(X0):
            def decode(self, op):
                n = (op >> 8) & 15
                if op & 0xF0FF == 0xF03D:
                    def h(c, pc, slot): c.FPUL = int(c.fr[n]) & 0xFFFFFFFF; return pc + 2
                elif op & 0xF0FF == 0x005A:
                    def h(c, pc, slot): c.setr(n, c.FPUL); return pc + 2
                else: return super().decode(op)
                return h
        self.X, self.G, self.rom, self.ram = X, where(A), bytearray(rom), bytearray(0x10000)

    def wr(self, a, b): o = a - 0xFFFF0000; self.ram[o:o + len(b)] = b

    def table(self, x=None, v=None):
        if x: self.rom[self.G.GX:self.G.GX + 72] = pack(x)
        if v: self.rom[self.G.GV:self.G.GV + 72] = pack(v)

    def gauge(self, t):
        self.wr(self.TEMP, struct.pack('>f', t))
        c = self.X(self.rom, self.ram); c.r[15], c.r[4], c.PR, pc, k = self.SP, self.TEMP, self.RET, u32(self.rom, self.G.LIT), 0
        while pc != self.RET:
            pc = c.step(pc); k += 1
            assert k < 1000, 'no end'
        assert c.r[15] == self.SP and not set(c.tr) & set(range(8, 16)) and not set(c.tf) & set(range(12, 16)), 'a register the factory needs was changed'
        return c.fr[0]


TEMPS = (-30.0, 0.0, 20.0, 49.9, 50.0, 55.0, 60.0, 65.0, 70.0, 80.0, 86.2, 90.0, 95.0, 100.0, 105.0, 110.0, 115.0, 120.0, 126.9, 127.0, 135.0)


def selftest(rom, A=None, full=False):
    """-> [(ok, what)]. The file's own table is only compared with what it should give: the table editor can change it"""
    A = A or AD.bundled(rom); G = where(A); out, nan = [], float('nan')
    check = lambda what, ok, info='': out.append((bool(ok), what + (f' ({info})' if info and not ok else '')))
    near = lambda a, b, e=0.01: abs(a - b) < e
    code, L = assemble(A)
    check('hook and code in place', u32(rom, G.LIT) == L['GAUGE'] and bytes(rom[G.CODE:G.CODE + len(code)]) == code)
    check('the cluster curve is as it should be', all(near(a, b, 1e-4) for a, b in zip(floats(rom, G.CURVE_AT), CURVE)) and floats(rom, G.C_17, 1) == [17.0])

    def compare(what, x, v):
        e = Emu(rom, A); e.table(x, v)
        bad = [(t, e.gauge(t), expected(t, x, v)) for t in TEMPS]
        bad = [b for b in bad if not near(b[1], b[2])]
        check(what, not bad, bad[:2])
    s = read_state(rom, A)
    if all(a == a for a in s['GX'] + s['GV']) and all(a <= b for a, b in zip(s['GX'], s['GX'][1:])): compare('this file\'s table', s['GX'], s['GV'])
    compare('even steps, 50 to 127 C', even(50.0, 127.0), TICKS)
    compare('even steps, 20 to 105 C', even(20.0, 105.0), TICKS)
    compare('half of the needle\'s travel', even(50.0, 127.0), [i / 2 for i in range(N)])
    compare('positions out of 0-17 are held there', even(50.0, 127.0), [-5.0] * 9 + [30.0] * 9)
    compare('all temperatures the same', [60.0] * N, TICKS)
    e = Emu(rom, A); e.table(even(50.0, 127.0), TICKS)
    g = [e.gauge(40 + 0.5 * i) for i in range(190)]
    check('hotter never gives less', all(a <= b + 1e-4 for a, b in zip(g, g[1:])))
    e.table(list(CURVE), TICKS)
    check('the cluster curve as the table: the factory gauge', all(near(e.gauge(t), t) for t in TEMPS))
    for what, x, v in (('erased table', [nan] * N, [nan] * N), ('erased positions', even(50.0, 127.0), [nan] * N)):
        e = Emu(rom, A); e.table(x, v); check(what + ': the real temperature', all(near(e.gauge(t), t) for t in TEMPS))
    c = bytearray(rom); remove(c, A)
    check('removal puts the factory back', u32(c, G.LIT) == G.HELPER and all(b == 0xFF for b in c[G.AREA:G.AREA_END]) and not installed(c, A))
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
CAT, TABLE = 'Instrument Cluster - Temperature Gauge', 'Temperature Gauge - Needle Position vs Coolant Temperature (custom patch)'
HINT = ('The factory needle hardly moves between about 69 and 110 C. Here you say where it stands at each of 18 temperatures: 0 = bottom, '
        '17 = top, and between two points it moves evenly. Every number can be changed. Only the dash changes: the ECU still uses the real '
        f'temperature for fan, fuel and spark. The same table is in Edit tables, under "{CAT}".')
BLOCKED = 'NOT AVAILABLE: this file has RomDrop in it'
BLOCKED_NOTE = ("The temperature gauge scale can't go into this file, because it has RomDrop in it.\n\nRomDrop has a gauge table of its "
                'own, in the same place. Change that one instead.')
TITLE = 'Temperature gauge scale: where the needle on the dash stands'
_CORE_ST = None


def tables_xml(A):
    G = where(A)
    return ('<scaling name="tgs_c" units="deg C" toexpr="x" frexpr="x" format="%0.1f" min="-40" max="150" inc="1" storagetype="float" endian="big"/>\n'
            '<scaling name="tgs_pos" units="needle position (0 = bottom, 17 = top)" toexpr="x" frexpr="x" format="%0.1f" min="0" max="17" inc="0.5" storagetype="float" endian="big"/>\n'
            f'<table level="4" type="2D" category="{CAT}" swapxy="true" name="{TABLE}" address="{G.GV:x}" elements="{N}" scaling="tgs_pos">\n'
            f'  <table type="Y Axis" name="Coolant Temperature" address="{G.GX:x}" elements="{N}" scaling="tgs_c"/>\n</table>\n')


def attach_core():
    """wrap core.patch / state / emulate / defs_source. Attach last. st['want']: None = keep what the file has, dict = these
    settings, False = take it out"""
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
        want = st['want'] if st['want'] is not None else (had or False)
        if want is not False and supported(A):
            try:
                notes += install(rom, A, {**{k: (had or {}).get(k) for k in ('GX', 'GV')}, **want})
            except AssertionError as ex:
                notes.append(f'temperature gauge not added: {ex}')
        elif had: notes.append('temperature gauge removed (factory gauge)')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['tempgauge'] = read_state(rom, A) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['temperature gauge'] = selftest_result(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_tempgauge.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- temperature gauge -->\n' + tables_xml(A))
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('tempgauge', [CAT])
    return st


def form_of(s):
    """core.state's entry (or None) -> the form: X = 18 temperatures, V = the needle position at each"""
    ok = lambda v, d: [round(a, 1) if a == a and abs(a) < 1000 else b for a, b in zip(v, d)]
    s, x = s or {}, even(DEFAULTS['LO'], DEFAULTS['HI'])
    return {'X': ok(s.get('GX', x), x), 'V': ok(s.get('GV', TICKS), TICKS)}


def check_form(d, have=None):
    """{X, V as typed} -> {GX, GV}. ValueError with the reason if one is wrong. have: the file's own (numbers left alone stay
    exactly as they are)"""
    own, out = form_of(have) if have else {}, {}
    for k, g, what, (lo, hi), unit in (('X', 'GX', 'temperature', T_LIM, ' C'), ('V', 'GV', 'needle position', V_LIM, '')):
        v = d.get(k) or []
        if len(v) != N: raise ValueError(f'Temperature gauge: {N} numbers are needed for the {what}')
        out[g] = []
        for i, a in enumerate(v):
            try: a = float(str(a).replace(',', '.'))
            except ValueError: a = float('nan')
            if not a == a: raise ValueError(f'Temperature gauge: {what} {i + 1} must be a number')
            if own and a == own[k][i] and have[g][i] == have[g][i]: a = have[g][i]
            elif not lo <= a <= hi: raise ValueError(f'Temperature gauge: {what} {i + 1} must be {lo:g} to {hi:g}{unit}')
            out[g].append(a)
    for i, (a, b) in enumerate(zip(out['GX'], out['GX'][1:])):
        if a > b: raise ValueError(f'Temperature gauge: the temperatures must rise from left to right, and number {i + 2} ({b:g} C) is under the one before it')
    return out


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    import theme as T
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.tgs_on = tk.BooleanVar(value=False)
    app.tgs_vars = {k: [tk.StringVar() for _ in range(N)] for k in ('X', 'V')}
    app.tgs_have = None
    sec = app.make_section('tempgauge', TITLE, app.tgs_on); fr = sec.content
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=760).grid(row=0, column=0, sticky='w', padx=4, pady=(2, 4))
    grid = ttk.Frame(fr); grid.grid(row=1, column=0, sticky='w')
    for i in range(N):
        r, c = i // 9 * 3 + 1, i % 9 + 1
        for n, (k, name) in enumerate((('X', 'Temperature, C'), ('V', 'Needle position'))):
            if c == 1: ttk.Label(grid, text=name).grid(row=r + n, column=0, sticky='w', padx=4, pady=(8 if n == 0 else 0, 0))
            ttk.Entry(grid, textvariable=app.tgs_vars[k][i], width=6, justify='center').grid(row=r + n, column=c, padx=2, pady=(8 if n == 0 else 0, 2))
    bar = ttk.Frame(fr); bar.grid(row=2, column=0, sticky='w', pady=(8, 2)); app.tgs_ends = {}

    def fill(x, v):
        for k, a in (('X', x), ('V', v)):
            for var, b in zip(app.tgs_vars[k], a): var.set(f'{round(b, 1):g}')

    def steps():
        try: lo, hi = (float(app.tgs_ends[k].get().replace(',', '.')) for k in ('LO', 'HI'))
        except ValueError: lo = hi = 0.0
        if not T_LIM[0] <= lo < hi <= T_LIM[1]:
            messagebox.showerror('NC Patcher', f'Temperature gauge: even steps need two temperatures from {T_LIM[0]:g} to {T_LIM[1]:g} C, the lower one first'); return
        fill(even(lo, hi), TICKS)
    app.tgs_steps = steps
    for k, name in (('LO', 'Fill in even steps from'), ('HI', 'to')):
        app.tgs_ends[k] = tk.StringVar(value=f'{DEFAULTS[k]:g}')
        ttk.Label(bar, text=name).pack(side='left', padx=4); ttk.Entry(bar, textvariable=app.tgs_ends[k], width=6, justify='center').pack(side='left')
    ttk.Label(bar, text='C').pack(side='left', padx=4); ttk.Button(bar, text='Fill in', command=steps).pack(side='left', padx=4)
    ttk.Button(bar, text='Factory needle', command=lambda: fill(CURVE, TICKS)).pack(side='left', padx=4)
    no = lambda: bool(app.A) and blocked(app.rom, app.A)

    def say_no(_=None):                                             # a click on the greyed-out box
        if no(): messagebox.showwarning('NC Patcher', BLOCKED_NOTE)
    sec.chk.bind('<Button-1>', say_no, add='+')
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        app.tgs_have = (stt or {}).get('tempgauge')
        f = form_of(app.tgs_have); fill(f['X'], f['V'])
        app.tgs_on.set(bool(app.tgs_have))
        sec.chk.config(state='disabled' if no() else 'normal')
        sec.title.config(text='Temperature gauge scale - ' + BLOCKED if no() else TITLE, foreground=T.ERR if no() else '')

    def save_patched():
        want = False
        if app.tgs_on.get() and app.A and supported(app.A):
            try: want = check_form({k: [v.get() for v in vs] for k, vs in app.tgs_vars.items()}, app.tgs_have)
            except ValueError as e:
                messagebox.showerror('NC Patcher', str(e)); return
        st['want'] = want
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    fill(even(DEFAULTS['LO'], DEFAULTS['HI']), TICKS)
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass


import descriptions as _descriptions                # what this patch does (patch tab, table editor, both apps)
_descriptions.EXTRA['tempgauge'] = ('Makes the temperature needle on the dash move evenly with the coolant temperature. '
                                    'The factory needle hardly moves between about 69 and 110 C.')
_descriptions.PATCH[TABLE] = ('Where the dash needle stands (0 = bottom, 17 = top) at each coolant temperature. Keep the temperatures rising '
                              'from left to right. Between two points the needle moves evenly.')
