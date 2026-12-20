"""ECU torque in the datalog (LFJ1EE). Needs the public OBD live data patch.

The NC only allows RAM reads with the engine off, and no Mazda mode $22 value carries the torque the ECU calculates, so
this answers three more mode $01 PIDs:
  E9  ECU engine torque, Nm   (FFFF7018: what the factory torque model calculates, what DSC compares against)
  EA  ECU torque limit, Nm    (FFFF7024: DSC / TC prototype / torque-demand pedal; 0xFFFF = none)
  EB  torque-demand target, Nm (the torque-demand pedal's demand while it is active; 0xFFFF = not active)
  each u16 = (Nm + 100) * 10, so -100 .. 6453.4 Nm in 0.1 Nm; 0xFFFF = none / invalid (NaN, or out of range)

How: the public patch answers E1-E8 and F1-FF itself and passes every other PID to the factory routines through two
pointers it keeps at 0xFEC00 (support check) and 0xFEC04 (data). Those two pointers -> SUP2 / DATA2 here, which answer
E9-EB and pass everything else on to what the pointers held before. Removal puts the two pointers back.
Read-only towards the car: it only adds answers.

Flash 0xFD020-0xFD0EF (free in scripts/layout.py, between the rev-match gearing and the TC torque prototype; tests/addons.py
checks no other patch uses it). No RAM.
"""
import struct

import core as _core


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


SA = _load('scripts/sh_asm.py', 'sh_asm')
OB = _load('scripts/build_obdpid.py', 'build_obdpid')
LY = _load('scripts/layout.py', 'layout')

AREA, AREA_END = 0xFD020, 0xFD0F0
PREV = AREA                               # 2 x u32: what ORIG_SUP / ORIG_DATA held
CODE = AREA + 8
PIDS = (0xE9, 0xEA, 0xEB)
ACTUAL, LIMIT = 0xFFFF7018, 0xFFFF7024
TQD_ACT, TQD_DEM = 0xFFFFAC9E, 0xFFFFACE4  # the torque-demand pedal (tqdemand.py): active flag, demand
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'ECU torque PIDs flash overlaps a public patch'
assert OB.ORIG_SUP == 0xFEC00 and OB.ORIG_DATA == 0xFEC04
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES), 'the public OBD patch answers these PIDs itself'


def supported(A):
    return bool(A) and A.get('cal') == 'LFJ1EE'


def obd_installed(rom):
    s = OB.find_sites(rom)
    return bool(s) and struct.unpack_from('>I', rom, s[0])[0] == OB.CODE


def assemble():
    a = SA.Asm(CODE); W = a.w
    # SUP2(r4 = mode, r5 = pid): 0 = supported, for E9-EB; else what the pointer held
    a.L('SUP2')
    W(0x6053); W(0x600E); W(0x7017); W(0xE103); W(0x3012); a.br('bt', 'SO')   # r0 = pid + 23 (E9 -> 0); >= 3 -> pass
    W(0x000B); W(0xE000)                                                    # rts ; r0 = 0
    a.L('SO'); a.lit('movl', 1, 'P_PSUP'); W(0x6112); W(0x412B); W(0x0009)  # jmp @[PREV_SUP]
    # DATA2(r4 = pid, r5 = buffer): bytes written -> r0
    a.L('DATA2')
    W(0x6043); W(0x600E); W(0x7017); W(0xE103); W(0x3012); a.br('bt', 'DO')
    W(0x6303)                                                               # r3 = 0 / 1 / 2
    a.lit('movl', 1, 'P_ACT'); W(0x2338); a.br('bt', 'GOT')                 # E9: actual torque
    a.lit('movl', 1, 'P_LIM'); W(0x6033); W(0x8801); a.br('bt', 'GOT')      # EA: torque limit
    a.lit('movl', 1, 'P_TQDA'); W(0x6010); W(0x8801); a.br('bf', 'INV')     # EB: demand, only while active
    a.lit('movl', 1, 'P_TQDD')
    a.L('GOT'); W(0xF018)                                                   # fr0 = value
    a.lit('mova', 0, 'C_100'); W(0xF108); W(0xF010)                         # + 100
    a.lit('mova', 0, 'C_10'); W(0xF108); W(0xF012)                          # * 10
    W(0xF004); a.br('bf', 'INV')                                            # NaN -> invalid
    W(0xF18D); W(0xF015); a.br('bf', 'ZERO')                                # <= 0 -> 0 (-100 Nm or less)
    a.lit('mova', 0, 'C_MAX'); W(0xF108); W(0xF015); a.br('bt', 'INV')      # > 65534 -> none
    W(0xF03D); W(0x005A); a.br('bra', 'WR'); W(0x0009)                      # r0 = int
    a.L('ZERO'); a.br('bra', 'WR'); W(0xE000)
    a.L('INV'); W(0xE0FF)                                                   # 0xFFFF
    a.L('WR'); W(0x8051); W(0x4019); W(0x8050); W(0x000B); W(0xE002)        # big-endian u16 ; 2 bytes
    a.L('DO'); a.lit('movl', 1, 'P_PDATA'); W(0x6112); W(0x412B); W(0x0009) # jmp @[PREV_DATA]
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_PSUP', P(PREV)), ('P_PDATA', P(PREV + 4)), ('P_ACT', P(ACTUAL)), ('P_LIM', P(LIMIT)),
            ('P_TQDA', P(TQD_ACT)), ('P_TQDD', P(TQD_DEM)), ('C_100', F(100.0)), ('C_10', F(10.0)), ('C_MAX', F(65534.0))])
    code = a.assemble()
    assert CODE + len(code) <= AREA_END, f'ECU torque PIDs code too long (ends 0x{CODE + len(code):05X})'
    return code, a.labels


def installed(rom, A=None):
    L = assemble()[1]
    return struct.unpack_from('>I', rom, OB.ORIG_SUP)[0] == L['SUP2']


def remove(rom, A=None):
    if not installed(rom): return False
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV:PREV + 8]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    return True


def install(rom, A):
    assert supported(A), 'ECU torque PIDs: LFJ1EE only'
    remove(rom)
    assert obd_installed(rom), 'ECU torque PIDs need the OBD live data patch'
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    code, L = assemble()
    rom[PREV:PREV + 8] = rom[OB.ORIG_SUP:OB.ORIG_SUP + 8]
    rom[CODE:CODE + len(code)] = code
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP2'], L['DATA2'])
    return ['ECU torque in the datalog: PIDs E9 engine torque, EA torque limit, EB torque demand']


def decode(b):
    """2 reply bytes -> Nm ('' = none / invalid)"""
    v = int.from_bytes(b[:2], 'big')
    return '' if v == 0xFFFF else round(v / 10 - 100, 1)


# ---------------------------------------------------------------- emulator test (run before every save)
def selftest(rom, A):
    E = _load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b = E.CPU, E.f2b

    class XCPU(CPU):
        FPUL = 0
        def step(self, pc, slot=False):
            op = struct.unpack_from('>H', self.rom, pc)[0]; n, m = (op >> 8) & 15, (op >> 4) & 15
            if op & 0xF00F == 0xF004: self.T = int(self.fr[n] == self.fr[m]); return pc + 2
            if op & 0xF00F == 0x600E: self.setr(n, self.sx8(self.r[m] & 0xFF)); return pc + 2
            return super().step(pc, slot)

    rom = bytearray(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    code, L = assemble()
    check('hooks in place', installed(rom) and struct.unpack_from('>I', rom, OB.ORIG_DATA)[0] == L['DATA2'])
    if fails: return 'SOME FAILED', fails
    psup, pdata = struct.unpack_from('>2I', rom, PREV)
    BUF = 0xFFFFB000
    def data(pid, signed_pid=False):
        S(BUF, b'\xAA\xAA\xAA')
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = (pid - 256) & 0xFFFFFFFF if signed_pid else pid; c.r[5] = BUF
        c.call(L['DATA2'], stop_at=pdata)
        return c, bytes(ram[BUF - 0xFFFF0000:BUF - 0xFFFF0000 + 3])
    def sup(pid):
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = 1; c.r[5] = pid; c.call(L['SUP2'], stop_at=psup)
        return c
    for p in PIDS:
        c = sup(p); check(f'{p:02X} supported', not c.stopped and c.r[0] == 0)
    for p in (0xE8, 0xEC, 0x0C, 0xF0):
        c = sup(p); check(f'{p:02X} passed on to the previous support check', c.stopped)
        c, _ = data(p); check(f'{p:02X} data passed on (r4 / r5 untouched)', c.stopped and c.r[4] == p and c.r[5] == BUF)
    S(ACTUAL, f2b(187.36)); c, b = data(0xE9)
    check('E9 = engine torque 187.36 Nm -> 187.3 (0.1 Nm steps), 2 bytes, third byte untouched',
          not c.stopped and c.r[0] == 2 and decode(b) == 187.3 and b[2] == 0xAA, f'{b.hex()} {decode(b)}')
    c, b2 = data(0xE9, signed_pid=True); check('  pid passed sign-extended too', b2[:2] == b[:2])
    S(ACTUAL, f2b(-35.0)); _, b = data(0xE9); check('negative torque (-35)', decode(b) == -35.0, f'{decode(b)}')
    S(ACTUAL, f2b(-250.0)); _, b = data(0xE9); check('below -100: 0 (= -100)', decode(b) == -100.0)
    S(ACTUAL, f2b(float('nan'))); _, b = data(0xE9); check('NaN: invalid', decode(b) == '')
    S(LIMIT, f2b(65537.0)); _, b = data(0xEA); check('EA no limit (65537): none', decode(b) == '')
    S(LIMIT, f2b(120.0)); _, b = data(0xEA); check('EA limit 120', decode(b) == 120.0)
    S(TQD_ACT, b'\x00'); S(TQD_DEM, f2b(90.0)); _, b = data(0xEB); check('EB demand not active: none', decode(b) == '')
    S(TQD_ACT, b'\x01'); _, b = data(0xEB); check('EB demand 90 while active', decode(b) == 90.0)
    c = bytearray(rom); remove(c)
    check('removal puts the two pointers back', struct.unpack_from('>2I', c, OB.ORIG_SUP) == (psup, pdata)
          and all(x == 0xFF for x in c[AREA:AREA_END]))
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- wiring into the app
LOG = [(0xE9, 'ECU torque Nm', 2, 'x,10,/,100,-', 'tq10', 0, True),
       (0xEA, 'ECU torque limit Nm', 2, 'x,10,/,100,-', 'tq10', 0, False),
       (0xEB, 'Torque demand Nm', 2, 'x,10,/,100,-', 'tq10', 0, False)]
_CORE_ST = None
_HAVE = {'tq': False}


def attach_core():
    """wrap core.patch / state / emulate (installed on every LFJ1EE save that has the OBD live data patch), and add
    E9-EB to the datalogger's channels (shown only when the ECU answers E9)."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': True}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom); remove(rom)
        notes = _patch(rom, A, *a, **kw)
        if st['want'] and supported(A) and obd_installed(rom): notes += install(rom, A)
        elif had: notes.append('ECU torque in the datalog removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A); s['tqlog'] = installed(rom); return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom): res['tqlog'] = selftest(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    # ---- datalogger: three more patch PIDs
    if not any(p == 0xE9 for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
        _dec = core.decode_patch
        core.decode_patch = lambda kind, b: decode(b) if kind == 'tq10' else _dec(kind, b)
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels
        def probe_patch(pt):
            res = _probe(pt); _HAVE['tq'] = False
            if res[0] is not None:
                try:
                    r = pt.request(bytes([0x01, 0xE9]))
                    _HAVE['tq'] = bool(r) and r[0] == 0x41 and 0xE9 in LG._parse_patch(r)
                except Exception:
                    pass
            return res
        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['tq'] or c[1] not in PIDS]
        LG.probe_patch, LG.patch_channels = probe_patch, patch_channels
    except Exception:
        pass
    return st


def attach(app):
    """an 'ECU torque values (E9-EB)' box in the OBD live data frame: unticked = not installed / taken out"""
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()
    app.dep_rules = getattr(app, 'dep_rules', []) + [('tqlog_keep', 'tqlog', ('ob_on',))]      # patchrm greys it out without these
    app.tqlog_keep = tk.BooleanVar(value=True)
    if hasattr(app, 'make_section') and 'obd' in app.sections:
        fr = app.make_section('tqlog', 'ECU torque values E9-EB for the datalog - needs OBD live data', app.tqlog_keep,
                              parent=app.sections['obd'].sub).content
        ttk.Label(fr, text='E9 engine torque, EA torque limit, EB torque-demand target, in Nm. Only adds answers.',
                  style='Hint.TLabel').pack(anchor='w', padx=6, pady=(0, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched
    def set_defaults(stt=None):
        _set_defaults(stt)
        s = stt or {}                               # ticked if the file has it, or has no OBD live data patch yet
        app.tqlog_keep.set(bool(s.get('tqlog')) or not s.get('obdpid'))
    def save_patched():
        st['want'] = app.tqlog_keep.get()
        try:
            _save()
        finally:
            st['want'] = True
    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['tqlog'] = "Adds the ECU's own torque values (E9-EB) to the datalog."
