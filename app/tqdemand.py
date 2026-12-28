"""Torque-demand pedal (prototype). Off by default. The addresses below are LFJ1EE's; where(A) has each calibration's.

Stock LFJ1EE is pedal -> throttle angle: the routine at 0x4057A picks a per-gear "APP to TP Desired" map (pedal x rpm)
and writes the desired throttle to FFFF7234; later code clamps it between the "APP to TP Desired - Max / Min" maps
(pedal only) and rate-limits it. Separately, the factory has an engine torque model (Nm tables vs rpm x load around
0x3C800) and a torque LIMIT (FFFF7024, 65537 = none) that DSC uses: the torque code (0x3CCF4) and the throttle module
(around 0x97572) read it through the float-read helper 0x1B984, and the throttle closes to hold it.

This prototype makes the pedal ask for torque, Fiesta-style, from those factory pieces:
  - Torque Demand table: Nm vs pedal x rpm (yours to tune).
  - While active, the desired throttle is the factory's own "APP to TP Desired - Max" for that pedal (the most the
    factory ever allows there, so the throttle can never open further than stock code allows at that pedal), and the
    torque limit the factory reads becomes min(its own limit, Torque Demand): the factory's model and throttle control
    close the throttle to deliver the demand.
  - Active only with Enable > 0, pedal above Active Above Pedal (default 3 %: idle, overrun and cruise stay stock),
    rpm above Min RPM (default 1200), and a valid demand (NaN or <= 0 -> stock). Demand is capped at 400 Nm.
  - The 100 % pedal column defaults to 300 Nm, above anything the engine makes: full throttle is stock.
If the factory ignored the limit, the worst case is the throttle at the factory Max map for that pedal.

Hooks (no public code changed; all are literal slots, put back on removal):
  0x406BC  the 3D interpolation the per-gear map lookup calls (0x20DC)  -> CEIL: stock lookup, then the above
  0x406FC  the 2D lookup on the invalid-gear path (0x2068)              -> T2D: clears the active flag, then 0x2068
  0x3CF38, 0x97370  the float-read helper (0x1B984, or TC's TQWRAP)     -> DEMWRAP: previous, then min with demand
           when it reads FFFF7024 and the flag is set. Changes only fr0, like the helper.
TC's torque-limit prototype chains underneath (both limits apply: the lower wins), and TC's pedal method still works:
it lowers the pedal, so the demand drops with it.

Flash: code 0xFCB00-0xFCBFF; tables 0xFDE00-0xFDFFF. RAM: FFFFAC9E u8 active, FFFFACE4 f32 demand (Nm).
tests/addons.py checks no other patch uses them, none are referenced by LFJ1EE factory code.
FFFF7024 is in the torque model's Nm: the factory compares it with the actual torque FFFF7018 as it is (0x3D2E4).
"""
import os, struct
from types import SimpleNamespace

import core as _core


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
TC = _load('scripts/build_tc.py', 'build_tc')
LY = _load('scripts/layout.py', 'layout')

CODE, CODE_END = 0xFCB00, 0xFCC00
TAREA, TAREA_END = 0xFDE00, 0xFE000
NA, NR = 10, 8                            # pedal points, rpm points
TBL = {'EN': 0xFDE00, 'PACT': 0xFDE04, 'RPMMIN': 0xFDE08, 'VER': 0xFDE0C,
       'DESC': 0xFDE10,                   # descriptor for the factory 3D lookup: (NA << 16 | NR), APP axis, RPM axis, data, 0
       'APP': 0xFDE24, 'RPM': 0xFDE24 + 4 * NA, 'DEM': 0xFDE24 + 4 * (NA + NR)}
PREV = TBL['DEM'] + 4 * NA * NR           # 4 x u32: what the four literal slots held
VERSION = 1
RAM_ACT, RAM_DEM = 0xFFFFAC9E, 0xFFFFACE4
DEM_CAP = 400.0
assert PREV + 16 <= TAREA_END

APP_AX = [0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0, 80.0, 100.0]
RPM_AX = [1000.0, 2000.0, 3000.0, 4000.0, 5000.0, 6000.0, 7000.0, 7500.0]
_WOT = [140.0, 165.0, 175.0, 185.0, 188.0, 180.0, 160.0, 150.0]   # roughly the NC 2.0's published curve, Nm
def _default_demand():
    """[rpm][app]: linear in pedal, reaching full engine torque near 90 % pedal; 100 % = 300 (no limit)"""
    return [[(300.0 if a >= 100 else round(min(w, w * 1.1 * a / 100.0), 1)) for a in APP_AX] for w in _WOT]
DEFAULTS = {'EN': 0.0, 'PACT': 3.0, 'RPMMIN': 1200.0, 'DEM': _default_demand()}
LIMITS = {'EN': (0.0, 1.0), 'PACT': (1.0, 20.0), 'RPMMIN': (800.0, 3000.0), 'DEM': (0.0, DEM_CAP)}
NAMES = {'EN': 'Torque-demand pedal on', 'PACT': 'Active above pedal (%)', 'RPMMIN': 'Active above rpm',
         'DEM': 'Torque demand (Nm)'}

for a, e in ((CODE, CODE_END), (TAREA, TAREA_END)):
    assert not any(x < e and a < y for x, y in LY.FLASH.values()), 'torque-demand flash overlaps a public patch'
for r in (RAM_ACT, RAM_DEM):
    assert not any(x <= r < y for x, y in LY.RAM.values()), 'torque-demand RAM overlaps a public patch'


def supported(A):
    return AD.extra(A, 'demand') is not None and AD.extra(A, 'torque') is not None


def _where(A):
    x, t = AD.extra(A, 'demand'), AD.extra(A, 'torque'); h = t['helper']
    return SimpleNamespace(SITES={'I3D': x['lit3'], 'I2D': x['lit2'], 'RD1': t['sites'][0], 'RD2': t['sites'][1]},
                           STOCK={'I3D': x['look3'], 'I2D': x['look2'], 'RD1': h, 'RD2': h}, LIMIT=t['limit'], ACTUAL=t['actual'],
                           TPMAX_DESC=x['most'], FN=x['fn'], GEAR=x['gear'], TPD=x['out'])       # (most throttle for a pedal: a table over pedal)


where = AD.by_extra('demand', _where)


# ---------------------------------------------------------------- code
def assemble(A):
    a = SA.Asm(CODE); W = a.w; N = where(A)
    # ===== CEIL: in place of the factory 3D lookup in the per-gear pedal map routine. r4 = descriptor, fr4 = pedal,
    # fr5 = rpm; returns fr0. Caller-saved registers (r0-r7, fr0-fr11) are free, as for the routine it replaces.
    a.L('CEIL')
    W(0x4F22)                                                            # sts.l pr,@-r15
    a.lit('movl', 0, 'P_I3D'); W(0x400B); W(0x0009)                      # fr0 = stock map (factory lookup)
    W(0xFF0B)                                                            # push fr0 (the result, unless we change it)
    a.lit('movl', 1, 'P_ACT'); W(0xE000); W(0x2100)                      # active = 0
    a.lit('movl', 1, 'P_EN'); W(0xF118); W(0xF28D); W(0xF125); a.br('bf', 'DONE')   # Enable > 0 (NaN: no)
    a.lit('movl', 1, 'P_POUT'); W(0xF418)                                # fr4 = pedal
    a.lit('movl', 1, 'P_PACT'); W(0xF118); W(0xF415); a.br('bf', 'DONE')            # pedal > Active pedal (NaN: no)
    a.lit('movl', 1, 'P_RPM'); W(0xF518)                                 # fr5 = rpm
    a.lit('movl', 1, 'P_RMIN'); W(0xF118); W(0xF515); a.br('bf', 'DONE')            # rpm > Min RPM (NaN: no)
    a.lit('movl', 4, 'P_DESC'); a.lit('movl', 0, 'P_I3D'); W(0x400B); W(0x0009)    # fr0 = demand (pedal, rpm)
    W(0xF18D); W(0xF015); a.br('bf', 'DONE')                             # > 0 (NaN, 0 or negative: stock)
    a.lit('mova', 0, 'C_CAP'); W(0xF108); W(0xF015); a.br('bf', 'CAPOK'); W(0x0009); W(0xF01C)   # <= 400
    a.L('CAPOK')
    a.lit('movl', 1, 'P_DEM'); W(0xF10A)                                 # demand -> RAM
    a.lit('movl', 1, 'P_POUT'); W(0xF418)                                # fr4 = pedal
    a.lit('movl', 4, 'P_TPMAX'); a.lit('movl', 0, 'P_I2D'); W(0x400B); W(0x0009)   # fr0 = factory TP Max (pedal)
    W(0xF004); a.br('bf', 'DONE')                                        # NaN: stock
    W(0xF1F8)                                                            # fr1 = stock map value (top of stack)
    W(0xF015); a.br('bt', 'HI'); W(0x0009); W(0xF01C)                    # fr0 = max(TP Max, stock)
    a.L('HI'); W(0xFF0A)                                                 # replace the stacked result
    a.lit('movl', 1, 'P_ACT'); W(0xE001); W(0x2100)                      # active = 1
    a.L('DONE')
    W(0xF0F9); W(0x4F26); W(0x000B); W(0x0009)                           # pop fr0 ; lds.l @r15+,pr ; rts
    # ===== T2D: the invalid-gear path's 2D lookup: no demand there
    a.L('T2D')
    a.lit('movl', 1, 'P_ACT'); W(0xE000); W(0x2100)
    a.lit('movl', 0, 'P_I2D'); W(0x402B); W(0x0009)                      # jmp 0x2068 (r4 / fr4 untouched)
    # ===== DEMWRAP: in place of the float-read helper at the torque code / throttle module. Changes only fr0.
    a.L('DEMWRAP')
    W(0x4F22); W(0x2F06); W(0x2F16); W(0x0029); W(0x2F06)               # push pr, r0, r1, T
    a.lit('movl', 1, 'P_PRD'); W(0x6112); W(0x410B); W(0x0009)           # fr0 = previous helper (@r4, or TC's wrap)
    a.lit('movl', 1, 'P_LIM'); W(0x3140); a.br('bf', 'WX')              # reading the torque limit?
    a.lit('movl', 1, 'P_ACT'); W(0x6010); W(0x8801); a.br('bf', 'WX')    # active?
    W(0xFF1B)                                                            # push fr1
    a.lit('movl', 1, 'P_DEM'); W(0xF118); W(0xF015); a.br('bf', 'WP'); W(0x0009); W(0xF01C)   # fr0 = min(fr0, demand)
    a.L('WP'); W(0xF1F9)                                                 # pop fr1
    a.L('WX'); W(0x60F6); W(0x8801); W(0x61F6); W(0x60F6); W(0x4F26); W(0x000B); W(0x0009)   # pop T, r1, r0, pr ; rts
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_I3D', P(N.STOCK['I3D'])), ('P_I2D', P(N.STOCK['I2D'])), ('P_ACT', P(RAM_ACT)), ('P_EN', P(TBL['EN'])),
            ('P_POUT', P(A['pedal_out'])), ('P_PACT', P(TBL['PACT'])), ('P_RPM', P(A['rpm'])), ('P_RMIN', P(TBL['RPMMIN'])),
            ('P_DESC', P(TBL['DESC'])), ('C_CAP', F(DEM_CAP)), ('P_DEM', P(RAM_DEM)), ('P_TPMAX', P(N.TPMAX_DESC)),
            ('P_PRD', P(PREV + 8)), ('P_LIM', P(N.LIMIT))])
    code = a.assemble()
    assert CODE + len(code) <= CODE_END, f'torque-demand code too long (ends 0x{CODE + len(code):05X})'
    return code, a.labels


# ---------------------------------------------------------------- install / remove
def _lits(rom, A):
    return {k: struct.unpack_from('>I', rom, a)[0] for k, a in where(A).SITES.items()}


def installed(rom, A):
    if not supported(A): return False
    L = assemble(A)[1]
    return _lits(rom, A)['I3D'] == L['CEIL']


def read_tables(rom):
    f = lambda a: struct.unpack_from('>f', rom, a)[0]
    ok = lambda x, k: x == x and LIMITS[k][0] <= x <= LIMITS[k][1]
    out = {k: (f(TBL[k]) if ok(f(TBL[k]), k) else DEFAULTS[k]) for k in ('EN', 'PACT', 'RPMMIN')}
    d = [[f(TBL['DEM'] + 4 * (r * NA + i)) for i in range(NA)] for r in range(NR)]
    out['DEM'] = [[x if ok(x, 'DEM') else DEFAULTS['DEM'][r][i] for i, x in enumerate(row)] for r, row in enumerate(d)]
    return out


def clean_vals(v):
    c = lambda x, k: max(LIMITS[k][0], min(LIMITS[k][1], float(x)))
    out = {k: c(v[k], k) for k in ('EN', 'PACT', 'RPMMIN')}
    out['DEM'] = [[c(x, 'DEM') for x in row] for row in v['DEM']]
    assert len(out['DEM']) == NR and all(len(r) == NA for r in out['DEM']), f'torque demand must be {NR} x {NA}'
    return out


def write_tables(rom, v):
    rom[TAREA:PREV] = b'\xFF' * (PREV - TAREA)
    for k in ('EN', 'PACT', 'RPMMIN'): rom[TBL[k]:TBL[k] + 4] = struct.pack('>f', v[k])
    rom[TBL['VER']] = VERSION
    rom[TBL['DESC']:TBL['DESC'] + 20] = struct.pack('>5I', NA << 16 | NR, TBL['APP'], TBL['RPM'], TBL['DEM'], 0)
    rom[TBL['APP']:TBL['APP'] + 4 * NA] = struct.pack(f'>{NA}f', *APP_AX)
    rom[TBL['RPM']:TBL['RPM'] + 4 * NR] = struct.pack(f'>{NR}f', *RPM_AX)
    rom[TBL['DEM']:TBL['DEM'] + 4 * NA * NR] = struct.pack(f'>{NA * NR}f', *[x for row in v['DEM'] for x in row])


def remove(rom, A, keep_tables=True):
    if not installed(rom, A): return False
    prev = struct.unpack_from('>4I', rom, PREV); S = where(A).SITES
    for k, p in zip(('I3D', 'I2D', 'RD1', 'RD2'), prev): rom[S[k]:S[k] + 4] = struct.pack('>I', p)
    rom[CODE:CODE_END] = b'\xFF' * (CODE_END - CODE)
    rom[PREV:TAREA_END] = b'\xFF' * (TAREA_END - PREV)
    if not keep_tables: rom[TAREA:PREV] = b'\xFF' * (PREV - TAREA)
    return True


def install(rom, A, vals=None):
    assert supported(A), 'torque-demand pedal: not ported to this calibration'
    remove(rom, A)
    cur = _lits(rom, A); N = where(A)
    assert cur['I3D'] == N.STOCK['I3D'] and cur['I2D'] == N.STOCK['I2D'], 'the pedal map routine is not stock - refusing'
    for k in ('RD1', 'RD2'):
        assert cur[k] in (N.STOCK[k], TC.TQ_CODE + TC.TQ_WRAP_OFS), f'0x{N.SITES[k]:05X} holds 0x{cur[k]:X}: unknown - refusing'
    assert cur['RD1'] == cur['RD2'], 'the two torque-limit read sites differ - refusing'
    assert all(b == 0xFF for b in rom[CODE:CODE_END]) and all(b == 0xFF for b in rom[PREV:TAREA_END]), \
        'torque-demand flash is not empty'
    has = rom[TBL['VER']] == VERSION
    v = read_tables(rom) if has else {k: ([list(r) for r in x] if k == 'DEM' else x) for k, x in DEFAULTS.items()}
    v.update(vals or {}); v = clean_vals(v)
    write_tables(rom, v)
    code, L = assemble(A)
    rom[CODE:CODE + len(code)] = code
    rom[PREV:PREV + 16] = struct.pack('>4I', cur['I3D'], cur['I2D'], cur['RD1'], cur['RD2'])
    for k, lab in (('I3D', 'CEIL'), ('I2D', 'T2D'), ('RD1', 'DEMWRAP'), ('RD2', 'DEMWRAP')):
        rom[N.SITES[k]:N.SITES[k] + 4] = struct.pack('>I', L[lab])
    return [f'torque-demand pedal (prototype): {"on" if v["EN"] > 0 else "off"}; active above '
            f'{v["PACT"]:g}% pedal and {v["RPMMIN"]:g} rpm']


# ---------------------------------------------------------------- emulator test (run before every save)
def selftest(rom, A):
    """-> (last line, [FAIL lines]). Runs the factory pedal map routine (0x4057A) and the factory torque-limit
    read (0x3CCF4) with the hooks in place."""
    E = _load('tests/sh2emu.py', 'sh2emu'); f2b, b2f, XCPU = E.f2b, E.b2f, E.CPU
    rom = E.Rom(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    R = lambda a, k: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + k])
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    code, L = assemble(A)
    check('hooks in place', installed(rom, A) and _lits(rom, A)['RD1'] == L['DEMWRAP'] and _lits(rom, A)['RD2'] == L['DEMWRAP']
          and _lits(rom, A)['I2D'] == L['T2D'])
    if fails: return 'SOME FAILED', fails
    prev = struct.unpack_from('>4I', rom, PREV)
    plain = E.Rom(rom); remove(plain, A)
    N = where(A); GEAR, TPD = N.GEAR, N.TPD
    def tset(en=1.0, pact=3.0, rmin=1200.0, dem=None):
        v = clean_vals({'EN': en, 'PACT': pact, 'RPMMIN': rmin, 'DEM': dem or DEFAULTS['DEM']})
        write_tables(rom, v); return v
    def tp_routine(img, gear, pedal, rpm):
        S(GEAR, f2b(gear)); S(A['pedal_out'], f2b(pedal)); S(A['rpm'], f2b(rpm)); S(TPD, f2b(-1.0))
        c = XCPU(img, ram); c.r[15] = 0xFFFFE000; c.call(N.FN); assert c.r[15] == 0xFFFFE000, 'stack'
        return b2f(R(TPD, 4))
    act = lambda: R(RAM_ACT, 1)[0]; dem = lambda: b2f(R(RAM_DEM, 4))
    def interp(v, ped, rpm):
        def seg(ax, x):
            if x <= ax[0]: return 0, 0.0
            if x >= ax[-1]: return len(ax) - 2, 1.0
            i = max(k for k in range(len(ax) - 1) if ax[k] <= x); return i, (x - ax[i]) / (ax[i + 1] - ax[i])
        ia, fa = seg(APP_AX, ped); ir, fr = seg(RPM_AX, rpm); D = v['DEM']
        g = lambda r, a: D[r][a]
        lo = g(ir, ia) + fa * (g(ir, ia + 1) - g(ir, ia)); hi = g(ir + 1, ia) + fa * (g(ir + 1, ia + 1) - g(ir + 1, ia))
        return lo + fr * (hi - lo)
    def tpmax(ped):
        ax, dv = (struct.unpack_from('>18f', rom, u) for u in struct.unpack_from('>2I', rom, N.TPMAX_DESC + 4))
        if ped <= ax[0]: return dv[0]
        for i in range(17):
            if ax[i] <= ped <= ax[i + 1]: return dv[i] + (ped - ax[i]) / (ax[i + 1] - ax[i]) * (dv[i + 1] - dv[i])
        return dv[-1]

    # off: identical to stock
    tset(en=0.0)
    same = all(abs(tp_routine(rom, g, p, r) - tp_routine(plain, g, p, r)) < 1e-4
               for g in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0) for p in (0.0, 10.0, 35.0, 80.0) for r in (900.0, 3000.0, 6500.0))
    check('Enable 0: desired throttle identical to stock in every gear', same and act() == 0)
    # on: asymmetric table to prove orientation and interpolation of our descriptor through the factory lookup
    dem_t = [[10.0 + 2.0 * a + 0.01 * r * 0 + 30.0 * ri for a in APP_AX] for ri, r in enumerate(RPM_AX)]
    v = tset(dem=dem_t)
    for g, p, r in ((2.0, 25.0, 3500.0), (1.0, 47.0, 2200.0), (4.0, 12.5, 6400.0), (0.0, 50.0, 3000.0)):
        tp = tp_routine(rom, g, p, r); stock = tp_routine(plain, g, p, r); want = interp(v, p, r)
        check(f'gear {g:g}, pedal {p:g}, {r:g} rpm: active, demand from the table', act() == 1 and abs(dem() - want) < 0.01,
              f'act {act()} demand {dem():.3f} want {want:.3f}')
        check('  desired throttle = max(factory TP Max for the pedal, stock map)', abs(tp - max(tpmax(p), stock)) < 0.01,
              f'{tp:.3f} vs max({tpmax(p):.3f}, {stock:.3f})')
    tp_routine(rom, 2.0, 2.0, 3000.0); check('pedal 2 (below 3): stock, not active', act() == 0)
    tp_routine(rom, 2.0, 30.0, 1000.0); check('1000 rpm (below 1200): not active', act() == 0)
    tp_routine(rom, 2.0, 30.0, 3000.0); tp = tp_routine(rom, 20.0, 30.0, 3000.0)
    check('invalid gear (>= 10.5, the 2D path): not active, stock', act() == 0 and abs(tp - tp_routine(plain, 20.0, 30.0, 3000.0)) < 1e-4)
    rom[TBL['DEM']:TBL['DEM'] + 4 * NA * NR] = b'\xFF' * (4 * NA * NR)
    tp_routine(rom, 2.0, 30.0, 3000.0); check('erased demand table: not active (stock)', act() == 0)
    tset(dem=[[-5.0] * NA] * NR); rom[TBL['DEM']:TBL['DEM'] + 4 * NA * NR] = struct.pack(f'>{NA * NR}f', *([-5.0] * NA * NR))
    tp_routine(rom, 2.0, 30.0, 3000.0); check('negative demand: not active', act() == 0)
    tset(dem=[[900.0] * NA] * NR); rom[TBL['DEM']:TBL['DEM'] + 4 * NA * NR] = struct.pack(f'>{NA * NR}f', *([900.0] * NA * NR))
    tp_routine(rom, 2.0, 30.0, 3000.0); check('demand above 400 Nm: capped at 400', act() == 1 and dem() == DEM_CAP, f'{dem()}')
    rom[TBL['EN']:TBL['EN'] + 4] = b'\xFF' * 4
    tp_routine(rom, 2.0, 30.0, 3000.0); check('erased Enable: off', act() == 0)

    # the torque-limit read, called directly (register contract) and through the factory code at 0x3CCF4
    def rd(addr, regs=True):
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000
        for i in range(16): c.fr[i] = 1000.0 + i
        for i in range(1, 15): c.r[i] = 0x100 + i
        c.r[4] = addr; c.T = 1; c.call(L['DEMWRAP']); ok = c.r[15] == 0xFFFFE000 and c.T == 1
        ok &= all(c.r[i] == (0x100 + i if i != 4 else addr) for i in range(1, 15)) and all(c.fr[i] == 1000.0 + i for i in range(1, 16))
        return c.fr[0], ok
    tset(dem=dem_t); S(N.LIMIT, f2b(65537.0)); S(RAM_DEM, f2b(123.0)); S(RAM_ACT, b'\x01')
    v0, ok = rd(N.LIMIT); check('limit read while active: min(factory 65537, demand 123)', abs(v0 - 123.0) < 1e-4 and ok, f'{v0} regs ok {ok}')
    S(N.LIMIT, f2b(80.0)); v0, ok = rd(N.LIMIT); check('  a lower factory limit (DSC) wins', abs(v0 - 80.0) < 1e-4 and ok)
    S(N.LIMIT, f2b(65537.0)); S(N.ACTUAL, f2b(55.5)); v0, ok = rd(N.ACTUAL)
    check('  other addresses pass through untouched', abs(v0 - 55.5) < 1e-4 and ok)
    S(RAM_ACT, b'\x00'); v0, ok = rd(N.LIMIT); check('  not active: the factory limit', v0 == 65537.0 and ok)
    S(RAM_DEM, f2b(float('nan'))); S(RAM_ACT, b'\x01'); v0, ok = rd(N.LIMIT); check('  NaN demand never lowers it', v0 == 65537.0 and ok)
    # TC's torque-limit prototype chained underneath: both apply
    if prev[2] == TC.TQ_CODE + TC.TQ_WRAP_OFS:
        S(TC.RAM_TQARM, b'\x01'); S(TC.RAM_TQBASE, f2b(100.0)); S(TC.RAM_TQFAC, f2b(0.6)); S(RAM_DEM, f2b(123.0))
        v0, ok = rd(N.LIMIT); check("TC's limit prototype underneath: the lower of the two (60)", abs(v0 - 60.0) < 1e-3 and ok, f'{v0}')
        S(TC.RAM_TQFAC, f2b(1.5)); v0, ok = rd(N.LIMIT); check('  ... and the demand when it is lower (123)', abs(v0 - 123.0) < 1e-3 and ok, f'{v0}')
        S(TC.RAM_TQARM, b'\x00')
    # the factory's torque code (LFJ1EE 0x3CCF4, the same instructions on every calibration) reads the limit through site RD1:
    # its result follows the demand. What else it reads is in the constants after that site
    def tq_code(act_on):
        ratio, result, floor, mode, plus = (struct.unpack_from('>I', rom, N.SITES['RD1'] + o)[0] for o in (4, 0x10, 0x1C, 0x24, 0x2C))
        S(RAM_ACT, bytes([act_on])); S(RAM_DEM, f2b(90.0)); S(N.LIMIT, f2b(150.0)); S(floor, f2b(10.0))
        S(ratio, f2b(1.0)); S(plus, f2b(0.0)); S(mode, b'\x00'); S(result, f2b(-1.0))
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(N.SITES['RD1'] - 0x244); return b2f(R(result, 4))
    try:
        a0, a1 = tq_code(0), tq_code(1)
        check('factory torque code sees the demand: its output moves 150 -> 90', abs(a0 - 150.0) < 1e-3 and abs(a1 - 90.0) < 1e-3,
              f'{a0:.2f} -> {a1:.2f}')
    except Exception as e:
        check('factory torque code runs in the emulator', False, f'{type(e).__name__}: {e}')
    # the NC Flash / editor definition shows each cell where the ECU reads it (rpm across, pedal down)
    try:
        import tempfile, defs as DF
        tset(dem=dem_t)
        with tempfile.NamedTemporaryFile('w', suffix='.xml', delete=False, encoding='utf-8') as f:
            f.write('<rom><romid><xmlid>LFJ1EE</xmlid></romid>' + SCALINGS + TABLES + '</rom>'); xp = f.name
        D = DF.Definition(xp, 'LFJ1EE'); os.unlink(xp)
        t = [x for x in D.tables if 'Nm vs Pedal' in x.name][0]
        xs, ys, rws = t.grid(bytes(rom))
        ok = list(xs) == RPM_AX and list(ys) == APP_AX and all(abs(rws[ia][ir] - min(DEM_CAP, dem_t[ir][ia])) < 1e-3
                                                                for ia in range(NA) for ir in range(NR))
        bad = [(ia, ir, rws[ia][ir], dem_t[ir][ia]) for ia in range(NA) for ir in range(NR) if abs(rws[ia][ir] - min(DEM_CAP, dem_t[ir][ia])) >= 1e-3][:2]
        check('table definition: rpm across, pedal down, every cell where the ECU reads it', ok,
              f'axes ok {list(xs) == RPM_AX and list(ys) == APP_AX}; first bad {bad}')
    except Exception as e:
        check('table definition readable by the editor', False, f'{type(e).__name__}: {e}')
    # removal
    c = bytearray(rom); remove(c, A)
    check('removal puts the four literals back', tuple(_lits(c, A)[k] for k in ('I3D', 'I2D', 'RD1', 'RD2')) == prev
          and all(b == 0xFF for b in c[CODE:CODE_END]))
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- NC Flash tables
SCALINGS = '''<scaling name="tqd_onoff" units="0=off 1=on" toexpr="x" frexpr="x" format="%0.0f" min="0" max="1" inc="1" storagetype="float" endian="big"/>
<scaling name="tqd_pct" units="% pedal" toexpr="x" frexpr="x" format="%0.1f" min="1" max="20" inc="0.5" storagetype="float" endian="big"/>
<scaling name="tqd_rpm" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="800" max="3000" inc="50" storagetype="float" endian="big"/>
<scaling name="tqd_nm" units="Nm" toexpr="x" frexpr="x" format="%0.1f" min="0" max="400" inc="1" storagetype="float" endian="big"/>
<scaling name="tqd_app" units="% pedal" toexpr="x" frexpr="x" format="%0.1f" min="0" max="100" inc="1" storagetype="float" endian="big"/>
<scaling name="tqd_rpmax" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="0" max="8000" inc="100" storagetype="float" endian="big"/>
'''
CAT = 'DBW - Torque Demand (prototype)'
TABLES = (''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="{n} (custom patch)" address="{a:x}" elements="1" scaling="{s}"/>\n'
                  for n, a, s in (('Torque Demand - Enable', TBL['EN'], 'tqd_onoff'),
                                  ('Torque Demand - Active Above Pedal', TBL['PACT'], 'tqd_pct'),
                                  ('Torque Demand - Active Above RPM', TBL['RPMMIN'], 'tqd_rpm')))
          + f'<table level="4" type="3D" category="{CAT}" swapxy="true" name="Torque Demand - Nm vs Pedal and RPM (custom patch)" '
            f'address="{TBL["DEM"]:x}" elements="{NA * NR}" scaling="tqd_nm">\n'
            f'  <table type="X Axis" name="RPM" address="{TBL["RPM"]:x}" elements="{NR}" scaling="tqd_rpmax"/>\n'
            f'  <table type="Y Axis" name="Pedal" address="{TBL["APP"]:x}" elements="{NA}" scaling="tqd_app"/>\n</table>\n')


# ---------------------------------------------------------------- wiring into the app
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate / defs_source (no UI). st['want'] = values (or None: keep what the file has)."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A); vals = read_tables(rom) if had else None
        remove(rom, A, keep_tables=not st.get("drop"))      # unticked: its settings go too
        notes = _patch(rom, A, *a, **kw)
        want = st['want']
        if want is None and had and not st.get('drop'): want = vals      # not set from the UI: keep what the file had
        if want is not None and supported(A):
            notes += install(rom, A, want)
        elif had:
            notes.append('torque-demand pedal removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['tqd'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['tqdemand'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_tqdemand.xml")
        open(q, 'w', encoding='utf-8').write(open(p, encoding='utf-8-sig').read().rstrip() + '\n\n<!-- torque demand -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('tqd', [CAT])
    return st


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.tqd_keep, app.tqd_en = tk.BooleanVar(), tk.BooleanVar()
    sec = app.make_section('tqd', 'Torque-demand pedal (prototype)', app.tqd_keep)
    if 'obd' in app.sections and app.sections['obd'].master is sec.master: sec.pack_configure(before=app.sections['obd'])
    fr = sec.content
    ttk.Checkbutton(fr, text='Pedal asks for torque (Nm), not throttle angle', variable=app.tqd_en).grid(
        row=0, column=0, columnspan=4, sticky='w', padx=4, pady=2)
    app.tqd_vars = {k: tk.StringVar() for k in ('PACT', 'RPMMIN')}
    for c, (k, tip) in enumerate((('PACT', '1-20'), ('RPMMIN', '800-3000'))):
        ttk.Label(fr, text=NAMES[k]).grid(row=1, column=2 * c, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.tqd_vars[k], width=7).grid(row=1, column=2 * c + 1, sticky='w')
    ttk.Label(fr, text='The torque table (Nm vs pedal and rpm) is in NC Flash: "Show the new tables in NC Flash". Off by '
                       'default; 100% pedal is no limit, so full throttle is stock. The throttle never opens past the '
                       'factory "APP to TP Desired - Max" for that pedal. Log Throttle plate deg, '
                       'Pedal %, and the ECU\'s actual torque (FFFF7018) first.',
              style='Hint.TLabel', wraplength=640).grid(row=2, column=0, columnspan=6, sticky='w', padx=4, pady=(2, 4))
    cur = {'DEM': DEFAULTS['DEM']}
    def fill(v, keep):
        app.tqd_keep.set(keep); app.tqd_en.set(v['EN'] > 0)
        app.tqd_vars['PACT'].set(f'{v["PACT"]:g}'); app.tqd_vars['RPMMIN'].set(f'{v["RPMMIN"]:g}'); cur['DEM'] = v['DEM']
    fill(DEFAULTS, False)
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('tqd'); fill(v or DEFAULTS, v is not None)

    def save_patched():
        if app.tqd_keep.get():
            try:
                want = {k: float(app.tqd_vars[k].get()) for k in ('PACT', 'RPMMIN')}
            except ValueError:
                messagebox.showerror('NC Patcher', 'Torque-demand pedal: the settings must be numbers'); return
            for k in ('PACT', 'RPMMIN'):
                lo, hi = LIMITS[k]
                if not lo <= want[k] <= hi: messagebox.showerror('NC Patcher', f'Torque-demand pedal: {NAMES[k]} must be {lo:g}-{hi:g}'); return
            want['EN'] = 1.0 if app.tqd_en.get() else 0.0; want['DEM'] = cur['DEM']
            st['want'] = want
        else:
            st['want'] = None; st['drop'] = True
        try:
            _save()
        finally:
            st['want'] = None; st.pop('drop', None)

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['tqd'] = 'Prototype: the pedal asks the ECU for an amount of torque instead of a throttle opening. Off by default.'


_core.PL.wrap(globals())
