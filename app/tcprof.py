"""Traction-control launch profiler (LFJ1EE only). Not yet tested on a car.

A drag-racing style TC profile: for the first seconds after a launch-control launch, the slip traction control allows
follows a curve against time, instead of the fixed Slip Allowed km/h + % of road speed. Early in the launch the tyres
can be allowed more slip (they hook best with some), then the target tapers back towards the normal TC settings.
The public TC's closed-loop PID, its stages (timing, throttle, spark cuts) and all its hard limits are unchanged:
this only moves the slip target the PID aims at.

When it runs:
  armed     clutch pressed, standing still (speed below the ignition cut's launch split speed), ignition cut Enable > 0,
            Launch RPM > 0, profiler Enable > 0, pedal at or above TC's Min Pedal: you are on launch control.
  launch    the clutch comes up while armed: the profile timer starts at 0.
  running   each task call (~5.5 ms) the timer counts up; TC's slip target = the profile at that time (linear between
            the 8 points). It keeps running through a flat shift or a clutch press (the clutch does not end it).
  ends      at the last time point, on the brake, when the pedal drops below TC's Min Pedal, or at 10.5 s whatever
            the tables say. TC is then back on its normal Slip Allowed settings.
At the launch, TC's lockout after the clutch comes up (normally 20 calls, ~110 ms) is replaced with Launch Lockout
(default 0: TC watches from the first call), and its Min Speed with Launch Min Speed while the profile runs.

How it hooks in (no public code changes):
  - TC calls what the task slot ran before it through its NEXT pointer (0xFE3BC). That pointer -> PROF here, which
    calls the old target through PREV_NEXT, then updates the values below. It runs every TC call, just before TC.
  - TC's pool literals for Slip Allowed km/h, Slip Allowed %, Min Speed and Lockout -> RAM copies that PROF keeps:
    the profile while it runs, else whatever those literals pointed at before (the tables, normally).
  - Removal puts all five back from the PREV slots. NC Patcher removes it before every save and reinstalls it after
    (attach_core), so the public TC and rev-match installers never see it.

A bad table (erased flash, NaN) makes it fall back to the normal TC values, never to less slip. The profile slip is
clamped to 1-30 km/h and 0-40 %.

Flash 0xFCC00-0xFCFFF (free in scripts/layout.py, between rotational idle's air task and the rev-match gearing;
tests/addons.py checks no other patch uses it, and NC Patcher takes this out before every patch install anyway).
RAM  FFFFAC9A u16 ticks, AC9C u8 state (0 idle, 1 armed, 2 running), AC9D u8 lockout copy,
     FFFFACF4 f32 Slip km/h copy, ACF8 f32 Slip % copy, ACFC f32 Min Speed copy.
     Neither range is referenced by LFJ1EE factory code (checked like tools/port.py), nor used by romdrop or the
     public patches.
"""
import os, struct

import core as _core


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
IG = _load('scripts/build_igncut.py', 'build_igncut')
TC = _load('scripts/build_tc.py', 'build_tc')
LY = _load('scripts/layout.py', 'layout')

AREA, AREA_END = 0xFCC00, 0xFD000
N = 8                                     # profile points
TBL = {'EN': 0xFCC00, 'LLOCK': 0xFCC04, 'VER': 0xFCC05, 'LVMIN': 0xFCC08,
       'T': 0xFCC10, 'KMH': 0xFCC30, 'PCT': 0xFCC50}
PREV = 0xFCC70                            # 5 x u32: NEXT, KMH, PCT, VMIN, LOCK (what TC used before)
PREV_KEYS = ('NEXT', 'SLIPKMH', 'SLIPPCT', 'VMIN', 'LOCK')
CODE = 0xFCC90
VERSION = 1
RAM_B = 0xFFFFAC9A                        # +0 u16 ticks, +2 u8 state, +3 u8 lockout copy
RAM_F = 0xFFFFACF4                        # +0 f32 slip km/h, +4 f32 slip %, +8 f32 min speed
DT = 0.0055                               # one TC call (the task rate TC's own docs use)
T_CAP = 10.0
MAX_TICKS = int((T_CAP + 0.5) / DT)       # hard end, whatever the tables say
KMH_LIM, PCT_LIM = (1.0, 30.0), (0.0, 40.0)

DEFAULTS = {'EN': 0.0, 'LLOCK': 0, 'LVMIN': 3.0,
            'T':   [0.0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0],
            'KMH': [6.0, 6.0, 5.0, 5.0, 4.0, 4.0, 3.0, 3.0],
            'PCT': [20.0, 18.0, 16.0, 14.0, 12.0, 11.0, 10.0, 10.0]}
LIMITS = {'EN': (0.0, 1.0), 'LLOCK': (0, 255), 'LVMIN': (2.0, 10.0), 'T': (0.0, T_CAP), 'KMH': KMH_LIM, 'PCT': PCT_LIM}
NAMES = {'EN': 'Launch profile on', 'LLOCK': 'Lockout at launch (calls)', 'LVMIN': 'Min speed during profile (km/h)',
         'T': 'Time (s)', 'KMH': 'Slip allowed (km/h)', 'PCT': 'plus (% of speed)'}

assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'TC profiler flash overlaps a public patch'
assert not any(a < RAM_B + 4 and RAM_B < e for a, e in LY.RAM.values()), 'TC profiler RAM overlaps a public patch'
assert not any(a < RAM_F + 12 and RAM_F < e for a, e in LY.RAM.values()), 'TC profiler RAM overlaps a public patch'


def supported(A):
    return bool(A) and A.get('cal') == 'LFJ1EE' and TC.available(A) and not TC.dual(A)


# ---------------------------------------------------------------- where TC and the ignition cut read things
def _tc_lits(rom):
    """TC's pool literals (in its main code) for the four values we take over -> {key: literal address}"""
    want = {'SLIPKMH': TC.TBL['SLIPKMH'], 'SLIPPCT': TC.TBL['SLIPPCT'], 'VMIN': TC.TBL['VMIN'], 'LOCK': TC.TBL['LOCK']}
    ours = {'SLIPKMH': RAM_F, 'SLIPPCT': RAM_F + 4, 'VMIN': RAM_F + 8, 'LOCK': RAM_B + 3}
    out = {}
    for k in want:
        hits = [i for i in range(TC.CODE, TC.THR_CODE, 4) if struct.unpack_from('>I', rom, i)[0] in (want[k], ours[k])]
        if len(hits) != 1: return None
        out[k] = hits[0]
    return out


def _ig_src(rom, tbl):
    """where the ignition cut reads a setting now: the table, or a RAM copy (the dash buttons) if it was taken over"""
    for i in range(IG.CODE, IG.CODE_END, 4):
        v = struct.unpack_from('>I', rom, i)[0]
        if v == tbl: return tbl
    try:
        DB = _load('scripts/build_dash.py', 'build_dash')
        for f, v in DB.FEATURES.items():
            if v[1] == tbl:
                m = DB.mirror(f)
                if any(struct.unpack_from('>I', rom, i)[0] == m for i in range(IG.CODE, IG.CODE_END, 4)): return m
    except Exception:
        pass
    return tbl


# ---------------------------------------------------------------- code
def assemble(A, src=None):
    """src: {'SLIPKMH','SLIPPCT','VMIN','LOCK','IGEN','LAUNCH'} -> addresses (defaults: the tables)"""
    s = {'SLIPKMH': TC.TBL['SLIPKMH'], 'SLIPPCT': TC.TBL['SLIPPCT'], 'VMIN': TC.TBL['VMIN'], 'LOCK': TC.TBL['LOCK'],
         'IGEN': IG.TBL['EN'], 'LAUNCH': IG.TBL['LAUNCH']}
    s.update(src or {})
    a = SA.Asm(CODE); W = a.w
    # Called by TC (jsr) in place of what its slot ran before. Uses r0-r3, fr0-fr7 only (caller-saved, and what TC's
    # emulator allows its callees). TC reloads everything it needs after this call.
    a.L('PROF')
    W(0x4F22)                                                            # sts.l pr,@-r15
    a.lit('movl', 1, 'P_PNEXT'); W(0x6112); W(0x410B); W(0x0009)         # jsr @[PREV_NEXT]: rev-match / pedal copy
    W(0x4F26)                                                            # lds.l @r15+,pr
    a.lit('movl', 2, 'P_RB'); a.lit('movl', 3, 'P_RF')                   # r2 = AC9A (bytes), r3 = ACF4 (floats)
    a.lit('movl', 0, 'P_CLUTCH'); W(0x6000); W(0x8801); a.br('bf', 'CUP')   # clutch pressed?
    # ---- clutch down: running stays running (a shift); otherwise armed only on launch control
    W(0x8422); W(0x8802); a.br('bt', 'RUN')                             # state 2 -> keep running
    W(0xE000); W(0x8022)                                                 # state = 0
    W(0xF18D)                                                            # fr1 = 0
    a.lit('movl', 0, 'P_EN'); W(0xF008); W(0xF015); a.br('bf', 'OUT')    # profiler Enable > 0
    a.lit('movl', 0, 'P_IGEN'); W(0xF008); W(0xF015); a.br('bf', 'OUT')  # ignition cut Enable > 0
    a.lit('movl', 0, 'P_LAUNCH'); W(0xF008); W(0xF015); a.br('bf', 'OUT')   # Launch RPM > 0
    a.lit('movl', 0, 'P_VSS'); W(0xF208); a.lit('movl', 0, 'P_VSPLIT'); W(0xF008)
    W(0xF025); a.br('bf', 'OUT')                                         # split > speed: standing (NaN: no)
    a.lit('movl', 0, 'P_APP'); W(0xF208); a.lit('movl', 0, 'P_PMIN'); W(0xF008)
    W(0xF025); a.br('bt', 'OUT')                                         # TC Min Pedal > pedal: not armed
    W(0xE001); W(0x8022)                                                 # state = 1 (armed)
    a.br('bra', 'OUT'); W(0x0009)
    # ---- clutch up
    a.L('CUP')
    W(0x8422); W(0x8801); a.br('bf', 'CUP2')                             # armed -> launch
    W(0xE002); W(0x8022); W(0xE000); W(0x8120)                           # state 2, ticks 0
    a.br('bra', 'RUN'); W(0x0009)
    a.L('CUP2'); W(0x8802); a.br('bt', 'RUN')                            # running -> keep running
    W(0xE000); W(0x8022); a.br('bra', 'OUT'); W(0x0009)                  # else idle
    # ---- profile over: idle, normal values
    a.L('END'); W(0xE000); W(0x8022)
    # ---- not running: the normal values (lockout: Launch Lockout while armed)
    a.L('OUT')
    a.lit('movl', 0, 'P_SLOCK'); W(0x6100)                               # r1 = normal lockout
    W(0x8422); W(0x8801); a.br('bf', 'LK')                               # armed?
    a.lit('movl', 0, 'P_LLOCK'); W(0x6100)                               # r1 = Launch Lockout
    a.L('LK'); W(0x6013); W(0x8023)                                      # lockout copy
    a.lit('movl', 0, 'P_SKMH'); W(0xF508); W(0xF35A)                     # @(0,r3) = normal slip km/h
    a.lit('movl', 0, 'P_SPCT'); W(0xF508); W(0x6033); W(0x7004); W(0xF05A)   # @(4,r3) = normal slip %
    a.lit('movl', 0, 'P_SVMIN'); W(0xF508); W(0x6033); W(0x7008); W(0xF05A)  # @(8,r3) = normal min speed
    W(0x000B); W(0x0009)

    # ---- running
    a.L('RUN')
    a.lit('movl', 0, 'P_BRAKE'); W(0x6000); W(0x8801); a.br('bt', 'END')   # brake -> end
    a.lit('movl', 0, 'P_APP'); W(0xF208); a.lit('movl', 0, 'P_PMIN'); W(0xF008)
    W(0xF025); a.br('bt', 'END')                                         # pedal below TC Min Pedal -> end
    W(0x8520); W(0x7001); W(0x8120)                                      # ticks++
    a.lit('movl', 1, 'C_MAXT'); W(0x3012); a.br('bt', 'END')             # ticks >= hard cap -> end
    W(0x405A); W(0xF42D)                                                 # fr4 = float(ticks)
    a.lit('mova', 0, 'C_DT'); W(0xF008); W(0xF402)                       # fr4 = t (s)
    a.lit('movl', 1, 'P_T')
    W(0xE000 | (4 * (N - 1))); W(0xF016)                                 # fr0 = T[7]
    W(0xF045); a.br('bf', 'END')                                         # T[7] > t, else (or NaN) the profile is over
    W(0xE004)                                                            # r0 = 4: T[1]
    a.L('SEEK')
    W(0xF516); W(0xF545); a.br('bt', 'FOUND')                            # T[k] > t ?
    W(0x7004); W(0x8800 | (4 * N)); a.br('bf', 'SEEK')                   # k++ (k < 8)
    a.br('bra', 'END'); W(0x0009)                                        # not reachable (T[7] > t)
    a.L('FOUND')                                                         # r0 = 4k, fr5 = T[k]
    W(0x70FC); W(0xF616)                                                 # r0 = 4(k-1), fr6 = T[k-1]
    W(0xF461); W(0xF561); W(0xF453)                                      # frac = (t - T[k-1]) / (T[k] - T[k-1])
    W(0xF68D); W(0xF465); a.br('bt', 'F0'); W(0x0009); W(0xF46C)         # frac > 0, else 0 (NaN too)
    a.L('F0'); W(0xF69D); W(0xF645); a.br('bt', 'F1'); W(0x0009); W(0xF46C)   # frac < 1, else 1
    a.L('F1')

    def interp(row, lo, hi, fallback, dst_ofs, tag):
        # fr5 = row[k-1] + frac * (row[k] - row[k-1]); NaN -> fallback (the normal value); clamp lo..hi; store @(dst,r3)
        a.lit('movl', 1, row)
        W(0xF716); W(0x7004); W(0xF516); W(0x70FC)                       # fr7 = R[k-1], fr5 = R[k]
        W(0xF571); W(0xF542); W(0xF570)                                  # fr5 = R[k-1] + frac (R[k] - R[k-1])
        W(0xF554); a.br('bt', tag + 'OK')                                # NaN?
        a.lit('movl', 1, fallback); W(0xF518); a.br('bra', tag + 'ST'); W(0x0009)
        a.L(tag + 'OK')
        a.lit('movl', 1, lo); W(0xF718); W(0xF575); a.br('bt', tag + 'L'); W(0x0009); W(0xF57C)   # >= lo
        a.L(tag + 'L')
        a.lit('movl', 1, hi); W(0xF718); W(0xF755); a.br('bt', tag + 'ST'); W(0x0009); W(0xF57C)  # <= hi
        a.L(tag + 'ST')
        W(0x6133)                                                        # r1 = r3
        if dst_ofs: W(0x7100 | dst_ofs)
        W(0xF15A)                                                        # fmov.s fr5,@r1
    interp('P_KMHR', 'P_KLO', 'P_KHI', 'P_SKMH', 0, 'K')
    interp('P_PCTR', 'P_PLO', 'P_PHI', 'P_SPCT', 4, 'P')
    # min speed during the profile: the table (2..10), NaN -> the normal one
    a.lit('movl', 0, 'P_LVMIN'); W(0xF508); W(0xF554); a.br('bt', 'VOK')
    a.lit('movl', 0, 'P_SVMIN'); W(0xF508)
    a.L('VOK')
    a.lit('mova', 0, 'C_VLO'); W(0xF708); W(0xF575); a.br('bt', 'VL'); W(0x0009); W(0xF57C)
    a.L('VL'); a.lit('mova', 0, 'C_VHI'); W(0xF708); W(0xF755); a.br('bt', 'VST'); W(0x0009); W(0xF57C)
    a.L('VST'); W(0x6033); W(0x7008); W(0xF05A)                          # @(8,r3) = fr5
    a.lit('movl', 0, 'P_SLOCK'); W(0x6000); W(0x8023)                    # lockout copy = the normal one
    W(0x000B); W(0x0009)                                                 # rts
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_PNEXT', P(PREV)), ('P_RB', P(RAM_B)), ('P_RF', P(RAM_F)), ('P_CLUTCH', P(A['clutch'])),
            ('P_EN', P(TBL['EN'])), ('P_IGEN', P(s['IGEN'])), ('P_LAUNCH', P(s['LAUNCH'])), ('P_VSS', P(A['speed'])),
            ('P_VSPLIT', P(IG.TBL['VSPLIT'])), ('P_APP', P(A['pedal_in'])), ('P_PMIN', P(TC.TBL['PMIN'])),
            ('P_BRAKE', P(A['brake'])), ('C_MAXT', P(MAX_TICKS)), ('C_DT', F(DT)), ('P_T', P(TBL['T'])),
            ('P_KMHR', P(TBL['KMH'])), ('P_PCTR', P(TBL['PCT'])),
            ('P_KLO', P(CODE_CONST + 0)), ('P_KHI', P(CODE_CONST + 4)), ('P_PLO', P(CODE_CONST + 8)),
            ('P_PHI', P(CODE_CONST + 12)),
            ('P_SKMH', P(s['SLIPKMH'])), ('P_SPCT', P(s['SLIPPCT'])), ('P_SVMIN', P(s['VMIN'])), ('P_SLOCK', P(s['LOCK'])),
            ('P_LVMIN', P(TBL['LVMIN'])), ('P_LLOCK', P(TBL['LLOCK'])),
            ('C_VLO', F(LIMITS['LVMIN'][0])), ('C_VHI', F(LIMITS['LVMIN'][1]))])
    code = a.assemble()
    assert CODE + len(code) <= CODE_CONST, f'TC profiler code too long (ends 0x{CODE + len(code):05X})'
    return code, a.labels


CODE_CONST = AREA_END - 16                 # clamp constants (f32 KMH lo/hi, PCT lo/hi), out of mova range of the code
CONSTS = struct.pack('>4f', KMH_LIM[0], KMH_LIM[1], PCT_LIM[0], PCT_LIM[1])


# ---------------------------------------------------------------- install / remove
def installed(rom, A):
    if not supported(A) or not TC.installed(rom, A): return False
    return struct.unpack_from('>I', rom, TC.TBL['NEXT'])[0] == CODE


def read_tables(rom):
    f = lambda a: struct.unpack_from('>f', rom, a)[0]
    v = {'EN': f(TBL['EN']), 'LLOCK': rom[TBL['LLOCK']], 'LVMIN': f(TBL['LVMIN'])}
    for k in ('T', 'KMH', 'PCT'): v[k] = [f(TBL[k] + 4 * i) for i in range(N)]
    ok = lambda x, k: x == x and LIMITS[k][0] <= x <= LIMITS[k][1]
    out = {}
    for k in ('EN', 'LVMIN'): out[k] = v[k] if ok(v[k], k) else DEFAULTS[k]
    out['LLOCK'] = v['LLOCK'] if rom[TBL['VER']] == VERSION else DEFAULTS['LLOCK']
    for k in ('T', 'KMH', 'PCT'): out[k] = [x if ok(x, k) else d for x, d in zip(v[k], DEFAULTS[k])]
    return out


def clean_vals(v):
    """clamp, and make the time axis strictly increasing (at least 0.05 s apart)"""
    c = lambda x, k: max(LIMITS[k][0], min(LIMITS[k][1], float(x)))
    out = {'EN': c(v['EN'], 'EN'), 'LLOCK': int(c(v['LLOCK'], 'LLOCK')), 'LVMIN': c(v['LVMIN'], 'LVMIN')}
    t = [c(x, 'T') for x in v['T']]
    for i in range(1, N): t[i] = max(t[i], t[i - 1] + 0.05)
    assert t[-1] <= T_CAP + 1e-6, f'profile time points must fit in {T_CAP:g} s'
    out['T'] = t
    for k in ('KMH', 'PCT'): out[k] = [c(x, k) for x in v[k]]
    return out


def write_tables(rom, v):
    rom[AREA:PREV] = b'\xFF' * (PREV - AREA)
    rom[TBL['EN']:TBL['EN'] + 4] = struct.pack('>f', v['EN'])
    rom[TBL['LLOCK']] = v['LLOCK']; rom[TBL['VER']] = VERSION
    rom[TBL['LVMIN']:TBL['LVMIN'] + 4] = struct.pack('>f', v['LVMIN'])
    for k in ('T', 'KMH', 'PCT'): rom[TBL[k]:TBL[k] + 4 * N] = struct.pack(f'>{N}f', *v[k])


def remove(rom, A, keep_tables=True):
    """take it out (TC's NEXT and literals back to what they were). -> True if it was there"""
    if not installed(rom, A): return False
    lits = _tc_lits(rom); assert lits, 'TC literals not found'
    prev = dict(zip(PREV_KEYS, struct.unpack_from('>5I', rom, PREV)))
    rom[TC.TBL['NEXT']:TC.TBL['NEXT'] + 4] = struct.pack('>I', prev['NEXT'])
    for k, at in lits.items(): rom[at:at + 4] = struct.pack('>I', prev[k])
    rom[PREV:AREA_END] = b'\xFF' * (AREA_END - PREV)
    if not keep_tables: rom[AREA:PREV] = b'\xFF' * (PREV - AREA)
    return True


def install(rom, A, vals=None):
    assert supported(A), 'the TC launch profiler needs LFJ1EE'
    remove(rom, A)
    assert TC.installed(rom, A), 'traction control is not installed'
    lits = _tc_lits(rom); assert lits, "TC's slip / min speed / lockout literals not found in its code"
    prev = {'NEXT': struct.unpack_from('>I', rom, TC.TBL['NEXT'])[0]}
    prev.update({k: struct.unpack_from('>I', rom, at)[0] for k, at in lits.items()})
    assert prev['NEXT'] != CODE and all(b == 0xFF for b in rom[PREV:AREA_END]), 'flash 0xFCC70-0xFCFFF is not empty'
    has = rom[TBL['VER']] == VERSION
    cur = read_tables(rom) if has else {k: (list(v) if isinstance(v, list) else v) for k, v in DEFAULTS.items()}
    cur.update(vals or {}); cur = clean_vals(cur)
    write_tables(rom, cur)
    code, L = assemble(A, dict(prev, IGEN=_ig_src(rom, IG.TBL['EN']), LAUNCH=_ig_src(rom, IG.TBL['LAUNCH'])))
    rom[CODE:CODE + len(code)] = code
    rom[CODE_CONST:CODE_CONST + 16] = CONSTS
    rom[PREV:PREV + 20] = struct.pack('>5I', *(prev[k] for k in PREV_KEYS))
    rom[TC.TBL['NEXT']:TC.TBL['NEXT'] + 4] = struct.pack('>I', L['PROF'])
    ours = {'SLIPKMH': RAM_F, 'SLIPPCT': RAM_F + 4, 'VMIN': RAM_F + 8, 'LOCK': RAM_B + 3}
    for k, at in lits.items(): rom[at:at + 4] = struct.pack('>I', ours[k])
    pts = ', '.join(f'{t:g}s {k:g}+{p:g}%' for t, k, p in zip(cur['T'], cur['KMH'], cur['PCT']))
    return [f'TC launch profiler: {"on" if cur["EN"] > 0 else "off"}; {pts}; lockout at launch '
            f'{cur["LLOCK"]} calls, min speed {cur["LVMIN"]:g} km/h']


# ---------------------------------------------------------------- emulator test (run before every save)
def selftest(rom, A):
    """-> (last line, [FAIL lines]) like the public emulators. Runs the real TC entry with the profiler under it."""
    E = _load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b, b2f = E.CPU, E.f2b, E.b2f

    class XCPU(CPU):
        FPUL = 0
        def step(self, pc, slot=False):
            if pc == IG.OH_CODE and not slot: return self.PR
            op = struct.unpack_from('>H', self.rom, pc)[0]; n, m = (op >> 8) & 15, (op >> 4) & 15
            if op & 0xF0FF == 0x4022: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
            if op & 0xF0FF == 0x4026: self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x400B: t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
            if op >> 12 == 0xB:
                d = op & 0xFFF; d = d - 4096 if d & 0x800 else d; self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
            if op >> 8 == 0xCA: self.setr(0, self.r[0] ^ (op & 0xFF)); return pc + 2
            if op >> 8 == 0xC9: self.setr(0, self.r[0] & (op & 0xFF)); return pc + 2
            if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2
            if op & 0xF00F == 0xF004: self.T = int(self.fr[n] == self.fr[m]); return pc + 2
            if op & 0xF0FF == 0x4011: self.T = int(self.s32(self.r[n]) >= 0); return pc + 2
            if op & 0xF0FF == 0x4015: self.T = int(self.s32(self.r[n]) > 0); return pc + 2
            if op >> 12 == 0x5: self.setr(n, struct.unpack('>I', self.mem(self.r[m] + (op & 15) * 4, 4))[0]); return pc + 2
            if op & 0xF00F == 0x2002: self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x2006: v = self.r[m]; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', v)); return pc + 2
            if op & 0xF00F == 0x6006:
                v = struct.unpack('>I', self.mem(self.r[m], 4))[0]
                if n != m: self.setr(m, self.r[m] + 4)
                self.setr(n, v); return pc + 2
            if op >> 8 in (0x8D, 0x8F):
                dd = op & 0xFF; dd = dd - 256 if dd & 0x80 else dd
                take = self.T == (1 if op >> 8 == 0x8D else 0)
                self.step(pc + 2, True); return pc + 4 + dd * 2 if take else pc + 4
            if op & 0xF00F == 0xF00B: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
            if op & 0xF00F == 0xF009: self.setf(n, b2f(self.mem(self.r[m], 4))); self.setr(m, self.r[m] + 4); return pc + 2
            if op in (0x0018, 0x0008): self.T = int(op == 0x0018); return pc + 2
            if op & 0xF00F == 0x3008: self.setr(n, self.r[n] - self.r[m]); return pc + 2
            if op == 0x4F52: self.setr(15, self.r[15] - 4); self.wmem(self.r[15], struct.pack('>I', self.FPUL & 0xFFFFFFFF)); return pc + 2
            if op == 0x4F56: self.FPUL = struct.unpack('>I', self.mem(self.r[15], 4))[0]; self.setr(15, self.r[15] + 4); return pc + 2
            return super().step(pc, slot)

    rom = bytearray(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    R = lambda a, k: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + k])
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    TQ = bytes(rom[TC.TQ_TBL:TC.TQ_TBL + 4])
    if TQ != b'\xFF' * 4: rom[TC.TQ_TBL:TC.TQ_TBL + 4] = bytes(4)          # the pedal method, as tc_emu does
    lits = _tc_lits(rom)
    check('hooks in place', installed(rom, A) and lits is not None
          and struct.unpack_from('>I', rom, lits['SLIPKMH'])[0] == RAM_F and struct.unpack_from('>I', rom, lits['LOCK'])[0] == RAM_B + 3)
    if fails: return 'SOME FAILED', fails
    prev = dict(zip(PREV_KEYS, struct.unpack_from('>5I', rom, PREV)))
    # settings: TC normal 3 km/h + 10 %, lockout 20; profile: 10 km/h + 30 % flat, then 2 s end; launch lockout 0
    def TCT(k, v):
        if k in TC.BYTES: rom[TC.TBL[k]] = v
        else: rom[TC.TBL[k]:TC.TBL[k] + 4] = f2b(v)
    for k, v in dict(EN=1.0, SLIPKMH=3.0, SLIPPCT=10.0, VMIN=5.0, PMIN=20.0, RPMMIN=2000.0, LOCK=20, MAXACT=180, REST=30,
                     TRET=6.0, THST=30.0, CUTST=65.0, THR=25.0, KP=1.0, KI=0.1, KD=0.5).items(): TCT(k, v)
    rom[0xFE378:0xFE37A] = struct.pack('>H', 0)                           # rev-match: no clutch-hold delay
    def IGT(k, v):
        rom[IG.TBL[k]:IG.TBL[k] + 4] = f2b(v)
        src = _ig_src(rom, IG.TBL[k])
        if src != IG.TBL[k]: S(src, f2b(v))                               # a dash-button RAM copy: keep it equal
    IGT('EN', 1.0); IGT('LAUNCH', 4500.0); IGT('VSPLIT', 10.0)
    prof = {'EN': 1.0, 'LLOCK': 0, 'LVMIN': 3.0, 'T': [0.0, 0.5, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0],
            'KMH': [10.0] * 8, 'PCT': [30.0] * 8}
    write_tables(rom, clean_vals(prof))
    WS = A['wheel_speeds']
    enc = lambda kmh: struct.pack('>H', max(0, min(0xFFFD, int(round(kmh * 100 + 10000)))))
    jit = [0]
    def inputs(front, rear, clutch=0, brake=0, pedal=100.0, rpm=4500.0, vss=None):
        jit[0] ^= 1
        S(WS, enc(front + 0.01 * jit[0]) + enc(front) + enc(rear) + enc(rear))
        S(A['clutch'], bytes([clutch])); S(A['brake'], bytes([brake]))
        S(A['pedal_in'], f2b(pedal)); S(A['rpm'], f2b(rpm)); S(A['speed'], f2b(rear if vss is None else vss))
    def tick():
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(TC.CODE)
        assert c.r[15] == 0xFFFFE000, 'stack unbalanced'
        return c
    st = lambda: R(RAM_B + 2, 1)[0]
    ticks = lambda: struct.unpack('>H', R(RAM_B, 2))[0]
    fK = lambda: b2f(R(RAM_F, 4)); fP = lambda: b2f(R(RAM_F + 4, 4)); fV = lambda: b2f(R(RAM_F + 8, 4))
    lvl = lambda: R(0xFFFFAC49, 1)[0]
    def stage(n=20, **kw):
        for _ in range(n): inputs(0.0, 0.0, clutch=1, vss=0.0, **kw); tick()

    # idle: the normal values pass through
    inputs(50.0, 50.0); c = tick()
    check('idle: TC sees its normal slip km/h, %, min speed and lockout', st() == 0 and fK() == 3.0 and fP() == 10.0
          and fV() == 5.0 and R(RAM_B + 3, 1)[0] == 20, f'{fK()} {fP()} {fV()} {R(RAM_B + 3, 1)[0]}')
    check('register contract (r0-r3, fr0-fr8 like the public TC callees)', c.tr <= {0, 1, 2, 3, 15} and c.tf <= set(range(9)),
          f'{c.tr} {c.tf}')
    # armed on launch control
    stage()
    check('clutch in, standing, launch RPM set, pedal down: armed, lockout = Launch Lockout (0)',
          st() == 1 and R(RAM_B + 3, 1)[0] == 0 and R(0xFFFFAC4A, 1)[0] == 0)
    stage(pedal=10.0); check('  pedal below TC Min Pedal: not armed', st() == 0 and R(RAM_B + 3, 1)[0] == 20)
    IGT('LAUNCH', 0.0); stage(); check('  Launch RPM 0: not armed', st() == 0); IGT('LAUNCH', 4500.0)
    IGT('EN', 0.0); stage(); check('  ignition cut Enable 0: not armed', st() == 0); IGT('EN', 1.0)
    rom[TBL['EN']:TBL['EN'] + 4] = f2b(0.0); stage(); check('  profiler Enable 0: not armed', st() == 0)
    rom[TBL['EN']:TBL['EN'] + 4] = f2b(1.0)
    for _ in range(5): inputs(0.0, 0.0, clutch=1, vss=30.0); tick()
    check('  clutch in while moving (30 km/h): not armed', st() == 0)
    # launch: slip 12 km/h at 10 km/h front. Normal allowed 3 + 1 = 4 -> would intervene; profile 10 + 3 = 13 -> not
    stage(); inputs(10.0, 22.0); tick()
    check('launch: profile running from the first call, slip target = profile', st() == 2 and ticks() == 1
          and abs(fK() - 10.0) < 1e-4 and abs(fP() - 30.0) < 1e-4 and abs(fV() - 3.0) < 1e-4, f'{st()} {fK()} {fP()} {fV()}')
    mx = 0
    for _ in range(60): inputs(10.0, 22.0); tick(); mx = max(mx, lvl())
    check('  slip 12 under the profile target 13: no intervention', mx == 0, f'level {mx}')
    mx = 0
    for _ in range(30): inputs(10.0, 30.0); tick(); mx = max(mx, lvl())
    check('  slip 20 over the profile target: TC intervenes at once (no 110 ms lockout)', mx > 0, f'level {mx}')
    # through a clutch press (a shift)
    for _ in range(10): inputs(40.0, 40.0, clutch=1, vss=40.0); tick()
    check('  clutch pressed while moving (a shift): profile keeps running', st() == 2)
    inputs(40.0, 40.0); tick(); check('  clutch up again: still running, normal lockout restored', st() == 2 and R(RAM_B + 3, 1)[0] == 20)
    # interpolation
    T = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5]
    write_tables(rom, clean_vals(dict(prof, T=T, KMH=[10, 8, 6, 4, 3, 3, 3, 3], PCT=[30, 25, 20, 15, 10, 10, 10, 10])))
    stage(); inputs(30.0, 30.0); tick()
    while ticks() * DT < 0.75: inputs(30.0, 30.0); tick()
    t = ticks() * DT; eK = 8 - 4 * (t - 0.5); eP = 25 - 10 * (t - 0.5)
    check('interpolates between points (0.75 s: 7 km/h, 22.5 %)', abs(fK() - eK) < 0.01 and abs(fP() - eP) < 0.01,
          f't {t:.4f}: {fK():.3f} {fP():.3f} (want {eK:.3f} {eP:.3f})')
    while st() == 2 and ticks() < MAX_TICKS: inputs(30.0, 30.0); tick()
    check('ends at the last point (3.5 s): normal values back', st() == 0 and fK() == 3.0 and fP() == 10.0 and fV() == 5.0
          and abs(ticks() * DT - 3.5) < 0.01, f'{ticks() * DT:.3f} s')
    for _ in range(5): inputs(30.0, 30.0); tick()
    check('  and does not restart without a new launch', st() == 0)
    # aborts
    stage(); inputs(10.0, 10.0); tick(); inputs(10.0, 10.0, brake=1); tick(); check('brake: profile ends', st() == 0 and fK() == 3.0)
    stage(); inputs(10.0, 10.0); tick(); inputs(10.0, 10.0, pedal=10.0); tick(); check('lift: profile ends', st() == 0)
    # bad tables
    write_tables(rom, clean_vals(prof))
    stage(); inputs(10.0, 10.0); tick()
    rom[TBL['KMH']:TBL['KMH'] + 32] = b'\xFF' * 32; inputs(10.0, 10.0); tick()
    check('erased profile km/h row: normal value (never less slip)', st() == 2 and fK() == 3.0 and abs(fP() - 30.0) < 1e-4, f'{fK()} {fP()}')
    write_tables(rom, clean_vals(dict(prof, KMH=[0.0] * 8, PCT=[99.0] * 8)))
    rom[TBL['KMH']:TBL['KMH'] + 4] = f2b(-5.0); rom[TBL['PCT']:TBL['PCT'] + 4] = f2b(500.0)
    stage(); inputs(10.0, 10.0); tick()
    check('out-of-range profile: clamped to 1 km/h / 40 %', abs(fK() - 1.0) < 1e-4 and abs(fP() - 40.0) < 1e-4, f'{fK()} {fP()}')
    rom[TBL['T'] + 28:TBL['T'] + 32] = b'\xFF' * 4; stage(); inputs(10.0, 10.0); tick()
    check('erased last time point: no profile at all', st() == 0 and fK() == 3.0)
    write_tables(rom, clean_vals(dict(prof, T=[0, 1, 2, 3, 4, 5, 6, T_CAP])))
    stage(); inputs(10.0, 10.0); tick()
    n = 0
    while st() == 2 and n < MAX_TICKS + 10: inputs(10.0, 10.0); tick(); n += 1
    check(f'profile ends by {T_CAP:g} s at most', st() == 0 and ticks() * DT <= T_CAP + 0.51, f'{ticks() * DT:.2f} s')
    # control: the same launch with the profiler off behaves like plain TC (so the checks above really measure it)
    write_tables(rom, clean_vals(dict(prof, EN=0.0)))
    stage(); mx = 0
    for _ in range(15): inputs(10.0, 30.0); tick(); mx = max(mx, lvl())
    check('control, profiler off: TC holds its normal lockout after the clutch comes up', st() == 0 and mx == 0, f'level {mx}')
    for _ in range(10): inputs(10.0, 10.0); tick()
    mx = 0
    for _ in range(60): inputs(10.0, 22.0); tick(); mx = max(mx, lvl())
    check('control, profiler off: slip 12 at 10 km/h (normal target 4) intervenes', mx > 0, f'level {mx}')
    # removal
    c = bytearray(rom); remove(c, A)
    check('removal puts TC back exactly', struct.unpack_from('>I', c, TC.TBL['NEXT'])[0] == prev['NEXT']
          and all(struct.unpack_from('>I', c, _tc_lits(c)[k])[0] == prev[k] for k in ('SLIPKMH', 'SLIPPCT', 'VMIN', 'LOCK'))
          and all(b == 0xFF for b in c[PREV:AREA_END]))
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- NC Flash tables
SCALINGS = '''<scaling name="tcp_onoff" units="0=off 1=on" toexpr="x" frexpr="x" format="%0.0f" min="0" max="1" inc="1" storagetype="float" endian="big"/>
<scaling name="tcp_calls" units="calls (~5.5 ms)" toexpr="x" frexpr="x" format="%0.0f" min="0" max="255" inc="1" storagetype="uint8" endian="big"/>
<scaling name="tcp_vmin" units="km/h" toexpr="x" frexpr="x" format="%0.1f" min="2" max="10" inc="0.5" storagetype="float" endian="big"/>
<scaling name="tcp_time" units="s since launch" toexpr="x" frexpr="x" format="%0.2f" min="0" max="10" inc="0.05" storagetype="float" endian="big"/>
<scaling name="tcp_kmh" units="km/h" toexpr="x" frexpr="x" format="%0.1f" min="1" max="30" inc="0.5" storagetype="float" endian="big"/>
<scaling name="tcp_pct" units="% of road speed" toexpr="x" frexpr="x" format="%0.1f" min="0" max="40" inc="0.5" storagetype="float" endian="big"/>
'''
CAT = 'Traction Control - Launch Profile'
TABLES = (''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="{n} (custom patch)" address="{a:x}" elements="1" scaling="{s}"/>\n'
                  for n, a, s in (('TC Launch Profile - Enable', TBL['EN'], 'tcp_onoff'),
                                  ('TC Launch Profile - Lockout at Launch, calls', TBL['LLOCK'], 'tcp_calls'),
                                  ('TC Launch Profile - Min Speed during Profile', TBL['LVMIN'], 'tcp_vmin')))
          + ''.join(f'<table level="4" type="2D" category="{CAT}" swapxy="true" name="{n} (custom patch)" address="{a:x}" elements="{N}" scaling="{s}">\n'
                    f'  <table type="Y Axis" name="Time since launch" address="{TBL["T"]:x}" elements="{N}" scaling="tcp_time"/>\n</table>\n'
                    for n, a, s in (('TC Launch Profile - Slip Allowed km/h vs Time', TBL['KMH'], 'tcp_kmh'),
                                    ('TC Launch Profile - Slip Allowed % vs Time', TBL['PCT'], 'tcp_pct'))))


# ---------------------------------------------------------------- wiring into the app
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate / defs_source (no UI). Returns the shared state dict: set st['want'] to the
    profiler's values (or None to keep what the file has) around a core.patch call. Safe to call twice.
    Used by the desktop UI below and by the Android app."""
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
        if want is None and had and not st.get('drop'): want = vals   # not set from the UI: keep what the file had
        if want is not None and supported(A) and TC.installed(rom, A) and _state(rom, A).get('igncut'):
            notes += install(rom, A, want)
        elif had:
            notes.append('TC launch profiler removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['tcp'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['tcprof'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_tcprof.xml")
        open(q, 'w', encoding='utf-8').write(open(p, encoding='utf-8-sig').read().rstrip() + '\n\n<!-- TC launch profile -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('tcp', [CAT])
    return st


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    try:
        import patchrm
        patchrm.attach_core().setdefault('also', []).append(lambda rom, keys, state: rom.__setitem__(
            slice(AREA, AREA_END), b'\xFF' * (AREA_END - AREA)) if 'tc' in keys and state.get('tc') else None)
    except ImportError:
        pass
    app.dep_rules = getattr(app, 'dep_rules', []) + [('tcp_keep', 'tcp', ('tc_on', 'ig_on'))]      # patchrm greys it out without these

    if not hasattr(app, 'make_section') or 'tc' not in app.sections: return
    app.tcp_en, app.tcp_keep = tk.BooleanVar(), tk.BooleanVar()
    fr = app.make_section('tcp', 'TC launch profiler - needs traction control', app.tcp_keep,
                          parent=app.sections['tc'].sub).content
    ttk.Checkbutton(fr, text='Slip target follows a profile after a launch-control launch', variable=app.tcp_en).grid(
        row=0, column=0, columnspan=N + 1, sticky='w', padx=4, pady=2)
    ttk.Label(fr, text=NAMES['T']).grid(row=1, column=0, sticky='w', padx=4)
    ttk.Label(fr, text=NAMES['KMH']).grid(row=2, column=0, sticky='w', padx=4)
    ttk.Label(fr, text=NAMES['PCT']).grid(row=3, column=0, sticky='w', padx=4)
    app.tcp_grid = {k: [tk.StringVar() for _ in range(N)] for k in ('T', 'KMH', 'PCT')}
    for i in range(N):
        for r, k in enumerate(('T', 'KMH', 'PCT'), start=1):
            ttk.Entry(fr, textvariable=app.tcp_grid[k][i], width=5).grid(row=r, column=1 + i, padx=1, pady=1)
    app.tcp_vars = {k: tk.StringVar() for k in ('LLOCK', 'LVMIN')}
    for r, (k, tip) in enumerate((('LLOCK', '0-255; TC normally waits 20'), ('LVMIN', '2-10; TC normally 5')), start=4):
        ttk.Label(fr, text=NAMES[k]).grid(row=r, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.tcp_vars[k], width=6).grid(row=r, column=1, columnspan=2, sticky='w')
        ttk.Label(fr, text=tip, style='Hint.TLabel').grid(row=r, column=3, columnspan=N - 2, sticky='w', padx=4)
    ttk.Label(fr, text='Starts when you release the clutch on launch control (Launch RPM set). Runs until the last time '
                       'point, the brake, or lifting below TC Min Pedal; shifts do not end it. Between points it is linear. '
                       'Needs TC and the ignition cut. Not yet tested on a car.',
              style='Hint.TLabel', wraplength=420).grid(row=6, column=0, columnspan=N + 1, sticky='w', padx=4, pady=(2, 4))

    def fill(v, keep=False):
        app.tcp_keep.set(keep); app.tcp_en.set(v['EN'] > 0)
        for k in ('T', 'KMH', 'PCT'):
            for i in range(N): app.tcp_grid[k][i].set(f'{v[k][i]:g}')
        app.tcp_vars['LLOCK'].set(str(int(v['LLOCK']))); app.tcp_vars['LVMIN'].set(f'{v["LVMIN"]:g}')
    fill(DEFAULTS)

    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('tcp'); fill(v or DEFAULTS, v is not None)

    def save_patched():
        try:
            want = {k: [float(x.get()) for x in app.tcp_grid[k]] for k in ('T', 'KMH', 'PCT')}
            want['LLOCK'] = int(float(app.tcp_vars['LLOCK'].get())); want['LVMIN'] = float(app.tcp_vars['LVMIN'].get())
        except ValueError:
            messagebox.showerror('NC Patcher', 'Launch profile: the settings must be numbers'); return
        for k in ('LLOCK', 'LVMIN'):
            lo, hi = LIMITS[k]
            if not lo <= want[k] <= hi: messagebox.showerror('NC Patcher', f'Launch profile: {NAMES[k]} must be {lo:g}-{hi:g}'); return
        for k in ('T', 'KMH', 'PCT'):
            lo, hi = LIMITS[k]
            if not all(lo <= x <= hi for x in want[k]):
                messagebox.showerror('NC Patcher', f'Launch profile: {NAMES[k]} must be {lo:g}-{hi:g}'); return
        if any(b <= a for a, b in zip(want['T'], want['T'][1:])):
            messagebox.showerror('NC Patcher', 'Launch profile: the times must go up from left to right'); return
        want['EN'] = 1.0 if app.tcp_en.get() else 0.0
        if not app.tcp_keep.get():
            st['want'] = None; st['drop'] = True
        else:
            st['want'] = want if app.tc_on.get() else None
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
_descriptions.EXTRA['tcp'] = 'Launch slip profile for traction control: how much wheel slip is allowed in each moment of a launch, so the car pulls away hard without bogging or spinning up.'
