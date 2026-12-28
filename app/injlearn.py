"""Injector learning. The addresses below are LFJ1EE's; where(A) has each calibration's.

The ECU learns, while you drive in closed loop, how far IPW Base (the injector flow constant) and the Injector
Battery Offset (dead time) are off; NC Patcher reads what it learned over OBD (engine running or not) and writes
corrected values into your file.

What the stock code does:
  FFFF7484  injector constant = IPW Base (0xCB62C) x Injector Scaling(pressure)       (0x446AA)
  FFFF7498  dead time, ms = Injector Battery Offset(pressure FFFF748C, battery FFFF6C5C) (0x446EA; to the timer in
            0.25 us ticks, added to every injection)
  FFFF73A4  cylinder 1's commanded pulse width, ms, without the dead time (cylinders 1-4 are at FFFF73A0 + 4 x cylinder;
            0x4394C writes them, Mazda's DID 1410 reports the one being served). Nothing writes FFFF73A0 itself: versions
            up to 2.2.1 read that, so the pulse was always 0 and they never learned
  FFFF75E0 / 75F0  short / long term fuel trim, %;  FFFF75E8 = 1 in closed loop
The dead time routine is called while the engine runs from the list of literals 0x137E8 / EC / F0 (every 5.5 ms, the
same pass as rev-match). The learner takes the last one's place: it runs the routine first, then takes one sample every
18 calls (10 a second). 0x4469C does the same work once, at start-up (entry 0x11EA8): versions up to 2.2.1 hooked that
one, so they never learned. remove() and a new save clean those files up.

The model. With the true flow constant K' and dead time DT', closed loop makes the trims c = 1 + STFT + LTFT (the ECU
adds them, 0x45A1A) such that the delivered fuel matches the request:  (PW + DT - DT') / K' = PW / (c K)   ->
    y = c = 1/a + s * u,   u = c/PW,   a = K/K',   s = DT' - DT
so a straight line of the trim against c/PW gives both: the flow error from where it crosses (1/a) and the dead time
error from its slope. The ECU keeps, per pressure band (4 bands of the Battery Offset's pressure axis), the sums of
w, u, y, uu, uy; the app solves one flow factor for all bands and a dead time error per band.
  new IPW Base = IPW Base / a         new Battery Offset (that band, every voltage) = old + s   (limited per step)
u has to be c/PW, the pulse before the trims: they are never still, and with 1/PW (2.3 beta) every movement shifted both
ends of the line, so right injectors were read as 5 to 15 % too small.
Note: any fueling error that is the same at every pulse width (MAF scaling after an intake change, too) lands in
IPW Base. That keeps closed loop centred, but it is not only the injectors.

Learns only: closed loop, coolant >= 70 C, 800-5000 rpm, battery 12-15.5 V, short term trim within +-25 %, pulse
width >= 0.5 ms, and before the trims 15 % clear of the file's minimum (IPW Min 0xCABA4; the one in use is at FFFF7470):
the ECU holds shorter ones there, so the trims change nothing and would be read as a dead time error. Halves a band's sums at 30000
samples (50 minutes in that band), so old driving fades out.

Kept through key-off if the ECU keeps its keep-alive RAM (FFFF2000 holds its AA55 signature; LTFT lives there):
the learner's own 92 bytes FFFF3E40-3E9B: +0 u16 signature, +2 u8 calls since the last sample, +4 f32 the IPW Base it
learned against, +8 20 x f32 the sums, +88 f32 the Battery Offset cells added up. A different IPW Base or Battery Offset
in the file (after you flash new values), or a bad signature, clears it. (Not FFFF2BAA-2BFF, as before: the factory's 21 fault records are at FFFF2BA0-33FD.)

Read over OBD (mode $01, engine running is fine), through the public OBD live data patch's pass-on pointers (as the
ECU torque PIDs do): EC = index 0-21, ED = the f32 at that index (0 = IPW Base learned against, 1-20 = the sums, 21 = the
Battery Offset cells added up), then the index moves on. Ask "01 EC ED" 22 times. (2.3 beta had 21 and other sums.)

Flash 0xFB000-0xFB3FF (free in the stock file and in romdrop's; no code points into it; elsewhere on some calibrations). RAM FFFFAC9F (read index).
"""
import struct
from types import SimpleNamespace

import core as _core


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
OB = _load('scripts/build_obdpid.py', 'build_obdpid')
LY = _load('scripts/layout.py', 'layout')

AREA, SIZE = 0xFB000, 0x400
OLD_ENTRY = 0x11EA8                          # LFJ1EE: hooked by versions up to 2.2.1: the start-up list, run once
NP, NV = 16, 9                              # Battery Offset: pressure x voltage, data[v * 16 + p]
KAM_SIG, KAM_CNT, KAM_BASE, KAM_SUMS, KAM_END = 0xFFFF3E40, 0xFFFF3E42, 0xFFFF3E44, 0xFFFF3E48, 0xFFFF3E9C
KAM_DT = 0xFFFF3E98
SIG = 0x494B                                # 'IK' (sums made by an older version are cleared)
RAM_IDX = 0xFFFFAC9F
EVERY = 18                                  # calls per sample
NB = 4
BANDS = (20.0, 45.0, 65.0)                  # pressure band edges (the Battery Offset's pressure axis units)
PIDS = (0xEC, 0xED)
NIDX = 2 + 5 * NB
MIN_KNOWN = 150.0                           # samples' worth of spread in the pulses before flow and dead time can be told apart
COND = {'ECT': 70.0, 'RPMLO': 800.0, 'RPMHI': 5000.0, 'VLO': 12.0, 'VHI': 15.5, 'STFT': 25.0, 'PWMIN': 0.5, 'CLEAR': 1.15,
        'DECAY': 30000.0}
assert KAM_SUMS + 4 * 5 * NB == KAM_DT == KAM_END - 4
assert not any(a < AREA + SIZE and AREA < e for a, e in LY.FLASH.values())
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)


def supported(A):
    return AD.extra(A, 'inject') is not None and bool(A.get('ect'))


def _where(A):
    x = AD.extra(A, 'inject'); a = x['area']
    return SimpleNamespace(
        AREA=a, AREA_END=a + SIZE, PREV=a, CODE=a + 0x10,               # PREV: 3 x u32: task entry's routine, PID support / data pointers
        TASK_ENTRY=x['lit'], TASK_FN=x['fn'], ENTRIES=(x['lit'],) + ((OLD_ENTRY,) if A['cal'] == 'LFJ1EE' else ()),     # its call while the engine runs
        IPW_BASE=x['ipw'], BATT=x['batt'], BATT_PAX=x['batt_pax'], BATT_VAX=x['batt_vax'], CRANK=x['crank'],
        R={'CL': x['closed'], 'STFT': x['stft'], 'LTFT': x['ltft'], 'PW': x['pw'], 'PRESS': x['press'], 'VBAT': x['volts'], 'PWLEAST': x['least']})


where = AD.by_extra('inject', _where)


def ipw_base(rom):
    """IPW Base in this file"""
    return struct.unpack_from('>f', rom, where(AD.bundled(rom)).IPW_BASE)[0]


def obd_installed(rom):
    s = OB.find_sites(rom)
    return bool(s) and struct.unpack_from('>I', rom, s[0])[0] == OB.CODE


def assemble(A):
    N = where(A); a = SA.Asm(N.CODE); W = a.w
    n = [0]
    def lbl(): n[0] += 1; return f'_L{n[0]}'
    def bf_far(t): L = lbl(); a.br('bt', L); a.br('bra', t); W(0x0009); a.L(L)
    def bt_far(t): L = lbl(); a.br('bf', L); a.br('bra', t); W(0x0009); a.L(L)
    def fld(reg, sym): a.lit('movl', 1, sym); W(0xF018 | reg << 8)            # frN = @(address in pool)
    def fconst(reg, sym): a.lit('mova', 0, sym); W(0xF008 | reg << 8)         # frN = pool float

    # ================= TASK: called in the dead time routine's place. Caller-saved registers only.
    a.L('TASK')
    W(0x4F22)
    a.lit('movl', 1, 'P_PREVT'); W(0x6112); W(0x410B); W(0x0009)             # run the injector routine first
    # ---- keep-alive check: signature and the IPW Base it learned against
    fld(1, 'P_IPWB')                                                        # fr1 = IPW Base in the file
    a.lit('movl', 1, 'P_SIG'); W(0x6011); W(0x600D)                         # r0 = u16 signature
    a.lit('movl', 2, 'C_SIG'); W(0x3020); a.br('bf', 'RESET')               # wrong -> reset
    a.lit('movl', 3, 'P_KBASE'); W(0xF038); W(0xF104); a.br('bt', 'OKSIG')  # same base -> fine
    a.L('RESET')
    a.lit('movl', 3, 'P_SUMS'); W(0xE200); W(0xE000 | 5 * NB)               # r2 = 0, r0 = count
    a.L('ZL'); W(0x2322); W(0x7304); W(0x70FF); W(0x8800); a.br('bf', 'ZL')
    a.lit('movl', 3, 'P_KBASE'); W(0xF31A)                                  # base copy = fr1
    a.lit('movl', 1, 'P_SIG'); a.lit('movl', 0, 'C_SIG'); W(0x2101)         # signature
    a.L('OKSIG')
    # ---- one sample every EVERY calls
    a.lit('movl', 3, 'P_CNT'); W(0x6030); W(0x600C); W(0x7001)              # r0 = calls + 1
    W(0xE100 | EVERY); W(0x3012); a.br('bf', 'CNT'); W(0xE000)              # enough: back to 0
    a.L('CNT'); W(0x2300); bf_far('END')                                    # (the moves leave T alone)
    # ---- the Battery Offset it learned against: another one -> keep its sum, start again
    a.lit('movl', 1, 'P_BATT'); W(0xE000 | NP * NV // 2); W(0xF28D)
    a.L('DL'); W(0xF019); W(0xF200); W(0xF019); W(0xF200); W(0x4010); a.br('bf', 'DL')       # fr2 = all cells, two a turn
    a.lit('movl', 3, 'P_KDT'); W(0xF038); W(0xF024); a.br('bt', 'DTOK')
    a.br('bra', 'RESET'); W(0xF32A)
    a.L('DTOK')
    # ---- when to learn
    a.lit('movl', 1, 'P_CL'); W(0x6010); W(0x8801); bf_far('END')          # closed loop
    fld(0, 'P_ECT'); fconst(1, 'C_ECT'); W(0xF015); bf_far('END')           # coolant > 70 (NaN: no)
    fld(0, 'P_RPM'); fconst(1, 'C_RLO'); W(0xF015); bf_far('END')           # rpm > 800
    fconst(1, 'C_RHI'); W(0xF105); bf_far('END')                            # rpm < 5000
    fld(0, 'P_VBAT'); fconst(1, 'C_VLO'); W(0xF015); bf_far('END')          # battery > 12 V
    fconst(1, 'C_VHI'); W(0xF105); bf_far('END')                            # < 15.5 V
    fld(0, 'P_STFT'); W(0xF05D); fconst(1, 'C_STMAX'); W(0xF105); bf_far('END')   # |STFT| < 25 %
    fld(4, 'P_PW'); fconst(1, 'C_PWMIN'); W(0xF415); bf_far('END')          # PW > 0.5 ms (fr4 = PW)
    fld(7, 'P_LEAST'); W(0xF475); bf_far('END')                             # and not held at the file's minimum (fr7)
    # ---- y = c = 1 + (STFT + LTFT) / 100, u = c / PW
    fconst(1, 'C_001'); W(0xF29D)                                           # fr1 = 0.01, fr2 = 1
    fld(0, 'P_STFT'); fld(3, 'P_LTFT'); W(0xF030)                           # fr0 = STFT + LTFT
    W(0xF012); W(0xF020)                                                    # fr0 = c
    fconst(1, 'C_CMIN'); W(0xF015); bf_far('END')                           # c > 0.5 (NaN: no)
    W(0xF50C); W(0xF60C); W(0xF643)                                         # fr5 = y = c, fr6 = u = c / PW
    fconst(1, 'C_CLEAR'); W(0xF172); W(0xF162); W(0xF215); bf_far('END')    # 1 > 1.15 x minimum x u (NaN: no)
    # ---- pressure band: 0..3
    fld(0, 'P_PRESS'); W(0xE200)                                            # r2 = band (r0 is used by mova)
    for i, sym in enumerate(('C_B1', 'C_B2', 'C_B3')):
        fconst(1, sym); W(0xF015); a.br('bf', 'BANDOK'); W(0x7201)
    a.L('BANDOK')
    W(0x6023); W(0x6103); W(0x4108); W(0x4008); W(0x4008); W(0x301C)        # r0 = band * 20
    a.lit('movl', 3, 'P_SUMS'); W(0x330C)                                   # r3 = this band's sums
    # ---- w += 1, u, y, uu, uy
    def acc(src):
        W(0xF038); W(0xF000 | src << 4); W(0xF30A); W(0x7304)               # @r3 += fr<src> ; r3 += 4
    acc(2); acc(6); acc(5)
    W(0xF76C); W(0xF762); acc(7)                                            # uu
    W(0xF76C); W(0xF752); acc(7)                                            # uy
    # ---- old driving fades: halve the band at 30000 samples
    W(0x73EC)                                                               # r3 -= 20
    W(0xF038); fconst(1, 'C_DECAY'); W(0xF015); bf_far('END')
    fconst(1, 'C_HALF'); W(0xE005)
    a.L('HL'); W(0xF038); W(0xF012); W(0xF30A); W(0x7304); W(0x70FF); W(0x8800); a.br('bf', 'HL')
    a.L('END'); W(0x4F26); W(0x000B); W(0x0009)

    # ================= OBD: EC = read index, ED = the f32 at it (then the index moves on); else pass on
    a.L('SUP')
    W(0x6053); W(0x600E); W(0x7014); W(0xE102); W(0x3012); a.br('bt', 'SO')   # r0 = pid + 20 (EC -> 0); >= 2 -> pass
    W(0x000B); W(0xE000)
    a.L('SO'); a.lit('movl', 1, 'P_PSUP'); W(0x6112); W(0x412B); W(0x0009)
    a.L('DATA')
    W(0x6043); W(0x600E); W(0x7014); W(0xE102); W(0x3012); a.br('bt', 'DO')
    W(0x6303)                                                               # r3 = 0 (EC) / 1 (ED)
    a.lit('movl', 1, 'P_IDX'); W(0x6010); W(0x600C)                         # r0 = index
    W(0xE200 | NIDX); W(0x3022); a.br('bf', 'IOK'); W(0xE000)               # past the end (garbage at power-up) -> 0
    a.L('IOK')
    W(0x2338); a.br('bf', 'VAL')                                            # ED?
    W(0x8050); W(0x000B); W(0xE001)                                         # EC: buf[0] = index ; 1 byte
    a.L('VAL')
    W(0x6203); W(0x4208)                                                    # r2 = index * 4
    a.lit('movl', 3, 'P_KBASE'); W(0x323C); W(0x6222)                       # r2 = @(KBASE + 4 index)
    W(0x7001); W(0xE300 | NIDX); W(0x3032); a.br('bf', 'INOK'); W(0xE000)  # index + 1 (wraps)
    a.L('INOK'); W(0x2100)                                                  # store the next index
    W(0x6023); W(0x8053); W(0x4019); W(0x8052); W(0x4019); W(0x8051); W(0x4019); W(0x8050)   # big-endian
    W(0x000B); W(0xE004)
    a.L('DO'); a.lit('movl', 1, 'P_PDATA'); W(0x6112); W(0x412B); W(0x0009)

    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_PREVT', P(N.PREV)), ('P_PSUP', P(N.PREV + 4)), ('P_PDATA', P(N.PREV + 8)),
            ('P_IPWB', P(N.IPW_BASE)), ('P_SIG', P(KAM_SIG)), ('P_CNT', P(KAM_CNT)), ('C_SIG', P(SIG)), ('P_KBASE', P(KAM_BASE)), ('P_SUMS', P(KAM_SUMS)),
            ('P_KDT', P(KAM_DT)), ('P_BATT', P(N.BATT)),
            ('P_CL', P(N.R['CL'])), ('P_ECT', P(A['ect'])), ('P_RPM', P(A['rpm'])), ('P_VBAT', P(N.R['VBAT'])),
            ('P_STFT', P(N.R['STFT'])), ('P_LTFT', P(N.R['LTFT'])), ('P_PW', P(N.R['PW'])), ('P_LEAST', P(N.R['PWLEAST'])), ('P_PRESS', P(N.R['PRESS'])),
            ('P_IDX', P(RAM_IDX)),
            ('C_ECT', F(COND['ECT'])), ('C_RLO', F(COND['RPMLO'])), ('C_RHI', F(COND['RPMHI'])), ('C_VLO', F(COND['VLO'])),
            ('C_VHI', F(COND['VHI'])), ('C_STMAX', F(COND['STFT'])), ('C_PWMIN', F(COND['PWMIN'])), ('C_CLEAR', F(COND['CLEAR'])), ('C_001', F(0.01)),
            ('C_CMIN', F(0.5)), ('C_B1', F(BANDS[0])), ('C_B2', F(BANDS[1])), ('C_B3', F(BANDS[2])),
            ('C_DECAY', F(COND['DECAY'])), ('C_HALF', F(0.5))])
    code = a.assemble()
    assert N.CODE + len(code) <= N.AREA_END, f'injector learning code too long (ends 0x{N.CODE + len(code):05X})'
    return code, a.labels


def _entry(rom, N):
    """where the learner is hooked in this file (OLD_ENTRY: a version that never learned), or None"""
    return next((a for a in N.ENTRIES if struct.unpack_from('>I', rom, a)[0] == N.CODE), None)


def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and _entry(rom, where(A)) is not None


def remove(rom, A=None):
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A); at = _entry(rom, N)
    rom[at:at + 4] = rom[N.PREV:N.PREV + 4]
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV + 4:N.PREV + 12]
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


def install(rom, A):
    assert supported(A), 'injector learning: not ported to this calibration'
    remove(rom, A); N = where(A)
    assert struct.unpack_from('>I', rom, N.TASK_ENTRY)[0] == N.TASK_FN, \
        f'0x{N.TASK_ENTRY:05X} does not hold the injector dead time routine 0x{N.TASK_FN:05X} - refusing'
    assert obd_installed(rom), 'injector learning is read through the OBD live data patch: tick it too'
    assert all(b == 0xFF for b in rom[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    code, L = assemble(A)
    rom[N.PREV:N.PREV + 4] = struct.pack('>I', N.TASK_FN)
    rom[N.PREV + 4:N.PREV + 12] = rom[OB.ORIG_SUP:OB.ORIG_SUP + 8]
    rom[N.CODE:N.CODE + len(code)] = code
    rom[N.TASK_ENTRY:N.TASK_ENTRY + 4] = struct.pack('>I', L['TASK'])
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    return ['injector learning: learns IPW Base and dead time in closed loop; read it with NC Patcher']


# ---------------------------------------------------------------- the app side: solve, show, apply
def parse(values):
    """values {index: f32} -> {'base': IPW Base learned against, 'batt': its Battery Offset cells added up, 'bands': [(w, u, y, uu, uy) x 4]}"""
    if any(i not in values for i in range(NIDX)): raise ValueError('incomplete read')
    return {'base': values[0], 'batt': values[NIDX - 1], 'bands': [tuple(values[1 + 5 * b + k] for k in range(5)) for b in range(NB)]}


def why_not(rom, learned):
    """what the car learned belongs to other injector data than this file's -> the reason, or None"""
    f = lambda a, n=1: struct.unpack_from(f'>{n}f', rom, a); N = where(AD.bundled(rom))
    if abs(learned['base'] - f(N.IPW_BASE)[0]) >= 1e-4: return 'a different IPW Base'
    if abs(learned['batt'] - sum(f(N.BATT, NP * NV))) >= 0.01: return 'a different Injector Battery Offset'


def solve(learned, min_w=500.0, min_spread=0.02, min_known=MIN_KNOWN):
    """-> {'a': flow factor K/K' (1 = right), 'dt': [dead time error ms per band or None], 'w': [...], 'ok': bool}.
    One a for all bands, from those with enough samples and enough spread in their pulse widths; the rest say nothing: a
    few minutes at one speed fit any flow with some dead time."""
    num = den = 0.0; slopes = []
    for w, u, y, uu, uy in learned['bands']:
        if not (w == w) or w < min_w:
            slopes.append(None); continue
        var = uu / w - (u / w) ** 2
        mu = u / w
        if var > (min_spread * mu) ** 2 and uu > 0:                  # slope known: this band's line
            num += y - u * uy / uu; den += w - u * u / uu; slopes.append((u, uu, uy))
        else: slopes.append(None)                                   # one pulse width only
    if den < min_known: return {'a': None, 'dt': [None] * NB, 'w': [b[0] for b in learned['bands']], 'ok': False}
    b = num / den
    dts = [None if sl is None else (b * sl[0] - sl[2]) / sl[1] for sl in slopes]                # DT_applied - DT_true, ms
    return {'a': 1 / b, 'dt': dts, 'w': [b[0] for b in learned['bands']], 'ok': True}


def band_of(p):
    return sum(1 for e in BANDS if p > e)


def proposal(rom, res, max_flow=0.08, max_dt=0.3, crank=True):
    """the new values for this file (limited per step) -> dict with old/new for review"""
    f = lambda a: struct.unpack_from('>f', rom, a)[0]
    N = where(AD.bundled(rom)); base = f(N.IPW_BASE)
    a = res['a']; out = {'base_old': base, 'base_new': base, 'flow_pct': 0.0, 'dt_ms': [0.0] * NB, 'crank': crank}
    if a:
        fac = max(1 - max_flow, min(1 + max_flow, 1 / a))
        out['base_new'] = base * fac; out['flow_pct'] = (fac - 1) * 100
    for b, d in enumerate(res['dt']):
        if d is not None: out['dt_ms'][b] = -max(-max_dt, min(max_dt, d))     # add to the table: DT_true - DT_applied
    pax = struct.unpack_from(f'>{NP}f', rom, N.BATT_PAX)
    out['batt_old'] = list(struct.unpack_from(f'>{NP * NV}f', rom, N.BATT))
    out['was'] = _was(rom)
    out['batt_new'] = [max(0.0, v + out['dt_ms'][band_of(pax[i % NP])]) for i, v in enumerate(out['batt_old'])]
    return out


def _was(rom):
    N = where(AD.bundled(rom)); return bytes(rom[N.IPW_BASE:N.IPW_BASE + 4] + rom[N.BATT:N.BATT + 4 * NP * NV])


def apply(rom, prop):
    """write the proposal into the file (bytearray) it was worked out for; cranking fuel follows IPW Base when prop['crank']"""
    if not installed(rom) or _was(rom) != prop['was']:
        raise ValueError('This is not the file the change was worked out for, or its injector data was changed since. Read the injector learning again.')
    fac = prop['base_new'] / prop['base_old'] if prop['base_old'] else 1.0; N = where(AD.bundled(rom))
    rom[N.IPW_BASE:N.IPW_BASE + 4] = struct.pack('>f', prop['base_new'])
    rom[N.BATT:N.BATT + 4 * NP * NV] = struct.pack(f'>{NP * NV}f', *prop['batt_new'])
    if prop['crank'] and abs(fac - 1) > 1e-9:
        c = struct.unpack_from('>15f', rom, N.CRANK)
        rom[N.CRANK:N.CRANK + 60] = struct.pack('>15f', *(x * fac for x in c))


def read_learned(pt, tries=3):
    """over any link: '01 EC ED' until all values are in -> {index: f32}. `tries` lost answers in a row end it"""
    vals, lost = {}, 0
    for _ in range(NIDX * tries):
        r = pt.request(bytes([0x01, 0xEC, 0xED]))
        if not r or r[0] != 0x41:
            lost += 1
            if lost >= tries: raise RuntimeError('the ECU did not answer the injector learning PIDs (is it flashed?)')
            continue
        lost = 0
        try:
            i = r.index(0xEC); idx = r[i + 1]; j = r.index(0xED, i + 2); v = struct.unpack('>f', bytes(r[j + 1:j + 5]))[0]
        except (ValueError, struct.error):
            raise RuntimeError(f'unexpected reply {bytes(r).hex()}')
        if idx in vals and len(vals) == NIDX - 1 and max(vals) == NIDX - 2:
            raise RuntimeError('the car has the injector learning of an older NC Patcher, which asked for too much fuel. '
                               'Save the file again with this version, flash it and drive.')
        vals[idx] = v
        if len(vals) >= NIDX: break
    return vals


# ---------------------------------------------------------------- emulator test (run before every save)
def selftest(rom, A, quick=False):
    E = _load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b, b2f = E.CPU, E.f2b, E.b2f

    N = where(A)
    class XCPU(CPU): stubs = {N.TASK_FN: lambda c: c.PR}                  # the factory routine: not under test here

    rom = E.Rom(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    RD = lambda a, k: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + k])
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    code, L = assemble(A)
    check('hooks in place', _entry(rom, N) == N.TASK_ENTRY and L['TASK'] == N.CODE and struct.unpack_from('>2I', rom, OB.ORIG_SUP) == (L['SUP'], L['DATA']))
    if fails: return 'SOME FAILED', fails
    psup, pdata = struct.unpack_from('>2I', rom, N.PREV + 4)

    def task():
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(L['TASK']); assert c.r[15] == 0xFFFFE000, 'stack'
        return c
    def sample(pw, press, c_trim, stft=None, ect=85.0, rpm=2500.0, v=14.0, cl=1):
        st = (c_trim - 1.03) * 100 if stft is None else stft          # LTFT +3 %, the rest in STFT
        S(N.R['CL'], bytes([cl])); S(A['ect'], f2b(ect)); S(A['rpm'], f2b(rpm)); S(N.R['VBAT'], f2b(v))
        S(N.R['STFT'], f2b(st)); S(N.R['LTFT'], f2b(3.0)); S(N.R['PW'], f2b(pw)); S(N.R['PRESS'], f2b(press))
        S(KAM_CNT, bytes([EVERY - 1])); task()
    def pid(p):
        BUF = 0xFFFFB000; S(BUF, b'\xAA' * 6)
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = p; c.r[5] = BUF; c.call(L['DATA'], stop_at=pdata)
        return c, RD(BUF, 6)
    def read_all():
        vals = {}
        for _ in range(NIDX + 2):
            c1, b1 = pid(0xEC); c2, b2 = pid(0xED)
            vals[b1[0]] = struct.unpack('>f', b2[:4])[0]
        return vals
    def sums(): return [b2f(RD(KAM_SUMS + 4 * i, 4)) for i in range(5 * NB)]

    base = struct.unpack_from('>f', rom, N.IPW_BASE)[0]
    # first call: fresh keep-alive (garbage) -> reset, signature, base copy
    S(KAM_SIG, b'\x12\x34'); S(KAM_SUMS, b'\x7f' * 80)
    sample(3.0, 50.0, 1.0, cl=0)
    check('first run: keep-alive reset (signature, base copy, sums 0)', RD(KAM_SIG, 2) == struct.pack('>H', SIG)
          and b2f(RD(KAM_BASE, 4)) == base and all(x == 0.0 for x in sums()))
    check('  open loop: nothing learned', all(x == 0.0 for x in sums()))
    # a known error: flow 6 % low (a = K/K' = 0.94... the file thinks the injector flows less than it does -> rich)
    # and dead time 0.15 ms too long in band 2, 0.05 too short in band 1
    a_true = 1 / 1.06; dt_err = {0: 0.0, 1: -0.05, 2: 0.15, 3: 0.0}         # DT_applied - DT_true
    press_of = {0: 10.0, 1: 35.0, 2: 55.0, 3: 80.0}
    import random; rnd = random.Random(3)
    for k in range(400 if quick else 1600):
        b = k % NB; pw = rnd.uniform(0.8, 9.0); y = a_true * (1 + dt_err[b] / pw)
        sample(pw, press_of[b] + rnd.uniform(-3, 3), 1 / y)
    res = solve(parse(read_all()), min_w=50, min_known=20)
    check('flow factor recovered over OBD (EC/ED)', res['ok'] and abs(res['a'] - a_true) < 0.002, f'{res["a"]} vs {a_true}')
    for b in range(NB):
        check(f'  band {b} dead time error recovered', res['dt'][b] is not None and abs(res['dt'][b] - dt_err[b]) < 0.01,
              f'{res["dt"][b]} vs {dt_err[b]}')
    # trims are never still: with the right injectors, moving 4 % either way, there is nothing to correct
    S(KAM_SIG, b'\0\0'); sample(3.0, 50.0, 1.0, cl=0)
    for k in range(400 if quick else 1600):
        load = rnd.uniform(0.9, 6.0); c = 1.04 if k % 2 else 0.96
        if k % 2: load = last
        last = load; sample(load * c, press_of[k // 2 % NB], c)
    res = solve(parse(read_all()), min_w=50, min_known=20)
    check('right injectors, trims moving: nothing to correct', res['ok'] and abs(res['a'] - 1) < 0.003 and all(d is not None and abs(d) < 0.01 for d in res['dt']), str(res))
    # another Battery Offset in the file: what was learned belongs to the old one
    s0 = sums(); old = rom[N.BATT:N.BATT + 4]; rom[N.BATT:N.BATT + 4] = f2b(b2f(old) + 0.2)
    for _ in range(3): sample(3.0, 50.0, 1.0)
    check('Battery Offset changed: learning starts again', s0[5] > 50 and sum(sums()[0::5]) < 4, str(sums()[0::5]))
    rom[N.BATT:N.BATT + 4] = old
    for _ in range(3): sample(3.0, 50.0, 1.0)
    s0 = sums()
    for cond, kw in (('cold engine', dict(ect=40.0)), ('high rpm', dict(rpm=6000.0)), ('low battery', dict(v=11.0)),
                     ('big STFT', dict(stft=40.0)), ('tiny pulse', dict()), ('NaN trims', dict(stft=float('nan')))):
        pw = 0.3 if cond == 'tiny pulse' else 3.0
        sample(pw, 50.0, 1.0, **kw)
        check(f'not learned: {cond}', sums() == s0)
    for k in range(EVERY - 1): task()
    check(f'one sample every {EVERY} calls', sums() == s0)
    sample(3.0, 50.0, 1.0); check('  (and then it learns)', sums() != s0)
    # decay
    S(KAM_SUMS, f2b(30001.0)); sample(3.0, 10.0, 1.0)
    check('a band halves at 30000 samples', abs(b2f(RD(KAM_SUMS, 4)) - 15001.0) < 1.0, f'{b2f(RD(KAM_SUMS, 4))}')
    # a new IPW Base in the file: learning starts again
    rom[N.IPW_BASE:N.IPW_BASE + 4] = f2b(base * 1.05); sample(3.0, 50.0, 1.0, cl=0)
    check('new IPW Base flashed: learning cleared', all(x == 0.0 for x in sums()) and abs(b2f(RD(KAM_BASE, 4)) - base * 1.05) < 1e-4)
    rom[N.IPW_BASE:N.IPW_BASE + 4] = f2b(base)
    # PID pass-on and the index wrap
    for p in (0xE9, 0xF1, 0x0C, 0xEB, 0xEE):
        c, _ = pid(p); check(f'PID {p:02X} passed on', c.stopped and c.r[4] == p)
    S(RAM_IDX, b'\xC8'); c, b = pid(0xEC); check('index out of range at power-up -> 0', b[0] == 0)
    c, b = pid(0xED); check('  ED: 4 bytes, index moves on', c.r[0] == 4 and RD(RAM_IDX, 1)[0] == 1)
    # the proposal: limited per step, Battery Offset moves only in its band, cranking follows
    prop = proposal(rom, {'a': 0.80, 'dt': [0.5, None, -0.1, None], 'ok': True})
    check('flow change limited to 8 % per step', abs(prop['flow_pct'] - 8.0) < 1e-6)
    check('dead time change limited to 0.3 ms, sign: table = applied - error', prop['dt_ms'] == [-0.3, 0.0, 0.1, 0.0])
    r2 = bytearray(rom); apply(r2, prop)
    pax = struct.unpack_from(f'>{NP}f', rom, N.BATT_PAX)
    ok = True
    for i in range(NP * NV):
        old = struct.unpack_from('>f', rom, N.BATT + 4 * i)[0]; new = struct.unpack_from('>f', r2, N.BATT + 4 * i)[0]
        ok &= abs(new - max(0.0, old + prop['dt_ms'][band_of(pax[i % NP])])) < 1e-5
    check('Battery Offset cells move by their band, every voltage', ok)
    c0 = struct.unpack_from('>15f', rom, N.CRANK); c1 = struct.unpack_from('>15f', r2, N.CRANK)
    check('cranking fuel scaled with IPW Base', all(abs(b / a_ - 1.08) < 1e-5 for a_, b in zip(c0, c1) if a_))
    try: apply(r2, prop); check('a change is not put into another file than it was worked out for', False)
    except ValueError: pass
    # over the link: a lost answer is asked again, a car with an older version is told apart
    class Link:
        def __init__(self, n, lose=()): self.n, self.i, self.k, self.lose = n, 0, 0, lose
        def request(self, req):
            i = self.i; self.i = (i + 1) % self.n; self.k += 1
            return None if self.k in self.lose else bytes([0x41, 0xEC, i, 0xED]) + f2b(float(i))
    try: got = read_learned(Link(NIDX, (3, 9, 10)))
    except RuntimeError as e: got = str(e)
    check('three lost answers: read all the same', got == {i: float(i) for i in range(NIDX)}, str(got)[:90])
    for what, link in (('no answers', Link(NIDX, range(999))), ('an older version in the car', Link(NIDX - 1))):
        try: read_learned(link); check(what + ': said so', False)
        except RuntimeError: pass
    # removal
    cc = bytearray(rom); remove(cc, A)
    check('removal restores the task entry and the PID pointers', struct.unpack_from('>I', cc, N.TASK_ENTRY)[0] == N.TASK_FN
          and struct.unpack_from('>2I', cc, OB.ORIG_SUP) == (psup, pdata) and all(x == 0xFF for x in cc[N.AREA:N.AREA_END]))
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- wiring
_CORE_ST = None


def attach_core():
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': None, 'drop': False}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A); remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else (had and not st['drop'])
        if want and supported(A) and obd_installed(rom): notes += install(rom, A)
        elif had: notes.append('injector learning removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A); s['injl'] = installed(rom, A); return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['injlearn'] = selftest(rom, A, quick=True)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


# ---------------------------------------------------------------- desktop UI
def attach(app):
    """an 'Injector learning' section inside OBD live data's (it is read through it), and an 'Injector learning...'
    window on the Log tab: read from the car, review, apply to the file in tab 2"""
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()
    app.dep_rules = getattr(app, 'dep_rules', []) + [('injl_keep', 'injl', ('ob_on',))]      # patchrm greys it out without these
    app.injl_keep = tk.BooleanVar(value=False)
    if hasattr(app, 'make_section') and 'obd' in app.sections:
        fr = app.make_section('injl', 'Injector learning: IPW Base and dead time - needs OBD live data',
                              app.injl_keep, parent=app.sections['obd'].sub).content
        ttk.Label(fr, text='Learns in closed loop while you drive; read and apply it from the Log tab ("Injector '
                           'learning..."), with the engine running or not. Kept through key-off if the ECU keeps its '
                           'keep-alive memory; a new IPW Base starts it again.',
                  style='Hint.TLabel', wraplength=700).pack(anchor='w', padx=6, pady=(0, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched
    def set_defaults(stt=None):
        _set_defaults(stt); app.injl_keep.set(bool((stt or {}).get('injl')))
    def save_patched():
        st['want'] = bool(app.injl_keep.get()); st['drop'] = not app.injl_keep.get()
        try:
            _save()
        finally:
            st['want'] = None; st['drop'] = False
    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
    # the Log tab button
    btn = None
    def walk(wd):
        nonlocal btn
        for ch in wd.winfo_children():
            if isinstance(ch, ttk.Button) and str(ch.cget('text')).startswith('Open log'): btn = ch; return
            walk(ch)
    walk(app.t1.winfo_toplevel())
    if btn is not None:
        ttk.Button(btn.master, text='Injector learning...', command=lambda: open_window(app)).pack(side='right', padx=(4, 0))


MORE = 'Nothing to apply yet: drive more with the engine warm, 5 to 10 minutes of mixed speeds and loads.'


def flow_text(flow, prop):
    """flow = % IPW Base needs (+ = the trims are adding fuel everywhere)"""
    if abs(flow) < 0.5: what = 'IPW Base is right (within 0.5 %).'
    else: what = (f'IPW Base needs {flow:+.1f}%: the trims are {"adding" if flow > 0 else "taking away"} about that much fuel '
                  'at every pulse width.')
    return f'{what} This step {prop["flow_pct"]:+.1f}%: IPW Base {prop["base_old"]:.4f} -> {prop["base_new"]:.4f}.'


def summary_rows(rom, learned, res):
    """(band label, samples, dead time error ms or '', change ms) for the window / phone"""
    pax = struct.unpack_from(f'>{NP}f', rom, where(AD.bundled(rom)).BATT_PAX)
    edges = (min(pax),) + BANDS + (max(pax),)
    rows = []
    for b in range(NB):
        w = learned['bands'][b][0]
        rows.append({'band': f'{edges[b]:.0f} to {edges[b + 1]:.0f}', 'samples': int(w) if w == w else 0,
                     'dt_err': res['dt'][b]})
    return rows


def open_window(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    if not getattr(app, 'rom', None) or not getattr(app, 'A', None):
        messagebox.showinfo('NC Patcher', 'Open the file that is in the car in tab 2 first (the one with injector learning).'); return
    if not getattr(app, 'pt', None):
        messagebox.showinfo('NC Patcher', 'Connect to the car in tab 1 first. The engine can be running.'); return
    if app.running(): messagebox.showinfo('NC Patcher', f'Not now: {app.running()} is running on the ECU.'); return
    try:
        with app.lock: vals = read_learned(app.pt)
        learned = parse(vals)
    except Exception as e:
        messagebox.showerror('NC Patcher', f'Injector learning: could not read it from the car.\n\n{e}'); return
    rom = app.rom
    base = ipw_base(rom)
    res = solve(learned); other = why_not(rom, learned)
    w = tk.Toplevel(app); w.title('Injector learning'); w.geometry('760x520')
    top = ttk.Frame(w); top.pack(fill='both', expand=True, padx=10, pady=8)
    tot = sum(b[0] for b in learned['bands'] if b[0] == b[0])
    ttk.Label(top, text=f'Read from the car: {int(tot)} samples. IPW Base it learned against: {learned["base"]:.4f}; '
                        f'in the file in tab 2: {base:.4f}' + ('' if not other else '  - NOT THE SAME DATA: open the file that is in the car.'),
              wraplength=720).pack(anchor='w')
    if other or not res['ok']:
        ttk.Label(top, text=f'The values were learned against {other}, so they can\'t be applied to this file.' if other else MORE,
                  style='Hint.TLabel', wraplength=720).pack(anchor='w', pady=6)
        return
    prop = proposal(rom, res)
    tv = ttk.Treeview(top, columns=('band', 'n', 'err', 'chg'), show='headings', height=5)
    for c, h, wd in (('band', 'Pressure band', 160), ('n', 'Samples', 100), ('err', 'Dead time needs', 160), ('chg', 'Change this step', 160)):
        tv.heading(c, text=h); tv.column(c, width=wd, anchor='e')
    for b, row in enumerate(summary_rows(rom, learned, res)):
        e = row['dt_err']
        tv.insert('', 'end', values=(row['band'], row['samples'], '' if e is None else f'{-e:+.3f} ms',
                                     f'{prop["dt_ms"][b]:+.3f} ms' if e is not None else 'not enough spread'))
    tv.pack(fill='x', pady=8)
    flow = (1 / res['a'] - 1) * 100
    ttk.Label(top, text=flow_text(flow, prop), justify='left').pack(anchor='w')
    crank = tk.BooleanVar(value=True)
    ttk.Checkbutton(top, text='Scale IPW Cranking with IPW Base (as when the injectors were fitted)', variable=crank).pack(anchor='w', pady=4)
    ttk.Label(top, text='Each step is limited (8% flow, 0.3 ms dead time). Apply, save and flash, drive, then read again until '
                        'it says nothing to change. Anything the same at every pulse width (MAF scaling after the intake '
                        'change, too) ends up in IPW Base.', style='Hint.TLabel', wraplength=720).pack(anchor='w')
    def do_apply():
        prop['crank'] = crank.get()
        r = bytearray(app.rom)
        try: apply(r, prop)
        except ValueError as e: messagebox.showwarning('NC Patcher', str(e), parent=w); return
        app.put_back({i: b for i, (a, b) in enumerate(zip(app.rom, r)) if a != b})           # an edit like any other: marked, not saved yet
        messagebox.showinfo('NC Patcher', 'Applied to the file in tab 2 (in memory). Save it with "Save patched file..." '
                            '(or Save edited file in tab 3), then flash it. Learning starts again after the flash.', parent=w)
        w.destroy()
    ttk.Button(top, text='Apply to the file in tab 2', style='Accent.TButton', command=do_apply).pack(anchor='e', pady=6)


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['injl'] = "The ECU learns your injectors' base pulse and dead time from its own fuel trims while you drive, then the app offers the change for your file."


_core.PL.wrap(globals())
