"""
Ignition-cut rev limiter with launch control and flat-foot shift, for LFJ1EE (Mazda MX-5 NC, manual).
Standalone: hooks only factory code, so it works on a stock LFJ1EE ROM.

Cut point (checked by CUTCHK, used by both hooks):
    clutch pressed and speed <  Split speed and Launch RPM > 0            -> Launch RPM
    clutch pressed and speed >= Split speed and Flat Shift RPM > 0
                   and pedal >= Flat Shift pedal %                        -> Flat Shift RPM
    otherwise                                                             -> RPM Fuel Cut table (0xC487C) + Offset
    overheat protection (optional, Overheat Enable > 0): coolant above Start temp lowers the cut point in a straight
    line from the cut point above (at Start temp) to Limited RPM (at Full temp and hotter); never below 3000 rpm.
    Applies to the normal limiter, launch and flat shift alike. Below Start temp nothing changes.
    hysteresis (0.9.57, Hysteresis table, 0 = off): once cutting, the cut point is lowered by Hysteresis rpm until RPM
    falls below it (latch byte FFFFAC58, written by the cut-point routine at 0xFE200)
    cutting = Enable > 0 and RPM > cut point

Hard spark drops (when coil_sched / coil_lit are known):
    DWELL still calls CUTCHK so the latch stays current, but does not shorten shared dwell.
    The shared COP coil hook (build_rotidle, 0xFF400) skips each firing's coil while Enable > 0 and the latch is set.
    Calibrations without coil addresses keep the legacy shared-dwell shortening path.
    (TC spark drops also use that coil hook, or TCSPARK without coil addresses: the share at FFFFAC4E, per spark.)

Timing retard stays on the existing RETARD path (CUTCHK + retard table).

Hooks
    1) Coil dwell 0x50CFA: the factory short-dwell flag test at 0x50D00 becomes a call to DWELL (via literal 0x50DDC).
       DWELL keeps the factory short-dwell path; otherwise calls CUTCHK (updates latch). With COP: always returns
       T=0 / normal dwell map. Without COP: while cutting, T=1 and fr3 = cut dwell (floor 0.2 ms).
    2) Spark-advance sum 0x4DA9C: the load of the factory term FFFF7D68 at 0x4DAE8 becomes a call to RETARD
       (via literal 0x4DCC0), which returns fr1 = [FFFF7D68] - Retard while cutting.

Tables (float, big-endian)
    0xFE180 Enable                         1
    0xFE184 Offset from RPM Fuel Cut, rpm  -300
    0xFE188 Dwell while cutting, ms        0.3  (legacy / no-coil fallback only; ignored when COP skips are used)
    0xFE18C Timing retard while cutting    5 deg
    0xFE190 Flat Shift RPM (0 = off)       0
    0xFE194 Launch RPM (0 = off)           0
    0xFE198 Launch / flat-shift split speed 10 km/h
    0xFE19C Flat shift minimum pedal %      80
    0xFE1A0-0xFE1AC overheat protection (OH_TBL)
    0xFE1B0 Hysteresis, rpm                0    (0..500, capped at 500 in code)
RAM read: RPM FFFF6D5C, speed FFFF6D04, pedal FFFF56C8, clutch switch byte FFFF7100 (1 = pressed),
factory dwell flag FFFF7346 bit 5, spark term FFFF7D68. RAM written: only the hysteresis latch FFFFAC58 (1 byte).
"""
import struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('sh_asm', os.path.join(here, 'sh_asm.py'))
SA = importlib.util.module_from_spec(spec); spec.loader.exec_module(SA)
spec = importlib.util.spec_from_file_location('addrs', os.path.join(here, 'addrs.py'))
AD = importlib.util.module_from_spec(spec); spec.loader.exec_module(AD)
spec = importlib.util.spec_from_file_location('layout', os.path.join(here, 'layout.py'))
LY = importlib.util.module_from_spec(spec); spec.loader.exec_module(LY)


def _load_ri():
    s = importlib.util.spec_from_file_location('build_rotidle', os.path.join(here, 'build_rotidle.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


def coil_available(A=None):
    """Per-cylinder COP hard cuts need coil_sched / coil_lit (LFJ1EE built in)."""
    A = A or AD.LFJ1EE
    if A.get('coil_sched') and A.get('coil_lit'):
        return True
    if 'coil_lit' in A and not A['coil_lit']:      # explicitly none: build the shared-dwell cut
        return False
    return A.get('cal') == 'LFJ1EE'

CODE, CODE_END = LY.IGNCUT
TBL = {'EN': 0xFE180, 'OFS': 0xFE184, 'DW': 0xFE188, 'RET': 0xFE18C, 'FS': 0xFE190, 'LAUNCH': 0xFE194,
       'VSPLIT': 0xFE198, 'FSAPP': 0xFE19C}
TBL_END = 0xFE1A0
# tables read by the cut-point routine at 0xFE200: overheat rev limit and the cut's hysteresis
OH_TBL = {'OHEN': 0xFE1A0, 'OHT1': 0xFE1A4, 'OHT2': 0xFE1A8, 'OHRPM': 0xFE1AC, 'HYST': 0xFE1B0}
OH_DEFAULTS = {'OHEN': 0.0, 'OHT1': 110.0, 'OHT2': 120.0, 'OHRPM': 5000.0, 'HYST': 0.0}
OH_LIMITS = {'OHEN': (0.0, 1.0), 'OHT1': (90.0, 130.0), 'OHT2': (95.0, 140.0), 'OHRPM': (3000.0, 7500.0), 'HYST': (0.0, 500.0)}
OH_CODE, OH_END = LY.IGNCUT_OH
assert TBL['EN'] == LY.IGNCUT_EN and OH_TBL['HYST'] + 4 == LY.IGNCUT_TBL[1]
OH_FLOOR = 3000.0
MAX_HYST = 500.0               # rpm, also enforced in code
RAM_LATCH = LY.IGNCUT_LATCH    # u8: 1 while the cut is on (hysteresis latch). Unused by stock and romdrop code; every
                               # port checks AC50-AC59 for factory references (tools/port.py)
OLD_RETARD = 0xFE0A4          # RETARD address of the version without overheat protection
DEFAULTS = {'EN': 1.0, 'OFS': -300.0, 'DW': 0.3, 'RET': 5.0, 'FS': 0.0, 'LAUNCH': 0.0, 'VSPLIT': 10.0, 'FSAPP': 80.0}
LIMITS = {'DW': (0.2, 3.0), 'RET': (0.0, 15.0), 'OFS': (-1000.0, 0.0), 'FS': (0.0, 7500.0), 'LAUNCH': (0.0, 7500.0),
          'VSPLIT': (2.0, 40.0), 'FSAPP': (20.0, 100.0)}
MIN_DWELL = 0.2

# every calibration-specific address comes from an address set (scripts/addrs.py; LFJ1EE built in)
TC_TBL_EN, TC_RAM_ACT = LY.TC_EN, LY.TC_RAM_ACT
TC_SPARK = LY.TC_SPARK_CODE  # traction control's timing hook (build_tc.SPK): when the spark literal points there, TC calls RETARD
TC_SPARK_AT = 0xFE120          # without coil addresses: TC's share of the sparks, once per spark
TC_TEST_AT, TC_TEST_LEN = 0xFE030, 22   # TC's cut-flag test in CUTCHK (nops with COP), see assemble()
RETARD_AT = LY.RETARD_AT     # fixed RETARD address (TC's timing hook calls it directly)
ROTIDLE_CODE, ROTIDLE_NEXT = LY.COIL_CODE, LY.COIL_NEXT   # legacy v2 rotidle dwell chain (v3+ uses coil_lit instead)


def assemble(A=None, cop=None):
    A = A or AD.LFJ1EE
    if cop is None:
        cop = coil_available(A)
    a = SA.Asm(CODE); W = a.w
    # ---- DWELL (called from the dwell routine instead of the factory flag test)
    a.L('DWELL')
    a.lit('movl', 0, 'P_FLAG'); W(0x6000); W(0xC820); a.br('bt', 'CHECK')     # factory short-dwell flag clear?
    a.lit('movl', 1, 'P_SLDW'); W(0xF318); W(0x000B); W(0x0018)               # factory path: fr3 = its dwell, T=1
    a.labels['TCSPARK'] = TC_SPARK_AT
    a.L('CHECK'); W(0x4F22); a.br('bsr', 'CUTCHK' if cop else 'TCSPARK'); W(0x0009); W(0x4F26)      # (lds.l keeps T)
    # COP: never shorten shared dwell (hard cuts skip coils via the hook + latch). Keep the cut-dwell
    # instructions as the bra delay-slot / dead fall-through so RETARD's address doesn't move (see below).
    if cop:
        a.br('bra', 'OFF')
    else:
        a.br('bf', 'OFF')
    a.lit('movl', 1, 'P_DW'); W(0xF318)                                       # fr3 = cut dwell (legacy / no-coil)
    a.lit('mova', 0, 'C_MIN'); W(0xF208); W(0xF235); a.br('bf', 'OK'); W(0xF32C)   # floor 0.2 ms
    a.L('OK'); W(0x000B); W(0x0018)
    a.L('OFF'); W(0x000B); W(0x0008)
    # ---- CUTCHK: T = cutting.  clobbers r0, r1, fr0, fr3, fr5
    a.L('CUTCHK')
    # TC's spark cuts. With COP they are per-cylinder coil skips (the coil hook reads TC's share), so this slot is
    # 11 nops. Without coil addresses TC cuts through shared dwell while TCSPARK's flag (AC59) is set. Either way the
    # slot is 11 words, so RETARD stays at 0xFE0AE, where older traction control builds call it.
    if cop:
        for _ in range(11): W(0x0009)
    else:
        a.lit('movl', 1, 'P_TCEN'); W(0xF018); W(0xF38D); W(0xF035); a.br('bf', 'NOTC')    # TC Enable > 0
        a.lit('movl', 1, 'P_TCACT'); W(0x6010); W(0x8801); a.br('bf', 'NOTC'); W(0x000B); W(0x0018)   # TC cutting: T = 1
        a.L('NOTC')
    a.L('TCEND')
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF38D); W(0xF035); a.br('bf', 'RET0')      # Enable > 0
    a.lit('movl', 1, 'P_FCUT'); W(0xF318); a.lit('movl', 1, 'P_OFS'); W(0xF518); W(0xF350)   # fr3 = fuel cut + offset
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bf', 'CMP')             # clutch pressed?
    a.lit('movl', 1, 'P_VSS'); W(0xF018); a.lit('movl', 1, 'P_VSPLIT'); W(0xF518)
    W(0xF505); a.br('bf', 'MOVING')                                                    # split > speed -> stationary
    a.lit('movl', 1, 'P_LAUNCH'); W(0xF018); W(0xF58D); W(0xF055); a.br('bf', 'CMP')   # Launch RPM > 0
    W(0xF30C); a.br('bra', 'CMP'); W(0x0009)                                           # cut point = Launch RPM
    a.L('MOVING')
    a.lit('movl', 1, 'P_FS'); W(0xF018); W(0xF58D); W(0xF055); a.br('bf', 'CMP')       # Flat Shift RPM > 0
    a.lit('movl', 1, 'P_APP'); W(0xF018); a.lit('movl', 1, 'P_FSAPP'); W(0xF518)
    W(0xF505); a.br('bt', 'CMP')                                                       # pedal below min -> normal
    a.lit('movl', 1, 'P_FS'); W(0xF318)                                                # cut point = Flat Shift RPM
    a.L('CMP'); W(0x4F22); a.lit('movl', 0, 'P_OHLIM'); W(0x400B); W(0x0009); W(0x4F26)   # overheat cap on fr3
    a.lit('movl', 1, 'P_RPM'); W(0xF018); W(0x000B); W(0xF035)                         # T = rpm > cut point
    a.L('RET0'); W(0x000B); W(0x0008)
    # ---- RETARD (called from the spark-advance sum instead of the term load): fr1 = term - retard while cutting
    a.L('RETARD')
    a.lit('movl', 1, 'P_TERM'); W(0xF118); W(0x4F22); a.br('bsr', 'CUTCHK'); W(0x0009); W(0x4F26)
    a.br('bf', 'DONE'); a.lit('movl', 1, 'P_RET'); W(0xF018); W(0xF100)   # fr1 += retard: the term is a RETARD
    a.L('DONE'); W(0x000B); W(0x0009)
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_FLAG', P(A['dwell_flag'])), ('P_SLDW', P(A['factory_short_dwell'])), ('P_DW', P(TBL['DW'])), ('C_MIN', F(MIN_DWELL)),
            ('P_EN', P(TBL['EN'])), ('P_FCUT', P(A['fuel_cut_rpm'])),
            ('P_OFS', P(TBL['OFS'])), ('P_CLUTCH', P(A['clutch'])), ('P_VSS', P(A['speed'])), ('P_VSPLIT', P(TBL['VSPLIT'])),
            ('P_LAUNCH', P(TBL['LAUNCH'])), ('P_FS', P(TBL['FS'])), ('P_APP', P(A.get('igncut_pedal') or A['pedal_in'])), ('P_FSAPP', P(TBL['FSAPP'])),
            ('P_RPM', P(A['rpm'])), ('P_TERM', P(A['spark_term'])), ('P_RET', P(TBL['RET'])), ('P_OHLIM', P(OH_CODE))]
           + ([] if cop else [('P_TCEN', P(TC_TBL_EN)), ('P_TCACT', P(LY.TC_SPARK_FLAG))]))   # appended: the others keep their place
    code = a.assemble()
    if not cop:
        # TCSPARK, once per spark, in front of CUTCHK: TC's share (AC4E, 0..128 of 256) added up in AC4F, AC59 = 1 when it overflows
        b = SA.Asm(TC_SPARK_AT); W = b.w; b.labels['CUTCHK'] = a.labels['CUTCHK']
        b.lit('movl', 1, 'P_SHARE'); W(0x2F26); W(0x6210); W(0x622C)            # r1 = &AC4E ; push r2 ; r2 = share
        W(0x8411); W(0x600C); W(0x302C); W(0x8011)                              # AC4F += share
        W(0x4019); W(0x801B)                                                    # AC59 = carry
        W(0x62F6); b.br('bra', 'CUTCHK'); W(0x0009)
        b.pool([('P_SHARE', P(LY.TC_PEND))]); more = b.assemble()
        assert CODE + len(code) <= TC_SPARK_AT and TC_SPARK_AT + len(more) <= CODE_END
        code += b'\xFF' * (TC_SPARK_AT - CODE - len(code)) + more
    assert a.labels['DWELL'] == CODE and CODE + len(code) <= CODE_END, hex(CODE + len(code))
    assert (a.labels['CUTCHK'], a.labels['TCEND']) == (TC_TEST_AT, TC_TEST_AT + TC_TEST_LEN), (hex(a.labels['CUTCHK']), hex(a.labels['TCEND']))
    assert a.labels['RETARD'] == RETARD_AT, hex(a.labels['RETARD'])      # fixed: older TC calls it here
    return code + b'\xFF' * (CODE_END - CODE - len(code)), a.labels['DWELL'], a.labels['RETARD']


def assemble_overheat(A=None):
    """OHLIM at 0xFE200: fr3 = cut point in / final cut point out. Changes only r0, r1, fr0, fr5 (fr1, fr2 saved).
    1) overheat cap (only when the port knows the coolant temperature)
    2) hysteresis: while the latch byte is set (the cut was on last time), the cut point is lowered by Hysteresis
       (0..500 rpm; erased / NaN / 0 = none), so once cutting starts it carries on until RPM falls below that lower
       point. The latch is then written: 1 when RPM > the cut point, else 0. The caller compares the same RPM with the
       returned cut point, so its decision and the latch always agree."""
    A = A or AD.LFJ1EE
    a = SA.Asm(OH_CODE); W = a.w
    if A.get('ect') is not None:
        _overheat(a, W)
    a.L('HYST')
    a.lit('movl', 1, 'P_LATCH'); W(0x6010); W(0x2008); a.br('bt', 'HCMP')            # latch clear -> plain cut point
    a.lit('movl', 0, 'P_HYST'); W(0xF508)                                            # fr5 = Hysteresis
    a.lit('mova', 0, 'C_MAXH'); W(0xF008); W(0xF505); a.br('bf', 'H1'); W(0xF50C)    # at most 500 rpm
    a.L('H1'); W(0xF08D); W(0xF505); a.br('bf', 'HCMP')                              # > 0 (NaN, 0, negative: none)
    W(0xF351)                                                                        # cut point -= Hysteresis
    a.L('HCMP')
    a.lit('movl', 0, 'P_ENGRPM'); W(0xF008); W(0xF035); W(0x0029); W(0x2100)         # latch = rpm > cut point
    W(0x000B); W(0x0009)
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    pool = [('P_LATCH', P(RAM_LATCH)), ('P_HYST', P(OH_TBL['HYST'])), ('C_MAXH', F(MAX_HYST)), ('P_ENGRPM', P(A['rpm']))]
    if A.get('ect') is not None:
        pool += [('P_EN', P(OH_TBL['OHEN'])), ('P_ECT', P(A['ect'])), ('P_T1', P(OH_TBL['OHT1'])), ('P_T2', P(OH_TBL['OHT2'])),
                 ('P_RPM', P(OH_TBL['OHRPM'])), ('C_FLOOR_P', P(OH_END - 4))]
    a.pool(pool)
    code = a.assemble()
    assert a.labels.get('OX', OH_CODE) <= a.labels['HYST'] and OH_CODE + len(code) <= OH_END - 4, hex(OH_CODE + len(code))
    return code + b'\xFF' * (OH_END - 4 - OH_CODE - len(code)) + F(OH_FLOOR)


def _overheat(a, W):
    """the overheat cap on fr3 (falls through to the hysteresis at the end)"""
    W(0xFF1B); W(0xFF2B)                                  # push fr1, fr2
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF58D); W(0xF055); a.br('bf', 'OX')       # Overheat Enable > 0
    a.lit('movl', 1, 'P_ECT'); W(0xF518)                  # fr5 = coolant temp
    a.lit('movl', 1, 'P_T1'); W(0xF118); W(0xF515); a.br('bf', 'OX')                 # coolant > Start temp (NaN fails)
    a.lit('movl', 1, 'P_T2'); W(0xF218); W(0xF211); W(0xF511)   # fr2 = Full - Start ; fr5 = coolant - Start
    W(0xF08D); W(0xF205); a.br('bf', 'OFULL')             # Full > Start, else full limit at once
    W(0xF523); W(0xF09D); W(0xF505); a.br('bf', 'OCALC')  # fr5 = fraction (0..1)
    a.L('OFULL'); W(0xF59D)                               # fraction = 1
    a.L('OCALC')
    a.lit('movl', 1, 'P_RPM'); W(0xF118)                  # fr1 = Limited RPM
    a.lit('movl', 1, 'C_FLOOR_P'); W(0xF018); W(0xF015); a.br('bf', 'OL'); W(0xF10C)   # never below 3000
    a.L('OL'); W(0xF23C); W(0xF211); W(0xF252)            # fr2 = (cut - limited) * fraction
    W(0xF03C); W(0xF021)                                  # fr0 = cut - fr2
    W(0xF305); a.br('bf', 'OX'); W(0xF30C)                # cut = min(cut, fr0)   (NaN never lowers it)
    a.L('OX'); W(0xF2F9); W(0xF1F9)                       # pop fr2, fr1 ; on to the hysteresis


def install(rom, table_values=None, keep_tables=True, A=None):
    """Install / update in an LFJ1EE (or ported calibration) image (bytearray). Returns notes."""
    notes = []
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = A or AD.for_rom(rom)
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    AD.assert_not_automatic(rom)
    cop = coil_available(A)
    code, dwell, retard = assemble(A, cop=cop)
    DW_HOOK, DW_ORIG = A['dwell_site'], bytes.fromhex(A['dwell_orig'])
    SP_HOOK, SP_ORIG = A['spark_site'], bytes.fromhex(A['spark_orig'])
    DW_LIT, SP_LIT = AD.dwell_info(A)['dwell_lit'], AD.spark_info(A)['term_lit']
    dw = bytes(rom[DW_HOOK:DW_HOOK + len(DW_ORIG)]); sp = bytes(rom[SP_HOOK:SP_HOOK + 8])
    lits = (struct.unpack_from('>I', rom, DW_LIT)[0], struct.unpack_from('>I', rom, SP_LIT)[0])
    via_tc = lits[1] == TC_SPARK                      # traction control's timing hook sits in front of RETARD: keep it
    via_ri = lits[0] == ROTIDLE_CODE                  # legacy v2 rotidle in front of DWELL: keep it
    if via_tc: lits = (lits[0], retard)
    if via_ri: lits = (dwell, lits[1])                # compare as if the dwell literal still pointed at us
    prev = bytes(rom[CODE:CODE_END])
    ohcode = assemble_overheat(A)
    oh_empty = all(b == 0xFF for b in rom[OH_TBL['OHEN']:OH_END])
    hooks_ours = dw == AD.dwell_hook(A) and sp == AD.spark_hook(A)
    if dw == DW_ORIG and sp == SP_ORIG and lits == (A['factory_short_dwell'], A['spark_term']):
        assert all(b == 0xFF for b in prev) and all(b == 0xFF for b in rom[CODE_END:TBL_END]) and oh_empty, \
            'code area 0xFE000-0xFE2FF is not empty - another patch is using it'
        notes.append('fresh install'); fresh = True
    elif hooks_ours and lits == (dwell, retard) and prev == code:
        notes.append('already installed: tables updated'); fresh = False
    elif hooks_ours and lits == (dwell, OLD_RETARD) and oh_empty:
        notes.append('updated from the version without overheat protection (settings kept)'); fresh = False
    elif hooks_ours:
        # prior standalone igncut with our hooks: refresh in place
        notes.append('updated ignition-cut hard cuts to COP coil skips' if cop else
                     'ignition-cut code refreshed (shared-dwell fallback; no coil addresses)')
        fresh = False
    else:
        raise AssertionError('the dwell / spark-advance hook sites or the code area hold something unexpected '
                             '(a different ignition-cut patch, or a different calibration) - refusing')
    for k, adr in TBL.items():
        cur = struct.unpack_from('>f', rom, adr)[0]
        if table_values and k in table_values:
            v = table_values[k]
        elif keep_tables and not fresh and cur == cur:
            v = cur
        else:
            v = DEFAULTS[k]
        lo, hi = LIMITS.get(k, (-1e9, 1e9)); v = max(lo, min(hi, v))
        rom[adr:adr + 4] = struct.pack('>f', v)
    for k, adr in OH_TBL.items():
        cur = struct.unpack_from('>f', rom, adr)[0]
        if table_values and k in table_values: v = table_values[k]
        elif keep_tables and not fresh and cur == cur: v = cur
        else: v = OH_DEFAULTS[k]
        lo, hi = OH_LIMITS[k]; v = max(lo, min(hi, float(v)))
        rom[adr:adr + 4] = struct.pack('>f', v)
    rom[OH_CODE:OH_END] = ohcode
    rom[CODE:CODE_END] = code
    rom[DW_HOOK:DW_HOOK + len(DW_ORIG)] = AD.dwell_hook(A)
    if via_ri:
        rom[ROTIDLE_NEXT:ROTIDLE_NEXT + 4] = struct.pack('>I', dwell)   # keep rotational idle in front
    else:
        rom[DW_LIT:DW_LIT + 4] = struct.pack('>I', dwell)
    rom[SP_HOOK:SP_HOOK + 8] = AD.spark_hook(A)
    if not via_tc: rom[SP_LIT:SP_LIT + 4] = struct.pack('>I', retard)
    if cop:
        RI = _load_ri()
        notes += RI.ensure_coil_hook(rom, A)
        notes.append('hard spark drops skip COP coils via shared hook (Enable + latch FFFFAC58)')
    else:
        notes.append('no coil_sched/coil_lit: hard cuts still shorten shared dwell')
    return notes


def build(stock_path, outdir, A=None):
    """Patch file (1 MB, 6-byte calibration ID + XOR delta) from a stock ROM of the calibration.

    Cuts by shortening the coil dwell (AD.dwell), as NC Patcher does.
    """
    rom = bytearray(open(stock_path, 'rb').read()); orig = bytes(rom)
    A = AD.dwell(A or AD.for_rom(rom))
    print(install(rom, keep_tables=False, A=A))
    delta = bytearray(a ^ b for a, b in zip(orig, rom)); delta[0:6] = A['cal'].encode()[:6].ljust(6, b' ')
    os.makedirs(outdir, exist_ok=True)
    out = os.path.join(outdir, f"{A['cal'].lower()}_igncut.patch")
    open(out, 'wb').write(delta)
    print(f'changed {sum(1 for a, b in zip(orig, rom) if a != b)} bytes; code {len(assemble(A)[0].rstrip(bytes([0xFF])))} bytes')
    return out


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2])
