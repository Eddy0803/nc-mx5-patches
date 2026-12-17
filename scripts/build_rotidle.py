"""
WITHDRAWN (2026-12-17): rotational idle did not work on the car. NC Patcher no longer offers it and takes it out of every
file it saves (app/core.py, RI_ON). This file stays because its coil hook (assemble_coil, ensure / install of the COP
trampoline) is what the ignition cut and traction control cut sparks with.

Rotational idle for the Mazda MX-5 NC — DSC/TCS off toggles the lope on:

  Press DSC/TCS once so DSC/TCS is off (TCS OFF light on) -> rotational idle ON:
    raise engine-side pedal (more air than a stock 1250 rpm idle) and
    skip charging individual COP coils on a rotating pattern so RPM holds
    near Target RPM (default 1250).
  Press again so DSC/TCS is back on -> rotational idle OFF.

Activation follows the latched TCS-off byte (same capture as overrun sport mode
at FF068-FF06D): (byte & mask) == value means off. That byte is the ECU's view of
the DSC button's latched off/on state after a press, not a hold-while-pressed or
edge-only signal — so we gate on that state directly (no edge-detect latch of our
own). Holding the button also lights TCS OFF and counts as off, same as overrun.

Per-cylinder cuts hook the factory coil-charge scheduler (LFJ1EE: 0x9DD0),
    called once per firing with r4 = cylinder 0..3 (ATU table 0x10CDC). The shared
dwell at 0x50CFA is NOT per-cylinder.

The same coil hook also services (priority order, v7):
  1. ignition-cut hard spark drops: while igncut Enable > 0 and the hysteresis latch
     (FFFFAC58) is set, every firing's coil charge is skipped (full hard cut via COP,
     not shared dwell). One TC pending is drained per such firing so queued TC cuts
     do not burst after the limiter releases.
  2. traction-control spark cuts: TC queues a pending cut (FFFFAC4E); each consumed
     pending skips that cylinder. Same-cylinder as the last cut is deferred so cuts
     keep walking the firing order when firings interleave with other skips.
  3. rotational-idle pattern: engaged + RPM above Target (with anti-chatter hysteresis
     below Target once cutting) skips on the Period/NCut counter.

High-priority skips (igncut / TC) do not write the rotidle "cutting" flag, so stacked
patches do not fight each other's hysteresis state.

Flash: coil 0xFF400-0xFF57F, tables 0xFF580-0xFF5BF, air/gates task 0xFC900-0xFCAFF
(after romdrop's region; FD200-FD3FF is rev-match clutch-slip protection).
RAM: FFFFACE8+. Status: emulator-tested. Not yet tested on a car.
"""
import struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(here, name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


SA, AD, OV, LY = (_load(n) for n in ('sh_asm', 'addrs', 'build_overrun', 'layout'))
Asm = SA.Asm

COIL, COIL_END = LY.COIL
# air + TCS gates: after romdrop (ends ~0xFC843). FD200-FD3FF is rev-match clutch-slip;
# FD0F0-FD1FF is TC torque-limit prototype; FD020 gap is only 0xD0 (too small for this task).
TASK, TASK_END = LY.ROTIDLE_AIR
TBL_START, TBL_END = LY.ROTIDLE_TBL
COIL_NEXT = LY.COIL_NEXT
VER_ADDR, VERSION = 0xFF5AC, 7          # v7: priority + TARGET hyst + same-cyl TC defer; v6: igncut latch
TASK_NEXT, TASK_NEXT2 = 0xFF5B4, 0xFF5B8
CODE, NEXT = COIL, COIL_NEXT
# traction control (build_tc) may sit in front of our air task in the same slot
TC_CODE, TC_NEXT = LY.TC_CODE, LY.TC_NEXT
TC_ENTRY2, TC_NEXT2 = LY.TC_ENTRY2, LY.TC_NEXT2
LEGACY_AIR = (0xFD200, 0xFD400)         # v4 air/gates (clashes with clutch-slip; cleared on upgrade)
LEGACY_AIR_V3 = (0xFD020, 0xFD0F0)

LFJ1EE_COIL_SCHED, LFJ1EE_COIL_LIT, LFJ1EE_COIL_TABLE = 0x9DD0, 0x1A7C0, 0x10CDC

# same TCS-off flash slots as overrun sport mode (one capture serves both)
TCS = OV.TCS

TBL = {
    'EN': 0xFF580,       # 0/1 master enable
    'PERIOD': 0xFF584,   # odd 3..15 firing events per cut cycle
    'NCUT': 0xFF588,     # 1 or 2 cuts per period
    'TARGET': 0xFF58C,   # hold near this rpm (cuts when at/above)
    'MAXRPM': 0xFF590,   # safety ceiling
    'MAXPED': 0xFF594,   # real pedal above this -> off
    'MAXVSS': 0xFF598,   # road speed above this -> off
    'MINECT': 0xFF59C,
    'AIRPED': 0xFF5A4,   # engine-side pedal % while DSC/TCS off (hard-capped)
    'MAXT': 0xFF5B0,     # max seconds engaged (DSC off) before lockout
}
FLOATS = tuple(TBL)
# legacy names kept readable in upgrades
LEGACY_FLOATS = {'MINRPM': 'TARGET', 'DELAY': None}

FIRING_ORDER = (0, 2, 3, 1)          # MZR 1-3-4-2 as 0-based
CALLS_PER_SEC = 180.0
CAP_AIR, CAP_SEC = 12.0, 30.0
# once rotidle pattern-cutting, keep cutting until RPM falls this far below Target (anti-chatter)
TARGET_HYST = 50.0
MIN_RUN_RPM = 600.0     # gate: the engine must be running. With the ignition on and the engine off every other gate
                        # passed, so it engaged at key-on, used up MAXT and stayed locked out after the engine started
                        # (nothing broke a gate at idle): never active on the car (2026-12-14)
DEFAULTS = {
    'EN': 0.0, 'PERIOD': 5.0, 'NCUT': 1.0,
    'TARGET': 1250.0, 'MAXRPM': 2000.0, 'MAXPED': 5.0, 'MAXVSS': 10.0,
    'MINECT': 70.0,
    'AIRPED': 8.0,                   # more air than stock would use at 1250
    'MAXT': 15.0,
}
LIMITS = {
    'EN': (0.0, 1.0), 'PERIOD': (3.0, 15.0), 'NCUT': (1.0, 2.0),
    'TARGET': (800.0, 2000.0), 'MAXRPM': (1000.0, 3000.0),
    'MAXPED': (0.0, 20.0), 'MAXVSS': (0.0, 40.0),
    'MINECT': (40.0, 100.0),
    'AIRPED': (0.0, CAP_AIR), 'MAXT': (1.0, CAP_SEC),
}

# ACE8 counter, ACE9 cutting (rotidle pattern only), ACEA engaged, ACEB lockout,
# ACEC unused, ACEE u16 engage task-calls, ACF0 last cut cyl+1 (0 = none yet)
RAM_STATE = LY.RAM_ROTIDLE[0]
# TC pending cylinder cuts (written by build_tc, consumed here)
RAM_TC_PEND = LY.TC_PEND
# ignition-cut hysteresis latch + Enable (build_igncut): hard COP skips while both active
RAM_IG_LATCH = LY.IGNCUT_LATCH
IG_EN = LY.IGNCUT_EN
ENGAGED = LOCKOUT = 0x5A
COIL_VERS = (3, 4, 5, 6, 7)


def odd_period(v):
    p = max(3, min(15, int(round(float(v)))))
    if p % 2 == 0:
        p += 1
        if p > 15:
            p = 15
    return float(p)


def coil_addrs(A):
    sched = A.get('coil_sched', LFJ1EE_COIL_SCHED if A.get('cal') == 'LFJ1EE' else None)
    lit = A.get('coil_lit', LFJ1EE_COIL_LIT if A.get('cal') == 'LFJ1EE' else None)
    return sched, lit


def air_available(A):
    return bool(A.get('task_literals')) and bool(A.get('pedal_copy')) and bool(A.get('pedal_out'))


def dual(A):
    return bool(A.get('task_literals2')) and bool(A.get('pedal_copy2'))


def assemble_coil(A=None):
    """RICOIL: r4 = cyl 0..3. Priority: igncut latch → TC pending → rotidle pattern."""
    A = A or AD.LFJ1EE
    a = Asm(COIL); W = a.w
    fact, _ = coil_addrs(A)
    assert fact, 'coil_sched address required'

    a.L('RICOIL')
    W(0x4F22); W(0x2F46)                                                   # save PR, cyl
    # ---- 1) igncut hard COP cut (Enable > 0 and hysteresis latch set)
    a.lit('movl', 1, 'P_IGEN'); W(0xF018); W(0xF58D); W(0xF055); a.br('bf', 'TCPEND')
    a.lit('movl', 1, 'P_IGLATCH'); W(0x6010); W(0x2008); a.br('bt', 'TCPEND')
    # drain one TC pending so limiter release does not burst leftover TC cuts
    a.lit('movl', 1, 'P_TCPEND'); W(0x6010); W(0x2008); a.br('bt', 'SKIP_HI')
    W(0x70FF); W(0x2100)
    a.br('bra', 'SKIP_HI'); W(0x0009)

    # ---- 2) TC pending COP cuts (defer same cylinder as last cut → walk FO)
    a.L('TCPEND')
    a.lit('movl', 1, 'P_TCPEND'); W(0x6010); W(0x2008); a.br('bt', 'RI')
    W(0x6303)                                                              # r3 = pending
    a.lit('movl', 2, 'P_STATE')
    W(0x8428); W(0x2008); a.br('bt', 'TCGO')                               # last==0 → none yet
    W(0x70FF); W(0x65F2); W(0x3050); a.br('bt', 'RI')                    # last-1 == cyl → defer
    a.L('TCGO')
    a.lit('movl', 1, 'P_TCPEND'); W(0x6033); W(0x70FF); W(0x2100)          # pending--
    a.br('bra', 'SKIP_HI'); W(0x0009)

    # ---- 3) rotational idle pattern (TARGET anti-chatter hysteresis via ACE9 regime)
    # ACE9 = cut-regime latch: set on SKIP_RI, cleared only when RPM falls through the band
    # (not on pattern non-cut firings — those keep the regime so Target hysteresis works).
    a.L('RI')
    a.lit('movl', 2, 'P_STATE')
    W(0x8422); W(0x8800 | ENGAGED); a.br('bf', 'PASS_CLR')                 # not engaged
    W(0x8423); W(0x8800 | LOCKOUT); a.br('bt', 'PASS_CLR')
    a.lit('movl', 1, 'P_RPM'); W(0xF018); a.lit('movl', 1, 'P_TARGET'); W(0xF518)
    W(0x8421); W(0x8801); a.br('bf', 'RI_THR')                            # regime off: plain Target
    a.lit('mova', 0, 'C_BAND'); W(0xF108); W(0xF511)                       # fr1 = band; fr5 = Target - band
    a.L('RI_THR')
    W(0xF055); a.br('bf', 'PASS_CLR')                                      # RPM <= threshold: leave regime

    a.lit('movl', 1, 'P_PERIOD'); W(0xF018); W(0xF03D); W(0x015A)
    W(0xE003); W(0x3102); a.br('bt', 'P3'); W(0x0009); W(0x6103)
    a.L('P3'); W(0xE000 | 15); W(0x3102); a.br('bf', 'P15'); W(0x0009); W(0x6103)
    a.L('P15'); W(0x6013); W(0xC801); a.br('bf', 'PODD'); W(0x0009)
    W(0x7101); W(0xE000 | 16); W(0x3102); a.br('bf', 'PODD'); W(0x0009)
    W(0xE000 | 15); W(0x6103)
    a.L('PODD')
    W(0x6020); W(0x7001)
    W(0x3012); a.br('bt', 'CWRAP'); W(0x0009)
    a.br('bra', 'CSTORE'); W(0x0009)
    a.L('CWRAP'); W(0xE000)
    a.L('CSTORE'); W(0x2200); W(0x6303)
    a.lit('movl', 1, 'P_NCUT'); W(0xF018); W(0xF03D); W(0x015A)
    W(0xE001); W(0x3102); a.br('bt', 'N1'); W(0x0009); W(0x6103)
    a.L('N1'); W(0xE002); W(0x3102); a.br('bf', 'N2'); W(0x0009); W(0x6103)
    a.L('N2'); W(0x6033); W(0x3013); a.br('bt', 'PASS_KEEP'); W(0x0009)
    a.br('bra', 'SKIP_RI'); W(0x0009)

    a.L('PASS_CLR')
    W(0xE000); W(0x8021)                                                   # regime off
    a.L('PASS_KEEP')
    W(0x64F6); W(0x4F26)
    a.lit('movl', 0, 'P_FACT'); W(0x402B); W(0x0009)

    # rotidle skip: set pattern-cutting flag + record last cyl (cyl+1)
    a.L('SKIP_RI')
    a.lit('movl', 2, 'P_STATE')
    W(0xE001); W(0x8021)
    W(0x64F6); W(0x6043); W(0x7001); W(0x8028)
    W(0x4F26); W(0x000B); W(0x0009)

    # igncut / TC skip: leave rotidle cutting flag alone; still record last cyl
    a.L('SKIP_HI')
    a.lit('movl', 2, 'P_STATE')
    W(0x64F6); W(0x6043); W(0x7001); W(0x8028)
    W(0x4F26); W(0x000B); W(0x0009)

    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([
        ('P_IGEN', P(IG_EN)), ('P_IGLATCH', P(RAM_IG_LATCH)),
        ('P_TCPEND', P(RAM_TC_PEND)), ('P_STATE', P(RAM_STATE)),
        ('P_RPM', P(A['rpm'])), ('P_TARGET', P(TBL['TARGET'])), ('C_BAND', F(TARGET_HYST)),
        ('P_PERIOD', P(TBL['PERIOD'])), ('P_NCUT', P(TBL['NCUT'])), ('P_FACT', P(fact)),
    ])
    code = a.assemble()
    assert a.labels['RICOIL'] == COIL and COIL + len(code) <= COIL_END, hex(COIL + len(code))
    return code + b'\xFF' * (COIL_END - COIL - len(code))


def assemble_task(A=None):
    """DSC/TCS-off gates + air bump. Sets engaged while latched TCS-off; MAXT lockout + CAP_AIR."""
    A = A or AD.LFJ1EE
    a = Asm(TASK); W = a.w
    ect = A.get('ect')
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)

    a.L('RITASK')
    W(0x4F22)
    a.lit('movl', 1, 'P_TN'); W(0x6112); W(0x410B); W(0x0009)
    a.br('bra', 'GATE'); W(0x0009)

    a.L('RITASK2')
    W(0x4F22)
    a.lit('movl', 1, 'P_TN2'); W(0x6112); W(0x410B); W(0x0009)

    a.L('GATE')
    a.lit('movl', 2, 'P_STATE')
    W(0x8423); W(0x8800 | LOCKOUT); a.br('bf', 'NLOCK')
    a.br('bsr', 'GATES'); W(0x0009)
    a.br('bf', 'LOFF')
    a.br('bra', 'AIR'); W(0x0009)
    a.L('LOFF'); W(0xE000); W(0x8023); W(0x8022); W(0x8123)          # a gate broke: re-armed, timer from 0
    a.br('bra', 'DONE'); W(0x0009)
    a.L('NLOCK')
    a.br('bsr', 'GATES'); W(0x0009)
    a.br('bf', 'OFF')
    W(0xE000 | ENGAGED); W(0x8022)

    a.L('AIR')
    W(0x8422); W(0x8800 | ENGAGED); a.br('bf', 'DONE')
    W(0x8423); W(0x8800 | LOCKOUT); a.br('bt', 'DONE')
    a.lit('movl', 1, 'P_MAXT'); W(0xF018)
    a.lit('mova', 0, 'C_CPS'); W(0xF508); W(0xF052)
    a.lit('mova', 0, 'C_CAPSEC'); W(0xF508); W(0xF055); a.br('bf', 'T1'); W(0xF05C)
    a.L('T1'); W(0xF03D); W(0x015A)
    W(0x8523); W(0x7001); W(0x8123)
    W(0x3012); a.br('bf', 'T2'); W(0x0009)
    W(0xE000); W(0x8022)
    W(0xE000 | LOCKOUT); W(0x8023)
    a.br('bra', 'DONE'); W(0x0009)
    a.L('T2')
    a.lit('movl', 1, 'P_AIR'); W(0xF018); W(0xF38D); W(0xF035); a.br('bf', 'DONE')
    a.lit('mova', 0, 'C_CAPAIR'); W(0xF508); W(0xF055); a.br('bf', 'A1'); W(0xF05C)
    a.L('A1'); W(0xF30C)
    a.lit('movl', 1, 'P_POUT'); W(0xF018); W(0xF305); a.br('bf', 'DONE')
    a.lit('movl', 1, 'P_POUT'); W(0xF13A)
    a.br('bra', 'DONE'); W(0x0009)

    a.L('OFF')
    W(0xE000); W(0x2200); W(0x8021); W(0x8022); W(0x8123)
    a.L('DONE')
    W(0x4F26); W(0x000B); W(0x0009)

    a.L('GATES')
    a.lit('movl', 1, 'P_RPM'); W(0xF018); a.lit('mova', 0, 'C_MINRUN'); W(0xF508)
    W(0xF505); a.br('bt', 'GBAD')                                          # engine not running (MIN > rpm)
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF38D); W(0xF035); a.br('bf', 'GBAD')
    a.lit('movl', 1, 'P_TCSA'); W(0x6112)
    a.lit('movl', 3, 'P_HIMASK'); W(0x6013); W(0x2039); W(0x3030); a.br('bf', 'GBAD')
    a.lit('movl', 3, 'P_RAMEND'); W(0x3132); a.br('bt', 'GBAD')
    W(0x6010)
    a.lit('movl', 1, 'P_TCSM'); W(0x6310); W(0x633C); W(0x2039)
    a.lit('movl', 1, 'P_TCSV'); W(0x6310); W(0x633C); W(0x3030); a.br('bf', 'GBAD')
    a.lit('movl', 1, 'P_PED'); W(0xF018); a.lit('movl', 1, 'P_MAXPED'); W(0xF518)
    W(0xF055); a.br('bt', 'GBAD')
    a.lit('movl', 1, 'P_VSS'); W(0xF018); a.lit('movl', 1, 'P_MAXVSS'); W(0xF518)
    W(0xF055); a.br('bt', 'GBAD')
    a.lit('movl', 1, 'P_BRAKE'); W(0x6010); W(0x8801); a.br('bt', 'GBAD')
    a.lit('movl', 1, 'P_RPM'); W(0xF018); a.lit('movl', 1, 'P_MAXRPM'); W(0xF518)
    W(0xF055); a.br('bt', 'GBAD')
    if ect is not None:
        a.lit('movl', 1, 'P_ECT'); W(0xF018); a.lit('movl', 1, 'P_MINECT'); W(0xF518)
        W(0xF055); a.br('bf', 'GBAD')
    W(0x000B); W(0x0018)
    a.L('GBAD'); W(0x000B); W(0x0008)

    pool = [
        ('P_TN', P(TASK_NEXT)), ('P_TN2', P(TASK_NEXT2)), ('P_STATE', P(RAM_STATE)),
        ('P_EN', P(TBL['EN'])),
        ('P_TCSA', P(TCS['TCSA'])), ('P_HIMASK', P(0xFFFF0000)), ('P_RAMEND', P(0xFFFFC000)),
        ('P_TCSM', P(TCS['TCSM'])), ('P_TCSV', P(TCS['TCSV'])),
        ('P_PED', P(A.get('igncut_pedal') or A['pedal_in'])), ('P_MAXPED', P(TBL['MAXPED'])),
        ('P_VSS', P(A['speed'])), ('P_MAXVSS', P(TBL['MAXVSS'])),
        ('P_BRAKE', P(A['brake'])), ('P_RPM', P(A['rpm'])), ('P_MAXRPM', P(TBL['MAXRPM'])),
        ('P_MAXT', P(TBL['MAXT'])), ('C_CPS', F(CALLS_PER_SEC)),
        ('C_CAPSEC', F(CAP_SEC * CALLS_PER_SEC)),
        ('P_AIR', P(TBL['AIRPED'])), ('C_CAPAIR', F(CAP_AIR)), ('P_POUT', P(A['pedal_out'])),
    ]
    pool += [('C_MINRUN', F(MIN_RUN_RPM))]               # appended: the other literals keep their place
    if ect is not None:
        pool += [('P_ECT', P(ect)), ('P_MINECT', P(TBL['MINECT']))]
    a.pool(pool)
    code = a.assemble()
    assert a.labels['RITASK'] == TASK and TASK + len(code) <= TASK_END, hex(TASK + len(code))
    return code + b'\xFF' * (TASK_END - TASK - len(code)), a.labels['RITASK'], a.labels.get('RITASK2', TASK)


def installed(rom):
    """User rotational idle is installed (tables written). TC/igncut coil-only trampoline leaves tables erased."""
    return (rom[VER_ADDR] in COIL_VERS and not all(b == 0xFF for b in rom[COIL:COIL + 4])
            and not all(b == 0xFF for b in rom[TBL['EN']:TBL['EN'] + 4]))


def coil_hook_present(rom):
    """coil trampoline installed (rotidle v3+ or TC/igncut-ensured), even if EN=0."""
    return rom[VER_ADDR] in COIL_VERS and not all(b == 0xFF for b in rom[COIL:COIL + 4])


def _legacy_air_code(rom, start):
    """True if start looks like our air-task prologue (sts.l PR), not clutch-slip float tables."""
    return rom[start:start + 2] == b'\x4F\x22'


def read_tables(rom):
    return {k: struct.unpack_from('>f', rom, a)[0] for k, a in TBL.items()}


def write_tables(rom, vals):
    for k, adr in TBL.items():
        v = max(LIMITS[k][0], min(LIMITS[k][1], float(vals[k])))
        if k == 'PERIOD':
            v = odd_period(v)
        if k == 'AIRPED':
            v = min(v, CAP_AIR)
        if k == 'MAXT':
            v = min(v, CAP_SEC)
        rom[adr:adr + 4] = struct.pack('>f', v)
    period = struct.unpack_from('>f', rom, TBL['PERIOD'])[0]
    ncut = struct.unpack_from('>f', rom, TBL['NCUT'])[0]
    if ncut >= period:
        rom[TBL['NCUT']:TBL['NCUT'] + 4] = struct.pack('>f', max(1.0, period - 1.0))


def ensure_coil_hook(rom, A=None):
    """Install / refresh the COP coil trampoline only (TC + igncut hard cuts need it).

    Does not take the pedal-copy task slot — that belongs to TC / rev-match / a full
    rotational-idle install. Tables stay at defaults with Enable 0 if freshly created.
    Soft-fails when coil_sched / coil_lit are unknown (nine manuals): callers keep the
    shared-dwell fallback instead of crashing install or port.py.
    """
    A = A or AD.for_rom(rom)
    fact, coil_lit = coil_addrs(A)
    if not (fact and coil_lit):
        return ['no coil_sched/coil_lit: COP hook not installed (shared-dwell fallback)']
    cur = struct.unpack_from('>I', rom, coil_lit)[0]
    if coil_hook_present(rom) and cur == COIL:
        nxt = struct.unpack_from('>I', rom, COIL_NEXT)[0]
        rom[COIL:COIL_END] = assemble_coil(A)
        rom[COIL_NEXT:COIL_NEXT + 4] = struct.pack('>I', nxt)
        rom[VER_ADDR] = VERSION
        return ['COP coil hook refreshed (igncut → TC → rotidle priority)']
    assert cur == fact, f'coil-scheduler literal is 0x{cur:05X}, not factory 0x{fact:05X}'
    assert all(b == 0xFF for b in rom[COIL:TBL_END]), '0xFF400-0xFF5BF not empty'
    # coil code only — leave tables erased so installed() stays false until a full rotidle install
    rom[COIL:COIL_END] = assemble_coil(A)
    rom[COIL_NEXT:COIL_NEXT + 4] = struct.pack('>I', fact)
    rom[VER_ADDR] = VERSION
    rom[coil_lit:coil_lit + 4] = struct.pack('>I', COIL)
    # leave TASK / task literals alone — air bump comes from a full rotidle install
    return ['COP coil hook installed for igncut/TC cuts (air task not hooked)']


def install(rom, table_values=None, keep_tables=True, A=None):
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = A or AD.for_rom(rom)
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    AD.assert_not_automatic(rom)
    fact, coil_lit = coil_addrs(A)
    assert fact and coil_lit, 'rotational idle needs coil_sched / coil_lit'

    prior = rom[VER_ADDR]
    cur = struct.unpack_from('>I', rom, coil_lit)[0]
    had = cur == COIL or prior in (2,) + COIL_VERS
    if cur == COIL:
        nxt = struct.unpack_from('>I', rom, COIL_NEXT)[0]
        assert nxt == fact or prior in COIL_VERS, f'COIL_NEXT 0x{nxt:05X} != factory 0x{fact:05X}'
        notes = ['rotational idle already installed: code refreshed, settings kept']
        had = True
    elif prior == 2:
        dw_lit = AD.dwell_info(A)['dwell_lit']
        if struct.unpack_from('>I', rom, dw_lit)[0] == COIL:
            rom[dw_lit:dw_lit + 4] = rom[COIL_NEXT:COIL_NEXT + 4]
        rom[COIL:TBL_END] = b'\xFF' * (TBL_END - COIL)
        notes = [f'upgraded rotational idle to DSC/TCS-off COP hook (v{VERSION})']
        nxt = fact
        had = False
    else:
        assert cur == fact, f'coil-scheduler literal is 0x{cur:05X}, not factory 0x{fact:05X}'
        assert all(b == 0xFF for b in rom[COIL:TBL_END]), '0xFF400-0xFF5BF not empty'
        nxt = fact
        notes = ['rotational idle installed (DSC/TCS off = on; COP rotating cuts)']
        had = False

    want_air = air_available(A)
    task_nxt = task_nxt2 = None
    via_tc = False
    # v4 air lived at FD200 (same block as rev-match clutch-slip); recognise its entry points
    legacy_v4_entry, legacy_v4_entry2 = LEGACY_AIR[0], LEGACY_AIR[0] + 0xE
    if want_air:
        if not had:
            assert all(b == 0xFF for b in rom[TASK:TASK_END]) or prior in COIL_VERS, \
                f'air-task area 0x{TASK:05X} not empty'
        # clear superseded air slots so they cannot run twice (never wipe clutch-slip floats at FD200)
        if prior == 3 and not all(b == 0xFF for b in rom[LEGACY_AIR_V3[0]:LEGACY_AIR_V3[1]]):
            rom[LEGACY_AIR_V3[0]:LEGACY_AIR_V3[1]] = b'\xFF' * (LEGACY_AIR_V3[1] - LEGACY_AIR_V3[0])
            notes.append('cleared legacy air task at 0xFD020')
        if prior == 4 and _legacy_air_code(rom, LEGACY_AIR[0]):
            rom[LEGACY_AIR[0]:LEGACY_AIR[1]] = b'\xFF' * (LEGACY_AIR[1] - LEGACY_AIR[0])
            notes.append('moved air task off 0xFD200 (clutch-slip region) to 0xFC900')
        hooks = list(A['task_literals'])
        targets = {struct.unpack_from('>I', rom, lit)[0] for lit in hooks}
        assert len(targets) == 1, 'task literals disagree'
        tcur = targets.pop()
        _, entry, entry2 = assemble_task(A)
        our_entries = (entry, legacy_v4_entry)
        via_tc = tcur == TC_CODE
        if via_tc:
            # TC already owns the slot: we go into its NEXT (what it called before)
            prev = struct.unpack_from('>I', rom, TC_NEXT)[0]
            task_nxt = struct.unpack_from('>I', rom, TASK_NEXT)[0] if prev in our_entries else prev
        elif had and tcur in our_entries:
            task_nxt = struct.unpack_from('>I', rom, TASK_NEXT)[0]
        else:
            task_nxt = tcur
        if dual(A):
            t2 = {struct.unpack_from('>I', rom, lit)[0] for lit in A['task_literals2']}
            assert len(t2) == 1
            t2 = t2.pop()
            assert (t2 == TC_ENTRY2) == via_tc, 'TC is only in one of the two task lists'
            our2 = (entry2, legacy_v4_entry2)
            if via_tc:
                prev2 = struct.unpack_from('>I', rom, TC_NEXT2)[0]
                task_nxt2 = struct.unpack_from('>I', rom, TASK_NEXT2)[0] if prev2 in our2 else prev2
            else:
                task_nxt2 = struct.unpack_from('>I', rom, TASK_NEXT2)[0] if (had and t2 in our2) else t2
        notes.append('air bump on while DSC/TCS off' + (' (under TC)' if via_tc else ''))
    else:
        notes.append('air bump unavailable — spark cuts only')

    vals = dict(DEFAULTS)
    if had and keep_tables:
        try:
            cur_t = read_tables(rom)
            for k in FLOATS:
                v = cur_t.get(k, float('nan'))
                if v == v and LIMITS[k][0] <= v <= LIMITS[k][1]:
                    vals[k] = v
            # v3 MINRPM -> TARGET
            if prior == 3:
                old = struct.unpack_from('>f', rom, TBL['TARGET'])[0]
                if old == old and 800 <= old <= 2000:
                    vals['TARGET'] = old
        except Exception:
            pass
        if prior in (3, 4):
            for k in ('TARGET', 'AIRPED', 'MAXT'):
                if k not in (table_values or {}):
                    vals[k] = DEFAULTS[k]
            notes.append('v5+ defaults applied where settings changed (TARGET 1250, DSC/TCS off)')
        elif prior in COIL_VERS and prior != VERSION:
            notes.append(f'coil hook upgraded to v{VERSION} (priority + TARGET hysteresis)')
    vals.update({k: v for k, v in (table_values or {}).items() if k in FLOATS})
    # map legacy CLI names
    if table_values:
        if 'MINRPM' in table_values and 'TARGET' not in table_values:
            vals['TARGET'] = float(table_values['MINRPM'])
    write_tables(rom, vals)

    if cur == COIL:
        nxt = struct.unpack_from('>I', rom, COIL_NEXT)[0]
    rom[COIL:COIL_END] = assemble_coil(A)
    rom[COIL_NEXT:COIL_NEXT + 4] = struct.pack('>I', nxt)
    rom[VER_ADDR] = VERSION
    rom[coil_lit:coil_lit + 4] = struct.pack('>I', COIL)

    if want_air:
        task, entry, entry2 = assemble_task(A)
        rom[TASK:TASK_END] = task
        rom[TASK_NEXT:TASK_NEXT + 4] = struct.pack('>I', task_nxt)
        if via_tc:
            rom[TC_NEXT:TC_NEXT + 4] = struct.pack('>I', entry)
        else:
            for lit in A['task_literals']:
                rom[lit:lit + 4] = struct.pack('>I', entry)
        if dual(A):
            rom[TASK_NEXT2:TASK_NEXT2 + 4] = struct.pack('>I', task_nxt2)
            if via_tc:
                rom[TC_NEXT2:TC_NEXT2 + 4] = struct.pack('>I', entry2)
            else:
                for lit in A['task_literals2']:
                    rom[lit:lit + 4] = struct.pack('>I', entry2)
        else:
            rom[TASK_NEXT2:TASK_NEXT2 + 4] = b'\xFF\xFF\xFF\xFF'
    else:
        rom[TASK:TASK_END] = b'\xFF' * (TASK_END - TASK)
        rom[TASK_NEXT:TASK_NEXT2 + 4] = b'\xFF' * 8

    # shared TCS-off capture slots (same as overrun sport mode): prefer values from the installer,
    # else keep a valid address already in the ROM, else the empty defaults
    tv = table_values or {}
    cur_tcs = {'TCSA': struct.unpack_from('>I', rom, TCS['TCSA'])[0], 'TCSM': rom[TCS['TCSM']], 'TCSV': rom[TCS['TCSV']]}
    valid_tcs = (cur_tcs['TCSA'] >> 16) == 0xFFFF and cur_tcs['TCSA'] != 0xFFFFFFFF
    for k in TCS:
        if k in tv:
            v = int(tv[k])
        elif valid_tcs:
            v = cur_tcs[k]
        else:
            v = OV.TCS_DEFAULTS[k]
        if k == 'TCSA':
            rom[TCS[k]:TCS[k] + 4] = struct.pack('>I', v & 0xFFFFFFFF)
        else:
            rom[TCS[k]] = v & 0xFF
    notes.append('uses overrun TCS byte (FF068-FF06D); set it in NC Patcher tab 1')
    return notes


def remove(rom, A=None):
    A = A or AD.for_rom(rom)
    fact, coil_lit = coil_addrs(A)
    if not coil_lit:
        return False
    cur = struct.unpack_from('>I', rom, coil_lit)[0]
    if struct.unpack_from('>I', rom, AD.dwell_info(A)['dwell_lit'])[0] == COIL and rom[VER_ADDR] == 2:
        rom[AD.dwell_info(A)['dwell_lit']:AD.dwell_info(A)['dwell_lit'] + 4] = rom[COIL_NEXT:COIL_NEXT + 4]
    if cur != COIL and rom[VER_ADDR] not in (2,) + COIL_VERS:
        return False
    tc_here = bool(A.get('task_literals')) and struct.unpack_from('>I', rom, A['task_literals'][0])[0] == TC_CODE
    # igncut may have ensured the coil trampoline without rotidle tables — leave it if present with no air task
    ig_needs_coil = False
    try:
        ig_needs_coil = bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A)
    except Exception:
        pass
    legacy_v4_entry, legacy_v4_entry2 = LEGACY_AIR[0], LEGACY_AIR[0] + 0xE
    if air_available(A):
        _, entry, entry2 = assemble_task(A)
        our_entries = (entry, legacy_v4_entry)
        our2 = (entry2, legacy_v4_entry2)
        tcur = struct.unpack_from('>I', rom, A['task_literals'][0])[0]
        if tcur in our_entries:
            nxt = struct.unpack_from('>I', rom, TASK_NEXT)[0]
            for lit in A['task_literals']:
                rom[lit:lit + 4] = struct.pack('>I', nxt)
            if dual(A) and struct.unpack_from('>I', rom, A['task_literals2'][0])[0] in our2:
                nxt2 = struct.unpack_from('>I', rom, TASK_NEXT2)[0]
                for lit in A['task_literals2']:
                    rom[lit:lit + 4] = struct.pack('>I', nxt2)
        elif tcur == TC_CODE and struct.unpack_from('>I', rom, TC_NEXT)[0] in our_entries:
            # TC sits in front: put whatever we called back into its NEXT
            rom[TC_NEXT:TC_NEXT + 4] = struct.pack('>I', struct.unpack_from('>I', rom, TASK_NEXT)[0])
            if dual(A) and struct.unpack_from('>I', rom, TC_NEXT2)[0] in our2:
                rom[TC_NEXT2:TC_NEXT2 + 4] = struct.pack('>I', struct.unpack_from('>I', rom, TASK_NEXT2)[0])
    rom[TASK:TASK_END] = b'\xFF' * (TASK_END - TASK)
    if _legacy_air_code(rom, LEGACY_AIR[0]):
        rom[LEGACY_AIR[0]:LEGACY_AIR[1]] = b'\xFF' * (LEGACY_AIR[1] - LEGACY_AIR[0])
    if tc_here or ig_needs_coil:
        # TC / igncut still need the COP trampoline for spark cuts — leave it, Enable off
        write_tables(rom, dict(DEFAULTS))
        rom[VER_ADDR] = VERSION
        return True
    if cur == COIL:
        rom[coil_lit:coil_lit + 4] = struct.pack('>I', struct.unpack_from('>I', rom, COIL_NEXT)[0])
    rom[COIL:TBL_END] = b'\xFF' * (TBL_END - COIL)
    return True


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(
            'usage: python build_rotidle.py <rom.bin> [EN=1 TARGET=1250 AIRPED=8 ...] | remove\n'
            'Press DSC/TCS once (TCS off) to engage; press again (TCS on) to stop.\n'
            'Needs the latched TCS-off byte (same as overrun sport mode).\n'
            'TARGET = hold rpm; AIRPED = extra air (hard cap 12%). Cuts rotate across COP cylinders.'
        )
    src = sys.argv[1]
    rom = bytearray(open(src, 'rb').read())
    A = AD.for_rom(rom)
    args = sys.argv[2:]
    if args == ['remove']:
        if not remove(rom, A):
            sys.exit('rotational idle is not installed')
        out = os.path.splitext(src)[0] + ' - no rotidle.bin'
        open(out, 'wb').write(rom)
        print(f'removed rotational idle\nwrote {out}')
    else:
        vals = {}
        for a in args:
            k, _, v = a.partition('=')
            if k == 'MINRPM':
                k = 'TARGET'
            if k not in FLOATS:
                sys.exit(f'unknown setting {k}; choose from {", ".join(FLOATS)}')
            vals[k] = float(v)
        notes = install(rom, vals or None, A=A)
        out = os.path.splitext(src)[0] + ' - rotidle.bin'
        open(out, 'wb').write(rom)
        print('\n'.join(notes) + f'\nwrote {out}')
        t = read_tables(rom)
        print(f"enable {t['EN']:g}, target {t['TARGET']:g} rpm, period {t['PERIOD']:g}, "
              f"air {t['AIRPED']:g}%, max time {t['MAXT']:g}s")
