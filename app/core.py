"""Glue between the GUI and the patch code in scripts/ and tools/ (works from source and from the packaged .exe)."""
import importlib.util, json, os, re, struct, sys

BASE = getattr(sys, '_MEIPASS', None) or os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
DATA = os.path.join(os.environ.get('APPDATA', os.path.expanduser('~')), 'NCPatcher')
PORTS = os.path.join(DATA, 'ports')
os.makedirs(PORTS, exist_ok=True)
os.environ['NC_PORTS_DIR'] = PORTS          # ported calibrations live here; scripts/addrs.py picks them up


_LOADED = {}


def _load(rel, name):
    """a module from scripts/, tools/ or tests/ by its file: one shared copy, whoever asks (the patch modules use this too)"""
    m = _LOADED.get(rel)
    if m is None:
        s = importlib.util.spec_from_file_location(name, os.path.join(BASE, rel))
        m = importlib.util.module_from_spec(s); s.loader.exec_module(m); _LOADED[rel] = m
    return m


AD = _load('scripts/addrs.py', 'addrs')
PL = _load('scripts/placing.py', 'placing'); PL.AD = AD; AD.placing = PL
IG = _load('scripts/build_igncut.py', 'build_igncut')
RV = _load('scripts/build_revmatch.py', 'build_revmatch')
OV = _load('scripts/build_overrun.py', 'build_overrun')
TC = _load('scripts/build_tc.py', 'build_tc')
RI = _load('scripts/build_rotidle.py', 'build_rotidle')
OB = _load('scripts/build_obdpid.py', 'build_obdpid')
PORT = _load('tools/port.py', 'port')
DEFS = _load('tools/add_definitions.py', 'add_definitions')
CODE_RV = RV.CODE

TC_ON = True          # traction control is offered; False: only removing it from a file is


def read_rom(path):
    b = open(path, 'rb').read()
    if len(b) != 0x100000:
        raise ValueError(f'{os.path.basename(path)} is {len(b)} bytes - an NC ECU file is exactly 1 MB (1,048,576 bytes)')
    return bytearray(b)


def backup(path):
    """before saving over a file: copy the old one into a 'backups' folder beside it, named with the date and time so
    no earlier backup is lost. -> the backup's path, or None if there was no file"""
    if not os.path.exists(path): return None
    import shutil, time
    folder = os.path.join(os.path.dirname(os.path.abspath(path)), 'backups')
    os.makedirs(folder, exist_ok=True)
    stem, when = os.path.basename(path), time.strftime('%Y-%m-%d %H%M%S')
    b, n = os.path.join(folder, f'{stem}.{when}.bak'), 2
    while os.path.exists(b):
        b = os.path.join(folder, f'{stem}.{when}-{n}.bak'); n += 1
    shutil.copyfile(path, b)
    return b


def keep_awake():
    """while this thread runs, the PC doesn't go to sleep by itself (Windows)"""
    try: __import__('ctypes').windll.kernel32.SetThreadExecutionState(0x80000001)          # continuous, system required
    except AttributeError: pass


def save_rom(path, rom):
    """rom into path, never half a file; the one that was there goes into backups. -> the backup's path or None"""
    b = backup(path); tmp = path + '.tmp'
    try:
        with open(tmp, 'wb') as f: f.write(rom); f.flush(); os.fsync(f.fileno())
        os.replace(tmp, path)
    except OSError:
        if os.path.exists(tmp): os.remove(tmp)
        raise
    return b


def right_coolant(rom, A):
    """A with the coolant temperature's address as this file's own dash gauge code has it. Ports made up to 2.2.1 hold
    another value there (0x7C above it), so nothing that waits for a warm engine ever ran."""
    if not A.get('ect'): return A
    real = AD.find_coolant(rom)
    return A if real in (None, A['ect']) else dict(A, ect=real)


def guess_cal(rom):
    """calibration ID: one the app knows, else the LFJ1EE-style pair (same ID at X and X+0x46), else any ID-like string"""
    for A in AD.known():
        if AD.is_cal(rom, A): return A['cal'], right_coolant(rom, A)
    ids = {}
    for m in re.finditer(rb'L[A-Z0-9]{5}', bytes(rom[0xA0000:0xE0000])):
        ids.setdefault(m.group(0), []).append(0xA0000 + m.start())
    for k, offs in ids.items():
        if any(o + 0x46 in offs for o in offs): return k.decode(), None
    return (next(iter(ids)).decode() if ids else None), None


def slot_target(rom, A):
    """what the pedal-copy task slot runs under traction control and rotational idle's air task (rev-match or the factory
    copy): the slot runs [TC ->] [air task ->] that"""
    t = TC.next_target(rom, A)
    if RI.air_available(A) and t == RI.assemble_task(A)[1]:
        t = struct.unpack_from('>I', rom, RI.TASK_NEXT)[0]
    return t


# Rotational idle is withdrawn: every save takes it out of a file that still has it.
# scripts/build_rotidle.py stays: the per-cylinder coil hook in it is what the ignition cut and traction control cut with.
RI_ON = False


# The overrun crackle is withdrawn (drive control's Ford burble replaces it): every save takes it out.
# scripts/build_overrun.py stays: drive control, flames and the heat guard use its addresses, spark-sum hook and RAM block.
OV_ON = False


def withdraw_overrun(rom, A):
    """take the old overrun crackle out of a file that has it. -> True if it was there"""
    import patchrm
    return patchrm.remove_overrun(rom, A)


def withdraw_rotidle(rom, A):
    """take rotational idle out, keeping the coil hook if the ignition cut / TC needs it. -> True if it was there"""
    if not RI.installed(rom) or not RI.remove(rom, A): return False
    if RI.installed(rom):                                # the hook stayed: keep only its chain pointer and version
        keep = set(range(RI.COIL_NEXT, RI.COIL_NEXT + 4)) | {RI.VER_ADDR}
        for x in range(RI.TBL_START, RI.TBL_END):
            if x not in keep: rom[x] = 0xFF
    return True


def state(rom, A):
    """which patches are installed and their current settings"""
    st = {'igncut': False, 'revmatch': False, 'overrun': False, 'tc': False, 'rotidle': False,
          'ig': {}, 'rv': {}, 'ov': {}, 'tcv': {}, 'ri': {}, 'obdpid': OB.installed(rom)}
    try:
        if bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A):
            st['igncut'] = True
            st['ig'] = {k: struct.unpack_from('>f', rom, a)[0] for k, a in IG.TBL.items()}
            st['ig']['HYST'] = struct.unpack_from('>f', rom, IG.OH_TBL['HYST'])[0]    # NaN in older versions
    except (AssertionError, KeyError):
        pass
    if RI.installed(rom):
        st['rotidle'] = True
        st['ri'] = RI.read_tables(rom)
    if A.get('task_literals') and TC.installed(rom, A):
        st['tc'] = True
        st['tcv'] = TC.read_tables(rom)
    if A.get('task_literals') and slot_target(rom, A) == CODE_RV:          # directly, or under TC / rotational idle's air task
        st['revmatch'] = True
        st['rv'] = {k: struct.unpack_from('>f', rom, RV.TBL[k])[0] for k in RV.FLOATS}
        st['rv']['BRK'] = struct.unpack_from('>I', rom, RV.TBL['BRK'])[0]
        st['rv'].update({k: struct.unpack_from('>H', rom, RV.TBL[k])[0] for k in RV.WORDS})   # 0xFFFF = not in that version
        st['rv'].update(RV.read_clutchslip(rom))   # clutch-slip tables (NaN = not there yet)
    if A.get('dfco_lit') and struct.unpack_from('>I', rom, A['dfco_lit'])[0] == OV.CODE:
        st['overrun'] = True
        st['ov'] = {k: struct.unpack_from('>f', rom, a)[0] for k, a in OV.TBL.items()}
        st['ov'].update({k: [struct.unpack_from('>f', rom, a + 4 * i)[0] for i in range(4)] for k, a in OV.ARR.items()})
        st['ov'].update({'TCSA': struct.unpack_from('>I', rom, OV.TCS['TCSA'])[0], 'TCSM': rom[OV.TCS['TCSM']],
                         'TCSV': rom[OV.TCS['TCSV']]})
    return st


def overrun_available(A):
    return OV.available(A)


def rev_available(A):
    return bool(A.get('task_literals')) and bool(A.get('pedal_copy')) and bool(A.get('crosscheck_lit'))


# Clutch-slip protection is dropped: every save switches it off (its code stays, inert). CS_ON = True offers it again.
CS_ON = False


# Rev-match's own blip, upshift hold and anti-stall are replaced by the shift controller (app/shiftctl.py); rev-match is
# only its base, offered only where the shift controller can go in with it. REV_ALONE = True brings the old ones back.
REV_ALONE = False


def rev_offered(A):
    """rev-match can be in a file: its addresses are known and (REV_ALONE off) the shift controller can go with it"""
    if not rev_available(A): return False
    if REV_ALONE: return True
    try:
        import shiftctl
    except ImportError:
        return False
    return bool(shiftctl.supported(A))


IG_CODE_SIG = 0xB0          # the first 0xB0 bytes of the ignition-cut code are instructions only (same for every calibration)


def is_this_igncut(rom, A):
    """the ROM's ignition-cut code is this standalone patch (perhaps built with other addresses). The COP and no-coil
    builds differ in one branch and in TC's cut-flag test (nops with COP; 0.9.66-0.9.67 used nops for both)."""
    def masked(b):
        b = bytearray(b[:IG_CODE_SIG]); o = IG.TC_TEST_AT - IG.CODE
        b[o:o + IG.TC_TEST_LEN] = bytes(IG.TC_TEST_LEN); return bytes(b)
    cur = masked(rom[IG.CODE:IG.CODE + IG_CODE_SIG])
    return any(cur == masked(IG.assemble(A, cop=cop)[0]) for cop in (True, False))


def remove_igncut(rom, A):
    """put the factory code back (only for this standalone patch)"""
    d, sp = AD.dwell_info(A), AD.spark_info(A)
    rom[A['dwell_site']:A['dwell_site'] + 26] = bytes.fromhex(A['dwell_orig'])
    rom[d['dwell_lit']:d['dwell_lit'] + 4] = struct.pack('>I', A['factory_short_dwell'])
    rom[A['spark_site']:A['spark_site'] + 8] = bytes.fromhex(A['spark_orig'])
    rom[sp['term_lit']:sp['term_lit'] + 4] = struct.pack('>I', A['spark_term'])
    rom[IG.CODE:IG.OH_END] = b'\xFF' * (IG.OH_END - IG.CODE)          # code, tables, cut-point routine + its tables
    # drop the COP trampoline if nothing else needs it (TC / rotational idle keep it)
    if RI.coil_hook_present(rom) and not RI.installed(rom) and not (A.get('task_literals') and TC.installed(rom, A)):
        fact, coil_lit = RI.coil_addrs(A)
        if coil_lit and struct.unpack_from('>I', rom, coil_lit)[0] == RI.COIL:
            rom[coil_lit:coil_lit + 4] = struct.pack('>I', struct.unpack_from('>I', rom, RI.COIL_NEXT)[0])
        rom[RI.COIL:RI.TBL_END] = b'\xFF' * (RI.TBL_END - RI.COIL)


# what versions up to 1.0 beta had where the spark term changes: they SUBTRACTED a retard from a retard, advancing timing
OLD_TIMING = {'ignition cut': (0xFE000, 0xFE200, b'\xF1\x01'), 'traction control': (0xFEA00, 0xFEC00, b'\xF1\x01'),
              'overrun crackle': (0xFF000, 0xFF400, b'\xF3\x01')}


def old_timing(rom, st):
    """the patches in this ROM whose timing change works backwards"""
    has = {'ignition cut': st['igncut'], 'traction control': st['tc'], 'overrun crackle': st['overrun']}
    return [n for n, (a, b, w) in OLD_TIMING.items() if has[n] and any(bytes(rom[i:i + 2]) == w for i in range(a, b, 2))]


def dwell_addrs(A):
    """the addresses for a dwell-method build: no coil hook (the ignition cut then shortens the shared dwell)"""
    return AD.dwell(A)


def igncut_method(rom, A):
    """'coil' / 'dwell' for the ignition cut in this ROM (None: not installed)"""
    if not is_this_igncut(rom, A): return None
    cur = bytes(rom[IG.CODE:IG.CODE + IG_CODE_SIG])
    o = IG.TC_TEST_AT - IG.CODE
    def m(b): b = bytearray(b[:IG_CODE_SIG]); b[o:o + IG.TC_TEST_LEN] = bytes(IG.TC_TEST_LEN); return bytes(b)
    return 'coil' if m(cur) == m(IG.assemble(A, cop=True)[0]) else 'dwell'


def strip_coil(rom, A):
    """before a dwell-method build: take out rotational idle and the COP coil trampoline (with the full addresses A).
    -> notes"""
    notes = []
    if RI.installed(rom) and RI.remove(rom, A): notes.append('rotational idle removed (it needs the coil method)')
    fact, coil_lit = RI.coil_addrs(A)
    # RI.remove leaves the trampoline (tables written, Enable 0) while the coil-hook cut needs it: a dwell build doesn't
    if RI.coil_hook_present(rom):                 # (TC then cuts by shared dwell, as in the dwell file)
        if coil_lit and struct.unpack_from('>I', rom, coil_lit)[0] == RI.COIL:
            rom[coil_lit:coil_lit + 4] = struct.pack('>I', struct.unpack_from('>I', rom, RI.COIL_NEXT)[0])
        rom[RI.COIL:RI.TBL_END] = b'\xFF' * (RI.TBL_END - RI.COIL)
    return notes


def tc_available(A):
    return TC.available(A)


def obdpid_available(rom, A):
    """the OBD live data PIDs: needs the wheel-speed address and a mode $01 handler NC Patcher recognises"""
    return OB.available(rom, A)


def patch(rom, A, igncut=None, revmatch=None, overrun=None, tc=None, rotidle=None, obd=None, cut=None):
    """igncut / revmatch / overrun / tc / rotidle: dict of table values (None = leave that patch alone; tc=False or
    rotidle=False removes that patch). obd: True = install the OBD live data PIDs (None = only if they are in the file: refreshed).
    cut: 'dwell' = build the ignition cut without the coil hook (shared dwell; rotational idle comes out), 'coil' =
    with it, None = as the addresses say. Returns notes. Traction control and rotational idle need the ignition cut."""
    notes = []
    rv_ok = rev_offered(A)                             # (before the Dwell cut method swaps in addresses without the coil hook)
    if not RI_ON:
        rotidle = None
        if withdraw_rotidle(rom, A): notes.append('rotational idle taken out (withdrawn)')
    if not REV_ALONE:
        if not rv_ok:
            revmatch = None
            if state(rom, A)['revmatch']:
                import patchrm
                if patchrm.remove_revmatch(rom, A):
                    notes.append('rev-match taken out: this calibration can\'t take the shift controller, and rev-match '
                                 'runs only with it now')
        elif revmatch is None and state(rom, A)['revmatch']:
            import shiftctl
            if not shiftctl.revmatch_in(rom, A): revmatch = {}            # an older rev-match: rebuilt, settings kept,
                                                                         # so the shift controller can go on it
        if not CS_ON:                                  # clutch-slip protection dropped: always off
            if revmatch is not None: revmatch = dict(revmatch, CSEN=0.0)
            elif state(rom, A)['revmatch'] and (state(rom, A)['rv'].get('CSEN') or 0) > 0: revmatch = {'CSEN': 0.0}
    if not OV_ON:
        overrun = None
        if A.get('dfco_lit') and withdraw_overrun(rom, A):
            notes.append('overrun crackle taken out (withdrawn: drive control\'s Ford burble takes its place)')
    if cut == 'dwell' and A.get('coil_lit'):
        if rotidle and rotidle.get('EN', 0) > 0: notes.append('rotational idle left out (needs the per-firing cut method)')
        rotidle = None
        notes += strip_coil(rom, A)
        A = dwell_addrs(A)
        if igncut is None and state(rom, A)['igncut']: igncut = {}       # rebuild the cut in place, settings kept
    elif cut == 'coil' and igncut is None and state(rom, A)['igncut'] and igncut_method(rom, A) == 'dwell':
        igncut = {}                                                       # dwell build -> coil build, settings kept
    if igncut is not None:
        try:
            notes += IG.install(rom, igncut, A=A)
        except AssertionError:
            if not is_this_igncut(rom, A):
                raise
            keep = {k: struct.unpack_from('>f', rom, a)[0] for k, a in list(IG.TBL.items()) + list(IG.OH_TBL.items())}
            keep = {k: v for k, v in keep.items() if v == v}                 # erased (NaN): the default
            keep.update(igncut)
            # preserve rotational idle across a rebuild of the ignition cut
            had_ri = RI.installed(rom); ri_vals = RI.read_tables(rom) if had_ri else None
            if had_ri: RI.remove(rom, A)
            remove_igncut(rom, A)
            notes += IG.install(rom, keep, A=A)
            if had_ri: notes += RI.install(rom, ri_vals, A=A)
            notes.append('ignition-cut code rebuilt for the current addresses (settings kept)')
    if revmatch is not None:
        if not rv_ok: raise ValueError(f"rev-match is not available for {A['cal']}")
        had = RV.install(rom, revmatch, A=A)
        notes.append('rev-match settings updated' if had else 'rev-match installed')
    if overrun is not None:
        if not overrun_available(A): raise ValueError(f"overrun is not available for {A['cal']} (port it again with this version)")
        n = OV.install(rom, overrun, A=A)
        notes.append('overrun installed' if n == ['fresh install'] else 'overrun settings updated')
    if tc is False:                                    # take traction control out (whatever ran under it keeps running)
        if TC.remove(rom, A): notes.append('traction control removed')
    elif tc is not None:
        if not TC_ON: raise ValueError('traction control is withdrawn')
        if not tc_available(A): raise ValueError(f"traction control is not available for {A['cal']}")
        if not state(rom, A)['igncut']:
            raise ValueError('traction control needs the ignition cut (timing pull chains through it; spark cuts use the COP coil hook): tick the ignition cut too')
        notes += TC.install(rom, tc, A=A)
    if rotidle is False:
        if RI.remove(rom, A): notes.append('rotational idle removed')
    elif rotidle is not None:
        if not (A.get('coil_sched') and A.get('coil_lit')):
            raise ValueError(
                f"rotational idle needs coil_sched / coil_lit for {A['cal']} "
                '(per-cylinder COP charge hook)'
            )
        notes += RI.install(rom, rotidle, A=A)
    if obd or obd is None and OB.installed(rom):
        if not obdpid_available(rom, A): raise ValueError(f"OBD live data is not available for {A['cal']}")
        notes += OB.install(rom, A)
    return notes


AFTER_EDIT = []                          # the add-ons' own steps after a table was changed by hand: f(rom, A), changes rom in place


def after_edit(rom, A):
    """tables of a patched file were changed in the table editor: let what the patches derive from them follow.
    Both apps call it when an edited file is saved."""
    if A:
        for f in AFTER_EDIT: f(rom, A)


def addresses_json(A):
    p = os.path.join(PORTS, A['cal'].lower(), 'addresses.json')
    return p if os.path.exists(p) else ''


EMU_PROGRESS = None        # the app's progress bar: fn(done, total, test name) while the emulators run


def emulate(rom, A, which):
    """run the emulators on a patched ROM in memory, with exactly the addresses it was patched with -> {test: (last line, failures)}"""
    import tempfile
    fd, tmp = tempfile.mkstemp(suffix='.bin'); os.close(fd)
    fd, aj = tempfile.mkstemp(suffix='.json'); os.close(fd)
    try:
        open(tmp, 'wb').write(rom)
        open(aj, 'w', encoding='utf-8').write(AD.to_json(A))
        out = {}
        for i, t in enumerate(which):
            if EMU_PROGRESS: EMU_PROGRESS(i, len(which), t)
            out[t] = PORT.run_test(t, tmp, aj)
        if EMU_PROGRESS: EMU_PROGRESS(len(which), len(which), '')
        return out
    finally:
        os.remove(tmp); os.remove(aj)


# ---- the pedal switch addresses confirmed on the car (tab 1), remembered per calibration
SETTINGS = os.path.join(DATA, 'settings.json')


def settings():
    try:
        with open(SETTINGS, encoding='utf-8') as f: s = json.load(f)
    except (OSError, ValueError):
        return {}
    return s if isinstance(s, dict) else {}


def save_settings(s):
    tmp = SETTINGS + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f: f.write(json.dumps(s, indent=2)); f.flush(); os.fsync(f.fileno())     # a full disk is an error here, the old file stays
    os.replace(tmp, SETTINGS)


def remember_switches(cal, clutch, brake, source='car'):
    """source: 'car' (found by the car check) or 'entered' (typed in tab 2)"""
    import time
    s = settings()
    s.setdefault('switches', {})[cal.upper()] = {'clutch': f'0x{clutch:08X}', 'brake': f'0x{brake:08X}',
                                                 'checked': time.strftime('%Y-%m-%d'), 'source': source}
    if source == 'car': s['guide_done'] = True
    save_settings(s)


def remembered_switches(cal):
    """-> {'clutch': int, 'brake': int, 'checked': 'YYYY-MM-DD', 'source': 'car'|'entered'} or None"""
    d = (settings().get('switches') or {}).get((cal or '').upper())
    if not d: return None
    try:
        return {'clutch': int(d['clutch'], 16), 'brake': int(d['brake'], 16), 'checked': d.get('checked', ''),
                'source': d.get('source', 'car')}
    except (KeyError, ValueError, TypeError):
        return None


def remember_read_format(cal, fmt, skip):
    """the memory-read format the ECU answered on connect (tab 1); used to write the OpenPort SD-card logging file"""
    s = settings(); s.setdefault('read_format', {})[cal.upper()] = {'fmt': fmt, 'skip': skip}; save_settings(s)


# OpenPort 2.0 standalone logging (logcfg.txt): how each read format maps to its mode $23 settings
# (tx address bytes, tx length bytes, uds); the reply's echoed address bytes = the reader's skip
LOGCFG_MODE23 = {'A4S2': (4, 2, 0), 'A4S1': (4, 1, 0), 'A3S1': (3, 1, 0), 'A3S2': (3, 2, 0), 'U14': (4, 1, 1), 'U24': (4, 2, 1)}


# ---- channel catalogue for a custom logcfg.txt: (group, name, mode, address / pid, databits, isfloat, scalingrpn, on by default)
OBD_LOGCFG = [  # standard mode $01 (any NC ECU); the ECU must support a PID or the OpenPort may stop logging
    ('RPM', 0x0C, 16, 'x,4,/', True), ('Speed km/h', 0x0D, 8, 'x', True), ('Coolant C', 0x05, 8, 'x,40,-', True),
    ('Intake air C', 0x0F, 8, 'x,40,-', True), ('Throttle %', 0x11, 8, 'x,100,*,255,/', True), ('Load %', 0x04, 8, 'x,100,*,255,/', True),
    ('Timing deg', 0x0E, 8, 'x,2,/,64,-', True), ('STFT %', 0x06, 8, 'x,128,-,100,*,128,/', True),
    ('LTFT %', 0x07, 8, 'x,128,-,100,*,128,/', True), ('MAF g/s', 0x10, 16, 'x,100,/', True),
    ('MAP kPa', 0x0B, 8, 'x', False), ('Baro kPa', 0x33, 8, 'x', False),
    ('Pedal %', 0x49, 8, 'x,100,*,255,/', False), ('Battery V', 0x42, 16, 'x,1000,/', False),
    ('Commanded lambda', 0x44, 16, 'x,32768,/', False), ('Lambda front O2', 0x34, 32, 'x,65536,/,32768,/', False)]


# the OBD live data patch's PIDs (scripts/build_obdpid.py), answered with the engine running:
# (pid, name, reply bytes, scalingrpn for the OpenPort, kind, needs this bit of PID FA's installed-patches mask, on by default)
PATCH_LOG = [
    (0xF5, 'Front left km/h', 2, 'x,10000,-,100,/', 'wheel', 0, True),
    (0xF6, 'Front right km/h', 2, 'x,10000,-,100,/', 'wheel', 0, True),
    (0xF7, 'Rear left km/h', 2, 'x,10000,-,100,/', 'wheel', 0, True),
    (0xF8, 'Rear right km/h', 2, 'x,10000,-,100,/', 'wheel', 0, True),
    (0xF1, 'Overrun crackling', 1, 'x', 'flag', 4, True),
    (0xF2, 'Overrun armed', 1, 'x', 'flag', 4, False),
    (0xF3, 'Auto-blip allowed', 1, 'x', 'flag', 1, True),
    (0xF4, 'Decel km/h/s', 1, 'x', 'num', 1, True),
    (0xF9, 'TC level %', 1, 'x,100,*,255,/', 'pct', 2, True),
    # added in 0.9.52 (patch version 2; a car flashed with 0.9.51 doesn't answer these - see PATCH_V2)
    (0xFB, 'Clutch', 1, 'x', 'flag', 0, True),
    (0xFC, 'Brake', 1, 'x', 'flag', 0, True),
    (0xFD, 'Throttle added %', 1, 'x,128,-,2,/', 'half128', 0, True),
    (0xFE, 'Rev-match gear', 1, 'x', 'num', 1, False),
    (0xFF, 'Downshift switch on', 1, 'x', 'flag', 1, False),
    (0xE1, 'TC dropping spark', 1, 'x', 'flag', 2, True),
    (0xE2, 'TC resting', 1, 'x', 'flag', 2, False),
    (0xE3, 'Overrun time left s', 1, 'x,10,/', 'tenth', 4, False),
    (0xE4, 'Overrun retard deg', 1, 'x,4,/', 'quarter', 4, False),
    (0xE5, 'Overrun sport mode', 1, 'x', 'flag', 4, False),
    (0xE6, 'Ignition cut mode', 1, 'x', 'igmode', 8, True),        # 0 off, 1 rev limiter, 2 launch, 3 flat shift
    (0xE7, 'Ignition cutting', 1, 'x', 'flag', 8, True),
    (0xE8, 'Ignition cut RPM', 2, 'x', 'u16', 8, False)]
PATCH_GROUP = 'OBD live data patch (PIDs E1-E8, F1-FF)'
PATCH_LEN = {p: n for p, _, n, _, _, _, _ in PATCH_LOG}
PATCH_LEN[OB.PID_LAST] = 1                                  # FA: which patches are installed
PATCH_V2 = {p for p in PATCH_LEN if p >= 0xFB or p < 0xF1}  # answered from patch version 2 (0.9.52) on
IG_MODES = ('off', 'limiter', 'launch', 'flat shift')
assert set(PATCH_LEN) == set(OB.PIDS)


# Mazda's own diagnostic values (mode $22, "read data by identifier"): every NC ECU answers these with the engine running,
# no patch needed. From the ECU's PID table (LFJ1EE 0x83C54: 148 PIDs x 16 bytes: PID, length, flags, handler).
# (did, name, reply bytes, decode, sub-group, on by default, OpenPort logcfg (databits, offsetbits, scalingrpn) or None)
#   decode: ('u', scale) unsigned, ('s', scale) signed (two's complement), ('bit', byte, bit) a switch (1 = on)
MAZDA_GROUP = 'Mazda (mode $22, any NC ECU)'
MAZDA_LOG = [
    (0x1746, 'Knock retard deg', 1, ('u', 0.3515625), 'Knock', True, (8, None, 'x,0.3515625,*')),     # RAM FFFF7C20 (float)
    (0x1706, 'High-det mode', 1, ('bit', 0, 0), 'Knock', False, (1, 0, None)),
    (0x16CD, 'Cam timing deg', 2, ('s', 0.0625), 'Cam timing (VCT)', False, (16, None, 'x,0.0625,*')),
    (0x16CE, 'Cam timing error deg', 2, ('s', 0.0625), 'Cam timing (VCT)', False, None),          # signed: datalogger only
    (0x16CF, 'Cam solenoid duty %', 2, ('u', 100 / 32768), 'Cam timing (VCT)', False, (16, None, 'x,0.0030517578,*')),
    (0x093C, 'Throttle plate deg', 2, ('u', 1 / 512), 'Throttle', False, (16, None, 'x,0.001953125,*')),
    (0x091A, 'Throttle plate target deg', 2, ('u', 1 / 512), 'Throttle', False, (16, None, 'x,0.001953125,*')),
    (0x1410, 'Injector pulse width ms', 2, ('u', 0.008), 'Fuel and idle', False, (16, None, 'x,0.008,*')),
    (0x163E, 'Target lambda trim %', 2, ('s', 400 / 32768), 'Fuel and idle', False, None),         # signed: datalogger only
    (0x096E, 'Target idle RPM', 2, ('u', 0.25), 'Fuel and idle', False, (16, None, 'x,0.25,*')),
    (0x098E, 'EGR valve steps', 2, ('s', 1), 'Fuel and idle', False, None),
    (0x16E9, 'Generator voltage V', 2, ('u', 0.125), 'Charging', False, (16, None, 'x,0.125,*')),
    (0x097C, 'Generator target V', 2, ('u', 1 / 2048), 'Charging', False, (16, None, 'x,0.00048828125,*')),
    (0x16E8, 'Generator field duty %', 2, ('u', 100 / 32768), 'Charging', False, (16, None, 'x,0.0030517578,*')),
    (0x1177, 'MAF sensor V', 2, ('u', 1 / 4096), 'Sensor voltages', False, (16, None, 'x,0.000244140625,*')),
    (0x0900, 'MAP sensor V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0x0917, 'Throttle sensor 1 V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0x0918, 'Throttle sensor 2 V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0x0914, 'Pedal sensor 1 V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0x0915, 'Pedal sensor 2 V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0x114D, 'Coolant sensor V', 2, ('u', 5 / 65536), 'Sensor voltages', False, (16, None, 'x,0.000076293945,*')),
    (0x114A, 'Intake air sensor V', 2, ('u', 5 / 65536), 'Sensor voltages', False, (16, None, 'x,0.000076293945,*')),
    (0x16B3, 'Baro sensor V', 2, ('u', 5 / 65536), 'Sensor voltages', False, (16, None, 'x,0.000076293945,*')),
    (0x1174, 'Rear O2 sensor V', 2, ('u', 1 / 1024), 'Sensor voltages', False, (16, None, 'x,0.0009765625,*')),
    (0xA211, 'Clutch switch', 2, ('bit', 1, 0), 'Switches', False, (1, 0, None)),
    (0x1101, 'Brake switch', 1, ('bit', 0, 1), 'Switches', False, (1, 1, None)),
    (0xA211, 'Neutral switch', 2, ('bit', 0, 2), 'Switches', False, None),       # first reply byte: datalogger only
    (0x1101, 'In gear', 1, ('bit', 0, 3), 'Switches', False, (1, 3, None)),
    (0x1101, 'Power steering pressure', 1, ('bit', 0, 7), 'Switches', False, (1, 7, None)),
    (0x1104, 'A/C request', 1, ('bit', 0, 0), 'Switches', False, (1, 0, None)),
    (0x1101, 'A/C cycling switch', 1, ('bit', 0, 0), 'Switches', False, (1, 0, None)),
    (0x1103, 'Cooling fan 1', 1, ('bit', 0, 2), 'Outputs', False, (1, 2, None)),
    (0x1103, 'Cooling fan 2', 1, ('bit', 0, 3), 'Outputs', False, (1, 3, None)),
    (0x1103, 'Intake runner valve (IMRC)', 1, ('bit', 0, 4), 'Outputs', False, (1, 4, None)),
    (0x160D, 'Intake tuning valve (IMTV)', 1, ('bit', 0, 1), 'Outputs', False, (1, 1, None)),
    (0x1718, 'Fuel pump relay', 1, ('bit', 0, 0), 'Outputs', False, (1, 0, None)),
    (0x1103, 'Check engine light', 1, ('bit', 0, 5), 'Outputs', False, (1, 5, None)),
    (0x0200, 'Stored fault codes', 1, ('u', 1), 'Outputs', False, (8, None, None))]
MAZDA_LEN = {d: n for d, _, n, *_ in MAZDA_LOG}
MAZDA_FLAGS = {name for _, name, _, dec, *_ in MAZDA_LOG if dec[0] == 'bit'}


def decode_mazda(dec, b):
    """one mode $22 reply's data bytes -> value"""
    if dec[0] == 'bit': return (b[dec[1]] >> dec[2]) & 1
    v = int.from_bytes(b, 'big', signed=dec[0] == 's')
    return round(v * dec[1], 4)


# Standard OBD-II mode $06 (on-board monitor test results, SAE J1979): the misfire monitor's own counts. MID A1 = all
# cylinders, A2-A5 = cylinders 1-4; test ID 0C = misfires in this (or the last) drive cycle, 0B = the ECU's running
# average over the last 10 drive cycles. The app offers only the MIDs this ECU reports (06 00, 06 20, ...).
# The ECU updates them slowly: read once a second. Not in logcfg.txt (OpenPort SD logging does modes $01 and $22 only).
# (mid, tid, name)
MISFIRE_GROUP = 'Misfires (mode $06)'
MODE06_LOG = ([(0xA1, 0x0C, 'Misfires all cylinders, this drive')]
              + [(0xA1 + c, 0x0C, f'Misfires cyl {c}, this drive') for c in range(1, 5)]
              + [(0xA1, 0x0B, 'Misfires all cylinders, 10-drive avg')]
              + [(0xA1 + c, 0x0B, f'Misfires cyl {c}, 10-drive avg') for c in range(1, 5)])


def parse_mode06(r):
    """a mode $06 reply ('46' then 9-byte records: MID, TID, unit, value, min, max) -> {(mid, tid): value}"""
    out, j = {}, 1
    while r and r[0] == 0x46 and j + 9 <= len(r):
        out[(r[j], r[j + 1])] = int.from_bytes(r[j + 3:j + 5], 'big'); j += 9
    return out


def mode06_supported(r, base):
    """a reply to '06 <base>' (base = 00, 20, 40, ...) -> (MIDs it says are supported, whether to ask the next base)"""
    if not r or r[0] != 0x46 or len(r) < 6 or r[1] != base: return set(), False
    bits = int.from_bytes(r[2:6], 'big')
    return {base + 1 + i for i in range(32) if bits >> (31 - i) & 1}, bool(bits & 1)


def decode_patch(kind, b):
    """one patch PID's reply bytes -> value ('' for a wheel speed the ABS unit marks invalid)"""
    if kind == 'wheel':
        v = AD.wheel_kmh(int.from_bytes(b[:2], 'big')); return '' if v is None else round(v, 2)
    if kind == 'flag': return 1 if b[0] else 0
    if kind == 'pct': return round(b[0] * 100 / 255)
    if kind == 'half128': return (b[0] - 128) / 2
    if kind == 'tenth': return b[0] / 10
    if kind == 'quarter': return b[0] / 4
    if kind == 'u16': return int.from_bytes(b[:2], 'big')
    return b[0]                                             # num, igmode (0-3)


def log_catalog(A=None, tcs=None):
    """channels a logcfg.txt can hold - these log while driving: the standard OBD-II ones (any NC ECU), the OBD live data
    patch's PIDs (wheel speeds and the patches' states; patch=True, need = its bit in PID FA's mask), and Mazda's own
    mode $22 values (any NC ECU; mazda=True; a switch is databits 1 at offsetbits = its bit, counted from the lowest).
    RAM (memory, mode $23) logging was removed: the NC only allows memory reads with the engine OFF.
    -> [dict(group, name, mode, id, bits, float, rpn, default)]"""
    return ([dict(group='Standard OBD-II (any NC ECU)', name=name, mode=0x01, id=pid, bits=bits, float=False, rpn=rpn, default=d,
                  patch=False, need=0) for name, pid, bits, rpn, d in OBD_LOGCFG]
            + [dict(group=PATCH_GROUP, name=name, mode=0x01, id=pid, bits=8 * n, float=False, rpn=rpn, default=d, patch=True, need=need,
                    v2=pid in PATCH_V2) for pid, name, n, rpn, kind, need, d in PATCH_LOG]
            + [dict(group=MAZDA_GROUP, name=name, mode=0x22, id=did, bits=lc[0], offset=lc[1], float=False, rpn=lc[2], default=d,
                    patch=False, mazda=True, need=0) for did, name, n, dec, sub, d, lc in MAZDA_LOG if lc])


def logcfg_custom_text(cal, picked, fmt=None, skip=0):
    """logcfg.txt with exactly the picked channels; RAM channels need the ECU's read format (fmt)"""
    ram = [c for c in picked if c['mode'] == 0x23]
    if ram and fmt not in LOGCFG_MODE23: raise ValueError('RAM channels need the ECU\'s read format: connect once in tab 1')
    out = [f'; OpenPort 2.0 standalone logging for {cal or "an NC"} - made by NC Patcher ({len(picked)} channels).',
           '; Copy this file to the ROOT of the OpenPort\'s microSD card, named exactly logcfg.txt.',
           '; Plug the OpenPort into the car and turn the ignition on: it logs to the card by itself (no laptop).',
           '; Read-only: nothing is written to the ECU. Fewer channels = more samples per second.',
           '', 'type=obd', 'protocolid=6 ; ISO15765 (CAN)']
    if ram:
        tx, ln, uds = LOGCFG_MODE23[fmt]
        out += [f'mode23txaddrwidth={tx}', f'mode23txlenwidth={ln}', f'mode23rxaddrwidth={skip}'] + (['mode23uds=1'] if uds else [])
    ram_names = {c['name'] for c in ram}
    for c in picked:
        pname = re.sub(r'[^A-Za-z0-9]+', '_', c['name']).strip('_') + ('_OBD' if c['mode'] == 0x01 and c['name'] in ram_names else '')
        out += ['', f'paramname={pname}', f'mode=0x{c["mode"]:02X}',
                f'paramid=0x{c["id"]:08X}' if c['mode'] == 0x23 else f'paramid=0x{c["id"]:04X}' if c['mode'] == 0x22
                else f'paramid=0x{c["id"]:02X}', f'databits={c["bits"]}']
        if c.get('offset') is not None: out.append(f'offsetbits={c["offset"]}')
        if c['float']: out.append('isfloat=1')
        if c['rpn'] and c['rpn'] != 'x': out.append(f'scalingrpn={c["rpn"]}')
    return '\n'.join(out) + '\n'


def remember_tcs(cal, addr, mask, val, source='car'):
    """the TCS-off signal (for the overrun sport mode): (byte at addr & mask) == val means TCS off.
    source: 'car' (TCS capture in tab 1) or 'entered' (typed in tab 2)"""
    import time
    s = settings()
    s.setdefault('tcs', {})[cal.upper()] = {'addr': f'0x{addr:08X}', 'mask': f'0x{mask:02X}', 'val': f'0x{val:02X}',
                                            'checked': time.strftime('%Y-%m-%d'), 'source': source}
    save_settings(s)


def remembered_tcs(cal):
    """-> {'addr': int, 'mask': int, 'val': int, 'checked': str, 'source': 'car'|'entered'} or None"""
    d = (settings().get('tcs') or {}).get((cal or '').upper())
    if not d: return None
    try:
        r = {'addr': int(d['addr'], 16), 'mask': int(d['mask'], 16), 'val': int(d['val'], 16), 'checked': d.get('checked', ''),
             'source': d.get('source', 'car')}
    except (KeyError, ValueError, TypeError):
        return None
    return r if ECU_RAM[0] <= r['addr'] < ECU_RAM[1] and r['mask'] else None


ECU_RAM = (0xFFFF0000, 0xFFFFC000)


def with_switches(A):
    """the address set with the clutch / brake confirmed on the car (if any) -> (A, remembered or None)"""
    m = remembered_switches(A['cal'])
    if not m: return A, None
    A2 = dict(A); A2['clutch'] = m['clutch']; A2['brake'] = m['brake']
    return A2, m


def defs_source(A):
    """the patch table definitions for this calibration. LFJ1EE's file; for any other calibration the same tables (same
    addresses everywhere) without those of patches it can't have, written fresh each time so they never fall behind"""
    src = os.path.join(BASE, 'ncflash', 'lfj1ee_custom_tables.xml')
    if A['cal'] == 'LFJ1EE' and TC_ON: return src
    out = os.path.join(DATA, 'defs'); os.makedirs(out, exist_ok=True)
    p = os.path.join(out, f"{A['cal'].lower()}_custom_tables.xml")
    open(p, 'w', encoding='utf-8').write(DEFS.for_calibration(A['cal'], rev_offered(A), OV_ON and overrun_available(A),
                                                             TC_ON and tc_available(A), src, bool(TC.tq_sites(A))))
    return p


def ncflash_definition(cal):
    p = os.path.join(os.environ.get('APPDATA', ''), 'NCFlash', 'metadata', f'{cal.lower()}.xml')
    return p if os.path.exists(p) else None


def add_definitions(xml_path, A):
    """-> (ok, message)"""
    import io, contextlib
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            DEFS.add(xml_path, A['cal'], None, defs_source(A))
        return True, buf.getvalue().strip()
    except SystemExit as e:
        return False, (buf.getvalue() + '\n' + str(e)).strip()


# ---- problem reports (sent to the project's Google Form when the user presses Submit; nothing is sent otherwise)
REPORT_FORM = {               # the project's Google Form (problem reports and feature requests); answers go to its sheet
    'action': 'https://docs.google.com/forms/d/e/1FAIpQLScf5L3S7sJ1amw2A6QYAsHmLpwREReAUpmB3ov8j_hIEFa6Fw/formResponse',
    'title': 'entry.1468369258', 'report': 'entry.2023629847'}
REPORT_LIMIT = 30000          # characters (Google Forms paragraph answers are kept well under their limits)


def needs_report(r):
    return PORT.needs_report(r)


def _paths(start, text):
    """every path that begins with start -> <path>: to the end of the line, or to the closing quote when a quote is before it (an
    apostrophe in a folder's name is neither)"""
    return re.sub(rf'(?i)(?:(?<="){start}[^\n"]*|(?<=\'){start}(?:[^\n\']|\'(?=\w))*|{start}[^\n]*)', '<path>', text)


def scrub(text, names=()):
    """remove anything that could identify the user from text that may be sent. ECU file names often contain names, plates
    or car details, so: the names of files the app opened (exact, even with spaces), whole paths (to the end of the line),
    home-folder paths, any remaining file names, and the Windows user name"""
    for n in sorted({n for n in names if n}, key=len, reverse=True):
        text = re.sub(re.escape(n), '<file>', text, flags=re.I)
    text = _paths(r'\b[a-z]:[\\/]', text)                                                  # C:\...
    text = _paths(r'(?<!\w)(?:~|%[a-z]+%)[\\/]', text)                                     # ~\...  %APPDATA%\...
    text = _paths(r'\\\\[^\s\\]+\\', text)                                                # \\server\share\...
    text = PORT._private(text)                                                             # the user name anywhere else
    text = re.sub(r'(?i)(?<![\w.<])[^\s\\/:*?"<>|]+\.(bin|xml|csv|md|txt|bak|patch|json|log|hex)\b', '<file>', text)
    return text


def make_feedback(kind, title, description, details=None, log=None, contact=None, version='', names=()):
    """(form title, body) for a problem report or a feature request. Only what is passed in is included; paths and file
    names (names = the files the app opened) are removed from the log, the details and the user's own text."""
    tag = {'problem': 'Problem', 'feature': 'Feature request'}[kind]
    s = lambda x: scrub(x, names)
    t = f'[{tag}] {s(title.strip())[:150]}'
    lines = [f'Type: {tag}', f'App: NC Patcher {version}', '', s(description.strip())]
    if details:
        lines += ['', '--- Details ---'] + [f'- {k}: {s(str(v))}' for k, v in details.items()]
    if contact and contact.strip():
        lines += ['', f'Contact (given by the user for a reply): {contact.strip()[:200]}']
    if log and log.strip():
        lines += ['', '--- App log (file paths and names removed) ---', s(log.strip())[-8000:]]
    return t, '\n'.join(lines)


def submit_report(title, body):
    """send the report to the project's Google Form -> (ok, message)"""
    if not REPORT_FORM:
        return False, 'Report submission is not set up in this version of the app. Use "Save to file" instead.'
    import urllib.request, urllib.parse
    if len(body) > REPORT_LIMIT:
        body = body[:REPORT_LIMIT] + '\n\n[report cut short]'
    data = urllib.parse.urlencode({REPORT_FORM['title']: title, REPORT_FORM['report']: body}).encode('utf-8')
    req = urllib.request.Request(REPORT_FORM['action'], data=data, method='POST',
                                 headers={'Content-Type': 'application/x-www-form-urlencoded', 'User-Agent': 'NCPatcher'})
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            ok = 200 <= resp.status < 300
    except Exception as e:
        return False, f'Could not send the report ({e}). Check your internet connection, or use "Save to file".'
    return (True, 'Report sent - thank you.') if ok else (False, 'The form did not accept the report.')


def port(ref_path, rom_path, cal, clutch=None, brake=None, allow_call_rate=False, log=print):
    out = os.path.join(PORTS, cal.lower())
    return PORT.run_port(ref_path, rom_path, cal, out, clutch, brake, allow_call_rate,
                         os.path.join(out, f'{cal.lower()}_custom_tables.xml'), log)


def confirm_switches(A, clutch=None, brake=None):
    """record clutch / brake addresses confirmed on the car (ported calibrations only)"""
    p = os.path.join(PORTS, A['cal'].lower(), 'addresses.json')
    if not os.path.exists(p): return False
    d = json.load(open(p, encoding='utf-8'))
    if clutch: d['clutch'] = f'0x{clutch:X}'
    if brake: d['brake'] = f'0x{brake:X}'
    d['switches_confirmed_on_car'] = True
    open(p, 'w', encoding='utf-8').write(json.dumps(d, indent=2))
    return True
