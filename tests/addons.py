"""The add-on features (docs/extras.md) in whole files, as NC Patcher builds them.

usage:  python tests/addons.py <stock .bin> [more .bin ...]

LFJ1EE: every combination below is built in memory, every self-test and emulator of what is in it runs, saving it again
changes nothing, and taking everything out gives the file without add-ons back. Other calibrations: nothing is added, and
the patches they do support come out the same as without the add-ons. Also: the add-ons' flash areas don't overlap, and
the ELM327 driver against a simulated adapter. The ROM files are never changed. Exit code 1 if anything fails.
"""
import os, sys, time

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.join(REPO, 'app'))
import core                                                    # noqa: E402
PLAIN = core.patch
import patchrm, fsplus, lcpop, shiftctl, heatguard, flames, cutchain, livesw, multimap      # noqa: E402
MODS = (patchrm, fsplus, lcpop, shiftctl, flames, heatguard, cutchain, livesw, multimap)
ST = {m: m.attach_core() for m in MODS}                        # the order the app uses
FLM = flames
fails = []


def check(name, ok, info=''):
    print(('ok    ' if ok else 'FAIL  ') + name + (f'  {info}' if info != '' else ''), flush=True)
    if not ok: fails.append(name)


def build(rom, A, fs=None, pops=False, shift=False, heat=False, chain=False, live=False, maps=False, cut='coil', patches=True,
          flames=False, crackle=None):
    """flames: False / a dict of settings; crackle: the overrun crackle asked for (None: when flames aren't)"""
    want = {fsplus: fs or dict(fsplus.DEFAULTS, BEN=0.0, SMEN=0.0), lcpop: dict(lcpop.DEFAULTS) if pops else False, shiftctl: dict(shiftctl.DEFAULTS) if shift else False,
            heatguard: dict(heatguard.DEFAULTS) if heat else False, cutchain: chain, livesw: {} if live else False, multimap: maps,
            FLM: flames}
    r = bytearray(rom)
    for m, w in want.items(): ST[m]['want'] = w
    try:
        ig = {'LAUNCH': 4000.0, 'FS': 6500.0}
        ov = {'EN': 1.0} if (crackle if crackle is not None else flames is False) else None
        n = core.patch(r, A, *((ig, {'EN': 1.0, 'UPEN': 1.0, 'ASEN': 1.0}, ov) if patches else (None,) * 3), obd=True if patches else None, cut=cut)
    finally:
        for m in want: ST[m]['want'] = None
    return r, n


def emulate(name, r, A, cut):
    s = core.state(r, A)
    if cut == 'dwell': A = core.dwell_addrs(A)                 # as the app tests such a file
    which = [t for k, t in (('igncut', 'igncut_emu.py'), ('revmatch', 'revemu.py'), ('overrun', 'overrun_emu.py'), ('tc', 'tc_emu.py'), ('obdpid', 'obdpid_emu.py')) if s.get(k)]
    res = core.emulate(bytes(r), A, which)
    if s.get('flames'): check(f'{name}: flames\' self-test runs on the file', 'flames' in res, sorted(res))
    for t, v in res.items():
        line, bad = v if isinstance(v, tuple) else (v, [])
        check(f'{name}: {t}', line == 'ALL PASS' and not bad, list(bad)[:3] if line != 'ALL PASS' else '')


FS = dict(fsplus.DEFAULTS, BEN=1.0, SMEN=1.0)
FLB = dict(flames.DEFAULTS, DECAT=1.0)                         # clean blue (show mode asked for: no shift controller here)
FLO = dict(flames.DEFAULTS, DECAT=1.0, STYLE=1.0, SHEN=1.0)    # long orange with standing flames
COMBOS = {
    'flames, clean blue': (dict(flames=FLB), ('flames',)),
    'flames, long orange + launch pops + shift controller + heat guard': (dict(chain=True, pops=True, shift=True, heat=True, flames=FLO),
                                                                          ('cutchain', 'lcpop', 'shiftctl', 'heatguard', 'flames')),
    'shift controller': (dict(shift=True), ('shiftctl',)),
    'shift controller, dwell cut, heat guard asked': (dict(shift=True, heat=True, cut='dwell'), ('shiftctl',)),   # nothing makes heat: not added
    'per-firing cut': (dict(chain=True), ('cutchain',)),
    'per-firing cut + brap + smart flat shift': (dict(chain=True, fs=FS), ('cutchain', 'fsx')),
    'per-firing cut + launch pops': (dict(chain=True, pops=True, heat=True), ('cutchain', 'lcpop', 'heatguard')),
    'live switches': (dict(chain=True, live=True), ('cutchain', 'livesw')),
    'everything': (dict(fs=FS, pops=True, shift=True, heat=True, chain=True, live=True, maps=True),
                   ('fsx', 'lcpop', 'shiftctl', 'heatguard', 'cutchain', 'livesw', 'multimap'))}
KEYS = ('fsx', 'lcpop', 'shiftctl', 'heatguard', 'cutchain', 'livesw', 'multimap', 'flames')
REV = {'shiftctl'}           # rev-match is folded into the shift controller: ticking rev-match brings it


def lfj1ee(rom, A):
    t0 = time.time()
    base, _ = build(rom, A)
    got = {k for k in KEYS if core.state(base, A).get(k)}
    check('no add-on asked for: none in the file but the shift controller (rev-match)', got == REV, got)
    for name, r in (('the file as it came', rom), ('no add-ons', base)):
        line, bad = flames.selftest(r, A)
        check(f'flames self-test, {name}', line == 'ALL PASS' and not bad, bad[:3] if bad else '')
    flames_swap(rom, A)
    for name, (kw, want) in COMBOS.items():
        r, notes = build(rom, A, **kw); s = core.state(r, A)
        got, want = {k for k in KEYS if s.get(k)}, set(want) | REV
        check(f'{name}: added, and nothing else', got == want, got ^ want or '')
        again, _ = build(r, A, **kw); check(f'{name}: saving again changes nothing', again == r)
        keep = bytearray(r); core.patch(keep, A, cut=None); check(f'{name}: kept when not asked about', keep == r)
        out, _ = build(r, A, cut=kw.get('cut', 'coil')); plain, _ = build(rom, A, cut=kw.get('cut', 'coil'))
        check(f'{name}: taken out, the file without add-ons is back', out == plain, [hex(i) for i in range(len(out)) if out[i] != plain[i]][:4])
        emulate(name, r, A, kw.get('cut'))
        if (kw.get('chain') or kw.get('shift')) and not kw.get('flames'):    # flames in front of the cut chain (and launch pops),
            line, bad = flames.selftest(r, A)                   # standing flames through the shift controller
            check(f'{name}: flames self-test', line == 'ALL PASS' and not bad, bad[:3] if bad else '')
        if name == 'shift controller':                          # its own self-test with flames' show mode in the file
            f = bytearray(r)
            if flames.overrun_in(f, A): patchrm.remove_overrun(f, A)
            flames.install(f, A, dict(flames.DEFAULTS, DECAT=1.0, SHEN=1.0))
            line, bad = shiftctl.selftest(f, A)
            check(f'{name}: shift controller self-test with flames in the file', line == 'ALL PASS' and not bad, bad[:3] if bad else '')
    print(f'      {time.time() - t0:.0f} s')


def u32(b, a): return int.from_bytes(b[a:a + 4], 'big')


def flames_swap(rom, A):
    """flames in and out of a file (the overrun crackle they used to swap with is withdrawn)"""
    OV = core.OV
    N = lambda n: [x.encode('ascii', 'backslashreplace').decode() for x in n]     # (core's notes have arrows: any console)
    ov, _ = build(rom, A)
    check('flames: a file without them, and no overrun crackle (withdrawn)', not core.state(ov, A)['overrun'] and core.state(ov, A).get('flames') is None)
    fl, n = build(ov, A, flames=FLB); s = core.state(fl, A)
    check('flames: saved with flames: flames in', flames.installed(fl, A) and not s['overrun']
          and isinstance(s.get('flames'), dict) and s['flames']['DECAT'] == 1.0, N(n))
    check('  the old crackle area stays erased', all(b == 0xFF for b in fl[OV.TBL_START:OV.CODE_END]))
    check('  patchrm: no overrun there, its removal leaves flames alone', not patchrm.overrun_in(fl, A)
          and not patchrm.remove_overrun(bytearray(fl), A))
    d = bytearray(fl); patchrm.strip(d, A, {'overrun', 'rotidle'}, dict(core.state(d, A), overrun=True, rotidle=True))
    check('  patchrm.strip with "overrun" asked: flames left alone', d == fl, [hex(i) for i in range(len(d)) if d[i] != fl[i]][:4])
    emulate('flames', fl, A, 'coil')
    again, _ = build(fl, A, flames=FLB); check('flames: saving again changes nothing', again == fl)
    keep = bytearray(fl); core.patch(keep, A, cut=None); check('flames: kept when not asked about', keep == fl)
    # flames asked for but refused: the file exactly as a save without flames
    for what, kw in (('decat not ticked', dict(flames={})), ('long orange without the per-firing cut', dict(flames=dict(FLB, STYLE=1.0)))):
        r, n = build(ov, A, **kw)
        check(f'flames refused ({what}): the file as a save without flames', r == ov and not flames.installed(r, A),
              [hex(i) for i in range(len(r)) if r[i] != ov[i]][:4])
        check('  says why', any(x.startswith('flames not added') for x in n), N(n))
    e = flames.Emu(fl, A); r = e.request(bytes([1, 0x7A, 0x7B, 0x7C])); p = flames.parse(r)
    check('flames swap: PIDs 7A-7C answer', sorted(p) == [0x7A, 0x7B, 0x7C] and [len(p[k]) for k in sorted(p)] == [2, 2, 1]
          and r == b'\x41' + b''.join(bytes([k]) + p[k] for k in (0x7A, 0x7B, 0x7C)), r.hex(' '))
    nei, n = build(fl, A, flames=False); s = core.state(nei, A)
    check('flames out: gone', not flames.installed(nei, A) and not s['overrun'] and s.get('flames') is None, N(n))
    check('  the file without them is back', nei == ov, [hex(i) for i in range(len(nei)) if nei[i] != ov[i]][:4])
    # launch pops taken out on their own with flames in front of them: flames go too, so nothing calls erased flash
    # (the per-firing cut is taken out around it, as NC Patcher does)
    for what, kw in (('clean blue', dict(pops=True, flames=FLB)), ('long orange, per-firing cut', dict(chain=True, pops=True, flames=dict(FLB, STYLE=1.0)))):
        both, _ = build(rom, A, **kw); d = bytearray(both); cutchain.unchain(d, A); shiftctl.remove(d, A)
        hooked = flames.installed(d, A) and any(lcpop.AREA <= u32(d, a) < lcpop.AREA_END for a in (flames.PREV_FUEL, flames.PREV_CHAIN, flames.PREV_SUP))
        lcpop.remove(d, A)
        stray = [hex(a) for a in range(0, len(d), 4) if (lcpop.AREA <= u32(d, a) < lcpop.AREA_END or flames.AREA <= u32(d, a) < flames.AREA_END)
                 and u32(rom, a) != u32(d, a) and not (lcpop.AREA <= a < lcpop.AREA_END or flames.AREA <= a < flames.AREA_END)]
        check(f'launch pops removed with flames ({what}) in front: flames out first, nothing points into either area', hooked
              and not lcpop.installed(d, A) and not flames.installed(d, A) and not stray and u32(d, A['dfco_lit']) == A['dfco_routine'], stray[:4])
        r, _ = build(both, A, **dict(kw, pops=False)); s = core.state(r, A)                  # as NC Patcher does it: a save
        stray = [hex(a) for a in range(0, len(r), 4) if lcpop.AREA <= u32(r, a) < lcpop.AREA_END and not lcpop.AREA <= a < lcpop.AREA_END]
        check(f'launch pops unticked in a save ({what}): out, flames and the shift controller stay, nothing points into its area',
              not s.get('lcpop') and s.get('flames') and s.get('shiftctl') and not stray
              and all(b == 0xFF for b in r[lcpop.AREA:lcpop.AREA_END]), stray[:4])
    # NC Flash: the tables, under their own category
    import tempfile
    keep_data = core.DATA
    with tempfile.TemporaryDirectory() as t:
        core.DATA = t
        try: x = open(core.defs_source(A), encoding='utf-8').read()
        finally: core.DATA = keep_data
    check('flames tables in the NC Flash definitions, category "Exhaust - Flames"', all(
        f'address="{a:x}"' in x for a in flames.TBL.values()) and x.count('category="Exhaust - Flames"') == len(flames.TBL)
        and 'Exhaust - Heat Guard' in x and 'Launch Pops' in x)


def other(name, rom, A):
    want = dict(igncut={'FS': 5500.0}, revmatch={'EN': 1.0} if core.rev_offered(A) else None, overrun=None,      # (the crackle is withdrawn)
                obd=core.obdpid_available(rom, A), cut='dwell')
    a = bytearray(rom); PLAIN(a, A, **want)
    for m, w in ((fsplus, FS), (lcpop, {}), (shiftctl, {}), (heatguard, {}), (cutchain, True), (livesw, {}), (flames, FLB)): ST[m]['want'] = w
    try: b = bytearray(rom); core.patch(b, A, **want)
    finally:
        for m in ST: ST[m]['want'] = None if 'want' in ST[m] else None
    # the shift controller, and with it heat guard and flames, go into every calibration that has its addresses;
    # the COP-coil-hook add-ons stay LFJ1EE's (this test asks for the dwell cut)
    ported = shiftctl.supported(A) and bool(want['revmatch'])
    exp = {'shiftctl', 'heatguard', 'flames'} if ported and flames.supported(A) else {'shiftctl'} if ported else set()
    if ported and livesw.supported(A): exp.add('livesw')
    got = {k for k in KEYS if core.state(b, A).get(k)}
    check(f'{name}: the add-ons it supports go in, no other', got == exp, got ^ exp or '')
    for m in ST: ST[m]['want'] = False
    try: c = bytearray(b); core.patch(c, A, **want)
    finally:
        for m in ST: ST[m]['want'] = None
    got = {k for k in KEYS if core.state(c, A).get(k)} - REV
    check(f'{name}: add-ons taken out: its own patches are the same as without them', got == set() and (c == a or ported),
          [hex(i) for i in range(len(c)) if c[i] != a[i]][:4] if not ported else got or '')
    check(f'{name}: the fixed flat shift RPM is kept', core.state(b, A)['ig']['FS'] == 5500.0)


def flash_areas(A, mods):
    """[(name, start, end)] of these add-ons' flash on this calibration (some sit elsewhere on newer software)"""
    out = [(k, *v) for k, v in core.RV.LY.FLASH.items()]
    for m in mods:
        if not m.supported(A): continue
        N = m.where(A) if hasattr(m, 'where') and not hasattr(m, 'AREA') else m
        out.append((m.__name__, N.AREA, N.AREA_END))
        if m is multimap: out.append(('99 set', N.ALT, N.ALT_END))
        if m is livesw: out.append(('live switches, romdrop file', m.ROMDROP_AREA, m.ROMDROP_AREA + N.AREA_END - N.AREA))
        if m is shiftctl: out.append(('flat-foot upshift', m.FT_AREA, m.FT_END))
    if cutchain.supported(A): out.append(('cutchain', 0xFB400, 0xFB480))
    return sorted(out, key=lambda x: x[1])


def overlaps(areas):
    return [(x, y) for x, y in zip(areas, areas[1:]) if x[2] > y[1] and not (x[0] in core.RV.LY.FLASH and y[0] in core.RV.LY.FLASH)]


def areas():
    bad = {A['cal']: b for A in core.AD.known() if (b := overlaps(flash_areas(A, (fsplus, lcpop, shiftctl, heatguard, flames, livesw, multimap))))}
    check('flash areas do not overlap, on any calibration', not bad, bad or '')


def free_ids():
    """flames' PIDs and keep-alive RAM: no other add-on here uses them"""
    used = set(shiftctl.PIDS) | set(heatguard.PIDS) | set(lcpop.HZ_PIDS) | {lcpop.PID, livesw.PID_OV, livesw.PID_ARM, livesw.PID_STATUS,
            livesw.cmd_ov(0), livesw.cmd_ov(1)} | {livesw.cmd_switch(n, o) for n in livesw.NAMES for o in (0, 1)} | \
        {livesw.cmd_lc_rpm(r) for r in livesw.LC_RPMS} | {livesw.cmd_decel(v) for v in livesw.DECELS} | \
        {livesw.cmd_ov_dur(d) for d in livesw.OV_DURS} | {livesw.cmd_ov_str(p) for p in livesw.OV_STRS} | \
        {multimap.PID_ARM, multimap.PID_95, multimap.PID_99, multimap.PID_STATUS} | {p for lo, hi in lcpop.OB.RANGES for p in range(lo, hi + 1)}
    check('flames PIDs are free', not set(flames.PIDS) & used, sorted(hex(p) for p in set(flames.PIDS) & used) or '')
    ram = [('livesw', livesw.K, livesw.K + 0x40), ('multimap', multimap.REQ, multimap.ACT + 8), ('lcpop', lcpop.S, lcpop.S + 0x20),
           ('shiftctl', shiftctl.S, shiftctl.S_END), ('heatguard', heatguard.S, heatguard.S_END)]
    bad = [n for n, lo, hi in ram if lo < flames.S_END and flames.S < hi]
    check('flames RAM is not another add-on\'s', not bad, bad or '')


class FakeElm:
    """answers like a genuine ELM327 (echo off, headers off, spaces off)"""
    def __init__(self, port, baud): self.b = b''; self.baud = baud
    def purge(self): self.b = b''
    def close(self): pass
    def read(self, k=256): b, self.b = self.b, b''; return b
    def write(self, b):
        c = b.decode().strip(); a = 'OK'
        if c == '': a = ''
        elif c in ('ATI', 'ATZ'): a = 'ELM327 v1.5'
        elif c == '0100': a = 'SEARCHING...\r4100BE3FA813'
        elif c == '010C0D': a = '410C0FA00D32'
        elif c == '0904': a = '013\r0:49040 1303030'.replace(' ', '') + '\r1:30303030303030\r2:30303030303031'
        elif c == '22A211': a = '7F2278\r62A21101'
        elif not c.startswith('AT'): a = 'NO DATA'
        self.b = (a + '\r\r>').encode()


def elm():
    import elm327
    real, elm327.Serial = elm327.Serial, FakeElm
    try:
        e = elm327.Elm327('COM9'); e.open(); check('ELM327: found', e.version() == 'ELM327 v1.5 on COM9', e.version())
        e.connect_iso15765(); check('ELM327: a reply', e.request(b'\x01\x0C\x0D') == bytes.fromhex('410C0FA00D32'))
        check('ELM327: a long reply put together', (e.request(b'\x09\x04') or b'')[:2] == b'\x49\x04' and len(e.request(b'\x09\x04')) == 0x13)
        check('ELM327: "wait" skipped', e.request(b'\x22\xA2\x11') == bytes.fromhex('62A21101'))
        check('ELM327: no data / too long to send: none', e.request(b'\x01\x55') is None and e.request(bytes(8)) is None); e.close()
    finally: elm327.Serial = real
    class App:
        def refresh_devices(self): pass
    import j2534
    keep = j2534.list_devices, j2534.PassThru; ports, elm327.list_ports = elm327.list_ports, lambda: [('COM4', 'x')]
    try:
        elm327.install(App()); d = [x for x in j2534.list_devices() if x['vendor'] == 'ELM327']
        check('ELM327: in the interface list', len(d) == 1 and isinstance(j2534.PassThru(d[0]['dll']), elm327.Elm327), d)
    finally: j2534.list_devices, j2534.PassThru = keep; elm327.list_ports = ports; j2534._elm_installed = False


if __name__ == '__main__':
    if len(sys.argv) < 2: sys.exit(__doc__)
    areas(); free_ids()
    if os.name == 'nt': elm()
    for p in sys.argv[1:]:
        rom = core.read_rom(p); cal, A = core.guess_cal(rom)
        if A is None: print('---', os.path.basename(p), cal or '?', '(a calibration NC Patcher has no port for: skipped)'); continue
        A, _ = core.with_switches(A)
        print('---', os.path.basename(p), cal); lfj1ee(rom, A) if cal == 'LFJ1EE' else other(cal, rom, A)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}'); sys.exit(1 if fails else 0)
