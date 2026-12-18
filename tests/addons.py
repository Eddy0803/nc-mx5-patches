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
import patchrm, fsplus, lcpop, shiftctl, heatguard, cutchain, livesw, multimap      # noqa: E402
MODS = (patchrm, fsplus, lcpop, shiftctl, heatguard, cutchain, livesw, multimap)
ST = {m: m.attach_core() for m in MODS}                        # the order the app uses
fails = []


def check(name, ok, info=''):
    print(('ok    ' if ok else 'FAIL  ') + name + (f'  {info}' if info != '' else ''), flush=True)
    if not ok: fails.append(name)


def build(rom, A, fs=None, pops=False, shift=False, heat=False, chain=False, live=False, maps=False, cut='coil', patches=True):
    want = {fsplus: fs or dict(fsplus.DEFAULTS, BEN=0.0, SMEN=0.0, LCEN=0.0), lcpop: dict(lcpop.DEFAULTS) if pops else False, shiftctl: dict(shiftctl.DEFAULTS) if shift else False,
            heatguard: dict(heatguard.DEFAULTS) if heat else False, cutchain: chain, livesw: {} if live else False, multimap: maps}
    r = bytearray(rom)
    for m, w in want.items(): ST[m]['want'] = w
    try:
        ig = {'LAUNCH': 4000.0, 'FS': 6500.0}
        n = core.patch(r, A, *((ig, {'EN': 1.0, 'UPEN': 1.0, 'ASEN': 1.0}, {'EN': 1.0}) if patches else (None,) * 3), obd=True if patches else None, cut=cut)
    finally:
        for m in want: ST[m]['want'] = None
    return r, n


def emulate(name, r, A, cut):
    s = core.state(r, A)
    if cut == 'dwell': A = core.dwell_addrs(A)                 # as the app tests such a file
    which = [t for k, t in (('igncut', 'igncut_emu.py'), ('revmatch', 'revemu.py'), ('overrun', 'overrun_emu.py'), ('tc', 'tc_emu.py'), ('obdpid', 'obdpid_emu.py')) if s.get(k)]
    for t, v in core.emulate(bytes(r), A, which).items():
        line, bad = v if isinstance(v, tuple) else (v, [])
        check(f'{name}: {t}', line == 'ALL PASS' and not bad, list(bad)[:3] if line != 'ALL PASS' else '')


FS = dict(fsplus.DEFAULTS, BEN=1.0, SMEN=1.0)
COMBOS = {
    'shift controller': (dict(shift=True), ('shiftctl',)),
    'shift controller, dwell cut': (dict(shift=True, heat=True, cut='dwell'), ('shiftctl', 'heatguard')),
    'per-firing cut': (dict(chain=True), ('cutchain',)),
    'per-firing cut + brap + smart flat shift': (dict(chain=True, fs=FS), ('cutchain', 'fsx')),
    'per-firing cut + launch pops': (dict(chain=True, pops=True, heat=True), ('cutchain', 'lcpop', 'heatguard')),
    'live switches': (dict(chain=True, live=True), ('cutchain', 'livesw')),
    'everything': (dict(fs=FS, pops=True, shift=True, heat=True, chain=True, live=True, maps=True),
                   ('fsx', 'lcpop', 'shiftctl', 'heatguard', 'cutchain', 'livesw', 'multimap'))}
KEYS = ('fsx', 'lcpop', 'shiftctl', 'heatguard', 'cutchain', 'livesw', 'multimap')


def lfj1ee(rom, A):
    t0 = time.time()
    base, _ = build(rom, A)
    check('no add-on asked for: none in the file', not any(core.state(base, A).get(k) for k in KEYS))
    for name, (kw, want) in COMBOS.items():
        r, notes = build(rom, A, **kw); s = core.state(r, A)
        check(f'{name}: added, and nothing else', {k for k in KEYS if s.get(k)} == set(want), {k for k in KEYS if s.get(k)} ^ set(want) or '')
        again, _ = build(r, A, **kw); check(f'{name}: saving again changes nothing', again == r)
        keep = bytearray(r); core.patch(keep, A, cut=None); check(f'{name}: kept when not asked about', keep == r)
        out, _ = build(r, A, cut=kw.get('cut', 'coil')); plain, _ = build(rom, A, cut=kw.get('cut', 'coil'))
        check(f'{name}: taken out, the file without add-ons is back', out == plain, [hex(i) for i in range(len(out)) if out[i] != plain[i]][:4])
        emulate(name, r, A, kw.get('cut'))
    print(f'      {time.time() - t0:.0f} s')


def other(name, rom, A):
    want = dict(igncut={'FS': 5500.0}, revmatch={'EN': 1.0} if core.rev_available(A) else None, overrun={} if core.overrun_available(A) else None,
                obd=core.obdpid_available(rom, A), cut='dwell')
    a = bytearray(rom); PLAIN(a, A, **want)
    for m, w in ((fsplus, FS), (lcpop, {}), (shiftctl, {}), (heatguard, {}), (cutchain, True), (livesw, {})): ST[m]['want'] = w
    try: b = bytearray(rom); core.patch(b, A, **want)
    finally:
        for m in ST: ST[m]['want'] = None if 'want' in ST[m] else None
    check(f'{name}: no add-on goes in, its own patches are the same', a == b)
    check(f'{name}: the fixed flat shift RPM is kept', core.state(b, A)['ig']['FS'] == 5500.0)


def areas():
    A = [(m.__name__, m.AREA, m.AREA_END) for m in (fsplus, lcpop, shiftctl, heatguard, livesw, multimap)] + [('99 set', multimap.ALT, multimap.ALT_END), ('cutchain', 0xFB400, 0xFB480)] + \
        [(k, *v) for k, v in core.RV.LY.FLASH.items()]
    A.sort(key=lambda x: x[1]); bad = [(x, y) for x, y in zip(A, A[1:]) if x[2] > y[1] and not (x[0] in core.RV.LY.FLASH and y[0] in core.RV.LY.FLASH)]
    check('flash areas do not overlap', not bad, bad or '')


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
    areas()
    if os.name == 'nt': elm()
    for p in sys.argv[1:]:
        rom = core.read_rom(p); cal, A = core.guess_cal(rom); A, _ = core.with_switches(A)
        print('---', os.path.basename(p), cal); lfj1ee(rom, A) if cal == 'LFJ1EE' else other(cal, rom, A)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}'); sys.exit(1 if fails else 0)
