"""Run every emulator on one or more ROMs, with every patch the calibration supports installed.

usage:  python tests/run_all.py <stock or tuned .bin> [more .bin ...]

Each ROM is patched in memory exactly as NC Patcher would (ignition cut, rev-match, overrun, traction control,
and OBD live data, each where the calibration supports it), then every emulator for an installed patch runs on it: once
with the ignition cut that shortens the coil dwell (what NC Patcher builds), once with the old COP coil hook. The ROM files are never changed. Exit code 1 if anything fails.
"""
import os, sys

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.join(REPO, 'app'))
import core                                                    # noqa: E402

TESTS = (('igncut', 'igncut_emu.py'), ('revmatch', 'revemu.py'), ('overrun', 'overrun_emu.py'), ('tc', 'tc_emu.py'),
         ('rotidle', 'rotidle_emu.py'), ('obdpid', 'obdpid_emu.py'))


def run(path):
    rom = core.read_rom(path); cal, A = core.guess_cal(rom)
    name = os.path.basename(path)
    if not A:
        print(f'{name}: skipped, NC Patcher has no port for this calibration'); return None
    A, _ = core.with_switches(A)
    want = dict(igncut={},
                revmatch={} if core.rev_offered(A) else None,
                overrun={} if core.OV_ON and core.overrun_available(A) else None,     # (withdrawn: drive control's burble)
                tc={'EN': 1.0} if core.tc_available(A) else None,
                rotidle={'EN': 1.0} if core.RI.coil_addrs(A)[1] else None,
                obd=core.obdpid_available(rom, A))
    cuts = ['dwell'] + (['coil'] if core.RI.coil_addrs(A)[1] else [])
    return all([run_cut(name, cal, rom, A, dict(want), cut) for cut in cuts])


def run_cut(name, cal, rom, A, want, cut):
    r = bytearray(rom)
    try:
        core.patch(r, A, cut=cut, **want)
        if cut == 'dwell': A = core.dwell_addrs(A); want['rotidle'] = None
    except Exception as e:
        print(f'{name} ({cal}): could not patch: {type(e).__name__}: {e}'); return False
    want['obdpid'] = want.pop('obd')
    which = [t for key, t in TESTS if want.get(key) is not None and want[key] is not False]
    ok = True
    for t, (line, fails) in core.emulate(bytes(r), A, which).items():
        print(f'{name} ({cal}, {cut}) {t:16} {line}')
        for f in fails: print('    ' + f)
        ok &= line == 'ALL PASS' and not fails
    return ok


if __name__ == '__main__':
    if len(sys.argv) < 2: sys.exit(__doc__)
    results = [run(p) for p in sys.argv[1:]]
    skipped = results.count(None); results = [r for r in results if r is not None]
    if skipped: print(f'{skipped} ROM(s) skipped: calibration not ported')
    ok = bool(results) and all(results)
    print('ALL PASS' if ok else 'NOTHING TESTED' if not results else 'SOME FAILED')
    sys.exit(0 if ok else 1)
