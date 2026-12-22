"""Live switches in a file whose usual place is taken by romdrop's code: they go to 0xF3000 instead, answer, come out clean.
Without a romdrop file: the area its code uses is filled with other bytes.
usage: python tests/livesw_romdrop.py stock.bin      (LFJ1EE or a calibration with the live switches; writes no file)"""
import os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.abspath(sys.argv[1])
sys.path.insert(0, os.path.join(ROOT, 'app')); os.chdir(os.path.join(ROOT, 'app'))
import core, shiftctl, livesw as LS                                                      # noqa: E402
SH, st = shiftctl.attach_core(), LS.attach_core()
fails = []


def check(name, ok, info=''):
    print(('ok    ' if ok else 'FAIL  ') + name + (f'  {info}' if info != '' else ''), flush=True)
    if not ok: fails.append(name)


stock = bytes(core.read_rom(SRC)); cal, A = core.guess_cal(stock); A, _ = core.with_switches(A)
FILL = (0xFB9D0, 0xFC844)
for name, taken in (('stock', False), ('romdrop', True)):
    base = bytearray(stock)
    if taken: base[FILL[0]:FILL[1]] = b'\x5A' * (FILL[1] - FILL[0])
    def build(src, want):
        r = bytearray(src); st['want'] = want; SH['want'] = dict(shiftctl.DEFAULTS)
        try: notes = core.patch(r, A, dict(core.IG.DEFAULTS), dict(core.RV.DEFAULTS, BRK=A['brake']), None, None, obd=True, cut='dwell')
        finally: st['want'] = SH['want'] = None
        return r, notes
    A1 = core.dwell_addrs(A) if A.get('coil_lit') else A
    r, notes = build(base, {})
    N = LS.where(LS.placed(r, A1))
    check(f'{name}: in the file', LS.installed(r, A1), [n for n in notes if 'live switches' in n])
    check('  where', (N.AREA == LS.ROMDROP_AREA) == taken, f'{N.AREA:05X}')
    check('  the other code untouched', r[FILL[0]:FILL[1]] == base[FILL[0]:FILL[1]] or not taken)
    line, f = LS.selftest(r, A1); check('  self-test', line == 'ALL PASS', f[:3])
    check('  saved again: the same file', build(r, {})[0] == r)
    check('  taken out: the same as never added', build(r, False)[0] == build(base, False)[0])
print('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}')
sys.exit(bool(fails))
