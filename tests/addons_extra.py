"""The LFJ1EE extras added from 1.3 on: TC launch profile, torque-demand pedal, ECU torque PIDs, injector learning,
torque reserve and fast spark, fuel cutoff switch, ghost cam, radiator fan override, engine care, temperature gauge
scale, and the live tuning file on its own. Built in whole files the way NC Patcher builds them.

usage:  python tests/addons_extra.py <stock LFJ1EE .bin> [more .bin ...]

LFJ1EE: each extra goes in with the patches it needs, its self-test passes, saving again changes nothing, and taking it
out gives the file without it back. Other calibrations: none of them goes in. Also: their flash areas don't overlap
each other, the other add-ons or the core patches, and their OBD PIDs are not another add-on's. Exit code 1 on a failure.
"""
import os, sys, time

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.join(REPO, 'app'))
import core                                                    # noqa: E402
import patchrm, fsplus, tcprof, tqdemand, tqlog, injlearn, lcpop, shiftctl, flames, heatguard, cutchain, sparkres, \
    livetune, livesw, multimap, crankcut, ghostcam, fanctl, enginecare, tempgauge      # noqa: E402
MODS = (patchrm, fsplus, tcprof, tqdemand, tqlog, injlearn, lcpop, shiftctl, flames, heatguard, cutchain, sparkres,
        livetune, livesw, multimap, crankcut, ghostcam, fanctl, enginecare, tempgauge)      # the order the app attaches them
ST = {m: m.attach_core() for m in MODS}
NEW = (tcprof, tqdemand, tqlog, injlearn, sparkres, crankcut, ghostcam, fanctl, enginecare, tempgauge)
KEYS = {tcprof: 'tcp', tqdemand: 'tqd', tqlog: 'tqlog', injlearn: 'injl', sparkres: 'sparkres', crankcut: 'crankcut',
        ghostcam: 'ghostcam', fanctl: 'fanctl', enginecare: 'enginecare', tempgauge: 'tempgauge', livetune: 'ltune'}
fails = []


def check(name, ok, info=''):
    print(('ok    ' if ok else 'FAIL  ') + name + (f'  {info}' if info != '' else ''), flush=True)
    if not ok: fails.append(name)


def build(rom, A, want, tc=True):
    """want: {module: its want value}; every other add-on taken out (tqlog: False)"""
    r = bytearray(rom)
    for m in MODS: ST[m]['want'] = False if 'want' in ST[m] else None
    ST[fsplus]['want'] = dict(fsplus.DEFAULTS, BEN=0.0, SMEN=0.0)
    for m in (tcprof, tqdemand, livetune): ST[m]['want'] = None; ST[m]['drop'] = True     # unticked in the app: taken out with its settings
    for m, w in want.items(): ST[m]['want'] = w; ST[m].pop('drop', None)
    try:
        ig = {'LAUNCH': 4000.0, 'FS': 6500.0}
        tcv = dict(core.TC.DEFAULTS, EN=1.0) if tc and core.tc_available(A) else False
        notes = core.patch(r, A, ig, {'EN': 1.0, 'UPEN': 1.0, 'ASEN': 1.0}, None, tc=tcv, obd=True)
    finally:
        for m in MODS: ST[m]['want'] = None
        for m in (tcprof, tqdemand, livetune): ST[m].pop('drop', None)
        ST[tqlog]['want'] = True
    return r, notes


def has(r, A):
    s = core.state(r, A)
    return {m.__name__ for m, k in KEYS.items() if s.get(k)}


CASES = (
    ('TC launch profile', {tcprof: dict(tcprof.DEFAULTS, EN=1.0)}, {'tcprof'}),
    ('torque-demand pedal', {tqdemand: dict(tqdemand.DEFAULTS)}, {'tqdemand'}),
    ('ECU torque PIDs', {tqlog: True}, {'tqlog'}),
    ('injector learning', {injlearn: True}, {'injlearn'}),
    ('torque reserve and fast spark', {shiftctl: dict(shiftctl.DEFAULTS), sparkres: dict(sparkres.DEFAULTS)}, {'sparkres'}),
    ('fuel cutoff switch', {cutchain: True, livesw: {}, crankcut: True}, {'crankcut'}),
    ('ghost cam', {ghostcam: {}}, {'ghostcam'}),
    ('radiator fan override', {fanctl: True}, {'fanctl'}),
    ('engine care', {enginecare: {}}, {'enginecare'}),
    ('temperature gauge scale', {tempgauge: {}}, {'tempgauge'}),
    ('all of them', {tcprof: dict(tcprof.DEFAULTS, EN=1.0), tqdemand: dict(tqdemand.DEFAULTS), tqlog: True, injlearn: True,
                     shiftctl: dict(shiftctl.DEFAULTS), sparkres: dict(sparkres.DEFAULTS), cutchain: True, livesw: {},
                     crankcut: True, ghostcam: {}, fanctl: True, enginecare: {}, tempgauge: {}},
     {'tcprof', 'tqdemand', 'tqlog', 'injlearn', 'sparkres', 'crankcut', 'ghostcam', 'fanctl', 'enginecare', 'tempgauge'}))


def lfj1ee(rom, A):
    t0 = time.time()
    plain, _ = build(rom, A, {})
    check('nothing asked for: none of them in the file', has(plain, A) == set(), has(plain, A))
    for name, want, exp in CASES:
        r, notes = build(rom, A, want)
        got = has(r, A)
        check(f'{name}: added, and nothing else of these', got == exp, (got ^ exp) or ascii(notes))
        again, _ = build(r, A, want); check(f'{name}: saving again changes nothing', again == r)
        res = core.emulate(bytes(r), A, [])
        for k, v in res.items():
            line, bad = v if isinstance(v, tuple) else (v, [])
            check(f'{name}: self-test {k}', line == 'ALL PASS' and not bad, list(bad)[:3] if line != 'ALL PASS' else '')
        base = {m: w for m, w in want.items() if m not in NEW}
        out, _ = build(r, A, base); ref, _ = build(rom, A, base)
        check(f'{name}: taken out, the file without it is back', out == ref, [hex(i) for i in range(len(out)) if out[i] != ref[i]][:4])
    tuning_file(rom, A)
    print(f'      {time.time() - t0:.0f} s')


def tuning_file(rom, A):
    """live tuning: a file of its own, with no other patch"""
    def make(src, on):
        r = bytearray(src)
        for m in MODS: ST[m]['want'] = False if 'want' in ST[m] else None
        for m in (tcprof, tqdemand, livetune): ST[m]['want'] = None; ST[m]['drop'] = True
        if on: ST[livetune]['want'] = {}; ST[livetune].pop('drop')
        try: core.patch(r, A, None, None, None, tc=None, obd=False)
        finally:
            for m in MODS: ST[m]['want'] = None
            for m in (tcprof, tqdemand, livetune): ST[m].pop('drop', None)
            ST[tqlog]['want'] = True
        return r
    r = make(rom, True)
    check('live tuning: in the file, and nothing else of these', has(r, A) == {'livetune'}, has(r, A))
    line, bad = core.emulate(bytes(r), A, [])['livetune']
    check('live tuning: self-test', line == 'ALL PASS' and not bad, list(bad)[:3] if line != 'ALL PASS' else '')
    check('live tuning: saving again changes nothing', make(r, True) == r)
    check('live tuning: taken out, the file without it is back', make(r, False) == make(rom, False))


def other(name, rom, A):
    every = dict(CASES[-1][1])
    exp = {m.__name__ for m in NEW if m.supported(A)}
    r, _ = build(rom, A, every)
    check(f'{name}: the ones it supports go in, no other', has(r, A) == exp, has(r, A) ^ exp or sorted(exp))
    for k, v in core.emulate(bytes(r), A, []).items():
        line, bad = v if isinstance(v, tuple) else (v, [])
        check(f'{name}: self-test {k}', line == 'ALL PASS' and not bad, list(bad)[:3] if line != 'ALL PASS' else '')
    out, _ = build(r, A, {}); ref, _ = build(rom, A, {})
    check(f'{name}: taken out, the file without them is back', out == ref, [hex(i) for i in range(len(out)) if out[i] != ref[i]][:4])
    if livetune.supported(A): tuning_file(rom, A)


def areas():
    from addons import flash_areas, overlaps
    mods = (tqlog, injlearn, sparkres, crankcut, ghostcam, fanctl, enginecare, tempgauge, fsplus, lcpop, shiftctl, heatguard, flames, livesw, multimap)
    bad = {}
    for A in core.AD.known():
        x = flash_areas(A, mods)
        if tcprof.supported(A): x += [('tcprof', tcprof.AREA, tcprof.AREA_END)]
        if tqdemand.supported(A): x += [('tqdemand code', tqdemand.CODE, tqdemand.CODE_END), ('tqdemand tables', tqdemand.TAREA, tqdemand.TAREA_END)]
        b = overlaps(sorted(x, key=lambda y: y[1]))
        if b: bad[A['cal']] = b
    check('flash areas do not overlap, on any calibration', not bad, bad or '')
    pids = {'tqlog': set(tqlog.PIDS), 'injlearn': set(injlearn.PIDS), 'sparkres': set(sparkres.PIDS), 'crankcut': {crankcut.PID_ST, crankcut.PID_ON, crankcut.PID_OFF}, 'shiftctl': set(shiftctl.PIDS),
            'heatguard': set(heatguard.PIDS), 'flames': set(flames.PIDS), 'lcpop': set(lcpop.HZ_PIDS) | {lcpop.PID},
            'ghostcam': {0xDB, 0xDC}, 'fanctl': {0x7F}, 'enginecare': set(enginecare.PIDS)}
    bad = [(a, b) for a in pids for b in pids if a < b and pids[a] & pids[b]]
    check('OBD PIDs are not shared', not bad, bad or '')


if __name__ == '__main__':
    if len(sys.argv) < 2: sys.exit(__doc__)
    areas()
    for p in sys.argv[1:]:
        rom = core.read_rom(p); cal, A = core.guess_cal(rom)
        if A is None: print('---', os.path.basename(p), cal or '?', '(no port: skipped)'); continue
        A, _ = core.with_switches(A)
        print('---', os.path.basename(p), cal); lfj1ee(rom, A) if cal == 'LFJ1EE' else other(cal, rom, A)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}'); sys.exit(1 if fails else 0)
