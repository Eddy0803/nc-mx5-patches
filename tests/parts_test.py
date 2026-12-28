"""Parts of the apps that need no car, no window and no ROM file.   python tests/parts_test.py"""
import builtins, json, math, os, random, sys, tempfile, time, zlib

HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.dirname(HERE)
os.environ['APPDATA'] = tempfile.mkdtemp(prefix='ncparts_')
sys.path[:0] = [os.path.join(REPO, 'app')]
import core                                                                      # noqa: E402

fails = []


def check(what, ok, info=''):
    print(('ok    ' if ok else 'FAIL  ') + what + (f'  {info}' if info != '' and not ok else ''), flush=True)
    if not ok: fails.append(what)


# ---- a port made by an older NC Patcher doesn't hide what the bundled one of the same calibration has
AD = core.AD; ports = tempfile.mkdtemp(prefix='ncports_'); was = os.environ.get('NC_PORTS_DIR')
os.makedirs(ports + '/lf9web'); os.makedirs(ports + '/lfzzzz')
b = json.load(open(REPO + '/patches/lf9web/addresses.json', encoding='utf-8'))
old = {k: v for k, v in b.items() if k not in ('wheel_speeds', 'tc_ok', 'extras', 'eng_load')}; old['ect'] = '0xFFFF6D6C'
json.dump(old, open(ports + '/lf9web/addresses.json', 'w')); json.dump({**old, 'cal': 'LFZZZZ', 'id_offset': b['id_offset']}, open(ports + '/lfzzzz/addresses.json', 'w'))
want = AD.for_cal('LF9WEB'); os.environ['NC_PORTS_DIR'] = ports
got = AD.for_cal('LF9WEB'); own = AD.for_cal('LFZZZZ')
check('an own old port of a bundled calibration: everything the bundled one has', got == want, [k for k in want if got.get(k) != want[k]])
check('an own port of another calibration stays as it is', own['cal'] == 'LFZZZZ' and own.get('wheel_speeds') is None and own['ect'] == 0xFFFF6D6C)
got['clutch'] = 1; check('changing an address set leaves the next one alone', AD.for_cal('LF9WEB')['clutch'] != 1)
opened = []; op = builtins.open
builtins.open = lambda f, *a, **k: (opened.append(str(f)), op(f, *a, **k))[1]
try: AD.known()
finally: builtins.open = op
check('the bundled address sets are read once', len(opened) <= 4, f'{len(opened)} files')
if was is None: del os.environ['NC_PORTS_DIR']
else: os.environ['NC_PORTS_DIR'] = was

# ---- tables changed by hand: every patch in the file can follow
calls = []; keep = list(core.AFTER_EDIT); core.AFTER_EDIT[:] = [lambda r, A: calls.append(('a', A)), lambda r, A: r.__setitem__(0, 7)]
r = bytearray(4); core.after_edit(r, 'A'); core.AFTER_EDIT[:] = keep
check('after a table edit every add-on gets its turn', calls == [('a', 'A')] and r[0] == 7)
r = bytearray(4); core.after_edit(r, None); check('  unknown calibration: nothing to do', r == bytes(4))

# ---- live switches: the launch RPM as typed, or a word about it
import livesw as LW                                                             # noqa: E402
got = [LW.launch_rpm(la, 6900.0) for la in (4300.0, 2000.0, 1900.0, 0.0, 7200.0, float('nan'))]
check('live switches: launch RPM kept as typed', got == [4300, 2000, 2000, 6500, 6500, 6500], got)
check('  too low / over the limit: said', [bool(LW.launch_note(la, 6900.0)) for la in (0.0, 1900.0, 4300.0, 7200.0)] == [False, True, False, True])

# ---- torque map: a long stretch in one gear doesn't stall the window
import tqmap as T, vdyno as VD                                                   # noqa: E402
def motorway(minutes, gear=5, rnd=random.Random(1)):
    Gt = VD.DEFAULT_GEARING['GR'][gear - 1] * VD.DEFAULT_GEARING['FD']; r = VD.tyre_radius(VD.DEFAULTS['tyre']); rows, t = [], 0.0
    while t < minutes * 60:
        kmh = 110 + 8 * math.sin(t / 40) + 3 * math.sin(t / 9)
        rows.append((t, {VD.RPM: round(kmh / 3.6 * Gt / (2 * math.pi * r) * 240) / 4, VD.SPEED: round(kmh), 'Load %': 35 + 10 * math.sin(t / 11), VD.CLUTCH: 0, VD.ECU_TQ: 60.0}))
        t += 1 / 8 + rnd.uniform(-0.02, 0.02)
    return rows
def took(minutes):
    R = motorway(minutes); t = time.process_time(); s = T.samples(R); return time.process_time() - t, s
a, s4 = took(4); d, s16 = took(16)
check('torque map: four times the drive, about four times the work', d < 8 * max(a, 0.02) and len(s16) > 3 * len(s4), f'{a:.2f} s, {d:.2f} s')
check('  the same samples as with a search of the whole stretch', (len(s4), zlib.crc32(repr(s4).encode())) == (1915, 2833552122), len(s4))

# ---- problem reports: nothing of a path stays, also with an apostrophe in it; the text after a quoted one does
os.path.expanduser = lambda p, _o=os.path.expanduser: r'C:\Users\jane' if p == '~' else _o(p)
for line, want in ((r"Saved C:\Users\jane\Desktop\Jane Doe's ROMs\AB12 CDE tune.bin", 'Saved <path>'), (r"Saved D:\O'Brien MX5\car.bin", 'Saved <path>'),
                   (r"Saved \\NAS\share\Jane's\car.bin", 'Saved <path>'), (r"copy ~\Jane's\x.bin", 'copy <path>'),
                   (r"Permission denied: 'C:\Users\jane\Jane's\x' -> 'D:\y' failed", "Permission denied: '<path>' -> '<path>' failed"),
                   ('No access to "C:\\Jane\'s\\a b.bin" (13)', 'No access to "<path>" (13)')):
    check(f'report: {line}', core.scrub(line) == want, core.scrub(line))

# ---- "Why these limits?" describes the controller that goes into the file (cut out of ncpatcher.py as the phone does)
import shiftctl as SC                                                            # noqa: E402
with op(REPO + '/app/ncpatcher.py', encoding='utf-8') as f: src = f.read()
ns = {'core': core}; exec(src[src.index('def limits_text():'):src.index('class FeedbackDialog')], ns); t = ns['limits_text']()
D = SC.DEFAULTS; want = [f'{D["ASR"]:.0f} rpm', f'{D["ASM"]:.0f}%', f'{D["TU"]:g} s', f'{D["TD"]:g} s', f'{core.RV.CAP_AS:.0f}%', 'flat-foot', f'{D["PMU"]:.0f} Nm', f'{D["PMD"]:.0f} Nm']
check('Why these limits?: the shift controller\'s', not [w for w in want if w.lower() not in t.lower()] and 'test car' not in t and 'never cut' not in t, [w for w in want if w.lower() not in t.lower()])
import descriptions as DS                                                        # noqa: E402
tab = lambda name: type('T', (), {'name': name, 'category': 'c', 'scaling': type('S', (), {'min': None, 'max': None, 'units': 'rpm'})})
check('a patch\'s own value is not called a factory one', (DS.auto(tab('X - Y (custom patch)'))[:11], DS.auto(tab('X'))[:13]) == ('Patch value', 'Factory value'))

# ---- the settings file
for text in ('[]', 'null', '3', '{bad'):
    op(core.SETTINGS, 'w').write(text); check(f'a settings file holding {text}: none', core.settings() == {}, core.settings())
core.save_settings({'a': 1}); check('saved and read', core.settings() == {'a': 1})
def full(f, mode='r', *a, **k):
    h = op(f, mode, *a, **k)
    if 'w' in mode:
        def no(*a): raise OSError(28, 'No space left on device')
        class Full:
            __enter__ = lambda s: s; __exit__ = lambda s, *e: h.close(); write = lambda s, x: (h.close(), len(x))[1]; flush = close = no
        return Full()
    return h
builtins.open = full
try: core.save_settings({'a': 2}); said = False
except OSError: said = True
finally: builtins.open = op
check('the disk is full: an error, and the old settings are still there', said and core.settings() == {'a': 1}, (said, core.settings()))

print('ALL PASS' if not fails else f'{len(fails)} FAILED'); sys.exit(1 if fails else 0)
