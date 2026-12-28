"""Emulate traction control v2 (0xFE800, wheel slip), chained in front of rev-match / the factory pedal copy: logic checks,
the chain with rev-match, install order / removal / v1 upgrade, and a closed-loop wheelspin simulation.
usage: tc_emu.py rom_with_tc.bin"""
import sys, struct, os

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sh2emu import f2b, b2f, CPU, Rom, load
AD, TC, RV, IG = load('addrs'), load('build_tc'), load('build_revmatch'), load('build_igncut')

with open(sys.argv[1], 'rb') as f: rom = Rom(f.read())
TQEN_FILE = bytes(rom[TC.TQ_TBL:TC.TQ_TBL + 4])      # the prototype switch as saved; the pedal-method tests run with it off
if TQEN_FILE != bytes([0xFF]) * 4: rom[TC.TQ_TBL:TC.TQ_TBL + 4] = bytes(4)
A = AD.for_rom(rom)
if TC.installed(rom, A) and not load('build_rotidle').coil_hook_present(rom): A = AD.dwell(A)       # the shared-dwell cut
OVR = A.get('pedal_override')
DUAL = TC.dual(A)                 # two-path software: TC has a second entry (0xFE9C0) for the second task list

class TCPU(CPU):
    # the factory pedal copy where it has an override: the plain copy. The ignition cut's overheat cap: not tested here
    # (spark() runs at 3000 rpm, far below any cut point)
    stubs = {IG.OH_CODE: lambda c: c.PR}
    if OVR: stubs[A['pedal_copy']] = lambda c: c.wmem(A['pedal_out'], c.mem(A['pedal_in'], 4)) or c.PR
    if OVR and DUAL: stubs[A['pedal_copy2']] = lambda c: c.wmem(A['pedal_out'], c.mem(A['pedal_in2'], 4)) or c.PR

ok = True
def check(name, cond, info=''):
    global ok; ok &= bool(cond); print(f'{"PASS" if cond else "FAIL"}  {name} {info}')

# ---------- static: chain, tables, install order, removal ----------
nxt = TC.next_target(rom, A)
check('TC in the task slot (task literals -> 0xFE800)', TC.installed(rom, A),
      f'-> 0x{struct.unpack_from(">I", rom, A["task_literals"][0])[0]:05X}')
# rotational idle air may sit between TC and rev-match / the factory copy
_ri = None
try:
    _ri = load('build_rotidle')
except Exception:
    pass
_ri_entry = _ri.assemble_task(A)[1] if _ri and _ri.air_available(A) else None
_under_ok = {A['pedal_copy'], TC.REVMATCH}
if _ri_entry is not None:
    _under_ok.add(_ri_entry)
check('TC calls rev-match, rotational-idle air, or the factory pedal copy underneath', nxt in _under_ok, f'NEXT 0x{nxt:05X}')
if nxt == _ri_entry:
    _air_next = struct.unpack_from('>I', rom, _ri.TASK_NEXT)[0]
    check('air task under TC calls rev-match or the factory pedal copy', _air_next in (A['pedal_copy'], TC.REVMATCH),
          f'AIR_NEXT 0x{_air_next:05X}')
SPL = AD.spark_info(A)['term_lit']; IGR = IG.assemble(A)[2]
check('TC code is this version (scaled intervention, table layout 3) and the timing hook is in front of the ignition cut',
      bytes(rom[TC.SPK:TC.SPK + len(TC.assemble_spark(A)[0])]) == TC.assemble_spark(A)[0] and struct.unpack_from('>I', rom, SPL)[0] == TC.SPK
      and bytes(rom[TC.CODE:TC.CODE + len(TC.assemble(A))]) == TC.assemble(A)
      and rom[TC.TBL['VER']] == TC.VERSION)
check('ignition cut installed (TC cuts spark through it)', bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A))
c = bytearray(rom); TC.install(c, A=A); check('reinstalling TC changes nothing (settings kept)', c == rom)
if DUAL:
    nxt2 = struct.unpack_from('>I', rom, TC.NEXT2)[0]
    _under2 = {A['pedal_copy2'], TC.REVMATCH2}
    _ri_entry2 = _ri.assemble_task(A)[2] if _ri and _ri.air_available(A) else None
    if _ri_entry2 is not None:
        _under2.add(_ri_entry2)
    check('two-path: second task list -> TC second entry, which calls the second copy, air, or rev-match second entry',
          all(struct.unpack_from('>I', rom, x)[0] == TC.ENTRY2 for x in A['task_literals2']) and nxt2 in _under2
          and (nxt2 == TC.REVMATCH2) == (nxt == TC.REVMATCH)
          and (_ri_entry2 is None or (nxt2 == _ri_entry2) == (nxt == _ri_entry))
          and bytes(rom[TC.ENTRY2:TC.ENTRY2 + len(TC.assemble2(A))]) == TC.assemble2(A),
          f'NEXT2 0x{nxt2:05X}')
    if nxt2 == _ri_entry2:
        _air_next2 = struct.unpack_from('>I', rom, _ri.TASK_NEXT2)[0]
        check('two-path: air task under TC second entry calls rev-match2 or second copy',
              _air_next2 in (A['pedal_copy2'], TC.REVMATCH2), f'AIR_NEXT2 0x{_air_next2:05X}')
c = bytearray(rom); TC.remove(c, A); t = struct.unpack_from('>I', c, A['task_literals'][0])[0]
check('removing TC puts the slot back to what ran underneath', t == nxt and all(b == 0xFF for b in c[TC.CODE:TC.CODE_END])
      and all(b == 0xFF for b in c[TC.TBL_START:TC.TBL_END]) and all(b == 0xFF for b in c[TC.SPK:TC.SPK_END])
      and struct.unpack_from('>I', c, SPL)[0] == IGR
      and (not DUAL or all(struct.unpack_from('>I', c, x)[0] == nxt2 for x in A['task_literals2'])))
if nxt == TC.REVMATCH:
    keep = bytes(c[0xFE300:0xFE380]); c2 = bytearray(c); TC.install(c2, A=A)
    check('TC removed and installed again: rev-match untouched, chain back', c2[0xFE300:0xFE380] == keep and TC.next_target(c2, A) == TC.REVMATCH)
    c3 = bytearray(rom); RV.install(c3, A=A)
    check('rev-match reinstalled on a TC file: goes under TC (NEXT), TC kept, nothing else changed', c3 == rom)
c = bytearray(rom); IG.install(c, A=A); check('ignition cut reinstalled: TC and its timing hook untouched', c == rom and c[TC.TBL_START:TC.TBL_END] == rom[TC.TBL_START:TC.TBL_END]
                                             and c[TC.CODE:TC.CODE_END] == rom[TC.CODE:TC.CODE_END] and TC.installed(c, A))
# upgrade from v1 (rev-rise detection, 0.9.29-0.9.30): Enable and user-changed pedal kept, the rest v2 defaults, v1 tables erased
# (v1 only ever existed on single-path calibrations; on two-path ones 0xFE3B8 is NEXT2)
def v1_upgrade_check():
    c = bytearray(rom)
    c[0xFE380:0xFE3BC] = b'\xFF' * 0x3C
    for a, v in ((0xFE380, 1.0), (0xFE384, 30.0), (0xFE388, 0.0055), (0xFE38C, 0.1), (0xFE390, 10.0), (0xFE394, 55.0),
                 (0xFE398, 2000.0), (0xFE3B8, 2500.0)): c[a:a + 4] = f2b(v)
    c[0xFE39C], c[0xFE39D], c[0xFE39E] = 18, 90, 40
    for i in range(6): c[0xFE3A0 + 4 * i:0xFE3A4 + 4 * i] = f2b(50.0)
    notes = TC.install(c, A=A); tv = TC.read_tables(c)
    check('v1 settings upgraded: on/off and a changed pedal kept, new settings at defaults, old tables erased',
          tv['EN'] == 1.0 and tv['PMIN'] == 55.0 and tv['SLIPKMH'] == TC.DEFAULTS['SLIPKMH'] and tv['LOCK'] == TC.DEFAULTS['LOCK']
          and tv['VER'] == TC.VERSION and all(abs(tv[k] - TC.DEFAULTS[k]) < 1e-6 for k in ('MAXACT', 'REST', 'TRET', 'CUTST', 'THR', 'KP', 'KI', 'KD'))
          and c[0xFE39C] == 0xFF and c[0xFE39F] == 0xFF and c[0xFE3A3] == 0xFF, str(notes))
# upgrade from v2 (0.9.31-0.9.41): slip / condition / lockout settings kept, its Hold erased, the new settings at defaults
c = bytearray(rom); c[TC.TBL['VER']] = 2; c[0xFE3A0:0xFE3B4] = bytes([0xFF]) * 0x14; c[0xFE39C] = 12
c[TC.TBL['SLIPKMH']:TC.TBL['SLIPKMH'] + 4] = f2b(4.5); c[TC.TBL['LOCK']] = 33
notes = TC.install(c, A=A); tv = TC.read_tables(c)
check('v2 upgraded: slip and lockout settings kept, Hold erased, new settings at defaults', tv['SLIPKMH'] == 4.5 and tv['LOCK'] == 33
      and tv['VER'] == TC.VERSION and c[0xFE39C] == 0xFF and all(abs(tv[k] - TC.DEFAULTS[k]) < 1e-6 for k in ('MAXACT', 'REST', 'TRET', 'CUTST', 'THR', 'KP', 'KI', 'KD')), str(notes))
# upgrade from v4 (0.9.42-0.9.51, timing / throttle together, cuts from 40 %): every setting kept, Throttle Start (an empty
# slot in v4) at its default; a Cut Start still at v4's default moves to the new one, a changed one is kept
def v4(cutst):
    c = bytearray(rom); c[TC.TBL['VER']] = 4; c[TC.TBL['THST']:TC.TBL['THST'] + 4] = b'\xFF' * 4
    c[TC.TBL['CUTST']:TC.TBL['CUTST'] + 4] = f2b(cutst); c[TC.TBL['TRET']:TC.TBL['TRET'] + 4] = f2b(4.5)
    notes = TC.install(c, A=A); return TC.read_tables(c), notes
tv, notes = v4(40.0); tv2, _ = v4(50.0)
check('v4 upgraded: settings kept, Throttle Start at default, an untouched Cut Start (40) moves to the new default; a changed one is kept',
      tv['VER'] == TC.VERSION and tv['TRET'] == 4.5 and tv['THST'] == TC.DEFAULTS['THST'] and tv['CUTST'] == TC.DEFAULTS['CUTST']
      and tv2['CUTST'] == 50.0 and tv2['THST'] == TC.DEFAULTS['THST'], str(notes))
c = bytearray(rom); TC.install(c, {'THST': 80.0, 'CUTST': 50.0}, A=A); tv = TC.read_tables(c)
check('Throttle Start above Cut Start is pulled down to it (throttle never comes after the cuts)', tv['THST'] == 50.0 and tv['CUTST'] == 50.0)
if DUAL: print('(v1 upgrade check: not applicable - v1 never existed on two-path calibrations)')
else: v1_upgrade_check()

# ---------- dynamic ----------
ram = bytearray(0x10000)
S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
R = lambda a, n: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
DT = 0.0055
ROMDROP_RAM = ((0xFFFFAC00, 0xFFFFAC0E), (0xFFFFAC18, 0xFFFFAC3C))   # romdrop's own RAM: never written by TC
WS = A['wheel_speeds']
enc = lambda kmh: struct.pack('>H', max(0, min(0xFFFD, int(round(kmh * 100 + 10000)))))
jit = [0]
LVL, ACC, FLAG = 0xFFFFAC49, 0xFFFFAC48, 0xFFFFAC4B

def tables(en=1.0, slipkmh=3.0, slippct=10.0, vmin=5.0, pmin=20.0, rpmmin=2000.0, lock=20, maxact=180, rest=30,
           tret=6.0, thst=30.0, cutst=65.0, thr=25.0, kp=1.0, ki=0.1, kd=0.5):
    for k, v in (('EN', en), ('SLIPKMH', slipkmh), ('SLIPPCT', slippct), ('VMIN', vmin), ('PMIN', pmin), ('RPMMIN', rpmmin),
                 ('TRET', tret), ('THST', thst), ('CUTST', cutst), ('THR', thr), ('KP', kp), ('KI', ki), ('KD', kd)):
        rom[TC.TBL[k]:TC.TBL[k] + 4] = f2b(v)
    for k, v in (('LOCK', lock), ('MAXACT', maxact), ('REST', rest)): rom[TC.TBL[k]] = v
    if nxt == TC.REVMATCH: rom[0xFE378:0xFE37A] = struct.pack('>H', 0)    # no clutch-hold delay for the rev-match check

def reset():
    ram[:] = bytes(0x10000)
    for a, b in ROMDROP_RAM: S(a, bytes([0xA5]) * (b - a))

def inputs(fl, fr, rl, rr, clutch=0, brake=0, pedal=80.0, rpm=4000.0, raw=None, frozen=False):
    """wheel speeds as the ABS unit sends them; they jitter by 0.01 km/h like real data unless frozen (CAN lost)"""
    if not frozen: jit[0] ^= 1
    S(WS, raw if raw is not None else enc(fl + 0.01 * jit[0]) + enc(fr) + enc(rl) + enc(rr))
    S(A['clutch'], bytes([clutch])); S(A['brake'], bytes([brake]))
    S(A['pedal_in'], f2b(pedal)); S(A['rpm'], f2b(rpm)); S(A['speed'], f2b((rl + rr) / 2))
    if DUAL: S(A['pedal_in2'], f2b(pedal))

ENTRY = [0]
def tick():
    """one task call; returns (cut flag, level 0..255, engine-side pedal)"""
    second = DUAL and ENTRY[0] % 2 == 1; ENTRY[0] += 1      # two-path software: alternate the two task lists
    c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; sp = c.r[15]; c.call(TC.ENTRY2 if second else 0xFE800)
    assert c.r[15] == sp, 'stack unbalanced'
    assert c.tr <= {0, 1, 2, 3, 15} and c.tf <= set(range(9)), (c.tr, c.tf)   # fr8: rev-match gearing
    return R(FLAG, 1)[0], R(LVL, 1)[0], b2f(R(A['pedal_out'], 4))

def run(calls, *w, **kw):
    out = []
    for _ in range(calls): inputs(*w, **kw); out.append(tick())
    return out
cuts = lambda o: [x[0] for x in o]
lvls = lambda o: [x[1] for x in o]
no_two = lambda f: all(not (f[i] and f[i + 1]) for i in range(len(f) - 1))

def spark(term=10.0):
    """the timing hook as the spark-advance sum calls it: returns fr1 (the ignition cut not cutting: rpm low)"""
    S(A['spark_term'], f2b(term)); S(A['rpm'], f2b(3000.0)); S(FLAG, bytes(1))   # a skipped call: only TC's timing pull
    c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(TC.SPK); assert c.r[15] == 0xFFFFE000
    return c.fr[1]

tables(); reset()
o = run(200, 50, 50, 50, 50)
check('grip, straight: no intervention (level 0, no cut, pedal untouched, timing untouched)',
      sum(cuts(o)) == 0 and max(lvls(o)) == 0 and abs(o[-1][2] - 80.0) < 1e-4 and abs(spark() - 10.0) < 1e-6)
o = run(200, 50, 50, 57.5, 57.5); check('rears 7.5 km/h faster at 50 (allowed 3 + 10% = 8): no intervention', max(lvls(o)) == 0)
reset(); o = run(200, 46, 54, 47, 55); check('cornering: outer wheels 8 km/h faster than inner, each side gripping: none', max(lvls(o)) == 0)
# a sustained slip above allowed winds the PID up to full intervention (closed loop holds slip near target - see sim below).
# the actuators at full level: 1-in-2 spark cuts (never a full cut), capped timing pull and throttle.
reset(); o = run(170, 50, 50, 80, 80); L = o[-1][1]; f = cuts(o); pull = spark() - 10.0
check('big slip (rears 30 faster): full level, cut exactly 1 call in 2, never a full cut',
      L == 255 and abs(sum(f[20:]) / len(f[20:]) - 0.5) < 0.02 and no_two(f), f'ratio {sum(f[20:]) / len(f[20:]):.2f}')
check('  ... at full level: timing pull 6 deg, throttle -25%', abs(pull - 6.0) < 1e-3 and abs(o[-1][2] - 60.0) < 1e-3,
      f'pull {pull:.2f}, pedal {o[-1][2]:.2f}')
reset(); o = run(60, 50, 50, 60, 60)
check('a smaller slip (10 at 50, 25% over) also intervenes, never two cuts in a row', max(lvls(o)) > 0 and no_two(cuts(o)),
      f'max level {max(lvls(o))}')
reset(); f = cuts(run(20, 50, 50, 80, 50)); check('one rear spinning (left), other gripping: intervenes (per side)', sum(f) > 0)
reset(); f = cuts(run(20, 50, 50, 50, 80)); check('right rear spinning: intervenes', sum(f) > 0)
# release: the PID drops the level fast when grip returns - e goes negative, so P, D and the unwinding
# integral all drive it down
reset(); run(40, 50, 50, 80, 80); o = run(30, 50, 50, 50, 50); l = lvls(o); f = cuts(o)
n0 = l.index(0) if 0 in l else None
check('slip ends: PID releases to 0 within a few calls (not a slow ease-off), cuts stop at once, throttle/timing restored',
      n0 is not None and n0 <= 5 and sum(f) == 0 and abs(o[-1][2] - 80.0) < 1e-4 and abs(spark() - 10.0) < 1e-6,
      f'level 0 after {n0} calls')
# never two cuts in a row, whatever the slip does
import random; rnd = random.Random(7); reset(); f = []
for i in range(1500):
    inputs(50, 50, 50 + rnd.choice((0, 5, 9, 12, 16, 25, 40)), 50 + rnd.choice((0, 8, 30))); f.append(tick()[0])
check('random slip, 1500 calls: never two cuts in a row (never a full cut)', no_two(f) and sum(f) > 0, f'{sum(f)} cut calls')
# backstop
reset(); o = run(400, 50, 50, 80, 80); l = lvls(o); act = [x > 0 for x in l]
first_off = act.index(False) if False in act else None
check('slip that never ends (stuck sensor): after Max Time (180 calls, ~1 s) a Rest of 30 calls with no intervention',
      first_off == 180 and not any(act[180:211]) and act[211] and sum(cuts(o)[180:211]) == 0, f'first gap at {first_off}')
reset(); o = run(300, 50, 49, 50, 60); f = cuts(o)
check('one front sensor reading 10 km/h low: bounded, never two cuts in a row', no_two(f) and not all(x > 0 for x in lvls(o)[175:215]))
# conditions: everything to 0 at once
for name, kw, tb in [('clutch down', dict(clutch=1), {}), ('brake pressed', dict(brake=1), {}), ('pedal 15% (< 20)', dict(pedal=15.0), {}),
                     ('rpm 1800 (< 2000)', dict(rpm=1800.0), {}), ('Enable 0', {}, dict(en=0.0))]:
    tables(**tb); reset(); run(20, 50, 50, 80, 80) if not tb else None; o = run(30, 50, 50, 80, 80, **kw)
    check(f'spinning but {name}: nothing (level 0 at once)', sum(cuts(o)) == 0 and max(lvls(o)) == 0 and abs(spark() - 10.0) < 1e-6)
tables()
reset(); o = run(30, 3, 3, 15, 15); check('launch: fronts below 5 km/h: nothing', max(lvls(o)) == 0)
reset(); run(10, 50, 50, 50, 50, clutch=1); o = run(40, 50, 50, 80, 80); l = lvls(o)
check('clutch just released: lockout (20 calls, ~110 ms) then intervenes', max(l[:20]) == 0 and l[20] == 255, f'first at {next((i for i, x in enumerate(l) if x), None)}')
reset(); o = run(30, 50, 50, 70, 70, raw=enc(50) + enc(50) + b'\xFF\xFE' + enc(70)); check('a wheel speed invalid (FFFE): nothing', max(lvls(o)) == 0)
reset(); run(5, 50, 50, 80, 80); o = run(150, 50, 50, 80, 80, frozen=True)
check('wheel data frozen (CAN lost): stops within ~100 calls', o[-1][1] == 0 and o[-1][0] == 0)
# bad tables / RAM
for name, tb in [('Timing Pull NaN', dict(tret=float('nan'))), ('Throttle NaN', dict(thr=float('nan'))), ('Cut Start NaN', dict(cutst=float('nan'))),
                 ('Throttle Start NaN', dict(thst=float('nan'))),
                 ('Kp NaN', dict(kp=float('nan'))), ('Ki NaN', dict(ki=float('nan'))), ('Kd NaN', dict(kd=float('nan')))]:
    tables(**tb); reset(); o = run(60, 50, 50, 80, 80); f = cuts(o); s = spark()
    check(f'{name}: still bounded (no NaN timing or pedal, never two cuts in a row)', s == s and 10.0 <= s <= 16.0 and all(x[2] == x[2] and 40.0 <= x[2] <= 80.0 for x in o)
          and no_two(f), f'timing {s:.2f}, pedal {o[-1][2]:.2f}')
tables(tret=50.0, thr=90.0); reset(); o = run(60, 50, 50, 80, 80)
check('Timing Pull 50 / Throttle 90 in the tables: capped at 10 deg / 50%', abs(spark() - 10.0 - 10.0) < 1e-3 and abs(o[-1][2] - 40.0) < 1e-3)
tables(ki=0.0); reset(); hi = max(lvls(run(40, 50, 50, 80, 80))); l = lvls(run(60, 50, 50, 50, 50))
check('Ki 0 (pure PD): still intervenes on slip and releases to 0 when grip returns', hi > 0 and l[-1] == 0, f'peak {hi}, end {l[-1]}')
# staged intervention: timing first, then throttle, then spark cuts. A steady slip with Ki = Kd = 0 gives a steady level
# (Kp 1: level = slip / allowed - 1; allowed at 50 km/h = 3 + 10 % = 8 km/h)
def steady(slip):
    reset(); o = run(80, 50, 50, 50 + slip, 50 + slip); L = o[-1][1]
    return L * 100 / 255, spark() - 10.0, o[-1][2], sum(cuts(o[20:])) / len(o[20:])
tables(ki=0.0, kd=0.0)
exp = lambda pct: (6.0 * min(1.0, pct / 30.0), 80.0 * (1 - 0.25 * max(0.0, min(1.0, (pct - 30.0) / 35.0))))
st = [(s, *steady(s)) for s in (9.2, 11.6, 14.8)]
ok1 = all(abs(pull - exp(p)[0]) < 0.02 and abs(ped - exp(p)[1]) < 0.02 and ((cr > 0) == (p > 65.0)) for s, p, pull, ped, cr in st)
check('staged: ~15 % -> timing only (partial), ~45 % -> full timing + some throttle, ~85 % -> full timing + full throttle + '
      'spark cuts', ok1 and st[0][3] == 80.0 and st[0][4] == 0 and st[1][4] == 0 and st[2][4] > 0,
      ' | '.join(f'{p:.0f}%: pull {pull:.2f} pedal {ped:.2f} cuts {cr:.2f}' for s, p, pull, ped, cr in st))
order = []
for s10 in range(81, 175, 3):                                    # every slip from just over allowed to well past full
    p, pull, ped, cr = steady(s10 / 10)
    order.append((p, pull, ped, cr))
check('staged order holds at every level: throttle only once the timing pull is full, cuts only once the throttle is full',
      all((ped >= 80.0 - 1e-3 or pull >= 6.0 - 1e-3) and (cr == 0 or ped <= 60.0 + 1e-3) for p, pull, ped, cr in order)
      and any(ped < 80.0 - 1e-3 for _, _, ped, _ in order) and any(cr > 0 for *_, cr in order), f'{len(order)} levels')
tables(thst=0.0, cutst=0.0, ki=0.0, kd=0.0)
p, pull, ped, cr = steady(11.6)
check('Throttle Start and Cut Start 0: everything acts from the start (the old all-at-once behaviour, still bounded)',
      abs(pull - 6.0) < 0.02 and abs(ped - 60.0) < 0.02 and cr > 0, f'{p:.0f}%: pull {pull:.2f} pedal {ped:.2f} cuts {cr:.2f}')
tables()
tables(maxact=0xFF, rest=0xFF); reset(); o = run(600, 50, 50, 80, 80); act = [x[1] > 0 for x in o]
check('erased bytes (FF): Max Time 255, Rest 255 - still bounded', act.index(False) == 255 and not any(act[255:510]))
tables(); reset(); ram[0xAC46:0xAC4D] = bytes([0xC8, 0xC8, 0x77, 0xF0, 0, 0, 0x99]); ram[0xAC50:0xAC58] = bytes([0xFF]) * 8
o = run(400, 50, 50, 80, 80)
check('garbage counters and PID state at power-up: never two cuts in a row', no_two(cuts(o)))
reset(); inputs(50, 50, 50, 50, pedal=37.5); tick()
check('pedal copy still done underneath (engine-side pedal = real pedal)', abs(b2f(R(A['pedal_out'], 4)) - 37.5) < 1e-4, f'{b2f(R(A["pedal_out"], 4))}')
if nxt == TC.REVMATCH and struct.unpack_from('>f', rom, 0xFE300)[0] > 0:
    rom[0xFE37C:0xFE380] = f2b(0.0)    # MinDecel 0: gate off so steady speed still blips (the decel gate itself is tested in revemu.py)
    reset(); run(30, 60, 60, 60, 60, pedal=0.0, rpm=2200.0); out = []
    for i in range(40):
        inputs(60, 60, 60, 60, clutch=1, brake=1, pedal=0.0, rpm=1500.0); tick(); out.append(b2f(R(A['pedal_out'], 4)))
    check('rev-match still active underneath (clutch + brake -> throttle blip)', max(out) > 5, f'max pedal {max(out):.1f}%')
check("romdrop's RAM never written", all(R(a, b - a) == bytes([0xA5]) * (b - a) for a, b in ROMDROP_RAM))

# ---------- closed loop: 1 s low-grip patch at full throttle in 2nd ----------
# rough model: drive torque = pedal share x timing factor (about 3% less per degree pulled), and 0 on a cut call
def sim(tc, T=1.8):
    tables(en=1.0 if tc else 0.0); reset()
    v, vr, t, peak, ncut = 40.0, 40.0, 0.0, 0.0, 0
    run(40, v, v, vr, vr)                                    # past the clutch lockout
    while t < T:
        inputs(v, v, vr, vr, pedal=100.0, rpm=4000.0); cut, lv, ped = tick(); ncut += cut
        torque = 0.0 if cut else (ped / 100.0) * (1 - 0.03 * 6.0 * lv / 255)
        if 0.3 <= t < 1.3:                                   # wet patch: the rears break loose unless torque comes down
            vr += (110.0 * torque - 50.0) * DT; vr = max(vr, v); v += 3.0 * DT
        else:                                                # grip: the rears are pulled back to road speed
            vr = max(v, vr - 80.0 * DT); v += 12.0 * torque * DT
        peak = max(peak, vr - v); t += DT
    return peak, ncut, v
s0, s1 = sim(False), sim(True)
print(f'low-grip sim (1 s wet patch, full throttle): TC off -> peak slip {s0[0]:.1f} km/h; TC on -> {s1[0]:.1f} km/h ({s1[1]} cut calls)')
allowed40 = 3.0 + 0.10 * 40.0                            # allowed slip at the sim's road speed, defaults
check('TC cuts the wheelspin by more than 70% and holds it within ~2x the allowed slip (full intervention point)',
      s1[0] < 0.3 * s0[0] and s1[0] < 2.2 * allowed40, f'{s1[0]:.1f} vs {s0[0]:.1f} km/h (allowed {allowed40:.1f})')
# ---------- prototype: throttle stage through the factory torque limit ----------
WRAP = TC.TQ_CODE + TC.TQ_WRAP_OFS
if TC.tq_sites(A) and all(struct.unpack_from('>I', rom, s)[0] == WRAP for s in TC.tq_sites(A)):
    ARM, BASE, FAC = TC.RAM_TQARM, TC.RAM_TQBASE, TC.RAM_TQFAC; ACTUAL, LIMIT = (TC.tq_info(A)[k] for k in ('actual', 'limit'))
    # the factory's torque code (LFJ1EE 0x3CCF4, the same instructions on every calibration): what else it reads and writes
    site = TC.tq_sites(A)[0]; TASK = site - 0x244
    RATIO, RESULT, OPEN, FLOOR, MODE, PLUS = (struct.unpack_from('>I', rom, site + o)[0] for o in (4, 0x10, 0x14, 0x1C, 0x24, 0x2C))
    def wrap(addr, keep_t=1):
        """the factory reading a float through the hooked helper: returns (fr0, registers kept)"""
        c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = addr; c.r[0], c.r[1] = 0x1111, 0x2222; c.T = keep_t
        c.fr[1], c.fr[2] = 11.0, 22.0; c.call(WRAP)
        kept = c.r[15] == 0xFFFFE000 and (c.r[0], c.r[1], c.r[4], c.T, c.fr[1], c.fr[2]) == (0x1111, 0x2222, addr, keep_t, 11.0, 22.0)
        return c.fr[0], kept
    check('prototype: both factory read sites hooked, the block in place', rom[TC.TQ_CODE:TC.TQ_CODE + 4] != b'\xFF' * 4)
    rom[TC.TQ_TBL:TC.TQ_TBL + 4] = f2b(0.0); tables(ki=0.0, kd=0.0)
    p, pull, ped, cr = steady(11.6)
    check('  prototype off (TQEN 0): the throttle stage scales the pedal as before, limit not armed',
          abs(ped - exp(p)[1]) < 0.02 and R(ARM, 1)[0] == 0, f'{p:.0f}%: pedal {ped:.2f}')
    rom[TC.TQ_TBL:TC.TQ_TBL + 4] = f2b(1.0)
    def steady_tq(slip, actual=150.0, calls=80):
        reset(); S(ACTUAL, f2b(actual)); o = run(calls, 50, 50, 50 + slip, 50 + slip); L = o[-1][1]
        return L * 100 / 255, spark() - 10.0, o[-1][2], R(ARM, 1)[0], b2f(R(BASE, 4)), b2f(R(FAC, 4))
    p, pull, ped, arm, base, fac = steady_tq(11.6)
    want = 1 - 0.25 * max(0.0, min(1.0, (p - 30.0) / 35.0))
    check('  prototype on, ~45 %: full timing pull, pedal untouched, limit armed with base 150 and the throttle factor',
          abs(pull - 6.0) < 0.02 and ped == 80.0 and arm == 1 and base == 150.0 and abs(fac - want) < 1e-4,
          f'{p:.0f}%: pull {pull:.2f} pedal {ped:.2f} arm {arm} base {base} factor {fac:.4f} (want {want:.4f})')
    S(ACTUAL, f2b(120.0)); inputs(50, 50, 61.6, 61.6); tick()
    check('  base stays latched while the stage lasts (our timing pull lowering actual torque does not feed back)', b2f(R(BASE, 4)) == 150.0)
    S(LIMIT, f2b(65537.0)); v, kept = wrap(LIMIT)
    check('  factory reads its torque limit (none: 65537) -> base x factor, every register it relies on kept',
          abs(v - 150.0 * fac) < 1e-3 and kept, f'{v:.2f}')
    S(LIMIT, f2b(90.0)); v, kept = wrap(LIMIT, 0)
    check('  a lower factory limit (DSC asking for more) wins', v == 90.0 and kept)
    S(RATIO, f2b(1.25)); v, kept = wrap(RATIO)
    check('  any other variable read through the helper is untouched', v == 1.25 and kept)
    S(LIMIT, f2b(65537.0)); S(BASE, f2b(float('nan'))); v, _ = wrap(LIMIT); S(BASE, f2b(150.0))
    check('  NaN base never lowers the limit', v == 65537.0)
    o = run(30, 50, 50, 50, 50)
    check('  grip returns: level 0, limit disarmed, factory limit read unchanged', o[-1][1] == 0 and R(ARM, 1)[0] == 0
          and wrap(LIMIT)[0] == 65537.0)
    p, pull, ped, arm, base, fac = steady_tq(9.2); S(LIMIT, f2b(65537.0))
    check('  ~15 % (timing only, below Throttle Start): not armed, limit untouched', arm == 0 and wrap(LIMIT)[0] == 65537.0,
          f'{p:.0f}%')
    # that task turns the limit into its working value (max(limit, floor), / ratio unless the mode is 1, + another -> result), run from the ROM with our hook in place
    steady_tq(11.6); fac = b2f(R(FAC, 4))
    S(LIMIT, f2b(65537.0)); S(FLOOR, f2b(20.0)); S(MODE, bytes([1])); S(PLUS, f2b(0.0))
    S(RATIO, f2b(1.0)); S(OPEN, f2b(0.0)); S(RESULT, f2b(-1.0))
    try:
        c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(TASK); w = b2f(R(RESULT, 4))
        check('  factory torque task now works from base x factor (stage 2 limit)', abs(w - 150.0 * fac) < 1e-2,
              f'result {w:.2f} (base x factor {150.0 * fac:.2f})')
        S(FLOOR, f2b(140.0)); c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(TASK); w = b2f(R(RESULT, 4))
        check('  ... but never below the factory torque floor', abs(w - 140.0) < 1e-2, f'result {w:.2f}')
        o = run(30, 50, 50, 50, 50); S(FLOOR, f2b(20.0)); c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(TASK)
        w = b2f(R(RESULT, 4)); check('  ... and back to the factory value once TC lets go', abs(w - 65537.0) < 1, f'result {w:.2f}')
    except Exception as e:
        check('  factory torque task runs in the emulator', False, repr(e))
    rom[TC.TQ_TBL:TC.TQ_TBL + 4] = f2b(0.0); tables()

# ---------- spark cuts, counted per spark: TC runs every 5 ms, the sparks come at the engine's own pace ----------
RI = load('build_rotidle')
COP = IG.coil_available(A)
if COP: check('COP coil hook installed for TC', RI.coil_hook_present(rom) and struct.unpack_from('>I', rom, A['coil_lit'])[0] == RI.COIL)
else: check('no coil addresses: no coil hook installed', not RI.coil_hook_present(rom))
FACT = struct.unpack_from('>I', rom, RI.COIL_NEXT)[0]

def fired(k):
    """one spark: does the coil hook (or, without coil addresses, the ignition cut's dwell) drop it"""
    c = TCPU(rom, ram); c.r[15] = 0xFFFFE000; c.PR = 0xDEAD0
    if COP: c.r[4] = RI.FIRING_ORDER[k % 4]; return c.run(RI.COIL, (0xDEAD0, FACT)) == 0xDEAD0
    c.run(IG.CODE, (0xDEAD0,)); return c.T == 1

def share(level, rpm, secs=1.5):
    """-> (share of the sparks dropped, the most in a row) at a steady intervention level (Kp 1: slip = allowed x (1 + level))"""
    tables(ki=0.0, kd=0.0, maxact=255); reset(); t, f, k, got = 0.0, 0.0007, 0, []
    while f < secs:
        if t <= f: S(TC.RAM_STATE + 6, b'\0'); run(1, 50, 50, 50 + 8 * (1 + level), 50 + 8 * (1 + level), rpm=rpm); t += 0.005
        else: got.append(fired(k)); k += 1; f += 30.0 / rpm
    got = got[len(got) // 6:]; row = most = 0
    for x in got: row = row + 1 if x else 0; most = max(most, row)
    return sum(got) / len(got), most
rom[IG.TBL['EN']:IG.TBL['EN'] + 4] = f2b(1.0)
SPEEDS = (2100, 2500, 3000, 3500, 4000, 5000, 6000, 6500)
for level in (0.5, 0.7, 0.8, 1.0):
    want = max(0.0, level - 0.65) / 0.35 / 2; got = [share(level, n) for n in SPEEDS]
    check(f'intervention {level * 100:.0f} %: {want * 100:.0f} % of the sparks dropped at every engine speed, never two in a row',
          all(abs(s - want) < 0.03 and m <= 1 for s, m in got), ' '.join(f'{n}: {s * 100:.0f} %/{m}' for n, (s, m) in zip(SPEEDS, got)))
tables(); reset(); run(40, 50, 50, 80, 80); run(5, 50, 50, 50, 50)
check('grip is back: every spark fires', not any(fired(k) for k in range(12)))

print('ALL PASS' if ok else 'SOME FAILED')
