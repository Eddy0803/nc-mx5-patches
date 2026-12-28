"""Checks that run the factory's own code around a patch, or need the whole file: is the hook called while the engine
runs, is the memory really free, does the factory's look-up take the value meant for that engine speed.

usage:  python tests/factory_code.py <stock .bin> [more .bin ...]      (exit code 1 on a failure)
"""
import os, struct, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addons_extra import build, check, core, fails, MODS                                    # noqa: E402
import drivectl, enginecare, ghostcam, injlearn, livesw, multimap, shiftctl                           # noqa: E402

STARTUP = 0x11EA8, 0x4469C                          # LFJ1EE: the injector routine's entry in the start-up list
PULSES = 0x4375C, 0x4399E                           # LFJ1EE: each cylinder's pulse length, ms, from the length asked for
MAXIMUM = 0x23E4, 0x23F4                            # the factory's max(), which that code calls
TRIMS, CLAMP = (0x45A20, 0x45AA6), (0x23F4, 0x2404) # the sum of the fuel corrections, % (FFFF7554), and the limit in it
IPW_MIN = 0xCABA4                                   # the shortest pulse the file allows, ms, by coolant (7 values)
FREEZE_FRAMES = 0xFFFF2BA0, 0xFFFF3402              # the factory's fault records: 21 of 102 bytes, and the slot number
u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]


CPU = livesw._cpu()
STACK = 0xFFFFE000


class Car:
    """runs code of the file; calls into the factory's routines return at once, except those in `real`"""
    def __init__(self, rom, *real):
        self.rom, self.ram, self.real = bytes(rom), bytearray(0x10000), real

    def wf(self, a, v): struct.pack_into('>f', self.ram, a - 0xFFFF0000, v)
    def rf(self, a): return struct.unpack_from('>f', self.ram, a - 0xFFFF0000)[0]

    def run(self, pc, end=0xDEAD0, f0=0.0, f4=0.0, **r):
        c = CPU(self.rom, self.ram); c.r[15], c.PR, c.fr[0], c.fr[4] = STACK, end, f0, f4
        for k, v in r.items(): c.r[int(k[1:])] = v
        for _ in range(5000):
            if pc == end: return
            factory = pc < 0xE0000 and not any(a <= pc < b for a, b in ((self.start, end),) + self.real)
            pc = c.PR if factory else c.step(pc)
        raise AssertionError('no end')

    start = 0


def pulses(car, ms):
    """the pulse length of each cylinder as the factory's own code makes it from the length asked for: never shorter than the
    file's minimum (cylinders 1-4 are at +4 to +16: nothing writes +0)"""
    for n in range(1, 5): car.wf(0xFFFF73B4 + 4 * n, ms); car.wf(0xFFFF73F0 + 4 * n, 1.0)
    car.wf(0xFFFF7408, 1.0)
    for at in (0, 60, 56, 52, 36): car.ram[STACK + at - 0xFFFF0000] = 1                     # cylinders 1-4 on, 1 being served
    car.start = PULSES[0]
    car.run(*PULSES, f0=least_pulse(car.rom), r9=0xFFFF7408, r10=0xFFFF73B4, r11=MAXIMUM[0], r13=1)


def least_pulse(rom): return struct.unpack_from('>f', rom, IPW_MIN)[0]


def running(rom, lit):
    """-> (start, end) of the three calls that work out the injector data while the engine runs; the last one is through `lit`"""
    u16 = lambda a: struct.unpack_from('>H', rom, a)[0]
    ends = [a + 6 for a in range(lit - 1022 & ~1, lit, 2) if u16(a) >> 12 == 0xD and (a & ~3) + 4 + (u16(a) & 0xFF) * 4 == lit
            and all(u16(b) >> 12 == 0xD and u16(b + 2) & 0xF0FF == 0x400B and u16(b + 4) == 9 for b in (a, a - 6, a - 12))]
    return ends[0] - 18, ends[0]


def injectors(name, rom, A):
    I = injlearn; N = I.where(A); at = lambda a: core.PL.real(A, a); ours = name == 'LFJ1EE'; run = running(rom, N.TASK_ENTRY)
    r, _ = build(rom, A, {I: True})
    least = N.R['PWLEAST']; shortest = least_pulse(rom) if ours else 0.8 if least > 0xFFFF0000 else struct.unpack_from('>f', rom, least)[0]
    total = lambda car, k: sum(car.rf(at(I.KAM_SUMS + 20 * b + 4 * k)) for b in range(I.NB))
    def drive(ms, secs, stft=2.0, ltft=1.0):
        """-> (the pulse length the learner reads, the samples it took) after some seconds with that length asked for"""
        car = Car(r, MAXIMUM); drive.car = car
        if ours: pulses(car, ms)
        else:
            car.wf(N.R['PW'], max(ms, shortest))
            if least > 0xFFFF0000: car.wf(least, shortest)
        car.start = run[0]; car.real = ((N.AREA, N.AREA_END),)
        for a, v in ((N.R['STFT'], stft), (N.R['LTFT'], ltft), (N.R['PRESS'], 50.0), (N.R['VBAT'], 14.0),
                     (A['ect'], 85.0), (A['rpm'], 2500.0)): car.wf(a, v)
        car.ram[N.R['CL'] - 0xFFFF0000] = 1
        for _ in range(round(secs * 1000 / core.RV.CALL_MS)): car.run(*run)
        return car.rf(N.R['PW']), total(car, 0)
    secs = 60.0 if ours else 10.0; pw, got = drive(3.0, secs)
    if ours: check('injector learning: reads a pulse length the factory writes', pw == 3.0, f'{N.R["PW"]:X}: {pw} ms')
    check(f'{name}: injector learning: samples are taken while the engine runs', got > 0, got)
    check('  about 10 a second, so a pressure band remembers most of an hour of driving', abs(got / secs - 10) < 1, f'{got / secs:.1f}/s')
    pw, held = drive(shortest * 0.9, 10.0)
    check('  none while the factory holds the pulse at the file\'s minimum: the trims can\'t change it', abs(pw - shortest) < 1e-6 and not held,
          f'{pw:.3f} ms, {held:.0f} samples')
    check('  or could get there with the trims at 0', not drive(shortest * 1.1, 10.0)[1])
    check('  but some well above it', drive(shortest * 1.3, 10.0)[1] > 0)
    got = core.PORT.trims(rom, N.R['CL'], N.R['STFT'])
    check('  its fuel trims are the ones the factory answers PIDs 06 and 07 with', got == (N.R['STFT'], N.R['LTFT']), [f'{a:X}' for a in got])
    lo, hi = I.KAM_SIG, I.KAM_END; used = core.PORT.ram_refs(rom, range(at(lo), at(hi - 1) + 1))
    check('  the factory\'s code doesn\'t use its memory', not [h for h in used if h[2] == '32-bit literal'], used[:3])
    theirs = {'engine care': (enginecare.where(A).S, enginecare.where(A).S_END), 'ghost cam': (ghostcam.S, ghostcam.S_END),
              'the other extras': (0xFFFF3C00, 0xFFFF3E40)}
    check('  nor do the other patches', not any(lo < b and a < hi for a, b in theirs.values()) and 0xFFFF2002 <= lo < hi <= 0xFFFF4000)
    if not ours: return
    drive(3.0, 10.0, stft=-12.0, ltft=-10.0); car = drive.car; mean = total(car, 2) / total(car, 0)
    for a in (0xFFFF7560, 0xFFFF77C0, 0xFFFF81D4): car.wf(a, 1.0)                           # its factors; its other terms are 0
    car.real = MAXIMUM, CLAMP; car.start = TRIMS[0]; car.run(*TRIMS)
    check('  the two trims count as in the factory\'s own sum', abs(mean - car.rf(0xFFFF7554) / 100) < 1e-4,
          f'{mean:.4f}, the factory {car.rf(0xFFFF7554) / 100:.4f}')
    check('  the start-up list is the factory\'s', u32(r, STARTUP[0]) == STARTUP[1], hex(u32(r, STARTUP[0])))
    check('  its memory is clear of the factory\'s fault records', hi <= FREEZE_FRAMES[0] or lo >= FREEZE_FRAMES[1], f'{lo:X}-{hi:X}')
    # a file saved before this fix: the learner in the start-up list
    old = bytearray(r); old[N.TASK_ENTRY:N.TASK_ENTRY + 4] = rom[N.TASK_ENTRY:N.TASK_ENTRY + 4]
    old[STARTUP[0]:STARTUP[0] + 4] = struct.pack('>I', N.CODE); old[N.PREV:N.PREV + 4] = struct.pack('>I', STARTUP[1])
    check('  a file with the old version is recognised', I.installed(old, A))
    check('  saving it again gives the new version', build(old, A, {I: True})[0] == r)
    check('  and taking it out leaves nothing', build(old, A, {})[0] == build(rom, A, {})[0])


def knock(rom, A):
    """LFJ1EE: the factory's own look-up of the High Det threshold (0x4FED4: the last point at or under the engine speed)"""
    car = Car(build(rom, A, {enginecare: {}})[0], (0x4FED4, 0x50000)); stock = Car(rom, (0x4FED4, 0x50000))
    def at(c, rpm): c.run(0x4FED4, f4=float(rpm)); return c.rf(0xFFFF7C4C)
    check('engine care: the High Det switch is as the factory has it up to 5250 rpm',
          all(at(car, n) == at(stock, n) for n in (800, 3000, 4999, 5000, 5249)))
    out = [n for n in (5250, 5251, 5300, 5499, 5500, 6000, 7200) if at(car, n) < 1000]
    check('  and out of reach everywhere above it, where the factory doesn\'t listen', not out, out)


def neutral(name, rom, A):
    r, notes = build(rom, A, {shiftctl: dict(shiftctl.DEFAULTS)})
    n = shiftctl.find_neutral(rom, A)
    check(f'{name}: neutral switch found, idle creep in', n and u32(core.PL.view(r, A), shiftctl.IC_NEU) == n and not any('creep in gear left out' in x for x in notes),
          f'{n:X}')


def dash_coolant(rom):
    """the address the factory's dash temperature routine reads (CAN 0x420, byte 0 = coolant in C + 40), or None.
    sts.l pr / mov.l coolant,r4 / mov.l float-read,r3 / jsr / nop, then + 40, clamp, to a byte"""
    u16 = lambda a: struct.unpack_from('>H', rom, a)[0]
    lit = lambda pc: u32(rom, (pc & ~3) + 4 + (u16(pc) & 0xFF) * 4)
    kind = lambda w: w >> 8 if w >> 12 in (0xC, 0xD) else w
    hits = []
    for a in range(0x400, 0xC0000, 2):
        if u16(a) != 0x4F22 or [kind(u16(a + i)) for i in (2, 4, 6, 8)] != [0xD4, 0xD3, 0x430B, 9]: continue
        w = {kind(u16(a + i)): a + i for i in range(10, 22, 2)}
        if set(w) != {0xF40C, 0xC7, 0xF608, 0xD3, 0x430B, 0xF59D}: continue
        minus40 = struct.unpack_from('>f', rom, (w[0xC7] & ~3) + 4 + (u16(w[0xC7]) & 0xFF) * 4)[0]
        if minus40 == -40.0 and u32(rom, lit(a + 4)) == 0x000BF048: hits.append(lit(a + 2))
    return hits[0] if len(hits) == 1 else None


def coolant(name, rom, A):
    dash = dash_coolant(rom)
    check(f'{name}: the coolant temperature is read where the dash gauge reads it', dash is not None and A['ect'] == dash,
          f'{A["ect"]:X}, the dash: {dash and hex(dash)}')
    p = os.path.join(core.AD.PATCHES, name.lower(), 'addresses.json')
    kept = core.AD.LFJ1EE if name == 'LFJ1EE' else core.AD.from_json(open(p, encoding='utf-8').read()) if os.path.exists(p) else None
    if kept: check('  and that is the address kept for it', kept.get('ect') == dash, f'{kept.get("ect") or 0:X}')
    aged = dict(A, ect=A['ect'] + 0x7C)                 # a port made with the address used before: another value, 0x7C above it
    check('  a port with the old address is put right when a file is opened', core.right_coolant(rom, aged)['ect'] == dash
          and core.right_coolant(rom, A) is A and core.right_coolant(rom, dict(A, ect=None))['ect'] is None)


def spark(name, rom, A):
    """the spark tables carry the names of what the factory's own code reads them for"""
    x = core.AD.extra(A, 'tune')
    if not x: return
    got = core.PORT.spark_tables(rom, x['spark'][5], x['lookup'])
    want = {d: ('High' if high else 'Low') + ' Fuel Demand, ' + ('High' if det else 'Low') + '-Det' for (high, det), ds in got.items() for d in ds}
    check(f'{name}: live tuning changes the spark table of full load, low det', want.get(x['spark'][1]) == 'High Fuel Demand, Low-Det', want.get(x['spark'][1]))
    if multimap.supported(A):
        bad = [t.name for t in multimap.where(A).TABLES[:8] if want.get(t.desc, '?') not in t.name]
        check(f'{name}: the 99 octane spark tables are called what the engine uses them for', not bad, bad)


def spark_sum(name, rom, A):
    """drive control starts from the factory's finished sum of the retards, with every term in it"""
    car = Car(rom); c = CPU(car.rom, car.ram); c.r[15] = STACK; c.fr[14], c.fr[15] = 1000.0, 100.0      # its two terms from further up
    pc = A['spark_site'] - 12
    while u32(rom, pc) >> 16 & 0xF0FF != 0x400B: pc = c.step(pc)
    base, ret, *_ = drivectl.spark_ram(rom, A)
    check(f'{name}: drive control reads the whole retard sum', car.rf(ret) == 1100.0, car.rf(ret))


def main(paths):
    for p in paths:
        rom = open(p, 'rb').read(); A = core.guess_cal(rom)[1]
        if not A: print(f'skipped: {os.path.basename(p)} (no address set)'); continue
        name = A['cal']
        if A.get('ect'): coolant(name, rom, A)
        spark(name, rom, A)
        if injlearn.supported(A): injectors(name, rom, A)
        if name == 'LFJ1EE': knock(rom, A)
        if shiftctl.supported(A): neutral(name, rom, A)
        if drivectl.supported(A): spark_sum(name, rom, A)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED'); return 1 if fails else 0


if __name__ == '__main__': sys.exit(main(sys.argv[1:]))
