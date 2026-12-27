"""Checks that run the factory's own code around a patch, or need the whole file: is the hook called while the engine
runs, is the memory really free, does the factory's look-up take the value meant for that engine speed.

usage:  python tests/factory_code.py <stock .bin> [more .bin ...]      (exit code 1 on a failure)
"""
import os, struct, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addons_extra import build, check, core, fails, MODS                                    # noqa: E402
import enginecare, ghostcam, injlearn, livesw, multimap, shiftctl                           # noqa: E402

STARTUP = 0x11EA8, 0x4469C                          # LFJ1EE: the injector routine's entry in the start-up list
RUNNING = 0x135C6, 0x135D8                          # and the three calls that do the same work while the engine runs
PULSES = 0x4375C, 0x4399E                           # each cylinder's pulse length, ms, from the length asked for
MAXIMUM = 0x23E4, 0x23F4                            # the factory's max(), which that code calls
TRIMS, CLAMP = (0x45A20, 0x45AA6), (0x23F4, 0x2404) # the sum of the fuel corrections, % (FFFF7554), and the limit in it
IPW_MIN = 0xCABA4                                   # the shortest pulse the file allows, ms, by coolant (7 values)
FREEZE_FRAMES = 0xFFFF2BA0, 0xFFFF3402              # the factory's fault records: 21 of 102 bytes, and the slot number
u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]


def _cpu():
    X = livesw._cpu()

    class F(X):
        def decode(self, op):
            if op >> 8 in (0x8D, 0x8F):                                                     # bt/s, bf/s
                d = op & 0xFF; to = (d - 256 if d & 0x80 else d) * 2 + 4; want = int(op >> 8 == 0x8D)
                def h(c, pc, slot): t = c.T; c.step(pc + 2, True); return pc + (to if t == want else 4)
                return h
            if op >> 12 == 0x9:                                                             # mov.w @(disp,pc),rn
                n, d = op >> 8 & 15, (op & 0xFF) * 2 + 4
                def h(c, pc, slot): c.setr(n, struct.unpack('>h', c.mem(pc + d, 2))[0]); return pc + 2
                return h
            if op & 0xF00F == 0x000C:                                                       # mov.b @(r0,rm),rn
                n, m = op >> 8 & 15, op >> 4 & 15
                def h(c, pc, slot): c.setr(n, struct.unpack('>b', c.mem((c.r[0] + c.r[m]) & 0xFFFFFFFF, 1))[0]); return pc + 2
                return h
            return super().decode(op)
    return F


CPU = _cpu()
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


def injectors(rom, A):
    I = injlearn
    r, _ = build(rom, A, {I: True})
    total = lambda car, k: sum(car.rf(I.KAM_SUMS + 20 * b + 4 * k) for b in range(I.NB))
    def drive(ms, secs, stft=2.0, ltft=1.0):
        """-> (the pulse length the learner reads, the samples it took) after some seconds with that length asked for"""
        car = Car(r, MAXIMUM); pulses(car, ms); car.start = RUNNING[0]; car.real = (); drive.car = car
        for a, v in ((I.R['STFT'], stft), (I.R['LTFT'], ltft), (I.R['PRESS'], 50.0), (I.R['VBAT'], 14.0),
                     (A['ect'], 85.0), (A['rpm'], 2500.0)): car.wf(a, v)
        car.ram[I.R['CL'] - 0xFFFF0000] = 1
        for _ in range(round(secs * 1000 / core.RV.CALL_MS)): car.run(*RUNNING)
        return car.rf(I.R['PW']), total(car, 0)
    secs = 60.0; pw, got = drive(3.0, secs)
    check('injector learning: reads a pulse length the factory writes', pw == 3.0, f'{I.R["PW"]:X}: {pw} ms')
    check('injector learning: samples are taken while the engine runs', got > 0, got)
    check('  about 10 a second, so a pressure band remembers most of an hour of driving', abs(got / secs - 10) < 1, f'{got / secs:.1f}/s')
    least = least_pulse(r); pw, held = drive(least * 0.9, 10.0)
    check('  none while the factory holds the pulse at the file\'s minimum: the trims can\'t change it', pw == least and not held,
          f'{pw:.3f} ms, {held:.0f} samples')
    check('  but some just above it', drive(least * 1.05, 10.0)[1] > 0)
    drive(3.0, 10.0, stft=-12.0, ltft=-10.0); car = drive.car; mean = total(car, 0) / total(car, 2)
    for a in (0xFFFF7560, 0xFFFF77C0, 0xFFFF81D4): car.wf(a, 1.0)                           # its factors; its other terms are 0
    car.real = MAXIMUM, CLAMP; car.start = TRIMS[0]; car.run(*TRIMS)
    check('  the two trims count as in the factory\'s own sum', abs(mean - car.rf(0xFFFF7554) / 100) < 1e-4,
          f'{mean:.4f}, the factory {car.rf(0xFFFF7554) / 100:.4f}')
    check('  the start-up list is the factory\'s', u32(r, STARTUP[0]) == STARTUP[1], hex(u32(r, STARTUP[0])))
    lo, hi = I.KAM_SIG, I.KAM_END
    check('  its memory is clear of the factory\'s fault records', hi <= FREEZE_FRAMES[0] or lo >= FREEZE_FRAMES[1], f'{lo:X}-{hi:X}')
    theirs = {'engine care': (enginecare.where(A).S, enginecare.where(A).S_END), 'ghost cam': (ghostcam.S, ghostcam.S_END),
              'the other extras': (0xFFFF3C00, 0xFFFF3E40)}
    check('  and of the other patches\' memory', not any(lo < b and a < hi for a, b in theirs.values()) and 0xFFFF2002 <= lo < hi <= 0xFFFF4000)
    # a file saved before this fix: the learner in the start-up list
    old = bytearray(r); old[RUNNING[1] + 0x218:RUNNING[1] + 0x21C] = rom[RUNNING[1] + 0x218:RUNNING[1] + 0x21C]
    old[STARTUP[0]:STARTUP[0] + 4] = struct.pack('>I', I.CODE); old[I.PREV:I.PREV + 4] = struct.pack('>I', STARTUP[1])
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
    check(f'{name}: neutral switch found, idle creep in', n and u32(r, shiftctl.IC_NEU) == n and not any('creep in gear left out' in x for x in notes),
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


def main(paths):
    for p in paths:
        rom = open(p, 'rb').read(); A = core.guess_cal(rom)[1]
        if not A: print(f'skipped: {os.path.basename(p)} (no address set)'); continue
        name = A['cal']
        if A.get('ect'): coolant(name, rom, A)
        if injlearn.supported(A): injectors(rom, A); knock(rom, A)
        if shiftctl.supported(A): neutral(name, rom, A)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED'); return 1 if fails else 0


if __name__ == '__main__': sys.exit(main(sys.argv[1:]))
