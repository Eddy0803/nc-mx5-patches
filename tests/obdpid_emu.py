"""Emulate the OBD live data patch (build_obdpid): the two mode $01 wrappers on a patched ROM.
Checks: the literals point to the wrappers, every PID 00-FF (passed sign- and zero-extended, as the different ECU
software does) is either answered here (F1-FA) or handed to the factory routine untouched, the answers follow the
patches' RAM and tables, and reinstall / removal.
usage: obdpid_emu.py rom_with_obdpid.bin"""
import sys, struct, os, importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(HERE, 'revemu.py'), encoding='utf-8-sig').read()
exec(src[:src.index('rom = bytearray')])          # f2b, b2f, CPU (shared SH-2E subset)
def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
AD, OB = _load('addrs'), _load('build_obdpid')

class OCPU(CPU):
    FPUL = 0
    def step(self, pc, slot=False):
        op = struct.unpack_from('>H', self.rom, pc)[0]; n, m = (op >> 8) & 15, (op >> 4) & 15
        if op & 0xF00F == 0x600E: self.setr(n, self.sx8(self.r[m] & 0xFF)); return pc + 2              # exts.b
        if op & 0xF00F == 0x6004:                                                                        # mov.b @rm+,rn
            self.setr(n, self.sx8(self.mem(self.r[m], 1)[0]))
            if n != m: self.setr(m, self.r[m] + 1)
            return pc + 2
        if op & 0xF0FF == 0x4000: self.setr(n, self.r[n] << 1); return pc + 2                          # shll
        if op >> 8 == 0xCA: self.setr(0, self.r[0] ^ (op & 0xFF)); return pc + 2                       # xor #imm,r0
        if op >> 8 == 0xCB: self.setr(0, self.r[0] | (op & 0xFF)); return pc + 2                       # or #imm,r0
        if op & 0xF0FF == 0xF03D: self.FPUL = int(self.fr[n]) & 0xFFFFFFFF; return pc + 2              # ftrc
        if op & 0xF0FF == 0x005A: self.setr(n, self.FPUL); return pc + 2                               # sts fpul,rn
        return super().step(pc, slot)

ok = True
def check(name, cond, info=''):
    global ok; ok &= bool(cond); print(f'{"PASS" if cond else "FAIL"}  {name} {info}')

rom = bytearray(open(sys.argv[1], 'rb').read())
A = AD.for_rom(rom)
sites = OB.find_sites(rom)
check('mode $01 handler recognised (support-check and data literals found once each)', sites is not None,
      f'{[hex(x) for x in sites] if sites else None}')
if not sites: print('SOME FAILED'); sys.exit()
SUPL, DATL = sites
code, LB = OB.assemble(A)
o_sup, o_dat = struct.unpack_from('>II', rom, OB.ORIG_SUP)
check('literals point to the wrappers, factory targets saved', struct.unpack_from('>I', rom, SUPL)[0] == LB['SUP']
      and struct.unpack_from('>I', rom, DATL)[0] == LB['DATA'] and bytes(rom[OB.CODE:OB.CODE + len(code)]) == code
      and rom[OB.VER_ADDR] == OB.VERSION, f'factory 0x{o_sup:05X} / 0x{o_dat:05X}')
c = bytearray(rom); OB.install(c, A); check('reinstalling changes nothing', c == rom)
c = bytearray(rom); OB.remove(c)
check('removing puts the factory targets back and erases 0xFEC00-0xFEFFF', struct.unpack_from('>I', c, SUPL)[0] == o_sup
      and struct.unpack_from('>I', c, DATL)[0] == o_dat and all(b == 0xFF for b in c[OB.REGION:OB.REGION_END]))
c2 = bytearray(c); OB.install(c2, A); check('install again after removal = the same ROM', c2 == rom)

ram = bytearray(0x10000)
S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
BUF = 0xFFFFE100

def call(entry, r4, r5, image=None):
    """-> ('factory', None) if it handed over to the factory routine, else ('here', r0)"""
    stop = o_sup if entry == LB['SUP'] else o_dat
    c = OCPU(image or rom, ram); c.r[4], c.r[5] = r4 & 0xFFFFFFFF, r5; c.r[15] = 0xFFFFE000
    c.call(entry, stop_at=stop)
    assert c.r[15] == 0xFFFFE000 and c.tr <= {0, 1, 2, 3} and c.tf <= {0, 1}, (c.tr, c.tf)
    if c.stopped:
        assert c.r[4] == r4 & 0xFFFFFFFF and c.r[5] == r5, 'arguments changed before the factory routine'
        return 'factory', None
    return 'here', c.r[0]

ours = set(range(OB.PID_FIRST, OB.PID_LAST + 1))
bad = []
for pid in range(256):
    for arg in (pid, pid - 256 if pid & 0x80 else pid):           # zero- and sign-extended
        w, r = call(LB['SUP'], 1, arg)
        if (pid in ours) != (w == 'here') or (w == 'here' and r != 0): bad.append(('sup', pid, arg, w, r))
        S(BUF, b'\xAA' * 8); w, r = call(LB['DATA'], arg, BUF)
        if (pid in ours) != (w == 'here'): bad.append(('data', pid, arg, w, r))
        if w == 'here' and not (r in (1, 2) and ram[BUF - 0xFFFF0000 + r:BUF - 0xFFFF0000 + 8] == b'\xAA' * (8 - r)):
            bad.append(('len', pid, r))
check('PIDs F1-FA answered here (1-2 bytes, nothing written past them); every other PID 00-FF goes to the factory '
      'routines with r4 / r5 untouched (sign- and zero-extended)', not bad, str(bad[:4]))

def answer(pid, image=None):
    S(BUF, b'\xAA' * 8); w, n = call(LB['DATA'], pid, BUF, image)
    return bytes(ram[BUF - 0xFFFF0000:BUF - 0xFFFF0000 + n])

# wheel speeds: the raw ABS words, FL FR RL RR
WS = A['wheel_speeds']; raw = bytes.fromhex('2B0C 2B16 2C88 FFFE')
S(WS, raw)
check('F5-F8: the four wheel speeds exactly as the ABS unit sent them (FL, FR, RL, RR)',
      [answer(p) for p in (0xF5, 0xF6, 0xF7, 0xF8)] == [raw[0:2], raw[2:4], raw[4:6], raw[6:8]],
      ' '.join(answer(p).hex() for p in (0xF5, 0xF6, 0xF7, 0xF8)))

# the patches' states - on a copy of the ROM with each patch marked installed / not installed via its Enable word
def image(rv=True, tc=True, ov=True, ig=True, mindec=12.0):
    c = bytearray(rom)
    for on, a in ((rv, OB.RV_EN), (tc, OB.TC_EN), (ov, OB.OV_EN), (ig, OB.IG_EN)):
        c[a:a + 4] = f2b(1.0) if on else b'\xFF' * 4
    c[OB.RV_MINDEC:OB.RV_MINDEC + 4] = f2b(mindec) if mindec is not None else b'\xFF' * 4
    return c
full, none = image(), image(False, False, False, False, None)
check('FA: installed patches mask', answer(0xFA, full) == b'\x0F' and answer(0xFA, none) == b'\x00'
      and answer(0xFA, image(rv=False, ov=False)) == b'\x0A', f'{answer(0xFA, full).hex()} {answer(0xFA, none).hex()}')
S(OB.OV_ARM, b'\x01'); S(OB.OV_ACT, b'\x5A')
r1 = (answer(0xF1, full), answer(0xF2, full))
S(OB.OV_ARM, b'\x00'); S(OB.OV_ACT, b'\x00')
r0 = (answer(0xF1, full), answer(0xF2, full))
S(OB.OV_ACT, b'\x01')                                             # anything but 0x5A is not active
check('F1 / F2: overrun burst active (0x5A) and armed', r1 == (b'\x01', b'\x01') and r0 == (b'\x00', b'\x00')
      and answer(0xF1, full) == b'\x00')
S(OB.OV_ARM, b'\x01'); S(OB.OV_ACT, b'\x5A')
check('  ... overrun not installed: 0 whatever its RAM says', answer(0xF1, image(ov=False)) == b'\x00'
      and answer(0xF2, image(ov=False)) == b'\x00')
gate = []
for mindec, decel, want in ((12.0, 15.0, 1), (12.0, 12.0, 1), (12.0, 11.9, 0), (12.0, -30.0, 0), (0.0, -30.0, 1),
                            (None, 0.0, 1), (12.0, float('nan'), 1)):
    S(OB.RV_DECEL, f2b(decel)); g = answer(0xF3, image(mindec=mindec))[0]
    gate.append(g == want)
check('F3: auto-blip allowed = the same deceleration gate rev-match uses (decel >= MinDecel; always open when '
      'MinDecel <= 0 or erased)', all(gate), str(gate))
S(OB.RV_DECEL, f2b(15.0))
check('  ... rev-match not installed: 0', answer(0xF3, image(rv=False)) == b'\x00')
dec = []
for decel, want in ((13.7, 13), (0.4, 0), (-20.0, 0), (300.0, 255), (255.0, 255), (float('nan'), 0)):
    S(OB.RV_DECEL, f2b(decel)); dec.append(answer(0xF4, full) == bytes([want]))
check('F4: deceleration km/h/s as a byte (0 when accelerating or NaN, capped 255)', all(dec), str(dec))
check('  ... rev-match not installed: 0', answer(0xF4, image(rv=False)) == b'\x00')
S(OB.TC_LVL, b'\xC8')
check('F9: TC intervention level', answer(0xF9, full) == b'\xC8' and answer(0xF9, image(tc=False)) == b'\x00')
print('ALL PASS' if ok else 'SOME FAILED')
