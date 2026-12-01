"""Emulate the OBD live data patch (build_obdpid): the two mode $01 wrappers on a patched ROM.
Checks: the literals point to the wrappers, every PID 00-FF (passed sign- and zero-extended, as the different ECU
software does) is either answered here (E1-E8, F1-FF) or handed to the factory routine untouched, every answer follows
the patches' RAM and tables, the ignition-cut PIDs match the ignition cut's own code (run on the same inputs), and
reinstall / removal.
usage: obdpid_emu.py rom_with_obdpid.bin"""
import sys, struct, os, importlib.util, itertools

HERE = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(HERE, 'revemu.py'), encoding='utf-8-sig').read()
exec(src[:src.index('rom = bytearray')])          # f2b, b2f, CPU (shared SH-2E subset)
def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
AD, OB, IG = _load('addrs'), _load('build_obdpid'), _load('build_igncut')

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
        if op & 0xF00F == 0x000D:                                                                        # mov.w @(r0,rm),rn
            w = struct.unpack('>H', self.mem(self.r[0] + self.r[m], 2))[0]; self.setr(n, w - 65536 if w & 0x8000 else w)
            return pc + 2
        if op & 0xF0FF == 0x4019: self.setr(n, self.r[n] >> 8); return pc + 2                          # shlr8
        if op & 0xF0FF == 0x4011: self.T = int(self.s32(self.r[n]) >= 0); return pc + 2                # cmp/pz
        if op >> 8 == 0xCA: self.setr(0, self.r[0] ^ (op & 0xFF)); return pc + 2                       # xor #imm,r0
        if op >> 8 == 0xCB: self.setr(0, self.r[0] | (op & 0xFF)); return pc + 2                       # or #imm,r0
        if op >> 8 == 0xC8: self.T = int(self.r[0] & (op & 0xFF) == 0); return pc + 2                  # tst #imm,r0
        if op & 0xF0FF == 0xF03D: self.FPUL = int(self.fr[n]) & 0xFFFFFFFF; return pc + 2              # ftrc
        if op & 0xF0FF == 0x005A: self.setr(n, self.FPUL); return pc + 2                               # sts fpul,rn
        if op & 0xF0FF == 0xF09D: self.setf(n, 1.0); return pc + 2                                     # fldi1
        if op in (0x0018, 0x0008): self.T = int(op == 0x0018); return pc + 2                          # sett / clrt
        if op & 0xF00F == 0xF00B:                                                                        # fmov.s frm,@-rn
            self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
        if op & 0xF0FF == 0x4022:                                                                        # sts.l pr,@-rn
            self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
        if op & 0xF0FF == 0x4026:                                                                        # lds.l @rn+,pr
            self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
        if op & 0xF0FF == 0x400B:                                                                        # jsr @rn
            assert not slot; t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
        if op >> 12 == 0xB:                                                                              # bsr
            assert not slot; dd = op & 0xFFF; dd = dd - 4096 if dd & 0x800 else dd
            self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + dd * 2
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
      and rom[OB.VER_ADDR] == OB.VERSION, f'factory 0x{o_sup:05X} / 0x{o_dat:05X}; code {len(code)} bytes')
c = bytearray(rom); OB.install(c, A); check('reinstalling changes nothing', c == rom)
c = bytearray(rom); OB.remove(c)
check('removing puts the factory targets back and erases 0xFEC00-0xFEFFF', struct.unpack_from('>I', c, SUPL)[0] == o_sup
      and struct.unpack_from('>I', c, DATL)[0] == o_dat and all(b == 0xFF for b in c[OB.REGION:OB.REGION_END]))
c2 = bytearray(c); OB.install(c2, A); check('install again after removal = the same ROM', c2 == rom)

ram = bytearray(0x10000)
S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
BUF, SP0 = 0xFFFFE100, 0xFFFFE000

def call(entry, r4, r5, image=None):
    """-> ('factory', None) if it handed over to the factory routine, else ('here', r0)"""
    stop = o_sup if entry == LB['SUP'] else o_dat
    c = OCPU(image or rom, ram); c.r[4], c.r[5] = r4 & 0xFFFFFFFF, r5; c.r[15] = SP0
    c.call(entry, stop_at=stop)
    assert c.r[15] == SP0, 'stack unbalanced'
    assert c.tr <= set(range(8)) | {15} and c.tf <= set(range(8)), (c.tr, c.tf)    # caller-saved registers only
    if c.stopped:
        assert c.r[4] == r4 & 0xFFFFFFFF and c.r[5] == r5, 'arguments changed before the factory routine'
        return 'factory', None
    return 'here', c.r[0]

ours = set(OB.PIDS)
bad = []
for pid in range(256):
    for arg in (pid, pid - 256 if pid & 0x80 else pid):           # zero- and sign-extended
        w, r = call(LB['SUP'], 1, arg)
        if (pid in ours) != (w == 'here') or (w == 'here' and r != 0): bad.append(('sup', hex(pid), w, r))
        S(BUF, b'\xAA' * 8); w, r = call(LB['DATA'], arg, BUF)
        if (pid in ours) != (w == 'here'): bad.append(('data', hex(pid), w, r))
        if w == 'here' and not (r in (1, 2) and ram[BUF - 0xFFFF0000 + r:BUF - 0xFFFF0000 + 8] == b'\xAA' * (8 - r)):
            bad.append(('len', hex(pid), r))
check(f'PIDs E1-E8 and F1-FF ({len(ours)}) answered here (1-2 bytes, nothing written past them); every other PID 00-FF '
      'goes to the factory routines with r4 / r5 untouched (sign- and zero-extended)', not bad, str(bad[:4]))

def answer(pid, image=None):
    S(BUF, b'\xAA' * 8); w, n = call(LB['DATA'], pid, BUF, image)
    return bytes(ram[BUF - 0xFFFF0000:BUF - 0xFFFF0000 + n])
v = lambda pid, image=None: int.from_bytes(answer(pid, image), 'big')

# wheel speeds: the raw ABS words, FL FR RL RR
WS = A.get('wheel_speeds'); raw = bytes.fromhex('2B0C 2B16 2C88 FFFE')
if WS: S(WS, raw)
else: raw = bytes.fromhex('FFFE FFFE FFFE FFFE')                       # no wheel-speed address: always 'invalid'
check('F5-F8: the four wheel speeds exactly as the ABS unit sent them (FL, FR, RL, RR)',
      [answer(p) for p in (0xF5, 0xF6, 0xF7, 0xF8)] == [raw[0:2], raw[2:4], raw[4:6], raw[6:8]],
      ' '.join(answer(p).hex() for p in (0xF5, 0xF6, 0xF7, 0xF8)))

# the patches' states - on a copy of the ROM with each patch marked installed / not installed via its Enable word
def image(rv=True, tc=True, ov=True, ig=True, mindec=12.0, igt=None):
    c = bytearray(rom)
    for on, a in ((rv, OB.RV_EN), (tc, OB.TC_EN), (ov, OB.OV_EN), (ig, OB.IG_EN)):
        c[a:a + 4] = f2b(1.0) if on else b'\xFF' * 4
    c[OB.RV_MINDEC:OB.RV_MINDEC + 4] = f2b(mindec) if mindec is not None else b'\xFF' * 4
    for k, val in (igt or {}).items():
        a = IG.TBL.get(k) or IG.OH_TBL[k]; c[a:a + 4] = f2b(val)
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
    S(OB.RV_DECEL, f2b(decel)); gate.append(answer(0xF3, image(mindec=mindec))[0] == want)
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

# ---- FB-FF, E1-E5
sw = []
for cl, br in ((1, 0), (0, 1), (0, 0), (1, 1)):
    S(A['clutch'], bytes([cl])); S(A['brake'], bytes([br])); sw.append((v(0xFB), v(0xFC)) == (cl, br))
check('FB / FC: clutch and brake switches (the patches\' own inputs, any patch or none)', all(sw) and v(0xFB, none) in (0, 1), str(sw))
thr = []
for out, inp, want in ((50.0, 40.0, 148), (30.0, 60.0, 68), (40.0, 40.0, 128), (100.0, 0.0, 255), (0.0, 100.0, 0),
                       (float('nan'), 40.0, 0)):
    S(A['pedal_out'], f2b(out)); S(A['pedal_in'], f2b(inp)); thr.append(v(0xFD) == want)
check('FD: throttle added by the patches = (engine-side pedal - real pedal) * 2 + 128 (rev-match +, TC -; clamped, NaN 0)',
      all(thr), str(thr))
S(OB.RV_GEAR, b'\x03')
check('FE: rev-match gear', v(0xFE, full) == 3 and v(0xFE, image(rv=False)) == 0)
S(OB.RV_SW, struct.pack('>H', OB.RV_SWON)); on = v(0xFF, full)
S(OB.RV_SW, b'\xA5\x5A'); off = v(0xFF, full)
check('FF: downshift switch on (0x5AA5) / off', on == 1 and off == 0 and v(0xFF, image(rv=False)) == 0)
S(OB.TC_CUT, b'\x01'); S(OB.TC_REST, b'\x05'); a1 = (v(0xE1, full), v(0xE2, full))
S(OB.TC_CUT, b'\x00'); S(OB.TC_REST, b'\x00'); a0 = (v(0xE1, full), v(0xE2, full))
S(OB.TC_CUT, b'\x01'); S(OB.TC_REST, b'\x05')
check('E1 / E2: TC dropping spark, TC resting', a1 == (1, 1) and a0 == (0, 0)
      and (v(0xE1, image(tc=False)), v(0xE2, image(tc=False))) == (0, 0))
ovv = []
for t, ret, want in ((2.37, 12.5, (23, 50)), (0.0, 0.0, (0, 0)), (-1.0, float('nan'), (0, 0)), (40.0, 80.0, (255, 255))):
    S(OB.OV_TIME, f2b(t)); S(OB.OV_RET, f2b(ret)); ovv.append((v(0xE3, full), v(0xE4, full)) == want)
S(OB.OV_SPORT, b'\x5A'); sp1 = v(0xE5, full); S(OB.OV_SPORT, b'\x00'); sp0 = v(0xE5, full)
check('E3 / E4 / E5: overrun time left (0.1 s), retard (0.25 deg), sport mode (0x5A)', all(ovv) and (sp1, sp0) == (1, 0)
      and v(0xE3, image(ov=False)) == 0, str(ovv))

# ---- E6-E8: the ignition cut's decision, checked against the ignition cut's own code (RETARD -> CUTCHK) on the same inputs
ig_code, _, RETARD = IG.assemble(A)
ig_here = bytes(rom[IG.CODE:IG.CODE + len(ig_code)]) == ig_code and bytes(rom[IG.OH_CODE:IG.OH_END]) == IG.assemble_overheat(A)
check('E6-E8 with the ignition cut not installed: off / not cutting / 0 rpm', (v(0xE6, image(ig=False)), v(0xE7, image(ig=False)),
      answer(0xE8, image(ig=False))) == (0, 0, b'\x00\x00'))
if not ig_here:
    print('(E6-E8 cross-check with the ignition-cut code: not applicable - this ROM has no current ignition cut)')
else:
    S(OB.TC_CUT, b'\x00')                                          # the TC part of CUTCHK stays out of it
    def real_cut(img, rpm):
        S(A['rpm'], f2b(rpm)); S(A['spark_term'], f2b(20.0))
        c = OCPU(img, ram); c.r[15] = SP0; c.call(RETARD)
        assert c.r[15] == SP0
        return int(abs(c.fr[1] - 20.0) > 1e-6)
    fcut = struct.unpack_from('>f', rom, A['fuel_cut_rpm'])[0]
    mism, modes, n = [], set(), 0
    for en, clutch, speed, pedal, launch, fs, ohot in itertools.product((1.0, 0.0), (0, 1), (0.0, 30.0), (30.0, 95.0),
                                                                          (0.0, 4200.0), (0.0, 6300.0), (False, True)):
        img = image(igt={'EN': en, 'OFS': -300.0, 'LAUNCH': launch, 'FS': fs, 'VSPLIT': 10.0, 'FSAPP': 80.0, 'RET': 5.0,
                         'OHEN': 1.0, 'OHT1': 110.0, 'OHT2': 120.0, 'OHRPM': 5000.0})
        S(A['clutch'], bytes([clutch])); S(A['speed'], f2b(speed)); S(A.get('igncut_pedal') or A['pedal_in'], f2b(pedal))
        if A.get('ect'): S(A['ect'], f2b(125.0 if ohot else 90.0))
        mode = 0 if en <= 0 else (2 if clutch and speed < 10 and launch > 0 else 3 if clutch and speed >= 10 and fs > 0 and pedal >= 80
                                  else 1)
        cut = v(0xE8, img); modes.add(mode)
        if v(0xE6, img) != mode: mism.append(('mode', en, clutch, speed, pedal, launch, fs, v(0xE6, img), mode))
        for rpm in ((cut - 1.0, cut + 1.0) if mode else (3000.0, fcut + 500.0)):
            n += 1
            S(A['rpm'], f2b(rpm)); mine = v(0xE7, img)
            if mine != real_cut(img, rpm): mism.append(('cut', en, clutch, speed, pedal, launch, fs, ohot, rpm, mine))
        if mode and not ohot and cut != int({1: fcut - 300.0, 2: launch, 3: fs}[mode]): mism.append(('rpm', mode, cut))
        if mode and ohot and A.get('ect') and cut > 5000: mism.append(('overheat cap missing', mode, cut))
    check(f'E6-E8 match the ignition cut\'s own code: mode, cutting just above / not just below the reported cut RPM, '
          f'overheat cap ({n} cases, modes {sorted(modes)})', not mism and modes == {0, 1, 2, 3}, str(mism[:3]))
print('ALL PASS' if ok else 'SOME FAILED')
