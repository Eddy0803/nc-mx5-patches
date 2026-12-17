"""Emulate the ignition-cut routines from a ROM with igncut installed.

Hard spark drops use the shared COP coil hook (Enable + latch FFFFAC58); timing retard
stays on the RETARD path. Without coil addresses the legacy shared-dwell cut remains.

usage:
  python igncut_emu.py                  # synthetic LFJ1EE (COP path)
  python igncut_emu.py rom_with_igncut.bin [addresses.json]
"""
import sys, struct, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.normpath(os.path.join(here, '..'))
sys.path.insert(0, here)
from sh2emu import f2b, b2f, CPU, load


class ICPU(CPU):
    def step(self, pc, slot=False):
        op = struct.unpack_from('>H', self.rom, pc)[0]; n = (op >> 8) & 15; m = (op >> 4) & 15
        if op & 0xF0FF == 0x4022:                                     # sts.l pr,@-rn
            self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
        if op & 0xF0FF == 0x4026:                                     # lds.l @rn+,pr
            self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
        if op >> 12 == 0xB:                                           # bsr
            assert not slot; d = op & 0xFFF; d = d - 4096 if d & 0x800 else d
            self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
        if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2   # tst #imm,r0
        if op == 0x0018: self.T = 1; return pc + 2                     # sett
        if op == 0x0008: self.T = 0; return pc + 2                     # clrt
        if op & 0xF0FF == 0x400B:                                     # jsr @rn
            assert not slot; t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
        if op & 0xF00F == 0xF00B:                                     # fmov.s frm,@-rn
            m = (op >> 4) & 15; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
        if op & 0xF0FF == 0xF09D: self.setf(n, 1.0); return pc + 2     # fldi1
        if op >> 8 == 0x81:
            self.wmem(self.r[(op >> 4) & 15] + (op & 15) * 2, struct.pack('>H', self.r[0] & 0xFFFF)); return pc + 2
        if op >> 8 == 0x85:
            w = struct.unpack('>H', self.mem(self.r[(op >> 4) & 15] + (op & 15) * 2, 2))[0]
            self.setr(0, w - 65536 if w & 0x8000 else w); return pc + 2
        if op & 0xF00F == 0x2006:                                     # mov.l rm,@-rn
            self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
        if op & 0xF00F == 0x6006:                                     # mov.l @rm+,rn
            self.setr(n, struct.unpack('>I', self.mem(self.r[m], 4))[0]); self.setr(m, self.r[m] + 4); return pc + 2
        if op & 0xF00F == 0x2009: self.setr(n, self.r[n] & self.r[m]); return pc + 2
        if op & 0xF00F == 0x600C: self.setr(n, self.r[m] & 0xFF); return pc + 2
        if op & 0xF0FF == 0x0029: self.setr(n, self.T); return pc + 2
        return super().step(pc, slot)




AD, IG, RI = (load(n) for n in ('addrs', 'build_igncut', 'build_rotidle'))
STUB = 0x3F000
LATCH = IG.RAM_LATCH


def make_synthetic():
    A = dict(AD.LFJ1EE)
    rom = bytearray(b'\xFF' * 0x100000)
    rom[A['id_offset']:A['id_offset'] + 6] = b'LFJ1EE'
    rom[0xB8000:0xB8006] = b'LFJ1EE'
    rom[A['dwell_site']:A['dwell_site'] + 26] = bytes.fromhex(A['dwell_orig'])
    rom[A['spark_site']:A['spark_site'] + 8] = bytes.fromhex(A['spark_orig'])
    d, s = AD.dwell_info(A), AD.spark_info(A)
    rom[d['dwell_lit']:d['dwell_lit'] + 4] = struct.pack('>I', A['factory_short_dwell'])
    rom[s['term_lit']:s['term_lit'] + 4] = struct.pack('>I', A['spark_term'])
    rom[A['factory_short_dwell']:A['factory_short_dwell'] + 4] = f2b(0.768)
    rom[A['fuel_cut_rpm']:A['fuel_cut_rpm'] + 4] = f2b(7000.0)
    rom[STUB:STUB + 4] = struct.pack('>HH', 0x000B, 0x0009)
    rom[A['coil_lit']:A['coil_lit'] + 4] = struct.pack('>I', STUB)
    A['coil_sched'] = STUB
    notes = IG.install(rom, keep_tables=False, A=A)
    return rom, A, notes


if len(sys.argv) >= 2 and not sys.argv[1].startswith('-'):
    rom = bytearray(open(sys.argv[1], 'rb').read())
    if len(sys.argv) >= 3:
        A = AD.from_json(open(sys.argv[2], encoding='utf-8').read())
    else:
        A = AD.for_rom(rom)
    synthetic = False
else:
    rom, A, syn_notes = make_synthetic()
    synthetic = True
    print('synthetic LFJ1EE:', '; '.join(syn_notes))

ram = bytearray(0x10000)
S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
RB = lambda a, n: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
DWELL = 0xFE000
RETARD = struct.unpack_from('>I', rom, AD.spark_info(A)['term_lit'])[0]
if RETARD == IG.TC_SPARK:
    # TC spark in front: retard is whatever TC calls — for direct tests use assembled retard
    RETARD = IG.assemble(A)[2]
assert struct.unpack_from('>I', rom, AD.dwell_info(A)['dwell_lit'])[0] == DWELL, 'ignition cut not installed in this ROM'
cop = IG.coil_available(A) and RI.coil_hook_present(rom)
FACT = struct.unpack_from('>I', rom, RI.COIL_NEXT)[0] if cop else None


def tables(en=1.0, ofs=-300.0, dw=0.3, ret=5.0, fs=0.0, launch=0.0, vsplit=10.0, fsapp=80.0, fuelcut=7000.0, tc=None,
           oh=0.0, oht1=110.0, oht2=120.0, ohrpm=5000.0, hyst=0.0):
    for a, v in ((0xFE180, en), (0xFE184, ofs), (0xFE188, dw), (0xFE18C, ret), (0xFE190, fs), (0xFE194, launch),
                 (0xFE198, vsplit), (0xFE19C, fsapp), (A['fuel_cut_rpm'], fuelcut),
                 (0xFE1A0, oh), (0xFE1A4, oht1), (0xFE1A8, oht2), (0xFE1AC, ohrpm)):
        rom[a:a + 4] = f2b(v)
    rom[0xFE1B0:0xFE1B4] = b'\xFF\xFF\xFF\xFF' if hyst is None else f2b(hyst)
    rom[0xFE380:0xFE384] = b'\xFF\xFF\xFF\xFF' if tc is None else f2b(tc)


def run(entry, rpm, vss=0.0, clutch=0, pedal=0.0, flag=0, term=0.0, tcflag=0, ect=90.0, latch=0, keep=False, **tb):
    tables(**tb)
    if not keep: ram[:] = bytes(0x10000)
    if latch is not None: S(LATCH, bytes([latch]))
    if A.get('ect'): S(A['ect'], f2b(ect))
    S(A['rpm'], f2b(rpm)); S(A['speed'], f2b(vss)); S(A.get('igncut_pedal') or A['pedal_in'], f2b(pedal)); S(A['clutch'], bytes([clutch]))
    S(A['dwell_flag'], bytes([flag])); S(A['spark_term'], f2b(term)); S(0xFFFFAC4B, bytes([tcflag]))
    c = ICPU(rom, ram); c.r[15] = 0xFFFFE000
    for k in (2, 4, 13, 14): c.fr[k] = 111.0 + k
    c.r[4] = 0x1234; c.call(entry)
    assert c.r[15] == 0xFFFFE000, 'stack not balanced'
    assert c.tr <= {0, 1, 15} and c.tf <= {0, 1, 2, 3, 5}, (c.tr, c.tf)
    return c


def fire(cyl=0):
    c = ICPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = cyl; c.PR = 0xDEAD0
    pc = RI.COIL; k = 0
    while pc not in (0xDEAD0, FACT) and k < 400:
        pc = c.step(pc); k += 1
    return pc == 0xDEAD0, c  # True = skipped (hard cut)


ok = True
def check(name, cond, info=''):
    global ok; ok &= bool(cond); print(f'{"PASS" if cond else "FAIL"}  {name} {info}')


D, R = DWELL, RETARD
check('COP coil hook present for hard cuts' if cop else 'legacy shared-dwell hard cuts (no coil addresses)',
      cop if IG.coil_available(A) else (not cop))

c = run(D, 1000, flag=0x20); check('factory short-dwell flag set -> factory dwell kept', c.T == 1 and abs(c.fr[3] - b2f(bytes(rom[A['factory_short_dwell']:A['factory_short_dwell'] + 4]))) < 1e-6)
c = run(D, 1000); check('idle -> normal dwell map', c.T == 0)
c = run(D, 6750, fuelcut=7000)
if cop:
    check('rev limiter: COP mode does not shorten shared dwell', c.T == 0)
    check('  ... but sets hysteresis latch', RB(LATCH, 1)[0] == 1)
else:
    check('rev limiter: 6750 > 7000-300 -> cut, dwell 0.3', c.T == 1 and abs(c.fr[3] - 0.3) < 1e-6, f'fr3={c.fr[3]:.3f}')
c = run(D, 6650, fuelcut=7000); check('6650 below 6700 -> no cut (latch clear)', RB(LATCH, 1)[0] == 0 and (c.T == 0 if not cop else True))
c = run(D, 7050, fuelcut=7300); check('follows the RPM Fuel Cut table (7300 -> cut at 7000): 7050 cuts', RB(LATCH, 1)[0] == 1)
c = run(D, 6950, fuelcut=7300); check('... 6950 does not', RB(LATCH, 1)[0] == 0)
c = run(D, 6750, en=0.0); check('Enable 0 -> no cut', RB(LATCH, 1)[0] == 0 if not cop else c.T == 0)
if not cop:
    c = run(D, 6750, dw=0.05); check('dwell floor 0.2 ms', abs(c.fr[3] - 0.2) < 1e-6, f'fr3={c.fr[3]:.3f}')
# launch / flat shift via latch (and retard)
c = run(D, 4600, vss=0.0, clutch=1, launch=0.0); check('launch off: clutch in, stationary, 4600 -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 4600, vss=0.0, clutch=1, launch=4500); check('launch 4500: clutch in, stationary, 4600 -> cut', RB(LATCH, 1)[0] == 1)
c = run(D, 4400, vss=0.0, clutch=1, launch=4500); check('launch 4500: 4400 -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 4600, vss=0.0, clutch=0, launch=4500); check('launch 4500: clutch up (neutral rev) -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 4600, vss=9.0, clutch=1, launch=4500); check('launch applies below the split speed (9 < 10 km/h)', RB(LATCH, 1)[0] == 1)
c = run(D, 5400, vss=60.0, clutch=1, pedal=100.0, fs=5300); check('flat shift 5300: 60 km/h, clutch in, pedal 100, 5400 -> cut', RB(LATCH, 1)[0] == 1)
c = run(D, 5200, vss=60.0, clutch=1, pedal=100.0, fs=5300); check('flat shift 5300: 5200 -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 6600, vss=60.0, clutch=1, pedal=100.0, fs=5300); check('flat shift from 6600 -> cut (no fuel cut involved)', RB(LATCH, 1)[0] == 1)
c = run(D, 5400, vss=60.0, clutch=1, pedal=50.0, fs=5300); check('normal shift (pedal 50 < 80) -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 5400, vss=60.0, clutch=0, pedal=100.0, fs=5300); check('clutch up at full throttle -> normal limiter only', RB(LATCH, 1)[0] == 0)
c = run(D, 5400, vss=60.0, clutch=1, pedal=100.0, fs=0.0); check('flat shift off (0) -> no cut', RB(LATCH, 1)[0] == 0)
c = run(D, 4600, vss=60.0, clutch=1, pedal=100.0, launch=4500, fs=0.0); check('launch RPM not used when moving', RB(LATCH, 1)[0] == 0)
c = run(D, 5400, vss=5.0, clutch=1, pedal=100.0, fs=5300); check('flat shift RPM not used when stationary', RB(LATCH, 1)[0] == 0)
# TC spark drops: with COP they are coil skips (pending AC4E), so AC4B doesn't cut here; without coil addresses AC4B
# cuts through shared dwell, as up to 0.9.65
c = run(D, 2500, tcflag=1, tc=None); check('TC flag ignored when TC tables erased', c.T == 0)
c = run(D, 2500, tcflag=0, tc=1.0); check('TC Enable on, flag clear: no cut', c.T == 0)
if IG.coil_available(A):
    c = run(D, 2500, tcflag=1, tc=1.0); check('COP: TC AC4B does not shorten dwell (the coil hook cuts instead)', c.T == 0)
else:
    c = run(D, 2500, tcflag=1, tc=1.0); check('no coil addresses: TC AC4B cuts (shared dwell, as up to 0.9.65)', c.T == 1)
# retard (unchanged path)
c = run(R, 1000, term=2.5); check('retard: not cutting -> term unchanged', abs(c.fr[1] - 2.5) < 1e-6, f'fr1={c.fr[1]}')
c = run(R, 6750, term=0.0, ret=5.0); check('retard: cutting -> +5 (the term is a retard)', abs(c.fr[1] - 5.0) < 1e-6, f'fr1={c.fr[1]}')
c = run(R, 4600, vss=0.0, clutch=1, launch=4500, term=1.0, ret=5.0); check('retard during launch -> 1+5 = 6', abs(c.fr[1] - 6.0) < 1e-6)
c = run(R, 6750, term=0.0); check('caller registers fr2/fr4/fr13/fr14 and r4 preserved (retard path)',
                                   c.fr[2] == 113.0 and c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)
c = run(D, 6750); check('caller fr4/fr13/fr14 and r4 preserved (dwell path)', c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)

if cop:
    # hard COP skips while Enable + latch
    run(D, 6750)  # sets latch
    skips = []
    for i, cyl in enumerate(RI.FIRING_ORDER * 2):
        skipped, _ = fire(cyl)
        skips.append(skipped)
    check('COP hook skips every firing while latch set', all(skips), str(skips))
    run(D, 1000)  # clears latch
    skips = [fire(c)[0] for c in RI.FIRING_ORDER]
    check('COP hook charges normally when not cutting', not any(skips), str(skips))
    run(D, 6750, en=0.0, latch=1)  # Enable off, stale latch
    skips = [fire(c)[0] for c in RI.FIRING_ORDER]
    check('Enable 0: coil hook ignores stale latch', not any(skips), str(skips))

# overheat protection (coolant-based rev limit; only above Start temp)
if A.get('ect'):
    c = run(D, 6750, oh=0.0, ect=125.0); check('overheat off: 125 C, 6750 -> normal limiter (cut)', RB(LATCH, 1)[0] == 1)
    c = run(D, 6650, oh=0.0, ect=125.0); check('overheat off: 125 C, 6650 -> no cut (limit still 6700)', RB(LATCH, 1)[0] == 0)
    c = run(D, 6650, oh=1.0, ect=105.0); check('overheat on, 105 C (below 110): limit unchanged, 6650 no cut', RB(LATCH, 1)[0] == 0)
    c = run(D, 6650, oh=1.0, ect=110.0); check('  110 C (= start): unchanged', RB(LATCH, 1)[0] == 0)
    c = run(D, 5900, oh=1.0, ect=115.0); check('  115 C: limit 5850 -> 5900 cuts', RB(LATCH, 1)[0] == 1)
    c = run(D, 5800, oh=1.0, ect=115.0); check('  115 C: 5800 does not', RB(LATCH, 1)[0] == 0)
    c = run(D, 5050, oh=1.0, ect=120.0); check('  120 C (= full): limit 5000 -> 5050 cuts', RB(LATCH, 1)[0] == 1)
    c = run(D, 4950, oh=1.0, ect=130.0); check('  130 C: still 5000 -> 4950 no cut', RB(LATCH, 1)[0] == 0)
    c = run(D, 4300, vss=0.0, clutch=1, launch=4500, oh=1.0, ect=125.0); check('  launch 4500 below the overheat limit: unchanged (4300 no cut)', RB(LATCH, 1)[0] == 0)
    c = run(D, 5100, vss=60.0, clutch=1, pedal=100.0, fs=5300, oh=1.0, ect=125.0); check('  flat shift 5300 capped at 5000 when hot (5100 cuts)', RB(LATCH, 1)[0] == 1)
    c = run(D, 3100, oh=1.0, ect=125.0, ohrpm=1000.0); check('  Limited RPM 1000 floored at 3000 in code (3100 cuts)', RB(LATCH, 1)[0] == 1)
    c = run(D, 2900, oh=1.0, ect=125.0, ohrpm=1000.0); check('  ... 2900 does not (never cuts near idle)', RB(LATCH, 1)[0] == 0)
    c = run(D, 6650, oh=1.0, ect=125.0, oht1=120.0, oht2=110.0); check('  Full below Start (bad table): full limit, no divide by 0', RB(LATCH, 1)[0] == 1)
    c = run(D, 6650, oh=1.0, ect=125.0, ohrpm=float('nan')); check('  erased Limited RPM (NaN): limit unchanged', RB(LATCH, 1)[0] == 0)
    c = run(D, 6650, oh=float('nan'), ect=125.0); check('  erased Enable (NaN): off', RB(LATCH, 1)[0] == 0)
    c = run(R, 5900, term=0.0, oh=1.0, ect=115.0); check('  retard follows the same capped cut point', abs(c.fr[1] - 5.0) < 1e-6)
    c = run(R, 5900, term=0.0, oh=1.0, ect=125.0); check('  caller registers preserved with overheat active (retard path)',
                                                          c.fr[2] == 113.0 and c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)
    c = run(D, 5900, oh=1.0, ect=125.0); check('  caller registers preserved (dwell path)', c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)
# hysteresis (0.9.57): once cutting, carry on until RPM falls Hysteresis below the cut point (latch FFFFAC58)
if bytes(rom[0xFE200:0xFE2FC]).find(struct.pack('>I', LATCH)) >= 0:
    lat = lambda: ram[LATCH - 0xFFFF0000]
    c = run(D, 6750); check('hysteresis: cutting sets the latch', lat() == 1)
    c = run(D, 6650); check('  not cutting clears it', lat() == 0)
    c = run(D, 6650, latch=1, hyst=0.0); check('  Hysteresis 0: latched, 6650 < 6700 -> stops (as before)', lat() == 0)
    c = run(D, 6600, latch=1, hyst=200.0); check('  Hysteresis 200: latched, 6600 > 6500 -> keeps cutting', lat() == 1)
    c = run(D, 6450, latch=1, hyst=200.0); check('  ... 6450 < 6500 -> stops, latch cleared', lat() == 0)
    c = run(D, 6600, latch=0, hyst=200.0); check('  not latched: 6600 < 6700 -> no cut (it only lowers the point once cutting)', lat() == 0)
    c = run(D, 6250, latch=1, hyst=2000.0); check('  Hysteresis 2000 capped at 500 in code: 6250 > 6200 cuts', lat() == 1)
    c = run(D, 6150, latch=1, hyst=2000.0); check('  ... 6150 does not', lat() == 0)
    c = run(D, 6650, latch=1, hyst=None); check('  erased Hysteresis (NaN): none', lat() == 0)
    c = run(D, 6650, latch=1, hyst=-300.0); check('  negative Hysteresis: none (never raises the cut point)', lat() == 0)
    c = run(D, 6750, latch=1, hyst=-300.0); check('  ... 6750 still cuts', lat() == 1)
    c = run(D, 4400, vss=0.0, clutch=1, launch=4500, latch=1, hyst=200.0); check('  launch 4500: latched, 4400 > 4300 cuts', lat() == 1)
    c = run(D, 4250, vss=0.0, clutch=1, launch=4500, latch=1, hyst=200.0); check('  launch 4500: 4250 does not', lat() == 0)
    c = run(D, 5200, vss=60.0, clutch=1, pedal=100.0, fs=5300, latch=1, hyst=200.0); check('  flat shift 5300: latched, 5200 cuts', lat() == 1)
    c = run(R, 6600, term=0.0, ret=5.0, latch=1, hyst=200.0); check('  retard follows the hysteresis (6600 latched: +5)', abs(c.fr[1] - 5.0) < 1e-6)
    c = run(D, 6600, en=0.0, latch=1, hyst=200.0); check('  Enable 0: no cut, latch left alone', c.T == 0 and lat() == 1)
    c = run(R, 6600, term=0.0, latch=1, hyst=200.0); check('  caller registers preserved (retard path, latched)',
                                                          c.fr[2] == 113.0 and c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)
    c = run(D, 6600, latch=1, hyst=200.0); check('  caller registers preserved (dwell path, latched)', c.fr[4] == 115.0 and c.fr[13] == 124.0 and c.r[4] == 0x1234)
    if A.get('ect'):
        c = run(D, 4900, oh=1.0, ect=125.0, latch=1, hyst=200.0); check('  with the overheat limit (5000): latched, 4900 cuts', lat() == 1)
        c = run(D, 4750, oh=1.0, ect=125.0, latch=1, hyst=200.0); check('  ... 4750 does not', lat() == 0)
    seq, prev = [], None
    for i, rpm in enumerate((6000, 6600, 6690, 6710, 6650, 6550, 6510, 6490, 6600, 6690, 6710)):
        c = run(D, rpm, hyst=200.0, latch=0 if i == 0 else None, keep=i > 0); seq.append(lat())
    check('  sweep 6000..6710..6490..6710 with 200: cuts from 6710 down to 6510, again from 6710',
          seq == [0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 1], seq)
else:
    print('(no hysteresis in this ROM: ignition cut from before 0.9.57)')
print('ALL PASS' if ok else 'SOME FAILED')
sys.exit(0 if ok else 1)
