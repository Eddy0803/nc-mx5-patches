"""Emulate rotational idle v7: DSC/TCS-off toggle, TARGET hysteresis, stacked COP priority.

usage: python rotidle_emu.py
"""
import struct, os, sys, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.normpath(os.path.join(here, '..'))
sys.path.insert(0, os.path.join(root, 'scripts'))

sys.path.insert(0, here)
from sh2emu import f2b, b2f, CPU, load


class ICPU(CPU):
    def step(self, pc, slot=False):
        op = struct.unpack_from('>H', self.rom, pc)[0]; n = (op >> 8) & 15; m = (op >> 4) & 15
        if op & 0xF0FF == 0x4022:
            self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
        if op & 0xF0FF == 0x4026:
            self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
        if op >> 12 == 0xB:
            assert not slot; d = op & 0xFFF; d = d - 4096 if d & 0x800 else d
            self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
        if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2
        if op == 0x0018: self.T = 1; return pc + 2
        if op == 0x0008: self.T = 0; return pc + 2
        if op & 0xF0FF == 0x400B:
            assert not slot; t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
        if op & 0xF00F == 0xF00B:
            m = (op >> 4) & 15; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
        if op & 0xF0FF == 0xF09D: self.setf(n, 1.0); return pc + 2
        if op >> 8 == 0x81:
            self.wmem(self.r[(op >> 4) & 15] + (op & 15) * 2, struct.pack('>H', self.r[0] & 0xFFFF)); return pc + 2
        if op >> 8 == 0x85:
            w = struct.unpack('>H', self.mem(self.r[(op >> 4) & 15] + (op & 15) * 2, 2))[0]
            self.setr(0, w - 65536 if w & 0x8000 else w); return pc + 2
        if op & 0xF00F == 0x2006:
            m = (op >> 4) & 15; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
        if op & 0xF00F == 0x6006:
            m = (op >> 4) & 15; self.setr(n, struct.unpack('>I', self.mem(self.r[m], 4))[0]); self.setr(m, self.r[m] + 4); return pc + 2
        if op & 0xF00F == 0x2009: self.setr(n, self.r[n] & self.r[m]); return pc + 2
        if op & 0xF00F == 0x600C: self.setr(n, self.r[m] & 0xFF); return pc + 2  # extu.b / mov.b zx
        if op & 0xF0FF == 0x0029: self.setr(n, self.T); return pc + 2
        return super().step(pc, slot)




AD, RI, OV = (load(n) for n in ('addrs', 'build_rotidle', 'build_overrun'))
A = dict(AD.LFJ1EE)
FACT = A['coil_sched']
STUB = 0x3F000
TCS_RAM = 0xFFFF7104          # fake TCS byte in unused RAM


def make_rom():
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
    gb = 0xC0000
    for i, v in enumerate((4.10, 3.136, 1.888, 1.330, 1.000, 0.814, 0.0)):
        rom[gb + 4 * i:gb + 4 * i + 4] = f2b(v)
    rom[STUB:STUB + 4] = struct.pack('>HH', 0x000B, 0x0009)
    rom[A['coil_lit']:A['coil_lit'] + 4] = struct.pack('>I', STUB)
    A['coil_sched'] = STUB
    rom[A['pedal_copy']:A['pedal_copy'] + 4] = struct.pack('>HH', 0x000B, 0x0009)
    for lit in A['task_literals']:
        rom[lit:lit + 4] = struct.pack('>I', A['pedal_copy'])
    # TCS byte like NC Patcher capture: off when (byte & 0x01) == 0x01
    rom[OV.TCS['TCSA']:OV.TCS['TCSA'] + 4] = struct.pack('>I', TCS_RAM)
    rom[OV.TCS['TCSM']] = 0x01
    rom[OV.TCS['TCSV']] = 0x01
    return rom


rom = make_rom()
assert RI.install(rom, {'EN': 1.0, 'PERIOD': 5.0, 'NCUT': 1.0, 'TARGET': 1250.0,
                        'MAXRPM': 2000.0, 'MAXPED': 5.0, 'MAXVSS': 10.0,
                        'MINECT': 70.0, 'AIRPED': 8.0, 'MAXT': 15.0}, A=A)

ram = bytearray(0x10000)
S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
R = lambda a, n: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + n])
failed = []


def check(name, cond, detail=''):
    if cond:
        print(f'  PASS  {name}')
    else:
        print(f'  FAIL  {name}  {detail}')
        failed.append(name)


def tables(**kw):
    cur = RI.read_tables(rom); cur.update(kw); RI.write_tables(rom, cur)


def inputs(rpm=1300.0, vss=0.0, pedal=0.0, brake=0, ect=90.0, tcs_off=True):
    S(A['rpm'], f2b(rpm)); S(A['speed'], f2b(vss))
    S(A.get('igncut_pedal') or A['pedal_in'], f2b(pedal))
    S(A['brake'], bytes([brake]))
    if A.get('ect') is not None:
        S(A['ect'], f2b(ect))
    S(TCS_RAM, bytes([0x01 if tcs_off else 0x00]))


def run_task():
    entry = struct.unpack_from('>I', rom, A['task_literals'][0])[0]
    c = ICPU(rom, ram); c.r[15] = 0xFFFFE000; c.PR = 0xDEAD0
    pc = entry; k = 0
    while pc != 0xDEAD0:
        pc = c.step(pc); k += 1
        assert k < 500
    return c


def fire(cyl=0):
    """Returns (cut, last_cyl_0based_or_None, cpu). cut = early rts (any priority)."""
    c = ICPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = cyl; c.PR = 0xDEAD0
    pc = RI.CODE; k = 0
    while pc != 0xDEAD0 and pc != STUB:
        pc = c.step(pc); k += 1
        assert k < 400
    cut = pc == 0xDEAD0
    last_enc = R(RI.RAM_STATE + 8, 1)[0]
    last = (last_enc - 1) if last_enc else None
    return cut, last, c


def ri_cutting():
    return R(RI.RAM_STATE + 1, 1)[0]


def reset_state():
    S(RI.RAM_STATE, bytes(16))
    S(RI.RAM_TC_PEND, bytes([0]))


print('rotational idle emulator (DSC/TCS-off toggle + COP cuts v7)')
tables()
reset_state()
inputs(tcs_off=False)
run_task(); cut, last, _ = fire(0)
check('DSC on: not engaged', R(RI.RAM_STATE + 2, 1)[0] != RI.ENGAGED, hex(R(RI.RAM_STATE + 2, 1)[0]))
check('DSC on: no cut', not cut)

reset_state()
inputs(tcs_off=True, rpm=1300.0)
run_task()
check('DSC off (press once): engaged', R(RI.RAM_STATE + 2, 1)[0] == RI.ENGAGED)

# stay engaged across task calls while DSC remains off (latched, not momentary)
inputs(tcs_off=True, rpm=1300.0)
run_task(); run_task()
check('DSC still off: stays engaged', R(RI.RAM_STATE + 2, 1)[0] == RI.ENGAGED)

# pattern while above target
FO = RI.FIRING_ORDER
pattern = []; cut_cyls = []
for i in range(20):
    cut, last, _ = fire(FO[i % 4])
    pattern.append(1 if cut else 0)
    if cut:
        cut_cyls.append(last)
check('period 5 ncut 1 above target',
      all(sum(pattern[i:i + 5]) == 1 for i in range(0, 20, 5)), str(pattern))
check('cuts remember cylinder IDs', len(set(cut_cyls)) >= 3, str(cut_cyls))
check('rotidle pattern sets cutting flag', ri_cutting() == 1)

reset_state()
inputs(tcs_off=True, rpm=1100.0)   # below target
run_task()
cuts = [fire(FO[i % 4])[0] for i in range(10)]
check('below target: air only, no cuts', all(c == 0 for c in cuts), str(cuts))

# TARGET anti-chatter hysteresis: once cutting, stay cutting until Target - band
reset_state()
inputs(tcs_off=True, rpm=1300.0)
run_task()
for i in range(5):
    fire(FO[i % 4])
check('above target armed cutting flag', ri_cutting() == 1)
inputs(tcs_off=True, rpm=1220.0)   # Target 1250 - 50 < 1220 < 1250
run_task()
hyst_cuts = [fire(FO[i % 4])[0] for i in range(10)]
check('hysteresis: still patterns between Target-band and Target',
      any(hyst_cuts) and ri_cutting() == 1, str(hyst_cuts))
inputs(tcs_off=True, rpm=1190.0)   # below Target - band
run_task()
below = [fire(FO[i % 4])[0] for i in range(8)]
check('hysteresis: below Target-band stops cuts', all(c == 0 for c in below) and ri_cutting() == 0, str(below))

# air bump
reset_state()
inputs(tcs_off=True, rpm=1300.0)
S(A['pedal_out'], f2b(0.0))
run_task()
ped = struct.unpack('>f', R(A['pedal_out'], 4))[0]
check('air bump while DSC off', abs(ped - 8.0) < 1e-4, str(ped))

# key-on, engine off: must not engage (it used to, then timed out and stayed locked out at idle - car 2026-12-14)
reset_state()
inputs(tcs_off=True, rpm=0.0)
for _ in range(int(RI.CALLS_PER_SEC * 20)): run_task()
check('engine off (rpm 0) with DSC off: never engages, no lockout', R(RI.RAM_STATE + 2, 1)[0] != RI.ENGAGED
      and R(RI.RAM_STATE + 3, 1)[0] != RI.LOCKOUT)
inputs(tcs_off=True, rpm=1000.0)
run_task()
check('engine started: engages at once', R(RI.RAM_STATE + 2, 1)[0] == RI.ENGAGED and R(RI.RAM_STATE + 3, 1)[0] != RI.LOCKOUT)
for _ in range(int(RI.CALLS_PER_SEC * 15) + 5): run_task()
check('after Max time (15 s) running: rests (lockout)', R(RI.RAM_STATE + 3, 1)[0] == RI.LOCKOUT)
inputs(tcs_off=True, rpm=1000.0, pedal=20.0); run_task()
inputs(tcs_off=True, rpm=1000.0); run_task()
check('a blip of the pedal re-arms it', R(RI.RAM_STATE + 2, 1)[0] == RI.ENGAGED and R(RI.RAM_STATE + 3, 1)[0] != RI.LOCKOUT)
inputs(tcs_off=True, rpm=1300.0)

# press again: DSC/TCS back on
inputs(tcs_off=False)
run_task()
check('DSC on again: disengages', R(RI.RAM_STATE + 2, 1)[0] != RI.ENGAGED)

# TC pending path (no rotidle engage needed)
reset_state()
inputs(tcs_off=False)
S(RI.RAM_TC_PEND, bytes([2]))
cut_cyls = []
for i in range(4):
    cut, last, _ = fire(FO[i % 4])
    if cut:
        cut_cyls.append(last)
check('TC pending consumes 2 rotating cuts', len(cut_cyls) == 2 and R(RI.RAM_TC_PEND, 1)[0] == 0, str(cut_cyls))
check('TC pending cut different cylinders', len(set(cut_cyls)) == 2, str(cut_cyls))
check('TC skip does not set rotidle cutting flag', ri_cutting() == 0)

# same-cylinder deferral: pending stays until a different cyl fires
reset_state()
inputs(tcs_off=False)
S(RI.RAM_TC_PEND, bytes([1]))
S(RI.RAM_STATE + 8, bytes([1]))   # last cut was cyl 0 (encoded +1)
cut_same, _, _ = fire(0)
check('TC defers same cylinder as last cut', not cut_same and R(RI.RAM_TC_PEND, 1)[0] == 1)
cut_next, last_next, _ = fire(2)
check('TC consumes on next different cylinder', cut_next and last_next == 2 and R(RI.RAM_TC_PEND, 1)[0] == 0)

# igncut hard cut via Enable + hysteresis latch (shared coil hook)
reset_state()
inputs(tcs_off=False)
rom[RI.IG_EN:RI.IG_EN + 4] = f2b(1.0)
S(RI.RAM_IG_LATCH, bytes([1]))
ig_cuts = [fire(FO[i % 4])[0] for i in range(4)]
check('igncut latch: skips every COP firing', all(ig_cuts), str(ig_cuts))
check('igncut skip does not set rotidle cutting flag', ri_cutting() == 0)
S(RI.RAM_IG_LATCH, bytes([0]))
ig_ok = [fire(FO[i % 4])[0] for i in range(4)]
check('igncut latch clear: charges normally', not any(ig_ok), str(ig_ok))
S(RI.RAM_IG_LATCH, bytes([1]))
rom[RI.IG_EN:RI.IG_EN + 4] = f2b(0.0)
ig_off = [fire(FO[i % 4])[0] for i in range(4)]
check('igncut Enable 0: ignores latch', not any(ig_off), str(ig_off))
rom[RI.IG_EN:RI.IG_EN + 4] = f2b(1.0)

# igncut drains TC pending (no post-limiter burst)
reset_state()
S(RI.RAM_IG_LATCH, bytes([1]))
S(RI.RAM_TC_PEND, bytes([2]))
fire(0); fire(2)
check('igncut drains TC pending', R(RI.RAM_TC_PEND, 1)[0] == 0, str(R(RI.RAM_TC_PEND, 1)[0]))
S(RI.RAM_IG_LATCH, bytes([0]))

# stacked: rotidle cutting flag survives an igncut skip
reset_state()
inputs(tcs_off=True, rpm=1300.0)
run_task()
for i in range(5):
    fire(FO[i % 4])
check('pre-stack rotidle cutting armed', ri_cutting() == 1)
S(RI.RAM_IG_LATCH, bytes([1]))
fire(0)
check('igncut over rotidle leaves cutting flag', ri_cutting() == 1)
S(RI.RAM_IG_LATCH, bytes([0]))
inputs(tcs_off=True, rpm=1220.0)
run_task()
check('rotidle hysteresis still armed after igncut', any(fire(FO[i % 4])[0] for i in range(5)))

tables(PERIOD=6.0)
check('even period bumped odd', RI.read_tables(rom)['PERIOD'] == 7.0)

# soft-fail: no coil addresses → ensure_coil_hook does not raise
soft = RI.ensure_coil_hook(bytearray(b'\xFF' * 0x100000), A={**A, 'coil_sched': None, 'coil_lit': None, 'cal': 'L831ED'})
check('ensure_coil_hook soft-fails without coil addrs', soft and 'shared-dwell' in soft[0].lower(), str(soft))

c1 = bytearray(rom)
RI.install(c1, A=A)
check('reinstall stable', c1 == rom)
c2 = bytearray(rom)
assert RI.remove(c2, A)
check('remove restores coil lit', struct.unpack_from('>I', c2, A['coil_lit'])[0] == STUB)

if failed:
    print(f'\n{len(failed)} FAILED: {failed}')
    sys.exit(1)
print('\nALL PASS')
