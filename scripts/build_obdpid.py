"""
OBD live data: the ECU answers a few extra mode $01 PIDs with the wheel speeds and the patches' live states, so they can
be logged while driving (engine running) with NC Patcher's datalogger, an OpenPort 2.0 from its microSD card, or any
OBD-II tool that can ask for a PID by number. Read-only towards the car: it only adds answers, it never changes how the
engine runs. Works with or without the other patches (a patch that isn't installed reads 0).

Why: the NC only allows memory (RAM) reads with the engine OFF, so the patches' states can't be read directly while
driving. Mode $01 requests are answered with the engine running.

PIDs (none is listed in the ECU's supported-PID bitmaps, so generic scan tools never ask for them; reply length 1-2 bytes):
  F1  overrun burst active now (1 = crackling)            F2  overrun armed (1)
  F3  auto-blip allowed: rev-match deceleration gate open (1; also 1 when the gate is off, MinDecel <= 0)
  F4  deceleration, km/h/s (0-255, the smoothed figure rev-match compares with MinDecel; 0 while accelerating)
  F5  front-left wheel speed   F6 front-right   F7 rear-left   F8 rear-right
      (u16 as the ABS unit sends it on CAN 0x4B0: km/h = (x - 10000) / 100; 0xFFFE = invalid)
  F9  traction-control intervention level (0-255 = 0-100 %)
  FA  patches installed: bit0 rev-match, bit1 traction control, bit2 overrun, bit3 ignition cut

How: the ECU's mode $01 handler calls two routines through literals for every requested PID: a support check
(mode, pid -> 0 = answer it) and a data routine (pid, buffer -> number of bytes). Both literals are repointed to SUP and
DATA here, which answer F1-FA themselves and pass every other PID straight to the factory routines (the original
addresses are kept at ORIG_SUP / ORIG_DATA). The two call sites are found by code signature, so the same patch covers
calibrations whose mode $01 handler matches one of SIGS (others report it as not available).

Flash 0xFEC00-0xFEFFF (free, not checksummed; the factory literals are in checksummed code - the flashing tool must
recalculate, as for the other patches). No RAM of its own.
"""
import re, struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(here, name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
SA, AD, IG, RV, OV, TC = (_load(n) for n in ('sh_asm', 'addrs', 'build_igncut', 'build_revmatch', 'build_overrun', 'build_tc'))
Asm = SA.Asm

REGION, REGION_END = 0xFEC00, 0xFF000
ORIG_SUP, ORIG_DATA, VER_ADDR = 0xFEC00, 0xFEC04, 0xFEC08     # factory targets of the two literals; layout version
VERSION = 1
CODE = 0xFEC10
PID_FIRST, PID_LAST = 0xF1, 0xFA
PIDS = {0xF1: 'Overrun burst active', 0xF2: 'Overrun armed', 0xF3: 'Auto-blip allowed (decel gate)',
        0xF4: 'Deceleration km/h/s', 0xF5: 'Front left km/h', 0xF6: 'Front right km/h', 0xF7: 'Rear left km/h',
        0xF8: 'Rear right km/h', 0xF9: 'TC level', 0xFA: 'Patches installed'}

# the other patches' tables (installed <=> the Enable word isn't erased flash) and live RAM
RV_EN, RV_MINDEC, RV_DECEL = RV.TBL['EN'], RV.TBL['MINDEC'], RV.RAM_DECEL
TC_EN, TC_LVL = TC.TBL['EN'], TC.RAM_STATE + 9                    # AC49 intervention level
OV_EN, OV_ARM, OV_ACT = OV.TBL['EN'], OV.RAM_STATE + 4, OV.RAM_STATE + 5
IG_EN = IG.TBL['EN']
OV_MAGIC = 0x5A


def _pat(s):
    rx = b''
    for w in s.split():
        for i in (0, 2):
            b = w[i:i + 2]; rx += b'.' if b == '..' else re.escape(bytes([int(b, 16)]))
    return re.compile(rx, re.S)


# (signature, offset of the mov.l @(disp,PC) that loads the literal). The support check is always called with r4 = 1
# (mode) and r5 = the PID; the data routine with r4 = the PID and r5 = a reply buffer of at least 4 bytes.
SUP_SIGS = [
    # LFJ1EE, LFG3EE (handler with the PID loop inline): ... mov.b @r15,r5 ; mov.l lit,r3 ; jsr @r3 ; mov #1,r4
    (_pat('E041 D3.. E601 2891 65F3 80F4 7504 430B 6463 DB.. 4E15 8F.. 6CA3 D3.. E601 65F3 430B 6463 65F0 D3.. 430B E401'), 38),
    # LF9WEB (PID loop in its own function, the support check held in r11): mov.l lit,r11 ... jsr @r11 ; mov #1,r4
    (_pat('DB.. 2F96 2F86 6863 D9.. 4F22 8F.. 3A4C 6EA4 65E3 4B0B E401'), 0),
    # LFLPEA (later software): mov.b @(r0,r12),r14 ; extu.b ; mov.l lit,r2 ; mov r14,r5 ; jsr @r2 ; mov r10,r4 (= 1)
    (_pat('60D3 0ECC 6EEC D2.. 65E3 420B 64A3 620C 2228 8B..'), 6),
]
DATA_SIGS = [
    # LFJ1EE, LFG3EE, LF9WEB: mov r15,r5 ; mov.l lit,r3 ; add #8,r5 ; mov.l r5,@r15 ; mov.b @(15,r15),r0 ; jsr @r3 ; mov r0,r4
    (_pat('65F3 D3.. 7508 2F52 84FF 430B 6403'), 2),
    # LFLPEA: mov.b @(3,r15),r0 ; extu.b r0,r4 ; mov r15,r5 ; mov.l lit,r2 ; jsr @r2 ; add #4,r5 ; ... mov.b r0,@(8,r15)
    (_pat('84F3 640C 65F3 D2.. 420B 7504 600C 2008 8D.. 80F8'), 6),
]


def _lit(rom, ins):
    o = struct.unpack_from('>H', rom, ins)[0]
    assert o >> 12 == 0xD, f'0x{ins:05X} is not mov.l @(disp,PC)'
    return (ins & ~3) + 4 + (o & 0xFF) * 4


def _find(rom, sigs):
    hits = [(m.start() + off) for p, off in sigs for m in p.finditer(bytes(rom[:0xA0000])) if m.start() % 2 == 0]
    return _lit(rom, hits[0]) if len(hits) == 1 else None


def find_sites(rom):
    """-> (support-check literal, data literal) of the mode $01 handler, or None if this software isn't recognised"""
    s, d = _find(rom, SUP_SIGS), _find(rom, DATA_SIGS)
    return (s, d) if s and d else None


def available(rom, A):
    return bool(A.get('wheel_speeds')) and find_sites(rom) is not None


def assemble(A):
    a = Asm(CODE); W = a.w
    # ---- SUP(r4 = mode, r5 = pid): 0 = answer it, for F1..FA; anything else -> the factory check
    a.L('SUP')
    W(0x6053); W(0x600E)                              # r0 = pid (sign-extended: the callers pass it either way)
    W(0xE100 | (PID_FIRST - 0x100) & 0xFF); W(0x3013); a.br('bf', 'SORIG')   # pid >= F1 (signed: -15)
    W(0xE100 | (PID_LAST - 0x100) & 0xFF); W(0x3017); a.br('bt', 'SORIG')    # pid >  FA -> factory
    W(0x000B); W(0xE000)                              # rts ; r0 = 0 (supported)
    a.L('SORIG'); a.lit('movl', 1, 'P_OSUP'); W(0x6112); W(0x412B); W(0x0009)   # jmp @[ORIG_SUP] (PR untouched)
    # ---- DATA(r4 = pid, r5 = buffer): bytes written -> r0
    a.L('DATA')
    W(0x6043); W(0x600E)                              # r0 = pid (sign-extended)
    W(0x6303); W(0x730B); W(0xE203); W(0x3326); a.br('bf', 'WHEEL')   # r3 = pid - F5 ; 0..3 (unsigned) -> wheel speed
    W(0x8800 | PID_FIRST); a.br('bt', 'OVACT')
    W(0x8800 | 0xF2); a.br('bt', 'OVARM')
    W(0x8800 | 0xF3); a.br('bt', 'GATE')
    W(0x8800 | 0xF4); a.br('bt', 'DEC')
    W(0x8800 | 0xF9); a.br('bt', 'TCL')
    W(0x8800 | PID_LAST); a.br('bt', 'INST')
    a.lit('movl', 1, 'P_ODATA'); W(0x6112); W(0x412B); W(0x0009)       # anything else: the factory routine
    # wheel speed: the two raw bytes as the ABS unit sent them (byte reads: no alignment assumption)
    a.L('WHEEL'); W(0x4300)                           # r3 *= 2
    a.lit('movl', 1, 'P_WS'); W(0x313C)               # r1 = &wheel_speeds[pid - F5]
    W(0x6014); W(0x8050); W(0x6010); W(0x8051)        # buf[0] = hi ; buf[1] = lo
    W(0x000B); W(0xE002)                              # rts ; 2 bytes
    # one-byte answers
    a.L('ONE'); a.br('bra', 'B1'); W(0xE001)          # (slot) r0 = 1
    a.L('ZERO'); W(0xE000)
    a.L('B1'); W(0x8050); W(0x000B); W(0xE001)        # buf[0] = r0 ; rts ; 1 byte
    def need(p):                                      # that patch isn't installed (erased Enable) -> answer 0
        a.lit('movl', 1, p); W(0x6012); W(0x88FF); a.br('bt', 'ZERO')
    a.L('OVACT'); need('P_OVEN')
    a.lit('movl', 1, 'P_OVACT'); W(0x6010); W(0x8800 | OV_MAGIC); W(0x0029)   # r0 = (active byte == 0x5A)
    a.br('bra', 'B1'); W(0x0009)
    a.L('OVARM'); need('P_OVEN')
    a.lit('movl', 1, 'P_OVARM'); W(0x6010); W(0x2008); W(0x0029); W(0xCA01)   # r0 = (armed byte != 0)
    a.br('bra', 'B1'); W(0x0009)
    a.L('GATE'); need('P_RVEN')                       # the same test rev-match makes before a downshift blip
    a.lit('movl', 1, 'P_MINDEC'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'ONE')   # MinDecel <= 0 (or NaN): gate off
    a.lit('movl', 1, 'P_DECEL'); W(0xF118); W(0xF015); a.br('bt', 'ZERO')            # MinDecel > decel: shut
    a.br('bra', 'ONE'); W(0x0009)
    a.L('DEC'); need('P_RVEN')
    a.lit('movl', 1, 'P_DECEL'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'ZERO')  # <= 0 or NaN -> 0
    a.lit('mova', 0, 'C_255'); W(0xF108); W(0xF015); a.br('bf', 'DC1'); W(0xF01C)    # cap 255
    a.L('DC1'); W(0xF03D); W(0x005A); a.br('bra', 'B1'); W(0x0009)                    # r0 = int(decel)
    a.L('TCL'); need('P_TCEN')
    a.lit('movl', 1, 'P_TCLVL'); W(0x6010); a.br('bra', 'B1'); W(0x0009)
    a.L('INST'); W(0xE200)
    for bit, p in ((1, 'P_RVEN'), (2, 'P_TCEN'), (4, 'P_OVEN'), (8, 'P_IGEN')):
        a.lit('movl', 1, p); W(0x6012); W(0x88FF); a.br('bt', f'I{bit}')
        W(0x6023); W(0xCB00 | bit); W(0x6203)
        a.L(f'I{bit}')
    W(0x6023); a.br('bra', 'B1'); W(0x0009)
    P = lambda v: struct.pack('>I', v)
    a.pool([('P_OSUP', P(ORIG_SUP)), ('P_ODATA', P(ORIG_DATA)), ('P_WS', P(A['wheel_speeds'])),
            ('P_OVEN', P(OV_EN)), ('P_OVACT', P(OV_ACT)), ('P_OVARM', P(OV_ARM)), ('P_RVEN', P(RV_EN)),
            ('P_MINDEC', P(RV_MINDEC)), ('P_DECEL', P(RV_DECEL)), ('P_TCEN', P(TC_EN)), ('P_TCLVL', P(TC_LVL)),
            ('P_IGEN', P(IG_EN)), ('C_255', struct.pack('>f', 255.0))])
    code = a.assemble()
    assert a.labels['SUP'] == CODE and CODE + len(code) <= REGION_END, hex(CODE + len(code))
    return code, a.labels


def installed(rom):
    s = find_sites(rom)
    return bool(s) and struct.unpack_from('>I', rom, s[0])[0] == CODE


def install(rom, A=None):
    """install, or refresh an earlier version (keeps the factory targets it saved). Returns notes."""
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = A or AD.for_rom(rom)
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    assert A.get('wheel_speeds'), f"OBD live data is not available for {A['cal']} (no wheel-speed address)"
    sites = find_sites(rom)
    assert sites, f"OBD live data is not available for {A['cal']}: its OBD-II (mode $01) code isn't one NC Patcher knows"
    sup_lit, data_lit = sites
    code, lb = assemble(A)
    cur_s, cur_d = (struct.unpack_from('>I', rom, x)[0] for x in sites)
    if cur_s == lb['SUP'] or cur_d == lb['DATA']:    # already installed: the factory targets are in the saved slots
        assert cur_s == lb['SUP'] and cur_d == lb['DATA'], 'OBD live data is only half installed - refusing'
        o_sup, o_dat = struct.unpack_from('>II', rom, ORIG_SUP); note = 'OBD live data already installed: code refreshed'
    else:
        assert all(b == 0xFF for b in rom[REGION:REGION_END]), \
            'flash 0xFEC00-0xFEFFF is not empty - another patch is using it'
        o_sup, o_dat = cur_s, cur_d; note = 'OBD live data installed (PIDs F1-FA)'
    assert 0x1000 <= o_sup < 0xA0000 and 0x1000 <= o_dat < 0xA0000 and o_sup % 2 == 0 and o_dat % 2 == 0, \
        f'unexpected factory targets 0x{o_sup:X} / 0x{o_dat:X} - refusing'
    rom[REGION:REGION_END] = b'\xFF' * (REGION_END - REGION)
    rom[ORIG_SUP:ORIG_SUP + 8] = struct.pack('>II', o_sup, o_dat)
    rom[VER_ADDR] = VERSION
    rom[CODE:CODE + len(code)] = code
    rom[sup_lit:sup_lit + 4] = struct.pack('>I', lb['SUP'])
    rom[data_lit:data_lit + 4] = struct.pack('>I', lb['DATA'])
    return [note]


def remove(rom):
    """factory targets back into the two literals, region erased. False if it wasn't installed."""
    if not installed(rom): return False
    sup_lit, data_lit = find_sites(rom)
    o_sup, o_dat = struct.unpack_from('>II', rom, ORIG_SUP)
    rom[sup_lit:sup_lit + 4] = struct.pack('>I', o_sup)
    rom[data_lit:data_lit + 4] = struct.pack('>I', o_dat)
    rom[REGION:REGION_END] = b'\xFF' * (REGION_END - REGION)
    return True


def main(argv):
    """python build_obdpid.py <your.bin> [remove]   -> "<your> - obd.bin" / "<your> - no obd.bin" next to the input"""
    if len(argv) < 2: sys.exit(main.__doc__)
    src = argv[1]; rom = bytearray(open(src, 'rb').read())
    if argv[2:] == ['remove']:
        if not remove(rom): sys.exit('this ROM has no OBD live data patch')
        out = os.path.splitext(src)[0] + ' - no obd.bin'
    else:
        print('\n'.join(install(rom))); out = os.path.splitext(src)[0] + ' - obd.bin'
    if os.path.exists(out): sys.exit(f'{out} already exists - move it first')
    open(out, 'wb').write(rom); print(f'wrote {out}')


if __name__ == '__main__':
    main(sys.argv)
