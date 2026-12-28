"""
OBD live data: the ECU answers a few extra mode $01 PIDs with the wheel speeds and the patches' live states, so they can
be logged while driving (engine running) with NC Patcher's datalogger, an OpenPort 2.0 from its microSD card, or any
OBD-II tool that can ask for a PID by number. Read-only towards the car: it only adds answers, it never changes how the
engine runs. Works with or without the other patches (a patch that isn't installed reads 0).

Why: the NC only allows memory (RAM) reads with the engine OFF, so the patches' states can't be read directly while
driving. Mode $01 requests are answered with the engine running.

PIDs (none is listed in the ECU's supported-PID bitmaps, so generic scan tools never ask for them; reply length 1-2 bytes;
a patch that isn't installed answers 0):
  F1  overrun burst active now (1 = crackling)            F2  overrun armed (1)
  F3  auto-blip allowed: rev-match deceleration gate open (1; also 1 when the gate is off, MinDecel <= 0)
  F4  deceleration, km/h/s (0-255, the smoothed figure rev-match compares with MinDecel; 0 while accelerating)
  F5  front-left wheel speed   F6 front-right   F7 rear-left   F8 rear-right
      (u16 as the ABS unit sends it on CAN 0x4B0: km/h = (x - 10000) / 100; 0xFFFE = invalid)
  F9  traction-control intervention level (0-255 = 0-100 %)
  FA  patches installed: bit0 rev-match, bit1 traction control, bit2 overrun, bit3 ignition cut
  FB  clutch switch (1 = down)                            FC  brake switch (1 = on)       (the patches' own inputs)
  FD  throttle added by the patches: engine-side pedal - real pedal, % = (x - 128) / 2 (rev-match / anti-stall +, TC -)
  FE  rev-match remembered gear (0-6)                     FF  downshift rev-match switched on (1)
  E1  TC dropping this call's spark (1)                   E2  TC resting after Max Intervention Time (1)
  E3  overrun burst time left, s = x / 10                 E4  overrun retard, deg = x / 4
  E5  overrun sport mode on (1)
  E6  ignition cut mode: 0 off, 1 rev limiter, 2 launch, 3 flat shift   E7  ignition cut cutting now (1)
  E8  ignition cut RPM now (u16, after the overheat cap; 0 = off)
      E6-E8 follow the ignition cut's own decision (CUTCHK), from its tables and the same RAM inputs (the Flat Shift RPM
      through the ignition cut's own pointer, which the smart flat shift moves to its target) - the
      ignition-cut code itself is untouched; tests/obdpid_emu.py checks E7 against it. Its overheat cap (OHLIM, 0xFE200)
      is called only if that code is there (its first instruction is checked at run time).

How: the ECU's mode $01 handler calls two routines through literals for every requested PID: a support check
(mode, pid -> 0 = answer it) and a data routine (pid, buffer -> number of bytes). Both literals are repointed to SUP and
DATA here, which answer E1-E8 and F1-FF themselves (DATA through a jump table) and pass every other PID straight to the
factory routines (the original addresses are kept at ORIG_SUP / ORIG_DATA). The two call sites are found by code
signature, so the same patch covers calibrations whose mode $01 handler matches one of SIGS (others report it as not
available).

Flash 0xFEC00-0xFEFFF (free, not checksummed; the factory literals are in checksummed code - the flashing tool must
recalculate, as for the other patches). No RAM of its own.
"""
import re, struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(here, name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
SA, AD, IG, RV, OV, TC, LY = (_load(n) for n in ('sh_asm', 'addrs', 'build_igncut', 'build_revmatch', 'build_overrun', 'build_tc', 'layout'))
Asm = SA.Asm

REGION, REGION_END = LY.OBDPID
ORIG_SUP, ORIG_DATA, VER_ADDR = 0xFEC00, 0xFEC04, 0xFEC08     # factory targets of the two literals; layout version
VERSION = 2                     # 1: F1-FA; 2: + FB-FF, E1-E8
CODE = 0xFEC10
PID_FIRST, PID_LAST = 0xF1, 0xFA          # (kept for the app: FA = the installed-patches mask)
RANGES = ((0xE1, 0xE8), (0xF1, 0xFF))     # every PID answered here
PIDS = {0xF1: 'Overrun burst active', 0xF2: 'Overrun armed', 0xF3: 'Auto-blip allowed (decel gate)',
        0xF4: 'Deceleration km/h/s', 0xF5: 'Front left km/h', 0xF6: 'Front right km/h', 0xF7: 'Rear left km/h',
        0xF8: 'Rear right km/h', 0xF9: 'TC level', 0xFA: 'Patches installed', 0xFB: 'Clutch switch', 0xFC: 'Brake switch',
        0xFD: 'Throttle added by the patches', 0xFE: 'Rev-match gear', 0xFF: 'Downshift switch on',
        0xE1: 'TC dropping spark', 0xE2: 'TC resting', 0xE3: 'Overrun time left', 0xE4: 'Overrun retard',
        0xE5: 'Overrun sport mode', 0xE6: 'Ignition cut mode', 0xE7: 'Ignition cut cutting', 0xE8: 'Ignition cut RPM'}
assert set(PIDS) == {p for lo, hi in RANGES for p in range(lo, hi + 1)} and all(p & 0x1F for p in PIDS)

# the other patches' tables (installed <=> the Enable word isn't erased flash) and live RAM
RV_EN, RV_MINDEC, RV_DECEL = RV.TBL['EN'], RV.TBL['MINDEC'], RV.RAM_DECEL
RV_GEAR, RV_SW, RV_SWON = RV.RAM_STATE + 3, RV.RAM_SW, RV.SW_ON   # AC13 remembered gear, AC5C switch word
TC_EN, TC_LVL = TC.TBL['EN'], TC.RAM_STATE + 9                    # AC49 intervention level
TC_REST, TC_CUT = TC.RAM_STATE + 7, TC.RAM_STATE + 11             # AC47 rest calls left, AC4B cut flag
OV_EN, OV_ARM, OV_ACT = OV.TBL['EN'], OV.RAM_STATE + 4, OV.RAM_STATE + 5
OV_TIME, OV_RET, OV_SPORT = OV.RAM_STATE, OV.RAM_STATE + 8, OV.RAM_STATE + 13   # ACD0 s left, ACD8 retard, ACDD sport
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
    """the mode $01 handler is one NC Patcher knows (without a wheel-speed address, F5-F8 answer 0xFFFE = invalid)"""
    return find_sites(rom) is not None


JT_FIRST, JT_LAST = 0xE1, 0xFF           # DATA's jump table covers E1..FF (E9..F0 -> the factory routine)


def _flat_shift_lit(A):
    """the ignition cut's own pointer to its Flat Shift RPM: the table, or the smart flat shift's target in RAM"""
    code = IG.assemble(A)[0]
    return IG.CODE + next(i for i in range(0, len(code) - 3, 4) if code[i:i + 4] == struct.pack('>I', IG.TBL['FS']))


def _build(A, jt, ws):
    a = Asm(CODE); W = a.w
    n = [0]
    def lbl(): n[0] += 1; return f'_L{n[0]}'
    def bf_far(t): L = lbl(); a.br('bt', L); a.br('bra', t); W(0x0009); a.L(L)    # branch if false, any distance
    def bt_far(t): L = lbl(); a.br('bf', L); a.br('bra', t); W(0x0009); a.L(L)    # branch if true, any distance
    # ---- SUP(r4 = mode, r5 = pid): 0 = answer it, for E1-E8 and F1-FF; anything else -> the factory check
    a.L('SUP')
    W(0x6053); W(0x600E)                              # r0 = pid (sign-extended: the callers pass it either way)
    W(0x4011); a.br('bt', 'SORIG')                    # 00-7F -> factory
    W(0xE1E1); W(0x3013); a.br('bf', 'SORIG')         # below E1 -> factory
    W(0xE1E8); W(0x3017); a.br('bf', 'SYES')          # E1-E8 -> ours
    W(0xE1F1); W(0x3013); a.br('bf', 'SORIG')         # E9-F0 -> factory ; F1-FF -> ours
    a.L('SYES'); W(0x000B); W(0xE000)                 # rts ; r0 = 0 (supported)
    a.L('SORIG'); a.lit('movl', 1, 'P_OSUP'); W(0x6112); W(0x412B); W(0x0009)   # jmp @[ORIG_SUP] (PR untouched)
    # ---- DATA(r4 = pid, r5 = buffer): bytes written -> r0. Jump table on pid - E1 (r4 / r5 untouched for the factory)
    a.L('DATA')
    W(0x6043); W(0x600E); W(0x701F)                   # r0 = pid (sign-extended) + 31: E1 -> 0 .. FF -> 30
    W(0xE11E); W(0x3016); a.br('bt', 'DORIG')         # above 30 (unsigned: also every other PID) -> factory
    W(0x4000); W(0x6103)                              # r1 = index * 2
    a.lit('mova', 0, 'JT'); W(0x011D); W(0x310C); W(0x412B); W(0x0009)   # r1 = JT[index] (offset) + JT ; jmp @r1
    a.L('DORIG'); a.lit('movl', 1, 'P_ODATA'); W(0x6112); W(0x412B); W(0x0009)
    # ---- shared exits
    a.L('ZERO'); W(0xE000)
    a.L('B1'); W(0x8050); W(0x000B); W(0xE001)        # buf[0] = r0 ; rts ; 1 byte
    a.L('ONE'); a.br('bra', 'B1'); W(0xE001)          # (slot) r0 = 1
    a.L('B2'); W(0x8051); W(0x4019); W(0x8050); W(0x000B); W(0xE002)   # buf = r0 (u16, high byte first) ; 2 bytes
    a.L('FB')                                         # byte(fr0 * fr1): 0 if <= 0 or NaN, capped 255
    W(0xF012); W(0xF18D); W(0xF015); bf_far('ZERO')
    a.lit('mova', 0, 'C_255'); W(0xF108); W(0xF015); a.br('bf', 'FB2'); W(0xF01C)
    a.L('FB2'); W(0xF03D); W(0x005A); a.br('bra', 'B1'); W(0x0009)
    def need(p):                                      # that patch isn't installed (erased Enable) -> answer 0
        a.lit('movl', 1, p); W(0x6012); W(0x88FF); bt_far('ZERO')
    def flag(p, v):                                   # r0 = (byte == v)
        a.lit('movl', 1, p); W(0x6010); W(0x8800 | v); W(0x0029); a.br('bra', 'B1'); W(0x0009)
    def nonzero(p):                                   # r0 = (byte != 0)
        a.lit('movl', 1, p); W(0x6010); W(0x2008); W(0x0029); W(0xCA01); a.br('bra', 'B1'); W(0x0009)
    def byte(p):
        a.lit('movl', 1, p); W(0x6010); a.br('bra', 'B1'); W(0x0009)
    def fscaled(p, c):                                # byte(float at p * constant c)
        a.lit('movl', 1, p); W(0xF018); a.lit('mova', 0, c); W(0xF108); a.br('bra', 'FB'); W(0x0009)
    H = {}
    # wheel speeds F5-F8: the two raw bytes as the ABS unit sent them (byte reads: no alignment assumption)
    for k, pid in enumerate((0xF5, 0xF6, 0xF7, 0xF8)):
        H[pid] = f'W{k}'; a.L(f'W{k}'); a.br('bra', 'WS'); W(0xE300 | 2 * k)   # (slot) r3 = offset
    a.L('WS'); a.lit('movl', 1, 'P_WS'); W(0x313C)
    W(0x6014); W(0x8050); W(0x6010); W(0x8051); W(0x000B); W(0xE002)
    def h(pid): H[pid] = f'H{pid:02X}'; a.L(H[pid])
    h(0xF1); need('P_OVEN'); flag('P_OVACT', OV_MAGIC)                   # overrun burst active
    h(0xF2); need('P_OVEN'); nonzero('P_OVARM')                          # overrun armed
    h(0xF3); need('P_RVEN')                                              # auto-blip allowed: rev-match's own test
    a.lit('movl', 1, 'P_MINDEC'); W(0xF018); W(0xF18D); W(0xF015); bf_far('ONE')   # MinDecel <= 0 (or NaN): gate off
    a.lit('movl', 1, 'P_DECEL'); W(0xF118); W(0xF015); bt_far('ZERO')            # MinDecel > decel: shut
    a.br('bra', 'ONE'); W(0x0009)
    h(0xF4); need('P_RVEN'); a.lit('movl', 1, 'P_DECEL'); W(0xF018); W(0xF19D); a.br('bra', 'FB'); W(0x0009)   # decel
    h(0xF9); need('P_TCEN'); byte('P_TCLVL')                             # TC level
    h(0xFA); W(0xE200)                                                   # installed patches
    for bit, p in ((1, 'P_RVEN'), (2, 'P_TCEN'), (4, 'P_OVEN'), (8, 'P_IGEN')):
        a.lit('movl', 1, p); W(0x6012); W(0x88FF); a.br('bt', f'I{bit}')
        W(0x6023); W(0xCB00 | bit); W(0x6203)
        a.L(f'I{bit}')
    W(0x6023); a.br('bra', 'B1'); W(0x0009)
    h(0xFB); flag('P_CLUTCH', 1)                                         # clutch switch
    h(0xFC); flag('P_BRAKE', 1)                                          # brake switch
    h(0xFD)                                                              # throttle added: (out - in) * 2 + 128
    a.lit('movl', 1, 'P_POUT'); W(0xF018); a.lit('movl', 1, 'P_PIN'); W(0xF118); W(0xF011); W(0xF000)
    a.lit('mova', 0, 'C_128'); W(0xF108); W(0xF010); W(0xF19D); a.br('bra', 'FB'); W(0x0009)
    h(0xFE); need('P_RVEN'); byte('P_RVGEAR')                            # rev-match gear
    h(0xFF); need('P_RVEN')                                              # downshift switch on
    a.lit('movl', 1, 'P_RVSW'); W(0x6011); W(0x600D); a.lit('movl', 1, 'P_SWON'); W(0x3010); W(0x0029)
    a.br('bra', 'B1'); W(0x0009)
    h(0xE1); need('P_TCEN'); flag('P_TCCUT', 1)                          # TC dropping spark
    h(0xE2); need('P_TCEN'); nonzero('P_TCREST')                         # TC resting
    h(0xE3); need('P_OVEN'); fscaled('P_OVTIME', 'C_10')                 # overrun time left (0.1 s)
    h(0xE4); need('P_OVEN'); fscaled('P_OVRET', 'C_4')                   # overrun retard (0.25 deg)
    h(0xE5); need('P_OVEN'); flag('P_OVSPORT', OV_MAGIC)                 # overrun sport mode
    for k, pid in enumerate((0xE6, 0xE7, 0xE8)):                         # ignition cut: mode / cutting / RPM
        h(pid); a.br('bra', 'IGN'); W(0xE600 | k)                        # (slot) r6 = which
    # ---- IGN: the ignition cut's decision (CUTCHK), read-only: r3 = mode (0 off, 1 limiter, 2 launch, 3 flat shift),
    #      fr3 = cut point after its overheat cap. Same tables and RAM inputs; the TC flag part of CUTCHK is left out
    a.L('IGN'); W(0x4F22); W(0xE300); W(0xF38D)                         # save PR ; mode 0 ; fr3 = 0
    a.lit('movl', 1, 'P_IGEN'); W(0xF018); W(0xF18D); W(0xF015); bf_far('IGX')   # Enable > 0 (erased = NaN -> off)
    W(0xE301)                                                            # mode 1: rev limiter
    a.lit('movl', 1, 'P_FCUT'); W(0xF318); a.lit('movl', 1, 'P_IGOFS'); W(0xF118); W(0xF310)   # fuel cut + offset
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); bf_far('ICAP')            # clutch pressed?
    a.lit('movl', 1, 'P_VSS'); W(0xF018); a.lit('movl', 1, 'P_VSPLIT'); W(0xF118); W(0xF105); a.br('bf', 'IMOV')   # split > speed
    a.lit('movl', 1, 'P_LAUNCH'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'ICAP')   # Launch RPM > 0
    W(0xF30C); a.br('bra', 'ICAP'); W(0xE302)                            # cut point = Launch RPM ; (slot) mode 2
    a.L('IMOV'); a.lit('movl', 1, 'P_FS'); W(0x6112); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'ICAP')   # Flat Shift RPM > 0
    a.lit('movl', 1, 'P_IGAPP'); W(0xF118); a.lit('movl', 1, 'P_FSAPP'); W(0xF218); W(0xF215); a.br('bt', 'ICAP')   # pedal below min
    W(0xF30C); W(0xE303)                                                 # cut point = Flat Shift RPM ; mode 3
    a.L('ICAP')                                                          # overheat cap, only if its code is there
    a.lit('movl', 1, 'P_OHCODE'); W(0x6011); W(0x600D); a.lit('movl', 1, 'C_OHW'); W(0x3010); a.br('bf', 'IGX')
    a.lit('movl', 1, 'P_OHCODE'); W(0x410B); W(0x0009)                   # fr3 = capped (changes r0, r1, fr0, fr5)
    a.L('IGX'); W(0x4F26)                                                # restore PR
    W(0x6063); W(0x8800); a.br('bf', 'IG1'); W(0x6033); a.br('bra', 'B1'); W(0x0009)   # E6: mode
    a.L('IG1'); W(0x8801); a.br('bf', 'IG2')                             # E7: cutting = mode > 0 and rpm > cut point
    W(0x6033); W(0x2008); bt_far('ZERO')
    a.lit('movl', 1, 'P_RPM'); W(0xF018); W(0xF035); W(0x0029); a.br('bra', 'B1'); W(0x0009)
    a.L('IG2'); W(0x6033); W(0x2008); a.br('bt', 'IGZ')                  # E8: cut point (u16), 0 when off
    W(0xF18D); W(0xF315); a.br('bf', 'IGZ'); W(0xF33D); W(0x005A); a.br('bra', 'B2'); W(0x0009)
    a.L('IGZ'); a.br('bra', 'B2'); W(0xE000)
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_OSUP', P(ORIG_SUP)), ('P_ODATA', P(ORIG_DATA)), ('P_WS', P(ws)),
            ('P_OVEN', P(OV_EN)), ('P_OVACT', P(OV_ACT)), ('P_OVARM', P(OV_ARM)), ('P_RVEN', P(RV_EN)),
            ('P_MINDEC', P(RV_MINDEC)), ('P_DECEL', P(RV_DECEL)), ('P_TCEN', P(TC_EN)), ('P_TCLVL', P(TC_LVL)),
            ('P_IGEN', P(IG_EN)), ('C_255', F(255.0)), ('P_CLUTCH', P(A['clutch'])), ('P_BRAKE', P(A['brake'])),
            ('P_POUT', P(A['pedal_out'])), ('P_PIN', P(A['pedal_in'])), ('C_128', F(128.0)), ('P_RVGEAR', P(RV_GEAR)),
            ('P_RVSW', P(RV_SW)), ('P_SWON', P(RV_SWON)), ('P_TCCUT', P(TC_CUT)), ('P_TCREST', P(TC_REST)),
            ('P_OVTIME', P(OV_TIME)), ('C_10', F(10.0)), ('P_OVRET', P(OV_RET)), ('C_4', F(4.0)), ('P_OVSPORT', P(OV_SPORT)),
            ('P_FCUT', P(A['fuel_cut_rpm'])), ('P_IGOFS', P(IG.TBL['OFS'])), ('P_VSS', P(A['speed'])),
            ('P_VSPLIT', P(IG.TBL['VSPLIT'])), ('P_LAUNCH', P(IG.TBL['LAUNCH'])), ('P_FS', P(_flat_shift_lit(A))),
            ('P_IGAPP', P(A.get('igncut_pedal') or A['pedal_in'])), ('P_FSAPP', P(IG.TBL['FSAPP'])),
            ('P_OHCODE', P(IG.OH_CODE)), ('C_OHW', P(int.from_bytes(IG.assemble_overheat(A)[:2], 'big'))),
            ('P_RPM', P(A['rpm']))] + ([] if A.get('wheel_speeds') else [('C_NOWS', b'\xFF\xFE' * 4)]) + [('JT', jt)])
    return a.assemble(), a.labels, H


def assemble(A):
    _, lb, H = _build(A, b'\0' * 2 * (JT_LAST - JT_FIRST + 1), 0)       # pass 1: the handlers' addresses
    ws = A.get('wheel_speeds') or lb['C_NOWS']        # no wheel-speed address in this port: read 'invalid' from the pool
    # jump table: 16-bit offsets from JT itself (signed), so the table costs 2 bytes per PID
    jt = b''.join(struct.pack('>h', (lb[H[p]] if p in H else lb['DORIG']) - lb['JT']) for p in range(JT_FIRST, JT_LAST + 1))
    code, lb2, _ = _build(A, jt, ws)
    assert lb2 == lb and lb['SUP'] == CODE and CODE + len(code) <= REGION_END, hex(CODE + len(code))
    assert set(H) == set(PIDS)
    return code, lb


def installed(rom):
    s = find_sites(rom)
    return bool(s) and struct.unpack_from('>I', rom, s[0])[0] == CODE


def install(rom, A=None):
    """install, or refresh an earlier version (keeps the factory targets it saved). Returns notes."""
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = A or AD.for_rom(rom)
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    sites = find_sites(rom)
    assert sites, f"OBD live data is not available for {A['cal']}: its OBD-II (mode $01) code isn't one NC Patcher knows"
    sup_lit, data_lit = sites
    code, lb = assemble(A)
    cur_s, cur_d = (struct.unpack_from('>I', rom, x)[0] for x in sites)
    ours = lambda t: CODE <= t < REGION_END          # any version's SUP / DATA lives in this region
    if ours(cur_s) or ours(cur_d):                    # already installed (this or an earlier version): factory targets saved
        assert ours(cur_s) and ours(cur_d), 'OBD live data is only half installed - refusing'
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
