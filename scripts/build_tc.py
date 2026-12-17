"""
Traction control, v5: real wheel slip, closed-loop PID, staged intervention (Mazda MX-5 NC, manual). Hooks only factory code; works on
stock and romdrop ROMs. Never a full cut.

Wheel speeds: the ABS unit sends all four wheel speeds to the ECU on CAN 0x4B0 (FL, FR, RL, RR; u16 each, km/h * 100 +
10000). The factory receive code copies all 8 bytes into a RAM buffer (A['wheel_speeds'], LFJ1EE FFFF6A80) and uses only
the rear two; TC reads all four there. The front wheels aren't driven, so they give the road speed.

The ignition cut (build_igncut.py) is needed for the timing hook: TC's SPARK (0xFEA00) sits in front of its spark-advance
RETARD and pulls timing. Spark *drops* are per-cylinder: overflow of the cut accumulator queues a pending cut at
FFFFAC4E; the COP coil-charge hook (build_rotidle, 0xFF400) skips the next firing's coil and walks the firing order.
AC4B is set for the task in which a cut is queued (OBD live data). On calibrations without coil addresses there is no coil
hook: the ignition cut cuts every spark while AC4B is set (shared dwell), as every calibration did up to 0.9.65.

Every call (task slot, ~5.5 ms; TC first runs what the slot ran before - rev-match or the pedal copy - via NEXT 0xFE3BC):
  stale:   the 8 wheel-speed bytes haven't changed for 100 calls (~0.55 s: CAN lost)        -> off
  clutch down -> lockout = Lockout calls, off;  lockout > 0 -> lockout--, off
  off unless Enable > 0, brake off, real pedal >= MinPedal, rpm >= MinRPM, every wheel speed valid (< 0xFFFE)
  front = (FL + FR) / 2;  off below MinSpeed (front; wheel sensors read 0 at walking pace, so launches start above it)
  slip  = max(RL - FL, RR - FR)          per side: a corner (outer wheels faster than inner) doesn't look like slip
  allowed = SlipKmh + SlipPct% * front   (km/h: a fixed margin plus a share of road speed; at least 1 km/h)
  then SCALE (0xFEA00 block):
  rest > 0 (after Max Intervention Time) -> off; rest counts down whenever TC is off
  level = closed-loop PID on e = slip / allowed - 1:  clamp(Kp*e + iTerm + Kd*de, 0, 1) * 255
  level 0 -> idle.  Intervention calls + 1; more than Max Time -> rest = Rest calls, off
  The actions are STAGED along the level (v5), gentlest first:
  1 timing:   0 .. Throttle Start %   SPARK pulls Timing Pull * min(1, level% / Throttle Start) deg on every spark
              (capped at 10); full from Throttle Start up
  2 throttle: Throttle Start .. Cut Start %   engine-side pedal *= 1 - Throttle% * share (capped at 50%), share ramping
              0 -> 1 between them; full from Cut Start up. After the factory pedal copy / rev-match
  3 sparks:   Cut Start .. 100 %   share = (level - start) / (1 - start); q = share * 128 into an 8-bit counter, overflow =
              drop this call's spark. q <= 128, so at most 1 call in 2 and never two in a row: never a full cut
  (Throttle Start is kept at or below Cut Start; defaults 30 % / 65 %)
  off: level, counters, cut flag = 0 (no timing pulled, throttle untouched)

  Prototype (LFJ1EE only, off by default): Throttle via ECU torque limit (TQEN 0xFD0F0 = 1). Instead of scaling the
  engine-side pedal, stage 2 asks the factory torque arbitration for less torque, the way the DSC module does over CAN,
  and the factory throttle control closes the throttle. When the stage starts, actual torque (FFFF7018) is latched as
  the base; while it lasts the factory reads its torque limit (FFFF7024) as min(its own value, base * factor) through
  TQWRAP, which replaces the float-read helper (0x1B984) at the two literal sites the factory torque code and throttle
  module use it from (0x3CF38, 0x97370). Any other read passes through unchanged, and so does 7024 when TC isn't in
  stage 2 (armed byte AC4D clear). The factory never goes below its own torque floor (FFFF7020).
Rev-match chains underneath it (build_revmatch.install handles both install orders).
RAM (zero and unused by stock and romdrop code; port.py checks every calibration): FFFFAC40 u32 wheel-bytes signature,
AC44 u16 unchanged-calls counter, AC46 u8 intervention calls, AC47 u8 rest, AC48 u8 spark-cut counter, AC49 u8 level,
AC4A u8 lockout, AC4B u8 cut-queued this task (OBD), AC4C u8 level (read by SPARK), AC4D u8 torque-limit
armed (prototype), AC4E u8 pending COP cylinder cuts (consumed by the rotational-idle coil hook), AC70 f32 latched
base torque, AC74 f32 throttle factor (prototype, LFJ1EE: unused there by stock and romdrop code).
Code 0xFE800-0xFE9FF and 0xFEA00-0xFEBFF, tables 0xFE380-0xFE3BF (FE39E = layout version 5).
v2 (0.9.31-0.9.41) cut every spark while slipping: installing v3 over it keeps Enable, the slip, condition and lockout
settings; its Hold (FE39C) is erased and the new settings start at their defaults.
v1 (0.9.29-0.9.30) detected slip from how fast the revs rose; installing over it keeps Enable and changed pedal / rpm
settings, and resets the rest to the defaults.
"""
import struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(here, name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
SA, AD, IG, RV, RI, LY = (_load(n) for n in ('sh_asm', 'addrs', 'build_igncut', 'build_revmatch', 'build_rotidle', 'layout'))
Asm = SA.Asm
RAM_TC_PEND = RI.RAM_TC_PEND            # FFFFAC4E: pending per-cylinder COP cuts

CODE, CODE_END = LY.TC
REVMATCH = LY.REVMATCH_CODE           # rev-match's code
# two-path throttle software (address set has pedal_copy2 / task_literals2): TC's second entry, for the second task list,
# calls what that list ran before through NEXT2 (the second factory copy, or rev-match's second entry), then runs the same
# TC code (shared state, so it runs from both lists at LFJ1EE's rate)
ENTRY2, NEXT2 = LY.TC_ENTRY2, LY.TC_NEXT2   # second entry; its chain pointer lives in TC's code region, not the table slot it used to share with Kd
NEXT2_LEGACY = LY.TC_NEXT2_LEGACY     # old NEXT2 slot (= TBL['KD']): pre-fix two-path installs kept the pointer here - migrate them
REVMATCH2 = LY.REVMATCH_ENTRY         # rev-match's second entry
TBL = {'EN': 0xFE380, 'SLIPKMH': 0xFE384, 'SLIPPCT': 0xFE388, 'KP': 0xFE38C, 'VMIN': 0xFE390, 'PMIN': 0xFE394,
       'RPMMIN': 0xFE398, 'LOCK': 0xFE39D, 'VER': 0xFE39E, 'MAXACT': 0xFE3A0, 'REST': 0xFE3A1, 'TRET': 0xFE3A4,
       'THST': 0xFE3A8, 'CUTST': 0xFE3AC, 'THR': 0xFE3B0, 'KI': 0xFE3B4, 'KD': 0xFE3B8, 'NEXT': 0xFE3BC}
TBL_START, TBL_END = LY.TC_TBL
assert TBL['EN'] == LY.TC_EN and TBL['NEXT'] == LY.TC_NEXT
FLOATS = ('EN', 'SLIPKMH', 'SLIPPCT', 'KP', 'VMIN', 'PMIN', 'RPMMIN', 'TRET', 'THST', 'CUTST', 'THR', 'KI', 'KD')
BYTES = ('LOCK', 'MAXACT', 'REST')
VERSION = 5
# v5 (staged intervention: timing, then throttle, then spark cuts) keeps every v4 setting; Throttle Start (THST) was a
# free slot in v4 (-> reads NaN -> default) and a v4 Cut Start still at its old default (40) moves to the new one.
# v4 (closed-loop PID) keeps every v3 setting (same addresses; KP/KI/KD were free slots in v3 -> read NaN -> defaults).
# v3's FULL / DECAY are gone (the PID replaces the open-loop level and ease-off). v2 keeps only its shared slip settings.
SAME_LAYOUT = (3, 4, 5)
OLD_CUTST_DEFAULT = 40.0            # Cut Start default up to v4 (cuts joined timing and throttle early)
SPK, SPK_END = LY.TC_SPARK          # timing hook + the scaled-intervention code
THR_CODE = 0xFE940                  # the throttle stage (v5), between the main code and the second entry (0xFE9C0)
CAP_TRET, CAP_THR = 10.0, 50.0
DEFAULTS = {'EN': 0.0, 'SLIPKMH': 3.0, 'SLIPPCT': 10.0, 'VMIN': 5.0, 'PMIN': 20.0, 'RPMMIN': 2000.0, 'LOCK': 20,
            'MAXACT': 180, 'REST': 30, 'TRET': 6.0, 'THST': 30.0, 'CUTST': 65.0, 'THR': 25.0, 'KP': 1.0, 'KI': 0.1, 'KD': 0.5}
LIMITS = {'EN': (0.0, 1.0), 'SLIPKMH': (0.0, 30.0), 'SLIPPCT': (5.0, 20.0), 'VMIN': (2.0, 100.0), 'PMIN': (0.0, 100.0),
          'RPMMIN': (1000.0, 7500.0), 'LOCK': (0, 255), 'THST': (0.0, 95.0),
          'MAXACT': (20, 255), 'REST': (5, 120), 'TRET': (0.0, CAP_TRET), 'CUTST': (0.0, 95.0), 'THR': (0.0, CAP_THR),
          'KP': (0.1, 5.0), 'KI': (0.0, 2.0), 'KD': (0.0, 5.0)}              # = the NC Flash scalings' ranges
V2_KEEP = ('EN', 'SLIPKMH', 'SLIPPCT', 'VMIN', 'PMIN', 'RPMMIN', 'LOCK')
V1_DEFAULTS = {'PMIN': 40.0, 'RPMMIN': 2000.0}     # a v1 value different from these was set by the user: kept on upgrade
STALE_CALLS = 100
RAM_STATE = LY.RAM_TC[0]
RAM_ITERM, RAM_EPREV = RAM_STATE + 0x10, RAM_STATE + 0x14   # PID state: integral term (0..1), previous error (both f32)
RAM = LY.RAM_TC
# prototype: stage 2 through the factory torque limit (LFJ1EE only; see the docstring)
(TQ_TBL, TQ_END), TQ_CODE = LY.TC_TORQUE, 0xFD100   # TQEN (f32, 0 / 1), then the code
TQ_SITES = {'LFJ1EE': (0x3CF38, 0x97370)}             # literals holding the factory float-read helper, used by the torque code
TQ_HELPER = 0x1B984                                   # rts ; fmov.s @r4,fr0
TQ_LIMIT, TQ_ACTUAL = 0xFFFF7024, 0xFFFF7018           # factory torque limit (65537 = none) and actual torque, same units
RAM_TQARM, RAM_TQBASE, RAM_TQFAC = RAM_STATE + 0xD, LY.RAM_TC_TORQUE[0], LY.RAM_TC_TORQUE[0] + 4
TQ_DEFAULT, TQ_LIMITS = 0.0, (0.0, 1.0)


def available(A):
    """same task slot as rev-match (the factory pedal copy), and the CAN wheel-speed buffer; a port sets tc_ok False if
    TC's RAM is used by that calibration's code"""
    return (bool(A.get('task_literals')) and bool(A.get('pedal_copy')) and bool(A.get('wheel_speeds'))
            and A.get('tc_ok', True) is not False)


def dual(A):
    return bool(A.get('pedal_copy2') and A.get('task_literals2'))


def assemble2(A):
    """second entry (two-path software): r1 = &NEXT2, then the shared TC code"""
    code, labels = _assemble(A)
    assert CODE + len(code) <= ENTRY2, 'TC code overlaps its second entry'
    a = Asm(ENTRY2); W = a.w
    a.labels['CALLN'] = labels['CALLN']
    W(0x4F22); a.lit('movl', 1, 'P_NEXT2'); a.br('bra', 'CALLN'); W(0x0009)
    a.pool([('P_NEXT2', struct.pack('>I', NEXT2))])
    stub = a.assemble()
    assert ENTRY2 + len(stub) <= NEXT2, 'TC second-entry stub overflows into its chain pointer'
    return stub


def assemble(A=None, tq=None):
    """TC's main image; tq = assemble the throttle stage for the prototype block (default: the calibration supports it)"""
    return _assemble(A, tq)[0]


def assemble_spark(A=None):
    """the 0xFEA00 block: SPARK (timing hook in front of the ignition cut's RETARD) and SCALE / SOFF (the end of TC's
    task call: turns slip into an intervention level and applies it). Returns (code, labels)"""
    A = A or AD.LFJ1EE
    a = Asm(SPK); W = a.w
    # ---- SPARK: fr1 = ignition cut's RETARD result - Timing Pull * min(1, level% / Throttle Start)
    #      (stage 1: the timing pull ramps to its full value by Throttle Start, then stays there; uses r0, r1, fr0, fr3; fpul saved)
    a.L('SPARK'); W(0x4F22)
    a.lit('movl', 1, 'P_IGRET'); W(0x410B); W(0x0009); W(0x4F26)
    a.lit('movl', 1, 'P_LVL'); W(0x6010); W(0x600C); W(0x2008); a.br('bt', 'SDONE')   # level 0 -> nothing
    W(0x4F52); W(0x405A); W(0xF02D); W(0x4F56)        # fr0 = float(level) (fpul saved and restored)
    a.lit('mova', 0, 'C_PCT255'); W(0xF308); W(0xF032)                # fr0 = level % (0..100)
    a.lit('movl', 1, 'P_THST'); W(0x6012); W(0x4015); a.br('bf', 'SFULL')   # Throttle Start <= 0 (or erased): full pull at once
    W(0xF318); W(0xF033)                              # fr0 = level% / Throttle Start
    W(0xF39D); W(0xF035); a.br('bf', 'STRET')         # > 1 -> 1
    a.L('SFULL'); W(0xF09D)
    a.L('STRET'); a.lit('movl', 1, 'P_TRET'); W(0xF318); W(0xF032)    # fr0 *= Timing Pull
    W(0xF38D); W(0xF035); a.br('bf', 'SDONE')         # > 0 (NaN -> nothing)
    a.lit('mova', 0, 'C_CAPT'); W(0xF308); W(0xF035); a.br('bf', 'SOK'); W(0xF03C)   # cap 10 deg
    a.L('SOK'); W(0xF100)                             # fr1 += pull (the term is a retard: car log 2026-12-14)
    a.L('SDONE'); W(0x000B); W(0x0009)
    # ---- exits of SCALE (placed before it so its short branches reach them)
    a.L('SEND'); W(0x4F26); W(0x000B); W(0x0009)      # lds.l @r15+,pr ; rts (returns from TC's task call)
    a.L('SIDLE'); W(0xE000); W(0x8026); W(0x8028); W(0x802B); W(0x802D)   # level 0: no cut, counters 0, limit disarmed
    a.lit('movl', 1, 'P_TCPEND'); W(0x2100)           # mov.b r0,@r1  pending = 0
    a.br('bra', 'SEND'); W(0x0009)
    a.L('SREST'); a.lit('movl', 1, 'P_REST'); W(0x6010)
    a.br('bra', 'SOFFNR'); W(0x8027)                  # (slot) rest = Rest calls
    a.L('SOFF'); W(0x8427); W(0x600C); W(0x2008); a.br('bt', 'SOFFNR')
    W(0x70FF); W(0x8027)                              # rest--
    a.L('SOFFNR'); W(0xE000); W(0x8026); W(0x8028); W(0x8029); W(0x802B); W(0x802C); W(0x802D)  # counters / level / flag / armed 0
    a.lit('movl', 1, 'P_TCPEND'); W(0x2100)           # mov.b r0,@r1  pending = 0
    W(0xF58D); a.lit('movl', 1, 'P_ITERM'); W(0xF15A); a.lit('movl', 1, 'P_EPREV'); W(0xF15A)  # PID state 0: no windup carry
    a.br('bra', 'SEND'); W(0x0009)
    # ---- SCALE (bra from TC's main code; r2 = &state, fr6 = slip*100, fr0 = allowed*100, PR on the stack)
    a.L('SCALE')
    W(0x8427); W(0x600C); W(0x2008); a.br('bf', 'SOFF')                # resting after a long intervention -> off
    a.lit('mova', 0, 'C_100'); W(0xF108); W(0xF105); a.br('bf', 'A1'); W(0xF01C)   # allowed at least 1 km/h
    a.L('A1'); W(0xF26C); W(0xF203); W(0xF19D); W(0xF211)              # fr2 = slip / allowed - 1  (error e; <0 = gripping)
    # closed-loop PID: level/255 = clamp(Kp*e + iTerm + Kd*(e - e_prev), 0, 1), iTerm = clamp(iTerm + Ki*e, 0, 1).
    # Only intervene while e > 0 (slip above allowed); e_prev and iTerm still track below it, so the derivative senses the
    # rate of a slip onset at the threshold and the integral unwinds as grip returns, giving a fast release (no slow ease-off).
    a.lit('movl', 1, 'P_EPREV'); W(0xF518); W(0xF12A)                 # fr5 = e_prev ; store e_prev = e
    W(0xF42C); W(0xF451)                                              # fr4 = e ; fr4 -= e_prev -> de
    a.lit('movl', 1, 'P_ITERM'); W(0xF118)                            # fr1 = iTerm
    a.lit('movl', 1, 'P_KI'); W(0xF518); W(0xF522); W(0xF150)         # fr1 += Ki * e
    W(0xF58D); W(0xF155); a.br('bt', 'I1'); W(0xF15C)                 # iTerm < 0 (or NaN) -> 0
    a.L('I1'); W(0xF59D); W(0xF155); a.br('bf', 'I2'); W(0xF15C)      # iTerm > 1 -> 1
    a.L('I2'); a.lit('movl', 1, 'P_ITERM'); W(0xF11A)                 # store iTerm
    W(0xF58D); W(0xF255); a.br('bf', 'ELOW')                          # e <= 0 (or NaN) -> no intervention (level 0)
    a.lit('movl', 1, 'P_KD'); W(0xF518); W(0xF452)                    # fr4 = Kd * de            (D term)
    a.lit('movl', 1, 'P_KP'); W(0xF318); W(0xF322)                    # fr3 = Kp * e             (P term)
    W(0xF310); W(0xF340)                                              # fr3 = P + I + D
    W(0xF58D); W(0xF355); a.br('bt', 'O1'); W(0xF35C)                 # out < 0 (or NaN) -> 0
    a.L('O1'); W(0xF59D); W(0xF355); a.br('bf', 'O2'); W(0xF35C)      # out > 1 -> 1
    a.L('O2'); W(0xF334); a.br('bt', 'O3'); W(0xF38D)                 # NaN -> 0
    a.L('O3'); a.lit('mova', 0, 'C_255'); W(0xF508); W(0xF352)        # fr3 = out * 255
    W(0xF33D); W(0x005A); a.br('bra', 'LSTORE'); W(0x0009)            # r0 = level 0..255
    a.L('ELOW'); W(0xE000)                                            # level = 0
    a.L('LSTORE'); W(0x8029); W(0x802C)                               # store (AC49 level, AC4C for the timing hook)
    W(0x2008); a.br('bt', 'SIDLE')                                   # level 0 -> idle
    # backstop: intervention longer than Max Time -> Rest
    W(0x8426); W(0x600C); W(0x7001)
    a.lit('movl', 1, 'P_MAXACT'); W(0x6110); W(0x611C); W(0x3016); a.br('bt', 'SREST')
    W(0x8026)
    # cuts: above Cut Start, a share q of 0..128 per call into an 8-bit accumulator; overflow = cut this call.
    # q <= 128, so never two cuts in a row (at most 1 in 2: never a full cut)
    W(0x8429); W(0x600C); W(0x405A); W(0xF22D)        # fr2 = level
    a.lit('mova', 0, 'C_INV255'); W(0xF308); W(0xF232)                # fr2 = level 0..1
    a.lit('movl', 1, 'P_CUTST'); W(0xF118)
    a.lit('mova', 0, 'C_001'); W(0xF308); W(0xF132)   # fr1 = Cut Start 0..1
    W(0xF211); W(0xF38D); W(0xF235); a.br('bf', 'NOCUT')              # level - start > 0 (NaN -> no cuts)
    W(0xF39D); W(0xF311); W(0xF48D); W(0xF345)       # fr3 = 1 - start ; > 0 ?
    a.br('bf', 'NOCUT'); W(0xF233)                    # fr2 = share 0..1
    a.lit('mova', 0, 'C_128'); W(0xF308); W(0xF232); W(0xF23D); W(0x015A)   # r1 = q 0..128
    W(0x8428); W(0x600C); W(0x301C)                   # r0 = acc + q
    W(0x630C); W(0x3300); W(0x6033); W(0x8028)        # acc = low byte ; T = no overflow
    W(0x0029); W(0xCA01); W(0x6303)                   # r3 = 1 if overflow else 0
    W(0x6033); W(0x802B)                              # AC4B = queued (OBD); COP hook uses pending
    W(0x2008); a.br('bf', 'PEND')                     # overflow (r0 != 0) -> queue a COP cut
    a.br('bra', 'THROT'); W(0x0009)
    a.L('PEND')
    a.lit('movl', 1, 'P_TCPEND'); W(0x6010); W(0x7001)
    W(0xE002); W(0x3012); a.br('bf', 'P1'); W(0x0009); W(0xE002)   # pending = min(pending+1, 2)
    a.L('P1'); W(0x2100); a.br('bra', 'THROT'); W(0x0009)  # mov.b r0,@r1 store pending
    a.L('NOCUT'); W(0xE000); W(0x8028); W(0x802B)     # acc = 0 ; AC4B = 0
    a.labels['THROT'] = THR_CODE; a.br('bra', 'THROT'); W(0x0009)     # then the throttle stage (it ends TC's task call)
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_IGRET', P(IG.assemble(A)[2])), ('P_LVL', P(RAM_STATE + 12)), ('C_INV255', F(1 / 255)), ('P_TRET', P(TBL['TRET'])),
            ('C_PCT255', F(100 / 255)), ('P_THST', P(TBL['THST'])),
            ('C_CAPT', F(CAP_TRET)), ('C_100', F(100.0)), ('C_255', F(255.0)),
            ('P_KP', P(TBL['KP'])), ('P_KI', P(TBL['KI'])), ('P_KD', P(TBL['KD'])), ('P_ITERM', P(RAM_ITERM)), ('P_EPREV', P(RAM_EPREV)),
            ('P_MAXACT', P(TBL['MAXACT'])), ('P_CUTST', P(TBL['CUTST'])), ('C_001', F(0.01)),
            ('C_128', F(128.0)), ('P_REST', P(TBL['REST'])), ('P_TCPEND', P(RAM_TC_PEND))])
    code = a.assemble()
    assert a.labels['SPARK'] == SPK and SPK + len(code) <= SPK_END, hex(SPK + len(code))
    return code, dict(a.labels)


def tq_sites(A):
    """the factory literal sites the prototype hooks, for this calibration (empty: not supported)"""
    return TQ_SITES.get(A['cal'], ())


def tq_supported(rom, A):
    """the prototype can be used: a known calibration, and both sites hold the factory helper (or are already hooked)"""
    sites = tq_sites(A)
    return bool(sites) and all(struct.unpack_from('>I', rom, s)[0] in (TQ_HELPER, TQ_CODE + TQ_WRAP_OFS) for s in sites)


def assemble_throttle(A, tq=False):
    """the throttle stage at THR_CODE (end of TC's task call, after SCALE; r2 = &state, PR on the stack):
    engine-side pedal *= 1 - Throttle% * share, share ramping 0 -> 1 from Throttle Start to Cut Start (after the factory
    pedal copy / rev-match). With tq (prototype calibrations): the factor goes to TQSET, which applies it either to the
    pedal (TQEN 0) or as a factory torque limit (TQEN 1); leaving the stage goes through TQCLR (disarms the limit)."""
    a = Asm(THR_CODE); W = a.w
    W(0x8429); W(0x600C); W(0x405A); W(0xF22D)        # fr2 = level
    a.lit('mova', 0, 'C_PCT255'); W(0xF308); W(0xF232)                # fr2 = level % (0..100)
    a.lit('movl', 1, 'P_THST'); W(0xF418); W(0xF241)                  # fr2 = level% - Throttle Start
    W(0xF58D); W(0xF255); a.br('bf', 'TEND')                          # not past it (or NaN) -> no throttle
    a.lit('movl', 1, 'P_CUTST'); W(0xF318); W(0xF341)                 # fr3 = Cut Start - Throttle Start
    W(0xF355); a.br('bf', 'TFULL')                                    # no room between them -> full
    W(0xF233); W(0xF39D); W(0xF235); a.br('bf', 'TSH')                # fr2 = (level% - start) / room ; > 1 -> 1
    a.L('TFULL'); W(0xF29D)
    a.L('TSH')
    a.lit('movl', 1, 'P_THR'); W(0xF118); W(0xF38D); W(0xF135); a.br('bf', 'TEND')   # Throttle > 0 (NaN -> none)
    a.lit('mova', 0, 'C_CAPR'); W(0xF308); W(0xF135); a.br('bf', 'T1'); W(0xF13C)   # cap 50%
    a.L('T1'); a.lit('mova', 0, 'C_001'); W(0xF308); W(0xF132); W(0xF122)            # fr1 = Throttle% * 0.01 * share
    W(0xF39D); W(0xF311)                              # fr3 = factor
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    if tq:
        a.lit('movl', 1, 'P_TQSET'); W(0x412B); W(0x0009)            # TQSET (fr3 = factor; it ends the task call)
        a.L('TEND'); a.lit('movl', 1, 'P_TQCLR'); W(0x412B); W(0x0009)   # TQCLR: disarm, then end the task call
        tail = [('P_TQSET', P(TQ_CODE + TQ_SET_OFS)), ('P_TQCLR', P(TQ_CODE + TQ_CLR_OFS))]
    else:
        a.lit('movl', 1, 'P_POUT'); W(0xF018); W(0xF032); W(0xF10A)   # pedal_out *= factor
        a.L('TEND'); W(0x4F26); W(0x000B); W(0x0009)  # lds.l @r15+,pr ; rts (returns from TC's task call)
        tail = [('P_POUT', P(A['pedal_out']))]
    a.pool([('C_PCT255', F(100 / 255)), ('P_THST', P(TBL['THST'])), ('P_CUTST', P(TBL['CUTST'])), ('P_THR', P(TBL['THR'])),
            ('C_CAPR', F(CAP_THR)), ('C_001', F(0.01))] + tail)
    code = a.assemble()
    assert THR_CODE + len(code) <= ENTRY2, f'throttle stage overflows into the second entry (0x{THR_CODE + len(code):05X})'
    return code


def _assemble_tq(A):
    """the prototype block at TQ_CODE -> (code, labels):
    TQSET  (from the throttle stage; fr3 = factor 0.5..1, r2 = &state, PR on the stack; ends TC's task call)
           TQEN > 0: first call of the stage latches base = actual torque and arms; every call stores the factor
           else:     engine-side pedal *= factor (as without the prototype), then TQCLR
    TQCLR  disarm, end TC's task call
    TQWRAP replaces the factory float-read helper: fr0 = @r4; if r4 is the torque limit and the stage is armed,
           fr0 = min(fr0, base * factor) (NaN never lowers it). Changes only fr0, like the helper it replaces."""
    a = Asm(TQ_CODE); W = a.w
    a.L('TQSET')
    a.lit('movl', 1, 'P_TQEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'PEDAL')   # TQEN > 0 (erased = NaN -> pedal)
    W(0x842D); W(0x8801); a.br('bt', 'ARMED')                                         # armed already?
    a.lit('movl', 1, 'P_ACT'); W(0xF018); a.lit('movl', 1, 'P_BASE'); W(0xF10A)       # base = actual torque
    W(0xE001); W(0x802D)                                                              # armed = 1
    a.L('ARMED'); a.lit('movl', 1, 'P_FAC'); W(0xF13A)                                # factor
    W(0x4F26); W(0x000B); W(0x0009)
    a.L('PEDAL'); a.lit('movl', 1, 'P_POUT'); W(0xF018); W(0xF032); W(0xF10A)         # pedal_out *= factor
    a.L('TQCLR'); W(0xE000); W(0x802D); W(0x4F26); W(0x000B); W(0x0009)               # armed = 0 ; end the task call
    a.L('TQWRAP')
    W(0x2F06); W(0x2F16); W(0x0029); W(0x2F06)                                        # push r0, r1, T
    W(0xF048)                                                                         # fr0 = @r4 (what the helper does)
    a.lit('movl', 1, 'P_LIM'); W(0x3140); a.br('bf', 'WX')                            # the torque limit?
    a.lit('movl', 1, 'P_ARM'); W(0x6010); W(0x8801); a.br('bf', 'WX')                 # stage 2 armed?
    W(0xFF1B); W(0xFF2B)                                                              # push fr1, fr2
    a.lit('movl', 1, 'P_BASE'); W(0xF118); a.lit('movl', 1, 'P_FAC'); W(0xF218); W(0xF122)   # fr1 = base * factor
    W(0xF015); a.br('bf', 'WP'); W(0xF01C)                                            # fr0 = min(fr0, fr1)
    a.L('WP'); W(0xF2F9); W(0xF1F9)                                                   # pop fr2, fr1
    a.L('WX'); W(0x60F6); W(0x8801); W(0x61F6); W(0x000B); W(0x60F6)                  # pop T, r1 ; rts ; (slot) pop r0
    P = lambda v: struct.pack('>I', v)
    a.pool([('P_TQEN', P(TQ_TBL)), ('P_ACT', P(TQ_ACTUAL)), ('P_BASE', P(RAM_TQBASE)), ('P_FAC', P(RAM_TQFAC)),
            ('P_POUT', P(A['pedal_out'])), ('P_LIM', P(TQ_LIMIT)), ('P_ARM', P(RAM_TQARM))])
    code = a.assemble()
    assert TQ_CODE + len(code) <= TQ_END, hex(TQ_CODE + len(code))
    return code, a.labels


_l = _assemble_tq(AD.LFJ1EE)[1]
TQ_SET_OFS, TQ_CLR_OFS, TQ_WRAP_OFS = _l['TQSET'] - TQ_CODE, _l['TQCLR'] - TQ_CODE, _l['TQWRAP'] - TQ_CODE


def assemble_tq(A):
    code, lb = _assemble_tq(A)
    assert (lb['TQSET'] - TQ_CODE, lb['TQCLR'] - TQ_CODE, lb['TQWRAP'] - TQ_CODE) == (TQ_SET_OFS, TQ_CLR_OFS, TQ_WRAP_OFS)
    return code


def _assemble(A=None, tq=None):
    A = A or AD.LFJ1EE
    a = Asm(CODE)
    W = a.w
    sl = assemble_spark(A)[1]
    a.labels['SCALE'], a.labels['SOFF'] = sl['SCALE'], sl['SOFF']
    W(0x4F22)                                         # sts.l pr,@-r15
    a.lit('movl', 1, 'P_NEXT')
    a.L('CALLN'); W(0x6112)                           # r1 = [NEXT] previous task target (second entry joins here)
    W(0x410B); W(0x0009)                              # jsr @r1 (pedal copy / rev-match)
    a.lit('movl', 2, 'P_STATE')                       # r2 = &state (AC40)
    a.lit('movl', 3, 'P_WS')                          # r3 = &wheel-speed bytes
    # ---- stale check: signature = sum of the two 32-bit halves of the 8 wheel bytes
    W(0x6032); W(0x5131); W(0x301C)                   # r0 = [r3] + [r3+4]
    W(0x6122); W(0x3010); a.br('bt', 'SAME')          # same as last call?
    W(0x2202); W(0xE000)                              # signature = r0
    a.br('bra', 'FRESH'); W(0x8122)                   # (slot) counter = 0
    a.L('OFF_T'); a.br('bra', 'OFF'); W(0x0009)       # (not fallen into) stepping stone: OFF is out of bt/bf range here
    a.L('SAME'); W(0x8522); W(0x600D)                 # r0 = counter
    W(0xE164); W(0x3012); a.br('bt', 'OFF_T')           # >= 100 calls unchanged -> CAN lost: off
    W(0x7001); W(0x8122)                              # counter++
    a.L('FRESH')
    # ---- clutch / lockout
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bf', 'CUP')
    a.lit('movl', 1, 'P_LOCK'); W(0x6010)
    a.br('bra', 'OFF'); W(0x802A)                     # (slot) lockout = Lockout
    a.L('CUP'); W(0x842A); W(0x600C); W(0x2008); a.br('bt', 'NOLOCK')
    W(0x70FF); a.br('bra', 'OFF'); W(0x802A)          # (slot) lockout--
    a.L('NOLOCK')
    # ---- conditions
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'OFF')        # Enable > 0
    a.lit('movl', 1, 'P_BRAKE'); W(0x6010); W(0x8801); a.br('bt', 'OFF')                  # brake pressed
    a.lit('movl', 1, 'P_APP'); W(0xF318); a.lit('movl', 1, 'P_PMIN'); W(0xF018); W(0xF035); a.br('bt', 'OFF')     # MinPedal > pedal
    a.lit('movl', 1, 'P_RPM'); W(0xF418); a.lit('movl', 1, 'P_RPMMIN'); W(0xF018); W(0xF045); a.br('bt', 'OFF')   # MinRPM > rpm
    # ---- the four wheel speeds (raw: km/h * 100 + 10000) -> fr4 FL, fr5 FR, fr6 RL, fr7 RR; any >= 0xFFFE = invalid
    a.lit('movl', 1, 'C_FFFE')
    for k, fr in enumerate((4, 5, 6, 7)):
        W(0x8530 | k); W(0x600D)                      # r0 = u16 @(2k,r3)
        W(0x3012); a.br('bt', 'OFF')                  # r0 >= 0xFFFE -> invalid
        W(0x405A); W(0xF02D | fr << 8)                # fpul = r0 ; frN = float(fpul)
    # ---- slip per side (raw units = km/h * 100; the offset cancels)
    W(0xF641); W(0xF751)                              # fr6 = RL - FL ; fr7 = RR - FR
    W(0xF765); a.br('bf', 'S1'); W(0xF67C)            # fr6 = max(fr6, fr7)
    a.L('S1')
    W(0xF450)                                         # fr4 = FL + FR
    a.lit('mova', 0, 'C_HALF'); W(0xF008); W(0xF402)  # fr4 *= 0.5
    a.lit('mova', 0, 'C_OFS'); W(0xF008); W(0xF401)   # fr4 -= 10000 -> front speed * 100
    a.lit('mova', 0, 'C_100'); W(0xF108)              # fr1 = 100
    a.lit('movl', 1, 'P_VMIN'); W(0xF018); W(0xF012)  # fr0 = MinSpeed * 100
    W(0xF045); a.br('bt', 'OFF')                      # MinSpeed > front -> off
    a.lit('movl', 1, 'P_PCT'); W(0xF018); W(0xF042)   # fr0 = SlipPct * front100
    a.lit('mova', 0, 'C_001'); W(0xF208); W(0xF022)   # fr0 *= 0.01  -> (pct share) * 100
    a.lit('movl', 1, 'P_KMH'); W(0xF218); W(0xF212)   # fr2 = SlipKmh * 100
    W(0xF020)                                         # fr0 = allowed slip * 100
    a.br('bra', 'SCALE'); W(0x0009)                   # fr6 = slip, fr0 = allowed (x100): scaled intervention (0xFEA00)
    a.L('OFF'); a.br('bra', 'SOFF'); W(0x0009)        # off: everything to 0 (the block returns for us)
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_NEXT', P(TBL['NEXT'])), ('P_STATE', P(RAM_STATE)), ('P_WS', P(A['wheel_speeds'])),
            ('P_CLUTCH', P(A['clutch'])), ('P_LOCK', P(TBL['LOCK'])), ('P_EN', P(TBL['EN'])), ('P_BRAKE', P(A['brake'])),
            ('P_APP', P(A['pedal_in'])), ('P_PMIN', P(TBL['PMIN'])), ('P_RPM', P(A['rpm'])), ('P_RPMMIN', P(TBL['RPMMIN'])),
            ('C_FFFE', P(0xFFFE)), ('C_HALF', F(0.5)), ('C_OFS', F(10000.0)), ('C_100', F(100.0)), ('P_VMIN', P(TBL['VMIN'])),
            ('P_PCT', P(TBL['SLIPPCT'])), ('C_001', F(0.01)), ('P_KMH', P(TBL['SLIPKMH']))])
    code = a.assemble()
    assert CODE + len(code) <= THR_CODE, f'TC main code overflows into the throttle stage (0x{CODE + len(code):05X})'
    code += b'\xFF' * (THR_CODE - CODE - len(code)) + assemble_throttle(A, bool(tq_sites(A)) if tq is None else tq)   # one image: main code, gap, throttle stage
    return code, dict(a.labels)


def installed(rom, A):
    """TC is in the task chain"""
    return bool(A.get('task_literals')) and struct.unpack_from('>I', rom, A['task_literals'][0])[0] == CODE


def next_target(rom, A):
    """what the task slot runs underneath TC (or directly, without TC)"""
    t = struct.unpack_from('>I', rom, A['task_literals'][0])[0]
    return struct.unpack_from('>I', rom, TBL['NEXT'])[0] if t == CODE else t


def read_tables(rom):
    v = {k: struct.unpack_from('>f', rom, TBL[k])[0] for k in FLOATS}
    v.update({k: rom[TBL[k]] for k in BYTES})
    v['VER'] = rom[TBL['VER']]
    v['TQEN'] = struct.unpack_from('>f', rom, TQ_TBL)[0]          # prototype switch (NaN: not there)
    return v


def write_tables(rom, vals):
    rom[TBL_START:TBL['NEXT']] = b'\xFF' * (TBL['NEXT'] - TBL_START)          # also erases v1's unused tables
    v = {k: max(LIMITS[k][0], min(LIMITS[k][1], float(vals[k]))) for k in FLOATS}
    v['THST'] = min(v['THST'], v['CUTST'])            # the order is timing, throttle, then cuts: throttle never starts after them
    for k in FLOATS:
        rom[TBL[k]:TBL[k] + 4] = struct.pack('>f', v[k])
    for k in BYTES:
        lo, hi = LIMITS[k]; rom[TBL[k]] = max(lo, min(hi, int(vals[k])))
    rom[TBL['VER']] = VERSION


def install(rom, table_values=None, keep_tables=True, A=None):
    """Install / update TC in an LFJ1EE (or ported calibration) ROM (bytearray). Returns notes."""
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = A or AD.for_rom(rom)
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    AD.assert_not_automatic(rom)
    assert available(A), f"traction control is not available for {A['cal']} (see docs/calibrations.md)"
    assert bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A), \
        'traction control needs the ignition cut installed (timing pull chains through it)'
    if IG.coil_available(A):
        notes_coil = RI.ensure_coil_hook(rom, A)
    else:                                              # no coil addresses: the ignition cut cuts every spark while AC4B is set
        notes_coil = ['no coil addresses: TC spark cuts shorten the shared dwell (as up to 0.9.65)']
    hooks, pc = A['task_literals'], A['pedal_copy']
    # rotational idle's air task may already own the slot (TC chains in front of it)
    ri_entry = ri_entry2 = None
    if RI.air_available(A):
        _, ri_entry, ri_entry2 = RI.assemble_task(A)
    under = {pc, REVMATCH}
    if ri_entry is not None:
        under.add(ri_entry)
    targets = {struct.unpack_from('>I', rom, lit)[0] for lit in hooks}
    assert len(targets) == 1, 'the task literals point to different places - refusing'
    t = targets.pop()
    had = t == CODE
    if had:
        nxt = struct.unpack_from('>I', rom, TBL['NEXT'])[0]
    else:
        nxt = t
        assert all(b == 0xFF for b in rom[CODE:CODE_END]), 'TC code area 0xFE800-0xFE9FF is not empty - another patch is using it'
        assert all(b == 0xFF for b in rom[TBL_START:TBL_END]), 'TC table area 0xFE380-0xFE3BF is not empty - another patch is using it'
    sp_lit = AD.spark_info(A)['term_lit']; ig_ret = IG.assemble(A)[2]
    sl = struct.unpack_from('>I', rom, sp_lit)[0]
    assert sl in (ig_ret, SPK), f'the spark-advance hook points to 0x{sl:08X}, not the ignition cut - refusing'
    if sl != SPK:
        assert all(b == 0xFF for b in rom[SPK:SPK_END]), 'TC area 0xFEA00-0xFEBFF is not empty - another patch is using it'
    assert nxt in under, f'unexpected task target 0x{nxt:08X} - refusing'
    if nxt == pc:
        assert rom[pc:pc + len(bytes.fromhex(A['pedal_copy_orig']))] == bytes.fromhex(A['pedal_copy_orig']), 'pedal-copy routine differs'
    two = dual(A); migrated = False
    if two:
        hooks2, pc2 = A['task_literals2'], A['pedal_copy2']
        under2 = {pc2, REVMATCH2}
        if ri_entry2 is not None:
            under2.add(ri_entry2)
        t2 = {struct.unpack_from('>I', rom, lit)[0] for lit in hooks2}
        assert len(t2) == 1, 'the second task list literals point to different places - refusing'
        t2 = t2.pop()
        assert (t2 == ENTRY2) == had, 'traction control is only in one of the two task lists - refusing'
        nxt2 = struct.unpack_from('>I', rom, NEXT2)[0] if had else t2
        if had and nxt2 not in under2:      # pre-fix install: the second-path pointer was in Kd's slot
            legacy = struct.unpack_from('>I', rom, NEXT2_LEGACY)[0]
            if legacy in under2: nxt2 = legacy; migrated = True
        assert nxt2 in under2 and (nxt2 == REVMATCH2) == (nxt == REVMATCH) and \
            (ri_entry2 is None or (nxt2 == ri_entry2) == (nxt == ri_entry)), \
            f'unexpected second task target 0x{nxt2:08X} - refusing'
        if nxt2 == pc2:
            assert rom[pc2:pc2 + len(bytes.fromhex(A['pedal_copy2_orig']))] == bytes.fromhex(A['pedal_copy2_orig']), \
                'second pedal-copy routine differs'
    vals = dict(DEFAULTS)
    if had and keep_tables:
        cur = read_tables(rom); v = cur['VER']
        if v == VERSION:                              # v5: refresh, keep every valid setting
            keep = FLOATS + BYTES; notes = ['traction control already installed: code refreshed, settings kept']
        elif v == 4:                                  # v4 -> v5: same addresses; Throttle Start was an empty slot -> default
            keep = FLOATS + BYTES
            notes = ['traction control updated to staged intervention (timing, then throttle, then spark cuts): settings kept']
        elif v == 3:                                  # v3 -> v5: same addresses; Kp/Ki/Kd and Throttle Start were empty slots
            keep = FLOATS + BYTES
            notes = ['traction control upgraded to closed-loop PID with staged intervention: slip and intervention settings kept, '
                     'PID gains (Kp/Ki/Kd) at defaults']
        elif v == 2:                                  # v2: only its shared slip / condition / lockout settings
            keep = V2_KEEP
            notes = ['traction control updated to closed-loop PID: slip settings kept, new settings at defaults']
        else:                                         # v1 (rev-rise detection): keep what still means the same
            keep = ()
            if cur['EN'] == cur['EN'] and 0 <= cur['EN'] <= 1: vals['EN'] = cur['EN']
            for k, d in V1_DEFAULTS.items():
                if cur[k] == cur[k] and LIMITS[k][0] <= cur[k] <= LIMITS[k][1] and abs(cur[k] - d) > 1e-6: vals[k] = cur[k]
            notes = ['traction control upgraded to wheel-slip detection: on/off kept, new slip settings at their defaults']
        for k in keep:
            if cur[k] == cur[k] and LIMITS[k][0] <= cur[k] <= LIMITS[k][1]: vals[k] = cur[k]
        if v in (3, 4) and vals['CUTST'] == OLD_CUTST_DEFAULT:   # untouched old Cut Start: cuts now come last
            vals['CUTST'] = DEFAULTS['CUTST']; notes.append(f'spark cuts now start at {DEFAULTS["CUTST"]:g}% intervention (was {OLD_CUTST_DEFAULT:g})')
        if migrated: vals['KD'] = DEFAULTS['KD']       # the old Kd slot held the chain pointer, not a real gain - reset it
    else:
        under_name = ('rev-match' if nxt == REVMATCH else
                      'rotational idle' if nxt == ri_entry else 'the pedal copy')
        notes = [f'traction control installed (runs before {under_name})']
    tq = tq_supported(rom, A)                          # prototype: factory torque limit (LFJ1EE, sites as expected)
    if tq:
        tq_here = struct.unpack_from('>I', rom, tq_sites(A)[0])[0] == TQ_CODE + TQ_WRAP_OFS
        assert tq_here or all(b == 0xFF for b in rom[TQ_TBL:TQ_END]), \
            f'flash 0x{TQ_TBL:05X}-0x{TQ_END - 1:05X} is not empty - another patch is using it'
        cur_tq = struct.unpack_from('>f', rom, TQ_TBL)[0]
        tqen = cur_tq if (had and keep_tables and cur_tq == cur_tq and TQ_LIMITS[0] <= cur_tq <= TQ_LIMITS[1]) else TQ_DEFAULT
        tqen = float((table_values or {}).get('TQEN', tqen)); tqen = max(TQ_LIMITS[0], min(TQ_LIMITS[1], tqen))
    vals.update({k: v for k, v in (table_values or {}).items() if k != 'TQEN'})
    write_tables(rom, vals)
    rom[CODE:CODE_END] = b'\xFF' * (CODE_END - CODE)
    code = assemble(A, tq); rom[CODE:CODE + len(code)] = code
    if tq:
        rom[TQ_TBL:TQ_END] = b'\xFF' * (TQ_END - TQ_TBL)
        rom[TQ_TBL:TQ_TBL + 4] = struct.pack('>f', tqen)
        blk = assemble_tq(A); rom[TQ_CODE:TQ_CODE + len(blk)] = blk
        for site in tq_sites(A): rom[site:site + 4] = struct.pack('>I', TQ_CODE + TQ_WRAP_OFS)
        if tqen > 0: notes.append('throttle stage through the ECU torque limit (prototype) is on')
    rom[SPK:SPK_END] = b'\xFF' * (SPK_END - SPK)
    spk = assemble_spark(A)[0]; rom[SPK:SPK + len(spk)] = spk
    rom[sp_lit:sp_lit + 4] = struct.pack('>I', SPK)
    rom[TBL['NEXT']:TBL['NEXT'] + 4] = struct.pack('>I', nxt)
    for lit in hooks:
        rom[lit:lit + 4] = struct.pack('>I', CODE)
    if two:
        stub = assemble2(A); rom[ENTRY2:ENTRY2 + len(stub)] = stub
        rom[NEXT2:NEXT2 + 4] = struct.pack('>I', nxt2)
        for lit in hooks2:
            rom[lit:lit + 4] = struct.pack('>I', ENTRY2)
    notes += notes_coil
    if IG.coil_available(A): notes.append('spark cuts rotate across COP cylinders (pending FFFFAC4E)')
    return notes


def remove(rom, A=None):
    """take TC out of the chain and erase it (whatever ran underneath it keeps running)"""
    A = A or AD.for_rom(rom)
    if not installed(rom, A): return False
    nxt = struct.unpack_from('>I', rom, TBL['NEXT'])[0]
    for lit in A['task_literals']:
        rom[lit:lit + 4] = struct.pack('>I', nxt)
    if dual(A):
        nxt2 = struct.unpack_from('>I', rom, NEXT2)[0]
        for lit in A['task_literals2']:
            rom[lit:lit + 4] = struct.pack('>I', nxt2)
    sp_lit = AD.spark_info(A)['term_lit']
    if struct.unpack_from('>I', rom, sp_lit)[0] == SPK:                    # timing hook back to the ignition cut
        rom[sp_lit:sp_lit + 4] = struct.pack('>I', IG.assemble(A)[2])
    rom[SPK:SPK_END] = b'\xFF' * (SPK_END - SPK)
    rom[TBL_START:TBL_END] = b'\xFF' * (TBL_END - TBL_START)
    rom[CODE:CODE_END] = b'\xFF' * (CODE_END - CODE)
    for site in tq_sites(A):                                              # prototype hooks back to the factory helper
        if struct.unpack_from('>I', rom, site)[0] == TQ_CODE + TQ_WRAP_OFS:
            rom[site:site + 4] = struct.pack('>I', TQ_HELPER)
            rom[TQ_TBL:TQ_END] = b'\xFF' * (TQ_END - TQ_TBL)
    return True


def main(argv):
    """python build_tc.py <your.bin> [EN=1 SLIPKMH=3 SLIPPCT=10 ...]   install / update TC (keeps your settings), or
       python build_tc.py <your.bin> remove                             take it out again.
    There is no .patch file for TC: it shares the task slot with rev-match, so the bytes it changes depend on what is
    already installed. Writes "<your> - tc.bin" / "<your> - no tc.bin" next to the input; never changes the input."""
    if len(argv) < 2: sys.exit(main.__doc__)
    src = argv[1]; rom = bytearray(open(src, 'rb').read()); A = AD.for_rom(rom)
    if argv[2:] == ['remove']:
        if not remove(rom, A): sys.exit('this ROM has no traction control')
        out = os.path.splitext(src)[0] + ' - no tc.bin'
    else:
        vals = {}
        for kv in argv[2:]:
            k, v = kv.split('=', 1); k = k.upper()
            if k not in FLOATS + BYTES + ('TQEN',): sys.exit(f'unknown table {k} (one of {", ".join(FLOATS + BYTES + ("TQEN",))})')
            vals[k] = float(v) if k in FLOATS + ('TQEN',) else int(v)
        if bytes(rom[A['dwell_site']:A['dwell_site'] + 26]) == AD.dwell_hook(A) and not RI.coil_hook_present(rom): A = AD.dwell(A)
        print('\n'.join(install(rom, vals, A=A)))            # spark cuts the way this file's ignition cut does it
        out = os.path.splitext(src)[0] + ' - tc.bin'
    if os.path.exists(out): sys.exit(f'{out} already exists - move it first')
    open(out, 'wb').write(rom); print(f'wrote {out}')


if __name__ == '__main__':
    main(sys.argv)
