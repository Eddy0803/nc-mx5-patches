"""Shift controller (LFJ1EE, and every calibration ported for the Ford-derived extras; the addresses below are LFJ1EE's): one engine speed controller for the upshift hold, the downshift blip and the anti-stall. It
replaces rev-match's own three.

Recent factory ECUs (Ford's, for one) do all of these with one kind of engine speed controller. Deciders only hand it a
target RPM:
  hold (clutch down, brake off): the next gear up at the current speed
  blip (clutch down, brake on, braking at least MinDecel): the next gear down. Never 2nd to 1st
  anti-stall (up to 20 km/h, clutch up or down): just under idle, or over it while the clutch bites
The controller asks for an engine acceleration and works out the pedal for it:
  wanted rpm/s = 9.55 * gain(error) * strength * error  +  what the engine loses by itself (learned)  +  the target's own rate
  error  = target - (rpm + LEAD * closing speed)
  losses = A * load (0 in a fuel cut) - measured rpm/s, smoothed over 0.1 s; frozen while a blip is over 200 rpm away
  pedal  = the air that takes, through a throttle model which is corrected with the measured load (OFF, +-3 % throttle)
A blip also stops pushing when the revs will get there by themselves within STOP seconds. out = max(real pedal, it).

Anti-stall. Pulling away without throttle the revs go UP as the clutch bites. The car only has a clutch switch, so the bite
is felt: the load on the engine is over its idling load by BITE while the clutch is down, or up for less than 1 s, below
10 km/h. Then the target is the idle + ASU for as long as that lasts, and one second more. Without a bite it only catches the revs: it starts when
they will be under ASR 0.15 s ahead, never closer than 50 rpm to the idle. Idle RPM and idling load are learned standing
still, steady and only once nothing (anti-stall, hold, blip, standing flames) has acted for QUIET (2) s; the learned idle is
never over the factory's target idle (FFFF7130) + 100, or 1300 if that reads wrong. In those 2 s no new bite is felt and
the rpm catch uses the revs themselves, no lead: the revs falling back from a flare it gave (throttle shut, more losses at
higher rpm) look like a bite, and that can run as a loop with the target climbing. With the brake on there
is no rise and no learned load: only the rpm term. Armed after half a second above ASR, so never while cranking.
How hard it pushes. The air is late (a pedal turns into torque after ~0.3-0.5 s: throttle, intake, and 0.10 s from the measured
air to the torque; 23 Dec log), so a controller that pushes until the revs answer runs as a loop at the bite point (900-1900
rpm). This one keeps account of the air that's on its way (AS_LM: its asks so far, as late as the air) and pushes for what
will still be missing once that is in. It follows the clutch's load both ways (AS_OB) and learns what the engine model gets wrong (AS_ER); an extra push below ASR - 50
(AS_SG) guards against a stall. An overshoot doesn't end it while the clutch bites (only one of AS_FLARE with nothing asked
for: a flare in neutral), and the rise fades out over the last half second after the bite. Standing still on the brake with the revs over AS_STILL (650) nothing can pull on
the engine: no catch at all there (a catch at 900 after coming to a stop ran as a 750-1300 rpm loop with the factory's
idle control on the car). Its control law sits in the idle creep block, its pedal part in the flat-foot block.

Push limits and the driver's pedal (21 Dec, car logs: a blip opened 30 % at 2000 rpm, flared 400-600 rpm over, caught
again and the clutch came up on that air: a jolt; an upshift hold caught a dip with 24 %). The engine model is fitted to the
car's MAF: load = L0 x 1000/rpm + K x (throttle - TZ) x sqrt(1000/rpm), at most LMAX (the straight line from before was 1.5-2x
short above 17 % throttle). The push (the gain x error part of the wanted rpm/s) is at most PMU Nm in a hold (Ford: 30) and
PMD in a blip, and PMR once the revs were within 50 rpm of the target in this clutch press (flags 32). An upshift hold is
a floor, as Ford's: the driver's pedal over MaxPedal no longer ends it up to PTR %, and out = max(theirs, ours): their pedal
is never lowered (a trim to the next gear's revs, 21 Dec, is out again: it felt like the throttle being taken away). Older files: the straight-line model values and STRU 2.0 are replaced at install.

Idle creep in gear (Ford's idle drive, cVcDtcRct: a feed-forward torque for the gearbox drag and the car's rolling load,
faded in by how locked the clutch is, so the idle doesn't sag and the car creeps smoothly). The NC has no clutch slip
signal, so: in gear (the neutral switch, the mode $22 A211 byte, found in each file), clutch up, CVMIN-CVMAX km/h, the
real pedal under CPED and the revs under the factory's target idle + CRPM. Then a share rises at CRIN /s to 1, and the
pedal added is share x (CFFC at 20 C coolant or colder .. CFF at 80 C or warmer, + CKP % for every 100 rpm the revs
CLEAD s ahead are under the target idle), at most CMAX; out = max(theirs, it). Anything else no longer holding: the share
falls at CROUT /s, the feed-forward alone. Clutch down or neutral: nothing at once (a free engine would flare). Car logs
21 Dec: creeping in 1st needs ~+0.10 load over the neutral idle, ~1.4 % throttle = CFF 1.7 % pedal. Its own block
(0xE3C80-0xE3FFF, after the flat-foot one and the dwell cut's spare place), RAM FFFF3DF8 (the share), FFFF3DFC (the anti-stall's model error); the log's 'pedal asked' (PID 73) shows it.

Rules: the clutch delay (CDLY), MaxPedal, MinSpeed, MinDecel, MaxPct (40 % at most), the target cap, the gearing and the
on / off settings are rev-match's own tables. A hold that meets the brake ends and may become a blip; a blip never becomes
a hold. Anything else that ends one (pedal, brake released, low speed, time limit) ends it until the next clutch press.
The downshift on/off switch word (AC5C: the live switches' autoblip) is respected. The 3 brake taps gesture is off.

Standing flames (state 4, only with flames in the file: its version word at 0xE501C): flames writes a request into its
keep-alive RAM while its Show button runs a show (FFFF3D20 u16 0x5F5F + u16 rpm, FFFF3D28 the timer value when written).
Every call this takes it only while the request is younger than 0.1 s, standing still (< 1 km/h), clutch down for at least
the clutch delay (CDLY, as a blip) and 0.5 s, brake on and the real pedal at most MaxPedal (5 % at most); the target is
that rpm, at most 4000 and MaxRPM, held as a hold (upshift strength), no time limit (flames keeps it), MaxPct and the 40 %
cap as always. Once the revs have come within 100 rpm of the target, a fall of more than 400 rpm under it ends the show
(a clutch that bites while its switch still reads down) and no new one starts until the clutch comes up (flags 8; 16 =
reached). Anything else ends it in that same call, and ends hold and blip for that clutch press too. Flames only flame
while this is in state 4. Without flames in the file nothing of this ever runs.

Where it hooks in: rev-match leaves through one jump (to the clutch-slip protection) with the outgoing pedal in fr3. That
literal -> SHIFT here, which goes on to where it pointed. Rev-match's own Enable, anti-stall Enable and 3-tap literals ->
a zero here, so its old controllers never act while its gear detection and decel estimate keep running. Removal puts all
back. Time comes from the free-running timer TCNT0 (FFFFF430, 4 MHz: 20 MHz peripheral clock / 5), not from a call count.

PIDs 71-75 for the datalog: 71 state (0 idle, 1 hold, 2 blip, 3 anti-stall, 4 standing flames), 72 target RPM (u16), 73 pedal asked for (x2),
74 cylinder load % (x2, FFFF6F44, the load the ECU predicts), 75 fuel multiplier (x100, FFFF7560: 0 = fuel cut).

Flash 0xE6A00-0xE77FF (and the anti-stall's pedal part in the flat-foot block, idle creep in 0xE3C80-0xE3FFF). RAM FFFF3C70-3CCF (behind the launch pops'; the shift part starts again at every clutch release; +5C qt, the quiet time) and FFFF3C4C (the anti-stall's asks so far).
"""
import os, re, struct

import core as _core
import sh2text
import lcpop as LP

FX, AD, LY, OB = LP.FX, LP.AD, LP.LY, LP.OB
RV = FX.RV

AREA, AREA_END = 0xE6A00, 0xE7800
(VER, AT_CS, OLD_CS, AT_EN, OLD_EN, AT_TG, OLD_TG, AT_AS, OLD_AS, PREV_SUP, PREV_DATA, ZERO) = (AREA + 4 * i for i in range(12))
VERSION = 0x53484332                        # 'SHC2'
TB = AREA + 0x40
NAMES_T = ('OFSU', 'OFSD', 'STRU', 'STRD', 'LEADU', 'LEADD', 'STOP', 'TU', 'TD', 'A', 'K', 'TZ', 'L0', 'CA', 'IDLE', 'KP',
           'ASR', 'ASU', 'ASM', 'BITE', 'PMU', 'PMD', 'PMR', 'PTR')
TBL = {k: TB + 4 * i for i, k in enumerate(NAMES_T)}
AX_AT, GN_AT = TB + 0x60, TB + 0x78         # 6 + 6 x f32
CODE = AREA + 0xD0
# A, K, TZ, L0, CA: engine model fitted to an LFJ1EE log (rpm/s per unit of load; load per % throttle at 1000 rpm; ...)
DEFAULTS = {'OFSU': 0.0, 'OFSD': 0.0, 'STRU': 1.3, 'STRD': 2.5, 'LEADU': 0.15, 'LEADD': 0.05, 'STOP': 0.15, 'TU': 2.5, 'TD': 1.5,
            'A': 9570.0, 'K': 0.0723, 'TZ': 13.23, 'L0': 0.2242, 'CA': 0.225, 'IDLE': 12.3, 'KP': 0.797, 'ASR': 900.0, 'ASU': 150.0, 'ASM': 10.0, 'BITE': 400.0,
            'PMU': 30.0, 'PMD': 80.0, 'PMR': 15.0, 'PTR': 20.0,
            'FTEN': 0.0, 'FTPED': 60.0, 'FTMRG': 150.0, 'FTLEAD': 0.15, 'FTVMIN': 20.0, 'FTMAX': 1.0, 'FTCL': 0.0,
            'CEN': 1.0, 'CFF': 1.7, 'CFFC': 2.5, 'CKP': 1.0, 'CMAX': 5.0, 'CVMIN': 1.0, 'CVMAX': 20.0, 'CRPM': 300.0,
            'CRIN': 2.0, 'CROUT': 4.0, 'CLEAD': 0.1, 'CPED': 1.0}
LIMITS = {'OFSU': (-200.0, 400.0), 'OFSD': (-200.0, 400.0), 'STRU': (0.5, 4.0), 'STRD': (0.5, 5.0), 'LEADU': (0.0, 0.3),
          'LEADD': (0.0, 0.3), 'STOP': (0.0, 0.3), 'TU': (0.3, 3.0), 'TD': (0.3, 3.0), 'A': (4000.0, 20000.0),
          'K': (0.02, 0.15), 'TZ': (0.0, 20.0), 'L0': (-0.1, 0.4), 'CA': (0.05, 0.6), 'IDLE': (0.0, 25.0), 'KP': (0.3, 1.5),
          'ASR': (600.0, 1100.0), 'ASU': (0.0, 400.0), 'ASM': (2.0, 20.0), 'BITE': (200.0, 3000.0),
          'PMU': (5.0, 100.0), 'PMD': (5.0, 150.0), 'PMR': (0.0, 100.0), 'PTR': (0.0, 40.0),
          'FTEN': (0.0, 1.0), 'FTPED': (30.0, 100.0), 'FTMRG': (0.0, 1000.0), 'FTLEAD': (0.0, 0.4), 'FTVMIN': (5.0, 100.0),
          'FTMAX': (0.2, 2.0), 'FTCL': (0.0, 20.0),
          'CEN': (0.0, 1.0), 'CFF': (0.0, 6.0), 'CFFC': (0.0, 8.0), 'CKP': (0.0, 5.0), 'CMAX': (0.0, 10.0), 'CVMIN': (0.5, 5.0),
          'CVMAX': (5.0, 40.0), 'CRPM': (100.0, 800.0), 'CRIN': (0.2, 10.0), 'CROUT': (0.5, 20.0), 'CLEAD': (0.0, 0.3), 'CPED': (0.2, 5.0)}
NAMES = {'OFSU': 'Upshift: rpm above the next gear', 'OFSD': 'Downshift: rpm above the next gear',
         'STRU': 'Upshift strength', 'STRD': 'Downshift strength', 'STOP': 'Downshift: ease off early (s)',
         'TU': 'Upshift time limit (s)', 'TD': 'Downshift time limit (s)',
         'PMU': 'Upshift: most push (Nm)', 'PMD': 'Downshift: most push (Nm)',
         'PMR': 'Most push once the revs were at the target (Nm)', 'PTR': 'Upshift: hold stays on under your pedal up to (%)',
         'ASR': 'Anti-stall: hold above (rpm)', 'ASU': 'Pulling away: revs go up by (rpm)', 'ASM': 'Anti-stall: most pedal (%)',
         'FTEN': 'Flat-foot upshift: shut the throttle (1 on, 0 off)', 'FTPED': 'Flat-foot upshift: pedal at least (%)',
         'FTMRG': 'Flat-foot upshift: open again at next gear + (rpm)', 'FTLEAD': 'Flat-foot upshift: open again early by (s)',
         'FTMAX': 'Flat-foot upshift: shut for at most (s)',
         'CEN': 'Idle creep in gear (1 on, 0 off)', 'CFF': 'Idle creep: pedal added, warm (%)',
         'CFFC': 'Idle creep: pedal added, cold (%)', 'CMAX': 'Idle creep: most pedal (%)', 'CVMAX': 'Idle creep: up to (km/h)'}
# flat-foot upshift: its own block of flash (the main area is full), called from the controller's way out
FT_AREA, FT_END = 0xE3800, 0xE3C00
FT_VERSION = 0x53484654                     # 'SHFT'
FT_NAMES = ('FTEN', 'FTPED', 'FTMRG', 'FTLEAD', 'FTVMIN', 'FTMAX', 'FTCL')
FT_CODE = FT_AREA + 0x40
FTS = 0x4D                                  # u8 in the RAM below: 0 clutch up, 3 armed, 1 closing, 2 done this clutch press;
FT_HOLD = 0.3                               # +1 u8 calls (closing: counts up; after: the cross-check stays relaxed this long)
FT_HOLDN = max(1, min(127, round(FT_HOLD * 1000 / RV.CALL_MS)))
TBL.update({k: FT_AREA + 0x10 + 4 * i for i, k in enumerate(FT_NAMES)})
# idle creep in gear (Ford's cVcDtcRct idle drive): its own block, between the flat-foot one and drive control. The
# flat-foot block's way out goes here (IC_JMP), and this goes on to where it went (OLD_CS)
IC_AREA, IC_END = 0xE3C80, 0xE4000         # (0xE3C00-0xE3C7F: the dwell cut's code on calibrations with factory data at FB400)
IC_VERSION = 0x53484943                     # 'SHIC'
IC_JMP, IC_NEU = IC_AREA + 4, IC_AREA + 8   # u32: the code's address; the neutral switch address used (0: none found)
IC_NAMES = ('CEN', 'CFF', 'CFFC', 'CKP', 'CMAX', 'CVMIN', 'CVMAX', 'CRPM', 'CRIN', 'CROUT', 'CLEAD', 'CPED')
IC_CODE = IC_AREA + 0x40
CR = 0xFFFF3DF8                             # f32: the creep share 0..1 (after the fan override's RAM; 3DFC: the anti-stall's AS_ER)
NEUTRAL_LFJ1EE = 0xFFFF7106                 # u8, 1 = in neutral (mode $22 A211 first byte, bit 2; handler 0x805A8)
TBL.update({k: IC_AREA + 0x10 + 4 * i for i, k in enumerate(IC_NAMES)})
AX = (-1000.0, -75.0, -25.0, 25.0, 75.0, 500.0)                            # error -> gain
GN = (1.0, 0.4, 0.2, 0.2, 0.4, 0.4)
S = 0xFFFF3C70
#  +0 u8 0x5C  +1 u8 state  +2 u8 flags (1 hold done, 2 blip done, 4 brake seen, 8 standing flames ended, 16 their revs reached)  +3 u8 0xA3 (both: set up at a clutch release)
O = {'tick': 4, 'rpm': 8, 'acc': 0xC, 'lf': 0x10, 'res': 0x14, 'off': 0x18, 'lp': 0x1C, 'pu': 0x20, 'tgt': 0x24, 'el': 0x28,
     'tm': 0x2C, 'vp': 0x30, 'dv': 0x34, 'log': 0x38, 'asl': 0x3C, 'win': 0x40, 'arm': 0x44, 'idl': 0x48, 'ril': 0x50, 'bst': 0x54, 'rf': 0x58, 'qt': 0x5C}
AS_ON = 0x4C                            # u8: anti-stall running
AS_NOBITE = 0x4F                        # u8: 1 = a flare in neutral this clutch press: no bite felt until the clutch is up
S_END = S + 0x60
LOAD, DFCO, TCNT0 = 0xFFFF6F44, 0xFFFF7560, 0xFFFFF430
IDLT = 0xFFFF7130                       # the factory's target idle RPM (float; what mode $22 DID 096E sends x4)
AS_LM = 0xFFFF3C4C                      # f32 keep-alive: the anti-stall's asks so far, as late as the air (between multimap's and the pops' RAM)
AS_ER = 0xFFFF3DFC                      # f32 keep-alive: the model's error it has found, rpm/s (behind the creep share)
AS_OB = 14.0                            # how fast it follows the load on the engine (1/s)
AS_KE = 1.2                             # and the engine model's error (1/s)
AS_G = 5.8                              # its gain (1/s), on the revs once the air on its way is in
AS_LEAD = 0.32                          # and this far ahead at the revs' own rate (s)
AS_T = 0.40                             # pedal -> torque: throttle, intake, and 0.10 s from the measured air to the torque
AS_TP = 0.27                            # (23 Dec log); the air on its way counts for this long
AS_SG = 30.0                            # stall guard: this much more (1/s) for what the revs will be under ASR - 50
AS_FLARE = 500.0                        # rpm over its target with nothing asked for: a flare in neutral, not a held bite
AS_STILL = 650.0                        # standing still on the brake, over this rpm: no catch (nothing can load the engine;
                                        # the factory's idle control keeps the idle)
OLD_MODEL = {'K': 0.0525, 'TZ': 8.85, 'L0': 0.025}       # the straight-line model's values; install replaces them
OLD_STRU = 2.0                          # (and the upshift strength tuned with it: 1.3 with the fitted model)
LMAX = 0.82                            # the model's most load (MAF, 21 Dec: 0.76-0.80 at 30-40 % throttle)
NM = 56.0                               # rpm/s per Nm (the engine model, 0.17 kg m2)
QUIET = 2.0                             # s after the controller last acted: no idle learning, no new bite, no rpm lead
PIDS = (0x71, 0x72, 0x73, 0x74, 0x75)
# standing flames (app/flames.py, never imported here): its version word in flash, and in its keep-alive RAM the request
# (u16 0x5F5F + u16 rpm) and the timer value when flames last wrote it. Taken only while younger than 0.1 s
FL_VER, FL_VERSION = 0xE501C, 0x464C4D31
FL_REQ, FL_STAMP = 0xFFFF3D20, 0xFFFF3D28
FL_FRESH, FL_RPM_MAX, FL_PEDAL_MAX = 400000, 4000.0, 5.0   # standing flames: pedal over min(MaxPedal, 5 %) ends it
FL_DROP, FL_CLUTCH = 400.0, 0.5     # standing flames: over when the revs fall 400 rpm under the target after reaching it
                                    # (within 100); never before the clutch has been down max(clutch delay, 0.5 s)
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'shift controller flash overlaps a public patch'
assert not any(a < FT_END and FT_AREA < e for a, e in LY.FLASH.values()), 'flat-foot upshift flash overlaps a public patch'
assert not any(a < IC_END and IC_AREA < e for a, e in LY.FLASH.values()), 'idle creep flash overlaps a public patch'
assert AREA_END <= LP.AREA and LP.S + 0x20 <= S
assert not any(lo <= p <= hi for p in PIDS for lo, hi in OB.RANGES)

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]
f32 = lambda b, a: struct.unpack_from('>f', b, a)[0]


def supported(A):
    return FX.supported(A) and bool(A.get('dfco_mult')) and not A.get('pedal_copy2')


def ram(A=None):
    """-> (engine load, target idle RPM, DFCO fuel multiplier) for a calibration (LFJ1EE: LOAD, IDLT, DFCO)"""
    A = A or AD.LFJ1EE
    return A.get('eng_load') or LOAD, A.get('idle_target') or IDLT, A.get('dfco_mult') or DFCO


# ---------------------------------------------------------------- ECU code
def _sqrt8():
    """fr8 = sqrt(fr8) for fr8 0.7-9 (rpm / 1000): two Newton steps from (q + 1) / 2, within 0.6 %. Uses fr0-fr2"""
    return ('    fmov fr8,fr1\n    fldi1 fr0\n    fadd fr0,fr8\n    fadd fr0,fr0\n    fdiv fr0,fr8\n'
            + '    fmov fr1,fr2\n    fdiv fr8,fr2\n    fadd fr2,fr8\n    fdiv fr0,fr8\n' * 2)


def _src():
    k = LP._k                                                              # load a float from an address symbol (r1)
    ld = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s @(r0,r7),{fr}\n'
    st = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s {fr},@(r0,r7)\n'
    go, least, most = LP._snips()                                          # branch any distance; clamp to a constant
    def on(tbl, no):
        return f'{k(tbl, "fr0")}    fldi0 fr1\n    fcmp/gt fr1,fr0\n{go(0, no)}'
    return f'''
; =============== SHIFT: rev-match's way out. fr3 = outgoing pedal, fr4 = rpm, fr5 = speed, fr8 = rpm per km/h at 1:1.
; Uses r0-r3, r5-r7, fr0-fr11, fpul. PR untouched
SHIFT:
    li r7,S
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(4,r7),r2
    mov.l r3,@(4,r7)
    sub r2,r3
    li r1,80000                 ; never more than 20 ms
    cmp/hi r1,r3
    bf s_dt
    mov r1,r3
s_dt:
    lds r3,fpul
    float fpul,fr7
{k('C_TICK', 'fr0')}
    fmul fr0,fr7                ; fr7 = seconds since the last call
; ---- how fast the speed changes, km/h per second (0.1 s)
{ld('vp', 'fr0')}
{st('vp', 'fr5')}
    fmov fr5,fr1
    fsub fr0,fr1                ; speed - last speed
{ld('dv', 'fr2')}
    fmov fr2,fr0
    fmul fr7,fr0
    fsub fr0,fr1
{k('C_10', 'fr0')}
    fmul fr0,fr1
    fadd fr1,fr2
{k('C_P100', 'fr0')}
    fcmp/gt fr2,fr0
    bf s_dv0
{k('C_M100', 'fr0')}
    fcmp/gt fr0,fr2
    bt s_dv1
s_dv0:
    fldi0 fr2                   ; garbage (first call): 0
s_dv1:
{st('dv', 'fr2')}
; ---- real pedal, load, engine torque in rpm/s
{k('PEDAL', 'fr9')}
{k('LOAD', 'fr6')}
{least('fr6', 'ZERO')}
{most('fr6', 'C_1P2')}
{k('T_A', 'fr10')}
    fmul fr6,fr10
{k('DFCO', 'fr0')}
{k('C_HALF', 'fr1')}
    fcmp/gt fr0,fr1
    bf s_fuel
    fldi0 fr10                  ; fuel cut
s_fuel:
    mov.l @r7,r0
    li r1,0xFF0000FF
    and r1,r0
    li r1,0x5C0000A3
    cmp/eq r1,r0
    bt s_sig
; ---- first call since the memory was lost: set everything up; no shifts before the first clutch release (flags 7)
    li r0,0x5C0007A3
    mov.l r0,@r7
{st('rpm', 'fr4')}
{st('lf', 'fr10')}
{st('lp', 'fr6')}
{st('pu', 'fr3')}
{k('C_RES0', 'fr0')}
{st('res', 'fr0')}
    fldi0 fr0
{''.join(st(x, 'fr0') for x in ('acc', 'off', 'tgt', 'el', 'tm', 'log', 'asl', 'win', 'arm', 'bst'))}
{k('C_1000', 'fr0')}
{st('idl', 'fr0')}
{st('qt', 'fr0')}                   ; (nothing has acted yet: quiet)
{k('C_2000', 'fr0')}
{st('ril', 'fr0')}
{st('rf', 'fr0')}
    mov #0,r0
    mov #{AS_ON},r1
    add r7,r1
    mov.b r0,@r1
    bra s_sig
    nop
    .pool
s_sig:
; ---- measured rpm/s and torque (0.03 s)
{ld('rpm', 'fr0')}
{st('rpm', 'fr4')}
    fmov fr4,fr1
    fsub fr0,fr1
{ld('acc', 'fr2')}
    fmov fr2,fr0
    fmul fr7,fr0
    fsub fr0,fr1
{k('C_33', 'fr0')}
    fmul fr0,fr1
    fadd fr1,fr2
{k('C_30K', 'fr1')}
    fcmp/gt fr2,fr1
    bf s_ac0
{k('C_M30K', 'fr1')}
    fcmp/gt fr1,fr2
    bt s_ac1
s_ac0:
    fldi0 fr2                   ; not a number: 0
s_ac1:
{st('acc', 'fr2')}
{ld('lf', 'fr1')}
    fsub fr1,fr10
    fmul fr7,fr10
    fmul fr0,fr10
    fadd fr1,fr10
{st('lf', 'fr10')}
    fsub fr2,fr10               ; fr10 = what the engine loses by itself, rpm/s
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt c_down
; ---- clutch up: the shift part starts again
    li r0,0x5C0000A3
    mov.l r0,@r7
{st('lp', 'fr6')}
{st('pu', 'fr3')}
{k('C_RES0', 'fr0')}
{st('res', 'fr0')}
    fldi0 fr0
{''.join(st(x, 'fr0') for x in ('off', 'tgt', 'el', 'tm', 'log'))}
    bra as_
    nop
    .pool
s_out:
    li r1,FT_ENTRY              ; the flat-foot upshift block, which goes on to where rev-match's way out pointed
    jmp @r1
    nop
c_down:
{ld('el', 'fr0')}
    fadd fr7,fr0
{st('el', 'fr0')}
; ---- who wants the controller: r6 = state, r3 = flags, r5 = brake
    mov.b @(1,r7),r0
    mov r0,r6
    mov.b @(2,r7),r0
    mov r0,r3
    li r1,T_BRK
    mov.l @r1,r1
    mov r1,r0
    shlr16 r0
    li r2,0xFFFF
    cmp/eq r2,r0
{go(0, 'd_end')}
    mov.b @r1,r0
    cmp/eq #1,r0
    movt r5
    tst r5,r5
    bt d_1
    mov #4,r0
    or r0,r3                    ; brake seen in this clutch press: no hold any more
d_1:
    bra d_go
    nop
    .pool
d_go:
; ---- standing flames (state 4): flames is in the file and asked less than 0.1 s ago (0x5F5F + rpm), standing still,
; clutch down (we are here) for at least the clutch delay and 0.5 s, brake on, real pedal at most MaxPedal, and not
; ended in this clutch press (flags 8: the revs were pulled down). Checked every call: anything else ends it at once
    mov r3,r0
    tst #8,r0
    bf f4_no                    ; ended in this clutch press: not again until the clutch comes up
    li r1,FL_VER
    mov.l @r1,r0
    li r1,FL_VERSION
    cmp/eq r1,r0
    bf f4_no
    li r1,FL_REQ
    mov.w @r1,r0
    extu.w r0,r0
    li r2,0x5F5F
    cmp/eq r2,r0
    bf f4_no
    li r1,FL_STAMP
    mov.l @r1,r0
    li r1,TCNT0
    mov.l @r1,r2
    sub r0,r2                   ; ticks since flames wrote it
    li r1,FL_FRESH
    cmp/hs r1,r2
    bt f4_no
    tst r5,r5
    bt f4_no                    ; brake off
    fldi1 fr0
    fcmp/gt fr5,fr0             ; 1 km/h > speed (not a number: no)
    bf f4_no
{k('T_PMAX', 'fr0')}
{most('fr0', 'C_FLPED', 'fr1')}    ; (standing flames only: never more than 5 %, whatever MaxPedal says)
    fcmp/gt fr9,fr0             ; MaxPedal > real pedal
    bt f4_p
    fcmp/eq fr9,fr0             ; or the same (not a number: no)
    bf f4_no
f4_p:
    li r1,T_CDLY                ; the clutch down for at least the clutch delay (as a blip) and 0.5 s
    mov.w @r1,r0
    extu.w r0,r0
    mov #{RV.CD_MAX},r1
    cmp/hi r1,r0
    bf f4_cd
    mov r1,r0
f4_cd:
    lds r0,fpul
    float fpul,fr0
{k('C_CALL', 'fr1')}
    fmul fr1,fr0
{least('fr0', 'C_FLCL', 'fr1')}
{ld('el', 'fr1')}
    fcmp/gt fr0,fr1             ; time since the clutch went down > that (not a number: no)
    bf f4_no
    mov r6,r0
    cmp/eq #4,r0
    bt f4_run
    mov r3,r0                   ; starting: nothing to compare yet, the revs not reached
    and #0xEF,r0
    bra f4_t
    mov r0,r3
f4_run:
{ld('tgt', 'fr1')}
{k('C_100', 'fr2')}
    fmov fr1,fr0
    fsub fr2,fr0
    fcmp/gt fr4,fr0             ; the last target - 100 > rpm: not there (yet)
    bt f4_r
    mov #16,r0
    or r0,r3                    ; the revs reached the target (flags 16)
f4_r:
    mov r3,r0
    tst #16,r0
    bt f4_t
{k('C_FLDROP', 'fr2')}
    fsub fr2,fr1
    fcmp/gt fr4,fr1             ; the last target - 400 > rpm, after reaching it: the clutch bites (or something else
    bf f4_t                     ; holds the engine back): over for this clutch press, the throttle back at once
    mov #8,r0
    or r0,r3
    bra f4_no
    nop
f4_t:
    li r1,FL_REQ+2
    mov.w @r1,r0
    extu.w r0,r0
    lds r0,fpul
    float fpul,fr11             ; fr11 = the rpm asked for
{most('fr11', 'C_FLMAX')}
    fldi0 fr5                   ; it doesn't move
    mov #4,r6
    bra d_mx                    ; (no MinSpeed, no clutch delay; MaxRPM still caps it)
    nop
f4_no:
    mov r6,r0
    cmp/eq #4,r0
    bf d_go2
    mov #3,r0                   ; standing flames over: no hold or blip in this clutch press either
    or r0,r3
    mov #0,r6
    bra d_end
    nop
    .pool
d_go2:
{k('T_PMAX', 'fr0')}
    fcmp/gt fr9,fr0             ; MaxPedal > real pedal
    bt d_ok
    tst r5,r5                   ; on the pedal: only an upshift hold goes on (under it, as a floor), up to PTR %
{go(0, 'd_no')}
    mov r6,r0
    cmp/eq #2,r0
{go(1, 'd_no')}
{k('T_PTR', 'fr0')}
    fcmp/gt fr9,fr0
{go(0, 'd_no')}
d_ok:
{k('T_VMIN', 'fr0')}
    fcmp/gt fr0,fr5             ; speed > MinSpeed
{go(0, 'd_no')}
    mov r6,r0
    cmp/eq #1,r0
    bt d_hold
    cmp/eq #2,r0
{go(1, 'd_blip')}
; nothing running: may one start?
    li r1,T_CDLY
    mov.w @r1,r0
    extu.w r0,r0
    mov #{RV.CD_MAX},r1
    cmp/hi r1,r0
    bf d_cd
    mov r1,r0
d_cd:
    lds r0,fpul
    float fpul,fr0
{k('C_CALL', 'fr1')}
    fmul fr1,fr0
{ld('el', 'fr1')}
    fcmp/gt fr1,fr0             ; clutch delay > time since the clutch went down
{go(1, 'd_end')}
    tst r5,r5
    bt d_up
    mov r3,r0
    tst #2,r0
{go(0, 'd_end')}
{k('T_MINDEC', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf d_dok                    ; MinDecel 0: every braked downshift
{k('DECEL', 'fr1')}
    fcmp/gt fr1,fr0
{go(1, 'd_end')}
d_dok:
    mov r3,r0
    and #0xDF,r0
    mov r0,r3                   ; (a hold before it may have reached its own target)
{k('T_TD', 'fr0')}
{st('tm', 'fr0')}
    mov #2,r6
    bra d_blip
    nop
d_up:
    mov r3,r0
    tst #5,r0
{go(0, 'd_end')}
{k('T_TU', 'fr0')}
{st('tm', 'fr0')}
    mov #1,r6
d_hold:
    tst r5,r5
    bt d_h1
    mov #1,r0                   ; brake during a hold: the hold is over, a blip may follow
    or r0,r3
    mov #0,r6
    bra d_end
    nop
d_h1:
{on('T_UPEN', 'd_no')}
    li r1,GEAR
    mov.b @r1,r0
    extu.b r0,r2
    mov #1,r1
    cmp/hs r1,r2
{go(0, 'd_no')}
    mov #5,r1
    cmp/hi r1,r2
{go(1, 'd_no')}
    bra d_tgt                   ; r2 = index of the gear above
    nop
    .pool
d_blip:
    tst r5,r5
{go(1, 'd_no')}
{on('T_EN', 'd_no')}
    li r1,SW
    mov.w @r1,r0
    extu.w r0,r0
    li r1,SW_ON
    cmp/eq r1,r0
{go(0, 'd_no')}
    li r1,GEAR
    mov.b @r1,r0
    extu.b r0,r2
    mov #3,r1
    cmp/hs r1,r2
{go(0, 'd_no')}
    mov #6,r1
    cmp/hi r1,r2
{go(1, 'd_no')}
    add #-2,r2                  ; index of the gear below
d_tgt:
    shll2 r2
    li r1,T_GR
    add r1,r2
    fmov.s @r2,fr0
    fmul fr0,fr8                ; fr8 = rpm per km/h in that gear
    fldi0 fr1
    fcmp/gt fr1,fr8
{go(0, 'd_no')}
    fmov fr5,fr11
    fmul fr8,fr11
    mov r6,r0                   ; per-state table: upshift first, downshift 4 behind
    add #-1,r0
    shll2 r0
    li r1,T_OFSU
    fmov.s @(r0,r1),fr0
    fadd fr0,fr11               ; fr11 = target
{ld('dv', 'fr5')}
{most('fr5', 'ZERO')}
{least('fr5', 'C_M40')}
    fmul fr8,fr5                ; fr5 = the target's own rate, rpm/s (0 or falling)
d_mx:
{k('T_MAXRPM', 'fr0')}
    fcmp/gt fr0,fr11
    bf d_cap
    fmov fr0,fr11
    fldi0 fr5
d_cap:
{st('tgt', 'fr11')}
    fsub fr4,fr11               ; fr11 = error
    bra learn
    nop
d_no:                           ; not allowed (any more): over until the next clutch press, if one was running
    tst r6,r6
    bt d_end
    mov #3,r0
    or r0,r3
    mov #0,r6
d_end:
    tst r6,r6
    bt learn
    mov #0,r6
learn:                          ; ---- the engine's own losses: fr9
    mov r6,r0
    mov.b r0,@(1,r7)
    mov r3,r0
    mov.b r0,@(2,r7)
    mov #1,r5                   ; r5 = 1: close enough (or not a blip), learning allowed
    mov r6,r0
    cmp/eq #2,r0
    bf l_1
    fmov fr11,fr0
    fldi0 fr1
    fcmp/gt fr0,fr1
    bf l_0
    fsub fr0,fr1
    fmov fr1,fr0                ; |error|
l_0:
{k('C_200', 'fr1')}
    fcmp/gt fr1,fr0
    bf l_1
    mov #0,r5
l_1:
{ld('res', 'fr9')}
    tst r5,r5
    bt l_2
{ld('el', 'fr0')}
{k('C_066', 'fr1')}
    fcmp/gt fr0,fr1
    bt l_2                      ; the clutch is still letting go
    fsub fr9,fr10
    fmul fr7,fr10
{k('C_10', 'fr0')}
    fmul fr0,fr10
    fadd fr10,fr9
{st('res', 'fr9')}
l_2:
    bra l_3
    nop
    .pool
l_3:
{least('fr9', 'C_800')}
{most('fr9', 'C_3000')}
; ---- throttle model: the load that should be there by now, against the measured one
    fmov fr4,fr8
{least('fr8', 'C_700')}
{k('C_001', 'fr0')}
    fmul fr0,fr8                ; rpm / 1000, at least 0.7
{_sqrt8()}                      ; fr8 = sqrt(rpm / 1000)
; load = L0 x 1000/rpm + K x (throttle - TZ) x sqrt(1000/rpm), at most LMAX (fitted to the car's MAF, 21 Dec)
{ld('pu', 'fr0')}
{k('T_KP', 'fr1')}
    fmul fr1,fr0
{k('T_IDLE', 'fr1')}
    fadd fr1,fr0
{k('T_TZ', 'fr1')}
    fsub fr1,fr0
{ld('off', 'fr10')}
    fsub fr10,fr0
{k('T_K', 'fr1')}
    fmul fr1,fr0
    fdiv fr8,fr0
{k('T_L0', 'fr1')}
    fdiv fr8,fr1
    fdiv fr8,fr1
    fadd fr1,fr0
    fmov fr0,fr2
{least('fr2', 'C_008')}
{most('fr2', 'C_LMAX')}
{ld('lp', 'fr1')}
    fsub fr1,fr2
    fmul fr7,fr2
{k('T_CA', 'fr0')}
    fdiv fr8,fr0
    fdiv fr8,fr0
    fmov fr0,fr10
{k('C_01', 'fr0')}
    fadd fr0,fr10
    fdiv fr10,fr2
    fadd fr2,fr1
{st('lp', 'fr1')}
    tst r6,r6
    bt l_4
    tst r5,r5
    bf l_5
l_4:
    bra l_6
    nop
l_5:
    fsub fr6,fr1                ; model - measured
{k('T_K', 'fr0', 'r2')}
    fdiv fr0,fr1
    fmul fr8,fr1
    fmul fr7,fr1
{k('C_6', 'fr0')}
    fmul fr0,fr1
{ld('off', 'fr10')}
    fadd fr1,fr10
{least('fr10', 'C_M15')}
{most('fr10', 'C_15')}
{st('off', 'fr10')}
l_6:
    tst r6,r6
    bf ctl0
    fldi0 fr0
{st('log', 'fr0')}
{st('pu', 'fr3')}
    bra as_
    nop
; ---- the controller
ctl0:
    mov r7,r1
    add #{AS_ON},r1
    mov #0,r0
    mov.b r0,@r1
    fldi0 fr0
{st('qt', 'fr0')}                   ; the controller acts: quiet again only QUIET s from now
    mov r6,r0
    cmp/eq #2,r0
    movt r2
    shll2 r2                    ; r2 = 4 downshift (blip), 0 upshift (hold, standing flames)
{ld('acc', 'fr6')}
    fsub fr5,fr6                ; fr6 = closing speed
    li r1,T_LEADU
    mov r2,r0
    fmov.s @(r0,r1),fr0
    fmul fr6,fr0
    fmov fr11,fr10
    fsub fr0,fr10               ; fr10 = error seen ahead
    li r1,AX_AT                 ; gain(fr10)
    fmov.s @r1,fr0
    fcmp/gt fr0,fr10
    bt g_1
    li r1,GN_AT
    bra g_val
    nop
    .pool
g_1:
    mov #5,r3
g_2:
    add #4,r1
    fmov.s @r1,fr1
    fcmp/gt fr10,fr1
    bt g_3
    dt r3
    bf g_2
    add #24,r1                  ; past the end: the last gain
g_val:
    fmov.s @r1,fr0
    bra g_4
    nop
g_3:                            ; between r1 - 4 and r1
    mov r1,r3
    add #-4,r3
    fmov.s @r3,fr2
    fsub fr2,fr1
    fmov fr10,fr0
    fsub fr2,fr0
    fdiv fr1,fr0                ; 0 .. 1
    add #24,r3
    add #24,r1
    fmov.s @r3,fr2
    fmov.s @r1,fr1
    fsub fr2,fr1
    fmul fr0,fr1
    fadd fr2,fr1
    fmov fr1,fr0
g_4:
    li r1,T_STRU
    mov r2,r0
    fmov.s @(r0,r1),fr1
    fmul fr1,fr0
{k('C_955', 'fr1')}
    fmul fr1,fr0
    fmul fr10,fr0               ; the push, rpm/s
{k('C_50', 'fr2')}                   ; within 50 rpm of the target: reached (flags 32), the push is PMR from now on
    fcmp/gt fr11,fr2
    bf c_0
    fadd fr11,fr2
    fldi0 fr1
    fcmp/gt fr1,fr2
    bf c_0
    mov.b @(2,r7),r0
    or #32,r0
    mov.b r0,@(2,r7)
c_0:
    li r1,T_PMU                 ; at most PMU (hold) / PMD (blip) Nm, as Ford's hold (30 Nm)
    mov r2,r0
    fmov.s @(r0,r1),fr1
    mov.b @(2,r7),r0
    tst #32,r0
    bt c_1
{k('T_PMR', 'fr1')}
c_1:
{k('C_NM', 'fr2')}
    fmul fr2,fr1
    fcmp/gt fr1,fr0
    bf c_2
    fmov fr1,fr0
c_2:
    fadd fr9,fr0
    fadd fr5,fr0                ; wanted torque, rpm/s
    fmov fr0,fr10
{least('fr10', 'ZERO')}
{k('T_A', 'fr0')}
    fdiv fr0,fr10
{k('T_L0', 'fr0')}
    fdiv fr8,fr0
    fdiv fr8,fr0
    fsub fr0,fr10
    fmul fr8,fr10
{k('T_K', 'fr0')}
    fdiv fr0,fr10
{k('T_TZ', 'fr0')}
    fadd fr0,fr10
{ld('off', 'fr0')}
    fadd fr0,fr10
{k('T_IDLE', 'fr0')}
    fsub fr0,fr10
{k('T_KP', 'fr0')}
    fdiv fr0,fr10               ; fr10 = pedal %
    bra g_5
    nop
    .pool
g_5:
    fldi0 fr1
    fcmp/gt fr1,fr10
    bt u_1
    fmov fr1,fr10               ; below 0, or not a number
u_1:
{most('fr10', 'T_MAXPCT')}
{most('fr10', 'C_40')}
    mov r6,r0
    cmp/eq #2,r0
    bf u_3
    fldi0 fr1
    fcmp/gt fr1,fr11
    bf u_2
{k('C_300', 'fr0')}
    fcmp/gt fr0,fr6
    bf u_2
{k('T_STOP', 'fr0')}
    fmul fr6,fr0
    fcmp/gt fr0,fr11            ; error > what it still gains: keep pushing
    bt u_2
    fmov fr1,fr10               ; gets there by itself
u_2:
    bra u_4                     ; a blip's time always counts
    nop
u_3:
    cmp/eq #4,r0
    bt u_5                      ; standing flames: flames keeps the time (r0 = state)
    fldi0 fr1
    fcmp/gt fr1,fr10
    bf u_5                      ; a hold's only while it holds
u_4:
{ld('tm', 'fr0')}
    fsub fr7,fr0
{st('tm', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt u_5
    mov #0,r0                   ; time is up
    mov.b r0,@(1,r7)
    mov.b @(2,r7),r0
    or #3,r0
    mov.b r0,@(2,r7)
    fldi0 fr10
u_5:
{st('log', 'fr10')}
    fcmp/gt fr3,fr10
    bf u_6
    fmov fr10,fr3               ; out = max(what rev-match had, ours); the flat-foot block trims a driver's pedal
u_6:
{st('pu', 'fr3')}
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1                ; the throttle cross-check follows, as in rev-match
s_out2:
    bra s_out
    nop
    .pool

; =============== anti-stall: no hold or blip running. fr3 = pedal so far, fr4 = rpm, fr7 = seconds
as_:
    mov r7,r5
    add #{AS_ON},r5             ; r5 = &running
    mov.b @r5,r0
    tst r0,r0
{ld('qt', 'fr1')}
    bt a_qt
    fldi0 fr1                   ; running: not quiet
a_qt:
    fadd fr7,fr1
{least('fr1', 'ZERO')}
{st('qt', 'fr1')}                   ; qt = seconds since anti-stall, hold, blip or standing flames last acted
{k('C_QUIET', 'fr0')}
    fcmp/gt fr0,fr1
    movt r3                     ; r3 = 1: quiet for QUIET s
{k('C_300', 'fr0')}
    fcmp/gt fr0,fr4
    bt a_run
    fldi0 fr0                   ; not running: needs arming again
{st('arm', 'fr0')}
a_no:
    mov #0,r0
    bra s_out2
    mov.b r0,@r5
a_run:
{k('T_ASR', 'fr11')}
{ld('arm', 'fr1')}
{k('C_HALF', 'fr2')}
    fcmp/gt fr1,fr2             ; half a second above the target since the start?
    bf a_arm
    fcmp/gt fr11,fr4
    bf a_no
    fadd fr7,fr1
{st('arm', 'fr1')}
    bra a_no
    nop
a_arm:
{on('T_ASEN', 'a_no')}
{k('SPEED', 'fr5')}
{k('T_ASVMAX', 'fr0')}
    fcmp/gt fr5,fr0
{go(0, 'a_no')}
; pulling away: clutch down, or up for less than a second
{ld('win', 'fr2')}
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bf a_w1
    fldi1 fr2
    bra a_w2
    nop
a_w1:
    fsub fr7,fr2
{least('fr2', 'ZERO')}
a_w2:
{st('win', 'fr2')}
    mov #0,r6
    li r1,T_BRK
    mov.l @r1,r1
    mov r1,r0
    shlr16 r0
    li r2,0xFFFF
    cmp/eq r2,r0
    bf a_b1
    mov.b @r1,r0
    cmp/eq #1,r0
    movt r6                     ; r6 = brake
a_b1:
    bra a_b2
    nop
    .pool
a_b2:
{ld('acc', 'fr6')}
{ld('lf', 'fr10')}
    fsub fr6,fr10               ; fr10 = the load on the engine, rpm/s (0.05 s)
{ld('rf', 'fr1')}
    fsub fr1,fr10
    fmul fr7,fr10
{k('C_20', 'fr0', 'r2')}
    fmul fr0,fr10
    fadd fr1,fr10
{k('C_9000', 'fr0', 'r2')}
    fcmp/gt fr10,fr0
    bt a_rf
    fmov fr0,fr10
a_rf:
{st('rf', 'fr10')}
{ld('idl', 'fr2')}
    li r1,IDLT                  ; the learned idle never over the factory's target + 100 (1300 if that reads wrong)
    fmov.s @r1,fr0
{k('C_100', 'fr1')}
    fadd fr1,fr0
{k('C_600', 'fr1')}
    fcmp/gt fr1,fr0
    bt a_c2
{k('C_1300', 'fr0')}
a_c2:
    fcmp/gt fr2,fr0
    bt a_c3
    fmov fr0,fr2
a_c3:
    mov.b @r5,r0
    tst r0,r0
    bf a_i2
    tst r3,r3
    bt a_i2                     ; not quiet: its own flares and their fall are not the idle
    fldi1 fr0
    fcmp/gt fr5,fr0             ; standing still and steady: that is the idle (learned over 2 s)
    bf a_i2
    fmov fr6,fr1
    fmul fr1,fr1
{k('C_150', 'fr0')}
    fmul fr0,fr0
    fcmp/gt fr1,fr0
    bf a_i2
{k('C_HALFK', 'fr0')}
    fcmp/gt fr0,fr4
    bf a_i2
    fmov fr4,fr1
    fsub fr2,fr1
    fmul fr7,fr1
{k('C_HALF', 'fr0')}
    fmul fr0,fr1
    fadd fr1,fr2
{most('fr2', 'C_1800')}
{st('idl', 'fr2')}
{ld('ril', 'fr1')}
    fsub fr1,fr10
    fmul fr7,fr10
{k('C_HALF', 'fr0')}
    fmul fr0,fr10
    fadd fr10,fr1
{st('ril', 'fr1')}
    fmov fr1,fr10               ; (no bite in this call)
a_i2:                           ; fr2 = idle RPM. Does the clutch bite?
{ld('ril', 'fr1')}
    fsub fr1,fr10               ; fr10 = load over the idling load
{ld('bst', 'fr9')}
    fsub fr7,fr9
{least('fr9', 'ZERO')}
    tst r6,r6
    bf a_x0                     ; brake: no
    mov.b @r5,r0
    tst r0,r0
    bf a_x3
    tst r3,r3
    bt a_x0                     ; a new bite only when quiet: never its own flare falling back
a_x3:
{ld('win', 'fr1')}
    fldi0 fr0
    fcmp/gt fr0,fr1
    bf a_x1
{k('C_10', 'fr0')}
    fcmp/gt fr5,fr0             ; 10 km/h > speed
    bf a_x0
{k('T_BITE', 'fr0')}
    fcmp/gt fr0,fr10
    bf a_x1
{k('C_300', 'fr0')}
    fadd fr2,fr0
    fcmp/gt fr4,fr0             ; idle + 300 > rpm
    bf a_x1
    fldi1 fr9
    bra a_x1
    nop
a_x0:
    fldi0 fr9
a_x1:
{st('bst', 'fr9')}
    fldi0 fr0
    fcmp/gt fr0,fr9
    bf a_x2
{k('T_ASU', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf a_x2
    fadd fr9,fr9                ; the last half second after the bite: the rise fades out
    fldi1 fr1
    fcmp/gt fr1,fr9
    bt a_x4
    fmul fr9,fr0
a_x4:
    fadd fr2,fr0
    fmov fr0,fr11               ; target = idle + ASU
    bra a_i4
    nop
    .pool
a_x2:
{k('C_50', 'fr0')}
    fsub fr0,fr2
    fcmp/gt fr2,fr11            ; never closer than 50 rpm to the real idle
    bf a_i3
    fmov fr2,fr11
a_i3:
    bra a_i4
    nop
    .pool
a_i4:
{ld('acc', 'fr6')}
    fmov fr6,fr9
{k('C_ASL', 'fr0')}
    fmul fr0,fr9
    fadd fr4,fr9                ; fr9 = the revs 0.15 s ahead
    mov.b @r5,r0
    tst r0,r0
    bf a_on
    tst r3,r3
    bf a_lead
    fmov fr4,fr9                ; not quiet yet (its own flare falling): the revs themselves, no lead
a_lead:
    fcmp/gt fr9,fr11
{go(0, 'a_no')}
{k('C_2000', 'fr0')}
{st('asl', 'fr0')}
    li r1,AS_LM                 ; a new start: no air on its way yet (0: starts at the measured torque)
    fldi0 fr0
    fmov.s fr0,@r1
    mov #3,r0
    mov.b r0,@r5
a_on:
{ld('bst', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt a_law
    fcmp/gt fr11,fr4            ; no bite and over the target: what it learned of the model's error goes, so it ends
    bf a_law
    li r1,AS_ER
    fmov.s fr1,@r1
a_law:
    li r1,AS_LAW                ; its control law: in the idle creep block; the pedal for it: in the flat-foot block
    jmp @r1
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    extu.b r5,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS)},r1
    cmp/hs r1,r0
    bt p_pass
    rts
    mov #0,r0
p_pass:
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, fr0, fr1, fpul
DATA:
    extu.b r4,r0
    add #-{PIDS[0]},r0
    mov #{len(PIDS)},r1
    cmp/hs r1,r0
    bt q_pass
    li r3,S
    tst r0,r0
    bt q_state
    cmp/eq #1,r0
    bt q_tgt
    cmp/eq #2,r0
    bt q_ped
    cmp/eq #3,r0
    bt q_load
    li r1,DFCO
    li r2,C_100
    bra q_byte
    nop
q_pass:
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
q_state:
    mov.b @r3,r0
    cmp/eq #0x5C,r0
    movt r1
    neg r1,r1
    mov.b @(1,r3),r0
    add #{AS_ON},r3
    mov.b @r3,r2
    or r2,r0
    and r1,r0
    mov.b r0,@r5
    rts
    mov #1,r0
q_load:
    li r1,LOAD
    li r2,C_200
    bra q_byte
    nop
q_ped:
    mov r3,r1
    add #{O['log']},r1
    li r2,C_2
q_byte:                         ; byte = [r1] * [r2], 0-255
    fmov.s @r1,fr0
    fmov.s @r2,fr1
    fmul fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt q_b1
    fmov fr1,fr0
q_b1:
    li r1,C_255
    fmov.s @r1,fr1
    fcmp/gt fr1,fr0
    bf q_b2
    fmov fr1,fr0
q_b2:
    ftrc fr0,fpul
    sts fpul,r0
    mov.b r0,@r5
    rts
    mov #1,r0
q_tgt:
    mov #{O['tgt']},r0
    fmov.s @(r0,r3),fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt q_t1
    fmov fr1,fr0
q_t1:
    ftrc fr0,fpul
    sts fpul,r0
    mov.b r0,@(1,r5)
    shlr8 r0
    mov.b r0,@r5
    rts
    mov #2,r0
    .pool
'''


def _src_ft():
    """flat-foot upshift. Clutch pressed with the foot already flat (pedal >= FTPED when the clutch went down), the foot
    still there, brake off, at least FTVMIN km/h, a gear known with one above it: once the revs are 300 over the next gear
    up + FTMRG, the pedal sent on is FTCL (the throttle shuts: pumping losses pull the revs down ~3x faster than a spark cut
    with the throttle open). It opens again when the revs FTLEAD s ahead reach the next gear + FTMRG, after FTMAX s, or
    as soon as anything else no longer holds (clutch up, pedal lifted, brake). Once per clutch press. The throttle
    cross-check is relaxed (as for a blip) while it is shut and FT_HOLD s after. The ignition cut keeps reading the real
    pedal, so the flat shift cut goes on. Off unless FTEN > 0."""
    k = LP._k
    go, least, most = LP._snips('z')
    ld = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s @(r0,r7),{fr}\n'
    st = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s {fr},@(r0,r7)\n'
    return f'''
; =============== AST: the anti-stall's pedal (the rest of its law is in the main block). fr10 = wanted torque, rpm/s; fr9 = lm;
; fr4 = rpm, fr11 = target, fr3 = pedal so far, fr7 = seconds, r5 = &running, r6 = the brake, r7 = S
AST:
{k('C_ASST', 'fr0')}                 ; r6 -> 1: standing still on the brake, the revs not really low (AS_STILL): nothing
    fcmp/gt fr4,fr0             ; pulls on the engine (a bite never counts with the brake on)
    bf t_s0
    mov #0,r6
t_s0:
{k('SPEED', 'fr0')}
    fldi1 fr1
    fcmp/gt fr0,fr1
    bt t_mv
    mov #0,r6
t_mv:
    fldi0 fr0                   ; at least 0 (a NaN: 0)
    fcmp/gt fr0,fr10
    bt t_z0
    fmov fr0,fr10
t_z0:
{k('T_A', 'fr0')}
    fdiv fr0,fr10
    fmov fr4,fr8                ; the air for the target RPM at least: less as the revs sink would be the wrong way
{least('fr8', 'T_ASR')}
{k('C_001', 'fr0')}
    fmul fr0,fr8
{_sqrt8()}
{k('T_L0', 'fr5')}
    fdiv fr8,fr5                ; fr5 = L0 / sqrt
    fmul fr8,fr10
    fsub fr5,fr10
{k('T_K', 'fr2')}
    fdiv fr2,fr10
{k('T_TZ', 'fr0')}
    fadd fr0,fr10
{k('T_IDLE', 'fr0')}
    fsub fr0,fr10
{k('T_KP', 'fr0')}
    fdiv fr0,fr10               ; fr10 = the pedal the model asks for (below 0: less than idle air)
{most('fr10', 'T_ASM')}
    tst r6,r6
    bt t_u0
    fldi0 fr10                  ; no catch (the factory's idle control keeps the idle; a catch here ran as a loop)
t_u0:
; ---- the air that pedal really gives -> lm
    fmov fr10,fr1
    fldi0 fr0
    fcmp/gt fr0,fr1
    bt t_u1
    fmov fr0,fr1
t_u1:
{k('T_KP', 'fr0')}
    fmul fr0,fr1
{k('T_IDLE', 'fr0')}
    fadd fr0,fr1
{k('T_TZ', 'fr0')}
    fsub fr0,fr1
    fmul fr2,fr1
    fadd fr5,fr1
    fdiv fr8,fr1
    fmov fr1,fr5
{most('fr5', 'C_LMAX')}
{k('T_A', 'fr0')}
    fmul fr0,fr5
    fsub fr9,fr5
    fmul fr7,fr5
{k('C_TPI', 'fr0')}
    fmul fr0,fr5
    fadd fr5,fr9
    li r2,AS_LM
    fmov.s fr9,@r2
; ---- over?
{ld('bst', 'fr1')}
    fldi0 fr0
    fcmp/gt fr0,fr1
    bt t_bite
    fcmp/gt fr0,fr10
    bt t_out
    tst r6,r6
    bf n_done
    fcmp/gt fr11,fr4            ; nothing asked for and above the target: done
    bf t_n0
n_done:
    mov #0,r0
    bra FT
    mov.b r0,@r5
t_n0:
    bra t_out
    fldi0 fr10
    .pool
t_bite:                         ; the clutch bites: not over when the revs overshoot
    mov.b @(3,r5),r0            ; AS_NOBITE (S+0x4F): a flare in this clutch press showed nothing pulls: no bite until
    tst r0,r0                   ; the clutch comes up (a lumpy idle's dips look like bites), unless the revs are
    bt t_b0                     ; really low
{k('C_ASST', 'fr0')}
    fcmp/gt fr4,fr0
    bf n_done
t_b0:
    fldi0 fr0
    fcmp/gt fr0,fr10
    bt t_out
    fmov fr0,fr10
    fmov fr11,fr0
{k('C_ASF', 'fr1')}
    fadd fr1,fr0
    fcmp/gt fr0,fr4             ; AS_FLARE over the target with nothing asked for: a flare (in neutral), no held bite: done
    bf t_out
    mov #1,r0
    bra n_done
    mov.b r0,@(3,r5)            ; AS_NOBITE
t_out:
{most('fr10', 'T_ASM')}
{most('fr10', 'C_20')}
{st('tgt', 'fr11')}
{st('log', 'fr10')}
    fcmp/gt fr3,fr10
    bf t_q2
    fmov fr10,fr3
t_q2:
{st('pu', 'fr3')}
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1
    bra FT
    nop
    .pool

; =============== FT: from the shift controller's way out. fr3 = outgoing pedal. Uses r0-r2, r5, r7, fr0-fr2, fr4-fr11
FT:
    li r7,S
    mov r7,r5
    add #{FTS},r5               ; r5 = &state, r5 + 1 = calls
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
    bt f_dn
    mov.b @r5,r0                ; clutch up: idle again (shut until now: the cross-check stays relaxed a little longer)
    cmp/eq #1,r0
    bf f_up
    mov #{FT_HOLDN},r0
    mov.b r0,@(1,r5)
f_up:
    mov #0,r0
    mov.b r0,@r5
    mov.b r0,@(2,r5)            ; clutch up: the anti-stall may feel a bite again (AS_NOBITE)
    bra f_cnt
    nop
f_dn:
{k('T_FTEN', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
{go(0, 'f_cnt')}
{k('PEDAL', 'fr9')}
{k('T_FTPED', 'fr0')}
    fcmp/gt fr0,fr9
    movt r2                     ; r2 = 1: foot down (over FTPED)
    mov.b @r5,r0
    tst r0,r0
    bf f_st
    mov #2,r0                   ; first call with the clutch down: armed only if the foot was already flat
    tst r2,r2
    bt f_st0
{ld('el', 'fr0')}
{k('C_01', 'fr1')}
    fcmp/gt fr0,fr1             ; 0.1 s > time since the clutch went down
    bf f_st0
    mov #3,r0
f_st0:
    mov.b r0,@r5
f_st:
    cmp/eq #2,r0
{go(1, 'f_cnt')}
    tst r2,r2
{go(1, 'f_end')}                ; foot lifted
    li r1,T_BRK
    mov.l @r1,r1
    mov r1,r0
    shlr16 r0
    li r2,0xFFFF
    cmp/eq r2,r0
{go(0, 'f_end')}
    mov.b @r1,r0
    cmp/eq #1,r0
{go(1, 'f_end')}                ; brake on: a heel-and-toe downshift, not this
{k('SPEED', 'fr5')}
{k('T_FTVMIN', 'fr0')}
    fcmp/gt fr0,fr5
{go(0, 'f_end')}
    li r1,GEAR
    mov.b @r1,r0
    extu.b r0,r2
    mov #1,r1
    cmp/hs r1,r2
{go(0, 'f_end')}
    mov #5,r1
    cmp/hi r1,r2
{go(1, 'f_end')}
    shll2 r2                    ; the gear above: index = gear
    li r1,T_GR
    add r1,r2
    fmov.s @r2,fr11
{k('T_FD', 'fr0')}
    fmul fr0,fr11
{k('T_KC', 'fr0')}
    fmul fr0,fr11
    fmul fr5,fr11
{k('T_FTMRG', 'fr0')}
    fadd fr0,fr11               ; fr11 = the next gear's rpm + FTMRG
    fldi0 fr0
    fcmp/gt fr0,fr11
{go(0, 'f_end')}
{k('RPM', 'fr4')}
    mov.b @r5,r0
    cmp/eq #1,r0
    bt f_run
{k('C_300', 'fr0')}             ; armed: start once the revs are 300 over that
    fadd fr11,fr0
    fcmp/gt fr0,fr4
{go(0, 'f_cnt')}
    mov #1,r0
    mov.b r0,@r5
    mov #0,r0
    mov.b r0,@(1,r5)
f_run:
{ld('acc', 'fr6')}
{k('T_FTLEAD', 'fr0')}
    fmul fr0,fr6
    fadd fr4,fr6                ; the revs FTLEAD s ahead
    fcmp/gt fr11,fr6
{go(0, 'f_end')}                ; there: open again
    mov.b @(1,r5),r0
    extu.b r0,r0
    lds r0,fpul
    float fpul,fr0
{k('C_CALL', 'fr1')}
    fmul fr1,fr0
{k('T_FTMAX', 'fr1')}
    fcmp/gt fr0,fr1             ; FTMAX > time shut
{go(0, 'f_end')}
    mov.b @(1,r5),r0
    add #1,r0
    mov.b r0,@(1,r5)
{k('T_FTCL', 'fr3')}            ; the pedal sent on: shut
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1
    bra f_out
    nop
    .pool
f_end:
    mov.b @r5,r0
    cmp/eq #1,r0
    bf f_e2
    mov #{FT_HOLDN},r0
    mov.b r0,@(1,r5)
f_e2:
    mov #2,r0                   ; done for this clutch press
    mov.b r0,@r5
f_cnt:
    mov.b @r5,r0
    cmp/eq #1,r0
    bt f_out
    mov.b @(1,r5),r0
    extu.b r0,r0
    tst r0,r0
    bt f_out
    add #-1,r0
    mov.b r0,@(1,r5)
    li r1,FLAG
    mov #1,r0
    mov.b r0,@r1
f_out:
    li r1,OLD_CS
    mov.l @r1,r1
    jmp @r1
    nop
    .pool
'''


def _src_ic():
    """idle creep in gear, Ford's way (cVcDtcRct idle drive: a feed-forward torque for the gearbox drag and the car's rolling
    load while the clutch is up in gear near idle, faded in, so the revs don't sag and the car creeps smoothly). Here:
    in gear (the neutral switch), clutch up, CVMIN-CVMAX km/h, the real pedal under CPED and the revs under the factory's
    target idle + CRPM: a share rises at CRIN /s to 1. The pedal added = share x (the feed-forward: CFFC at 20 C or
    colder, CFF at 80 C or warmer + CKP % for every 100 rpm the revs CLEAD s ahead are under the target idle), at most
    CMAX. Anything else of those no longer holding: the share falls at CROUT /s and only the feed-forward stays.
    Clutch down or neutral: nothing at once (the engine is free: the air would flare it). out = max(theirs, it).
    fr3 = outgoing pedal, fr7 = seconds since the last call (both from the shift part). Uses r0-r2, r5, r7, fr0-fr2, fr4-fr11"""
    k = LP._k
    go, least, most = LP._snips('c')
    ld = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s @(r0,r7),{fr}\n'
    st = lambda name, fr: f'    mov #{O[name]},r0\n    fmov.s {fr},@(r0,r7)\n'
    return f'''
IC:
    li r5,CR
    fmov.s @r5,fr9              ; the share 0..1 (keep-alive: anything else -> 0)
    fldi0 fr0
    fcmp/gt fr0,fr9
    bf i_r0
    fldi1 fr1
    fcmp/gt fr1,fr9
    bf i_r1
i_r0:
    fldi0 fr9
i_r1:
{k('T_CEN', 'fr0')}
    fldi0 fr1
    fcmp/gt fr1,fr0
{go(0, 'i_zero')}
    li r1,NEUTRAL
    tst r1,r1
{go(1, 'i_zero')}               ; no neutral switch known for this calibration
    mov.b @r1,r0
    cmp/eq #1,r0
{go(1, 'i_zero')}               ; in neutral
    li r1,CLUTCH
    mov.b @r1,r0
    cmp/eq #1,r0
{go(1, 'i_zero')}               ; clutch down
    mov #0,r2                   ; r2 = 1: creeping
{k('SPEED', 'fr5')}
{k('T_CVMIN', 'fr0')}
    fcmp/gt fr0,fr5
    bf i_go
{k('T_CVMAX', 'fr0')}
    fcmp/gt fr5,fr0
    bf i_go
{k('PEDAL', 'fr0')}
{k('T_CPED', 'fr1')}
    fcmp/gt fr0,fr1
    bf i_go
{k('IDLT', 'fr11')}
{k('C_500', 'fr0')}
    fcmp/gt fr0,fr11
    bf i_go
{k('C_2500', 'fr0')}
    fcmp/gt fr11,fr0
    bf i_go                     ; the target idle unreadable
{k('RPM', 'fr4')}
{k('T_CRPM', 'fr0')}
    fadd fr11,fr0
    fcmp/gt fr4,fr0
    bf i_go
    mov #1,r2
i_go:
    fmov fr7,fr0
    tst r2,r2
    bt i_dn
{k('T_CRIN', 'fr1')}
    fmul fr1,fr0
    fadd fr0,fr9
    fldi1 fr0
    fcmp/gt fr0,fr9
    bf i_rs
    bra i_rs
    fmov fr0,fr9
i_dn:
{k('T_CROUT', 'fr1')}
    fmul fr1,fr0
    fsub fr0,fr9
    fldi0 fr0
    fcmp/gt fr0,fr9
    bt i_rs
i_zero:
    fldi0 fr9
    li r5,CR
    bra i_out
    fmov.s fr9,@r5
i_rs:
    li r5,CR
    fmov.s fr9,@r5
; the feed-forward by coolant: CFFC at 20 C or colder, CFF at 80 C or warmer (coolant unreadable: warm)
{k('ECT', 'fr0')}
{k('C_20', 'fr1')}
    fsub fr1,fr0
{k('C_160', 'fr1')}
    fmul fr1,fr0
    fldi1 fr1
    fcmp/gt fr0,fr1
    bt i_f1
    fmov fr1,fr0                ; warm (or not a number)
i_f1:
    fldi0 fr1
    fcmp/gt fr1,fr0
    bt i_f2
    fmov fr1,fr0
i_f2:
{k('T_CFF', 'fr6')}
{k('T_CFFC', 'fr1')}
    fsub fr1,fr6
    fmul fr0,fr6
    fadd fr1,fr6                ; fr6 = the feed-forward
    tst r2,r2
    bt i_cap                    ; fading: that only
    li r7,S                     ; under the target idle: CKP % for every 100 rpm, the revs CLEAD s ahead
    mov #{O['acc']},r0
    fmov.s @(r0,r7),fr0
{k('T_CLEAD', 'fr1')}
    fmul fr1,fr0
    fadd fr4,fr0
    fmov fr11,fr1
    fsub fr0,fr1
    fldi0 fr0
    fcmp/gt fr0,fr1
    bf i_cap
{k('T_CKP', 'fr0')}
    fmul fr0,fr1
{k('C_001', 'fr0')}
    fmul fr0,fr1
    fadd fr1,fr6
i_cap:
{most('fr6', 'T_CMAX')}
{least('fr6', 'C_0')}
    fmul fr9,fr6                ; x the share
    li r7,S
    mov #{O['log']},r0          ; the log's 'pedal asked' shows it too
    fmov.s @(r0,r7),fr0
    fcmp/gt fr0,fr6
    bf i_l
    fmov.s fr6,@(r0,r7)
i_l:
    fcmp/gt fr3,fr6
    bf i_out
    fmov fr6,fr3
    mov #{O['pu']},r0           ; the pedal sent, for the shift part's air model
    fmov.s fr3,@(r0,r7)
    li r1,FLAG                  ; the throttle cross-check: told, as for the anti-stall
    mov #1,r0
    mov.b r0,@r1
i_out:
    li r1,OLD_CS
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== LAW: the anti-stall's control law (here: the main and flat-foot blocks are full). fr4 = rpm, fr6 = rpm/s, fr9 = the revs 0.15 s ahead, fr11 = target, r6 = the brake, r7 = S
;   load   = torque now + er - rpm/s, followed at AS_OB (none of it with the brake on). er = what the engine model gets
;            wrong (lm - torque now), at AS_KE: so the revs settle on the target
;   ask    = load + AS_G x (target - revs once the air on its way is in) + AS_SG x (what they will be under ASR - 50)
;   the air on its way = AS_TP x (ask - lm); lm = the asks so far, AS_T late. The ask is on both sides: solved for it
LAW:
    fmov fr9,fr8
    li r2,AS_LM
    fmov.s @r2,fr9
    fldi0 fr0
    fcmp/gt fr0,fr9
    bf a_m0
{k('C_9000', 'fr0')}
    fcmp/gt fr9,fr0
    bt a_m1
a_m0:                           ; a start, or garbage: the torque there is now, no error known
{ld('lf', 'fr9')}
{least('fr9', 'C_1500')}
{most('fr9', 'C_6000')}
    li r2,AS_ER
    fldi0 fr0
    fmov.s fr0,@r2
a_m1:                           ; fr9 = lm
{ld('lf', 'fr10')}
    fmov fr9,fr0
    fsub fr10,fr0               ; lm - the torque now
    li r2,AS_ER
    fmov.s @r2,fr5
    fsub fr5,fr0
    fmul fr7,fr0
{k('C_KE', 'fr1')}
    fmul fr1,fr0
    fadd fr0,fr5
{least('fr5', 'C_M2500')}
{most('fr5', 'C_2500')}
    fmov.s fr5,@r2
    fadd fr5,fr10
{ld('asl', 'fr2')}
    fsub fr6,fr10
    fsub fr2,fr10
    fmov fr10,fr5               ; (a growing load: what it is still behind, at once)
    fmul fr7,fr10
{k('C_OB', 'fr0')}
    fmul fr0,fr10
    fadd fr10,fr2
    tst r6,r6
    bt a_l1
    fldi0 fr5
{k('C_2000', 'fr2')}
a_l1:
{least('fr2', 'C_1500')}
{most('fr2', 'C_6000')}
{st('asl', 'fr2')}
    fadd fr5,fr2
    fmov fr11,fr10
    fsub fr4,fr10
{k('C_LD', 'fr0')}
    fmul fr6,fr0
    fsub fr0,fr10
{k('C_G2', 'fr0')}
    fmul fr9,fr0
    fadd fr0,fr10
{k('C_G', 'fr0')}
    fmul fr0,fr10
    fadd fr2,fr10
{k('T_ASR', 'fr0')}
    fsub fr8,fr0
{k('C_50', 'fr1')}
    fsub fr1,fr0
    fldi0 fr1
    fcmp/gt fr1,fr0
    bf a_g1
{k('C_SG', 'fr1')}
    fmul fr1,fr0
    fadd fr0,fr10
a_g1:
{k('C_INV', 'fr0')}
    fmul fr0,fr10               ; fr10 = wanted torque, rpm/s
    li r1,AS_TAIL
    jmp @r1
    nop
    .pool
'''


IC_CONSTS = {'C_500': 500.0, 'C_2500': 2500.0, 'C_20': 20.0, 'C_160': 1 / 60, 'C_001': 0.01, 'C_0': 0.0, 'C_2000': 2000.0, 'C_1500': 1500.0, 'C_6000': 6000.0, 'C_9000': 9000.0, 'C_50': 50.0,
             'C_OB': AS_OB, 'C_KE': AS_KE, 'C_M2500': -2500.0, 'C_G': AS_G, 'C_LD': AS_LEAD, 'C_G2': AS_TP, 'C_INV': 1 / (1 + AS_G * AS_TP), 'C_SG': AS_SG}


def find_neutral(rom, A=None):
    """the neutral switch's RAM byte (1 = neutral), read from the mode $22 DID A211 handler: its byte reads are
    (something, the neutral switch, the clutch switch, ...); taken only when the third is this calibration's clutch."""
    A = A or AD.LFJ1EE
    i = 0
    while True:
        i = bytes(rom).find(b'\xa2\x11\x02\x00', i + 1)              # (then 4 bytes of flags that differ, and the handler)
        if i < 0: return 0
        if i % 2 or i + 12 > len(rom): continue
        h = u32(rom, i + 8)
        if not 0 < h < len(rom) - 0x80: continue
        lits = []
        for pc in range(h, h + 0x60, 2):
            op = struct.unpack_from('>H', rom, pc)[0]
            if op & 0xFF00 == 0xD400:                                       # mov.l @(disp,pc),r4
                lits.append(u32(rom, (pc & ~3) + 4 + (op & 0xFF) * 4))
        if len(lits) >= 3 and lits[2] == A['clutch'] and 0xFFFF0000 <= lits[1] < 0xFFFFF000: return lits[1]


def with_neutral(rom, A):
    """A with 'neutral' (0 when not found) from the file"""
    return A if A.get('neutral') is not None else dict(A, neutral=find_neutral(rom, A))


CONSTS = {'C_TICK': 2.5e-7, 'C_10': 10.0, 'C_P100': 100.0, 'C_M100': -100.0, 'C_M40': -40.0, 'C_1P2': 1.2, 'C_HALF': 0.5,
          'C_RES0': 1700.0, 'C_33': 1 / 0.03, 'C_CALL': RV.CALL_MS / 1000, 'C_200': 200.0, 'C_066': 0.066, 'C_800': 800.0,
          'C_3000': 3000.0, 'C_700': 700.0, 'C_001': 0.001, 'C_008': 0.08, 'C_1': 1.0, 'C_LMAX': LMAX, 'C_NM': NM, 'C_01': 0.1, 'C_6': 6.0, 'C_15': 3.0,
          'C_M15': -3.0, 'C_955': 9.55, 'C_40': RV.CAP_PCT, 'C_300': 300.0, 'C_100': 100.0, 'C_2': 2.0, 'C_255': 255.0,
          'C_30K': 30000.0, 'C_M30K': -30000.0, 'C_2000': 2000.0, 'C_1500': 1500.0, 'C_6000': 6000.0, 'C_20': 20.0, 'C_ASL': 0.15, 'C_1000': 1000.0, 'C_1800': 1800.0, 'C_9000': 9000.0, 'C_150': 150.0, 'C_50': 50.0, 'C_HALFK': 500.0,
          'C_600': 600.0, 'C_1300': 1300.0, 'C_QUIET': QUIET, 'C_ASF': AS_FLARE, 'C_ASST': AS_STILL,
          'C_FLMAX': FL_RPM_MAX, 'C_FLPED': FL_PEDAL_MAX, 'C_FLDROP': FL_DROP, 'C_FLCL': FL_CLUTCH}
FT_CONSTS = {**{x: CONSTS[x] for x in ('C_01', 'C_300', 'C_CALL', 'C_001', 'C_20', 'C_ASF', 'C_ASST', 'C_LMAX')}, 'C_TPI': 1 / AS_T}
_CACHE = {}


def assemble(A=None):
    return _build(A)[:2]


def ft_code(A=None):
    """the flat-foot shift code for this calibration (assembled with the rest)"""
    return _build(A)[2]


def _build(A=None):
    A = A or AD.LFJ1EE
    R = RV.TBL
    load, idlt, dfco = ram(A)
    sym = dict(S=S, TCNT0=TCNT0, PEDAL=A['pedal_in'], IDLT=idlt, LOAD=load, DFCO=dfco, CLUTCH=A['clutch'], OLD_CS=OLD_CS, ZERO=ZERO,
               AS_ON=AS_ON, T_BRK=R['BRK'], T_PMAX=R['PMAX'], T_VMIN=R['VMIN'], T_CDLY=R['CDLY'], T_MINDEC=R['MINDEC'], T_UPEN=R['UPEN'],
               T_EN=R['EN'], T_MAXRPM=R['MAXRPM'], T_MAXPCT=R['MAXPCT'], T_GR=RV.GTBL['GR'], DECEL=RV.RAM_DECEL, SPEED=A['speed'], T_ASEN=R['ASEN'], T_ASVMAX=R['ASVMAX'],
               GEAR=RV.RAM_STATE + 3, FLAG=RV.RAM_FLAG, SW=RV.RAM_SW, SW_ON=RV.SW_ON, AX_AT=AX_AT, GN_AT=GN_AT,
               PREV_SUP=PREV_SUP, PREV_DATA=PREV_DATA, FL_VER=FL_VER, FL_VERSION=FL_VERSION, FL_REQ=FL_REQ,
               FL_STAMP=FL_STAMP, FL_FRESH=FL_FRESH, AS_LM=AS_LM, AS_ER=AS_ER, **{'T_' + k: a for k, a in TBL.items()})
    key = tuple(sorted(sym.items())) + (A['rpm'], A.get('neutral'), A['ect'])   # RPM: the flat-foot code; the rest: idle creep
    if key in _CACHE: return _CACHE[key]
    isym = dict(S=S, CR=CR, NEUTRAL=A.get('neutral') or 0, CLUTCH=A['clutch'], SPEED=A['speed'], PEDAL=A['pedal_in'], IDLT=idlt,
                RPM=A['rpm'], ECT=A['ect'], FLAG=RV.RAM_FLAG, OLD_CS=OLD_CS, AS_LM=AS_LM, AS_ER=AS_ER, T_ASR=TBL['ASR'], **{'T_' + k: TBL[k] for k in IC_NAMES})
    consts = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in CONSTS.items())
    src = re.sub(r'fcmp/eq\s+fr(\d+),\s*fr(\d+)', lambda m: f'.word {0xF004 | int(m[2]) << 8 | int(m[1]) << 4:#x}', _src())
    fsym = dict(sym, T_FD=RV.GTBL['FD'], T_KC=RV.GTBL['KC'], RPM=A['rpm'], OLD_CS=IC_JMP)    # its way out: idle creep
    fcon = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in FT_CONSTS.items())
    fsym['AS_TAIL'] = 0
    fcode, FL = sh2text.assemble(LP._fpu(_src_ft()) + '\n' + fcon, FT_CODE, fsym)
    assert FT_CODE + len(fcode) <= FT_END, f'flat-foot code ends 0x{FT_CODE + len(fcode):05X}'
    isym['AS_TAIL'] = FL['AST']
    icon = ''.join(f'{k}:\n    .long {u32(struct.pack(">f", v), 0):#x}\n' for k, v in IC_CONSTS.items())
    icode, IL = sh2text.assemble(LP._fpu(_src_ic()) + '\n' + icon, IC_CODE, isym)
    assert IC_CODE + len(icode) <= IC_END, f'idle creep code ends 0x{IC_CODE + len(icode):05X}'
    sym['FT_ENTRY'] = FL['FT']
    sym['AS_LAW'] = IL['LAW']
    code, L = sh2text.assemble(LP._fpu(src) + '\n' + consts, CODE, sym)
    assert CODE + len(code) <= AREA_END, f'shift controller code ends 0x{CODE + len(code):05X}'
    L = dict(L, **{'FT_' + k: v for k, v in FL.items()}, **{'IC_' + k: v for k, v in IL.items()})
    _CACHE[key] = (code, L, fcode, icode)
    return _CACHE[key]


def ic_code(A=None):
    """the idle creep code for this calibration (A with 'neutral', see with_neutral)"""
    return _build(A)[3]


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    return len(rom) >= AREA_END and u32(rom, VER) == VERSION


def read_tables(rom):
    out = {}
    for k, a in TBL.items():
        v = f32(rom, a); lo, hi = LIMITS[k]
        out[k] = v if v == v and lo - 1e-6 <= v <= hi + 1e-6 else f32(struct.pack('>f', DEFAULTS[k]), 0)   # (as stored: a
    return out                                                                                    # later save reads the same)


def revmatch_in(rom, A=None):
    """this version's rev-match code is in the file"""
    c = RV.assemble(A or AD.LFJ1EE)
    return bytes(rom[RV.CODE:RV.CODE + 64]) == c[:64]


def _lit(rom, value):
    hits = [i for i in range(RV.CODE, RV.CODE_END, 4) if u32(rom, i) == value]
    assert len(hits) == 1, f'rev-match has {len(hits)} pointers to 0x{value:X}'
    return hits[0]


def install(rom, A, vals=None):
    assert supported(A), 'shift controller: not ported to this calibration'
    keep = read_tables(rom) if installed(rom, A) else dict(DEFAULTS)
    remove(rom, A)
    keep.update(vals or {})
    if all(abs(float(keep[k]) - v) < 1e-4 for k, v in OLD_MODEL.items()):
        keep.update({k: DEFAULTS[k] for k in OLD_MODEL})      # the straight-line air model (before 21 Dec): the fitted one
        if abs(float(keep['STRU']) - OLD_STRU) < 1e-4: keep['STRU'] = DEFAULTS['STRU']
    assert revmatch_in(rom, A), 'the shift controller needs the rev-match patch'
    assert all(b == 0xFF for b in rom[AREA:AREA_END]), f'flash 0x{AREA:05X}-0x{AREA_END - 1:05X} is not empty'
    assert all(b == 0xFF for b in rom[FT_AREA:FT_END]), f'flash 0x{FT_AREA:05X}-0x{FT_END - 1:05X} is not empty'
    assert all(b == 0xFF for b in rom[IC_AREA:IC_END]), f'flash 0x{IC_AREA:05X}-0x{IC_END - 1:05X} is not empty'
    A = with_neutral(rom, A)
    cs, en, tg, sa = (_lit(rom, x) for x in (RV.CS_CODE, RV.TBL['EN'], RV.TBL['TGEN'], RV.TBL['ASEN']))
    sites = OB.find_sites(rom)
    obd = bool(sites) and u32(rom, sites[0]) == OB.CODE
    code, L = assemble(A)
    rom[AREA:AREA + 48] = struct.pack('>12I', VERSION, cs, u32(rom, cs), en, u32(rom, en), tg, u32(rom, tg), sa, u32(rom, sa),
                                      *(struct.unpack_from('>2I', rom, OB.ORIG_SUP) if obd else (0, 0)), 0)
    for k, a in TBL.items():
        lo, hi = LIMITS[k]; rom[a:a + 4] = struct.pack('>f', max(lo, min(hi, float(keep[k]))))
    rom[AX_AT:AX_AT + 24] = struct.pack('>6f', *AX); rom[GN_AT:GN_AT + 24] = struct.pack('>6f', *GN)
    rom[CODE:CODE + len(code)] = code
    fcode = ft_code(A)
    rom[FT_AREA:FT_AREA + 4] = struct.pack('>I', FT_VERSION)
    rom[FT_CODE:FT_CODE + len(fcode)] = fcode
    icode = ic_code(A)
    rom[IC_AREA:IC_AREA + 12] = struct.pack('>3I', IC_VERSION, L['IC_IC'], A.get('neutral') or 0)
    rom[IC_CODE:IC_CODE + len(icode)] = icode
    rom[cs:cs + 4] = struct.pack('>I', L['SHIFT'])
    for at in (en, tg, sa): rom[at:at + 4] = struct.pack('>I', ZERO)
    if obd: rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    g = lambda k: f32(rom, RV.TBL[k])
    on = [n for n, k in (('upshift hold', 'UPEN'), ('downshift blip', 'EN'), ('anti-stall', 'ASEN')) if g(k) > 0]
    notes = [f'shift controller: {" + ".join(on) or "nothing switched on"}; 3 brake taps switch off'
             + ('' if obd else '; no log values (needs OBD live data)')]
    if f32(rom, TBL['CEN']) > 0 and not A.get('neutral'):
        notes.append('idle creep in gear left out: this calibration\'s neutral switch was not found')
    if g('EN') > 0 and not g('TDEF') > 0:
        notes.append('downshift blip starts OFF at power-up (On/Off Switch default = 0): switch it on with the live switches')
    return notes


def remove(rom, A=None):
    """put every pointer back and erase the area. -> True if it was there"""
    if not installed(rom, A): return False
    for at, old in ((AT_CS, OLD_CS), (AT_EN, OLD_EN), (AT_TG, OLD_TG), (AT_AS, OLD_AS)):
        i = u32(rom, at); rom[i:i + 4] = rom[old:old + 4]
    if u32(rom, PREV_DATA): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[PREV_SUP:PREV_SUP + 8]
    rom[AREA:AREA_END] = b'\xFF' * (AREA_END - AREA)
    if len(rom) >= FT_END and u32(rom, FT_AREA) == FT_VERSION: rom[FT_AREA:FT_END] = b'\xFF' * (FT_END - FT_AREA)
    if len(rom) >= IC_END and u32(rom, IC_AREA) == IC_VERSION: rom[IC_AREA:IC_END] = b'\xFF' * (IC_END - IC_AREA)
    return True


# ---------------------------------------------------------------- emulator: rev-match + this code against an engine model
class Emu:
    SP, RET, BUF = 0xFFFFE000, 0xDEAD0, 0xFFFFE100

    def __init__(self, rom, A):
        import livesw
        X0 = livesw._cpu()

        class X(X0):
            def setf(self, n, v):                                                            # too large: infinity, as on the chip
                try: super().setf(n, v)
                except OverflowError: super().setf(n, float('inf') if v > 0 else float('-inf'))

            def decode(self, op):
                n, m = (op >> 8) & 15, (op >> 4) & 15
                if op & 0xF00F == 0x600B:                                                    # neg
                    def h(c, pc, slot): c.setr(n, -c.r[m]); return pc + 2
                elif op & 0xF00F == 0x600E:                                                  # exts.b
                    def h(c, pc, slot): c.setr(n, c.sx8(c.r[m] & 0xFF)); return pc + 2
                elif op & 0xF0FF == 0x4029:                                                  # shlr16
                    def h(c, pc, slot): c.setr(n, c.r[n] >> 16); return pc + 2
                elif op & 0xF0FF == 0x4019:                                                  # shlr8
                    def h(c, pc, slot): c.setr(n, c.r[n] >> 8); return pc + 2
                else:
                    return super().decode(op)
                return h
        A = with_neutral(rom, A)
        self.X, self.rom, self.A, self.ram = X, bytearray(rom), A, bytearray(0x10000)
        self.L, self.t = assemble(A)[1], 0
        self.f(RV.TBL['EN'], 1.0); self.f(RV.TBL['UPEN'], 1.0)
        for k in ('PMAX', 'VMIN', 'MAXRPM'): self.f(RV.TBL[k], RV.DEFAULTS[k])
        self.f(RV.TBL['MAXPCT'], 35.0); self.f(RV.TBL['ASEN'], 0.0); self.f(RV.TBL['ASVMAX'], 20.0); self.f(RV.TBL['MINDEC'], 12.0); self.f(RV.CS_TBL['CSEN'], 0.0)
        self.rom[RV.TBL['CDLY']:RV.TBL['CDLY'] + 2] = struct.pack('>H', 36)
        self.rom[RV.TBL['BRK']:RV.TBL['BRK'] + 4] = struct.pack('>I', A['brake'])
        self.inputs(rpm=800, speed=0, pedal=0, clutch=0, brake=0, load=0.2, fuel=1.0, neutral=1, ect=85.0)
        self.switch(True)

    def f(self, a, v):
        d = struct.pack('>f', v)
        if a >= 0xFFFF0000: self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + 4] = d
        else: self.rom[a:a + 4] = d

    def rf(self, a): return f32(self.ram, a - 0xFFFF0000)

    def switch(self, on):
        self.ram[RV.RAM_SW - 0xFFFF0000:RV.RAM_SW - 0xFFFF0000 + 2] = struct.pack('>H', RV.SW_ON if on else RV.SW_OFF)

    def inputs(self, **kw):
        A = self.A
        load, _, dfco = ram(A)
        for k, a in (('rpm', A['rpm']), ('speed', A['speed']), ('pedal', A['pedal_in']), ('load', load), ('fuel', dfco)):
            if kw.get(k) is not None: self.f(a, kw[k])
        if kw.get('ect') is not None: self.f(A['ect'], kw['ect'])
        for k in ('clutch', 'brake', 'neutral'):
            if kw.get(k) is not None and A.get(k): self.ram[A[k] - 0xFFFF0000] = kw[k]

    def call(self, dt=0.0055, **kw):
        """one task call, dt seconds after the last -> pedal out"""
        self.inputs(**kw)
        self.t = (self.t + round(dt * 4e6)) & 0xFFFFFFFF
        self.ram[TCNT0 - 0xFFFF0000:TCNT0 - 0xFFFF0000 + 4] = struct.pack('>I', self.t)
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; pc = RV.CODE; n = 0
        while pc != self.RET:
            pc = c.step(pc); n += 1
            assert n < 3000, 'no end'
        assert c.r[15] == self.SP and not c.tr & set(range(8, 15)) and not c.tf & set(range(12, 16)), (c.tr, c.tf)
        self.steps = n
        return self.rf(self.A['pedal_out'])

    @property
    def state(self): return self.ram[S + 1 - 0xFFFF0000] if self.ram[S - 0xFFFF0000] == 0x5C else 0

    @property
    def stalling(self): return self.ram[S + AS_ON - 0xFFFF0000]

    @property
    def flag(self): return self.ram[RV.RAM_FLAG - 0xFFFF0000]

    def request(self, payload):
        out = b'\x41'
        for pid in payload[1:]:
            def run(pc, stop, r4, r5):
                c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET; c.r[4], c.r[5] = r4, r5
                while pc not in (self.RET, stop): pc = c.step(pc)
                return c, pc == self.RET
            c, mine = run(self.L['SUP'], u32(self.rom, PREV_SUP), 1, pid)
            c2, mine2 = run(self.L['DATA'], u32(self.rom, PREV_DATA), pid, self.BUF)
            assert mine == mine2
            if mine: o = self.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c2.r[0]])
        return out


def load_ss(x, rpm, k=1.0, tz=0.0):
    """the engine (fitted to the car's MAF, 21 Dec): steady load for a throttle reading x at rpm; k, tz: engine variations"""
    D = DEFAULTS; q = rpm / 1000
    return min(LMAX, max(0.08, D['L0'] / q + D['K'] * k * (x - D['TZ'] - tz) / q ** 0.5))


def throttle_for(load, rpm, k=1.0):
    """load_ss turned round: the throttle reading for a steady load"""
    D = DEFAULTS; q = rpm / 1000
    return D['TZ'] + (load - D['L0'] / q) * q ** 0.5 / (D['K'] * k)


def drive(e, gear, v0, dec, down, secs=1.6, var=None, jitter=False):
    """a shift from `gear` at v0 km/h, slowing by dec km/h/s, against the engine model.
    var = multipliers {k, c, a, drag} + {dl, tz}. -> [(time since the clutch, rpm - the next gear's rpm, pedal, state)]"""
    v_ = {'k': 1.0, 'c': 1.0, 'a': 1.0, 'drag': 1.0, 'dl': 0.0, 'tz': 0.0, **(var or {})}
    g = [f32(e.rom, RV.GTBL['GR'] + 4 * i) * f32(e.rom, RV.GTBL['FD']) * f32(e.rom, RV.GTBL['KC']) for i in range(6)]
    kg = g[gear - 1 + (-1 if down else 1)]; D = DEFAULTS
    R, v, th, l, cut = v0 * g[gear - 1], v0, D['IDLE'] + 3, 0.14, False
    for i in range(60):
        s = v0 + dec * (60 - i) * 0.0055
        e.call(rpm=s * g[gear - 1], speed=s, pedal=0.0, clutch=0, brake=int(down), load=l, fuel=1.0)
    n_ = int((0.0424 + v_['dl']) / 0.0005); h = [th] * (n_ + 1); out = []; t = 0.0; i = 0
    while t < secs:
        dt = (0.002, 0.009)[i % 2] if jitter else 0.0055
        i += 1
        u = e.call(dt=dt, rpm=R, speed=v, pedal=0.0, clutch=1, brake=int(down), load=l, fuel=0.0 if cut else 1.0)
        for _ in range(round(dt / 0.0005)):
            q = 0.0005
            th += (D['IDLE'] + D['KP'] * u - th) * q / 0.035; h.append(th); x = h[-1 - n_]
            ls = load_ss(x, max(R, 600), v_['k'], v_['tz'])
            l += (ls - l) * q / (D['CA'] * v_['c'] * 1000 / max(R, 600))
            cut = th < D['IDLE'] + 0.4 and R > 1900 and t > 0.12
            a = D['A'] * v_['a']
            R = max(700.0, R + q * ((a * 0.12 - 500 if cut else a * l) - a * 0.12 - v_['drag'] * (600 + 330 * R / 1000)))
            v -= dec * q; t += q
        out.append((t, R - v * kg, u, e.state))
    return out


def pull_away(e, bite=70.0, over=0.7, pedal=0.0, brake=0, idle=1000.0, secs=4.0, grade=0.0, switch=0.15, var=None, v0=0.0, noise=0.0,
              disturb=None, lag=85, until=None, td=0.0):
    """the clutch comes up in 1st from a standstill with `pedal` %: its grip rises to `bite` Nm in `over` seconds and on.
    The engine keeps its idle with a slow idle valve. switch: the clutch switch opens that long after the bite
    starts. grade = extra resistance in Nm at the engine; brake = Nm too. disturb(t) -> (torque factor, extra throttle %):
    what the factory's own idle does now and then (a rich spell, an idle air step). lag: the air's dead time in 0.5 ms steps
    (85; a real log looks like 300-500). td: s from the measured air to its torque (0.10 on the car). until: the clutch goes down again (no grip) that many seconds
    after the bite starts. -> [(time, rpm, km/h, pedal, state)]"""
    v_ = {'k': 1.0, 'c': 1.0, 'a': 1.0, 'drag': 1.0, **(var or {})}; D = DEFAULTS
    g1 = f32(e.rom, RV.GTBL['GR']) * f32(e.rom, RV.GTBL['FD']) * f32(e.rom, RV.GTBL['KC'])
    J = 56.0                                                                # rpm/s per Nm: 0.17 kg m2
    a = D['A'] * v_['a']; loss = lambda R: a * 0.12 + v_['drag'] * (600 + 330 * R / 1000)
    R, v, t, th, lock, out = idle, v0, 0.0, D['IDLE'], False, []
    idl = th_i = throttle_for(loss(idle) / a, idle, v_['k'])          # what holds the idle
    l = loss(idle) / a; h = [th_i] * lag; ld = [l] * (round(td / 0.0005) + 1)
    import random; rnd = random.Random(1)
    while t < secs:
        te = t - 1.0                                                        # a second of idling first
        cl = int(te < switch or (until is not None and te > until))
        u = e.call(rpm=R + rnd.gauss(0, noise), speed=v, pedal=pedal, clutch=cl, brake=int(brake > 0), load=l, fuel=1.0)
        for _ in range(11):
            q = 0.0005
            tf, dth = disturb(t) if disturb else (1.0, 0.0)
            if u <= 0.5: idl += (idle - R) * 0.004 * q * 10                                       # the factory's idle valve: slow
            idl = max(th_i - 1.5, min(th_i + 2.5, idl))
            th += (idl + dth + D['KP'] * u - th) * q / 0.035; h.append(th); x = h[-lag]
            ls = load_ss(x, max(R, 400), v_['k'])
            l += (ls - l) * q / (D['CA'] * v_['c'] * 1000 / max(R, 400))
            ld.append(l); lt = ld[-1 - round(td / 0.0005)]
            cap = 0.0 if te < 0 or (until is not None and te > until) else bite * min(2.0, te / over)
            Te = a * lt * tf - loss(R) - (max(0.0, 600 - R) * 4)                                        # rpm/s; runs rough below 600
            hold_ = grade + brake
            if lock:
                veh = 15.3; acc = (Te / J - hold_) / (1 / J + 1 / veh); Tc = Te / J - acc / J     # one mass
                R = max(0.0, R + acc * q); v = R / g1
                if abs(Tc) > cap: lock = False
            else:
                Tc = cap if R > v * g1 else -cap
                R = max(0.0, R + (Te - Tc * J) * q)
                v = max(0.0, v + (Tc - hold_) * 15.3 / g1 * q)
                if cap > 0 and abs(R - v * g1) < 5: lock = True
            t += q
        out.append((t - 1.0, R, v, u, e.state or 3 * e.stalling))
        if R < 250: break
    return out


def selftest(rom, A, full=False):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save; full = every shift and engine (tests)."""
    IDLT = ram(A)[1]
    fails = []
    def check(what, ok, info=''):
        if not ok: fails.append(f'FAIL  {what} {info}')
    try:
        code, L = assemble(A)
        obd = bool(u32(rom, PREV_DATA))
        check('hooks in place', u32(rom, u32(rom, AT_CS)) == L['SHIFT'] and u32(rom, u32(rom, AT_EN)) == ZERO == u32(rom, u32(rom, AT_TG)) == u32(rom, u32(rom, AT_AS))
              and f32(rom, ZERO) == 0.0 and bytes(rom[CODE:CODE + len(code)]) == code)
        check('the pointers it goes on to', u32(rom, OLD_CS) == RV.CS_CODE and u32(rom, OLD_EN) == RV.TBL['EN'])
        def fresh():
            e = Emu(rom, A)
            for k, v in DEFAULTS.items(): e.f(TBL[k], v)
            return e
        e0 = fresh()
        k = [f32(e0.rom, RV.GTBL['GR'] + 4 * i) * f32(e0.rom, RV.GTBL['FD']) * f32(e0.rom, RV.GTBL['KC']) for i in range(6)]
        top = max(i + 1 for i in range(6) if k[i] > 1.0)                  # 5 or 6 (the file's gearbox)
        ref = AD.LFJ1EE['gears']                                             # the shifts below are LFJ1EE's (5-speed): on another
        sv = lambda gear, v: v * ref[gear - 1] / k[gear - 1]                 # gearbox at the same engine speeds
        cur = [e0]
        def up(gear=3, v=70.0, n=40, dec=0.0, **kw):                         # driving in that gear, clutch up
            for i in range(n):
                s = v + dec * (n - i) * 0.0055
                r = cur[0].call(**{**dict(rpm=s * k[gear - 1], speed=s, pedal=0.0, clutch=0, brake=0, load=0.2, fuel=1.0), **kw})
            return r
        def dn(n=1, v=70.0, dec=0.0, **kw):                                  # clutch down for n calls
            for i in range(n):
                r = cur[0].call(**{**dict(rpm=2000.0, speed=v - dec * i * 0.0055, pedal=0.0, clutch=1, brake=0), **kw})
            return r
        def blip(dec=20.0, gear=4, v=80.0, n=45, **kw):
            up(gear=gear, v=v, dec=dec, brake=1, n=80); return dn(n, v=v, dec=dec, brake=1, **kw)
        e = e0
        # ---- who may start
        for real in (0.0, 2.0, 37.5): check(f'clutch up, pedal {real}: passed on', abs(up(pedal=real) - real) < 1e-4 and e.state == 0)
        up(); check('hold: nothing before the clutch delay', dn(35) == 0.0 and e.state == 0)
        check('hold: on after it, pedal added, cross-check told', dn(6) > 0 and e.state == 1 and e.flag == 1)
        check('  target = 4th gear at that speed', abs(e.rf(S + O['tgt']) - 70.0 * k[3]) < 2, f'{e.rf(S + O["tgt"]):.0f}')
        check('  real pedal larger than it: the real one', abs(dn(1, pedal=2.9, rpm=4500.0) - 2.9) < 1e-4)
        for ped in (3.5, 8.0, 19.0):
            u = [dn(1, pedal=ped, rpm=70.0 * k[3] + d) for d in (-600, -100, 0, 100, 300, 1500)]
            check(f'  on the pedal at {ped:g} % (up to PTR): still holding, never less than the driver\'s pedal', e.state == 1 and min(u) >= ped - 1e-4
                  and max(u[3:]) < ped + 1e-4, str([round(x, 2) for x in u]))
        u = dn(1, pedal=8.0, rpm=70.0 * k[3] - 300)
        check('    under the next gear: at least the driver\'s pedal (the hold may add)', e.state == 1 and u >= 8.0 - 1e-4, f'{u:.2f}')
        check('  accelerator over PTR: over at once', dn(1, pedal=25.0) == 25.0 and e.state == 0)
        check('  and not again in this clutch press', dn(60) == 0.0 and e.state == 0)
        up(); dn(45); check('next press: again', e.state == 1)
        dn(1, brake=1); check('brake ends a hold', e.state == 0); dn(80); check('  and it stays off when the brake is released', e.state == 0)
        check('blip: braking hard', blip() > 0 and e.state == 2)
        v = 80.0 - 20.0 * 44 * 0.0055; check('  target = 3rd gear', abs(e.rf(S + O['tgt']) - v * k[2]) < 3)
        dn(1, v=70.0, brake=0); check('brake released: over', e.state == 0); dn(60, brake=1); check('  one blip per clutch press', e.state == 0)
        blip(dec=4.0); check('braking gently: no blip', e.state == 0)
        e.f(RV.TBL['MINDEC'], 0.0); blip(dec=1.0); check('MinDecel 0: every braked downshift', e.state == 2); e.f(RV.TBL['MINDEC'], 12.0)
        up(v=70.0, dec=20.0, gear=3, n=80); dn(40, v=70.0, dec=20.0); s1 = e.state; dn(8, v=65.0, dec=20.0, brake=1)
        check('a hold that meets the brake can become a blip', s1 == 1 and e.state == 2, f'{s1} {e.state}')
        blip(gear=2, v=40.0); check('2nd gear: no blip to 1st', e.state == 0)
        up(gear=top, v=100.0); dn(60, v=100.0); check(f'top gear ({top}th): no hold', e.state == 0)
        blip(v=12.0, gear=3); check('below MinSpeed: nothing', e.state == 0)
        e.switch(False); blip(); check('autoblip switched off: no blip', e.state == 0); up(); dn(45); check('  the hold still works', e.state == 1)
        e.switch(True); blip(); e.switch(False); dn(1, brake=1); check('switched off during a blip: over', e.state == 0); e.switch(True)
        e.f(RV.TBL['EN'], 0.0); blip(); check('downshift box off: no blip', e.state == 0); e.f(RV.TBL['EN'], 1.0)
        e.f(RV.TBL['UPEN'], 0.0); up(); dn(60); check('upshift box off: no hold', e.state == 0); e.f(RV.TBL['UPEN'], 1.0)
        # ---- limits
        e.f(TBL['PMD'], 150.0); e.f(TBL['K'], 0.02); e.f(RV.TBL['MAXPCT'], 90.0); p = blip(rpm=900.0); check('never over 40 % pedal', abs(p - 40.0) < 0.01, f'{p}'); e.f(RV.TBL['MAXPCT'], 35.0)
        p = blip(rpm=900.0); check('never over MaxPct', abs(p - 35.0) < 0.01, f'{p}'); e.f(TBL['PMD'], DEFAULTS['PMD']); e.f(TBL['K'], DEFAULTS['K'])
        p = blip(rpm=900.0); check('the push at most PMD Nm', 3.0 < p < 20.0, f'{p:.1f}')
        blip(v=170.0, gear=4); check('target capped', e.rf(S + O['tgt']) == 6000.0, f'{e.rf(S + O["tgt"]):.0f}')
        e.f(RV.TBL['MINDEC'], 0.0); up(gear=4, brake=1); dn(36 + 265, rpm=1500.0, brake=1); a = e.state; dn(15, brake=1, rpm=1500.0)
        check('blip: 1.5 s at most', a == 2 and e.state == 0, f'{a} {e.state}'); e.f(RV.TBL['MINDEC'], 12.0)
        up(); dn(36 + 440, rpm=1500.0); a = e.state; dn(30, rpm=1500.0); check('hold: 2.5 s of holding at most', a == 1 and e.state == 0, f'{a} {e.state}')
        if full: up(); dn(700, rpm=4500.0); check('  time above the target does not count', e.state == 1)
        # ---- bad values
        nan = float('nan')
        for what in ('pedal', 'speed'):
            up(); dn(50, **{what: nan}); check(f'{what} unreadable: nothing', e.state == 0)
        for what in ('load', 'rpm', 'fuel'):
            e = cur[0] = fresh(); up(); r = [dn(1, **{what: nan}) for _ in range(120)]
            check(f'{what} unreadable: pedal stays 0-35', all(0 <= x <= 35.01 for x in r), str(r[-1]))
            up(); dn(50); check(f'  {what}: fine again at the next press', e.state == 1 and 0 < e.rf(A['pedal_out']) < 35.01)
        for fill in (0x5A, 0xA5, 0xFF, 0x00, 0x7F):
            e = cur[0] = fresh(); e.ram[S - 0xFFFF0000:S_END - 0xFFFF0000] = bytes([fill]) * (S_END - S)
            r = dn(80); check(f'power-up with {fill:02X} in the memory, clutch down: nothing', r == 0.0 and e.state == 0)
            up(); dn(45); check('  right after a clutch release', e.state == 1 and 0 < e.rf(A['pedal_out']) <= 35.01)
        save = bytes(e.rom[RV.TBL['BRK']:RV.TBL['BRK'] + 4])
        e.rom[RV.TBL['BRK']:RV.TBL['BRK'] + 4] = b'\x00\x00\x00\x00'; up(); dn(60); check('no brake address: nothing', e.state == 0)
        e.rom[RV.TBL['BRK']:RV.TBL['BRK'] + 4] = save
        # ---- anti-stall
        e = cur[0] = fresh(); e.f(RV.TBL['ASEN'], 1.0)
        def idle(n, rpm=1000.0, **kw): return [cur[0].call(**{**dict(rpm=rpm, speed=0.0, pedal=0.0, clutch=1, brake=0, load=0.2, fuel=1.0), **kw}) for _ in range(n)]
        check('anti-stall: not before the engine has run half a second', max(idle(40) + idle(40, rpm=600.0)) == 0.0 and not e.stalling)
        check('  never while cranking', max(idle(300, rpm=220.0) + idle(60, rpm=700.0)) == 0.0)
        check('  idling: nothing', max(idle(300)) == 0.0 and not e.stalling)
        r = idle(30, rpm=700.0, brake=1); check('  standing still on the brake, revs 700 (over AS_STILL), clutch down: nothing', max(r) == 0.0 and not e.stalling, f'{max(r)}')
        r = idle(30, rpm=700.0, clutch=0, brake=1); check('    in neutral with the brake on: nothing', max(r) == 0.0 and not e.stalling, f'{max(r)}')
        r = idle(30, rpm=600.0); check('  revs low (600): pedal added, cross-check told', 0 < r[-1] <= 10.01 and e.stalling and e.flag == 1, f'{r[-1]}')
        check('  real pedal larger than it: the real one', abs(idle(1, rpm=600.0, pedal=25.0)[0] - 25.0) < 1e-4)
        idle(700); check('  revs back: over (the air on its way counts down first)', not e.stalling and e.rf(A['pedal_out']) == 0.0)
        def sink(to, n=180, **kw): return [cur[0].call(**{**dict(rpm=1000.0 - (1000.0 - to) * min(1.0, i / 150), speed=5.0, pedal=0.0, brake=0,
                                                                  load=0.2, fuel=1.0), **kw}) for i in range(n)]
        idle(400); r = sink(760.0, clutch=1, speed=0.0, brake=1); check('  standing on the brake, revs sinking to 760: nothing', max(r) == 0.0, f'{max(r)}')
        idle(400); r = sink(760.0, clutch=1, brake=1); check('  rolling on the brake, revs sinking to 760: caught', max(r) > 1.0, f'{max(r)}')
        idle(400); r = sink(760.0, clutch=0); check('  rolling, clutch up, revs sinking to 760: caught', max(r) > 1.0, f'{max(r)}')
        idle(5, rpm=600.0); hard = idle(1, rpm=600.0, speed=21.0)[0]; check('  over 20 km/h: nothing', hard == 0.0)
        idle(200); a = idle(40, rpm=600.0, load=0.5)[-1]; idle(300); b = idle(40, rpm=600.0, load=0.5, brake=1)[-1]
        check('  brake on: only the rpm part', 0 < b < a, f'{a:.1f} {b:.1f}')
        # the car (21 Dec): standing still, clutch down, the revs dip to ~880 after coming to a stop; a catch at 900 put
        # in 2-10 %, the late air flared it to 1300-2200, the factory pulled it back under 900: a 1.3 s loop
        e = cur[0] = fresh(); e.f(RV.TBL['ASEN'], 1.0); e.f(IDLT, 1000.0); idle(600)
        for cl, br in ((1, 1), (0, 1)):
            r = [cur[0].call(rpm=1000.0 - 130.0 * min(i, 60 - i) / 30, speed=0.0, pedal=0.0, clutch=cl, brake=br, load=0.2, fuel=1.0) for i in range(61)]
            if br: check(f'standing still, a dip to 870 (clutch {"down" if cl else "up"}, brake on): no pedal', max(r) == 0.0, f'{max(r)}')
            cur[0].call(rpm=1000.0, speed=0.0, pedal=0.0, clutch=cl, brake=br, load=0.2, fuel=1.0); idle(600, clutch=cl, brake=br)
        if full:
            e = cur[0] = fresh(); e.f(RV.TBL['ASEN'], 1.0); idle(1500, rpm=780.0)
            check('  an idle of 780: learned, left alone', max(idle(300, rpm=770.0)) == 0.0, f'{e.rf(S + O["idl"]):.0f}')
        e = cur[0] = fresh(); e.f(RV.TBL['ASEN'], 1.0); idle(300); e.f(RV.TBL['ASEN'], 0.0); check('  box off: nothing', max(idle(60, rpm=600.0)) == 0.0)
        # a bite felt standing in neutral, its flare, and the revs falling back with the throttle shut look like a bite
        # again; the flare's top was learned as the idle, so the target climbed every time
        e = cur[0] = fresh(); e.f(RV.TBL['ASEN'], 1.0); e.f(IDLT, 1000.0)
        def ramp(secs, r0, r1, load, clutch=1):
            n = max(1, round(secs / 0.0055))
            return [(cur[0].call(rpm=r0 + (r1 - r0) * (i + 1) / n, speed=0.0, pedal=0.0, clutch=clutch, brake=0, load=load, fuel=1.0),
                     cur[0].stalling, r0 + (r1 - r0) * (i + 1) / n) for i in range(n)]
        ramp(2.5, 1000, 1000, 0.2)
        for c in range(5 if full else 1):
            b_ = ramp(0.2, 1000, 950, 0.34); ramp(0.5, 950, 1950, 0.45); ramp(0.15, 1950, 1950, 0.2)
            d_ = ramp(1.0, 1950, 950, 0.25); ramp(0.6, 950, 1000, 0.2)
            if c == 0: check('standing in neutral, flare 1: the bite caught, nothing while the revs fall back', any(x[1] for x in b_) and not any(x[1] for x in d_),
                             f'{next((round(x[2]) for x in d_ if x[1]), "")}')
            else: check(f'  flare {c + 1}, the same clutch press: no bite felt at all (a flare showed nothing pulls)', not any(x[1] for x in b_ + d_))
        check('  the flares are not learned as the idle', e.rf(S + O['idl']) < 1101 and e.rf(S + O['tgt']) < 1170,
              f'{e.rf(S + O["idl"]):.0f} {e.rf(S + O["tgt"]):.0f}')
        ramp(0.3, 1000, 1000, 0.2, clutch=0); ramp(4.5, 1000, 1000, 0.2)      # (the revs don't answer here: it ends later)
        check('  the clutch up and down again: a bite is felt again', any(x[1] for x in ramp(0.2, 1000, 950, 0.34)))
        ramp(0.5, 950, 1950, 0.45); ramp(0.15, 1950, 1950, 0.2); ramp(2.0, 1950, 1000, 0.25, clutch=0)
        check('    and its flare ends it', not e.stalling and e.rf(A['pedal_out']) == 0.0, f'{e.rf(A["pedal_out"])}')
        if full:
            ramp(2.5, 1000, 1000, 0.2); ramp(1.5, 1000, 1000, 0.2, clutch=0)
            check('  clutch up over a second: a load step is no bite', not any(x[1] for x in ramp(0.3, 1000, 960, 0.34, clutch=0)))
            ramp(10.0, 1500, 1500, 0.25, clutch=0); check('  learned idle at most the factory target + 100', e.rf(S + O['idl']) < 1110, f'{e.rf(S + O["idl"]):.0f}')
            e.f(IDLT, 0.0); ramp(10.0, 1500, 1500, 0.25, clutch=0); check('    1300 when that reads wrong', e.rf(S + O['idl']) < 1310, f'{e.rf(S + O["idl"]):.0f}')
        def low(on, **kw):
            x = fresh(); x.f(RV.TBL['ASEN'], float(on)); x.f(RV.TBL['ASVMAX'], 20.0)
            return min(y[1] for y in pull_away(x, **kw) if y[0] > 0)
        for nm, kw, at in (('pulling away without pedal', dict(bite=60.0, over=0.8), 750),) + \
                (() if not full else (('uphill', dict(bite=60.0, over=0.8, grade=15.0), 700),)) + \
                (() if not full else (('a quick clutch', dict(bite=90.0, over=0.5), 330), ('3 % pedal', dict(bite=70.0, over=0.7, pedal=3.0), 600),
                                      ('a weak engine', dict(bite=60.0, over=0.8, var=dict(k=0.82, c=1.3, a=0.85, drag=1.2)), 600))):
            a, b = low(1, **kw), low(0, **kw) if full else 0; check(f'  {nm}: revs stay over {at}', a > at and a > b + 100, f'{a:.0f} (without {b:.0f})')
        def slow(**kw):
            x = fresh(); x.f(RV.TBL['ASEN'], 1.0); return [y for y in pull_away(x, bite=50.0, over=2.0, noise=3.0, secs=3.2, **kw) if y[0] > 0]
        o = slow(); mid = [y[1] for y in o if 1.0 < y[0] < 2.0 and y[2] < 8]
        check('pulling away on the clutch alone: the revs go up and stay up while it pulls', min(mid) > 930 and max(mid) < 1350
              and o[-1][2] > 8 * ref[0] / k[0],
              f'{min(mid):.0f}..{max(mid):.0f}, {o[-1][2]:.1f} km/h')
        # held at the bite point, the clutch switch still down, the air as late as measured (8.3 rpm/s per
        # rpm and an end on every overshoot ran as a 900-2000 rpm loop): it holds, no drop-outs, then lets go when pressed
        for lag, var, most_ in (((400, dict(a=1.3), 250),) + (((85, None, 250), (500, dict(a=1.5, c=1.5), 600)) if full else ())):
            x = fresh(); x.f(RV.TBL['ASEN'], 1.0)
            o = [y for y in pull_away(x, bite=25.0, over=1.0, grade=400.0, switch=99.0, until=4.0, secs=6.0, lag=lag, var=var, noise=3.0) if y[0] > 0]
            hold = [y[1] for y in o if 2.0 < y[0] < 4.0]; on = [y[4] for y in o if 0.8 < y[0] < 4.0]
            check(f'held at the bite point (air lag {lag / 2:.0f} ms): steady, never off', all(on) and max(hold) - min(hold) < most_ and min(hold) > 860,
                  f'{min(hold):.0f}..{max(hold):.0f}, off {on.count(0)} calls')
            check('  clutch pressed: the pedal comes down, no flare over 2000, no stall', max(y[3] for y in o if 4.3 < y[0] < 4.6) < 4.0 and max(y[1] for y in o) < 2000
                  and min(y[1] for y in o if y[0] > 4.0) > 500, f'{min(y[1] for y in o if y[0] > 4.0):.0f}')
        # the car (23 Dec): held at the bite point with 15-35 Nm, torque 0.10 s behind the measured air: 900 -> 1700-2000 rpm and back,
        # every 1.5 s, the ask 10 % each time (it took its own air for clutch load and pushed until the revs answered)
        for bite_, var, lag in ((25.0, dict(k=1.2), 85),) + (((15.0, None, 85), (25.0, None, 170), (35.0, dict(a=0.85), 85), (35.0, None, 85)) if full else ()):
            x = fresh(); x.f(RV.TBL['ASEN'], 1.0)
            o = [y for y in pull_away(x, bite=bite_ / 2, over=0.4, grade=400.0, switch=99.0, secs=5.5, lag=lag, var=var, noise=3.0, td=0.10) if y[0] > 0]
            hold = [y[1] for y in o if y[0] > 2.0]
            check(f'held at the bite point, {bite_:.0f} Nm, torque 0.1 s late (air lag {lag / 2:.0f} ms, {var or "as measured"}): no hunting',
                  max(hold) - min(hold) < 200 and min(hold) > 1000 and max(y[1] for y in o) < 1450, f'{min(hold):.0f}..{max(hold):.0f}, top {max(y[1] for y in o):.0f}')
        o = slow(brake=8.0); check('  with the brake on they do not', max(y[1] for y in o if y[0] < 2.0) < 1040, f'{max(y[1] for y in o if y[0] < 2.0):.0f}')
        # ---- idle creep in gear (Ford's idle drive): a feed-forward while in gear, clutch up, rolling slowly near idle
        if e.A.get('neutral'):
            e = cur[0] = fresh(); e.f(IDLT, 1000.0)
            def cr(n, **kw): return [cur[0].call(**{**dict(rpm=1000.0, speed=8.0, pedal=0.0, clutch=0, brake=0, load=0.3, fuel=1.0,
                                                           neutral=0, ect=85.0), **kw}) for _ in range(n)]
            ff = DEFAULTS['CFF']
            r = cr(60, neutral=1); check('idle creep: in neutral, nothing', max(r) == 0.0, f'{max(r)}')
            r = cr(30); check('  in gear, clutch up, 8 km/h at idle: fading in', 0 < r[0] < r[-1] < ff, f'{r[0]:.2f} {r[-1]:.2f}')
            r = cr(120); check(f'  then the warm feed-forward ({ff:g} %), cross-check told', abs(r[-1] - ff) < 0.01 and e.flag == 1, f'{r[-1]:.2f}')
            check('  the log shows it as the pedal asked', abs(e.rf(S + O['log']) - ff) < 0.01)
            r = cr(80, rpm=800.0)[-1]; check('  revs 200 under the target idle: CKP more', abs(r - ff - 2 * DEFAULTS['CKP']) < 0.3, f'{r:.2f}')
            r = cr(1, rpm=400.0)[0]; check('  at most CMAX', abs(r - DEFAULTS['CMAX']) < 0.01, f'{r:.2f}')
            cr(100); check('  clutch down: gone at once', cr(1, clutch=1)[0] == 0.0)
            cr(200); check('  neutral: gone at once', cr(1, neutral=1)[0] == 0.0)
            cr(200); r = cr(1, pedal=10.0)[0]; check('  driver on the pedal: the driver\'s', abs(r - 10.0) < 1e-4, f'{r}')
            r = cr(1, pedal=0.5)[0]; check('    and fading out under it', 0 < r < ff, f'{r:.2f}')
            cr(200); r = cr(80, speed=30.0); check('  over CVMAX: fades out', r[0] > 0 and r[-1] == 0.0, f'{r[0]:.2f} {r[-1]:.2f}')
            cr(200); r = cr(80, rpm=1500.0); check('  revs over target + CRPM: fades out', r[-1] == 0.0, f'{r[-1]:.2f}')
            cr(200); r = cr(80, speed=0.0); check('  standing still: fades out', r[-1] == 0.0, f'{r[-1]:.2f}')
            r = cr(300, ect=10.0); check(f'  cold: CFFC ({DEFAULTS["CFFC"]:g} %)', abs(r[-1] - DEFAULTS['CFFC']) < 0.01, f'{r[-1]:.2f}')
            r = cr(300, ect=50.0); check('  half warm: between', abs(r[-1] - (ff + DEFAULTS['CFFC']) / 2) < 0.01, f'{r[-1]:.2f}')
            r = cr(300, ect=nan); check('  coolant unreadable: the warm value', abs(r[-1] - ff) < 0.01, f'{r[-1]:.2f}')
            for what in ('speed', 'rpm', 'pedal'):
                r = cr(300, **{what: nan}); check(f'  {what} unreadable: no more than the feed-forward', all(x != x or 0 <= x <= ff + 1e-3 for x in r)
                                                  and 0 <= e.rf(S + O['log']) <= ff + 1e-3, f'{max(r):.2f}')
            e.f(IDLT, nan); r = cr(300); check('  target idle unreadable: fades out', r[-1] == 0.0); e.f(IDLT, 1000.0)
            for fill in (0x5A, 0xA5, 0xFF, 0x00, 0x7F):
                e.ram[CR - 0xFFFF0000:CR + 4 - 0xFFFF0000] = bytes([fill]) * 4
                r = cr(1, neutral=1)[0]; c_ = cr(1)[0]; check(f'  {fill:02X} in its memory: 0..feed-forward', r == 0.0 and 0 <= c_ <= ff, f'{r} {c_}')
            e.f(TBL['CEN'], 0.0); check('  switched off: nothing', max(cr(200)) == 0.0); e.f(TBL['CEN'], 1.0)
            # pulling away in 1st without pedal, a little uphill: once the anti-stall's part is over (by 3 s) the revs sag
            # under idle with nothing but the factory's slow idle and the anti-stall catches them again; idle creep holds them
            # (on the flat the model car has no rolling load: the creep air speeds it up until target idle + CRPM, then fades)
            def pa(on, **kw):
                x = fresh(); x.f(RV.TBL['ASEN'], 1.0); x.f(TBL['CEN'], on); x.f(IDLT, 1000.0)
                x.inputs(neutral=0)
                return [y for y in pull_away(x, **{**dict(bite=45.0, over=1.0, secs=6.0, grade=8.0, lag=300), **kw}) if y[0] > 0]
            for nm, kw in (('pulling away, uphill a little', {}),) + ((('flat', dict(grade=0.0)), ('a weak engine', dict(var=dict(k=0.82, c=1.3, a=0.85, drag=1.2))))
                                                                    if full else ()):
                a_, b_ = pa(1.0, **kw), pa(0.0, **kw)
                lo = lambda o: min(y[1] for y in o if y[0] > 3.0)
                hi = lambda o: max(y[1] for y in o if y[0] > 3.5)
                late = [bool(y[4]) for y in a_ if y[0] > 3.5]; caught = any(q and not p for p, q in zip(late, late[1:]))      # a new catch
                check(f'  {nm}: idle creep holds the revs, no flare, no anti-stall catch', (lo(a_) > lo(b_) + 50 or lo(b_) > 1000) and lo(a_) > 880 and hi(a_) < 1000.0 + DEFAULTS['CRPM'] + 200
                      and not caught and a_[-1][2] > 3.0, f'low {lo(a_):.0f} (without {lo(b_):.0f}), high {hi(a_):.0f}, caught {caught}, {a_[-1][2]:.1f} km/h')
        # ---- flat-foot upshift: the throttle shut while the revs fall to the next gear, open again before it
        def flat(on=1.0, gear=3, v=80.0, brake=0, late=False, rise=False, secs=1.2):
            x = cur[0] = fresh(); x.f(TBL['FTEN'], on)
            up(gear=gear, v=v, n=60, pedal=0.0 if late else 90.0)
            R, out, nxt = v * k[gear - 1], [], v * k[min(gear, 5)] + DEFAULTS['FTMRG']
            for i in range(round(secs / 0.0055)):
                ped = 0.0 if late and i < 20 else 90.0
                u = x.call(rpm=R, speed=v, pedal=ped, clutch=1, brake=brake, load=0.6, fuel=1.0)
                out.append((i * 0.0055, R, u, x.flag))
                R += (0.0 if rise else -2900.0 if u < 1.0 else -1100.0) * 0.0055
            return out, nxt
        o, nxt = flat()
        shut = [y for y in o if y[2] < 1.0]
        check('flat-foot upshift: the throttle shut at once, cross-check relaxed', o[1][2] < 1.0 and all(y[3] == 1 for y in shut),
              f'{o[1][2]:.1f}')
        back = next((y for y in o if y[0] > shut[0][0] and y[2] > 89.0), None)
        check('  open again before the revs reach the next gear + 150', back is not None and nxt < back[1] < nxt + 600 and back[0] < 0.9,
              f'{back and round(back[1])} (next {nxt:.0f})')
        check('  once per clutch press', all(y[2] > 89.0 for y in o if back and y[0] >= back[0]))
        check('  box off: nothing', min(y[2] for y in flat(0.0)[0]) > 89.0)
        check('  brake on (heel and toe): nothing', min(y[2] for y in flat(brake=1)[0]) > 89.0)
        check('  pedal pressed after the clutch (a blip): nothing', min(y[2] for y in flat(late=True)[0][25:]) > 89.0)
        if full:
            o, _ = flat(rise=True, secs=1.5); t = [y[0] for y in o if y[2] < 1.0]
            check('  shut for at most FTMAX', t and t[-1] < DEFAULTS['FTMAX'] + 0.02, f'{t and t[-1]:.2f}')
            check('  top gear: nothing', min(y[2] for y in flat(gear=6, v=150.0)[0]) > 89.0)
        # ---- rev-match's own part still runs, its old controllers and gesture do not
        e.f(RV.TBL['ASEN'], 0.0); e.f(RV.TBL['TGEN'], 1.0); e.rom[RV.TBL['TWIN']:RV.TBL['TWIN'] + 2] = struct.pack('>H', 364)
        e.switch(True)
        for b in (0, 1, 0, 1, 0, 1, 0, 1, 0): dn(8, v=0.0, brake=b, rpm=800.0)
        sw = struct.unpack_from('>H', e.ram, RV.RAM_SW - 0xFFFF0000)[0]
        e.f(RV.TBL['ASRPM'], 850.0); e.f(RV.TBL['ASGAIN'], 0.03); e.f(RV.TBL['ASMAX'], 10.0)
        check('3 brake taps change nothing', sw == RV.SW_ON and e.rf(A['pedal_out']) == 0.0, f'{sw:#x} {e.rf(A["pedal_out"])}')
        # ---- shifts against the engine model
        wide = (None, dict(k=1.18, c=0.8, a=1.15, drag=0.85), dict(k=0.82, c=1.3, a=0.85, drag=1.2, dl=0.02), dict(tz=0.6), dict(tz=-0.6, a=1.15))
        for n_, var in enumerate(wide if full else wide[:3]):
            for gear, v in ((2, 50.0), (2, 80.0), (3, 70.0), (4, 80.0))[0 if full else n_:4 if full else n_ + 1]:
                for j in (False, True) if full else (n_ == 0,):
                    o = drive(fresh(), gear, sv(gear, v), 2.0, False, var=var, jitter=j)
                    i = next((n for n, x in enumerate(o) if x[1] < 60), None); err = [x[1] for x in o[i:]] if i is not None else [999]
                    late = [x[1] for x in o if x[0] > 1.2]
                    check(f'hold {gear}>{gear + 1} at {v:g}, engine {var}, uneven calls {j}', min(err) > -210 and max(err) < 130 and
                          max(late) - min(late) < 110, f'{min(err):.0f}..{max(err):.0f}')
            for gear, v in ((3, 50.0), (4, 70.0), (5, 90.0))[0 if full else n_:3 if full else n_ + 1]:
                for j in (False, True) if full else (n_ == 0,):
                    o = drive(fresh(), gear, sv(gear, v), 18.0, True, var=var, jitter=j)
                    i = next((n for n, x in enumerate(o) if x[1] > -150), len(o) - 1); err = [x[1] for x in o[i:] if x[3] == 2] or [999]
                    check(f'blip {gear}>{gear - 1} at {v:g}, engine {var}, uneven calls {j}', o[i][0] < 0.9 and max(err) < 240 and min(err) > -230,
                          f'{o[i][0]:.2f} s, {min(err):.0f}..{max(err):.0f}')
        e2 = fresh(); o = drive(e2, 3, sv(3, 70.0), 2.0, False)
        check('a hold that reached its target: the push is PMR from then on (flags 32)', e2.ram[S + 2 - 0xFFFF0000] & 32 and e2.state == 1)
        # ---- log values
        if obd:
            e = fresh(); e.f(RV.TBL['MINDEC'], 0.0)
            for i in range(30): e.call(rpm=70.0 * k[2], speed=70.0, pedal=0.0, clutch=0, brake=1, load=0.2, fuel=1.0)
            for i in range(45): p = e.call(rpm=2600.0, clutch=1, load=0.3, fuel=0.625)
            r = e.request(b'\x01' + bytes(PIDS))
            check('log values', p > 0 and r == bytes([0x41, 0x71, 2, 0x72]) + struct.pack('>H', int(e.rf(S + O['tgt'])))
                  + bytes([0x73, int(2 * p), 0x74, 60, 0x75, 62]), r.hex(' '))
            check('other PIDs go on', e.request(bytes([1, 0x0C, 0x70, 0x76, 0xF1, 0xFE, 0x05])) == b'\x41')
        c = bytearray(rom); remove(c, A)
        check('removal puts every pointer back', not installed(c, A) and u32(c, u32(rom, AT_CS)) == RV.CS_CODE
              and u32(c, u32(rom, AT_EN)) == RV.TBL['EN'] and u32(c, u32(rom, AT_TG)) == RV.TBL['TGEN'] and u32(c, u32(rom, AT_AS)) == RV.TBL['ASEN']
              and bytes(c[RV.CODE:RV.CODE + len(RV.assemble(A))]) == RV.assemble(A))
    except Exception as ex:
        import traceback
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- wiring into the app
LOG = [(0x71, 'Shift control state', 1, 'x', 'num', 0, True),             # 0 idle, 1 upshift hold, 2 downshift blip
       (0x72, 'Shift target RPM', 2, 'x', 'u16', 0, True),
       (0x73, 'Shift pedal asked %', 1, 'x,2,/', 'half', 0, True),
       (0x74, 'Cylinder load %', 1, 'x,2,/', 'half', 0, True),
       (0x75, 'Fuel multiplier', 1, 'x,100,/', 'hundredth', 0, True)]
CAT = 'Rev Match - Shift Controller'
_UNIT = {'OFSU': ('rpm', 25), 'OFSD': ('rpm', 25), 'STRU': ('x', 0.1), 'STRD': ('x', 0.1), 'LEADU': ('s', 0.01), 'LEADD': ('s', 0.01),
         'STOP': ('s', 0.01), 'TU': ('s', 0.1), 'TD': ('s', 0.1), 'A': ('rpm/s per load', 100), 'K': ('load per % throttle', 0.001),
         'TZ': ('% throttle', 0.1), 'L0': ('load', 0.005), 'CA': ('s', 0.01), 'IDLE': ('% throttle', 0.1), 'KP': ('% throttle per % pedal', 0.01), 'ASR': ('rpm', 25), 'ASU': ('rpm', 25), 'ASM': ('% pedal', 1),
         'BITE': ('rpm/s', 50), 'PMU': ('Nm', 1), 'PMD': ('Nm', 1), 'PMR': ('Nm', 1), 'PTR': ('% pedal', 1),
         'FTEN': ('on/off', 1), 'FTPED': ('% pedal', 1), 'FTMRG': ('rpm', 25), 'FTLEAD': ('s', 0.01), 'FTVMIN': ('km/h', 1),
         'FTMAX': ('s', 0.1), 'FTCL': ('% pedal', 0.5),
         'CEN': ('on/off', 1), 'CFF': ('% pedal', 0.1), 'CFFC': ('% pedal', 0.1), 'CKP': ('% pedal per 100 rpm', 0.1), 'CMAX': ('% pedal', 0.5),
         'CVMIN': ('km/h', 0.5), 'CVMAX': ('km/h', 1), 'CRPM': ('rpm', 25), 'CRIN': ('1/s', 0.1), 'CROUT': ('1/s', 0.1), 'CLEAD': ('s', 0.01),
         'CPED': ('% pedal', 0.1)}
_FULL = {'OFSU': 'Upshift RPM above Next Gear', 'OFSD': 'Downshift RPM above Next Gear', 'STRU': 'Upshift Strength', 'STRD': 'Downshift Strength',
         'LEADU': 'Upshift Look Ahead', 'LEADD': 'Downshift Look Ahead', 'STOP': 'Downshift Ease Off Early', 'TU': 'Upshift Time Limit',
         'TD': 'Downshift Time Limit', 'A': 'Engine Model - RPM per Second per Load', 'K': 'Engine Model - Load per Throttle at 1000 RPM',
         'TZ': 'Engine Model - Throttle with No Load', 'L0': 'Engine Model - Load at That Throttle', 'CA': 'Engine Model - Air Delay at 1000 RPM',
         'IDLE': 'Engine Model - Idle Throttle', 'KP': 'Engine Model - Throttle per Pedal', 'ASR': 'Anti-Stall Holds above RPM', 'ASU': 'Pulling Away - RPM Rise',
         'ASM': 'Anti-Stall Maximum Pedal', 'BITE': 'Pulling Away - Extra Load that Means the Clutch Bites',
         'PMU': 'Upshift Most Push', 'PMD': 'Downshift Most Push', 'PMR': 'Most Push after Reaching the Target',
         'PTR': 'Upshift - Hold Stays On under the Driver Pedal up to',
         'FTEN': 'Flat-Foot Upshift - Shut the Throttle (1 = on)', 'FTPED': 'Flat-Foot Upshift - Minimum Pedal',
         'FTMRG': 'Flat-Foot Upshift - Open Again at Next Gear plus', 'FTLEAD': 'Flat-Foot Upshift - Open Again Early by',
         'FTVMIN': 'Flat-Foot Upshift - Minimum Speed', 'FTMAX': 'Flat-Foot Upshift - Shut for at Most', 'FTCL': 'Flat-Foot Upshift - Pedal While Shut',
         'CEN': 'Idle Creep in Gear (1 = on)', 'CFF': 'Idle Creep - Pedal Added Warm (80 C)', 'CFFC': 'Idle Creep - Pedal Added Cold (20 C)',
         'CKP': 'Idle Creep - Pedal per 100 RPM under Target Idle', 'CMAX': 'Idle Creep - Maximum Pedal', 'CVMIN': 'Idle Creep - From Speed',
         'CVMAX': 'Idle Creep - Up to Speed', 'CRPM': 'Idle Creep - Fades above Target Idle plus', 'CRIN': 'Idle Creep - Fade In Rate',
         'CROUT': 'Idle Creep - Fade Out Rate', 'CLEAD': 'Idle Creep - Look Ahead', 'CPED': 'Idle Creep - Driver Pedal under'}
SCALINGS = ''.join(f'<scaling name="shc_{k.lower()}" units="{u}" toexpr="x" frexpr="x" format="%0.{0 if i >= 1 else 2 if i >= 0.01 else 4}f" '
                   f'min="{LIMITS[k][0]:g}" max="{LIMITS[k][1]:g}" inc="{i:g}" storagetype="float" endian="big"/>\n' for k, (u, i) in _UNIT.items())
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="Shift Controller - {n} (custom patch)" '
                 f'address="{TBL[k]:x}" elements="1" scaling="shc_{k.lower()}"/>\n' for k, n in _FULL.items())
REPLACED = ('GAIN', 'DGAIN', 'OFS', 'UPOFS', 'MAXT', 'ASRPM', 'ASGAIN', 'ASMAX', 'TGEN', 'TFON', 'TFOFF', 'TWIN', 'TFBT')
_CORE_ST = None
_HAVE = {'on': False}


def attach_core():
    """wrap core.patch / state / emulate / defs_source, and add the log channels. Attach after patchrm, before livesw.
    st['want']: None = keep what the file has, dict = these settings, False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = read_tables(rom) if installed(rom, A) else None
        remove(rom, A)
        st['had'] = had
        try:
            notes = _patch(rom, A, *a, **kw)
        finally:
            st.pop('had', None)
        want = st['want'] if st['want'] is not None else (had if had else False)
        if want is False and not core.REV_ALONE and revmatch_in(rom, A) and supported(A):
            want = dict(DEFAULTS)
            notes.append('shift controller added: rev-match\'s own blip, hold and anti-stall are withdrawn')
        if want is not False and not revmatch_in(rom, A): want = False
        if want is not False:
            try:
                notes += install(rom, A, {**(had or {}), **want})
            except AssertionError as ex:
                notes.append(f'shift controller not added: {ex}')
        elif had: notes.append('shift controller removed' + (': the old blip, hold and anti-stall are back' if revmatch_in(rom, A) else ''))
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['shiftctl'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['shift controller'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_shiftctl.xml")
        with open(p, encoding='utf-8-sig') as f: base = f.read().rstrip()
        base = '\n'.join(l for l in base.split('\n') if not any(f'address="{RV.TBL[k]:x}"' in l.lower() for k in REPLACED))
        with open(q, 'w', encoding='utf-8') as f: f.write(base + '\n\n<!-- shift controller -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('shiftctl', [CAT])
    if not any(p == 0x71 for p, *_ in core.PATCH_LOG):
        core.PATCH_LOG.extend(LOG)
        for p, _, n, *_r in LOG: core.PATCH_LEN[p] = n
        _dec = core.decode_patch
        core.decode_patch = lambda kind, b: b[0] / 2 if kind == 'half' else b[0] / 100 if kind == 'hundredth' else _dec(kind, b)
    try:
        LG = __import__('logger')
        for p, _, _, _, kind, _, _ in LOG: LG.PATCH_KIND[p] = kind
        _probe, _chans = LG.probe_patch, LG.patch_channels

        def probe_patch(pt):
            res = _probe(pt); _HAVE['on'] = False
            if res[0] is not None:
                try:
                    r = pt.request(bytes([0x01, 0x71]))
                    _HAVE['on'] = bool(r) and r[0] == 0x41 and 0x71 in LG._parse_patch(r)
                except Exception:
                    pass
            return res

        def patch_channels(mask, v2=True):
            return [c for c in _chans(mask, v2) if _HAVE['on'] or c[1] not in PIDS]
        LG.probe_patch, LG.patch_channels = probe_patch, patch_channels
    except Exception:
        pass
    return st


def check_form(d):
    """the settings typed in, as numbers. ValueError with the reason if one is wrong"""
    out = {}
    for k in NAMES:
        lo, hi = LIMITS[k]
        try: v = float(str(d[k]).replace(',', '.'))
        except (KeyError, ValueError): raise ValueError(f'Shift controller: {NAMES[k]} must be a number')
        if not lo <= v <= hi: raise ValueError(f'Shift controller: {NAMES[k]} must be {lo:g} to {hi:g}')
        out[k] = v
    return out


HINT = ('One controller for all three boxes above: next gear up (hold), next gear down (blip), and just under idle '
        '(anti-stall). It replaces rev-match\'s own controllers on this calibration. The 3 brake taps are gone: use the Live switches (Autoblip). '
        'Its push is limited the way Ford limits its hold (most push, less once the revs were at the target). In an upshift it only '
        'ever adds throttle: your own pedal always goes through in full. '
        'Idle creep (Ford\'s idle drive): in gear with the clutch up, rolling slowly with your foot off, it adds a little pedal '
        'so the idle doesn\'t sag and the car creeps smoothly; more when cold, gone at once when the clutch goes down.')


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    st = attach_core()
    if not hasattr(app, 'make_section') or 'revmatch' not in app.sections: return
    app.shc_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in NAMES}
    fr = app.make_section('shiftctl', 'Shift controller settings: upshift hold, autoblip, anti-stall, idle creep', None,
                          parent=app.sections['revmatch'].sub).content
    for i, (k, n) in enumerate(NAMES.items()):
        ttk.Label(fr, text=n).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.shc_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr, text=f'{LIMITS[k][0]:g} to {LIMITS[k][1]:g}', style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=700).grid(row=len(NAMES), column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    tap = next(w for w in app.sections['revmatch'].content.winfo_children()
               if w.winfo_class() == 'TCheckbutton' and str(w.cget('variable')) == str(app.rv_sw))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('shiftctl')
        for k, var in app.shc_vars.items(): var.set(f'{round((v or DEFAULTS)[k], 3):g}')
        ours = not app.A or supported(app.A)                    # another car's file: rev-match's own controller and gesture
        if ours: app.rv_sw.set(False); tap.grid_remove()
        else: tap.grid()

    def save_patched():
        want = False
        if app.rv_on.get() and app.A and supported(app.A):
            try:
                want = check_form({k: var.get() for k, var in app.shc_vars.items()})
            except ValueError as e:
                messagebox.showerror('NC Patcher', str(e)); return
        st['want'] = want
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
