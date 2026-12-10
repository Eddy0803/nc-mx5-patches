"""
Downshift rev-match, upshift hold and anti-stall for LFJ1EE (Mazda MX-5 NC, manual).
Hooks only factory code, so it works on a stock LFJ1EE ROM.

Every call (task lists via the task-list literals, which previously called the factory pedal copy;
LFJ1EE addresses shown, other calibrations use their own from scripts/addrs.py / patches/<cal>/addresses.json):
  fr3 = real pedal [FFFF56C8]
  clutch up:   reload hold timer; detect gear from RPM/speed vs RPM-per-km/h table (+-8%), remember it.
  clutch down and Enable, brake (byte at table address == 1), real pedal <= MaxPedal, speed >= MinSpeed,
  hold timer > 0, remembered gear 2..6 with a non-zero table entry for gear-1:
      target = speed * K[gear-1] + Offset, capped at MaxTargetRPM   (K = gear ratio * final drive * 8.85, see GTBL)
      pct    = Gain*(target - rpm) - DGain*(rpm - prev_rpm), clamped 0 .. min(MaxPct, 40)
      engine-side pedal [FFFF6CA4] = max(real, pct); flag mirror FFFFAC12 = 1; timer--
  otherwise: [FFFF6CA4] = real; FFFFAC12 = real cruise flag [FFFF585E]
  prev_rpm = rpm (always)
Throttle cross-check: literal 0xB61F0 (only user 0xB5FF0) -> FFFFAC12, as in the blip patch.

Calibrations whose pedal copy has a factory override (address set key 'pedal_override', e.g. LF9WEB): the routine first
reads that calibration byte and, if it is not 0, jumps to the untouched factory routine instead (factory behaviour kept).

On/off switch for downshift rev-match (no remap needed), when SwEnable (TGEN) > 0:
  car stopped (< 3 km/h), clutch down, tap the brake 3 times within TapWindow calls -> downshift rev-match toggles.
  Confirmation for FbTime calls (capped at 1100), targets FbOnRPM / FbOffRPM (capped at 4000):
    ConfirmDash (FDASH) 0 = engine (default): hold with the rev-match controller (same as before).
    ConfirmDash 1 + CAN 0x201 TX known: dash only — no throttle; post-pack stub writes rpm*4 into 0x201 TX bytes 0-1
      (tach cue). Soft-fails to the engine path if the TX buffer / packer continuation is not found.
  It stops at once if the clutch comes up or the car moves. The switch starts each ECU power-up at SwDefault (1 = on).
  Upshift hold and anti-stall are not affected. Enable (EN) stays the master switch.

RAM (unused by the factory software): AC10 u16 hold timer, AC12 flag mirror, AC13 gear, AC14 f32 previous RPM,
AC5C u16 switch (0x5AA5 on / 0xA55A off / anything else = not set yet), AC5E u8 brake taps, AC5F u8 brake last call,
AC60 u16 tap window left, AC62 u16 confirmation time left, AC64 u16 clutch-hold delay counter,
AC66 u16 dash cue raw (rpm*4, 0 = none), AC68 f32 previous speed and AC6C f32 smoothed deceleration (km/h/s)
for the downshift-blip gate.
(The switch block was at AC50 before traction control took AC40-AC57. AC10-AC17 and AC5C-AC6F are zero and unused by
stock and romdrop code in RAM dumps; romdrop uses AC08-AC0B, AC18-AC21.)

Clutch hold delay (CDLY, FE378): with the clutch down, downshift rev-match and upshift hold wait until the clutch has
been down for CDLY calls without coming up (0..91 calls, ~0..500 ms, enforced in code; 0 = no delay). Clutch up resets it.
The on/off gesture and its confirmation are not delayed; anti-stall is not affected.
Tables 0xFE300.. (see TBL). Code 0xFE400..
"""
import struct, sys, os, importlib.util

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('sh_asm', os.path.join(here, 'sh_asm.py'))
SA = importlib.util.module_from_spec(spec); spec.loader.exec_module(SA)
spec = importlib.util.spec_from_file_location('addrs', os.path.join(here, 'addrs.py'))
AD = importlib.util.module_from_spec(spec); spec.loader.exec_module(AD)
spec = importlib.util.spec_from_file_location('layout', os.path.join(here, 'layout.py'))
LY = importlib.util.module_from_spec(spec); spec.loader.exec_module(LY)
Asm = SA.Asm


def _load_ri():
    """rotational idle (optional chain peer). Lazy to avoid an import cycle with build_rotidle."""
    try:
        s = importlib.util.spec_from_file_location('build_rotidle', os.path.join(here, 'build_rotidle.py'))
        m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
    except Exception:
        return None

CODE = LY.REVMATCH_CODE
TBL = {'EN': 0xFE300, 'MAXPCT': 0xFE304, 'PMAX': 0xFE308, 'VMIN': 0xFE30C, 'BRK': 0xFE310, 'MAXT': 0xFE316,
       'GAIN': 0xFE318, 'DGAIN': 0xFE31C, 'OFS': 0xFE320, 'MAXRPM': 0xFE324,
       'FDASH': 0xFE328,   # Confirm via dash (1) / engine (0); old per-gear K slot (retired 0.9.55)
       'UPEN': 0xFE340, 'UPOFS': 0xFE344,
       'ASEN': 0xFE350, 'ASRPM': 0xFE354, 'ASGAIN': 0xFE358, 'ASMAX': 0xFE35C, 'ASVMAX': 0xFE360,
       'TGEN': 0xFE364, 'TDEF': 0xFE368, 'TFON': 0xFE36C, 'TFOFF': 0xFE370, 'TWIN': 0xFE374, 'TFBT': 0xFE376,
       'CDLY': 0xFE378, 'MINDEC': 0xFE37C}
DEFAULTS = {'EN': 0.0, 'MAXPCT': 30.0, 'PMAX': 3.0, 'VMIN': 15.0, 'BRK': None, 'MAXT': 270,     # BRK: from the address set
            'GAIN': 0.03, 'DGAIN': 0.3, 'OFS': 100.0, 'MAXRPM': 6000.0,
            'FDASH': 0.0,   # 0 = engine confirmation until car-validated; 1 = tach-only cue
            'UPEN': 0.0, 'UPOFS': 150.0,
            'ASEN': 0.0, 'ASRPM': 850.0, 'ASGAIN': 0.03, 'ASMAX': 10.0, 'ASVMAX': 20.0,
            'TGEN': 0.0, 'TDEF': 1.0, 'TFON': 2000.0, 'TFOFF': 1500.0, 'TWIN': 364, 'TFBT': 545,  # 2 s / 3 s at ~5.5 ms
            'CDLY': 27,                                                                          # ~150 ms
            'MINDEC': 12.0}       # min deceleration (km/h/s) for a downshift blip: sporty braking only; lower it (0 = every braked downshift)
FLOATS = ('EN', 'MAXPCT', 'PMAX', 'VMIN', 'GAIN', 'DGAIN', 'OFS', 'MAXRPM', 'FDASH', 'UPEN', 'UPOFS',
          'ASEN', 'ASRPM', 'ASGAIN', 'ASMAX', 'ASVMAX', 'TGEN', 'TDEF', 'TFON', 'TFOFF', 'MINDEC')
WORDS = ('MAXT', 'TWIN', 'TFBT', 'CDLY')        # u16 (calls)
# Gearing (0.9.55): final drive, gear ratios 1st-6th and the speed constant, at 0xFD000 (free flash, not checksummed).
# Each gear's RPM per km/h is worked out in the ECU as gear ratio * final drive * constant, so a different gearbox or
# diff is just a table edit. Up to 0.9.54 it was one RPM-per-km/h table per gear at 0xFE328 (OLD_K); installing over
# that works the ratios back out of it, so the car behaves exactly as before.
GTBL = {'FD': 0xFD000, 'GR': 0xFD004, 'KC': 0xFD01C}
GTBL_START, GTBL_END = LY.GEARING
GEAR_LIMITS = {'FD': (2.0, 6.0), 'GR': (0.3, 6.0), 'KC': (5.0, 15.0)}   # a gear ratio of 0 = no such gear

# Clutch-slip protection: tables at 0xFD200 (free flash, not checksummed), code at 0xFD240, state RAM at FFFFAC78.
CS_TBL = {'CSEN': 0xFD200, 'CSVMIN': 0xFD204, 'CSRPM': 0xFD208, 'CSTIME': 0xFD20C, 'CSDELAY': 0xFD210, 'CSCUT': 0xFD214}
CS_DEFAULTS = {'CSEN': 0.0, 'CSVMIN': 20.0, 'CSRPM': 300.0, 'CSTIME': 55.0, 'CSDELAY': 90.0, 'CSCUT': 30.0}
CS_LIMITS = {'CSEN': (0.0, 1.0), 'CSVMIN': (5.0, 80.0), 'CSRPM': (100.0, 1500.0), 'CSTIME': (10.0, 255.0),
             'CSDELAY': (0.0, 255.0), 'CSCUT': (0.0, 50.0)}
(CS_START, CS_END), CS_CODE = LY.CLUTCHSLIP, 0xFD240
CS_CAP = 50.0                    # at most 50 % less pedal, whatever the table says
RAM_CS = LY.RAM_CLUTCHSLIP[0]     # +0 u8 clutch-up timer, +1 u8 slip-confirm counter, +2 u8 slipping (1),
                                 # +3 u8 gear when slipping, +4 u16 slip events, +6 u16 last slip RPM
OLD_K = 0xFE328
SW_ON, SW_OFF, TAPS, SW_VMAX, CAP_FB_RPM, CAP_FB_T = 0x5AA5, 0xA55A, 3, 3.0, 4000.0, 1100
CANCUE_CODE, CANCUE_END = LY.CANCUE_CODE, LY.REVMATCH_CANCUE[1]
# Clutch hold delay: the clutch must stay down this many calls (without coming up) before downshift rev-match or upshift
# hold may act. Enforced in code: 0 calls (no delay, the old behaviour) .. 91 calls (~500 ms). NC Patcher's slider keeps
# to the recommended 9..73 calls (~50..400 ms): below that it's effectively no delay (the throttle can open while the
# clutch still bites), above it the blip may start as the clutch comes back up on a quick shift.
CALL_MS, CD_MIN, CD_MAX = 5.5, 0, 91
CD_REC_MIN, CD_REC_MAX = 9, 73
CAP_AS, AS_RUNNING = 20.0, 300.0
CODE_END = LY.REVMATCH[1]
# traction control (build_tc.py) can sit in front of rev-match in the task slot: the task literals then point to TC_CODE
# and TC calls the routine in TC_NEXT (rev-match, or the factory pedal copy). Its tables are at 0xFE380-0xFE3BF.
TC_CODE, TC_NEXT = LY.TC_CODE, LY.TC_NEXT
# Two-path throttle software (address set has pedal_copy2 / task_literals2 / pedal_in2; see addrs.py): the second task
# list's copy routine is replaced by a short entry stub at ENTRY2 that loads pedal_in2 and then runs the same rev-match
# code (same state and timers, so it runs from both task lists at LFJ1EE's rate). With traction control in front, TC's
# second entry (TC_ENTRY2) calls it through TC_NEXT2.
ENTRY2 = LY.REVMATCH_ENTRY  # second-entry stub lives in the free gap after TC's tables (FE3C0-FE3FF), so the main routine gets all of FE400-FE800
TC_ENTRY2, TC_NEXT2 = LY.TC_ENTRY2, LY.TC_NEXT2   # TC's second entry and its second-path chain pointer (in TC's code region, clear of the tables)
TC_NEXT2_LEGACY = LY.TC_NEXT2_LEGACY       # where TC's second-path pointer used to live (it clashed with TC's Kd table); migrate on reinstall
# Anti-stall (runs whenever rev-match is not active): speed <= ASVMAX, rpm > 300 (running, not cranking),
# rpm < ASRPM -> virtual pedal = ASGAIN*(ASRPM - rpm), clamped to min(ASMAX, 20); out = max(real, it).
# Mode while the clutch is down: brake ON  -> downshift: target gear = remembered gear - 1, offset OFS
#                                 brake OFF -> upshift  : target gear = remembered gear + 1, offset UPOFS (needs UPEN > 0)
CAP_PCT, CAP_T, GEAR_TOL = 40.0, 600, 0.08
RAM_STATE = LY.RAM_REVMATCH[0]; RAM_FLAG = RAM_STATE + 2
# AC50-57 is traction control's PID RAM (build_tc.py), so the switch block moved to AC5C-65 to avoid clobbering it.
# AC68-6F holds the deceleration estimate. romdrop uses AC08-0B / AC18-21; none of AC5C-6F is touched by stock or romdrop.
RAM_SW = LY.RAM_REVMATCH_SW[0] # switch + clutch-delay state (AC5C switch, AC5E taps, AC5F last, AC60 window, AC62 conf, AC64 delay)
RAM_CUE = RAM_SW + 0xA        # u16 dash cue raw (rpm*4) while confirmation is in dash mode; 0 = none
RAM_DECV = RAM_SW + 0xC       # f32 previous vehicle speed (for the deceleration estimate)
RAM_DECEL = RAM_SW + 0x10     # f32 smoothed deceleration, km/h/s (exponential moving average)
DECEL_RATE = 182.0           # task calls per second (~5.5 ms); the km/h/s figure is nominal - tune the slider on the car
DECEL_ALPHA = 1.0 / 16       # EMA smoothing (~90 ms time constant)
# every calibration-specific address comes from an address set (scripts/addrs.py; LFJ1EE built in)


def assemble(A=None):
    return _assemble(A)[0]


def dual(A):
    return bool(A.get('pedal_copy2') and A.get('task_literals2') and A.get('pedal_in2'))


def assemble2(A):
    """entry stub for the second task list (two-path software): fr3 = pedal_in2, then the shared rev-match code"""
    code, labels = _assemble(A)
    assert CODE + len(code) <= CODE_END, 'rev-match code too big for its region'
    a = Asm(ENTRY2); W = a.w
    a.labels['AFTERAPP'] = labels['AFTERAPP']
    ovr = A.get('pedal_override')
    if ovr:   # factory pedal override on: run the untouched factory copy instead
        a.lit('movl', 1, 'P_OVR'); W(0x6010); W(0x2008); a.br('bt', 'E2')
        a.lit('movl', 1, 'P_FACT2'); W(0x412B); W(0x0009)
        a.L('E2')
    a.lit('movl', 2, 'P_STATE'); a.lit('movl', 1, 'P_APPIN2'); W(0xF318)   # r2 = &state ; fr3 = path-2 pedal
    a.br('bra', 'AFTERAPP'); W(0x0009)
    P = lambda v: struct.pack('>I', v)
    a.pool([('P_STATE', P(RAM_STATE)), ('P_APPIN2', P(A['pedal_in2']))] + ([('P_OVR', P(ovr)), ('P_FACT2', P(A['pedal_copy2']))] if ovr else []))
    stub = a.assemble()
    assert ENTRY2 + len(stub) <= CODE, 'second-entry stub overflows into the main code'
    return stub


def _assemble(A=None):
    A = A or AD.LFJ1EE
    a = Asm(CODE)
    W = a.w
    ovr = A.get('pedal_override')
    if ovr:   # factory pedal override (calibration byte) enabled -> run the untouched factory routine instead
        a.lit('movl', 1, 'P_OVR'); W(0x6010); W(0x2008); a.br('bt', 'MAIN')   # r0 = byte ; zero -> rev-match
        a.lit('movl', 1, 'P_FACT'); W(0x412B); W(0x0009)                    # jmp @r1 (PR untouched)
        a.L('MAIN')
    a.lit('movl', 2, 'P_STATE')                       # r2 = &state
    a.lit('movl', 1, 'P_APPIN'); W(0xF318)            # fr3 = real pedal
    a.L('AFTERAPP')                                   # (second entry joins here with its own fr3)
    a.lit('movl', 1, 'P_FD'); W(0xF818)               # fr8 = final drive
    a.lit('movl', 1, 'P_KC'); W(0xF018); W(0xF802)    # fr8 *= RPM per km/h at 1:1 -> a gear's RPM per km/h = ratio * fr8
    a.lit('movl', 1, 'P_RPM'); W(0xF418)              # fr4 = rpm
    a.lit('movl', 1, 'P_VSS'); W(0xF518)              # fr5 = speed
    # ---- deceleration estimate (every call): decel_ema += alpha*((prev - speed)*rate - decel_ema); prev = speed
    a.lit('movl', 1, 'P_DECV'); W(0xF018)             # r1 = &prev_speed ; fr0 = prev_speed
    W(0xF051); W(0xF15A)                              # fr0 = prev - speed (+ve decelerating) ; prev_speed = speed
    a.lit('mova', 0, 'C_DRATE'); W(0xF108); W(0xF012) # fr1 = rate ; fr0 *= rate -> instantaneous km/h/s
    a.lit('movl', 1, 'P_DECEL'); W(0xF118); W(0xF011) # r1 = &decel ; fr1 = decel_ema ; fr0 = inst - ema
    a.lit('mova', 0, 'C_DALPHA'); W(0xF208); W(0xF022)  # fr2 = alpha ; fr0 *= alpha
    W(0xF100); W(0xF11A)                              # fr1 = ema + delta ; decel_ema = fr1
    a.lit('movl', 2, 'P_SW')                          # r2 = switch state block for this part
    # ---- on/off switch for downshift rev-match: state word valid? else set it from SwDefault
    W(0x8520); W(0x600D)                              # r0 = switch word (u16)
    a.lit('movl', 1, 'P_SWON'); W(0x3010); a.br('bt', 'SWOK')
    a.lit('movl', 1, 'P_SWOFF'); W(0x3010); a.br('bt', 'SWOK')
    a.lit('movl', 1, 'P_TDEF'); W(0xF018); W(0xF18D); W(0xF015)    # T = SwDefault > 0
    a.lit('movl', 0, 'P_SWOFF'); a.br('bf', 'SWSET'); a.lit('movl', 0, 'P_SWON')
    a.L('SWSET'); W(0x8120)                           # switch word = r0
    a.L('SWOK')
    # gesture: SwEnable > 0, clutch down, stopped, valid brake address
    a.lit('movl', 1, 'P_TGEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'GRST')
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bf', 'GRST')
    a.lit('mova', 0, 'C_SWV'); W(0xF008); W(0xF055); a.br('bf', 'GRST')   # T = 3 > speed
    a.lit('movl', 1, 'P_BRKTBL'); W(0x6112)           # r1 = brake address
    a.lit('movl', 3, 'P_HIMASK'); W(0x6013); W(0x2039); W(0x3030); a.br('bf', 'GRST')
    W(0x6010); W(0x8801); W(0x0029); W(0x6303)        # r3 = (brake byte == 1)
    W(0x8522); W(0x600D); W(0x2008); a.br('bt', 'WDONE')   # tap window running?
    W(0x70FF); W(0x8122); W(0x2008); a.br('bf', 'WDONE')   # window-- ; expired ->
    W(0x8022)                                         #   taps = 0
    a.L('WDONE')
    W(0x8423); W(0x6103); W(0x6033); W(0x8023)        # r1 = brake last call ; last = r3
    W(0x2118); a.br('bf', 'FBCHK')                    # was already pressed -> no new tap
    W(0x2338); a.br('bt', 'FBCHK')                    # not pressed now -> no new tap
    W(0x8422); W(0x2008); a.br('bf', 'TAPN')          # r0 = taps ; first tap starts the window
    a.lit('movl', 1, 'P_TWIN'); W(0x6011); W(0x8122); W(0xE000)
    a.L('TAPN'); W(0x7001); W(0x8022)                 # taps++
    W(0x8800 | TAPS); a.br('bf', 'FBCHK')
    W(0xE000); W(0x8022); W(0x8122)                   # 3 taps: taps = 0, window = 0
    W(0x8520); W(0x600D); a.lit('movl', 1, 'P_SWON'); W(0x3010)      # T = switch on
    a.lit('movl', 0, 'P_SWON'); a.br('bf', 'TGL'); a.lit('movl', 0, 'P_SWOFF')
    a.L('TGL'); W(0x8120)                             # toggle
    a.lit('movl', 1, 'P_TFBT'); W(0x6011)             # r0 = confirmation time (calls)
    a.lit('movl', 1, 'P_CAPFB'); W(0x3016); a.br('bf', 'FBS'); W(0x6013)   # cap
    a.L('FBS'); W(0x8123)
    a.L('FBCHK')                                      # confirmation running?
    W(0x8523); W(0x600D); W(0x2008); a.br('bf', 'FBRUN')   # timer != 0 -> run
    W(0x8125)                                         # timer done: dash cue (AC66) = 0 (r0 is 0)
    a.br('bra', 'SWEND'); W(0x0009)
    a.L('FBRUN')
    W(0x70FF); W(0x8123)                              # time--
    W(0x8520); W(0x600D); a.lit('movl', 1, 'P_SWON'); W(0x3010)
    a.lit('movl', 1, 'P_TFOFF'); a.br('bf', 'FBT'); a.lit('movl', 1, 'P_TFON')
    a.L('FBT'); W(0xF018)                             # fr0 = confirmation target
    a.lit('mova', 0, 'C_FBCAP'); W(0xF108)            # fr1 = 4000
    W(0xF015); a.br('bf', 'FBG'); W(0xF01C)           # cap
    a.L('FBG')
    # dash vs engine: helper at CANCUE sets AC66 and returns r0=1 (dash) / 0 (engine).
    # Keep task PR in r3 across jsr (helper uses r0/r1 and fr1/fr2); this routine later jmp's to clutch-slip which rts.
    W(0x032A)                                         # sts PR,r3
    a.lit('movl', 1, 'P_FBH'); W(0x410B); W(0x0009)  # jsr @r1 (confirm helper)
    W(0x432A)                                         # lds r3,PR
    W(0x2008); a.br('bt', 'FBENG')                    # r0 == 0 -> engine hold
    a.lit('movl', 2, 'P_STATE')
    a.br('bra', 'NOTACT'); W(0x0009)                 # dash: no throttle; post-pack drives the tach
    a.L('FBENG')
    a.br('bra', 'TOK'); a.lit('movl', 2, 'P_STATE')  # engine hold; delay: r2=state
    a.L('GRST'); W(0xE000); W(0x8022); W(0x8122); W(0x8123)   # not stopped with the clutch down: reset
    W(0x8125)                                         # and the dash cue (AC66 = switch block + 0xA)
    a.L('SWEND'); a.lit('movl', 2, 'P_STATE')        # r2 = main state block (AC10) again
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bt', 'CDOWN')
    # ---- clutch up: clutch-hold delay counter = 0, reload hold timer, detect gear
    a.lit('movl', 1, 'P_SW'); W(0xE000); W(0x8114)   # delay counter (AC58) = 0
    a.lit('movl', 1, 'P_MAXT'); W(0x6011); W(0x600D)  # r0 = MaxHold (u16)
    a.lit('movl', 1, 'P_CAPT'); W(0x3016); a.br('bf', 'T1'); W(0x6013)   # if r0 > cap: r0 = cap
    a.L('T1'); W(0x2201)                              # mov.w r0,@r2  timer = r0
    a.lit('mova', 0, 'C_10'); W(0xF008)               # fr0 = 10.0
    W(0xF505); a.br('bf', 'NA1')                      # T = speed > 10 ? (fcmp/gt fr0,fr5)
    W(0xF14C); W(0xF153)                              # fr1 = rpm ; fr1 /= speed  -> ratio
    a.lit('mova', 0, 'C_TOL'); W(0xF708)              # fr7 = 0.08
    a.lit('movl', 1, 'P_GR'); W(0xE301)               # r1 = &ratio[0] ; r3 = 1
    a.L('GLOOP'); W(0xF019); W(0xF082)                # fr0 = K = ratio * fr8 (RPM per km/h in this gear)
    W(0xF68D); W(0xF065); a.br('bf', 'GNEXT')         # fldi0 fr6 ; T = K > 0
    W(0xF21C); W(0xF201); W(0xF25D)                   # fr2 = ratio - K ; fabs fr2
    W(0xF60C); W(0xF672)                              # fr6 = K ; fr6 *= tol
    W(0xF625); a.br('bf', 'GNEXT')                    # T = K*tol > |ratio-K|
    W(0x6033); W(0x8023)                              # gear = r3
    a.br('bra', 'NOTACT'); W(0x0009)
    a.L('GNEXT'); W(0x7301); W(0x6033); W(0x8807); a.br('bf', 'GLOOP')   # r3++ ; until 7
    a.L('NA1'); a.br('bra', 'NOTACT'); W(0x0009)      # (also a trampoline for far 'not active' branches below)
    # ---- clutch down
    a.L('CDOWN')
    # clutch-hold delay: required = clamp(table, CD_MIN, CD_MAX); count calls while down, act only once reached
    a.lit('movl', 1, 'P_CDLY'); W(0x6011); W(0x600D)  # r0 = delay table (u16)
    W(0xE100 | CD_MAX); W(0x3016); a.br('bf', 'D1'); W(0x6013)   # r0 > max -> max
    a.L('D1'); W(0xE100 | CD_MIN); W(0x3106); a.br('bf', 'D2'); W(0x6013)   # min > r0 -> min
    a.L('D2'); W(0x6303)                              # r3 = required
    a.lit('movl', 1, 'P_SW'); W(0x8514); W(0x600D); W(0x3032); a.br('bt', 'DOK')   # r0 = counter (AC58) ; >= required -> go
    W(0x7001); W(0x8114); a.br('bra', 'NA1'); W(0x0009)  # counter++ ; not yet
    a.L('DOK')
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'NA1')   # Enable > 0
    a.lit('movl', 1, 'P_BRKTBL'); W(0x6112)           # r1 = brake address
    a.lit('movl', 3, 'P_HIMASK'); W(0x6013); W(0x2039); W(0x3030); a.br('bf', 'NA1')
    W(0x6010); W(0x8801); a.br('bt', 'BRK')           # brake byte == 1 -> downshift mode
    a.lit('movl', 1, 'P_UPEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'NA1')   # upshift: UpEnable > 0
    W(0xE300); a.br('bra', 'COMMON'); W(0x0009)       # r3 = 0 (upshift)
    a.L('BRK')
    a.lit('movl', 1, 'P_SW'); W(0x6011); W(0x600D); a.lit('movl', 1, 'P_SWON'); W(0x3010); a.br('bf', 'NA1')   # switched off -> no downshift
    W(0xE301)                                         # r3 = 1 (downshift)
    # downshift blip only under enough deceleration (sporty braking); MinDecel <= 0 disables the gate (blip always)
    a.lit('movl', 1, 'P_MINDEC'); W(0xF018)           # fr0 = MinDecel
    W(0xF28D); W(0xF025); a.br('bf', 'COMMON')        # fldi0 fr2 ; T = MinDecel > 0 ; <= 0 -> gate off
    a.lit('movl', 1, 'P_DECEL'); W(0xF118)            # fr1 = decel_ema
    W(0xF015); a.br('bt', 'NA1')                      # T = MinDecel > decel -> below threshold -> no blip
    a.L('COMMON')
    a.lit('movl', 1, 'P_PMAX'); W(0xF018); W(0xF305); a.br('bt', 'NA1')   # real pedal > max -> no
    a.lit('movl', 1, 'P_VMIN'); W(0xF018); W(0xF055); a.br('bt', 'NA1')   # min > speed -> no
    W(0x6021); W(0x600D); W(0x2008); a.br('bt', 'NA1')                    # timer == 0 -> no
    W(0x70FF); W(0x2201)                              # timer--
    W(0x8423); W(0x600C)                              # r0 = remembered gear
    W(0x2338); a.br('bt', 'UPG')                      # tst r3,r3 : upshift?
    W(0xE102); W(0x3013); a.br('bf', 'NOTACT')        # down: gear >= 2
    W(0xE106); W(0x3017); a.br('bt', 'NOTACT')        #       gear <= 6
    W(0x70FE); a.br('bra', 'KIDX'); W(0x0009)         #       index = gear-2 (one gear lower)
    a.L('UPG')
    W(0xE101); W(0x3013); a.br('bf', 'NOTACT')        # up:   gear >= 1
    W(0xE105); W(0x3017); a.br('bt', 'NOTACT')        #       gear <= 5 ; index = gear (one gear higher)
    a.L('KIDX'); W(0x4008)                            # r0 = index*4
    a.lit('movl', 1, 'P_GR'); W(0x310C); W(0xF018); W(0xF082)   # fr0 = K = ratio[index] * fr8
    W(0xF18D); W(0xF015); a.br('bf', 'NOTACT')        # K > 0 (gear exists)
    W(0xF052)                                         # fr0 = speed * K
    W(0x2338); a.br('bt', 'UOFS')                     # upshift -> UpOffset
    a.lit('movl', 1, 'P_OFS'); a.br('bra', 'AOFS'); W(0x0009)
    a.L('UOFS'); a.lit('movl', 1, 'P_UPOFS')
    a.L('AOFS'); W(0xF118); W(0xF010)                 # + offset
    a.lit('movl', 1, 'P_MAXRPM'); W(0xF118); W(0xF015); a.br('bf', 'TOK'); W(0xF01C)  # cap
    a.L('TOK'); W(0xF041)                             # fr0 = target - rpm
    a.lit('movl', 1, 'P_GAIN'); W(0xF118); W(0xF012)  # fr0 *= gain
    W(0xE004); W(0xF126)                              # fr1 = prev rpm  (@(r0,r2), r0=4)
    W(0xF64C); W(0xF611)                              # fr6 = rpm - prev
    a.lit('movl', 1, 'P_DGAIN'); W(0xF118); W(0xF612); W(0xF061)   # fr0 -= dgain*fr6
    a.lit('movl', 1, 'P_MAXPCT'); W(0xF118)           # fr1 = MaxPct
    a.lit('mova', 0, 'C_CAP'); W(0xF608)              # fr6 = 40
    W(0xF165); a.br('bf', 'M1'); W(0xF16C)            # if MaxPct > 40: MaxPct = 40
    a.L('M1'); W(0xF015); a.br('bf', 'M2'); W(0xF01C) # if pct > max: pct = max
    a.L('M2'); W(0xF18D); W(0xF105); a.br('bf', 'M3'); W(0xF08D)   # if 0 > pct: pct = 0
    a.L('M3'); W(0xF035); a.br('bf', 'ACT'); W(0xF30C)             # out = max(real, pct)
    a.L('ACT'); W(0xE301); a.br('bra', 'MIRROR'); W(0x0009)
    # ---- anti-stall (rev-match not active)
    a.L('NOTACT')
    a.lit('movl', 1, 'P_ASEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'NOAS')   # AS enable > 0
    a.lit('movl', 1, 'P_ASVMAX'); W(0xF018); W(0xF505); a.br('bt', 'NOAS')           # speed > max -> no
    a.lit('mova', 0, 'C_RUN'); W(0xF008); W(0xF405); a.br('bf', 'NOAS')              # rpm > 300 (running)
    a.lit('movl', 1, 'P_ASRPM'); W(0xF018); W(0xF041)                                # fr0 = ASRPM - rpm
    W(0xF18D); W(0xF015); a.br('bf', 'NOAS')                                         # dip > 0
    a.lit('movl', 1, 'P_ASGAIN'); W(0xF118); W(0xF012)                               # fr0 *= gain
    a.lit('movl', 1, 'P_ASMAX'); W(0xF118)                                           # fr1 = ASMAX
    a.lit('mova', 0, 'C_ASCAP'); W(0xF608)                                           # fr6 = 20
    W(0xF165); a.br('bf', 'A1'); W(0xF16C)            # ASMAX capped at 20
    a.L('A1'); W(0xF015); a.br('bf', 'A2'); W(0xF01C) # pct capped at ASMAX
    a.L('A2'); W(0xF035); a.br('bf', 'NOAS')          # only if pct > real pedal
    W(0xF30C); W(0xE301); a.br('bra', 'MIRROR'); W(0x0009)   # out = pct ; flag 1
    a.L('NOAS'); a.lit('movl', 1, 'P_CRF'); W(0x6310)              # r3 = real cruise flag
    a.L('MIRROR'); W(0x6033); W(0x8022)               # flag mirror
    W(0xE004); W(0xF247)                              # prev rpm = rpm  (fmov.s fr4,@(r0,r2))
    a.lit('movl', 1, 'P_CSP'); W(0x412B); W(0x0009)   # jmp @r1: clutch-slip protection stores fr3 as the pedal and returns
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    # the pedal-override literals are loaded by the first instructions, so they go first (in mov.l reach of them)
    a.pool(([('P_OVR', P(ovr)), ('P_FACT', P(A['pedal_copy']))] if ovr else []) +
           [('P_STATE', P(RAM_STATE)), ('P_APPIN', P(A['pedal_in'])), ('P_RPM', P(A['rpm'])), ('P_VSS', P(A['speed'])),
            ('P_CLUTCH', P(A['clutch'])), ('P_MAXT', P(TBL['MAXT'])), ('P_CAPT', P(CAP_T)), ('C_10', F(10.0)),
            ('C_TOL', F(GEAR_TOL)), ('P_GR', P(GTBL['GR'])), ('P_FD', P(GTBL['FD'])), ('P_KC', P(GTBL['KC'])), ('P_EN', P(TBL['EN'])), ('P_BRKTBL', P(TBL['BRK'])),
            ('P_HIMASK', P(0xFFFF0000)), ('P_PMAX', P(TBL['PMAX'])), ('P_VMIN', P(TBL['VMIN'])), ('P_OFS', P(TBL['OFS'])),
            ('P_MAXRPM', P(TBL['MAXRPM'])), ('P_GAIN', P(TBL['GAIN'])), ('P_DGAIN', P(TBL['DGAIN'])),
            ('P_MAXPCT', P(TBL['MAXPCT'])), ('C_CAP', F(CAP_PCT)), ('P_CRF', P(A['cruise_flag'])), ('P_CSP', P(CS_CODE)),
            ('P_UPEN', P(TBL['UPEN'])), ('P_UPOFS', P(TBL['UPOFS'])),
            ('P_ASEN', P(TBL['ASEN'])), ('P_ASVMAX', P(TBL['ASVMAX'])), ('C_RUN', F(AS_RUNNING)),
            ('P_ASRPM', P(TBL['ASRPM'])), ('P_ASGAIN', P(TBL['ASGAIN'])), ('P_ASMAX', P(TBL['ASMAX'])),
            ('C_ASCAP', F(CAP_AS)), ('P_SWON', P(SW_ON)), ('P_SWOFF', P(SW_OFF)), ('P_TDEF', P(TBL['TDEF'])),
            ('P_TGEN', P(TBL['TGEN'])), ('C_SWV', F(SW_VMAX)), ('P_TWIN', P(TBL['TWIN'])), ('P_TFBT', P(TBL['TFBT'])),
            ('P_CAPFB', P(CAP_FB_T)), ('P_TFON', P(TBL['TFON'])), ('P_TFOFF', P(TBL['TFOFF'])),
            ('C_FBCAP', F(CAP_FB_RPM)), ('P_FBH', P(CANCUE_CODE)),
            ('P_CDLY', P(TBL['CDLY'])), ('P_SW', P(RAM_SW)),
            ('P_DECV', P(RAM_DECV)), ('P_DECEL', P(RAM_DECEL)), ('P_MINDEC', P(TBL['MINDEC'])),
            ('C_DRATE', F(DECEL_RATE)), ('C_DALPHA', F(DECEL_ALPHA))])
    code = a.assemble()
    assert CODE + len(code) <= CODE_END, hex(CODE + len(code))
    return code, dict(a.labels)


def dashcue_available(A):
    """dash-only on/off confirmation needs the CAN 0x201 TX buffer (cluster tach)"""
    return bool(A.get('can_201_tx'))


# CANCUE region: [confirm helper at CANCUE_CODE][post-pack stub at CANCUE_POST]
CANCUE_POST = CANCUE_CODE + 0x40


def assemble_fb_helper(A):
    """Confirm helper: fr0 = capped target rpm in. Sets AC66 and returns r0=1 if dash cue, else clears AC66 and r0=0."""
    a = Asm(CANCUE_CODE); W = a.w; P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    tx = A['can_201_tx'] if dashcue_available(A) else 0
    a.lit('movl', 1, 'P_FDASH'); W(0xF118); W(0xF28D); W(0xF125); a.br('bf', 'ENG')  # FDASH > 0?
    a.lit('movl', 1, 'P_TX'); W(0x6112); W(0x2118); a.br('bt', 'ENG')               # TX == 0 -> engine
    a.lit('mova', 0, 'C_FOUR'); W(0xF108); W(0xF012)                                # fr0 *= 4
    W(0xF03D); W(0x005A)                                                            # ftrc ; sts -> r0
    a.lit('movl', 1, 'P_CUE'); W(0x2101)                                           # AC66 = raw
    W(0xE001); W(0x000B); W(0x0009)                                                 # r0=1 ; rts ; nop
    a.L('ENG')
    a.lit('movl', 1, 'P_CUE'); W(0xE000); W(0x2101)                                 # AC66 = 0
    W(0x000B); W(0x0009)                                                            # rts ; nop (r0 already 0)
    a.pool([('P_FDASH', P(TBL['FDASH'])), ('P_TX', P(tx)), ('P_CUE', P(RAM_CUE)), ('C_FOUR', F(4.0))])
    code = a.assemble()
    assert CANCUE_CODE + len(code) <= CANCUE_POST, hex(CANCUE_CODE + len(code))
    return code


def assemble_cancue(A, cont):
    """Post-pack stub at CANCUE_POST: if AC66 != 0, write rpm*4 to TX bytes 0-1 (the tach), then jmp factory cont.
    Bytes 2-3 are another value (0x7D00 with the engine off, not RPM) and 4-5 are vehicle speed: both left alone.
    Returns (full_region_bytes_from_CANCUE_CODE, P_CONT pool address)."""
    helper = assemble_fb_helper(A)
    a = Asm(CANCUE_POST); W = a.w; P = lambda v: struct.pack('>I', v)
    a.lit('movl', 1, 'P_CUE'); W(0x6111); W(0x600D)          # r1 = cue raw (u16)
    W(0x2118); a.br('bt', 'FWD')                              # tst r1,r1 ; cue == 0 -> forward only
    a.lit('movl', 2, 'P_TX')                                  # r2 = 0x201 TX buffer
    W(0x2211)                                                 # mov.w r1,@r2  bytes 0-1 (tach)
    a.L('FWD')
    a.lit('movl', 0, 'P_CONT'); W(0x402B); W(0x0009)          # jmp @r0
    a.pool([('P_CUE', P(RAM_CUE)), ('P_TX', P(A.get('can_201_tx') or 0)), ('P_CONT', P(cont))])
    post = a.assemble()
    assert CANCUE_POST + len(post) <= CANCUE_END, hex(CANCUE_POST + len(post))
    region = bytearray(b'\xFF' * (CANCUE_END - CANCUE_CODE))
    region[0:len(helper)] = helper
    region[CANCUE_POST - CANCUE_CODE:CANCUE_POST - CANCUE_CODE + len(post)] = post
    return bytes(region), a.labels['P_CONT']


def factory_cont_ok(v):
    """a plausible factory continuation: in the factory code, below every patch area (not 0, not one of ours)"""
    return 0 < v < 0xFC000


def cancue_hooked(rom):
    """True if the 0x201 packer continuation already points at our post-pack stub."""
    site = AD.find_can_201_pack_continue(rom)
    return bool(site) and site[1] == CANCUE_POST


def install_cancue_hook(rom, A):
    """Write the confirm helper (+ post-pack stub when CAN 0x201 TX/packer are known). Soft-fail: without TX,
    helper still runs (always chooses engine) and the packer is left untouched."""
    found = AD.find_can_201_pack_continue(rom, A.get('can_201_tx')) if dashcue_available(A) else None
    cont = 0
    lit = None
    if found:
        lit, cont = found
        if cont == CANCUE_POST:
            _, cont_at = assemble_cancue(A, 0)
            cont = struct.unpack_from('>I', rom, cont_at)[0]
            # already hooked: never leave the packer pointing at an erased stub - refuse instead
            assert factory_cont_ok(cont), \
                f'CAN 0x201 packer is hooked but the saved factory address 0x{cont:X} is not valid - refusing'
        elif not factory_cont_ok(cont):
            found = None; lit = None; cont = 0
    region, _ = assemble_cancue(A, cont if found else 0)
    # if we can't hook the packer, still write the helper so jsr P_FBH is safe; leave post-pack as FF
    if not found:
        assert not cancue_hooked(rom), 'CAN 0x201 packer points at the dash-cue stub but it cannot be refreshed - refusing'
        helper = assemble_fb_helper(A)
        rom[CANCUE_CODE:CANCUE_END] = b'\xFF' * (CANCUE_END - CANCUE_CODE)
        rom[CANCUE_CODE:CANCUE_CODE + len(helper)] = helper
        return 'CAN 0x201 TX/packer not hooked: on/off confirmation stays engine-rev only'
    rom[CANCUE_CODE:CANCUE_END] = region
    rom[lit:lit + 4] = struct.pack('>I', CANCUE_POST)
    return 'dash on/off confirmation: CAN 0x201 post-pack cue hooked'


def remove_cancue_hook(rom, A=None):
    """Restore the factory packer continuation and clear the CANCUE region. Safe if never hooked. The region is only
    cleared once the packer no longer points into it. -> True if the region was cleared."""
    tx = (A or {}).get('can_201_tx') if A else None
    found = AD.find_can_201_pack_continue(rom, tx)
    if found and found[1] == CANCUE_POST:
        A = dict(A or {})
        if not A.get('can_201_tx'):
            A['can_201_tx'] = tx or AD.find_can_201_tx(rom) or 0
        _, cont_at = assemble_cancue(A, 0)
        factory = struct.unpack_from('>I', rom, cont_at)[0]
        if not factory_cont_ok(factory):
            return False                                # can't restore it: leave the stub in place
        rom[found[0]:found[0] + 4] = struct.pack('>I', factory)
    rom[CANCUE_CODE:CANCUE_END] = b'\xFF' * (CANCUE_END - CANCUE_CODE)
    return True


def assemble_clutchslip(A=None):
    """Clutch-slip protection at CS_CODE, jumped to from rev-match's exit with the outgoing pedal in fr3. It always ends by
    storing fr3 as the engine-side pedal and returning for rev-match. Uses only r0-r3 and fr0-fr6.
    Clutch up, past the delay, a known gear, both rear wheels valid and above CSVMIN: slip = RPM - rear speed * gear ratio
    * final drive * constant. Slip above CSRPM for more than CSTIME calls in a row = slipping: count one event, and cut the
    pedal by CSCUT % (at most 50) until it stops."""
    A = A or AD.LFJ1EE
    a = Asm(CS_CODE); W = a.w
    if not clutchslip_available(A):                  # no wheel speeds: only the exit (rev-match always ends here)
        a.lit('movl', 1, 'P_POUT'); W(0x000B); W(0xF13A)                              # rts ; engine-side pedal = fr3
        a.pool([('P_POUT', struct.pack('>I', A['pedal_out']))])
        return a.assemble()
    n = [0]
    def far(cond, label):                         # bt / bf beyond the short range: the opposite short test over a bra
        n[0] += 1; skip = f'_F{n[0]}'
        a.br('bf' if cond == 'bt' else 'bt', skip); a.br('bra', label); W(0x0009); a.L(skip)
    a.lit('movl', 2, 'P_RAM')                                                         # r2 = state
    a.lit('movl', 1, 'P_CSEN'); W(0xF018); W(0xF18D); W(0xF015); far('bf', 'OFF')    # CSEN > 0 (NaN: off)
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bf', 'UP')              # clutch pressed?
    W(0xE000); W(0x8020); W(0x8021); W(0x8022); a.br('bra', 'STORE'); W(0x0009)       # timer, confirm, slipping = 0
    a.L('UP')
    W(0x8420); W(0x600C); W(0x405A); W(0xF02D)                                        # fr0 = clutch-up timer
    a.lit('movl', 1, 'P_DELAY'); W(0xF118); W(0xF105); a.br('bf', 'TOK')              # CSDELAY > timer?
    W(0x7001); W(0x8020); a.br('bra', 'NOSLIP'); W(0x0009)                            # timer + 1, wait
    a.L('TOK')
    a.lit('movl', 1, 'P_GEAR'); W(0x6010); W(0x600C); W(0x70FF); W(0xE106); W(0x3012); far('bt', 'NOSLIP')   # gear 1-6
    W(0x4008); a.lit('movl', 1, 'P_GR'); W(0x310C); W(0xF418)                         # fr4 = that gear's ratio
    W(0xF18D); W(0xF415); far('bf', 'NOSLIP')                                        # ratio > 0
    a.lit('movl', 1, 'P_WS'); a.lit('movl', 3, 'C_INV')                               # r1 = wheel speeds, r3 = 0xFFFE
    W(0x8512); W(0x600D); W(0x3032); far('bt', 'NOSLIP'); W(0x405A); W(0xF52D)       # rear left valid -> fr5
    W(0x8513); W(0x600D); W(0x3032); far('bt', 'NOSLIP'); W(0x405A); W(0xF02D); W(0xF500)   # + rear right
    a.lit('mova', 0, 'C_20000'); W(0xF008); W(0xF501)                                 # fr5 = RL + RR - 20000
    a.lit('mova', 0, 'C_0005'); W(0xF008); W(0xF502)                                  # * 0.005 = rear axle km/h
    a.lit('movl', 1, 'P_VMIN'); W(0xF118); W(0xF155); far('bt', 'NOSLIP')            # CSVMIN > speed -> not watching
    W(0xF542)                                                                         # fr5 *= gear ratio
    a.lit('movl', 1, 'P_FD'); W(0xF018); W(0xF502)                                    # * final drive
    a.lit('movl', 1, 'P_KC'); W(0xF018); W(0xF502)                                    # * constant = expected RPM
    a.lit('movl', 1, 'P_RPM'); W(0xF618); W(0xF651)                                   # fr6 = slip = RPM - expected
    a.lit('movl', 1, 'P_CSRPM'); W(0xF118); W(0xF615); far('bf', 'NOSLIP')           # slip > CSRPM?
    W(0x8421); W(0x600C); W(0x7001); W(0x6103); W(0x4119); W(0x2118); a.br('bt', 'C1'); W(0xE0FF)   # confirm + 1 (max 255)
    a.L('C1'); W(0x8021)
    W(0x600C); W(0x405A); W(0xF02D)                                                   # fr0 = confirm
    a.lit('movl', 1, 'P_TIME'); W(0xF118); W(0xF015); far('bf', 'STORE')             # confirm > CSTIME? else not yet
    W(0x8422); W(0x2008); a.br('bf', 'ON')                                            # already slipping?
    W(0x8522); W(0x600D); W(0x7001); W(0x6103); W(0x4129); W(0x2118); a.br('bt', 'C2'); W(0xE0FF)   # events + 1 (max 65535)
    a.L('C2'); W(0x8122); W(0xE001); W(0x8022)                                        # slipping = 1
    a.L('ON')
    a.lit('movl', 1, 'P_GEAR'); W(0x6010); W(0x8023)                                  # gear when slipping
    W(0xF63D); W(0x005A); W(0x8123)                                                   # slip RPM (u16)
    a.lit('movl', 1, 'P_CUT'); W(0xF118); a.lit('mova', 0, 'C_CAP'); W(0xF008); W(0xF105); a.br('bf', 'C3'); W(0xF10C)   # max 50
    a.L('C3'); W(0xF08D); W(0xF105); a.br('bf', 'STORE')                              # cut > 0 (NaN: none)
    a.lit('mova', 0, 'C_001'); W(0xF008); W(0xF102); W(0xF09D); W(0xF011); W(0xF302)  # pedal *= 1 - cut / 100
    a.br('bra', 'STORE'); W(0x0009)
    a.L('NOSLIP'); W(0xE000); W(0x8021)                                               # confirm = 0
    a.L('OFF'); W(0xE000); W(0x8022)                                                  # slipping = 0
    a.L('STORE'); a.lit('movl', 1, 'P_POUT'); W(0x000B); W(0xF13A)                    # rts ; engine-side pedal = fr3
    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    a.pool([('P_RAM', P(RAM_CS)), ('P_CSEN', P(CS_TBL['CSEN'])), ('P_CLUTCH', P(A['clutch'])), ('P_DELAY', P(CS_TBL['CSDELAY'])),
            ('P_GEAR', P(RAM_STATE + 3)), ('P_GR', P(GTBL['GR'])), ('P_WS', P(A['wheel_speeds'])), ('C_INV', P(0xFFFE)),
            ('C_20000', F(20000.0)), ('C_0005', F(0.005)), ('P_VMIN', P(CS_TBL['CSVMIN'])), ('P_FD', P(GTBL['FD'])),
            ('P_KC', P(GTBL['KC'])), ('P_RPM', P(A['rpm'])), ('P_CSRPM', P(CS_TBL['CSRPM'])), ('P_TIME', P(CS_TBL['CSTIME'])),
            ('P_CUT', P(CS_TBL['CSCUT'])), ('C_CAP', F(CS_CAP)), ('C_001', F(0.01)), ('P_POUT', P(A['pedal_out']))])
    code = a.assemble()
    assert CS_CODE + len(code) <= CS_END, f'clutch-slip code overflows (0x{CS_CODE + len(code):05X})'
    return code


def clutchslip_available(A):
    """clutch-slip protection compares RPM with the rear wheels' speed: it needs the CAN wheel-speed buffer"""
    return bool(A.get('wheel_speeds'))


def write_clutchslip(rom, vals, A):
    """clutch-slip tables (clamped to CS_LIMITS) and code; the block is erased first. Without the wheel-speed buffer
    only rev-match's exit is written, and no tables (the protection isn't there)."""
    rom[CS_START:CS_END] = b'\xFF' * (CS_END - CS_START)
    for k, adr in (CS_TBL.items() if clutchslip_available(A) else ()):
        lo, hi = CS_LIMITS[k]; rom[adr:adr + 4] = struct.pack('>f', max(lo, min(hi, float(vals[k]))))
    code = assemble_clutchslip(A); rom[CS_CODE:CS_CODE + len(code)] = code


def read_clutchslip(rom):
    return {k: struct.unpack_from('>f', rom, adr)[0] for k, adr in CS_TBL.items()}


def write_tables(rom, vals):
    for k in FLOATS:
        rom[TBL[k]:TBL[k] + 4] = struct.pack('>f', vals[k])
    rom[TBL['BRK']:TBL['BRK'] + 4] = struct.pack('>I', int(vals['BRK']))
    rom[0xFE314:0xFE316] = b'\xFF\xFF'
    for k in WORDS:
        rom[TBL[k]:TBL[k] + 2] = struct.pack('>H', int(vals[k]))
    clamp = lambda k, v: max(GEAR_LIMITS[k][0], min(GEAR_LIMITS[k][1], float(v)))
    rom[GTBL['FD']:GTBL['FD'] + 4] = struct.pack('>f', clamp('FD', vals['FD']))
    rom[GTBL['KC']:GTBL['KC'] + 4] = struct.pack('>f', clamp('KC', vals['KC']))
    gr = (list(vals['GR']) + [0.0] * 6)[:6]
    for i, r in enumerate(gr):                         # 0 (or nonsense) = no such gear
        r = float(r) if r == r and r > 0 else 0.0
        rom[GTBL['GR'] + 4 * i:GTBL['GR'] + 4 * i + 4] = struct.pack('>f', clamp('GR', r) if r else 0.0)


def read_gearing(rom):
    """the gearing tables (final drive, ratios, constant) -> dict, or None if they aren't there (before 0.9.55)"""
    kc = struct.unpack_from('>f', rom, GTBL['KC'])[0]
    if not (kc == kc and GEAR_LIMITS['KC'][0] <= kc <= GEAR_LIMITS['KC'][1]): return None
    return {'FD': struct.unpack_from('>f', rom, GTBL['FD'])[0], 'KC': kc,
            'GR': [struct.unpack_from('>f', rom, GTBL['GR'] + 4 * i)[0] for i in range(6)]}


def gearing_from_k(K, fd, kc=AD.RPM_PER_KMH_FACTOR, factory=()):
    """RPM-per-km/h per gear (the old table / an address set's 'gears') -> ratios for this final drive and constant,
    so ratio * final drive * constant gives the same numbers back. A ratio within 0.2 % of the ECU's own factory ratio
    is shown as that ratio (the old numbers were rounded to 0.1 rpm per km/h); one tuned further keeps its exact value."""
    out = []
    for i, k in enumerate((list(K) + [0.0] * 6)[:6]):
        r = k / (fd * kc) if k == k and k > 0 else 0.0
        f = factory[i] if i < len(factory) else 0.0
        out.append(round(f, 4) if r and f and abs(r - f) <= 0.002 * f else round(r, 4))
    return {'FD': fd, 'KC': kc, 'GR': out}


def factory_gearing(rom):
    """(final drive, ratios) from the ECU's own gear-ratio table, or (4.1, ()) if it isn't found"""
    gb = AD.gearbox(rom)
    return (round(gb['final'], 4), [round(r, 4) for r in gb['ratios']]) if gb else (4.1, ())


def install(rom, table_values=None, keep_common=True, A=None):
    """Install into an LFJ1EE (or ported calibration) ROM, or update an earlier version keeping its table values."""
    assert len(rom) == 0x100000, 'ROM must be 1 MB'
    A = dict(A or AD.for_rom(rom))
    assert AD.is_cal(rom, A), f"not a {A['cal']} ROM"
    AD.assert_not_automatic(rom)
    if A.get('can_201_tx') is None:
        A['can_201_tx'] = AD.find_can_201_tx(rom)       # soft-fail optional; dash cue needs it
    hooks = A['task_literals']
    assert hooks and A.get('pedal_copy') and A.get('crosscheck_lit'), f"rev-match is not available for {A['cal']} (see its PORT_REPORT.md)"
    pc = A['pedal_copy']; pc_orig = bytes.fromhex(A['pedal_copy_orig'])
    # rotational idle air task may sit under TC (chain: TC -> air -> rev-match); follow its NEXT when present
    RI = _load_ri()
    ri_entry = ri_entry2 = None
    if RI and RI.air_available(A):
        _, ri_entry, ri_entry2 = RI.assemble_task(A)
    targets = {struct.unpack_from('>I', rom, lit)[0] for lit in hooks}
    assert len(targets) == 1, 'the task literals point to different places - refusing'
    via_tc = targets == {TC_CODE}             # traction control sits in front: rev-match goes into its NEXT pointer
    cur = struct.unpack_from('>I', rom, TC_NEXT)[0] if via_tc else next(iter(targets))
    via_air = ri_entry is not None and cur == ri_entry
    if via_air:
        cur = struct.unpack_from('>I', rom, RI.TASK_NEXT)[0]
    under = {pc, CODE}
    assert cur in under, f'task literal 0x{hooks[0]:05X} unexpected (0x{cur:08X})'
    assert struct.unpack_from('>I', rom, A['crosscheck_lit'])[0] in (A['cruise_flag'], RAM_FLAG), 'cross-check literal unexpected'
    assert rom[pc:pc + len(pc_orig)] == pc_orig, 'pedal-copy routine differs'
    code = assemble(A)
    two = dual(A)
    if two:                                   # second task list: its own copy routine -> ENTRY2 (or TC's second entry)
        hooks2, pc2 = A['task_literals2'], A['pedal_copy2']
        t2 = {struct.unpack_from('>I', rom, lit)[0] for lit in hooks2}
        assert len(t2) == 1, 'the second task list literals point to different places - refusing'
        t2 = t2.pop()
        assert (t2 == TC_ENTRY2) == via_tc, 'traction control is only in one of the two task lists - refusing'
        cur2 = struct.unpack_from('>I', rom, TC_NEXT2)[0] if via_tc else t2
        if via_tc and ri_entry2 is not None and cur2 == ri_entry2:
            cur2 = struct.unpack_from('>I', rom, RI.TASK_NEXT2)[0]
        if via_tc and cur2 not in (pc2, ENTRY2):      # pre-fix install: TC's second-path pointer was in the old slot
            legacy = struct.unpack_from('>I', rom, TC_NEXT2_LEGACY)[0]
            if legacy in (pc2, ENTRY2): cur2 = legacy
        assert cur2 in (pc2, ENTRY2) and (cur2 == ENTRY2) == (cur == CODE), \
            f'second task literal 0x{hooks2[0]:05X} unexpected (0x{cur2:08X})'
        assert rom[pc2:pc2 + len(bytes.fromhex(A['pedal_copy2_orig']))] == bytes.fromhex(A['pedal_copy2_orig']), 'second pedal-copy routine differs'
        stub = assemble2(A)
    had_rev = cur == CODE
    free = [LY.REVMATCH_TBL, (ENTRY2, CODE_END)] if via_tc else [(LY.REVMATCH_TBL[0], CODE_END)]   # FE380-FE3BF: TC's tables
    assert had_rev or all(b == 0xFF for s, e in free for b in rom[s:e]), 'rev-match area 0xFE300-0xFE7FF is not empty'
    gearing = read_gearing(rom) if had_rev else None
    assert gearing or all(b == 0xFF for b in rom[GTBL_START:GTBL_END]), \
        f'flash 0x{GTBL_START:05X}-0x{GTBL_END - 1:05X} (rev-match gearing) is not empty - another patch is using it'
    vals = dict(DEFAULTS); vals['BRK'] = A['brake']
    fd0, gr0 = factory_gearing(rom)
    vals.update(gearing_from_k(A['gears'], fd0, factory=gr0))         # factory gearing (the address set's numbers)
    if had_rev and keep_common and gearing:            # gearing tables there already: keep them
        vals.update(gearing)
    elif had_rev and keep_common:                      # before 0.9.55: work the ratios back from its RPM-per-km/h table
        vals.update(gearing_from_k([struct.unpack_from('>f', rom, OLD_K + 4 * i)[0] for i in range(6)], fd0, factory=gr0))
    if had_rev and keep_common:    # already rev-match (any version): keep every current table value
        for k in FLOATS:
            v = struct.unpack_from('>f', rom, TBL[k])[0]
            if v != v:             # NaN (0xFFFFFFFF, table not present in older version) -> keep default
                continue
            if k == 'FDASH' and not (0.0 <= v <= 1.0):
                continue           # FE328 used to hold gear K[0]; ignore leftovers
            vals[k] = v
        vals['BRK'] = struct.unpack_from('>I', rom, TBL['BRK'])[0]
        for k in WORDS:
            v = struct.unpack_from('>H', rom, TBL[k])[0]
            if v != 0xFFFF:        # erased (table not present in older version) -> keep default
                vals[k] = v
    assert had_rev or all(b == 0xFF for b in rom[CS_START:CS_END]), \
        f'flash 0x{CS_START:05X}-0x{CS_END - 1:05X} (clutch-slip protection) is not empty - another patch is using it'
    assert had_rev or all(b == 0xFF for b in rom[CANCUE_CODE:CANCUE_END]), \
        f'flash 0x{CANCUE_CODE:05X}-0x{CANCUE_END - 1:05X} (dash RPM cue) is not empty - another patch is using it'
    cs = dict(CS_DEFAULTS)
    if had_rev and keep_common:                        # keep valid clutch-slip settings (NaN: not there yet -> default)
        cs.update({k: v for k, v in read_clutchslip(rom).items() if v == v and CS_LIMITS[k][0] <= v <= CS_LIMITS[k][1]})
    cs.update({k: v for k, v in (table_values or {}).items() if k in CS_TBL})
    vals.update({k: v for k, v in (table_values or {}).items() if k not in CS_TBL})
    rom[LY.REVMATCH_TBL[0]:LY.REVMATCH_TBL[1]] = b'\xFF' * (LY.REVMATCH_TBL[1] - LY.REVMATCH_TBL[0])
    rom[CODE:CODE_END] = b'\xFF' * (CODE_END - CODE)   # remove any older rev-match code
    write_tables(rom, vals)
    rom[CODE:CODE + len(code)] = code
    write_clutchslip(rom, cs, A)
    if two:
        rom[ENTRY2:CODE] = b'\xFF' * (CODE - ENTRY2)   # clear the second-entry gap (free; TC tables end at 0xFE3BF)
        rom[ENTRY2:ENTRY2 + len(stub)] = stub
    if via_air:
        # TC -> air -> us: refresh under the air task, leave TC pointing at air
        rom[RI.TASK_NEXT:RI.TASK_NEXT + 4] = struct.pack('>I', CODE)
        if two: rom[RI.TASK_NEXT2:RI.TASK_NEXT2 + 4] = struct.pack('>I', ENTRY2)
    elif via_tc:
        rom[TC_NEXT:TC_NEXT + 4] = struct.pack('>I', CODE)
        if two: rom[TC_NEXT2:TC_NEXT2 + 4] = struct.pack('>I', ENTRY2)
    else:
        for lit in hooks:
            rom[lit:lit + 4] = struct.pack('>I', CODE)
        for lit in (A['task_literals2'] if two else []):
            rom[lit:lit + 4] = struct.pack('>I', ENTRY2)
    rom[A['crosscheck_lit']:A['crosscheck_lit'] + 4] = struct.pack('>I', RAM_FLAG)
    install_cancue_hook(rom, A)          # soft-fail: without TX/packer, confirmation stays engine-rev
    return had_rev


def build(stock_path, outdir, A=None):
    """Patch file (1 MB, 6-byte calibration ID + XOR delta) from a stock ROM of the calibration."""
    rom = bytearray(open(stock_path, 'rb').read())
    A = A or AD.for_rom(rom)
    assert struct.unpack_from('>I', rom, A['task_literals'][0])[0] == A['pedal_copy'], 'base already has rev-match'
    orig = bytes(rom)
    install(rom, A=A)
    delta = bytearray(a ^ b for a, b in zip(orig, rom)); delta[0:6] = A['cal'].encode()[:6].ljust(6, b' ')
    os.makedirs(outdir, exist_ok=True)
    out = os.path.join(outdir, f"{A['cal'].lower()}_downshift_revmatch.patch")
    open(out, 'wb').write(delta)
    print(f'changed {sum(1 for a, b in zip(orig, rom) if a != b)} bytes; code {len(assemble(A))} bytes')
    return out


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2])

