"""Where every patch lives: its flash, its RAM, and the addresses one patch uses to reach another.

The build_*.py scripts take their addresses from here, so two patches can't disagree about where something is.
The flash is free space the factory software doesn't use or checksum (romdrop ends at about 0xFC843). The RAM is
zero and unused by the factory software and romdrop on LFJ1EE; tools/port.py checks it for every other calibration.

Each area is (start, end), with end exclusive. The checks at the bottom stop any two from overlapping.
"""

# ---------------------------------------------------------------- flash
ROTIDLE_AIR = (0xFC900, 0xFCB00)        # rotational idle: air bump + DSC/TCS gates task
GEARING = (0xFD000, 0xFD020)            # rev-match gearing: final drive, ratios 1st-6th, speed constant
TC_TORQUE = (0xFD0F0, 0xFD200)          # traction control torque-limit prototype: TQEN, then code at 0xFD100
CLUTCHSLIP = (0xFD200, 0xFD400)         # rev-match clutch-slip protection: tables, then code at 0xFD240
REVMATCH_CANCUE = (0xFD800, 0xFD880)    # rev-match on/off dash RPM cue: confirm helper, then post-pack stub for CAN 0x201 TX
IGNCUT = (0xFE000, 0xFE180)             # ignition cut code (DWELL, CUTCHK, RETARD)
IGNCUT_TBL = (0xFE180, 0xFE1B4)         # ignition cut tables, overheat protection and hysteresis
IGNCUT_OH = (0xFE200, 0xFE300)          # ignition cut point routine (overheat cap + hysteresis)
REVMATCH_TBL = (0xFE300, 0xFE380)       # rev-match tables
TC_TBL = (0xFE380, 0xFE3C0)             # traction control tables (the last word is TC_NEXT)
REVMATCH_ENTRY2 = (0xFE3C0, 0xFE400)    # rev-match's second-task-list entry stub
REVMATCH = (0xFE400, 0xFE800)           # rev-match code
TC = (0xFE800, 0xFEA00)                 # traction control code (throttle stage at 0xFE940, second entry at 0xFE9C0)
TC_SPARK = (0xFEA00, 0xFEC00)           # traction control timing hook + scaled intervention
OBDPID = (0xFEC00, 0xFF000)             # OBD live data PIDs
OVERRUN = (0xFF000, 0xFF400)            # overrun burble: tables, then code at 0xFF080
COIL = (0xFF400, 0xFF580)               # shared COP coil hook (ignition cut, TC and rotational idle cuts)
ROTIDLE_TBL = (0xFF580, 0xFF5C0)        # rotational idle tables (also the coil hook's chain pointer and version)

# ---------------------------------------------------------------- RAM
RAM_REVMATCH = (0xFFFFAC10, 0xFFFFAC18)     # hold timer, flag mirror, gear, previous RPM
RAM_TC = (0xFFFFAC40, 0xFFFFAC58)           # TC state, pending coil cuts (AC4E), PID terms
RAM_IGNCUT = (0xFFFFAC58, 0xFFFFAC59)       # ignition cut hysteresis latch
RAM_REVMATCH_SW = (0xFFFFAC5C, 0xFFFFAC70)  # rev-match switch, clutch delay, deceleration estimate
RAM_TC_TORQUE = (0xFFFFAC70, 0xFFFFAC78)    # TC torque-limit prototype
RAM_CLUTCHSLIP = (0xFFFFAC78, 0xFFFFAC80)   # clutch-slip protection
RAM_OVERRUN = (0xFFFFACD0, 0xFFFFACE4)      # overrun burble
RAM_ROTIDLE = (0xFFFFACE8, 0xFFFFACF1)      # rotational idle

# ---------------------------------------------------------------- how the patches reach each other
# Pedal-copy task slot: [TC ->] [rotational idle air ->] rev-match -> the factory pedal copy. Each one calls what was
# there before through its own chain pointer.
TC_CODE = TC[0]                         # TC's entry; it calls what the slot ran before through TC_NEXT
TC_NEXT = TC_TBL[1] - 4                 # 0xFE3BC
TC_ENTRY2 = 0xFE9C0                     # TC's entry for the second task list (two-path calibrations)
TC_NEXT2 = 0xFE9FC                      # ... and its chain pointer
TC_NEXT2_LEGACY = 0xFE3B8               # where TC_NEXT2 lived before it moved out of TC's Kd table slot
REVMATCH_CODE = REVMATCH[0]
REVMATCH_ENTRY = REVMATCH_ENTRY2[0]     # rev-match's second-task-list entry
CANCUE_CODE = REVMATCH_CANCUE[0]        # post-pack stub entry (packer tail-jmp points here when dash cue is available)

# Spark-advance hook: [TC's timing hook ->] the ignition cut's RETARD -> the factory spark term.
TC_SPARK_CODE = TC_SPARK[0]
RETARD_AT = 0xFE0AE                     # fixed: traction control from 0.9.65 and earlier calls RETARD here

# Coil-charge call: the shared coil hook decides per firing in priority order (ignition-cut latch + Enable, then TC
# pending cuts with same-cyl deferral, then rotational-idle pattern with Target hysteresis), then calls the factory
# coil routine.
COIL_CODE = COIL[0]
COIL_NEXT = 0xFF5A8                     # chain pointer (also the v2 dwell chain's)

# Flags one patch reads from another
IGNCUT_EN = IGNCUT_TBL[0]               # ignition cut Enable
IGNCUT_LATCH = RAM_IGNCUT[0]            # 1 while the ignition cut is cutting
TC_EN = TC_TBL[0]                       # traction control Enable
TC_RAM_ACT = RAM_TC[0] + 11             # 0xFFFFAC4B: TC is cutting spark
TC_PEND = RAM_TC[0] + 14                # 0xFFFFAC4E: TC's pending per-cylinder coil cuts

# ---------------------------------------------------------------- checks
FLASH = {k: v for k, v in globals().items() if isinstance(v, tuple) and not k.startswith('RAM_')}
RAM = {k: v for k, v in globals().items() if isinstance(v, tuple) and k.startswith('RAM_')}


def _no_overlap(areas):
    s = sorted(areas.items(), key=lambda kv: kv[1])
    for (n1, (a1, e1)), (n2, (a2, e2)) in zip(s, s[1:]):
        assert a1 < e1 <= a2, f'layout: {n1} 0x{a1:X}-0x{e1:X} overlaps {n2} 0x{a2:X}-0x{e2:X}'


_no_overlap(FLASH)
_no_overlap(RAM)
assert TC[0] <= TC_ENTRY2 < TC_NEXT2 < TC[1] and IGNCUT[0] <= RETARD_AT < IGNCUT[1]
assert ROTIDLE_TBL[0] <= COIL_NEXT < ROTIDLE_TBL[1] and RAM_TC[0] <= TC_PEND < RAM_TC[1]
