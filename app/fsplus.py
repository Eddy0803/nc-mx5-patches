"""Flat-shift extras (LFJ1EE, and every calibration ported for the Ford-derived extras), on top of the ignition cut. Not yet tested on a car.

1) DSG brap: the first N firings after a flat shift starts (clutch in, moving, full pedal) fire normally (no cut) with
   heavy extra spark retard, so they burn late in the exhaust: one fat "brap" per clutch press, like a DSG upshift.
   Then the normal flat-shift cut takes over. Safety: once per clutch press (a pedal dip and back with the clutch
   still in doesn't re-trigger it), only above the Brap minimum RPM, only if the flat shift starts within
   CLUTCH_FRESH firings of the clutch going in, and it ends at once if RPM reaches the normal limit (RPM Fuel Cut +
   the ignition cut's Offset), because during a brap firing the cut chain (and its limiter cut) is skipped.
2) Smart flat shift: instead of the fixed Flat Shift RPM, the cut point is the RPM the NEXT gear will need at the
   current road speed: speed * (ratio[gear+1] * final drive * constant) + offset, using rev-match's gearing table at
   0xFD000 (the same one rev-match uses). The gear is worked out while the clutch is up (RPM / speed against each
   gear, +-8%; below 5 km/h: none) and latched when the flat shift starts. No gear, top gear, no gearing table, or the
   clutch already in for more than CLUTCH_FRESH firings (the gear may have changed) -> the Flat Shift RPM table.

(A third part, the launch crackle, is withdrawn: launch pops, lcpop.py, took its place. A save takes it out of a file.)

Needs: a calibration ported for the Ford-derived extras (tools/port.py), the ignition cut, and the cut method "Per-firing dwell" (cutchain.py), which runs this chain once per firing.

How it hooks in (all reversible, restored on removal):
  - coil literal 0x1A7C0 (-> 0xFF400, the coil hook) now -> BRAPCOIL: every firing it updates the state below, then
    passes this firing straight to the factory scheduler while the brap is running (no cut), else on to 0xFF400.
  - the ignition cut's pool literal for the Flat Shift RPM (0xFE190, used by its cut check) -> RAM FSTGT, which
    BRAPCOIL keeps equal to the smart target (or the table value). The Flat Shift RPM is read from wherever that literal
    pointed before: the table, or the dash buttons' RAM copy when a dash button is mapped to flat shift (so the button
    still switches flat shift on and off). Removal puts the literal back to the same place.
  - spark literal (-> RETARD 0xFE0AE, or TC's timing hook 0xFEA00) -> BRAPRET: calls what was there, then adds the
    extra brap retard while the brap is running. Total retard is at most 15 (ignition cut) + 30 (brap) = 45 deg.

Flash 0xFD400-0xFD7FF (tables 0xFD400, previous spark target 0xFD43C, code 0xFD440, its literal pool 0xFD6E0).
RAM FFFFAC90-AC99, unused by stock, romdrop and the other patches.
"""
import os, struct

import core as _core
REPO = _core.BASE           # the repo, or the unpacked exe (scripts/ and tests/ are bundled there)


_load = _core._load          # scripts/, tools/ and tests/ modules by file: one shared copy of each


SA = _load('scripts/sh_asm.py', 'sh_asm')
AD = _load('scripts/addrs.py', 'addrs')
IG = _load('scripts/build_igncut.py', 'build_igncut')
RI = _load('scripts/build_rotidle.py', 'build_rotidle')
RV = _load('scripts/build_revmatch.py', 'build_revmatch')
LY = _load('scripts/layout.py', 'layout')

AREA, AREA_END = 0xFD400, 0xFD800
TBL = {'BEN': 0xFD400, 'BLEN': 0xFD404, 'BRET': 0xFD408, 'SMEN': 0xFD40C, 'SMOFS': 0xFD410, 'SMMIN': 0xFD414,
       'BMIN': 0xFD418}             # all f32
OLD_LC = (0xFD41C, 0xFD42C)         # the withdrawn launch crackle's settings (Enable first): erased at a save
PREV_SLOT = 0xFD43C
CODE = 0xFD440
POOL = 0xFD6E0                      # pinned: other patches point at literals in this pool (cut chain FACT_LITS, launch pops, flames' hook)
DEFAULTS = {'BEN': 0.0, 'BLEN': 20.0, 'BRET': 25.0, 'SMEN': 0.0, 'SMOFS': 100.0, 'SMMIN': 2500.0, 'BMIN': 3000.0}
LIMITS = {'BEN': (0.0, 1.0), 'BLEN': (4.0, 40.0), 'BRET': (0.0, 30.0), 'SMEN': (0.0, 1.0),
          'SMOFS': (-500.0, 1000.0), 'SMMIN': (1500.0, 6000.0), 'BMIN': (2000.0, 7000.0)}
NAMES = {'BLEN': 'Brap length (firings)', 'BRET': 'Brap extra retard (deg)', 'SMOFS': 'Next-gear RPM offset',
         'SMMIN': 'Smart target never below (rpm)', 'BMIN': 'Brap only above (rpm)'}
BLEN_CAP, BRET_CAP, TGT_CAP, GEAR_TOL = 40, 30.0, 7500.0, 0.08
CLUTCH_FRESH = 100        # a flat shift must start within this many firings of the clutch going in (about 0.4 s at
                          # 7000 rpm, 1 s at 3000), else the remembered gear may be stale: table target and no brap
RAM = 0xFFFFAC90          # +0 f32 FSTGT, +4 u8 gear (clutch up), +5 u8 flat shift last firing, +6 u8 brap firings left,
                          # +7 u8 gear latched when the flat shift started, +8 u8 firings since the clutch went in,
                          # +9 u8 brap armed (set with the clutch up, cleared by the first flat shift of a press)
FS_TBL = IG.TBL['FS']
# Dash buttons: one mapped to flat shift points the ignition cut's Flat Shift RPM pointer at a RAM copy the dash task
# keeps (flashed value, or 0 = off). We read Flat Shift RPM and Enable through the pointers as they were before we
# took them over, and put them back the same way, so the dash buttons still switch flat shift and the ignition cut.
EN_TBL = IG.TBL['EN']
def _dash_mirrors():
    if not os.path.exists(os.path.join(REPO, 'scripts', 'build_dash.py')): return {}
    DB = _load('scripts/build_dash.py', 'build_dash')
    return {v[1]: DB.mirror(f) for f, v in DB.FEATURES.items() if v[1] in (FS_TBL, EN_TBL, LA_TBL)}
LA_TBL = IG.TBL['LAUNCH']
_DM = _dash_mirrors()
DASH_FS, DASH_EN, DASH_LA = _DM.get(FS_TBL), _DM.get(EN_TBL), _DM.get(LA_TBL)
FS_SOURCES = tuple(v for v in (FS_TBL, DASH_FS) if v)    # where the ignition cut may read the Flat Shift RPM from
EN_SOURCES = tuple(v for v in (EN_TBL, DASH_EN) if v)    # ... and its Enable
assert not any(a < AREA_END and AREA < e for a, e in LY.FLASH.values()), 'flat-shift extras flash overlaps a public patch'
assert not any(a < RAM + 10 and RAM < e for a, e in LY.RAM.values()), 'flat-shift extras RAM overlaps a public patch'


def supported(A):
    return bool(A) and AD.ford_ok(A) and IG.coil_available(A)       # LFJ1EE and every calibration ported for them


def assemble(A, fs_src=FS_TBL, en_src=EN_TBL):
    """fs_src / en_src: where the Flat Shift RPM and the ignition cut's Enable are read from (the tables, or the dash
    buttons' RAM copies)"""
    a = SA.Asm(CODE); W = a.w
    # ================= BRAPCOIL: r4 = cylinder (kept). Free: r0-r3, r5-r7, fr0-fr8, FPUL (caller-saved, the factory
    # caller keeps nothing in them across this call). Ends by jumping to the factory scheduler or the public coil hook.
    a.L('BRAPCOIL')
    W(0xE700)                                                                   # r7 = 0 (flat shift now?)
    a.lit('movl', 1, 'P_EN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'NOFS')        # Enable > 0
    a.lit('movl', 1, 'P_FS'); W(0xF218); W(0xF215); a.br('bf', 'NOFS')                     # Flat Shift RPM > 0
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bf', 'NOFS')                 # clutch pressed
    a.lit('movl', 1, 'P_VSS'); W(0xF318); a.lit('movl', 1, 'P_VSPLIT'); W(0xF018)
    W(0xF035); a.br('bt', 'NOFS')                                                          # split > speed -> not moving
    a.lit('movl', 1, 'P_APP'); W(0xF018); a.lit('movl', 1, 'P_FSAPP'); W(0xF418)
    W(0xF405); a.br('bt', 'NOFS')                                                          # pedal below min
    W(0xE701)                                                                              # r7 = 1
    a.L('NOFS')
    a.lit('movl', 6, 'P_RAM')
    # ---- clutch up: clutch-in counter 0, brap armed, gear while moving (>= 5 km/h, else none)
    a.lit('movl', 1, 'P_CLUTCH'); W(0x6010); W(0x8801); a.br('bt', 'CLIN')
    W(0xE000); W(0x8068); W(0xE001); W(0x8069)                                             # counter 0, armed 1
    W(0xE500)                                                                              # r5 = gear 0 (none)
    a.lit('movl', 1, 'P_VSS'); W(0xF318); a.lit('mova', 0, 'C_5'); W(0xF008)
    W(0xF035); a.br('bt', 'GSTORE')                                                        # 5 > speed: none
    a.lit('movl', 1, 'P_RPM'); W(0xF518); W(0xF533)                                        # fr5 = rpm / speed
    a.lit('movl', 1, 'P_FD'); W(0xF618); a.lit('movl', 1, 'P_KC'); W(0xF018); W(0xF602)    # fr6 = FD * KC
    a.lit('movl', 2, 'P_GR'); W(0xE301); W(0xE500)                                         # r2 = &GR[0], r3 = 1, r5 = 0
    a.L('GLOOP')
    W(0xF729); W(0xF762)                                                                   # fr7 = GR[g] * FD * KC
    W(0xF08D); W(0xF705); a.br('bf', 'GNEXT')                                              # K > 0
    W(0xF85C); W(0xF871); W(0xF85D)                                                        # fr8 = |ratio - K|
    a.lit('mova', 0, 'C_TOL'); W(0xF008); W(0xF072)                                        # fr0 = 0.08 K
    W(0xF085); a.br('bf', 'GNEXT')                                                         # within -> gear g
    W(0x6533)
    a.L('GNEXT')
    W(0x7301); W(0x6033); W(0x8807); a.br('bf', 'GLOOP')                                   # g = 1..6
    a.L('GSTORE')
    W(0x6053); W(0x8064)                                                                   # gear (0 = none) -> +4
    a.br('bra', 'NODET'); W(0x0009)
    a.L('CLIN')
    W(0x8468); W(0x7001); W(0xC8FF); a.br('bt', 'NODET'); W(0x8068)                        # clutch-in firings + 1 (stops at 255)
    a.L('NODET')
    # ---- flat-shift edge: latch the gear, start the brap
    W(0x8465)                                                                              # r0 = last flat shift
    W(0x2778); a.br('bt', 'FSOFF')                                                         # not flat shifting
    W(0x600C); W(0x2008); a.br('bf', 'TGT')                                                # already on: keep
    W(0xE001); W(0x8065)                                                                   # flat shift last = 1
    W(0xE500)                                                                              # r5 = brap firings 0
    W(0x8469); W(0x600C); W(0x2008); a.br('bt', 'SETLEFT')     # not armed: this clutch press already had one (keep gear)
    W(0xE000); W(0x8069)                                                                   # disarm until the clutch is up
    W(0x8468); W(0x600C); W(0xE100 | CLUTCH_FRESH); W(0x3016)  # T = clutch in for more than CLUTCH_FRESH firings
    W(0xE000); a.br('bt', 'LATCH'); W(0x8464)                  # stale: gear 0 (-> table)
    a.L('LATCH'); W(0x8067); a.br('bt', 'SETLEFT')             # latched gear; stale: no brap either
    a.lit('movl', 1, 'P_BEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'SETLEFT')      # Brap Enable > 0
    a.lit('movl', 1, 'P_RPM'); W(0xF018); a.lit('movl', 1, 'P_BMIN'); W(0xF118)
    W(0xF015); a.br('bf', 'SETLEFT')                                                       # rpm > Brap min (NaN: no)
    a.lit('movl', 1, 'P_BLEN'); W(0xF018); W(0xF03D); W(0x055A)                            # r5 = int(length)
    W(0xE001); W(0x3503); a.br('bt', 'C1'); W(0x0009); W(0xE501)                           # at least 1
    a.L('C1'); W(0xE000 | BLEN_CAP); W(0x3507); a.br('bf', 'SETLEFT'); W(0x0009); W(0xE500 | BLEN_CAP)   # at most 40
    a.L('SETLEFT')
    W(0x6053); W(0x8066)                                                                   # brap firings left
    a.br('bra', 'TGT'); W(0x0009)
    a.L('FSOFF')
    W(0xE000); W(0x8065); W(0x8066)                                                        # last = 0, brap = 0
    # ---- FSTGT: the Flat Shift RPM table, or while flat shifting with Smart on: next gear's RPM
    a.L('TGT')
    a.lit('movl', 1, 'P_FS'); W(0xF218)                                                    # fr2 = table
    W(0x2778); a.br('bt', 'STORE')
    a.lit('movl', 1, 'P_SMEN'); W(0xF018); W(0xF18D); W(0xF015); a.br('bf', 'STORE')
    W(0x8467); W(0x600C); W(0x8800); a.br('bt', 'STORE')                                   # latched gear 0 -> table
    W(0xE106); W(0x3012); a.br('bt', 'STORE')                                              # 6th or more -> table
    W(0x4008); a.lit('movl', 1, 'P_GR'); W(0xF716)                                         # fr7 = GR[gear] (next gear)
    W(0xF08D); W(0xF705); a.br('bf', 'STORE')                                              # no next gear -> table
    a.lit('movl', 1, 'P_FD'); W(0xF018); W(0xF702); a.lit('movl', 1, 'P_KC'); W(0xF018); W(0xF702)
    a.lit('movl', 1, 'P_VSS'); W(0xF018); W(0xF702)                                        # fr7 = speed * K(next)
    a.lit('movl', 1, 'P_SMOFS'); W(0xF018)
    a.lit('mova', 0, 'C_OFSLO'); W(0xF308); W(0xF035); a.br('bf', 'NOOFS')                 # offset valid (> -1000)
    W(0xF700)
    a.L('NOOFS')
    a.lit('movl', 1, 'P_SMMIN'); W(0xF018); W(0xF075); a.br('bf', 'MINOK'); W(0x0009); W(0xF70C)   # >= Smart min
    a.L('MINOK')
    a.lit('mova', 0, 'C_LO'); W(0xF008); W(0xF075); a.br('bf', 'LOOK'); W(0x0009); W(0xF70C)        # >= 1500 always
    a.L('LOOK')
    a.lit('mova', 0, 'C_HI'); W(0xF008); W(0xF705); a.br('bf', 'HIOK'); W(0x0009); W(0xF70C)        # <= 7500
    a.L('HIOK')
    a.lit('mova', 0, 'C_LO'); W(0xF008); W(0xF705); a.br('bf', 'STORE')                   # NaN -> table
    W(0xF27C)
    a.L('STORE')
    W(0xF62A)                                                                              # FSTGT = fr2
    # ---- this firing: brap -> straight to the factory scheduler (no cut); else the public coil hook
    W(0x8466); W(0x600C); W(0x2008); a.br('bt', 'TORI')
    a.lit('movl', 1, 'P_RPM'); W(0xF018); a.lit('movl', 1, 'P_FCUT'); W(0xF118)
    a.lit('movl', 1, 'P_OFS'); W(0xF218); W(0xF120)                                        # fr1 = fuel cut + offset
    W(0xF105); a.br('bf', 'ENDBRAP')                                       # at/above the normal limit (or NaN): end it
    W(0x70FF); W(0x8066)
    a.lit('movl', 0, 'P_FACT'); W(0x402B); W(0x0009)
    a.L('ENDBRAP'); W(0xE000); W(0x8066)                                   # brap over, this firing takes the cut path
    a.L('TORI')
    a.lit('movl', 0, 'P_RICOIL'); W(0x402B); W(0x0009)                    # the public coil hook (r4 = cylinder, kept)

    # ================= BRAPRET: in front of the public spark hook. Same contract as RETARD (r0, r1, fr0, fr3, fr5; fr1 out)
    a.L('BRAPRET')
    W(0x4F22); a.lit('movl', 1, 'P_PREV'); W(0x6012); W(0x400B); W(0x0009); W(0x4F26)
    a.lit('movl', 1, 'P_RAM'); W(0x8416); W(0x600C); W(0x2008); a.br('bt', 'RDONE')        # brap running?
    a.lit('movl', 1, 'P_BEN'); W(0xF018); W(0xF38D); W(0xF035); a.br('bf', 'RDONE')
    a.lit('movl', 1, 'P_BRET'); W(0xF018); W(0xF035); a.br('bf', 'RDONE')                  # > 0 (NaN -> none)
    a.lit('mova', 0, 'C_CAP'); W(0xF308); W(0xF035); a.br('bf', 'ROK'); W(0x0009); W(0xF03C)   # cap 30
    a.L('ROK'); W(0xF100)                                                   # fr1 += retard (the term is a retard)
    a.L('RDONE'); W(0x000B); W(0x0009)
    for _ in range((POOL - CODE) // 2 - sum(1 for it in a.items if it[0] != 'label')): W(0xFFFF)   # (never run: pads up to POOL)

    P = lambda v: struct.pack('>I', v); F = lambda v: struct.pack('>f', v)
    G = RV.GTBL
    a.pool([('P_EN', P(en_src)), ('P_FS', P(fs_src)), ('P_CLUTCH', P(A['clutch'])), ('P_VSS', P(A['speed'])),
            ('P_VSPLIT', P(IG.TBL['VSPLIT'])), ('P_APP', P(A.get('igncut_pedal') or A['pedal_in'])),
            ('P_FSAPP', P(IG.TBL['FSAPP'])), ('P_RAM', P(RAM)), ('P_RPM', P(A['rpm'])), ('P_FD', P(G['FD'])),
            ('P_KC', P(G['KC'])), ('P_GR', P(G['GR'])), ('P_BEN', P(TBL['BEN'])), ('P_BLEN', P(TBL['BLEN'])),
            ('P_SMEN', P(TBL['SMEN'])), ('P_SMOFS', P(TBL['SMOFS'])), ('P_SMMIN', P(TBL['SMMIN'])),
            ('P_FACT', P(RI.coil_addrs(A)[0])), ('P_RICOIL', P(RI.COIL)), ('P_PREV', P(PREV_SLOT)),
            ('P_BRET', P(TBL['BRET'])), ('P_BMIN', P(TBL['BMIN'])), ('P_FCUT', P(A['fuel_cut_rpm'])),
            ('P_OFS', P(IG.TBL['OFS'])),
            ('C_5', F(5.0)), ('C_TOL', F(GEAR_TOL)), ('C_OFSLO', F(-1000.0)), ('C_LO', F(1500.0)), ('C_HI', F(TGT_CAP)),
            ('C_CAP', F(BRET_CAP))])
    code = a.assemble()
    assert CODE + len(code) <= AREA_END and a.labels['P_EN'] == POOL, hex(CODE + len(code))
    return code, a.labels


def _fs_pool(rom):
    """address of the ignition cut's pool literal holding the Flat Shift RPM table address (or our RAM target)"""
    hits = [i for i in range(IG.CODE, IG.CODE_END, 4) if struct.unpack_from('>I', rom, i)[0] in FS_SOURCES + (RAM,)]
    return hits[0] if len(hits) == 1 else None


def fs_source(rom, A):
    """where the installed add-on reads the Flat Shift RPM from (what the ignition cut pointed at before it)"""
    v = struct.unpack_from('>I', rom, assemble(A)[1]['P_FS'])[0]
    return v if v in FS_SOURCES else FS_TBL


def en_source(rom, A):
    """where the installed add-on reads the ignition cut's Enable from"""
    v = struct.unpack_from('>I', rom, assemble(A)[1]['P_EN'])[0]
    return v if v in EN_SOURCES else EN_TBL


def _ig_la(rom):
    """where the ignition cut itself reads its Launch RPM now: the dash buttons' copy if they took it over, else the table"""
    if DASH_LA and any(struct.unpack_from('>I', rom, i)[0] == DASH_LA for i in range(IG.CODE, IG.CODE_END, 4)):
        return DASH_LA
    return LA_TBL


def _ig_en(rom):
    """where the ignition cut itself reads its Enable now: the dash buttons' copy if they took it over, else the table"""
    if DASH_EN and any(struct.unpack_from('>I', rom, i)[0] == DASH_EN for i in range(IG.CODE, IG.CODE_END, 4)):
        return DASH_EN
    return EN_TBL


def installed(rom, A):
    if not supported(A): return False
    code, L = assemble(A)
    return struct.unpack_from('>I', rom, RI.coil_addrs(A)[1])[0] == L['BRAPCOIL']


def _rd(rom, k):
    return struct.unpack_from('>f', rom, TBL[k])[0]


def _wr(rom, k, v):
    lo, hi = LIMITS[k]; rom[TBL[k]:TBL[k] + 4] = struct.pack('>f', float(max(lo, min(hi, v))))


def read_tables(rom):
    """the settings; erased or out-of-range ones read as their defaults"""
    out = {}
    for k in TBL:
        x = _rd(rom, k); lo, hi = LIMITS[k]
        out[k] = x if x == x and lo <= x <= hi else DEFAULTS[k]
    return out


def old_crackle(rom, A):
    """a file from before the launch crackle was withdrawn, with it switched on"""
    x = struct.unpack_from('>f', rom, OLD_LC[0])[0]
    return installed(rom, A) and x == x and 0 < x <= 1


def remove(rom, A, keep_tables=True):
    """take the add-on out (literals back to what the public patches put there). -> True if it was there"""
    if not installed(rom, A): return False
    src = fs_source(rom, A)
    rom[RI.coil_addrs(A)[1]:RI.coil_addrs(A)[1] + 4] = struct.pack('>I', RI.COIL)
    sp = AD.spark_info(A)['term_lit']
    rom[sp:sp + 4] = rom[PREV_SLOT:PREV_SLOT + 4]
    p = _fs_pool(rom)
    if p is not None: rom[p:p + 4] = struct.pack('>I', src)
    rom[PREV_SLOT:AREA_END] = b'\xFF' * (AREA_END - PREV_SLOT)
    if not keep_tables: rom[AREA:PREV_SLOT] = b'\xFF' * (PREV_SLOT - AREA)
    return True


def install(rom, A, vals=None):
    assert supported(A), 'flat-shift extras need the COP ignition cut on a calibration ported for them'
    remove(rom, A)
    coil_lit = RI.coil_addrs(A)[1]; sp = AD.spark_info(A)['term_lit']
    assert struct.unpack_from('>I', rom, coil_lit)[0] == RI.COIL, 'the ignition cut COP coil hook is not installed'
    prev = struct.unpack_from('>I', rom, sp)[0]
    assert prev in (IG.RETARD_AT, IG.TC_SPARK), f'spark literal holds 0x{prev:X}: not the ignition cut / TC hook'
    p = _fs_pool(rom); assert p is not None, 'Flat Shift RPM literal not found in the ignition cut code'
    src = struct.unpack_from('>I', rom, p)[0]
    assert src in FS_SOURCES, f'Flat Shift RPM literal holds 0x{src:X}: not the table or the dash buttons copy'
    assert all(b == 0xFF for b in rom[PREV_SLOT:AREA_END]), 'flash 0xFD43C-0xFD7FF is not empty'
    cur = read_tables(rom) if any(b != 0xFF for b in rom[AREA:PREV_SLOT]) else dict(DEFAULTS)
    cur.update(vals or {})
    rom[AREA:PREV_SLOT] = b'\xFF' * (PREV_SLOT - AREA)
    for k in TBL: _wr(rom, k, float(cur[k]))
    code, L = assemble(A, src, _ig_en(rom))
    rom[CODE:CODE + len(code)] = code
    rom[PREV_SLOT:PREV_SLOT + 4] = struct.pack('>I', prev)
    rom[sp:sp + 4] = struct.pack('>I', L['BRAPRET'])
    rom[coil_lit:coil_lit + 4] = struct.pack('>I', L['BRAPCOIL'])
    rom[p:p + 4] = struct.pack('>I', RAM)
    return ['flat-shift extras: ' + ', '.join(
        [f'DSG brap {cur["BLEN"]:g} firings, +{cur["BRET"]:g} deg' if cur['BEN'] > 0 else 'DSG brap off',
         f'smart flat shift (next gear + {cur["SMOFS"]:g} rpm)' if cur['SMEN'] > 0 else 'smart flat shift off'])]


# ---------------------------------------------------------------- emulator tests (run before every save)
def selftest(rom, A):
    """-> (last line, [FAIL lines]) like the public emulators"""
    E = _load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b, b2f = E.CPU, E.f2b, E.b2f

    class XCPU(CPU):
        def step(self, pc, slot=False):
            op = struct.unpack_from('>H', self.rom, pc)[0]; n = (op >> 8) & 15
            if op & 0xF0FF == 0x4022: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
            if op & 0xF0FF == 0x4026: self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x400B: t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
            if op >> 12 == 0xB:
                d = op & 0xFFF; d = d - 4096 if d & 0x800 else d; self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
            if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2
            if op == 0x0018: self.T = 1; return pc + 2
            if op == 0x0008: self.T = 0; return pc + 2
            if op & 0xF00F == 0xF00B: m = (op >> 4) & 15; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
            if op & 0xF00F == 0x2006: m = (op >> 4) & 15; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x6006:
                m = (op >> 4) & 15; self.setr(n, struct.unpack('>I', self.mem(self.r[m], 4))[0]); self.setr(m, self.r[m] + 4); return pc + 2
            return super().step(pc, slot)

    rom = bytearray(rom); ram = bytearray(0x10000)
    S = lambda a, d: ram.__setitem__(slice(a - 0xFFFF0000, a - 0xFFFF0000 + len(d)), d)
    RB = lambda a, k: bytes(ram[a - 0xFFFF0000:a - 0xFFFF0000 + k])
    code, L = assemble(A); FACT = RI.coil_addrs(A)[0]
    fails, out = [], []
    def check(name, cond, info=''):
        line = f'{"PASS" if cond else "FAIL"}  {name} {info}'; out.append(line)
        if not cond: fails.append(line)
    def T(k, v): rom[TBL[k]:TBL[k] + 4] = f2b(v)    # raw (unclamped), so the code's own caps get tested
    src = {'FS': fs_source(rom, A), 'EN': en_source(rom, A)}  # the tables, or the dash buttons' RAM copies
    def IGT(k, v):
        rom[IG.TBL[k]:IG.TBL[k] + 4] = f2b(v)
        if src.get(k, IG.TBL[k]) != IG.TBL[k]: S(src[k], f2b(v))   # what the dash task keeps there (0 = switched off)
    G = RV.GTBL
    rom[G['FD']:G['FD'] + 4] = f2b(4.1); rom[G['KC']:G['KC'] + 4] = f2b(8.85)
    ratios = [3.136, 1.888, 1.330, 1.000, 0.814, 0.0]
    for i, r in enumerate(ratios): rom[G['GR'] + 4 * i:G['GR'] + 4 * i + 4] = f2b(r)
    K = lambda g: ratios[g - 1] * 4.1 * 8.85
    IGT('EN', 1.0); IGT('FS', 5000.0); IGT('VSPLIT', 10.0); IGT('FSAPP', 80.0); IGT('OFS', -300.0); IGT('RET', 5.0)
    rom[A['fuel_cut_rpm']:A['fuel_cut_rpm'] + 4] = f2b(7000.0)         # normal limit 6700
    for k, v in DEFAULTS.items(): T(k, v)
    T('BEN', 1.0); T('BLEN', 6.0); T('BRET', 25.0); T('SMEN', 1.0); T('SMOFS', 100.0); T('SMMIN', 2500.0); T('BMIN', 4000.0)
    clutch_on = 1
    def inputs(rpm, vss, clutch, pedal):
        S(A['rpm'], f2b(rpm)); S(A['speed'], f2b(vss)); S(A['clutch'], bytes([clutch]))
        S(A.get('igncut_pedal') or A['pedal_in'], f2b(pedal))
    def fire(cyl=2):
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.r[4] = cyl; c.PR = 0xDEAD0
        pc = L['BRAPCOIL']; k = 0
        while pc not in (FACT, RI.COIL) and k < 600: pc = c.step(pc); k += 1
        return pc, c
    tgt = lambda: b2f(RB(RAM, 4))
    gear = lambda: RB(RAM + 4, 1)[0]
    left = lambda: RB(RAM + 6, 1)[0]

    check('hooks in place', struct.unpack_from('>I', rom, RI.coil_addrs(A)[1])[0] == L['BRAPCOIL']
          and struct.unpack_from('>I', rom, AD.spark_info(A)['term_lit'])[0] == L['BRAPRET']
          and struct.unpack_from('>I', rom, _fs_pool(rom))[0] == RAM)
    # gear detection, clutch up
    inputs(80 * K(2), 80.0, 0, 100.0); pc, c = fire()
    check('clutch up in 2nd: gear 2, firing goes to the public coil hook', gear() == 2 and pc == RI.COIL and c.r[4] == 2,
          f'gear {gear()}')
    check('  not flat shifting: target = Flat Shift RPM table', abs(tgt() - 5000.0) < 0.01, f'{tgt():.1f}')
    inputs(80 * K(2) * 1.2, 80.0, 0, 100.0); fire()
    check('wheelspin (ratio 20% off every gear): gear 0', gear() == 0)
    inputs(80 * K(2), 80.0, 0, 100.0); fire()
    # flat shift starts
    inputs(80 * K(2) + 150, 80.0, clutch_on, 100.0); pc, c = fire()
    exp = 80 * K(3) + 100
    check('flat shift starts: first firing passes to the factory (brap, no cut)', pc == FACT and c.r[4] == 2)
    check('  smart target = 80 km/h * K(3rd) + 100', abs(tgt() - exp) < 0.5, f'{tgt():.1f} vs {exp:.1f}')
    check('  brap firings left 5 of 6', left() == 5, f'{left()}')
    n = 1
    while True:
        pc, c = fire(); n += 1
        if pc == RI.COIL: break
        if n > 20: break
    check('brap = exactly 6 firings, then the normal cut path', n == 7, f'{n - 1} brap firings')
    pc, c = fire(); check('  stays on the cut path while the clutch stays in', pc == RI.COIL and left() == 0)
    # retard
    def spark(term=20.0):
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.fr[1] = 0.0; c.call(L['BRAPRET']); return c
    S(A['spark_term'], f2b(20.0)); S(IG.RAM_LATCH, b'\x00')
    inputs(2000.0, 80.0, 0, 100.0); fire()          # clutch up: brap over
    c0 = spark()
    inputs(5000.0, 80.0, clutch_on, 100.0); fire()
    c1 = spark()
    check('brap running: extra retard 25 deg on top of the normal spark term', abs((c1.fr[1] - c0.fr[1]) - 25.0) < 0.01,
          f'{c0.fr[1]:.2f} -> {c1.fr[1]:.2f}')
    check('  spark hook keeps the RETARD register contract', c1.r[15] == 0xFFFFE000 and c1.tr <= {0, 1, 15} and c1.tf <= {0, 1, 2, 3, 5},
          f'{c1.tr} {c1.tf}')
    T('BRET', 90.0); c2 = spark(); check('extra retard capped at 30', abs((c2.fr[1] - c0.fr[1]) - 30.0) < 0.01); T('BRET', 25.0)
    for _ in range(8): fire()
    c3 = spark(); check('brap over: no extra retard', abs(c3.fr[1] - c0.fr[1]) < 0.01)
    # one brap per clutch press
    inputs(5000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('clutch held: no second brap', pc == RI.COIL)
    inputs(5000.0, 80.0, 0, 100.0); fire(); inputs(5000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('clutch released and pressed again: new brap', pc == FACT)
    # a pedal dip and back with the clutch still in does not re-trigger the brap or move the target
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(80 * K(2) + 100, 80.0, clutch_on, 100.0); fire()
    for _ in range(8): fire()
    t0 = tgt(); inputs(80 * K(2) + 100, 80.0, clutch_on, 50.0); fire(); inputs(80 * K(2) + 100, 80.0, clutch_on, 100.0)
    pc, c = fire()
    check('pedal dip and back, clutch held: no second brap', pc == RI.COIL and left() == 0, f'left {left()}')
    check('  target unchanged (still next gear)', abs(tgt() - t0) < 0.5, f'{t0:.0f} -> {tgt():.0f}')
    # the brap ends at the normal limit (fuel cut 7000 - 300)
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(6000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('brap starts at 6000', pc == FACT and left() == 5)
    S(A['rpm'], f2b(6750.0)); pc, c = fire()
    check('  RPM reaches 6750 (limit 6700): brap ends, firing takes the cut path', pc == RI.COIL and left() == 0, f'left {left()}')
    c4 = spark(); ret = c4.fr[1] - c0.fr[1]
    check("  and no brap retard (only the ignition cut's own 5 deg)", abs(ret - 5.0) < 0.01, f'{ret:.2f} deg')
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(6800.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('flat shift starting at 6800 (above the limit): no brap', pc == RI.COIL and left() == 0)
    # clutch already in for a while before flooring it: gear may be stale -> table, no brap
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(5000.0, 80.0, clutch_on, 30.0)
    for _ in range(CLUTCH_FRESH + 5): fire()
    inputs(5000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check(f'clutch in {CLUTCH_FRESH + 5} firings, then floored: no brap, target = table', pc == RI.COIL and left() == 0
          and abs(tgt() - 5000.0) < 0.01, f'{tgt():.0f}')
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(5000.0, 80.0, clutch_on, 30.0)
    for _ in range(CLUTCH_FRESH - 5): fire()
    inputs(5000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check(f'  floored within {CLUTCH_FRESH - 5} firings: brap and smart target', pc == FACT and abs(tgt() - (80 * K(3) + 100)) < 0.5)
    for _ in range(300): fire()
    check('  clutch-in counter stops at 255', RB(RAM + 8, 1)[0] == 255)
    inputs(80 * K(2), 3.0, 0, 100.0); fire(); check('clutch up below 5 km/h: gear none', gear() == 0)
    # no brap below the Brap minimum RPM
    inputs(30 * K(2), 30.0, 0, 100.0); fire(); inputs(3500.0, 30.0, clutch_on, 100.0); pc, c = fire()
    check('flat shift at 3500 (Brap min 4000): no brap', pc == RI.COIL and left() == 0)
    T('BMIN', float('nan')); inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(5500.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('  Brap min unreadable (NaN): no brap', pc == RI.COIL); T('BMIN', 4000.0)
    # brap off
    T('BEN', 0.0); inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(6000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('Brap Enable 0: no brap, cut path at once', pc == RI.COIL and left() == 0); T('BEN', 1.0)
    # top gear / no gear / smart off / not moving / part throttle
    inputs(80 * K(5), 80.0, 0, 100.0); fire(); inputs(6000.0, 80.0, clutch_on, 100.0); fire()
    check('5th (no 6th ratio): target = table', abs(tgt() - 5000.0) < 0.01, f'{tgt():.1f}')
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); T('SMEN', 0.0); inputs(6000.0, 80.0, clutch_on, 100.0); fire()
    check('Smart off: target = table', abs(tgt() - 5000.0) < 0.01); T('SMEN', 1.0)
    inputs(20 * K(1), 20.0, 0, 100.0); fire(); inputs(5000.0, 20.0, clutch_on, 100.0); fire()
    check('slow in 1st: target held at Smart min 2500', abs(tgt() - 2500.0) < 0.01, f'{tgt():.1f}')
    inputs(80 * K(2), 80.0, 0, 50.0); fire(); inputs(6000.0, 80.0, clutch_on, 50.0); pc, c = fire()
    check('part throttle (below flat-shift pedal): no brap', pc == RI.COIL and left() == 0)
    inputs(80 * K(2), 5.0, clutch_on, 100.0); pc, c = fire()
    check('below the split speed (launch side): no brap', pc == RI.COIL)
    IGT('FS', 0.0); inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(6000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('Flat Shift RPM 0 (off): no brap, target 0 (flat shift stays off)', pc == RI.COIL and tgt() == 0.0); IGT('FS', 5000.0)
    IGT('EN', 0.0); inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(6000.0, 80.0, clutch_on, 100.0); pc, c = fire()
    check('ignition cut Enable 0 (off): no brap', pc == RI.COIL and left() == 0, f'via 0x{src["EN"]:X}'); IGT('EN', 1.0)
    # the ignition cut uses the smart target
    inputs(80 * K(2), 80.0, 0, 100.0); fire(); inputs(80 * K(2) + 100, 80.0, clutch_on, 100.0); fire()
    for _ in range(8): fire()
    tg = tgt()
    def cut(rpm):
        S(A['rpm'], f2b(rpm)); S(IG.RAM_LATCH, b'\x00'); S(A['dwell_flag'], b'\x00')
        if A.get('ect'): S(A['ect'], f2b(90.0))
        c = XCPU(rom, ram); c.r[15] = 0xFFFFE000; c.call(IG.CODE); return RB(IG.RAM_LATCH, 1)[0]
    check('ignition cut: cuts above the smart target', cut(tg + 200) == 1, f'target {tg:.0f}')
    check('  and not below it', cut(tg - 200) == 0)
    # ---- on launch control every firing goes on to the public coil hook: its launch cut is the only thing there
    rom[LA_TBL:LA_TBL + 4] = f2b(4500.0); S(IG.RAM_LATCH, b'\x00')
    inputs(800.0, 0.0, 0, 0.0); fire(); base = spark().fr[1]
    inputs(4400.0, 0.0, clutch_on, 100.0); o = [fire() for _ in range(30)]
    check('launch hold: every firing goes to the public coil hook, cylinder kept', all(pc == RI.COIL and c.r[4] == 2 and c.r[15] == 0xFFFFE000 for pc, c in o))
    check('  no brap and no extra retard', left() == 0 and abs(spark().fr[1] - base) < 0.01)
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- NC Flash tables
SCALINGS = '''<scaling name="fsx_onoff" units="0=off 1=on" toexpr="x" frexpr="x" format="%0.0f" min="0" max="1" inc="1" storagetype="float" endian="big"/>
<scaling name="fsx_firings" units="firings" toexpr="x" frexpr="x" format="%0.0f" min="4" max="40" inc="1" storagetype="float" endian="big"/>
<scaling name="fsx_deg" units="deg extra retard (limit 30)" toexpr="x" frexpr="x" format="%0.1f" min="0" max="30" inc="0.5" storagetype="float" endian="big"/>
<scaling name="fsx_ofs" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="-500" max="1000" inc="25" storagetype="float" endian="big"/>
<scaling name="fsx_min" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="1500" max="6000" inc="50" storagetype="float" endian="big"/>
<scaling name="fsx_bmin" units="rpm" toexpr="x" frexpr="x" format="%0.0f" min="2000" max="7000" inc="100" storagetype="float" endian="big"/>
'''
CAT = 'Engine Limiter - Flat Shift Extras'
TABLES = ''.join(f'<table level="4" type="1D" category="{CAT}" swapxy="true" name="{n} (custom patch)" address="{a:x}" elements="1" scaling="{s}"/>\n'
                 for n, a, s in (('Flat Shift - DSG Brap Enable', TBL['BEN'], 'fsx_onoff'),
                                 ('Flat Shift - DSG Brap Length, firings', TBL['BLEN'], 'fsx_firings'),
                                 ('Flat Shift - DSG Brap Extra Retard', TBL['BRET'], 'fsx_deg'),
                                 ('Flat Shift - DSG Brap Minimum RPM', TBL['BMIN'], 'fsx_bmin'),
                                 ('Flat Shift - Smart Target Enable (next gear RPM)', TBL['SMEN'], 'fsx_onoff'),
                                 ('Flat Shift - Smart Target Offset, rpm', TBL['SMOFS'], 'fsx_ofs'),
                                 ('Flat Shift - Smart Target Minimum, rpm', TBL['SMMIN'], 'fsx_min')))


# ---------------------------------------------------------------- wiring into the app
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate / defs_source (no UI). Returns the shared state dict: set st['want'] to the
    flat-shift extras' values (or None to keep what the file has) around a core.patch call. Safe to call twice.
    Used by the desktop UI below and by the Android app."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    st = _CORE_ST = {'want': None}

    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A); vals = read_tables(rom) if had else None
        gone = ['launch crackle taken out (withdrawn: launch pops takes its place)'] if old_crackle(rom, A) else []
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw) + gone
        want = st['want']
        if want is None and had: want = vals                       # not set from the UI: keep what the file had
        if want is not None and supported(A) and _state(rom, A)['igncut'] and \
                struct.unpack_from('>I', rom, RI.coil_addrs(A)[1])[0] == RI.COIL:
            if want.get('BEN', 0) > 0 or want.get('SMEN', 0) > 0:
                notes += install(rom, A, want)
            else:
                rom[AREA:PREV_SLOT] = b'\xFF' * (PREV_SLOT - AREA)
                if had: notes.append('flat-shift extras removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['fsx'] = read_tables(rom) if installed(rom, A) else None
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['flat-shift extras'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        q = os.path.join(out, f"{A['cal'].lower()}_custom_tables_flatshift.xml")
        open(q, 'w', encoding='utf-8').write(open(p, encoding='utf-8-sig').read().rstrip() + '\n\n<!-- flat-shift extras -->\n' + SCALINGS + TABLES)
        return q

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    core.DEFS.GROUPS.setdefault('fsx', [CAT])                  # so "Show the new tables in NC Flash" adds them too
    return st


FS_FALLBACK = 6500.0       # flat-foot shift is always smart: this fixed Flat Shift RPM is only its fallback (top gear,
                           # gear unknown, clutch already in), not a setting


def fs_value(smart_on, current):
    """the Flat Shift RPM to write: off -> 0; on -> the file's own value if it has one, else FS_FALLBACK"""
    if not smart_on: return 0.0
    return current if current == current and current > 0 else FS_FALLBACK


def attach(app):
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()

    # ---- UI: the brap needs only the ignition cut; smart flat shift also needs rev-match (its gearing table).
    # One patch underneath: installed while either is on, taken out when both are off.
    if not hasattr(app, 'make_section') or 'igncut' not in app.sections: return
    app.fsx_ben, app.fsx_smen = tk.BooleanVar(), tk.BooleanVar()
    app.fsx_vars = {k: tk.StringVar(value=f'{DEFAULTS[k]:g}') for k in ('BLEN', 'BRET', 'BMIN', 'SMOFS', 'SMMIN')}
    fr = app.make_section('fsx_brap', 'DSG brap on each flat shift - needs the ignition cut', app.fsx_ben,
                          parent=app.sections['igncut'].sub, check_text='On').content
    for i, (k, tip) in enumerate((('BLEN', '4-40'), ('BRET', '0-30'), ('BMIN', 'rpm, 2000-7000'))):
        ttk.Label(fr, text=NAMES[k]).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr, textvariable=app.fsx_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr, text=tip, style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr, text='One brap per clutch press, and none at or above the normal rev limit. Uses the COP ignition cut\'s '
                       'flat shift. Not yet tested on a car.', style='Hint.TLabel', wraplength=700).grid(
        row=3, column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))
    rv_sec = app.sections.get('revmatch') or app.sections['igncut']
    fr2 = app.make_section('fsx_smart', 'Flat-foot shift, smart: cuts at the next gear\'s RPM - needs rev-match and the ignition cut',
                           app.fsx_smen, parent=rv_sec.sub, check_text='On').content
    for i, (k, tip) in enumerate((('SMOFS', 'rpm, -500 to 1000'), ('SMMIN', 'rpm, 1500-6000'))):
        ttk.Label(fr2, text=NAMES[k]).grid(row=i, column=0, sticky='w', padx=4)
        ttk.Entry(fr2, textvariable=app.fsx_vars[k], width=7).grid(row=i, column=1, sticky='w')
        ttk.Label(fr2, text=tip, style='Hint.TLabel').grid(row=i, column=2, sticky='w', padx=4)
    ttk.Label(fr2, text='While flat shifting, the cut point is the next gear\'s RPM at your speed (rev-match\'s gearing table), '
                        'plus the offset. In top gear, if the gear is not known, or if the clutch was already in before you '
                        'floored it, it cuts at a fixed 6500 rpm (or the file\'s own Flat Shift RPM). Off = no flat-foot shift. '
                        'Not yet tested on a car.', style='Hint.TLabel', wraplength=700).grid(
        row=2, column=0, columnspan=3, sticky='w', padx=4, pady=(2, 4))

    # flat-foot shift is always smart here: no Flat-shift RPM box (row 2 of the ignition cut's settings)
    box = app.sections['igncut'].content.grid_slaves(row=2)

    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        v = (stt or {}).get('fsx') or DEFAULTS
        app.fsx_ben.set(v['BEN'] > 0); app.fsx_smen.set(v['SMEN'] > 0)
        for k, var in app.fsx_vars.items(): var.set(f'{v[k]:g}')
        for w in box: w.grid_remove() if not app.A or supported(app.A) else w.grid()

    def save_patched():
        if app.A and not supported(app.A): return _save()
        try:
            want = {k: float(var.get()) for k, var in app.fsx_vars.items()}
        except ValueError:
            from tkinter import messagebox; messagebox.showerror('NC Patcher', 'Flat-shift extras: the settings must be numbers'); return
        for k, val in want.items():
            lo, hi = LIMITS[k]
            if not lo <= val <= hi:
                from tkinter import messagebox; messagebox.showerror('NC Patcher', f'Flat-shift extras: {NAMES[k]} must be {lo:g}-{hi:g}'); return
        want['BEN'] = 1.0 if app.fsx_ben.get() else 0.0; want['SMEN'] = 1.0 if app.fsx_smen.get() else 0.0
        try: cur = float(app.ig_vars['FS'].get())
        except ValueError: cur = 0.0
        app.ig_vars['FS'].set(f'{fs_value(app.fsx_smen.get(), cur):g}')
        st['want'] = want if app.ig_on.get() else None
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:                                                    # the Save button was bound to the original method
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
