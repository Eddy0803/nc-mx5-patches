"""Port the patches to another NC calibration automatically.

usage:
  python tools/port.py --ref <stock LFJ1EE.bin> --rom <your stock ROM.bin> --cal <your calibration ID>
                       [--clutch 0x...] [--brake 0x...] [--allow-call-rate] [--out <folder>]

What it does (the same steps as docs/porting-with-claude.md, automated):
  1. finds your calibration ID, checks the flash areas the patches use are free and not checksummed
  2. finds every code site the patches hook in YOUR ROM, by masked instruction patterns from the LFJ1EE
     reference (bits that change between software builds are masked), and checks each site's shape
  3. finds every RAM / table address by "voting": each place the LFJ1EE code uses an address is located in your
     ROM and votes for the address used there; values that can be read straight from a hook site are taken
     from the site and must agree with the vote
  4. stops if anything is missing, ambiguous or below the confidence threshold - it never guesses
  5. writes patches/<cal>/addresses.json, builds <cal>_igncut.patch (rev-match: tested, not kept - it is part of the shift controller),
     writes ncflash/<cal>_custom_tables.xml, applies both patches to a copy of your ROM, runs both emulators,
     and writes PORT_REPORT.md
What it cannot do: confirm on your car that the clutch / brake addresses are right (do the RAM check in
docs/porting-with-claude.md step 5), or know your gearing (set the RPM-per-km/h table). The report says so.
"""
import argparse, collections, datetime, os, re, struct, sys, importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))


_CPU = None                     # tests/sh2emu.py, when something of the factory's is run


def _emulator():
    global _CPU
    if _CPU is None:
        s = importlib.util.spec_from_file_location('sh2emu', os.path.join(REPO, 'tests', 'sh2emu.py'))
        _CPU = importlib.util.module_from_spec(s); s.loader.exec_module(_CPU)
    return _CPU


def _load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(REPO, 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


AD = _load('addrs')
LY = _load('layout')
PL = _load('placing')
REF = AD.LFJ1EE
u16 = lambda b, a: struct.unpack_from('>H', b, a)[0]
u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]

VOTE_KEYS = ('rpm', 'speed', 'pedal_in', 'pedal_out', 'clutch', 'brake', 'dwell_flag', 'spark_term', 'cruise_flag',
             'fuel_cut_rpm', 'factory_short_dwell', 'ect', 'dfco_mult', 'spark2_term')
SITE_KEYS = {'spark_site': 0x4DAE8, 'crosscheck_load': 0xB5FF0, 'fuelcut_load': 0x41432}
WINDOWS = [(16, 16), (12, 12), (8, 12), (12, 8), (8, 8), (6, 6), (4, 8), (8, 4), (4, 4),
           (0, 16), (0, 12), (0, 8), (16, 1), (12, 1), (8, 1)]          # centred, then starting / ending at the site
MIN_SHARE, MIN_AGREE = 0.75, 2
# every patch's flash (scripts/layout.py), except the overrun's (checked on its own: it's optional) and TC's
# torque-limit prototype (only used where it's empty)
PATCH_AREAS = sorted(v for k, v in LY.FLASH.items() if k not in ('OVERRUN', 'TC_TORQUE'))


# ---------------------------------------------------------------- masked pattern search
def mask_of(w):
    if w >> 12 in (0xD, 0x9) or w >> 8 in (0xC7, 0x89, 0x8B, 0x8D, 0x8F): return 0xFF00
    if w >> 12 in (0xA, 0xB): return 0xF000
    return 0xFFFF


def search(tgt, pat):
    best, cur = (0, 0), 0
    for i, (w, m) in enumerate(pat):
        cur = cur + 1 if m == 0xFFFF else 0
        if cur > best[1]: best = (i - cur + 1, cur)
    k0, kn = best
    if kn < 2: return None
    key = b''.join(struct.pack('>H', w) for w, _ in pat[k0:k0 + kn])
    hits, pos = [], tgt.find(key)
    while pos >= 0:
        s = pos - 2 * k0
        if pos % 2 == 0 and s >= 0 and s + 2 * len(pat) <= len(tgt) and \
                all((u16(tgt, s + 2 * i) & m) == (w & m) for i, (w, m) in enumerate(pat)):
            hits.append(s)
        pos = tgt.find(key, pos + 1)
    return hits


def map_addr(ref, tgt, addr):
    """address in tgt of the code at ref addr: first window giving exactly one match"""
    for b, a in WINDOWS:
        start = addr - 2 * b
        if start < 0: continue
        pat = [(u16(ref, start + 2 * i), mask_of(u16(ref, start + 2 * i))) for i in range(b + a)]
        hits = search(tgt, pat)
        if hits and len(hits) == 1:
            return hits[0] + 2 * b
    return None


def lit_of(rom, pc):
    w = u16(rom, pc)
    if w >> 12 != 0xD: return None, None
    la = (pc & ~3) + 4 + (w & 0xFF) * 4
    return la, u32(rom, la)


def users(rom, value, limit=40):
    pat = struct.pack('>I', value); out, i = [], rom.find(pat)
    while i >= 0 and len(out) < limit:
        if i % 4 == 0:
            for pc in range(max(0, i - 1020), i, 2):
                w = u16(rom, pc)
                if w >> 12 == 0xD and (pc & ~3) + 4 + (w & 0xFF) * 4 == i: out.append(pc)
        i = rom.find(pat, i + 1)
    return out[:limit]


# ---------------------------------------------------------------- the port
class Fail(Exception):
    pass


def vote(ref, tgt, value):
    tally, mapped = collections.Counter(), 0
    for u in users(ref, value):
        t = map_addr(ref, tgt, u)
        if t is None or u16(tgt, t) >> 8 != u16(ref, u) >> 8: continue
        la, v = lit_of(tgt, t)
        if la is None: continue
        mapped += 1; tally[v] += 1
    best = tally.most_common(1)
    return (best[0][0], best[0][1], mapped) if best else (None, 0, mapped)


def find_id(tgt, cal):
    c = cal.encode(); hits, i = [], tgt.find(c)
    while i >= 0: hits.append(i); i = tgt.find(c, i + 1)
    if not hits: raise Fail(f'calibration ID {cal} not found in the ROM - is it the right file / ID?')
    paired = [h for h in hits if h - 0x46 in hits]                   # LFJ1EE-style: ID at X and X+0x46
    if len(hits) == 1: return hits[0]
    if len(paired) == 1: return paired[0]
    raise Fail(f'calibration ID found at several places ({", ".join(hex(h) for h in hits)}) - cannot tell which one is checked')


def find_pedal_copy(tgt, pout):
    """tiny routines that copy a float into the engine-side pedal (whatever their exact shape) -> [(pc, source)]"""
    found = []
    for pc in range(0, len(tgt) - 10, 2):
        w = [u16(tgt, pc + 2 * i) for i in range(5)]
        if w[3] != 0x000B: continue
        movs = [i for i in range(3) if w[i] >> 12 == 0xD]
        if len(movs) != 2: continue
        lits = {i: lit_of(tgt, pc + 2 * i)[1] for i in movs}
        regs = {i: (w[i] >> 8) & 15 for i in movs}
        load = [i for i in range(3) if w[i] & 0xF00F == 0xF008]           # fmov.s @Rm,FRn
        if len(load) != 1: continue
        lw, sw = w[load[0]], w[4]
        if sw & 0xF00F != 0xF00A: continue                                 # fmov.s FRm,@Rn (delay slot)
        src_reg, frn = (lw >> 4) & 15, (lw >> 8) & 15
        dst_reg, frm = (sw >> 8) & 15, (sw >> 4) & 15
        if frn != frm: continue
        src = [lits[i] for i in movs if regs[i] == src_reg and i < load[0]]
        dst = [lits[i] for i in movs if regs[i] == dst_reg]
        if len(src) == 1 and dst == [pout] and src[0] >> 16 == 0xFFFF:
            found.append((pc, src[0]))
    return found


# pedal copy with a factory override (LF9WEB and ~50 other calibrations): if calibration byte != 0 and a switch reads 0,
# the engine-side pedal is forced to a calibration constant; otherwise it is a plain copy. (word, mask); FF00 = mov.l literal
OVERRIDE_SHAPE = [(0x4F22, 0xFFFF), (0xD100, 0xFF00), (0x6310, 0xFFFF), (0x2338, 0xFFFF), (0x8D0D, 0xFFFF), (0x0009, 0xFFFF),
                  (0xD400, 0xFF00), (0xD300, 0xFF00), (0x430B, 0xFFFF), (0x0009, 0xFFFF), (0x600C, 0xFFFF), (0x2008, 0xFFFF),
                  (0x8F05, 0xFFFF), (0x0009, 0xFFFF), (0xD300, 0xFF00), (0xD200, 0xFF00), (0xF338, 0xFFFF), (0xA004, 0xFFFF),
                  (0xF23A, 0xFFFF), (0xD100, 0xFF00), (0xF318, 0xFFFF), (0xD000, 0xFF00), (0xF03A, 0xFFFF), (0x4F26, 0xFFFF),
                  (0x000B, 0xFFFF), (0x0009, 0xFFFF)]
# L843EB/EC, LF9HED, LF9JED: same override, but the const is fmov'd before the dest pointer is loaded, and on the
# plain-copy path dest is loaded before the src fmov (still 26 words; dest/src literals at different indices).
OVERRIDE_SHAPE_ALT = [(0x4F22, 0xFFFF), (0xD100, 0xFF00), (0x6310, 0xFFFF), (0x2338, 0xFFFF), (0x8D0D, 0xFFFF), (0x0009, 0xFFFF),
                      (0xD400, 0xFF00), (0xD300, 0xFF00), (0x430B, 0xFFFF), (0x0009, 0xFFFF), (0x600C, 0xFFFF), (0x2008, 0xFFFF),
                      (0x8F05, 0xFFFF), (0x0009, 0xFFFF), (0xD300, 0xFF00), (0xF008, 0xF00F), (0xD200, 0xFF00), (0xA004, 0xFFFF),
                      (0xF23A, 0xFFFF), (0xD100, 0xFF00), (0xD000, 0xFF00), (0xF008, 0xF00F), (0xF00A, 0xF00F), (0x4F26, 0xFFFF),
                      (0x000B, 0xFFFF), (0x0009, 0xFFFF)]
# (shape, n_words, (ovr, sw, const, d1, src, d2) literal indices)
OVERRIDE_VARIANTS = (
    (OVERRIDE_SHAPE, len(OVERRIDE_SHAPE), (1, 6, 14, 15, 19, 21)),
    (OVERRIDE_SHAPE_ALT, len(OVERRIDE_SHAPE_ALT), (1, 6, 14, 16, 19, 20)),
)


def find_pedal_override(tgt, pout):
    """pedal-copy routines with the factory override -> [(pc, source, override_byte_addr)]"""
    found, i = [], tgt.find(b'\x4F\x22')
    while i >= 0:
        if i % 2 == 0:
            for shape, n, idx in OVERRIDE_VARIANTS:
                if i + 2 * n > len(tgt):
                    continue
                if not all(u16(tgt, i + 2 * k) & m == v for k, (v, m) in enumerate(shape)):
                    continue
                L = lambda k: lit_of(tgt, i + 2 * k)[1]
                ovr, sw, const, d1, src, d2 = (L(k) for k in idx)
                if None in (ovr, sw, const, d1, src, d2):
                    continue
                if d1 == d2 == pout and src >> 16 == 0xFFFF and sw >> 16 == 0xFFFF and ovr < 0x100000 and const < 0x100000:
                    found.append((i, src, ovr))
                break
        i = tgt.find(b'\x4F\x22', i + 1)
    return found


OVERRUN_AREA = LY.OVERRUN
OVERRUN_RAM = range(*LY.RAM_OVERRUN)
DFCO_MULT_LOAD = 0x4595C          # LFJ1EE: mov.l of the multiplier address into r14, in the DFCO routine


def ram_refs(tgt, addrs):
    """factory references to these RAM bytes: 32-bit literals, and mov.w loads of their low half"""
    hits = []
    for a in addrs:
        p32 = struct.pack('>I', a); i = tgt.find(p32)
        while i >= 0:
            if i % 4 == 0: hits.append((a, i, '32-bit literal'))
            i = tgt.find(p32, i + 1)
        p16 = struct.pack('>H', a & 0xFFFF); i = tgt.find(p16)
        while i >= 0:
            if i % 2 == 0:
                for pc in range(max(0, i - 512), i, 2):
                    w = u16(tgt, pc)
                    if w >> 12 == 0x9 and pc + 4 + (w & 0xFF) * 2 == i:
                        hits.append((a, pc, 'mov.w')); break
            i = tgt.find(p16, i + 1)
    return hits


def port_overrun(ref, tgt, A, V, cs, log, W):
    """find what the overrun patch needs; fills A, returns None or the reason it can't be built"""
    if A.get('ect') is None:
        v = V['ect']
        return f'coolant temperature: no confident answer ({v["agree"]}/{v["mapped"]} references agree)'
    a, b = OVERRUN_AREA
    if not all(x == 0xFF for x in tgt[a:b]): return f'flash 0x{a:05X}-0x{b - 1:05X} is not empty'
    if cs and any(s <= b - 1 and e >= a for s, e in cs): return 'its flash area is covered by the ROM checksum table'
    # a second term of the same spark-advance sum the ignition cut hooks: mov.l lit,r3 ; fadd fr0,fr2 ; mov.l ..,r2 ;
    # fmov @r3,fr3, then fr3 is added into the running sum (fadd fr3,fr2) a few instructions later. Which term it is
    # does not matter (they are all added together); its literal must not be shared with other code.
    s2 = None
    for c in range(A['spark_site'] + 8, A['spark_site'] + 0x40, 2):
        w = [u16(tgt, c + 2 * i) for i in range(4)]
        if w[0] >> 8 == 0xD3 and w[1] == 0xF200 and w[2] >> 8 == 0xD2 and w[3] == 0xF338 and \
                0xF230 in [u16(tgt, c + 8 + 2 * i) for i in range(6)]:
            s2 = c; break
    if s2 is None: return 'no second spark-advance term with the expected shape after the ignition-cut spark site'
    la, val = lit_of(tgt, s2)
    if val >> 16 != 0xFFFF: return f'spark term at 0x{s2:05X} is not a RAM value'
    if len([u for u in users(tgt, val) if lit_of(tgt, u)[0] == la]) != 1:
        return 'the spark term literal is shared with other code'
    A['spark2_term'] = val; V['spark2_term']['source'] = 'site (a term of the spark-advance sum)'
    A['spark2_site'] = s2; A['spark2_orig'] = tgt[s2:s2 + 8].hex().upper()
    d = map_addr(ref, tgt, REF['dfco_routine'])
    if d is None: return 'decel fuel-cut (DFCO) routine not found'
    if u16(tgt, d - 4) != 0x000B and u16(tgt, d - 2) != 0x000B:
        return f'DFCO routine at 0x{d:05X} does not start after a return'
    ml = d + (DFCO_MULT_LOAD - REF['dfco_routine'])
    if not (u16(tgt, ml) >> 8 == 0xDE and lit_of(tgt, ml)[1] >> 16 == 0xFFFF):
        return f'DFCO routine at 0x{d:05X}: the multiplier load is not where expected'
    mult = lit_of(tgt, ml)[1]; v = V['dfco_mult']
    if v['value'] is not None and v['value'] != mult and v['agree'] > 1:
        return f'DFCO routine uses multiplier 0x{mult:08X} but {v["agree"]}/{v["mapped"]} references say 0x{v["value"]:08X}'
    A['dfco_mult'] = mult; v['source'] = 'site'
    lits = [x for x in range(0, len(tgt), 4) if u32(tgt, x) == d]
    if len(lits) != 1: return f'the DFCO routine is called from {len(lits)} task literals (LFJ1EE has 1)'
    A['dfco_routine'], A['dfco_lit'] = d, lits[0]
    hits = ram_refs(tgt, OVERRUN_RAM)
    if any(k == '32-bit literal' for _, _, k in hits):
        return 'its RAM 0xFFFFACD0-E3 is used by the factory code (32-bit literal)'
    if hits:
        W.append('overrun RAM 0xFFFFACD0-E3 looks referenced at: ' + ', '.join(f'0x{x:08X} by {k} at 0x{p:05X}' for x, p, k in hits) +
                 ' - check with tools/dis.py whether that is real code (data tables can look like mov.w).')
    log(f'overrun: DFCO routine 0x{d:05X} (task literal 0x{lits[0]:05X}), multiplier 0x{A["dfco_mult"]:08X}, '
        f'spark term 2 at 0x{s2:05X}, coolant 0x{A["ect"]:08X}')
    return None


# ---- the Ford-derived extras (fsplus, per-firing dwell cut, launch pops, shift controller, drive control, flames)
FORD_RAM = ('eng_load', 'idle_target', 'lambda_meas', 'lambda_want', 'fuel_gmul', 'dwell_ram')
FORD_AREAS = [(0xE3800, 0xE3C00), (0xE3C80, 0xE4000), (0xE4000, 0xE5C00), (0xE6600, 0xE8000), (0xFD400, 0xFD800)]   # FT, drive control + flames,
#   heat guard + shift controller + launch pops, fsplus. (0xE5C00-E65FF is reserved: not checked.)
CUTCHAIN_ORGS = (0xFB400, 0xE3C00)          # the per-firing dwell cut: 0xFB400 as on LFJ1EE, else 0xE3C00
FORD_KAM = range(0xFFFF3C50, 0xFFFF3D94)    # keep-alive RAM of launch pops, shift controller, heat guard, flames, drive control
FORD_PATCH_RAM = list(range(0xFFFFAC90, 0xFFFFAC9A)) + [0xFFFFACF2]   # fsplus, cut chain


def _refs_lit(rom, start, n, value):
    """a mov.l @(disp,PC) between start and start + n loads value"""
    return any(u16(rom, pc) >> 12 == 0xD and lit_of(rom, pc)[1] == value for pc in range(start, start + n, 2))


def find_sched(tgt):
    """the coil scheduler where its instructions are in another order than on LFJ1EE: it stores the charge time in the coil
    table, sets two flags beside it and calls the charge routine with the cylinder. -> its addresses"""
    out = []
    for a in range(0x7000, 0xD000, 2):
        if {u16(tgt, a), u16(tgt, a + 2)} == {0xE000, 0xF43A} and [u16(tgt, a + i) for i in (4, 6, 8)] == [0x8045, 0xE002, 0x8044] and u16(tgt, a + 10) >> 12 == 0xB:
            s = a
            while u16(tgt, s) != 0x4F22 and s > a - 0x100: s -= 2
            while u16(tgt, s - 4) != 0x000B and u16(tgt, s - 4) & 0xF0FF != 0x402B and s > a - 0x40: s -= 2
            out.append(s)
    return out


def port_ford(ref, tgt, A, log, W):
    """find what the Ford-derived extras need; fills A (the FORD_KEYS of scripts/addrs.py, and cutchain_org when it is
    not 0xFB400), returns None or the reason they can't be built"""
    if not (A.get('coil_sched') and A.get('coil_lit')): return 'no COP coil hook addresses (coil_sched / coil_lit)'
    if A.get('dfco_mult') is None or A.get('spark2_term') is None: return 'the overrun addresses were not found'
    got = {}
    for k in FORD_RAM:
        v, agree, mapped = vote(ref, tgt, REF[k])
        got[k] = (v, agree, mapped)
    for k in ('idle_target', 'lambda_want', 'fuel_gmul', 'dwell_ram'):
        v, agree, mapped = got[k]
        if v is None or agree < MIN_AGREE or agree < MIN_SHARE * mapped:
            return f'{k}: no confident answer ({agree}/{mapped} references agree)'
    # engine load and lambda measured have few references: each must have 2 agreeing, and they must sit as on LFJ1EE
    (ld, la, lm), (mm, ma, mmp) = got['eng_load'], got['lambda_meas']
    if ld is None or mm is None or la < MIN_AGREE or ma < MIN_AGREE or ld - mm != REF['eng_load'] - REF['lambda_meas']:
        return (f'engine load / lambda measured: no confident answer ({la}/{lm} and {ma}/{mmp} references agree, '
                f'0x{ld or 0:08X} / 0x{mm or 0:08X})')
    if not _refs_lit(tgt, A['dwell_site'], 0x60, got['dwell_ram'][0]):
        return f'the coil charge time 0x{got["dwell_ram"][0]:08X} is not written next to the dwell site'
    for k in ('sched', 'fuel_fn'):
        a = map_addr(ref, tgt, REF[k]); calls = lambda a: [x for x in range(0, len(tgt), 4) if u32(tgt, x) == a]
        if k == 'sched' and (a is None or len(calls(a)) != 1): a = (find_sched(tgt) + [None])[0] if len(find_sched(tgt)) == 1 else None
        if a is None: return f'{k}: the routine (LFJ1EE 0x{REF[k]:X}) was not found'
        lits = calls(a)
        if len(lits) != 1: return f'{k} at 0x{a:05X} is called from {len(lits)} literals (LFJ1EE: 1)'
        got[k], got[k + '_lit'] = a, lits[0]
    if not _refs_lit(tgt, got['fuel_fn'], 0x40, got['fuel_gmul'][0]):
        return f'the fuel loop routine 0x{got["fuel_fn"]:05X} does not set the fuel multiplier 0x{got["fuel_gmul"][0]:08X}'
    # (0xE0000-0xF3FFF is inside the factory checksum: NC Patcher corrects the checksums when it saves)
    try: moved = PL.find(tgt)
    except ValueError as e: return str(e)
    A['extras'] = {**{k: v for k, v in (A.get('extras') or {}).items() if k != 'moved'}, **({'moved': moved} if moved else {})}
    tgt = PL.view(tgt, A)                              # from here on: as the add-ons see it
    for a, b in FORD_AREAS:
        if not all(x == 0xFF for x in tgt[a:b]): return f'flash 0x{a:05X}-0x{b - 1:05X} is not empty'
    org = next((o for o in CUTCHAIN_ORGS if all(x == 0xFF for x in tgt[o:o + 0x80])), None)
    if org is None: return 'no free flash for the per-firing dwell cut (0xFB400 or 0xE3C00)'
    hits = [h for h in ram_refs(tgt, list(FORD_KAM) + FORD_PATCH_RAM) if h[2] == '32-bit literal']
    if hits: return 'their RAM is used by the factory code: ' + ', '.join(f'0x{a:08X} (literal at 0x{p:05X})' for a, p, _ in hits[:4])
    for k in FORD_RAM: A[k] = got[k][0]
    A['sched'], A['sched_lit'], A['fuel_fn'], A['fuel_lit'] = got['sched'], got['sched_lit'], got['fuel_fn'], got['fuel_fn_lit']
    if org != CUTCHAIN_ORGS[0]: A['cutchain_org'] = PL.real(A, org)
    log('Ford extras: ' + ', '.join(f'{k} 0x{A[k]:X}' for k in AD.FORD_KEYS) + f', dwell cut at 0x{org:05X}')
    return None


# ---- fan override, engine care, 95 / 99 maps, live switches, ghost cam, live tuning, gauge scale (scripts/addrs.py, 'extras')
X = REF['extras']
KAM_END = 0xFFFF3FD0                        # the factory's own marks start here
TUNE_RAM_MIN, TUNE_RAM_END = 0xFFFF1700, 0xFFFF1FF4
SPARE = {'gauge': 0xF1000, 'care': 0xF1400, 'fan': 0xF1C00, 'switches': 0xF2000, 'tune': 0xF2800}     # flash for a patch whose usual place is taken
MORE = {'ghost': (0xE2C00, 0xEC800, 0xEC000, 0xBF000), 'maps': (0xE8000, 0xB0A00),        # places for these, the first that is free
        'cutoff': (0xE3400, 0xBF800, 0xB7400), 'inject': (0xFB000, 0xB7000, 0xBFC00, 0xB5C00)}
ROOM = {'gauge': 0x400, 'care': 0x800, 'fan': 0x400, 'switches': 0x780, 'tune': 0xC00, 'ghost': 0x800, 'smooth': 0x1200, 'cutoff': 0x400, 'inject': 0x400}
CRANKING = 0x93B7C                          # LFJ1EE: the table descriptor of IPW Cranking
DAMPING = 0x93864                           # LFJ1EE: a table of the driveline damping, only read by the torque chain's last routine


def _find_lit(ref, tgt, la):
    """the literal in tgt read by the code that reads the literal at ref la, or None unless all readers agree"""
    got = collections.Counter()
    for pc in range(max(0, la - 1024), la, 2):
        if u16(ref, pc) >> 12 != 0xD or lit_of(ref, pc)[0] != la: continue
        t = map_addr(ref, tgt, pc)
        if t is not None and u16(tgt, t) >> 8 == u16(ref, pc) >> 8: got[lit_of(tgt, t)[0]] += 1
    return next(iter(got)) if len(got) == 1 else None


def _alike(ref, tgt, a, b, n=0x80):
    """share of the n instructions at ref a / tgt b that are the same apart from addresses"""
    return sum((u16(ref, a + 2 * i) & mask_of(u16(ref, a + 2 * i))) == (u16(tgt, b + 2 * i) & mask_of(u16(ref, a + 2 * i))) for i in range(n)) / n


def _writes(rom, start, n, value):
    """a fmov.s to value between start and start + n (value loaded into the register just before)"""
    for pc in range(start, start + n, 2):
        if u16(rom, pc) >> 12 != 0xD or lit_of(rom, pc)[1] != value: continue
        reg = u16(rom, pc) >> 8 & 15
        for x in range(pc + 2, pc + 42, 2):
            w = u16(rom, x)
            if w & 0xFF0F == 0xF00A | reg << 8: return True
            if w >> 12 in (0xD, 0xE, 9, 6) and w >> 8 & 15 == reg: break
    return False


def _ram_used(rom, a, b):
    """the first address in a..b - 1 the factory code loads, or None"""
    return next((h[0] for h in ram_refs(rom, range(a, b, 4)) if h[2] == '32-bit literal'
                 and any(u16(rom, p) >> 12 == 0xD and lit_of(rom, p)[0] == h[1] for p in range(max(0, h[1] - 1022), h[1], 2))), None)


def _kam_top(tgt):
    """the first byte after the factory's own data in FFFF3C00-3FCF (FFFF3C00 = it uses none of it). Its last thing there is
    a buffer of up to 0xC4 bytes, so that much is kept clear after the last address its code loads"""
    top = 0xFFFF3C00
    for pc in range(0x400, 0xC0000, 2):
        if u16(tgt, pc) >> 12 != 0xD: continue
        la, v = lit_of(tgt, pc)
        if la + 4 <= len(tgt) and 0xFFFF3C00 <= v < KAM_END: top = max(top, v + 0xC4)
    for a in range(0x80000, 0xC0000, 4):
        if top <= u32(tgt, a) < KAM_END and u32(tgt, a) % 4 == 0 and u32(tgt, a - 4) >> 16 in (0x0001, 0xFFFF): top = u32(tgt, a) + 4
    return top


def spark_tables(rom, la, lookup):
    """run the factory's own choice of the spark tables, next to the literal `la` that holds the table look-up
    -> {(high fuel demand, High Det): [descriptor of the IMRC table, of the normal one]}"""
    _emulator()
    load = lambda pc: u16(rom, pc) >> 12 == 0xD
    at = [pc for pc in range((la - 0x400) & ~1, la, 2) if load(pc) and lit_of(rom, pc)[0] == la]
    if len(at) != 1: raise Fail(f'the spark table look-up 0x{la:X} is loaded in {len(at)} places')
    q = next((pc for pc in range(at[0] + 2, at[0] + 12, 2) if load(pc)), None)
    d = q and next((pc for pc in range(q + 2, q + 40, 2) if load(pc) and u16(rom, pc) >> 8 & 15 == 4), None)
    demand, det = (lit_of(rom, pc)[1] if pc else 0 for pc in (q, d))
    if min(demand, det) < 0xFFFF0000: raise Fail('the choice between the spark tables is not the expected code')
    out = {}
    for f in (1, 0):
        for h in (1, 0):
            ram = bytearray(0x10000); ram[demand - 0xFFFF0000], ram[det - 0xFFFF0000] = f, h
            c = _CPU.CPU(_CPU.Rom(rom), ram); c.r[15] = 0xFFFFE000; c.fr[14], c.fr[15] = 5000.0, 0.9
            got = out[f, h] = []; pc = at[0]
            try:
                for _ in range(400):
                    if pc == lookup: got.append(c.r[4]); c.fr[0] = 1.0; pc = c.PR
                    if len(got) == 2: break
                    pc = c.step(pc)
            except (AssertionError, NotImplementedError, struct.error): pass
            if len(got) != 2: raise Fail('the choice between the spark tables did not run')
    return out


def _start(rom, pc):
    """the start of the routine around pc: after the last return and its delay slot"""
    a = pc
    while a > 0x400 and u16(rom, a - 4) != 0x000B and u16(rom, a - 4) & 0xF0FF != 0x402B: a -= 2
    while u16(rom, a) & 0xF00F not in (0x2006, 0xF00B, 0x4002): a += 2          # (past constants: it saves registers first)
    return a


def trims(tgt, closed, stft):
    """the short and long term fuel trims (f32, %), from the factory's own answers to PIDs 06 and 07. Newer software works 06 out
    from lambda: then `stft` must be written by the routine that works with the same values"""
    E, OB = _emulator(), _load('build_obdpid')
    data, rom = u32(tgt, OB.find_sites(tgt)[1]), E.Rom(tgt)

    def ask(pid, at=None):
        """-> (the answer, the numbers read for it), with this one at 10 and all others 0"""
        ram = bytearray(0x10000); ram[closed - 0xFFFF0000] = 1; read = set()
        if at: struct.pack_into('>f', ram, at - 0xFFFF0000, 10.0)
        c = E.CPU(rom, ram); c.r[15], c.PR, c.r[4], c.r[5] = 0xFFFFE000, 0xDEAD0, pid, 0xFFFF9000; pc = data
        for _ in range(3000):
            if pc == 0xDEAD0: return bytes(ram[0x9000:0x9000 + c.r[0]]), read
            w = u16(tgt, pc); slot = w == 0x000B or w & 0xF0FF in (0x400B, 0x402B) or w >> 12 in (0xA, 0xB)
            for w in (w, u16(tgt, pc + 2))[:1 + slot]:
                if w & 0xF00F == 0xF008 and c.r[w >> 4 & 15] >= 0xFFFF0000: read.add(c.r[w >> 4 & 15])
            pc = c.step(pc)
        raise Fail(f'PID {pid:02X}: no answer')

    def source(pid):
        read = ask(pid)[1]; got = [a for a in read if ask(pid)[0] == b'\x80' and ask(pid, a)[0] == b'\x8D']
        return got[0] if len(got) == 1 else None, read

    (long, _), (short, terms) = source(7), source(6)
    if long is None: raise Fail('the long term fuel trim was not found')
    if short is None:
        at = [_start(tgt, pc) for pc in users(tgt, stft) if _writes(tgt, pc, 2, stft)]
        if len(terms) < 2 or not any(all(_refs_lit(tgt, a, 0x80, v) for v in terms) for a in at): raise Fail('the short term fuel trim was not found')
        short = stft
    if not 0 < long - short <= 0x20: raise Fail('the fuel trims are not next to each other')
    return short, long


def port_extras(ref, tgt, A, log):
    """-> (A['extras'], {feature: why it can't be had})"""
    out, no = {k: v for k, v in (A.get('extras') or {}).items() if k == 'moved'}, {}
    kept = [(p, p + n) for _, p, n in (out.get('moved') or {}).get('flash', ())]                 # the moved add-ons' (scripts/placing.py)
    if vote(ref, tgt, DAMPING)[0]: kept.append((X['smooth']['area'], X['smooth']['area'] + ROOM['smooth']))
    free = lambda a, n, own=False: all(x == 0xFF for x in tgt[a:a + n]) and (own or not any(a < e and s < a + n for s, e in kept))
    f32 = lambda a: struct.unpack_from('>f', tgt, a)[0]
    top = _kam_top(tgt)

    def value(v, least=1):
        got, agree, mapped = vote(ref, tgt, v)
        if got is None or agree < least or agree < MIN_SHARE * mapped: raise Fail(f'0x{v:X}: no confident answer ({agree}/{mapped} references agree)')
        return got

    def lit(la, want=None):
        got = _find_lit(ref, tgt, la)
        if got is None: raise Fail(f'the code that reads 0x{la:X} was not found')
        if want is not None and u32(tgt, got) != want: raise Fail(f'0x{got:X} holds 0x{u32(tgt, got):X}, not 0x{want:X}')
        return got

    def task(fn, same=0.9, calls=1, n=0x80):
        got = map_addr(ref, tgt, fn)
        if got is None or _alike(ref, tgt, fn, got, n) < same: raise Fail(f'the routine 0x{fn:X} was not found')
        lits = [x for x in range(0, len(tgt), 4) if u32(tgt, x) == got]
        if len(lits) != calls: raise Fail(f'the routine 0x{got:X} is called from {len(lits)} places')
        return lits[0] if calls == 1 else lits, got

    def place(k, at):
        for a in (at, SPARE.get(k)):
            if a and free(a, ROOM[k], own=k == 'smooth'): return a
        raise Fail('no free flash')

    def table(d, rows, cols):
        r, c, ax, ay, data, z = struct.unpack_from('>2H4I', tgt, d)
        if r not in rows or c not in cols or z or not all(0xB8000 <= a < 0xE0000 for a in (ax, ay, data)):
            raise Fail(f'the table descriptor 0x{d:X} is not the expected kind ({r} x {c})')
        for a, n in ((ax, r), (ay, c)):
            v = [f32(a + 4 * i) for i in range(n)]
            if not all(p < q for p, q in zip(v, v[1:])): raise Fail(f'the axis 0x{a:X} does not rise')
        return [d, data, r, c, ax, ay]

    def fan():
        x = X['fan']; la, fn = task(x['fn'])
        o = {'lit': la, 'fn': fn, 'masks': value(x['masks']), 'req': [value(v) for v in x['req']], 'out': [value(v) for v in x['out']],
             'step': value(x['step']), 'alloff': value(x['alloff'])}
        if struct.unpack_from('>3H', tgt, o['masks']) != (0x1000, 0x1010, 0x1110): raise Fail('the relay masks differ')
        for v in o['req'] + o['out']:
            if not _refs_lit(tgt, fn, 0x120, v): raise Fail(f'the relay driver 0x{fn:X} does not use 0x{v:X}')
        ram = x['ram'] if top <= x['ram'] else KAM_END - 0x10
        if ram < top: raise Fail('no free keep-alive RAM')
        return {**o, 'area': place('fan', x['area']), 'ram': ram}

    def care():
        x = X['care']; o = {k: value(x[k]) for k in ('kn_desc', 'kn_hd', 'look_fn', 'base_v', 'cap_fac', 'capf', 'afr', 'closed', 'ready',
                                                    'wish', 'volts', 'vdown', 'fuel_gmul')}
        # few references each: two must agree, and they must sit as on LFJ1EE
        (ld, la, _), (o['lam'], ma, _) = vote(ref, tgt, REF['eng_load']), vote(ref, tgt, x['lam'])
        if min(la, ma) < MIN_AGREE or ld - o['lam'] != REF['eng_load'] - x['lam']: raise Fail('engine load / lambda measured: no confident answer')
        n, ty, o['kn_capx'], o['kn_cap'] = struct.unpack_from('>2H2I', tgt, o['kn_desc'])
        o['kn_rpm'] = o['kn_hd'] - (x['kn_hd'] - x['kn_rpm'])
        rpm = [f32(o['kn_hd'] - 0x34 + 4 * i) for i in range(13)]; capx = [f32(o['kn_capx'] + 4 * i) for i in range(13)]
        if (n, ty) != (13, 0) or f32(o['kn_rpm']) != 5250 or rpm[10:] != [5500, 6000, 6500] or capx[10:] != [5500, 6000, 6500] \
                or not all(0 <= f32(o['kn_cap'] + 4 * i) <= 15 for i in range(13)) or not all(0 < f32(o['kn_hd'] + 4 * i) < 1000 for i in range(13)):
            raise Fail('the knock tables are not laid out as on LFJ1EE')
        if not 13.5 < f32(o['cap_fac']) < 15: raise Fail('the alternator cap is not a voltage')
        o['kn_lit'] = lit(x['kn_lit'], o['kn_desc'])
        for k, v in (('look', 'look_fn'), ('cap', 'cap_fac'), ('capf', 'capf')): o[k + '_lit'] = lit(x[k + '_lit'], o[v])
        o['fuel_lit'], o['fuel_fn'] = task(x['fuel_fn'])
        if not _refs_lit(tgt, o['fuel_fn'], 0x40, o['fuel_gmul']): raise Fail('the fuel routine does not set the fuel multiplier')
        if not A.get('dfco_mult'): raise Fail('the fuel cut multiplier was not found')
        o['dfco'] = A['dfco_mult']
        for k in ('lam', 'fuel_gmul'):                      # the same places as the Ford-derived extras' port found them
            f = A.get({'lam': 'lambda_meas'}.get(k, k))
            if f and f != o[k]: raise Fail(f'{k}: 0x{o[k]:X}, but the shift controller\'s port says 0x{f:X}')
        o['fuel_data'] = x['fuel_data'] if A['cal'] == 'LFJ1EE' else [[0xB8000, 0xE0000 if free(0xE0000, 0x1000) else 0xEE000]]
        ram = next((r for r in (x['ram'], 0xFFFF3F80) if top <= r), 0xFFFF1680)       # (1680: ordinary RAM, the trims start over at key-on)
        if _ram_used(tgt, ram, ram + 0x40): raise Fail('its RAM is used by the factory code')
        return {**o, 'area': place('care', x['area']), 'ram': ram}

    def fuel_tables():
        """the open-loop fuel tables, all read through the first lookup literal: LFJ1EE's four, or six (a third set) on newer software"""
        x = X['maps']; la = lit(x['lits'][0], value(x['lookup']))
        try: return [table(value(t[0]), (13, 14, 15), (8, 13)) for t in x['tables'][12:]], None
        except Fail: pass
        at = [la + o for o in (-140, -124, -116, -96, 84, -72)]     # above WOT: special, high det, low det; below: special, low, high
        for pc in at:
            if u16(tgt, pc) >> 8 != 0xD4: raise Fail(f'the open-loop fuel table load at 0x{pc:X} was not found')
        return [table(lit_of(tgt, pc)[1], (15,), (8 if i < 3 else 13,)) for i, pc in enumerate(at)], lit_of(tgt, at[2])[0]

    def maps():
        x = X['maps']; fn = value(x['lookup'])
        if not AD.ford_ok(A): raise Fail('live switches are not available')
        if not free(0xFBC00, 0x400): raise Fail('no free flash')
        t = [table(value(d[0]), (8,) if d[2] == 8 else (13, 14, 15), (15,)) for d in x['tables'][:12]] + fuel_tables()[0]
        lits = [lit(v, fn) for v in x['lits']]; use = spark_tables(tgt, lits[2], fn)
        spark = [d for k in ((1, 1), (0, 1), (1, 0), (0, 0)) for d in use[k]]            # what each one is for, in the names' order
        if sorted(spark) != sorted(d[0] for d in t[:8]): raise Fail('the spark tables found are not the ones the factory\'s code chooses from')
        n = 20 * len(t) + 4 * sum(r[2] * r[3] for r in t)
        alt = next((a for a in MORE['maps'] if free(a, n)), None)
        if alt is None: raise Fail('no free flash for the second set')
        return {'lookup': fn, 'lits': lits, 'alt': alt, 'tables': t, 'spark': [spark.index(d[0]) for d in t[:8]]}

    def switches():
        if not AD.ford_ok(A): raise Fail('rev-match and the shift controller are not available')
        return {'area': place('switches', X['switches']['area'])}

    def idle_task():
        """the literal that calls the target-idle task, and the task: of the routines that write the target idle, the last"""
        at = max((pc for pc in users(tgt, A['idle_target'], 10**6) if _writes(tgt, pc, 2, A['idle_target'])), default=0)
        calls = {v: a for a in range(0x10000, 0x30000, 4) for v in (u32(tgt, a),) if at - 0x400 < v <= at and v % 2 == 0 and u16(tgt, v - 4) == 0x000B}
        if not calls: raise Fail('the target-idle task was not found')
        lits = [a for a in range(0, len(tgt), 4) if u32(tgt, a) == max(calls)]
        if len(lits) != 1: raise Fail(f'the target-idle task is called from {len(lits)} places')
        return lits[0], max(calls)

    def ghost():
        x = X['ghost']
        if not AD.ford_ok(A): raise Fail('the shift controller is not available')
        area = next((a for a in MORE['ghost'] if free(a, ROOM['ghost'])), None)
        if area is None: raise Fail('no free flash')
        fn, d = value(x['vct_fn']), table(value(x['vct_desc']), (13, 14, 15), (15,)); la, idle = idle_task()
        return {'area': area, 'vct_lit': lit(x['vct_lit'], fn), 'vct_fn': fn, 'vct_desc': d[0], 'vct_data': d[1], 'vct_cells': d[2] * d[3], 'idle_lit': la, 'idle_fn': idle,
                'acreq': value(x['acreq']), 'accyc': value(x['accyc'])}

    def tune():
        x = X['tune']; fn = value(x['lookup']); o = {'lookup': fn}
        ft, flit = fuel_tables(); wot = ft[1] if flit is None else ft[2]
        for k, d, la in (('vct', value(x['vct'][1]), None), ('spark', value(x['spark'][1]), None), ('fuel', wot[0], flit)):
            look = lit(x[k][5], fn)
            if k == 'spark':                                    # full load, low det (the four look the same: ask the factory's code)
                d = spark_tables(tgt, look, fn)[1, 0][1]
                la = next((a for a in range(look - 0x100, look + 0x100, 4) if u32(tgt, a) == d), None)
                if la is None: raise Fail('the code that reads the full-load spark table was not found')
            t = table(d, (13, 14, 15), (8, 15)); la = la or lit(x[k][2], d)
            o[k] = [t[1], d, la, t[2], t[3], look]
        n = sum(4 * o[k][3] * o[k][4] for k in ('vct', 'spark', 'fuel'))
        o['area'] = place('tune', x['area'])
        o['ram'] = next(r for r in (x['ram'], TUNE_RAM_MIN) if r + n <= TUNE_RAM_END)
        used = _ram_used(tgt, o['ram'], 0xFFFF2000)
        if used: raise Fail(f'its RAM is used by the factory code (0x{used:X})')
        return o

    def gauge():
        # the routine that fills the coolant byte of CAN 0x420, by what it does: the versions order its instructions differently
        kind = lambda w: w >> 8 if w >> 12 in (0xC, 0xD) else w
        hits = []
        for a in range(0x400, 0xC0000, 2):
            if u16(tgt, a) != 0x4F22 or [kind(u16(tgt, a + i)) for i in (2, 4, 6, 8)] != [0xD4, 0xD3, 0x430B, 9]: continue
            w = {kind(u16(tgt, a + i)): a + i for i in range(10, 22, 2)}
            if set(w) != {0xF40C, 0xC7, 0xF608, 0xD3, 0x430B, 0xF59D}: continue
            la, fn = lit_of(tgt, a + 4)
            if f32((w[0xC7] & ~3) + 4 + (u16(tgt, w[0xC7]) & 0xFF) * 4) == -40.0 and u32(tgt, fn) == 0x000BF048: hits.append((la, fn))
        if len(hits) != 1: raise Fail(f'the routine that sends the temperature to the dash was found {len(hits)} times')
        la, fn = hits[0]
        if sum(u16(tgt, p) >> 12 == 0xD and lit_of(tgt, p)[0] == la for p in range(la - 1022, la, 2)) != 1: raise Fail(f'0x{la:X} is used more than once')
        return {'lit': la, 'fn': fn, 'area': place('gauge', X['gauge']['area'])}

    def torque():
        x = X['torque']; o = {k: value(x[k]) for k in ('actual', 'limit', 'helper')}
        last = max(users(tgt, o['limit'])); reg = next((u16(tgt, pc) & 0xF00 for pc in range(last, last + 30, 2) if u16(tgt, pc) & 0xF0FF == 0x400B), None)
        far = next((lit_of(tgt, pc) for pc in range(last, last - 0x1800, -2) if u16(tgt, pc) & 0xFF00 == 0xD000 | (reg or 0)), None)
        if reg is None or far is None or far[1] != o['helper'] or last < 0x90000: raise Fail('the throttle module does not read the torque limit as expected')
        return {**o, 'sites': [lit(x['sites'][0], o['helper']), far[0]]}

    def demand():
        x = X['demand']; o = {k: value(x[k], n) for k, n in (('look3', 2), ('look2', 2), ('gear', 2), ('out', 2), ('most', 1))}
        if 'torque' not in out: raise Fail('the torque limit was not found')
        n, z, ax, data = struct.unpack_from('>2H2I', tgt, o['most'])
        if (n, z) != (18, 0) or not all(f32(ax + 4 * i) < f32(ax + 4 * i + 4) for i in range(17)): raise Fail('the table of the most throttle for a pedal is not the expected kind')
        reads = lambda a, v: any(u16(tgt, pc) >> 12 == 0xD and lit_of(tgt, pc)[1] == v for pc in range(a, a + 0x20, 2))
        fns = [a for pc in users(tgt, o['gear']) for a in (_start(tgt, pc),) if reads(a, o['gear']) and reads(a, A['pedal_out']) and reads(a, o['out'])]
        if len(set(fns)) != 1: raise Fail(f'the pedal map routine was found {len(set(fns))} times')
        fn = fns[0]; end = next(pc for pc in range(fn, fn + 0x200, 2) if u16(tgt, pc) == 0x000B) + 4
        for k in ('3', '2'):
            got = {lit_of(tgt, pc)[0] for pc in range(fn, end, 2) if u16(tgt, pc) >> 12 == 0xD and lit_of(tgt, pc)[1] == o['look' + k]}
            if len(got) != 1: raise Fail('the pedal map routine is not as expected')
            o['lit' + k] = got.pop()
            if any(u16(tgt, pc) >> 12 == 0xD and lit_of(tgt, pc)[0] == o['lit' + k] for pc in range(end, o['lit' + k], 2)): raise Fail('another routine uses its lookup')
        return {'fn': fn, **o}

    def cutoff():
        x = X['cutoff']; lits, fn = task(x['fn'], calls=3, n=64); la, init = task(x['init_fn'], n=64)
        o = {k: value(x[k], 2) for k in ('all', 'any', 'ign', 'off', 'bitmap', 'immo')}
        if not all(_refs_lit(tgt, fn, 0x120, o[k]) for k in ('all', 'any', 'off')): raise Fail(f'the fuel cut routine 0x{fn:X} is not as expected')
        area = next((a for a in MORE['cutoff'] if free(a, ROOM['cutoff'])), None)
        if area is None: raise Fail('no free flash')
        return {'fn': fn, 'lits': lits, 'init_fn': init, 'init_lit': la, **o, 'area': area}

    def inject():
        x = X['inject']; la, fn = task(x['fn'], n=40)
        o = {'closed': value(x['closed']), 'press': value(x['press'], 2), 'volts': value(x['volts']), 'least': value(x['least'], 2),
             'pw': value(x['pw'] - 4, 2) + 4, 'ipw': value(x['ipw'])}
        o['stft'], o['ltft'] = trims(tgt, o['closed'], vote(ref, tgt, x['stft'])[0])
        at = users(tgt, o['pw']); base = u32(tgt, la - 4); reg = u16(tgt, at[0]) & 0xF00 if len(at) == 1 else 0
        loop = [u16(tgt, at[0] + i) for i in range(2, 0x50, 2)] if len(at) == 1 else []          # a cylinder's written, then the next one's
        if 0x7004 | reg not in loop or not any(w & 0xFF0F == 0xF00A | reg for w in loop): raise Fail('the pulse length is not where the factory writes it')
        if not _refs_lit(tgt, base, 0x40, o['ipw']) or not all(_refs_lit(tgt, fn, 0x60, o[k]) for k in ('press', 'volts')): raise Fail('the injector routines read something else')
        if o['least'] < 0x100000 and not 0.3 < f32(o['least']) < 1.5 or not 5 < f32(o['ipw']) < 25: raise Fail('the injector data is not where expected')
        d = {v for pc in range(fn, fn + 0x60, 2) if u16(tgt, pc) >> 12 == 0xD for v in (lit_of(tgt, pc)[1],) if v < len(tgt) - 20 and struct.unpack_from('>2H', tgt, v) == (16, 9)}
        if len(d) != 1: raise Fail('the dead time table was not found')
        _, o['batt'], r, c, o['batt_pax'], o['batt_vax'] = table(d.pop(), (16,), (9,))
        n, z, ax, o['crank'] = struct.unpack_from('>2H2I', tgt, value(CRANKING))
        if (n, z) != (15, 0) or not all(0 <= f32(o['crank'] + 4 * i) < 200 for i in range(15)): raise Fail('the cranking table is not the expected kind')
        area = next((a for a in MORE['inject'] if free(a, ROOM['inject'])), None)
        if area is None: raise Fail('no free flash')
        return {'lit': la, 'fn': fn, **o, 'area': area}

    def smooth():
        x = X['smooth']
        d = vote(ref, tgt, DAMPING)[0]
        if not d: raise Fail('the factory\'s own software smooths the pedal')
        o = {k: value(x[k]) for k in ('want', 'rpm', 'thr', 'add', 'map', 'gear', 'dec', 'ivs', 'ac', 'look2', 'look3')}
        r, c, _, _, data, z = struct.unpack_from('>2H4I', tgt, o['map'])
        if r not in (16, 18) or (c, z) != (30, 0) or not all(f32(data + 4 * (r * j + i)) <= f32(data + 4 * (r * j + r + i)) for j in range(c - 1) for i in range(r)):
            raise Fail('the throttle to torque map is not the expected kind')
        # the chain's last shaping routine is the one that reads the damping tables: the nearest called address before that
        at = min(users(tgt, d)); calls = {v: a for a in range(at - 0x2000 & ~3, at, 4) for v in (u32(tgt, a),) if at - 0x100 < v <= at and v % 2 == 0}
        if not calls: raise Fail('the last shaping routine of the torque chain was not found')
        fn = max(calls); go = lambda pc: any(u16(tgt, pc + i) in (0x400B | r, 0x402B | r) for r in (u16(tgt, pc) & 0xF00,) for i in range(2, 14, 2))
        lits = sorted({lit_of(tgt, pc)[0] for pc in users(tgt, fn) if go(pc)})
        if len(lits) != 1 or not _refs_lit(tgt, fn, 0x1B0, o['want']): raise Fail(f'the last shaping routine 0x{fn:X} is not as expected ({len(lits)} calls)')
        ram = x['ram'] if top <= x['ram'] else 0xFFFF1640              # (ordinary RAM will do: it sets itself up)
        if _ram_used(tgt, ram, ram + 0x40): raise Fail('its RAM is used by the factory code')
        return {'lit': lits[0], 'fn': fn, **o, 'area': place('smooth', x['area']), 'ram': ram}

    for k, f in (('fan', fan), ('care', care), ('maps', maps), ('switches', switches), ('ghost', ghost), ('tune', tune), ('gauge', gauge), ('smooth', smooth),
                 ('torque', torque), ('demand', demand), ('cutoff', cutoff), ('inject', inject)):
        try: out[k] = f()
        except Fail as ex: no[k] = str(ex)
    if 'switches' not in out: out.pop('maps', None)
    log('extras: ' + ', '.join(out) + (f'; not: {no}' if no else ''))
    return out, no


def checksum_cover(tgt, at=0xFF650):
    ents = []
    for k in range(64):
        s, e, _ = struct.unpack_from('>III', tgt, at + 12 * k)
        if not (s < e < 0x100000): break
        ents.append((s, e))
    return ents


def port(ref, tgt, cal, args, log):
    W = []                                                   # warnings for the report
    A = {'cal': cal}
    state = getattr(args, 'state', None)                     # lets run_port see how far a failed port got
    if state is not None: state.update(A=A, W=W)
    # ---- step 2: ID, free flash, checksum coverage
    A['id_offset'] = find_id(tgt, cal)
    log(f'calibration ID {cal} at 0x{A["id_offset"]:X}')
    gb = AD.gearbox(tgt)
    if gb is None:
        raise Fail('could not identify the gearbox (no MX-5 NC gear-ratio table found) - the patches are only for NC '
                   'manual gearboxes, and this may not be an MX-5 NC calibration')
    if not gb['manual']:
        raise Fail(f'this is an AUTOMATIC calibration ({gb["name"]}, 1st gear {gb["ratios"][0]:.3f}) - '
                   'the patches are only for manual gearboxes')
    A['gearbox'] = gb['type']
    log(f'gearbox: {gb["name"]} (ratios {", ".join(f"{r:.3f}" for r in gb["ratios"])}, final drive {gb["final"]:.2f})')
    for a, b in PATCH_AREAS:
        if not all(x == 0xFF for x in tgt[a:b]):
            raise Fail(f'flash 0x{a:05X}-0x{b - 1:05X} is not empty in this ROM - the patches cannot be placed there')
    cs = checksum_cover(tgt)
    if not cs:
        W.append('no checksum table recognised at 0xFF650 - could not confirm the patch areas are unchecksummed')
    elif any(s <= b - 1 and e >= a for s, e in cs for a, b in PATCH_AREAS):
        raise Fail('the patch areas are covered by the ROM checksum table - the patches cannot be placed there')
    log('patch flash areas free and not checksummed')
    # ---- step 4 (first): votes, needed to recognise some sites
    V = {}
    for k in VOTE_KEYS:
        v, agree, mapped = vote(ref, tgt, REF[k])
        V[k] = {'value': v, 'agree': agree, 'mapped': mapped}
    if state is not None: state['V'] = V
    # ---- step 3: code sites
    S = {k: map_addr(ref, tgt, a) for k, a in SITE_KEYS.items()}
    # dwell site: located from the load of the factory short dwell (it sits 0x12 bytes after the site start)
    dwell_cands = []
    sd = V['factory_short_dwell']['value']
    if sd is not None:
        for pc in users(tgt, sd):
            site = pc - 0x12
            cand = {'dwell_site': site, 'dwell_orig': tgt[site:site + 26].hex().upper()}
            try:
                info = AD.dwell_info(cand)
            except AssertionError:
                continue
            dwell_cands.append((site, info))
    m = map_addr(ref, tgt, REF['dwell_site'])
    if m is not None and m not in [c[0] for c in dwell_cands]:
        try:
            dwell_cands.append((m, AD.dwell_info({'dwell_site': m, 'dwell_orig': tgt[m:m + 26].hex().upper()})))
        except AssertionError:
            pass
    if len(dwell_cands) != 1:
        raise Fail(f'factory short-dwell test: {len(dwell_cands)} candidates (need exactly 1)')
    A['dwell_site'], dinfo = dwell_cands[0]
    A['dwell_orig'] = tgt[A['dwell_site']:A['dwell_site'] + 26].hex().upper()
    A['dwell_flag'] = u32(tgt, dinfo['flag_lit'])
    A['factory_short_dwell'] = u32(tgt, dinfo['dwell_lit'])
    log(f'dwell test at 0x{A["dwell_site"]:05X}')
    if S['spark_site'] is None: raise Fail('spark-advance sum load not found')
    A['spark_site'] = S['spark_site']; A['spark_orig'] = tgt[A['spark_site']:A['spark_site'] + 8].hex().upper()
    try:
        sinfo = AD.spark_info(A)
    except AssertionError:
        raise Fail(f'spark site at 0x{A["spark_site"]:05X} does not have the expected shape')
    A['spark_term'] = u32(tgt, sinfo['term_lit'])
    log(f'spark-advance load at 0x{A["spark_site"]:05X}')
    if S['crosscheck_load'] is None: raise Fail('throttle cross-check selector not found')
    A['crosscheck_lit'], A['cruise_flag'] = lit_of(tgt, S['crosscheck_load'])
    if A['crosscheck_lit'] is None: raise Fail('cross-check site is not a mov.l')
    if S['fuelcut_load'] is None: raise Fail('factory fuel-cut routine not found')
    _, A['fuel_cut_rpm'] = lit_of(tgt, S['fuelcut_load'])
    log(f'cross-check literal 0x{A["crosscheck_lit"]:05X}, fuel-cut load 0x{S["fuelcut_load"]:05X}')
    # site values must agree with the votes where the vote has an answer
    for k in ('dwell_flag', 'factory_short_dwell', 'spark_term', 'cruise_flag', 'fuel_cut_rpm'):
        v = V[k]
        if v['value'] is not None and v['value'] != A[k] and v['agree'] > 1:
            raise Fail(f'{k}: the hook site says 0x{A[k]:X} but {v["agree"]}/{v["mapped"]} references say 0x{v["value"]:X}')
        V[k]['source'] = 'site'
    # voted-only values
    for k in ('rpm', 'speed', 'pedal_in', 'pedal_out', 'clutch', 'brake'):
        v = V[k]
        if v['value'] is None or v['agree'] < MIN_AGREE or v['agree'] < MIN_SHARE * v['mapped']:
            raise Fail(f'{k}: no confident answer ({v["agree"]}/{v["mapped"]} references agree)')
        A[k] = v['value']; v['source'] = 'vote'
    for k, opt in (('clutch', args.clutch), ('brake', args.brake)):
        if opt:
            A[k] = int(opt, 16); V[k]['source'] = 'given on the command line'
    # pedal copy by behaviour + task literals
    # pedal copy (only rev-match needs it): the tiny routine the task lists call to write the engine-side pedal
    A['rev_problem'] = None
    pcs = [(pc, src, None, 10) for pc, src in find_pedal_copy(tgt, A['pedal_out'])]
    pcs += [(pc, src, ovr, 2 * len(OVERRIDE_SHAPE)) for pc, src, ovr in find_pedal_override(tgt, A['pedal_out'])]
    called = lambda pc: [x for x in range(0, len(tgt), 4) if u32(tgt, x) == pc]
    pcs = [c for c in pcs if called(c[0])]
    two = dual_path(tgt, A, pcs, called) if len(pcs) == 2 else None
    if two:
        (p1, s1, l1), (p2, s2, l2), ovr = two
        A['pedal_copy'], A['pedal_copy_orig'], A['task_literals'] = p1, tgt[p1:p1 + 10].hex().upper(), l1
        A['pedal_copy2'], A['pedal_copy2_orig'], A['task_literals2'], A['pedal_in2'] = p2, tgt[p2:p2 + 10].hex().upper(), l2, s2
        A['igncut_pedal'] = A['pedal_in']; A['pedal_in'] = s1
        if ovr is not None: A['pedal_override'] = ovr
        W.append(f'two-path throttle software: the engine-side pedal 0x{A["pedal_out"]:08X} is written by two copy routines, '
                 f'one per task list: 0x{p1:05X} copies the pedal stage 0x{s1:08X} (task literal {", ".join(hex(x) for x in l1)}), '
                 f'0x{p2:05X} copies the processed value 0x{s2:08X} (task literal {", ".join(hex(x) for x in l2)}). Rev-match '
                 'and traction control take over both (a second entry point each), so the throttle request is always '
                 'max(that path, the rev-match blip). Test rev-match carefully.'
                 + (f' The pedal stage has a factory pedal override (calibration byte 0x{ovr:05X}, currently {tgt[ovr]}); '
                    'while it is not 0, both copies run unchanged.' if ovr is not None else ''))
        log(f'two-path pedal: 0x{p1:05X} ({s1:08X}) via {[hex(x) for x in l1]}, 0x{p2:05X} ({s2:08X}) via {[hex(x) for x in l2]}')
    elif len(pcs) != 1:
        A['rev_problem'] = (f'{len(pcs)} task-list routines write the engine-side pedal (LFJ1EE has 1): this software drives '
                            f'the throttle differently, so rev-match needs a manual port')
        A['pedal_copy'] = None; A['pedal_copy_orig'] = None; A['task_literals'] = []
        log('pedal copy: ' + A['rev_problem'])
    else:
        A['pedal_copy'], src, ovr, n = pcs[0]
        A['pedal_copy_orig'] = tgt[A['pedal_copy']:A['pedal_copy'] + n].hex().upper()
        A['task_literals'] = called(A['pedal_copy'])
        if ovr is not None:
            A['pedal_override'] = ovr
            W.append(f'the pedal copy has a factory pedal override, switched on by calibration byte 0x{ovr:05X} '
                     f'(currently {tgt[ovr]}). Rev-match only runs while that byte is 0; when it is not 0 the factory routine '
                     f'runs unchanged.' + (' It is NOT 0 in this ROM, so rev-match will do nothing until it is.' if tgt[ovr] else ''))
            log(f'pedal copy has a factory override (byte 0x{ovr:05X} = {tgt[ovr]})')
        if src != A['pedal_in']:
            # extra stage between sensor and engine-side pedal: rev-match takes over the copy, so it reads what the copy
            # reads; the ignition cut keeps reading the sensor value for its flat-shift pedal check
            W.append(f'the pedal copy reads 0x{src:08X}, not the pedal sensor 0x{A["pedal_in"]:08X}: this software has an extra '
                     f'stage in between. Rev-match uses 0x{src:08X}; the flat-shift check uses the sensor value.')
            A['igncut_pedal'] = A['pedal_in']; A['pedal_in'] = src
        log(f'pedal copy at 0x{A["pedal_copy"]:05X}, task-list literals {[hex(x) for x in A["task_literals"]]}')
    # rev-match RAM free?  (and traction control's, which runs from the same task slot)
    ram_hits = ram_refs(tgt, [x for k in ('RAM_REVMATCH', 'RAM_REVMATCH_SW', 'RAM_CLUTCHSLIP', 'RAM_IGNCUT')
                                   for x in range(*LY.RAM[k])])   # rev-match state, switch + delay, clutch slip; ignition cut latch
    A['tc_ram_hits'] = ram_refs(tgt, range(*TC_RAM))
    A['gears'] = AD.gears_from_rom(gb)
    A['wheel_speeds'] = AD.find_wheel_speeds(tgt)          # CAN 0x4B0 buffer, shown live in NC Patcher (optional)
    if A['wheel_speeds'] is None:
        W.append('the CAN wheel-speed message (0x4B0) buffer was not found: NC Patcher cannot show the four wheel speeds live.')
    # coolant temperature (overheat protection in the ignition cut, and overrun): optional
    v = V['ect']
    if v['value'] is not None and v['agree'] >= MIN_AGREE and v['agree'] >= MIN_SHARE * v['mapped']:
        A['ect'] = v['value']; v['source'] = 'vote'
    else:
        A['ect'] = None
        W.append(f'coolant temperature not found confidently ({v["agree"]}/{v["mapped"]} references agree): the '
                 'ignition cut is built without overheat protection.')
    # overrun crackle (optional: the other patches are built even if this is not possible)
    A['overrun_problem'] = port_overrun(ref, tgt, A, V, cs, log, W)
    if A['overrun_problem']:
        for k in ('dfco_routine', 'dfco_lit', 'dfco_mult', 'spark2_site', 'spark2_orig', 'spark2_term'):
            A[k] = None
        log('overrun: not built - ' + A['overrun_problem'])
    # the Ford-derived extras (optional)
    A['ford_problem'] = port_ford(ref, tgt, A, log, W)
    if A['ford_problem']:
        W.append('Ford-derived extras (shift controller, drive control, launch pops, flames) NOT available: ' + A['ford_problem'] +
                 '. NC Patcher then offers no rev-match either: it runs only with the shift controller.')
    A['extras'], A['extras_missing'] = port_extras(ref, tgt, A, log)
    A['verified_on_car'] = False
    return A, V, W, ram_hits


TC_RAM = LY.RAM_TC                     # traction control state (scripts/build_tc.py)


def dual_path(tgt, A, pcs, called):
    """two-path throttle software (LFLM**, LFG***, ...): two plain copy routines into the engine-side pedal, each called
    from one task-list literal; one copies the pedal stage (engine-side pedal + 4), the other a processed value in
    FFFFAxxx. -> ((copy1, stage, literals1), (copy2, processed, literals2), override byte or None), else None"""
    if any(c[2] is not None or c[3] != 10 for c in pcs): return None            # both must be plain 10-byte copies
    pout = A['pedal_out']
    stage = [c for c in pcs if c[1] == pout + 4]; proc = [c for c in pcs if 0xFFFFA000 <= c[1] < 0xFFFFB000]
    if len(stage) != 1 or len(proc) != 1: return None
    (p1, s1, _, _), (p2, s2, _, _) = stage[0], proc[0]
    l1, l2 = called(p1), called(p2)
    if len(l1) != 1 or len(l2) != 1 or abs(l1[0] - l2[0]) < 0x100: return None   # one literal each, in different task lists
    # the pedal stage writes the pedal sensor (or a factory override constant) into s1
    ovr = [o for pc, src, o in find_pedal_override(tgt, s1) if src == A['pedal_in']]
    plain = [pc for pc, src in find_pedal_copy(tgt, s1) if src == A['pedal_in']]
    if len(ovr) + len(plain) != 1 and not stage_writes(tgt, s1, A['pedal_in']): return None
    return (p1, s1, l1), (p2, s2, l2), (ovr[0] if len(ovr) == 1 else None)


def stage_writes(tgt, dst, src):
    """some routine loads src and stores it to dst within a few instructions (a pedal stage of another shape)"""
    for la in range(0, len(tgt) - 4, 4):
        if u32(tgt, la) != dst: continue
        for pc in range(max(0, la - 1024), la, 2):
            w = u16(tgt, pc)
            if w >> 12 == 0xD and (pc & ~3) + 4 + (w & 0xFF) * 4 == la:
                for q in range(max(0, pc - 12), pc, 2):
                    v = u16(tgt, q)
                    if v >> 12 == 0xD:
                        l2 = (q & ~3) + 4 + (v & 0xFF) * 4
                        if l2 + 4 <= len(tgt) and u32(tgt, l2) == src: return True
    return False


def changed_ranges(a, b):
    out, st = [], None
    for i in range(len(a)):
        if a[i] != b[i]:
            if st is None or i > pv + 8:
                if st is not None: out.append((st, pv))
                st = i
            pv = i
    if st is not None: out.append((st, pv))
    return out


def run_test(test, rom_path, addresses_json):
    """run one emulator (tests/<test>) in this process -> (last line, [FAIL lines])"""
    import runpy, io, contextlib
    buf = io.StringIO(); old_argv, old_env = sys.argv, os.environ.get('NC_ADDRESSES')
    sys.argv = [test, rom_path]; os.environ['NC_ADDRESSES'] = addresses_json
    try:
        with contextlib.redirect_stdout(buf):
            runpy.run_path(os.path.join(REPO, 'tests', test), run_name='__main__')
    except SystemExit:
        pass
    except Exception as e:                                   # an emulator crash counts as a failure
        buf.write(f'\nERROR: {type(e).__name__}: {e}')
    finally:
        sys.argv = old_argv
        if old_env is None: os.environ.pop('NC_ADDRESSES', None)
        else: os.environ['NC_ADDRESSES'] = old_env
    lines = buf.getvalue().strip().splitlines() or ['no output']
    return lines[-1], [l for l in lines if l.startswith('FAIL') or l.startswith('ERROR')]


def run_port(ref_path, rom_path, cal, out=None, clutch=None, brake=None, allow_call_rate=False, defs_path=None, log=print):
    """Port the patches to `cal`. Returns a dict: ok, error, out, report, patches, defs, warnings, log (+ what was found,
    for issue_report())."""
    cal = cal.upper()
    lines, _out = [], log
    def L(msg):
        lines.append(str(msg)); _out(msg)
    state = {}
    fail = lambda e: {'ok': False, 'error': e, 'report': None, 'cal': cal, 'log': lines, 'A': state.get('A'),
                      'V': state.get('V'), 'warnings': state.get('W') or []}
    ref = open(ref_path, 'rb').read(); tgt = open(rom_path, 'rb').read()
    if len(ref) != 0x100000 or len(tgt) != 0x100000: return fail('both ROMs must be 1 MB')
    if not AD.is_cal(ref, REF): return fail('the reference is not an LFJ1EE ROM')
    if ref[REF['dwell_site']:REF['dwell_site'] + 26].hex().upper() != REF['dwell_orig']:
        return fail('the reference must be a STOCK LFJ1EE ROM (it has been patched)')
    out = out or os.path.join(REPO, 'patches', cal.lower())
    args = argparse.Namespace(clutch=clutch, brake=brake, allow_call_rate=allow_call_rate, out=out, state=state)
    log = L
    try:
        A, V, W, ram_hits = port(ref, tgt, cal, args, log)
    except Fail as e:
        return fail(str(e))
    build_rev = True
    if A.get('rev_problem'):
        W.append('Rev-match NOT built: ' + A['rev_problem'] + '.'); build_rev = False
    elif len(A['task_literals']) + len(A.get('task_literals2') or []) != 2:
        msg = (f'the pedal copy is called from {len(A["task_literals"]) + len(A.get("task_literals2") or [])} task list(s), not 2 as on LFJ1EE: it runs at a '
               f'different rate, so rev-match timings (hold time, damping - counted in calls) would be wrong.')
        if allow_call_rate:
            W.append(msg + ' Built anyway (allow call rate): measure the call rate before using rev-match.')
        else:
            W.append(msg + ' Rev-match NOT built (allow a different call rate only if you will measure and retune).'); build_rev = False
    if ram_hits and build_rev:
        hard = [h for h in ram_hits if h[2] == '32-bit literal']
        W.append('rev-match / ignition cut RAM (0xFFFFAC10-17, AC58, AC5C-6F, AC78-7F) appears to be referenced at: ' +
                 ', '.join(f'0x{a:08X} by {k} at 0x{p:05X}' for a, p, k in ram_hits) +
                 ' - check with tools/dis.py whether that is real code (data tables can look like mov.w).')
        if hard:
            W.append('Rev-match NOT built: a 32-bit literal reference to its RAM was found.'); build_rev = False
    W.append(('The clutch and brake addresses come' if build_rev else 'The clutch address (used by launch control and flat shift) comes')
             + ' from code similarity: CONFIRM on the car with RAM snapshots before relying on ' + ('them.' if build_rev else 'it.'))
    if build_rev:
        gbname = {c: n for c, n, _ in AD.GEARBOXES.values()}.get(A.get('gearbox'), 'gearbox')
        W.append(f'rev-match gearing (RPM per km/h) was calculated from this ROM\'s {gbname} ratios and final drive '
                 f'({", ".join(f"{k:g}" for k in A["gears"])}) assuming stock tyre size - check it against a datalog '
                 '(docs/rev-match.md) if you run different tyres.')
    # traction control: same task slot as rev-match, own RAM AC40-AC57
    tc_hits = A.pop('tc_ram_hits', [])
    build_tc = build_rev and bool(A.get('wheel_speeds'))
    if build_rev and not A.get('wheel_speeds'):
        W.append('Traction control NOT available: it needs the CAN wheel-speed buffer, which was not found.')
    if build_tc and tc_hits:
        W.append('traction-control RAM 0xFFFFAC40-57 appears to be referenced at: ' +
                 ', '.join(f'0x{a:08X} by {k} at 0x{p:05X}' for a, p, k in tc_hits) +
                 ' - check with tools/dis.py whether that is real code (data tables can look like mov.w).')
        if any(h[2] == '32-bit literal' for h in tc_hits):
            W.append('Traction control NOT available: a 32-bit literal reference to its RAM was found.'); build_tc = False
    if not build_rev:
        W.append('Traction control NOT available: it runs from the same task slot as rev-match.')
    A['tc_ok'] = build_tc
    # the overrun crackle is withdrawn (drive control's Ford burble takes its place): no patch file, no tables. Its
    # addresses (decel fuel cut, second spark term) are still found: drive control and flames hook the same places.
    build_ov = False
    if A.get('overrun_problem'):
        W.append('Drive control and flames NOT available: ' + A['overrun_problem'] + '.')
    # ---- write addresses + build
    os.makedirs(out, exist_ok=True)
    shc = not A.get('ford_problem')                  # rev-match only goes in with the shift controller (NC Patcher)
    A.pop('rev_problem', None); A.pop('overrun_problem', None); A.pop('ford_problem', None); missing = A.pop('extras_missing', {})
    addr_json = os.path.join(out, 'addresses.json')
    open(addr_json, 'w', encoding='utf-8').write(AD.to_json(A))
    IG = _load('build_igncut'); RV = _load('build_revmatch'); OV = _load('build_overrun')
    tmp = os.path.join(out, '_stock.bin'); open(tmp, 'wb').write(tgt)
    try:
        pi = IG.build(tmp, out, A=A)
        pr = RV.build(tmp, out, A=A) if build_rev else None     # emulator test only: NC Patcher builds rev-match
        po = OV.build(tmp, out, A=A) if build_ov else None
    finally:
        os.remove(tmp)
    defs_src = os.path.join(REPO, 'ncflash', 'lfj1ee_custom_tables.xml')
    defs = defs_path or os.path.join(out, f'{cal.lower()}_custom_tables.xml')
    txt = open(defs_src, encoding='utf-8').read().replace('(NC Flash / EcuFlash metadata format, LFJ1EE)', f'(NC Flash / EcuFlash metadata format, {cal})')
    if not (build_rev and shc):
        txt = '\n'.join(l for l in txt.splitlines() if 'DBW - ' not in l)
    if not build_ov:
        txt = '\n'.join(l for l in txt.splitlines() if 'Overrun - ' not in l)
    if not build_tc:
        txt = '\n'.join(l for l in txt.splitlines() if 'Traction Control - ' not in l)
    if 'torque' not in A['extras']:                  # traction control's torque-limit prototype
        txt = '\n'.join(l for l in txt.splitlines() if 'address="fd0f0"' not in l and 'name="tc_tqen"' not in l)
    if not A.get('wheel_speeds'):                    # clutch-slip protection needs the wheel speeds: not installed
        txt = '\n'.join(l for l in txt.splitlines() if 'Clutch Slip' not in l)
    open(defs, 'w', encoding='utf-8').write(txt)
    # ---- apply to a copy and emulate (in this process)
    patched = bytearray(tgt)
    for pth in [pi] + ([pr] if pr else []) + ([po] if po else []):
        d = open(pth, 'rb').read()
        for i in range(6, len(patched)): patched[i] ^= d[i]
    if build_tc:                      # no .patch file for TC (it shares the task slot): installed directly, on top
        TCB = _load('build_tc'); TCB.install(patched, {'EN': 1.0}, A=AD.dwell(A))
    test_rom = os.path.join(out, '_patched_for_tests.bin'); open(test_rom, 'wb').write(patched)
    test_json = os.path.join(out, '_addresses_for_tests.json'); open(test_json, 'w', encoding='utf-8').write(AD.to_json(AD.dwell(A)))
    results = {}
    try:
        for t in ['igncut_emu.py'] + (['revemu.py'] if pr else []) + (['overrun_emu.py'] if po else []) + (['tc_emu.py'] if build_tc else []):
            results[t] = run_test(t, test_rom, test_json)
            log(f'{t}: {results[t][0]}')
    finally:
        os.remove(test_rom); os.remove(test_json)
        if pr and os.path.exists(pr): os.remove(pr)
    rng = changed_ranges(tgt, patched)
    ok = all(v[0] == 'ALL PASS' for v in results.values())
    # ---- report
    R = [f'# Port report: {cal}', '', f'Generated {datetime.date.today()} from a stock {cal} ROM and the stock LFJ1EE reference.',
         '', f'**Emulators: {"ALL PASS" if ok else "FAILED - do not flash"}.**', '',
         '## Built', f'- `{os.path.basename(pi)}` - ignition-cut limiter, launch control, flat-foot shift']
    R.append('- rev-match base: emulator-tested; it goes in with the shift controller (NC Patcher), no .patch file' if pr
             else '- rev-match / shift controller: **not possible** (see warnings)')
    R.append('- overrun crackle: withdrawn (drive control\'s Ford burble takes its place)')
    R.append('- traction control: available (installed with NC Patcher or `scripts/build_tc.py`; no .patch file)' if build_tc
             else '- traction control: **not available** (see warnings)')
    R += [f'- `addresses.json` - the addresses below; `{os.path.basename(defs)}` - NC Flash / EcuFlash table definitions', '',
          '## Warnings and what you still have to do'] + [f'- {w}' for w in W]
    R += [''] + extras_section(A, missing)
    R += ['', '## Addresses', '| Name | LFJ1EE | ' + cal + ' | How found |', '|---|---|---|---|']
    for k in ('rpm', 'speed', 'pedal_in', 'pedal_out', 'clutch', 'brake', 'dwell_flag', 'spark_term', 'cruise_flag',
              'fuel_cut_rpm', 'factory_short_dwell'):
        v = V[k]; how = v.get('source', 'vote')
        how = f'{how}; {v["agree"]}/{v["mapped"]} references agree' if v['mapped'] else how
        R.append(f'| {k} | `0x{REF[k]:X}` | `0x{A[k]:X}` | {how} |')
    for k in ('ect', 'dfco_mult', 'spark2_term'):
        if A.get(k) is not None:
            v = V[k]; src = v.get('source', 'vote')
            how = f'{src}; {v["agree"]}/{v["mapped"]} references agree' if src in ('vote', 'site') else src
            R.append(f'| {k} | `0x{REF[k]:X}` | `0x{A[k]:X}` | {how} |')
    for k in ('dwell_site', 'spark_site', 'pedal_copy', 'crosscheck_lit', 'spark2_site', 'dfco_routine', 'dfco_lit'):
        R.append(f'| {k} | `0x{REF[k]:X}` | ' + (f'`0x{A[k]:X}`' if A.get(k) is not None else 'not found') + ' | code site |')
    if A.get('pedal_override') is not None:
        R.append(f'| pedal_override | - | `0x{A["pedal_override"]:X}` | calibration byte of the factory pedal override in the pedal copy |')
    if A.get('igncut_pedal'):
        R.append(f'| pedal for the flat-shift check | `0x{REF["pedal_in"]:X}` | `0x{A["igncut_pedal"]:X}` | vote (pedal sensor) |')
    R.append(f'| task_literals | {", ".join(f"`0x{x:X}`" for x in REF["task_literals"])} | {", ".join(f"`0x{x:X}`" for x in A["task_literals"])} | literals pointing to the pedal copy |')
    if A.get('pedal_copy2'):
        R.append(f'| pedal stage (path 1 source) | - | `0x{A["pedal_in"]:X}` | two-path software: what the first copy copies |')
        R.append(f'| pedal_copy2 | - | `0x{A["pedal_copy2"]:X}` | two-path software: second copy routine |')
        R.append(f'| pedal_in2 | - | `0x{A["pedal_in2"]:X}` | two-path software: processed value the second copy copies |')
        R.append(f'| task_literals2 | - | {", ".join(f"`0x{x:X}`" for x in A["task_literals2"])} | literal pointing to the second copy |')
    R.append(f'| id_offset | `0x{REF["id_offset"]:X}` | `0x{A["id_offset"]:X}` | calibration ID string |')
    R += ['', '## Bytes the patches change', ', '.join(f'`{a:05X}-{b:05X}`' for a, b in rng),
          '', '## Emulator output'] + [f'- `{t}`: {v[0]}' + (f' - failures: {v[1]}' if v[1] else '') for t, v in results.items()]
    steps = ['Confirm the ' + ('clutch and brake addresses' if pr else 'clutch address') + ' on the car (RAM snapshots).']
    if pr: steps.append('Set your gearing in the rev-match RPM-per-km/h table.')
    if po: steps.append('Overrun crackle is off by default: enable it and set Strength in NC Flash (docs/overrun.md).')
    steps += ['Add the table definitions to NC Flash / EcuFlash.', 'Apply the patches to your ROM.',
              'Full Flash, then test one feature at a time with a datalog (docs/ignition-cut.md' + (', docs/rev-match.md' if pr else '') + ').']
    R += ['', '## Next steps'] + [f'{i}. {t}' for i, t in enumerate(steps, 1)]
    report = os.path.join(out, 'PORT_REPORT.md')
    open(report, 'w', encoding='utf-8').write('\n'.join(R) + '\n')
    return {'ok': ok, 'error': None if ok else 'emulator failures - do not flash', 'out': out, 'report': report,
            'patches': [pi] + ([po] if po else []), 'defs': defs, 'warnings': W, 'addresses': addr_json,
            'A': A, 'V': V, 'cal': cal, 'log': lines, 'emulators': {t: v[0] for t, v in results.items()}}


# ---------------------------------------------------------------- the Ford-derived extras on an existing port
FORD_SECTION = '## Ford-derived extras'


def update_ford(ref_path, rom_path, folder, log=print):
    """add (or refresh) the Ford-derived extras' addresses in an existing port (folder/addresses.json, which keeps
    everything else, the COP coil addresses included) and its PORT_REPORT.md. -> None or the reason they can't be built"""
    ref = open(ref_path, 'rb').read(); tgt = open(rom_path, 'rb').read()
    p = os.path.join(folder, 'addresses.json')
    A = AD.from_json(open(p, encoding='utf-8').read())
    if not AD.is_cal(tgt, A): return f'{rom_path} is not a stock {A["cal"]} ROM'
    for k in AD.FORD_KEYS + ('cutchain_org',): A.pop(k, None)
    W = []
    why = port_ford(ref, tgt, A, log, W)
    old = open(p, encoding='utf-8').read()
    open(p, 'w', encoding='utf-8').write(AD.to_json(A) + ('\n' if old.endswith('\n') else ''))
    rp = os.path.join(folder, 'PORT_REPORT.md')
    if os.path.exists(rp):
        text = open(rp, encoding='utf-8').read()
        if FORD_SECTION in text:                                   # replace the old section (up to the next heading)
            head, rest = text.split(FORD_SECTION, 1)
            nxt = rest.find('\n## ')
            text = head.rstrip('\n') + '\n' + (rest[nxt:] if nxt >= 0 else '\n')
        sec = [FORD_SECTION, '']
        if why:
            sec.append(f'**Not available**: {why}. The shift controller, drive control (Ford burble, pedal smoothing, fuel-cut return), '
                       'launch pops, flames, heat guard and the per-firing dwell cut are not offered for this calibration. '
                       'Neither is rev-match (downshift blip, upshift hold, anti-stall): it runs only with the shift controller.')
        else:
            sec.append('Available (shift controller, drive control, launch pops, flames, heat guard, per-firing dwell cut).')
            sec += ['', '| Name | LFJ1EE | ' + A['cal'] + ' |', '|---|---|---|']
            sec += [f'| {k} | `0x{REF[k]:X}` | `0x{A[k]:X}` |' for k in AD.FORD_KEYS]
            sec.append(f'| per-firing dwell cut flash | `0xFB400` | `0x{A.get("cutchain_org", 0xFB400):X}` |')
        marker = '\n## Addresses'
        if marker in text: text = text.replace(marker, '\n' + '\n'.join(sec) + '\n' + marker, 1)
        else: text = text.rstrip('\n') + '\n\n' + '\n'.join(sec) + '\n'
        open(rp, 'w', encoding='utf-8').write(text)
    return why


EXTRA_NAMES = {'fan': 'radiator fan override', 'care': 'engine care', 'maps': '95 / 99 octane maps', 'switches': 'live switches',
               'ghost': 'ghost cam', 'tune': 'live tuning', 'gauge': 'temperature gauge scale', 'smooth': 'pedal smoothing (in drive control)',
               'torque': "torque reserve and fast spark, ECU torque in the datalog, traction control through the ECU's torque limit",
               'demand': 'torque-demand pedal', 'cutoff': 'fuel cutoff switch', 'inject': 'injector learning'}
EXTRA_SECTION = '## Live tab features, engine care and live tuning'


def extras_section(A, no):
    """the port report's lines on them"""
    return [EXTRA_SECTION, ''] + [f'- {n}: ' + ('available' if k in A['extras'] else f'**not available** ({no.get(k, "live switches are not available")})')
                                  for k, n in EXTRA_NAMES.items()]


def update_extras(ref_path, rom_path, folder, log=print):
    """add (or refresh) A['extras'] in an existing port (folder/addresses.json, everything else kept) and its section in
    PORT_REPORT.md. -> {feature: why not}"""
    ref = open(ref_path, 'rb').read(); tgt = open(rom_path, 'rb').read()
    p = os.path.join(folder, 'addresses.json'); old = open(p, encoding='utf-8').read(); A = AD.from_json(old)
    if not AD.is_cal(tgt, A): raise Fail(f'{rom_path} is not a stock {A["cal"]} ROM')
    A['extras'], no = port_extras(ref, tgt, A, log)
    open(p, 'w', encoding='utf-8').write(AD.to_json(A) + ('\n' if old.endswith('\n') else ''))
    rp = os.path.join(folder, 'PORT_REPORT.md')
    if os.path.exists(rp):
        text = open(rp, encoding='utf-8').read()
        if EXTRA_SECTION in text:
            head, rest = text.split(EXTRA_SECTION, 1); nxt = rest.find('\n## ')
            text = head.rstrip('\n') + '\n' + (rest[nxt:] if nxt >= 0 else '\n')
        sec = extras_section(A, no)
        marker = '\n## Addresses'
        if marker in text: text = text.replace(marker, '\n' + '\n'.join(sec) + '\n' + marker, 1)
        else: text = text.rstrip('\n') + '\n\n' + '\n'.join(sec) + '\n'
        open(rp, 'w', encoding='utf-8').write(text)
    return no


# ---------------------------------------------------------------- problem report for a GitHub issue
ISSUES_URL = 'https://github.com/Eddy0803/nc-mx5-patches/issues/new'
PATCH_NAMES = {'igncut': 'ignition cut', 'downshift_revmatch': 'rev-match', 'overrun': 'overrun'}


def needs_report(r):
    """True when a port stopped, failed its emulator tests, or left a patch out"""
    if not r.get('report') or not r.get('ok'): return True
    built = ' '.join(os.path.basename(p) for p in r.get('patches') or [])
    return any(k not in built for k in PATCH_NAMES)


def _private(text):
    """hide the user's name and home folder in paths"""
    home = os.path.expanduser('~'); user = os.path.basename(home)
    for h in {home, home.replace('\\', '/')}:
        text = re.sub(re.escape(h), '~', text, flags=re.I)
    text = re.sub(r'(?i)([a-z]:[\\/]+users[\\/]+)[^\\/\s]+', r'\1<user>', text)
    if len(user) > 2: text = re.sub(r'(?i)\b' + re.escape(user) + r'\b', '<user>', text)
    return text


def issue_report(r, tool='tools/port.py'):
    """(title, markdown) describing a port that didn't fully work. Contains no ROM bytes, file contents or paths."""
    cal = r.get('cal') or '?'; A = r.get('A') or {}; V = r.get('V') or {}
    gb = {c: n for c, n, _ in AD.GEARBOXES.values()}.get(A.get('gearbox'), 'not identified')
    built = [os.path.basename(p) for p in r.get('patches') or []]
    if not r.get('report'):
        outcome = f'**Stopped:** {r.get("error")}'; title = f'Port to {cal} stopped: {r.get("error")}'
    elif not r.get('ok'):
        outcome = '**Built, but the emulator tests FAILED.**'; title = f'Port to {cal}: emulator tests failed'
    else:
        missing = [n for k, n in PATCH_NAMES.items() if not any(k in b for b in built)]
        outcome = f'**Built, but not every patch:** {", ".join(missing)} not built.'; title = f'Port to {cal}: {", ".join(missing)} not built'
    if len(title) > 120: title = title[:117] + '...'
    out = [f'## Port problem: {cal}', '',
           f'- **Tool:** {tool}', f'- **Calibration:** {cal}', f'- **Gearbox:** {gb}', f'- **Outcome:** {outcome}']
    if built: out.append(f'- **Patches built:** {", ".join(built)}')
    if r.get('emulators'): out.append('- **Emulators:** ' + ', '.join(f'{t}: {v}' for t, v in r['emulators'].items()))
    warn = [w for w in r.get('warnings') or []]
    if warn: out += ['', '### Warnings'] + [f'- {w}' for w in warn]
    rows = []
    for k in ('id_offset', 'rpm', 'speed', 'pedal_in', 'pedal_out', 'clutch', 'brake', 'ect', 'dwell_flag', 'spark_term',
              'cruise_flag', 'fuel_cut_rpm', 'factory_short_dwell', 'dwell_site', 'spark_site', 'pedal_copy', 'crosscheck_lit',
              'pedal_override', 'dfco_routine', 'dfco_mult', 'spark2_site'):
        v = A.get(k); vote = V.get(k)
        how = f'{vote["agree"]}/{vote["mapped"]} references agree' if vote and vote.get('mapped') else ''
        if v is None and not vote: continue
        rows.append(f'| {k} | ' + (f'`0x{v:X}`' if isinstance(v, int) else 'not found') + f' | {how} |')
    if rows: out += ['', '### What was found', '| Item | Address | Votes |', '|---|---|---|'] + rows
    if A.get('task_literals') is not None:
        out.append(f'\nPedal-copy task literals: {len(A["task_literals"])}')
    log = '\n'.join(r.get('log') or [])
    if log: out += ['', '### Port log', '```', log, '```']
    out += ['', '_Generated by NC Patcher / tools/port.py. It contains no ROM data, file contents or paths. Please don\'t attach '
            'your ECU read: it contains data specific to your car._']
    return _private(title), _private('\n'.join(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ref', required=True, help='stock LFJ1EE ROM (the reference)')
    ap.add_argument('--rom', required=True, help='your stock ROM')
    ap.add_argument('--cal', required=True, help='your calibration ID, e.g. LFZZE0')
    ap.add_argument('--clutch'); ap.add_argument('--brake')
    ap.add_argument('--allow-call-rate', action='store_true',
                    help='build rev-match even though the pedal copy is not called from exactly 2 task lists')
    ap.add_argument('--out', help='output folder (default patches/<cal>)')
    ap.add_argument('--ford-only', action='store_true',
                    help='only add the Ford-derived extras\' addresses to an existing port (keeps the rest of addresses.json)')
    ap.add_argument('--extras-only', action='store_true',
                    help='only add the fan / engine care / octane map / live switch / ghost cam / live tuning / gauge scale / pedal smoothing addresses to an existing port')
    a = ap.parse_args()
    cal = a.cal.upper()
    if a.extras_only:
        no = update_extras(a.ref, a.rom, a.out or os.path.join(REPO, 'patches', cal.lower()))
        for k, n in EXTRA_NAMES.items(): print(f'{n}: ' + (f'NOT available - {no[k]}' if k in no else 'available'))
        sys.exit(0)
    if a.ford_only:
        why = update_ford(a.ref, a.rom, a.out or os.path.join(REPO, 'patches', cal.lower()))
        print('Ford-derived extras: ' + (f'NOT available - {why}' if why else 'available'))
        sys.exit(0)
    defs = None if a.out else os.path.join(REPO, 'ncflash', f'{cal.lower()}_custom_tables.xml')
    r = run_port(a.ref, a.rom, cal, a.out, a.clutch, a.brake, a.allow_call_rate, defs)
    if needs_report(r):
        title, body = issue_report(r)
        rp = os.path.abspath(f'port_problem_{cal.lower()}.md')
        open(rp, 'w', encoding='utf-8').write(f'# {title}\n\n{body}\n')
        print(f'\nA problem report you can post as a GitHub issue (no ROM data in it - read it first): {rp}')
        print(f'Post it at {ISSUES_URL} (paste the report, or drag the file in).')
    if r.get('report') is None:
        print(f'\nSTOPPED: {r["error"]}\nNothing was written. See docs/porting-with-claude.md for doing this step by hand.')
        sys.exit(1)
    print(f'\n{"OK" if r["ok"] else "EMULATOR FAILURES"} - wrote {r["out"]} (PORT_REPORT.md, addresses.json, patches) and {r["defs"]}')
    for w in r['warnings']: print(' !', w)
    sys.exit(0 if r['ok'] else 2)


if __name__ == '__main__':
    main()
