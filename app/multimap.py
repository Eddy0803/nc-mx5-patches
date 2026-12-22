"""95 / 99 octane maps in one file.

Two sets of the 16 (newer software: 18) fuel and timing tables. The factory tables are the 95 map; the 99 map is a second set in free flash.
The choice is made on the Live switches tab and kept in keep-alive RAM until it's changed.

How (LFJ1EE addresses; the others' are in scripts/addrs.py): every one of the tables is read through the factory 3D lookup 0x20DC, whose address sits in five literals. Those
point at GATE here: while the map in use is 99 it swaps the table's descriptor for the 99 one, then goes on to 0x20DC.
Any other table, and any map word that isn't exactly the 99 code, passes through unchanged.

RAM FFFF3C40-3C4B (after the live switches' block; not tied to the file. A flashing tool whose loader overwrites that RAM
clears the choice: then the ECU is on 95 and says the memory was lost):
  +0 u32 REQ map asked for   +4 u32 ACT map in use   +8 u8 arm   +9 u8 arm timer   +A u8 light-throttle count
  +B u8 memory lost
TASK (in front of live switches' task, every ~5.5 ms) checks the words and makes a change: at once with the engine
stopped, otherwise after the pedal has been below 10 % for 36 calls (~0.2 s).

Private mode $01 PIDs, in front of the live switches' pointers: D9 arm (the PID right after it may change something),
D8 use 95, CD use 99, CF status (no command follows the arm PID, so a scan through every PID changes nothing).
D8 / CD / CF answer one byte: bit 0 = 99 in use, bit 1 = 99 asked for, bit 2 = memory
lost, bits 4-7 = 1 (version).

Flash: 99 set 0xE8000-0xEAFFF (18 tables: -0xEBFFF; the descriptors, then the data), code 0xFBC00-0xFBFFF. Needs the live switches.
"""
import os, struct
from collections import namedtuple
from types import SimpleNamespace

import livesw as LS
import sh2text

OB, AD = LS.OB, LS.AD
Tab = namedtuple('Tab', 'name group desc data cells scaling rows cols axis_y axis_x')
SPARK = ('Spark Target | High Fuel Demand, High-Det, IMRC', 'Spark Target | High Fuel Demand, High-Det',
         'Spark Target | Low Fuel Demand, High-Det, IMRC', 'Spark Target | Low Fuel Demand, High-Det',
         'Spark Target | High Fuel Demand, Low-Det, IMRC', 'Spark Target | High Fuel Demand, Low-Det',
         'Spark Target | Low Fuel Demand, Low-Det, IMRC', 'Spark Target | Low Fuel Demand, Low-Det ')
LIMIT = ('Spark Limit | OL', 'Spark Limit | CL', 'Spark Limit | IMRC', 'Spark Limit - VCT Add | VCT > 5')
_WOT, _LOW = 'Fuel Target OL | APP Above WOT Threshold, ', 'Fuel Target OL | APP Below WOT Threshold, '
FUEL4 = (_WOT + 'High Det', _WOT + 'Low Det', _LOW + 'Low Det', _LOW + 'High Det')
FUEL6 = (_WOT + 'Special WIP', _WOT + 'High Det', _WOT + 'Low Det', _LOW + 'Special WIP', _LOW + 'Low Det', _LOW + 'High Det')   # newer software
CATEGORY = '99 octane map'
VERSION = 1
REQ, ACT = 0xFFFF3C40, 0xFFFF3C44
CODE95, CODE99 = 0x3935C6CA, 0x3939C6C6
PID_ARM, PID_95, PID_99, PID_STATUS = 0xD9, 0xD8, 0xCD, 0xCF
ARM_CALLS, HOLD_CALLS, PEDAL_MAX, RPM_STOPPED = 20, 36, 10, 100
u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]


def supported(A):
    return AD.extra(A, 'maps') is not None


def _where(A):
    x = AD.extra(A, 'maps')
    names = [(n, 'spark') for n in SPARK] + [(n, 'limit') for n in LIMIT] + [(n, 'fuel') for n in (FUEL4 if len(x['tables']) == 16 else FUEL6)]
    T = [Tab('99 octane | ' + n, g, desc, data, r * c, f'{data}_LAMBDA' if g == 'fuel' else str(data), r, c, ay, ax)
         for (n, g), (desc, data, r, c, ay, ax) in zip(names, x['tables'], strict=True)]
    alt, area = x['alt'], 0xFBC00
    N = SimpleNamespace(TABLES=T, LOOKUP=x['lookup'], LOOKUP_LITS=x['lits'], ALT=alt, DATA0=alt + 20 * len(T), ALT_SIZE=4 * sum(t.cells for t in T),
                        AREA=area, AREA_END=area + 0x400, PREV_SUP=area, PREV_DATA=area + 4, PREV_TASK=area + 8, VER=area + 12, CODE=area + 16)
    N.ALT_END = max(alt + 0x3000, (N.DATA0 + N.ALT_SIZE + 0xFFF) & ~0xFFF)
    N.new_desc = lambda i: alt + 20 * i
    N.new_data = lambda i: N.DATA0 + 4 * sum(t.cells for t in T[:i])
    assert not any(a < e2 and a2 < e for a, e in LS.LY.FLASH.values() for a2, e2 in ((alt, N.ALT_END), (area, N.AREA_END))), \
        'multimap flash overlaps a public patch'
    return N


where = AD.by_extra('maps', _where)             # this calibration's tables and addresses (scripts/addrs.py)


# ---------------------------------------------------------------- ECU code
SRC = r'''
; =============== GATE: in place of the 3D lookup. r4 = descriptor, fr4 / fr5 = inputs. Uses r0-r3
GATE:
    li     r0,ACT
    mov.l  @r0,r1
    li     r0,CODE99
    cmp/eq r0,r1
    bf     g_go
    li     r2,PAIRS
    mov    #NPAIRS,r3
g_1:
    mov.l  @r2+,r0
    cmp/eq r4,r0
    bt     g_hit
    add    #4,r2
    dt     r3
    bf     g_1
    bra    g_go
    nop
g_hit:
    mov.l  @r2,r4
g_go:
    li     r0,LOOKUP
    jmp    @r0
    nop
    .pool

; =============== TASK: in the pedal-copy chain, in front of live switches. Uses r0-r3, fr0, fr1, fpul
TASK:
    stc    sr,r0
    mov.l  r0,@-r15
    or     #0xF0,r0
    ldc    r0,sr
    li     r2,REQ
    mov.b  @(9,r2),r0           ; arm timer
    tst    r0,r0
    bt     t_0
    add    #-1,r0
    mov.b  r0,@(9,r2)
t_0:
    li     r1,CODE95
    li     r3,CODE99
    mov.l  @r2,r0
    cmp/eq r1,r0
    bt     t_req
    cmp/eq r3,r0
    bt     t_req
    mov.l  r1,@r2               ; no valid choice in memory: 95, and say so
    mov.l  r1,@(4,r2)
    mov    #1,r0
    mov.b  r0,@(11,r2)
    bra    t_zero
    nop
t_req:
    mov.l  @(4,r2),r0
    cmp/eq r3,r0
    bt     t_act
    mov.l  r1,@(4,r2)           ; anything but 99 in use is 95: make the word say it
t_act:
    mov.l  @r2,r0
    mov.l  @(4,r2),r1
    cmp/eq r0,r1
    bt     t_zero               ; nothing to change
    li     r1,RPM
    .word  0xF018               ; fmov.s @r1,fr0
    .word  0xF004               ; fcmp/eq fr0,fr0 : not a number -> wait
    bf     t_zero
    mov    #RPM_STOPPED,r0
    .word  0x405A               ; lds   r0,fpul
    .word  0xF12D               ; float fpul,fr1
    .word  0xF105               ; fcmp/gt fr0,fr1 : engine stopped
    bt     t_apply
    li     r1,PEDAL
    .word  0xF018
    mov    #PEDAL_MAX,r0
    .word  0x405A
    .word  0xF12D
    .word  0xF105               ; pedal below the limit (not a number: no)
    bf     t_zero
    mov.b  @(10,r2),r0
    extu.b r0,r0
    add    #1,r0
    mov.b  r0,@(10,r2)
    mov    #HOLD_CALLS,r1
    cmp/hs r1,r0
    bf     t_out
t_apply:
    mov.l  @r2,r0
    mov.l  r0,@(4,r2)
t_zero:
    mov    #0,r0
    mov.b  r0,@(10,r2)
t_out:
    mov.l  @r15+,r0
    ldc    r0,sr
    li     r1,PREV_TASK
    mov.l  @r1,r1
    jmp    @r1
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for our four, else on to what the pointer held
SUP:
    exts.b r5,r0
    cmp/eq #S_ARM,r0
    bt     s_y
    cmp/eq #S_95,r0
    bt     s_y
    cmp/eq #S_99,r0
    bt     s_y
    cmp/eq #S_ST,r0
    bt     s_y
    li     r1,PREV_SUP
    mov.l  @r1,r1
    jmp    @r1
    nop
s_y:
    rts
    mov    #0,r0

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes written. Uses r0-r3, r7
DATA:
    li     r2,REQ
    exts.b r4,r0
    cmp/eq #S_ARM,r0
    bt     d_arm
    cmp/eq #S_ST,r0
    bt     d_st
    cmp/eq #S_95,r0
    bt     d_95
    cmp/eq #S_99,r0
    bt     d_99
    mov    #0,r0
    mov.b  r0,@(8,r2)           ; any other PID disarms
    li     r1,PREV_DATA
    mov.l  @r1,r1
    jmp    @r1
    nop
d_arm:
    mov    #ARM_CALLS,r0
    mov.b  r0,@(9,r2)
    mov    #0x5A,r0
    mov.b  r0,@(8,r2)
    mov    #1,r0
    rts
    mov.b  r0,@r5
d_95:
    li     r3,CODE95
    bra    d_cmd
    nop
d_99:
    li     r3,CODE99
d_cmd:
    stc    sr,r7                ; the engine task reads these words too
    mov    r7,r0
    or     #0xF0,r0
    ldc    r0,sr
    mov.b  @(9,r2),r0
    tst    r0,r0
    bt     d_no                 ; the arm expired
    mov.b  @(8,r2),r0
    cmp/eq #0x5A,r0
    bf     d_no
    mov.l  r3,@r2
    mov    #0,r0
    mov.b  r0,@(10,r2)
    mov.b  r0,@(11,r2)          ; the user has chosen: memory no longer lost
d_no:
    ldc    r7,sr
d_st:
    mov    #0,r0
    mov.b  r0,@(8,r2)           ; disarm
    li     r0,CODE99
    mov    #0x10,r1             ; version 1
    mov.l  @(4,r2),r3
    cmp/eq r0,r3
    bf     d_s1
    add    #1,r1
d_s1:
    mov.l  @r2,r3
    cmp/eq r0,r3
    bf     d_s2
    add    #2,r1
d_s2:
    mov.b  @(11,r2),r0
    cmp/eq #1,r0
    bf     d_s3
    add    #4,r1
d_s3:
    mov.b  r1,@r5
    rts
    mov    #1,r0
    .pool
PAIRS:
'''


def _assemble(A):
    N = where(A)
    s8 = lambda p: p - 256
    src = SRC + ''.join(f'    .long {t.desc},{N.new_desc(i)}\n' for i, t in enumerate(N.TABLES))
    code, L = sh2text.assemble(src, N.CODE, dict(
        ACT=ACT, REQ=REQ, CODE95=CODE95, CODE99=CODE99, NPAIRS=len(N.TABLES), LOOKUP=N.LOOKUP, RPM=A['rpm'], PEDAL=A['pedal_in'],
        RPM_STOPPED=RPM_STOPPED, PEDAL_MAX=PEDAL_MAX, HOLD_CALLS=HOLD_CALLS, ARM_CALLS=ARM_CALLS, PREV_TASK=N.PREV_TASK,
        PREV_SUP=N.PREV_SUP, PREV_DATA=N.PREV_DATA, S_ARM=s8(PID_ARM), S_95=s8(PID_95), S_99=s8(PID_99), S_ST=s8(PID_STATUS)))
    assert L['PAIRS'] % 4 == 0 and N.CODE + len(code) <= N.AREA_END, f'multimap code ends 0x{N.CODE + len(code):05X}'
    return code, L


assemble = AD.by_extra('maps', _assemble)


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    if not supported(A): return False
    N, L = where(A), assemble(A)[1]
    return rom[N.VER] == VERSION and all(u32(rom, a) == L['GATE'] for a in N.LOOKUP_LITS)


def _task_cands(A):
    """every pointer in the pedal-copy chain that can call live switches' task (as livesw._task_pointers)"""
    return list(A.get('task_literals') or []) + [LS.TC.TBL['NEXT'], LS.RI.TASK_NEXT, 0xFCC70]


def read_alt(rom, A=None):
    """the 99 set's values, in the tables' order"""
    N = where(A or AD.bundled(rom))
    return bytes(rom[N.DATA0:N.DATA0 + N.ALT_SIZE])


def _set_95(rom, A=None):
    return b''.join(bytes(rom[t.data:t.data + 4 * t.cells]) for t in where(A or AD.bundled(rom)).TABLES)


def copy_95(rom, A=None):
    """overwrite the 99 set with the 95 one"""
    N = where(A or AD.bundled(rom))
    rom[N.DATA0:N.DATA0 + N.ALT_SIZE] = _set_95(rom, A)


def differs(rom, A=None):
    """the 99 set is not just a copy of the 95 one"""
    return read_alt(rom, A) != _set_95(rom, A)


def flash_note(rom):
    """what to tell the user after this file was flashed ('' for a file without multimap). The ECU can't tell that another
    file, and maybe another fuel, came in between: it uses the last choice it remembers"""
    if len(rom) < 0x100000 or not installed(rom): return ''
    return ('This file has the 95 and 99 octane maps, and the ECU remembers the last one chosen, even from before this '
            'flash. Before you drive: check that Fuel map under Live switches matches the fuel in the tank.')


ROMDROP_SHORT = 'NOT AVAILABLE: this file has RomDrop in it'
ROMDROP_NOTE = ("The 95 / 99 octane maps can't go into this file, because it has RomDrop in it.\n\nRomDrop uses the same fuel and "
                'timing tables. To use the 95 / 99 maps, start from a file without RomDrop.')


def blocked(rom, A):
    """the calibration can take the maps, but this file can't: RomDrop is in it"""
    return bool(rom) and supported(A) and LS.romdrop_in(rom)


def _why_not(rom, A, alt):
    """why multimap can't go in this file, or None"""
    if not supported(A): return 'not available for this calibration'
    N = where(A)
    if blocked(rom, A): return 'this file has RomDrop in it, which uses the same fuel and timing tables'
    if not LS.installed(rom, A): return 'it needs the live switches in the file'
    for a in N.LOOKUP_LITS:
        if u32(rom, a) != N.LOOKUP: return f'the table lookup at 0x{a:05X} is already changed (another patch)'
    for t in N.TABLES:
        rows, cols = struct.unpack_from('>2H', rom, t.desc)
        if rows * cols != t.cells or u32(rom, t.desc + 12) != t.data or u32(rom, t.desc + 16) != 0:
            return f'the table descriptor at 0x{t.desc:05X} is not the expected one'
    for a, e in ((N.ALT, N.ALT_END), (N.AREA, N.AREA_END)):
        if any(b != 0xFF for b in rom[a:e]): return f'flash 0x{a:05X}-0x{e - 1:05X} is not empty'
    if len(alt) != N.ALT_SIZE: return f'the 99 set has the wrong size ({len(alt)} bytes)'
    if any(v != v or abs(v) > 1e6 for v in struct.unpack(f'>{N.ALT_SIZE // 4}f', alt)):
        return 'a value in the 99 set is not a number'
    return None


def install(rom, A, alt=None):
    """alt = the 99 set to put in (read_alt of an earlier file); None: a copy of the 95 set"""
    if not supported(A): raise ValueError('99 octane map not installed: not available for this calibration')
    N = where(A)
    if installed(rom, A):
        if alt is None: alt = read_alt(rom, A)
        tmp = bytearray(rom); remove(tmp, A)
    else:
        tmp = bytearray(rom)
    fresh = alt is None
    if fresh: alt = _set_95(tmp, A)
    why = _why_not(tmp, A, alt)
    ptrs = [] if why else LS._task_pointers_any(tmp, A, LS.assemble(A)[1])
    if not why and not ptrs: why = 'the live switches task is not in the pedal-copy chain'
    if why: raise ValueError(f'99 octane map not installed: {why}')
    code, L = assemble(A)
    for i, t in enumerate(N.TABLES):
        tmp[N.new_desc(i):N.new_desc(i) + 20] = tmp[t.desc:t.desc + 12] + struct.pack('>I', N.new_data(i)) + tmp[t.desc + 16:t.desc + 20]
    tmp[N.DATA0:N.DATA0 + N.ALT_SIZE] = alt
    tmp[N.PREV_SUP:N.PREV_SUP + 8] = tmp[OB.ORIG_SUP:OB.ORIG_SUP + 8]
    tmp[N.PREV_TASK:N.PREV_TASK + 4] = tmp[ptrs[0]:ptrs[0] + 4]
    tmp[N.VER] = VERSION
    tmp[N.CODE:N.CODE + len(code)] = code
    tmp[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    for p in ptrs: tmp[p:p + 4] = struct.pack('>I', L['TASK'])
    for a in N.LOOKUP_LITS: tmp[a:a + 4] = struct.pack('>I', L['GATE'])
    rom[:] = tmp
    return [f'95 / 99 octane maps: {len(N.TABLES)} fuel and timing tables, switched from the live switches; the 99 set is '
            + ('a copy of the 95 set' if fresh else 'kept from this file')]


def remove(rom, A=None):
    """put back every pointer and literal; erase both areas (the 99 tune with them). -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    L = assemble(A)[1]
    for a in N.LOOKUP_LITS: rom[a:a + 4] = struct.pack('>I', N.LOOKUP)
    rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    for p in _task_cands(A):
        if u32(rom, p) == L['TASK']: rom[p:p + 4] = rom[N.PREV_TASK:N.PREV_TASK + 4]
    for a, e in ((N.ALT, N.ALT_END), (N.AREA, N.AREA_END)): rom[a:e] = b'\xFF' * (e - a)
    return True


def _cpu0():
    """the SH-2E emulator with what the factory 3D lookup (0x20DC) and our code use"""
    E = LS._load('tests/sh2emu.py', 'sh2emu')
    CPU, f2b, b2f = E.CPU, E.f2b, E.b2f

    class XCPU(CPU):
        FPUL = 0
        def step(self, pc, slot=False):
            op = struct.unpack_from('>H', self.rom, pc)[0]; n, m = (op >> 8) & 15, (op >> 4) & 15
            if op & 0xF0FF == 0x4022: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', self.PR)); return pc + 2
            if op & 0xF0FF == 0x4026: self.PR = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x400B: t = self.r[n]; self.PR = pc + 4; self.step(pc + 2, True); return t
            if op >> 12 == 0xB:
                d = op & 0xFFF; d = d - 4096 if d & 0x800 else d; self.PR = pc + 4; self.step(pc + 2, True); return pc + 4 + d * 2
            if op >> 8 == 0xC8: self.T = int((self.r[0] & (op & 0xFF)) == 0); return pc + 2
            if op >> 8 == 0xC9: self.setr(0, self.r[0] & (op & 0xFF)); return pc + 2
            if op >> 8 == 0xCB: self.setr(0, self.r[0] | (op & 0xFF)); return pc + 2
            if op & 0xF00F == 0xF004: self.T = int(self.fr[n] == self.fr[m]); return pc + 2
            if op & 0xF0FF == 0x4011: self.T = int(self.s32(self.r[n]) >= 0); return pc + 2
            if op & 0xF0FF == 0x4015: self.T = int(self.s32(self.r[n]) > 0); return pc + 2
            if op >> 12 == 0x5: self.setr(n, struct.unpack('>I', self.mem(self.r[m] + (op & 15) * 4, 4))[0]); return pc + 2
            if op >> 12 == 0x1: self.wmem(self.r[n] + (op & 15) * 4, struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x2002: self.wmem(self.r[n], struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x2006: v = self.r[m]; self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', v)); return pc + 2
            if op & 0xF00F == 0x6006:
                v = struct.unpack('>I', self.mem(self.r[m], 4))[0]
                if n != m: self.setr(m, self.r[m] + 4)
                self.setr(n, v); return pc + 2
            if op >> 8 in (0x8D, 0x8F):
                dd = op & 0xFF; dd = dd - 256 if dd & 0x80 else dd
                take = self.T == (1 if op >> 8 == 0x8D else 0)
                self.step(pc + 2, True); return pc + 4 + dd * 2 if take else pc + 4
            if op & 0xF00F == 0xF00B: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], f2b(self.fr[m])); return pc + 2
            if op & 0xF00F == 0xF009: self.setf(n, b2f(self.mem(self.r[m], 4))); self.setr(m, self.r[m] + 4); return pc + 2
            if op & 0xF00F == 0xF00E: self.setf(n, self.fr[n] + self.fr[0] * self.fr[m]); return pc + 2     # fmac
            if op in (0x0018, 0x0008): self.T = int(op == 0x0018); return pc + 2
            if op & 0xF00F == 0x3008: self.setr(n, self.r[n] - self.r[m]); return pc + 2
            if op & 0xF0FF == 0xF04D: self.setf(n, -self.fr[n]); return pc + 2                          # fneg
            if op & 0xF0FF == 0x4001: self.T = self.r[n] & 1; self.setr(n, self.r[n] >> 1); return pc + 2   # shlr
            if op & 0xF0FF == 0x4000: self.T = self.r[n] >> 31; self.setr(n, self.r[n] << 1); return pc + 2  # shll
            if op & 0xF0FF == 0x4009: self.setr(n, self.r[n] >> 2); return pc + 2                        # shlr2
            if op & 0xF0FF == 0x4018: self.setr(n, self.r[n] << 8); return pc + 2                        # shll8
            if op & 0xF0FF == 0x4028: self.setr(n, self.r[n] << 16); return pc + 2                       # shll16
            if op & 0xF00F == 0x600E: self.setr(n, self.sx8(self.r[m] & 0xFF)); return pc + 2           # exts.b
            if op & 0xF00F == 0x600F: w = self.r[m] & 0xFFFF; self.setr(n, w - 65536 if w & 0x8000 else w); return pc + 2
            if op & 0xF00F == 0x200D: self.setr(n, ((self.r[n] >> 16) | (self.r[m] << 16)) & 0xFFFFFFFF); return pc + 2  # xtrct
            if op & 0xF00F == 0x0007: self.MACL = (self.s32(self.r[n]) * self.s32(self.r[m])) & 0xFFFFFFFF; return pc + 2
            if op & 0xF0FF == 0x001A: self.setr(n, getattr(self, 'MACL', 0)); return pc + 2
            if op & 0xF00F == 0x300C: self.setr(n, self.r[n] + self.r[m]); return pc + 2
            if op & 0xF00F == 0x200B: self.setr(n, self.r[n] | self.r[m]); return pc + 2
            if op & 0xF00F == 0x200A: self.setr(n, self.r[n] ^ self.r[m]); return pc + 2
            if op & 0xF00F == 0x6007: self.setr(n, ~self.r[m]); return pc + 2
            if op & 0xF00F == 0x600B: self.setr(n, -self.r[m]); return pc + 2
            if op & 0xF00F == 0x0004: self.wmem(self.r[0] + self.r[n], bytes([self.r[m] & 0xFF])); return pc + 2
            if op & 0xF00F == 0x0005: self.wmem(self.r[0] + self.r[n], struct.pack('>H', self.r[m] & 0xFFFF)); return pc + 2
            if op & 0xF00F == 0x0006: self.wmem(self.r[0] + self.r[n], struct.pack('>I', self.r[m])); return pc + 2
            if op & 0xF00F == 0x000C: self.setr(n, self.sx8(self.mem(self.r[0] + self.r[m], 1)[0])); return pc + 2
            if op & 0xF00F == 0x000D:
                w = struct.unpack('>H', self.mem(self.r[0] + self.r[m], 2))[0]; self.setr(n, w - 65536 if w & 0x8000 else w); return pc + 2
            if op & 0xF00F == 0x000E: self.setr(n, struct.unpack('>I', self.mem(self.r[0] + self.r[m], 4))[0]); return pc + 2
            # integer division / carry ops used by the factory table lookups (0x20DC, 0x2068)
            M32 = 0xFFFFFFFF
            if op & 0xF00F == 0x2007:                                                                   # div0s
                self.Q = self.r[n] >> 31; self.M = self.r[m] >> 31; self.T = int(self.Q != self.M); return pc + 2
            if op == 0x0019: self.Q = self.M = self.T = 0; return pc + 2                                 # div0u
            if op & 0xF00F == 0x3004:                                                                   # div1 Rm,Rn
                oq = self.Q; self.Q = self.r[n] >> 31; rn = ((self.r[n] << 1) | self.T) & M32; rm = self.r[m]
                if (oq == 0) == (self.M == 0):
                    t0 = rn; rn = (rn - rm) & M32; t1 = int(rn > t0)
                    self.Q = (t1 if self.Q == 0 else int(t1 == 0)) if self.M == 0 else (int(t1 == 0) if self.Q == 0 else t1)
                else:
                    t0 = rn; rn = (rn + rm) & M32; t1 = int(rn < t0)
                    self.Q = (int(t1 == 0) if self.Q == 0 else t1) if self.M == 1 else (t1 if self.Q == 0 else int(t1 == 0))
                self.setr(n, rn); self.T = int(self.Q == self.M); return pc + 2
            if op & 0xF0FF == 0x4024: t = self.r[n] >> 31; self.setr(n, (self.r[n] << 1) | self.T); self.T = t; return pc + 2   # rotcl
            if op & 0xF0FF == 0x4025: t = self.r[n] & 1; self.setr(n, (self.r[n] >> 1) | (self.T << 31)); self.T = t; return pc + 2  # rotcr
            if op & 0xF00F == 0x300A:                                                                   # subc
                v = self.r[n] - self.r[m] - self.T; self.T = int(v < 0); self.setr(n, v); return pc + 2
            if op & 0xF00F == 0x300E:                                                                   # addc
                v = self.r[n] + self.r[m] + self.T; self.T = int(v > M32); self.setr(n, v); return pc + 2
            if op & 0xF0FF == 0x4012: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', getattr(self, 'MACL', 0))); return pc + 2
            if op & 0xF0FF == 0x4016: self.MACL = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x4002: self.setr(n, self.r[n] - 4); self.wmem(self.r[n], struct.pack('>I', getattr(self, 'MACH', 0))); return pc + 2
            if op & 0xF0FF == 0x4006: self.MACH = struct.unpack('>I', self.mem(self.r[n], 4))[0]; self.setr(n, self.r[n] + 4); return pc + 2
            if op & 0xF0FF == 0x400A: self.MACH = self.r[n]; return pc + 2
            if op & 0xF0FF == 0x401A: self.MACL = self.r[n]; return pc + 2
            if op & 0xF0FF == 0x000A: self.setr(n, getattr(self, 'MACH', 0)); return pc + 2
            s16 = lambda v: (v & 0xFFFF) - 0x10000 if v & 0x8000 else v & 0xFFFF
            if op & 0xF00F == 0x200F: self.MACL = (s16(self.r[n]) * s16(self.r[m])) & M32; return pc + 2        # muls.w
            if op & 0xF00F == 0x200E: self.MACL = ((self.r[n] & 0xFFFF) * (self.r[m] & 0xFFFF)) & M32; return pc + 2  # mulu.w
            if op & 0xF00F == 0x300D:                                                                   # dmuls.l
                v = self.s32(self.r[n]) * self.s32(self.r[m]); self.MACL = v & M32; self.MACH = (v >> 32) & M32; return pc + 2
            if op & 0xF00F == 0x3005:                                                                   # dmulu.l
                v = self.r[n] * self.r[m]; self.MACL = v & M32; self.MACH = (v >> 32) & M32; return pc + 2
            if op & 0xF00F == 0x600A: v = 0 - self.r[m] - self.T; self.T = int(v < 0); self.setr(n, v); return pc + 2   # negc
            if op & 0xF00F == 0x6009: v = self.r[m]; self.setr(n, ((v << 16) | (v >> 16)) & M32); return pc + 2      # swap.w
            if op & 0xF00F == 0x6008: v = self.r[m]; self.setr(n, (v & 0xFFFF0000) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF)); return pc + 2
            if op & 0xF0FF == 0x4021: self.T = self.r[n] & 1; self.setr(n, self.s32(self.r[n]) >> 1); return pc + 2  # shar
            if op & 0xF0FF == 0x4020: self.T = self.r[n] >> 31; self.setr(n, self.r[n] << 1); return pc + 2         # shal
            if op & 0xF0FF == 0x4010: self.setr(n, self.r[n] - 1); self.T = int(self.r[n] == 0); return pc + 2       # dt
            if op & 0xF0FF == 0x4F5A or op & 0xF0FF == 0x405A: self.FPUL = self.r[n]; return pc + 2
            if op & 0xF0FF == 0xF03D: self.FPUL = int(self.fr[n]) & M32; return pc + 2
            if op & 0xF0FF == 0x005A: self.setr(n, self.FPUL); return pc + 2
            if op & 0xF0FF == 0xF02D: self.setf(n, float(self.s32(self.FPUL))); return pc + 2
            return super().step(pc, slot)
        def call(self, a, stop_at=None):
            self.PR = 0xDEAD0; pc = a; k = 0
            if not hasattr(self, 'Q'): self.Q = self.M = 0
            while pc != 0xDEAD0:
                pc = self.step(pc); k += 1; assert k < 20000, 'runaway'
            return self
    return XCPU


def _cpu():
    """the emulator with what the factory lookup, live switches and our code use"""
    X0 = _cpu0()

    class X(X0):
        Q = M = 0

        def step(self, pc, slot=False):
            op = struct.unpack_from('>H', self.rom, pc)[0]; n, m = (op >> 8) & 15, (op >> 4) & 15
            if op & 0xF0FF == 0x0002: self.setr(n, getattr(self, 'SR', 0)); return pc + 2
            if op & 0xF0FF == 0x400E: self.SR = self.r[n] & 0x3F3; return pc + 2
            if op & 0xF00F == 0x6004:
                self.setr(n, self.sx8(self.mem(self.r[m], 1)[0]))
                if n != m: self.setr(m, self.r[m] + 1)
                return pc + 2
            if op & 0xF00F == 0xF003:
                self.setf(n, self.fr[n] / self.fr[m] if self.fr[m] else float('inf')); return pc + 2
            return super().step(pc, slot)
    return X


class EmuEcu:
    """an ECU running this file's task, mode $01 chain and table lookups. request() answers like the app's links."""
    BUF, SP, RET = 0xFFFFE100, 0xFFFFE000, 0xDEAD0

    def __init__(self, rom, A):
        self.rom, self.A, self.X, self.N = bytearray(rom), A, _cpu(), where(A)
        self.ram = bytearray(0x10000); self.L = assemble(A)[1]
        self.sup, self.data = struct.unpack_from('>2I', self.rom, OB.ORIG_SUP)
        self.task_end = u32(self.rom, LS.where(A).PREV_TASK)              # rev-match: not run here
        self.auto_task = True                                    # one task call after each request, as on the car
        self.set(rpm=0.0, pedal=0.0)

    def _run(self, pc, r=None, f=None, sp=None, stop=lambda pc: False):
        c = self.X(self.rom, self.ram); c.r[15] = sp or self.SP; c.PR = self.RET; c.stopped = False
        for k, v in (r or {}).items(): c.r[k] = v
        for k, v in (f or {}).items(): c.fr[k] = struct.unpack('>f', struct.pack('>f', v))[0]
        for _ in range(50000):
            if pc == self.RET: return c
            if stop(pc): c.stopped = True; return c
            pc = c.step(pc)
        raise RuntimeError('emulator: no return')

    def version(self): return 'emulated ECU'

    def ram_u32(self, a, v=None):
        o = a - 0xFFFF0000
        if v is not None: self.ram[o:o + 4] = struct.pack('>I', v)
        return u32(self.ram, o)

    def set(self, rpm=None, pedal=None):
        for a, v in ((self.A['rpm'], rpm), (self.A['pedal_in'], pedal)):
            if v is not None: self.ram[a - 0xFFFF0000:a - 0xFFFF0000 + 4] = struct.pack('>f', v)

    def task(self, n=1, sp=None):
        for _ in range(n): self._run(self.L['TASK'], sp=sp, stop=lambda pc: pc == self.task_end)

    def power_cycle(self, keep=True):
        """keep-alive RAM (FFFF2000-3FFF) stays, the rest is cleared"""
        kam = bytes(self.ram[0x2000:0x4000]) if keep else bytes(0x2000)
        self.ram[:] = bytes(0x10000); self.ram[0x2000:0x4000] = kam
        return self

    def active(self): return 99 if self.ram_u32(ACT) == CODE99 else 95

    def claims(self, pid):
        c = self._run(self.L['SUP'], r={4: 1, 5: pid}, stop=lambda pc: pc == u32(self.rom, self.N.PREV_SUP))
        return not c.stopped and c.r[0] == 0

    def request(self, payload, timeout_ms=500):
        payload = bytes(payload)
        if payload[:1] != b'\x01': return None
        out, factory = b'\x41', lambda pc: pc < 0xC0000          # handed on to the factory routine: not ours
        for pid in payload[1:]:
            c = self._run(self.sup, r={4: 1, 5: pid}, stop=factory)
            if c.stopped or c.r[0]:
                self._run(self.data, r={4: pid, 5: self.BUF}, stop=factory); continue
            c = self._run(self.data, r={4: pid, 5: self.BUF}, stop=factory)
            o = self.BUF - 0xFFFF0000
            if not c.stopped: out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        if self.auto_task: self.task()
        return out

    def lookup(self, desc, y, x, gate=True):
        """the factory lookup as its callers run it: fr4 = row input (rpm), fr5 = column input (load / throttle)"""
        return self._run(self.L['GATE'] if gate else self.N.LOOKUP, r={4: desc}, f={4: y, 5: x}).fr[0]


def selftest(rom, A):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]). Run before every save."""
    fails = []
    def check(ok, what):
        if not ok: fails.append('FAIL  ' + what)
    try:
        rom = bytes(rom); N, L = where(A), assemble(A)[1]
        check(installed(rom, A) and struct.unpack_from('>2I', rom, OB.ORIG_SUP) == (L['SUP'], L['DATA'])
              and any(u32(rom, p) == L['TASK'] for p in _task_cands(A)), 'hooks in place')
        if fails: return 'SOME FAILED', fails
        check(all(rom[N.new_desc(i):N.new_desc(i) + 20] == rom[t.desc:t.desc + 12] + struct.pack('>I', N.new_data(i)) + bytes(4)
                  for i, t in enumerate(N.TABLES)), 'the 99 descriptors use the 95 axes')
        e = EmuEcu(rom, A); e.task()
        check(e.active() == 95 and e.request(b'\x01\xCF') == b'\x41\xCF\x14', 'empty memory: 95, memory lost shown')
        e.request(bytes([1, PID_ARM, PID_99])); e.task()
        check(e.active() == 99, 'engine off: 99 at once')
        e.power_cycle(); check(e.active() == 99, '99 kept through a key cycle'); e.task()
        check(e.request(b'\x01\xCF') == b'\x41\xCF\x13', 'status: 99 in use')
        for i, t in enumerate(N.TABLES):
            rows, cols = struct.unpack_from('>2H', rom, t.desc)
            r_, c_ = rows // 2, cols // 2
            y, x = (struct.unpack_from('>f', rom, u32(rom, t.desc + o) + 4 * k)[0] for o, k in ((4, r_), (8, c_)))
            at = lambda base: struct.unpack_from('>f', rom, base + 4 * (c_ * rows + r_))[0]
            e.ram_u32(ACT, CODE99); v99 = e.lookup(t.desc, y, x)
            e.ram_u32(ACT, CODE95); v95 = e.lookup(t.desc, y, x)
            check(abs(v99 - at(N.new_data(i))) < 1e-3 and abs(v95 - at(t.data)) < 1e-3,
                  f'{t.name}: 99 {v99:g} (file {at(N.new_data(i)):g}), 95 {v95:g} (file {at(t.data):g})')
        e.ram_u32(ACT, CODE99); e.set(rpm=3000.0, pedal=50.0); e.request(bytes([1, PID_ARM, PID_95])); e.task(100)
        check(e.active() == 99, 'pedal down: the change waits')
        e.set(pedal=0.0); e.task(HOLD_CALLS); check(e.active() == 95, 'pedal up for 0.2 s: changed')
        c = bytearray(rom); remove(c, A)
        check(LS.installed(c, A) and all(u32(c, a) == N.LOOKUP for a in N.LOOKUP_LITS)
              and not any(u32(c, p) == L['TASK'] for p in _task_cands(A)), 'removal puts every hook back')
    except Exception as ex:
        fails.append(f'FAIL  self-test raised {type(ex).__name__}: {ex}')
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- app side: the map over the OBD link
class MapClient:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload):
        """-> the status dict, or None: this ECU has no multimap"""
        if self.lock is None: r = self.req(payload)
        else:
            with self.lock: r = self.req(payload)
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (octane map)')
        if r[0] == 0x7F: return None
        if r[0] != 0x41: raise ValueError(f'octane map: unexpected answer {r.hex(" ")}')
        j = 1
        if r[1:2] == bytes([PID_ARM]): j = 3                        # the arm's own answer comes first
        if len(r) < j + 2 or r[j] != payload[-1]: return None
        b = r[j + 1]
        if b >> 4 != VERSION: raise ValueError(f'octane map: the ECU has version {b >> 4} of this patch, the app knows {VERSION}')
        act, ask = 99 if b & 1 else 95, 99 if b & 2 else 95
        return {'active': act, 'asked': ask, 'waiting': act != ask, 'lost': bool(b & 4)}

    def status(self): return self._do(bytes([1, PID_STATUS]))

    def choose(self, octane):
        if octane not in (95, 99): raise ValueError(f'the octane map must be 95 or 99 (got {octane})')
        s = self._do(bytes([1, PID_ARM, PID_99 if octane == 99 else PID_95]))
        if s is None: raise ValueError('the 95 / 99 octane maps are not in the file on this ECU')
        if s['asked'] != octane: raise ValueError(f'the ECU did not take the change to the {octane} map. Try again.')
        return s


LOG = (PID_STATUS, 'Octane map', 1, 'x', 'octmap', 0, True)
_HAVE = {'map': False}


def _attach_log(core):
    if any(c[0] == PID_STATUS for c in core.PATCH_LOG): return
    core.PATCH_LOG.append(LOG); core.PATCH_LEN[PID_STATUS] = 1
    _dec = core.decode_patch
    core.decode_patch = lambda kind, b: (99 if b[0] & 1 else 95) if kind == 'octmap' else _dec(kind, b)
    _cat = core.log_catalog

    def log_catalog(*a, **kw):                                      # the OpenPort's card log: the status byte's bit 0
        out = _cat(*a, **kw)
        for c in out:
            if c['mode'] == 1 and c['id'] == PID_STATUS: c.update(bits=1, offset=0, rpn='x,4,*,95,+')
        return out
    core.log_catalog = log_catalog
    try:
        LG = __import__('logger')
    except Exception:
        return
    LG.PATCH_KIND[PID_STATUS] = 'octmap'
    _probe, _chans = LG.probe_patch, LG.patch_channels

    def probe_patch(pt):
        res = _probe(pt); _HAVE['map'] = False
        if res[0] is not None:
            try: _HAVE['map'] = MapClient(pt.request).status() is not None
            except Exception: pass
        return res

    def patch_channels(mask, v2=True):
        return [c for c in _chans(mask, v2) if c[1] != PID_STATUS or _HAVE['map']]
    LG.probe_patch, LG.patch_channels = probe_patch, patch_channels


# ---------------------------------------------------------------- NC Patcher
_CORE_ST = None


def _tables_xml(A):
    """the 99 set for Edit tables and NC Flash: same axes, scalings and layout as the 95 tables"""
    from xml.sax.saxutils import quoteattr as q
    axes = {'spark': 'LOAD_6F44', 'limit': 'LOAD_6F44', 'fuel': 'LOAD_7004'}
    out, N = [], where(A)
    for i, t in enumerate(N.TABLES):
        rows, cols, y, x = t.rows, t.cols, t.axis_y, t.axis_x
        xn = 'TP_6CF8' if 'Above WOT' in t.name else axes[t.group]
        out.append(f'<table level="4" type="3D" category={q(CATEGORY)} swapxy="true" name={q(t.name)} address="{N.new_data(i):x}" '
                   f'elements="{t.cells}" scaling="{t.scaling}">\n'
                   f'  <table name="{xn}" address="{x:x}" elements="{cols}" scaling="{x}" type="X Axis"/>\n'
                   f'  <table name="RPM_6DD8" address="{y:x}" elements="{rows}" scaling="{y}" type="Y Axis"/>\n</table>\n')
    return ''.join(out)


def attach_core():
    """wrap core.patch / state / emulate / defs_source (outside live switches: attach after it). st['want']: None = keep
    what the file has, True = install (or keep), False = take it out."""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = __import__('core')
    LS.attach_core()
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate, _defs = core.patch, core.state, core.emulate, core.defs_source

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A); alt = read_alt(rom, A) if had else None
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        if st['want'] or (st['want'] is None and had):
            try:
                notes += install(rom, A, alt)
            except ValueError as e:
                if not had: raise
                raise ValueError(f'{e}. Nothing was saved, so the 99 octane map in this file is not lost. Keep the live '
                                 f'switches, or untick the 95 / 99 octane maps to delete it.')
        elif had: notes.append('95 / 99 octane maps: the 99 octane map was removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['multimap'] = installed(rom, A)
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['95 / 99 octane maps'] = selftest(rom, A)
        return res

    def defs_source(A):
        p = _defs(A)
        if not p or not supported(A): return p
        out = os.path.join(core.DATA, 'defs'); os.makedirs(out, exist_ok=True)
        f = os.path.join(out, f"{A['cal'].lower()}_custom_tables_multimap.xml")
        with open(p, encoding='utf-8-sig') as s: base = s.read().rstrip()
        with open(f, 'w', encoding='utf-8') as o: o.write(base + '\n\n<!-- 99 octane map -->\n' + _tables_xml(A))
        return f

    core.patch, core.state, core.emulate, core.defs_source = patch, state, emulate, defs_source
    _attach_log(core)
    return st


class MapCard:
    """the Fuel map card on the Live switches tab: which map is in use (always read from the ECU), and the two buttons"""
    def __init__(self, live):
        from tkinter import ttk
        self.live, self.app = live, live.app
        self.state, self.err = None, None                       # last MapClient status; None = unknown / not in the file
        make, sub = live.add_card('Fuel map', button=False)
        self.buttons = {}
        for n in (99, 95):                                      # packed from the right: 95 then 99
            b = make(str(n), 8); b.config(command=lambda n=n: self.press(n)); b.pack(side='right', padx=(live.T.px(6), 0))
            self.buttons[n] = b
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel'); self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises, the other switches don't care
        try: self.state, self.err = MapClient(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def press(self, n):
        from tkinter import messagebox
        s, pt = self.state, self.app.pt
        if not s or pt is None or (s['asked'] == n and not s['lost']): return
        if n == 99 and not messagebox.askyesno('NC Patcher', 'Only use this with 99 octane in the tank. Use the 99 map?'): return
        cl = MapClient(pt.request, getattr(self.app, 'lock', None))

        def done(st, err):
            if err: self.state, self.err = None, str(err)
            else: self.state, self.err = st, None
            self.show(); self.live.refresh_now()
        self.app.work(lambda: cl.choose(n), done=done)

    def show(self):
        s = self.state if self.app.pt is not None else None
        for n, b in self.buttons.items():
            k = None if not s else 'wait' if s['waiting'] and s['asked'] == n else 'on' if s['active'] == n else 'off'
            self.live._paint(b, k, str(n))
        if self.app.pt is None: t = 'Not connected'
        elif self.err: t = f'Error: {self.err}'
        elif not s: t = 'Not in this file'
        else:
            t = f'In use: {s["active"]}.' + (' Waiting for light throttle.' if s['waiting'] else '')
            if s['lost']: t = f'ECU memory was lost: the {s["active"]} map is in use. Check which map you want.'
        self.text.config(text=t, foreground=self.live.T.ERR if self.err or (s and s['lost']) else self.live.T.TEXT2)


def attach(app):
    import tkinter as tk
    from tkinter import ttk, messagebox
    import theme as T
    st = attach_core()
    if getattr(app, 'live', None) is not None: app.live.mm = MapCard(app.live)
    if not hasattr(app, 'make_section') or 'livesw' not in app.sections: return
    # ---- Patch tab
    app.mm_on = tk.BooleanVar(value=False)
    title = '95 / 99 octane maps - needs the live switches'
    sec = app.make_section('multimap', title, app.mm_on, check_text='On', parent=app.sections['livesw'].sub); fr = sec.content
    ttk.Label(fr, text='Keeps two sets of the fuel and timing tables in the file. The normal tables are the 95 map; the 99 map '
                       'starts as a copy and is under "99 octane map" in 3. Edit tables. Choose the map on the Live switches '
                       'tab; the ECU remembers it until you change it. Use the 99 map only with 99 octane in the '
                       'tank.', style='Hint.TLabel', wraplength=740).pack(anchor='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched
    no = lambda: bool(app.A) and blocked(app.rom, app.A)

    def set_defaults(stt=None):
        _set_defaults(stt)
        app.mm_on.set(bool((stt or {}).get('multimap')))
        sec.chk.config(state='disabled' if no() else 'normal')
        sec.title.config(text='95 / 99 octane maps - ' + ROMDROP_SHORT if no() else title, foreground=T.ERR if no() else '')

    def say_no(_=None):                                             # a click on the greyed-out box
        if no(): messagebox.showwarning('NC Patcher', ROMDROP_NOTE)
    sec.chk.bind('<Button-1>', say_no, add='+')

    def save_patched():
        on = app.mm_on.get()
        if not on and app.rom and app.A and supported(app.A) and installed(app.rom, app.A) and differs(app.rom, app.A):
            if not messagebox.askyesno('NC Patcher', 'Remove the 99 octane map? Its tune is deleted from the saved file.'): return
        st['want'] = bool(on) and not no()
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
    # ---- 3. Edit tables: copy the 95 set over the 99 one
    ed = getattr(app, 'editor', None)
    if ed is None: return
    ed.mm_bar = ttk.Frame(ed.extra_bar)

    def has():
        return app.rom is not None and bool(app.A) and supported(app.A) and installed(app.rom, app.A)

    def copy():
        if not has() or ed.D is None: return
        if not messagebox.askyesno('NC Patcher', 'Replace the whole 99 octane map with the 95 map?'): return
        copy_95(app.rom, app.A)
        for t in ed.D.tables:
            if t.category == CATEGORY: ed.mark_edited(t)
        ed.draw()
    ed.mm_copy = copy
    ttk.Button(ed.mm_bar, text='Copy 95 set to 99 set', command=copy).pack(side='left')
    ttk.Label(ed.mm_bar, text='The normal fuel and timing tables are the 95 map; "99 octane map" below is the other set.',
              style='Hint.TLabel').pack(side='left', padx=8)
    _fill = ed.fill_tree

    def fill_tree(*a, **kw):                                        # runs whenever a file or definition is opened
        r = _fill(*a, **kw)
        if has():
            if not ed.mm_bar.winfo_manager(): ed.mm_bar.pack(fill='x', pady=(2, 0))
        else:
            ed.mm_bar.pack_forget()
        return r
    ed.fill_tree = fill_tree
