"""Radiator fan override: a switch on the apps' Live tab for the engine cooling fan.

  Off   the factory runs the fan as normal (nothing is changed).
  On    the fan runs at the step picked, 1, 2 or 3. The factory can still go higher (a hot engine or the A/C still
        gets more fan), never lower.

How the factory runs it (addresses of LFJ1EE; other calibrations: scripts/addrs.py): there is no fan speed output, only three relays. Each fan step switches a set of them,
from the relay-mask words at 0xBFA00 / 02 / 04 (step 1 / 2 / 3; stock 0x1000, 0x1010, 0x1110: bit 0x1000 = relay 1,
0x0100 = relay 2, 0x0010 = relay 3). The step (0-3, FFFF9FFE) follows coolant temperature and the A/C; the tasks
0x98BE8 / 0x98B64 turn it into the relay requests FFFFA003 / 04 / 05, and the driver task 0x98992 (task-table entry
0x1564C) sets the relay outputs FFFF9FE4 / E5 / E6 and the port pins from them. FFFF9170 = 1 is the factory's own
"all fans off" (e.g. while cranking): then nothing is added.

Hook: the driver's task-table entry -> FAN: while on, the picked step's relays are added (OR) to the requests, then
the factory driver runs. Off, or the step out of 1-3: the factory driver runs alone.

PID 0x7F (mode $01; the last free one), chained on the OBD live data patch's SUP / DATA pointers. Every 0x7F answers
the status. 0x7Fs less than 5 ms apart (the PIDs of one request) count up; any other PID or a longer gap starts again.
  count 1-2   status only (a datalogger polling 0x7F, even twice in a row, never changes anything)
  count 3     OFF                  count 4 / 5 / 6   ON at step 1 / 2 / 3
So: status 01 7F; off 01 7F 7F 7F; on at step 2 01 7F 7F 7F 7F 7F. The app waits 6 ms before a command.
  status 4 bytes: b0 0x50 | on 1 | the factory's all-off now 2   b1 picked step   b2 factory step (FFFF9FFE)
                  b3 relays now (FFFF9FE4 | 9FE5 << 1 | 9FE6 << 2)

Keep-alive RAM, 16 bytes (LFJ1EE FFFF3DE8; survives key-off; a file with other code, or memory lost, starts OFF at step 2):
  +0 u8 0x46  +1 u8 on  +2 u8 step 1-3  +3 u8 0xB9  +4 u32 the file's stamp  +8 u32 TCNT0 at the last 0x7F  +C u8 count
Flash 0xE2800-0xE2BFF, or 0xF1C00-0xF1FFF where the factory uses that.
"""
import struct, zlib
from types import SimpleNamespace

import core as _core
import sh2text
import lcpop as LP

AD, LY, OB = LP.AD, LP.LY, LP.OB

VERSION = 0x46414E31                    # 'FAN1'
BITS = (0x1000, 0x0100, 0x0010)         # relay 1 / 2 / 3 in a mask word
TCNT0 = 0xFFFFF430
PID = 0x7F
ARM_TICKS = 20000                       # 5 ms of TCNT0 (4 MHz)
START_STEP = 2
OTHER_PIDS = set(range(0x61, 0x7F)) | set(range(0x81, 0xA0)) | set(range(0xA1, 0xC0)) | set(range(0xC1, 0x100))
assert PID not in OTHER_PIDS and not any(lo <= PID <= hi for lo, hi in OB.RANGES)

u32 = lambda b, a: struct.unpack_from('>I', b, a)[0]
u16 = lambda b, a: struct.unpack_from('>H', b, a)[0]


def supported(A):
    return AD.extra(A, 'fan') is not None


def _where(A):
    x = AD.extra(A, 'fan')
    a = x['area']
    assert not any(b < a + 0x400 and a < e for b, e in LY.FLASH.values()), 'fan override flash overlaps a public patch'
    return SimpleNamespace(AREA=a, AREA_END=a + 0x400, VER=a, PREV_TASK=a + 4, PREV_SUP=a + 8, PREV_DATA=a + 12, STAMP=a + 16,
                           CODE=a + 0x40, S=x['ram'], S_END=x['ram'] + 0x10, TASK_LIT=x['lit'], TASK_FN=x['fn'], MASKS=x['masks'],
                           REQ=x['req'], OUT=x['out'], STEP_NOW=x['step'], ALLOFF=x['alloff'])


where = AD.by_extra('fan', _where)              # this calibration's addresses (scripts/addrs.py)


# ---------------------------------------------------------------- ECU code
_SRC = '''
; =============== FAN: the relay driver's task. While on, the picked step's relays are added to the requests
FAN:
    li r7,S
    mov.l @r7,r0
    li r3,0xFF0000FF
    and r3,r0
    li r3,0x460000B9
    cmp/eq r3,r0
    bf f_new
    mov.l @(4,r7),r0
    li r1,STAMP
    mov.l @r1,r1
    cmp/eq r1,r0
    bt f_ok
f_new:                          ; memory lost or made for another file: off, the starting step
    mov #0,r2
    mov.l r2,@r7
    mov.l r2,@(8,r7)
    mov.l r2,@(12,r7)
    mov #0x46,r0
    mov.b r0,@r7
    mov #-71,r0                 ; 0xB9
    mov.b r0,@(3,r7)
    mov #START_STEP,r0
    mov.b r0,@(2,r7)
    li r1,STAMP
    mov.l @r1,r1
    mov.l r1,@(4,r7)
f_ok:
    mov.b @(1,r7),r0
    cmp/eq #1,r0
    bf f_go
    li r1,ALLOFF
    mov.b @r1,r0
    cmp/eq #1,r0
    bt f_go                     ; the factory has every fan off: leave it
    li r1,MODE
    mov.b @r1,r0
    tst #0x80,r0
    bt f_run
    li r1,RPM
    mov.l @r1,r0
    cmp/pl r0
    bt f_go                     ; the starter is turning: the factory runs no fan then
f_run:
    mov.b @(2,r7),r0
    extu.b r0,r0
    add #-1,r0
    mov #2,r1
    cmp/hi r1,r0
    bt f_go                     ; not step 1-3: nothing
    add r0,r0
    li r1,MASKS
    add r0,r1
    mov.w @r1,r2                ; r2 = this step's relay mask
    mov #1,r3
    mov r2,r0
    shlr8 r0
    tst #0x10,r0                ; 0x1000: relay 1
    bt f_r2
    li r1,REQ1
    mov.b r3,@r1
f_r2:
    tst #0x01,r0                ; 0x0100: relay 2
    bt f_r3
    li r1,REQ2
    mov.b r3,@r1
f_r3:
    mov r2,r0
    tst #0x10,r0                ; 0x0010: relay 3
    bt f_go
    li r1,REQ3
    mov.b r3,@r1
f_go:
    li r1,PREV_TASK
    mov.l @r1,r1
    jmp @r1
    nop
    .pool

; =============== SUP (r4 = mode, r5 = pid) -> r0 = 0 for ours
SUP:
    exts.b r5,r0
    cmp/eq #127,r0
    bt s_y
    li r1,PREV_SUP
    mov.l @r1,r1
    jmp @r1
    nop
s_y:
    rts
    mov #0,r0
    .pool

; =============== DATA (r4 = pid, r5 = buffer) -> r0 = bytes. Uses r0-r3, r6, r7
DATA:
    li r7,S
    exts.b r4,r0
    cmp/eq #127,r0
    bt d_me
    mov #0,r0
    mov.b r0,@(12,r7)           ; any other PID: the count starts again
    li r1,PREV_DATA
    mov.l @r1,r1
    jmp @r1
    nop
d_me:
    mov.b @r7,r0                ; memory not set up yet (the task has not run): zeros, no count
    cmp/eq #0x46,r0
    bt d_m1
    mov #0,r0
    mov.b r0,@r5
    mov.b r0,@(1,r5)
    mov.b r0,@(2,r5)
    mov.b r0,@(3,r5)
    rts
    mov #4,r0
d_m1:
    li r1,TCNT0
    mov.l @r1,r3
    mov.l @(8,r7),r0
    mov.l r3,@(8,r7)
    sub r0,r3
    li r1,ARMT
    cmp/hi r1,r3
    bt d_one
    mov.b @(12,r7),r0
    extu.b r0,r0
    mov #6,r1
    cmp/hs r1,r0
    bt d_cnt
    add #1,r0
    bra d_cnt
    nop
d_one:
    mov #1,r0
d_cnt:
    mov.b r0,@(12,r7)
    mov r0,r6
    mov #3,r1
    cmp/hs r1,r6
    bf d_ans                    ; 1-2: status only
    cmp/eq r1,r6
    bf d_on
    mov #0,r0                   ; 3: off
    bra d_ans
    mov.b r0,@(1,r7)
d_on:
    mov r6,r0                   ; 4-6: on at step 1-3
    add #-3,r0
    mov.b r0,@(2,r7)
    mov #1,r0
    mov.b r0,@(1,r7)
d_ans:
    mov.b @(1,r7),r0
    and #1,r0
    mov r0,r6
    li r1,ALLOFF
    mov.b @r1,r0
    cmp/eq #1,r0
    bt d_a0
    li r1,MODE
    mov.b @r1,r0
    tst #0x80,r0
    bt d_a1
    li r1,RPM
    mov.l @r1,r0
    cmp/pl r0
    bf d_a1
d_a0:
    add #2,r6
d_a1:
    mov #0x50,r0
    or r6,r0
    mov.b r0,@r5
    mov.b @(2,r7),r0
    mov.b r0,@(1,r5)
    li r1,STEP_NOW
    mov.b @r1,r0
    mov.b r0,@(2,r5)
    mov #0,r6
    li r1,OUT1
    mov.b @r1,r0
    tst r0,r0
    bt d_b1
    add #1,r6
d_b1:
    li r1,OUT2
    mov.b @r1,r0
    tst r0,r0
    bt d_b2
    add #2,r6
d_b2:
    li r1,OUT3
    mov.b @r1,r0
    tst r0,r0
    bt d_b3
    add #4,r6
d_b3:
    mov r6,r0
    mov.b r0,@(3,r5)
    rts
    mov #4,r0
    .pool
'''

def _assemble(A):
    N = where(A)
    sym = dict(S=N.S, STAMP=N.STAMP, PREV_TASK=N.PREV_TASK, PREV_SUP=N.PREV_SUP, PREV_DATA=N.PREV_DATA, MASKS=N.MASKS, ALLOFF=N.ALLOFF,
               STEP_NOW=N.STEP_NOW, MODE=A['dwell_flag'], RPM=A['rpm'], TCNT0=TCNT0, ARMT=ARM_TICKS, START_STEP=START_STEP,
               REQ1=N.REQ[0], REQ2=N.REQ[1], REQ3=N.REQ[2], OUT1=N.OUT[0], OUT2=N.OUT[1], OUT3=N.OUT[2])
    code, L = sh2text.assemble(_SRC, N.CODE, sym)
    assert N.CODE + len(code) <= N.AREA_END, f'fan override code ends 0x{N.CODE + len(code):05X}'
    return code, L


assemble = AD.by_extra('fan', _assemble)


# ---------------------------------------------------------------- install / remove
def installed(rom, A=None):
    A = A or AD.bundled(rom)
    return supported(A) and u32(rom, where(A).VER) == VERSION


def stamp(rom, A):
    """a word that changes with the file (all but our own area and the checksum table): the switch's memory made for
    another file starts off"""
    N = where(A)
    b = bytes(rom[:N.AREA]) + bytes(rom[N.AREA_END:0xFF650]) + bytes(rom[0xFF650 + 12 * 35:])
    v = zlib.crc32(b)
    return v if v not in (0, 0xFFFFFFFF) else VERSION


def step_relays(rom, step, A):
    """-> (relay 1, 2, 3) the factory switches on at fan step 1-3 (from its mask words)"""
    m = u16(rom, where(A).MASKS + 2 * (step - 1))
    return tuple(int(bool(m & b)) for b in BITS)


def install(rom, A):
    """-> notes. AssertionError with the reason (file untouched) if it can't go in"""
    assert supported(A), 'fan override: not available for this calibration'
    N, r = where(A), bytearray(rom)
    remove(r, A)
    assert all(b == 0xFF for b in r[N.AREA:N.AREA_END]), f'flash 0x{N.AREA:05X}-0x{N.AREA_END - 1:05X} is not empty'
    assert u32(r, N.TASK_LIT) == N.TASK_FN, f'fan override: the fan driver task entry 0x{N.TASK_LIT:X} holds 0x{u32(r, N.TASK_LIT):X}'
    sites = OB.find_sites(r)
    assert sites and u32(r, sites[0]) == OB.CODE, 'fan override needs the OBD live data patch (its switch is a PID)'
    code, L = assemble(A)
    r[N.AREA:N.AREA + 20] = struct.pack('>5I', VERSION, N.TASK_FN, *struct.unpack_from('>2I', r, OB.ORIG_SUP), stamp(r, A))
    r[N.CODE:N.CODE + len(code)] = code
    r[N.TASK_LIT:N.TASK_LIT + 4] = struct.pack('>I', L['FAN'])
    r[OB.ORIG_SUP:OB.ORIG_SUP + 8] = struct.pack('>2I', L['SUP'], L['DATA'])
    rom[:] = r
    steps = ', '.join(f'{n}: relay ' + '+'.join(str(i + 1) for i, x in enumerate(step_relays(r, n, A)) if x) for n in (1, 2, 3))
    return [f'fan override: switch on the Live tab (off until then: the factory runs the fan); steps {steps}']


def remove(rom, A=None):
    """every pointer back, area erased -> True if it was there"""
    A = A or AD.bundled(rom)
    if not installed(rom, A): return False
    N = where(A)
    ours = lambda a: N.AREA <= u32(rom, a) < N.AREA_END
    if ours(N.TASK_LIT): rom[N.TASK_LIT:N.TASK_LIT + 4] = rom[N.PREV_TASK:N.PREV_TASK + 4]
    if ours(OB.ORIG_SUP): rom[OB.ORIG_SUP:OB.ORIG_SUP + 8] = rom[N.PREV_SUP:N.PREV_SUP + 8]
    rom[N.AREA:N.AREA_END] = b'\xFF' * (N.AREA_END - N.AREA)
    return True


# ---------------------------------------------------------------- emulator
class Emu:
    """runs this file's code; the factory driver behind it is a stub that copies the requests to the relay outputs,
    the OBD live data patch behind the PIDs a stub that answers nothing"""
    SP, RET, BUF, STUB = 0xFFFFE000, 0xDEAD0, 0xFFFFE100, 0xDEA00

    def __init__(self, rom, A=None):
        import livesw
        self.X, self.A, self.ram = livesw._cpu(), A or AD.bundled(rom), bytearray(0x10000)
        N = self.N = where(self.A)
        self.rom = self.X.Rom(rom)
        self.L = assemble(self.A)[1]
        self.t = 0
        self.rom[N.PREV_TASK:N.PREV_TASK + 4] = struct.pack('>I', self.STUB)
        self.rom[N.PREV_SUP:N.PREV_SUP + 8] = struct.pack('>2I', self.STUB + 4, self.STUB + 8)

    def rd(self, a, n=1): o = a - 0xFFFF0000; return bytes(self.ram[o:o + n])

    def wr(self, a, b): o = a - 0xFFFF0000; self.ram[o:o + len(b)] = b

    def factory(self, req=(0, 0, 0), step=0, alloff=0):
        """what the factory's own tasks left this pass"""
        N = self.N
        for a, v in zip(N.REQ, req): self.wr(a, bytes([v]))
        self.wr(N.STEP_NOW, bytes([step])); self.wr(N.ALLOFF, bytes([alloff]))

    def clock(self, dt):
        self.t = (self.t + round(dt * 4e6)) & 0xFFFFFFFF
        self.wr(TCNT0, struct.pack('>I', self.t))

    def run(self, pc, stop=(), **regs):
        c = self.X(self.rom, self.ram); c.r[15] = self.SP; c.PR = self.RET
        for k, v in regs.items(): c.r[int(k[1:])] = v
        c.stubs = {self.STUB: self._driver}
        c.pc = c.run(pc, (self.RET, *stop))
        return c

    def _driver(self, c):                                                   # the factory driver
        for a, o in zip(self.N.REQ, self.N.OUT): self.wr(o, self.rd(a))
        c.r[0:8] = [0x5A5A5A5A] * 8; return c.PR

    def task(self, dt=0.01, **fac):
        """one pass of the driver task -> (relay 1, 2, 3) driven"""
        self.clock(dt)
        if fac: self.factory(**fac)
        c = self.run(self.L['FAN'])
        assert c.pc == self.RET and c.r[15] == self.SP and not set(c.tr) & set(range(8, 15)), (c.tr,)
        return tuple(self.rd(o)[0] for o in self.N.OUT)

    def request(self, payload, gap=0.00002, before=0.03):
        """one mode $01 request, `before` s after the last"""
        self.clock(before)
        out = b'\x41'
        for pid in payload[1:]:
            self.clock(gap)
            c = self.run(self.L['SUP'], stop=(self.STUB + 4,), r4=1, r5=pid)
            mine = c.pc == self.RET and c.r[0] == 0
            c = self.run(self.L['DATA'], stop=(self.STUB + 8,), r4=pid, r5=self.BUF)
            assert mine == (c.pc == self.RET) and c.r[15] == self.SP
            if mine: o = self.BUF - 0xFFFF0000; out += bytes([pid]) + bytes(self.ram[o:o + c.r[0]])
        return out

    @property
    def on(self): return self.rd(self.N.S + 1)[0]

    @property
    def step(self): return self.rd(self.N.S + 2)[0]


def cmd(on, step=None):
    """the request for off, or on at step 1-3"""
    return bytes([1] + [PID] * (3 + step if on else 3))


def selftest(rom, A=None, full=False):
    """-> [(ok, what)]"""
    A = A or AD.bundled(rom)
    N, out = where(A), []
    check = lambda what, ok, info='': out.append((bool(ok), what + (f' ({info})' if info and not ok else '')))
    L = assemble(A)[1]
    check('hooks in place', u32(rom, N.TASK_LIT) == L['FAN'] and u32(rom, N.PREV_TASK) == N.TASK_FN
          and u32(rom, OB.ORIG_SUP) == L['SUP'] and u32(rom, OB.ORIG_SUP + 4) == L['DATA'])
    rel = {n: step_relays(rom, n, A) for n in (1, 2, 3)}
    for fill in (0x00, 0xFF, 0x5A, 0x46):
        e = Emu(rom, A); e.wr(N.S, bytes([fill]) * (N.S_END - N.S))
        r = [e.task(req=(0, 0, 0)) for _ in range(3)] + [e.task(req=(1, 0, 1), step=2)]
        check(f'memory left at {fill:02X}: off, the factory relays', e.on == 0 and e.step == START_STEP
              and r[:3] == [(0, 0, 0)] * 3 and r[3] == (1, 0, 1))
    e = Emu(rom, A)
    r = e.request(bytes([1, PID]))
    check('status before the task ran: zeros', r == bytes([0x41, PID, 0, 0, 0, 0]), r.hex())
    e.task()
    r = e.request(bytes([1, PID]))
    check('status: off, starting step, 4 bytes', len(r) == 6 and r[2] == 0x50 and r[3] == START_STEP, r.hex())
    for n in (1, 2):
        e.request(bytes([1] + [PID] * n)); check(f'{n} x 7F in a request: nothing changes', e.on == 0)
    e = Emu(rom, A); e.task()
    for _ in range(4): e.request(bytes([1, PID]), before=0.010)
    check('a logger polling 7F every 10 ms: nothing changes', e.on == 0)
    e = Emu(rom, A); e.task()
    e.request(bytes([1, PID, 0x0C, PID, PID])); check('another PID between: no command', e.on == 0)
    e.request(bytes([1, PID])); e.request(bytes([1, PID, PID]), before=0.006)
    check('7F 6 ms after another (separate requests): no command', e.on == 0)
    for n in (1, 2, 3):
        e = Emu(rom, A); e.task()
        r = e.request(cmd(True, n))
        check(f'on at step {n}: status says on, step {n}', e.on == 1 and e.step == n and r[-4] & 1 and r[-3] == n, r.hex())
        got = e.task(req=(0, 0, 0), step=0)
        check(f'  factory off: relays {rel[n]}', got == rel[n], f'{got}')
        r = e.request(bytes([1, PID]))
        check('  status: relays now', r[5] == rel[n][0] | rel[n][1] << 1 | rel[n][2] << 2, r.hex())
        got = e.task(req=(1, 1, 1), step=3)
        check('  factory at step 3: all three stay on (never lower)', got == (1, 1, 1), f'{got}')
        got = e.task(req=(0, 0, 0), step=0, alloff=1)
        check('  factory all-off (cranking): nothing added', got == (0, 0, 0), f'{got}')
        r = e.request(bytes([1, PID])); check('  status shows the all-off', r[2] & 2, r.hex())
    e = Emu(rom, A); e.task(); e.request(cmd(True, 3)); e.wr(A['dwell_flag'], b'\x80'); e.wr(A['rpm'], struct.pack('>f', 0.0))
    check('ignition on, engine stopped: on', e.task(req=(0, 0, 0)) == rel[3]); e.wr(A['rpm'], struct.pack('>f', 250.0)); got = e.task(req=(0, 0, 0))
    r = e.request(bytes([1, PID])); check('the starter turning: off, as the factory, and the status says held off', got == (0, 0, 0) and r[2] & 2, f'{got} {r.hex()}')
    e.wr(A['dwell_flag'], b'\x02'); e.wr(A['rpm'], struct.pack('>f', 850.0)); check('  running: on again', e.task(req=(0, 0, 0)) == rel[3])
    e = Emu(rom, A); e.task(); e.request(cmd(True, 3)); e.task()
    e.request(cmd(True, 1)); got = e.task(req=(0, 0, 0))
    check('step changed while on', e.step == 1 and got == rel[1], f'{got}')
    e.request(cmd(False)); got = e.task(req=(0, 0, 0))
    check('off: the factory relays again', e.on == 0 and got == (0, 0, 0), f'{got}')
    got = e.task(req=(1, 0, 1)); check('  off: factory step 2 passes as it is', got == (1, 0, 1))
    check('  off keeps the step it switches on at', e.step == 1)
    e = Emu(rom, A); e.task(); e.request(cmd(True, 2)); e.wr(N.S + 2, b'\x09'); got = e.task(req=(0, 0, 0))
    check('a wrong step in memory: nothing added', got == (0, 0, 0))
    e = Emu(rom, A); e.task(); e.request(cmd(True, 2)); e.task()
    e.rom[N.STAMP:N.STAMP + 4] = struct.pack('>I', u32(e.rom, N.STAMP) ^ 1); got = e.task(req=(0, 0, 0))
    check('another file flashed: off', e.on == 0 and got == (0, 0, 0))
    check('other PIDs go on to the OBD live data patch', Emu(rom, A).request(bytes([1, 0x0C, 0x6F, 0xDB, 0xDC])) == b'\x41')
    c = bytearray(rom); remove(c, A)
    check('removal puts every pointer back', u32(c, N.TASK_LIT) == N.TASK_FN and u32(c, OB.ORIG_SUP) == u32(rom, N.PREV_SUP)
          and all(b == 0xFF for b in c[N.AREA:N.AREA_END]) and not installed(c, A))
    return out


def selftest_result(rom, A=None):
    """-> ('ALL PASS', []) or ('SOME FAILED', [lines]), as the other add-ons give it. Run before every save."""
    try:
        fails = [f'FAIL  {what}' for ok, what in selftest(rom, A) if not ok]
    except Exception as ex:
        import traceback
        fails = [f'FAIL  self-test raised {type(ex).__name__}: {ex} ({traceback.format_exc().splitlines()[-3].strip()})']
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- client (apps)
def decode(b):
    b = bytes(b)
    if len(b) < 4 or b[0] & 0xF0 != 0x50: raise ValueError(f'fan override status: {b.hex(" ")}')
    return {'on': bool(b[0] & 1), 'alloff': bool(b[0] & 2), 'step': b[1], 'factory': b[2],
            'relays': tuple(int(bool(b[3] & (1 << i))) for i in range(3))}


class Client:
    """request_fn(payload) -> reply bytes; lock = the link's lock"""
    def __init__(self, request_fn, lock=None):
        self.req, self.lock = request_fn, lock

    def _do(self, payload, quiet=False):
        """-> status after the request, or None: not in the file on this ECU. quiet: first 6 ms with nothing sent, so a
        status poll just before can't add to the command's count"""
        import time
        def go():
            if quiet: time.sleep(0.006)
            return self.req(payload)
        if self.lock is None: r = go()
        else:
            with self.lock: r = go()
        r = bytes(r or b'')
        if not r: raise ValueError('no answer from the ECU (fan override)')
        if r[0] != 0x41: return None
        i = r.rfind(bytes([PID]), 1)
        if i < 1 or len(r) < i + 5: return None
        return decode(r[i + 1:i + 5])

    def _send(self, payload):
        """a command. The answer can get lost on the link: ask once more (it names the whole state, so twice does no harm)"""
        try: return self._do(payload, quiet=True)
        except ValueError: return self._do(payload, quiet=True)

    def status(self): return self._do(bytes([1, PID]))

    def set(self, on, step=None):
        """on at step 1-3 (None: the step it has), or off"""
        if on:
            if step is None:
                s = self.status()
                if s is None: raise ValueError('the fan override is not in the file on this ECU')
                step = s['step'] if 1 <= s['step'] <= 3 else START_STEP
            if step not in (1, 2, 3): raise ValueError(f'fan step must be 1-3 (got {step})')
        s = self._send(cmd(on, step))
        if s is None: raise ValueError('the fan override is not in the file on this ECU')
        if s['on'] != bool(on) or (on and s['step'] != step): raise ValueError('the ECU did not take the change. Try again.')
        return s


def status_text(s, err=None):
    if err: return f'Error: {err}'
    if not s: return 'Not in this file'
    rel = '+'.join(str(i + 1) for i, x in enumerate(s['relays']) if x) or 'none'
    fac = f'factory step {s["factory"]}, relays on: {rel}'
    if not s['on']: return f'Off: the factory runs the fan ({fac}). Switches on at step {s["step"]}.'
    if s['alloff']: return f'ON, step {s["step"]}: held off by the factory just now (cranking) ({fac})'
    return f'ON, step {s["step"]} ({fac})'


# ---------------------------------------------------------------- NC Patcher (core wrap, Patch tab, Live switches card)
_CORE_ST = None


def attach_core():
    """wrap core.patch / state / emulate. Attach after ghostcam (outermost of all). st['want']: None = keep what the
    file has, True = put it in, False = take it out"""
    global _CORE_ST
    if _CORE_ST is not None: return _CORE_ST
    core = _core
    st = _CORE_ST = {'want': None}
    _patch, _state, _emulate = core.patch, core.state, core.emulate

    def clean(rom, A):
        r = bytearray(rom); remove(r, A); return r

    def patch(rom, A, *a, **kw):
        had = installed(rom, A)
        remove(rom, A)
        notes = _patch(rom, A, *a, **kw)
        want = st['want'] if st['want'] is not None else had
        if want and supported(A):
            try:
                notes += install(rom, A)
            except AssertionError as ex:
                notes.append(f'fan override not added: {ex}')
        elif had: notes.append('fan override removed')
        return notes

    def state(rom, A):
        s = _state(clean(rom, A), A)
        s['fanctl'] = installed(rom, A)
        return s

    def emulate(rom, A, which):
        res = _emulate(bytes(clean(rom, A)), A, which)
        if installed(rom, A): res['fan override'] = selftest_result(rom, A)
        return res

    core.patch, core.state, core.emulate = patch, state, emulate
    return st


class Card:
    """the Radiator fan card on the Live switches tab: On / Off, step 1-3"""
    def __init__(self, live):
        self.live, self.app = live, live.app
        self.state, self.err, self.pick = None, None, None
        from tkinter import ttk
        make, sub = live.add_card('Radiator fan override', button=False)
        self.b_off = make('Off', 6); self.b_off.config(command=lambda: self.press(False)); self.b_off.pack(side='right', padx=(live.T.px(4), 0))
        self.b_on = make('On', 6); self.b_on.config(command=lambda: self.press(True)); self.b_on.pack(side='right', padx=(live.T.px(4), 0))
        self.steps = [None] * 3
        for n in (3, 2, 1):
            b = make(str(n), 3); b.config(command=lambda n=n: self.press_step(n))
            b.pack(side='right', padx=(live.T.px(4) if n < 3 else live.T.px(16), 0)); self.steps[n - 1] = b
        self.text = ttk.Label(sub, text='Not connected', style='Live.TLabel', wraplength=live.T.px(760))
        self.text.pack(anchor='w')
        live.add_part(self, sub)

    def poll(self, req, lock):                                  # worker thread: never raises
        try: self.state, self.err = Client(req, lock).status(), None
        except Exception as e: self.state, self.err = None, str(e)

    def _send(self, on, step):
        pt = self.app.pt
        if not self.state or pt is None: return
        cl = Client(pt.request, getattr(self.app, 'lock', None))

        def done(st, err):
            if err: self.err = str(err)
            else: self.state, self.err = st, None
            self.show()
        self.app.work(lambda: cl.set(on, step), done=done)

    def press(self, on):
        if not self.state: return
        self._send(on, (self.pick or self.state['step']) if on else None)

    def press_step(self, n):
        """on: changes it now; off: the step it switches on at"""
        if not self.state: return
        if self.state['on']: self._send(True, n)
        else: self.pick = n; self.show()

    def show(self):
        s = self.state if self.app.pt is not None else None
        self.live._paint(self.b_on, None if not s else 'on' if s['on'] else 'off', 'On')
        self.live._paint(self.b_off, None if not s else 'off' if s['on'] else 'on', 'Off')
        cur = None if not s else (s['step'] if s['on'] else self.pick or s['step'])
        for i, b in enumerate(self.steps):
            self.live._paint(b, None if not s else 'on' if cur == i + 1 else 'off', str(i + 1))
        self.text.config(text=status_text(s, self.err) if self.app.pt is not None else 'Not connected',
                         foreground=self.live.T.ERR if self.err else self.live.T.TEXT2)


def attach_live(app):
    """after livesw.attach: the card on its tab"""
    if getattr(app, 'live', None) is not None: app.live.fanctl = Card(app.live)


HINT = ('A switch on the Live switches tab (and the phone\'s Live tab) for the radiator cooling fan. Off: the factory runs '
        'the fan as normal. On: the fan runs at the step you pick (1, 2 or 3, the factory\'s own relay sets); the factory '
        'can still go higher when the engine or the A/C needs it, never lower. While cranking the factory keeps the fan '
        'off. The ECU remembers the switch over key-off.')


def attach(app):
    import tkinter as tk
    from tkinter import ttk
    st = attach_core()
    if not hasattr(app, 'make_section'): return
    app.fan_on = tk.BooleanVar(value=False)
    app.dep_rules = getattr(app, 'dep_rules', []) + [('fan_on', 'fanctl', ('ob_on',))]      # patchrm greys it out without OBD live data
    fr = app.make_section('fanctl', 'Radiator fan override, switched on the Live tab - needs OBD live data', app.fan_on).content
    ttk.Label(fr, text=HINT, style='Hint.TLabel', wraplength=760).grid(row=0, column=0, sticky='w', padx=4, pady=(2, 4))
    _set_defaults, _save = app.set_defaults, app.save_patched

    def set_defaults(stt=None):
        _set_defaults(stt)
        app.fan_on.set(bool((stt or {}).get('fanctl')))

    def save_patched():
        st['want'] = bool(app.fan_on.get())
        try:
            _save()
        finally:
            st['want'] = None

    app.set_defaults, app.save_patched = set_defaults, save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass


import descriptions as _descriptions                # what this patch does (patch tab, both apps)
_descriptions.EXTRA['fanctl'] = ('A switch on the Live tab for the radiator fan: off = the factory runs it as normal; '
                                 'on = it runs at the step you pick (1-3), and the factory can still go higher.')


_core.PL.wrap(globals())
