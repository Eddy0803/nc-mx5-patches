"""The two halves of sh2emu.py against each other: run() (code turned into Python functions) must leave every register,
flag and byte of RAM as step() (one instruction at a time) does.   python tests/test_sh2emu.py [seed]"""
import random, struct, sys, time
from sh2emu import CPU, Rom, _Trace

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 1
R = random.Random(SEED); RET, CODE, POOL = 0xDEAD0, 0x1000, 0x1100
STATE = ('T', 'PR', 'FPUL', 'SR', 'MACH', 'MACL', 'Q', 'M', 'GBR', 'n')
fails = []


def check(n, ok, i=''):
    print(('ok    ' if ok else 'FAIL  ') + n + (f'  {i}' if i != '' else ''), flush=True)
    if not ok: fails.append(n)


def known(op):
    try: CPU.decode(None, op)(Probe(), 0x1000, False)
    except NotImplementedError: return False
    except Exception: pass
    return True


class Probe:                                                                                 # enough of a CPU to be refused by
    def __getattr__(self, k): raise AttributeError(k)


BRANCH = lambda op: op >> 12 in (0xA, 0xB) or op >> 8 in (0x89, 0x8B, 0x8D, 0x8F) or op == 0x000B or op & 0xF0FF in (0x400B, 0x402B, 0x0003, 0x0023)
PCREL = lambda op: op >> 12 in (0x9, 0xD) or op >> 8 == 0xC7
OPS = [op for op in range(0x10000) if known(op)]
PLAIN = [op for op in OPS if not BRANCH(op)]
FLOATS = [0.0, -0.0, 1.0, -1.0, 0.5, 3.25, 1e-3, 1234.5, -77.7, 2.0 ** 31, -2.0 ** 31, 3e9, -3e9, 1e38, 3e38, float('inf'), float('-inf'), float('nan')]


def state(rom, regs, fregs, rest, ram):
    c = CPU(rom, bytearray(ram)); c.r[:] = regs
    for i, v in enumerate(fregs): c.fr[i] = v
    for k, v in rest.items(): setattr(c, k, v)
    return c


def value():
    return R.choice((R.getrandbits(32), R.getrandbits(8), 0, 1, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF,
                     *[0xFFFF8000 + 4 * R.randrange(0x400) for _ in range(6)], 0xFFFF8000 + R.randrange(0x1000), 0x2000 + 4 * R.randrange(0x100)))


def end(c, go):
    """run it -> everything that can be seen afterwards, or the kind of error"""
    try: pc = go(c)
    except (AssertionError, NotImplementedError, struct.error, IndexError) as e: return type(e).__name__
    except (OverflowError, ValueError) as e: return repr(e)
    return pc, tuple(c.r), c.fr.tobytes().hex(), {k: int(getattr(c, k)) for k in STATE}, c.tr, c.tf, bytes(c.ram)


def alike(x, y):
    """the same end, or both an error. The sign and bits of a "not a number" mean nothing"""
    if x == y or isinstance(x, str) or isinstance(y, str): return x == y or isinstance(x, str) and isinstance(y, str)
    nan = lambda b: b[0] & 0x7F == 0x7F and b[1] & 0x80 and (b[1] & 0x7F or b[2] or b[3])
    floats = lambda p, q: all(p[i:i + 4] == q[i:i + 4] or nan(p[i:i + 4]) and nan(q[i:i + 4]) for i in range(0, len(p), 4))
    fr = [b''.join(bytes.fromhex(z[2])[i:i + 4][::-1] for i in range(0, 64, 4)) for z in (x, y)]
    return x[:2] + x[3:6] == y[:2] + y[3:6] and floats(*fr) and floats(x[6], y[6])


def slow(c, stop, limit=400):
    def go(c):
        pc = CODE; c.n = 0
        while pc not in stop:
            pc = c.step(pc); c.n += 1
            assert c.n < limit
        return pc
    return end(c, go)


def program(ops, pool):
    rom = Rom(b'\0\x09' * 0x1800); rom[CODE:CODE + 2 * len(ops)] = struct.pack(f'>{len(ops)}H', *ops)
    rom[POOL:POOL + 4 * len(pool)] = struct.pack(f'>{len(pool)}I', *pool)
    return rom


def same(ops, pool, translate, stop=frozenset({RET})):
    rom = program(ops, pool)
    a = [value() for _ in range(16)], [R.choice(FLOATS) for _ in range(16)], \
        dict(T=R.randrange(2), PR=RET, FPUL=value(), SR=R.getrandbits(8), MACH=value(), MACL=value(), Q=R.randrange(2), M=R.randrange(2), GBR=0xFFFF8000), \
        RAM[R.randrange(len(RAM))]
    x = slow(state(rom, *a), stop); y = end(state(rom, *a), translate)
    if alike(x, y): return None, isinstance(x, str)
    return (rom[CODE:CODE + 2 * len(ops)].hex(), x if isinstance(x, str) else [(i, p, q) for i, (p, q) in enumerate(zip(x, y)) if p != q and i < 6] if not isinstance(y, str) else y), False


RAM = [bytearray(R.getrandbits(8) for _ in range(0x10000)) for _ in range(4)]
pools = lambda: [value() for _ in range(16)]


def now(c):                                                                                  # translated at once, run once
    c.tm = c.n = 0; t = _Trace(c.rom, CODE, frozenset({RET})).make()
    if t is None: raise Refused
    pc = t[0](c); at = c.tm
    c.tr |= {i for i in range(16) if at >> i & 1}; c.tf |= {i for i in range(16) if at >> i + 16 & 1}
    n = c.n
    while pc != RET:
        pc = c.step(pc); n += 1
        assert n < 400
    c.n = n
    return pc


class Refused(Exception): pass


t = time.time(); bad, refused, stopped, n = [], set(), 0, 0
KINDS = {}
for o in PLAIN: KINDS.setdefault(o & 0xF00F if o >> 12 in (2, 3, 6, 15) and o & 15 != 13 else o & 0xF0FF if o >> 12 in (0, 4, 15) else o & 0xFF00 if o >> 12 in (8, 12) else o & 0xF000, []).append(o)
for op in [o for k in KINDS.values() for o in R.sample(k, min(len(k), 6))]:
    if op >> 12 in (0x9, 0xD) or op >> 8 == 0xC7: op = op & 0xFF00 | 0x7E if op >> 12 == 9 else op & 0xFF00 | 0x40          # into the pool
    n_, m_ = op >> 8 & 15, op >> 4 & 15
    for const in (False, True):                                                              # its registers unknown, or loaded from literals before
        lead = [0xD000 | r << 8 | (POOL + 4 * i - ((CODE + 2 * i & ~3) + 4)) // 4 for i, r in enumerate((n_, m_, 0))] if const else []
        try: b, err = same(lead + [op, 0x000B, 0x0009], pools(), now)
        except Refused: refused.add(op & 0xF00F if op >> 12 not in (4, 0) else op & 0xF0FF); continue
        n += 1; stopped += err
        if b: bad.append(b)
check(f'every instruction: {n} runs, registers known and unknown ({stopped} of them stop with an error in both)', not bad, bad[:3])
check('  only the divide steps are left to step()', refused <= {0x3004, 0x2007, 0x0019}, [f'{x:04X}' for x in refused])


# ---- small programs with jumps, calls and loops
def rnd_program():
    """straight code, forward branches, a countdown loop, a call and a return"""
    k = R.randrange(12, 60); ops = []; safe = [o for o in R.sample(PLAIN, 400) if not PCREL(o) and o >> 8 & 15 not in (14, 15) and o >> 4 & 15 not in (14, 15)
                                               and o & 0xF0FF not in (0x402A, 0x4026)]
    alu = [o for o in safe if o >> 12 in (3, 7, 0xE, 0x6, 0x2, 0x8, 0xC, 0xF) and o & 0xF00F not in
           (0x2000, 0x2001, 0x2002, 0x2004, 0x2005, 0x2006, 0x6000, 0x6001, 0x6002, 0x6004, 0x6005, 0x6006, 0xF006, 0xF007, 0xF008, 0xF009, 0xF00A, 0xF00B)
           and o >> 8 not in (0x80, 0x81, 0x84, 0x85, 0xC0, 0xC1, 0xC2, 0xC4, 0xC5, 0xC6)] or [0x0009]
    lits = [0xD000 | r << 8 for r in range(8)]
    while len(ops) < k:
        z = R.random()
        if z < 0.15: ops.append(('lit', R.randrange(14), R.randrange(16)))
        elif z < 0.25: ops.append(('b', R.choice((0x89, 0x8B)), R.randrange(1, 6)))
        elif z < 0.35: ops += [('b', R.choice((0x8D, 0x8F)), R.randrange(2, 6)), R.choice(alu)]
        elif z < 0.40: ops += [('bra', R.randrange(1, 5)), R.choice(alu)]
        elif z < 0.45: ops += [('bsr',), R.choice(alu)]
        elif z < 0.55: ops += [('ram', R.randrange(1, 14), R.randrange(16), R.choice((0x2002, 0x6002, 0xF008, 0xF00A, 0x2000, 0x6000, 0x2001, 0x6001)))]
        else: ops.append(R.choice(alu))
    out = []
    for o in ops:
        i = len(out); pc = CODE + 2 * i
        if isinstance(o, int): out.append(o)
        elif o[0] == 'lit': out.append(0xD000 | o[1] << 8 | (POOL + 4 * o[2] - ((pc & ~3) + 4)) // 4)
        elif o[0] == 'b': out.append(o[1] << 8 | o[2])
        elif o[0] == 'bra': out.append(0xA000 | o[1])
        elif o[0] == 'bsr': out.append(('bsr', i))
        else:                                                                                # an address in RAM from the pool, then a load or store
            out += [0xD000 | o[1] << 8 | (POOL + 4 * (16 + o[2]) - ((pc & ~3) + 4)) // 4, o[3] | (o[1] << 8 if o[3] >> 12 == 2 or o[3] & 15 == 10 else o[1] << 4) | R.randrange(8) << (4 if o[3] >> 12 == 2 or o[3] & 15 == 10 else 8)]
    out += [0x4F26, 0x000B, 0x0009]                                                          # lds.l @r15+,pr; rts; nop
    sub = len(out); out += [R.choice(alu) for _ in range(R.randrange(1, 6))] + [0x000B, R.choice(alu)]
    out = [0x4F22] + [o if isinstance(o, int) else 0xB000 | (sub - o[1] - 2) for o in out]    # (sts.l pr,@-r15 in front moves all by one)
    return out


def hot(c):
    c.HOT = 1; return c.run(CODE, (RET,), 400)


bad, stopped, n = [], 0, 0
while n < 900 and len(bad) < 3:
    ops = rnd_program(); pool = pools() + [0xFFFF9000 + 4 * R.randrange(64) for _ in range(16)]
    lit = [i for i, o in enumerate(ops) if o >> 12 == 0xD]                                    # (the shift by one: aim them again)
    for i in lit:
        pc = CODE + 2 * i; r_ = R.randrange(16, 32) if i + 1 < len(ops) and ops[i + 1] & 0xF00F in (0x2002, 0x6002, 0xF008, 0xF00A, 0x2000, 0x6000, 0x2001, 0x6001) else R.randrange(16)
        ops[i] = ops[i] & 0xFF00 | (POOL + 4 * r_ - ((pc & ~3) + 4)) // 4
    if 2 * len(ops) > POOL - CODE: continue
    seed = R.getrandbits(32)
    for _ in range(3):
        def go(c): c.r[15] = 0xFFFFE000; return hot(c)
        keep = CPU._traces, CPU._heat; CPU._traces, CPU._heat = {}, {}
        rom = program(ops, pool); a = [value() for _ in range(15)] + [0xFFFFE000], [R.choice(FLOATS) for _ in range(16)], dict(T=R.randrange(2), PR=RET, FPUL=1, SR=0), RAM[R.randrange(4)]
        x = slow(state(rom, *a), frozenset({RET})); y = end(state(rom, *a), hot)
        CPU._traces, CPU._heat = keep; n += 1; stopped += isinstance(x, str)
        if not alike(x, y):
            bad.append((struct.pack(f'>{len(ops)}H', *ops).hex(), x if isinstance(x, str) else y if isinstance(y, str) else [(i, p, q) for i, (p, q) in enumerate(zip(x, y)) if p != q and i < 6])); break
check(f'{n} random programs ({stopped} of them stop with an error in both)', not bad and stopped < n * 0.6, bad[:2])

# ---- what run() must notice
rom = program([0xD001, 0x000B, 0x0009, 0x0009], []); rom[CODE + 8:CODE + 12] = struct.pack('>I', 5)
def r0():
    c = CPU(rom, bytearray(0x10000)); c.PR = RET; c.HOT = 1; c.run(CODE, (RET,)); return c.r[0]
a = [r0(), r0()]; rom[CODE + 8:CODE + 12] = struct.pack('>I', 7); b = [r0(), r0()]; rom[CODE:CODE + 2] = struct.pack('>H', 0xE003); c_ = [r0(), r0()]
check('a value or an instruction changed in the ROM is seen at once', (a, b, c_) == ([5, 5], [7, 7], [3, 3]), (a, b, c_))
rom = program([0xE001, 0x7001, 0x7001, 0x7001, 0x000B, 0x0009], [])
def upto(stop):
    c = CPU(rom, bytearray(0x10000)); c.PR = RET; c.HOT = 1; return c.run(CODE, stop), c.r[0], c.n
check('it stops at any address asked for', [upto((RET, CODE + 2 * i)) for i in (1, 2, 3, 4)] * 2 == [(CODE + 2 * i, i, i) for i in (1, 2, 3, 4)] * 2 and upto((RET,)) == (RET, 4, 5))
rom = program([0xA001, 0xD001, 0x0009, 0x000B, 0x0009, 0x0009, 0, 7], []); res = []
for h in (1, 10 ** 9):
    c = CPU(rom, bytearray(0x10000)); c.HOT = h; c.PR = RET; c.run(CODE, (RET,)); res.append(c.r[0])
check('a load from the literal pool in the slot of a jump: from where the jump goes, as on the chip', res == [7, 7], res)
rom = program([0xAFFE, 0x0009], [])
for h in (1, 10 ** 9):
    c = CPU(rom, bytearray(0x10000)); c.HOT = h
    try: c.run(CODE, (RET,)); ok = False
    except AssertionError as e: ok = 'no end' in str(e)
    check(f'an endless loop is an error ({"translated" if h == 1 else "step by step"})', ok)
for what, ops, reg in (('a long at an odd address', [0x6012, 0x000B, 0x0009], 0xFFFF8002), ('a write to flash', [0x2102, 0x000B, 0x0009], 0x2000),
                       ('a PC-relative load in the slot of a conditional branch', [0x8D01, 0xD001], 0), ('a branch in a delay slot', [0x000B, 0xA001], 0), ('a read from nowhere', [0x6012, 0x000B, 0x0009], 0x00200000)):
    res = []
    for h in (1, 10 ** 9):
        c = CPU(program(ops, []), bytearray(0x10000)); c.HOT = h; c.PR = RET; c.r[1] = reg
        try: c.run(CODE, (RET,)); res.append(False)
        except AssertionError: res.append(True)
    check(f'{what} is an error', all(res), res)
print(f'{time.time() - t:.0f} s'); print('ALL PASS' if not fails else f'{len(fails)} FAILED: {fails}'); sys.exit(bool(fails))
