"""The SH-2E emulator every self-test uses: runs patch code straight from a ROM image, with RAM in a bytearray.

It does what the chip does, also where that hurts: a word or long at an odd address, a branch in a delay slot or a write
to flash stops the test (on the car they restart the ECU or do nothing), and a load from the literal pool in the slot of a
jump reads from where the jump goes to.

run()   from an address to the first one in `stop`. Code that has run often is turned into Python functions (class
        _Trace), several times quicker than one instruction at a time.
step()  one instruction. decode() has what each one does; tests/test_sh2emu.py holds the two against each other.
A test that needs a stub for factory code puts its address in `stop`, or overrides step() (run() then goes by step()).
load(name) loads scripts/<name>.py (the patch builders and address sets).
"""
import math, os, struct, importlib.util
from array import array

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


f2b = lambda v: struct.pack('>f', v)
b2f = lambda b: struct.unpack('>f', b)[0]
_S = {k: struct.Struct('>' + k) for k in 'hHIf'}
U2, S2, U4, F4 = (_S[k].unpack_from for k in 'HhIf')
P2, P4, PF = (_S[k].pack_into for k in 'HIf')
M, K, ROM_END, SIGN = 0xFFFFFFFF, 0xFFFF0000, 0x100000, 0x80000000
INF, NAN = float('inf'), float('nan')
s8 = lambda b: (b ^ 0x80) - 0x80
s32 = lambda v: (v ^ SIGN) - SIGN
s16 = lambda v: ((v & 0xFFFF) ^ 0x8000) - 0x8000


def _div(a, b):
    return a / b if b else NAN if a != a or not a else math.copysign(INF, a) * math.copysign(1, b)


def _ftrc(v):
    return int(v) & M if -2147483648.0 <= v < 2147483648.0 else 0x7FFFFFFF if v > 0 else SIGN


def _pc(pc, slot):
    """PC as an instruction at pc sees it: 4 on, or in the slot of a jump 2 past where that goes (slot = the address)"""
    if slot is False: return pc + 4
    assert slot is not True, 'a PC-relative load in the slot of a conditional branch'
    return slot + 2


class Rom(bytearray):
    """a ROM image that knows when it's changed, so run() doesn't have to look at the code again and again"""
    def __init__(self, *a):
        super().__init__(*a); self.live = {}

    def __setitem__(self, k, v):
        super().__setitem__(k, v)
        if self.live: self.live = {}


class CPU:
    HOT = 150                                    # runs from the same address before it's worth translating
    FPUL = SR = MACH = MACL = Q = M = GBR = VBR = 0
    FPSCR = 0x40001

    def __init__(self, rom, ram):
        self.rom, self.ram = rom, ram
        self.r = [0] * 16; self.fr = array('f', bytes(64)); self.T = 0; self.PR = 0; self.tr, self.tf = set(), set(); self.n = 0

    # ---- memory: ROM below 0x100000, RAM from 0xFFFF0000
    def mem(self, a, n):
        a &= M
        if a < ROM_END: return bytes(self.rom[a:a + n])
        assert a >= K, f'read at 0x{a:08X}'; return bytes(self.ram[a - K:a - K + n])
    def wmem(self, a, d):
        a &= M; assert a >= K, f'write to 0x{a:08X}'; self.ram[a - K:a - K + len(d)] = d
    def _at(self, a, odd):
        if a & odd: raise AssertionError(f'odd address 0x{a:08X}')
        if a >= K: return self.ram, a - K
        assert a < ROM_END, f'read at 0x{a:08X}'; return self.rom, a
    def rb(self, a): b, o = self._at(a & M, 0); return b[o]
    def rw(self, a): return S2(*self._at(a & M, 1))[0]
    def rl(self, a): return U4(*self._at(a & M, 3))[0]
    def rf(self, a): return F4(*self._at(a & M, 3))[0]
    def bad(self, a): raise AssertionError(f'write to 0x{a:08X}' if a < K else f'odd address 0x{a:08X}')
    def _to(self, a, odd):
        a &= M
        if a < K or a & odd: self.bad(a)
        return a - K
    def wb(self, a, v): self.ram[self._to(a, 0)] = v & 0xFF
    def ww(self, a, v): P2(self.ram, self._to(a, 1), v & 0xFFFF)
    def wl(self, a, v): P4(self.ram, self._to(a, 3), v & M)
    def wf(self, a, v): PF(self.ram, self._to(a, 3), v)

    def setr(self, n, v): self.r[n] = v & M; self.tr.add(n)
    def setf(self, n, v): self.fr[n] = v; self.tf.add(n)      # single precision, too large = infinity, as in the FPU
    sx8 = staticmethod(s8)
    def s32(self, v): return s32(v)

    # ---- one instruction at a time
    _ops = {}                                    # opcode -> handler, per class (filled as the code runs)
    def __init_subclass__(cls, **kw):
        super().__init_subclass__(**kw); cls._ops = {}
    def step(self, pc, slot=False):
        """run the instruction at pc -> the next pc. Each opcode is decoded once per class (decode), then reused."""
        op = U2(self.rom, pc)[0]
        try: h = self._ops[op]
        except KeyError: h = self._ops[op] = self.decode(op)
        return h(self, pc, slot)
    def decode(self, op):
        """-> handler(cpu, pc, slot) -> next pc, for this opcode. What it returns may depend on the opcode only."""
        n, m, d = (op >> 8) & 15, (op >> 4) & 15, op & 0xFF; hi, x, s = op >> 12, op & 15, s8(d)
        two, one, top = op & 0xF00F, op & 0xF0FF, op >> 8
        # ---- moves
        if hi == 0xD:
            def h(c, pc, slot): c.setr(n, c.rl((_pc(pc, slot) & ~3) + d * 4)); return pc + 2
        elif hi == 0x9:
            def h(c, pc, slot): c.setr(n, c.rw(_pc(pc, slot) + d * 2)); return pc + 2
        elif top == 0xC7:
            def h(c, pc, slot): c.setr(0, (_pc(pc, slot) & ~3) + d * 4); return pc + 2
        elif hi == 0xE:
            def h(c, pc, slot): c.setr(n, s); return pc + 2
        elif two == 0x6000:
            def h(c, pc, slot): c.setr(n, s8(c.rb(c.r[m]))); return pc + 2
        elif two == 0x6001:
            def h(c, pc, slot): c.setr(n, c.rw(c.r[m])); return pc + 2
        elif two == 0x6002:
            def h(c, pc, slot): c.setr(n, c.rl(c.r[m])); return pc + 2
        elif two == 0x6003:
            def h(c, pc, slot): c.setr(n, c.r[m]); return pc + 2
        elif two in (0x6004, 0x6005, 0x6006):
            def h(c, pc, slot):
                a = c.r[m]; v = s8(c.rb(a)) if x == 4 else c.rw(a) if x == 5 else c.rl(a)
                if n != m: c.setr(m, a + (1 << x - 4))
                c.setr(n, v); return pc + 2
        elif two == 0x2000:
            def h(c, pc, slot): c.wb(c.r[n], c.r[m]); return pc + 2
        elif two == 0x2001:
            def h(c, pc, slot): c.ww(c.r[n], c.r[m]); return pc + 2
        elif two == 0x2002:
            def h(c, pc, slot): c.wl(c.r[n], c.r[m]); return pc + 2
        elif two in (0x2004, 0x2005, 0x2006):
            def h(c, pc, slot):
                v = c.r[m]; c.setr(n, c.r[n] - (1 << x - 4)); (c.wb, c.ww, c.wl)[x - 4](c.r[n], v); return pc + 2
        elif top == 0x84:
            def h(c, pc, slot): c.setr(0, s8(c.rb(c.r[m] + x))); return pc + 2
        elif top == 0x85:
            def h(c, pc, slot): c.setr(0, c.rw(c.r[m] + x * 2)); return pc + 2
        elif hi == 0x5:
            def h(c, pc, slot): c.setr(n, c.rl(c.r[m] + x * 4)); return pc + 2
        elif top == 0x80:
            def h(c, pc, slot): c.wb(c.r[m] + x, c.r[0]); return pc + 2
        elif top == 0x81:
            def h(c, pc, slot): c.ww(c.r[m] + x * 2, c.r[0]); return pc + 2
        elif hi == 0x1:
            def h(c, pc, slot): c.wl(c.r[n] + x * 4, c.r[m]); return pc + 2
        elif two in (0x0004, 0x0005, 0x0006):
            def h(c, pc, slot): (c.wb, c.ww, c.wl)[x - 4](c.r[0] + c.r[n], c.r[m]); return pc + 2
        elif two == 0x000C:
            def h(c, pc, slot): c.setr(n, s8(c.rb(c.r[0] + c.r[m]))); return pc + 2
        elif two == 0x000D:
            def h(c, pc, slot): c.setr(n, c.rw(c.r[0] + c.r[m])); return pc + 2
        elif two == 0x000E:
            def h(c, pc, slot): c.setr(n, c.rl(c.r[0] + c.r[m])); return pc + 2
        elif one == 0x0029:
            def h(c, pc, slot): c.setr(n, c.T); return pc + 2
        elif two == 0x6008:                                                                  # swap.b
            def h(c, pc, slot): v = c.r[m]; c.setr(n, (v & 0xFFFF0000) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF)); return pc + 2
        elif two == 0x6009:                                                                  # swap.w
            def h(c, pc, slot): v = c.r[m]; c.setr(n, (v << 16) | (v >> 16)); return pc + 2
        elif two == 0x200D:                                                                  # xtrct
            def h(c, pc, slot): c.setr(n, (c.r[n] >> 16) | (c.r[m] << 16)); return pc + 2
        # ---- sums and compares
        elif two == 0x300C:
            def h(c, pc, slot): c.setr(n, c.r[n] + c.r[m]); return pc + 2
        elif hi == 0x7:
            def h(c, pc, slot): c.setr(n, c.r[n] + s); return pc + 2
        elif two == 0x3008:
            def h(c, pc, slot): c.setr(n, c.r[n] - c.r[m]); return pc + 2
        elif two == 0x300E:                                                                  # addc
            def h(c, pc, slot): v = c.r[n] + c.r[m] + c.T; c.T = int(v > M); c.setr(n, v); return pc + 2
        elif two == 0x300A:                                                                  # subc
            def h(c, pc, slot): v = c.r[n] - c.r[m] - c.T; c.T = int(v < 0); c.setr(n, v); return pc + 2
        elif two == 0x600A:                                                                  # negc
            def h(c, pc, slot): v = -c.r[m] - c.T; c.T = int(v < 0); c.setr(n, v); return pc + 2
        elif two == 0x600B:
            def h(c, pc, slot): c.setr(n, -c.r[m]); return pc + 2
        elif top == 0x88:
            v = s & M
            def h(c, pc, slot): c.T = int(c.r[0] == v); return pc + 2
        elif two == 0x3000:
            def h(c, pc, slot): c.T = int(c.r[n] == c.r[m]); return pc + 2
        elif two == 0x3002:
            def h(c, pc, slot): c.T = int(c.r[n] >= c.r[m]); return pc + 2
        elif two == 0x3003:
            def h(c, pc, slot): c.T = int(s32(c.r[n]) >= s32(c.r[m])); return pc + 2
        elif two == 0x3006:
            def h(c, pc, slot): c.T = int(c.r[n] > c.r[m]); return pc + 2
        elif two == 0x3007:
            def h(c, pc, slot): c.T = int(s32(c.r[n]) > s32(c.r[m])); return pc + 2
        elif one == 0x4011:
            def h(c, pc, slot): c.T = int(s32(c.r[n]) >= 0); return pc + 2
        elif one == 0x4015:
            def h(c, pc, slot): c.T = int(s32(c.r[n]) > 0); return pc + 2
        elif one == 0x4010:                                                                  # dt
            def h(c, pc, slot): c.setr(n, c.r[n] - 1); c.T = int(c.r[n] == 0); return pc + 2
        elif two == 0x600C:
            def h(c, pc, slot): c.setr(n, c.r[m] & 0xFF); return pc + 2
        elif two == 0x600D:
            def h(c, pc, slot): c.setr(n, c.r[m] & 0xFFFF); return pc + 2
        elif two == 0x600E:
            def h(c, pc, slot): c.setr(n, s8(c.r[m] & 0xFF)); return pc + 2
        elif two == 0x600F:
            def h(c, pc, slot): c.setr(n, s16(c.r[m])); return pc + 2
        # ---- multiply and divide
        elif two == 0x0007:
            def h(c, pc, slot): c.MACL = (c.r[n] * c.r[m]) & M; return pc + 2
        elif two == 0x200F:
            def h(c, pc, slot): c.MACL = (s16(c.r[n]) * s16(c.r[m])) & M; return pc + 2
        elif two == 0x200E:
            def h(c, pc, slot): c.MACL = (c.r[n] & 0xFFFF) * (c.r[m] & 0xFFFF); return pc + 2
        elif two == 0x300D:                                                                  # dmuls.l
            def h(c, pc, slot): v = s32(c.r[n]) * s32(c.r[m]); c.MACL, c.MACH = v & M, (v >> 32) & M; return pc + 2
        elif two == 0x3005:                                                                  # dmulu.l
            def h(c, pc, slot): v = c.r[n] * c.r[m]; c.MACL, c.MACH = v & M, v >> 32; return pc + 2
        elif two == 0x2007:                                                                  # div0s
            def h(c, pc, slot): c.Q, c.M = c.r[n] >> 31, c.r[m] >> 31; c.T = int(c.Q != c.M); return pc + 2
        elif op == 0x0019:
            def h(c, pc, slot): c.Q = c.M = c.T = 0; return pc + 2
        elif two == 0x3004:                                                                  # div1
            def h(c, pc, slot):
                q0, c.Q, v = c.Q, c.r[n] >> 31, ((c.r[n] << 1) | c.T) & M
                w = v - c.r[m] if q0 == c.M else v + c.r[m]
                c.Q ^= c.M ^ int(w < 0 or w > M); c.setr(n, w); c.T = int(c.Q == c.M); return pc + 2
        # ---- bits
        elif two == 0x2009:
            def h(c, pc, slot): c.setr(n, c.r[n] & c.r[m]); return pc + 2
        elif two == 0x200A:
            def h(c, pc, slot): c.setr(n, c.r[n] ^ c.r[m]); return pc + 2
        elif two == 0x200B:
            def h(c, pc, slot): c.setr(n, c.r[n] | c.r[m]); return pc + 2
        elif two == 0x6007:
            def h(c, pc, slot): c.setr(n, ~c.r[m]); return pc + 2
        elif two == 0x2008:
            def h(c, pc, slot): c.T = int((c.r[n] & c.r[m]) == 0); return pc + 2
        elif top == 0xC8:
            def h(c, pc, slot): c.T = int((c.r[0] & d) == 0); return pc + 2
        elif top == 0xC9:
            def h(c, pc, slot): c.setr(0, c.r[0] & d); return pc + 2
        elif top == 0xCA:
            def h(c, pc, slot): c.setr(0, c.r[0] ^ d); return pc + 2
        elif top == 0xCB:
            def h(c, pc, slot): c.setr(0, c.r[0] | d); return pc + 2
        elif one in (0x4000, 0x4020):                                                        # shll, shal
            def h(c, pc, slot): c.T = c.r[n] >> 31; c.setr(n, c.r[n] << 1); return pc + 2
        elif one == 0x4001:                                                                  # shlr
            def h(c, pc, slot): c.T = c.r[n] & 1; c.setr(n, c.r[n] >> 1); return pc + 2
        elif one == 0x4021:                                                                  # shar
            def h(c, pc, slot): c.T = c.r[n] & 1; c.setr(n, s32(c.r[n]) >> 1); return pc + 2
        elif one == 0x4004:                                                                  # rotl
            def h(c, pc, slot): c.T = c.r[n] >> 31; c.setr(n, (c.r[n] << 1) | c.T); return pc + 2
        elif one == 0x4005:                                                                  # rotr
            def h(c, pc, slot): c.T = c.r[n] & 1; c.setr(n, (c.r[n] >> 1) | (c.T << 31)); return pc + 2
        elif one == 0x4024:                                                                  # rotcl
            def h(c, pc, slot): t = c.r[n] >> 31; c.setr(n, (c.r[n] << 1) | c.T); c.T = t; return pc + 2
        elif one == 0x4025:                                                                  # rotcr
            def h(c, pc, slot): t = c.r[n] & 1; c.setr(n, (c.r[n] >> 1) | (c.T << 31)); c.T = t; return pc + 2
        elif one in (0x4008, 0x4018, 0x4028):
            by = {0x08: 2, 0x18: 8, 0x28: 16}[d]
            def h(c, pc, slot): c.setr(n, c.r[n] << by); return pc + 2
        elif one in (0x4009, 0x4019, 0x4029):
            by = {0x09: 2, 0x19: 8, 0x29: 16}[d]
            def h(c, pc, slot): c.setr(n, c.r[n] >> by); return pc + 2
        # ---- the FPU
        elif two == 0xF008:
            def h(c, pc, slot): c.setf(n, c.rf(c.r[m])); return pc + 2
        elif two == 0xF009:
            def h(c, pc, slot): c.setf(n, c.rf(c.r[m])); c.setr(m, c.r[m] + 4); return pc + 2
        elif two == 0xF006:
            def h(c, pc, slot): c.setf(n, c.rf(c.r[0] + c.r[m])); return pc + 2
        elif two == 0xF00A:
            def h(c, pc, slot): c.wf(c.r[n], c.fr[m]); return pc + 2
        elif two == 0xF00B:
            def h(c, pc, slot): c.setr(n, c.r[n] - 4); c.wf(c.r[n], c.fr[m]); return pc + 2
        elif two == 0xF007:
            def h(c, pc, slot): c.wf(c.r[0] + c.r[n], c.fr[m]); return pc + 2
        elif two == 0xF00C:
            def h(c, pc, slot): c.setf(n, c.fr[m]); return pc + 2
        elif one in (0xF08D, 0xF09D):
            v = float(d == 0x9D)
            def h(c, pc, slot): c.setf(n, v); return pc + 2
        elif one == 0xF05D:
            def h(c, pc, slot): c.setf(n, abs(c.fr[n])); return pc + 2
        elif one == 0xF04D:
            def h(c, pc, slot): c.setf(n, -c.fr[n]); return pc + 2
        elif two == 0xF000:
            def h(c, pc, slot): c.setf(n, c.fr[n] + c.fr[m]); return pc + 2
        elif two == 0xF001:
            def h(c, pc, slot): c.setf(n, c.fr[n] - c.fr[m]); return pc + 2
        elif two == 0xF002:
            def h(c, pc, slot): c.setf(n, c.fr[n] * c.fr[m]); return pc + 2
        elif two == 0xF003:
            def h(c, pc, slot): c.setf(n, _div(c.fr[n], c.fr[m])); return pc + 2
        elif two == 0xF00E:                                                                  # fmac
            def h(c, pc, slot): c.setf(n, c.fr[n] + c.fr[0] * c.fr[m]); return pc + 2
        elif two == 0xF004:
            def h(c, pc, slot): c.T = int(c.fr[n] == c.fr[m]); return pc + 2
        elif two == 0xF005:
            def h(c, pc, slot): c.T = int(c.fr[n] > c.fr[m]); return pc + 2
        elif one == 0xF02D:                                                                  # float fpul,frn
            def h(c, pc, slot): c.setf(n, float(s32(c.FPUL))); return pc + 2
        elif one == 0xF03D:                                                                  # ftrc frn,fpul
            def h(c, pc, slot): c.FPUL = _ftrc(c.fr[n]); return pc + 2
        elif one == 0xF00D:                                                                  # fsts fpul,frn
            def h(c, pc, slot): c.setf(n, b2f(c.FPUL.to_bytes(4, 'big'))); return pc + 2
        elif one == 0xF01D:                                                                  # flds frn,fpul
            def h(c, pc, slot): c.FPUL = int.from_bytes(f2b(c.fr[n]), 'big'); return pc + 2
        # ---- special registers
        elif one in _LDS:
            at = _LDS[one]
            def h(c, pc, slot): setattr(c, at, c.r[n] & (0x3F3 if at == 'SR' else M)); return pc + 2
        elif one in _LDSL:
            at = _LDSL[one]
            def h(c, pc, slot): setattr(c, at, c.rl(c.r[n]) & (0x3F3 if at == 'SR' else M)); c.setr(n, c.r[n] + 4); return pc + 2
        elif one in _STS:
            at = _STS[one]
            def h(c, pc, slot): c.setr(n, getattr(c, at)); return pc + 2
        elif one in _STSL:
            at = _STSL[one]
            def h(c, pc, slot): c.setr(n, c.r[n] - 4); c.wl(c.r[n], getattr(c, at)); return pc + 2
        elif op in (0x0018, 0x0008):
            v = int(op == 0x0018)
            def h(c, pc, slot): c.T = v; return pc + 2
        elif op == 0x0009:
            def h(c, pc, slot): return pc + 2
        # ---- branches
        elif top in (0x89, 0x8B):                                                            # bt / bf
            want = int(top == 0x89)
            def h(c, pc, slot): assert not slot; return pc + 4 + s * 2 if c.T == want else pc + 2
        elif top in (0x8D, 0x8F):                                                            # bt/s, bf/s
            want = int(top == 0x8D)
            def h(c, pc, slot): assert not slot; t = c.T; c.step(pc + 2, True); return pc + 4 + (s * 2 if t == want else 0)
        elif hi in (0xA, 0xB):                                                               # bra, bsr
            dd = ((op & 0xFFF) ^ 0x800) - 0x800
            def h(c, pc, slot):
                assert not slot
                if hi == 0xB: c.PR = pc + 4
                t = pc + 4 + dd * 2; c.step(pc + 2, t); return t
        elif one in (0x400B, 0x402B):                                                        # jsr, jmp
            def h(c, pc, slot):
                assert not slot; t = c.r[n]
                if d == 0x0B: c.PR = pc + 4
                c.step(pc + 2, t); return t
        elif one in (0x0003, 0x0023):                                                        # bsrf, braf
            def h(c, pc, slot):
                assert not slot; t = (pc + 4 + c.r[n]) & M
                if d == 0x03: c.PR = pc + 4
                c.step(pc + 2, t); return t
        elif op == 0x000B:
            def h(c, pc, slot): assert not slot; t = c.PR; c.step(pc + 2, t); return t
        else:
            def h(c, pc, slot): raise NotImplementedError(f'{op:04X} @ {pc:05X}')
        return h

    # ---- from here to there
    stubs = {}                                   # address -> f(cpu) -> next pc: stands in for a factory routine there
    _traces = {}                                 # address -> [translated code], for every ROM (each checks that it fits)
    _heat = {}
    def run(self, pc, stop=(), limit=3000):
        """run from pc to an address in stop -> that address. self.n = the instructions it took (a branch and its delay
        slot are one); more than `limit` is an endless loop"""
        stop, self.n = frozenset(stop), 0; ends = stop.union(self.stubs) if self.stubs else stop
        while True:
            pc = self._go(pc, ends, limit)
            if pc in stop: return pc
            pc = self.stubs[pc](self); self.n += 1

    def _go(self, pc, stop, limit):
        self.tm = 0
        if type(self).step is not CPU.step or type(self).decode is not CPU.decode or type(self.rom) is not Rom:
            while pc not in stop:
                pc = self.step(pc); self.n += 1
                assert self.n < limit, 'no end'
            return pc
        live = self.rom.live.get(stop)
        if live is None: live = self.rom.live[stop] = {}
        while pc not in stop:
            f = live.get(pc)
            if f is None: f = self._find(pc, stop, live)
            if f: pc = f(self)
            else:                                                                             # not worth it yet: up to the next jump
                while True:
                    q = self.step(pc); self.n += 1
                    if q != pc + 2 or q in stop or self.n >= limit: break
                    pc = q
                pc = q
            assert self.n < limit, 'no end'
        t = self.tm
        if t:
            self.tr.update(i for i in range(16) if t >> i & 1); self.tf.update(i for i in range(16) if t >> i + 16 & 1)
        return pc

    def _find(self, pc, stop, live):
        rom, key = self.rom, (pc, stop)
        for f, used in self._traces.get(key, ()):
            if all(rom.startswith(b, a) for a, b in used): live[pc] = f; return f
        h = self._heat[key] = self._heat.get(key, 0) + 1
        if h < self.HOT: return None
        self._heat[key] = 0; t = _Trace(rom, pc, stop).make()
        if t is None: live[pc] = False; return False                                          # (nothing here that can be translated)
        self._traces.setdefault(key, []).append(t); live[pc] = t[0]; return t[0]

    def call(self, a, stop_at=None):
        self.PR = 0xDEAD0; stop = {0xDEAD0} if stop_at is None else {0xDEAD0, stop_at}       # (stop_at: handed over to the factory routine)
        self.stopped = self.run(a, stop, 20000) != 0xDEAD0
        return self


CPU.Rom = Rom
_LDS = {0x400A: 'MACH', 0x401A: 'MACL', 0x402A: 'PR', 0x405A: 'FPUL', 0x406A: 'FPSCR', 0x400E: 'SR', 0x401E: 'GBR', 0x402E: 'VBR'}
_LDSL = {0x4006: 'MACH', 0x4016: 'MACL', 0x4026: 'PR', 0x4056: 'FPUL', 0x4066: 'FPSCR', 0x4007: 'SR', 0x4017: 'GBR', 0x4027: 'VBR'}
_STS = {0x000A: 'MACH', 0x001A: 'MACL', 0x002A: 'PR', 0x005A: 'FPUL', 0x006A: 'FPSCR', 0x0002: 'SR', 0x0012: 'GBR', 0x0022: 'VBR'}
_STSL = {0x4002: 'MACH', 0x4012: 'MACL', 0x4022: 'PR', 0x4052: 'FPUL', 0x4062: 'FPSCR', 0x4003: 'SR', 0x4013: 'GBR', 0x4023: 'VBR'}


class _No(Exception): pass


class _Trace:
    """The code from one address on, as one Python function f(cpu) -> next pc. It follows jumps and calls it knows the
    target of, goes straight on at a conditional branch (the other way leaves the function), and stops at an address in
    `stop`, at one it has already been, or at an instruction it can't do (step() does that one).
    Values from the literal pool are known when it is made, so most RAM addresses are plain numbers in the Python code."""
    MAX = 70
    ENV = dict(U2=U2, S2=S2, U4=U4, F4=F4, P2=P2, P4=P4, PF=PF, M=M, K=K, SIGN=SIGN, div=_div, ftrc=_ftrc, b2f=b2f, f2b=f2b)

    def __init__(self, rom, pc, stop):
        self.rom, self.pc, self.stop = rom, pc, stop
        self.out, self.k, self.pr, self.tm, self.n, self.used = [], {}, None, 0, 0, set()
        self.t_here = self.t_new = False         # T is in the local variable T; it isn't in cpu.T yet

    def make(self):
        pc, seen = self.pc, set()
        while pc is not None:
            if pc in seen or (seen and pc in self.stop) or self.n >= self.MAX: self.leave(pc); break
            old = self.out[:], dict(self.k), self.pr, self.tm, self.n, set(self.used), self.t_here, self.t_new
            try: nxt = self.one(pc)
            except _No:
                self.out, self.k, self.pr, self.tm, self.n, self.used, self.t_here, self.t_new = old
                if not seen: return None
                self.leave(pc); break
            seen.add(pc); pc = nxt
        body = '\n '.join(['def f(c):', 'r = c.r; fr = c.fr; ram = c.ram; rom = c.rom'] + self.out)
        env = dict(self.ENV); exec(compile(body, f'<sh2 {self.pc:05X}>', 'exec'), env)
        at = sorted(self.used); runs = []
        for a in at:
            if runs and runs[-1][1] == a: runs[-1][1] = a + 2
            else: runs.append([a, a + 2])
        return env['f'], [(a, bytes(self.rom[a:b])) for a, b in runs]

    # ---- pieces
    def do(self, line): self.out.append(line)
    def reg(self, n): return str(self.k[n]) if n in self.k else f'r[{n}]'
    def setr(self, n, e):
        if isinstance(e, int): self.k[n] = e = e & M
        else: self.k.pop(n, None)
        self.do(f'r[{n}] = {e}'); self.tm |= 1 << n
    def setf(self, n, e): self.do(f'fr[{n}] = {e}'); self.tm |= 1 << n + 16
    def setT(self, e): self.do(f'T = {e}'); self.t_here = self.t_new = True
    def T(self):
        if not self.t_here: self.do('T = c.T'); self.t_here = True
        return 'T'
    def leave(self, to, pad=''):
        if self.t_new: self.do(pad + 'c.T = +T')
        self.do(f'{pad}c.n += {self.n}')
        if self.tm: self.do(f'{pad}c.tm |= {self.tm}')
        self.do(f'{pad}return {to}')
    def lit(self, a, n):                                                                      # a value from the code itself
        self.used.update(range(a, a + n, 2)); return bytes(self.rom[a:a + n])
    def ea(self, regs, off=0):
        """the address regs + off: a number if they are known, else the name of the variable that has it"""
        if all(n in self.k for n in regs): return sum(self.k[n] for n in regs) + off & M
        e = ' + '.join([self.reg(n) for n in regs] + ([str(off)] if off else []))
        self.do(f'a = {e}' + (' & M' if '+' in e else '')); return 'a'
    ODD = {'b': 0, 'w': 1, 'l': 3, 'f': 3}
    def rd(self, kind, a):
        o = self.ODD[kind]; get = {'b': '{}[{}]', 'w': 'S2({}, {})[0]', 'l': 'U4({}, {})[0]', 'f': 'F4({}, {})[0]'}[kind]
        if isinstance(a, int):
            if a & o or ROM_END <= a < K: raise _No
            return get.format('ram', a - K) if a >= K else get.format('rom', a)
        return f"({get.format('ram', a + ' - K')} if {a} >= K{f' and not {a} & {o}' if o else ''} else c.r{kind}({a}))"
    def wr(self, kind, a, v):
        o = self.ODD[kind]
        if isinstance(a, int):
            if a & o or a < K: raise _No
            a = a - K
        else:
            self.do(f'if {a} < K' + (f' or {a} & {o}' if o else '') + f': c.bad({a})'); a = f'{a} - K'
        self.do({'b': f'ram[{a}] = {v} & 255', 'w': f'P2(ram, {a}, {v} & 65535)', 'l': f'P4(ram, {a}, {v})', 'f': f'PF(ram, {a}, {v})'}[kind])
    def signed(self, kind, a):
        v = self.rd(kind, a); return f'({v} ^ 128) - 128 & M' if kind == 'b' else f'{v} & M' if kind == 'w' else v
    def two(self, n, m, f, e):
        """r[n] from r[n] and r[m]: worked out now if both are known"""
        self.setr(n, f(self.k[n], self.k[m]) if n in self.k and m in self.k else e.format(self.reg(n), self.reg(m)))
    def sg(self, n): return str(s32(self.k[n])) if n in self.k else f'(r[{n}] ^ SIGN) - SIGN'

    # ---- one instruction (a branch with its delay slot) -> where it goes on, None if the function ends here
    def one(self, pc):
        op = U2(self.lit(pc, 2))[0]; n, d, hi, top, one = (op >> 8) & 15, op & 0xFF, op >> 12, op >> 8, op & 0xF0FF; s = s8(d)
        self.n += 1
        if top in (0x89, 0x8B):
            self.do(('if ' if top == 0x89 else 'if not ') + self.T() + ':'); self.leave(pc + 4 + s * 2, ' '); return pc + 2
        if top in (0x8D, 0x8F):
            self.do('q = ' + self.T()); self.slot(pc); self.do('if q:' if top == 0x8D else 'if not q:')
            self.leave(pc + 4 + s * 2, ' '); return pc + 4
        if hi in (0xA, 0xB) or one in (0x400B, 0x402B) or op == 0x000B:
            if hi in (0xA, 0xB): to = pc + 4 + (((op & 0xFFF) ^ 0x800) - 0x800) * 2
            elif op == 0x000B: to = self.pr
            else: to = self.k.get(n)
            if to is None: self.do('p = c.PR' if op == 0x000B else f'p = r[{n}]')
            if hi == 0xB or one == 0x400B: self.do(f'c.PR = {pc + 4}'); self.pr = pc + 4
            self.slot(pc, to)
            if to is None: self.leave('p')
            return to
        self.plain(op, pc + 4); return pc + 2

    def slot(self, pc, to=None):
        op = U2(self.lit(pc + 2, 2))[0]
        if op >> 12 in (0xA, 0xB) or op >> 8 in (0x89, 0x8B, 0x8D, 0x8F) or op == 0x000B or op & 0xF0FF in (0x400B, 0x402B, 0x0003, 0x0023): raise _No
        self.plain(op, None if to is None else to + 2)

    def plain(self, op, pc):
        """anything but a branch. pc: as the instruction sees it (None: only known when it runs)"""
        n, m, d = (op >> 8) & 15, (op >> 4) & 15, op & 0xFF; hi, x, s = op >> 12, op & 15, s8(d)
        two, one, top = op & 0xF00F, op & 0xF0FF, op >> 8; R, k = self.reg, self.k
        if (hi in (0x9, 0xD) or top == 0xC7) and pc is None: raise _No
        if hi == 0xD: self.setr(n, U4(self.lit((pc & ~3) + d * 4, 4))[0])
        elif hi == 0x9: self.setr(n, S2(self.lit(pc + d * 2, 2))[0])
        elif top == 0xC7: self.setr(0, (pc & ~3) + d * 4)
        elif hi == 0xE: self.setr(n, s)
        elif two in (0x6000, 0x6001, 0x6002): self.setr(n, self.signed('bwl'[x], self.ea((m,))))
        elif two == 0x6003: self.setr(n, k[m] if m in k else f'r[{m}]')
        elif two in (0x6004, 0x6005, 0x6006):
            v = self.signed('bwl'[x - 4], self.ea((m,)))
            if n == m: self.setr(n, v)
            else: self.do(f'v = {v}'); self.step_reg(m, 1 << x - 4); self.setr(n, 'v')
        elif two in (0x2000, 0x2001, 0x2002): self.wr('bwl'[x], self.ea((n,)), R(m))
        elif two in (0x2004, 0x2005, 0x2006):
            v = R(m)
            if n == m and n not in k: self.do(f'v = r[{m}]'); v = 'v'
            self.step_reg(n, -(1 << x - 4)); self.wr('bwl'[x - 4], self.ea((n,)), v)
        elif top in (0x84, 0x85): self.setr(0, self.signed('bw'[top & 1], self.ea((m,), x << (top & 1))))
        elif hi == 0x5: self.setr(n, self.rd('l', self.ea((m,), x * 4)))
        elif top in (0x80, 0x81): self.wr('bw'[top & 1], self.ea((m,), x << (top & 1)), R(0))
        elif hi == 0x1: self.wr('l', self.ea((n,), x * 4), R(m))
        elif two in (0x0004, 0x0005, 0x0006): self.wr('bwl'[x - 4], self.ea((0, n)), R(m))
        elif two in (0x000C, 0x000D, 0x000E): self.setr(n, self.signed('bwl'[x - 12], self.ea((0, m))))
        elif one == 0x0029: self.setr(n, '+' + self.T())
        elif two == 0x6008: self.setr(n, f'{R(m)} & 0xFFFF0000 | ({R(m)} & 255) << 8 | {R(m)} >> 8 & 255')
        elif two == 0x6009: self.setr(n, f'({R(m)} << 16 | {R(m)} >> 16) & M')
        elif two == 0x200D: self.setr(n, f'({R(n)} >> 16 | {R(m)} << 16) & M')
        elif two == 0x300C: self.two(n, m, lambda a, b: a + b, '{} + {} & M')
        elif hi == 0x7: self.step_reg(n, s)
        elif two == 0x3008: self.two(n, m, lambda a, b: a - b, '{} - {} & M')
        elif two == 0x300E: self.do(f'v = {R(n)} + {R(m)} + {self.T()}'); self.setT('v > M'); self.setr(n, 'v & M')
        elif two == 0x300A: self.do(f'v = {R(n)} - {R(m)} - {self.T()}'); self.setT('v < 0'); self.setr(n, 'v & M')
        elif two == 0x600A: self.do(f'v = -{R(m)} - {self.T()}'); self.setT('v < 0'); self.setr(n, 'v & M')
        elif two == 0x600B: self.setr(n, -k[m] if m in k else f'-r[{m}] & M')
        elif top == 0x88: self.setT(f'{R(0)} == {s & M}')
        elif two == 0x3000: self.setT(f'{R(n)} == {R(m)}')
        elif two == 0x3002: self.setT(f'{R(n)} >= {R(m)}')
        elif two == 0x3006: self.setT(f'{R(n)} > {R(m)}')
        elif two == 0x3003: self.setT(f'({R(n)} ^ SIGN) >= ({R(m)} ^ SIGN)')
        elif two == 0x3007: self.setT(f'({R(n)} ^ SIGN) > ({R(m)} ^ SIGN)')
        elif one == 0x4011: self.setT(f'{R(n)} < SIGN')
        elif one == 0x4015: self.setT(f'0 < {R(n)} < SIGN')
        elif one == 0x4010: self.step_reg(n, -1); self.setT(f'{R(n)} == 0')
        elif two == 0x600C: self.setr(n, k[m] & 0xFF if m in k else f'r[{m}] & 255')
        elif two == 0x600D: self.setr(n, k[m] & 0xFFFF if m in k else f'r[{m}] & 65535')
        elif two == 0x600E: self.setr(n, s8(k[m] & 0xFF) if m in k else f'(r[{m}] & 255 ^ 128) - 128 & M')
        elif two == 0x600F: self.setr(n, s16(k[m]) if m in k else f'(r[{m}] & 65535 ^ 32768) - 32768 & M')
        elif two == 0x0007: self.do(f'c.MACL = {R(n)} * {R(m)} & M')
        elif two == 0x200E: self.do(f'c.MACL = ({R(n)} & 65535) * ({R(m)} & 65535)')
        elif two == 0x200F: self.do(f'c.MACL = (({R(n)} & 65535 ^ 32768) - 32768) * (({R(m)} & 65535 ^ 32768) - 32768) & M')
        elif two == 0x300D: self.do(f'v = ({self.sg(n)}) * ({self.sg(m)}); c.MACL = v & M; c.MACH = v >> 32 & M')
        elif two == 0x3005: self.do(f'v = {R(n)} * {R(m)}; c.MACL = v & M; c.MACH = v >> 32')
        elif two == 0x2009: self.two(n, m, lambda a, b: a & b, '{} & {}')
        elif two == 0x200A: self.two(n, m, lambda a, b: a ^ b, '{} ^ {}')
        elif two == 0x200B: self.two(n, m, lambda a, b: a | b, '{} | {}')
        elif two == 0x6007: self.setr(n, ~k[m] if m in k else f'r[{m}] ^ M')
        elif two == 0x2008: self.setT(f'{R(n)} == 0' if n == m else f'({R(n)} & {R(m)}) == 0')
        elif top == 0xC8: self.setT(f'({R(0)} & {d}) == 0')
        elif top == 0xC9: self.setr(0, k[0] & d if 0 in k else f'r[0] & {d}')
        elif top == 0xCA: self.setr(0, k[0] ^ d if 0 in k else f'r[0] ^ {d}')
        elif top == 0xCB: self.setr(0, k[0] | d if 0 in k else f'r[0] | {d}')
        elif one in (0x4000, 0x4020): self.setT(f'{R(n)} >> 31'); self.setr(n, k[n] << 1 if n in k else f'r[{n}] << 1 & M')
        elif one == 0x4001: self.setT(f'{R(n)} & 1'); self.setr(n, k[n] >> 1 if n in k else f'r[{n}] >> 1')
        elif one == 0x4021: self.setT(f'{R(n)} & 1'); self.setr(n, f'({self.sg(n)}) >> 1 & M')
        elif one == 0x4004: self.setT(f'{R(n)} >> 31'); self.setr(n, f'{R(n)} << 1 & M | T')
        elif one == 0x4005: self.setT(f'{R(n)} & 1'); self.setr(n, f'{R(n)} >> 1 | T << 31')
        elif one == 0x4024: self.do(f'v = {R(n)}'); t = self.T(); self.setr(n, f'v << 1 & M | {t}'); self.setT('v >> 31')
        elif one == 0x4025: self.do(f'v = {R(n)}'); t = self.T(); self.setr(n, f'v >> 1 | {t} << 31'); self.setT('v & 1')
        elif one in (0x4008, 0x4018, 0x4028): by = {8: 2, 0x18: 8, 0x28: 16}[d]; self.setr(n, k[n] << by if n in k else f'r[{n}] << {by} & M')
        elif one in (0x4009, 0x4019, 0x4029): by = {9: 2, 0x19: 8, 0x29: 16}[d]; self.setr(n, k[n] >> by if n in k else f'r[{n}] >> {by}')
        elif two == 0xF008: self.setf(n, self.rd('f', self.ea((m,))))
        elif two == 0xF009: self.setf(n, self.rd('f', self.ea((m,)))); self.step_reg(m, 4)
        elif two == 0xF006: self.setf(n, self.rd('f', self.ea((0, m))))
        elif two == 0xF00A: self.wr('f', self.ea((n,)), f'fr[{m}]')
        elif two == 0xF00B: self.step_reg(n, -4); self.wr('f', self.ea((n,)), f'fr[{m}]')
        elif two == 0xF007: self.wr('f', self.ea((0, n)), f'fr[{m}]')
        elif two == 0xF00C: self.setf(n, f'fr[{m}]')
        elif one in (0xF08D, 0xF09D): self.setf(n, '1.0' if d == 0x9D else '0.0')
        elif one == 0xF05D: self.setf(n, f'abs(fr[{n}])')
        elif one == 0xF04D: self.setf(n, f'-fr[{n}]')
        elif two in (0xF000, 0xF001, 0xF002): self.setf(n, f"fr[{n}] {'+-*'[x]} fr[{m}]")
        elif two == 0xF003: self.do(f'v = fr[{m}]'); self.setf(n, f'fr[{n}] / v if v else div(fr[{n}], v)')
        elif two == 0xF00E: self.setf(n, f'fr[{n}] + fr[0] * fr[{m}]')
        elif two == 0xF004: self.setT(f'fr[{n}] == fr[{m}]')
        elif two == 0xF005: self.setT(f'fr[{n}] > fr[{m}]')
        elif one == 0xF02D: self.setf(n, '(c.FPUL ^ SIGN) - SIGN')
        elif one == 0xF03D: self.do(f'c.FPUL = ftrc(fr[{n}])')
        elif one == 0xF00D: self.setf(n, "b2f(c.FPUL.to_bytes(4, 'big'))")
        elif one == 0xF01D: self.do(f"c.FPUL = int.from_bytes(f2b(fr[{n}]), 'big')")
        elif one in _LDS:
            at = _LDS[one]; self.do(f'c.{at} = {R(n)}' + (' & 0x3F3' if at == 'SR' else ''))
            if at == 'PR': self.pr = k.get(n)
        elif one in _LDSL:
            at = _LDSL[one]; self.do(f"c.{at} = {self.rd('l', self.ea((n,)))}" + (' & 0x3F3' if at == 'SR' else '')); self.step_reg(n, 4)
            if at == 'PR': self.pr = None
        elif one in _STS: self.setr(n, f'c.{_STS[one]}')
        elif one in _STSL: self.step_reg(n, -4); self.wr('l', self.ea((n,)), f'c.{_STSL[one]}')
        elif op in (0x0018, 0x0008): self.setT(str(int(op == 0x0018)))
        elif op != 0x0009: raise _No                                                          # (divide steps, anything rare: step() has it)

    def step_reg(self, n, by): self.setr(n, self.k[n] + by if n in self.k else f'r[{n}] + {by} & M' if by >= 0 else f'r[{n}] - {-by} & M')
