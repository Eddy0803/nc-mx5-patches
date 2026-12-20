"""The SH-2E emulator every test in tests/ uses: runs patch code straight from a ROM image, with RAM in a bytearray.

It covers the SH-2E subset the patches use. A test subclasses CPU when it needs more: more instructions go in decode()
(decoded once per opcode, then reused: that is what makes long runs quick); a stub for factory code at one address, or
anything else that depends on the pc or the machine state, goes in step(), in the outermost class.
load(name) loads scripts/<name>.py (the patch builders and address sets).
"""
import os, struct, importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


f2b = lambda v: struct.pack('>f', v)
b2f = lambda b: struct.unpack('>f', b)[0]
_u16 = struct.Struct('>H').unpack_from
_U16, _U32, _P16 = struct.Struct('>H').unpack, struct.Struct('>I').unpack, struct.Struct('>H').pack
_PF, _UF = struct.Struct('>f').pack, struct.Struct('>f').unpack

class CPU:
    def __init__(self, rom, ram):
        self.rom, self.ram = rom, ram
        self.r = [0] * 16; self.fr = [0.0] * 16; self.T = 0; self.PR = 0; self.tr, self.tf = set(), set(); self.FPUL = 0
    def mem(self, a, n):
        a &= 0xFFFFFFFF
        if a < 0x100000: return bytes(self.rom[a:a + n])
        assert a >= 0xFFFF0000, hex(a); o = a - 0xFFFF0000; return bytes(self.ram[o:o + n])
    def wmem(self, a, d):
        a &= 0xFFFFFFFF; assert a >= 0xFFFF0000, f'write to 0x{a:08X}'; o = a - 0xFFFF0000; self.ram[o:o + len(d)] = d
    def setr(self, n, v): self.r[n] = v & 0xFFFFFFFF; self.tr.add(n)
    def setf(self, n, v): self.fr[n] = _UF(_PF(v))[0]; self.tf.add(n)      # rounded to single precision, as the FPU holds it
    sx8 = staticmethod(lambda b: b - 256 if b & 0x80 else b)
    def s32(self, v): return v - (1 << 32) if v & 0x80000000 else v
    _ops = {}                                    # opcode -> handler, per class (filled as the code runs)
    def __init_subclass__(cls, **kw):
        super().__init_subclass__(**kw); cls._ops = {}
    def step(self, pc, slot=False):
        """run the instruction at pc -> the next pc. Each opcode is decoded once per class (decode), then reused."""
        op = _u16(self.rom, pc)[0]
        try: h = self._ops[op]
        except KeyError: h = self._ops[op] = self.decode(op)
        return h(self, pc, slot)
    def decode(self, op):
        """-> handler(cpu, pc, slot) -> next pc, for this opcode. A subclass adds instructions by overriding this (and
        calling super().decode(op) for the rest); what it returns may depend on the opcode only. A subclass that needs
        the pc or the machine state to decide overrides step() instead, and must then be the outermost class."""
        n, m, d = (op >> 8) & 15, (op >> 4) & 15, op & 0xFF; hi = op >> 12; x = op & 15
        if hi == 0xD:
            def h(c, pc, slot): c.setr(n, _U32(c.mem((pc & ~3) + 4 + d * 4, 4))[0]); return pc + 2
        elif op >> 8 == 0xC7:
            def h(c, pc, slot): c.setr(0, (pc & ~3) + 4 + d * 4); return pc + 2
        elif hi == 0xE:
            v = self.sx8(d)
            def h(c, pc, slot): c.setr(n, v); return pc + 2
        elif op & 0xF00F == 0x6000:
            def h(c, pc, slot): c.setr(n, c.sx8(c.mem(c.r[m], 1)[0])); return pc + 2
        elif op & 0xF00F == 0x6001:
            def h(c, pc, slot): w = _U16(c.mem(c.r[m], 2))[0]; c.setr(n, w - 65536 if w & 0x8000 else w); return pc + 2
        elif op & 0xF00F == 0x6002:
            def h(c, pc, slot): c.setr(n, _U32(c.mem(c.r[m], 4))[0]); return pc + 2
        elif op & 0xF00F == 0x6003:
            def h(c, pc, slot): c.setr(n, c.r[m]); return pc + 2
        elif op & 0xF00F == 0x600C:
            def h(c, pc, slot): c.setr(n, c.r[m] & 0xFF); return pc + 2
        elif op & 0xF00F == 0x600D:
            def h(c, pc, slot): c.setr(n, c.r[m] & 0xFFFF); return pc + 2
        elif op & 0xF00F == 0x2000:
            def h(c, pc, slot): c.wmem(c.r[n], bytes([c.r[m] & 0xFF])); return pc + 2
        elif op & 0xF00F == 0x2001:
            def h(c, pc, slot): c.wmem(c.r[n], _P16(c.r[m] & 0xFFFF)); return pc + 2
        elif op & 0xF00F == 0x2009:
            def h(c, pc, slot): c.setr(n, c.r[n] & c.r[m]); return pc + 2
        elif op & 0xF00F == 0x2008:
            def h(c, pc, slot): c.T = int((c.r[n] & c.r[m]) == 0); return pc + 2
        elif op & 0xF00F == 0x3000:
            def h(c, pc, slot): c.T = int(c.r[n] == c.r[m]); return pc + 2
        elif op & 0xF00F == 0x3002:
            def h(c, pc, slot): c.T = int(c.r[n] >= c.r[m]); return pc + 2
        elif op & 0xF00F == 0x3003:
            def h(c, pc, slot): c.T = int(c.s32(c.r[n]) >= c.s32(c.r[m])); return pc + 2
        elif op & 0xF00F == 0x3006:
            def h(c, pc, slot): c.T = int(c.r[n] > c.r[m]); return pc + 2
        elif op & 0xF00F == 0x3007:
            def h(c, pc, slot): c.T = int(c.s32(c.r[n]) > c.s32(c.r[m])); return pc + 2
        elif op & 0xF00F == 0x300C:
            def h(c, pc, slot): c.setr(n, c.r[n] + c.r[m]); return pc + 2
        elif op & 0xF0FF == 0x4008:
            def h(c, pc, slot): c.setr(n, c.r[n] << 2); return pc + 2
        elif op >> 8 == 0x88:
            v = self.sx8(d) & 0xFFFFFFFF
            def h(c, pc, slot): c.T = int(c.r[0] == v); return pc + 2
        elif op >> 8 == 0x84:
            def h(c, pc, slot): c.setr(0, c.sx8(c.mem(c.r[m] + x, 1)[0])); return pc + 2
        elif op >> 8 == 0x80:
            def h(c, pc, slot): c.wmem(c.r[m] + x, bytes([c.r[0] & 0xFF])); return pc + 2
        elif op >> 8 == 0x85:
            def h(c, pc, slot): w = _U16(c.mem(c.r[m] + x * 2, 2))[0]; c.setr(0, w - 65536 if w & 0x8000 else w); return pc + 2
        elif op >> 8 == 0x81:
            def h(c, pc, slot): c.wmem(c.r[m] + x * 2, _P16(c.r[0] & 0xFFFF)); return pc + 2
        elif op & 0xF0FF == 0x0029:
            def h(c, pc, slot): c.setr(n, c.T); return pc + 2
        elif hi == 0x7:
            v = self.sx8(d)
            def h(c, pc, slot): c.setr(n, c.r[n] + v); return pc + 2
        elif op == 0x0009:
            def h(c, pc, slot): return pc + 2
        elif op & 0xF00F == 0xF008:
            def h(c, pc, slot): c.setf(n, b2f(c.mem(c.r[m], 4))); return pc + 2
        elif op & 0xF00F == 0xF009:
            def h(c, pc, slot): c.setf(n, b2f(c.mem(c.r[m], 4))); c.setr(m, c.r[m] + 4); return pc + 2
        elif op & 0xF00F == 0xF006:
            def h(c, pc, slot): c.setf(n, b2f(c.mem(c.r[0] + c.r[m], 4))); return pc + 2
        elif op & 0xF00F == 0xF007:
            def h(c, pc, slot): c.wmem(c.r[0] + c.r[n], f2b(c.fr[m])); return pc + 2
        elif op & 0xF00F == 0xF00A:
            def h(c, pc, slot): c.wmem(c.r[n], f2b(c.fr[m])); return pc + 2
        elif op & 0xF0FF == 0xF08D:
            def h(c, pc, slot): c.setf(n, 0.0); return pc + 2
        elif op & 0xF0FF == 0xF05D:
            def h(c, pc, slot): c.setf(n, abs(c.fr[n])); return pc + 2
        elif op & 0xF00F == 0xF005:
            def h(c, pc, slot): c.T = int(c.fr[n] > c.fr[m]); return pc + 2
        elif op & 0xF00F == 0xF00C:
            def h(c, pc, slot): c.setf(n, c.fr[m]); return pc + 2
        elif op & 0xF0FF == 0x405A:                                                          # lds rn,fpul
            def h(c, pc, slot): c.FPUL = c.r[n]; return pc + 2
        elif op & 0xF0FF == 0xF02D:                                                          # float fpul,frn
            def h(c, pc, slot): c.setf(n, float(c.s32(c.FPUL))); return pc + 2
        elif op & 0xF0FF == 0xF03D:                                                          # ftrc frn,fpul
            def h(c, pc, slot): c.FPUL = int(c.fr[n]) & 0xFFFFFFFF; return pc + 2
        elif op & 0xF0FF == 0x005A:                                                          # sts fpul,rn
            def h(c, pc, slot): c.setr(n, c.FPUL); return pc + 2
        elif op & 0xF0FF == 0xF09D:                                                          # fldi1 frn
            def h(c, pc, slot): c.setf(n, 1.0); return pc + 2
        elif op & 0xF0FF == 0x4019:                                                          # shlr8 rn
            def h(c, pc, slot): c.setr(n, c.r[n] >> 8); return pc + 2
        elif op & 0xF0FF == 0x4029:                                                          # shlr16 rn
            def h(c, pc, slot): c.setr(n, c.r[n] >> 16); return pc + 2
        elif op & 0xF00F == 0xF000:
            def h(c, pc, slot): c.setf(n, c.fr[n] + c.fr[m]); return pc + 2
        elif op & 0xF00F == 0xF001:
            def h(c, pc, slot): c.setf(n, c.fr[n] - c.fr[m]); return pc + 2
        elif op & 0xF00F == 0xF002:
            def h(c, pc, slot): c.setf(n, c.fr[n] * c.fr[m]); return pc + 2
        elif op & 0xF00F == 0xF003:
            def h(c, pc, slot): c.setf(n, c.fr[n] / c.fr[m]); return pc + 2
        elif op >> 8 in (0x89, 0x8B):                                                        # bt / bf
            want = 1 if op >> 8 == 0x89 else 0; dd = self.sx8(d) * 2 + 4
            def h(c, pc, slot):
                assert not slot
                return pc + dd if c.T == want else pc + 2
        elif hi == 0xA:                                                                      # bra (delay slot)
            dd = op & 0xFFF; dd = (dd - 4096 if dd & 0x800 else dd) * 2 + 4
            def h(c, pc, slot): c.step(pc + 2, True); return pc + dd
        elif op == 0x000B:                                                                   # rts
            def h(c, pc, slot): t = c.PR; c.step(pc + 2, True); return t
        elif op & 0xF0FF == 0x402B:                                                          # jmp @Rn
            def h(c, pc, slot): t = c.r[n]; c.step(pc + 2, True); return t
        else:
            def h(c, pc, slot): raise NotImplementedError(f'{op:04X} @ {pc:05X}')
        return h
    def call(self, a, stop_at=None):
        self.PR = 0xDEAD0; pc = a; k = 0; self.stopped = False
        while pc != 0xDEAD0:
            if pc == stop_at: self.stopped = True; break       # handed over to the factory routine
            pc = self.step(pc); k += 1; assert k < 800
        return self
