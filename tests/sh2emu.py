"""The SH-2E emulator every test in tests/ uses: runs patch code straight from a ROM image, with RAM in a bytearray.

It covers the SH-2E subset the patches use. A test subclasses CPU when it needs more: push / pop of PR, calls into the
factory code it stubs out, and so on. load(name) loads scripts/<name>.py (the patch builders and address sets).
"""
import os, struct, importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    s = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


f2b = lambda v: struct.pack('>f', v)
b2f = lambda b: struct.unpack('>f', b)[0]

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
    def setf(self, n, v): self.fr[n] = b2f(f2b(v)); self.tf.add(n)
    sx8 = staticmethod(lambda b: b - 256 if b & 0x80 else b)
    def s32(self, v): return v - (1 << 32) if v & 0x80000000 else v
    def step(self, pc, slot=False):
        op = struct.unpack_from('>H', self.rom, pc)[0]; n, m, d = (op >> 8) & 15, (op >> 4) & 15, op & 0xFF; hi = op >> 12; nx = pc + 2
        if hi == 0xD: self.setr(n, struct.unpack('>I', self.mem((pc & ~3) + 4 + d * 4, 4))[0])
        elif op >> 8 == 0xC7: self.setr(0, (pc & ~3) + 4 + d * 4)
        elif hi == 0xE: self.setr(n, self.sx8(d))
        elif op & 0xF00F == 0x6000: self.setr(n, self.sx8(self.mem(self.r[m], 1)[0]))
        elif op & 0xF00F == 0x6001: w = struct.unpack('>H', self.mem(self.r[m], 2))[0]; self.setr(n, w - 65536 if w & 0x8000 else w)
        elif op & 0xF00F == 0x6002: self.setr(n, struct.unpack('>I', self.mem(self.r[m], 4))[0])
        elif op & 0xF00F == 0x6003: self.setr(n, self.r[m])
        elif op & 0xF00F == 0x600C: self.setr(n, self.r[m] & 0xFF)
        elif op & 0xF00F == 0x600D: self.setr(n, self.r[m] & 0xFFFF)
        elif op & 0xF00F == 0x2000: self.wmem(self.r[n], bytes([self.r[m] & 0xFF]))
        elif op & 0xF00F == 0x2001: self.wmem(self.r[n], struct.pack('>H', self.r[m] & 0xFFFF))
        elif op & 0xF00F == 0x2002: self.wmem(self.r[n], struct.pack('>I', self.r[m] & 0xFFFFFFFF))  # mov.l Rm,@Rn
        elif op & 0xF00F == 0x2009: self.setr(n, self.r[n] & self.r[m])
        elif op & 0xF00F == 0x2008: self.T = int((self.r[n] & self.r[m]) == 0)
        elif op & 0xF00F == 0x3000: self.T = int(self.r[n] == self.r[m])
        elif op & 0xF00F == 0x3002: self.T = int(self.r[n] >= self.r[m])
        elif op & 0xF00F == 0x3003: self.T = int(self.s32(self.r[n]) >= self.s32(self.r[m]))
        elif op & 0xF00F == 0x3006: self.T = int(self.r[n] > self.r[m])
        elif op & 0xF00F == 0x3007: self.T = int(self.s32(self.r[n]) > self.s32(self.r[m]))
        elif op & 0xF00F == 0x300C: self.setr(n, self.r[n] + self.r[m])
        elif op & 0xF0FF == 0x4008: self.setr(n, self.r[n] << 2)
        elif op >> 8 == 0x88: self.T = int(self.r[0] == (self.sx8(d) & 0xFFFFFFFF))
        elif op >> 8 == 0x84: self.setr(0, self.sx8(self.mem(self.r[(op >> 4) & 15] + (op & 15), 1)[0]))
        elif op >> 8 == 0x80: self.wmem(self.r[(op >> 4) & 15] + (op & 15), bytes([self.r[0] & 0xFF]))
        elif op >> 8 == 0x85:
            w = struct.unpack('>H', self.mem(self.r[(op >> 4) & 15] + (op & 15) * 2, 2))[0]; self.setr(0, w - 65536 if w & 0x8000 else w)
        elif op >> 8 == 0x81: self.wmem(self.r[(op >> 4) & 15] + (op & 15) * 2, struct.pack('>H', self.r[0] & 0xFFFF))
        elif op & 0xF0FF == 0x0029: self.setr(n, self.T)
        elif hi == 0x7: self.setr(n, self.r[n] + self.sx8(d))
        elif op == 0x0009: pass
        elif op & 0xF00F == 0xF008: self.setf(n, b2f(self.mem(self.r[m], 4)))
        elif op & 0xF00F == 0xF009: self.setf(n, b2f(self.mem(self.r[m], 4))); self.setr(m, self.r[m] + 4)
        elif op & 0xF00F == 0xF006: self.setf(n, b2f(self.mem(self.r[0] + self.r[m], 4)))
        elif op & 0xF00F == 0xF007: self.wmem(self.r[0] + self.r[n], f2b(self.fr[m]))
        elif op & 0xF00F == 0xF00A: self.wmem(self.r[n], f2b(self.fr[m]))
        elif op & 0xF0FF == 0xF08D: self.setf(n, 0.0)
        elif op & 0xF0FF == 0xF05D: self.setf(n, abs(self.fr[n]))
        elif op & 0xF00F == 0xF005: self.T = int(self.fr[n] > self.fr[m])
        elif op & 0xF00F == 0xF00C: self.setf(n, self.fr[m])
        elif op & 0xF0FF == 0x405A: self.FPUL = self.r[n]                                   # lds rn,fpul
        elif op & 0xF0FF == 0xF02D: self.setf(n, float(self.s32(self.FPUL)))                # float fpul,frn
        elif op & 0xF0FF == 0xF03D: self.FPUL = int(self.fr[n]) & 0xFFFFFFFF                # ftrc frn,fpul
        elif op & 0xF0FF == 0x005A: self.setr(n, self.FPUL)                                 # sts fpul,rn
        elif op & 0xF0FF == 0xF09D: self.setf(n, 1.0)                                       # fldi1 frn
        elif op & 0xF0FF == 0x4019: self.setr(n, self.r[n] >> 8)                            # shlr8 rn
        elif op & 0xF0FF == 0x4029: self.setr(n, self.r[n] >> 16)                           # shlr16 rn
        elif op & 0xF00F == 0xF000: self.setf(n, self.fr[n] + self.fr[m])
        elif op & 0xF00F == 0xF001: self.setf(n, self.fr[n] - self.fr[m])
        elif op & 0xF00F == 0xF002: self.setf(n, self.fr[n] * self.fr[m])
        elif op & 0xF00F == 0xF003: self.setf(n, self.fr[n] / self.fr[m])
        elif op >> 8 in (0x89, 0x8B):
            assert not slot; take = self.T == (1 if op >> 8 == 0x89 else 0)
            return pc + 4 + self.sx8(d) * 2 if take else nx
        elif hi == 0xA:
            dd = op & 0xFFF; dd = dd - 4096 if dd & 0x800 else dd; self.step(pc + 2, True); return pc + 4 + dd * 2
        elif op == 0x000B: t = self.PR; self.step(pc + 2, True); return t              # rts
        elif op & 0xF0FF == 0x002A: self.setr(n, self.PR)                               # sts PR,Rn
        elif op & 0xF0FF == 0x402A: self.PR = self.r[n]                                 # lds Rn,PR
        elif op & 0xF0FF == 0x400B:                                                     # jsr @Rn
            self.PR = pc + 4; t = self.r[n]; self.step(pc + 2, True); return t
        elif op & 0xF0FF == 0x402B: t = self.r[n]; self.step(pc + 2, True); return t   # jmp @Rn
        else: raise NotImplementedError(f'{op:04X} @ {pc:05X}')
        return nx
    def call(self, a, stop_at=None):
        self.PR = 0xDEAD0; pc = a; k = 0; self.stopped = False
        while pc != 0xDEAD0:
            if pc == stop_at: self.stopped = True; break       # handed over to the factory routine
            pc = self.step(pc); k += 1; assert k < 800
        return self
