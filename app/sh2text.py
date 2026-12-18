"""Small two-pass SH-2 assembler (mnemonic text in, big-endian bytes out).

Only the instructions the patches here need. Every instruction is one 16-bit word. Pseudo-ops:
    name:                 label
    li    Rn, expr        mov.l @(disp,PC),Rn from the next .pool (literals de-duplicated)
    .pool                 place the literals used since the last .pool (aligned to 4)
    .align 4 | .long e | .word e | .byte e,...
Expressions are Python expressions over the labels and the symbols passed in (our own source only).
Operand order is the SH one: source first ("mov r1,r2" copies r1 into r2).
"""
import re, struct

_R = re.compile(r'^r(1[0-5]|[0-9])$')


class AsmError(Exception):
    pass


def _reg(s):
    m = _R.match(s.strip().lower())
    if not m: raise AsmError(f'not a register: {s!r}')
    return int(m.group(1))


def _split(ops):
    out, depth, cur = [], 0, ''
    for ch in ops:
        if ch == '(': depth += 1
        elif ch == ')': depth -= 1
        if ch == ',' and depth == 0: out.append(cur.strip()); cur = ''
        else: cur += ch
    if cur.strip(): out.append(cur.strip())
    return out


_ALU = {  # mnemonic: (base, kind)  kind 'nm' -> base | n<<8 | m<<4 ; 'n' -> base | n<<8
    'add': (0x300C, 'nm'), 'sub': (0x3008, 'nm'), 'and': (0x2009, 'nm'), 'or': (0x200B, 'nm'), 'xor': (0x200A, 'nm'),
    'tst': (0x2008, 'nm'), 'not': (0x6007, 'nm'), 'neg': (0x600B, 'nm'), 'cmp/eq': (0x3000, 'nm'),
    'cmp/hs': (0x3002, 'nm'), 'cmp/ge': (0x3003, 'nm'), 'cmp/hi': (0x3006, 'nm'), 'cmp/gt': (0x3007, 'nm'),
    'extu.b': (0x600C, 'nm'), 'extu.w': (0x600D, 'nm'), 'exts.b': (0x600E, 'nm'), 'exts.w': (0x600F, 'nm'),
    'cmp/pz': (0x4011, 'n'), 'cmp/pl': (0x4015, 'n'), 'dt': (0x4010, 'n'), 'movt': (0x0029, 'n'),
    'shll': (0x4000, 'n'), 'shlr': (0x4001, 'n'), 'shll2': (0x4008, 'n'), 'shlr2': (0x4009, 'n'),
    'shll8': (0x4018, 'n'), 'shlr8': (0x4019, 'n'), 'shll16': (0x4028, 'n'), 'shlr16': (0x4029, 'n'),
    'jsr': (0x400B, 'n@'), 'jmp': (0x402B, 'n@'),
}
_IMM0 = {'and': 0xC900, 'or': 0xCB00, 'xor': 0xCA00, 'tst': 0xC800, 'cmp/eq': 0x8800}
_BR8 = {'bt': 0x8900, 'bf': 0x8B00, 'bt/s': 0x8D00, 'bf/s': 0x8F00}
_SZ = {'b': 1, 'w': 2, 'l': 4}


def assemble(src, base, symbols=None):
    """-> (bytes, labels)"""
    syms = dict(symbols or {})
    lines = []
    for ln, raw in enumerate(src.splitlines(), 1):
        s = raw.split(';')[0].strip()
        while True:
            m = re.match(r'^([A-Za-z_.][\w.]*):\s*(.*)$', s)
            if not m: break
            lines.append((ln, 'label', m.group(1))); s = m.group(2).strip()
        if s: lines.append((ln, 'ins', s))
    labels = {}

    def ev(e, pc=None):
        e = e.strip()
        if e.startswith('#'): e = e[1:]
        try:
            return int(eval(e, {'__builtins__': {}}, {**syms, **labels}))
        except Exception as ex:
            raise AsmError(f'cannot evaluate {e!r}: {ex}')

    for pass_ in (1, 2):
        pc, out, pend = base, bytearray(), []      # pend: literal expressions waiting for the next .pool
        pool_at = {}                               # (pool index, expr) -> address
        pool_idx = 0

        def emit_w(w):
            nonlocal pc
            out.extend(struct.pack('>H', w & 0xFFFF)); pc += 2

        def lit_addr(e):
            return pool_at.get((pool_idx, e)) if pass_ == 2 else None

        # pass 2 needs the pool addresses before the li that uses them: precompute from pass-1 layout
        if pass_ == 2: pool_at.update(layout)
        for ln, kind, s in lines:
            try:
                if kind == 'label':
                    if pass_ == 1:
                        if s in labels: raise AsmError(f'label {s} defined twice')
                    labels[s] = pc; continue
                mn, _, rest = s.partition(' ')
                mn = mn.lower(); ops = _split(rest)
                if mn == '.pool':
                    while pc % 4: emit_w(0x0009)
                    for e in pend:
                        if pass_ == 1: pool_at[(pool_idx, e)] = pc
                        out.extend(struct.pack('>I', ev(e) & 0xFFFFFFFF if pass_ == 2 else 0)); pc += 4
                    pend = []; pool_idx += 1; continue
                if mn == '.align':
                    n = ev(ops[0])
                    while pc % n: emit_w(0x0009)
                    continue
                if mn in ('.long', '.word', '.byte'):
                    sz = {'.long': 4, '.word': 2, '.byte': 1}[mn]
                    for e in ops:
                        v = ev(e) if pass_ == 2 else 0
                        out.extend((v & ((1 << 8 * sz) - 1)).to_bytes(sz, 'big')); pc += sz
                    continue
                if pc % 2: raise AsmError('instruction at an odd address')
                emit_w(_encode(mn, ops, pc, ev, pass_, pend, lit_addr))
            except AsmError as e:
                raise AsmError(f'line {ln}: {s}: {e}')
        if pend: raise AsmError(f'literals {pend} with no .pool after them')
        if pass_ == 1: layout = dict(pool_at)
    return bytes(out), labels


def _encode(mn, ops, pc, ev, pass_, pend, lit_addr):
    p2 = pass_ == 2
    low = [o.lower().replace(' ', '') for o in ops]

    def disp_pc(tgt, scale, align):
        b = ((pc & ~3) if align else pc) + 4
        d = tgt - b
        if d % scale or not 0 <= d // scale <= 255: raise AsmError(f'PC-relative target out of range ({d})')
        return d // scale

    if mn == 'nop': return 0x0009
    if mn == 'rts': return 0x000B
    if mn == 'sett': return 0x0018
    if mn == 'rte': return 0x002B
    if mn == 'clrt': return 0x0008
    if mn == 'li':
        n = _reg(ops[0]); e = ops[1].strip()
        if e not in pend: pend.append(e)
        return 0xD000 | n << 8 | (disp_pc(lit_addr(e), 4, True) if p2 else 0)
    if mn == 'mova':
        if low[1] != 'r0': raise AsmError('mova needs r0')
        return 0xC700 | (disp_pc(ev(ops[0]), 4, True) if p2 else 0)
    if mn in _BR8:
        if not p2: return 0
        d = (ev(ops[0]) - pc - 4)
        if d % 2 or not -256 <= d <= 254: raise AsmError(f'branch out of range ({d})')
        return _BR8[mn] | ((d // 2) & 0xFF)
    if mn in ('bra', 'bsr'):
        if not p2: return 0
        d = (ev(ops[0]) - pc - 4)
        if d % 2 or not -4096 <= d <= 4094: raise AsmError(f'branch out of range ({d})')
        return (0xA000 if mn == 'bra' else 0xB000) | ((d // 2) & 0xFFF)
    if mn in ('sts.l', 'lds.l'):
        if mn == 'sts.l' and low[0] == 'pr' and low[1].startswith('@-'): return 0x4022 | _reg(low[1][2:]) << 8
        if mn == 'lds.l' and low[1] == 'pr' and low[0].startswith('@') and low[0].endswith('+'):
            return 0x4026 | _reg(low[0][1:-1]) << 8
        raise AsmError('unsupported operands')
    if mn == 'stc':
        return {'sr': 0x0002, 'gbr': 0x0012, 'vbr': 0x0022}[low[0]] | _reg(low[1]) << 8
    if mn == 'ldc':
        return {'sr': 0x400E, 'gbr': 0x401E, 'vbr': 0x402E}[low[1]] | _reg(low[0]) << 8
    if mn in _IMM0 and low[0].startswith('#'):
        if low[1] != 'r0': raise AsmError(f'{mn} #imm needs r0')
        v = ev(ops[0])
        if mn == 'cmp/eq':
            if not -128 <= v <= 127: raise AsmError('immediate out of range')
        elif not 0 <= v <= 255: raise AsmError('immediate out of range')
        return _IMM0[mn] | (v & 0xFF)
    if mn == 'add' and low[0].startswith('#'):
        v = ev(ops[0])
        if not -128 <= v <= 127: raise AsmError('immediate out of range')
        return 0x7000 | _reg(low[1]) << 8 | (v & 0xFF)
    if mn in _ALU:
        base, k = _ALU[mn]
        if k == 'nm': return base | _reg(low[1]) << 8 | _reg(low[0]) << 4
        if k == 'n@':
            if not low[0].startswith('@'): raise AsmError('needs @Rn')
            return base | _reg(low[0][1:]) << 8
        return base | _reg(low[0]) << 8
    if mn == 'mov':
        if low[0].startswith('#'):
            v = ev(ops[0])
            if not -128 <= v <= 127: raise AsmError(f'immediate {v} out of range (use li)')
            return 0xE000 | _reg(low[1]) << 8 | (v & 0xFF)
        return 0x6003 | _reg(low[1]) << 8 | _reg(low[0]) << 4
    m = re.match(r'^mov\.([bwl])$', mn)
    if m:
        sz = _SZ[m.group(1)]; zi = {1: 0, 2: 1, 4: 2}[sz]
        a, b = low
        if b.startswith('@-'): return 0x2004 + zi | _reg(b[2:]) << 8 | _reg(a) << 4
        if a.startswith('@') and a.endswith('+'): return 0x6004 + zi | _reg(b) << 8 | _reg(a[1:-1]) << 4
        if b.startswith('@(r0,'): return 0x0004 + zi | _reg(b[5:-1]) << 8 | _reg(a) << 4
        if a.startswith('@(r0,'): return 0x000C + zi | _reg(b) << 8 | _reg(a[5:-1]) << 4
        if b.startswith('@('):                                  # store with displacement
            d, rn = _split(ops[1].strip()[2:-1]); d = ev(d); rn = _reg(rn)
            if d % sz or not 0 <= d // sz <= 15: raise AsmError('displacement out of range')
            if sz == 4: return 0x1000 | rn << 8 | _reg(a) << 4 | d // 4
            if a != 'r0': raise AsmError('mov.b/w to @(d,Rn) needs r0')
            return (0x8000 if sz == 1 else 0x8100) | rn << 4 | d // sz
        if a.startswith('@('):                                  # load with displacement
            d, rm = _split(ops[0].strip()[2:-1]); d = ev(d); rm = _reg(rm)
            if d % sz or not 0 <= d // sz <= 15: raise AsmError('displacement out of range')
            if sz == 4: return 0x5000 | _reg(b) << 8 | rm << 4 | d // 4
            if b != 'r0': raise AsmError('mov.b/w from @(d,Rm) needs r0')
            return (0x8400 if sz == 1 else 0x8500) | rm << 4 | d // sz
        if b.startswith('@'): return 0x2000 + zi | _reg(b[1:]) << 8 | _reg(a) << 4
        if a.startswith('@'): return 0x6000 + zi | _reg(b) << 8 | _reg(a[1:]) << 4
    raise AsmError(f'unknown instruction {mn} {ops}')
