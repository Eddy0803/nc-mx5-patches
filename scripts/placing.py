"""Where the add-ons sit on calibrations whose factory software needs their usual flash or RAM.

The add-ons are written for fixed addresses: flash E3800-E7FFF, RAM FFFF3C00-3E9F. On newer factory software other places
are free, and A['extras']['moved'] (from find() here, called by tools/port.py) lists them: 'flash' and 'ram' as [usual
address, real address, length], 'mark', a factory pointer into the moved RAM with its value, and 'skip', where the file has
numbers that only look like pointers to the real places (15 rows and 2048 of something is 0x000F0800).

view(rom, A) is the file as if nothing had moved: each pair of places changed over, and every 32-bit pointer into them too.
The factory's code finds its data in it, so the add-ons and their self-tests work in it unchanged. The same change made
twice gives the file back. wrap(globals()) at the end of an add-on lets its functions take files as they are: they work
in the view, and what they change is put in the file.
"""
import functools, re, struct, types

AD = None                                         # scripts/addrs.py, set by app/core.py (for the wrapped functions)
_KEEP = ('moved', 'fuel_data')                    # address ranges, not addresses


RAM = (0xFFFF3C00, 0xFFFF1380, 0x2A0)             # the start-up code clears FFFF4000 up only, so this keeps what the ECU keeps
FLASH = ([(0xE3800, 0xEC000, 0x800)],             # the first of these whose places are blank and whose usual ones then are
         [(0xE3800, 0xED400, 0x1800), (0xE5C00, 0xEEC00, 0xA00), (0xE7800, 0xEF600, 0x800),
          (0xE5000, 0xF3400, 0xC00), (0xE6600, 0xB5800, 0x400), (0xE6A00, 0xF0200, 0xE00)])
AREA = (0xE3800, 0xE8000)


def moves(A):
    return ((A or {}).get('extras') or {}).get('moved')


def _tree(v, f):
    if isinstance(v, dict): return {k: _tree(x, f) for k, x in v.items()}
    if isinstance(v, list): return [_tree(x, f) for x in v]
    return f(v) if type(v) is int else v


def find(rom):
    """what has to move for this factory file: None (nothing) or the 'moved' entry. ValueError: there is no room"""
    u = lambda a: struct.unpack_from('>I', rom, a)[0]
    blank = lambda a, n: bytes(rom[a:a + n]) == b'\xFF' * n
    code = [(x, u(x)) for x in ((p & ~3) + 4 + rom[p + 1] * 4 for p in range(0x400, 0xC0000, 2) if rom[p] >> 4 == 0xD)]
    used = [[x, v] for x, v in code if RAM[0] <= v < RAM[0] + RAM[2]]
    taken = [(a, b) for a, b in ((x, x + 0x100) for x in range(*AREA, 0x100)) if not blank(a, 0x100)]
    if not used and not taken: return None
    if not used: raise ValueError('its flash is not empty, and no mark was found')
    layout = next((m for m in ([],) + FLASH if all(blank(p, n) for _, p, n in m)
                   and all(any(a <= x and y <= a + n for a, _, n in m) for x, y in taken)), None)
    if layout is None: raise ValueError('no free flash')
    m = {'flash': [list(x) for x in layout], 'ram': [list(RAM)], 'mark': min(used)}
    places = [(p, n) for _, p, n in _spans(m)]; inside = lambda v: any(p <= v < p + n for p, n in places)
    if any(inside(v) for _, v in code): raise ValueError('the second place for its RAM or flash is used by the factory code')
    skip = [h for h in _words(rom, _pattern([(p, p, n) for p, n in places])) if inside(u(h))]
    if any(a <= x < a + n for x in skip for a, _, n in layout): raise ValueError('the numbers that look like pointers would move too')
    return {**m, **({'skip': skip} if skip else {})}


def _spans(m):
    return [s for k in ('flash', 'ram') for s in m[k]]


def _turn(x, spans):
    for a, p, n in spans:
        if a <= x < a + n: return x - a + p
        if p <= x < p + n: return x - p + a
    return x


def real(A, x):
    """the address in the car's ECU of what an add-on calls x (and the other way round)"""
    m = moves(A)
    return _turn(x, _spans(m)) if m else x


def _pattern(spans):
    """finds the first three bytes of the pointers that change, wherever they start"""
    tops = sorted({x >> 8 for a, p, n in spans for s in (a, p) for x in range(s & ~0xFF, s + n, 0x100)})
    by = {}
    for t in tops: by.setdefault(t >> 8, []).append(t & 0xFF)
    esc = lambda b: re.escape(bytes(b))
    return re.compile(b'(?=' + b'|'.join(esc((h >> 8, h & 0xFF)) + b'[' + b''.join(esc((x,)) for x in lo) + b']' for h, lo in by.items()) + b')', re.S)


_PATTERNS = {}


def _words(rom, pat):
    return [h.start() for h in pat.finditer(bytes(rom)) if not h.start() & 3]


def _swap(rom, m):
    b = bytearray(rom); key = repr(m); spans = _spans(m); skip = set(m.get('skip') or ())
    for a, p, n in m['flash']: b[a:a + n], b[p:p + n] = b[p:p + n], b[a:a + n]
    pat = _PATTERNS.get(key) or _PATTERNS.setdefault(key, _pattern(spans))
    for i in _words(b, pat):
        if i in skip: continue
        x = int.from_bytes(b[i:i + 4], 'big'); y = _turn(x, spans)
        if y != x: b[i:i + 4] = y.to_bytes(4, 'big')
    return b


_LAST = []                                        # the last few files and their views: the same one is asked for again and again


def _turned(rom, m):
    """the other form of this file"""
    for a, b, k in _LAST:
        if k is m or k == m:
            if a == rom: return b
            if b == rom: return a
    a, b = bytes(rom), bytes(_swap(rom, m))
    _LAST.insert(0, (a, b, m)); del _LAST[4:]
    return b


def is_view(rom, A):
    m = moves(A)
    return bool(m) and struct.unpack_from('>I', rom, m['mark'][0])[0] != m['mark'][1]


def view(rom, A):
    m = moves(A)
    return rom if not m or is_view(rom, A) else type(rom)(_turned(rom, m))


def file(rom, A):
    return type(rom)(_turned(rom, moves(A))) if is_view(rom, A) else rom


def address_view(A):
    """the address set that goes with the view"""
    m = moves(A)
    if not m or A.get('in_view'): return A
    spans = _spans(m); f = lambda v: _turn(v, spans)
    out = {k: _tree(v, f) for k, v in A.items() if k != 'extras'}
    out['extras'] = {k: v if k in _KEEP else {q: w if q in _KEEP else _tree(w, f) for q, w in v.items()} for k, v in A['extras'].items()}
    return dict(out, in_view=True)


def definitions(xml, A):
    """table definitions made with address_view(A): their addresses as they are in the file"""
    if not moves(A): return xml
    return re.sub(r'(address=")(0x)?([0-9A-Fa-f]+)"', lambda h: f'{h[1]}{h[2] or ""}{real(A, int(h[3], 16)):X}"' if real(A, int(h[3], 16)) != int(h[3], 16) else h[0], xml)


def _viewed(f, at, i=0):
    """f, whose argument `i` is the file and `at` the address set (None: it takes none), working in the view"""
    @functools.wraps(f)
    def run(*args, **kw):
        rom = args[i] if len(args) > i else kw.get('rom')
        A = kw.get('A') if 'A' in kw else args[at] if at is not None and len(args) > at else None
        known = A or rom is not None and AD.bundled(rom)
        if rom is None or not moves(known): return f(*args, **kw)
        args = list(args); w = view(rom, known)
        if len(args) > i: args[i] = w
        else: kw['rom'] = w
        if 'A' in kw: kw['A'] = address_view(known)
        elif at is not None and len(args) > at: args[at] = address_view(known)
        elif at is not None: kw['A'] = address_view(known)
        if w is rom: return f(*args, **kw)
        was = bytes(w)
        try: return _files(f(*args, **kw), known)
        finally:
            if w != was and isinstance(rom, bytearray): rom[:] = _turned(w, moves(known))
    return run


def _files(x, A):
    """a result: any file in it as it is in the ECU"""
    if isinstance(x, (bytes, bytearray)) and len(x) == 0x100000: return file(x, A)
    return type(x)(_files(v, A) for v in x) if type(x) in (tuple, list) else x


def wrap(ns):
    """every public function of an add-on that takes (rom, ...), and its classes made from a rom, take files as they are"""
    for name, f in list(ns.items()):
        if name.startswith('_') or getattr(f, '__module__', None) != ns['__name__']: continue
        g = f.__dict__.get('__init__') if isinstance(f, type) else f
        if not isinstance(g, types.FunctionType): continue
        a = g.__code__.co_varnames[:g.__code__.co_argcount]; first = 1 if isinstance(f, type) else 0
        if a[first:first + 1] != ('rom',): continue
        h = _viewed(g, a.index('A') if 'A' in a else None, first)
        if isinstance(f, type): f.__init__ = h
        else: ns[name] = h


ROMDROP_CODE = 0xFC000, 0xFC844                   # every calibration's RomDrop patch has code there; no stock ROM has anything
ROMDROP_WHY = '. RomDrop is in this file and uses that place: to have this, start from a file without RomDrop'


def romdrop_in(rom):
    """RomDrop's own code is in the file"""
    a, e = ROMDROP_CODE; return any(b != 0xFF for b in rom[a:e])


def _why(text):
    """a patch that didn't go in because its place is taken: the reason, in words"""
    t = str(text); return t + ROMDROP_WHY if (' not added: ' in t or ' not installed: ' in t) and ('not empty' in t or ' holds 0x' in t) else t


def _says_why(patch):
    @functools.wraps(patch)
    def run(rom, *args, **kw):
        if not romdrop_in(rom): return patch(rom, *args, **kw)
        try: notes = patch(rom, *args, **kw)
        except ValueError as e:
            if _why(e) != str(e): raise ValueError(_why(e)) from e
            raise
        if isinstance(notes, list): notes[:] = [_why(n) for n in notes]
        return notes
    return run


def attach_core(core):
    """after every add-on: the shared steps go through the view once, not once for each add-on"""
    if getattr(core, '_placing', False): return
    core._placing = True
    defs_source = core.defs_source; core.patch = _says_why(core.patch)
    for k in ('patch', 'state', 'emulate', 'after_edit'): setattr(core, k, _viewed(getattr(core, k), 1))

    def placed_defs(A):
        p = defs_source(address_view(A))
        if not p or not moves(A): return p
        with open(p, encoding='utf-8-sig') as f: x = f.read()
        q = p[:-4] + '_moved.xml'
        with open(q, 'w', encoding='utf-8') as f: f.write(definitions(x, A))
        return q
    core.defs_source = placed_defs
