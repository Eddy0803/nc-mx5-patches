"""Read NC Flash / EcuFlash table definitions (the metadata XML already on the user's PC) and read / write table values
in a ROM image. Nothing from those definition files is bundled with the app; it reads the user's own file.

Format: <rom> with <romid><xmlid>CAL</xmlid>..., <scaling name units toexpr frexpr format min max storagetype endian/>,
<table name category type="1D|2D|3D" address elements scaling swapxy> with child <table type="X Axis|Y Axis" .../>.
3D data: swapxy="true" stores the Y axis fastest (index = x * ny + y), otherwise X fastest (index = y * nx + x).
"""
import math, re, struct
import xml.etree.ElementTree as ET

FMT = {'uint8': 'B', 'int8': 'b', 'uint16': 'H', 'int16': 'h', 'uint32': 'I', 'int32': 'i', 'float': 'f'}
_SAFE = {'__builtins__': {}, 'exp': math.exp, 'log': math.log, 'sqrt': math.sqrt, 'abs': abs, 'pow': pow}


def _expr(e):
    e = (e or 'x').strip().replace('^', '**')
    if not re.fullmatch(r'[0-9x+\-*/(). eE]*|.*\b(exp|log|sqrt|abs|pow)\b.*', e):
        raise ValueError(f'unsupported scaling expression {e!r}')
    return compile(e, '<scaling>', 'eval')


class Scaling:
    def __init__(self, el):
        g = el.get
        self.name, self.units = g('name'), g('units') or ''
        self.storage = g('storagetype') or 'float'
        if self.storage not in FMT: raise ValueError(f'scaling {self.name}: storage type {self.storage} not supported')
        self.fmt = ('<' if (g('endian') or 'big') == 'little' else '>') + FMT[self.storage]
        self.size = struct.calcsize(self.fmt)
        self.to_s, self.fr_s = g('toexpr') or 'x', g('frexpr') or 'x'
        self._to, self._fr = _expr(self.to_s), _expr(self.fr_s)
        self.format = g('format') or '%0.3f'
        self.min = float(g('min')) if g('min') not in (None, '') else None
        self.max = float(g('max')) if g('max') not in (None, '') else None

    @property
    def limits(self):
        """the range values should be in, (-inf, inf) if there is none: many definitions hold min = max, which is no range"""
        lo, hi = -math.inf if self.min is None else self.min, math.inf if self.max is None else self.max
        return (lo, hi) if lo < hi else (-math.inf, math.inf)

    def fits(self, v):
        """a number the file can hold"""
        try: return math.isfinite(v) and math.isfinite(struct.unpack(self.fmt, struct.pack(self.fmt, self.from_real(v)))[0])
        except (ArithmeticError, ValueError, struct.error): return False

    def to_real(self, raw):
        return eval(self._to, _SAFE, {'x': raw})

    def from_real(self, v):
        raw = eval(self._fr, _SAFE, {'x': float(v)})
        if self.storage == 'float': return float(raw)
        lo, hi = {'B': (0, 255), 'b': (-128, 127), 'H': (0, 65535), 'h': (-32768, 32767),
                  'I': (0, 0xFFFFFFFF), 'i': (-2 ** 31, 2 ** 31 - 1)}[self.fmt[-1]]
        return max(lo, min(hi, int(round(raw))))

    def show(self, v):
        try:
            return (self.format % v) if '%' in self.format else f'{v:g}'
        except (TypeError, ValueError):
            return f'{v:g}'


class Table:
    def __init__(self, el, scalings, parent=None):
        g = el.get
        self.name, self.category, self.type = g('name'), g('category') or (parent.category if parent else ''), g('type') or '1D'
        self.address, self.elements = int(g('address'), 16), int(g('elements') or 1)
        self.scaling = scalings.get(g('scaling'))
        self.swapxy = (g('swapxy') or 'false').lower() == 'true'
        self.x = self.y = None
        for c in el.findall('table'):
            if c.get('address') is None: continue                      # static axes are not used by these definitions
            t = Table(c, scalings, self)
            if (c.get('type') or '').startswith('X'): self.x = t
            else: self.y = t

    @property
    def ok(self):
        return self.scaling is not None and all(a.scaling is not None for a in (self.x, self.y) if a)

    def span(self):
        """flash bytes the table's values occupy (not its axes)"""
        return self.address, self.address + self.elements * self.scaling.size

    def read_list(self, rom):
        s = self.scaling
        return [s.to_real(struct.unpack_from(s.fmt, rom, self.address + i * s.size)[0]) for i in range(self.elements)]

    def write_index(self, rom, i, value):
        s = self.scaling
        struct.pack_into(s.fmt, rom, self.address + i * s.size, s.from_real(value))

    def grid(self, rom):
        """-> (x axis values or None, y axis values or None, rows) with rows[y][x] (1D / 2D: one column)"""
        vals = self.read_list(rom)
        xs = self.x.read_list(rom) if self.x else None
        ys = self.y.read_list(rom) if self.y else None
        if self.type == '3D' and xs and ys:
            nx, ny = len(xs), len(ys)
            if nx * ny != len(vals): raise ValueError(f'{self.name}: {nx} x {ny} axis points but {len(vals)} values')
            rows = [[vals[(x * ny + y) if self.swapxy else (y * nx + x)] for x in range(nx)] for y in range(ny)]
            return xs, ys, rows
        axis = ys or xs
        if axis and len(axis) != len(vals): raise ValueError(f'{self.name}: {len(axis)} axis points but {len(vals)} values')
        return None, axis, [[v] for v in vals]

    def cell_index(self, row, col, nx=None, ny=None):
        if self.type == '3D' and self.x and self.y:
            return (col * ny + row) if self.swapxy else (row * nx + col)
        return row

    # ---- how the app shows it: RPM across the top (as in VersaTuner), whichever axis the definition calls X; tables
    # without RPM turn the same way, one-axis tables run left to right. View only: the file's values don't move.
    @property
    def turned(self):
        if self.type == '3D' and self.x and self.y: return not self.x.is_rpm
        return self.elements > 1

    @property
    def is_rpm(self):
        return (self.name or '').upper().startswith('RPM') or 'rpm' in (self.scaling.units or '').lower()

    def view(self, rom):
        """-> (values across the top or None, values down the side or None, rows, the table of the top axis, of the side axis)"""
        xs, ys, rows = self.grid(rom)
        two = self.type == '3D' and self.x and self.y
        xa, ya = (self.x, self.y) if two else (None, self.y or self.x)
        if self.turned: return ys, xs, [list(c) for c in zip(*rows)], ya, xa
        return xs, ys, rows, xa, ya

    def view_cell(self, row, col):
        """a cell as shown <-> the same cell as grid() has it (works both ways)"""
        return (col, row) if self.turned else (row, col)

    def view_index(self, row, col):
        """the position in the file of a cell as shown"""
        r, c = self.view_cell(row, col)
        return self.cell_index(r, c, self.x.elements if self.x else None, self.y.elements if self.y else None)


def _between(axis, a, b, i):
    """how far i is from a to b (0..1): by the axis values if they rise or fall all the way, else by cells"""
    if axis:
        k = axis[a:b + 1]
        if all(p < q for p, q in zip(k, k[1:])) or all(p > q for p, q in zip(k, k[1:])): return (axis[i] - axis[a]) / (axis[b] - axis[a])
    return (i - a) / (b - a)


def interpolate(rows, xs, ys, cells, how):
    """straight lines between the outermost selected cells (they keep their values), as shown: rows[r][c], xs across, ys down.
    how: 'across' (each row on its own), 'down' (each column) or 'both' (from the block's four corners).
    -> {(r, c): value} for the cells in between, {} when there are none"""
    cells = set(cells); out = {}
    if not cells: return out
    r0, r1 = min(r for r, _ in cells), max(r for r, _ in cells); c0, c1 = min(c for _, c in cells), max(c for _, c in cells)
    if how == 'both' and r0 == r1: how = 'across'
    if how == 'both' and c0 == c1: how = 'down'
    if how == 'across':
        for r in range(r0, r1 + 1):
            cs = [c for q, c in cells if q == r]
            if not cs: continue
            a, b = min(cs), max(cs)
            for c in range(a + 1, b): out[r, c] = rows[r][a] + (rows[r][b] - rows[r][a]) * _between(xs, a, b, c)
    elif how == 'down':
        for c in range(c0, c1 + 1):
            rs = [r for r, q in cells if q == c]
            if not rs: continue
            a, b = min(rs), max(rs)
            for r in range(a + 1, b): out[r, c] = rows[a][c] + (rows[b][c] - rows[a][c]) * _between(ys, a, b, r)
    elif how == 'both':
        for r in range(r0, r1 + 1):
            v = _between(ys, r0, r1, r)
            left, right = rows[r0][c0] + (rows[r1][c0] - rows[r0][c0]) * v, rows[r0][c1] + (rows[r1][c1] - rows[r0][c1]) * v
            for c in range(c0, c1 + 1):
                if r in (r0, r1) and c in (c0, c1): continue
                out[r, c] = left + (right - left) * _between(xs, c0, c1, c)
    else: raise ValueError(how)
    return out


# ---------------------------------------------------------------- paste: cells copied in VersaTuner, NC Flash, Excel, ...
def parse_cells(text):
    """copied text -> rows of numbers (None = empty or a label), without the rows and columns that hold only labels"""
    lines = [l for l in text.lstrip('\ufeff').replace('\r\n', '\n').replace('\r', '\n').split('\n')
             if l.strip() and not re.fullmatch(r'\s*\[\w+\]\s*', l)]                    # [Table3D] / [Selection3D]: EcuFlash, RomRaider
    sep = '\t' if any('\t' in l for l in lines) else ';' if any(';' in l for l in lines) else None
    if sep is None and any(',' in l for l in lines) and all(re.fullmatch(r'\s*[^,\s]*(\s*,\s*[^,\s]*)+\s*', l) for l in lines) \
            and any('.' in l for l in lines): sep = ','
    point = any('.' in l for l in lines)                          # with a decimal point in it, a comma is only a thousands mark
    def num(s):
        s = s.strip().replace('\u2212', '-')
        if sep != ',': s = s.replace(',', '' if point else '.')
        try:
            v = float(s)
        except ValueError:
            return None
        return v if v == v and abs(v) != float('inf') else None
    rows = [[num(x) for x in l.split(sep)] for l in lines]
    n = max((len(r) for r in rows), default=0)
    rows = [r + [None] * (n - len(r)) for r in rows]
    rows = [r for r in rows if any(v is not None for v in r)]
    keep = [c for c in range(n) if any(r[c] is not None for r in rows)]
    return [[r[c] for c in keep] for r in rows]


def _axis_at(vals, axis):
    """where a run of copied axis values sits on the table's axis (copied ones are rounded for display), or None"""
    if not axis or not vals or None in vals: return None
    for k in range(len(axis) - len(vals) + 1):
        if all(abs(a - v) <= 0.001 + 0.01 * abs(a) for a, v in zip(axis[k:], vals)): return k
    return None


def place_cells(cells, shape, xs, ys, at):
    """where copied cells go in a table of `shape` -> ({(row, col): value}, None), or (None, what is wrong).
    With the axes copied along, they say where; a whole table goes over the whole table; a part goes to `at` (the selected
    cell)."""
    R, C = shape; m, n = len(cells), len(cells[0]) if cells else 0
    if not m or not n: return None, 'There are no numbers in what you copied.'
    top = side = False
    if m > 1 and n > 1 and (cells[0][0] is None or (m == R + 1 and n == C + 1)): top = side = True
    elif m > 1 and (m == R + 1 and n == C) and _axis_at(cells[0], xs) == 0: top = True
    elif n > 1 and (n == C + 1 and m == R) and _axis_at([r[0] for r in cells], ys) == 0: side = True
    r0 = c0 = None
    if top or side:
        hx = cells[0][1 if side else 0:] if top else None; hy = [r[0] for r in cells[1 if top else 0:]] if side else None
        cells = [r[1 if side else 0:] for r in cells[1 if top else 0:]]; m, n = len(cells), len(cells[0])
        c0 = _axis_at(hx, xs) if top and xs else 0; r0 = _axis_at(hy, ys) if side and ys else 0
        if r0 is None or c0 is None:
            if (top and side) and xs and ys and _axis_at(hx, ys) is not None and _axis_at(hy, xs) is not None:
                r0, c0 = _axis_at(hx, ys), _axis_at(hy, xs); cells = [list(c) for c in zip(*cells)]; m, n = n, m   # copied turned round
            else:
                return None, ('The axis values copied with the table are not the ones of this table, so the numbers would land in '
                              'the wrong cells. Is it the same table? Copy only the cells, without the axes, to paste anyway.')
    if r0 is None:
        r0, c0 = (0, 0) if (m, n) == (R, C) else at
    if r0 + m > R or c0 + n > C:
        return None, (f'You copied {m} rows x {n} columns, which does not fit here: this table is {R} x {C}' +
                      ('.' if (r0, c0) == (0, 0) else f' and the selected cell is in row {r0 + 1}, column {c0 + 1}.'))
    return {(r0 + r, c0 + c): v for r, row in enumerate(cells) for c, v in enumerate(row) if v is not None}, None


class Definition:
    def __init__(self, path, cal):
        root = ET.parse(path).getroot()
        roms = [r for r in root.iter('rom')]
        rom = next((r for r in roms if (r.findtext('romid/xmlid') or '').strip().upper() == cal.upper()
                    or (r.findtext('romid/internalidstring') or '').strip().upper() == cal.upper()), None)
        if rom is None and len(roms) == 1:                              # a file for one ECU: its ID may be a name of the user's own
            its = (roms[0].findtext('romid/xmlid') or roms[0].findtext('romid/internalidstring') or '').strip()
            if cal and re.fullmatch('L[A-Z0-9]{5}', its.upper()):
                raise ValueError(f'it is for {its.upper()} and this file is {cal}: the tables are at other addresses')
            rom = roms[0]
        if rom is None: raise ValueError(f'no definition for {cal} in {path}')
        self.scalings, self.bad = {}, []
        for s in rom.iter('scaling'):
            try: self.scalings[s.get('name')] = Scaling(s)
            except ValueError as e: self.bad.append(str(e))
        self.tables = []
        for t in rom.findall('table'):
            if t.get('address') is None: continue
            try:
                tb = Table(t, self.scalings)
                if tb.ok: self.tables.append(tb)
                else: self.bad.append(f'{tb.name}: unknown scaling')
            except (ValueError, TypeError) as e:
                self.bad.append(f'{t.get("name")}: {e}')
        self._index()

    def _index(self):
        self.categories = {}
        for t in self.tables: self.categories.setdefault(t.category or 'Other', []).append(t)

    def drop_empty(self, rom):
        """take out the tables whose flash is erased (all FF): the tables of patches this file doesn't have, and old patch
        tables left in the definition by earlier versions. No factory table is ever erased (one of 1 or 2 bytes can hold FF:
        then the bytes around it are not all FF). -> number taken out"""
        def erased(a, b): return all(x == 0xFF for x in (rom[a:b] if b - a > 3 else rom[a & ~15:(b + 15) & ~15]))
        keep = [t for t in self.tables if not erased(*t.span())]
        n = len(self.tables) - len(keep)
        if n: self.tables = keep; self._index()
        return n

    def merge(self, path, rom=None):
        """add the patch tables from a custom-tables file (loose <scaling>/<table> lines) that this definition doesn't have
        yet (matched by address). With rom: only tables whose flash isn't erased, i.e. patches installed in that file.
        -> number of tables added"""
        import re
        txt = re.sub(r'<\?xml[^>]*>', '', open(path, encoding='utf-8-sig').read())
        frag = ET.fromstring('<rom>' + txt + '</rom>')
        for s in frag.iter('scaling'):
            try: self.scalings[s.get('name')] = Scaling(s)
            except ValueError as e: self.bad.append(str(e))
        was, n = {t.address for t in self.tables}, 0
        self.tables = [t for t in self.tables if '(custom patch)' not in t.name]     # from an earlier version: today's take their place
        have = {t.address for t in self.tables}
        for t in frag.findall('table'):
            if t.get('address') is None: continue
            try:
                tb = Table(t, self.scalings)
            except (ValueError, TypeError):
                continue
            if not tb.ok or tb.address in have: continue
            if rom is not None:
                a, b = tb.span()
                if all(x == 0xFF for x in rom[a:b]): continue
            self.tables.append(tb); have.add(tb.address); n += tb.address not in was
        self._index()
        return n
