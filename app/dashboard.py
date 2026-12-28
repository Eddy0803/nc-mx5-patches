"""Datalog tab laid out like a scan-tool dashboard (in the style of HP Tuners' VCM Scanner):
  left    - channel list: tick what to log (fewer channels log faster), live / cursor values
  centre  - gauges: dials and bars, click one to choose its channel or set its range
  right   - histograms: a value channel averaged (or min / max / count) in an X-by-Y grid of breakpoints
  bottom  - chart vs time: stacked panes, right-click a pane to add / remove channels or panes
Math channels are formulas over other channels ({RPM} * {Load %} / 100) and work everywhere.
Logs live over the J2534 connection made in tab 1 (OBD-II mode $01, and Mazda's own mode $22 values: both work with the
engine running), or opens a saved
CSV for review (drag the cursor along the chart). Read-only towards the car."""
import ast, bisect, csv, math, os, re, threading, time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import core
import logger as LG

PALETTE = ['#E5C07B', '#6EA8FE', '#8FD18F', '#F07D73', '#C678DD', '#56B6C2', '#D97757', '#E8E8E8']
NAVY, FACE, RIM, TICK, NEEDLE = '#070B16', '#0E1830', '#3D6DB5', '#C8D3E6', '#E8EEF8'
STD_GROUP, PATCH_GROUP, MATH_GROUP, LOG_GROUP = 'Standard OBD-II', 'OBD live data patch', 'Math', 'From the log file'
MAZDA_GROUP = 'Mazda (mode $22)'
MISFIRE_GROUP = 'Misfires (mode $06)'
MODE06_EVERY = 1.0                                     # s between misfire-count reads (the ECU updates them slowly)
N_DIALS, N_BARS = 6, 8

# default display ranges (gauges, chart scales); anything else scales to its data
RANGES = {'RPM': (0, 8000), 'Speed km/h': (0, 240), 'Coolant C': (-20, 130), 'Intake air C': (-20, 80), 'Throttle %': (0, 100),
          'Pedal %': (0, 100), 'Load %': (0, 100), 'Timing deg': (-10, 50), 'STFT %': (-25, 25), 'LTFT %': (-25, 25),
          'MAF g/s': (0, 150), 'MAP kPa': (0, 110), 'Baro kPa': (60, 110), 'Battery V': (10, 16), 'Commanded lambda': (0.6, 1.4), 'Lambda (front O2)': (0.6, 1.4),
          'Front left km/h': (0, 240), 'Front right km/h': (0, 240), 'Rear left km/h': (0, 240), 'Rear right km/h': (0, 240),
          'Decel km/h/s': (0, 40), 'TC level %': (0, 100), 'Throttle added %': (-50, 50), 'Rev-match gear': (0, 6),
          'Overrun time left s': (0, 5), 'Overrun retard deg': (0, 45), 'Ignition cut mode': (0, 3), 'Ignition cut RPM': (0, 8000),
          LG.SLIP: (-5, 30), 'Knock retard deg': (0, 10), 'Cam timing deg': (-10, 60), 'Cam timing error deg': (-10, 10),
          'Cam solenoid duty %': (0, 100), 'Throttle plate deg': (0, 90), 'Throttle plate target deg': (0, 90),
          'Injector pulse width ms': (0, 20), 'Target idle RPM': (0, 2000), 'Generator voltage V': (10, 16),
          'Generator target V': (10, 16), 'Generator field duty %': (0, 100)}
FLAG_RANGE = (0, 1)

DEFAULT_CFG = {
    'checked': ['RPM', 'Speed km/h', 'Coolant C', 'Intake air C', 'Throttle %', 'Load %', 'Timing deg', 'STFT %', 'LTFT %', 'MAF g/s'],
    'dials': ['RPM', 'Speed km/h', 'MAF g/s', 'Load %', 'Coolant C', 'Intake air C'],
    'bars': ['Throttle %', 'Pedal %', 'Timing deg', 'STFT %', 'LTFT %', 'Battery V', '', ''],
    'panes': [['RPM', 'Speed km/h', 'Throttle %'], ['Timing deg', 'STFT %', 'LTFT %']],
    'hists': [{'name': 'Timing', 'v': 'Timing deg', 'x': 'RPM', 'xb': [1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000],
               'y': 'Load %', 'yb': [10, 20, 30, 40, 50, 60, 70, 80, 90, 100], 'stat': 'Average'},
              {'name': 'STFT', 'v': 'STFT %', 'x': 'RPM', 'xb': [1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000],
               'y': 'Load %', 'yb': [10, 20, 30, 40, 50, 60, 70, 80, 90, 100], 'stat': 'Average'}],
    'math': [], 'ranges': {}, 'zoom': 30.0, 'units': {}}
STATS = ('Average', 'Minimum', 'Maximum', 'Count')


# ---------------------------------------------------------------- math channels (safe formulas)
FUNCS = {'abs': abs, 'min': min, 'max': max, 'round': round, 'sqrt': math.sqrt, 'log': math.log, 'exp': math.exp}
_OK = (ast.Expression, ast.BinOp, ast.UnaryOp, ast.BoolOp, ast.Compare, ast.IfExp, ast.Call, ast.Name, ast.Load, ast.Constant,
       ast.Add, ast.Sub, ast.Mult, ast.Div, ast.FloorDiv, ast.Mod, ast.Pow, ast.USub, ast.UAdd, ast.Not, ast.And, ast.Or,
       ast.Eq, ast.NotEq, ast.Lt, ast.LtE, ast.Gt, ast.GtE)


def compile_math(expr):
    """'{RPM} * {Load %} / 100' -> (fn(row) -> value or '', [channels it reads]). Only arithmetic, comparisons,
    'a if cond else b', and abs / min / max / round / sqrt / log / exp: nothing else can run."""
    deps = []
    def sub(m):
        n = m.group(1).strip()
        if n not in deps: deps.append(n)
        return f'_v{deps.index(n)}'
    src = re.sub(r'\{([^{}]+)\}', sub, expr.strip())
    if not src: raise ValueError('the formula is empty')
    try:
        tree = ast.parse(src, mode='eval')
    except SyntaxError:
        raise ValueError('that formula isn\'t valid (put channel names in {braces}, e.g. {RPM} / 1000)')
    for node in ast.walk(tree):
        if not isinstance(node, _OK): raise ValueError(f'"{type(node).__name__}" isn\'t allowed in a formula')
        if isinstance(node, ast.Name) and not (node.id in FUNCS or re.fullmatch(r'_v\d+', node.id)):
            raise ValueError(f'unknown name "{node.id}" - put channel names in {{braces}}')
        if isinstance(node, ast.Call) and not (isinstance(node.func, ast.Name) and node.func.id in FUNCS and not node.keywords):
            raise ValueError('only abs, min, max, round, sqrt, log and exp can be called')
        if isinstance(node, ast.Constant) and (isinstance(node.value, bool) or not isinstance(node.value, (int, float))):
            raise ValueError('only numbers are allowed as constants')
    digits = set()                                     # the 1 in round(x, 1) stays a whole number
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and n.func.id == 'round' and len(n.args) == 2:
            d = n.args[1]; digits.add(d.operand if isinstance(d, ast.UnaryOp) else d)
    for node in ast.walk(tree):                        # all-float maths: a huge power overflows instead of hanging
        if isinstance(node, ast.Constant) and node not in digits: node.value = float(node.value)
    code = compile(tree, '<formula>', 'eval')

    def fn(row):
        env = {'__builtins__': {}, **FUNCS}
        for i, d in enumerate(deps):
            v = row.get(d, '')
            if isinstance(v, bool) or not isinstance(v, (int, float)): return ''
            env[f'_v{i}'] = float(v)
        try:
            r = eval(code, env)                         # noqa: S307 - the tree was checked above
        except (ArithmeticError, ValueError, TypeError):
            return ''
        if isinstance(r, bool): r = float(r)
        return round(r, 4) if isinstance(r, (int, float)) and math.isfinite(r) else ''
    return fn, deps


def parse_breaks(text):
    """'1000, 1500, 2000' or '1000:7000:500' -> ascending list of at least 2 numbers"""
    t = text.replace(';', ',').strip()
    if ':' in t:
        a, b, c = (float(x) for x in t.split(':'))
        if c <= 0 or b <= a: raise ValueError('use start:stop:step with stop above start and a positive step')
        out, v = [], a
        while v <= b + c * 1e-6 and len(out) < 100: out.append(round(v, 6)); v += c
    else:
        out = [float(x) for x in t.split(',') if x.strip()]
    if len(out) < 2 or any(b <= a for a, b in zip(out, out[1:])): raise ValueError('give at least 2 breakpoints, in increasing order')
    return out


# ---------------------------------------------------------------- units (display only)
# A channel is always logged, saved and calculated in its own unit (the one in its name); only what you see
# uses the unit you pick.
# quantity: [(unit, a, b)], shown = own value * a + b; the first is the channel's own unit
QTY = {'speed': [('km/h', 1, 0), ('mph', 1 / 1.609344, 0), ('m/s', 1 / 3.6, 0)],
       'temp': [('°C', 1, 0), ('°F', 1.8, 32), ('K', 1, 273.15)],
       'accel': [('km/h/s', 1, 0), ('mph/s', 1 / 1.609344, 0), ('m/s²', 1 / 3.6, 0), ('g', 1 / 3.6 / 9.80665, 0)],
       'flow': [('g/s', 1, 0), ('kg/h', 3.6, 0), ('lb/min', 60 / 453.59237, 0)],
       'lambda': [('lambda', 1, 0), ('AFR petrol', 14.7, 0), ('AFR E85', 9.765, 0)],
       'time': [('s', 1, 0), ('ms', 1000, 0)],
       'pressure': [('kPa', 1, 0), ('psi', 1 / 6.894757, 0), ('bar', 0.01, 0), ('inHg', 1 / 3.386389, 0)]}
QTY_NAME = {'speed': 'speed', 'temp': 'temperature', 'accel': 'deceleration', 'flow': 'air flow', 'lambda': 'lambda', 'time': 'time', 'pressure': 'pressure'}
LAMBDA_CHANNELS = ('Commanded lambda', 'Lambda (front O2)')
SUFFIX = (('accel', ' km/h/s'), ('speed', ' km/h'), ('temp', ' C'), ('flow', ' g/s'), ('time', ' s'), ('pressure', ' kPa'))


def quantity(name, kind=None):
    """what a channel measures, from the unit at the end of its name -> quantity or None (math channels: none)"""
    if kind == 'math': return None
    if name in LAMBDA_CHANNELS: return 'lambda'
    for q, suffix in SUFFIX:
        if name.endswith(suffix): return q
    return None


def unit_label(name, q, unit):
    """the channel's name with its unit swapped: 'Speed km/h' in mph -> 'Speed mph'"""
    if unit == QTY[q][0][0]: return name
    suffix = dict(SUFFIX).get(q)
    return name[:-len(suffix)] + ' ' + unit if suffix and name.endswith(suffix) else f'{name} ({unit})'


def fmt(name, v):
    if v == '' or v is None: return '-'
    if name in LG.FLAGS: return 'on' if v else 'off'
    if name == 'Ignition cut mode' and isinstance(v, (int, float)) and 0 <= v < 4: return core.IG_MODES[int(v)]
    if isinstance(v, float):
        a = abs(v)
        return f'{v:.0f}' if a >= 1000 else f'{v:.1f}' if a >= 10 else f'{v:.2f}'
    return str(v)


# ---------------------------------------------------------------- reading the car
def read_std(pt, pids):
    """standard mode $01 PIDs, up to 6 per request (the NC answers them in one reply; single requests if one doesn't)
    -> {channel name: value}"""
    import ecu as ECU
    out = {}
    for i in range(0, len(pids), 6):
        chunk = pids[i:i + 6]
        r = pt.request(bytes([0x01] + chunk))
        if not r and not pt.request(bytes([0x01, chunk[0]])): raise LG.NoAnswer('standard values: no reply')
        got = set()
        if r and r[0] == 0x41:
            j = 1
            while j < len(r) and r[j] in ECU.OBD_PIDS and r[j] in chunk:
                name, n, f = ECU.OBD_PIDS[r[j]]; d = r[j + 1:j + 1 + n]
                if len(d) < n: break
                out[name] = round(f(d), 3); got.add(r[j]); j += 1 + n
        for p in chunk:                                # anything the batched reply didn't carry: ask on its own
            if p not in got:
                try: out[ECU.OBD_PIDS[p][0]] = round(ECU.Obd(pt).read(p), 3)
                except Exception: pass
    return out


class Chan:
    __slots__ = ('name', 'kind', 'key', 'group', 'avail', 'fn', 'deps', 'sub')

    def __init__(self, name, kind, key, group, avail=True, fn=None, deps=(), sub=None):
        self.name, self.kind, self.key, self.group, self.avail, self.fn, self.deps = name, kind, key, group, avail, fn, list(deps)
        self.sub = sub                                 # sub-group in the channel list (Mazda values)


# ---------------------------------------------------------------- the tab
class Dashboard:
    TICK_MS = 200

    def __init__(self, app, frame, px, PAD, T):
        self.app, self.px, self.T, self.frame = app, px, T, frame
        self.cfg = self.load_cfg()
        self.rows, self.ts = [], []                    # [(t, {channel: value})], their times (for bisect)
        self.mode, self.running, self.cursor = 'idle', False, None
        self.f = self.w = self.path = None; self.n = 0; self.t0 = 0.0; self.err = None
        self.hacc, self.hdone = [], 0                  # histogram accumulators, rows already counted
        self.chans = {}; self.rebuild_catalog()
        self.build()
        self.app.after(self.TICK_MS, self.tick)

    # ---- configuration (remembered in settings.json)
    def load_cfg(self):
        cfg = {k: (list(v) if isinstance(v, list) else dict(v) if isinstance(v, dict) else v) for k, v in DEFAULT_CFG.items()}
        saved = core.settings().get('dash')
        if isinstance(saved, dict): cfg.update({k: v for k, v in saved.items() if k in DEFAULT_CFG})
        cfg['dials'] = (list(cfg['dials']) + [''] * N_DIALS)[:N_DIALS]; cfg['bars'] = (list(cfg['bars']) + [''] * N_BARS)[:N_BARS]
        if not cfg['panes']: cfg['panes'] = [[]]
        return cfg

    def save_cfg(self):
        s = core.settings(); s['dash'] = self.cfg; core.save_settings(s)

    # ---- channel catalogue
    def rebuild_catalog(self, keep_avail=False):
        import ecu as ECU
        old = self.chans if keep_avail else {}
        ch = {}
        for pid, (name, n, f) in ECU.OBD_PIDS.items(): ch[name] = Chan(name, 'obd', pid, STD_GROUP)
        for pid, name, n, rpn, kind, need, d in core.PATCH_LOG: ch[name] = Chan(name, 'patch', pid, PATCH_GROUP)
        ch[LG.SLIP] = Chan(LG.SLIP, 'slip', None, PATCH_GROUP, deps=LG.WHEEL_NAMES)
        for did, name, n, dec, sub, d, lc in core.MAZDA_LOG: ch[name] = Chan(name, 'mazda', did, MAZDA_GROUP, sub=sub)
        for mid, tid, name in core.MODE06_LOG: ch[name] = Chan(name, 'mode06', (mid, tid), MISFIRE_GROUP)
        for name in getattr(self, 'log_names', []):
            if name not in ch: ch[name] = Chan(name, 'log', None, LOG_GROUP)
        for m in self.cfg['math']:
            try: fn, deps = compile_math(m['expr'])
            except ValueError: fn, deps = (lambda row: ''), []
            ch[m['name']] = Chan(m['name'], 'math', m['expr'], MATH_GROUP, fn=fn, deps=deps)
        for n, c in ch.items():
            if n in old: c.avail = old[n].avail
        self.chans = ch

    # ---- units (display only: see QTY)
    def conv(self, n):
        """-> (quantity, unit, a, b) for the unit this channel is shown in, or None (shown as logged)"""
        c = self.chans.get(n); q = quantity(n, c.kind if c else None)
        if not q: return None
        want = self.cfg['units'].get(n)
        for u, a, b in QTY[q]:
            if u == want: return q, u, a, b
        u, a, b = QTY[q][0]; return q, u, a, b

    def dv(self, n, v):
        """a value as shown"""
        k = self.conv(n)
        return round(v * k[2] + k[3], 4) if k and isinstance(v, (int, float)) and not isinstance(v, bool) else v

    def back(self, n, v):
        """a value typed in the shown unit -> the channel's own unit"""
        k = self.conv(n)
        return (v - k[3]) / k[2] if k else v

    def label(self, n):
        k = self.conv(n)
        return unit_label(n, k[0], k[1]) if k else n

    def drng(self, n, data=None):
        """the display range in the shown unit; a converted default range is widened to round numbers. data: gives the logged
        values, asked only for a channel without a range of its own"""
        lo, hi = self.rng(n, data); k = self.conv(n)
        if not k or (k[2] == 1 and k[3] == 0): return lo, hi
        lo, hi = lo * k[2] + k[3], hi * k[2] + k[3]
        if n in self.cfg['ranges']: return round(lo, 6), round(hi, 6)
        step = 10 ** math.floor(math.log10(max(hi - lo, 1e-9) / 10))
        for m in (1, 2, 5, 10):
            if (hi - lo) / (step * m) <= 15: step *= m; break
        return math.floor(lo / step + 1e-9) * step, math.ceil(hi / step - 1e-9) * step

    def set_unit(self, n, unit, every=False):
        """show channel n (or, every=True, every channel measuring the same thing) in this unit"""
        q = quantity(n, self.chans[n].kind)
        for x, c in self.chans.items():
            if x == n or (every and quantity(x, c.kind) == q):
                if unit == QTY[q][0][0]: self.cfg['units'].pop(x, None)
                else: self.cfg['units'][x] = unit
        self.save_cfg(); self.refresh_avail(); self.draw_hist()

    def units_menu(self, m, n):
        """adds a Units sub-menu for channel n (if it measures something that has other units)"""
        k = self.conv(n)
        if not k: return
        q = k[0]; sub = tk.Menu(m, tearoff=0)
        for u, a, b in QTY[q]:
            sub.add_command(label=('● ' if u == k[1] else '    ') + u, command=lambda u=u: self.set_unit(n, u))
        sub.add_separator()
        for u, a, b in QTY[q]:
            sub.add_command(label=f'All {QTY_NAME[q]} channels in {u}', command=lambda u=u: self.set_unit(n, u, every=True))
        m.add_cascade(label=f'Units of {self.label(n)} ({k[1]})', menu=sub)

    def rng(self, name, data=None):
        r = self.cfg['ranges'].get(name)
        if r: return r
        if name in RANGES: return RANGES[name]
        if name in LG.FLAGS: return FLAG_RANGE
        vals = [v for v in (data() if data else []) if isinstance(v, (int, float))]
        if vals:
            lo, hi = min(vals), max(vals)
            if hi - lo < 1e-9: lo, hi = lo - 1, hi + 1
            return lo, hi
        return 0, 100

    # ---- layout
    def build(self):
        px, T = self.px, self.T
        bar = ttk.Frame(self.frame); bar.pack(fill='x', padx=px(8), pady=(px(6), px(4)))
        self.btn = ttk.Button(bar, text='Start logging...', command=self.toggle, style='Accent.TButton'); self.btn.pack(side='left')
        self.view_only = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text='Watch only (no file)', variable=self.view_only).pack(side='left', padx=px(8))
        ttk.Button(bar, text='Open log...', command=self.open_log).pack(side='left', padx=(px(4), 0))
        ttk.Button(bar, text='+ Math channel', command=lambda: MathDialog(self)).pack(side='left', padx=px(6))
        ttk.Button(bar, text='Guide', command=lambda: GuideWindow(self.app, self.T)).pack(side='left')
        ttk.Button(bar, text='OpenPort SD-card file (logcfg.txt)...', command=lambda: LG.LogcfgDialog(self.app, self.px)).pack(side='right')
        self.stat = ttk.Label(bar, text='Connect in tab 1 to log, or open a saved log.', style='Hint.TLabel')
        self.stat.pack(side='left', padx=px(10))

        outer = ttk.Panedwindow(self.frame, orient='horizontal'); outer.pack(fill='both', expand=True, padx=px(8), pady=(0, px(6)))
        # left: channels
        left = ttk.Frame(outer); outer.add(left, weight=0)
        self.tree = ttk.Treeview(left, columns=('value',), show='tree headings', selectmode='browse')
        self.tree.heading('#0', text='Channel  (tick = log it)', anchor='w'); self.tree.heading('value', text='Value', anchor='e')
        self.tree.column('#0', width=px(230), stretch=True); self.tree.column('value', width=px(80), anchor='e', stretch=False)
        sb = ttk.Scrollbar(left, orient='vertical', command=self.tree.yview); self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side='left', fill='both', expand=True); sb.pack(side='left', fill='y')
        self.tree.bind('<Button-1>', self.tree_click); self.tree.bind('<Button-3>', self.tree_menu)
        self.fill_tree()
        # right: (gauges | histograms) over charts
        right = ttk.Panedwindow(outer, orient='vertical'); outer.add(right, weight=1)
        top = ttk.Panedwindow(right, orient='horizontal'); right.add(top, weight=1)
        self.gc = tk.Canvas(top, bg=NAVY, highlightthickness=0, height=px(300)); top.add(self.gc, weight=1)
        self.gc.bind('<Button-1>', self.gauge_click); self.gc.bind('<Button-3>', self.gauge_click)
        hf = ttk.Frame(top); top.add(hf, weight=1)
        hl = ttk.Frame(hf); hl.pack(side='left', fill='y')
        self.hlist = tk.Listbox(hl, width=14, activestyle='none', exportselection=False, bg=T.GRID_BG, fg=T.TEXT,
                                selectbackground=T.SELECT_BG, highlightthickness=0, borderwidth=0)
        self.hlist.pack(fill='both', expand=True); self.hlist.bind('<<ListboxSelect>>', lambda e: self.draw_hist())
        self.hlist.bind('<Double-Button-1>', lambda e: self.edit_hist())
        hb = ttk.Frame(hl); hb.pack(fill='x')
        for k, (t, cmd) in enumerate((('+', lambda: HistDialog(self)), ('Edit', self.edit_hist), ('-', self.del_hist),
                                      ('Reset', self.reset_hist))):
            ttk.Button(hb, text=t, width=5, command=cmd).grid(row=k // 2, column=k % 2, padx=1, pady=1, sticky='we')
        self.hc = tk.Canvas(hf, bg=T.GRID_BG, highlightthickness=0); self.hc.pack(side='left', fill='both', expand=True)
        self.hc.bind('<Configure>', lambda e: self.draw_hist())
        self.fill_hlist()
        bot = ttk.Frame(right); right.add(bot, weight=1)
        self.cc = tk.Canvas(bot, bg=NAVY, highlightthickness=0, height=px(260)); self.cc.pack(fill='both', expand=True)
        self.cc.bind('<Button-3>', self.chart_menu); self.cc.bind('<Motion>', self.chart_motion)
        self.cc.bind('<MouseWheel>', self.chart_wheel); self.cc.bind('<Button-1>', self.chart_motion)
        nav = ttk.Frame(bot); nav.pack(fill='x', pady=(px(2), 0))
        ttk.Button(nav, text='-', width=2, command=lambda: self.zoom(1.5)).pack(side='left')
        ttk.Button(nav, text='+', width=2, command=lambda: self.zoom(1 / 1.5)).pack(side='left', padx=(2, px(6)))
        self.zl = ttk.Label(nav, text='', style='Hint.TLabel', width=12); self.zl.pack(side='left')
        self.pos = tk.DoubleVar(value=0.0)
        self.scale = ttk.Scale(nav, from_=0, to=1, orient='horizontal', variable=self.pos, command=self.scrub)
        self.scale.pack(side='left', fill='x', expand=True, padx=px(6))
        ttk.Label(nav, text='Right-click a chart pane to choose its channels; mouse wheel zooms.', style='Hint.TLabel').pack(side='right')
        self.zoom(1.0)

    # ---- channel list
    def fill_tree(self):
        t = self.tree
        open_state = {g: t.item(g, 'open') for g in t.get_children()} if t.get_children() else {}
        t.delete(*t.get_children())
        for g in (STD_GROUP, PATCH_GROUP, MAZDA_GROUP, MISFIRE_GROUP, MATH_GROUP, LOG_GROUP):
            names = [n for n, c in self.chans.items() if c.group == g]
            if not names and g != MATH_GROUP: continue
            t.insert('', 'end', iid='g:' + g, text=g, open=open_state.get('g:' + g, g not in (LOG_GROUP, MAZDA_GROUP, MISFIRE_GROUP)), tags=('group',))
            for n in names:
                parent, sub = 'g:' + g, self.chans[n].sub
                if sub:
                    parent = f'g:{g}/{sub}'
                    if not t.exists(parent): t.insert('g:' + g, 'end', iid=parent, text=sub, open=sub == 'Knock', tags=('group',))
                t.insert(parent, 'end', iid='c:' + n, text=self.tree_text(n), values=('-',))
        t.tag_configure('group', foreground=self.T.TEXT2); t.tag_configure('na', foreground=self.T.MUTED)
        self.refresh_avail()

    def tree_text(self, n):
        return ('☑ ' if n in self.cfg['checked'] else '☐ ') + self.label(n)

    def refresh_avail(self):
        for n, c in self.chans.items():
            if self.tree.exists('c:' + n): self.tree.item('c:' + n, tags=() if c.avail else ('na',), text=self.tree_text(n))

    def tree_click(self, e):
        iid = self.tree.identify_row(e.y)
        if not iid.startswith('c:') or self.tree.identify_column(e.x) != '#0': return
        bx = self.tree.bbox(iid, '#0')
        if bx and e.x > bx[0] + self.px(60): return         # only the box (and a little of the name) toggles
        self.check(iid[2:], iid[2:] not in self.cfg['checked'])

    def check(self, name, on):
        ck = self.cfg['checked']
        if on and name not in ck: ck.append(name)
        if not on and name in ck: ck.remove(name)
        if self.tree.exists('c:' + name): self.tree.item('c:' + name, text=self.tree_text(name))
        self.save_cfg()

    def use(self, name):
        """a channel placed on a gauge / chart / histogram is logged too"""
        if name and name not in self.cfg['checked']: self.check(name, True)

    def tree_menu(self, e):
        iid = self.tree.identify_row(e.y)
        if not iid.startswith('c:'): return
        n = iid[2:]; self.tree.selection_set(iid)
        m = tk.Menu(self.tree, tearoff=0)
        m.add_command(label='Log it' if n not in self.cfg['checked'] else 'Stop logging it', command=lambda: self.check(n, n not in self.cfg['checked']))
        sub = tk.Menu(m, tearoff=0)
        for i in range(len(self.cfg['panes'])): sub.add_command(label=f'Pane {i + 1}', command=lambda i=i: self.add_to_pane(i, n))
        sub.add_command(label='New pane', command=lambda: self.add_to_pane(len(self.cfg['panes']), n))
        m.add_cascade(label='Add to chart', menu=sub)
        m.add_command(label='Set range...', command=lambda: self.set_range(n))
        self.units_menu(m, n)
        if self.chans[n].kind == 'math':
            m.add_separator(); m.add_command(label='Edit formula...', command=lambda: MathDialog(self, n))
            m.add_command(label='Delete math channel', command=lambda: self.del_math(n))
        m.tk_popup(e.x_root, e.y_root)

    def set_range(self, n):
        lo, hi = self.drng(n, lambda: self.column(n))
        s = ask_text(self.app, f'Range for {self.label(n)}', 'Lowest and highest value (e.g. 0, 8000). Empty = automatic.', f'{lo:g}, {hi:g}')
        if s is None: return
        if not s.strip(): self.cfg['ranges'].pop(n, None)
        else:
            try:
                a, b = (float(x) for x in s.replace(';', ',').split(','))
                if b <= a: raise ValueError
            except ValueError:
                messagebox.showerror('NC Patcher', 'Give two numbers, lowest first, e.g. 0, 8000.', parent=self.app); return
            self.cfg['ranges'][n] = [self.back(n, a), self.back(n, b)]      # kept in the channel's own unit
        self.save_cfg()

    def del_math(self, n):
        if not messagebox.askyesno('NC Patcher', f'Delete the math channel "{n}"?', parent=self.app): return
        self.cfg['math'] = [m for m in self.cfg['math'] if m['name'] != n]
        self.forget(n); self.rebuild_catalog(keep_avail=True); self.fill_tree(); self.save_cfg()

    def forget(self, n):
        self.cfg['checked'] = [x for x in self.cfg['checked'] if x != n]
        self.cfg['dials'] = ['' if x == n else x for x in self.cfg['dials']]
        self.cfg['bars'] = ['' if x == n else x for x in self.cfg['bars']]
        self.cfg['panes'] = [[x for x in p if x != n] for p in self.cfg['panes']]

    # ---- values
    def column(self, n, t0=None, t1=None):
        i0 = 0 if t0 is None else bisect.bisect_left(self.ts, t0)
        i1 = len(self.ts) if t1 is None else bisect.bisect_right(self.ts, t1)
        return [r.get(n, '') for _, r in self.rows[i0:i1]]

    def current(self):
        if not self.rows: return {}
        if self.mode == 'log' and self.cursor is not None:
            i = min(len(self.rows) - 1, max(0, bisect.bisect_left(self.ts, self.cursor)))
            return self.rows[i][1]
        return self.rows[-1][1]

    def add_math(self, row):
        fl, fr, rl, rr = (row.get(w, '') for w in LG.WHEEL_NAMES)      # rear slip, as traction control measures it
        if LG.SLIP not in row or row[LG.SLIP] == '':
            ok = all(isinstance(v, (int, float)) for v in (fl, fr, rl, rr))
            row[LG.SLIP] = round(max(rl - fl, rr - fr), 2) if ok else row.get(LG.SLIP, '')
        for _ in range(3):                             # math channels may use other math channels
            for m in self.cfg['math']:
                c = self.chans.get(m['name'])
                if c and c.fn: row[m['name']] = c.fn(row)

    # ---- live logging
    def toggle(self):
        if self.running: self.running = False; return
        app = self.app
        if not app.pt:
            messagebox.showinfo('NC Patcher', 'Connect to the car in tab 1 first (a J2534 interface, an OBDX or an ELM327 adapter).'); return
        if app.running(): messagebox.showinfo('NC Patcher', f'Not now, {app.running()} is running on the ECU. Start the log when it is done.'); return
        import ecu as ECU
        try:
            with app.lock:
                sup = set(ECU.Obd(app.pt).supported())
                mask, v2 = LG.probe_patch(app.pt)
                mz_have, self.mzb = LG.probe_mazda(app.pt, [d for d, *_ in core.MAZDA_LOG])
        except Exception as e:
            messagebox.showerror('NC Patcher', f'Could not ask the ECU what it supports:\n\n{e}'); return
        try:
            with app.lock: m6_have = LG.probe_mode06(app.pt)   # the misfire counts: optional, never stops the log
        except Exception:
            m6_have = set()
        self.log_names = []; self.rebuild_catalog()
        pch ={n for n, _, _ in LG.patch_channels(mask, v2)} if mask is not None else set()
        for n, c in self.chans.items():
            c.avail = ((c.kind == 'obd' and c.key in sup) or (c.kind == 'patch' and n in pch) or (c.kind == 'mazda' and c.key in mz_have)
                       or (c.kind == 'mode06' and c.key[0] in m6_have))
        self.chans[LG.SLIP].avail = all(self.chans[w].avail for w in LG.WHEEL_NAMES)
        for _ in range(3):
            for c in self.chans.values():
                if c.kind == 'math': c.avail = bool(c.deps) and all(d in self.chans and self.chans[d].avail for d in c.deps)
        self.fill_tree()
        logged = [n for n in self.cfg['checked'] if n in self.chans and self.chans[n].avail]
        need = set(logged)
        for _ in range(3):                             # what the logged math / slip channels read
            for n in list(need):
                need |= set(self.chans[n].deps) if n in self.chans else set()
        self.std = [self.chans[n].key for n in need if n in self.chans and self.chans[n].kind == 'obd' and self.chans[n].avail]
        self.pat = [self.chans[n].key for n in need if n in self.chans and self.chans[n].kind == 'patch' and self.chans[n].avail]
        self.pch = [(n, self.chans[n].key, 'patch') for n in need if n in self.chans and self.chans[n].kind == 'patch' and self.chans[n].avail]
        self.mzn = {n for n in need if n in self.chans and self.chans[n].kind == 'mazda' and self.chans[n].avail}
        self.mz = sorted({self.chans[n].key for n in self.mzn})
        self.m6n = {n for n in need if n in self.chans and self.chans[n].kind == 'mode06' and self.chans[n].avail}
        self.m6 = sorted({self.chans[n].key[0] for n in self.m6n}); self.m6row, self.m6t = {}, -MODE06_EVERY
        if not self.std and not self.pch and not self.mz and not self.m6:
            messagebox.showinfo('NC Patcher', 'Tick at least one channel that this ECU supports (greyed-out ones it doesn\'t).'); return
        self.logged = logged
        app.log_to(app.log3, f'Datalog: {len(logged)} channels' + (
            ' (OBD live data patch found)' if mask is not None else ' (no OBD live data patch on this ECU: standard OBD-II and Mazda values only)'))
        self.path = None
        if not self.view_only.get():
            p = filedialog.asksaveasfilename(title='Save datalog as', defaultextension='.csv', filetypes=[('CSV', '*.csv')],
                                             initialfile=time.strftime(f'{app.ecu_cal or "NC"} log %Y-%m-%d %H%M%S.csv'))
            if not p: return
            try: self.f = open(p, 'w', newline='', encoding='utf-8')
            except OSError as e: messagebox.showerror('NC Patcher', f'Can\'t write {os.path.basename(p)} (is it open in another program?):\n\n{e}'); return
            self.path = p; self.w = csv.writer(self.f)
            self.w.writerow(['time_s'] + logged)
        self.rows, self.ts = [], []; self.reset_hist(quiet=True)
        self.mode, self.cursor, self.n, self.err = 'live', None, 0, None
        self.t0 = time.monotonic(); self.running = True; self.trouble = self.why = ''
        self.note(f'started: {len(logged)} channels, ' + (os.path.basename(self.path) if self.path else 'not saved') + f', {getattr(app, "conn_dev", "")}')
        self.btn.config(text='Stop'); self.scale.state(['disabled'])
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        alive = lambda: self.running and self.app.pt
        def read():                                        # one sample (the caller holds the link's lock)
            pt = self.app.pt
            if not pt: return None                         # disconnected while waiting for the lock
            row = read_std(pt, self.std) if self.std else {}
            if self.pch:
                class _O: pass
                o = _O(); o.pt = pt
                row.update(LG.read_row(None, self.pch, o))
            if self.mz: row.update(LG.mazda_row(LG.read_mazda(pt, self.mz, self.mzb), self.mzn))
            if self.m6 and time.monotonic() - self.m6t >= MODE06_EVERY:   # slow-changing: once a second, then held
                self.m6row = LG.mode06_row(LG.read_mode06(pt, self.m6), self.m6n); self.m6t = time.monotonic()
            return row
        core.keep_awake()
        try:
            while alive():
                row = LG.steady(read, lambda: self.app.pt, alive, self.app.lock, self.say)
                if row is None: break
                if self.m6: row.update(self.m6row)
                if self.m6 and not (self.std or self.pch or self.mz):         # misfire counts only: one sample a second
                    time.sleep(max(0.0, MODE06_EVERY - (time.monotonic() - self.m6t)))
                self.add_math(row)
                t = round(time.monotonic() - self.t0, 3); self.n += 1
                if self.w:
                    self.w.writerow([f'{t:.3f}'] + [row.get(n, '') for n in self.logged])
                    if self.n % 20 == 0: self.f.flush()
                self.rows.append((t, row)); self.ts.append(t)
        except Exception as e:
            self.err = e
        f, self.f, self.w = self.f, None, None
        try:
            if f: f.close()
        except OSError as e:                                   # a full disk: the last lines did not fit
            self.err = self.err or e
        self.why = 'Stop was pressed' if not self.running and not self.err else 'disconnected' if not self.err else f'error: {self.err!r}'
        self.running = False
        self.app.ui(self.stopped)

    def say(self, state, line):
        """from the logging thread: what the link is doing (status line) and a line for the log box and datalog.txt"""
        self.trouble = state
        if line: self.note(line); self.app.ui(self.app.log_to, self.app.log3, 'Datalog: ' + line)

    def note(self, line):
        """NC Patcher's data folder, datalog.txt: when each log started, stopped and why"""
        try:
            p = os.path.join(core.DATA, 'datalog.txt')
            if os.path.exists(p) and os.path.getsize(p) > 500_000: os.replace(p, p + '.old')
            with open(p, 'a', encoding='utf-8') as f: f.write(time.strftime('%Y-%m-%d %H:%M:%S  ') + line + '\n')
        except OSError:
            pass

    def stopped(self):
        self.btn.config(text='Start logging...')
        rate = self.n / max(0.1, (time.monotonic() - self.t0))
        msg = (f'Read failed: {self.err}. ' if self.err else '') + (
            f'Saved {self.n} samples ({rate:.1f} per second) to {os.path.basename(self.path)}.' if self.path else
            f'Stopped ({self.n} samples, {rate:.1f} per second).')
        self.note(f'stopped ({self.why}). {msg}')
        self.stat.config(text=msg); self.app.log_to(self.app.log3, 'Datalog: ' + msg)
        if self.rows: self.enter_review()

    # ---- reviewing a log (a saved CSV, or the one just recorded)
    def open_log(self):
        if self.running: messagebox.showinfo('NC Patcher', 'Stop logging first.'); return
        p = filedialog.askopenfilename(title='Open a datalog', filetypes=[('CSV logs', '*.csv'), ('All files', '*.*')])
        if not p: return
        try:
            rows, names, mapped = read_csv_log(p)
        except Exception as e:
            messagebox.showerror('NC Patcher', f'Could not read that log:\n\n{e}'); return
        self.log_names = [n for n in names if n not in self.chans or self.chans[n].group == LOG_GROUP]
        self.rebuild_catalog()
        for n, c in self.chans.items(): c.avail = n in names or c.kind == 'math'
        for _, r in rows: self.add_math(r)
        self.rows, self.ts = rows, [t for t, _ in rows]
        self.fill_tree(); self.enter_review()
        if self.tree.exists('g:' + LOG_GROUP): self.tree.item('g:' + LOG_GROUP, open=True)
        shown = {n for p in self.cfg['panes'] for n in p} | set(self.cfg['dials']) | set(self.cfg['bars'])
        hint = '' if shown & set(names) else '  None of your gauges or chart channels is in this log: right-click a chart pane to add its channels.'
        self.stat.config(text=f'{os.path.basename(p)}: {len(rows)} samples, {self.ts[-1] - self.ts[0]:.0f} s'
                              + (f'; {len(mapped)} channels matched to NC Patcher\'s names' if mapped else '') + hint)
        if mapped:
            self.app.log_to(self.app.log3, f'Datalog: {os.path.basename(p)} - matched ' +
                            ', '.join(f'"{s}" as {t}' for t, s in mapped.items()) + '.')

    def enter_review(self):
        self.mode = 'log'; self.cursor = self.ts[0]
        self.scale.state(['!disabled']); self.scale.configure(from_=self.ts[0], to=max(self.ts[-1], self.ts[0] + 0.001))
        self.pos.set(self.cursor); self.reset_hist(quiet=True)

    def scrub(self, v):
        if self.mode == 'log': self.cursor = float(v); self.dirty = True

    # ---- periodic refresh
    def tick(self):
        try:
            if self.mode == 'live' and self.running:
                rate = self.n / max(0.1, time.monotonic() - self.t0)
                self.stat.config(text=f'{"Logging" if self.path else "Watching"}: {self.n} samples, {rate:.1f} per second'
                                      + (f'  -  {self.trouble}' if self.trouble else ''))
            self.accumulate()
            if self.frame.winfo_ismapped():
                row = self.current()
                for n in self.chans:
                    if self.tree.exists('c:' + n): self.tree.set('c:' + n, 'value', fmt(n, self.dv(n, row.get(n, ''))))
                self.draw_gauges(row); self.draw_chart(); self.draw_hist()
        finally:
            self.app.after(self.TICK_MS, self.tick)

    # ---- gauges
    def gauge_layout(self, W, H):
        """slot rectangles: ('dial', i, cx, cy, r) and ('bar', i, x0, y0, x1, y1)"""
        out, dh = [], H * 0.58
        big = min(W * 0.17, dh * 0.47); small = big * 0.55
        xs = [W * 0.5 - big * 1.08, W * 0.5 + big * 1.08]
        for i, cx in enumerate(xs): out.append(('dial', i, cx, dh * 0.5, big))
        for k, (cx, cy) in enumerate(((W * 0.5 - big * 2.25 - small * 0.15, dh * 0.27), (W * 0.5 - big * 2.25 - small * 0.15, dh * 0.75),
                                      (W * 0.5 + big * 2.25 + small * 0.15, dh * 0.27), (W * 0.5 + big * 2.25 + small * 0.15, dh * 0.75))):
            out.append(('dial', 2 + k, cx, cy, small))
        bw = W / N_BARS
        for i in range(N_BARS): out.append(('bar', i, i * bw + bw * 0.28, dh + H * 0.08, (i + 1) * bw - bw * 0.28, H - H * 0.05))
        return out

    def draw_gauges(self, row):
        c = self.gc; c.delete('all'); W, H = c.winfo_width(), c.winfo_height()
        if W < 50 or H < 50: return
        self.slots = self.gauge_layout(W, H)
        for s in self.slots:
            if s[0] == 'dial': self.dial(c, *s[2:], self.cfg['dials'][s[1]], row)
            else: self.vbar(c, *s[2:], self.cfg['bars'][s[1]], row)

    def dial(self, c, cx, cy, r, name, row):
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill=FACE, outline=RIM, width=max(2, r * 0.05))
        if not name:
            c.create_text(cx, cy, text='click to\nchoose', fill='#5C6E8F', font=('Segoe UI', max(7, int(r * 0.12))), justify='center'); return
        lo, hi = self.drng(name, lambda: self.column(name))
        a0, sweep = 225.0, 270.0
        for k in range(11):
            a = math.radians(a0 - sweep * k / 10)
            r1, r2 = r * (0.78 if k % 2 == 0 else 0.84), r * 0.92
            c.create_line(cx + r1 * math.cos(a), cy - r1 * math.sin(a), cx + r2 * math.cos(a), cy - r2 * math.sin(a), fill=TICK,
                          width=2 if k % 2 == 0 else 1)
            if k % 2 == 0 and r > 45 and (0 < k < 10 or r > 75):          # small dials: the value sits where the end labels would
                v = lo + (hi - lo) * k / 10; rt = r * 0.63
                c.create_text(cx + rt * math.cos(a), cy - rt * math.sin(a), text=f'{v / 1000:g}' if hi >= 2000 else f'{v:g}',
                              fill=TICK, font=('Segoe UI', max(6, int(r * 0.1))))
        if name in ('RPM', 'Coolant C', 'Ignition cut RPM'):
            c.create_arc(cx - r * 0.9, cy - r * 0.9, cx + r * 0.9, cy + r * 0.9, start=a0 - sweep, extent=sweep * 0.12, style='arc',
                         outline='#D62828', width=max(2, r * 0.05))
        v = self.dv(name, row.get(name, ''))
        if isinstance(v, (int, float)):
            f = max(-0.02, min(1.02, (v - lo) / (hi - lo))); a = math.radians(a0 - sweep * f)
            c.create_line(cx, cy, cx + r * 0.8 * math.cos(a), cy - r * 0.8 * math.sin(a), fill=NEEDLE, width=max(2, r * 0.035))
        c.create_oval(cx - r * 0.08, cy - r * 0.08, cx + r * 0.08, cy + r * 0.08, fill='#8A9BB8', outline='')
        big = r > 45
        c.create_text(cx, cy + r * (0.42 if big else 0.36), text=fmt(name, v), fill='#FFFFFF',
                      font=('Consolas', max(7, int(r * (0.17 if big else 0.2))), 'bold'))
        lb = self.label(name)
        c.create_text(cx, cy + r * (0.7 if big else 0.68), text=lb if big or len(lb) <= 9 else lb[:8] + '.', fill=TICK,
                      font=('Segoe UI', max(6, int(r * (0.11 if big else 0.14)))))

    def vbar(self, c, x0, y0, x1, y1, name, row):
        c.create_rectangle(x0, y0 + 14, x1, y1, fill=FACE, outline=RIM)
        if not name:
            c.create_text((x0 + x1) / 2, (y0 + y1) / 2, text='+', fill='#5C6E8F', font=('Segoe UI', 12)); return
        lo, hi = self.drng(name, lambda: self.column(name)); lb = self.label(name)
        room = max(3, int((x1 - x0) * 2.2 / 6))                         # the label may use the bar's slot, not its neighbours'
        c.create_text((x0 + x1) / 2, y0 + 5, text=lb if len(lb) <= room else lb[:room - 1] + '.', fill=TICK, font=('Segoe UI', 7))
        v = self.dv(name, row.get(name, ''))
        if isinstance(v, (int, float)):
            f = max(0.0, min(1.0, (v - lo) / (hi - lo))); top = y1 - (y1 - y0 - 16) * f
            c.create_rectangle(x0 + 3, top, x1 - 3, y1 - 2, fill='#3D7BD9', outline='')
        c.create_text(x1 + 3, y0 + 16, text=f'{hi:g}', fill='#7E8DA8', anchor='nw', font=('Segoe UI', 7))
        c.create_text(x1 + 3, y1, text=f'{lo:g}', fill='#7E8DA8', anchor='sw', font=('Segoe UI', 7))
        c.create_text((x0 + x1) / 2, y1 + 9, text=fmt(name, v), fill='#FFFFFF', font=('Consolas', 9, 'bold'))

    def gauge_click(self, e):
        for s in getattr(self, 'slots', []):
            if s[0] == 'dial':
                hit = (e.x - s[2]) ** 2 + (e.y - s[3]) ** 2 <= s[4] ** 2; key = 'dials'
            else:
                hit = s[2] <= e.x <= s[4] and s[3] <= e.y <= s[5] + 14; key = 'bars'
            if hit: return self.slot_menu(e, key, s[1])

    def slot_menu(self, e, key, i):
        m = tk.Menu(self.gc, tearoff=0)
        self.channel_menu(m, lambda n: self.set_slot(key, i, n))
        cur = self.cfg[key][i]
        if cur:
            m.add_separator(); m.add_command(label=f'Set range of {self.label(cur)}...', command=lambda: self.set_range(cur))
            self.units_menu(m, cur)
            m.add_command(label='Clear', command=lambda: self.set_slot(key, i, ''))
        m.tk_popup(e.x_root, e.y_root)

    def set_slot(self, key, i, n):
        self.cfg[key][i] = n; self.use(n); self.save_cfg()

    def channel_menu(self, m, pick):
        for g in (STD_GROUP, PATCH_GROUP, MAZDA_GROUP, MISFIRE_GROUP, MATH_GROUP, LOG_GROUP):
            names = [n for n, c in self.chans.items() if c.group == g]
            if not names: continue
            sub = tk.Menu(m, tearoff=0); subs = {}
            for n in names:
                s = self.chans[n].sub                  # Mazda values: one sub-menu per kind, as in the channel list
                if s and s not in subs: subs[s] = tk.Menu(sub, tearoff=0); sub.add_cascade(label=s, menu=subs[s])
                (subs[s] if s else sub).add_command(label=self.label(n), command=lambda n=n: pick(n))
            m.add_cascade(label=g, menu=sub)

    # ---- chart vs time
    def zoom(self, k):
        self.cfg['zoom'] = max(2.0, min(3600.0, float(self.cfg.get('zoom', 30.0)) * k))
        self.zl.config(text=f'{self.cfg["zoom"]:.0f} s window'); self.save_cfg()

    def chart_wheel(self, e):
        self.zoom(1 / 1.25 if e.delta > 0 else 1.25)

    def window(self):
        w = float(self.cfg.get('zoom', 30.0))
        if not self.ts: return 0.0, w
        if self.mode == 'log' and self.cursor is not None:
            t0 = max(self.ts[0], min(self.cursor - w / 2, self.ts[-1] - w)); return t0, t0 + w
        t1 = self.ts[-1]; return t1 - w, t1

    def pane_rects(self):
        W, H = self.cc.winfo_width(), self.cc.winfo_height(); n = max(1, len(self.cfg['panes']))
        return [(0, H * i / n, W, H * (i + 1) / n) for i in range(n)]

    def draw_chart(self):
        c = self.cc; c.delete('all'); W, H = c.winfo_width(), c.winfo_height()
        if W < 100 or H < 40: return
        LW = self.px(170); t0, t1 = self.window(); span = max(1e-6, t1 - t0)
        i0, i1 = bisect.bisect_left(self.ts, t0), bisect.bisect_right(self.ts, t1)
        rows = self.rows[i0:i1]
        step = max(1, len(rows) // max(1, (W - LW)))           # about one point per pixel column
        cur = self.current() if self.mode == 'log' else (self.rows[-1][1] if self.rows else {})
        for pi, (x0, y0, x1, y1) in enumerate(self.pane_rects()):
            c.create_rectangle(LW, y0 + 2, x1 - 2, y1 - 2, outline='#24324F')
            for k in range(1, 4): c.create_line(LW, y0 + (y1 - y0) * k / 4, x1 - 2, y0 + (y1 - y0) * k / 4, fill='#141F38')
            names = self.cfg['panes'][pi] if pi < len(self.cfg['panes']) else []
            if not names:
                c.create_text(LW + 10, (y0 + y1) / 2, anchor='w', fill='#5C6E8F', text='Right-click to add channels to this pane')
            for k, n in enumerate(names):
                col = PALETTE[k % len(PALETTE)]
                lo, hi = self.drng(n, lambda: [r.get(n, '') for _, r in rows]); lb = self.label(n)
                ly = y0 + 8 + k * 16
                if ly < y1 - 8:
                    c.create_text(6, ly, anchor='w', fill=col, text=lb if len(lb) <= 17 else lb[:16] + '.', font=('Segoe UI', 9))
                    c.create_text(LW - 6, ly, anchor='e', fill=col, text=fmt(n, self.dv(n, cur.get(n, ''))), font=('Consolas', 9, 'bold'))
                pts = []
                for t, r in rows[::step]:
                    v = self.dv(n, r.get(n, ''))
                    if isinstance(v, (int, float)):
                        fy = max(-0.02, min(1.02, (v - lo) / (hi - lo)))
                        pts += [LW + (W - 2 - LW) * (t - t0) / span, y1 - 3 - (y1 - y0 - 6) * fy]
                    elif len(pts) >= 4:
                        c.create_line(*pts, fill=col, width=1.5); pts = []
                    else:
                        pts = []
                if len(pts) >= 4: c.create_line(*pts, fill=col, width=1.5)
        if self.mode == 'log' and self.cursor is not None and t0 <= self.cursor <= t1:
            xc = LW + (W - 2 - LW) * (self.cursor - t0) / span; c.create_line(xc, 0, xc, H, fill='#F5F4EF', dash=(3, 2))
            c.create_text(xc + 4, H - 8, anchor='w', fill='#C2C0B6', text=f'{self.cursor:.2f} s', font=('Segoe UI', 8))
        c.create_text(W - 6, H - 8, anchor='e', fill='#5C6E8F', text=f'{t0:.0f} - {t1:.0f} s', font=('Segoe UI', 8))

    def chart_motion(self, e):
        if self.mode != 'log' or not self.ts: return
        if e.type == tk.EventType.Motion and not (e.state & 0x100): return
        LW = self.px(170); W = self.cc.winfo_width(); t0, t1 = self.window()
        if e.x < LW: return
        self.cursor = max(self.ts[0], min(self.ts[-1], t0 + (t1 - t0) * (e.x - LW) / max(1, W - 2 - LW)))
        self.pos.set(self.cursor)

    def pane_at(self, y):
        for i, (x0, y0, x1, y1) in enumerate(self.pane_rects()):
            if y0 <= y < y1: return i
        return len(self.cfg['panes']) - 1

    def chart_menu(self, e):
        i = self.pane_at(e.y); m = tk.Menu(self.cc, tearoff=0)
        add = tk.Menu(m, tearoff=0); self.channel_menu(add, lambda n: self.add_to_pane(i, n)); m.add_cascade(label='Add channel', menu=add)
        names = self.cfg['panes'][i] if i < len(self.cfg['panes']) else []
        if names:
            rem = tk.Menu(m, tearoff=0)
            for n in names: rem.add_command(label=self.label(n), command=lambda n=n: self.rem_from_pane(i, n))
            m.add_cascade(label='Remove channel', menu=rem)
            rng = tk.Menu(m, tearoff=0)
            for n in names: rng.add_command(label=self.label(n), command=lambda n=n: self.set_range(n))
            m.add_cascade(label='Set range of', menu=rng)
            un = tk.Menu(m, tearoff=0)
            for n in names: self.units_menu(un, n)
            if un.index('end') is not None: m.add_cascade(label='Units', menu=un)
        m.add_separator()
        m.add_command(label='Add pane', command=lambda: (self.cfg['panes'].append([]), self.save_cfg()))
        if len(self.cfg['panes']) > 1: m.add_command(label='Remove this pane', command=lambda: (self.cfg['panes'].pop(i), self.save_cfg()))
        m.tk_popup(e.x_root, e.y_root)

    def add_to_pane(self, i, n):
        while len(self.cfg['panes']) <= i: self.cfg['panes'].append([])
        if n not in self.cfg['panes'][i]: self.cfg['panes'][i].append(n)
        self.use(n); self.save_cfg()

    def rem_from_pane(self, i, n):
        self.cfg['panes'][i] = [x for x in self.cfg['panes'][i] if x != n]; self.save_cfg()

    # ---- histograms
    def fill_hlist(self):
        self.hlist.delete(0, 'end')
        for h in self.cfg['hists']: self.hlist.insert('end', h['name'])
        if self.cfg['hists']: self.hlist.selection_set(0)
        self.reset_hist(quiet=True)

    def sel_hist(self):
        s = self.hlist.curselection(); return s[0] if s else (0 if self.cfg['hists'] else None)

    def edit_hist(self):
        i = self.sel_hist()
        if i is not None: HistDialog(self, i)

    def del_hist(self):
        i = self.sel_hist()
        if i is None or not messagebox.askyesno('NC Patcher', f'Delete the histogram "{self.cfg["hists"][i]["name"]}"?', parent=self.app): return
        self.cfg['hists'].pop(i); self.save_cfg(); self.fill_hlist()

    def reset_hist(self, quiet=False):
        self.hacc = [{} for _ in self.cfg['hists']]
        self.hdone = 0 if quiet or self.mode == 'log' else len(self.rows)       # Reset while logging: from now on
        if not quiet: self.draw_hist()

    def accumulate(self):
        if self.hdone > len(self.rows): self.hdone = 0
        n = len(self.rows)                                     # the logging thread adds rows meanwhile
        if len(self.hacc) != len(self.cfg['hists']): self.hacc = [{} for _ in self.cfg['hists']]; self.hdone = 0
        rows = self.rows[self.hdone:n]; self.hdone = n
        for h, acc in zip(self.cfg['hists'], self.hacc):
            for _, r in rows:
                x, y, v = r.get(h['x'], ''), r.get(h['y'], ''), r.get(h['v'], '')
                if not all(isinstance(q, (int, float)) for q in (x, y, v)): continue
                k = (nearest(h['yb'], y), nearest(h['xb'], x))
                a = acc.get(k)
                if a: a[0] += v; a[1] += 1; a[2] = min(a[2], v); a[3] = max(a[3], v)
                else: acc[k] = [v, 1, v, v]

    def draw_hist(self):
        c = self.hc; c.delete('all'); W, H = c.winfo_width(), c.winfo_height()
        i = self.sel_hist()
        if i is None or i >= len(self.cfg['hists']) or W < 60:
            c.create_text(10, 14, anchor='w', fill=self.T.MUTED, text='+ adds a histogram'); return
        h = self.cfg['hists'][i]; acc = self.hacc[i] if i < len(self.hacc) else {}
        stat = h.get('stat', 'Average')
        raw = lambda a: (a[0] / a[1] if stat == 'Average' else a[2] if stat == 'Minimum' else a[3] if stat == 'Maximum' else a[1])
        val = raw if stat == 'Count' else (lambda a: self.dv(h['v'], raw(a)))
        xbs, ybs = [self.dv(h['x'], b) for b in h['xb']], [self.dv(h['y'], b) for b in h['yb']]
        vals = [val(a) for a in acc.values()]
        lo, hi = (min(vals), max(vals)) if vals else (0, 1)
        nx, ny = len(h['xb']), len(h['yb'])
        top, left = 20, self.px(46)
        cw, ch = max(18, (W - left - 2) / nx), max(12, (H - top - 18) / (ny + 1))
        kx = max(abs(b) for b in xbs) >= 1000 and cw < 40                   # narrow columns: label in thousands
        c.create_text(6, 9, anchor='w', fill=self.T.TEXT, font=('Segoe UI', 9, 'bold'),
                      text=f'{h["name"]}: {stat.lower()} {self.label(h["v"])}  (rows {self.label(h["y"])}, '
                           f'columns {self.label(h["x"])}{" x1000" if kx else ""})')
        for ix, xb in enumerate(xbs):
            c.create_rectangle(left + ix * cw, top, left + (ix + 1) * cw, top + ch, fill=self.T.GRID_HEAD, outline=self.T.BORDER)
            c.create_text(left + (ix + 0.5) * cw, top + ch / 2, text=f'{xb / 1000:.3g}' if kx else f'{xb:.4g}', fill=self.T.TEXT2,
                          font=('Segoe UI', 8))
        for iy, yb in enumerate(ybs):
            y = top + (iy + 1) * ch
            c.create_rectangle(0, y, left, y + ch, fill=self.T.GRID_HEAD, outline=self.T.BORDER)
            c.create_text(left / 2, y + ch / 2, text=f'{yb:.4g}', fill=self.T.TEXT2, font=('Segoe UI', 8))
            for ix in range(nx):
                a = acc.get((iy, ix)); x = left + ix * cw
                if a:
                    v = val(a); f = 0.5 if hi - lo < 1e-9 else (v - lo) / (hi - lo)
                    c.create_rectangle(x, y, x + cw, y + ch, fill=heat(f), outline=self.T.BORDER)
                    c.create_text(x + cw / 2, y + ch / 2, text=f'{v:.0f}' if abs(v) >= 100 or stat == 'Count' else f'{v:.1f}',
                                  fill='#101010', font=('Segoe UI', 8))
                else:
                    c.create_rectangle(x, y, x + cw, y + ch, fill=self.T.GRID_BG, outline=self.T.BORDER)
        n = sum(a[1] for a in acc.values())
        c.create_text(6, H - 7, anchor='w', fill=self.T.MUTED, font=('Segoe UI', 8),
                      text=f'{n} samples. Each one goes in the cell of its nearest breakpoints.')


def nearest(bps, v):
    i = bisect.bisect_left(bps, v)
    if i <= 0: return 0
    if i >= len(bps): return len(bps) - 1
    return i if bps[i] - v < v - bps[i - 1] else i - 1


def heat(f):
    """0 -> blue, 0.5 -> green, 1 -> red"""
    f = max(0.0, min(1.0, f))
    stops = ((0.0, (90, 140, 230)), (0.5, (120, 210, 120)), (1.0, (235, 95, 80)))
    for (a, ca), (b, cb) in zip(stops, stops[1:]):
        if f <= b:
            k = (f - a) / (b - a); return '#%02x%02x%02x' % tuple(int(x + (y - x) * k) for x, y in zip(ca, cb))
    return '#eb5f50'


# other loggers' channel names -> NC Patcher's, so a log from another program fills the same gauges, charts and histograms.
# (pattern on the lower-cased column name, NC Patcher channel, conversion). Only true equivalents are mapped;
# the first matching column wins and the original stays too.
F2C = lambda x: (x - 32) * 5 / 9
ALIASES = [
    (r'^(engine )?(rpm|speed \(rpm\))\b|^engine speed\b|^engine rpm', 'RPM', None),
    (r'vehicle speed.*\bmph\b|^speed.*\bmph\b', 'Speed km/h', lambda x: x * 1.609344),
    (r'vehicle speed|^speed\b.*(km|kph)', 'Speed km/h', None),
    (r'coolant temp.*(°f|\(f\))', 'Coolant C', F2C), (r'coolant temp', 'Coolant C', None),
    (r'intake air temp.*(°f|\(f\))|^iat.*(°f|\(f\))', 'Intake air C', F2C), (r'intake air temp|^iat\b', 'Intake air C', None),
    (r'timing advance|^ignition timing|^spark advance', 'Timing deg', None),
    (r'short term fuel trim|^stft', 'STFT %', None), (r'long term fuel trim|^ltft', 'LTFT %', None),
    (r'mass air ?flow.*g/s|^maf\b(?!.*volt)', 'MAF g/s', None),
    (r'(manifold (absolute )?pressure|^map\b)(?!.*(volt|\bv\b|\(v\))).*psi', 'MAP kPa', lambda x: x * 6.894757),
    (r'(manifold (absolute )?pressure|^map\b)(?!.*(volt|\bv\b|\(v\)))(?!.*(inhg|bar\b))', 'MAP kPa', None),
    (r'baro(metric)?( pressure)?(?!.*(volt|\bv\b|\(v\))).*psi', 'Baro kPa', lambda x: x * 6.894757),
    (r'^baro(metric)?( pressure)?\b(?!.*(volt|\bv\b|\(v\)))(?!.*(inhg|bar\b))|barometric pressure(?!.*(volt|\bv\b|\(v\)))', 'Baro kPa', None),
    (r'^(relative |absolute )?throttle position(?!.*°)|^throttle ?\(%', 'Throttle %', None),   # percent only, not angle in degrees
    (r'accelerator pedal|^pedal position', 'Pedal %', None),
    (r'calculated (engine )?load|^engine load', 'Load %', None),
    (r'battery volt|control module voltage|^system voltage', 'Battery V', None),
    (r'(desired|commanded|target).*(equivalence|lambda)', 'Commanded lambda', None),
    (r'^(actual |measured )?(equivalence|lambda)|actual equivalence|wideband.*lambda', 'Lambda (front O2)', None),
    (r'knock ?(retard|r\b)|^knockr$|^kr\b', 'Knock retard deg', None),
    (r'(cam|vct|intake cam).*(actual|angle|position)(?!.*(desired|target))|^vct_act$', 'Cam timing deg', None),
    (r'injector pulse|^fuel_pw$|^ipw\b', 'Injector pulse width ms', None),
]


def map_aliases(names):
    """-> [(source column, NC Patcher channel, conversion or None)] for the columns another logger names differently"""
    out, used = [], set(names)
    for pat, target, conv in ALIASES:
        if target in used: continue
        for n in names:
            if re.search(pat, n.lower()):
                out.append((n, target, conv)); used.add(target); break
    return out


def read_csv_log(path):
    """a CSV log (NC Patcher's, or another program's with a header row and the time in the first column; comma,
    semicolon or tab separated; decimal commas; time in s or ms) -> ([(t, row)], channel names, {NC name: source column})"""
    with open(path, 'rb') as f: raw = f.read()
    try: text = raw.decode('utf-8-sig')
    except UnicodeDecodeError: text = raw.decode('cp1252', errors='replace')       # Windows' own code page: ° stays °
    if not text.strip(): raise ValueError('it is empty')
    first = text.split('\n', 1)[0]
    delim = max((',', ';', '\t'), key=first.count)
    rd = csv.reader(text.splitlines(), delimiter=delim); head = next(rd)
    names = [h.strip() for h in head[1:]]
    tscale = 0.001 if re.search(r'\bms(ec)?\b|millisec', head[0].lower()) else 1.0
    num = (lambda s: float(s.replace(',', '.'))) if delim != ',' else float
    alias = map_aliases(names)
    rows, last = [], None
    for rec in rd:
        if not rec: continue
        try: t = num(rec[0].strip()) * tscale
        except ValueError: continue
        if last is not None and t < last: continue
        row = {}
        for n, s in zip(names, rec[1:]):
            try: row[n] = num(s.strip())
            except ValueError: row[n] = ''
        for src, target, conv in alias:
            v = row.get(src, '')
            row[target] = round(conv(v), 3) if conv and isinstance(v, float) else v
        rows.append((t, row)); last = t
    if len(rows) < 2: raise ValueError('it has fewer than 2 samples (a header row, then the time in the first column)')
    return rows, names + [t for _, t, _ in alias], {t: s for s, t, _ in alias}


def ask_text(parent, title, prompt, initial=''):
    d = tk.Toplevel(parent); d.title(title); d.transient(parent); d.configure(bg=parent.cget('bg')); d.resizable(False, False)
    ttk.Label(d, text=prompt, wraplength=360).pack(padx=12, pady=(12, 6), anchor='w')
    v = tk.StringVar(value=initial); e = ttk.Entry(d, textvariable=v, width=40); e.pack(padx=12, fill='x'); e.focus_set()
    out = [None]
    def ok(_=None): out[0] = v.get(); d.destroy()
    b = ttk.Frame(d); b.pack(fill='x', padx=12, pady=12)
    ttk.Button(b, text='OK', style='Accent.TButton', command=ok).pack(side='right')
    ttk.Button(b, text='Cancel', command=d.destroy).pack(side='right', padx=6)
    d.bind('<Return>', ok); d.bind('<Escape>', lambda _: d.destroy()); d.grab_set(); parent.wait_window(d)
    return out[0]


class MathDialog(tk.Toplevel):
    """add / edit a math channel: a name and a formula over other channels"""

    def __init__(self, dash, name=None):
        super().__init__(dash.app); self.dash, self.old = dash, name
        self.title('Math channel'); self.transient(dash.app); self.configure(bg=dash.app.cget('bg'))
        m = next((m for m in dash.cfg['math'] if m['name'] == name), {'name': '', 'expr': ''})
        f = ttk.Frame(self); f.pack(fill='both', expand=True, padx=12, pady=12)
        ttk.Label(f, text='Name').grid(row=0, column=0, sticky='w')
        self.nv = tk.StringVar(value=m['name']); ttk.Entry(f, textvariable=self.nv, width=30).grid(row=0, column=1, sticky='we', pady=2)
        ttk.Label(f, text='Formula').grid(row=1, column=0, sticky='w')
        self.ev = tk.StringVar(value=m['expr']); self.ent = ttk.Entry(f, textvariable=self.ev, width=60)
        self.ent.grid(row=1, column=1, sticky='we', pady=2)
        ttk.Label(f, text='Insert channel').grid(row=2, column=0, sticky='w')
        self.cv = tk.StringVar()
        cb = ttk.Combobox(f, textvariable=self.cv, state='readonly', width=40,
                          values=[n for n, c in dash.chans.items() if n != name]); cb.grid(row=2, column=1, sticky='w', pady=2)
        cb.bind('<<ComboboxSelected>>', lambda e: (self.ent.insert('insert', '{' + self.cv.get() + '}'), self.test()))
        ttk.Label(f, style='Hint.TLabel', wraplength=520, justify='left',
                  text='Channels go in {braces}. Use + - * / ** ( ), comparisons, "a if condition else b", and abs, min, max, '
                       'round, sqrt, log, exp. Examples: {RPM} * {Load %} / 100   ·   {Rear left km/h} - {Front left km/h}   ·   '
                       '1 if {Throttle %} > 85 else 0').grid(row=3, column=0, columnspan=2, sticky='w', pady=(6, 2))
        self.res = ttk.Label(f, text='', style='Hint.TLabel'); self.res.grid(row=4, column=0, columnspan=2, sticky='w')
        self.ev.trace_add('write', lambda *a: self.test())
        b = ttk.Frame(f); b.grid(row=5, column=0, columnspan=2, sticky='e', pady=(10, 0))
        ttk.Button(b, text='Save', style='Accent.TButton', command=self.save).pack(side='right')
        ttk.Button(b, text='Cancel', command=self.destroy).pack(side='right', padx=6)
        f.columnconfigure(1, weight=1); self.test(); self.grab_set()

    def test(self):
        try:
            fn, deps = compile_math(self.ev.get())
        except ValueError as e:
            self.res.config(text=str(e), foreground=self.dash.T.ERR); return None
        unknown = [d for d in deps if d not in self.dash.chans]
        if unknown:
            self.res.config(text=f'unknown channel: {unknown[0]}', foreground=self.dash.T.ERR); return None
        v = fn(self.dash.current())
        self.res.config(text=f'OK. Now: {fmt("", v)}' if v != '' else 'OK (no value yet)', foreground=self.dash.T.OK)
        return deps

    def save(self):
        name = self.nv.get().strip()
        if not name or '{' in name or '}' in name:
            messagebox.showerror('NC Patcher', 'Give the channel a name (without braces).', parent=self); return
        if name != self.old and name in self.dash.chans:
            messagebox.showerror('NC Patcher', f'There is already a channel called "{name}".', parent=self); return
        deps = self.test()
        if deps is None: return
        if name in deps: messagebox.showerror('NC Patcher', 'A math channel can\'t use itself.', parent=self); return
        d = self.dash; entry = {'name': name, 'expr': self.ev.get().strip()}
        if self.old:
            d.cfg['math'] = [entry if m['name'] == self.old else m for m in d.cfg['math']]
            if name != self.old:
                ren = lambda x: name if x == self.old else x
                d.cfg['checked'] = [ren(x) for x in d.cfg['checked']]; d.cfg['dials'] = [ren(x) for x in d.cfg['dials']]
                d.cfg['bars'] = [ren(x) for x in d.cfg['bars']]; d.cfg['panes'] = [[ren(x) for x in p] for p in d.cfg['panes']]
                d.cfg['hists'] = [{k: ren(v) if k in 'vxy' else v for k, v in h.items()} for h in d.cfg['hists']]
                for own in (d.cfg['ranges'], d.cfg['units']):
                    if self.old in own: own[name] = own.pop(self.old)
                for m in d.cfg['math']: m['expr'] = re.sub(r'\{\s*' + re.escape(self.old) + r'\s*\}', lambda _: '{' + name + '}', m['expr'])
        else:
            d.cfg['math'].append(entry); d.use(name)
        d.rebuild_catalog(keep_avail=True)
        c = d.chans[name]; c.avail = all(x in d.chans and d.chans[x].avail for x in c.deps)
        for _, r in d.rows: d.add_math(r)             # also for the log on screen
        d.fill_tree(); d.save_cfg(); self.destroy()


class HistDialog(tk.Toplevel):
    """add / edit a histogram: a value channel in an X-by-Y grid of breakpoints"""

    def __init__(self, dash, i=None):
        super().__init__(dash.app); self.dash, self.i = dash, i
        self.title('Histogram'); self.transient(dash.app); self.configure(bg=dash.app.cget('bg'))
        h = dash.cfg['hists'][i] if i is not None else {'name': '', 'v': '', 'x': 'RPM', 'xb': [1000, 2000, 3000, 4000, 5000, 6000, 7000],
                                                       'y': 'Load %', 'yb': [20, 40, 60, 80, 100], 'stat': 'Average'}
        names = list(dash.chans)
        f = ttk.Frame(self); f.pack(fill='both', expand=True, padx=12, pady=12)
        self.v = {}
        rows = (('name', 'Name', h['name'], None), ('v', 'Value (what goes in the cells)', h['v'], names),
                ('stat', 'Show', h.get('stat', 'Average'), STATS),
                ('x', 'Columns (X axis) channel', h['x'], names),
                ('xb', 'Column breakpoints', ', '.join(f'{dash.dv(h["x"], x):.6g}' for x in h['xb']), None),
                ('y', 'Rows (Y axis) channel', h['y'], names),
                ('yb', 'Row breakpoints', ', '.join(f'{dash.dv(h["y"], y):.6g}' for y in h['yb']), None))
        for r, (k, label, val, opts) in enumerate(rows):
            ttk.Label(f, text=label).grid(row=r, column=0, sticky='w', pady=2)
            self.v[k] = tk.StringVar(value=val)
            w = ttk.Combobox(f, textvariable=self.v[k], values=list(opts), state='readonly', width=40) if opts else \
                ttk.Entry(f, textvariable=self.v[k], width=43)
            w.grid(row=r, column=1, sticky='we', pady=2, padx=(8, 0))
        ttk.Label(f, style='Hint.TLabel', wraplength=460, text='Breakpoints: a list (1000, 1500, 2000) or start:stop:step '
                  '(1000:7000:500), in the units the channel is shown in. Each sample is counted in the cell of its nearest breakpoints.').grid(row=len(rows), column=0, columnspan=2, sticky='w', pady=(6, 0))
        b = ttk.Frame(f); b.grid(row=len(rows) + 1, column=0, columnspan=2, sticky='e', pady=(10, 0))
        ttk.Button(b, text='Save', style='Accent.TButton', command=self.save).pack(side='right')
        ttk.Button(b, text='Cancel', command=self.destroy).pack(side='right', padx=6)
        self.grab_set()

    def save(self):
        d = self.dash; g = {k: v.get().strip() for k, v in self.v.items()}
        try:
            if not g['name']: raise ValueError('give the histogram a name')
            for k in ('v', 'x', 'y'):
                if g[k] not in d.chans: raise ValueError('choose a channel for the value and both axes')
            xb = [d.back(g['x'], b) for b in parse_breaks(g['xb'])]           # stored in the channels' own units
            yb = [d.back(g['y'], b) for b in parse_breaks(g['yb'])]
        except ValueError as e:
            messagebox.showerror('NC Patcher', str(e), parent=self); return
        h = {'name': g['name'], 'v': g['v'], 'x': g['x'], 'xb': xb, 'y': g['y'], 'yb': yb, 'stat': g['stat'] or 'Average'}
        if self.i is None: d.cfg['hists'].append(h); sel = len(d.cfg['hists']) - 1
        else: d.cfg['hists'][self.i] = h; sel = self.i
        for n in (h['v'], h['x'], h['y']): d.use(n)
        d.save_cfg(); d.fill_hlist(); d.hlist.selection_clear(0, 'end'); d.hlist.selection_set(sel); d.draw_hist()
        self.destroy()


GUIDE = os.path.join(core.BASE, 'docs', 'datalogger.md')


class GuideWindow(tk.Toplevel):
    """the datalogger guide (docs/datalogger.md, the same text as on GitHub), rendered: headings, lists, tables, bold, code"""
    _open = None

    def __init__(self, app, T):
        if GuideWindow._open and GuideWindow._open.winfo_exists():
            GuideWindow._open.lift(); GuideWindow._open.focus_set(); return
        super().__init__(app); GuideWindow._open = self
        self.title('Datalogger guide'); self.configure(bg=T.BG); self.geometry('900x760')
        try:
            md = open(GUIDE, encoding='utf-8').read()
        except OSError:
            md = '# Datalogger guide\n\nThe guide file is missing (docs/datalogger.md). It is also on GitHub: docs/datalogger.md.'
        t = tk.Text(self, wrap='word', bg=T.SURFACE, fg=T.TEXT, insertbackground=T.TEXT, relief='flat', padx=18, pady=14,
                    font=('Segoe UI', 10), spacing1=2, spacing3=2, cursor='arrow')
        sb = ttk.Scrollbar(self, orient='vertical', command=t.yview); t.configure(yscrollcommand=sb.set)
        sb.pack(side='right', fill='y'); t.pack(side='left', fill='both', expand=True)
        t.tag_configure('h1', font=('Segoe UI', 16, 'bold'), foreground=T.ACCENT, spacing1=4, spacing3=8)
        t.tag_configure('h2', font=('Segoe UI', 13, 'bold'), foreground=T.TEXT, spacing1=14, spacing3=4)
        t.tag_configure('h3', font=('Segoe UI', 11, 'bold'), foreground=T.TEXT2, spacing1=10, spacing3=2)
        t.tag_configure('b', font=('Segoe UI', 10, 'bold'))
        t.tag_configure('code', font=('Consolas', 10), background=T.RAISED, foreground=T.EDITED)
        t.tag_configure('li', lmargin1=16, lmargin2=32); t.tag_configure('li2', lmargin1=36, lmargin2=52)
        t.tag_configure('row', lmargin1=16, lmargin2=40, spacing1=1, spacing3=1)
        t.tag_configure('rowh', lmargin1=16, lmargin2=40, foreground=T.MUTED, font=('Segoe UI', 9, 'bold'))
        self.render(t, md); t.configure(state='disabled')
        self.bind('<Escape>', lambda e: self.destroy())

    @staticmethod
    def inline(t, text, base=()):
        """**bold**, `code`, [text](link) -> text"""
        text = re.sub(r'\[([^\]]+)\]\([^)]+\)', r'\1', text)
        for part in re.split(r'(\*\*[^*]+\*\*|`[^`]+`)', text):
            if part.startswith('**') and part.endswith('**') and len(part) > 4: t.insert('end', part[2:-2], base + ('b',))
            elif part.startswith('`') and part.endswith('`') and len(part) > 2: t.insert('end', part[1:-1], base + ('code',))
            elif part: t.insert('end', part, base)

    def render(self, t, md):
        head = None                                     # a table's header cells (its first row)
        for line in md.splitlines():
            s = line.strip()
            if s.startswith('|'):
                cells = [c.strip() for c in s.strip('|').split('|')]
                if any(cells) and all(re.fullmatch(r':?-{3,}:?', c) for c in cells if c): continue   # the |---| line
                if head is None:
                    head = cells
                    if any(head): t.insert('end', '   '.join(h for h in head if h) + '\n', ('rowh',))
                    continue
                t.insert('end', '• ', ('row',))
                first = True
                for c in cells:
                    if not c: continue
                    if not first: t.insert('end', '  —  ', ('row',))
                    self.inline(t, c, ('row',) + (('b',) if first else ()))
                    first = False
                t.insert('end', '\n', ('row',)); continue
            head = None
            if s.startswith('### '): t.insert('end', s[4:] + '\n', ('h3',))
            elif s.startswith('## '): t.insert('end', s[3:] + '\n', ('h2',))
            elif s.startswith('# '): t.insert('end', s[2:] + '\n', ('h1',))
            elif re.match(r'^\s{2,}- ', line): t.insert('end', '◦ ', ('li2',)); self.inline(t, s[2:], ('li2',)); t.insert('end', '\n', ('li2',))
            elif s.startswith('- '): t.insert('end', '• ', ('li',)); self.inline(t, s[2:], ('li',)); t.insert('end', '\n', ('li',))
            elif re.match(r'^\d+\. ', s):
                n, rest = s.split(' ', 1); t.insert('end', n + ' ', ('li', 'b')); self.inline(t, rest, ('li',)); t.insert('end', '\n', ('li',))
            elif s: self.inline(t, s); t.insert('end', '\n')
            else: t.insert('end', '\n')
