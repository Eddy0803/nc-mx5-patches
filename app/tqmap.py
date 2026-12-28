"""Torque map from a datalog (nothing here talks to the car).

Measured engine torque at every load and throttle, not just full-throttle pulls, put on an rpm x load grid (a weighted
histogram) next to the torque the ECU itself calculates (ECU torque Nm, PID E9 from tqlog.py).

Which samples count: in a known gear (rpm / road speed matches the gearing within 6 %), clutch up (and 0.3 s after it
comes up), brake off, above 8 km/h and 800 rpm. Each one gets the same physics as the virtual dyno (vdyno.py):
  F  = m_eff * a + Crr * m * g + 0.5 * rho * CdA * v^2
  Tw = F * r
  Te = Tw / (gear * final drive * eff)   when the engine drives the car
     = Tw * eff / (gear * final drive)   when the car drives the engine (overrun: negative torque, losses the other way)
The acceleration is the slope of road speed over a short window inside the same in-gear stretch.

The grid: each sample counts towards the four breakpoints around it, weighted by how close it is (bilinear, the same
way the ECU interpolates its tables). Each breakpoint's value is a weighted local plane fit (torque ~ c0 + c1 * drpm +
c2 * dload) evaluated AT the breakpoint, so a cell whose samples all sit on one side of it isn't biased towards them;
with too little spread it falls back to the weighted mean. Cells with less weight than Min Weight are left blank.
Default breakpoints are the ECU torque model's own grid (rpm 1000-7000 every 500, load 0-100 % every 6.25 %).

Load: any numeric channel in the log can be the y axis. Default "Load %" (standard OBD PID 04, the ECU's calculated
load); MAP kPa, Throttle %, Pedal % or MAF g/s work too.

Accuracy: at part throttle the torque is small and so is the acceleration, so road slope and wind matter more than in
a full-throttle pull. Log on flat roads, drive both ways, and look at the Samples view: trust well-filled cells.
"""
import math, csv
import vdyno as VD

RPM_BP = [1000.0 + 500 * i for i in range(13)]
LOAD_BP = [6.25 * i for i in range(17)]
DEFAULTS = {'ychan': 'Load %', 'xbp': ' '.join(f'{x:g}' for x in RPM_BP), 'ybp': ' '.join(f'{y:g}' for y in LOAD_BP),
            'minw': 3.0, 'settle': 0.3, 'minkmh': 8.0, 'maxdy': 8.0}
BRAKE = 'Brake'


def parse_bp(text):
    v = [float(x) for x in str(text).replace(',', ' ').split()]
    if len(v) < 2 or any(b <= a for a, b in zip(v, v[1:])): raise ValueError('breakpoints must be at least 2 numbers, rising')
    return v


def _seg(bp, x):
    """-> (i, f): x between bp[i] and bp[i+1] at fraction f (clamped to the ends)"""
    if x <= bp[0]: return 0, 0.0
    if x >= bp[-1]: return len(bp) - 2, 1.0
    lo, hi = 0, len(bp) - 1
    while hi - lo > 1:
        m = (lo + hi) // 2
        if bp[m] <= x: lo = m
        else: hi = m
    return lo, (x - bp[lo]) / (bp[lo + 1] - bp[lo])


def samples(rows, cfg=None, gearing=None, ychan='Load %', settle=0.3, minkmh=8.0, maxdy=8.0):
    """every usable sample -> [(t, rpm, y, kmh, accel, measured_nm, ecu_nm, gear)]"""
    cfg = dict(VD.DEFAULTS, **(cfg or {})); gearing = gearing or VD.DEFAULT_GEARING
    fd, grs = gearing['FD'], gearing['GR']; r0 = VD.tyre_radius(cfg['tyre'])
    rpm_per_kmh = lambda g, r: g * fd * 1000 / 3600 * 60 / (2 * math.pi * r)
    K = [rpm_per_kmh(g, r0) for g in grs]
    pts = []
    for t, row in rows:
        rpm, (v, fronts), y = VD._num(row.get(VD.RPM)), VD._speed(row), VD._num(row.get(ychan))
        cl, br = VD._num(row.get(VD.CLUTCH)), VD._num(row.get(BRAKE))
        g = None
        if rpm and rpm > 800 and v and v > minkmh and y is not None and not (cl and cl > 0) and not (br and br > 0):
            k = rpm / v; j = min(range(len(K)), key=lambda q: abs(k / K[q] - 1))
            if abs(k / K[j] - 1) < 0.06: g = j + 1
        pts.append((t, rpm, y, v, fronts, VD._num(row.get(VD.ECU_TQ)), g))
    # in-gear stretches (same gear, no gap over 0.5 s)
    segs, cur = [], []
    for p in pts:
        if p[6] is not None and cur and cur[-1][6] == p[6] and p[0] - cur[-1][0] <= 0.5: cur.append(p)
        else:
            if cur: segs.append(cur)
            cur = [p] if p[6] is not None else []
    if cur: segs.append(cur)
    out = []
    m = cfg['mass']; W = cfg['window'] / 2
    for s in segs:
        g = s[0][6]; Gt = grs[g - 1] * fd
        fronts = all(p[4] for p in s)
        radius = r0
        if cfg['auto_radius'] and fronts:
            ks = sorted(p[1] / p[3] for p in s if p[3] > 10)
            if ks: radius = Gt * 1000 / 3600 * 60 / (2 * math.pi * ks[len(ks) // 2])
        kk = rpm_per_kmh(grs[g - 1], radius)
        spd = [(p[3] if fronts else p[1] / kk) for p in s]
        me = m * (1 + cfg['rot_a'] + cfg['rot_b'] * Gt ** 2)
        t0 = s[0][0]; lo = hi = 0                                    # the window's first sample, the one after its last
        for i, p in enumerate(s):
            if p[0] - t0 < settle: continue
            while p[0] - s[lo][0] > W: lo += 1
            while hi < len(s) and s[hi][0] - p[0] <= W: hi += 1
            js = range(lo, hi)
            if len(js) < 4: continue
            ys = [s[j][2] for j in js]
            if max(ys) - min(ys) > maxdy: continue                       # load changing: not steady, torque smeared
            win = [(s[j][0], spd[j] / 3.6) for j in js]
            mt = sum(x for x, _ in win) / len(win); mv = sum(v for _, v in win) / len(win)
            sxx = sum((x - mt) ** 2 for x, _ in win)
            if sxx <= 0: continue
            a = sum((x - mt) * (v - mv) for x, v in win) / sxx
            vms = spd[i] / 3.6
            F = me * a + cfg['crr'] * m * VD.G + 0.5 * cfg['rho'] * cfg['cda'] * vms ** 2
            tw = F * radius
            te = tw / (Gt * cfg['eff']) if tw >= 0 else tw * cfg['eff'] / Gt
            out.append((p[0], p[1], p[2], spd[i], a, te, p[5], g))
    return out


def _solve3(A, b):
    """3x3 linear solve (Cramer); None if singular"""
    det = lambda M: (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
                     + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]))
    d = det(A)
    if abs(d) < 1e-12: return None
    out = []
    for c in range(3):
        M = [row[:] for row in A]
        for r in range(3): M[r][c] = b[r]
        out.append(det(M) / d)
    return out


def grid(smp, xbp, ybp, minw=3.0, reach=1.5):
    """-> dict with 'meas', 'ecu' (value at each breakpoint or None), 'w' (fill weight: bilinear, as the ECU interpolates),
    'n'; rows are y (load) breakpoints, columns x (rpm). The value is a weighted local plane fit over samples up to
    `reach` cells away (tent weights), evaluated at the breakpoint."""
    ny, nx = len(ybp), len(xbp)
    acc = [[[] for _ in range(nx)] for _ in range(ny)]
    W = [[0.0] * nx for _ in range(ny)]; N = [[0] * nx for _ in range(ny)]
    def frac(bp, i, x):
        """distance from breakpoint i in cells (using the spacing on that side)"""
        if x >= bp[i]: return (x - bp[i]) / (bp[i + 1] - bp[i]) if i + 1 < len(bp) else (x - bp[i]) / (bp[i] - bp[i - 1])
        return (bp[i] - x) / (bp[i] - bp[i - 1]) if i > 0 else (bp[i] - x) / (bp[i + 1] - bp[i])
    for t, rpm, y, kmh, a, te, ecu, g in smp:
        ix, _ = _seg(xbp, rpm); iy, _ = _seg(ybp, y)
        for jx in range(max(0, ix - 1), min(nx, ix + 3)):
            dx = frac(xbp, jx, rpm)
            if dx >= reach: continue
            for jy in range(max(0, iy - 1), min(ny, iy + 3)):
                dy = frac(ybp, jy, y)
                if dy >= reach: continue
                if dx < 1 and dy < 1: W[jy][jx] += (1 - dx) * (1 - dy); N[jy][jx] += 1
                acc[jy][jx].append(((1 - dx / reach) * (1 - dy / reach), rpm, y, te, ecu))
    def fit(pts, x0, y0, sx, sy, idx):
        vals = [(p[0], (p[1] - x0) / sx, (p[2] - y0) / sy, p[idx]) for p in pts if p[idx] is not None]
        if not vals: return None
        sw = sum(v[0] for v in vals); mean = sum(v[0] * v[3] for v in vals) / sw
        A = [[0.0] * 3 for _ in range(3)]; b = [0.0] * 3
        for w, dx, dy, z in vals:
            f = (1.0, dx, dy)
            for r in range(3):
                b[r] += w * f[r] * z
                for c in range(3): A[r][c] += w * f[r] * f[c]
        mx, my = A[0][1] / sw, A[0][2] / sw
        varx = A[1][1] / sw - mx ** 2; vary = A[2][2] / sw - my ** 2
        if len(vals) < 6: return mean
        if varx < 0.02 and vary < 0.02: return mean
        if varx < 0.02 or vary < 0.02:                                    # spread one way only: a line that way
            off = mx if varx < 0.02 else my                               # ... only if the other way sits on the breakpoint
            if abs(off) > 0.15: return None                               # (else its slope is unknown: blank, not a guess)
            k = 2 if varx < 0.02 else 1; mk = my if k == 2 else mx; vk = vary if k == 2 else varx
            slope = (b[k] / sw - mk * mean) / vk
            est = mean - slope * mk
        else:
            c = _solve3(A, b)
            if c is None: return mean
            est = c[0]
        lo, hi = min(v[3] for v in vals), max(v[3] for v in vals); span = hi - lo
        return min(hi + 0.25 * span, max(lo - 0.25 * span, est))           # never extrapolate wildly
    meas = [[None] * nx for _ in range(ny)]; ecu = [[None] * nx for _ in range(ny)]
    for iy in range(ny):
        for ix in range(nx):
            if W[iy][ix] < minw: continue
            sx = (xbp[min(ix + 1, nx - 1)] - xbp[max(ix - 1, 0)]) / 2; sy = (ybp[min(iy + 1, ny - 1)] - ybp[max(iy - 1, 0)]) / 2
            meas[iy][ix] = fit(acc[iy][ix], xbp[ix], ybp[iy], sx, sy, 3)
            ecu[iy][ix] = fit(acc[iy][ix], xbp[ix], ybp[iy], sx, sy, 4)
    return {'xbp': xbp, 'ybp': ybp, 'meas': meas, 'ecu': ecu, 'w': W, 'n': N}


def diff_pct(G, iy, ix):
    m, e = G['meas'][iy][ix], G['ecu'][iy][ix]
    if m is None or e is None or abs(e) < 5: return None                     # near 0 Nm a % means nothing
    return (m - e) / abs(e) * 100


def view_value(G, view, iy, ix):
    if view == 'meas': return G['meas'][iy][ix]
    if view == 'ecu': return G['ecu'][iy][ix] if G['meas'][iy][ix] is not None else None
    if view == 'diff': return diff_pct(G, iy, ix)
    if view == 'diffnm':
        m, e = G['meas'][iy][ix], G['ecu'][iy][ix]
        return None if m is None or e is None else m - e
    return G['w'][iy][ix]


def table_text(G, view, sep='\t', headers=True):
    """rows = load, highest first (as on screen); columns = rpm"""
    lines = []
    if headers: lines.append(sep.join([''] + [f'{x:g}' for x in G['xbp']]))
    for iy in reversed(range(len(G['ybp']))):
        cells = [view_value(G, view, iy, ix) for ix in range(len(G['xbp']))]
        lines.append(sep.join(([f'{G["ybp"][iy]:g}'] if headers else []) + ['' if c is None else f'{c:.1f}' for c in cells]))
    return '\n'.join(lines)


def write_csv(path, G, ychan):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        for title, view in (('Measured torque Nm', 'meas'), ('ECU torque Nm', 'ecu'), ('Difference %', 'diff'), ('Weight', 'w')):
            w.writerow([f'{title} ({ychan} rows, RPM columns)'])
            for line in table_text(G, view, sep='\t').split('\n'): w.writerow(line.split('\t'))
            w.writerow([])


# ---------------------------------------------------------------- self-test: simulated mixed driving
def true_torque(rpm, load_pct):
    """a smooth, NC-like torque surface: linear in load, a curve in rpm"""
    L = load_pct / 100
    slope = 250 - 0.000004 * (rpm - 3500) ** 2 * 1.0
    return slope * L - 38 - 0.001 * rpm


def simulate_drive(minutes=20.0, hz=10.0, seed=2, cfg=None, gearing=None, fronts=True, ecu_bias=1.0):
    """random throttle in random gears: load steps every 1-4 s, shifts near the ends of the rev range (clutch in 0.6 s)"""
    import random
    rnd = random.Random(seed)
    cfg = dict(VD.DEFAULTS, **(cfg or {})); gearing = gearing or VD.DEFAULT_GEARING
    r = VD.tyre_radius(cfg['tyre']); m = cfg['mass']
    gear, v = 2, 30 / 3.6; load, tnext = 40.0, 0.0
    t, dt, rows, nxt, clutch_until = 0.0, 0.002, [], 0.0, -1.0
    while t < minutes * 60:
        Gt = gearing['GR'][gear - 1] * gearing['FD']
        rpm = max(850.0, v * Gt / (2 * math.pi * r) * 60)
        if t >= tnext:
            load = rnd.choice([rnd.uniform(3, 25), rnd.uniform(15, 70), rnd.uniform(50, 100)]); tnext = t + rnd.uniform(1.0, 4.0)
        clutch = t < clutch_until
        if not clutch:
            if rpm > 6500 and gear < 5: gear += 1; clutch_until = t + 0.6; continue
            if rpm < 1500 and gear > 1: gear -= 1; clutch_until = t + 0.6; continue
            if rpm < 1500 and gear == 1: load = max(load, 60.0)
        me = m * (1 + cfg['rot_a'] + cfg['rot_b'] * Gt ** 2)
        te = 0.0 if clutch else true_torque(rpm, load)
        tw = te * Gt * cfg['eff'] if te >= 0 else te * Gt / cfg['eff']
        F = tw / r - cfg['crr'] * m * VD.G - 0.5 * cfg['rho'] * cfg['cda'] * v ** 2
        if clutch: F = -cfg['crr'] * m * VD.G - 0.5 * cfg['rho'] * cfg['cda'] * v ** 2; me = m * 1.04
        v = max(1.0, v + F / me * dt)
        if t >= nxt:
            kmh = v * 3.6
            row = {VD.RPM: round(rpm * 4) / 4, VD.SPEED: round(kmh), 'Load %': round(load * 255 / 100) * 100 / 255,
                   VD.PEDAL: load, VD.CLUTCH: 1 if clutch else 0, VD.ECU_TQ: round(true_torque(rpm, load) * ecu_bias, 1)}
            if fronts:
                for k in VD.FRONTS: row[k] = round(kmh + rnd.uniform(-0.02, 0.02), 2)
            rows.append((t, row)); nxt += 1 / hz + rnd.uniform(-0.02, 0.02)
        t += dt
    return rows


def selftest():
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    rows = simulate_drive()
    smp = samples(rows)
    check('samples found across the range', len(smp) > 3000 and min(s[5] for s in smp) < -10 and max(s[5] for s in smp) > 150,
          f'{len(smp)} samples, {min(s[5] for s in smp):.0f}..{max(s[5] for s in smp):.0f} Nm')
    G = grid(smp, RPM_BP, LOAD_BP, minw=5.0)
    errs = [(abs(G['meas'][iy][ix] - true_torque(x, y)), x, y) for iy, y in enumerate(LOAD_BP) for ix, x in enumerate(RPM_BP)
            if G['meas'][iy][ix] is not None]
    check('a good share of the grid filled', len(errs) >= 80, f'{len(errs)} cells')
    big = sorted(errs, reverse=True)[:3]
    med = sorted(e for e, _, _ in errs)[len(errs) // 2] if errs else 99
    check('measured at the breakpoints: median error under 3 Nm', med < 3.0, f'median {med:.2f} Nm')
    check('measured at the breakpoints: every filled cell within 10 Nm', all(e < 10 for e, _, _ in errs),
          ', '.join(f'{e:.1f} Nm at {x:g} rpm {y:g}%' for e, x, y in big))
    inner = [abs(G['ecu'][iy][ix] - true_torque(x, y)) for iy, y in enumerate(LOAD_BP) for ix, x in enumerate(RPM_BP)
             if G['ecu'][iy][ix] is not None and 0 < iy < len(LOAD_BP) - 1 and 0 < ix < len(RPM_BP) - 1]
    edge = [abs(G['ecu'][iy][ix] - true_torque(x, y)) for iy, y in enumerate(LOAD_BP) for ix, x in enumerate(RPM_BP)
            if G['ecu'][iy][ix] is not None and not (0 < iy < len(LOAD_BP) - 1 and 0 < ix < len(RPM_BP) - 1)]
    check('ECU torque at inner breakpoints (plane fit, not the plain mean): within 2.5 Nm', inner and max(inner) < 2.5,
          f'max {max(inner) if inner else -1:.2f}')
    check('  at the grid edges (extrapolated from one side): within 4 Nm', not edge or max(edge) < 4.0,
          f'max {max(edge) if edge else -1:.2f}')
    G2 = grid(samples(simulate_drive(minutes=10.0, ecu_bias=0.9, seed=5)), RPM_BP, LOAD_BP, minw=5.0)
    d = [diff_pct(G2, iy, ix) for iy in range(17) for ix in range(13)]
    d = [x for x in d if x is not None and LOAD_BP[0] is not None]
    dm = sorted(d)[len(d) // 2] if d else 0
    check('ECU reading 10% low: median difference about +11%', abs(dm - 11.1) < 2.5, f'{dm:.1f}%')
    G3 = grid(samples(simulate_drive(minutes=10.0, fronts=False, seed=7)), RPM_BP, LOAD_BP, minw=5.0)
    e3 = sorted(abs(G3['meas'][iy][ix] - true_torque(x, y)) for iy, y in enumerate(LOAD_BP) for ix, x in enumerate(RPM_BP)
                if G3['meas'][iy][ix] is not None)
    check('without front wheel speeds (speed from rpm): median error under 3 Nm', e3 and e3[len(e3) // 2] < 3.0,
          f'median {e3[len(e3) // 2] if e3 else -1:.2f}')
    txt = table_text(G, 'meas').split('\n')
    check('copied table: header row + one row per load, highest load first', len(txt) == 18 and txt[1].startswith('100'))
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- window
def open_window(app, rows):
    import tkinter as tk
    from tkinter import ttk, messagebox, filedialog
    core = __import__('core')
    if not rows:
        messagebox.showinfo('NC Patcher', 'Record or open a datalog first (Log tab): normal driving at all sorts of throttle.\n\n'
                            'Log RPM, Load %, Clutch, Brake, the front wheel speeds and ECU torque Nm.'); return
    s = core.settings()
    vcfg = dict(VD.DEFAULTS, **{k: v for k, v in (s.get('vdyno') or {}).items() if k in VD.DEFAULTS})
    mcfg = dict(DEFAULTS, **{k: v for k, v in (s.get('tqmap') or {}).items() if k in DEFAULTS})
    try:
        gearing = VD.gearing_from_rom(app.rom) if getattr(app, 'rom', None) else None
    except Exception:
        gearing = None
    gearing = gearing or VD.DEFAULT_GEARING
    numeric = sorted({k for _, r in rows[:200] for k, v in r.items() if VD._num(v) is not None})
    w = tk.Toplevel(app); w.title('Torque map'); w.geometry('1180x780')
    top = ttk.Frame(w); top.pack(fill='x', padx=8, pady=6)
    ttk.Label(top, text='Load axis (y)').grid(row=0, column=0, sticky='w')
    ych = tk.StringVar(value=mcfg['ychan'] if mcfg['ychan'] in numeric else ('Load %' if 'Load %' in numeric else (numeric[0] if numeric else '')))
    ttk.Combobox(top, textvariable=ych, values=numeric, width=22, state='readonly').grid(row=1, column=0, sticky='w', padx=(0, 8))
    ttk.Label(top, text='RPM breakpoints').grid(row=0, column=1, sticky='w')
    xbp = tk.StringVar(value=mcfg['xbp']); ttk.Entry(top, textvariable=xbp, width=60).grid(row=1, column=1, sticky='w', padx=(0, 8))
    ttk.Label(top, text='Min weight').grid(row=0, column=2, sticky='w')
    minw = tk.StringVar(value=str(mcfg['minw'])); ttk.Entry(top, textvariable=minw, width=8).grid(row=1, column=2, sticky='w')
    ttk.Label(top, text='Load breakpoints').grid(row=2, column=0, sticky='w', pady=(4, 0))
    ybp = tk.StringVar(value=mcfg['ybp']); ttk.Entry(top, textvariable=ybp, width=90).grid(row=3, column=0, columnspan=3, sticky='w')
    bar = ttk.Frame(w); bar.pack(fill='x', padx=8, pady=(6, 0))
    view = tk.StringVar(value='meas')
    for txt, v in (('Measured Nm', 'meas'), ('ECU Nm', 'ecu'), ('Difference %', 'diff'), ('Difference Nm', 'diffnm'), ('Samples', 'w')):
        ttk.Radiobutton(bar, text=txt, value=v, variable=view, command=lambda: draw()).pack(side='left', padx=(0, 8))
    info = ttk.Label(w, text='', style='Hint.TLabel', justify='left'); info.pack(fill='x', padx=8, pady=(4, 0))
    cv = tk.Canvas(w, background='#1e1e1e', highlightthickness=0); cv.pack(fill='both', expand=True, padx=8, pady=6)
    st = {'G': None}

    def run():
        try:
            xs, ys, mw = parse_bp(xbp.get()), parse_bp(ybp.get()), float(minw.get())
        except ValueError as e:
            messagebox.showerror('NC Patcher', f'Torque map: {e}', parent=w); return
        s2 = core.settings(); s2['tqmap'] = {'ychan': ych.get(), 'xbp': xbp.get(), 'ybp': ybp.get(), 'minw': mw,
                                             'settle': mcfg['settle'], 'minkmh': mcfg['minkmh'], 'maxdy': mcfg['maxdy']}; core.save_settings(s2)
        smp = samples(rows, vcfg, gearing, ych.get(), mcfg['settle'], mcfg['minkmh'], mcfg['maxdy'])
        G = grid(smp, xs, ys, mw); st['G'] = G
        filled = sum(1 for r in G['meas'] for c in r if c is not None)
        has_ecu = any(c is not None for r in G['ecu'] for c in r)
        info.config(text=f'{len(smp)} usable samples ({sum(1 for _ in rows)} logged) - {filled} of {len(xs) * len(ys)} cells filled. '
                         f'Vehicle settings from the virtual dyno (mass {vcfg["mass"]:g} kg, CdA {vcfg["cda"]:g}, efficiency {vcfg["eff"]:g}).'
                         + ('' if has_ecu else '  No "ECU torque Nm" in this log: the ECU and difference views are empty.'))
        draw()

    def colour(v, lo, hi, signed):
        if signed:
            m = max(abs(lo), abs(hi), 1e-6); f = max(-1.0, min(1.0, v / m))
            return '#%02x%02x%02x' % ((int(60 + 160 * f), 60, 60) if f > 0 else (60, 60, int(60 - 160 * f)))
        f = 0.0 if hi <= lo else (v - lo) / (hi - lo)
        stops = ((0.0, (40, 60, 140)), (0.35, (40, 150, 150)), (0.65, (200, 190, 60)), (1.0, (220, 70, 50)))
        for (a, ca), (b, cb) in zip(stops, stops[1:]):
            if f <= b:
                k = (f - a) / (b - a) if b > a else 0
                return '#%02x%02x%02x' % tuple(int(ca[i] + (cb[i] - ca[i]) * k) for i in range(3))
        return '#dc4632'

    def draw(_e=None):
        cv.delete('all'); G = st['G']
        if not G: return
        vw = view.get(); nx, ny = len(G['xbp']), len(G['ybp'])
        W_, H_ = cv.winfo_width(), cv.winfo_height(); L, T, R, B = 56, 10, 10, 30
        cw, ch = (W_ - L - R) / nx, (H_ - T - B) / ny
        vals = [view_value(G, vw, iy, ix) for iy in range(ny) for ix in range(nx)]
        vals = [v for v in vals if v is not None]
        lo, hi = (min(vals), max(vals)) if vals else (0, 1)
        signed = vw in ('diff', 'diffnm')
        for iy in range(ny):
            y0 = T + (ny - 1 - iy) * ch
            cv.create_text(L - 6, y0 + ch / 2, text=f'{G["ybp"][iy]:g}', fill='#aaaaaa', anchor='e')
            for ix in range(nx):
                x0 = L + ix * cw; v = view_value(G, vw, iy, ix)
                fill = '#2a2a2a' if v is None else colour(v, lo, hi, signed)
                cv.create_rectangle(x0, y0, x0 + cw, y0 + ch, fill=fill, outline='#1e1e1e')
                if v is not None:
                    txt = f'{v:+.0f}%' if vw == 'diff' else f'{v:.0f}' if vw != 'w' else f'{v:.0f}'
                    cv.create_text(x0 + cw / 2, y0 + ch / 2, text=txt, fill='#ffffff', font=('Segoe UI', 8))
        for ix in range(nx):
            cv.create_text(L + ix * cw + cw / 2, H_ - B + 12, text=f'{G["xbp"][ix]:g}', fill='#aaaaaa')
        cv.create_text(4, T, text=ych.get(), fill='#aaaaaa', anchor='nw')
        cv.create_text(W_ - R, H_ - 4, text='RPM', fill='#aaaaaa', anchor='se')

    def copy():
        if not st['G']: return
        w.clipboard_clear(); w.clipboard_append(table_text(st['G'], view.get()))
        info.config(text=info.cget('text').split('  Copied')[0] + '  Copied the shown view (tab-separated, highest load first).')

    def export():
        if not st['G']: return
        p = filedialog.asksaveasfilename(parent=w, title='Save the torque map', defaultextension='.csv', filetypes=[('CSV', '*.csv')],
                                         initialfile='torque map.csv')
        if p: write_csv(p, st['G'], ych.get())

    btns = ttk.Frame(bar); btns.pack(side='right')
    ttk.Button(btns, text='Calculate', style='Accent.TButton', command=run).pack(side='left')
    ttk.Button(btns, text='Copy view', command=copy).pack(side='left', padx=4)
    ttk.Button(btns, text='Save CSV...', command=export).pack(side='left')
    cv.bind('<Configure>', draw)
    w.after(50, run)


def attach(app):
    from tkinter import ttk
    dash = getattr(app, 'logger', None)
    if dash is None: return
    btn = None
    def walk(wd):
        nonlocal btn
        for ch in wd.winfo_children():
            if isinstance(ch, ttk.Button) and str(ch.cget('text')).startswith('Virtual dyno'): btn = ch; return
            walk(ch)
    walk(app.t1.winfo_toplevel())
    if btn is None: return
    ttk.Button(btn.master, text='Torque map...', command=lambda: open_window(app, dash.rows)).pack(side='left', padx=(4, 0), after=btn)


if __name__ == '__main__':
    print(selftest())
