"""Virtual dyno from a datalog (nothing here talks to the car).

From a full-throttle pull in one gear it works out the torque the engine is making from how fast the car accelerates,
rpm by rpm. A log with the ECU's own torque value ("ECU torque Nm") gets both next to each other.

  road force    F = m_eff * a + Crr * m * g + 0.5 * rho * CdA * v^2         (flat road, no wind)
  m_eff         m * (1 + rot_a + rot_b * (gear * final drive)^2)            (wheels, gearbox and engine inertia)
  wheel torque  F * r                                                       (r = driven tyre's rolling radius)
  engine torque wheel torque / (gear * final drive * driveline efficiency)
  speed         front wheel speeds (not driven: no wheelspin) when logged, else from rpm through the gearing
  acceleration  slope of speed over a short window (least squares), so it copes with uneven log timing

A pull: pedal (or throttle) at or above Min Pedal, clutch up, one gear the whole way (rpm / speed matches the gearing
within 6 %), rpm rising, at least Min Duration and Min RPM Span. A log without the pedal: throttle 85 % is enough, it reads
about 90 % wide open. Gearing comes from the ROM or the defaults below (LFJ1EE 5-speed).
The rolling radius is measured from the log when front wheel speeds are there (rpm vs road speed in the pull's gear),
else taken from the tyre size.

Accuracy: the shape is good; the level depends on mass, drag and driveline efficiency, which are estimates. Do pulls
both ways on the same flat road and average: wind and slope cancel.
"""
import math, csv

G = 9.81
DEFAULT_GEARING = {'FD': 4.1, 'GR': [3.136, 1.888, 1.330, 1.000, 0.814]}
DEFAULTS = {'mass': 1230.0, 'cda': 0.63, 'crr': 0.013, 'eff': 0.87, 'rho': 1.2, 'rot_a': 0.04, 'rot_b': 0.0025,
            'tyre': '205/45R17', 'min_pedal': 90.0, 'min_dur': 1.5, 'min_span': 1200.0, 'window': 0.6, 'bin': 250.0,
            'auto_radius': True}
NAMES = {'mass': 'Mass with driver (kg)', 'cda': 'Drag area CdA (m²)', 'crr': 'Rolling resistance', 'eff': 'Driveline efficiency',
         'rho': 'Air density (kg/m³)', 'rot_a': 'Rotating mass a', 'rot_b': 'Rotating mass b', 'tyre': 'Tyre size',
         'min_pedal': 'Min pedal %', 'min_dur': 'Min duration (s)', 'min_span': 'Min rpm span', 'window': 'Smoothing window (s)',
         'bin': 'RPM bin', 'auto_radius': 'Radius from log'}
RPM, SPEED, PEDAL, THR, CLUTCH = 'RPM', 'Speed km/h', 'Pedal %', 'Throttle %', 'Clutch'
FRONTS = ('Front left km/h', 'Front right km/h')
ECU_TQ = 'ECU torque Nm'


def gearing_from_rom(rom):
    """the file's own final drive and gear ratios (5 or 6 speeds), or None"""
    try:
        gb = __import__('core').AD.gearbox(rom)
        return {'FD': round(gb['final'], 4), 'GR': [round(g, 4) for g in gb['ratios']]} if gb['manual'] else None
    except Exception:
        return None


def tyre_radius(size):
    """'205/45R17' -> rolling radius m (unloaded * 0.97)"""
    import re
    m = re.match(r'\s*(\d{3})\s*/\s*(\d{2})\s*Z?R\s*(\d{2})', str(size).upper())
    if not m: raise ValueError(f'tyre size "{size}" - use e.g. 205/45R17')
    w, ar, rim = int(m.group(1)), int(m.group(2)), int(m.group(3))
    return (rim * 25.4 / 2 + w * ar / 100) / 1000 * 0.97


def _num(v):
    try:
        x = float(v); return x if x == x else None
    except (TypeError, ValueError):
        return None


def _speed(row):
    f = [_num(row.get(k)) for k in FRONTS]
    if all(x is not None for x in f): return sum(f) / 2, True
    return _num(row.get(SPEED)), False


def _pedal(row):
    p = _num(row.get(PEDAL))
    return p if p is not None else _num(row.get(THR))


def find_pulls(rows, cfg, gear_k):
    """rows [(t, {channel: value})] -> list of (gear, [indices]); gear_k[g] = rpm per km/h in gear g (1-based list)"""
    pulls, cur = [], None
    def close():
        if cur and len(cur[1]) >= 4:
            t0, t1 = rows[cur[1][0]][0], rows[cur[1][-1]][0]
            r0, r1 = _num(rows[cur[1][0]][1].get(RPM)), _num(rows[cur[1][-1]][1].get(RPM))
            if t1 - t0 >= cfg['min_dur'] and r1 is not None and r0 is not None and r1 - r0 >= cfg['min_span']:
                pulls.append(cur)
    for i, (t, row) in enumerate(rows):
        rpm, (v, _), ped = _num(row.get(RPM)), _speed(row), _pedal(row)
        cl = _num(row.get(CLUTCH))
        g, full = None, cfg['min_pedal'] if _num(row.get(PEDAL)) is not None else min(cfg['min_pedal'], 85.0)
        if rpm and v and v > 3 and ped is not None and ped >= full and not (cl and cl > 0):
            k = rpm / v
            best = min(range(len(gear_k)), key=lambda j: abs(k / gear_k[j] - 1))
            if abs(k / gear_k[best] - 1) < 0.06: g = best + 1
        if g is not None and cur and cur[0] == g and rpm >= _num(rows[cur[1][-1]][1].get(RPM)) - 150:
            cur[1].append(i)
        else:
            close(); cur = (g, [i]) if g is not None else None
    close()
    return pulls


def analyse(rows, cfg=None, gearing=None):
    """-> {'pulls': [ {gear, radius, samples: [(t, rpm, kmh, accel, measured_nm, ecu_nm)], bins: [...]} ], 'bins': all
    pulls together, 'radius_src'}. bins: (rpm, measured mean, ecu mean or None, n, power kW)"""
    cfg = dict(DEFAULTS, **(cfg or {})); gearing = gearing or DEFAULT_GEARING
    fd, grs = gearing['FD'], gearing['GR']
    r_tyre = tyre_radius(cfg['tyre'])
    k_of = lambda r: [g * fd * 1000 / 3600 / (2 * math.pi * r) * 60 for g in grs]     # rpm per km/h
    rows = [(t, row) for t, row in rows if _num(row.get(RPM)) is not None]
    pulls = find_pulls(rows, cfg, k_of(r_tyre))
    out, allbins = [], {}
    for gear, idx in pulls:
        G_all = grs[gear - 1] * fd
        pts = [(rows[i][0], _num(rows[i][1].get(RPM)), *_speed(rows[i][1]), _num(rows[i][1].get(ECU_TQ))) for i in idx]
        radius, rsrc = r_tyre, 'tyre size'
        if cfg['auto_radius'] and all(p[3] for p in pts):           # front wheel speeds: measure the driven radius
            ks = sorted(p[1] / p[2] for p in pts if p[2] > 5)
            if ks:
                kmed = ks[len(ks) // 2]; radius = G_all * 1000 / 3600 * 60 / (2 * math.pi * kmed); rsrc = 'measured'
        m, me = cfg['mass'], cfg['mass'] * (1 + cfg['rot_a'] + cfg['rot_b'] * G_all ** 2)
        if not all(p[3] for p in pts):                              # no front wheels: road speed from rpm (fine resolution)
            pts = [(t, rpm, rpm / (G_all * 1000 / 3600 * 60 / (2 * math.pi * radius)), False, e) for t, rpm, _, _, e in pts]
        samples = []
        W = cfg['window'] / 2
        for j, (t, rpm, kmh, _, ecu) in enumerate(pts):
            win = [(tt, vv / 3.6) for tt, _, vv, _, _ in pts if abs(tt - t) <= W]
            if len(win) < 4: continue
            mt = sum(x for x, _ in win) / len(win); mv = sum(y for _, y in win) / len(win)
            sxx = sum((x - mt) ** 2 for x, _ in win)
            if sxx <= 0: continue
            a = sum((x - mt) * (y - mv) for x, y in win) / sxx
            vms = kmh / 3.6
            F = me * a + cfg['crr'] * m * G + 0.5 * cfg['rho'] * cfg['cda'] * vms ** 2
            te = F * radius / (G_all * cfg['eff'])
            samples.append((t, rpm, kmh, a, te, ecu))
        bins = _bin(samples, cfg['bin'])
        for b in bins: allbins.setdefault(b[0], []).append(b)
        out.append({'gear': gear, 'radius': radius, 'radius_src': rsrc, 'samples': samples, 'bins': bins,
                    't0': pts[0][0], 't1': pts[-1][0]})
    merged = []
    for rpm in sorted(allbins):
        bs = allbins[rpm]; n = sum(b[3] for b in bs)
        meas = sum(b[1] * b[3] for b in bs) / n
        ecus = [(b[2], b[3]) for b in bs if b[2] is not None]
        ecu = sum(x * k for x, k in ecus) / sum(k for _, k in ecus) if ecus else None
        merged.append((rpm, meas, ecu, n, meas * rpm * 2 * math.pi / 60 / 1000))
    return {'pulls': out, 'bins': merged}


def _bin(samples, step):
    d = {}
    for t, rpm, kmh, a, te, ecu in samples:
        d.setdefault(round(rpm / step) * step, []).append((te, ecu))
    out = []
    for rpm in sorted(d):
        xs = d[rpm]; meas = sum(x for x, _ in xs) / len(xs)
        e = [y for _, y in xs if y is not None]
        out.append((rpm, meas, sum(e) / len(e) if e else None, len(xs), meas * rpm * 2 * math.pi / 60 / 1000))
    return out


def summary(res):
    """one line per pull and the overall match with the ECU's torque"""
    lines = []
    for k, p in enumerate(res['pulls'], 1):
        b = p['bins']
        if not b: lines.append(f'Pull {k}: gear {p["gear"]}, {p["t1"] - p["t0"]:.1f} s: too few samples a second for the smoothing window (log fewer channels, or make the window longer).'); continue
        pk = max(b, key=lambda x: x[1])
        diffs = [(x[1] - x[2]) / x[2] * 100 for x in b if x[2]]
        lines.append(f'Pull {k}: gear {p["gear"]}, {p["t1"] - p["t0"]:.1f} s, {b[0][0]:.0f}-{b[-1][0]:.0f} rpm, radius '
                     f'{p["radius"] * 1000:.0f} mm ({p["radius_src"]}), peak {pk[1]:.0f} Nm at {pk[0]:.0f}'
                     + (f', measured vs ECU {sum(diffs) / len(diffs):+.1f}% on average' if diffs else ''))
    if not res['pulls']:
        lines.append('No pull found: a full-throttle run in one gear, clutch up, at least the minimum duration and rpm span.')
    return lines


def write_csv(path, res):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['rpm', 'measured_nm', 'ecu_nm', 'difference_pct', 'samples', 'power_kw', 'power_hp'])
        for rpm, meas, ecu, n, kw in res['bins']:
            w.writerow([f'{rpm:.0f}', f'{meas:.1f}', '' if ecu is None else f'{ecu:.1f}',
                        '' if not ecu else f'{(meas - ecu) / ecu * 100:+.1f}', n, f'{kw:.1f}', f'{kw / 0.7457:.1f}'])
        w.writerow([])
        w.writerow(['pull', 'gear', 'time_s', 'rpm', 'kmh', 'accel_ms2', 'measured_nm', 'ecu_nm'])
        for k, p in enumerate(res['pulls'], 1):
            for t, rpm, kmh, a, te, ecu in p['samples']:
                w.writerow([k, p['gear'], f'{t:.3f}', f'{rpm:.0f}', f'{kmh:.2f}', f'{a:.3f}', f'{te:.1f}', '' if ecu is None else f'{ecu:.1f}'])


# ---------------------------------------------------------------- self-test: simulated pulls from a known torque curve
def simulate(curve, gear=3, cfg=None, gearing=None, hz=8.0, fronts=True, ecu_bias=1.0, start_rpm=2000.0, end_rpm=6800.0,
             noise=True, seed=1):
    """forward model: integrate the car from start_rpm to end_rpm at full throttle with engine torque curve(rpm);
    log at hz with the logger's resolution (rpm 0.25, wheels 0.01 km/h, speed 1 km/h) and timing jitter"""
    import random
    rnd = random.Random(seed)
    cfg = dict(DEFAULTS, **(cfg or {})); gearing = gearing or DEFAULT_GEARING
    r = tyre_radius(cfg['tyre']); Gt = gearing['GR'][gear - 1] * gearing['FD']
    m = cfg['mass']; me = m * (1 + cfg['rot_a'] + cfg['rot_b'] * Gt ** 2)
    v = start_rpm / 60 * 2 * math.pi * r / Gt; t, dt = 0.0, 0.001; rows = []; nxt = 0.0
    for _ in range(int(2 / dt)):                                     # cruise before the pull, pedal light
        if t >= nxt:
            rows.append((t, v, 20.0)); nxt += 1 / hz + (rnd.uniform(-0.03, 0.03) if noise else 0)
        t += dt
    while True:
        rpm = v * Gt / (2 * math.pi * r) * 60
        if rpm >= end_rpm: break
        F = curve(rpm) * Gt * cfg['eff'] / r - cfg['crr'] * m * G - 0.5 * cfg['rho'] * cfg['cda'] * v ** 2
        v += F / me * dt
        if t >= nxt:
            rows.append((t, v, 100.0)); nxt += 1 / hz + (rnd.uniform(-0.03, 0.03) if noise else 0)
        t += dt
    out = []
    for tt, vv, ped in rows:
        rpm = vv * Gt / (2 * math.pi * r) * 60; kmh = vv * 3.6
        row = {RPM: round(rpm * 4) / 4, SPEED: round(kmh), PEDAL: ped, CLUTCH: 0, ECU_TQ: round(curve(rpm) * ecu_bias, 1)}
        if fronts:
            for k in FRONTS: row[k] = round(kmh + (rnd.uniform(-0.02, 0.02) if noise else 0), 2)
        out.append((tt, row))
    return out


def selftest():
    fails = []
    def check(name, cond, info=''):
        if not cond: fails.append(f'FAIL  {name} {info}')
    curve = lambda rpm: 140 + 48 * math.sin(min(1.0, (rpm - 1000) / 5000) * math.pi * 0.85)   # ~140 -> 188 -> ~170 Nm
    for gear in (2, 3, 4):
        for fronts in (True, False):
            rows = simulate(curve, gear=gear, fronts=fronts)
            res = analyse(rows)
            ok = len(res['pulls']) == 1 and res['pulls'][0]['gear'] == gear
            check(f'gear {gear}, fronts {fronts}: one pull found in the right gear', ok, f'{[(p["gear"]) for p in res["pulls"]]}')
            if not ok: continue
            errs = [abs(b[1] - curve(b[0])) / curve(b[0]) for b in res['bins'] if 2600 <= b[0] <= 6400]
            check(f'gear {gear}, fronts {fronts}: measured within 3% of the true curve (2600-6400 rpm)',
                  errs and max(errs) < 0.03, f'max error {max(errs) * 100 if errs else -1:.1f}%')
            e = [b for b in res['bins'] if b[2] is not None]
            check(f'gear {gear}: ECU torque carried into the bins', len(e) == len(res['bins']))
    res = analyse(simulate(curve, gear=3, ecu_bias=0.9))
    d = [(b[1] - b[2]) / b[2] for b in res['bins'] if b[2] and 2600 <= b[0] <= 6400]
    check('an ECU reading 10% low shows up as measured about +11% above it', d and abs(sum(d) / len(d) - 0.111) < 0.03,
          f'{sum(d) / len(d) * 100 if d else 0:.1f}%')
    rows = simulate(curve, gear=3)
    for t, row in rows: row[PEDAL] = 50.0
    check('part throttle: no pull', not analyse(rows)['pulls'])
    rows = simulate(curve, gear=3)
    for t, row in rows[len(rows) // 2:]: row[CLUTCH] = 1
    res = analyse(rows); check('clutch pressed halfway: only the part before counts (or none)',
                               all(p['t1'] <= rows[len(rows) // 2][0] for p in res['pulls']))
    res = analyse(simulate(curve, gear=3, cfg={'mass': 1230.0}), cfg={'mass': 1230.0 * 1.1})
    k = [b[1] / curve(b[0]) for b in res['bins'] if 2600 <= b[0] <= 6400]
    check('10% more mass entered: about 10% more torque (the level follows the inputs)', k and 1.07 < sum(k) / len(k) < 1.11,
          f'{sum(k) / len(k):.3f}')
    a = analyse(simulate(curve, gear=3, fronts=True))
    check('rolling radius measured from the front wheels', a['pulls'] and a['pulls'][0]['radius_src'] == 'measured'
          and abs(a['pulls'][0]['radius'] - tyre_radius(DEFAULTS['tyre'])) < 0.002)
    return ('ALL PASS' if not fails else 'SOME FAILED'), fails


# ---------------------------------------------------------------- window
def open_window(app, rows):
    import tkinter as tk
    from tkinter import ttk, messagebox, filedialog
    core = __import__('core')
    if not rows:
        messagebox.showinfo('NC Patcher', 'Record or open a datalog first (Log tab), with a full-throttle pull in one gear.\n\n'
                            'Log RPM, Pedal %, Clutch and, if you can, the front wheel speeds and ECU torque Nm.'); return
    s = core.settings(); cfg = dict(DEFAULTS, **{k: v for k, v in (s.get('vdyno') or {}).items() if k in DEFAULTS})
    gearing = None
    try:
        gearing = gearing_from_rom(app.rom) if getattr(app, 'rom', None) else None
    except Exception:
        gearing = None
    gsrc = 'from the open ROM' if gearing else 'LFJ1EE 5-speed defaults'
    gearing = gearing or DEFAULT_GEARING
    w = tk.Toplevel(app); w.title('Virtual dyno'); w.geometry('1000x860')
    top = ttk.Frame(w); top.pack(fill='x', padx=8, pady=6)
    vars_ = {}
    keys = ('mass', 'cda', 'crr', 'eff', 'tyre', 'rho', 'rot_a', 'rot_b', 'min_pedal', 'min_dur', 'min_span', 'window', 'bin')
    for k, key in enumerate(keys):
        ttk.Label(top, text=NAMES[key]).grid(row=k // 5 * 2, column=k % 5, sticky='w', padx=4)
        vars_[key] = tk.StringVar(value=str(cfg[key])); ttk.Entry(top, textvariable=vars_[key], width=12).grid(row=k // 5 * 2 + 1, column=k % 5, sticky='w', padx=4)
    autor = tk.BooleanVar(value=cfg['auto_radius'])
    ttk.Checkbutton(top, text='Rolling radius from the front wheel speeds when logged', variable=autor).grid(row=6, column=0, columnspan=3, sticky='w', padx=4, pady=(4, 0))
    ttk.Label(top, text=f'Gearing {gsrc}: final drive {gearing["FD"]:g}, gears ' + ', '.join(f'{g:g}' for g in gearing['GR']),
              style='Hint.TLabel').grid(row=7, column=0, columnspan=5, sticky='w', padx=4)
    bar = ttk.Frame(w); bar.pack(fill='x', padx=8)
    info = ttk.Label(w, text='', justify='left', style='Hint.TLabel'); info.pack(fill='x', padx=8, pady=(4, 0))
    tv = ttk.Treeview(w, columns=('rpm', 'meas', 'ecu', 'diff', 'kw', 'n'), show='headings', height=8)
    for c, h in zip(tv['columns'], ('RPM', 'Measured Nm', 'ECU Nm', 'Difference', 'Power kW (hp)', 'Samples')):
        tv.heading(c, text=h); tv.column(c, width=110, anchor='e')
    tv.pack(side='bottom', fill='x', padx=8, pady=(0, 8))
    cv = tk.Canvas(w, background='#1e1e1e', highlightthickness=0); cv.pack(fill='both', expand=True, padx=8, pady=6)
    state = {'res': None}

    def run():
        try:
            c = {k: (v.get().strip() if k == 'tyre' else float(v.get())) for k, v in vars_.items()}
            c['auto_radius'] = autor.get(); tyre_radius(c['tyre'])
            low = next((NAMES[k] for k in ('mass', 'eff', 'window', 'bin') if not c[k] > 0), None)
            if low: raise ValueError(f'{low} must be more than 0')
        except ValueError as e:
            messagebox.showerror('NC Patcher', f'Virtual dyno: {e}' if 'tyre' in str(e) or 'more than' in str(e) else 'Virtual dyno: the settings must be numbers', parent=w); return
        s2 = core.settings(); s2['vdyno'] = c; core.save_settings(s2)
        res = analyse(rows, c, gearing); state['res'] = res
        info.config(text='\n'.join(summary(res)))
        tv.delete(*tv.get_children())
        for rpm, meas, ecu, n, kw in res['bins']:
            tv.insert('', 'end', values=(f'{rpm:.0f}', f'{meas:.1f}', '' if ecu is None else f'{ecu:.1f}',
                                         '' if not ecu else f'{(meas - ecu) / ecu * 100:+.1f}%', f'{kw:.1f} ({kw / 0.7457:.0f})', n))
        draw()

    def draw(_e=None):
        cv.delete('all'); res = state['res']
        if not res or not res['bins']: return
        W_, H_ = cv.winfo_width(), cv.winfo_height(); L, R, T, B = 60, 20, 20, 40
        pts = [p for pl in res['pulls'] for p in pl['samples']]
        rmin = min(p[1] for p in pts); rmax = max(p[1] for p in pts)
        vals = [p[4] for p in pts] + [p[5] for p in pts if p[5] is not None]
        lo = min(0.0, min(vals)); hi = max(vals) * 1.1
        X = lambda r: L + (r - rmin) / max(1, rmax - rmin) * (W_ - L - R)
        Y = lambda v: H_ - B - (v - lo) / max(1e-6, hi - lo) * (H_ - T - B)
        step = 50 if hi - lo > 300 else 25
        for v in range(int(lo // step * step), int(hi) + 1, step):
            cv.create_line(L, Y(v), W_ - R, Y(v), fill='#333333'); cv.create_text(L - 6, Y(v), text=f'{v}', fill='#aaaaaa', anchor='e')
        for r in range(int(rmin // 500 * 500 + 500), int(rmax) + 1, 500):
            cv.create_line(X(r), T, X(r), H_ - B, fill='#333333'); cv.create_text(X(r), H_ - B + 14, text=f'{r}', fill='#aaaaaa')
        cv.create_text(L, 8, text='Nm', fill='#aaaaaa', anchor='w'); cv.create_text(W_ - R, H_ - 10, text='rpm', fill='#aaaaaa', anchor='e')
        cols = ('#4fc3f7', '#81c784', '#ffb74d', '#ba68c8', '#e57373')
        for k, p in enumerate(res['pulls']):
            for x in p['samples']: cv.create_oval(X(x[1]) - 1.5, Y(x[4]) - 1.5, X(x[1]) + 1.5, Y(x[4]) + 1.5, outline='', fill=cols[k % 5])
        b = res['bins']
        cv.create_line(*[c for x in b for c in (X(x[0]), Y(x[1]))], fill='#ffffff', width=2) if len(b) > 1 else None
        e = [x for x in b if x[2] is not None]
        if len(e) > 1: cv.create_line(*[c for x in e for c in (X(x[0]), Y(x[2]))], fill='#ff5252', width=2, dash=(6, 3))
        cv.create_text(W_ - R, H_ - B - 22, text='— measured (dots: each pull)', fill='#ffffff', anchor='se')
        cv.create_text(W_ - R, H_ - B - 6, text='- - ECU torque (E9)', fill='#ff5252', anchor='se')

    def export():
        if not state['res']: return
        p = filedialog.asksaveasfilename(parent=w, title='Save the dyno result', defaultextension='.csv', filetypes=[('CSV', '*.csv')],
                                         initialfile='virtual dyno.csv')
        if p: write_csv(p, state['res'])

    ttk.Button(bar, text='Calculate', style='Accent.TButton', command=run).pack(side='left')
    ttk.Button(bar, text='Save CSV...', command=export).pack(side='left', padx=6)
    ttk.Label(bar, text='Flat road, no wind, pulls both ways. Mass, drag and efficiency set the level.',
              style='Hint.TLabel').pack(side='left', padx=8)
    cv.bind('<Configure>', draw)
    w.after(50, run)


def attach(app):
    """a 'Virtual dyno...' button on the Log tab's bar, next to Open log..."""
    from tkinter import ttk
    dash = getattr(app, 'logger', None)
    if dash is None: return
    btn = None
    def walk(wd):
        nonlocal btn
        for ch in wd.winfo_children():
            if isinstance(ch, ttk.Button) and str(ch.cget('text')).startswith('Open log'): btn = ch; return
            walk(ch)
    walk(app.t1.winfo_toplevel())
    if btn is None: return
    ttk.Button(btn.master, text='Virtual dyno...', command=lambda: open_window(app, dash.rows)).pack(side='left', padx=(4, 0), after=btn)


if __name__ == '__main__':
    print(selftest())
