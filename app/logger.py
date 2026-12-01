"""Datalog tab: through the J2534 connection made in tab 1 (any J2534 interface: Tactrix OpenPort 2.0, OBDX, ...).
Read-only, OBD-II mode $01 only (works with the engine running): the standard PIDs, plus the wheel speeds and patch
states when the ECU has the OBD live data patch (scripts/build_obdpid.py). Live values, a scrolling graph, a CSV log."""
import csv, os, struct, threading, time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import core


def channels(A):
    """(name, address, kind) for this calibration; kinds: f32, u8 (1 = on), wheel (4 x u16 km/h*100+10000), magic5A"""
    ch = [('RPM', A['rpm'], 'f32'), ('Speed km/h', A['speed'], 'f32'), ('Pedal %', A.get('igncut_pedal') or A['pedal_in'], 'f32'),
          ('Throttle request %', A['pedal_out'], 'f32')]
    if A.get('ect'): ch.append(('Coolant C', A['ect'], 'f32'))
    ch += [('Clutch', A['clutch'], 'u8'), ('Brake', A['brake'], 'u8')]
    if A.get('wheel_speeds'): ch.append(('Wheels', A['wheel_speeds'], 'wheel'))
    ch += [('Rev-match / anti-stall acting', 0xFFFFAC12, 'u8'), ('TC level %', 0xFFFFAC49, 'pct255'), ('TC dropping spark', 0xFFFFAC4B, 'u8'), ('Overrun burst', 0xFFFFACD5, 'magic5A')]
    return ch


WHEELS = ('Front left km/h', 'Front right km/h', 'Rear left km/h', 'Rear right km/h')
GRAPH = (('RPM', 8000, '#D97757'), ('Speed km/h', 250, '#6EA8FE'), ('Pedal %', 100, '#8FD18F'), ('Throttle request %', 100, '#E5C07B'),
         ('Throttle %', 100, '#E5C07B'))


def obd_channels(obd):
    """standard OBD-II mode $01 channels this ECU supports (any NC ECU)"""
    import ecu as ECU
    return [(ECU.OBD_PIDS[p][0], p, 'obd') for p in obd.supported()]


def _parse_patch(r):
    """a mode $01 reply carrying OBD live data PIDs -> {pid: reply bytes}"""
    out, j = {}, 1
    while j < len(r) and r[j] in core.PATCH_LEN:
        n = core.PATCH_LEN[r[j]]; out[r[j]] = bytes(r[j + 1:j + 1 + n]); j += 1 + n
    return out


def probe_patch(pt):
    """the OBD live data patch on this ECU -> (installed-patches mask from PID FA, version 2 or later), or (None, False)
    without it. Version 1 (0.9.51) answers FA but not FB, and leaves FB out of the reply."""
    r = pt.request(bytes([0x01, core.OB.PID_LAST, 0xFB]))
    got = _parse_patch(r) if r and r[0] == 0x41 else {}
    return (got[core.OB.PID_LAST][0], 0xFB in got) if core.OB.PID_LAST in got else (None, False)


def patch_channels(mask, v2=True):
    """(name, pid, 'patch') for the OBD live data PIDs worth logging on this ECU: a patch that isn't installed is left out,
    and so are the PIDs its patch version doesn't answer"""
    return [(name, pid, 'patch') for pid, name, n, rpn, kind, need, d in core.PATCH_LOG
            if (not need or mask & need) and (v2 or pid not in core.PATCH_V2)]


PATCH_KIND = {pid: kind for pid, _, _, _, kind, _, _ in core.PATCH_LOG}
FLAGS = {name for _, name, _, _, kind, _, _ in core.PATCH_LOG if kind == 'flag'}
SLIP = 'Rear slip km/h'                    # worked out here: max(RL - FL, RR - FR), as traction control measures it
WHEEL_NAMES = ('Front left km/h', 'Front right km/h', 'Rear left km/h', 'Rear right km/h')


def read_patch(pt, pids):
    """the OBD live data PIDs, up to 6 per mode $01 request (the most the ECU takes) -> {pid: reply bytes}"""
    out = {}
    for i in range(0, len(pids), 6):
        r = pt.request(bytes([0x01] + list(pids[i:i + 6])))
        if not r or r[0] != 0x41: raise RuntimeError('OBD live data: no valid reply')
        out.update(_parse_patch(r))
    return out


SIZE = {'f32': 4, 'u8': 1, 'magic5A': 1, 'wheel': 8, 'pct255': 1}


def blocks(ch, chunk):
    """group the RAM channels into as few reads as possible: neighbours closer than one request are read together"""
    spans = sorted((addr, addr + SIZE[k]) for _, addr, k in ch if k in SIZE)
    out = []
    for s, e in spans:
        if out and s - out[-1][0] < chunk and e - out[-1][0] <= chunk: out[-1][1] = max(out[-1][1], e)
        else: out.append([s, e])
    return out


def read_row(ecu, ch, obd=None, blk=None):
    """one sample; with blk (from blocks()) the RAM is read in grouped requests, which is several times faster"""
    mem = {}
    if blk:
        for s, e in blk: mem[s] = ecu.read(s, e - s)
    def get(addr, n):
        for s, data in mem.items():
            if s <= addr and addr + n <= s + len(data): return data[addr - s:addr - s + n]
        return ecu.read(addr, n)
    row = {}
    pids = [addr for _, addr, kind in ch if kind == 'patch']
    pr = read_patch(obd.pt, pids) if pids else {}
    for name, addr, kind in ch:
        if kind == 'obd': row[name] = round(obd.read(addr), 3); continue
        if kind == 'patch':
            b = pr.get(addr); row[name] = core.decode_patch(PATCH_KIND[addr], b) if b and len(b) == core.PATCH_LEN[addr] else ''
            if name == WHEEL_NAMES[3] and all(isinstance(row.get(w), float) for w in WHEEL_NAMES):
                fl, fr, rl, rr = (row[w] for w in WHEEL_NAMES); row[SLIP] = round(max(rl - fl, rr - fr), 2)
            continue
        if kind == 'f32': row[name] = round(struct.unpack('>f', get(addr, 4))[0], 3)
        elif kind == 'u8': row[name] = 1 if get(addr, 1)[0] == 1 else 0
        elif kind == 'magic5A': row[name] = 1 if get(addr, 1)[0] == 0x5A else 0
        elif kind == 'pct255': row[name] = round(get(addr, 1)[0] * 100 / 255)
        elif kind == 'wheel':
            raw = get(addr, 8)
            for i, w in enumerate(WHEELS):
                v = core.AD.wheel_kmh(struct.unpack_from('>H', raw, 2 * i)[0]); row[w] = '' if v is None else round(v, 2)
    return row


class LoggerTab:
    WINDOW_S = 20.0

    def __init__(self, app, frame, px, PAD, T):
        self.app, self.px, self.T = app, px, T
        self.running = False; self.hist = []; self.f = None; self.w = None; self.n = 0; self.t0 = 0; self.path = None
        bar = ttk.Frame(frame); bar.pack(fill='x', padx=px(8), pady=px(6))
        self.btn = ttk.Button(bar, text='Start logging...', command=self.toggle, style='Accent.TButton'); self.btn.pack(side='left')
        self.view_only = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text='Watch only (no file)', variable=self.view_only).pack(side='left', padx=px(10))
        ttk.Button(bar, text='OpenPort SD-card file (logcfg.txt)...', command=self.make_logcfg).pack(side='right')
        self.stat = ttk.Label(bar, text='Connect in tab 1 first (any J2534 interface, e.g. Tactrix OpenPort 2.0).', style='Hint.TLabel')
        self.stat.pack(side='left', padx=px(10))
        self.vals = ttk.Frame(frame); self.vals.pack(fill='x', padx=px(8))
        self.lbls = {}
        self.canvas = tk.Canvas(frame, height=px(260), bg=T.SURFACE, highlightthickness=0); self.canvas.pack(fill='both', expand=True, padx=px(8), pady=px(6))
        leg = ttk.Frame(frame); leg.pack(fill='x', padx=px(8), pady=(0, px(6)))
        for name, mx, col in GRAPH:
            tk.Label(leg, text=f'■ {name} (0-{mx})', fg=col, bg=T.BG).pack(side='left', padx=(0, px(14)))
        ttk.Label(frame, text='Logs OBD-II values over the car connection (engine running is fine); it never writes to the ECU. '
                              'With the OBD live data patch (tab 2) flashed it also logs the four wheel speeds, overrun on/armed, '
                              'whether an auto-blip is allowed, the deceleration and the TC level. The CSV has one row per sample '
                              '(time in seconds, then every channel) and opens in Excel or any log viewer. The sample rate depends '
                              'on the interface (about 5-15 per second).',
                  style='Hint.TLabel', wraplength=px(880)).pack(anchor='w', padx=px(8), pady=(0, px(6)))

    def make_logcfg(self):
        """pick the channels, then write a logcfg.txt for the OpenPort 2.0's own microSD logging (no laptop)"""
        LogcfgDialog(self.app, self.px)


    def build_labels(self, names):
        for w in self.vals.winfo_children(): w.destroy()
        self.lbls = {}
        for i, n in enumerate(names):
            r, c = divmod(i, 6)
            ttk.Label(self.vals, text=n, style='Hint.TLabel').grid(row=2 * r, column=c, sticky='w', padx=self.px(6))
            self.lbls[n] = ttk.Label(self.vals, text='-', style='Big.TLabel'); self.lbls[n].grid(row=2 * r + 1, column=c, sticky='w', padx=self.px(6))

    def toggle(self):
        if self.running: self.running = False; return
        app = self.app
        if not app.pt:
            messagebox.showinfo('NC Patcher', 'Connect to the car in tab 1 first (any J2534 interface, e.g. Tactrix OpenPort 2.0).'); return
        import ecu as ECU
        self.obd = ECU.Obd(app.pt)
        # OBD-II only: RAM (memory, mode $23) reads need the engine OFF on the NC, so they can't be logged while driving.
        # Engine values come from standard PIDs; wheel speeds and the patches' states from the OBD live data patch's PIDs.
        self.blk = None
        with app.lock:
            self.ch = obd_channels(self.obd)
            mask, v2 = probe_patch(app.pt)
        if mask is not None: self.ch += patch_channels(mask, v2)
        if not self.ch: messagebox.showerror('NC Patcher', 'The ECU didn\'t list any standard OBD-II values.'); return
        app.log_to(app.log3, 'Datalog: ' + (('OBD live data patch found - logging wheel speeds and the patches\' states too.'
                                             + ('' if v2 else ' (Flashed with 0.9.51: re-patch and flash with this version for the '
                                                              'switches, throttle added, ignition-cut and the extra TC / overrun channels.)'))
                                            if mask is not None else 'no OBD live data patch on this ECU - standard OBD-II values only.'))
        cal = app.ecu_cal or 'NC'
        A = {'cal': cal}
        names = [n for n, _, k in self.ch if k != 'wheel'] + ([*WHEELS] if any(k == 'wheel' for _, _, k in self.ch) else [])
        if all(w in names for w in WHEEL_NAMES): names.append(SLIP)
        self.names = names; self.build_labels(names)
        self.path = None
        if not self.view_only.get():
            p = filedialog.asksaveasfilename(title='Save datalog as', defaultextension='.csv', filetypes=[('CSV', '*.csv')],
                                             initialfile=time.strftime(f'{A["cal"]} log %Y-%m-%d %H%M%S.csv'))
            if not p: return
            self.path = p; self.f = open(p, 'w', newline='', encoding='utf-8'); self.w = csv.writer(self.f)
            self.w.writerow(['time_s'] + names)
        self.hist = []; self.n = 0; self.t0 = time.monotonic(); self.running = True
        self.btn.config(text='Stop'); self.stat.config(text='Logging...' if self.path else 'Watching...')
        threading.Thread(target=self.loop, daemon=True).start(); self.app.after(250, self.redraw)

    def loop(self):
        err = None
        try:
            while self.running and self.app.pt:
                with self.app.lock:
                    row = read_row(self.app.ecu, self.ch, self.obd, self.blk)
                t = time.monotonic() - self.t0; self.n += 1
                if self.w: self.w.writerow([f'{t:.3f}'] + [row.get(n, '') for n in self.names])
                if self.w and self.n % 20 == 0: self.f.flush()
                self.hist.append((t, row)); self.hist = [h for h in self.hist if h[0] > t - self.WINDOW_S] if self.n % 10 == 0 else self.hist
                self.last = row
        except Exception as e:
            err = e
        self.running = False
        if self.f: self.f.close(); self.f = None; self.w = None
        self.app.ui(self.stopped, err)

    def stopped(self, err):
        self.btn.config(text='Start logging...')
        rate = self.n / max(0.1, (time.monotonic() - self.t0))
        msg = (f'Read failed: {err}. ' if err else '') + (f'Saved {self.n} samples ({rate:.1f} per second) to {os.path.basename(self.path)}.'
                                                          if self.path else f'Stopped ({rate:.1f} samples per second).')
        self.stat.config(text=msg); self.app.log_to(self.app.log3, 'Datalog: ' + msg)

    def redraw(self):
        if not self.running: return
        row = getattr(self, 'last', None)
        if row:
            for n, l in self.lbls.items():
                v = row.get(n, '')
                l.config(text=('on' if v == 1 else 'off') if n in FLAGS
                         else core.IG_MODES[v] if n == 'Ignition cut mode' and isinstance(v, int) and 0 <= v < 4
                         else (f'{v:.0f}' if isinstance(v, float) and abs(v) >= 100 else f'{v}'))
            rate = self.n / max(0.1, time.monotonic() - self.t0)
            self.stat.config(text=f'{"Logging" if self.path else "Watching"}: {self.n} samples, {rate:.1f} per second')
        c = self.canvas; c.delete('all'); W, H = c.winfo_width(), c.winfo_height()
        for k in range(1, 4): c.create_line(0, H * k / 4, W, H * k / 4, fill=self.T.BORDER)
        h = list(self.hist)
        if len(h) > 1:
            tn = h[-1][0]
            for name, mx, col in GRAPH:
                pts = []
                for t, r in h:
                    v = r.get(name)
                    if isinstance(v, (int, float)):
                        pts += [W * (1 - (tn - t) / self.WINDOW_S), H - H * max(0, min(1, v / mx))]
                if len(pts) >= 4: c.create_line(*pts, fill=col, width=2)
        self.app.after(200, self.redraw)


class LogcfgDialog(tk.Toplevel):
    """tick which OBD-II values to log -> logcfg.txt for the OpenPort's microSD card. Works without the car connected;
    when connected, only the PIDs the ECU reports as supported (and the OBD live data PIDs if it answers them) are offered."""

    def __init__(self, app, px):
        super().__init__(app); self.app, self.px = app, px
        self.title('OpenPort SD-card logging - choose what to log'); self.transient(app); self.configure(bg=app.cget('bg'))
        self.sup = None
        self.pmask, self.pknown, self.pv2 = None, False, False  # OBD live data patch: installed-patches mask, known?, version 2+?
        if app.pt:                                             # connected: only offer the OBD-II PIDs this ECU supports
            try:
                import ecu as ECU
                with app.lock: self.sup = set(ECU.Obd(app.pt).supported())
            except Exception:
                self.sup = None
            try:
                with app.lock: self.pmask, self.pv2 = probe_patch(app.pt)
                self.pknown = True
            except Exception:
                pass
        elif getattr(app, 'rom', None) and getattr(app, 'A', None):   # not connected: the file in tab 2 (if it has the patch)
            try:
                st = core.state(app.rom, app.A)
                if st['obdpid']:
                    self.pmask = (1 if st['revmatch'] else 0) | (2 if st['tc'] else 0) | (4 if st['overrun'] else 0) | (8 if st['igncut'] else 0)
                    self.pknown, self.pv2 = True, app.rom[core.OB.VER_ADDR] >= 2
            except Exception:
                pass
        self.note = ttk.Label(self, text='', wraplength=px(740), style='Hint.TLabel'); self.note.pack(anchor='w', padx=px(10), pady=(px(10), px(6)))
        self.body = ttk.Frame(self); self.body.pack(fill='both', expand=True, padx=px(10))
        bar = ttk.Frame(self); bar.pack(fill='x', padx=px(10), pady=px(10))
        ttk.Button(bar, text='Defaults', command=lambda: self.set_all('default')).pack(side='left')
        ttk.Button(bar, text='All', command=lambda: self.set_all(True)).pack(side='left', padx=px(6))
        ttk.Button(bar, text='None', command=lambda: self.set_all(False)).pack(side='left')
        self.n_lbl = ttk.Label(bar, text='', style='Hint.TLabel'); self.n_lbl.pack(side='left', padx=px(12))
        ttk.Button(bar, text='Generate logcfg.txt...', style='Accent.TButton', command=self.generate).pack(side='right')
        self.rebuild()

    def rebuild(self):
        px = self.px
        self.A = None; self.cal = self.app.ecu_cal or 'NC'; self.rf = None   # standard OBD-II only (no memory reads while driving)
        self.cat = core.log_catalog()
        if self.pmask is not None:
            pnote = ('Wheel speeds and patch states: your ECU has the OBD live data patch' +
                     (' (checked on the car). ' if self.app.pt else ' (in the file in tab 2 - flash it first). ') +
                     ('' if self.pv2 else 'It is the 0.9.51 version: re-patch and flash with this version for the switches, '
                                          'throttle added, ignition-cut and extra TC / overrun channels. '))
        elif self.pknown:
            pnote = ('Wheel speeds and patch states need the OBD live data patch (tab 2), which this ECU doesn\'t answer yet. ')
        else:
            pnote = ('Wheel speeds and patch states need the OBD live data patch (tab 2) on the car: tick them only if it is '
                     'flashed - a value the ECU doesn\'t answer can stop the logging. ')
        self.note.config(text='OBD-II values, logged by the OpenPort 2.0 from its microSD card while you drive (engine '
                              'running). ' + ('Only the standard values your ECU says it supports are offered. ' if self.sup is not None
                              else 'Not connected: a standard value your ECU doesn\'t support can stop the logging, so only the common '
                              'ones are ticked. ') + pnote + 'Fewer channels give more samples per second.')
        for w in self.body.winfo_children(): w.destroy()
        self.vars = []; frames = {}
        for c in self.cat:
            if c['group'] not in frames:
                col = ttk.Frame(self.body); col.pack(side='left', fill='both', expand=True, anchor='n', padx=(0, px(10)))
                frames[c['group']] = ttk.LabelFrame(col, text=c['group']); frames[c['group']].pack(fill='x', pady=px(4), anchor='n')
            if c['patch']:
                if self.pmask is not None:                     # this patch (and its patch version) is known to answer it
                    usable = (not c['need'] or bool(self.pmask & c['need'])) and (self.pv2 or not c['v2'])
                else: usable = not self.pknown                 # known to be missing -> greyed out
                dflt = bool(c['default'] and usable and self.pmask is not None)
            else:
                usable = self.sup is None or c['id'] in self.sup
                dflt = bool(c['default'] and usable)
            v = tk.BooleanVar(value=dflt)
            ttk.Checkbutton(frames[c['group']], text=c['name'], variable=v, state='normal' if usable else 'disabled',
                            command=self.count).pack(anchor='w', padx=px(6))
            self.vars.append((c, v, usable, dflt))
        self.count()

    def set_all(self, how):
        for c, v, ok, dflt in self.vars: v.set(bool(ok and (dflt if how == 'default' else how)))
        self.count()

    def picked(self):
        return [c for c, v, ok, dflt in self.vars if ok and v.get()]

    def count(self):
        self.n_lbl.config(text=f'{len(self.picked())} channels selected')

    def generate(self):
        picked = self.picked()
        if not picked: messagebox.showinfo('NC Patcher', 'Tick at least one channel.', parent=self); return
        p = filedialog.asksaveasfilename(parent=self, title='Save logcfg.txt (then copy it to the root of the OpenPort\'s microSD card)',
                                         initialfile='logcfg.txt', defaultextension='.txt', filetypes=[('Text', '*.txt')])
        if not p: return
        txt = core.logcfg_custom_text(self.cal, picked)
        open(p, 'w', encoding='ascii', newline='\r\n').write(txt)
        messagebox.showinfo('NC Patcher', f'Saved {p} ({len(picked)} channels).\n\nCopy it to the ROOT of the OpenPort 2.0\'s microSD '
                                          'card, named exactly logcfg.txt. With the cable plugged in and the ignition on, it logs to '
                                          'the card by itself. Not yet tried on a car: check a log appears and the values look right.',
                            parent=self)
        self.destroy()
