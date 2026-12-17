"""Datalog helpers (the tab itself is dashboard.py): reading the OBD live data patch's PIDs (probe, batched reads,
decoding), and the OpenPort 2.0 SD-card logcfg.txt dialog. Read-only, OBD-II mode $01 only (works with the engine
running): the standard PIDs, plus the wheel speeds and patch states when the ECU has the OBD live data patch
(scripts/build_obdpid.py)."""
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


def obd_channels(obd):
    """standard OBD-II mode $01 channels this ECU supports (any NC ECU)"""
    import ecu as ECU
    return [(ECU.OBD_PIDS[p][0], p, 'obd') for p in obd.supported()]


class NoAnswer(Exception):
    """the ECU (or the adapter's link to it) did not answer, after asking again"""
    link = True


def steady(read, get_pt, alive, lock, say, reopen_after=5.0):
    """one sample, however long the link takes: a WiFi adapter can go quiet for seconds, and that must not end a log.
    Asks again until it works, opens the link again when it stays dead (adapters that can: pt.again) -> the row, or None
    when alive() says stop. Errors that are not the link's are raised."""
    t0 = None; opened = 0.0
    while alive():
        try:
            with lock: row = read()
            if t0 is not None: say('', f'the ECU answers again after {time.monotonic() - t0:.1f} s; the log carried on')
            return row
        except Exception as e:
            if not (getattr(e, 'link', False) or isinstance(e, OSError)): raise
            now = time.monotonic()
            if t0 is None: t0 = opened = now; say('no answer, trying again', f'no answer from the ECU ({e}); still logging, trying again')
            pt = get_pt()
            if getattr(pt, 'again', None) and (now - opened > reopen_after or (isinstance(e, OSError) and now - opened > 1.0)):
                say('opening the link again', None)
                try:
                    with lock:
                        if alive() and get_pt() is pt: pt.reopen()
                    say('', 'the link to the adapter was opened again')
                except Exception as e2:
                    say('link lost, trying again', f'could not open the link again ({e2})')
                opened = time.monotonic()
            time.sleep(0.1)
    return None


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
        for _ in range(3):
            r = pt.request(bytes([0x01] + list(pids[i:i + 6])))
            if r: break
        else:
            raise NoAnswer('OBD live data: no reply')
        if r[0] == 0x41: out.update(_parse_patch(r))            # a refusal leaves these values empty in this sample
    return out


FLAGS |= core.MAZDA_FLAGS


# ---- Mazda's own values (mode $22): any NC ECU, engine running, no patch
def _parse22(r, want):
    """a mode $22 reply ('62' then DID + data, repeated) -> {did: data}; stops at anything unexpected"""
    out, j = {}, 1
    while j + 2 <= len(r):
        d = (r[j] << 8) | r[j + 1]; n = core.MAZDA_LEN.get(d)
        if d not in want or n is None or j + 2 + n > len(r): break
        out[d] = bytes(r[j + 2:j + 2 + n]); j += 2 + n
    return out


def probe_mazda(pt, dids):
    """which of these DIDs this ECU answers, and how many it takes in one request (1 if it only takes one at a time)"""
    have = set()
    for d in sorted(set(dids)):
        r = pt.request(bytes([0x22, d >> 8, d & 0xFF]))
        if r and r[0] == 0x62 and d in _parse22(r, {d}): have.add(d)
    batch = 1
    if len(have) >= 2:
        two = sorted(have)[:2]
        r = pt.request(bytes([0x22] + [b for d in two for b in (d >> 8, d & 0xFF)]))
        if r and r[0] == 0x62 and set(_parse22(r, set(two))) == set(two): batch = 4
    return have, batch


def read_mazda(pt, dids, batch=1):
    """-> {did: data bytes} for the DIDs that answered (a DID the ECU refuses is just missing)"""
    out, dids = {}, sorted(set(dids))
    for i in range(0, len(dids), batch):
        chunk = dids[i:i + batch]
        for _ in range(3):
            r = pt.request(bytes([0x22] + [b for d in chunk for b in (d >> 8, d & 0xFF)]))
            if r: break
        else:
            raise NoAnswer('Mazda values: no reply')
        if r and r[0] == 0x62: out.update(_parse22(r, set(chunk)))
    return out


def mazda_row(data, names):
    """{did: bytes} -> {channel name: value} for the Mazda channels asked for"""
    row = {}
    for d, name, n, dec, *_ in core.MAZDA_LOG:
        if name in names:
            b = data.get(d); row[name] = core.decode_mazda(dec, b) if b and len(b) == n else ''
    return row


# ---- the misfire monitor's counts (standard mode $06): any OBD-II ECU on CAN that supports them
def probe_mode06(pt):
    """-> the set of mode $06 MIDs this ECU says it supports (empty if it doesn't answer mode $06)"""
    have, base = set(), 0
    while base <= 0xE0:
        mids, more = core.mode06_supported(pt.request(bytes([0x06, base])), base)
        have |= mids
        if not more: break
        base += 0x20
    return have


def read_mode06(pt, mids):
    """-> {(mid, tid): count} for these MIDs (one request each; a MID that doesn't answer is just missing)"""
    out = {}
    for m in sorted(set(mids)):
        out.update({k: v for k, v in core.parse_mode06(pt.request(bytes([0x06, m]))).items() if k[0] == m})
    return out


def mode06_row(data, names):
    """{(mid, tid): count} -> {channel name: count} for the misfire channels asked for"""
    return {name: data.get((mid, tid), '') for mid, tid, name in core.MODE06_LOG if name in names}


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


class LogcfgDialog(tk.Toplevel):
    """tick which OBD-II values to log -> logcfg.txt for the OpenPort's microSD card. Works without the car connected;
    when connected, only the PIDs the ECU reports as supported (and the OBD live data PIDs if it answers them) are offered."""

    def __init__(self, app, px):
        super().__init__(app); self.app, self.px = app, px
        self.title('OpenPort SD-card logging - choose what to log'); self.transient(app); self.configure(bg=app.cget('bg'))
        self.sup = self.mz = None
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
            try:
                with app.lock: self.mz = probe_mazda(app.pt, [d for d, *_ in core.MAZDA_LOG])[0]
            except Exception:
                self.mz = None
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
                              'ones are ticked. ') + pnote + "Mazda's own values (knock retard, cam timing, ...) need no patch. "
                              'Fewer channels give more samples per second.')
        for w in self.body.winfo_children(): w.destroy()
        self.vars = []; frames = {}; rows = {}
        for c in self.cat:
            if c['group'] not in frames or rows[c['group']] >= 18:   # a long group carries on in the next column
                col = ttk.Frame(self.body); col.pack(side='left', fill='both', expand=True, anchor='n', padx=(0, px(10)))
                more = c['group'] in frames
                frames[c['group']] = ttk.LabelFrame(col, text=c['group'] + (' (more)' if more else '')); rows[c['group']] = 0
                frames[c['group']].pack(fill='x', pady=px(4), anchor='n')
            rows[c['group']] += 1
            if c['patch']:
                if self.pmask is not None:                     # this patch (and its patch version) is known to answer it
                    usable = (not c['need'] or bool(self.pmask & c['need'])) and (self.pv2 or not c['v2'])
                else: usable = not self.pknown                 # known to be missing -> greyed out
                dflt = bool(c['default'] and usable and self.pmask is not None)
            elif c.get('mazda'):                               # Mazda's own values: every NC ECU answers them
                usable = self.mz is None or c['id'] in self.mz
                dflt = bool(c['default'] and usable)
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
