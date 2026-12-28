"""NC Patcher - GUI for the NC MX-5 ECU patches.

Tab 1: check my car - connect through a J2534 interface (read-only), identify the ECU and run the guided pedal check,
       which finds the clutch / brake switch (and optionally the TCS byte) RAM addresses, remembered per calibration.
Tab 2: drop your ECU file, check the addresses, choose features and settings, save a patched file, then flash it (the Flash tab of the released program, or NC Flash).
Top bar: report a problem or request a feature (to the project's Google Form, only when the user presses Submit).
"""
import os, platform, queue, sys, threading, time, traceback

if sys.stdout is None: sys.stdout = open(os.devnull, 'w')      # windowed .exe has no console
if sys.stderr is None: sys.stderr = open(os.devnull, 'w')
import tkinter as tk
from tkinter import ttk, filedialog, messagebox


def _dpi_aware():
    """draw at the display's real resolution instead of letting Windows stretch a 96-dpi picture (which looks soft)"""
    if sys.platform != 'win32': return
    import ctypes
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)          # system DPI aware (Windows 8.1+)
    except Exception:
        try: ctypes.windll.user32.SetProcessDPIAware()          # Vista / 7
        except Exception: pass
_dpi_aware()
SCALE = 1.0                                                     # display DPI / 96, set when the window is created
def px(v):
    return int(round(v * SCALE))

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import core                       # noqa: E402
import theme as T                 # noqa: E402
import ecu as ECU                 # noqa: E402
import j2534                      # noqa: E402
import editor                     # noqa: E402  tab 3: table editor
import logger                     # noqa: E402  OBD live data helpers, OpenPort logcfg.txt
import dashboard                  # noqa: E402  tab 4: datalog (channels, gauges, histograms, charts)
import elm327, obdxwin            # noqa: E402  ELM327 adapters, OBDX over WiFi / Bluetooth
import patchrm, fsplus, vdyno, lcpop, shiftctl, heatguard, cutchain, livesw, multimap          # noqa: E402  add-on features
import flames                     # noqa: E402  exhaust flames (full decat)
import tcprof, tqdemand, tqlog, tqmap, injlearn, sparkres, crankcut   # noqa: E402  TC launch profile, torque, injectors, fuel cutoff
import enginecare                 # noqa: E402  knock at high revs, full-throttle fuel trim, smart alternator
import livetune, ghostcam, fanctl  # noqa: E402  live tuning file, ghost cam, radiator fan override
import tempgauge                  # noqa: E402  dash temperature gauge scale
import updatebar                  # noqa: E402  auto-update (the public exe)
try:
    import dragdrop               # noqa: E402
except Exception:                 # non-Windows or no comctl32: browsing still works
    dragdrop = None

APP = 'NC Patcher'
VERSION = '2.4 beta'
PAD = {'padx': 8, 'pady': 4}


class DropZone(tk.Frame):
    """a box you can drop a file on, or click to browse"""
    def __init__(self, master, text, on_file, height=70):
        super().__init__(master, bd=0, bg=T.SURFACE, height=px(height), cursor='hand2', highlightthickness=1,
                         highlightbackground=T.BORDER, highlightcolor=T.BORDER)
        self.pack_propagate(False)
        self.text = text; self.on_file = on_file
        self.label = tk.Label(self, text=text, bg=T.SURFACE, fg=T.TEXT2, wraplength=px(560), justify='center')
        self.label.pack(expand=True, fill='both', padx=px(10))
        for w in (self, self.label):
            w.bind('<Button-1>', lambda e: self.browse())
        if dragdrop:
            self.after(50, lambda: (dragdrop.enable(self, self._dropped), dragdrop.enable(self.label, self._dropped)))

    def browse(self):
        p = filedialog.askopenfilename(title=self.text, filetypes=[('ECU files', '*.bin'), ('All files', '*.*')])
        if p: self.on_file(p)

    def _dropped(self, files):
        files = [f for f in files if os.path.isfile(f)]
        if files: self.on_file(files[0])

    def show(self, text, ok=True):
        self.label.config(text=text, fg=T.OK if ok else T.ERR)


def limits_text():
    """plain-words explanation of the limits on rev-match and its shift controller; the numbers come from the code that builds them"""
    RV = core.RV; d = RV.DEFAULTS; SC = __import__('shiftctl'); c = SC.DEFAULTS; hi = {k: v[1] for k, v in SC.LIMITS.items()}
    cd = lambda calls: f'{round(calls * RV.CALL_MS, -1):.0f}'
    return f"""Rev-match opens the throttle without your foot on the pedal, so every way it can act is fenced in. One controller does the upshift hold, the downshift blip and the anti-stall.

TWO KINDS OF LIMIT
- Hard limits in the ECU code. Editing a table can't get past them: a value beyond a limit is used as the limit. They stop a typo, a corrupted table or a value from another car from doing anything dangerous.
- Settings with safe defaults. You can change these here or in Edit tables, within the hard limits.

HARD LIMITS (IN THE CODE)
- Throttle it can add: {RV.CAP_PCT:.0f}% pedal.
  Leaves room for quick blips on any NC while capping what a fault, like a wrong gear table or a stuck switch, could do.
- Throttle anti-stall can add: {RV.CAP_AS:.0f}% pedal.
- Clutch hold delay: {cd(RV.CD_MIN)}-{cd(RV.CD_MAX)} ms (0 = no delay). The slider here covers the recommended {cd(RV.CD_REC_MIN)}-{cd(RV.CD_REC_MAX)} ms; Edit tables takes the full range.
  The clutch switch closes near the top of the pedal travel. Under {cd(RV.CD_REC_MIN)} ms is effectively no delay, so the throttle can open while the clutch still bites and the car jolts. Over {cd(RV.CD_REC_MAX)} ms, on a quick shift the blip could start just as the clutch comes back up (a jolt at the other end), and the revs would be late.
- Gears: it only targets gears that have a ratio in the gearing tables (1st-6th, 0 = no gear), recognised within +-{RV.GEAR_TOL * 100:.0f}% above 10 km/h. Otherwise it stays off rather than guess. It never blips from 2nd to 1st.
- Anti-stall only works once the engine has run above its RPM for half a second, never while cranking or after a stall.
- The ECU's throttle plausibility check is relaxed only while the controller is acting on the throttle, the same way the factory does it for cruise control.

ALWAYS
- Your foot always wins: the ECU uses whichever is higher, your pedal or the controller's.
- It stops at once when you let the clutch up, release the brake on a downshift, drop below Min Speed or its time runs out.
- It only adds throttle. The one exception is the flat-foot upshift option (off unless you turn it on), which shuts the throttle for {c['FTMAX']:g} s at most (up to {hi['FTMAX']:g} s if you change it).

SETTINGS AND THEIR DEFAULTS
- Time limit per clutch press: {c['TU']:g} s for a hold, {c['TD']:g} s for a blip (at most {hi['TU']:g} s). If the clutch switch sticks or you sit with the clutch down, the revs drop back to idle instead of being held.
- Most push: {c['PMU']:.0f} Nm in a hold, {c['PMD']:.0f} Nm in a blip, {c['PMR']:.0f} Nm once the revs were at the target. Keeps it from flaring over the target and catching the revs again.
- Max Output Pedal {d['MAXPCT']:.0f}% (limit {RV.CAP_PCT:.0f}).
- Max Real Pedal {d['PMAX']:.0f}%: just above foot-off, so any real throttle ends a blip. An upshift hold stays on under your own pedal up to {c['PTR']:.0f}%.
- Min Speed {d['VMIN']:.0f} km/h: so it doesn't rev the engine while you brake to a stop with the clutch in.
- Clutch Hold Delay {cd(d['CDLY'])} ms (slider {cd(RV.CD_REC_MIN)}-{cd(RV.CD_REC_MAX)}, Edit tables {cd(RV.CD_MIN)}-{cd(RV.CD_MAX)}): past the biting point on a normal press, with the revs still up before you release. Raise it if the car jolts as you press the clutch; lower it if the revs are late on quick downshifts.
- Max Target RPM {d['MAXRPM']:.0f}: stops it chasing very high revs, e.g. a downshift at too high a speed. Keep it below your rev limit.
- Anti-stall: up to {c['ASM']:.0f}% pedal (limit {RV.CAP_AS:.0f}), below {c['ASR']:.0f} rpm, up to {d['ASVMAX']:.0f} km/h. As the clutch bites it raises the revs by {c['ASU']:.0f} rpm, so the car can move without your foot on the accelerator; not with the brake on.
- Idle creep in gear: at most {c['CMAX']:.0f}% pedal, up to {c['CVMAX']:.0f} km/h, clutch up.

More detail: docs/rev-match.md, "Safety limits, and why they're set where they are"."""


class FeedbackDialog(tk.Toplevel):
    """report a problem or request a feature: sent to the project's Google Form only when the user presses Submit,
    and the window shows exactly what would be sent"""
    def __init__(self, app, kind='problem'):
        super().__init__(app)
        self.app = app
        self.title(f'{APP} - report a problem or request a feature'); self.configure(bg=T.BG); self.transient(app)
        self.geometry(f'{px(780)}x{px(720)}'); self.minsize(px(600), px(560))
        P = dict(padx=px(12))
        top = ttk.Frame(self); top.pack(fill='x', pady=(px(12), px(4)), **P)
        self.kind = tk.StringVar(value=kind)
        ttk.Radiobutton(top, text='Report a problem', value='problem', variable=self.kind, command=self.refresh).pack(side='left')
        ttk.Radiobutton(top, text='Request a feature', value='feature', variable=self.kind, command=self.refresh).pack(side='left', padx=px(16))
        f = ttk.Frame(self); f.pack(fill='x', **P)
        ttk.Label(f, text='Title').grid(row=0, column=0, sticky='w', pady=px(3))
        self.ttl = tk.StringVar(); ttk.Entry(f, textvariable=self.ttl, width=70).grid(row=0, column=1, sticky='we', padx=(px(8), 0))
        ttk.Label(f, text='Contact (optional)').grid(row=1, column=0, sticky='w', pady=px(3))
        self.contact = tk.StringVar(); ttk.Entry(f, textvariable=self.contact, width=40).grid(row=1, column=1, sticky='w', padx=(px(8), 0))
        f.columnconfigure(1, weight=1)
        ttk.Label(self, text='Only if you want a reply (e.g. a GitHub or forum username). It is sent as you type it.',
                  style='Hint.TLabel').pack(anchor='w', **P)
        self.prompt = ttk.Label(self, text='', wraplength=px(740)); self.prompt.pack(anchor='w', pady=(px(8), px(2)), **P)
        self.desc = T.text(self, height=7, wrap='word'); self.desc.pack(fill='x', **P)
        opts = ttk.Frame(self); opts.pack(fill='x', pady=px(4), **P)
        self.inc_details, self.inc_log = tk.BooleanVar(value=True), tk.BooleanVar(value=kind == 'problem')
        ttk.Checkbutton(opts, text='Include basic details (app and Windows version, calibration, which patches are ticked)',
                        variable=self.inc_details, command=self.refresh).pack(anchor='w')
        ttk.Checkbutton(opts, text="Include the app's log (file paths and names are removed)", variable=self.inc_log,
                        command=self.refresh).pack(anchor='w')
        ttk.Label(self, text='This is exactly what will be sent. It never contains ROM data or file contents. Nothing is sent '
                             'unless you press Submit.', style='Hint.TLabel', wraplength=px(740)).pack(anchor='w', pady=(px(6), px(2)), **P)
        self.preview = T.text(self, height=10, wrap='word', state='disabled'); self.preview.pack(fill='both', expand=True, **P)
        self.status = ttk.Label(self, text='', style='Hint.TLabel'); self.status.pack(anchor='w', pady=(px(6), 0), **P)
        bar = ttk.Frame(self); bar.pack(fill='x', pady=px(12), **P)
        self.btn_submit = ttk.Button(bar, text='Submit', style='Accent.TButton', command=self.submit); self.btn_submit.pack(side='left')
        ttk.Button(bar, text='Save to file...', command=self.save).pack(side='left', padx=px(8))
        ttk.Button(bar, text='Cancel', command=self.destroy).pack(side='right')
        for v in (self.ttl, self.contact): v.trace_add('write', lambda *_: self.refresh())
        self.desc.bind('<KeyRelease>', lambda e: self.refresh())
        if not core.REPORT_FORM:
            self.status.config(text='Sending is not set up in this version - you can save it to a file.')
        self.refresh()
        T.dark_title_bar(self); self.focus_set()

    def details(self):
        a = self.app
        d = {'Windows': platform.platform()}
        if a.A and a.rom:
            gb = core.AD.gearbox(a.rom)
            d['ECU file in tab 2'] = f'calibration {a.A["cal"]}' + (f', {gb["name"]}' if gb else '') + \
                                     ('' if a.A.get('verified_on_car') else ' (built-in port)')
            d['Patches ticked'] = ', '.join(n for n, v in (('ignition cut', a.ig_on), ('rev-match', a.rv_on), ('overrun', a.ov_on),
                                                           ('rotational idle', a.ri_on), ('traction control', a.tc_on),
                                                           ('OBD live data', a.ob_on))
                                            if v.get()) or 'none'
        elif a.rom:
            d['ECU file in tab 2'] = 'loaded, but not a calibration NC Patcher knows'
        else:
            d['ECU file in tab 2'] = 'none loaded'
        d['Car check'] = f'connected, ECU calibration {a.ecu_cal}' if a.ecu else 'not connected'
        return d

    def compose(self):
        a = self.app
        log = (a.log1.get('1.0', 'end') + a.log3.get('1.0', 'end')) if self.inc_log.get() else None
        names = [os.path.basename(p) for p in (a.rom_path,) + tuple(a.saved_paths) if p]
        names += [os.path.splitext(n)[0] for n in names if len(os.path.splitext(n)[0]) > 3]
        return core.make_feedback(self.kind.get(), self.ttl.get() or '(no title yet)', self.desc.get('1.0', 'end'),
                                  self.details() if self.inc_details.get() else None, log, self.contact.get(), VERSION, names)

    def refresh(self):
        problem = self.kind.get() == 'problem'
        self.prompt.config(text=('What went wrong? What did you do, what did you expect, and what happened instead?'
                                 if problem else 'What would you like NC Patcher or the patches to do, and how would you use it?'))
        title, body = self.compose()
        self.preview.configure(state='normal'); self.preview.delete('1.0', 'end')
        self.preview.insert('1.0', f'{title}\n\n{body}'); self.preview.configure(state='disabled')
        ready = self.ttl.get().strip() and self.desc.get('1.0', 'end').strip()
        self.btn_submit.config(state='normal' if ready and core.REPORT_FORM else 'disabled')

    def save(self):
        title, body = self.compose()
        p = filedialog.asksaveasfilename(parent=self, title='Save', defaultextension='.md', initialfile=f'nc-patcher-{self.kind.get()}.md',
                                         filetypes=[('Markdown', '*.md'), ('Text', '*.txt')])
        if p:
            try:
                with open(p, 'w', encoding='utf-8') as f: f.write(f'# {title}\n\n{body}\n')
            except OSError as e: messagebox.showerror(APP, f'Could not save it:\n\n{e}', parent=self); return
            self.status.config(text=f'Saved: {os.path.basename(p)}')

    def submit(self):
        title, body = self.compose()
        if not messagebox.askokcancel(APP, 'Send this to the project now?\n\nIt goes to the project\'s Google Form, exactly as shown '
                                           'in the window.', parent=self):
            return
        self.btn_submit.config(state='disabled'); self.status.config(text='Sending...')
        self.app.work(core.submit_report, title, body, done=self.sent)

    def sent(self, r, err):
        if not self.winfo_exists(): return                      # closed meanwhile
        ok, msg = (False, str(err)) if err else r
        self.status.config(text=msg)
        if ok:
            messagebox.showinfo(APP, 'Sent - thank you.', parent=self); self.destroy()
        else:
            self.btn_submit.config(state='normal')


class LimitsDialog(tk.Toplevel):
    """read-only explanation of the rev-match limits"""
    def __init__(self, app):
        super().__init__(app)
        self.title(f'{APP} - rev-match limits'); self.configure(bg=T.BG); self.transient(app)
        self.geometry(f'{px(760)}x{px(640)}'); self.minsize(px(520), px(400))
        ttk.Label(self, text='Rev-match: the limits, and why they are set where they are', font=('Segoe UI Semibold', 10),
                  wraplength=px(720)).pack(anchor='w', padx=px(12), pady=(px(12), px(6)))
        box = T.text(self, height=24, wrap='word'); box.pack(fill='both', expand=True, padx=px(12))
        box.insert('1.0', limits_text()); box.configure(state='disabled')
        bar = ttk.Frame(self); bar.pack(fill='x', padx=px(12), pady=px(12))
        ttk.Button(bar, text='Close', command=self.destroy, style='Accent.TButton').pack(side='right')
        T.dark_title_bar(self); self.focus_set()


class ScrollArea(ttk.Frame):
    """a vertically scrolling area: put widgets in .inner. The scrollbar only shows when the content is taller than the window."""
    def __init__(self, parent):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, bg=T.BG, highlightthickness=0, bd=0)
        self.vsb = ttk.Scrollbar(self, orient='vertical', command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self.win = self.canvas.create_window(0, 0, window=self.inner, anchor='nw')
        self.canvas.configure(yscrollcommand=self.vsb.set)
        self.canvas.pack(side='left', fill='both', expand=True)
        self.inner.bind('<Configure>', self._sync); self.canvas.bind('<Configure>', self._sync)
        self.bind('<Enter>', lambda e: self.bind_all('<MouseWheel>', self._wheel))
        self.bind('<Leave>', lambda e: self.unbind_all('<MouseWheel>'))

    def _sync(self, e=None):
        self.canvas.itemconfigure(self.win, width=self.canvas.winfo_width())
        h = self.inner.winfo_reqheight()
        self.canvas.configure(scrollregion=(0, 0, self.canvas.winfo_width(), h))
        if h > self.canvas.winfo_height() + 1:
            if not self.vsb.winfo_ismapped(): self.vsb.pack(side='right', fill='y', before=self.canvas)
        elif self.vsb.winfo_ismapped():
            self.vsb.pack_forget(); self.canvas.yview_moveto(0)

    def _wheel(self, e):
        if self.vsb.winfo_ismapped(): self.canvas.yview_scroll(int(-e.delta / 120), 'units')


def autowrap(label, container, margin=16):
    """wrap a label's text to its container's width as the window is resized"""
    container.bind('<Configure>', lambda e: label.config(wraplength=max(px(200), e.width - px(margin))), add='+')


# the patch tab's five patches: each groups several of the old ones (their own boxes are its options) under one box
GROUPS = (('g_drive', 'Drivability, Launch Control and Multimap'),
          ('g_tc', 'Traction control'),
          ('g_live', 'Live tab extras and datalog values'),
          ('g_flames', 'Exhaust flames'),
          ('g_injl', 'Injector learning'))
GROUP_OF = {'igncut': 'g_drive', 'revmatch': 'g_drive', 'obd': 'g_drive', 'heatguard': 'g_drive', 'livesw': 'g_drive',
            'enginecare': 'g_drive',
            'tc': 'g_tc', 'tqd': 'g_tc',
            'tqlog': 'g_live', 'fanctl': 'g_live', 'ghostcam': 'g_live', 'crankcut': 'g_live',
            'flames': 'g_flames', 'injl': 'g_injl'}
GROUP_MAIN = {'g_drive': ('igncut', 'revmatch', 'obd', 'heatguard', 'enginecare'), 'g_tc': ('tc',), 'g_live': ('tqlog', 'crankcut', 'fanctl'),
              'g_flames': ('flames',), 'g_injl': ('injl',)}              # ticked with a patch that had nothing on
# the sections of features not every calibration can take
ADDON_SECTIONS = ('fsx_brap', 'fsx_smart', 'lcpop', 'shiftctl', 'flames', 'heatguard', 'livesw', 'multimap', 'crankcut', 'ghostcam', 'fanctl', 'enginecare',
                  'tempgauge', 'tqlog', 'injl', 'tqd', 'tcp')
SECTION_MOD = {'fsx_brap': 'fsplus', 'fsx_smart': 'fsplus', 'injl': 'injlearn', 'tqd': 'tqdemand', 'tcp': 'tcprof'}   # (the others: the section's own name)


class Section(ttk.Frame):
    """one patch's folder on the patch tab: a header (open/shut arrow, title, the patch's Install / keep box) and a body
    with its settings (.content) and, below them, the sections of patches that depend on it (.sub). Open/shut is
    remembered (settings.json, 'sections')."""
    def __init__(self, parent, key, title, var=None, check_text='Install / keep this patch', check_state='normal'):
        super().__init__(parent, relief='groove', borderwidth=1)
        self.key, self.var = key, var
        hdr = ttk.Frame(self); hdr.pack(fill='x', padx=px(4), pady=px(2))
        self.arrow = ttk.Label(hdr, text='\u25b8', width=2, cursor='hand2')
        self.arrow.pack(side='left')
        self.title = ttk.Label(hdr, text=title, cursor='hand2'); self.title.pack(side='left')
        for w in (self.arrow, self.title, hdr): w.bind('<Button-1>', lambda e: self.toggle())
        self.chk = None
        if var is not None:
            self.chk = ttk.Checkbutton(hdr, text=check_text, variable=var, state=check_state)
            self.chk.pack(side='right', padx=px(4))
        self.body = ttk.Frame(self)
        self.what = ttk.Label(self.body, text='', style='Hint.TLabel', wraplength=px(860), justify='left')
        self.content = ttk.Frame(self.body); self.content.pack(fill='x')
        self.sub = ttk.Frame(self.body); self.sub.pack(fill='x', padx=(px(18), px(2)), pady=(0, px(4)))
        self.is_open = bool((core.settings().get('sections') or {}).get(key, False))
        self._show()

    def set_what(self, text):
        self.what.config(text=text)
        if text and not self.what.winfo_manager(): self.what.pack(fill='x', padx=px(4), pady=(px(2), px(4)), before=self.content)
        elif not text: self.what.pack_forget()

    def _show(self):
        self.arrow.config(text='\u25be' if self.is_open else '\u25b8')
        if self.is_open: self.body.pack(fill='x', padx=px(6), pady=(0, px(4)))
        else: self.body.pack_forget()

    def toggle(self):
        self.is_open = not self.is_open; self._show()
        s = core.settings(); s.setdefault('sections', {})[self.key] = self.is_open; core.save_settings(s)


def labelled(parent, row, text, var, width=10, tip=''):
    ttk.Label(parent, text=text).grid(row=row, column=0, sticky='w', **PAD)
    e = ttk.Entry(parent, textvariable=var, width=width); e.grid(row=row, column=1, sticky='w', **PAD)
    if tip: ttk.Label(parent, text=tip, style='Hint.TLabel').grid(row=row, column=2, sticky='w', **PAD)
    return e


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(f'{APP} {VERSION}')
        ico = os.path.join(core.BASE, 'app', 'ncpatcher.ico')
        if os.path.exists(ico):
            try:
                self.iconbitmap(default=ico)                       # this window and every dialog
            except tk.TclError:
                pass
        global SCALE
        SCALE = max(1.0, self.winfo_fpixels('1i') / 96.0)
        PAD.update(padx=px(8), pady=px(4))
        w, h = min(px(940), int(self.winfo_screenwidth() * 0.95)), min(px(800), int(self.winfo_screenheight() * 0.9))
        self.geometry(f'{w}x{h}'); self.minsize(min(px(840), w), min(px(700), h))
        T.apply(self, SCALE)
        self.q = queue.Queue()
        self.lock = threading.Lock()
        self.pt = None; self.ecu = None; self.ecu_cal = None
        self.snaps = {}
        self._build_bottom_bar()
        nb = ttk.Notebook(self); nb.pack(fill='both', expand=True, padx=px(6), pady=px(6))
        self.nb = nb
        fb = ttk.Frame(self); fb.place(relx=1.0, x=-px(10), y=px(6), anchor='ne')
        self.btn_problem = ttk.Button(fb, text='Report a problem', command=lambda: FeedbackDialog(self, 'problem'))
        self.btn_problem.pack(side='left')
        self.btn_feature = ttk.Button(fb, text='Request a feature', command=lambda: FeedbackDialog(self, 'feature'))
        self.btn_feature.pack(side='left', padx=(px(6), 0))
        self.updates = updatebar.UpdateBar(self, VERSION, T, px)   # the update strip above the bottom bar
        self.after(50, fb.lift)
        self.t1, self.t3 = ttk.Frame(nb), ttk.Frame(nb)        # t3 = check my car (tab 1), t1 = patch (tab 2)
        nb.add(self.t3, text=' 1. Check my car (J2534) ')
        nb.add(self.t1, text=' 2. Patch my ECU file ')
        self.t_ed, self.t_log = ttk.Frame(nb), ttk.Frame(nb)
        nb.add(self.t_ed, text=' 3. Edit tables ')
        nb.add(self.t_log, text=' 4. Datalog ')
        self.build_tab1(); self.build_tab3()
        self.editor = editor.EditorTab(self, self.t_ed, px, PAD, T)
        self.logger = dashboard.Dashboard(self, self.t_log, px, PAD, T)
        self.attach_addons()
        self.nb.select(self.t1 if core.settings().get('guide_done') else self.t3)
        self.after(100, self.pump)
        self.after(1500, self.updates.start)
        self.protocol('WM_DELETE_WINDOW', self.quit_app)
        if dragdrop:                                            # an ECU file dropped anywhere on the window -> tab 2
            self.after(80, lambda: dragdrop.enable_window(self, self.dropped_anywhere))

    def dropped_anywhere(self, files):
        files = [f for f in files if os.path.isfile(f)]
        if not files:
            return
        if len(files) > 1:
            self.log_to(self.log1, f'{len(files)} files were dropped - opening the first one. Drop one ECU file at a time.')
        self.open_ecu_file(files[0])

    def open_ecu_file(self, path):
        """open an ECU file in tab 2 (a drop, the browse button, the command line / the exe's icon)"""
        if not self.lose_edits('Open another file and lose the changes?'): return
        self.nb.select(self.t1)
        self.load_rom(path)

    def lose_edits(self, question):
        """tables edited in tab 3 and not saved: ask first. -> go on?"""
        n = len(self.editor.edited)
        return not n or messagebox.askyesno(APP, ('1 edited table is' if n == 1 else f'{n} edited tables are') +
                                            f' not saved yet ("Save edited file..." in tab 3).\n\n{question}')

    def running(self):
        """the ECU read or flash that is running now (its name), or None"""
        of = getattr(self, 'ownflash', None)
        return (getattr(of, 'cur_job', '') or 'a job') if getattr(of, 'busy', False) else None

    # ------------------------------------------------------------------ helpers
    def pump(self):
        try:
            while True:
                fn, args = self.q.get_nowait()
                try: fn(*args)
                except Exception: self.report_callback_exception(*sys.exc_info())       # the results after it still come
        except queue.Empty:
            pass
        self.after(100, self.pump)

    def report_callback_exception(self, exc, val, tb):
        """an error in a button or a background result: the EXE has no console, so say it (the same text once a minute)"""
        traceback.print_exception(exc, val, tb)
        text, now = f'{exc.__name__}: {val}', time.monotonic(); seen = self.__dict__.setdefault('_errs', {})
        if now - seen.get(text, -99) < 60: return
        seen[text] = now
        try: messagebox.showerror(APP, f'That did not work:\n\n{val or exc.__name__}')
        except tk.TclError: pass                                         # the window is closed

    def ui(self, fn, *args):
        self.q.put((fn, args))

    def work(self, fn, *args, done=None):
        def run():
            try:
                r = fn(*args)
                if done: self.ui(done, r, None)
            except Exception as e:
                traceback.print_exc()
                if done: self.ui(done, None, e)
        threading.Thread(target=run, daemon=True).start()

    @staticmethod
    def log_to(widget, text):
        widget.configure(state='normal'); widget.insert('end', text + '\n'); widget.see('end'); widget.configure(state='disabled')

    def quit_app(self, ask=True):
        if self.running():
            messagebox.showwarning(APP, f'Not now: {self.running()} is running on the ECU. Close NC Patcher when it says done.'); return
        if ask and not self.lose_edits('Close NC Patcher and lose the changes?'): return
        try:
            if self.pt: self.pt.close()
        except Exception:
            pass
        self.destroy()

    # ------------------------------------------------------------------ tab 2: patch my ECU file
    def build_tab1(self):
        outer = self.t1
        # the Save bar and the log are pinned at the bottom; everything above scrolls if the window is too small for it
        bar = ttk.Frame(outer); bar.pack(side='bottom', fill='x', padx=px(8), pady=px(6))
        self.btn_save = ttk.Button(bar, text='Save patched file...', command=self.save_patched, state='disabled', style='Accent.TButton'); self.btn_save.pack(side='left')
        self.btn_defs = ttk.Button(bar, text='Show the new tables in NC Flash', command=self.add_defs, state='disabled'); self.btn_defs.pack(side='left', padx=px(8))
        self.log1 = T.text(outer, height=5, state='disabled'); self.log1.pack(side='bottom', fill='x', padx=px(8), pady=(px(4), 0))
        self.scroll1 = ScrollArea(outer); self.scroll1.pack(fill='both', expand=True)
        t = self.scroll1.inner
        top = ttk.Label(t, text='Drop your ECU file (the 1 MB .bin read from the ECU) to add the patches to it. '
                                'You save the patched file under a name you choose; the old version of a file you save over goes to a backups folder.', wraplength=px(860))
        top.pack(anchor='w', **PAD); autowrap(top, t)
        self.drop1 = DropZone(t, 'Drop your ECU file here  -  or click to browse', self.open_ecu_file)
        self.drop1.pack(fill='x', padx=px(8), pady=px(4))
        self.info1 = ttk.Label(t, text='', wraplength=px(860)); self.info1.pack(anchor='w', **PAD); autowrap(self.info1, t)
        # the ECU's RAM addresses the patches read: shown, and editable, before the patches are built
        a = ttk.LabelFrame(t, text='ECU addresses the patches use (RAM)'); a.pack(fill='x', padx=px(8), pady=(0, px(6))); self.addr_box = a
        self.addr = {k: tk.StringVar() for k in ('clutch', 'brake', 'tcs', 'tcsm', 'tcsv')}
        self.addr_src = {}
        for r, (k, label) in enumerate((('clutch', 'Clutch switch'), ('brake', 'Brake switch'))):
            ttk.Label(a, text=label).grid(row=r, column=0, sticky='w', **PAD)
            ttk.Entry(a, textvariable=self.addr[k], width=12).grid(row=r, column=1, sticky='w', pady=px(3))
            self.addr_src[k] = ttk.Label(a, text='', style='Hint.TLabel', wraplength=px(560))
            self.addr_src[k].grid(row=r, column=2, columnspan=5, sticky='w', **PAD)
        ttk.Label(a, text='TCS byte (sport / rot. idle)').grid(row=2, column=0, sticky='w', **PAD)
        ttk.Entry(a, textvariable=self.addr['tcs'], width=12).grid(row=2, column=1, sticky='w', pady=px(3))
        tf = ttk.Frame(a); tf.grid(row=2, column=2, columnspan=5, sticky='w', **PAD)
        ttk.Label(tf, text='mask', style='Hint.TLabel').pack(side='left', padx=(0, px(4)))
        ttk.Entry(tf, textvariable=self.addr['tcsm'], width=4).pack(side='left')
        ttk.Label(tf, text='off =', style='Hint.TLabel').pack(side='left', padx=(px(10), px(4)))
        ttk.Entry(tf, textvariable=self.addr['tcsv'], width=4).pack(side='left')
        self.addr_src['tcs'] = ttk.Label(tf, text='', style='Hint.TLabel', wraplength=px(330))
        self.addr_src['tcs'].pack(side='left', padx=(px(12), 0))
        addr_hint =ttk.Label(a, text='Filled in from the car check (tab 1) when you have done it, otherwise the usual addresses for '
                                      'this calibration. The patches are built with what is here, and the emulator tests use the same '
                                      'values. Change them only for your own car\'s confirmed addresses (hex, FFFF0000-FFFFBFFF); '
                                      'they are remembered for this calibration. The TCS byte is optional: it is needed for the '
                                      'overrun "sport mode".', style='Hint.TLabel', wraplength=px(860))
        addr_hint.grid(row=3, column=0, columnspan=7, sticky='w', **PAD); autowrap(addr_hint, a)
        for k in ('tcs', 'tcsm', 'tcsv'): self.addr[k].trace_add('write', lambda *_: self.tcs_changed())
        # one open/shut section per patch; a patch that needs another sits inside that one's section (self.sections)
        self.sections = {}
        self.groups, self.grp_on, self.grp_saved, self._grp_sync = {}, {}, {}, False
        def section(key, title, var, parent=None, **kw):
            if key in GROUP_OF: parent = self.groups[GROUP_OF[key]].sub          # inside its patch (one of the five)
            sec = Section(parent if parent is not None else t, key, title, var, **kw)
            sec.pack(fill='x', padx=px(8), pady=(0, px(4))); self.sections[key] = sec; return sec
        self.make_section = section
        for g, title in GROUPS:                                # the five patches; the old patches are their options
            self.grp_on[g] = tk.BooleanVar(value=False)
            sec = Section(t, g, title, self.grp_on[g]); sec.pack(fill='x', padx=px(8), pady=(0, px(4)))
            self.groups[g] = sec
            self.grp_on[g].trace_add('write', lambda *_, g=g: self.group_toggled(g))
        # ignition cut
        self.ig_on = tk.BooleanVar(value=True)
        sig = section('igncut', 'Ignition-cut rev limiter, launch control, flat-foot shift', self.ig_on)
        self.ig_chk = sig.chk; f = sig.content
        self.ig_vars = {k: tk.StringVar() for k in ('LAUNCH', 'FS', 'RET', 'OFS', 'FSAPP', 'VSPLIT', 'HYST')}
        labelled(f, 1, 'Launch control RPM', self.ig_vars['LAUNCH'], tip='0 = off')
        labelled(f, 2, 'Flat-shift RPM', self.ig_vars['FS'], tip='0 = off')
        labelled(f, 3, 'Timing retard while cutting', self.ig_vars['RET'], tip='degrees')
        labelled(f, 4, 'Cut below RPM Fuel Cut by', self.ig_vars['OFS'], tip='rpm (negative)')
        labelled(f, 5, 'Flat shift needs pedal above', self.ig_vars['FSAPP'], tip='%')
        labelled(f, 6, 'Launch / flat-shift split speed', self.ig_vars['VSPLIT'], tip='km/h')
        labelled(f, 7, 'Hysteresis: keep cutting until', self.ig_vars['HYST'], tip='rpm below the cut point (0-500, 0 = off)')
        ttk.Label(f, text='Cuts spark by shortening the coil dwell; timing retard unchanged. '
                          'Rev limit = your RPM Fuel Cut table (change it in NC Flash).',
                  style='Hint.TLabel', wraplength=px(800)).grid(row=8, column=0, columnspan=3, sticky='w', **PAD)
        cm = ttk.Frame(f); cm.grid(row=9, column=0, columnspan=3, sticky='w', **PAD)
        ttk.Label(cm, text='Cut method').pack(side='left', padx=(0, px(8)))
        m0 = core.settings().get('cut_method', 'dwell')
        self.cut_method = tk.StringVar(value=m0 if m0 in ('dwell', 'coil') else 'dwell')
        self.cut_rb = {}
        for k, txt in (('chain', 'Per-firing dwell'),
                       ('dwell', 'Dwell'),
                       ('coil', 'Coil hook (old: does not cut on LFJ1EE)')):
            self.cut_rb[k] = ttk.Radiobutton(cm, text=txt, value=k, variable=self.cut_method)
            self.cut_rb[k].pack(side='left', padx=(0, px(10)))
        self.cut_rb['chain'].pack_forget()
        self.cut_rb['chain'].grid = lambda: self.cut_rb['chain'].pack(side='left', padx=(0, px(10)), before=self.cut_rb['dwell'])
        # rev-match
        self.rv_on = tk.BooleanVar(value=True)
        srv = section('revmatch', 'Shift controller (Ford style): downshift blip, upshift hold, anti-stall', self.rv_on)
        self.rv_chk = srv.chk; g = srv.content
        self.rv_en, self.rv_up, self.rv_as, self.rv_sw = tk.BooleanVar(), tk.BooleanVar(), tk.BooleanVar(), tk.BooleanVar()
        ttk.Checkbutton(g, text='Downshift blip (clutch + brake)', variable=self.rv_en).grid(row=1, column=0, columnspan=2, sticky='w', **PAD)
        ttk.Checkbutton(g, text='Upshift hold (clutch, no brake)', variable=self.rv_up).grid(row=2, column=0, columnspan=2, sticky='w', **PAD)
        ttk.Checkbutton(g, text='Anti-stall', variable=self.rv_as).grid(row=3, column=0, columnspan=2, sticky='w', **PAD)
        ttk.Checkbutton(g, text='Downshift on/off switch (stopped: clutch + 3 brake taps)', variable=self.rv_sw).grid(row=4, column=0, columnspan=2, sticky='w', **PAD)
        self.rv_cs = tk.BooleanVar(); self.rv_cs_chk = ttk.Checkbutton(g, text='Clutch-slip protection (cut pedal while the clutch slips)', variable=self.rv_cs)
        self.rv_cs_chk.grid(row=20, column=0, columnspan=2, sticky='w', **PAD)
        if not core.CS_ON: self.rv_cs_chk.grid_remove()
        # clutch hold delay: how long the clutch must stay down before downshift rev-match / upshift hold act
        cf = ttk.Frame(g); cf.grid(row=5, column=0, columnspan=2, sticky='we', padx=px(6), pady=(px(4), 0))
        self.rv_cd = tk.DoubleVar(value=self.CD_DEFAULT_MS)
        ttk.Label(cf, text='Clutch hold').pack(side='left', padx=(0, px(8)))
        ttk.Label(cf, text=f'{self.CD_MIN_MS}', style='Hint.TLabel').pack(side='left')
        ttk.Scale(cf, from_=self.CD_MIN_MS, to=self.CD_MAX_MS, variable=self.rv_cd, orient='horizontal', length=px(140),
                  command=self.cd_moved).pack(side='left', padx=px(4))
        ttk.Label(cf, text=f'{self.CD_MAX_MS} ms', style='Hint.TLabel').pack(side='left')
        self.rv_cd_lbl = ttk.Label(cf, text=f'{self.CD_DEFAULT_MS} ms', width=7); self.rv_cd_lbl.pack(side='left', padx=px(8))
        self.rv_cd_note = ttk.Label(g, text='', style='Hint.TLabel', wraplength=px(350))
        self.rv_cd_note.grid(row=6, column=0, columnspan=2, sticky='w', padx=px(6)); self.rv_cd_note.grid_remove()
        ttk.Label(g, text='How long the clutch must stay down before the throttle opens. Raise it if the car jolts as you press '
                          'the clutch; lower it if the revs are late. Recommended 50-400 ms (NC Flash: 0-500).',
                  style='Hint.TLabel', wraplength=px(350)).grid(row=7, column=0, columnspan=2, sticky='w', padx=px(6), pady=(0, px(2)))
        self.rv_note = ttk.Label(g, text='', style='Hint.TLabel', wraplength=px(350)); self.rv_note.grid(row=8, column=0, columnspan=2, sticky='w', padx=px(6), pady=px(2))
        # deceleration gate: only blip on sporty (firm) braking, not gentle town driving
        df = ttk.Frame(g); df.grid(row=9, column=0, columnspan=2, sticky='we', padx=px(6), pady=(px(4), 0))
        self.rv_decel = tk.DoubleVar(value=core.RV.DEFAULTS['MINDEC'])
        ttk.Label(df, text='Blip only above').pack(side='left', padx=(0, px(8)))
        ttk.Label(df, text='0', style='Hint.TLabel').pack(side='left')
        ttk.Scale(df, from_=0, to=self.DECEL_MAX, variable=self.rv_decel, orient='horizontal', length=px(130),
                  command=self.decel_moved).pack(side='left', padx=px(4))
        ttk.Label(df, text=f'{self.DECEL_MAX:.0f} km/h/s', style='Hint.TLabel').pack(side='left')
        self.rv_decel_lbl = ttk.Label(df, text='', width=9); self.rv_decel_lbl.pack(side='left', padx=px(8))
        for v in (self.rv_decel, self.rv_cd): v.trace_add('write', self.slider_labels)
        ttk.Label(g, text='How hard you must be braking for a downshift blip, so it fires on sporty driving but not gentle '
                          'town/city braking. 0 = blip on every braked downshift; higher needs firmer braking. Approximate - '
                          'tune it on the car.', style='Hint.TLabel', wraplength=px(350)).grid(row=10, column=0, columnspan=2, sticky='w', padx=px(6), pady=(0, px(2)))
        lim = ttk.Frame(g); lim.grid(row=11, column=0, columnspan=2, sticky='we', padx=px(6), pady=(px(2), px(6)))
        ttk.Button(lim, text='Why these limits?', command=lambda: LimitsDialog(self)).pack(side='left')
        ttk.Label(lim, text='Fine tuning is in NC Flash. Every setting has a hard limit in the ECU code.', style='Hint.TLabel',
                  wraplength=px(210)).pack(side='left', padx=px(8))
        # overrun crackle
        self.ov_on, self.ov_en = tk.BooleanVar(value=False), tk.BooleanVar(value=False)
        self.ov_str, self.ov_dur = tk.DoubleVar(value=core.OV.DEFAULTS['STR']), tk.StringVar(value=f"{core.OV.DEFAULTS['DUR']:g}")
        sov = section('overrun', 'Overrun crackle (timed)', self.ov_on)
        self.ov_chk = sov.chk; o = sov.content
        ttk.Checkbutton(o, text='Crackle on', variable=self.ov_en).grid(row=0, column=1, sticky='w', **PAD)
        ttk.Label(o, text='Duration after lift-off').grid(row=0, column=2, sticky='e', **PAD)
        ttk.Entry(o, textvariable=self.ov_dur, width=6).grid(row=0, column=3, sticky='w', pady=px(4))
        ttk.Label(o, text='s (max 5)', style='Hint.TLabel').grid(row=0, column=4, sticky='w', **PAD)
        ttk.Label(o, text='Strength (spark)').grid(row=1, column=0, sticky='w', **PAD)
        sf = ttk.Frame(o); sf.grid(row=1, column=1, columnspan=4, sticky='we', **PAD)
        ttk.Label(sf, text='mild', style='Hint.TLabel').pack(side='left')
        ttk.Scale(sf, from_=0, to=100, variable=self.ov_str, orient='horizontal', length=px(320),
                  command=lambda v: self.ov_str_lbl.config(text=f'{float(v):.0f}%')).pack(side='left', padx=px(6))
        ttk.Label(sf, text='aggressive', style='Hint.TLabel').pack(side='left')
        self.ov_str_lbl = ttk.Label(sf, text=f"{core.OV.DEFAULTS['STR']:.0f}%", width=5); self.ov_str_lbl.pack(side='left', padx=px(8))
        # fuel during a burst: lambda at the 4 RPM points of the lambda-vs-RPM table
        ttk.Label(o, text='Fuel (lambda at rpm)').grid(row=2, column=0, sticky='w', **PAD)
        lf = ttk.Frame(o); lf.grid(row=2, column=1, columnspan=4, sticky='w', **PAD)
        self.ov_lam = [tk.StringVar() for _ in range(4)]; self.ov_lam_lbl = []
        for i in range(4):
            lb = ttk.Label(lf, text='', style='Hint.TLabel'); lb.pack(side='left', padx=(px(10) if i else 0, px(4)))
            self.ov_lam_lbl.append(lb)
            ttk.Entry(lf, textvariable=self.ov_lam[i], width=6).pack(side='left')
        ttk.Button(lf, text='Ford defaults', command=self.ov_lam_ford).pack(side='left', padx=(px(14), 0))
        lam_hint = ttk.Label(o, text=f'Lambda {core.OV.LAM_MIN:.2f}-{core.OV.LAM_MAX:.2f}, lower = richer (more to burn; {core.OV.LAM_MIN:.1f} is the rich '
                                     f'limit for a hot exhaust and cat, {core.OV.LAM_MAX:.1f} still well clear of a full fuel cut). Ford: 0.92 to '
                                     f'3000 rpm, 1.00 from 4000. It blends between the points; the RPM points are set in NC Flash.',
                             style='Hint.TLabel', wraplength=px(800))
        lam_hint.grid(row=3, column=0, columnspan=5, sticky='w', padx=px(6))
        self.ov_note = ttk.Label(o, text='Lifting off after the pedal has been above 20% gives one burst. Needs coolant 50 C+, '
                                 '2500-6500 rpm, clutch up; any speed. Strength sets the spark. Other limits are in NC Flash.', style='Hint.TLabel', wraplength=px(800))
        self.ov_note.grid(row=4, column=0, columnspan=5, sticky='w', padx=px(6), pady=(0, px(2)))
        self.ov_sport = tk.BooleanVar(value=False)
        self.ov_sport_chk = ttk.Checkbutton(o, text='Sport mode only: crackle only with TCS off (DSC pressed once), or after '
                                                    'pressing DSC twice quickly (off, then on within 2 s)', variable=self.ov_sport)
        self.ov_sport_chk.grid(row=5, column=0, columnspan=5, sticky='w', padx=px(6))
        self.ov_sport_note = ttk.Label(o, text='', style='Hint.TLabel', wraplength=px(800))
        self.ov_sport_note.grid(row=6, column=0, columnspan=5, sticky='w', padx=px(6), pady=(0, px(6)))
        autowrap(self.ov_sport_note, o)
        autowrap(lam_hint, o); autowrap(self.ov_note, o)
        if not core.OV_ON: sov.pack_forget()                 # withdrawn: every save takes it out
        # rotational idle (DSC/TCS off = on; COP rotating cuts + air bump)
        self.ri_on, self.ri_en = tk.BooleanVar(value=False), tk.BooleanVar(value=False)
        self.ri_vars = {k: tk.StringVar() for k in ('TARGET', 'AIRPED', 'PERIOD', 'NCUT', 'MAXT')}
        sri = section('rotidle', 'Rotational idle (DSC/TCS off: lumpy / "big cam" idle)', self.ri_on)
        self.ri_chk = sri.chk; ri = sri.content
        ttk.Checkbutton(ri, text='Rotational idle on', variable=self.ri_en).grid(row=0, column=1, sticky='w', **PAD)
        for col, (k, label, tip) in enumerate((('TARGET', 'Target RPM', '(~1250)'),
                                               ('AIRPED', 'Air', '% (cap 12)'),
                                               ('PERIOD', 'Period', 'odd 3-15'),
                                               ('NCUT', 'Cuts', 'per period'),
                                               ('MAXT', 'Max time', 's (cap 30)'))):
            f2 = ttk.Frame(ri); f2.grid(row=1, column=col, sticky='w', **PAD)
            ttk.Label(f2, text=label).pack(side='left', padx=(0, px(4)))
            ttk.Entry(f2, textvariable=self.ri_vars[k], width=6).pack(side='left')
            ttk.Label(f2, text=tip, style='Hint.TLabel').pack(side='left', padx=(px(4), 0))
        self.ri_note = ttk.Label(ri, text='', style='Hint.TLabel', wraplength=px(800))
        self.ri_note.grid(row=2, column=0, columnspan=5, sticky='w', padx=px(6), pady=(0, px(6))); autowrap(self.ri_note, ri)
        self.ri_note_default = ('Press DSC/TCS once (TCS OFF light on) to engage; press again (DSC/TCS on) to stop. '
                                'Needs the TCS byte from tab 1 (same latched off/on byte as overrun sport mode). '
                                'Target ~1250 with extra air; spark cuts rotate across COP cylinders (not the shared dwell). '
                                'Period must be odd so cuts walk all four cylinders.')
        self.ri_note.config(text=self.ri_note_default)
        if not core.RI_ON: sri.pack_forget()                 # withdrawn: no section, and every save takes it out
        # traction control (scaled: timing, dropped sparks, throttle; through the ignition cut)
        # Not offered while core.TC_ON is False: only removes it from a file that already has it.
        self.tc_on, self.tc_en, self.tc_rm = tk.BooleanVar(value=False), tk.BooleanVar(value=False), tk.BooleanVar(value=False)
        self.tc_tq = tk.BooleanVar(value=False)              # prototype: throttle stage through the ECU torque limit
        self.tc_vars = {k: tk.StringVar() for k in ('SLIPKMH', 'SLIPPCT', 'PMIN')}
        if core.TC_ON:
            stc = section('tc', 'Traction control (wheel slip: timing, sparks, throttle) - needs the ignition cut', self.tc_on,
                          parent=sig.sub)
        else:
            stc = section('tc', 'Traction control (withdrawn)', self.tc_rm, parent=sig.sub,
                          check_text='Remove traction control from this file', check_state='disabled')
        self.tc_chk = stc.chk; c = stc.content
        if core.TC_ON:
            ttk.Checkbutton(c, text='Traction control on', variable=self.tc_en).grid(row=0, column=1, sticky='w', **PAD)
            self.tc_tq_chk = ttk.Checkbutton(c, text='Throttle via the ECU torque limit (prototype)', variable=self.tc_tq)
            self.tc_tq_chk.grid(row=0, column=2, columnspan=2, sticky='w', **PAD)
        for col, (k, label, tip) in enumerate((('SLIPPCT', 'Slip', '% of speed (5-20)'), ('SLIPKMH', 'plus floor', 'km/h'),
                                               ('PMIN', 'Only above pedal', '%')) if core.TC_ON else ()):
            f2 = ttk.Frame(c); f2.grid(row=1, column=col, sticky='w', **PAD)
            ttk.Label(f2, text=label).pack(side='left', padx=(0, px(4)))
            ttk.Entry(f2, textvariable=self.tc_vars[k], width=6).pack(side='left')
            ttk.Label(f2, text=tip, style='Hint.TLabel').pack(side='left', padx=(px(4), 0))
        self.tc_note = ttk.Label(c, text='', style='Hint.TLabel', wraplength=px(800))
        self.tc_note.grid(row=2, column=0, columnspan=4, sticky='w', padx=px(6), pady=(0, px(6))); autowrap(self.tc_note, c)
        self.tc_note_default = ('Compares each rear wheel with the front wheel on its side (the ABS unit\'s wheel speeds). You pick '
                                'how much wheel slip it allows as a percentage of road speed (5-20%, default 10%); the small km/h '
                                'floor keeps a bit more slip allowed at very low speed, for launches. A closed-loop PID holds the '
                                'slip at that target in stages, gentlest first: timing retard, then throttle closing, and only then '
                                'spark cuts that rotate across COP cylinders via the coil hook (not the shared dwell; never two in a '
                                'row, never a full cut). It releases the moment grip returns. Off with the brake on, the clutch '
                                'down (and ~0.1 s after), below 5 km/h, 2000 rpm or the pedal setting. Raise "Slip %" if it acts too '
                                'early; more settings in NC Flash. Needs the ignition cut. "Throttle via the ECU torque '
                                'limit" (prototype) closes the throttle through the factory torque control instead of the '
                                'pedal value, as the DSC module would.')
        if not core.TC_ON:
            self.tc_note_default = ('Traction control has been withdrawn until it has been tested properly on a car, so it '
                                    'can\'t be installed. If this file already has it, tick the box above to take it out: the '
                                    'ignition cut and rev-match keep working as before.')
        self.tc_note.config(text=self.tc_note_default)
        # OBD live data (extra mode $01 PIDs for datalogging while driving)
        self.ob_on = tk.BooleanVar(value=False)
        sob = section('obd', 'OBD live data (for datalogging while driving)', self.ob_on)
        self.ob_chk = sob.chk; b = sob.content
        self.ob_note = ttk.Label(b, text='', style='Hint.TLabel', wraplength=px(800))
        self.ob_note.grid(row=1, column=0, sticky='w', padx=px(6), pady=(0, px(6))); autowrap(self.ob_note, b)
        self.ob_note_default = ('The ECU also answers extra OBD-II PIDs (E1-E8, F1-FF): the four wheel speeds, the clutch and brake '
                                'switches, throttle added by the patches, whether an auto-blip is allowed and the deceleration, the '
                                'rev-match gear, TC level and cuts, overrun on / armed, and the ignition cut\'s mode and cut RPM. Log them with the datalogger in tab 4 or an OpenPort from its microSD '
                                'card - they work with the engine running. Only adds answers; it never changes how the engine runs.')
        self.ob_note.config(text=self.ob_note_default)
        self.rom = None; self.rom_path = None; self.A = None; self.tcs_file = None
        self.cal = None                                       # the open file's calibration, also one that is not known (A None)
        self.current_file = None                              # the file last opened or saved, for every tab
        self.saved_paths = []          # every file opened or saved this session (their names are removed from reports)
        self.set_defaults()

    def set_defaults(self, st=None):
        ig = (st or {}).get('ig') or {}
        d = dict(core.IG.DEFAULTS, HYST=core.IG.OH_DEFAULTS['HYST']); d.update({k: v for k, v in ig.items() if v == v})
        for k, v in self.ig_vars.items(): v.set(f'{d[k]:g}')
        rv = (st or {}).get('rv') or {}
        self.rv_en.set(bool(rv.get('EN', 0) > 0)); self.rv_up.set(bool(rv.get('UPEN', 0) > 0)); self.rv_as.set(bool(rv.get('ASEN', 0) > 0))
        self.rv_sw.set(bool(rv.get('TGEN', 0) > 0))
        self.rv_cs.set(bool(rv.get('CSEN', 0) > 0))
        cd = rv.get('CDLY', 0xFFFF)                                    # calls; 0xFFFF = older version without it
        self.rv_cd.set(self.CD_DEFAULT_MS if cd == 0xFFFF else max(core.RV.CD_MIN, min(core.RV.CD_MAX, cd)) * core.RV.CALL_MS)
        md = rv.get('MINDEC', float('nan'))                           # km/h/s; NaN = older version without it -> default
        self.rv_decel.set(core.RV.DEFAULTS['MINDEC'] if md != md else max(0.0, md))       # as in the file: the sliders only snap when moved
        ov = dict(core.OV.DEFAULTS); ov.update({k: v for k, v in ((st or {}).get('ov') or {}).items() if v == v})
        self.ov_on.set(core.OV_ON and bool((st or {}).get('overrun'))); self.ov_en.set(ov['EN'] > 0)
        self.ov_str.set(ov['STR']); self.ov_str_lbl.config(text=f"{ov['STR']:.0f}%"); self.ov_dur.set(f"{ov['DUR']:g}")
        self.ov_sport.set(ov.get('SPEN', 0) > 0)
        tcv = dict(core.TC.DEFAULTS)
        cur = (st or {}).get('tcv') or {}
        if cur.get('VER') in core.TC.SAME_LAYOUT:          # an older TC's tables mean something else: shown as the new defaults
            tcv.update({k: v for k, v in cur.items() if k in tcv and v == v})
        elif cur.get('EN') == cur.get('EN') and cur.get('EN') is not None:
            tcv['EN'] = cur['EN']
        ri = dict(core.RI.DEFAULTS)
        ri.update({k: v for k, v in ((st or {}).get('ri') or {}).items() if v == v})
        self.ri_on.set(core.RI_ON and bool((st or {}).get('rotidle'))); self.ri_en.set(ri.get('EN', 0) > 0)
        for k, v in self.ri_vars.items(): v.set(f'{ri[k]:g}')
        self.tc_on.set(core.TC_ON and bool((st or {}).get('tc'))); self.tc_en.set(tcv['EN'] > 0); self.tc_rm.set(False)
        tq = cur.get('TQEN'); self.tc_tq.set(bool(tq == tq and tq is not None and tq > 0))
        for k, v in self.tc_vars.items(): v.set(f'{tcv[k]:g}')
        self.ob_on.set(bool((st or {}).get('obdpid')))
        self.fill_addresses(st)
        ok_list = lambda v: isinstance(v, list) and len(v) == 4 and all(x == x for x in v)
        ax = ov.get('LAX') if ok_list(ov.get('LAX')) else core.OV.ARR_DEFAULTS['LAX']
        lam = ov.get('LAM') if ok_list(ov.get('LAM')) else core.OV.ARR_DEFAULTS['LAM']
        lo, hi = core.OV.LAM_MIN, core.OV.LAM_MAX
        shown = [min(hi, max(lo, v)) for v in lam]
        for i, (lb, var) in enumerate(zip(self.ov_lam_lbl, self.ov_lam)):
            lb.config(text=('to ' if i == 0 else '') + f'{ax[i]:.0f}' + ('+' if i == 3 else ''))
            var.set(f'{shown[i]:.2f}')
        if any(abs(a - b) > 1e-6 for a, b in zip(lam, shown)) and hasattr(self, 'log1'):
            self.log_to(self.log1, f'Overrun lambda in this file ({", ".join(f"{v:.2f}" for v in lam)}) is outside '
                                   f'{lo:.1f}-{hi:.1f}; shown limited to that range, which the patch code now enforces.')

    # ---- the ECU addresses box (tab 2)
    def fill_addresses(self, st=None):
        """clutch / brake / TCS boxes: from the car check if done, else the file (TCS) or the calibration's usual addresses"""
        A = self.A; self.tcs_file = None
        want_sport = self.ov_sport.get() if hasattr(self, 'ov_sport') else False
        self._filling = True                                         # don't react to each box as it is filled
        try:
            self._fill_addresses(A, st)
        finally:
            self._filling = False
        self.tcs_changed()
        if want_sport and str(self.ov_sport_chk['state']) == 'normal': self.ov_sport.set(True)

    def _fill_addresses(self, A, st):
        for v in self.addr.values(): v.set('')
        for l in self.addr_src.values(): l.config(text='')
        if not A: return
        mem = core.remembered_switches(A['cal'])
        for k in ('clutch', 'brake'):
            if mem:
                val = mem[k]
                src = ('entered by hand' if mem.get('source') == 'entered' else 'checked on your car') + \
                      (f' ({mem["checked"]})' if mem.get('checked') else '')
                if val != A[k]: src += f' - not the usual {A["cal"]} address 0x{A[k]:08X}'
            else:
                val = A[k]
                src = (f'usual {A["cal"]} address - the car check (tab 1) confirms it on yours'
                       if A.get('verified_on_car') else f'usual {A["cal"]} address from the port: '
                                                        'do the car check (tab 1) first')
            self.addr[k].set(f'0x{val:08X}'); self.addr_src[k].config(text=src)
        tc = core.remembered_tcs(A['cal'])
        ov = (st or {}).get('ov') or {}
        fa = ov.get('TCSA', 0xFFFFFFFF)
        self.tcs_file = (fa, ov['TCSM'], ov['TCSV']) if core.ECU_RAM[0] <= fa < core.ECU_RAM[1] and ov.get('TCSM') else None
        if tc:
            vals, src = (tc['addr'], tc['mask'], tc['val']), ('entered by hand' if tc.get('source') == 'entered' else 'found on your car') + \
                        (f' ({tc["checked"]})' if tc.get('checked') else '')
        elif core.ECU_RAM[0] <= fa < core.ECU_RAM[1] and ov.get('TCSM'):
            vals, src = (fa, ov['TCSM'], ov['TCSV']), 'already in this file'
        else:
            vals, src = None, 'not set - find it with the TCS button step in tab 1 (optional)'
        if vals:
            self.addr['tcs'].set(f'0x{vals[0]:08X}'); self.addr['tcsm'].set(f'{vals[1]:02X}'); self.addr['tcsv'].set(f'{vals[2]:02X}')
        self.addr_src['tcs'].config(text=src)

    @staticmethod
    def _ram(s, what):
        try:
            v = int(s.strip(), 16)
        except ValueError:
            raise ValueError(f'the {what} address must be hex, e.g. 0xFFFF7100 (got "{s.strip()}")')
        if not core.ECU_RAM[0] <= v < core.ECU_RAM[1]:
            raise ValueError(f'the {what} address 0x{v:08X} is not in the ECU\'s RAM (FFFF0000-FFFFBFFF)')
        return v

    def tcs_values(self):
        """-> {'TCSA','TCSM','TCSV'} from the TCS boxes, None if empty; raises ValueError if filled in wrongly"""
        a, m, v = (self.addr[k].get().strip() for k in ('tcs', 'tcsm', 'tcsv'))
        if not (a or m or v): return None
        addr = self._ram(a, 'TCS byte')
        try:
            mask, val = int(m or 'x', 16), int(v or 'x', 16)
        except ValueError:
            raise ValueError('the TCS mask and "off" value must be hex bytes, e.g. 08 and 08')
        if not (0 < mask <= 0xFF and 0 <= val <= 0xFF) or val & ~mask:
            raise ValueError('the TCS mask must be 01-FF and the "off" value must only use bits of the mask')
        return {'TCSA': addr, 'TCSM': mask, 'TCSV': val}

    def tcs_changed(self):
        """the sport-mode option is available while the TCS boxes hold a valid TCS byte"""
        if not hasattr(self, 'ov_sport_chk') or getattr(self, '_filling', False): return
        try:
            tc = self.tcs_values()
        except ValueError:
            tc = None
        self.ov_sport_chk.config(state='normal' if tc else 'disabled')
        if not tc: self.ov_sport.set(False)
        self.ov_sport_note.config(text=(f'Uses the TCS byte 0x{tc["TCSA"]:08X} from the addresses box above. Sport mode starts OFF at '
                                         'every key-on; TCS off always allows the crackle.') if tc else
                                        'Needs the TCS byte in the addresses box above (find it with the TCS button step in tab 1).')

    def entered_addresses(self):
        """-> (A with the clutch / brake from the boxes, TCS dict or None); raises ValueError on a bad entry"""
        A = dict(self.A)
        A['clutch'] = self._ram(self.addr['clutch'].get(), 'clutch switch')
        A['brake'] = self._ram(self.addr['brake'].get(), 'brake switch')
        return A, self.tcs_values()

    def remember_entered(self, A, tcs):
        """remember addresses typed in by hand (the car check remembers its own)"""
        cal = A['cal']; mem = core.remembered_switches(cal); base = core.AD.for_cal(cal)
        cur = (mem['clutch'], mem['brake']) if mem else (base['clutch'], base['brake'])
        if (A['clutch'], A['brake']) != cur:
            core.remember_switches(cal, A['clutch'], A['brake'], source='entered')
            self.log_to(self.log1, f'Remembered for {cal}: clutch 0x{A["clutch"]:08X}, brake 0x{A["brake"]:08X} (entered by hand).')
        tc = core.remembered_tcs(cal)
        now = (tcs['TCSA'], tcs['TCSM'], tcs['TCSV']) if tcs else None
        if tcs and now != self.tcs_file and (not tc or (tc['addr'], tc['mask'], tc['val']) != now):
            core.remember_tcs(cal, tcs['TCSA'], tcs['TCSM'], tcs['TCSV'], source='entered')
            self.log_to(self.log1, f'Remembered for {cal}: TCS byte 0x{tcs["TCSA"]:08X} (entered).')

    def ov_lam_ford(self):
        for var, v in zip(self.ov_lam, core.OV.ARR_DEFAULTS['LAM']): var.set(f'{v:.2f}')

    def ov_lam_values(self):
        lo, hi = core.OV.LAM_MIN, core.OV.LAM_MAX
        try:
            vals = [float(v.get()) for v in self.ov_lam]
        except ValueError:
            raise ValueError('the overrun lambda values must be numbers, e.g. 0.92')
        bad = [v for v in vals if not lo - 1e-9 <= v <= hi + 1e-9]
        if bad:
            raise ValueError(f'overrun lambda must be between {lo:.2f} and {hi:.2f} (got {", ".join(f"{v:g}" for v in bad)})')
        return vals

    # slider = the recommended range; the table takes 0-500 ms (the code's own limits)
    CD_MIN_MS, CD_MAX_MS, CD_DEFAULT_MS = 50, 400, 150
    DECEL_MAX = 40                                               # slider top, km/h/s (0 = blip on every braked downshift)

    def decel_moved(self, v):
        self.rv_decel.set(round(float(v)))

    def cd_moved(self, v):
        """slider moved: snap to 10 ms"""
        self.rv_cd.set(min(self.CD_MAX_MS, max(self.CD_MIN_MS, round(float(v) / 10) * 10)))

    def slider_labels(self, *_):
        x, ms, calls = float(self.rv_decel.get()), float(self.rv_cd.get()), self.cd_calls()
        self.rv_decel_lbl.config(text='off (every)' if x == 0 else f'{round(x, 2):g} km/h/s')
        snap = round(ms / 10) * 10                                     # what the slider was set to: the file counts in 5.5 ms calls
        ms = snap if round(snap / core.RV.CALL_MS) == calls else round(ms)
        odd = not core.RV.CD_REC_MIN <= calls <= core.RV.CD_REC_MAX    # set in the table, outside the slider's range
        self.rv_cd_lbl.config(text=f'{ms} ms' + '*' * odd)
        self.rv_cd_note.config(text=f'* {ms} ms was set in the table, outside the recommended {self.CD_MIN_MS}-{self.CD_MAX_MS} ms. '
                                    'It is kept as it is unless you move the slider.' if odd else '')
        if odd: self.rv_cd_note.grid()
        else: self.rv_cd_note.grid_remove()

    def cd_calls(self):
        return max(core.RV.CD_MIN, min(core.RV.CD_MAX, round(float(self.rv_cd.get()) / core.RV.CALL_MS)))

    # the patch tab's settings and the file: tables of the patches can also be changed in tab 3
    def tk_vars(self):
        """every box, number and slider of the window: {Tcl name: value as text}"""
        x = self.tk.splitlist(self.tk.eval('set r {}; foreach n [info globals PY_VAR*] {if {![array exists ::$n]} {lappend r $n [set ::$n]}}; set r'))
        return dict(zip(map(str, x[::2]), map(str, x[1::2])))

    def form_filled(self):
        """the settings now show the open file"""
        self.filled = bytes(self.rom), self.tk_vars()
    filled = None

    def follow_file(self):
        """tables were changed since the settings were filled: show what the file has now, except where you changed the setting here"""
        if not self.rom or not self.A or not self.filled or bytes(self.rom) == self.filled[0]: return
        rom, shown = self.filled; now, groups = self.tk_vars(), self.grp_saved
        def fill(b): self.set_defaults(core.state(bytearray(b), self.A)); return self.tk_vars()
        old, new = fill(rom), fill(self.rom)
        moved = {n: v for n, v in new.items() if old.get(n) != v}
        want = {n: moved[n] if n in moved and v == shown.get(n) else v for n, v in now.items()}
        for _ in range(8):                                             # more than once: a box can change others
            off = {n: v for n, v in want.items() if self.tk.eval(f'set ::{n}') != v}
            if not off: break
            for n, v in off.items(): self.tk.globalsetvar(n, v)
        self.grp_saved = groups; self.filled = bytes(self.rom), {**shown, **moved}
        if hasattr(self, 'deps_apply'): self.deps_apply()

    INSTALLED = (('live tuning', 'ltune'), ('ignition cut', 'igncut'), ('rev-match', 'revmatch'), ('overrun', 'overrun'),
                 ('rotational idle', 'rotidle'), ('traction control', 'tc'), ('OBD live data', 'obdpid'), ('flat-shift extras', 'fsx'),
                 ('launch pops', 'lcpop'), ('shift controller', 'shiftctl'), ('flames', 'flames'), ('heat guard', 'heatguard'),
                 ('torque reserve', 'sparkres'), ('drive control', 'drivectl'), ('torque-demand pedal', 'tqd'), ('injector learning', 'injl'),
                 ('live switches', 'livesw'), ('95 / 99 octane maps', 'multimap'), ('ghost cam', 'ghostcam'), ('fan override', 'fanctl'),
                 ('fuel cutoff switch', 'crankcut'), ('engine care', 'enginecare'), ('temperature gauge', 'tempgauge'))      # name, key in core.state

    def load_rom(self, path):
        self.saved_paths.append(path)
        try:
            rom = core.read_rom(path)
        except (OSError, ValueError) as e:
            self.drop1.show(str(e), ok=False); return
        cal, A = core.guess_cal(rom)
        self.rom, self.rom_path, self.A, self.cal = rom, path, A, cal
        self.current_file = path
        name = os.path.basename(path)
        gb = core.AD.gearbox(rom)
        if gb and not gb['manual']:
            self.A = None; self.fill_addresses()
            self.drop1.show(f'{name}\nCalibration {cal}: this is an AUTOMATIC ({gb["name"]}). The patches are for manual gearboxes only.', ok=False)
            self.btn_save.config(state='disabled'); self.btn_defs.config(state='disabled'); self.info1.config(text='')
            self.editor.rom_loaded(); return
        if not A:
            self.A = None; self.fill_addresses()
            self.drop1.show(f'{name}\nCalibration {cal or "unknown"} is not one of the {len(core.AD.known())} calibrations NC Patcher '
                            'knows. It can be ported with tools/port.py (see docs/porting.md).', ok=False)
            self.btn_save.config(state='disabled'); self.btn_defs.config(state='disabled'); self.info1.config(text='')
            self.editor.rom_loaded(); return
        st = core.state(rom, A)
        self.drop1.show(f'{name}\nCalibration {cal}' + (f' - {gb["name"]}' if gb else '') +
                        ('' if A.get('verified_on_car') else '  (ported)'))
        inst = [n for n, k in self.INSTALLED if st.get(k)]
        self.info1.config(text=('Already installed: ' + ', '.join(inst) + ' - current settings loaded below.') if inst
                          else 'No patches installed yet (a stock or tuned ROM).')
        self.set_defaults(st)
        bad = core.old_timing(rom, st); coil = core.igncut_method(rom, A) == 'coil' and not st.get('cutchain')
        if bad or coil:
            messagebox.showwarning(APP, 'This file was patched with an older version that has a fault:\n\n'
                                   + (f'- Wrong spark timing: {", ".join(bad)}. The spark is advanced where it should be retarded, '
                                      'which can make the engine knock.\n' if bad else '')
                                   + ('- The ignition cut uses the coil hook, which does not cut on LFJ1EE: rev limiter, launch control '
                                      'and flat shift may not hold the revs.\n' if coil else '')
                                   + '\nTo fix it: keep the same patches ticked, press "Save patched file...", and flash the new file. '
                                     'Your settings are kept.')
        if st.get('cutchain'): self.cut_method.set('chain')                 # the file's own cut method (an old coil-hook
        elif core.igncut_method(rom, A) == 'dwell': self.cut_method.set('dwell')   # cut keeps the default: it never cut)
        self.addons_for(A)
        rv_ok = core.rev_offered(A)
        self.rv_chk.config(state='normal' if rv_ok else 'disabled')
        if not rv_ok: self.rv_on.set(False)
        cs_ok = core.CS_ON and rv_ok and core.RV.clutchslip_available(A)                 # needs the CAN wheel-speed buffer
        self.rv_cs_chk.config(state='normal' if cs_ok else 'disabled')
        if not cs_ok: self.rv_cs.set(False)
        self.rv_note.config(text='' if rv_ok else 'Rev-match is not available for this calibration: it runs only with the shift '
                                                  'controller, which this calibration can\'t take (see docs/calibrations.md).')
        ov_ok = core.OV_ON and core.overrun_available(A)
        self.ov_chk.config(state='normal' if ov_ok else 'disabled')
        if not ov_ok:
            self.ov_on.set(False)
            self.ov_note.config(text='Overrun is not available for this calibration.')
        ri_ok = bool(A.get('coil_sched') and A.get('coil_lit'))
        self.ri_chk.config(state='normal' if ri_ok else 'disabled')
        if not ri_ok:
            self.ri_on.set(False)
            self.ri_note.config(text='Rotational idle is not available for this calibration: it needs the per-cylinder '
                                     'COP coil-scheduler addresses (coil_sched / coil_lit).')
        else:
            self.ri_note.config(text=self.ri_note_default)
        tc_ok = core.tc_available(A)
        if not core.TC_ON:                                  # withdrawn: only offer to remove it from a file that has it
            self.tc_chk.config(state='normal' if st['tc'] else 'disabled')
            self.tc_note.config(text=self.tc_note_default + ('' if st['tc'] else ' This file doesn\'t have it.'))
        else:
            self.tc_chk.config(state='normal' if tc_ok else 'disabled')
            if not tc_ok: self.tc_on.set(False)
            tq_ok = tc_ok and core.TC.tq_supported(rom, A)
            self.tc_tq_chk.config(state='normal' if tq_ok else 'disabled')
            if not tq_ok: self.tc_tq.set(False)
            self.tc_note.config(text=self.tc_note_default if tc_ok else 'Traction control is not available for this calibration: it '
                                'runs from the same place in the throttle software as rev-match (see docs/calibrations.md).')
        ob_ok = core.obdpid_available(rom, A)
        self.ob_chk.config(state='normal' if ob_ok else 'disabled')
        if not ob_ok: self.ob_on.set(False)
        self.ob_note.config(text=self.ob_note_default if ob_ok else 'OBD live data is not available for this calibration: its '
                            'OBD-II code is laid out differently from the ones NC Patcher knows.')
        self.btn_save.config(state='normal'); self.btn_defs.config(state='normal')
        self.log_to(self.log1, f'Loaded {name}: {cal}.')
        self.editor.rom_loaded(); self.form_filled()

    def put_back(self, changes):
        """{offset: byte} into the open file, as an edit that is not saved yet"""
        if not changes: return
        ed = self.editor
        for i, b in changes.items(): self.rom[i] = b
        ed.edited = {t.name for t in (ed.D.tables if ed.D else ()) if any(self.rom[s:e] != ed.base[s:e] for s, e in ed.spans(t))} or {'other data'}
        ed.btn_save.config(state='normal'); ed.find_diffs(); ed.fill_tree(); ed.draw()

    def reload_rom(self):
        """the open file again (its addresses changed), with the table edits that are not saved yet"""
        edits = {i: b for i, (a, b) in enumerate(zip(self.editor.base, self.rom)) if a != b} if self.editor.edited else {}
        self.load_rom(self.rom_path); self.put_back(edits)

    IG_NAMES = {'LAUNCH': 'Launch control RPM', 'FS': 'Flat-shift RPM', 'RET': 'Timing retard while cutting', 'OFS': 'Cut below RPM Fuel Cut by',
                'FSAPP': 'Flat shift needs pedal above', 'VSPLIT': 'Launch / flat-shift split speed', 'HYST': 'Hysteresis'}

    def _ig_values(self):
        out = {}
        for k, v in self.ig_vars.items():
            lo, hi = {**core.IG.LIMITS, **core.IG.OH_LIMITS}[k]
            try: out[k] = float(v.get().replace(',', '.'))
            except ValueError: raise ValueError(f'ignition cut: "{self.IG_NAMES[k]}" must be a number')
            if not lo <= out[k] <= hi: raise ValueError(f'ignition cut: "{self.IG_NAMES[k]}" must be {lo:g} to {hi:g}')
        return patchrm.unrounded(out, core.state(self.rom, self.A).get('ig'))

    def save_patched(self):
        if not self.rom: return
        try:
            A, tcs = self.entered_addresses()
            ig = self._ig_values() if self.ig_on.get() else None
            rv = None
            if self.rv_on.get():
                rv = {'EN': 1.0 if self.rv_en.get() else 0.0, 'UPEN': 1.0 if self.rv_up.get() else 0.0, 'ASEN': 1.0 if self.rv_as.get() else 0.0,
                      'TGEN': 1.0 if self.rv_sw.get() else 0.0, 'CSEN': 1.0 if self.rv_cs.get() else 0.0, 'CDLY': self.cd_calls(), 'BRK': A['brake'],
                      'MINDEC': max(0.0, float(self.rv_decel.get()))}
            ov = None
            if self.ov_on.get():
                try:
                    dur = float(self.ov_dur.get())
                except ValueError:
                    raise ValueError('the overrun duration must be a number of seconds')
                ov = {'EN': 1.0 if self.ov_en.get() else 0.0, 'STR': round(float(self.ov_str.get())), 'DUR': dur,
                      'LAM': self.ov_lam_values(), 'SPEN': 1.0 if self.ov_sport.get() else 0.0}
                if self.ov_sport.get() and not tcs:
                    raise ValueError('sport mode needs the TCS byte in the addresses box (find it with the TCS button step in tab 1)')
                if tcs: ov.update(tcs)
            tc = False if (not core.TC_ON and self.tc_rm.get()) else None
            ri = None
            if self.ri_on.get():
                try:
                    ri = {k: float(v.get()) for k, v in self.ri_vars.items()}
                except ValueError:
                    raise ValueError('the rotational-idle settings must be numbers')
                labels = dict(TARGET='Target RPM', AIRPED='Air %', PERIOD='Period', NCUT='Cuts per period', MAXT='Max time')
                for k, val in ri.items():
                    lo, hi = core.RI.LIMITS[k]
                    if not lo <= val <= hi:
                        raise ValueError(f'rotational idle: {labels[k]} must be {lo:g}-{hi:g} (got {val:g})')
                ri['EN'] = 1.0 if self.ri_en.get() else 0.0
                if self.ri_en.get() and not tcs and not (getattr(self, 'lsw_on', None) and self.lsw_on.get()):   # live switches trigger it
                    raise ValueError('rotational idle needs the TCS byte in the addresses box (find it with the TCS button step in tab 1)')
                if tcs: ri.update(tcs)
            if core.TC_ON and self.tc_on.get():
                try:
                    tc = {k: float(v.get()) for k, v in self.tc_vars.items()}
                except ValueError:
                    raise ValueError('the traction-control settings must be numbers')
                for k, val in tc.items():
                    lo, hi = core.TC.LIMITS[k]
                    if not lo <= val <= hi:
                        raise ValueError(f'traction control: {dict(SLIPKMH="slip allowed (km/h)", SLIPPCT="slip allowed (% of speed)", PMIN="pedal")[k]} must be '
                                         f'{lo:g}-{hi:g} (got {val:g})')
                tc['EN'] = 1.0 if self.tc_en.get() else 0.0
                if core.TC.tq_sites(A): tc['TQEN'] = 1.0 if self.tc_tq.get() else 0.0
            ob = True if self.ob_on.get() else None
            # nothing ticked: every patch is taken out (patchrm), leaving the factory code, romdrop and your table edits
            rom = bytearray(self.rom)
            method = self.cut_method.get()
            s = core.settings(); s['cut_method'] = method; core.save_settings(s)
            if hasattr(self, 'cutchain_st'): self.cutchain_st['want'] = method == 'chain' if ig is not None or patchrm.removing() else None
            if self.editor.edited: core.after_edit(rom, A)                             # tables changed in tab 3 and not saved there
            notes = core.patch(rom, A, ig, rv, ov, tc, rotidle=ri, obd=ob, cut='dwell' if method == 'dwell' else 'coil')
            if method == 'dwell' and A.get('coil_lit'): A = core.dwell_addrs(A)        # the emulators test that build
            st = core.state(rom, A); rest = [n for n, k in self.INSTALLED if st.get(k) and k != 'ltune']
            if st.get('ltune') is not None and rest: raise ValueError('live tuning is a tuning file on its own, and this file would also have: '
                                                                      + ', '.join(rest) + '. Untick live tuning, or the other patches.')
        except Exception as e:
            messagebox.showerror(APP, f'Could not patch this file:\n\n{e}'); return
        asked = (('Brap / smart flat shift', st.get('fsx'), self.fsx_ben.get() or self.fsx_smen.get()), ('Launch pops', st.get('lcpop'), self.pop_on.get()),
                 ('Flames', st.get('flames'), self.fl_on.get()),
                 ('Live switches', st.get('livesw'), self.lsw_on.get()), ('95 / 99 octane maps', st.get('multimap'), self.mm_on.get()),
                 ('Torque reserve and fast spark', st.get('sparkres'), hasattr(self, 'srs_on') and self.srs_on.get()),
                 ('Ghost cam', st.get('ghostcam'), hasattr(self, 'gc_on') and self.gc_on.get()))
        left = [n for n, have, want in asked if want and not have]
        if left and not messagebox.askokcancel(APP, 'Not added to the file: ' + ', '.join(left) + '.\n\n' +
                                               ('\n'.join(n for n in notes if ' not ' in n) or 'What they need is not ticked (see the line under each one).') +
                                               '\n\nSave the file without them?'): return
        tests = (['igncut_emu.py'] if ig is not None or st['igncut'] else []) + \
                (['revemu.py'] if st['revmatch'] else []) + (['overrun_emu.py'] if st['overrun'] else []) + \
                (['rotidle_emu.py'] if st['rotidle'] else []) + \
                (['tc_emu.py'] if st['tc'] else []) + (['obdpid_emu.py'] if st['obdpid'] else [])
        self.log_to(self.log1, f'Addresses: clutch 0x{A["clutch"]:08X}, brake 0x{A["brake"]:08X}'
                               + (f', TCS 0x{tcs["TCSA"]:08X} (mask {tcs["TCSM"]:02X}, off {tcs["TCSV"]:02X})' if tcs else '') + '.')
        self.log_to(self.log1, 'Patched in memory: ' + '; '.join(notes) + '. Running the emulator tests...')
        self.btn_save.config(state='disabled', text='Testing...')          # the emulators take a few seconds: keep the window live
        self.progress(0.02, 'Saving patched file: running the emulator tests')
        core.EMU_PROGRESS = lambda i, n, t: self.ui(self.progress, 0.05 + 0.9 * i / max(n, 1),
                                                     f'Saving patched file: test {i + 1} of {n} ({t})' if t else
                                                     'Saving patched file: final checks')
        def done(res, err):
            core.EMU_PROGRESS = None; self.saving = False
            self.btn_save.config(state='normal', text='Save patched file...')
            if err or not all(v[0] == 'ALL PASS' for v in (res or {}).values()):
                self.progress(None, 'Not saved: the emulator tests failed' if not err else 'Not saved')
            else:
                self.progress(0.95, 'Tests passed: choose where to save')
            if err: messagebox.showerror(APP, f'The emulator tests could not run - the file was NOT saved:\n\n{err}'); return
            self._finish_save(rom, A, tcs, res, opened, start, path)
        opened, start, path = self.rom, bytes(self.rom), self.rom_path       # what this save is for: the tests take a while
        self.saving = True
        self.work(core.emulate, bytes(rom), A, tests, done=done)
    saving = False                                             # the tests before a save are running

    def _finish_save(self, rom, A, tcs, res, opened, start, path):
        for t, (last, fails) in res.items(): self.log_to(self.log1, f'  {t}: {last}' + (f'  {fails[:3]}' if fails else ''))
        if not all(v[0] == 'ALL PASS' for v in res.values()):
            messagebox.showerror(APP, 'The emulator tests failed - the file was NOT saved.'); return
        p = filedialog.asksaveasfilename(title='Save patched ECU file (the open file\'s name saves over it)',
                                         initialfile=os.path.basename(path),
                                         initialdir=os.path.dirname(path), defaultextension='.bin', filetypes=[('ECU files', '*.bin')])
        if not p: self.progress(None, 'Not saved'); return
        try:
            b = core.save_rom(p, rom)
        except OSError as e:
            self.progress(None, 'Not saved'); messagebox.showerror(APP, f'Could not save the file:\n\n{e}'); return
        if b: self.log_to(self.log1, f'Old version kept as {b}')
        self.saved_paths.append(p)
        self.log_to(self.log1, f'Saved {p}'); self.progress(1.0, f'Saved {os.path.basename(p)}')
        if self.rom is opened:  # the patched file is now the open one: a table edit saved later keeps the patches
            late = {i: b for i, (a, b) in enumerate(zip(start, self.rom)) if a != b}           # edited while the tests ran
            self.load_rom(p); self.put_back(late)
        elif os.path.abspath(p) == os.path.abspath(self.rom_path) and not self.editor.edited: self.load_rom(p)
        self.remember_entered(A, tcs)
        messagebox.showinfo(APP, f'Saved:\n{p}\n\nNext: flash it in the Flash tab, or with NC Flash:\n1. Click "Show the new tables in NC Flash" (once).\n'
                                 '2. Open the file in NC Flash, check the settings, and do a FULL flash the first time.\n'
                                 '3. Test one feature at a time, with a datalog.')

    def add_defs(self):
        if not self.A: return
        if not core.defs_source(self.A):
            messagebox.showerror(APP, 'No table definitions for this calibration.'); return
        p = core.ncflash_definition(self.A['cal'])
        if not p:
            p = filedialog.askopenfilename(title=f'Find the {self.A["cal"]} definition file (NC Flash or EcuFlash)', filetypes=[('Definition', '*.xml')])
            if not p: return
        if not messagebox.askokcancel(APP, f'Add the patch tables to:\n{p}\n\nClose NC Flash / EcuFlash first. A backup (.bak) is made next to the file.'):
            return
        ok, msg = core.add_definitions(p, self.A)
        self.log_to(self.log1, msg)
        (messagebox.showinfo if ok else messagebox.showerror)(APP, msg[-1200:])

    # ------------------------------------------------------------------ tab 1: check my car (guided)
    def build_tab3(self):
        outer = self.t3
        self.log3 = T.text(outer, height=6, state='disabled'); self.log3.pack(side='bottom', fill='x', padx=px(8), pady=px(4))
        self.scroll3 = ScrollArea(outer); self.scroll3.pack(fill='both', expand=True)
        t = self.scroll3.inner
        intro = ttk.Label(t, text='Start here: this finds the RAM bytes your ECU uses for the clutch and brake switches, which the patches '
                                  'need. Connect with a J2534 interface (OBDX, Tactrix OpenPort, ...) or an ELM327 adapter (vLinker, OBDLink, ...). This tab only READS from the ECU - '
                                  'it never writes or flashes.', wraplength=px(860))
        intro.pack(anchor='w', **PAD); autowrap(intro, t)
        gd = tk.Frame(t, bg=T.SURFACE, highlightthickness=1, highlightbackground=T.ACCENT, highlightcolor=T.ACCENT)
        gd.pack(fill='x', padx=px(8), pady=px(4))
        self.guide_lbl = tk.Label(gd, text='', bg=T.SURFACE, fg=T.TEXT, justify='left', anchor='w', wraplength=px(640),
                                  font=('Segoe UI Semibold', 10))
        self.guide_lbl.pack(side='left', fill='x', expand=True, padx=px(10), pady=px(8))
        self.guide_next = ttk.Button(gd, text='Go to tab 2', style='Accent.TButton', command=self.guide_go)
        self.guide_skip = ttk.Button(gd, text='Skip - no interface', command=self.guide_skip_check)
        f = ttk.Frame(t); f.pack(fill='x', padx=px(8))
        self.conn_lbl = ttk.Label(f, text='Not connected - connect with the bar at the bottom of the window.',
                                  wraplength=px(860)); self.conn_lbl.grid(row=1, column=0, columnspan=3, sticky='w', **PAD)
        g = ttk.LabelFrame(t, text='Pedal check: confirms which RAM bytes are the brake and clutch switches'); g.pack(fill='x', padx=px(8), pady=px(6))
        ttk.Label(g, text='Ignition on, engine off. Press each button and do what it says; each capture takes a few seconds.',
                  wraplength=px(840)).grid(row=0, column=0, columnspan=5, sticky='w', **PAD)
        self.snap_btns = {}
        for i, (k, txt) in enumerate((('none1', '1. No pedals pressed'), ('brake', '2. HOLD the brake'),
                                      ('none2', '3. No pedals again'), ('clutch', '4. HOLD the clutch'))):
            b = ttk.Button(g, text=txt, command=lambda k=k: self.capture(k), state='disabled'); b.grid(row=1, column=i, **PAD)
            self.snap_btns[k] = b
        self.btn_analyse = ttk.Button(g, text='Analyse', command=self.analyse, state='disabled'); self.btn_analyse.grid(row=1, column=4, **PAD)
        self.prog3 = ttk.Progressbar(g, mode='determinate', length=px(300)); self.prog3.grid(row=2, column=0, columnspan=3, sticky='w', **PAD)
        self.btn_confirm = ttk.Button(g, text='Use these addresses', command=self.save_switches, state='disabled')
        self.btn_confirm.grid(row=2, column=3, columnspan=2, sticky='e', **PAD)
        self.found_lbl = ttk.Label(g, text='', wraplength=px(840)); self.found_lbl.grid(row=3, column=0, columnspan=5, sticky='w', **PAD)
        k = ttk.LabelFrame(t, text='Optional - TCS button, for overrun "sport mode"'); k.pack(fill='x', padx=px(8), pady=px(6))
        tcs_help = ttk.Label(k, text='Ignition ON, engine OFF, parked. Capture with TCS on (normal), then press '
                                     'the DSC button ONCE (TCS OFF light on) and capture again. Keep switching back and forth: '
                                     'at least 3 captures of each, alternating. More captures make it surer.', wraplength=px(840))
        tcs_help.grid(row=0, column=0, columnspan=4, sticky='w', **PAD); autowrap(tcs_help, k)
        self.tcs_btns = {'tcs_on': ttk.Button(k, text='Capture: TCS ON (normal)', command=lambda: self.capture('tcs_on'), state='disabled'),
                         'tcs_off': ttk.Button(k, text='Capture: TCS OFF (pressed once)', command=lambda: self.capture('tcs_off'), state='disabled')}
        self.tcs_btns['tcs_on'].grid(row=1, column=0, **PAD); self.tcs_btns['tcs_off'].grid(row=1, column=1, **PAD)
        self.btn_tcs_find = ttk.Button(k, text='Find the TCS byte', command=self.analyse_tcs, state='disabled'); self.btn_tcs_find.grid(row=1, column=2, **PAD)
        self.btn_tcs_use = ttk.Button(k, text='Use it', command=self.save_tcs, state='disabled'); self.btn_tcs_use.grid(row=1, column=3, **PAD)
        self.tcs_lbl = ttk.Label(k, text='', wraplength=px(840)); self.tcs_lbl.grid(row=2, column=0, columnspan=4, sticky='w', **PAD)
        autowrap(self.tcs_lbl, k)
        self.tcs_snaps = {'tcs_on': [], 'tcs_off': []}; self.tcs_seq = []; self.tcs_found = None
        self.found = {}; self.guide_target = None; self.A3 = None
        self.refresh_devices()
        self.guide('start')

    # ---- the guide: one instruction at a time, with the button to press highlighted
    GUIDE = {
        'connect': 'Step 1 of 7 - Plug your J2534 interface or ELM327 adapter into the OBD port under the dash and turn the '
                   'ignition ON (engine OFF). Choose it below and press Connect.\n\nELM327 on a USB cable: it is in the list as '
                   '"ELM327 - USB (COM...)". Not there? Plug it into the PC; if it still isn\'t, install its USB driver. '
                   'ELM327 over Bluetooth: pair it in Windows first.',
        'none1': 'Step 2 of 7 - Feet off all the pedals. Press "1. No pedals pressed" and keep still until the bar is full.',
        'brake': 'Step 3 of 7 - HOLD the brake pedal down, press "2. HOLD the brake", and keep holding until the bar is full.',
        'none2': 'Step 4 of 7 - Let go of the brake. Press "3. No pedals again".',
        'clutch': 'Step 5 of 7 - HOLD the clutch pedal down, press "4. HOLD the clutch", and keep holding until the bar is full.',
        'analyse': 'Step 6 of 7 - Let go of the clutch and press Analyse.',
        'use': 'Step 7 of 7 - Check the result under the buttons, then press "Use these addresses". They are remembered '
               'for this calibration and used when you patch your file in tab 2.',
    }

    def guide(self, step):
        """show the instruction for a step and highlight the button to press"""
        buttons = {'connect': self.btn_conn, 'analyse': self.btn_analyse, 'use': self.btn_confirm, **self.snap_btns}
        for k, b in buttons.items():
            b.config(style='Accent.TButton' if k == step else 'TButton')
        self.guide_next.pack_forget(); self.guide_skip.pack_forget()
        if step == 'start':
            mem = core.settings().get('switches') or {}
            if mem:
                done = lambda own: '; '.join(f'{c}: clutch {v["clutch"]}, brake {v["brake"]} ({v.get("checked", "")})' for c, v in mem.items()
                                             if (v.get('source') == 'entered') == own)
                text = '. '.join(t + done(own) for t, own in (('Already checked on your car - ', False), ('Entered by hand, not checked on the car - ', True)) if done(own))
                text = (f'{text}. Go to tab 2 to patch your ECU file, or follow the steps '
                        'again to re-check.\n\n' + self.GUIDE['connect'])
                self.guide_target = self.t1; self.guide_next.config(text='Go to tab 2')
                self.guide_next.pack(side='right', padx=px(8), pady=px(8))
            else:
                text = 'Welcome to NC Patcher. First, find your clutch and brake switches on the car (about 2 minutes).\n\n' + self.GUIDE['connect']
                self.guide_skip.pack(side='right', padx=px(8), pady=px(8))
            self.btn_conn.config(style='Accent.TButton')
        elif step == 'done':
            c, b = self.found['clutch'], self.found['brake']
            if self.A3:
                text = (f'Done - clutch 0x{c:08X} and brake 0x{b:08X} are remembered for {self.ecu_cal}.\n\n'
                        f'Next: go to tab 2 and drop your {self.ecu_cal} ECU file (read with NC Flash). The patches will use '
                        'these addresses.')
                self.guide_target = self.t1; self.guide_next.config(text='Go to tab 2')
            else:
                text = (f'Done - clutch 0x{c:08X} and brake 0x{b:08X} are remembered for {self.ecu_cal}.\n\n'
                        f'{self.ecu_cal} is not one of the calibrations NC Patcher knows (automatics aren\'t supported). '
                        'A manual calibration can be ported with tools/port.py - see docs/porting.md.')
                self.guide_target = None
            if self.guide_target is not None: self.guide_next.pack(side='right', padx=px(8), pady=px(8))
        elif step == 'notfound':
            text = ('The clutch and brake could not both be found. Make sure the ignition is on and hold each pedal fully down '
                    'for the whole capture, then start again from step 2.')
            buttons['none1'].config(style='Accent.TButton')
        else:
            text = self.GUIDE[step]
        self.guide_lbl.config(text=text)

    def guide_next_capture(self):
        for k in ('none1', 'brake', 'none2', 'clutch'):
            if k not in self.snaps: return self.guide(k)
        self.guide('analyse')

    def guide_go(self):
        if self.guide_target is not None: self.nb.select(self.guide_target)

    def guide_skip_check(self):
        if not messagebox.askokcancel(APP, 'Skip the car check?\n\nThe patches then use the usual addresses for your calibration, '
                                           'which have not been checked on your car. You can come back to tab 1 at any time.'):
            return
        s = core.settings(); s['guide_done'] = True; core.save_settings(s)
        self.guide('start'); self.nb.select(self.t1)

    def attach_addons(self):
        """the features that live in their own modules. Order matters: each wraps core.patch, the last one outermost"""
        nb = self.nb
        obdxwin.install(self); elm327.install(self)
        try:                                                   # the Flash tab: comes with the released program, not in this repository
            import ownflash
            self.t_own = ttk.Frame(nb); nb.add(self.t_own, text=' Flash ')
            self.ownflash = ownflash.OwnFlashTab(self, self.t_own, px, PAD, T)
            nb.bind('<<NotebookTabChanged>>', lambda e: self.ownflash.refresh()
                    if nb.select() == str(self.t_own) else None, add='+')
        except ImportError:
            pass
        patchrm.attach(self)                                   # first: innermost
        fsplus.attach(self)
        tcprof.attach(self)                                    # TC launch profile
        tqdemand.attach(self)                                  # torque-demand pedal
        tqlog.attach(self); tqmap.attach(self); injlearn.attach(self)   # ECU torque PIDs, torque map, injector learning
        vdyno.attach(self)
        lcpop.attach(self)                                     # launch pops (before cutchain)
        shiftctl.attach(self)
        flames.attach(self)                                    # after shiftctl, before heatguard
        heatguard.attach(self)
        cutchain.attach(self)                                  # before livesw
        sparkres.attach(self)                                  # torque reserve and fast spark (after cutchain)
        try:                                                   # drive control (Ford burble, pedal smoothing, fuel-cut return)
            import drivectl
            drivectl.attach(self)
        except ImportError:
            drivectl = None
        self.cut_rb['chain'].grid()
        if core.settings().get('cut_method', 'chain') == 'chain': self.cut_method.set('chain')
        livetune.attach(self)                                  # a tuning file on its own
        livesw.attach(self)                                    # after every patch above
        lcpop.attach_live(self); heatguard.attach_live(self)
        flames.attach_live(self)
        if drivectl: drivectl.attach_live(self)
        multimap.attach(self)                                  # outside livesw
        crankcut.attach(self); crankcut.attach_live(self)      # fuel cutoff switch
        ghostcam.attach(self); ghostcam.attach_live(self)      # after crankcut
        fanctl.attach(self); fanctl.attach_live(self)          # after ghost cam
        enginecare.attach(self)                                # round every other fuel hook and PID
        tempgauge.attach(self)
        core.PL.attach_core(core)                              # last: outermost
        self.patch_notes()
        _sd = self.set_defaults                                # every add-on wraps it: the five patches' boxes follow
        def set_defaults(st=None):                             # their options after all of them
            self.grp_saved = {}; _sd(st); self.sync_groups()
        self.set_defaults = set_defaults
        _save = self.save_patched
        def save_patched(): self.follow_file(); _save()        # tables changed in tab 3 since the file was opened
        self.save_patched = save_patched; self.btn_save.config(command=save_patched)
        nb.bind('<<NotebookTabChanged>>', lambda e: nb.select() == str(self.t1) and self.follow_file(), add='+')
        for g in self.groups:
            for sec in self.group_members(g): sec.var.trace_add('write', lambda *_: self.sync_groups())
        self.sync_groups()
        w = min(px(1300), int(self.winfo_screenwidth() * 0.95))        # more tabs: keep the buttons at the top right clear of them
        self.geometry(f'{w}x{min(px(800), int(self.winfo_screenheight() * 0.9))}')
        self.addon_order = {}                                  # section -> its place among its neighbours
        for k in ADDON_SECTIONS:
            if k in self.sections: self.addon_order.setdefault(self.sections[k].master, [(w, w.pack_info()) for w in self.sections[k].master.pack_slaves()])

    def group_members(self, g):
        """the sections (options) inside the patch g, at any depth, that have their own box"""
        root = str(self.groups[g]) + '.'
        return [sec for sec in self.sections.values() if str(sec).startswith(root) and sec.var is not None and sec.chk is not None]

    def group_toggled(self, g):
        """the patch's box ticked or unticked by hand. Off: every option in it unticked, and what they (and the options
        elsewhere that need one of them) were is remembered. On: back as they were, or its main options (GROUP_MAIN)"""
        if self._grp_sync: return
        self._grp_sync = True
        try:
            boxes = [sec for sec in self.sections.values() if sec.var is not None and sec.chk is not None]
            if not self.grp_on[g].get():
                on = [sec for sec in boxes if sec.var.get()]
                for sec in self.group_members(g): sec.var.set(False)
                self.grp_saved[g] = [sec for sec in on if not sec.var.get()]
            else:
                want = self.grp_saved.pop(g, None) or [self.sections[k] for k in GROUP_MAIN[g] if k in self.sections
                                                       and self.sections[k].winfo_manager() and str(self.sections[k].chk.cget('state')) != 'disabled']
                for _ in range(2):                             # twice: an option comes after the one it needs
                    for sec in want: sec.var.set(True)
                if not self.groups[g].is_open: self.groups[g].toggle()
        finally:
            self._grp_sync = False
        self.sync_groups()

    def sync_groups(self):
        """a patch's box is ticked while any option in it is; a patch with no option for this calibration is not shown"""
        if self._grp_sync: return
        self._grp_sync = True
        try:
            for g, sec in self.groups.items():
                on = any(m.var.get() for m in self.group_members(g))
                if self.grp_on[g].get() != on: self.grp_on[g].set(on)
                vis = any(c.winfo_manager() for c in sec.sub.winfo_children())
                if vis and not sec.winfo_manager(): sec.pack(fill='x', padx=px(8), pady=(0, px(4)), **self.group_place(g))
                elif not vis and sec.winfo_manager(): sec.pack_forget()
        finally:
            self._grp_sync = False

    def group_place(self, g):
        """where the patch g goes when shown again: after the one before it that is shown, or before the next one"""
        keys = [k for k, _ in GROUPS]; i = keys.index(g)
        for k in reversed(keys[:i]):
            if self.groups[k].winfo_manager(): return {'after': self.groups[k]}
        for k in keys[i + 1:]:
            if self.groups[k].winfo_manager(): return {'before': self.groups[k]}
        return {'after': self.addr_box}

    def patch_notes(self):
        """a line on what each patch does at the top of its folder, and the patches that can't both be in one file:
        ticking one unticks the other (with a note when you ticked it yourself)"""
        import descriptions as D
        have = set(self.sections)
        for k, sec in self.sections.items(): sec.set_what(D.what(k, have))
        self._ticked = None
        for (ka, va), (kb, vb), why in D.CONFLICTS:
            if not (ka in have and kb in have and hasattr(self, va) and hasattr(self, vb)): continue
            for (kx, vx), (ky, vy) in (((ka, va), (kb, vb)), ((kb, vb), (ka, va))):
                x, y = getattr(self, vx), getattr(self, vy)
                def changed(*_, x=x, y=y, kx=kx, ky=ky, why=why):
                    if not (x.get() and y.get()): return
                    y.set(False)
                    if self._ticked == kx:
                        messagebox.showinfo(APP, f'{D.TITLES[ky][:1].upper() + D.TITLES[ky][1:]} is now unticked: it can\'t be used together '
                                                 f'with {D.TITLES[kx]} ({why}).')
                x.trace_add('write', changed)
                chk = self.sections[kx].chk
                if chk is not None:
                    chk.bind('<Button-1>', lambda e, kx=kx: setattr(self, '_ticked', kx), add='+')
                    chk.bind('<ButtonRelease-1>', lambda e: self.after_idle(lambda: setattr(self, '_ticked', None)), add='+')

    def addons_for(self, A):
        """show the add-ons' sections only for the calibrations they can go in (no file open: all of them)"""
        ok_of = {k: not A or bool(sys.modules[SECTION_MOD.get(k, k)].supported(A)) for k in ADDON_SECTIONS}
        show = {self.sections[k]: ok_of[k] for k in ADDON_SECTIONS if k in self.sections}
        for order in self.addon_order.values():
            if all(bool(w.winfo_manager()) == show[w] for w, _ in order if w in show): continue
            for w, _ in order: w.pack_forget()
            for w, info in order:
                if show.get(w, True): w.pack(**info)
        cc = not A or cutchain.supported(A)
        self.cut_rb['chain'].pack_forget()
        if cc: self.cut_rb['chain'].grid()
        elif self.cut_method.get() == 'chain': self.cut_method.set('dwell')
        for k in ADDON_SECTIONS:
            if not ok_of[k] and k in self.sections and self.sections[k].var is not None: self.sections[k].var.set(False)
        self.sync_groups()

    # ------------------------------------------------------------------ bottom bar: connection + progress
    def _build_bottom_bar(self):
        bar = tk.Frame(self, bg=T.SURFACE, highlightbackground=T.BORDER, highlightthickness=1)
        bar.pack(side='bottom', fill='x')
        self.bottom = bar
        right = tk.Frame(bar, bg=T.SURFACE); right.pack(side='right', padx=px(8), pady=px(5))
        self.prog = ttk.Progressbar(right, maximum=1.0, length=px(200), mode='determinate')
        self.prog.pack(side='right')
        self.prog_lbl = tk.Label(right, text='', bg=T.SURFACE, fg=T.MUTED, font=T.FONT, anchor='e', width=34)
        self.prog_lbl.pack(side='right', padx=(0, px(8)))
        left = tk.Frame(bar, bg=T.SURFACE); left.pack(side='left', padx=px(8), pady=px(5))
        self.conn_dot = tk.Label(left, text='\u25cf', bg=T.SURFACE, fg=T.MUTED, font=('Segoe UI', 12))
        self.conn_dot.pack(side='left')
        self.conn_state = tk.Label(left, text='Not connected', bg=T.SURFACE, fg=T.TEXT2, font=('Segoe UI Semibold', 10))
        self.conn_state.pack(side='left', padx=(px(4), px(12)))
        self.devs = []
        self.dev_var = tk.StringVar()
        self.dev_pick = self.usb_seen = None                             # the one chosen by hand; USB adapters listed before
        self.dev_box = ttk.Combobox(left, textvariable=self.dev_var, state='readonly', width=27, postcommand=self.refresh_devices)
        self.dev_box.bind('<<ComboboxSelected>>', lambda e: setattr(self, 'dev_pick', self.devs[self.dev_box.current()]['dll']))
        self.dev_box.pack(side='left')
        self.btn_refresh = ttk.Button(left, text='Refresh', command=self.refresh_devices)
        self.btn_refresh.pack(side='left', padx=(px(6), 0))
        self.btn_conn = ttk.Button(left, text='Connect', command=self._bar_connect, style='Accent.TButton')
        self.btn_conn.pack(side='left', padx=(px(6), 0))
        self.btn_disc = ttk.Button(left, text='Disconnect', command=self._bar_disconnect)
        self.btn_disc.pack(side='left', padx=(px(6), 0)); self.btn_disc.state(['disabled'])
        self.conn_dev = None

    def _bar_connect(self):
        if not self.pt: self.connect()

    def _bar_disconnect(self):
        if self.pt: self.connect()                                       # connect() toggles: connected -> disconnect

    def _conn_state(self, state, text=None, cal=None, note=None):
        """the bottom bar: state None (not connected) / 'busy' / 'on' / 'err'"""
        if state == 'on':
            text = f'Connected: {self.conn_dev or "adapter"}' + (f'  \u00b7  {cal}' if cal else '') + (f'  ({note})' if note else '')
        colour = {'on': T.OK, 'busy': T.EDITED, 'err': T.ERR}.get(state, T.MUTED)
        self.conn_dot.config(fg=colour)
        self.conn_state.config(text=text or 'Not connected', fg=T.TEXT if state == 'on' else T.TEXT2)
        on = state == 'on'
        self.btn_conn.state(['disabled'] if on or state == 'busy' else ['!disabled'])
        self.btn_disc.state(['!disabled'] if on else ['disabled'])
        self.dev_box.config(state='disabled' if state == 'busy' else 'readonly')
        if on:
            self.dev_box.pack_forget(); self.btn_refresh.pack_forget()
        elif not self.dev_box.winfo_ismapped():
            self.dev_box.pack(side='left', before=self.btn_conn); self.btn_refresh.pack(side='left', padx=(px(6), 0), before=self.btn_conn)
        self.btn_refresh.state(['disabled'] if state == 'busy' else ['!disabled'])
        if hasattr(self, 'ownflash'): self.ownflash.refresh()

    def progress(self, frac, text=''):
        """the bottom progress bar (UI thread; from a worker use self.ui(self.progress, f, text)). frac None = idle"""
        self.prog.configure(value=0 if frac is None else max(0.0, min(1.0, frac)))
        text = text or ''
        if len(text) > 34: text = text[:33] + '\u2026'
        self.prog_lbl.config(text=text, fg=T.TEXT2 if frac is not None else T.MUTED)

    def refresh_devices(self):
        """list the interfaces; chosen: a USB adapter plugged in since the last time, else the one picked by hand, else the
        one last connected with, else the first that works"""
        try:
            self.devs = j2534.list_devices()
        except Exception as e:
            self.devs = []; self.log_to(self.log3, f'Could not list the interfaces: {e}')
        names = [f'{d["name"]}' + ('' if d['usable'] else ('   (driver file missing)' if d['bits'] is None else f'   ({d["bits"]}-bit driver - not usable by this 32-bit app)')) for d in self.devs]
        self.dev_box['values'] = names
        usable = [i for i, d in enumerate(self.devs) if d['usable']]
        usb = [d['dll'] for d in self.devs if d.get('usb')]
        new = [x for x in usb if self.usb_seen is not None and x not in self.usb_seen]
        if getattr(j2534, '_elm_installed', False): self.usb_seen = usb
        if new: self.dev_pick = new[0]
        at = {self.devs[i]['dll']: i for i in usable}
        pick = next((at[x] for x in (self.dev_pick, core.settings().get('interface')) if x in at), None)
        if pick is not None: self.dev_box.current(pick)
        elif usable: self.dev_box.current(usable[0])
        elif names: self.dev_box.current(0)
        if not self.devs: self.log_to(self.log3, 'No interfaces found. Install your interface\'s driver, or plug in your ELM327 adapter.')

    def connect(self):
        if self.pt and self.running():
            messagebox.showwarning(APP, f'Not now: {self.running()} is running on the ECU. Disconnect when it says done.'); return
        if self.pt:
            with self.lock:
                try: self.pt.close()
                except Exception: pass
            self.pt = self.ecu = None
            self.conn_lbl.config(text='Not connected'); self._enable3(False)
            self._conn_state(None)
            self.guide('connect'); return
        i = self.dev_box.current()
        if i < 0 or not self.devs: return
        d = self.devs[i]
        if not d['usable']:
            messagebox.showerror(APP, f'{d["name"]} has a {d["bits"]}-bit driver; this app is {j2534.APP_BITS}-bit.'); return
        self.conn_lbl.config(text=f'Connecting to {d["name"]}...'); self.btn_conn.config(state='disabled')
        self.recovery = False
        self.conn_dev, self.conn_dll = d['name'], d['dll']; self._conn_state('busy', f'Connecting to {d["name"]}...')
        log = lambda s: self.ui(self.log_to, self.log3, s)

        def go():
            pt = j2534.PassThru(d['dll'])
            try:
                pt.open(); v = pt.version(); pt.connect_iso15765()
                e = ECU.Ecu(pt, log)
                try:
                    cal = e.probe()
                except ECU.EcuError as err:            # flash reads refused: try RAM, else standard OBD-II (any NC ECU)
                    obd = ECU.Obd(pt)
                    cal = obd.calibration_id()
                    if not cal and not obd.supported():
                        try:
                            import ownflash                # an ECU left in its boot loader by a stopped flash
                            self.recovery = ownflash.recovery_probe(pt, log)
                        except ImportError:
                            pass
                        if not self.recovery: raise
                        return pt, None, None, v
                    ok = False
                    try:
                        A = core.AD.for_cal(cal) if cal else None
                        if A and A.get('rpm'): ok = e.probe_ram(cal, A['rpm'], obd.read(0x0C))
                    except (AssertionError, ECU.EcuError):
                        pass
                    if not ok:
                        log(f'memory reads not available even after the security unlock ({err}'
                            + (f'; RAM: {e.ram_err}' if getattr(e, 'ram_err', None) else '') + '). '
                            'Standard OBD-II only (tab 4 can still log).')
                        e = None
                return pt, e, cal, v
            except Exception:
                try: pt.close()                        # also when open() failed: it can hold the COM port already
                except Exception: pass
                raise
        self.work(go, done=self.connected)

    def connected(self, r, err):
        self.btn_conn.config(state='normal')
        if err:
            self.conn_lbl.config(text=f'Could not connect: {err}'); self.log_to(self.log3, f'Connect failed: {err}')
            self._conn_state('err', 'Could not connect (details in tab 1)'); return
        self.pt, self.ecu, cal, v = r
        s = core.settings()
        if s.get('interface') != self.conn_dll: s['interface'] = self.conn_dll; core.save_settings(s)
        try:
            self.A3 = core.AD.for_cal(cal) if cal else None
        except AssertionError:
            self.A3 = None
        if self.recovery:
            self.ecu_cal = None
            self.conn_lbl.config(text=f'Connected ({v}). The ECU is in its boot loader (recovery): its program is not complete. '
                                      'Flash your file again in the Flash tab to restore it.')
            self.log_to(self.log3, 'The ECU is in its boot loader (recovery). Flash your file again in the Flash tab.')
            self._conn_state('on', cal=None, note='recovery: flash again')
            messagebox.showinfo(APP, 'The ECU is in its boot loader (recovery): its program is not complete, so the car will '
                                     'not start yet.\n\nOpen your file in tab 2, then flash it again in the Flash tab.')
            return
        if self.ecu is None:                       # memory reads refused: tab 1's checks need them, tab 4 logs standard OBD-II
            self.ecu_cal = cal
            self.conn_lbl.config(text=f'Connected ({v}). ECU calibration: {cal or "unknown"}. This ECU doesn\'t answer memory '
                                      'reads, so the pedal / TCS checks can\'t run; tab 4 can still log standard OBD-II values.')
            self._conn_state('on', cal=cal, note='no memory reads')
            messagebox.showinfo('NC Patcher - memory reads',
                                'The ECU refused memory (RAM) reads.\n\n'
                                'The NC only allows them with the engine OFF. To read RAM:\n\n'
                                '1. Fully switch the car OFF and wait 30 seconds, so the ECU powers down completely.\n'
                                '2. Turn the ignition ON - but do NOT start the engine.\n'
                                '3. Press Connect again.\n\n'
                                'With the engine running the read will always fail. Standard OBD-II logging (tab 4) '
                                'works either way.')
            return
        self.ecu_cal = cal
        if cal and getattr(self.ecu, 'fmt', None):
            core.remember_read_format(cal, self.ecu.fmt, self.ecu.skip)        # for the OpenPort SD-card logging file (tab 4)
        self.conn_lbl.config(text=f'Connected ({v}). ECU calibration: {cal}' + ('' if self.A3 else ' - not one NC Patcher knows (see docs/porting.md)'))
        self._enable3(True); self._conn_state('on', cal=cal)
        self.snaps = {}; self.found = {}; self.found_lbl.config(text='')
        for k, b in self.snap_btns.items(): b.config(text=b['text'].split('  ')[0])
        self.tcs_snaps = {'tcs_on': [], 'tcs_off': []}; self.tcs_seq = []; self.tcs_found = None
        for b in self.tcs_btns.values(): b.config(text=b['text'].split('  ')[0])
        self.btn_tcs_find.config(state='disabled'); self.btn_tcs_use.config(state='disabled')
        tc = core.remembered_tcs(cal)
        self.tcs_lbl.config(text=(f'Already found for {cal}: TCS byte 0x{tc["addr"]:08X}, mask 0x{tc["mask"]:02X} = 0x{tc["val"]:02X} '
                                  f'when off ({tc["checked"]}).') if tc else '',
                            foreground=T.OK)
        self.guide_next_capture()

    def _enable3(self, on):
        s = 'normal' if on else 'disabled'
        for b in list(self.snap_btns.values()) + list(self.tcs_btns.values()): b.config(state=s)
        if not on: self.btn_tcs_find.config(state='disabled'); self.btn_tcs_use.config(state='disabled')
        if not on: self.btn_analyse.config(state='disabled'); self.btn_confirm.config(state='disabled')

    def capture(self, which):
        if not self.ecu: return
        for b in list(self.snap_btns.values()) + list(self.tcs_btns.values()): b.config(state='disabled')
        self.prog3['value'] = 0
        btn = self.snap_btns.get(which) or self.tcs_btns[which]
        self.log_to(self.log3, f'Capturing "{btn["text"].split("  ")[0]}"... keep still.')

        def go():
            with self.lock:
                return self.ecu.snapshot(progress=lambda f: (self.ui(self.prog3.configure, {'value': f * 100}),
                                                             self.ui(self.progress, f, 'Reading ECU RAM')))
        self.work(go, done=lambda r, err: self.captured(which, r, err))

    def captured(self, which, r, err):
        for b in list(self.snap_btns.values()) + list(self.tcs_btns.values()): b.config(state='normal')
        if err:
            self.log_to(self.log3, f'Capture failed: {err}'); return
        if which in self.tcs_btns:
            if self.tcs_seq and self.tcs_seq[-1] == which:
                self.log_to(self.log3, 'Same TCS state twice in a row: that capture is not used. Press the DSC button and '
                                       'capture the other state - alternating is what rules out bytes that just drift.')
                return
            self.tcs_snaps[which].append(r); self.tcs_seq.append(which)
            b = self.tcs_btns[which]; b.config(text=b['text'].split('  ')[0] + f'  ({len(self.tcs_snaps[which])})')
            self.log_to(self.log3, f'Captured {len(r)} bytes of RAM.')
            n_on, n_off = len(self.tcs_snaps['tcs_on']), len(self.tcs_snaps['tcs_off'])
            self.btn_tcs_find.config(state='normal' if min(n_on, n_off) >= self.TCS_MIN else 'disabled')
            nxt = 'TCS OFF (press DSC once)' if which == 'tcs_on' else 'TCS ON (press DSC again)'
            self.tcs_lbl.config(text=f'{n_on} TCS-on and {n_off} TCS-off captures. ' +
                                (f'Next: {nxt}. At least {self.TCS_MIN} of each are needed, alternating.'
                                 if min(n_on, n_off) < self.TCS_MIN else 'You can press "Find the TCS byte" now (more captures make it surer).'),
                                foreground=T.TEXT)
            return
        self.snaps[which] = r
        self.snap_btns[which].config(text=self.snap_btns[which]['text'].split('  ')[0] + '  ✓')
        self.log_to(self.log3, f'Captured {len(r)} bytes of RAM.')
        if all(k in self.snaps for k in ('none1', 'brake', 'clutch')): self.btn_analyse.config(state='normal')
        self.guide_next_capture()

    def analyse(self):
        nones = [self.snaps['none1']] + ([self.snaps['none2']] if 'none2' in self.snaps else [])
        rom = bytes(self.rom) if (self.rom and self.A and self.A['cal'] == self.ecu_cal) else None
        if rom is None:
            self.log_to(self.log3, '(Optional: dropping this car\'s ECU file in tab 2 before Analyse helps rank the candidates.)')
        r = ECU.analyse(nones, self.snaps['brake'], self.snaps['clutch'], rom)
        self.found = {}; summary = []
        for k in ('brake', 'clutch'):
            cands = r[k]
            top = cands[:5]
            exp = self.A3.get(k) if self.A3 else None
            rank = next((i for i, t in enumerate(cands) if t[1] == exp), None)   # where this calibration's usual address landed
            self.log_to(self.log3, f'{k.upper()}: {len(cands)} candidate bytes. Best:')
            for score, a, x, y, refs in top:
                self.log_to(self.log3, f'   0x{a:08X}  {x} -> {y}   read by the code in {refs} places' + ('   <== expected' if a == exp else ''))
            if rank is not None and rank >= len(top):                           # the usual address switched too, just ranked lower
                _, a, x, y, refs = cands[rank]
                self.log_to(self.log3, f'   0x{a:08X}  {x} -> {y}   read by the code in {refs} places   <== expected (ranked #{rank + 1} of {len(cands)})')
            if rank is not None:                                                # the calibration's usual address switched: confirmed
                self.found[k] = exp
                extra = '' if rank < len(top) else ' (found further down the list - drop your ECU file in tab 2 before Analyse to rank it higher)'
                summary.append(f'{k.capitalize()}: 0x{exp:08X} - the usual {self.ecu_cal} address, confirmed on your car.' + extra)
            elif top:
                self.found[k] = top[0][1]
                summary.append(f'{k.capitalize()}: 0x{top[0][1]:08X}' + (f' - NOT the usual {self.ecu_cal} address 0x{exp:08X}. '
                               'Check the log; if in doubt, capture again.' if exp is not None else ' (best candidate).'))
            else:
                summary.append(f'{k.capitalize()}: not found.')
        ok = 'clutch' in self.found and 'brake' in self.found
        self.found_lbl.config(text='\n'.join(summary), foreground=T.OK if ok else T.ERR)
        self.btn_confirm.config(state='normal' if ok else 'disabled')
        self.guide('use' if ok else 'notfound')

    def save_switches(self):
        c, b = self.found.get('clutch'), self.found.get('brake')
        if c is None or b is None or not self.ecu_cal: return
        if not messagebox.askokcancel(APP, f'Use these for {self.ecu_cal}?\n\nclutch 0x{c:08X}\nbrake 0x{b:08X}\n\n'
                                           'NC Patcher remembers them and uses them when it patches your ECU file.'):
            return
        core.remember_switches(self.ecu_cal, c, b)
        if self.A3: core.confirm_switches(self.A3, c, b)            # ported calibrations: also recorded in addresses.json
        self.log_to(self.log3, f'Remembered for {self.ecu_cal}: clutch 0x{c:08X}, brake 0x{b:08X}.')
        if self.rom_path and self.A and self.A['cal'].upper() == self.ecu_cal.upper():
            self.reload_rom()                                        # the file already in tab 2 picks them up
        self.guide('done')

    TCS_MIN = 3                    # captures of each TCS state needed (alternating), so chance matches are very unlikely

    def analyse_tcs(self):
        ons, offs = self.tcs_snaps['tcs_on'], self.tcs_snaps['tcs_off']
        rom = bytes(self.rom) if (self.rom and self.A and self.A['cal'] == self.ecu_cal) else None
        r = ECU.analyse_toggle(ons, offs, rom)
        self.tcs_found = None; self.btn_tcs_use.config(state='disabled')
        self.log_to(self.log3, f'TCS: {len(r)} candidate bytes from {len(ons)} on / {len(offs)} off captures:')
        for score, a, x, y, refs, mask, val in r:
            self.log_to(self.log3, f'   0x{a:08X}  on 0x{x:02X} -> off 0x{y:02X}   mask 0x{mask:02X}   {ECU.toggle_where(rom, a, ons[0])}')
        if rom is None:
            self.tcs_lbl.config(text='Open this car\'s ECU file in tab 2 first, then press "Find the TCS byte" again: the file tells '
                                     'a real signal (a CAN message byte or an ECU variable) from leftovers in scratch memory.',
                                foreground=T.ERR); return
        r = [t for t in r if t[0] >= 4]                              # only real signals: a CAN buffer byte or one the code reads
        if not r:
            self.tcs_lbl.config(text='No CAN message byte or ECU variable follows the TCS button - only leftovers in scratch '
                                     'memory (listed in the log), which are not the TCS state. Check the TCS OFF light changed '
                                     'for every capture and try again. If it still finds nothing, the DSC unit probably only '
                                     'reports the TCS state with the engine running, which these engine-off captures can\'t see: '
                                     'overrun sport mode can\'t use the TCS button on this car yet.',
                                foreground=T.ERR); return
        best = r[0]; ties = [t for t in r if t[0] == best[0]]
        self.tcs_found = best
        more = (f' {len(ties) - 1} other byte(s) followed the button exactly as well (listed in the log) - normal, the ECU '
                'can keep the same signal in more than one place; any of them works.') if len(ties) > 1 else ''
        self.tcs_lbl.config(text=f'TCS byte: 0x{best[1]:08X} - TCS off when (byte & 0x{best[5]:02X}) = 0x{best[6]:02X}.{more} '
                                 f'Press "Use it" to remember it for {self.ecu_cal}.', foreground=T.OK)
        self.btn_tcs_use.config(state='normal')

    def save_tcs(self):
        if not self.tcs_found or not self.ecu_cal: return
        _, a, _, _, _, mask, val = self.tcs_found
        if not messagebox.askokcancel(APP, f'Use this for {self.ecu_cal}?\n\nTCS byte 0x{a:08X}: TCS off when (byte & 0x{mask:02X}) '
                                           f'= 0x{val:02X}\n\nNC Patcher remembers it; overrun "sport mode" in tab 2 uses it.'):
            return
        core.remember_tcs(self.ecu_cal, a, mask, val)
        self.log_to(self.log3, f'Remembered for {self.ecu_cal}: TCS byte 0x{a:08X}, mask 0x{mask:02X}, off = 0x{val:02X}.')
        self.tcs_lbl.config(text=f'Remembered: TCS byte 0x{a:08X}.', foreground=T.OK)
        if self.rom_path and self.A and self.A['cal'].upper() == self.ecu_cal.upper():
            self.reload_rom()                                        # the file already in tab 2 picks it up


if __name__ == '__main__':
    app = App()
    # a file dropped onto NCPatcher.exe's icon (or "Open with" / a command-line argument) opens straight in tab 2
    start = next((a for a in sys.argv[1:] if os.path.isfile(a)), None)
    if start: app.after(300, app.open_ecu_file, start)
    app.mainloop()
