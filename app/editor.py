"""Tab 3: table editor for the ECU file loaded in tab 2, using the NC Flash / EcuFlash definition on the user's PC.

Navigator: search, Favourites, Frequently accessed, Differs from compare, then the categories; every table has a tick box
(select) and a star (favourite). Grid: drawn cells (high contrast), click / drag / Shift-click / Ctrl-click selection, then
set, add or multiply the selection. Compare: load a second file of the same calibration; values that differ are red, and
ticked tables can be copied across from it. Edits change the same in-memory file tab 2 patches. Only changed cells are
written; saving over the open file keeps the old one in a backups folder beside it; nothing is written to the ECU."""
import json, math, os, webbrowser
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import core, defs, surface, descriptions
from defs import parse_cells, place_cells

FAV, FREQ, DIFFG = '★ Favourites', 'Frequently accessed', 'Differs from compare'


def _close(a, b):
    return a == b or (a == a and b == b and abs(a - b) <= 1e-6 * max(1.0, abs(a), abs(b)))


class EditorTab:
    def __init__(self, app, frame, px, PAD, T):
        self.app, self.px, self.T = app, px, T
        self.D = None; self.base = None; self.cmp = None; self.cmp_name = ''; self.stock = None; self.stock_name = ''
        self.table = None; self.items = {}; self.ticked = set(); self.diff_tables = set(); self.edited = set()
        self.sel = set(); self.anchor = None; self.edit = self.picked = None
        # ---- top bar
        bar = ttk.Frame(frame); bar.pack(fill='x', padx=px(8), pady=(px(6), px(2)))
        ttk.Button(bar, text='Load definition...', command=self.browse_def).pack(side='left')
        ttk.Button(bar, text='Stock file...', command=self.choose_stock).pack(side='left', padx=(px(6), 0))
        ttk.Button(bar, text='Compare with...', command=self.load_compare).pack(side='left', padx=px(6))
        self.cmp_lbl = ttk.Label(bar, text='', style='Hint.TLabel'); self.cmp_lbl.pack(side='left')
        self.btn_cmp_clear = ttk.Button(bar, text='Close compare', command=self.close_compare)
        self.btn_save = ttk.Button(bar, text='Save edited file...', command=self.save, state='disabled', style='Accent.TButton')
        self.btn_save.pack(side='right')
        self.info = ttk.Label(frame, text='Load an ECU file in tab 2 first.', style='Hint.TLabel', wraplength=px(880))
        self.info.pack(fill='x', padx=px(8))
        self.extra_bar = ttk.Frame(frame); self.extra_bar.pack(fill='x', padx=px(8))   # for add-ons
        pw = ttk.PanedWindow(frame, orient='horizontal'); pw.pack(fill='both', expand=True, padx=px(8), pady=px(6))
        left = ttk.Frame(pw); right = ttk.Frame(pw); pw.add(left, weight=2); pw.add(right, weight=5)
        # ---- navigator
        self.q = tk.StringVar(); self.q.trace_add('write', lambda *_: self.fill_tree())
        se = ttk.Entry(left, textvariable=self.q); se.pack(fill='x', pady=(0, px(4)))
        se.insert(0, ''); self._ph(se)
        tf = ttk.Frame(left); tf.pack(fill='both', expand=True)
        self.tree = ttk.Treeview(tf, columns=('fav', 'sel'), selectmode='browse')
        self.tree.heading('#0', text='Name', anchor='w'); self.tree.heading('fav', text='★'); self.tree.heading('sel', text='✓')
        self.tree.column('#0', width=px(250), stretch=True); self.tree.column('fav', width=px(28), anchor='center', stretch=False)
        self.tree.column('sel', width=px(28), anchor='center', stretch=False)
        sb = ttk.Scrollbar(tf, orient='vertical', command=self.tree.yview); self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side='left', fill='both', expand=True); sb.pack(side='right', fill='y')
        self.tree.tag_configure('group', foreground=T.TEXT2, font=('Segoe UI Semibold', 10))
        self.tree.tag_configure('special', foreground=T.ACCENT, font=('Segoe UI Semibold', 10))
        self.tree.tag_configure('diff', foreground=T.DIFF); self.tree.tag_configure('edited', foreground=T.EDITED)
        self.tree.bind('<<TreeviewSelect>>', lambda e: self.show_selected())
        self.tree.bind('<Button-1>', self.tree_click, add='+')
        for k, fn in (('c', self.copy_cells), ('v', self.paste_cells)):      # right after a table was picked in the list
            self.tree.bind(f'<Control-{k}>', fn); self.tree.bind(f'<Control-{k.upper()}>', fn)
        nb = ttk.Frame(left); nb.pack(fill='x', pady=(px(4), 0))
        self.btn_copy = ttk.Button(nb, text='Copy ticked from compare', command=self.copy_ticked, state='disabled')
        self.btn_copy.pack(side='left')
        ttk.Button(nb, text='Clear ticks', command=self.clear_ticks).pack(side='left', padx=px(6))
        # ---- table view
        self.title = ttk.Label(right, text='', font=('Segoe UI Semibold', 11)); self.title.pack(anchor='w')
        self.sub = ttk.Label(right, text='', style='Hint.TLabel', wraplength=px(640)); self.sub.pack(anchor='w')
        tb = ttk.Frame(right); tb.pack(fill='x', pady=px(4))
        self.opv = tk.StringVar()
        for txt, op in (('+', 'add'), ('−', 'sub'), ('×', 'mul'), ('%', 'pct'), ('=', 'set')):
            ttk.Button(tb, text=txt, width=3, command=lambda op=op: self.apply_op(op)).pack(side='left', padx=(0, px(3)))
        oe = ttk.Entry(tb, textvariable=self.opv, width=10); oe.pack(side='left', padx=(px(4), 0)); oe.bind('<<Paste>>', self.paste_in_box)
        self.heat = tk.BooleanVar(value=True)
        ttk.Checkbutton(tb, text='Heat map', variable=self.heat, command=lambda: self.draw()).pack(side='left', padx=px(10))
        ttk.Button(tb, text='Copy', command=self.copy_cells).pack(side='left', padx=(px(8), 0))
        ttk.Button(tb, text='Paste', command=self.paste_cells).pack(side='left', padx=(px(3), 0))
        ttk.Button(tb, text='Revert table', command=self.revert_table).pack(side='left', padx=(px(12), 0))
        t2 = ttk.Frame(right); t2.pack(fill='x', pady=(0, px(4)))
        ttk.Label(t2, text='Interpolate').pack(side='left', padx=(0, px(6)))
        for txt, how in (('↔ Across', 'across'), ('↕ Down', 'down'), ('Both', 'both')):
            ttk.Button(t2, text=txt, command=lambda how=how: self.interpolate(how)).pack(side='left', padx=(0, px(3)))
        self.show3d = tk.BooleanVar(value=self._store()[1].get('show3d', True))
        ttk.Checkbutton(t2, text='3D view', variable=self.show3d, command=self.toggle3d).pack(side='left', padx=px(10))
        self.view = tk.StringVar(value='This file')
        self.view_box = ttk.Combobox(tb, textvariable=self.view, state='readonly', width=14, values=('This file',))
        self.view_box.pack(side='right'); self.view_box.bind('<<ComboboxSelected>>', lambda e: self.draw())
        ttk.Label(tb, text='Show', style='Hint.TLabel').pack(side='right', padx=px(4))
        self.split = ttk.PanedWindow(right, orient='vertical'); self.split.pack(fill='both', expand=True)
        gf = ttk.Frame(self.split); self.split.add(gf, weight=3)
        self.surf = surface.Surface(self.split, T, px, self.heat_color); self.surf_on = False
        self.cv = tk.Canvas(gf, bg=T.GRID_BG, highlightthickness=1, highlightbackground=T.BORDER, takefocus=1)
        gx = ttk.Scrollbar(gf, orient='horizontal', command=self.cv.xview); gy = ttk.Scrollbar(gf, orient='vertical', command=self.cv.yview)
        self.cv.configure(xscrollcommand=gx.set, yscrollcommand=gy.set)
        self.cv.grid(row=0, column=0, sticky='nsew'); gy.grid(row=0, column=1, sticky='ns'); gx.grid(row=1, column=0, sticky='ew')
        gf.rowconfigure(0, weight=1); gf.columnconfigure(0, weight=1)
        for ev, fn in (('<Button-1>', self.click), ('<B1-Motion>', self.drag), ('<Shift-Button-1>', self.shift_click),
                       ('<Control-Button-1>', self.ctrl_click), ('<Double-1>', self.start_edit), ('<Key>', self.key),
                       ('<Control-a>', self.select_all), ('<Control-c>', self.copy_cells), ('<Control-v>', self.paste_cells),
                       ('<Control-C>', self.copy_cells), ('<Control-V>', self.paste_cells)):
            self.cv.bind(ev, fn)
        self.cv.bind('<MouseWheel>', lambda e: self.cv.yview_scroll(-1 if e.delta > 0 else 1, 'units'))
        self.status = ttk.Label(right, text='', style='Hint.TLabel'); self.status.pack(anchor='w', pady=(px(4), 0))
        ttk.Label(right, text='Click, drag, Shift- or Ctrl-click to select cells; type a number or double-click to change them '
                              '(Enter = keep, Esc = cancel), or type a number in the box and use + − × % =. Interpolate (or the keys H, V, B) draws a '
                              'straight line between the outermost selected cells. Ctrl+C / Ctrl+V copy and '
                              'paste cells, also from VersaTuner or Excel. Red cell = differs '
                              'from the compare file; amber border = changed since the file was loaded. Click a category to see '
                              'its single values in a list.', style='Hint.TLabel', wraplength=px(640)).pack(anchor='w')
        self.cat_tables = None

    @staticmethod
    def _ph(entry):
        """placeholder text in the search box"""
        ph = 'Search...'
        def show(_=None):
            if not entry.get(): entry.insert(0, ph); entry.configure(foreground='#9C9A92')
        def hide(_=None):
            if entry.get() == ph: entry.delete(0, 'end'); entry.configure(foreground='')
        entry.bind('<FocusIn>', hide); entry.bind('<FocusOut>', show); show()

    def query(self):
        q = self.q.get().strip().lower()
        return '' if q == 'search...' else q

    # ---- remembered per calibration: favourites, usage counts
    def _store(self):
        s = core.settings(); e = s.setdefault('editor', {}); return s, e

    def favs(self):
        cal = self.app.A['cal'] if self.app.A else ''
        return set((core.settings().get('editor') or {}).get('favs', {}).get(cal, []))

    def usage(self):
        cal = self.app.A['cal'] if self.app.A else ''
        return (core.settings().get('editor') or {}).get('usage', {}).get(cal, {})

    def toggle_fav(self, name):
        s, e = self._store(); cal = self.app.A['cal']
        f = set(e.setdefault('favs', {}).get(cal, []))
        f.symmetric_difference_update({name}); e['favs'][cal] = sorted(f); core.save_settings(s)

    def notes(self):
        return (core.settings().get('editor') or {}).get('notes', {})

    def set_note(self, name, text):
        s, e = self._store(); n = e.setdefault('notes', {})
        if text.strip(): n[name] = text.strip()
        else: n.pop(name, None)
        core.save_settings(s)

    def edit_note(self, r):
        tb = self.cat_tables[r]; self.cancel_edit()
        x = self.desc_x0 - self.cv.canvasx(0); y = self.y0 + r * self.cell_h - self.cv.canvasy(0)
        v = tk.StringVar(value=self.notes().get(tb.name) or descriptions.PATCH.get(tb.name, ''))
        e = ttk.Entry(self.cv, textvariable=v); e.place(x=x, y=y, width=self.px(760), height=self.cell_h); e.focus_set(); e.icursor('end')
        def done(_=None):
            self.set_note(tb.name, v.get()); self.cancel_edit(); self.draw(); self.cv.focus_set()
        e.bind('<Return>', done); e.bind('<KP_Enter>', done)
        e.bind('<Escape>', lambda _: (self.cancel_edit(), self.cv.focus_set())); e.bind('<FocusOut>', lambda _: self.cancel_edit())
        self.edit = e

    def count_use(self, name):
        s, e = self._store(); u = e.setdefault('usage', {}).setdefault(self.app.A['cal'], {})
        u[name] = u.get(name, 0) + 1; core.save_settings(s)

    # ---- definitions and files
    def rom_loaded(self):
        """tab 2 loaded a file: pick up NC Flash's definition for its calibration automatically"""
        self.edited.clear(); self.ticked.clear(); self.btn_save.config(state='disabled'); self.close_compare(redraw=False)
        self.cancel_edit(); self.table = None; self.cat_tables = None; self.sel = set(); self.anchor = None; self.draw()
        A = self.app.A
        self.base = bytes(self.app.rom) if self.app.rom else None
        self.load_stock()
        if self.app.A and not self.stock and not os.environ.get('NCPATCHER_NO_PROMPTS') \
                and self.app.A['cal'] not in ((core.settings().get('editor') or {}).get('stock_declined') or []):
            self.app.after(300, self.ask_stock)
        if not self.app.rom or not A:
            self.D = None; self.fill_tree(); self.info.config(text='Load an ECU file NC Patcher recognises in tab 2 first.'); return
        p = core.ncflash_definition(A['cal'])
        if p: self.load_def(p)
        else:
            self.D = None; self.fill_tree()
            self.info.config(text=f'No NC Flash definition for {A["cal"]} found in %APPDATA%\\NCFlash\\metadata. '
                                  'Click "Load definition..." to choose an NC Flash or EcuFlash definition file.')

    def browse_def(self):
        if not self.app.rom: messagebox.showinfo('NC Patcher', 'Load an ECU file in tab 2 first.'); return
        p = filedialog.askopenfilename(title='NC Flash / EcuFlash definition', filetypes=[('Definition', '*.xml')])
        if p: self.load_def(p)

    def load_def(self, path):
        try:
            self.D = defs.Definition(path, self.app.cal or '')
        except Exception as e:
            self.D = None; self.fill_tree(); self.info.config(text=f'Could not read {os.path.basename(path)}: {e}'); return
        added = 0
        try:                                     # patch tables the definition doesn't have yet ("Show the new tables in NC Flash" not run)
            src = core.defs_source(self.app.A) if self.app.A else None
            if src: added = self.D.merge(src, self.app.rom)
        except Exception:
            added = 0
        hidden = self.D.drop_empty(self.app.rom) if self.app.rom else 0
        self.info.config(text=f'{len(self.D.tables)} tables from {os.path.basename(path)}'
                              + (f' ({hidden} tables of patches not in this file hidden)' if hidden else '')
                              + (f' (+{added} patch tables not yet in that file: "Show the new tables in NC Flash" in tab 2 adds them for NC Flash)'
                                 if added else '')
                              + (f' ({len(self.D.bad)} skipped)' if self.D.bad else '')
                              + '. Edits apply to the file in tab 2 (its "Save patched file" includes them).')
        self.find_diffs(); self.fill_tree()

    def stock_path(self):
        cal = self.app.A['cal'] if self.app.A else ''
        return (core.settings().get('editor') or {}).get('stock', {}).get(cal)

    ROMDROP = 'https://romdroptuning.net/'

    def builtin(self):
        """stock single values built into the app (from a stock LFJ1EE), by table name; used when there's no stock file"""
        if not hasattr(self, '_builtin'):
            try:
                self._builtin = json.load(open(os.path.join(core.BASE, 'app', 'stock_lfj1ee.json'), encoding='utf-8'))['values']
            except (OSError, ValueError, KeyError):
                self._builtin = {}
        return self._builtin

    def stock_label(self):
        if self.stock: return 'Stock'
        return 'Stock' if self.app.A and self.app.A['cal'] == 'LFJ1EE' else 'Stock (LFJ1EE)'

    def ask_stock(self):
        """ask for a fully stock ROM of the loaded calibration (romdrop's site has them); declining uses the built-in values"""
        if self.stock or not self.app.A: return
        cal = self.app.A['cal']; px, T = self.px, self.T
        d = tk.Toplevel(self.app); d.title('Stock values for comparison'); d.transient(self.app); d.configure(bg=T.BG)
        ttk.Label(d, text=f'Load a fully stock {cal} ROM for comparison?', font=('Segoe UI Semibold', 11)).pack(anchor='w', padx=px(14), pady=(px(14), px(4)))
        ttk.Label(d, text=f'The table editor\'s Stock column, and the red ◆ on changed values, compare your file with a completely '
                          f'unmodified {cal} ROM. You can download the stock ROM for your calibration from the romdrop website:',
                  wraplength=px(520)).pack(anchor='w', padx=px(14))
        link = tk.Label(d, text=self.ROMDROP, fg='#6EA8FE', bg=T.BG, cursor='hand2', font=('Segoe UI', 10, 'underline'))
        link.pack(anchor='w', padx=px(14), pady=px(6)); link.bind('<Button-1>', lambda e: webbrowser.open(self.ROMDROP))
        ttk.Label(d, text='Without one, NC Patcher shows its built-in stock values, which are LFJ1EE\'s' +
                          ('' if cal == 'LFJ1EE' else f' (they may differ from {cal}\'s own)') + '. You can choose a stock file '
                          'later with "Stock file..." in tab 3.', wraplength=px(520), style='Hint.TLabel').pack(anchor='w', padx=px(14))
        b = ttk.Frame(d); b.pack(fill='x', padx=px(14), pady=px(14))
        def choose():
            d.destroy(); self.choose_stock()
        def decline():
            s, e = self._store(); lst = e.setdefault('stock_declined', [])
            if cal not in lst: lst.append(cal)
            core.save_settings(s); d.destroy(); self.draw()
        ttk.Button(b, text='Choose stock file...', style='Accent.TButton', command=choose).pack(side='left')
        ttk.Button(b, text='No, use the built-in values', command=decline).pack(side='left', padx=px(8))
        d.protocol('WM_DELETE_WINDOW', decline)

    def stock_dirs(self):
        """folders searched for a stock ROM: the user's Stock ROMs folder, then one packed with the app"""
        return []                                          # (only the stock file chosen per calibration)

    def find_stock(self, A):
        """a stock ROM for this calibration: the file chosen for it, else the first .bin in the stock folders whose
        calibration ID matches (so every calibration shows its own defaults)"""
        p = self.stock_path()
        cands = ([p] if p and os.path.isfile(p) else [])
        for d in self.stock_dirs():
            for f in sorted(os.listdir(d)):
                if f.lower().endswith('.bin') and os.path.getsize(os.path.join(d, f)) == 0x100000:
                    cands.append(os.path.join(d, f))
        for c in cands:
            try:
                with open(c, 'rb') as fh:
                    rom = fh.read()
                if core.AD.is_cal(rom, A): return rom, c
            except OSError:
                pass
        return None, None

    def load_stock(self):
        """the stock ROM for the loaded file's calibration (for the Stock column)"""
        self.stock, self.stock_name = None, ''
        if not self.app.A: return
        rom, path = self.find_stock(self.app.A)
        if rom: self.stock, self.stock_name = bytes(rom), os.path.basename(path)

    def choose_stock(self):
        if not self.app.A: messagebox.showinfo('NC Patcher', 'Load an ECU file in tab 2 first.'); return
        p = filedialog.askopenfilename(title=f'Your STOCK (unmodified) {self.app.A["cal"]} file, for the Stock column',
                                       filetypes=[('ECU files', '*.bin'), ('All files', '*.*')])
        if not p: return
        try:
            rom = core.read_rom(p)
        except (OSError, ValueError) as e:
            messagebox.showerror('NC Patcher', str(e)); return
        if not core.AD.is_cal(rom, self.app.A):
            messagebox.showerror('NC Patcher', f'{os.path.basename(p)} is not a {self.app.A["cal"]} file.'); return
        s, e = self._store(); e.setdefault('stock', {})[self.app.A['cal']] = p; core.save_settings(s)
        self.load_stock(); self.draw()
        self.info.config(text=f'Stock values from {self.stock_name} (remembered for {self.app.A["cal"]}).')

    def load_compare(self):
        if not self.app.rom or not self.D: messagebox.showinfo('NC Patcher', 'Load an ECU file in tab 2 first.'); return
        p = filedialog.askopenfilename(title='Compare with another ECU file', filetypes=[('ECU files', '*.bin'), ('All files', '*.*')])
        if not p: return
        try:
            rom = core.read_rom(p)
        except (OSError, ValueError) as e:
            messagebox.showerror('NC Patcher', str(e)); return
        A = self.app.A
        if not core.AD.is_cal(rom, A):
            messagebox.showerror('NC Patcher', f'{os.path.basename(p)} is not a {A["cal"]} file. Only files of the same calibration '
                                               'can be compared (their tables are at the same addresses).'); return
        self.cmp, self.cmp_name = bytes(rom), os.path.basename(p); self.app.saved_paths.append(p)
        self.cmp_lbl.config(text=f'Comparing with {self.cmp_name}'); self.btn_cmp_clear.pack(side='left', padx=self.px(6))
        self.btn_copy.config(state='normal'); self.view_box.config(values=('This file', 'Compare file', 'Difference'))
        self.find_diffs(); self.fill_tree(); self.draw()
        self.info.config(text=f'{len(self.diff_tables)} tables differ from {self.cmp_name} (red).')

    def close_compare(self, redraw=True):
        self.cmp = None; self.cmp_name = ''; self.diff_tables = set(); self.cmp_lbl.config(text='')
        self.btn_cmp_clear.pack_forget(); self.btn_copy.config(state='disabled')
        self.view.set('This file'); self.view_box.config(values=('This file',))
        if redraw: self.fill_tree(); self.draw()

    def spans(self, t):
        out = [t.span()]
        for a in (t.x, t.y):
            if a: out.append(a.span())
        return out

    def find_diffs(self):
        self.diff_tables = set()
        if not (self.D and self.cmp): return
        rom = self.app.rom
        for t in self.D.tables:
            if any(rom[s:e] != self.cmp[s:e] for s, e in self.spans(t)): self.diff_tables.add(t.name)

    # ---- navigator
    def fill_tree(self):
        if not hasattr(self, 'tree'): return            # the search placeholder fires before the navigator exists
        open_ = {self.tree.item(i, 'text') for i in self.tree.get_children() if self.tree.item(i, 'open')}
        self.tree.delete(*self.tree.get_children()); self.items = {}
        if not self.D: return
        q = self.query(); favs = self.favs(); use = self.usage()
        byname = {t.name: t for t in self.D.tables}
        match = lambda t: not q or q in t.name.lower() or q in (t.category or '').lower()
        def group(title, tables, tag='group', force_open=False):
            ts = [t for t in tables if match(t)]
            if not ts: return
            g = self.tree.insert('', 'end', text=title, open=bool(q) or force_open or title in open_, tags=(tag,))
            for t in ts:
                tags = ('diff',) if t.name in self.diff_tables else ('edited',) if t.name in self.edited else ()
                i = self.tree.insert(g, 'end', text=t.name, values=('★' if t.name in favs else '☆', '☑' if t.name in self.ticked else '☐'),
                                     tags=tags)
                self.items[i] = t
        group(FAV, [byname[n] for n in sorted(favs) if n in byname], 'special', force_open=True)
        group(FREQ, [byname[n] for n, c in sorted(use.items(), key=lambda kv: -kv[1])[:15] if n in byname], 'special')
        for title, names in (self.extra_groups() if getattr(self, 'extra_groups', None) else []):   # add-ons
            group(title, [byname[n] for n in names if n in byname], 'special', force_open=True)
        if self.cmp: group(DIFFG, sorted((byname[n] for n in self.diff_tables), key=lambda t: t.name), 'special', force_open=True)
        for cat in sorted(self.D.categories):
            group(cat, sorted(self.D.categories[cat], key=lambda t: t.name))

    def tree_click(self, ev):
        col, row = self.tree.identify_column(ev.x), self.tree.identify_row(ev.y)
        if row not in self.items or col not in ('#1', '#2'): return
        t = self.items[row]
        if col == '#1': self.toggle_fav(t.name)
        else: self.ticked.symmetric_difference_update({t.name})
        y = self.tree.yview()[0]; self.fill_tree(); self.tree.yview_moveto(y)
        return 'break'

    def clear_ticks(self):
        self.ticked.clear(); self.fill_tree()

    def show_selected(self):
        sel = self.tree.selection()
        if not sel: return
        if sel[0] in self.items:
            t = self.items[sel[0]]
            if t is not self.table: self.count_use(t.name)
            self.cat_tables = None; self.show(t)
        else:                                    # a category: its single values as a list (Name | Value | Compare)
            kids = [self.items[i] for i in self.tree.get_children(sel[0]) if i in self.items]
            self.cancel_edit(); self.table = None; self.sel = set(); self.anchor = None
            self.cat_title = self.tree.item(sel[0], 'text')
            self.cat_tables = [t for t in kids if t.elements == 1 and t.type == '1D']
            self.draw()

    def copy_ticked(self):
        if not self.cmp: return
        names = [n for n in self.ticked if n in {t.name for t in self.D.tables}]
        if not names: messagebox.showinfo('NC Patcher', 'Tick the tables to copy (the ✓ column).'); return
        if not messagebox.askyesno('NC Patcher', f'Copy {len(names)} table(s) (values and axes) from {self.cmp_name} into this file?'):
            return
        for t in self.D.tables:
            if t.name in names:
                self.take_table(t, self.cmp); self.mark_edited(t)
        self.find_diffs(); self.fill_tree(); self.draw()
        self.app.log_to(self.app.log1, f'Copied {len(names)} table(s) from {self.cmp_name}: ' + ', '.join(sorted(names))[:300])

    # ---- the grid: one model for a table (rows x columns) and for a category list (one value per table)
    def show(self, t):
        self.cancel_edit(); self.table = t; self.sel = set(); self.anchor = None
        self.draw(); self.cv.focus_set()

    def data(self, rom, t=None):
        try:
            return (t or self.table).view(rom)
        except Exception:
            return None

    def model(self):
        """-> dict(rows, cmp, base, xs, ys, scal(r) -> scaling, write(r, c, v), label(r)) or None"""
        rom = self.app.rom
        if self.table:
            t = self.table; cur = self.data(rom)
            if not cur: return None
            cmp = self.data(self.cmp) if self.cmp else None; base = self.data(self.base) if self.base else None
            return dict(rows=cur[2], cmp=cmp[2] if cmp else None, base=base[2] if base else None, xs=cur[0], ys=cur[1],
                        xaxis=cur[3], yaxis=cur[4],
                        scal=lambda r: t.scaling, tables=lambda r: [t],
                        write=lambda r, c, v: t.write_index(rom, t.view_index(r, c), v))
        if self.cat_tables:
            ts = self.cat_tables; v1 = lambda b, t: t.read_list(b)[0]
            return dict(rows=[[v1(rom, t)] for t in ts], cmp=[[v1(self.cmp, t)] for t in ts] if self.cmp else None,
                        stock=[None if all(b == 0xFF for b in self.stock[slice(*t.span())]) else v1(self.stock, t) for t in ts]
                        if self.stock else [self.builtin().get(t.name) for t in ts],   # None = not in stock (a patch's)
                        base=[[v1(self.base, t)] for t in ts] if self.base else None, xs=None, ys=None, names=[t.name for t in ts],
                        scal=lambda r: ts[r].scaling, tables=lambda r: [ts[r]], write=lambda r, c, v: ts[r].write_index(rom, 0, v))
        return None

    def mark_edited(self, t):
        self.edited.add(t.name); self.btn_save.config(state='normal')

    @staticmethod
    def heat_color(n):
        """0..1 -> green .. yellow .. orange (like PCMtec's grid; red is kept for "differs from the compare file")"""
        n = max(0.0, min(1.0, n))
        r, g = (int(60 + 380 * n), 225) if n < 0.5 else (250, int(225 - 140 * (n - 0.5) * 2 / 2))
        return f'#{min(255, r):02X}{max(0, min(255, g)):02X}{70:02X}'

    def draw(self):
        cv, T, px = self.cv, self.T, self.px
        cv.delete('all'); self.title.config(text=''); self.sub.config(text=''); self.status.config(text='')
        m = self.model() if self.app.rom else None
        if not m:
            if self.table: self.title.config(text=self.table.name); self.sub.config(text='Cannot show this table.')
            elif self.cat_tables is not None:
                self.title.config(text=self.cat_title); self.sub.config(text='No single-value tables in this group: pick a table.')
            self.draw3d(None, ''); return
        rows, cmp, base, xs, ys = m['rows'], m['cmp'], m['base'], m['xs'], m['ys']
        view = self.view.get(); listing = 'names' in m
        self.shape = (len(rows), len(rows[0]))
        W, H = px(70), px(24)
        TITLE = px(20) if (xs or ys) else 0
        AX = px(400) if listing else (px(78) if ys else px(36))
        x0, y0 = AX + (TITLE if ys else 0), TITLE + H
        if not xs: W = px(90) if listing else px(110)
        bold, font = ('Consolas', 10, 'bold'), ('Consolas', 10)
        nums = [v for row in rows for v in row if v == v]
        lo, hi = (min(nums), max(nums)) if nums else (0, 1)
        t = self.table; xa, ya = m.get('xaxis'), m.get('yaxis')
        if xs: cv.create_text(x0 + W * len(xs) / 2, TITLE / 2, text=xa.scaling.units or xa.name, fill=T.TEXT, font=('Segoe UI Semibold', 10))
        if ys: cv.create_text(TITLE / 2, y0 + H * len(rows) / 2, text=ya.scaling.units or ya.name, fill=T.TEXT, angle=90, font=('Segoe UI Semibold', 10))
        hx = x0 - AX
        cv.create_rectangle(hx, y0 - H, x0, y0, fill=T.GRID_HEAD, outline=T.BORDER)
        if listing: cv.create_text(hx + px(6), y0 - H / 2, text='Name', anchor='w', fill=T.TEXT2, font=bold)
        heads = [xa.scaling.show(v) for v in xs] if xs else ['Value'] if listing else \
            [(t.scaling.units or 'value')] if len(rows[0]) == 1 else [str(c) for c in range(len(rows[0]))]
        if listing: heads += [self.stock_label()] + (['Compare'] if cmp else [])      # PCMtec-style list columns (+ Units, Description)
        DESC_W, UW = (px(760), px(150)) if listing else (0, 0)
        for c, h in enumerate(heads):
            cv.create_rectangle(x0 + c * W, y0 - H, x0 + (c + 1) * W, y0, fill=T.GRID_HEAD, outline=T.BORDER)
            cv.create_text(x0 + (c + 1) * W - px(6), y0 - H / 2, text=h, anchor='e', fill=T.TEXT2, font=bold)
        if listing:
            ux = x0 + W * len(heads); self.desc_x0 = ux + UW
            cv.create_rectangle(ux, y0 - H, ux + UW, y0, fill=T.GRID_HEAD, outline=T.BORDER)
            cv.create_text(ux + px(6), y0 - H / 2, text='Units', anchor='w', fill=T.TEXT2, font=bold)
            cv.create_rectangle(self.desc_x0, y0 - H, self.desc_x0 + DESC_W, y0, fill=T.GRID_HEAD, outline=T.BORDER)
            cv.create_text(self.desc_x0 + px(6), y0 - H / 2, text='Description  (double-click to write your own)', anchor='w',
                           fill=T.TEXT2, font=bold)
            notes = self.notes()
        for r, row in enumerate(rows):
            yy = y0 + r * H; sc = m['scal'](r)
            cv.create_rectangle(hx, yy, x0, yy + H, fill=T.GRID_HEAD, outline=T.BORDER)
            lab = m['names'][r] if listing else (ya.scaling.show(ys[r]) if ys else str(r) if len(rows) > 1 else '')
            if listing:
                lab = lab.replace(' (custom patch)', ' *')
                if len(lab) > 52: lab = lab[:50] + '...'
            cv.create_text((hx + px(6)) if listing else (x0 - px(6)), yy + H / 2, text=lab, anchor='w' if listing else 'e',
                           fill=T.TEXT if listing else T.TEXT2, font=('Segoe UI', 10) if listing else bold)
            for c, v in enumerate(row):
                xx = x0 + c * W; sel = (r, c) in self.sel
                cvv = cmp[r][c] if cmp else None
                differs = cvv is not None and not _close(v, cvv)
                edited = base is not None and not _close(v, base[r][c])
                if differs: fill, fg = T.DIFF, '#FFFFFF'
                elif self.heat.get() and not listing and hi > lo: fill, fg = self.heat_color((v - lo) / (hi - lo)), '#111111'
                else: fill, fg = (T.GRID_ALT if r % 2 else T.GRID_BG), T.TEXT
                cv.create_rectangle(xx, yy, xx + W, yy + H, fill=fill, outline=T.BORDER)
                shown = v if view == 'This file' or cvv is None else (cvv if view == 'Compare file' else v - cvv)
                txt = sc.show(shown) if view != 'Difference' or cvv is None else (f'{shown:+.4g}' if differs else '0')
                cv.create_text(xx + W - px(6), yy + H / 2, text=txt, anchor='e', fill=fg, font=bold if differs or edited else font)
                if listing:                                    # differs from stock (or from the file as loaded): red diamond
                    sv = m['stock'][r] if m.get('stock') else None
                    edited = (sv is not None and not _close(v, sv)) if m.get('stock') else edited
                if edited and listing:
                    cv.create_text(xx + px(10), yy + H / 2, text='◆', fill=T.DIFF if not differs else '#FFFFFF', font=('Segoe UI', 9))
                elif edited: cv.create_rectangle(xx + 2, yy + 2, xx + W - 2, yy + H - 2, outline=T.EDITED, width=2)
                if sel: cv.create_rectangle(xx + 1, yy + 1, xx + W - 1, yy + H - 1, outline='#FFFFFF', width=2)
            if listing:                                        # Original | (Compare) | Units | Description (read-only)
                tb = self.cat_tables[r]; xx = x0 + W
                sv = m['stock'][r] if m.get('stock') else None
                extra = [('-' if sv is None else sc.show(sv), T.TEXT2) if m.get('stock') else
                         (sc.show(base[r][0]) if base else '', T.TEXT2)]
                if cmp: extra.append((sc.show(cmp[r][0]), T.DIFF if not _close(row[0], cmp[r][0]) else T.TEXT2))
                for txt, col in extra:
                    cv.create_rectangle(xx, yy, xx + W, yy + H, fill=T.GRID_HEAD, outline=T.BORDER)
                    cv.create_text(xx + W - px(6), yy + H / 2, text=txt[:11], anchor='e', fill=col, font=font)
                    xx += W
                u = sc.units or ''
                cv.create_rectangle(xx, yy, xx + UW, yy + H, fill=T.GRID_HEAD, outline=T.BORDER)
                cv.create_text(xx + px(6), yy + H / 2, text=u if len(u) <= 20 else u[:19] + '...', anchor='w', fill=T.TEXT2, font=('Segoe UI', 9))
                xx += UW
                d = descriptions.for_table(tb, notes); own = tb.name in notes
                cv.create_rectangle(xx, yy, xx + DESC_W, yy + H, fill=T.GRID_ALT if r % 2 else T.GRID_BG, outline=T.BORDER)
                cv.create_text(xx + px(6), yy + H / 2, text=d if len(d) < 105 else d[:102] + '...', anchor='w',
                               fill=T.TEXT if (own or tb.name in descriptions.PATCH) else T.MUTED, font=('Segoe UI', 9))
        cv.configure(scrollregion=(0, 0, x0 + W * len(heads) + UW + DESC_W + 2, y0 + H * len(rows) + 2))
        self.cell_w, self.cell_h, self.x0, self.y0 = W, H, x0, y0
        if listing:
            self.title.config(text=self.cat_title); self.sub.config(text=f'{len(rows)} single values  (* = added by NC Patcher\'s patches)')
        else:
            s = t.scaling; rng = 'range {:g} to {:g}'.format(*s.limits) if math.inf not in map(abs, s.limits) else ''
            self.title.config(text=t.name + (' (edited)' if t.name in self.edited else ''))
            self.sub.config(text=f'{t.category}  |  {s.units}  {rng}  |  0x{t.address:05X}, {t.type}')
        self.update_status(m); self.draw3d(m, view)
        if getattr(self, 'after_draw', None): self.after_draw()         # add-ons

    def update_status(self, m=None):
        m = m or self.model()
        if not m or not self.sel: self.status.config(text=''); return
        r, c = sorted(self.sel)[0]; s = m['scal'](r)
        txt = f'{len(self.sel)} cell(s) selected  |  ' + (f'{m["names"][r]}: ' if 'names' in m else f'row {r + 1}, column {c + 1}: ') + s.show(m['rows'][r][c])
        if m['cmp']: txt += f'  |  compare: {s.show(m["cmp"][r][c])}'
        if m['base'] and not _close(m['base'][r][c], m['rows'][r][c]): txt += f'  |  as loaded: {s.show(m["base"][r][c])}'
        if m.get('stock') is not None:
            sv = m['stock'][r]; txt += '  |  stock: ' + ('not in stock (added by a patch)' if sv is None else s.show(sv))
        if 'names' in m: txt += '\n' + descriptions.for_table(self.cat_tables[r], self.notes())
        self.status.config(text=txt)

    def cell_at(self, ev):
        x, y = self.cv.canvasx(ev.x), self.cv.canvasy(ev.y)
        if not (self.table or self.cat_tables) or x < self.x0 or y < self.y0: return None
        r, c = int((y - self.y0) // self.cell_h), int((x - self.x0) // self.cell_w)
        return (r, c) if 0 <= r < self.shape[0] and 0 <= c < self.shape[1] else None

    def rect(self, a, b):
        return {(r, c) for r in range(min(a[0], b[0]), max(a[0], b[0]) + 1) for c in range(min(a[1], b[1]), max(a[1], b[1]) + 1)}

    def click(self, ev):
        self.cv.focus_set(); cell = self.cell_at(ev); self.cancel_edit()
        if cell: self.anchor = cell; self.sel = {cell}; self.draw()

    def drag(self, ev):
        cell = self.cell_at(ev)
        if cell and self.anchor: self.sel = self.rect(self.anchor, cell); self.draw()

    def shift_click(self, ev):
        cell = self.cell_at(ev)
        if cell and self.anchor: self.sel = self.rect(self.anchor, cell); self.draw()
        return 'break'

    def ctrl_click(self, ev):
        cell = self.cell_at(ev)
        if cell: self.sel.symmetric_difference_update({cell}); self.anchor = cell; self.draw()
        return 'break'

    def select_all(self, ev=None):
        if self.table or self.cat_tables: self.sel = self.rect((0, 0), (self.shape[0] - 1, self.shape[1] - 1)); self.draw()
        return 'break'

    def copy_cells(self, ev=None):
        """the selected cells (none selected: the whole table) as text for VersaTuner, Excel, ..."""
        m = self.model() if self.app.rom else None
        if not m: return 'break'
        sel = self.sel or self.rect((0, 0), (self.shape[0] - 1, self.shape[1] - 1))
        rs, cs = [r for r, _ in sel], [c for _, c in sel]
        rows, view = m['rows'], self.view.get()                          # what is on the screen
        if m['cmp'] and view == 'Compare file': rows = m['cmp']
        elif m['cmp'] and view == 'Difference': rows = [[a - b for a, b in zip(p, q)] for p, q in zip(rows, m['cmp'])]
        txt = '\r\n'.join('\t'.join(f'{rows[r][c]:.7g}' if (r, c) in sel else '' for c in range(min(cs), max(cs) + 1))
                          for r in range(min(rs), max(rs) + 1))
        self.cv.clipboard_clear(); self.cv.clipboard_append(txt)
        gaps = len(sel) < (max(rs) - min(rs) + 1) * (max(cs) - min(cs) + 1)          # picked one by one: remember where each was
        self.picked = (txt.split(), {(r - min(rs), c - min(cs)): rows[r][c] for r, c in sel}) if gaps else None
        self.status.config(text=f'{len(sel)} cell(s) copied')
        return 'break'

    def paste_in_box(self, ev=None):
        """Ctrl+V in the box of one cell (or the number box): several copied cells go into the table, one number into the box"""
        try:
            cells = parse_cells(self.cv.clipboard_get())
        except tk.TclError:
            return None
        if len(cells) > 1 or (cells and len(cells[0]) > 1): return self.paste_cells()
        return None

    def paste_cells(self, ev=None):
        m = self.model() if self.app.rom else None
        if not m: messagebox.showinfo('NC Patcher', 'Open a table first.'); return 'break'
        self.cancel_edit()
        try:
            text = self.cv.clipboard_get(); cells = parse_cells(text)
        except tk.TclError:
            messagebox.showinfo('NC Patcher', 'There is nothing to paste. Select the cells in the other program and press Ctrl+C first.')
            return 'break'
        if len(cells) == 1 and len(cells[0]) == 1 and self.sel:             # one number: into every selected cell
            new = {cell: cells[0][0] for cell in self.sel}
        else:
            at = (min(r for r, _ in self.sel), min(c for _, c in self.sel)) if self.sel else (0, 0)
            if self.picked and self.picked[0] == text.split():
                new = {(at[0] + r, at[1] + c): v for (r, c), v in self.picked[1].items()}
                why = 'The copied cells do not fit here: select the cell where the top left one goes.' if any(
                    r >= self.shape[0] or c >= self.shape[1] for r, c in new) else None
            else: new, why = place_cells(cells, self.shape, m['xs'], m['ys'], at)
            if why: messagebox.showerror('NC Patcher', why); return 'break'
        if self.write_cells(new, 'pasted'):
            self.sel = set(new); self.anchor = min(new); self.draw(); self.cv.focus_set()
        return 'break'

    def key(self, ev):
        if not (self.table or self.cat_tables): return
        moves = {'Up': (-1, 0), 'Down': (1, 0), 'Left': (0, -1), 'Right': (0, 1)}
        if ev.keysym in moves and self.anchor:
            r = min(self.shape[0] - 1, max(0, self.anchor[0] + moves[ev.keysym][0]))
            c = min(self.shape[1] - 1, max(0, self.anchor[1] + moves[ev.keysym][1]))
            self.anchor = (r, c); self.sel = {(r, c)}; self.draw(); return 'break'
        how = {'h': 'across', 'v': 'down', 'b': 'both'}.get(ev.char.lower()) if ev.char and not ev.state & 4 else None
        if how and self.sel: self.interpolate(how); return 'break'
        if self.sel and ev.char and (ev.char.isdigit() or ev.char in '-.'):
            self.start_edit(None, first=ev.char); return 'break'

    def start_edit(self, ev, first=None):
        if ev is not None and self.cat_tables and not self.table and self.cv.canvasx(ev.x) >= getattr(self, 'desc_x0', 1e9):
            r = int((self.cv.canvasy(ev.y) - self.y0) // self.cell_h)
            if 0 <= r < len(self.cat_tables): self.edit_note(r)
            return
        if ev is not None:
            cell = self.cell_at(ev)
            if not cell: return
            if cell not in self.sel: self.sel = {cell}; self.anchor = cell; self.draw()
        if not self.sel: return
        m = self.model(); r, c = self.anchor if self.anchor in self.sel else sorted(self.sel)[0]
        self.cancel_edit()
        x = self.x0 + c * self.cell_w - self.cv.canvasx(0); y = self.y0 + r * self.cell_h - self.cv.canvasy(0)
        shown = m['scal'](r).show(m['rows'][r][c]); v = tk.StringVar(value=first if first is not None else shown)
        e = ttk.Entry(self.cv, textvariable=v, justify='right', font=('Consolas', 10))
        e.place(x=x, y=y, width=self.cell_w, height=self.cell_h); e.focus_set()
        if first is None: e.select_range(0, 'end')
        else: e.icursor('end')
        e.bind('<<Paste>>', self.paste_in_box)
        def enter(_=None):
            if v.get() != shown: return self.commit(v.get(), 'set')
            rest = {k: m['rows'][r][c] for k in self.sel if k != (r, c)}           # not changed: the value itself, not its rounded text
            if rest: self.write_cells(rest, f'set {shown}')
            self.cancel_edit(); self.cv.focus_set()
        self.enter_edit = enter
        e.bind('<Return>', enter); e.bind('<KP_Enter>', enter)
        e.bind('<Escape>', lambda _: (self.cancel_edit(), self.cv.focus_set())); e.bind('<FocusOut>', lambda _: self.cancel_edit())
        self.edit = e

    def cancel_edit(self):
        if self.edit: self.edit.destroy(); self.edit = None

    def apply_op(self, op):
        if not (self.table or self.cat_tables) or not self.sel: messagebox.showinfo('NC Patcher', 'Select some cells first.'); return
        self.commit(self.opv.get(), op)

    def commit(self, text, op):
        s = text.strip()
        try:
            k = float(s.replace(',', '.') if s.count(',') == 1 and '.' not in s else s)          # 11,5
        except ValueError:
            k = math.nan
        if not math.isfinite(k): messagebox.showerror('NC Patcher', f'"{text}" is not a number.'); return
        m = self.model()
        if not m: return self.cancel_edit()
        rows = m['rows']
        f = {'set': lambda v: k, 'add': lambda v: v + k, 'sub': lambda v: v - k, 'mul': lambda v: v * k,
             'pct': lambda v: v * (1 + k / 100)}[op]
        self.write_cells({cell: f(rows[cell[0]][cell[1]]) for cell in self.sel}, f'{op} {k:g}')

    def interpolate(self, how):
        """a straight line between the outermost selected cells: across, down, or both (from the block's four corners)"""
        self.cancel_edit()
        m = self.model() if self.app.rom and self.table else None
        if not m: messagebox.showinfo('NC Patcher', 'Open a table and select some cells first.'); return
        new = defs.interpolate(m['rows'], m['xs'], m['ys'], self.sel, how)
        if not new:
            messagebox.showinfo('NC Patcher', 'Select a block with at least one cell between its ends: the cells at the ends keep their '
                                              'values, the ones in between are filled in.'); return
        self.write_cells(new, {'across': 'interpolated across', 'down': 'interpolated down', 'both': 'interpolated both ways'}[how])

    def toggle3d(self):
        s = core.settings(); s.setdefault('editor', {})['show3d'] = bool(self.show3d.get()); core.save_settings(s)
        self.draw()

    def draw3d(self, m, view):
        """the surface under the grid, for tables with two axes"""
        on = bool(m and self.show3d.get() and self.table and m['xs'] and m['ys'] and min(self.shape) >= 2)
        if on != self.surf_on:
            self.surf_on = on
            if on: self.split.add(self.surf.cv, weight=2)
            else: self.split.forget(self.surf.cv)
        if not on: return
        rows, cmp, t = m['rows'], m['cmp'], self.table
        if cmp and view == 'Compare file': rows = cmp
        elif cmp and view == 'Difference': rows = [[a - b for a, b in zip(p, q)] for p, q in zip(rows, cmp)]
        xa, ya = m['xaxis'], m['yaxis']
        self.surf.show(rows, [xa.scaling.show(v) for v in m['xs']], [ya.scaling.show(v) for v in m['ys']],
                       xa.scaling.units or xa.name, ya.scaling.units or ya.name, self.sel)

    def write_cells(self, new, what):
        """{(row, col): value} into the open table. -> True if written"""
        m = self.model()
        wrong = [v for (r, _), v in new.items() if not m['scal'](r).fits(v)]
        if wrong: messagebox.showerror('NC Patcher', f'{wrong[0]:g} can\'t be stored in this table.'); return False
        out = [cell for cell, v in new.items() if not m['scal'](cell[0]).limits[0] <= v <= m['scal'](cell[0]).limits[1]]
        if out:
            lo, hi = m['scal'](out[0][0]).limits
            if not messagebox.askyesno('NC Patcher', f'{len(out)} value(s) would be outside the table\'s range '
                                                     f'({lo:g} to {hi:g}). Use them anyway?'):
                return False
        hook = getattr(self, 'before_write', None)                 # add-ons: may change or veto
        if hook and self.table:
            flip = self.table.view_cell                            # they count cells as the definition does
            new = {flip(*k): v for k, v in hook(self.table, {flip(*k): v for k, v in new.items()}).items()}
            if not new: self.cancel_edit(); self.draw(); self.cv.focus_set(); return False
        marks = set(self.edited), set(self.diff_tables)
        for (r, c), v in new.items():
            m['write'](r, c, v)
            for tb in m['tables'](r): self.mark_edited(tb)
        self.cancel_edit()
        if self.cmp: self.find_diffs()
        if marks != (self.edited, self.diff_tables): self.fill_tree()    # only when a mark in the list changes: it is slow
        self.draw(); self.cv.focus_set()
        self.app.log_to(self.app.log1, f'Edited {self.table.name if self.table else self.cat_title}: {len(new)} cell(s), {what}')
        return True

    def take_table(self, t, src):
        """the table t, values and axes, from another copy of the file. Through before_write like an edit: what an add-on refuses
        (it says why) stays as it is. -> all of it taken?"""
        rom, hook = self.app.rom, getattr(self, 'before_write', None)
        have, want = self.data(rom, t), self.data(src, t)
        new = {t.view_cell(r, c): v for r, row in enumerate(want[2]) for c, v in enumerate(row) if v != have[2][r][c]} if hook and have and want else {}
        ok = hook(t, new) if new else new
        if len(ok) < len(new):
            for k, v in ok.items(): t.write_index(rom, t.view_index(*t.view_cell(*k)), v)
            return False
        for s, e in self.spans(t): rom[s:e] = src[s:e]
        return True

    def revert_table(self):
        ts = [self.table] if self.table else (self.cat_tables or [])
        if not ts or not self.base: return
        for t in ts:
            if self.take_table(t, self.base): self.edited.discard(t.name)
        if self.cmp: self.find_diffs()
        self.fill_tree(); self.draw()

    def save(self):
        app = self.app
        p = filedialog.asksaveasfilename(title='Save edited ECU file (the open file\'s name saves over it)',
                                         initialfile=os.path.basename(app.rom_path),
                                         initialdir=os.path.dirname(app.rom_path), defaultextension='.bin', filetypes=[('ECU files', '*.bin')])
        if not p: return
        n, bak = len(self.edited), ''
        try:
            core.after_edit(app.rom, app.A)                              # what the patches work out from their tables
            b = core.save_rom(p, app.rom)
            if b: bak = f'\n\nThe old version is kept in the backups folder:\n{os.path.basename(b)}'
        except OSError as e:
            messagebox.showerror('NC Patcher', f'Could not save:\n\n{e}'); return
        app.saved_paths.append(p); app.current_file = p
        if os.path.abspath(p) != os.path.abspath(app.rom_path):          # it is the open file from now on
            app.rom_path = p; app.drop1.show(f'{os.path.basename(p)}\nCalibration {app.A["cal"]}' if app.A else os.path.basename(p))
        self.base = bytes(app.rom); self.edited.clear(); self.btn_save.config(state='disabled')
        self.fill_tree(); self.draw()
        messagebox.showinfo('NC Patcher', f'Saved:\n{p}\n\n{n} table(s) changed.{bak}')
