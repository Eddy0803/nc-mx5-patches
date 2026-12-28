"""The PC app's update strip (above the bottom bar): shows the version, checks GitHub at start in the background,
offers a newer version, swaps the exe and restarts. Not shown when this copy has no update channel (run from source,
or a build that is updated another way)."""
import os, subprocess, sys, tkinter as tk, webbrowser
from tkinter import messagebox, ttk
import core, updater


class UpdateBar:
    def __init__(self, app, version, T, px):
        self.app, self.version = app, version
        self.up = None; self.busy = False
        self.channel = updater.pc_channel(version)
        self.bar = tk.Frame(app, bg=T.SURFACE, highlightbackground=T.BORDER, highlightthickness=1)
        self.msg = tk.Label(self.bar, text=f'NC Patcher {version}', bg=T.SURFACE, fg=T.MUTED, font=T.FONT, anchor='w')
        self.msg.pack(side='left', padx=px(8), pady=px(3), fill='x', expand=True)
        self.auto = tk.BooleanVar(value=core.settings().get('update_check', True) is not False)
        self.chk = ttk.Checkbutton(self.bar, text='when NC Patcher starts', variable=self.auto, command=self._set_auto)
        self.chk.pack(side='right', padx=(0, px(8)))
        self.btn_check = ttk.Button(self.bar, text='Check for updates', command=self.check)
        self.btn_check.pack(side='right', padx=(0, px(6)), pady=px(3))
        self.btn_later = ttk.Button(self.bar, text='Later', command=self.later)
        self.btn_go = ttk.Button(self.bar, text='Update', command=self.update, style='Accent.TButton')
        self.pad = (0, px(6)); self.fg = (T.MUTED, T.TEXT)
        if not self.channel: return
        self.bar.pack(side='bottom', fill='x', before=app.nb)          # above the bottom bar, clear of the tabs
        updater.cleanup_old(sys.executable)
        app.after(8000, lambda: updater.cleanup_old(sys.executable))   # the copy that started us may still be closing

    # ------------------------------------------------------------------ checking
    def start(self):
        if self.channel and self.auto.get(): self.check(quiet=True)

    def _set_auto(self):
        s = core.settings(); s['update_check'] = bool(self.auto.get()); core.save_settings(s)

    def check(self, quiet=False):
        if not self.channel or self.busy: return
        notes = []
        self.app.work(lambda: updater.find_update(self.channel, 'pc', log=notes.append),
                      done=lambda up, err: self._found(up, notes, quiet))

    def _found(self, up, notes, quiet):
        if self.busy: return
        if up:
            self.up = up; self.offer(f'NC Patcher {up.version} is ready' + (f' - {up.notes}' if up.notes else ''))
        elif not quiet:
            messagebox.showinfo('NC Patcher', notes[-1] if notes else f'NC Patcher {self.version} is the newest version.')

    def offer(self, text):
        self.msg.config(text=text, fg=self.fg[1])
        self.btn_go.state(['!disabled']); self.btn_later.state(['!disabled'])
        if not self.btn_go.winfo_manager():
            self.btn_later.pack(side='right', padx=self.pad, before=self.btn_check)
            self.btn_go.pack(side='right', padx=self.pad, before=self.btn_check)

    def later(self):
        if self.busy: return
        self.btn_go.pack_forget(); self.btn_later.pack_forget()
        self.msg.config(text=f'NC Patcher {self.version}', fg=self.fg[0])

    # ------------------------------------------------------------------ installing
    def with_car(self):
        """connected, or connecting right now (Connect is disabled from the click until it ends)"""
        app = self.app
        return bool(app.pt) or 'disabled' in app.btn_conn.state()

    def update(self):
        app = self.app
        if self.busy or not self.up: return
        if self.with_car():
            messagebox.showinfo('NC Patcher', 'Disconnect from the car first (bottom bar), then press Update again.'); return
        if getattr(app.editor, 'edited', None) and not messagebox.askyesno(
                'NC Patcher', 'Edited tables are not saved yet. NC Patcher restarts to update and they will be lost.\n\n'
                              'Update anyway?'):
            return
        exe = sys.executable; folder = os.path.dirname(exe); up = self.up
        self.lose = bytes(app.rom or b'')                              # the file as it is now: what the user agreed to lose
        self.busy = True; self.btn_go.state(['disabled']); self.btn_later.state(['disabled'])
        prog = lambda f: app.ui(self.msg.config, {'text': f'Downloading NC Patcher {up.version}... {f:.0%}'})

        def job():
            new = updater.download(up, 'pc', folder, self.channel, progress=prog, name='NCPatcher.exe.new')
            updater.install_exe(new, exe)
            return exe
        app.work(job, done=lambda exe, err: self._installed(exe, err, up))

    def _installed(self, exe, err, up):
        self.busy = False
        if err:
            if getattr(err, 'readonly', False):
                messagebox.showinfo('NC Patcher', "NC Patcher can't write to its own folder, so it can't update itself here. "
                                                  'The download page opens now: replace NCPatcher.exe by hand.')
                webbrowser.open(updater.RELEASES_PAGE)
            else:
                messagebox.showerror('NC Patcher', f'The update did not work:\n{err}')
            self.offer(f'NC Patcher {up.version} is ready - the last try failed')
            return
        app = self.app; edited = app.editor.edited and bytes(app.rom) != self.lose
        if self.with_car() or app.saving or edited:                    # connected, saving or editing since: never cut that off
            self.later(); self.msg.config(text=f'NC Patcher {up.version} starts the next time you open NC Patcher')
            messagebox.showinfo('NC Patcher', f'NC Patcher {up.version} is in place. It starts the next time you open '
                                              'NC Patcher; this window keeps working until then.')
            return
        try:
            subprocess.Popen([exe], close_fds=True, env=updater.restart_env())
        except OSError as e:                                           # e.g. a virus scanner holds the new one
            updater.undo_install(exe)
            messagebox.showerror('NC Patcher', f'Windows did not start the new version, so this one is back in its place:\n\n{e}')
            self.offer(f'NC Patcher {up.version} is ready - the last try failed'); return
        app.quit_app(ask=False)
