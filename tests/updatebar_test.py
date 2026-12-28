"""The PC update bar end to end, window hidden: a newer signed version in a local folder (NCP_UPDATE_TEST) is found at
start, Update downloads it, swaps the exe and starts it.  usage: python tests/updatebar_test.py"""
import hashlib, json, os, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'app')); sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import ed25519, updater, make_update                           # noqa: E402

SEED = bytes(range(32)); updater.PUBLIC_KEY = ed25519.publickey(SEED)
NEW = b'MZ new exe' * 5000


def wait(app, cond, secs=20):
    t = time.time()
    while not cond():
        app.update()
        if time.time() - t > secs: raise AssertionError('timed out')
        time.sleep(0.02)


def main():
    with tempfile.TemporaryDirectory() as src, tempfile.TemporaryDirectory() as inst:
        raw, sig = make_update.make('public', '9.9 beta', 90900, 'test notes', {'pc': ('NCPatcher.exe', NEW)}, SEED)
        for n, b in (('update.json', raw), ('update.json.sig', sig), ('NCPatcher.exe', NEW)):
            open(os.path.join(src, n), 'wb').write(b)
        exe = os.path.join(inst, 'NCPatcher.exe'); open(exe, 'wb').write(b'old exe')
        open(os.path.join(inst, 'NCPatcher.old.exe'), 'wb').write(b'left from last time')
        os.environ['NCP_UPDATE_TEST'] = src
        sys.frozen = True; sys.executable = exe
        import updatebar
        started, shown = [], []
        updatebar.subprocess.Popen = lambda args, **k: started.append((args, k))
        updatebar.messagebox.showinfo = lambda *a, **k: shown.append(a)
        updatebar.messagebox.showerror = lambda *a, **k: shown.append(a)
        import ncpatcher
        updater.SELF_UPDATE = True                                 # (a build may switch it off at import)
        app = ncpatcher.App(); app.withdraw()
        assert not os.path.exists(os.path.join(inst, 'NCPatcher.old.exe')), 'old exe not cleaned up'
        quit_called = []
        app.quit_app = lambda ask=True: quit_called.append(ask)
        U = app.updates
        app.geometry('+4000+4000'); app.deiconify(); app.update()   # shown, but off the screen
        assert U.bar.winfo_manager() and not U.btn_go.winfo_manager(), 'the strip is there, Update is not offered yet'
        U.start()
        wait(app, lambda: U.btn_go.winfo_manager())
        assert U.msg.cget('text') == 'NC Patcher 9.9 beta is ready - test notes', U.msg.cget('text')
        print('ok update offered:', U.msg.cget('text'))
        app.update()
        for w in (U.btn_go, U.btn_later, U.btn_check):             # nothing lies over the buttons (the feedback row did)
            x, y = w.winfo_rootx() + w.winfo_width() // 2, w.winfo_rooty() + w.winfo_height() // 2
            assert app.winfo_containing(x, y) is w, f'{w} is covered by {app.winfo_containing(x, y)}'
        fb = app.btn_problem.master
        assert len(fb.winfo_children()) == 2, 'the feedback row is back to two buttons (more cover the Datalog tab)'
        print('ok buttons visible, feedback row unchanged')
        app.withdraw()
        app.pt = object()                                          # connected to the car: refused
        U.update(); assert shown and 'Disconnect' in shown[-1][1] and not started
        app.pt = None
        real_download = updater.download
        def slow(*a, **k):                                         # the user connects to the car while it downloads
            r = real_download(*a, **k); app.pt = object(); return r
        updater.download = slow
        U.update(); U.update()                                     # a second click while busy does nothing
        wait(app, lambda: not U.busy)
        app.update()
        assert open(exe, 'rb').read() == NEW and not started and not quit_called, 'no restart while connected to the car'
        assert 'next time' in shown[-1][1], shown[-1]
        print('ok connected during the download: in place, no restart')
        for what in ('edit', 'save'):                              # the same for a table edited, or a save started, while it downloads
            def slow(*a, **k):
                r = real_download(*a, **k)
                if what == 'edit': app.rom = bytearray(b'edited'); app.editor.edited.add('a table')
                else: app.saving = True
                return r
            updater.download = slow; app.pt = None; open(exe, 'wb').write(b'old exe'); shown.clear()
            U.up = updater.find_update(U.channel, 'pc', log=print); U.update(); wait(app, lambda: not U.busy); app.update()
            assert open(exe, 'rb').read() == NEW and not started and not quit_called and 'next time' in shown[-1][1], (what, shown)
            app.rom = None; app.editor.edited.clear(); app.saving = False
        print('ok edited or saving during the download: in place, no restart')
        updater.download = real_download
        def refused(*a, **k): raise OSError(22, 'virus', None, 225)
        works, updatebar.subprocess.Popen = updatebar.subprocess.Popen, refused; open(exe, 'wb').write(b'old exe'); shown.clear()
        U.up = updater.find_update(U.channel, 'pc', log=print); U.update(); wait(app, lambda: not U.busy); app.update()
        assert open(exe, 'rb').read() == b'old exe' and shown and not quit_called and U.btn_go.winfo_manager(), (shown, quit_called)
        assert os.listdir(inst) == ['NCPatcher.exe'], os.listdir(inst)
        print('ok the new exe does not start: said, the old one is back'); updatebar.subprocess.Popen = works
        open(exe, 'wb').write(b'old exe')
        U.up = updater.find_update(U.channel, 'pc', log=print); U.update()
        wait(app, lambda: quit_called); assert quit_called == [False], 'asked again before the restart'
        assert open(exe, 'rb').read() == NEW and len(started) == 1 and started[0][0] == [exe]
        assert started[0][1]['env'].get('PYINSTALLER_RESET_ENVIRONMENT') == '1', 'the new exe would run out of the old one\'s temp folder'
        print('ok swapped, new exe started with a clean environment, app closing')
        app.destroy()
    print('ALL PASS')


if __name__ == '__main__':
    main()
