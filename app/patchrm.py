"""Remove the patches you untick.

With "Remove the patches I untick" on (tab 2, default on), saving takes out every patch whose box is unticked. Off: an
unticked patch stays as it is in the file (nothing ticked at all: a clean file, on or off). Removal goes in an order that keeps the
shared hooks right:
  traction control -> overrun -> OBD live data -> ignition cut -> rotational idle -> rev-match
(TC's timing hook sits in front of the ignition cut; the ignition cut, TC and rotational idle share the COP coil hook,
which goes out with the last of them).
Rev-match goes last (it sits under TC / the rotational-idle air task): the factory pedal copy goes back wherever it was.

The add-ons follow what they need: each one takes itself out when that is gone.

How: this wraps core.patch innermost (attached before the other add-ons), so it runs after they have taken
themselves out and before the installers run.
"""
import struct, sys
import core

_ST = {'remove': None, 'notes': []}
# what each patch needs: taking the base out takes these out too, and they can't be ticked without it
NEEDS = {'tc': 'igncut'}                                     # traction control: its timing pull chains through the cut
# add-ons follow by themselves (each wrapper only installs when its base is there):
#   flat-shift extras -> ignition cut, TC launch profiler -> traction control, ECU torque values -> OBD live data


def cascade(keys):
    """keys plus everything that needs one of them"""
    out = set(keys)
    while True:
        more = {k for k, base in NEEDS.items() if base in out} - out
        if not more: return out
        out |= more
OV = core.OV


def overrun_in(rom, A):
    """the overrun crackle is in the file: the spark-sum site is hooked AND its literal calls the crackle's own code
    (exhaust flames hook the same site with their own code: that is not the crackle). A calibration the crackle was never
    ported to (no spark-sum site) can't have it"""
    if not A.get('spark2_site'): return False
    site, lit = A['spark2_site'], OV.spark2_lit(A)
    if bytes(rom[site:site + 8]) != OV.spark2_hook(A): return False
    v = struct.unpack_from('>I', rom, lit)[0]
    return OV.TBL_START <= v < OV.CODE_END or OV.OLD_BASE <= v < OV.OLD_BASE + 0x400


def remove_overrun(rom, A):
    """the overrun burble out: spark2 hook, its literal and the DFCO literal back to the factory, area erased"""
    OVM = OV
    if not overrun_in(rom, A): return False
    site, orig, lit = A['spark2_site'], bytes.fromhex(A['spark2_orig']), OVM.spark2_lit(A)
    rom[site:site + 8] = orig
    rom[lit:lit + 4] = struct.pack('>I', A['spark2_term'])
    rom[A['dfco_lit']:A['dfco_lit'] + 4] = struct.pack('>I', A['dfco_routine'])
    rom[OVM.TBL_START:OVM.CODE_END] = b'\xFF' * (OVM.CODE_END - OVM.TBL_START)
    return True


def remove_revmatch(rom, A):
    """rev-match out of the pedal-copy task slot, wherever it sits: directly in the task literals, under traction control
    (TC NEXT) or under rotational idle's air task (TASK_NEXT); the factory pedal copy goes back in its place. Cross-check
    literal back to the cruise flag; tables, code, second entry, gearing and clutch-slip areas erased."""
    RV, TC, RI, LY = core.RV, core.TC, core.RI, core.RV.LY
    pc = A['pedal_copy']; two = RV.dual(A); pc2 = A.get('pedal_copy2')
    P = lambda v: struct.pack('>I', v)
    found = False
    head = struct.unpack_from('>I', rom, A['task_literals'][0])[0]
    if head == RV.CODE:
        for lit in A['task_literals']: rom[lit:lit + 4] = P(pc)
        for lit in (A['task_literals2'] if two else []): rom[lit:lit + 4] = P(pc2)
        found = True
    if struct.unpack_from('>I', rom, RV.TC_NEXT)[0] == RV.CODE and head == RV.TC_CODE:
        rom[RV.TC_NEXT:RV.TC_NEXT + 4] = P(pc)
        if two: rom[RV.TC_NEXT2:RV.TC_NEXT2 + 4] = P(pc2)
        found = True
    if RI.air_available(A) and struct.unpack_from('>I', rom, RI.TASK_NEXT)[0] == RV.CODE:
        _, ri_entry, _ = RI.assemble_task(A)
        if head == ri_entry or (head == RV.TC_CODE and struct.unpack_from('>I', rom, RV.TC_NEXT)[0] == ri_entry):
            rom[RI.TASK_NEXT:RI.TASK_NEXT + 4] = P(pc)
            if two: rom[RI.TASK_NEXT2:RI.TASK_NEXT2 + 4] = P(pc2)
            found = True
    if not found: return False
    if struct.unpack_from('>I', rom, A['crosscheck_lit'])[0] == RV.RAM_FLAG:
        rom[A['crosscheck_lit']:A['crosscheck_lit'] + 4] = P(A['cruise_flag'])
    for lo, hi in (LY.REVMATCH_TBL, LY.REVMATCH_ENTRY2, LY.REVMATCH, LY.GEARING, LY.CLUTCHSLIP):
        rom[lo:hi] = b'\xFF' * (hi - lo)
    return True


def strip(rom, A, keys, state):
    """take out the patches in keys that the file has. -> notes. Order: TC first (its timing hook sits in front of the
    ignition cut), the ignition cut before rotational idle (so the shared COP coil hook goes out with the last user)."""
    notes = []
    if 'tc' in keys and state.get('tc') and core.TC.remove(rom, A): notes.append('traction control removed')
    if 'overrun' in keys and state.get('overrun') and remove_overrun(rom, A): notes.append('overrun removed')
    if 'obdpid' in keys and state.get('obdpid') and core.OB.remove(rom): notes.append('OBD live data removed')
    if 'igncut' in keys and state.get('igncut'):
        core.remove_igncut(rom, A); notes.append('ignition cut removed')
    if 'rotidle' in keys and state.get('rotidle') and core.RI.remove(rom, A):
        notes.append('rotational idle removed')
        RI = core.RI
        if RI.installed(rom):                       # the coil hook stayed for the ignition cut / TC: keep only its chain
            keep = set(range(RI.COIL_NEXT, RI.COIL_NEXT + 4)) | {RI.VER_ADDR}       # pointer and version, drop the tables
            for x in range(RI.TBL_START, RI.TBL_END):
                if x not in keep: rom[x] = 0xFF
        ov_here = overrun_in(rom, A)                # (flames on the same site are not the crackle)
        if not ov_here:                             # the TCS button setting lives in the overrun area
            T = core.OV.TCS; rom[T['TCSA']:T['TCSV'] + 3] = b'\xFF' * (T['TCSV'] + 3 - T['TCSA'])
    if 'revmatch' in keys and state.get('revmatch') and remove_revmatch(rom, A): notes.append('rev-match removed')
    # add-ons whose base patch went: their settings tables go too (their code is already out)
    try:
        import fsplus
        if 'igncut' in keys and state.get('igncut'): rom[fsplus.AREA:fsplus.AREA_END] = b'\xFF' * (fsplus.AREA_END - fsplus.AREA)
    except ImportError:
        pass
    for f in _ST.get('also', []): f(rom, keys, state)
    return notes


def removing():
    """this save takes out what is not ticked"""
    return _ST['remove'] is not None


# the add-ons: their key in core.state -> their module (its _CORE_ST['want']: None = keep what the file has, False = take it out)
ADDONS = {'fsx': 'fsplus', 'tcp': 'tcprof', 'tqd': 'tqdemand', 'injl': 'injlearn', 'ltune': 'livetune',
          **{k: k for k in ('tqlog', 'lcpop', 'shiftctl', 'flames', 'heatguard', 'sparkres', 'drivectl', 'livesw', 'multimap', 'crankcut',
                            'ghostcam', 'fanctl', 'enginecare', 'tempgauge')}}


def addons():
    """(key, module, its _CORE_ST) of every add-on that is attached"""
    for key, name in ADDONS.items():
        m = sys.modules.get(name); st = getattr(m, '_CORE_ST', None)
        if st is not None: yield key, m, st


def keep_unticked():
    """removal is off: an add-on that is not ticked stays as it is in the file (not live tuning: it can't be in a file with other patches)"""
    for key, _, st in addons():
        if key == 'ltune' or not (st.get('want') is False or st.get('drop')): continue
        st['want'] = None
        if 'drop' in st: st['drop'] = False


def unrounded(new, file, show=lambda x: float(f'{x:g}')):
    """settings from a form, where the numbers are shown rounded: one that is still what the form shows for the file's value (show)
    is the file's own value again"""
    if isinstance(new, dict): return {k: unrounded(v, file[k], show) if k in (file or {}) else v for k, v in new.items()}
    if isinstance(new, (list, tuple)): return type(new)(unrounded(a, b, show) for a, b in zip(new, file)) if len(new) == len(file) else new
    return file if isinstance(file, float) and isinstance(new, (int, float)) and new == show(file) else new


def keep_exact(rom, A):
    """the same for every add-on's settings, just before core.patch"""
    file = core.state(rom, A)
    for key, m, st in addons():
        have = file.get(key)
        if not (isinstance(have, dict) and isinstance(st.get('want'), dict)): continue
        if hasattr(m, 'form_of'):                             # its form shows other numbers than its tables hold
            same = m.check_form(m.form_of(have))
            st['want'] = {k: have[k] if k in have and v == same.get(k) else v for k, v in st['want'].items()}
        else:
            r3 = key in ('shiftctl', 'heatguard', 'sparkres', 'enginecare')              # shown with 3 decimals
            st['want'] = unrounded(st['want'], have, (lambda x: float(f'{round(x, 3):g}')) if r3 else lambda x: float(f'{x:g}'))


def attach_core():
    if getattr(core, '_patchrm', False): return _ST
    core._patchrm = True
    _patch, _state = core.patch, core.state

    def patch(rom, A, igncut=None, revmatch=None, overrun=None, tc=None, rotidle=None, obd=None, **kw):
        keys = _ST['remove']
        notes = []
        if keys:
            st = _state(rom, A)
            want = {'igncut': igncut, 'revmatch': revmatch, 'overrun': overrun, 'tc': tc, 'rotidle': rotidle, 'obdpid': obd}
            go = cascade({k for k in keys if want.get(k) in (None, False)})
            if 'tc' in go and tc not in (None, False):
                notes.append('traction control taken out with the ignition cut (it needs it)'); tc = None
            notes = notes + strip(rom, A, go, st)
            if 'revmatch' in go:
                try:
                    import fsplus
                    fs = fsplus.attach_core()
                    if fs.get('want') is None and any(x != 0xFF for x in rom[fsplus.AREA:fsplus.PREV_SLOT]):
                        fs['want'] = fsplus.read_tables(rom)          # its settings are still in the file here
                    if fs.get('want') and fs['want'].get('SMEN', 0) > 0:
                        fs['want'] = dict(fs['want'], SMEN=0.0); notes.append('smart flat shift off (it needs rev-match)')
                except ImportError:
                    pass
            if tc is False: tc = None
            if rotidle is False: rotidle = None
        return notes + _patch(rom, A, igncut, revmatch, overrun, tc, rotidle=rotidle, obd=obd, **kw)

    core.patch = patch
    return _ST


def attach(app):
    """a 'Remove the patches I untick' box next to Save, and the save wrapper that fills _ST['remove']"""
    import tkinter as tk
    from tkinter import ttk
    attach_core()
    s = core.settings()
    app.rm_untick = tk.BooleanVar(value=bool(s.get('remove_unticked', True)))
    def remember(*_):
        s2 = core.settings(); s2['remove_unticked'] = app.rm_untick.get(); core.save_settings(s2)
    app.rm_untick.trace_add('write', remember)
    try:
        ttk.Checkbutton(app.btn_save.master, text='Remove the patches I untick', variable=app.rm_untick).pack(
            side='left', padx=(8, 0), after=app.btn_save)
    except Exception:
        pass
    _save = app.save_patched

    def ticked(): return [k for k, s in app.sections.items() if s.var is not None and s.var.get() and (k != 'tqlog' or app.ob_on.get())]
    app.keeps_unticked = lambda: not app.rm_untick.get() and bool(ticked())        # nothing ticked: a clean file (factory code + romdrop)

    def save_patched():
        boxes = {'igncut': 'ig_on', 'revmatch': 'rv_on', 'overrun': 'ov_on', 'rotidle': 'ri_on', 'tc': 'tc_on', 'obdpid': 'ob_on'}
        off = {k for k, v in boxes.items() if hasattr(app, v) and not getattr(app, v).get()}
        try:
            if app.keeps_unticked(): _ST['remove'] = None; keep_unticked()
            else: _ST['remove'] = off
            if app.rom and app.A: keep_exact(app.rom, app.A)
            _save()
        finally:
            _ST['remove'] = None

    app.save_patched = save_patched
    try:
        app.btn_save.config(command=app.save_patched)
    except Exception:
        pass
    app.after(0, lambda: deps_ui(app))


def deps_ui(app):
    """grey out (and untick) every box whose patch needs an unticked one; set up once every module has its boxes"""
    sec = getattr(app, 'sections', {})
    chk = lambda key: sec[key].chk if key in sec else None
    rules = [('tc_on', lambda: getattr(app, 'tc_chk', None), ('ig_on',)),             # traction control -> ignition cut
             ('fsx_ben', lambda: chk('fsx_brap'), ('ig_on',)),                        # DSG brap -> ignition cut
             ('fsx_smen', lambda: chk('fsx_smart'), ('rv_on', 'ig_on')),              # smart flat shift -> rev-match + cut
             ('mm_on', lambda: chk('multimap'), ('lsw_on',))]                         # 95 / 99 octane maps -> live switches
    rules += [(v, lambda k=k: chk(k), p) for v, k, p in getattr(app, 'dep_rules', [])]
    rules = [r for r in rules if hasattr(app, r[0]) and r[1]() is not None and all(hasattr(app, p) for p in r[2])]
    greyed = {}
    loading = [False]

    def apply(*_):
        if loading[0]: return                                # mid-load the boxes are half old, half new: wait
        on = app.rm_untick.get()
        for _ in range(3):                                   # chains: cut -> TC -> ...
            for var, get, parents in rules:
                w = get(); missing = on and not all(getattr(app, p).get() for p in parents)
                if missing:
                    if var not in greyed: greyed[var] = (w, str(w.cget('state')))
                    getattr(app, var).set(False); w.config(state='disabled')
                elif var in greyed:
                    w.config(state=greyed.pop(var)[1])
    for v in {p for r in rules for p in r[2]} | {'rm_untick'}:
        getattr(app, v).trace_add('write', apply)
    if hasattr(app, 'rv_on') and hasattr(app, 'heg_on'):    # ticking rev-match brings the heat guard back (off on a clean file)
        app.rv_on.trace_add('write', lambda *_: (not loading[0] and app.rv_on.get()) and app.heg_on.set(True))
    _load = app.load_rom
    def load_rom(*a, **kw):
        for w, prev in greyed.values(): w.config(state=prev)      # undo ours first; loading sets availability again
        greyed.clear(); loading[0] = True
        try:
            r = _load(*a, **kw)
        except Exception:
            loading[0] = False; raise
        # the app keeps the ignition cut / rev-match boxes across opens, so a save would put them into the next file, or
        # with removal on take them out of it: show what this file has
        try:
            if app.rom and app.A:
                st = core.state(bytearray(app.rom), app.A)
                app.ig_on.set(bool(st.get('igncut')))
                if str(app.rv_chk.cget('state')) != 'disabled': app.rv_on.set(bool(st.get('revmatch')))
        except Exception:
            pass
        loading[0] = False; apply()
        if app.rom and app.A: app.form_filled()
        return r
    app.load_rom = load_rom
    try:
        app.drop1.on_file = app.open_ecu_file                # the drop zone / browse button
    except Exception:
        pass
    app.deps_apply = apply
    apply()
