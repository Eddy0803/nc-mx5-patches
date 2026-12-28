"""The command-line scripts on a stock LFJ1EE ROM and on files NC Patcher made: python tests/scripts_test.py <stock LFJ1EE .bin>"""
import os, shutil, struct, subprocess, sys, tempfile

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.join(REPO, 'app'))
import core, cutchain                                          # noqa: E402

IG, AD = core.IG, core.AD
A = AD.LFJ1EE
PATCH = os.path.join(REPO, 'patches', 'lfj1ee', 'lfj1ee_igncut.patch')
fails = []
word = lambda rom, a: struct.unpack_from('>I', rom, a)[0]


def check(name, ok, info=''):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + ('' if ok else f'  {info}'))
    if not ok: fails.append(name)


def script(folder, name, rom, *args):
    """-> (exit code, what it said, the new file or None)"""
    d = tempfile.mkdtemp(dir=folder); src = os.path.join(d, 'x.bin')
    with open(src, 'wb') as f: f.write(rom)
    r = subprocess.run([sys.executable, os.path.join(REPO, 'scripts', name), src, *args], capture_output=True, text=True, encoding='utf-8')
    new = [n for n in os.listdir(d) if n != 'x.bin']
    return r.returncode, (r.stdout + r.stderr).strip(), open(os.path.join(d, new[0]), 'rb').read() if new else None


def main(path):
    stock = bytes(core.read_rom(path)); assert AD.is_cal(stock, A), 'needs a stock LFJ1EE ROM'
    tmp = tempfile.mkdtemp()
    try:
        # ---- the patch file we ship
        built = bytearray(stock); IG.install(built, keep_tables=False, A=AD.dwell(A))
        code, said, out = script(tmp, 'apply_patch.py', stock, PATCH)
        check('the shipped ignition-cut patch is what the build script makes today', out == built, (code, said[-200:]))
        check('  ... and taking it out again gives the stock file', script(tmp, 'apply_patch.py', built, PATCH)[2] == stock)
        code, said, out = script(tmp, 'upgrade_igncut.py', built, 'LAUNCH=4500')
        check('upgrade_igncut.py changes a setting', out and struct.unpack_from('>f', out, IG.TBL['LAUNCH'])[0] == 4500, said[-200:])
        # ---- traction control in front of the ignition cut
        tc = bytearray(built); core.TC.install(tc, {'EN': 1.0}, A=AD.dwell(A))
        code, said, out = script(tmp, 'apply_patch.py', tc, PATCH)
        check('apply_patch.py does not take the ignition cut from under traction control', code and out is None and 'raction control' in said, (code, said[-200:]))
        code, said, out = script(tmp, 'build_tc.py', tc, 'remove')
        check('build_tc.py takes traction control out', out == built, (code, said[-200:]))
        # ---- the per-firing cut
        chain = bytearray(stock); core.patch(chain, A, {}, cut='coil'); cutchain.chain(chain, A)
        code, said, out = script(tmp, 'upgrade_igncut.py', chain, 'LAUNCH=4500')
        check('upgrade_igncut.py leaves a file with the per-firing cut alone', code and out is None and 'NC Patcher' in said, (code, said[-200:]))
        # ---- another add-on in front of traction control's spark routine
        front = bytearray(tc); at = 0xFD43C; assert front[at:at + 8] == b'\xFF' * 8; lit = AD.spark_info(A)['term_lit']
        front[at:at + 4] = front[lit:lit + 4]; front[lit:lit + 4] = struct.pack('>I', at + 4)
        code, said, out = script(tmp, 'build_tc.py', front, 'remove')
        check('build_tc.py: an add-on in front of it goes on to the ignition cut', out and word(out, at) == word(built, lit) and word(out, lit) == at + 4, (code, said[-200:]))
    finally: shutil.rmtree(tmp, ignore_errors=True)
    print('ALL PASS' if not fails else f'{len(fails)} FAILED'); return not fails


if __name__ == '__main__':
    if len(sys.argv) != 2: sys.exit(__doc__)
    sys.exit(0 if main(sys.argv[1]) else 1)
