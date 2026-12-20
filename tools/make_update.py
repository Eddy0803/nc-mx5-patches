"""Write and sign a release's update list (update.json + update.json.sig) for the apps' auto-updater.

  python tools/make_update.py --newkey
      make the signing key (once); prints the public key for app/updater.py PUBLIC_KEY
  python tools/make_update.py --app public --version "1.3 beta" --code 10300 --notes "..." \
         --pc NCPatcher.exe --android NCPatcher-1.3-beta.apk --out <dir>
      both files go into <dir>; upload them with the release

The private key file is named by --key or the NCP_UPDATE_KEY environment variable; it lives outside every repo.
Keep a backup of it: without it the next release can't update older apps automatically."""
import argparse, hashlib, json, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'app'))
import ed25519                                                 # noqa: E402

KEY = os.environ.get('NCP_UPDATE_KEY', '')         # the private key file: outside every repo, never uploaded


def make(app, version, code, notes, files, key_seed):
    """files: {'pc' / 'android': (name as uploaded, bytes)} -> (update.json bytes, signature)"""
    m = {'app': app, 'version': version, 'code': int(code), 'notes': notes,
         'files': {k: {'name': n, 'size': len(b), 'sha256': hashlib.sha256(b).hexdigest()} for k, (n, b) in files.items()}}
    raw = json.dumps(m, indent=1).encode('utf-8')
    return raw, ed25519.sign(key_seed, raw)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--newkey', action='store_true'); ap.add_argument('--key', default=KEY)
    ap.add_argument('--app', help='the channel name, e.g. public'); ap.add_argument('--version'); ap.add_argument('--code', type=int)
    ap.add_argument('--notes', default=''); ap.add_argument('--pc'); ap.add_argument('--android')
    ap.add_argument('--pc-name'); ap.add_argument('--android-name'); ap.add_argument('--out', default='.')
    a = ap.parse_args()
    if not a.key: ap.error('name the key file with --key or NCP_UPDATE_KEY')
    if a.newkey:
        if os.path.exists(a.key): sys.exit(f'{a.key} already exists: not overwriting the signing key')
        os.makedirs(os.path.dirname(a.key), exist_ok=True)
        seed = os.urandom(32)
        with open(a.key, 'x') as f: f.write(seed.hex())
        print('public key:', ed25519.publickey(seed).hex()); return
    if not (a.app and a.version and a.code is not None and (a.pc or a.android)): ap.error('--app, --version, --code and a file')
    seed = bytes.fromhex(open(a.key).read().strip())
    files = {}
    if a.pc: files['pc'] = (a.pc_name or os.path.basename(a.pc), open(a.pc, 'rb').read())
    if a.android: files['android'] = (a.android_name or os.path.basename(a.android), open(a.android, 'rb').read())
    raw, sig = make(a.app, a.version, a.code, a.notes, files, seed)
    os.makedirs(a.out, exist_ok=True)
    open(os.path.join(a.out, 'update.json'), 'wb').write(raw)
    open(os.path.join(a.out, 'update.json.sig'), 'wb').write(sig)
    print('signed', a.app, a.version, a.code, '->', a.out)


if __name__ == '__main__':
    main()
