"""The auto-updater: finding a signed update, downloading it, installing the PC exe.
usage: python tests/updater_test.py"""
import hashlib, io, json, os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'app'))
import ed25519, updater as U                                   # noqa: E402

SEED = bytes(range(32))
U.PUBLIC_KEY = ed25519.publickey(SEED)
REPO = 'someone/somerepo'
EXE = b'new exe ' * 1000
APK = b'new apk ' * 2000


def manifest(app='public', version='1.3 beta', code=10300, files=None, seed=SEED):
    files = files or {'pc': ('NCPatcher.exe', EXE), 'android': ('NCPatcher-1.3-beta.apk', APK)}
    m = {'app': app, 'version': version, 'code': code, 'notes': 'what is new',
         'files': {k: {'name': n, 'size': len(b), 'sha256': hashlib.sha256(b).hexdigest()} for k, (n, b) in files.items()}}
    raw = json.dumps(m).encode()
    return raw, ed25519.sign(seed, raw)


class Fake:
    """GitHub as a dict: releases (newest first), each a list of (asset name, bytes)"""
    def __init__(self, releases, fail=None, redirect=False, expires=None):
        self.releases, self.fail, self.redirect, self.seen, self.expires = releases, fail, redirect, [], expires
        self.assets = {}
        for r in releases:
            for name, body in r['assets']: self.assets[len(self.assets) + 1] = (name, body)

    def __call__(self, url, headers):
        self.seen.append((url, dict(headers)))
        if self.fail == 'oserror': raise OSError('no internet')
        if self.fail == '403': return 403, {}, io.BytesIO(b'rate limited')
        if self.fail == '401': return 401, {}, io.BytesIO(b'bad credentials')
        if url.startswith(f'https://api.github.com/repos/{REPO}/releases?'):
            if self.fail == 'json': return 200, {}, io.BytesIO(b'not json')
            ids = iter(self.assets)
            out = [{'tag_name': r['tag'], 'prerelease': True, 'draft': False,
                    'assets': [{'name': n, 'id': (i := next(ids)), 'size': len(b),
                                'url': f'https://api.github.com/repos/{REPO}/releases/assets/{i}',
                                'browser_download_url': f'https://github.com/{REPO}/releases/download/{r["tag"]}/{i}'}
                               for n, b in r['assets']]}
                   for r in self.releases]
            hd = {'GitHub-Authentication-Token-Expiration': self.expires} if self.expires else {}
            return 200, hd, io.BytesIO(json.dumps(out).encode())
        if url.startswith(f'https://github.com/{REPO}/releases/download/'):
            assert 'Authorization' not in headers, 'token sent to the download host'
            body = self.assets[int(url.rsplit('/', 1)[1])][1]
            return 200, {'Content-Length': str(len(body))}, io.BytesIO(body)
        if '/releases/assets/' in url:
            i = int(url.rsplit('/', 1)[1])
            if self.redirect: return 302, {'Location': f'https://objects.example/blob/{i}'}, io.BytesIO(b'')
            return 200, {'Content-Length': str(len(self.assets[i][1]))}, io.BytesIO(self.assets[i][1])
        if url.startswith('https://objects.example/blob/'):
            assert 'Authorization' not in headers, 'token sent to the storage host'
            body = self.assets[int(url.rsplit('/', 1)[1])][1]
            return 200, {'Content-Length': str(len(body))}, io.BytesIO(body)
        return 404, {}, io.BytesIO(b'')


def release(tag='v1.3-beta', **kw):
    raw, sig = manifest(**kw)
    return {'tag': tag, 'assets': [('update.json', raw), ('update.json.sig', sig), ('NCPatcher.exe', EXE),
                                   ('NCPatcher-1.3-beta.apk', APK)]}


def pub(current='1.2.2 beta'):
    return U.Channel(REPO, None, 'public', current)


def quiet(*a): pass


def test_parse_version():
    assert U.parse_version('1.3 beta') == (1, 3, 0) == U.parse_version('1.3.0') == U.parse_version('v1.3-beta')
    assert U.parse_version('1.3.1') == (1, 3, 1)
    assert U.parse_version('1.3 beta') < U.parse_version('1.3.1 beta') < U.parse_version('1.4')


def test_newer_public_found():
    up = U.find_update(pub(), fetch=Fake([release()]), log=quiet)
    assert up and up.version == '1.3 beta' and up.code == 10300 and up.notes == 'what is new'
    assert up.files['pc']['name'] == 'NCPatcher.exe' and up.files['pc']['url'].endswith('/releases/download/v1.3-beta/3')


def test_same_or_older_none():
    assert U.find_update(pub('1.3 beta'), fetch=Fake([release()]), log=quiet) is None
    assert U.find_update(pub('1.4 beta'), fetch=Fake([release()]), log=quiet) is None


def test_bad_signature_none():
    r = release(); r['assets'][1] = ('update.json.sig', manifest(seed=bytes(32))[1])
    assert U.find_update(pub(), fetch=Fake([r]), log=quiet) is None


def test_other_channel_none():
    assert U.find_update(pub(), fetch=Fake([release(app='nightly')]), log=quiet) is None


def test_build_code_channel():
    ch = U.Channel(REPO, 'tok', 'nightly', 500000)
    rel = release(tag='p500100', app='nightly', version='1.3 beta (2026-12-21 10:00)', code=500100)
    up = U.find_update(ch, fetch=Fake([rel]), log=quiet)
    assert up and up.code == 500100
    assert U.find_update(U.Channel(REPO, 'tok', 'nightly', 500100), fetch=Fake([rel]), log=quiet) is None


def test_skips_release_without_manifest():
    bare = {'tag': 'v1.4-beta', 'assets': [('NCPatcher.exe', EXE)]}
    up = U.find_update(pub(), fetch=Fake([bare, release()]), log=quiet)
    assert up and up.version == '1.3 beta'


def test_newest_wins_whatever_the_list_order():
    old = release(); new = release(tag='v1.3.1-beta', version='1.3.1 beta', code=10301)
    for order in ([old, new], [new, old]):
        up = U.find_update(pub('1.2.2 beta'), fetch=Fake(order), log=quiet)
        assert up and up.version == '1.3.1 beta', [r['tag'] for r in order]
    assert U.find_update(pub('1.3 beta'), fetch=Fake([old, new]), log=quiet).version == '1.3.1 beta'
    p1 = release(tag='p500100', app='nightly', code=500100); p2 = release(tag='p500200', app='nightly', code=500200)
    up = U.find_update(U.Channel(REPO, 'tok', 'nightly', 500100), fetch=Fake([p1, p2]), log=quiet)
    assert up and up.code == 500200


def test_no_file_for_this_platform_is_no_update():
    pc_only = release(files={'pc': ('NCPatcher.exe', EXE)})
    assert U.find_update(pub(), 'android', fetch=Fake([pc_only]), log=quiet) is None
    assert U.find_update(pub(), 'pc', fetch=Fake([pc_only]), log=quiet).version == '1.3 beta'
    gone = release(); gone['assets'] = [a for a in gone['assets'] if a[0] != 'NCPatcher.exe']      # listed, not uploaded
    assert U.find_update(pub(), 'pc', fetch=Fake([gone]), log=quiet) is None
    older = release(tag='v1.2.9-beta', version='1.2.9 beta', code=10209)
    assert U.find_update(pub(), 'android', fetch=Fake([pc_only, older]), log=quiet).version == '1.2.9 beta'


def test_public_check_uses_one_api_call():
    fake = Fake([release()]); up = U.find_update(pub(), 'pc', fetch=fake, log=quiet)
    assert up and sum('api.github.com' in u for u, _ in fake.seen) == 1, fake.seen
    with tempfile.TemporaryDirectory() as d:
        U.download(up, 'pc', d, pub(), fetch=fake)
    assert sum('api.github.com' in u for u, _ in fake.seen) == 1


def test_token_expiry_warning():
    import datetime
    soon = (datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None) + datetime.timedelta(days=9, hours=1)).strftime('%Y-%m-%d %H:%M:%S UTC')
    far = (datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None) + datetime.timedelta(days=200)).strftime('%Y-%m-%d %H:%M:%S UTC')
    rel = release(tag='p500100', app='nightly', code=500100)
    ch = U.Channel(REPO, 'tok', 'nightly', 1); U.find_update(ch, fetch=Fake([rel], expires=soon), log=quiet)
    assert ch.warning and '9 days' in ch.warning, ch.warning
    ch = U.Channel(REPO, 'tok', 'nightly', 1); U.find_update(ch, fetch=Fake([rel], expires=far), log=quiet)
    assert not ch.warning
    ch = U.Channel(REPO, 'tok', 'nightly', 1)
    assert U.find_update(ch, fetch=Fake([rel], fail='401'), log=quiet) is None and 'token' in ch.warning
    ch = pub(); U.find_update(ch, fetch=Fake([release()], fail='403'), log=quiet)
    assert not ch.warning                                             # the public app: a rate limit is not the user's problem


def test_token_only_over_https_to_the_api_host():
    seen = []
    def fetch(url, headers): seen.append(dict(headers)); return 200, {}, io.BytesIO(b'')
    ch = U.Channel(REPO, 'tok', 'nightly', 1)
    for url in ('http://api.github.com/x', 'https://api.github.com.evil.example/x', 'https://github.com/x'):
        U._get(fetch, url, ch, 'a')
    assert not any('Authorization' in h for h in seen)
    U._get(fetch, 'https://api.github.com/x', ch, 'a'); assert seen[-1]['Authorization'] == 'Bearer tok'


def test_network_errors_mean_no_update():
    for fail in ('oserror', '403', 'json'):
        seen = []
        assert U.find_update(pub(), fetch=Fake([release()], fail=fail), log=seen.append) is None
        assert seen, f'{fail}: nothing logged'


def test_token_sent_to_github_only():
    fake = Fake([release(tag='p500100', app='nightly', code=500100)], redirect=True)
    ch = U.Channel(REPO, 'tok', 'nightly', 1)
    up = U.find_update(ch, fetch=fake, log=quiet)
    assert all(h.get('Authorization') == 'Bearer tok' for u, h in fake.seen if 'api.github.com' in u)
    with tempfile.TemporaryDirectory() as d:
        U.download(up, 'android', d, ch, fetch=fake)


def test_private_redirect_drops_auth():
    fake = Fake([release()], redirect=True)
    ch = U.Channel(REPO, 'tok', 'public', '1.0')
    up = U.find_update(ch, fetch=fake, log=quiet)
    with tempfile.TemporaryDirectory() as d:
        p = U.download(up, 'pc', d, ch, fetch=fake)
        assert open(p, 'rb').read() == EXE
    assert any(u.startswith('https://objects.example/') for u, _ in fake.seen)


def test_download_ok():
    fake = Fake([release()])
    up = U.find_update(pub(), fetch=fake, log=quiet)
    with tempfile.TemporaryDirectory() as d:
        p = U.download(up, 'android', d, pub(), fetch=fake)
        assert os.path.basename(p) == 'NCPatcher-1.3-beta.apk' and open(p, 'rb').read() == APK
        assert os.listdir(d) == ['NCPatcher-1.3-beta.apk']


def test_download_custom_name():
    fake = Fake([release()]); up = U.find_update(pub(), fetch=fake, log=quiet)
    with tempfile.TemporaryDirectory() as d:
        p = U.download(up, 'pc', d, pub(), fetch=fake, name='NCPatcher.exe.new')
        assert p == os.path.join(d, 'NCPatcher.exe.new') and open(p, 'rb').read() == EXE


def test_bad_hash_deletes_file():
    rel = release(); raw, sig = manifest()
    rel['assets'][2] = ('NCPatcher.exe', EXE[:-1] + b'X')            # same size, other bytes
    fake = Fake([rel]); up = U.find_update(pub(), fetch=fake, log=quiet)
    with tempfile.TemporaryDirectory() as d:
        try:
            U.download(up, 'pc', d, pub(), fetch=fake); raise AssertionError('no error')
        except U.UpdateError:
            pass
        assert os.listdir(d) == []


def test_short_download_deletes_file():
    rel = release(); rel['assets'][2] = ('NCPatcher.exe', EXE[:100])
    fake = Fake([rel]); up = U.find_update(pub(), fetch=fake, log=quiet)
    with tempfile.TemporaryDirectory() as d:
        try:
            U.download(up, 'pc', d, pub(), fetch=fake); raise AssertionError('no error')
        except U.UpdateError:
            pass
        assert os.listdir(d) == []


class Cut:
    """a host that ends every connection after `n` bytes; ranges: it can go on from a byte; how: 'end' or 'error'"""
    def __init__(self, fake, n, ranges=True, how='end', refuse=0):
        self.fake, self.n, self.ranges, self.how, self.refuse, self.asked = fake, n, ranges, how, refuse, []

    def __call__(self, url, headers):
        status, hd, body = self.fake(url, headers); data = body.read()
        if status != 200 or data != EXE: return status, hd, io.BytesIO(data)
        self.asked.append(headers.get('Range'))
        if len(self.asked) > 1 and self.refuse: self.refuse -= 1; raise OSError('no route')
        start = int(headers['Range'][6:-1]) if 'Range' in headers and self.ranges else 0
        s = io.BytesIO(data[start:start + self.n])
        if self.how == 'error':
            read = s.read
            def broken(k=-1):
                b = read(k)
                if not b: raise ConnectionResetError('reset')
                return b
            s.read = None; s = type('S', (), {'read': staticmethod(broken), 'close': staticmethod(lambda: None)})()
        return (206, {'Content-Range': f'bytes {start}-{len(data) - 1}/{len(data)}'}, s) if start else (200, {}, s)


def cut(n, **kw):
    """-> (the file or None, the Range headers asked, progress)"""
    U.RETRY_WAIT = 0
    try:
        fake = Fake([release()]); up = U.find_update(pub(), fetch=fake, log=quiet); c, prog = Cut(fake, n, **kw), []
        with tempfile.TemporaryDirectory() as d:
            try: p = U.download(up, 'pc', d, pub(), progress=prog.append, fetch=c)
            except U.UpdateError as e: assert os.listdir(d) == []; return None, c.asked, str(e)
            return open(p, 'rb').read(), c.asked, prog
    finally:
        U.RETRY_WAIT = 1.0


def test_cut_off_download_goes_on():
    n = len(EXE) // 7 + 1
    data, asked, prog = cut(n)
    assert data == EXE and asked == [None] + [f'bytes={n * i}-' for i in range(1, len(asked))] and len(asked) > 5, asked
    assert prog == sorted(prog) and prog[-1] == 1.0


def test_connection_reset_and_refused_goes_on():
    assert cut(len(EXE) // 2 + 1, how='error')[0] == EXE
    assert cut(len(EXE) // 2 + 1, refuse=U.TRIES - 2)[0] == EXE


def test_gives_up_when_nothing_more_comes():
    data, asked, err = cut(len(EXE) // 2 + 1, refuse=99)
    assert data is None and len(asked) <= U.TRIES + 1 and 'stopped early' in err and 'no route' in err, (asked, err)


def test_host_that_cannot_resume():
    data, asked, err = cut(len(EXE) // 2 + 1, ranges=False)          # always the start again: ends, with nothing left behind
    assert data is None and len(asked) <= U.TRIES + 1 and 'stopped early' in err, (asked, err)


def test_progress_called():
    fake = Fake([release()]); up = U.find_update(pub(), fetch=fake, log=quiet); got = []
    with tempfile.TemporaryDirectory() as d:
        U.download(up, 'android', d, pub(), progress=got.append, fetch=fake)
    assert got and got[-1] == 1.0 and all(0 <= f <= 1 for f in got)


def test_local_folder_hook():
    raw, sig = manifest()
    with tempfile.TemporaryDirectory() as src, tempfile.TemporaryDirectory() as d:
        for n, b in (('update.json', raw), ('update.json.sig', sig), ('NCPatcher.exe', EXE)):
            open(os.path.join(src, n), 'wb').write(b)
        os.environ['NCP_UPDATE_TEST'] = src
        try:
            up = U.find_update(pub(), log=quiet)
            assert up and up.version == '1.3 beta'
            assert open(U.download(up, 'pc', d, pub()), 'rb').read() == EXE
        finally:
            del os.environ['NCP_UPDATE_TEST']


def test_make_update_roundtrip():
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
    import make_update
    raw, sig = make_update.make('public', '1.3.1 beta', 10301, 'fixes',
                                {'pc': ('NCPatcher.exe', EXE), 'android': ('NCPatcher-1.3.1-beta.apk', APK)}, SEED)
    assert ed25519.verify(ed25519.publickey(SEED), raw, sig)
    m = json.loads(raw)
    assert m['files']['pc'] == {'name': 'NCPatcher.exe', 'size': len(EXE), 'sha256': hashlib.sha256(EXE).hexdigest()}
    rel = {'tag': 'v1.3.1-beta', 'assets': [('update.json', raw), ('update.json.sig', sig), ('NCPatcher.exe', EXE)]}
    up = U.find_update(pub('1.3 beta'), fetch=Fake([rel]), log=quiet)
    assert up and up.version == '1.3.1 beta' and up.code == 10301


def _exe_dir(d):
    exe = os.path.join(d, 'NCPatcher.exe'); new = os.path.join(d, 'NCPatcher.exe.new')
    open(exe, 'wb').write(b'old'); open(new, 'wb').write(b'new')
    return exe, new


def test_install_exe_swaps():
    with tempfile.TemporaryDirectory() as d:
        exe, new = _exe_dir(d)
        open(os.path.join(d, 'NCPatcher.old.exe'), 'wb').write(b'older')
        U.install_exe(new, exe)
        assert open(exe, 'rb').read() == b'new' and not os.path.exists(new)
        assert open(os.path.join(d, 'NCPatcher.old.exe'), 'rb').read() == b'old'


def test_install_exe_restores_on_failure():
    with tempfile.TemporaryDirectory() as d:
        exe, new = _exe_dir(d)
        real, calls = os.replace, []
        def flaky(a, b):
            calls.append((a, b))
            if len(calls) == 2: raise PermissionError('locked')
            real(a, b)
        U.os.replace = flaky
        try:
            try:
                U.install_exe(new, exe); raise AssertionError('no error')
            except U.UpdateError:
                pass
        finally:
            U.os.replace = real
        assert open(exe, 'rb').read() == b'old'


def test_install_exe_readonly_folder():
    with tempfile.TemporaryDirectory() as d:
        exe, new = _exe_dir(d)
        real = os.replace
        def denied(a, b): raise PermissionError('access denied')
        U.os.replace = denied
        try:
            try:
                U.install_exe(new, exe); raise AssertionError('no error')
            except U.UpdateError as e:
                assert e.readonly
        finally:
            U.os.replace = real
        assert open(exe, 'rb').read() == b'old'


def test_install_exe_failure_removes_the_new_file_and_tells_the_truth():
    with tempfile.TemporaryDirectory() as d:
        exe, new = _exe_dir(d)
        real, calls = os.replace, []
        def flaky(a, b):
            calls.append((a, b))
            if len(calls) >= 2: raise PermissionError('locked')         # new can't go in, and the old one can't go back
            real(a, b)
        U.os.replace = flaky
        try:
            try:
                U.install_exe(new, exe); raise AssertionError('no error')
            except U.UpdateError as e:
                assert 'NCPatcher.old.exe' in str(e) and 'rename' in str(e).lower(), str(e)
        finally:
            U.os.replace = real
        assert not os.path.exists(new)


def test_cleanup_old():
    with tempfile.TemporaryDirectory() as d:
        exe, _ = _exe_dir(d); old = os.path.join(d, 'NCPatcher.old.exe')
        open(old, 'wb').write(b'x')
        U.cleanup_old(exe); assert not os.path.exists(old)
        U.cleanup_old(exe)                                           # nothing there: no error


def test_pc_channel_off_when_not_frozen():
    assert not getattr(sys, 'frozen', False)
    assert U.pc_channel('1.3 beta') is None


def test_pc_channel_public_exe():
    sys.frozen = True
    try:
        ch = U.pc_channel('1.3 beta')
        assert ch and ch.repo == U.PUBLIC_REPO and ch.token is None and ch.app == 'public' and ch.current == '1.3 beta'
        U.SELF_UPDATE = False                                        # a build that updates another way switches it off
        assert U.pc_channel('1.3 beta') is None
    finally:
        U.SELF_UPDATE = True; del sys.frozen


def test_updater_names_nothing_private():
    src = open(U.__file__, encoding='utf-8').read() + open(os.path.join(os.path.dirname(U.__file__), '..', 'tools', 'make_update.py'), encoding='utf-8').read()
    for word in ('pers' + 'onal', 'Users' + chr(92), 'Users/'):
        assert word not in src, word


if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'): f(); print('ok', n)
    print('ALL PASS')
