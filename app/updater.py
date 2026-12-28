"""Auto-update: find a newer NC Patcher on GitHub, check it was signed by the owner, download it.

Every release carries update.json (version, files with size and SHA-256) and update.json.sig (Ed25519 over those exact
bytes). An update counts only if the signature matches PUBLIC_KEY, so a hijacked GitHub account can't push one.
Test hook: with the environment variable NCP_UPDATE_TEST set to a folder holding update.json, update.json.sig and the
files, that folder stands in for GitHub."""
import hashlib, http.client, json, os, re, sys, time, urllib.error, urllib.parse, urllib.request
import ed25519

PUBLIC_KEY = bytes.fromhex('1a150eded60d7292ee2ecb3b9f7f56951c922f663f72c10f33d67dd301e7ea7e')
PUBLIC_REPO = 'Eddy0803/nc-mx5-patches'
RELEASES_PAGE = f'https://github.com/{PUBLIC_REPO}/releases'
UA = 'NCPatcher-updater'
MAX_SIZE = 300 * 1024 * 1024
TRIES = 5                                                        # a download gives up after this many tries in a row that bring nothing new
RETRY_WAIT = 1.0                                                 # s between two such tries


class UpdateError(Exception):
    def __init__(self, msg, readonly=False, status=None):
        super().__init__(msg); self.readonly, self.status = readonly, status     # readonly: the folder can't be written


class Channel:
    """where to look: repo, token (None = anonymous), app (the update list's "app" must say the same), current
    (what runs now: a version string like '1.3 beta', or an int build code for a channel ordered by build code)"""
    def __init__(self, repo, token, app, current):
        self.repo, self.token, self.app, self.current = repo, token, app, current
        self.warning = None                                      # set by find_update: something the user must act on


class Update:
    def __init__(self, version, code, notes, files):
        self.version, self.code, self.notes, self.files = version, code, notes, files


def parse_version(s):
    """'1.3 beta', 'v1.3-beta', '1.3.0' -> (1, 3, 0)"""
    n = [int(x) for x in re.findall(r'\d+', str(s).split(' ')[0])][:3]
    return tuple(n + [0] * (3 - len(n)))


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *a, **k):
        return None


def _web_fetch(url, headers):
    """(status, headers, stream); redirects are returned, not followed (see _get)"""
    req = urllib.request.Request(url, headers=headers)
    try:
        r = urllib.request.build_opener(_NoRedirect).open(req, timeout=15)
        return r.status, r.headers, r
    except urllib.error.HTTPError as e:
        return e.code, e.headers, e


class _LocalFetch:
    """NCP_UPDATE_TEST: a folder stands in for one GitHub release"""
    def __init__(self, folder):
        self.folder = folder

    def __call__(self, url, headers):
        import io
        names = sorted(os.listdir(self.folder))
        if '/releases?' in url:
            rel = [{'tag_name': 'local', 'draft': False, 'assets': [
                {'name': n, 'size': os.path.getsize(os.path.join(self.folder, n)), 'url': 'local:' + n} for n in names]}]
            return 200, {}, io.BytesIO(json.dumps(rel).encode())
        p = os.path.join(self.folder, os.path.basename(url[len('local:'):]))
        if not url.startswith('local:') or not os.path.isfile(p): return 404, {}, io.BytesIO(b'')
        return 200, {'Content-Length': str(os.path.getsize(p))}, open(p, 'rb')


def _fetcher(fetch):
    if fetch: return fetch
    if os.environ.get('NCP_UPDATE_TEST'): return _LocalFetch(os.environ['NCP_UPDATE_TEST'])
    return _web_fetch


def _hdr(headers, name):
    for k in (headers.keys() if headers else ()):
        if k.lower() == name.lower(): return headers[k]
    return None


def _get(fetch, url, ch, accept, start=0):
    """follow redirects by hand: the token goes only to GitHub's API over https, never to a storage host.
    start: ask for the file from that byte on (a server may still answer 200 with all of it)"""
    for _ in range(5):
        u = urllib.parse.urlsplit(url)
        h = {'User-Agent': UA, 'Accept': accept}
        if ch.token and u.scheme == 'https' and u.netloc == 'api.github.com': h['Authorization'] = f'Bearer {ch.token}'
        if start: h['Range'] = f'bytes={start}-'
        status, headers, body = fetch(url, h)
        if status in (301, 302, 303, 307, 308):
            url = urllib.parse.urljoin(url, _hdr(headers, 'Location') or '')
            if urllib.parse.urlsplit(url).scheme not in ('https', 'local'): raise UpdateError('redirected off https')
            continue
        if status != 200 and not (start and status == 206):
            raise UpdateError(f'{url.split("?")[0]}: HTTP {status}', status=status)
        return headers, body
    raise UpdateError('too many redirects')


def _asset_url(a, ch):
    """anonymous: the plain download link (GitHub's API allows only 60 calls an hour per address, and phones share
    addresses); with a token: the API link, the only one a private repo serves"""
    return a['url'] if ch.token or not a.get('browser_download_url') else a['browser_download_url']


def _asset(fetch, a, ch):
    body = _get(fetch, _asset_url(a, ch), ch, 'application/octet-stream')[1]
    with _closing(body): return body.read(1024 * 1024)


def _key(ch, text):
    """what a version string, tag or build code sorts by on this channel; None if it has no number"""
    if isinstance(ch.current, int):
        n = re.findall(r'\d+', str(text))
        return (int(n[0]),) if n else None
    return parse_version(text) if re.search(r'\d', str(text)) else None


def _token_expiry(ch, headers):
    exp = _hdr(headers, 'GitHub-Authentication-Token-Expiration')
    if not (ch.token and exp): return
    try:
        import datetime
        days = (datetime.datetime.strptime(exp[:19], '%Y-%m-%d %H:%M:%S') - datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None)).days
        if days < 30: ch.warning = f'The update token expires in {days} days: make a new one and rebuild the app, or updates stop.'
    except ValueError:
        pass


def find_update(ch, which=None, fetch=None, log=print):
    """the newest signed release for this channel that is newer than what runs now (and has a file for `which`:
    'pc' / 'android'); else None. Errors are logged, never raised. The list order GitHub gives is not trusted."""
    fetch = _fetcher(fetch); ch.warning = None
    try:
        now = _key(ch, ch.current) or (0,)
        headers, body = _get(fetch, f'https://api.github.com/repos/{ch.repo}/releases?per_page=10', ch,
                             'application/vnd.github+json')
        with _closing(body): releases = json.loads(body.read())
        _token_expiry(ch, headers)
        cands = []
        for r in releases:
            if r.get('draft'): continue
            by = {a['name']: a for a in r.get('assets', [])}
            if 'update.json' not in by or 'update.json.sig' not in by: continue
            tag = _key(ch, r.get('tag_name', ''))               # a hint only (tags aren't signed): saves downloads
            if tag is not None and tag <= now: continue
            cands.append((tag or (0,), r, by))
        best = None
        for tag, r, by in sorted(cands, key=lambda c: c[0], reverse=True):
            if best and tag != (0,) and tag <= best[0]: break
            raw, sig = _asset(fetch, by['update.json'], ch), _asset(fetch, by['update.json.sig'], ch)
            if not ed25519.verify(PUBLIC_KEY, raw, sig):
                log(f'Update: {r.get("tag_name")} has a bad signature, ignored'); continue
            try:
                m = json.loads(raw)
                if m.get('app') != ch.app: continue
                key = _key(ch, m['code'] if isinstance(ch.current, int) else m['version'])
                files = {}
                for k, f in m['files'].items():
                    if f['name'] in by and isinstance(f['size'], int) and isinstance(f['sha256'], str):
                        files[k] = dict(f, url=_asset_url(by[f['name']], ch))
                up = Update(str(m['version']), int(m['code']), str(m.get('notes', '')), files)
            except (KeyError, TypeError, ValueError, AttributeError) as e:
                log(f'Update: {r.get("tag_name")} has a broken update list ({e}), ignored'); continue
            if key is None or key <= now or (which and which not in files): continue
            if not best or key > best[0]: best = (key, up)
        return best[1] if best else None
    except Exception as e:
        if ch.token and getattr(e, 'status', None) in (401, 403, 404):
            ch.warning = 'GitHub refused the update token (expired or wrong): make a new one and rebuild the app.'
        log(f'Update check failed: {e}')
        return None


def download(up, which, dest_dir, ch, progress=None, fetch=None, name=None):
    """download up.files[which] into dest_dir (as name, default the uploaded name); size and SHA-256 checked, else the file is deleted and UpdateError raised.
    A connection that ends early is opened again and the download goes on from there (some networks cut long ones off)"""
    f = up.files.get(which)
    if not f or not f.get('url'): raise UpdateError(f'this update has no {which} file')
    if not (isinstance(f.get('size'), int) and 0 < f['size'] <= MAX_SIZE): raise UpdateError('the update file size is not sane')
    final = os.path.join(dest_dir, name or os.path.basename(f['name'])); part = final + '.part'
    try:
        h, got, best, idle, why = hashlib.sha256(), 0, 0, 0, None
        with open(part, 'wb') as out:
            while got < f['size']:
                if idle:
                    if idle >= TRIES:
                        raise UpdateError(f'the download stopped early ({best} of {f["size"]} bytes)' + (f': {why}' if why else ''))
                    time.sleep(RETRY_WAIT)
                idle += 1                                        # until this try gets further than any before it
                try:
                    headers, body = _get(_fetcher(fetch), f['url'], ch, 'application/octet-stream', got)
                except (OSError, http.client.HTTPException) as e:
                    why = e; continue
                with _closing(body):
                    if got and not re.match(rf'bytes {got}-', _hdr(headers, 'Content-Range') or ''):
                        out.seek(0); out.truncate(); h, got = hashlib.sha256(), 0       # the whole file again: start over
                    while True:
                        try:
                            chunk = body.read(256 * 1024)
                        except (OSError, http.client.HTTPException) as e:
                            why = e; break
                        if not chunk: break
                        got += len(chunk)
                        if got > f['size']: raise UpdateError('the download is bigger than the update list says')
                        out.write(chunk); h.update(chunk)
                        if got > best: best, idle = got, 0
                        if progress: progress(min(got / f['size'], 1.0))
        if h.hexdigest() != f['sha256']: raise UpdateError('the download does not match the update list (SHA-256)')
        os.replace(part, final)
        if progress: progress(1.0)
        return final
    except UpdateError:
        _rm(part); raise
    except Exception as e:
        _rm(part); raise UpdateError(f'download failed: {e}', readonly=isinstance(e, PermissionError)) from e


class _closing:
    def __init__(self, b): self.b = b
    def __enter__(self): return self.b
    def __exit__(self, *a):
        close = getattr(self.b, 'close', None)
        if close: close()


def _rm(p):
    try:
        os.remove(p)
    except OSError:
        pass


# ---------------------------------------------------------------- the PC exe
SELF_UPDATE = True          # a build that is updated another way sets this False before the window opens


def pc_channel(version):
    """the exe's channel; None when running from source or when self-update is switched off"""
    if not getattr(sys, 'frozen', False) or not SELF_UPDATE: return None
    return Channel(PUBLIC_REPO, None, 'public', version)


def _old(exe_path):
    return os.path.join(os.path.dirname(exe_path), 'NCPatcher.old.exe')


def install_exe(new_path, exe_path):
    """Windows can't overwrite a running exe but can rename it: running exe -> NCPatcher.old.exe, new -> exe_path.
    Any failure leaves the old exe in place (or says exactly where it is) and removes the downloaded one."""
    old = _old(exe_path)
    _rm(old)
    try:
        os.replace(exe_path, old)
    except OSError as e:
        _rm(new_path)
        raise UpdateError(f"can't replace {exe_path}: {e}", readonly=isinstance(e, PermissionError)) from e
    try:
        os.replace(new_path, exe_path)
    except OSError as e:
        try:
            os.replace(old, exe_path)
        except OSError:
            _rm(new_path)
            raise UpdateError(f'the update stopped halfway: NC Patcher is now named {os.path.basename(old)} in its folder. '
                              f'Rename it back to {os.path.basename(exe_path)}. ({e})') from e
        _rm(new_path)
        raise UpdateError(f"can't put the new exe in place: {e}") from e


def undo_install(exe_path):
    """the new exe can't be started: the old one back in its place"""
    old, new = _old(exe_path), exe_path + '.new'
    try:
        if os.path.exists(exe_path): os.replace(exe_path, new)
        os.replace(old, exe_path)
    except OSError as e:
        raise UpdateError(f'the old version could not be put back. It is {os.path.basename(old)} in the folder of NC Patcher: '
                          f'rename it to {os.path.basename(exe_path)}. ({e})') from e
    _rm(new)


def cleanup_old(exe_path):
    """the exe left behind by the last update (it was still running then)"""
    _rm(_old(exe_path))


def restart_env():
    """environment for starting the new exe from the old one: without this PyInstaller treats it as a child of the
    running copy and runs it out of the old copy's unpacked folder, which is deleted when the old copy exits"""
    return dict(os.environ, PYINSTALLER_RESET_ENVIRONMENT='1')
