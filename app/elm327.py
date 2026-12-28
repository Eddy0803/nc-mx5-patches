"""ELM327-compatible adapters (vLinker FS / MC / BM, OBDLink, genuine ELM327 ...): live values, datalogging, ROM read
and flashing. It offers the calls of j2534.PassThru (open, version, connect_iso15765, request, close), so the ECU
reader and OBD-II code work unchanged, plus raw-frame calls (send_frame, recv_frame, cf_gap_s, trace) for flashing.

How an ELM327 is made to do what it was not built for:
  * requests of up to 7 bytes: the adapter's own ISO-TP (CAN auto formatting on); it puts long answers together itself.
  * longer requests (the loader upload, 34 / 36): STN chips (OBDLink, some vLinkers) send them whole with STPX. Any
    other adapter: CAN auto formatting off, and we send the first frame, wait for the ECU's flow control and send the
    consecutive frames ourselves, one command each.
  * raw frames to our loader: an ELM327 only hears the ECU while it waits after a command it sent. So every frame is
    held back until the next one is sent (then it goes without waiting, ATR0) or until an answer is wanted (then it
    goes with waiting for one answer, ATR1 + the response count digit). Longer waits continue in monitor mode (ATMA).

The link is a byte pipe: a COM port on Windows (USB adapters show up as one; Bluetooth ones too once paired), or
the phone's USB / Bluetooth link (mobile_api passes its own transport).
"""
import re, threading, time

HEX = re.compile(r'^[0-9A-F]+$')
BAUDS = (115200, 38400, 230400, 500000, 9600)
MAX_SF = 7                      # the adapter's own ISO-TP sends single frames only (7 data bytes)
_k32 = None


def _kernel():
    global _k32, wintypes, ctypes, INVALID
    if _k32 is None:
        import ctypes
        from ctypes import wintypes
        _k32 = ctypes.WinDLL('kernel32', use_last_error=True)
        _k32.CreateFileW.restype = wintypes.HANDLE
        _k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
                                     wintypes.DWORD, wintypes.HANDLE]
        INVALID = wintypes.HANDLE(-1).value
    return _k32


class ElmError(Exception):
    link = True                    # the link's trouble: a running datalog tries again


def list_ports():
    """COM ports Windows knows about (read from the registry, read-only)"""
    import winreg
    out = []
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DEVICEMAP\SERIALCOMM') as k:
            i = 0
            while True:
                try: name, port, _ = winreg.EnumValue(k, i)
                except OSError: break
                out.append((port, name.rsplit('\\', 1)[-1])); i += 1
    except OSError:
        pass
    return sorted(out, key=lambda p: int(re.sub(r'\D', '', p[0]) or 0))


class Serial:
    """a Windows COM port (Windows API, no extra packages)"""
    def __init__(self, port, baud):
        k = _kernel()
        self.h = k.CreateFileW('\\\\.\\' + port, 0xC0000000, 0, None, 3, 0, None)
        if self.h in (None, INVALID): raise ElmError(f'could not open {port} (in use by another program?)')
        dcb = ctypes.create_string_buffer(28); ctypes.c_uint32.from_buffer(dcb).value = 28
        k.GetCommState(self.h, dcb)
        if not k.BuildCommDCBW(f'baud={baud} parity=N data=8 stop=1 dtr=on rts=on', dcb): dcb = None
        else: dcb[25] = b'>'                                       # EvtChar: FTDI chips then pass a reply on at its '>', not 16 ms later
        if dcb is None or not k.SetCommState(self.h, dcb):
            self.close(); raise ElmError(f'{port}: could not set {baud} baud')
        to = (wintypes.DWORD * 5)(0xFFFFFFFF, 0xFFFFFFFF, 20, 0, 500)   # reads return as soon as data arrives, or after 20 ms
        k.SetCommTimeouts(self.h, ctypes.byref(to)); k.SetCommMask(self.h, 2)      # EV_RXFLAG: turns the EvtChar on
        k.PurgeComm(self.h, 0x0F)

    def write(self, b):
        n = wintypes.DWORD(); _k32.WriteFile(self.h, b, len(b), ctypes.byref(n), None)

    def read(self, k=256):
        buf = ctypes.create_string_buffer(k); n = wintypes.DWORD()
        if not _k32.ReadFile(self.h, buf, k, ctypes.byref(n), None): raise ElmError('the adapter was disconnected')
        return buf.raw[:n.value]

    def purge(self):
        _k32.PurgeComm(self.h, 0x0F)

    def close(self):
        if self.h not in (None, INVALID): _k32.CloseHandle(self.h)
        self.h = None


class SerialPipe:
    """a Serial as a byte pipe: read(timeout) -> bytes (empty: nothing yet)"""
    def __init__(self, s, name):
        self.s, self.name = s, name

    def write(self, b): self.s.write(b)

    def read(self, timeout):
        end = time.monotonic() + timeout
        while True:
            d = self.s.read()
            if d or time.monotonic() >= end: return d
            time.sleep(0.001)

    def purge(self): self.s.purge()

    def close(self): self.s.close()


class Elm327:
    def __init__(self, port=None, transport=None, log=None):
        self.port, self.t, self.ident = port, transport, ''
        self.log = log or (lambda s: None)
        self.again = (lambda: None) if port else None    # opens the same link anew (reopen); a COM port: open() does it
        self.tx_id, self.rx_id = 0x7E0, 0x7E8
        self.cf_gap_s = 0.0                  # minimum gap between our consecutive frames
        self.trace = None                    # optional callback(direction, can_id, data) for every CAN frame
        self.slow_link = True                # no long bursts: the ECU is read with plain requests, not through the loader
        self.cut = False                     # the last answer was too long for the adapter (its buffer ran over)
        self.stn = False                     # STN chip: STPX sends long requests whole
        self.mode = None; self.st = None; self.resp = None; self.at = None
        self.rx = []                         # frames heard and not taken yet: (id, data)
        self.held = None                     # the raw frame held back until we know whether to wait after it
        self.owed = False                    # the last command's '>' has not come: its answer is still on the way
        self.stats = {'tx': 0, 'rx': 0, 'cmds': 0}
        self.lock = threading.RLock()        # one command at a time (the datalog and the screen share the adapter)

    # ---------------------------------------------------------------- the text link
    def _read_to_prompt(self, timeout):
        out, end = b'', time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0: self.owed = True; return None
            d = self.t.read(min(0.2, max(0.001, left)))
            if d is None: raise ElmError('the adapter link closed')
            out += d
            if b'>' in out: self.owed = False; return out.split(b'>')[0].decode(errors='replace')

    def _settle(self, timeout):
        """the answer still owed comes first, else every one from now on is one behind. Waited for once: when nothing comes in
        this time either, its '>' was lost on the way"""
        r = self._read_to_prompt(timeout) if self.owed else None
        self.owed = False
        return r

    def _cmd(self, text, timeout=1.0):
        """send one line, return the reply text up to the '>' prompt (None: no prompt in time)"""
        if self.t is None: raise ElmError('the adapter link is closed')
        self._settle(timeout)
        if hasattr(self.t, 'purge'): self.t.purge()
        self.t.write(text.encode() + b'\r'); self.stats['cmds'] += 1
        return self._read_to_prompt(timeout)

    def _ok(self, c, timeout=1.0):
        r = self._cmd(c, timeout)
        if r is None: r = self._cmd(c, timeout)                     # a setting: sending it twice changes nothing
        if r is None or '?' in r: raise ElmError(f'the adapter did not accept {c} ({(r or "no answer").strip()})')
        return r

    def open(self):
        if self.t is not None:                                   # a link from the phone: no baud rates to try
            self.owed = False; self._cmd('', 0.3); self.owed = False
            r = self._cmd('ATI', 1.5)
            if not r or '?' in r and 'ELM' not in r.upper(): raise ElmError('no ELM327 adapter answered')
            self.ident = r.strip().splitlines()[-1].strip() if r.strip() else 'ELM327'
            return
        for baud in BAUDS:
            try:
                s = Serial(self.port, baud)
            except ElmError:
                if baud == BAUDS[0]: raise
                continue
            self.t = SerialPipe(s, self.port)
            try:
                self.owed = False; self._cmd('', 0.3); self.owed = False     # flush anything half-typed
                r = self._cmd('ATI', 0.6)
            except Exception:
                self.t.close(); self.t = None; raise                 # unplugged meanwhile: don't keep the port
            if r and 'ELM' in r.upper():
                self.ident = r.strip().splitlines()[-1].strip(); return
            self.t.close(); self.t = None
        raise ElmError(f'no ELM327 adapter answered on {self.port}')

    def version(self):
        return f'{self.ident} on {self.port or getattr(self.t, "name", "link")}' + \
               (f' ({self.t.where})' if getattr(self.t, 'where', '') else '')

    def connect_iso15765(self, tx_id=0x7E0, rx_id=0x7E8, baud=500000):
        self.tx_id, self.rx_id = tx_id, rx_id
        self._cmd('ATZ', 2.0); self._cmd('ATE0')                      # reset, echo off
        for c in ('ATL0', 'ATS0', 'ATH0', 'ATSP6', 'ATCAF1', 'ATAT1', 'ATST40', f'ATSH{tx_id:03X}', f'ATCRA{rx_id:03X}'):
            self._ok(c)
        self.mode, self.st, self.resp, self.at = 'iso', 0x40, True, 1
        self.rx.clear(); self.held = None
        r = self._cmd('0100', 5.0)                                    # first request also opens the CAN link
        if r is None or not any(HEX.match(l) for l in self._lines(r)):
            raise ElmError(f'no reply from the ECU ({(r or "nothing").strip()}). Ignition on?')
        r = self._cmd('STI', 1.0)                                     # STN chips name themselves; others answer '?'
        self.stn = bool(r) and 'STN' in r.upper() and '?' not in r
        self.log(f'adapter: {self.ident}' + (f' ({r.strip()}: long requests with STPX)' if self.stn else
                                              ' (long requests frame by frame)'))

    def reopen(self):
        """the link died: open it again and go back to the same ECU"""
        try: self.t.close()
        except Exception: pass
        self.t = self.again() if self.again else None
        self.mode = None; self.rx.clear(); self.held = None
        self.open(); self.connect_iso15765(self.tx_id, self.rx_id)

    def close(self):
        if self.t:
            try: self._flush(); self._cmd('ATPC', 0.3)
            except Exception: pass
            self.t.close(); self.t = None

    def listen_all(self, listen_only=True):
        raise ElmError('the CAN sniffer needs the OBDX (an ELM327 cannot listen to the whole bus fast enough)')

    def stop_network(self): pass

    # ---------------------------------------------------------------- settings, only sent when they change
    def _set_mode(self, m):
        if m == self.mode: return
        if self.mode == 'raw': self._flush()
        if m == 'iso': cmds = ('ATCAF1', 'ATH0', 'ATAT1')
        else: cmds = ('ATCAF0', 'ATH1', 'ATAT0')                   # raw: we see each frame and its id, timing ours
        for c in cmds: self._ok(c)
        self.mode = m; self.at = 1 if m == 'iso' else 0

    def _set_st(self, ms):
        v = max(1, min(255, int(ms / 4 + 0.999)))
        if v != self.st: self._ok(f'ATST{v:02X}'); self.st = v

    def _set_resp(self, on):
        if on != self.resp: self._ok('ATR1' if on else 'ATR0'); self.resp = on

    # ---------------------------------------------------------------- replies
    @staticmethod
    def _lines(text):
        return [l.strip().replace(' ', '').upper() for l in re.split(r'[\r\n]+', text) if l.strip()]

    @staticmethod
    def parse(text):
        """ELM reply text (headers off, auto-format on) -> list of message payloads"""
        msgs, cur, need = [], None, 0
        for l in Elm327._lines(text):
            m = re.match(r'^([0-9A-F]):([0-9A-F]*)$', l)
            if m and cur is not None:
                cur += bytes.fromhex(m.group(2)[:len(m.group(2)) // 2 * 2])
                if len(cur) >= need: msgs.append(bytes(cur[:need])); cur = None
            elif re.match(r'^[0-9A-F]{3}$', l):                         # multi-frame: total length first
                cur, need = bytearray(), int(l, 16)
            elif HEX.match(l) and len(l) % 2 == 0:
                msgs.append(bytes.fromhex(l))
        return msgs

    def _raw_frames(self, text):
        """raw mode reply text (headers on) -> frames, into self.rx"""
        n = 0
        for l in self._lines(text or ''):
            if not HEX.match(l) or len(l) < 3 or len(l) % 2 == 0 or len(l) > 19: continue
            fid, d = int(l[:3], 16), bytes.fromhex(l[3:])
            self.rx.append((fid, d)); self.stats['rx'] += 1; n += 1
            if self.trace: self.trace('RX', fid, d)
        return n

    @staticmethod
    def _trouble(text):
        u = (text or '').upper()
        return next((w for w in ('CAN ERROR', 'BUS ERROR', 'BUFFER FULL', 'DATA ERROR', 'FB ERROR', 'LV RESET') if w in u), None)

    # ---------------------------------------------------------------- raw frames (our loader)
    def _send_raw(self, data, wait_ms=None, one=True):
        """one CAN frame on tx_id; wait_ms None: don't listen after it, else listen that long (one=True: until the
        first answer)"""
        self._set_mode('raw')
        h, quiet = bytes(data).hex().upper(), self.owed
        if wait_ms is None:
            self._set_resp(False); r = self._cmd(h, 1.0)
        else:
            self._set_resp(True); self._set_st(min(wait_ms, 1020))
            r = self._cmd(h + ('1' if one else ''), min(wait_ms, 1020) / 1000 + 1.5)
        if r is None and quiet: raise ElmError('the adapter stopped answering')     # twice in a row; once: no answer heard
        self.stats['tx'] += 1
        if self.trace: self.trace('TX', self.tx_id, bytes(data))
        bad = self._trouble(r)
        if bad: self.log(f'adapter: {bad}')
        if wait_ms is not None: self._raw_frames(r)
        if self.cf_gap_s and wait_ms is None: time.sleep(self.cf_gap_s)

    def _flush(self):
        if self.held is not None:
            d, self.held = self.held, None
            self._send_raw(d)

    def _monitor(self, timeout):
        """listen without sending (ATMA) until a frame comes or the time is up"""
        self._set_mode('raw')
        if self._raw_frames(self._settle(1.0)): return
        self.t.write(b'ATMA\r'); self.stats['cmds'] += 1
        out, end = b'', time.monotonic() + timeout
        while time.monotonic() < end:
            d = self.t.read(min(0.05, max(0.001, end - time.monotonic())))
            if d is None: raise ElmError('the adapter link closed')
            out += d
            if b'>' in out: self._raw_frames(out.split(b'>')[0].decode(errors='replace')); return       # stopped by itself: buffer full
            whole = out[:out.rfind(b'\r') + 1].decode(errors='replace')      # a line may come in pieces
            if any(HEX.match(l) and len(l) % 2 == 1 for l in self._lines(whole)): break
        self.t.write(b'\r')                                           # any character stops the monitor
        rest = self._read_to_prompt(1.0)
        self._raw_frames(out.decode(errors='replace') + (rest or ''))

    def send_frame(self, can_id, data, pad=True):
        data = bytes(data)
        if pad and len(data) < 8: data += b'\x00' * (8 - len(data))
        with self.lock:
            if can_id != self.tx_id:
                self._flush(); self._ok(f'ATSH{can_id:03X}'); self.tx_id = can_id
            self._flush()
            self.held = data

    def recv_frame(self, timeout, ids=None):
        """next received CAN frame (id, data) [from one of ids], or None"""
        with self.lock: return self._recv_frame(timeout, ids)

    def _recv_frame(self, timeout, ids):
        end = time.monotonic() + timeout
        while True:
            for i, (fid, d) in enumerate(self.rx):
                if ids is None or fid in ids:
                    del self.rx[i]; return fid, d
            left = end - time.monotonic()
            if self.held is not None:
                d, self.held = self.held, None
                self._send_raw(d, max(4, left * 1000)); continue
            if left <= 0: return None
            self._monitor(left)

    # ---------------------------------------------------------------- diagnostic requests
    def request(self, payload, timeout_ms=500):
        """send a diagnostic request (any length); the reply payload, or None (no reply)"""
        with self.lock: return self._request(bytes(payload), timeout_ms)

    def _request(self, payload, timeout_ms):
        self._flush()
        if len(payload) <= MAX_SF: return self._short(payload, timeout_ms)
        if self.stn:
            r = self._stpx(payload, timeout_ms)
            if r is not False: return r
        return self._long(payload, timeout_ms)

    def _pick(self, msgs, payload, end):
        for m in reversed(msgs):
            if m[:1] == b'\x7F' and len(m) >= 3 and m[2] == 0x78: return self._iso_reply(payload, end + 5.0)
            return m
        return None

    def _short(self, payload, timeout_ms):
        self._set_mode('iso'); self._set_st(min(max(timeout_ms, 100), 1020))
        r = self._cmd(payload.hex().upper(), max(timeout_ms, 300) / 1000 + 1.5)
        self.cut = False
        if r is None: return None
        bad, msgs = self._trouble(r), self.parse(r)
        self.cut = not msgs and (bad == 'BUFFER FULL' or any(re.match(r'^[0-9A-F]{3}$', l) for l in self._lines(r)))
        if self.cut: self.log('adapter: the answer was too long for it'); return None
        if bad: self.log(f'adapter: {bad}')
        return self._pick(msgs, payload, time.monotonic() + timeout_ms / 1000)

    def _stpx(self, payload, timeout_ms):
        """STN chips: the whole request in one command; False if the adapter doesn't know STPX after all"""
        self._set_mode('iso')
        r = self._cmd(f'STPX H:{self.tx_id:03X},D:{payload.hex().upper()},T:{max(1, min(timeout_ms, 65535))},R:1',
                      timeout_ms / 1000 + 2.0)
        if r is not None and '?' in r and not self.parse(r):
            self.stn = False; self.log('adapter: STPX not understood, long requests frame by frame'); return False
        if r is None: return None
        self.stats['tx'] += (len(payload) + 1) // 7 + 1
        return self._pick(self.parse(r), payload, time.monotonic() + timeout_ms / 1000)

    def _long(self, p, timeout_ms):
        """ISO-TP by hand: first frame, the ECU's flow control, consecutive frames, the answer"""
        if len(p) > 0xFFF: raise ElmError('request too long for ISO-TP')
        self._set_mode('raw'); self.rx.clear()
        end = time.monotonic() + timeout_ms / 1000
        self._send_raw(bytes([0x10 | (len(p) >> 8), len(p) & 0xFF]) + p[:6], 1000)
        pos, sn = 6, 1
        while pos < len(p):
            fc = self._wait_fc()
            if fc is None: self.log('no flow control from the ECU'); return None
            bs, st = fc
            n = 0
            while pos < len(p) and (bs == 0 or n < bs):
                cf = bytes([0x20 | (sn & 0xF)]) + p[pos:pos + 7]; cf += b'\x00' * (8 - len(cf))
                pos += 7; sn += 1; n += 1
                if pos >= len(p):
                    self._send_raw(cf, min(timeout_ms, 1020))         # the last one: wait for the answer
                elif bs and n == bs:
                    self._send_raw(cf, 1000)                          # end of a block: wait for the next flow control
                else:
                    self._send_raw(cf)
                    if 0 < st <= 0x7F and st / 1000 > self.cf_gap_s: time.sleep(st / 1000)
        return self._iso_reply(p, max(end, time.monotonic() + 0.05))

    def _take(self, end):
        """next frame from the ECU before `end` (from what was heard, else by listening)"""
        while True:
            for i, (fid, d) in enumerate(self.rx):
                if fid == self.rx_id:
                    del self.rx[i]; return d
            left = end - time.monotonic()
            if left <= 0: return None
            self._monitor(left)

    def _wait_fc(self):
        end = time.monotonic() + 1.0
        while True:
            d = self._take(end)
            if d is None: return None
            if d and d[0] >> 4 == 3:
                if d[0] & 0xF == 1: end = time.monotonic() + 1.0; continue        # wait
                if d[0] & 0xF == 2: raise ElmError('the ECU refused the message (ISO-TP overflow)')
                return (d[1] if len(d) > 1 else 0), (d[2] if len(d) > 2 else 0)

    def _iso_reply(self, payload, end):
        """the ECU's ISO-TP answer from raw frames (single or multi-frame), skipping "response pending" """
        self._set_mode('raw')
        while True:
            d = self._take(end)
            if d is None: return None
            t = d[0] >> 4
            if t == 0:
                n = d[0] & 0xF
                if not 1 <= n <= len(d) - 1: continue
                m = bytes(d[1:1 + n])
                if m[:1] == b'\x7F' and len(m) >= 3 and m[2] == 0x78: end = time.monotonic() + 5.0; continue
                return m
            if t == 1 and len(d) >= 2:
                total = ((d[0] & 0xF) << 8) | d[1]
                buf = bytearray(d[2:8])
                self._send_raw(b'\x30\x00\x00\x00\x00\x00\x00\x00', 100, one=False)   # flow control, then hear them all
                cf_end = time.monotonic() + 1.0
                while len(buf) < total:
                    g = self._take(cf_end)
                    if g is None: self.log(f'multi-frame reply stopped at {len(buf)} of {total} bytes'); return None
                    if g[0] >> 4 == 2: buf += g[1:8]; cf_end = time.monotonic() + 1.0
                return bytes(buf[:total])


# ---------------------------------------------------------------- the interface list
PREFIX = 'elm327:'


def port_kind(driver):
    return 'Bluetooth' if 'bth' in driver.lower() else 'serial port' if re.match(r'Serial\d', driver) else 'USB'


def devices():
    """one entry per COM port, USB first ('usb': the app picks a newly plugged-in one by itself)"""
    ports = sorted(((p, port_kind(n)) for p, n in list_ports()), key=lambda x: ('USB', 'Bluetooth', 'serial port').index(x[1]))
    return [{'name': f'ELM327 - {kind} ({port})', 'vendor': 'ELM327', 'dll': PREFIX + port, 'bits': None, 'usable': True,
             'iso15765': True, 'usb': kind == 'USB'} for port, kind in ports]


def install(app):
    """add every COM port as a possible ELM327 adapter to the interface list; the other interfaces keep working as before"""
    import j2534
    if getattr(j2534, '_elm_installed', False): return
    real_list, real_pt = j2534.list_devices, j2534.PassThru

    def list_devices():
        found = real_list()
        try: return found + devices()
        except Exception: return found

    def PassThru(dll_path):
        p = str(dll_path)
        return Elm327(p[len(PREFIX):]) if p.startswith(PREFIX) else real_pt(dll_path)

    j2534.list_devices, j2534.PassThru = list_devices, PassThru
    j2534._elm_installed = True
    try: app.refresh_devices()
    except Exception: pass
