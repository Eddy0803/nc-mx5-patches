"""ELM327-compatible adapters (vLinker FS / MC / BM, OBDLink, genuine ELM327 ...) on a COM port, for live values and
datalogging. It offers the same calls as j2534.PassThru (open, version, connect_iso15765, request, close), so the
ECU reader and OBD-II code work unchanged. Read-only, like the J2534 path: only the same diagnostic read requests are
sent. No flashing.

Talks to the COM port through the Windows API (no extra packages). USB adapters show up as a COM port; Bluetooth ones
too once paired in Windows (slower).
"""
import ctypes, re, time
from ctypes import wintypes

_k32 = ctypes.WinDLL('kernel32', use_last_error=True)
_k32.CreateFileW.restype = wintypes.HANDLE
_k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
                             wintypes.DWORD, wintypes.HANDLE]
INVALID = wintypes.HANDLE(-1).value
HEX = re.compile(r'^[0-9A-F]+$')
BAUDS = (115200, 38400, 230400, 500000, 9600)
MAX_SF = 7                      # an ELM327 can only send single-frame requests (7 data bytes)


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
    def __init__(self, port, baud):
        self.h = _k32.CreateFileW('\\\\.\\' + port, 0xC0000000, 0, None, 3, 0, None)
        if self.h in (None, INVALID): raise ElmError(f'could not open {port} (in use by another program?)')
        dcb = ctypes.create_string_buffer(28); ctypes.c_uint32.from_buffer(dcb).value = 28
        _k32.GetCommState(self.h, dcb)
        if not _k32.BuildCommDCBW(f'baud={baud} parity=N data=8 stop=1 dtr=on rts=on', dcb) or not _k32.SetCommState(self.h, dcb):
            self.close(); raise ElmError(f'{port}: could not set {baud} baud')
        to = (wintypes.DWORD * 5)(0xFFFFFFFF, 0xFFFFFFFF, 20, 0, 500)   # reads return as soon as data arrives, or after 20 ms
        _k32.SetCommTimeouts(self.h, ctypes.byref(to))
        _k32.PurgeComm(self.h, 0x0F)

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


class Elm327:
    def __init__(self, port):
        self.port, self.s, self.ident = port, None, ''

    def _cmd(self, text, timeout=1.0):
        """send one line, return the reply text up to the '>' prompt"""
        self.s.purge(); self.s.write(text.encode() + b'\r')
        out, end = b'', time.time() + timeout
        while time.time() < end:
            out += self.s.read()
            if b'>' in out: break
        else:
            return None
        return out.split(b'>')[0].decode(errors='replace')

    def open(self):
        for baud in BAUDS:
            try:
                self.s = Serial(self.port, baud)
            except ElmError:
                if baud == BAUDS[0]: raise
                continue
            self._cmd('', 0.3)                                        # flush anything half-typed
            r = self._cmd('ATI', 0.6)
            if r and 'ELM' in r.upper():
                self.ident = r.strip().splitlines()[-1].strip(); return
            self.s.close(); self.s = None
        raise ElmError(f'no ELM327 adapter answered on {self.port}')

    def version(self):
        return f'{self.ident} on {self.port}'

    def connect_iso15765(self, tx_id=0x7E0, rx_id=0x7E8, baud=500000):
        self._cmd('ATZ', 2.0); self._cmd('ATE0')                      # reset, echo off
        for c in ('ATL0', 'ATS0', 'ATH0', 'ATSP6', 'ATCAF1', 'ATAT1', 'ATST40', f'ATSH{tx_id:03X}', f'ATCRA{rx_id:03X}'):
            r = self._cmd(c)
            if r is None or '?' in r: raise ElmError(f'the adapter did not accept {c}')
        r = self._cmd('0100', 5.0)                                    # first request also opens the CAN link
        if r is None or not any(HEX.match(l) for l in self._lines(r)):
            raise ElmError(f'no reply from the ECU ({(r or "nothing").strip()}). Ignition on?')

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

    def request(self, payload, timeout_ms=500):
        """send a diagnostic request; the reply payload, or None (no reply / too long for an ELM327)"""
        if len(payload) > MAX_SF: return None
        r = self._cmd(bytes(payload).hex().upper(), max(timeout_ms, 300) / 1000 + 1.5)
        if r is None: return None
        for m in reversed(self.parse(r)):
            if m[:1] == b'\x7F' and len(m) >= 3 and m[2] == 0x78: continue   # "response pending"
            return m
        return None

    def close(self):
        if self.s:
            try: self._cmd('ATPC', 0.3)
            except Exception: pass
            self.s.close(); self.s = None


# ---------------------------------------------------------------- the interface list
PREFIX = 'elm327:'


def devices():
    return [{'name': f'ELM327 adapter ({port})', 'vendor': 'ELM327', 'dll': PREFIX + port, 'bits': None, 'usable': True, 'iso15765': True}
            for port, _ in list_ports()]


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
