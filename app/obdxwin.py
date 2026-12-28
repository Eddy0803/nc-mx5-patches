"""OBDX Pro FT / VX on Windows over WiFi or Bluetooth (no J2534 driver needed).

install(app) adds the OBDX to tab 1's interface list next to the J2534 interfaces:
  * "OBDX Pro - WiFi (192.168.4.1:23)"       join the OBDX's WiFi network first (Windows WiFi settings)
  * "OBDX Pro - Bluetooth (COM5)"           one entry per Bluetooth serial port: pair the OBDX in Windows Bluetooth
                                             settings first; Windows gives it a COM port ("Standard Serial over
                                             Bluetooth link")
Choosing one gives the app an obdx.Obdx (binary DVI protocol) instead of a j2534.PassThru. It has
the same calls (open, version, connect_iso15765, request, close), so tab 1 and the datalog work as with J2534. BLE-only adapters are not supported here.
"""
import ctypes, threading, winreg
from ctypes import wintypes
import j2534
import obdx

WIFI = ('192.168.4.1', 23)
PREFIX = 'obdx:'


# ---------------------------------------------------------------------------------------------- Bluetooth COM port
GENERIC_RW, OPEN_EXISTING, INVALID = 0xC0000000, 3, ctypes.c_void_p(-1).value
MAXDWORD = 0xFFFFFFFF


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [('ReadIntervalTimeout', wintypes.DWORD), ('ReadTotalTimeoutMultiplier', wintypes.DWORD),
                ('ReadTotalTimeoutConstant', wintypes.DWORD), ('WriteTotalTimeoutMultiplier', wintypes.DWORD),
                ('WriteTotalTimeoutConstant', wintypes.DWORD)]


_k32 = ctypes.WinDLL('kernel32', use_last_error=True)
_k32.CreateFileW.restype = wintypes.HANDLE
_k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
                             wintypes.DWORD, wintypes.HANDLE]
_k32.ReadFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
_k32.WriteFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
_k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
_k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
_k32.CloseHandle.argtypes = [wintypes.HANDLE]


class ComTransport:
    """a (Bluetooth) serial port: write(bytes), read(timeout_s) -> bytes (b'' on timeout), close()"""
    name = 'Bluetooth'

    def __init__(self, port):
        self.where = port
        self.again = lambda: ComTransport(port)
        h = _k32.CreateFileW('\\\\.\\' + port, GENERIC_RW, 0, None, OPEN_EXISTING, 0, None)
        if h in (None, INVALID):
            raise obdx.ObdxError(f'could not open {port} (error {ctypes.get_last_error()}): is the OBDX paired, switched on '
                                 'and not in use by another program?')
        self.h = h
        self._timeout = None
        _k32.PurgeComm(self.h, 0x0F)
        self.lock = threading.Lock()

    def _open(self):
        if self.h is None: raise obdx.ObdxError(f'{self.where} is closed')

    def _set_timeout(self, ms):
        if ms == self._timeout: return
        t = COMMTIMEOUTS(MAXDWORD, MAXDWORD, max(1, ms), 0, 2000)   # return as soon as anything arrives, else after ms
        _k32.SetCommTimeouts(self.h, ctypes.byref(t)); self._timeout = ms

    def write(self, b):
        self._open(); b = bytes(b); n = wintypes.DWORD()
        with self.lock:
            if not _k32.WriteFile(self.h, b, len(b), ctypes.byref(n), None) or n.value != len(b):
                raise obdx.ObdxError(f'writing to {self.where} failed (error {ctypes.get_last_error()})')

    def read(self, timeout):
        self._open(); self._set_timeout(int(timeout * 1000))
        buf = ctypes.create_string_buffer(4096); n = wintypes.DWORD()
        if not _k32.ReadFile(self.h, buf, 4096, ctypes.byref(n), None):
            raise obdx.ObdxError(f'reading {self.where} failed (error {ctypes.get_last_error()}): the Bluetooth link dropped?')
        return buf.raw[:n.value]

    def close(self):
        h, self.h = self.h, None                       # Windows gives the number to the next file that is opened
        if h is not None: _k32.CloseHandle(h)


def bluetooth_ports():
    """COM ports Windows made for paired Bluetooth serial devices (HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM, BthModem*)"""
    out = []
    try:
        k = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DEVICEMAP\SERIALCOMM')
    except OSError:
        return out
    i = 0
    while True:
        try: dev, port, _ = winreg.EnumValue(k, i)
        except OSError: break
        i += 1
        if 'bth' in dev.lower(): out.append(port)
    return sorted(out, key=lambda p: int(''.join(c for c in p if c.isdigit()) or 0))


# ---------------------------------------------------------------------------------------------- the interface list
def devices():
    d = [{'name': f'OBDX Pro - WiFi ({WIFI[0]}:{WIFI[1]})', 'vendor': 'OBDX', 'dll': f'{PREFIX}wifi:{WIFI[0]}:{WIFI[1]}',
          'bits': None, 'usable': True, 'iso15765': True}]
    for p in bluetooth_ports():
        d.append({'name': f'OBDX Pro - Bluetooth ({p})', 'vendor': 'OBDX', 'dll': f'{PREFIX}com:{p}', 'bits': None,
                  'usable': True, 'iso15765': True})
    return d


def open_link(spec, log=lambda *a: None):
    """'obdx:wifi:host:port' / 'obdx:com:COM5' -> an unopened obdx.Obdx (tab 1 calls open() on it)"""
    kind, _, rest = spec[len(PREFIX):].partition(':')
    if kind == 'wifi':
        host, _, port = rest.rpartition(':')
        try:
            t = obdx.TcpTransport(host, int(port))
        except OSError as e:
            raise obdx.ObdxError(f'no OBDX at {host}:{port} ({e}). Join the OBDX\'s WiFi network in Windows first.')
    else:
        t = ComTransport(rest)
    return obdx.Obdx(t, log)


def install(app):
    """add the OBDX entries to tab 1's interface list; J2534 interfaces keep working as before"""
    if getattr(j2534, '_obdx_installed', False): return
    real_list, real_pt = j2534.list_devices, j2534.PassThru

    def list_devices():
        try: found = real_list()
        except Exception: found = []
        return found + devices()

    def PassThru(dll_path):
        if str(dll_path).startswith(PREFIX):
            return open_link(dll_path, lambda s: app.ui(app.log_to, app.log3, s))
        return real_pt(dll_path)

    j2534.list_devices, j2534.PassThru = list_devices, PassThru
    j2534._obdx_installed = True
    try: app.refresh_devices()
    except Exception: pass
