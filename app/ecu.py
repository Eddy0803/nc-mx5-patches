"""Reading NC ECU memory over J2534 (read-only).

The request format for "read memory by address" (service 0x23) isn't publicly documented for this ECU, so the
reader PROBES a few common encodings by reading the calibration ID out of ROM (known bytes) and keeps the one that
returns it. Only read requests (0x23) are ever sent, plus - only if every read is refused - a standard
"diagnostic session" request. Nothing is written to the ECU.
"""
import re, struct, time as _time

RAM_START, RAM_END = 0xFFFF0000, 0xFFFFC000
ID_OFFSETS = (0xB8046, 0xC0046, 0xB8000, 0xC0000)     # where NC calibration IDs have been seen
ID_RE = re.compile(rb'L[A-Z0-9]{5}')


def _fmt(kind, addr, n):
    a4 = struct.pack('>I', addr & 0xFFFFFFFF); a3 = a4[1:]
    return {'A4S2': b'\x23' + a4 + struct.pack('>H', n),
            'A4S1': b'\x23' + a4 + bytes([n]),
            'U14': b'\x23\x14' + a4 + bytes([n]),
            'U24': b'\x23\x24' + a4 + struct.pack('>H', n),
            'A3S1': b'\x23' + a3 + bytes([n]),
            'A3S2': b'\x23' + a3 + struct.pack('>H', n)}[kind]


FORMATS = ('A4S2', 'U14', 'U24', 'A4S1', 'A3S1', 'A3S2')
SESSIONS = (b'\x10\x81', b'\x10\x03')                # default (KWP) / extended (UDS) - never a programming session

# Security access level 1 (0x27 01/02) is static on this ECU (traced from the firmware): one fixed seed, one key.
# It is the live-diagnostics level, NOT the flashing unlock (that needs a programming session, never sent here).
# Seed + key are XORed against a pad so they aren't a bare string in the exe: obfuscation, not secrecy.
_SEC_PAD = b'NCPatcherTC'
_SEC_BLOB = bytes((0x1B, 0xE9, 0x05, 0x2C, 0xD8, 0xAE))


def _unscramble(blob, pad=_SEC_PAD):
    return bytes(b ^ pad[i % len(pad)] for i, b in enumerate(blob))


class EcuError(Exception):
    pass


# ---- standard OBD-II (SAE J1979 mode $01): works on every NC ECU (any calibration, automatics too), no addresses needed
# pid: (name, data bytes, value from the data bytes)
OBD_PIDS = {
    0x0C: ('RPM', 2, lambda d: (d[0] * 256 + d[1]) / 4), 0x0D: ('Speed km/h', 1, lambda d: d[0]),
    0x05: ('Coolant C', 1, lambda d: d[0] - 40), 0x0F: ('Intake air C', 1, lambda d: d[0] - 40),
    0x11: ('Throttle %', 1, lambda d: d[0] * 100 / 255), 0x49: ('Pedal %', 1, lambda d: d[0] * 100 / 255),
    0x04: ('Load %', 1, lambda d: d[0] * 100 / 255), 0x0E: ('Timing deg', 1, lambda d: d[0] / 2 - 64),
    0x06: ('STFT %', 1, lambda d: (d[0] - 128) * 100 / 128), 0x07: ('LTFT %', 1, lambda d: (d[0] - 128) * 100 / 128),
    0x10: ('MAF g/s', 2, lambda d: (d[0] * 256 + d[1]) / 100),
    0x0B: ('MAP kPa', 1, lambda d: d[0]), 0x33: ('Baro kPa', 1, lambda d: d[0]),     # manifold / barometric pressure, absolute
    0x42: ('Battery V', 2, lambda d: (d[0] * 256 + d[1]) / 1000),
    0x44: ('Commanded lambda', 2, lambda d: (d[0] * 256 + d[1]) / 32768),
    0x34: ('Lambda (front O2)', 4, lambda d: (d[0] * 256 + d[1]) / 32768),
}


def ask(pt, payload, tries=3, **kw):
    """a request that changes nothing: a lost answer is asked for again"""
    for _ in range(tries):
        r = pt.request(payload, **kw)
        if r: break
    return r


class Obd:
    """mode $01 PIDs over the same ISO 15765 connection (read-only, standard requests)"""
    def __init__(self, pt):
        self.pt = pt

    def supported(self):
        """the PIDs this ECU says it supports (bitmaps at 00, 20, 40), limited to the ones in OBD_PIDS"""
        sup = set()
        for base in (0x00, 0x20, 0x40):
            r = ask(self.pt, bytes([0x01, base]))
            if not r or r[0] != 0x41 or len(r) < 6 or r[1] != base: break
            bits = int.from_bytes(r[2:6], 'big')
            sup |= {base + i + 1 for i in range(32) if bits >> (31 - i) & 1}
            if not bits & 1: break                                 # no further range
        return [p for p in OBD_PIDS if p in sup]

    def read(self, pid):
        name, n, f = OBD_PIDS[pid]
        r = self.pt.request(bytes([0x01, pid]))
        if not r or r[0] != 0x41 or len(r) < 2 + n or r[1] != pid: raise EcuError(f'OBD PID 0x{pid:02X}: no valid reply')
        return f(r[2:2 + n])

    def calibration_id(self):
        """mode $09 PID $04 (standard calibration ID) -> e.g. 'LFJ1EE', or None"""
        r = self.pt.request(b'\x09\x04', timeout_ms=1000)
        if not r or r[0] != 0x49: return None
        m = ID_RE.search(r)
        return m.group(0).decode() if m else None


def nrc_text(code):
    return {0x10: 'general reject', 0x11: 'service not supported', 0x12: 'sub-function / format not supported',
            0x13: 'wrong message length or format', 0x22: 'conditions not correct', 0x31: 'request out of range',
            0x33: 'security access denied', 0x35: 'invalid key', 0x7F: 'service not supported in this session'}.get(code, f'code 0x{code:02X}')


class Ecu:
    def __init__(self, passthru, log=print):
        self.pt, self.log = passthru, log
        self.fmt = None; self.skip = 0; self.chunk = 0x40; self.cal = None
        self._extended = False; self._last_session = 0.0
        self._late = False                   # a read got no answer: it may still come

    def _read_raw(self, kind, addr, n):
        r = self.pt.request(_fmt(kind, addr, n))
        if r is None: self._late = True; return None, 'no reply'
        if r[0] == 0x7F: return None, f'refused ({nrc_text(r[2]) if len(r) > 2 else "?"})'
        if r[0] != 0x63: return None, f'unexpected reply {r[:8].hex()}'
        return r[1:], None

    @staticmethod
    def _hx(r):
        return r.hex().upper() if r else 'no reply'

    def _try_key(self, label):
        """send 27 01 / 27 02 in whatever session is already active; logs the raw bytes of both exchanges"""
        seed, key = _unscramble(_SEC_BLOB)[:3], _unscramble(_SEC_BLOB)[3:]
        r = self.pt.request(b'\x27\x01')
        self.log(f'security access ({label}): 27 01 -> {self._hx(r)}')
        if not r or r[0] != 0x67 or len(r) < 5 or r[1] != 0x01: return False
        if bytes(r[2:5]) != seed:
            self.log('  seed differs from the one this key was traced from - sending the key anyway')
        r = self.pt.request(b'\x27\x02' + key)
        self.log(f'security access ({label}): 27 02 -> {self._hx(r)}')
        return bool(r) and r[0] == 0x67 and len(r) > 1 and r[1] == 0x02

    def unlock(self):
        """security access level 1 (static seed/key); never sends a programming session. Tries the key directly in
        whatever session is already active first (this security level may not need a session change at all), then,
        if that's refused, requests a session from SESSIONS and tries again. Returns True if the key was accepted."""
        if self._try_key('current session'): return True
        for s in SESSIONS:
            r = self.pt.request(s)
            self.log(f'diagnostic session {s.hex().upper()} -> {self._hx(r)}')
            if r and r[0] == 0x50 and self._try_key(f'after session {s.hex().upper()}'):
                return True
        return False

    def _enter_extended(self):
        """Mazda extended diagnostic session (service 0x10, sub-function 0x85). On the NC this opens the gate that lets
        ReadMemoryByAddress (0x23) be answered - no security key is needed to READ memory. The ECU only accepts this
        session key-on with the engine OFF; with the engine running it refuses it (NRC 0x22), so RAM reads need the
        engine off. Returns True if the session was entered."""
        r = self.pt.request(b'\x10\x85', timeout_ms=1500)
        self.log(f'extended session 10 85 -> {self._hx(r)}')
        ok = bool(r) and r[0] == 0x50
        if ok:
            self._extended = True; self._last_session = _time.monotonic()
        return ok

    def _maybe_reauth(self):
        """re-enter the extended session if it has likely timed out (ECUs drop it after ~5 s with no traffic)"""
        if self._extended and _time.monotonic() - self._last_session > 4.0:
            self._enter_extended()

    def probe(self):
        """find the read format by reading the calibration ID from ROM; returns the calibration ID"""
        last, heard = {}, False
        for attempt in range(4):
            for kind in FORMATS:
                for off in ID_OFFSETS:
                    data, err = self._read_raw(kind, off, 6)
                    if err:
                        last[kind] = err; heard = heard or err != 'no reply'; continue
                    m = ID_RE.search(data)
                    if m and m.start() + 6 <= len(data):
                        self.fmt, self.skip = kind, m.start()          # some replies echo the address first
                        self.cal = m.group(0).decode()
                        self.log(f'read format {kind} works: calibration {self.cal} at 0x{off:X}')
                        self._find_chunk()
                        return self.cal
                    last[kind] = f'reply did not contain a calibration ID ({data[:12].hex()})'; heard = True
                if not heard and not ask(self.pt, b'\x01\x00', timeout_ms=1000):
                    raise EcuError('no answer at all. Is the ignition ON?')
                heard = True
            if attempt == 0:                                      # open the memory-read gate (engine must be OFF)
                self._enter_extended()
            elif attempt == 1:                                     # still refused: try standard diagnostic sessions
                for s in SESSIONS:
                    r = self.pt.request(s)
                    if r and r[0] == 0x50:
                        self.log(f'diagnostic session {s.hex()} accepted'); break
            elif attempt == 2:                                     # still refused: try static security unlock
                self.unlock()
        raise EcuError('the ECU did not answer any memory-read format. Last replies: ' +
                       '; '.join(f'{k}: {v}' for k, v in last.items()))

    def probe_ram(self, cal, rpm_addr, obd_rpm):
        """fallback when ROM reads are refused (many ECUs lock flash, not RAM): read the engine-speed float from RAM in
        each format and keep the one that agrees with the standard OBD-II RPM. Returns True if one works."""
        def _try_formats():
            last = {}
            for kind in FORMATS:
                data, err = self._read_raw(kind, rpm_addr, 4)
                if err: last[kind] = err; continue
                for skip in range(0, max(1, len(data) - 3)):
                    v = struct.unpack('>f', data[skip:skip + 4])[0] if len(data) >= skip + 4 else float('nan')
                    if v == v and abs(v - obd_rpm) <= max(150.0, 0.1 * obd_rpm):
                        self.fmt, self.skip, self.cal = kind, skip, cal
                        self.log(f'flash reads refused, but RAM reads work: format {kind}, engine speed {v:.0f} rpm '
                                 f'(OBD-II says {obd_rpm:.0f})')
                        self._find_chunk()
                        return True, last
                last[kind] = f'reply did not match the OBD-II rpm ({data[:12].hex()})'
            return False, last
        ok, last = _try_formats()
        if ok: return True
        # retry after opening the extended-session gate (NC needs it for RAM access; engine must be off)
        if self._enter_extended():
            ok, last = _try_formats()
            if ok: return True
        self.ram_err = '; '.join(f'{k}: {v}' for k, v in last.items())
        return False

    def _find_chunk(self):
        for n in (0x80, 0x40, 0x20, 0x10):
            data, err = self._read_raw(self.fmt, RAM_START + 0x7000, n)
            if not err and len(data) - self.skip >= n:
                self.chunk = n; self.log(f'reading {n} bytes per request'); return
        self.chunk = 0x08

    def _settled(self):
        """the answer to a read carries no address, so a late one could pass for the next read's: ask something else first.
        Its answer comes after all the older ones"""
        r = self.pt.request(b'\x3E\x01', timeout_ms=1000)
        self._late = not (r and r[0] in (0x7E, 0x7F))
        return not self._late

    def read(self, addr, n):
        if not self.fmt: raise EcuError('not probed yet')
        self._maybe_reauth()
        out = bytearray()
        while len(out) < n:
            k = min(self.chunk, n - len(out))
            for tries in range(3):
                if self._late and not self._settled(): err = 'no reply'; continue
                data, err = self._read_raw(self.fmt, addr + len(out), k)
                if not err: break
                if 'conditions not correct' in (err or '') and tries == 0:
                    self._enter_extended()  # re-open the session once mid-read if it dropped
            if err: raise EcuError(f'read 0x{addr + len(out):08X}: {err}')
            out += data[self.skip:self.skip + k]
        return bytes(out)

    def snapshot(self, start=RAM_START, end=RAM_END, progress=None):
        out = bytearray(); a = start
        while a < end:
            n = min(0x400, end - a)
            out += self.read(a, n); a += n
            if progress: progress((a - start) / (end - start))
        return bytes(out)

    def f32(self, addr):
        return struct.unpack('>f', self.read(addr, 4))[0]

    def u8(self, addr):
        return self.read(addr, 1)[0]


def code_refs(rom):
    """how many 32-bit literals in the ROM point at each RAM address (a real switch flag is read in many places)"""
    import collections
    refs = collections.Counter()
    for i in range(0, len(rom) - 3, 4):
        v = struct.unpack_from('>I', rom, i)[0]
        if RAM_START <= v < RAM_END: refs[v] += 1
    return refs


FACTORY_END = 0xFC000          # the patches live above this (romdrop's code too)


def can_buffers(rom):
    """the RAM buffers the ECU's CAN receive tables copy incoming messages into -> {ram address: (CAN id, byte index)}.
    Table rows are 16 bytes: u32 CAN id, flags, mailbox, length, 0, u32 RAM buffer, u32 flags. Found by scanning the ROM
    for runs of at least 6 such rows, so it works for any calibration."""
    out = {}
    def row(i):
        cid = struct.unpack_from('>I', rom, i)[0]; ln = rom[i + 6]; ram = struct.unpack_from('>I', rom, i + 8)[0]
        if not (0 < cid < 0x800 and 1 <= ln <= 8 and rom[i + 7] == 0 and RAM_START <= ram < RAM_END): return None
        return cid, ln, ram
    i = 0
    while i < len(rom) - 16 * 6:
        k = 0
        while i + 16 * (k + 1) <= len(rom) and row(i + 16 * k): k += 1
        if k >= 6:
            for j in range(k):
                cid, ln, ram = row(i + 16 * j)
                for b in range(ln): out.setdefault(ram + b, (cid, b))
            i += 16 * k
        else:
            i += 4
    return out


def code_refs16(rom):
    """RAM addresses the code reads through a 16-bit literal (mov.w @(disp,PC), sign-extended to 0xFFFFxxxx)"""
    import collections
    refs = collections.Counter()
    for pc in range(0, min(len(rom), 0xC0000) - 1, 2):
        op = struct.unpack_from('>H', rom, pc)[0]
        if op >> 12 == 0x9:
            ea = pc + 4 + (op & 0xFF) * 2
            if ea + 2 <= len(rom):
                w = struct.unpack_from('>H', rom, ea)[0]
                if w & 0x8000: refs[0xFFFF0000 | w] += 1
    return refs


def looks_like_stack(snap, i):
    """scratch / stack memory: the nearby words hold return addresses (code addresses 0x1000-0xBFFFF). A real flag or a
    CAN buffer doesn't sit among those; leftovers on a stack can follow a button only by chance of which code ran."""
    lo = max(0, (i & ~3) - 16); hi = min(len(snap) - 3, (i & ~3) + 20)
    n = 0
    for j in range(lo, hi, 2):
        v = struct.unpack_from('>I', snap, j)[0]
        if 0x1000 <= v < 0xC0000 and v % 2 == 0: n += 1
    return n >= 2


def toggle_where(rom, addr, snap=None, base=RAM_START, _cache={}):
    """a short note on what a candidate byte is"""
    if rom is not None:
        key = id(rom)
        if key not in _cache: _cache.clear(); _cache[key] = (can_buffers(rom), code_refs(rom[:FACTORY_END]), code_refs16(rom))
        bufs, r32, r16 = _cache[key]
        if addr in bufs: return f'CAN message 0x{bufs[addr][0]:03X} byte {bufs[addr][1]}'
        if r32[addr] >= 1 or r16[addr] >= 2: return f'ECU variable, read by the code in {r32[addr] + r16[addr]} places'
    if snap is not None and looks_like_stack(snap, addr - base): return 'stack / scratch memory - not a real signal'
    return 'unknown (no code reads it)' if rom is not None else 'unknown (open this car\'s ECU file in tab 2 to check it)'


def analyse_toggle(ons, offs, rom=None, base=RAM_START):
    """bytes that follow a two-state switch (e.g. the TCS-off button): the same in every 'on' snapshot, the same in every
    'off' snapshot, and different between the two. Engine-running noise changes between snapshots, so more snapshots of
    each state leave fewer candidates.
    Ranking: a byte in one of the ECU's CAN receive buffers (the switch state arrives from the DSC/ABS unit over CAN), or a
    byte the ECU's code reads, comes first; stack / scratch memory (return addresses nearby) last - its leftovers can follow
    the button only because different code ran, and are overwritten constantly once the engine runs.
    -> [(score, addr, on_value, off_value, refs, mask, value_when_off)] best first. mask = the one bit that changes (or 0xFF).
    score >= 4: a real signal (CAN buffer or code-read); below that, not to be trusted."""
    n = min(len(x) for x in list(ons) + list(offs))
    on0, off0 = ons[0], offs[0]
    refs = code_refs(rom[:FACTORY_END]) if rom else None           # factory code only: the patches store the TCS address
    refs16 = code_refs16(rom) if rom else None                     # themselves (0xFF068), which is not the ECU reading it
    bufs = can_buffers(rom) if rom else {}
    out = []
    for i in range(n):
        a, b = on0[i], off0[i]
        if a == b or any(x[i] != a for x in ons[1:]) or any(x[i] != b for x in offs[1:]): continue
        d = a ^ b; one_bit = d & (d - 1) == 0
        mask = d if one_bit else 0xFF
        addr = base + i
        r32, r16 = (refs[addr], refs16[addr]) if refs else (0, 0)
        r = r32 + r16
        score = (2 if one_bit else 0) + (1 if {a, b} == {0, 1} else 0)
        if addr in bufs: score += 6                                   # a CAN message byte from another module
        elif r32 >= 1 or r16 >= 2: score += 4                         # an ECU variable (one 16-bit match can be just a number)
        elif looks_like_stack(on0, i) or looks_like_stack(off0, i): score -= 6   # leftovers among return addresses
        out.append((score, addr, a, b, r, mask, b & mask))
    out.sort(key=lambda t: (-t[0], -t[4], t[1]))
    return out


def analyse(nones, brake, clutch, rom=None, base=RAM_START):
    """bytes that change only with the brake held / only with the clutch held.
    nones: one or more no-pedal snapshots - bytes that differ between them are noise and ignored.
    rom: the calibration's ROM - candidates the code reads in 3+ places are ranked first (on LFJ1EE this puts the
    real brake and clutch flags at the top out of ~650 noisy bytes).
    -> {'brake': [(score, addr, before, after, refs)], 'clutch': [...]} best first"""
    if isinstance(nones, (bytes, bytearray)): nones = [nones]
    none = nones[0]
    n = min(len(x) for x in list(nones) + [brake, clutch])
    stable = [all(x[i] == none[i] for x in nones[1:]) for i in range(n)]
    refs = code_refs(rom) if rom else None
    out = {'brake': [], 'clutch': []}
    for which, snap, other in (('brake', brake, clutch), ('clutch', clutch, brake)):
        for i in range(n):
            if stable[i] and snap[i] != none[i] and other[i] == none[i]:
                a = base + i; r = refs[a] if refs else 0
                score = (2 if r >= 3 else 0) + (2 if (none[i], snap[i]) == (0, 1) else 1 if snap[i] - none[i] == 1 else 0)
                out[which].append((score, a, none[i], snap[i], r))
        out[which].sort(key=lambda t: (-t[0], -t[4], t[1]))
    return out
