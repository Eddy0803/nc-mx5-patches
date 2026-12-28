"""OBDX Pro FT / VX over WiFi or Bluetooth, using the adapter's binary "DVI" protocol.

Offers the same calls as j2534.PassThru (open, version, connect_iso15765, request, close), so ecu.py, logger.py and
dashboard.read_std work unchanged on top of it. ISO-TP (multi-frame) is done here on the host, on raw CAN frames: the
adapter's own ISO-TP formatting is switched off, the same way gocan's OBDX driver does it. That keeps us on the part of
the protocol that is documented (OBDX DVI Protocol Reference, Nov 2026) and proven (gocan, OBDX Pro Wifi).

Wire format (both directions):  [cmd] [len] [len bytes] [chk]   chk = ~(sum of all preceding bytes) & 0xFF
  long forms with a 2-byte length: 0x11 (long network write) and 0x09 (long network frame received).
  Replies: cmd + 0x10 (31 -> 41, 34 -> 44, 24 -> 34, 10 -> 20).  Errors: 7F 02 <cmd> <code> chk.
  Network frame received (legacy):  08 LL <id 4 bytes BE> <0-8 data bytes> chk
  Network write (CAN):              10 LL <id 4 bytes BE> <data> chk

The transport is anything with write(bytes), read(timeout_s) -> bytes (b'' on timeout) and close(): a TCP socket to
192.168.4.1:23 (WiFi), or the Android app's Bluetooth link.
"""
import struct, threading, time

LONG = (0x09, 0x11)
CMD_NAMES = {0x31: 'network setting', 0x34: 'CAN setting', 0x24: 'base setting', 0x25: 'reset'}
# bodies of the 0x31 network commands (the frame's own length byte comes before them)
GET_PROTOCOL, SET_HSCAN = b'\x01', b'\x01\x02'                       # 31 01 01 / 31 02 01 02
NET_OFF, NET_ON, NET_LISTEN = b'\x02\x00', b'\x02\x01', b'\x02\x02'   # 31 02 02 00 / 01 / 02 (listen only)
ERRORS = {0x05: 'wrong size', 0x06: 'unsupported sub-command', 0x07: 'invalid value', 0x1C: 'CAN controller did not start'}


class ObdxError(Exception):
    link = True                   # the link's trouble: worth trying again


def answers(q, r):
    """is r the answer to q? After the link stalled, answers to earlier requests arrive late and must not be taken for it"""
    if r[0] == 0x7F: return len(r) < 2 or r[1] == q[0]
    if r[0] != (q[0] | 0x40): return False
    if len(q) > 1 and len(r) > 1:
        if q[0] == 0x01: return r[1] in q[1:]
        if q[0] == 0x22 and len(r) > 2: return bytes(r[1:3]) in [bytes(q[i:i + 2]) for i in range(1, len(q) - 1, 2)]
        if q[0] in (0x06, 0x09): return r[1] == q[1]
    return True


def chk(b):
    return (~sum(b)) & 0xFF


def frame(cmd, body=b''):
    body = bytes(body)
    if cmd in LONG:
        head = bytes([cmd, len(body) >> 8, len(body) & 0xFF])
    else:
        if len(body) > 0xFF: raise ValueError('DVI frame too long')
        head = bytes([cmd, len(body)])
    b = head + body
    return b + bytes([chk(b)])


REPLIES = frozenset((0x06, 0x08, 0x09, 0x20, 0x21, 0x34, 0x35, 0x41, 0x44, 0x7F))   # what the adapter sends us
COMMANDS = frozenset((0x10, 0x11, 0x24, 0x25, 0x31, 0x34))                       # what we send it (the simulator's side)


class Parser:
    """bytes in -> complete DVI frames out (cmd, body). Skips anything that isn't a known frame start or doesn't checksum
    (e.g. leftover ELM text); stale() drops a partial frame that never completes."""
    def __init__(self, starts=REPLIES):
        self.buf = bytearray(); self.starts = starts; self.since = None

    def stale(self, after=0.3):
        """called when no data has come for a while: a partial frame older than `after` s is junk -> resync"""
        if self.buf and self.since is not None and time.monotonic() - self.since > after:
            del self.buf[0]; self.since = None
            return self.feed(b'')
        return []

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            b = self.buf
            while b and b[0] not in self.starts: del b[0]
            if len(b) < 2: break
            c = b[0]
            if c in LONG:
                if len(b) < 3: break
                n, h = (b[1] << 8) | b[2], 3
            else:
                n, h = b[1], 2
            if n > 0x1000:                       # can't be real: resync
                del b[0]; continue
            if len(b) < h + n + 1:
                if self.since is None: self.since = time.monotonic()
                break
            self.since = None
            if b[h + n] == chk(b[:h + n]):
                out.append((c, bytes(b[h:h + n]))); del b[:h + n + 1]
            else:
                del b[0]
        if not self.buf: self.since = None
        return out


class TcpTransport:
    """WiFi: the OBDX's own access point (192.168.4.1:23), or the desktop simulator"""
    name = 'WiFi'

    def __init__(self, host='192.168.4.1', port=23, timeout=5.0):
        import socket
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.where = f'{host}:{port}'
        self.again = lambda: TcpTransport(host, port, timeout)

    def write(self, b):
        self.s.settimeout(5.0)                    # read() leaves a timeout of a few ms: too short when the WiFi stalls
        self.s.sendall(bytes(b))

    def read(self, timeout):
        import socket
        self.s.settimeout(max(0.001, timeout))
        try:
            d = self.s.recv(4096)
        except socket.timeout:
            return b''
        if not d: raise ObdxError('the adapter closed the connection')
        return d

    def close(self):
        try: self.s.close()
        except Exception: pass


class Obdx:
    """an OBDX Pro FT / VX in DVI mode, speaking ISO 15765 to one ECU"""
    def __init__(self, transport, log=lambda *a: None):
        self.t, self.log = transport, log
        self.again = getattr(transport, 'again', None)          # opens the same link anew (reopen)
        self.p = Parser()
        self.rx = []                  # received CAN frames not consumed yet: (id, data)
        self.replies = []             # received command replies: (cmd, body)
        self.lock = threading.RLock()
        self.ident = ''; self.tx_id = 0x7E0; self.rx_id = 0x7E8
        self.dvi = False; self.net = False
        self.fc_wait_s = 1.0          # ISO-TP N_Bs: how long to wait for the ECU's flow control
        self.cf_gap_s = 0.0           # minimum gap between our consecutive frames (keeps the adapter's TX queue short)
        self.stats = {'tx': 0, 'rx': 0}
        self.late = False             # the last request timed out
        self.trace = None             # optional callback(direction, can_id, data) for every CAN frame (stage-1 log)

    # ---------------------------------------------------------------- low level
    def _pump(self, timeout):
        d = self.t.read(timeout)
        frames = self.p.feed(d) if d else self.p.stale()
        if not d and not frames: return False
        for c, body in frames:
            if c in (0x08, 0x09):
                if len(body) >= 4:
                    fid = struct.unpack('>I', body[:4])[0]
                    self.rx.append((fid, body[4:])); self.stats['rx'] += 1
                    if self.trace: self.trace('RX', fid, body[4:])
            elif c in (0x20, 0x21):
                pass                                  # network write acknowledgement (normally switched off)
            elif c == 0x7F and body[:1] in (b'\x10', b'\x11'):  # the adapter could not send one of our frames
                self.stats['tx_err'] = self.stats.get('tx_err', 0) + 1
                if self.trace: self.trace('ER', 0, bytes(body))
            else:
                self.replies.append((c, body))
        return True

    def _drain(self, t=0.05):
        end = time.monotonic() + t
        while time.monotonic() < end:
            if not self._pump(max(0.001, end - time.monotonic())): break
        self.rx.clear()

    def _text(self, line, want=b'>', timeout=3.0):
        """ELM text mode: send a line, return the reply up to the prompt"""
        self.t.write(line.encode() + b'\r')
        out, end = b'', time.monotonic() + timeout
        while time.monotonic() < end:
            out += self.t.read(min(0.2, max(0.001, end - time.monotonic())))
            if want in out: break
        return out.decode(errors='replace')

    def cmd(self, cmd, body=b'', timeout=1.0):
        """send a DVI command and wait for its reply body; raises ObdxError on a rejection or no reply"""
        with self.lock:
            self.replies.clear()
            self.t.write(frame(cmd, body))
            end = time.monotonic() + timeout
            want = cmd + 0x10
            while time.monotonic() < end:
                for i, (c, b) in enumerate(self.replies):
                    if c == want:
                        del self.replies[i]; return b
                    if c == 0x7F and len(b) >= 2 and b[0] == cmd:
                        del self.replies[i]
                        raise ObdxError(f'adapter refused {CMD_NAMES.get(cmd, hex(cmd))} {bytes(body).hex(" ")}: '
                                        f'{ERRORS.get(b[1], hex(b[1]))}')
                self._pump(min(0.05, max(0.001, end - time.monotonic())))
            raise ObdxError(f'no reply from the adapter to {CMD_NAMES.get(cmd, hex(cmd))} {bytes(body).hex(" ")}')

    def send_frame(self, can_id, data, pad=True):
        data = bytes(data)
        if pad and len(data) < 8: data += b'\x00' * (8 - len(data))
        self.t.write(frame(0x10, struct.pack('>I', can_id) + data)); self.stats['tx'] += 1
        if self.trace: self.trace('TX', can_id, data)

    def recv_frame(self, timeout, ids=None):
        """next received CAN frame (id, data) [from one of ids], or None"""
        end = time.monotonic() + timeout
        while True:
            for i, (fid, d) in enumerate(self.rx):
                if ids is None or fid in ids:
                    del self.rx[i]; return fid, d
            if ids is not None: self.rx = [f for f in self.rx if f[0] in ids]     # don't let other traffic pile up
            left = end - time.monotonic()
            if left <= 0: return None
            self._pump(min(0.05, left))

    # ---------------------------------------------------------------- J2534-like interface
    def open(self):
        with self.lock:
            try: self._open()
            except Exception: self.t.close(); raise           # don't keep the port: the next try could not open it

    def _open(self):
        self.t.write(frame(0x25))                         # leave DVI mode if a previous session left it on
        time.sleep(0.3); self._drain(0.2); self.p = Parser()
        self._text('', timeout=0.5)                       # end whatever half line those bytes made in text mode
        r = self._text('ATZ ', timeout=4.0)
        lines = [l.strip() for l in r.replace('\r', '\n').split('\n') if l.strip() and l.strip() not in ('>', 'ATZ')]
        self.ident = next((l for l in lines if 'OBD' in l.upper() or 'ELM' in l.upper() or 'DX' in l.upper()), ' '.join(lines)[:60])
        self.log(f'adapter: {self.ident or "(no ATZ text)"}')
        r = self._text('DXDP1 ', timeout=3.0)
        if 'OK' not in r.upper():
            self.log(f'DXDP1 -> {r.strip()!r}')
        time.sleep(0.05); self._drain(0.15); self.p = Parser(); self.replies.clear()
        try:
            self.cmd(0x31, GET_PROTOCOL)                 # proves DVI mode answers
        except ObdxError as e:
            raise ObdxError(f'the adapter did not switch to its binary (DVI) mode ({e}). Is it an OBDX Pro?')
        self.dvi = True

    def version(self):
        return f'{self.ident or "OBDX Pro"} over {getattr(self.t, "name", "link")}' + \
               (f' ({self.t.where})' if getattr(self.t, 'where', '') else '')

    def _setup_can(self, baud_index=6):
        self.cmd(0x31, SET_HSCAN)
        self.cmd(0x34, bytes([0x15, baud_index]))            # defined baud rate index 6 = 500 kbit/s
        self.cmd(0x34, b'\x0F\x00')                          # auto format TX off: we do ISO-TP
        self.cmd(0x34, b'\x0B\x00')                          # auto format RX off
        self.cmd(0x34, b'\x0E\x00')                          # adapter padding off: we pad to 8 ourselves
        try:
            self.cmd(0x24, b'\x01\x00')                      # no acknowledgement per network write (as gocan)
        except ObdxError as e:
            self.log(f'(write acknowledgements stay on: {e})')
        try:
            self.cmd(0x34, b'\x24')                          # clear all filters
        except ObdxError:
            pass

    def _filter(self, n, can_id, mask, on=True):
        self.cmd(0x34, bytes([0x00, n, 0x00, 0x00, 1 if on else 0]) + struct.pack('>II', can_id, mask) + b'\x00' * 4)

    def connect_iso15765(self, tx_id=0x7E0, rx_id=0x7E8, baud=500000):
        if baud != 500000: raise ObdxError('only 500 kbit/s is set up')
        with self.lock:
            self.tx_id, self.rx_id = tx_id, rx_id
            if self.net: self.cmd(0x31, NET_OFF); self.net = False
            self._setup_can()
            self._filter(0, rx_id, 0x7FF)
            self.cmd(0x31, NET_ON)
            self.net = True; self._drain(0.05)

    def listen_all(self, listen_only=True):
        """CAN sniffer: every frame on the bus; listen-only means the adapter never transmits or acknowledges"""
        with self.lock:
            if self.net: self.cmd(0x31, NET_OFF); self.net = False
            self._setup_can()
            self._filter(0, 0, 0)
            self.cmd(0x31, NET_LISTEN if listen_only else NET_ON)
            self.net = True; self.rx.clear()

    def stop_network(self):
        with self.lock:
            if self.net:
                try: self.cmd(0x31, NET_OFF)
                except ObdxError: pass
                self.net = False

    def request(self, payload, timeout_ms=500):
        """send one diagnostic request (any length) and return the ECU's reply payload, or None on timeout"""
        payload = bytes(payload)
        with self.lock:
            if self.late: self._drain(0.1); self.late = False     # the last request got no answer: it may still come
            self.rx.clear(); self.late = True
            if not self._send_isotp(payload): return None
            end = time.monotonic() + timeout_ms / 1000
            while True:
                r = self._recv_isotp(end)
                if r is None: return None
                if not answers(payload, r): continue                        # a late answer to an earlier request
                if r[:1] == b'\x7F' and len(r) >= 3 and r[2] == 0x78:      # response pending: keep waiting
                    end = time.monotonic() + 5.0; continue
                self.late = False
                return r

    def reopen(self):
        """the link died (WiFi lost, adapter closed it): open it again and go back to the same ECU"""
        with self.lock:
            try: self.t.close()
            except Exception: pass
            self.dvi = self.net = False
            self.t = self.again()
            self.p = Parser(); self.rx.clear(); self.replies.clear()
            self.open(); self.connect_iso15765(self.tx_id, self.rx_id)

    def _send_isotp(self, p):
        if len(p) <= 7:
            self.send_frame(self.tx_id, bytes([len(p)]) + p); return True
        if len(p) > 0xFFF: raise ObdxError('request too long for ISO-TP')
        self.send_frame(self.tx_id, bytes([0x10 | (len(p) >> 8), len(p) & 0xFF]) + p[:6])
        pos, sn = 6, 1
        while pos < len(p):
            fc = self._wait_fc()
            if fc is None: self.log('no flow control from the ECU'); return False
            bs, st = fc
            n = 0
            while pos < len(p) and (bs == 0 or n < bs):
                self.send_frame(self.tx_id, bytes([0x20 | (sn & 0xF)]) + p[pos:pos + 7])
                pos += 7; sn += 1; n += 1
                gap = max(st / 1000 if st <= 0x7F else 0.0005 if st else 0.0, self.cf_gap_s)
                if gap and pos < len(p): time.sleep(gap)
        return True

    def _wait_fc(self):
        end = time.monotonic() + self.fc_wait_s
        while True:
            f = self.recv_frame(max(0.0, end - time.monotonic()), (self.rx_id,))
            if f is None: return None
            d = f[1]
            if d and d[0] >> 4 == 3:
                if d[0] & 0xF == 1: end = time.monotonic() + self.fc_wait_s; continue      # wait
                if d[0] & 0xF == 2: raise ObdxError('the ECU refused the message (ISO-TP overflow)')
                return (d[1] if len(d) > 1 else 0), (d[2] if len(d) > 2 else 0)

    def _recv_isotp(self, end):
        while True:
            f = self.recv_frame(max(0.0, end - time.monotonic()), (self.rx_id,))
            if f is None: return None
            d = f[1]
            if not d: continue
            t = d[0] >> 4
            if t == 0:
                n = d[0] & 0xF
                if 1 <= n <= len(d) - 1: return bytes(d[1:1 + n])
            elif t == 1 and len(d) >= 2:
                total = ((d[0] & 0xF) << 8) | d[1]
                buf = bytearray(d[2:8]); sn = 1
                self.send_frame(self.tx_id, b'\x30\x00\x00')        # flow control: send everything, no gap
                cf_end = time.monotonic() + 1.0
                while len(buf) < total:
                    g = self.recv_frame(max(0.0, cf_end - time.monotonic()), (self.rx_id,))
                    if g is None: self.log(f'multi-frame reply stopped at {len(buf)} of {total} bytes'); return None
                    e = g[1]
                    if e and e[0] >> 4 == 2:
                        if (e[0] & 0xF) != (sn & 0xF):
                            self.log('multi-frame reply out of sequence'); return None
                        buf += e[1:8]; sn += 1; cf_end = time.monotonic() + 1.0
                return bytes(buf[:total])

    def close(self):
        with self.lock:
            try:
                if self.dvi:
                    self.stop_network()
                    self.t.write(frame(0x25)); time.sleep(0.1)
            except Exception:
                pass
            finally:
                self.dvi = False
                self.t.close()
