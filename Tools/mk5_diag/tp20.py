"""
VW TP2.0 transport + KWP2000 client (read-only use).

TP2.0 is the CAN transport VAG used for diagnostics on PQ35/PQ46 cars
(Mk5 Golf, Passat B6, ...). It is what VCDS talks to modules over, through
the OBD port and the gateway (J533). Outline:

  1. Channel setup   tester -> 0x200          [dest, C0, 00, 10, 00, 03, 01]
                     module -> 0x200 + dest   [00, D0, rxLo, rxHi, txLo, txHi, 01]
     After that the tester sends on txId (e.g. 0x740) and listens on rxId (e.g. 0x300).
  2. Channel params  A0 (request) / A1 (response): block size + timing T1..T4.
     T3 = minimum gap between frames. Asking for a short T3 is the TP2.0
     equivalent of ME7Logger's higher K-line baud.
  3. Data frames     first byte = op(hi nibble) | seq(lo nibble)
                       0x0_ more follow, ACK wanted     0x1_ last, ACK wanted
                       0x2_ more follow, no ACK         0x3_ last, no ACK
                       0xB_ ACK (ready, next seq)       0x9_ ACK (not ready)
                     The first frame of a message carries a 2-byte length.
  4. A3 = channel test (keep-alive), A8 = disconnect.

Only diagnostic *reads* are issued by the tools that use this module.
"""
import time
import can

SETUP_ID = 0x200

# TP2.0 timing byte: bits 7-6 = unit, bits 5-0 = count.
_UNITS_MS = (0.1, 1.0, 10.0, 100.0)


def decode_timing(b: int) -> float:
    """Return milliseconds for a TP2.0 timing byte (0xFF = unused -> 0)."""
    if b == 0xFF:
        return 0.0
    return (b & 0x3F) * _UNITS_MS[(b >> 6) & 0x03]


def encode_timing(ms: float) -> int:
    """Smallest-unit TP2.0 timing byte that represents ms (rounded up)."""
    for unit_idx, unit in enumerate(_UNITS_MS):
        count = int(-(-ms // unit))  # ceil
        if count <= 0x3F:
            return (unit_idx << 6) | max(count, 0)
    return 0xFF


class TP20Error(Exception):
    pass


class KWPNegative(TP20Error):
    NRC = {
        0x10: "generalReject", 0x11: "serviceNotSupported",
        0x12: "subFunctionNotSupported/invalidFormat", 0x21: "busyRepeatRequest",
        0x22: "conditionsNotCorrect", 0x31: "requestOutOfRange",
        0x33: "securityAccessDenied", 0x78: "responsePending",
        0x80: "serviceNotSupportedInActiveSession",
    }

    def __init__(self, sid, code):
        self.sid, self.code = sid, code
        super().__init__(f"negative response to 0x{sid:02X}: 0x{code:02X} "
                         f"({self.NRC.get(code, 'unknown')})")


class TP20Channel:
    """One TP2.0 channel to one module.

    block_size / t1_ms / t3_ms are what the tester *asks* for in A0; the
    module answers with its own values in A1 (stored in .module_params).
    """

    def __init__(self, bus: can.BusABC, dest: int, *, block_size=0x0F,
                 t1_ms=100.0, t3_ms=5.0, timeout=0.5, app_type=0x01):
        self.bus = bus
        self.dest = dest
        self.block_size = block_size
        self.t1_ms = t1_ms
        self.t3_ms = t3_ms
        self.timeout = timeout
        self.app_type = app_type
        self.tx_id = None
        self.rx_id = None
        self.tx_seq = 0
        self.rx_seq = 0
        self.module_params = None
        self.connected = False
        self.last_tx = 0.0

    # ---------------------------------------------------------------- raw I/O
    def _send(self, arb_id, data):
        self.bus.send(can.Message(arbitration_id=arb_id, data=bytes(data),
                                  is_extended_id=False))
        self.last_tx = time.monotonic()

    def _recv(self, arb_id, timeout):
        """Next frame from arb_id, or None on timeout."""
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            msg = self.bus.recv(left)
            if msg is None:
                return None
            if msg.arbitration_id == arb_id and not msg.is_extended_id:
                return msg

    # ------------------------------------------------------------- lifecycle
    def open(self):
        # Setup request: RX id left to the module (marked invalid), we offer 0x300.
        self._send(SETUP_ID, [self.dest, 0xC0, 0x00, 0x10, 0x00, 0x03, self.app_type])
        msg = self._recv(SETUP_ID + self.dest, self.timeout)
        if msg is None:
            raise TP20Error(f"no channel-setup reply from 0x{self.dest:02X}")
        d = msg.data
        if len(d) < 6 or d[1] != 0xD0:
            raise TP20Error(f"channel setup refused by 0x{self.dest:02X}: {d.hex(' ')}")
        self.rx_id = d[2] | ((d[3] & 0x0F) << 8)
        self.tx_id = d[4] | ((d[5] & 0x0F) << 8)

        # Channel parameters.
        self._send(self.tx_id, [0xA0, self.block_size, encode_timing(self.t1_ms),
                                0xFF, encode_timing(self.t3_ms), 0xFF])
        msg = self._recv(self.rx_id, self.timeout)
        if msg is None or msg.data[0] != 0xA1:
            raise TP20Error("no channel-parameter (A1) reply")
        p = msg.data
        self.module_params = {
            "block_size": p[1],
            "t1_ms": decode_timing(p[2]),
            "t3_ms": decode_timing(p[4]),
        }
        self.tx_seq = 0
        self.rx_seq = 0
        self.connected = True
        return self

    def close(self):
        if self.connected:
            try:
                self._send(self.tx_id, [0xA8])
                self._recv(self.rx_id, 0.1)
            except can.CanError:
                pass
        self.connected = False

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()

    def keepalive(self):
        """A3 channel test; module answers A1. Call if idle for ~1 s."""
        self._send(self.tx_id, [0xA3])
        msg = self._recv(self.rx_id, self.timeout)
        if msg is None or msg.data[0] != 0xA1:
            raise TP20Error("channel test (A3) got no reply")

    # ------------------------------------------------------------- messages
    def send_message(self, payload: bytes):
        data = bytes([len(payload) >> 8, len(payload) & 0xFF]) + bytes(payload)
        chunks = [data[i:i + 7] for i in range(0, len(data), 7)]
        bs = self.module_params["block_size"] if self.module_params else self.block_size
        bs = bs if bs else 0x0F
        gap = (self.module_params or {}).get("t3_ms", 0) / 1000.0
        for i, chunk in enumerate(chunks):
            last = i == len(chunks) - 1
            want_ack = last or ((i + 1) % bs == 0)
            op = (0x10 if last else 0x00) if want_ack else 0x20
            if gap and i:
                time.sleep(gap)
            self._send(self.tx_id, bytes([op | self.tx_seq]) + chunk)
            self.tx_seq = (self.tx_seq + 1) & 0x0F
            if want_ack:
                self._wait_ack()

    def _wait_ack(self):
        end = time.monotonic() + max(self.timeout, (self.module_params or {}).get("t1_ms", 100) / 1000)
        while True:
            msg = self._recv(self.rx_id, max(0.0, end - time.monotonic()))
            if msg is None:
                raise TP20Error("ACK timeout")
            op = msg.data[0] & 0xF0
            if op == 0xB0:
                return
            if op == 0x90:          # not ready: keep waiting for B_
                end = time.monotonic() + self.timeout
                continue
            if msg.data[0] == 0xA8:
                self.connected = False
                raise TP20Error("module closed the channel")

    def recv_message(self, timeout=None) -> bytes:
        timeout = self.timeout if timeout is None else timeout
        buf = bytearray()
        expected = None
        while True:
            msg = self._recv(self.rx_id, timeout)
            if msg is None:
                raise TP20Error("response timeout")
            d = msg.data
            op = d[0] & 0xF0
            if d[0] == 0xA3:                 # module checking on us
                self._send(self.tx_id, [0xA1, self.block_size, encode_timing(self.t1_ms),
                                        0xFF, encode_timing(self.t3_ms), 0xFF])
                continue
            if d[0] == 0xA8:
                self.connected = False
                raise TP20Error("module closed the channel")
            if op in (0xB0, 0x90, 0xA0):    # stray ACK / param frame
                continue
            if op not in (0x00, 0x10, 0x20, 0x30):
                continue
            self.rx_seq = d[0] & 0x0F
            payload = d[1:]
            if expected is None:
                expected = (payload[0] << 8) | payload[1]
                payload = payload[2:]
            buf += payload
            if op in (0x00, 0x10):
                self._send(self.tx_id, [0xB0 | ((self.rx_seq + 1) & 0x0F)])
            if op in (0x10, 0x30):
                return bytes(buf[:expected])

    # ------------------------------------------------------------------ KWP
    def request(self, payload: bytes, timeout=None) -> bytes:
        """Send a KWP2000 request, return the positive response (raises on 0x7F)."""
        self.send_message(payload)
        while True:
            resp = self.recv_message(timeout)
            if resp and resp[0] == 0x7F and len(resp) >= 3:
                if resp[2] == 0x78:           # response pending: keep waiting
                    continue
                raise KWPNegative(resp[1], resp[2])
            return resp

    def start_session(self, session=0x89):
        return self.request(bytes([0x10, session]))
