"""
Minimal OBD-II over ISO 15765-4 (11-bit, 500 kbit/s) client.

Physical addressing to the engine (0x7E0 -> 0x7E8) is the default: only the
ECU answers, so each round trip is as short as it can be. This is the route
CAN2RPM itself would use if it polled RPM from the OBD port.
"""
import time
import can

PAD = 0x55


class OBDError(Exception):
    pass


class OBDClient:
    def __init__(self, bus: can.BusABC, tx_id=0x7E0, rx_id=0x7E8, timeout=0.2):
        self.bus, self.tx_id, self.rx_id, self.timeout = bus, tx_id, rx_id, timeout

    def _send(self, data):
        data = bytes(data) + bytes([PAD] * (8 - len(data)))
        self.bus.send(can.Message(arbitration_id=self.tx_id, data=data, is_extended_id=False))

    def _recv(self, timeout):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            m = self.bus.recv(left)
            if m is None:
                return None
            if m.arbitration_id == self.rx_id and not m.is_extended_id:
                return m

    def request(self, payload: bytes) -> bytes:
        if len(payload) > 7:
            raise OBDError("multi-frame requests not needed for mode 01")
        self._send(bytes([len(payload)]) + payload)
        m = self._recv(self.timeout)
        if m is None:
            raise OBDError("no response")
        d = m.data
        pci = d[0] >> 4
        if pci == 0:                                   # single frame
            return bytes(d[1:1 + (d[0] & 0x0F)])
        if pci != 1:
            raise OBDError(f"unexpected frame {d.hex(' ')}")
        total = ((d[0] & 0x0F) << 8) | d[1]           # first frame
        buf = bytearray(d[2:8])
        self._send([0x30, 0x00, 0x00])                 # flow control: send all, no gap
        seq = 1
        while len(buf) < total:
            m = self._recv(self.timeout)
            if m is None:
                raise OBDError("consecutive frame timeout")
            if (m.data[0] >> 4) != 2 or (m.data[0] & 0x0F) != (seq & 0x0F):
                raise OBDError(f"bad consecutive frame {m.data.hex(' ')}")
            buf += m.data[1:]
            seq += 1
        return bytes(buf[:total])

    def read_pids(self, pids):
        """Mode 01 for up to 6 PIDs in one request; returns {pid: bytes}."""
        resp = self.request(bytes([0x01] + list(pids)))
        if not resp or resp[0] != 0x41:
            raise OBDError(f"negative/odd response {resp.hex(' ')}")
        out, i = {}, 1
        while i < len(resp):
            pid = resp[i]
            n = PID_LEN.get(pid, 1)
            out[pid] = resp[i + 1:i + 1 + n]
            i += 1 + n
        return out


# data bytes per PID for the ones we use
PID_LEN = {0x04: 1, 0x05: 1, 0x0B: 1, 0x0C: 2, 0x0D: 1, 0x0E: 1, 0x0F: 1,
           0x10: 2, 0x11: 1, 0x42: 2, 0x46: 1, 0x5C: 1}


def rpm(b):
    return ((b[0] << 8) | b[1]) / 4.0


DECODE = {
    0x04: ("load %",      lambda b: b[0] * 100 / 255),
    0x05: ("coolant C",   lambda b: b[0] - 40),
    0x0B: ("MAP kPa",     lambda b: b[0]),
    0x0C: ("rpm",         rpm),
    0x0D: ("speed km/h",  lambda b: b[0]),
    0x0E: ("timing deg",  lambda b: b[0] / 2 - 64),
    0x0F: ("IAT C",       lambda b: b[0] - 40),
    0x10: ("MAF g/s",     lambda b: ((b[0] << 8) | b[1]) / 100),
    0x11: ("throttle %",  lambda b: b[0] * 100 / 255),
    0x42: ("module V",    lambda b: ((b[0] << 8) | b[1]) / 1000),
}
