"""
Simulated Mk5 (PQ35) on a python-can bus, for testing mk5diag.py with no car.

Answers like the gateway-side of an OBD port:
  - TP2.0 channels to 0x01 (engine), 0x09 (BCM / light switch), 0x17 (cluster)
  - KWP2000: 10 (session), 1A 9B (ident), 21 <group>, 2C (dynamic local id), 3E
  - OBD-II mode 01 on 0x7E0 -> 0x7E8
  - optionally a 0x280 Motor_1 broadcast (a real Mk5 OBD port normally shows none)

The data is MADE UP. The values, group numbers and ident strings are not
real Mk5 values: they exist only to exercise the tools.

Cross-process use (sim in one terminal, tool in another):
    python sim.py -i udp_multicast -c 239.0.0.1
    python mk5diag.py -i udp_multicast -c 239.0.0.1 scan
"""
import argparse
import math
import random
import threading
import time
import can

LIGHT_POSITIONS = ["off", "side", "dipped", "auto"]


class SimModule:
    def __init__(self, car, addr, listen_id, reply_id, ident, groups):
        self.car, self.addr = car, addr
        self.listen_id, self.reply_id = listen_id, reply_id
        self.ident, self.groups = ident, groups
        self.open = False
        self.rx_buf, self.rx_len = bytearray(), None
        self.tx_seq = 0
        self.dyn = []            # [(addr, size)]

    # -- TP2.0 frames --------------------------------------------------------
    def send_msg(self, payload):
        data = bytes([len(payload) >> 8, len(payload) & 0xFF]) + payload
        chunks = [data[i:i + 7] for i in range(0, len(data), 7)]
        for i, ch in enumerate(chunks):
            last = i == len(chunks) - 1
            op = 0x10 if last else (0x00 if (i + 1) % 15 == 0 else 0x20)
            self.car.tx(self.reply_id, bytes([op | self.tx_seq]) + ch)
            self.tx_seq = (self.tx_seq + 1) & 0x0F

    def on_frame(self, d):
        op = d[0] & 0xF0
        if d[0] == 0xA0 or d[0] == 0xA3:
            # Module's own parameters: block size 15, T1 100 ms, T3 per sim setting
            self.car.tx(self.reply_id, bytes([0xA1, 0x0F, 0x8A, 0xFF, self.car.t3_byte, 0xFF]))
        elif d[0] == 0xA8:
            self.car.tx(self.reply_id, b"\xA8")
            self.open = False
        elif op in (0xB0, 0x90):
            pass                                       # ACK of our frames
        elif op in (0x00, 0x10, 0x20, 0x30):
            payload = d[1:]
            if self.rx_len is None:
                self.rx_len = (payload[0] << 8) | payload[1]
                payload = payload[2:]
            self.rx_buf += payload
            if op in (0x00, 0x10):
                self.car.tx(self.reply_id, bytes([0xB0 | ((d[0] + 1) & 0x0F)]))
            if op in (0x10, 0x30):
                req = bytes(self.rx_buf[:self.rx_len])
                self.rx_buf, self.rx_len = bytearray(), None
                if self.car.latency:
                    time.sleep(self.car.latency)
                self.send_msg(self.handle(req))

    # -- KWP2000 -------------------------------------------------------------
    def handle(self, req):
        sid = req[0]
        if sid == 0x10:
            return bytes([0x50, req[1]])
        if sid == 0x3E:
            return b"\x7E"
        if sid == 0x1A and len(req) > 1 and req[1] == 0x9B:
            return b"\x5A\x9B" + self.ident.encode()
        if sid == 0x2C and len(req) >= 3 and req[1] == 0xF0:
            if req[2] == 0x04:
                self.dyn = []
            elif req[2] == 0x03:
                size = req[4]
                addr = int.from_bytes(req[5:], "big")
                self.dyn.append((addr, size))
            return b"\x6C\xF0"
        if sid == 0x21 and len(req) > 1:
            g = req[1]
            if g == 0xF0 and self.dyn:
                out = bytearray()
                for addr, size in self.dyn:
                    out += self.car.memory(addr, size)
                return b"\x61\xF0" + bytes(out)
            if g in self.groups:
                trip = b"".join(bytes(t) for t in self.groups[g]())
                return bytes([0x61, g]) + trip
            return bytes([0x7F, 0x21, 0x31])
        return bytes([0x7F, sid, 0x11])


class SimCar:
    def __init__(self, bus, latency_ms=0.0, t3_ms=1.0, broadcast=False):
        self.bus = bus
        self.latency = latency_ms / 1000.0
        from tp20 import encode_timing
        self.t3_byte = encode_timing(t3_ms)
        self.broadcast = broadcast
        self.light = "off"
        self.t0 = time.monotonic()
        self._stop = threading.Event()
        self._lock = threading.Lock()

        def rpm_now():
            t = time.monotonic() - self.t0
            return 850 + 1500 * (0.5 + 0.5 * math.sin(t / 2.0))

        self.rpm_now = rpm_now

        def eng_g1():   # rpm, coolant, lambda %, bits
            return [(0x01, 200, int(rpm_now() / 40)), (0x05, 10, 190), (0x14, 100, 128 + random.randint(-3, 3)),
                    (0x10, 0xFF, 0b00101100)]

        def eng_g3():
            return [(0x01, 200, int(rpm_now() / 40)), (0x19, 10, 3), (0x17, 100, 20),
                    (0x04, 100, 150)]

        def bcm_batt():
            return [(0x06, 100, 140 + random.randint(-2, 2)), (0x10, 0xFF, 0b00000001),
                    (0x08, 10, 5), (0x08, 10, 0)]

        def bcm_light():  # stand-in "light switch" group
            bits = {"off": 0b0000, "side": 0b0001, "dipped": 0b0011, "auto": 0b1000}[self.light]
            dim = {"off": 0, "side": 30, "dipped": 100, "auto": 60}[self.light]
            return [(0x10, 0x0F, bits), (0x02, 50, dim), (0x08, 10, 0), (0x08, 10, 0)]

        self.modules = {
            0x01: SimModule(self, 0x01, 0x740, 0x300, "SIM-1K0907115  MED9.1 2.0l R4/4V TFSI", {1: eng_g1, 3: eng_g3}),
            0x09: SimModule(self, 0x09, 0x741, 0x301, "SIM-1K0937049  Bordnetz-SG", {1: bcm_batt, 5: bcm_light}),
            0x17: SimModule(self, 0x17, 0x742, 0x302, "SIM-1K0920851  KOMBI", {1: bcm_batt}),
        }
        self.by_listen = {m.listen_id: m for m in self.modules.values()}

    def memory(self, addr, size):
        # Fake RAM: two "addresses" give rpm (0.25 rpm/bit) and a counter.
        if addr & 0xFF == 0x00:
            v = int(self.rpm_now() * 4)
        else:
            v = int((time.monotonic() - self.t0) * 100)
        return (v & ((1 << (8 * size)) - 1)).to_bytes(size, "little")

    def tx(self, arb_id, data):
        with self._lock:
            self.bus.send(can.Message(arbitration_id=arb_id, data=bytes(data), is_extended_id=False))

    def stop(self):
        self._stop.set()

    def run(self):
        last_bc = 0.0
        while not self._stop.is_set():
            m = self.bus.recv(0.01)
            if self.broadcast and time.monotonic() - last_bc >= 0.01:
                last_bc = time.monotonic()
                raw = int(self.rpm_now() * 4)
                self.tx(0x280, bytes([0, 0, raw & 0xFF, raw >> 8, 0, 0, 0, 0]))
            if m is None or m.is_extended_id:
                continue
            d = bytes(m.data)
            if m.arbitration_id == 0x200 and len(d) >= 7 and d[1] == 0xC0:
                mod = self.modules.get(d[0])
                if mod:
                    mod.open, mod.tx_seq = True, 0
                    self.tx(0x200 + d[0], bytes([0x00, 0xD0, mod.reply_id & 0xFF, mod.reply_id >> 8,
                                                 mod.listen_id & 0xFF, mod.listen_id >> 8, 0x01]))
            elif m.arbitration_id in self.by_listen:
                self.by_listen[m.arbitration_id].on_frame(d)
            elif m.arbitration_id in (0x7E0, 0x7DF) and d and d[0] < 8 and d[1] == 0x01:
                if self.latency:
                    time.sleep(self.latency)
                self.obd(d[2:1 + d[0]])

    def obd(self, pids):
        out = bytearray([0x41])
        for p in pids:
            if p == 0x0C:
                raw = int(self.rpm_now() * 4)
                out += bytes([0x0C, raw >> 8, raw & 0xFF])
            elif p == 0x0D:
                out += bytes([0x0D, 0])
            elif p == 0x05:
                out += bytes([0x05, 130])
            elif p == 0x11:
                out += bytes([0x11, 40])
            elif p == 0x04:
                out += bytes([0x04, 50])
        if len(out) <= 7:
            self.tx(0x7E8, bytes([len(out)]) + out + b"\x55" * (7 - len(out)))
        else:
            self.tx(0x7E8, bytes([0x10, len(out)]) + out[:6])
            fc = self.bus.recv(0.2)        # wait for flow control
            seq, i = 1, 6
            while i < len(out):
                chunk = out[i:i + 7]
                self.tx(0x7E8, bytes([0x20 | (seq & 0xF)]) + chunk + b"\x55" * (7 - len(chunk)))
                seq, i = seq + 1, i + 7


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--interface", default="udp_multicast")
    ap.add_argument("-c", "--channel", default="239.0.0.1")
    ap.add_argument("--latency-ms", type=float, default=0.0, help="artificial module response delay")
    ap.add_argument("--t3-ms", type=float, default=1.0, help="T3 the simulated modules report")
    ap.add_argument("--broadcast", action="store_true", help="also send 0x280 Motor_1 at 100 Hz")
    a = ap.parse_args()
    bus = can.Bus(interface=a.interface, channel=a.channel)
    car = SimCar(bus, a.latency_ms, a.t3_ms, a.broadcast)
    print("Simulated Mk5 running. Type a light position (" + "/".join(LIGHT_POSITIONS) + ") + Enter to change it.")
    threading.Thread(target=car.run, daemon=True).start()
    try:
        while True:
            s = input().strip()
            if s in LIGHT_POSITIONS:
                car.light = s
                print("light switch ->", s)
    except (KeyboardInterrupt, EOFError):
        pass
    car.stop()
    bus.shutdown()


if __name__ == "__main__":
    main()
