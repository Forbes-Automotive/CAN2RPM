"""
Self-test: runs every mk5diag command against the simulated Mk5 (sim.py)
on an in-process virtual CAN bus. No hardware needed.

    python test_offline.py
"""
import threading
import time

import can

import mk5diag
from sim import SimCar
from tp20 import TP20Channel, decode_timing, encode_timing


def run():
    car_bus = can.Bus(interface="virtual", channel="mk5test")
    tool_bus = can.Bus(interface="virtual", channel="mk5test")
    car = SimCar(car_bus, latency_ms=2, broadcast=False)
    threading.Thread(target=car.run, daemon=True).start()
    time.sleep(0.1)
    p = mk5diag.build_parser()
    ok = True

    def check(name, cond):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + name)
        ok &= bool(cond)

    # timing byte round trip
    check("timing encode/decode", all(abs(decode_timing(encode_timing(ms)) - ms) < 0.11
                                      for ms in (0.5, 1, 5, 6.3, 25, 100, 630)))

    # channel + ident + measuring block
    with TP20Channel(tool_bus, 0x01) as ch:
        ch.start_session()
        ident = ch.request(b"\x1A\x9B")
        check("ident read", b"MED9.1" in ident)
        from kwp import decode_block
        _, f = decode_block(ch.request(b"\x21\x01"))
        check("rpm decodes 800..2400", f[0]["unit"] == "rpm" and 800 <= f[0]["value"] <= 2400)

    # long multi-frame message through the client (block-size ACK path)
    with TP20Channel(tool_bus, 0x09) as ch:
        ch.start_session()
        r = ch.request(b"\x1A\x9B")
        check("multi-frame ident from 0x09", r.startswith(b"\x5A\x9B") and b"Bordnetz" in r)

    # unknown module -> clean error
    try:
        TP20Channel(tool_bus, 0x55, timeout=0.1).open()
        check("absent module raises", False)
    except Exception as e:
        check("absent module raises", "no channel-setup reply" in str(e))

    # commands
    mk5diag.cmd_scan(tool_bus, p.parse_args(["scan"]))
    mk5diag.cmd_obd(tool_bus, p.parse_args(["obd", "-p", "0x0C", "-p", "0x0D", "-p", "0x11", "-p", "0x04", "-p", "0x05", "--seconds", "0.5"]))
    a = p.parse_args(["bench", "--seconds", "0.5", "--t3-list", "5,1"])
    mk5diag.cmd_bench(tool_bus, a)

    a = p.parse_args(["diff", "-m", "09", "--groups", "1-8", "--positions", "off,side,dipped,auto", "--samples", "3"])
    rep = mk5diag.cmd_diff(tool_bus, a, input_fn=lambda prompt: None,
                           before_snapshot=lambda pos: setattr(car, "light", pos))
    hits = rep["modules"]["09"]["tracks_switch"]
    check("diff finds light group 5 fields 1+2", {(h["group"], h["field"]) for h in hits} == {(5, 1), (5, 2)})

    a = p.parse_args(["dyn", "--addr", "0x380000:2", "--addr", "0x380011:2", "--seconds", "0.3"])
    mk5diag.cmd_dyn(tool_bus, a)

    car.stop()
    car_bus.shutdown()
    tool_bus.shutdown()
    print("\nALL PASS" if ok else "\nSOME TESTS FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if run() else 1)
