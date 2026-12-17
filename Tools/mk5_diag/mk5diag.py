#!/usr/bin/env python3
"""
mk5diag - read-only OBD-port test bench for the Mk5 Golf (PQ35, MED9.1).

Talks over the OBD port's diagnostic CAN (pins 6 = CAN-H, 14 = CAN-L, 500 kbit/s)
with any python-can adapter: CANable/candleLight (gs_usb or slcan), PCAN,
Kvaser, SocketCAN on Linux, ...

Commands
  sniff   listen only: which IDs reach the OBD port and how fast
  scan    find modules over TP2.0 and read their part numbers
  dump    read every measuring group of a module once
  group   read measuring groups continuously (rate + optional CSV)
  obd     read OBD-II mode 01 PIDs continuously (rate + optional CSV)
  bench   ECU data-rate shoot-out: OBD PIDs vs TP2.0 groups at several T3 values
  diff    light-switch finder: snapshots groups per switch position, shows what moved
  dyn     EXPERIMENTAL: ME7Logger-style dynamic local identifier (KWP 0x2C) by RAM address

Everything here is a diagnostic READ. No coding, adaptation, output tests or
flashing. Use one tester at a time: close VCDS / ME7Logger-type tools first.

Examples
  python mk5diag.py -i pcan -c PCAN_USBBUS1 sniff --seconds 10
  python mk5diag.py -i slcan -c COM5 scan --all
  python mk5diag.py -i gs_usb -c 0 bench --seconds 5
  python mk5diag.py -i socketcan -c can0 diff -m 09 --positions off,side,dipped,auto
"""
import argparse
import csv
import json
import os
import statistics
import sys
import time
from collections import defaultdict

import can

from kwp import MODULES, decode_block, format_field, parse_ident, short_field
from obd import DECODE, OBDClient, OBDError
from tp20 import KWPNegative, TP20Channel, TP20Error

OUT_DIR = "logs"


# ───────────────────────────────────────────────────────────────── helpers
def parse_int(s):
    return int(s, 0) if isinstance(s, str) else s


def parse_hex_byte(s):
    return int(s, 16) if not s.lower().startswith("0x") else int(s, 16)


def parse_range(spec):
    """'1-10,20,30-32' -> [1..10, 20, 30, 31, 32]"""
    out = []
    for part in spec.split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            out += list(range(parse_int(a), parse_int(b) + 1))
        elif part:
            out.append(parse_int(part))
    return out


def open_bus(a):
    kw = {"interface": a.interface, "channel": a.channel}
    if a.interface not in ("virtual", "udp_multicast"):
        kw["bitrate"] = a.bitrate
    return can.Bus(**kw)


def out_path(name):
    os.makedirs(OUT_DIR, exist_ok=True)
    return os.path.join(OUT_DIR, time.strftime("%Y%m%d-%H%M%S-") + name)


class Rate:
    """Round-trip latency + achieved sample rate."""

    def __init__(self):
        self.lat = []
        self.errors = 0
        self.t0 = time.monotonic()

    def add(self, seconds):
        self.lat.append(seconds)

    def summary(self):
        el = time.monotonic() - self.t0
        n = len(self.lat)
        if not n:
            return {"samples": 0, "errors": self.errors, "hz": 0.0}
        ms = sorted(x * 1000 for x in self.lat)
        return {
            "samples": n, "errors": self.errors, "seconds": round(el, 2),
            "hz": round(n / el, 1),
            "lat_min_ms": round(ms[0], 2),
            "lat_med_ms": round(statistics.median(ms), 2),
            "lat_p95_ms": round(ms[min(n - 1, int(n * 0.95))], 2),
            "lat_max_ms": round(ms[-1], 2),
        }


def tp20(bus, a, module, **kw):
    return TP20Channel(bus, module, block_size=getattr(a, "bs", 0x0F),
                       t3_ms=kw.get("t3_ms", getattr(a, "t3", 5.0)),
                       timeout=kw.get("timeout", 0.5))


# ───────────────────────────────────────────────────────────────── sniff
def cmd_sniff(bus, a):
    print(f"Listening for {a.seconds:.0f} s (no frames are sent)...")
    stats = defaultdict(lambda: {"n": 0, "first": None, "last": None, "data": b""})
    end = time.monotonic() + a.seconds
    rpm280 = None
    while time.monotonic() < end:
        m = bus.recv(0.1)
        if m is None:
            continue
        key = (m.arbitration_id, m.is_extended_id)
        s = stats[key]
        now = time.monotonic()
        s["n"] += 1
        s["first"] = s["first"] or now
        s["last"] = now
        s["data"] = bytes(m.data)
        if m.arbitration_id == 0x280 and not m.is_extended_id and len(m.data) >= 4:
            rpm280 = ((m.data[3] << 8) | m.data[2]) / 4
    if not stats:
        print("\nNothing heard. On a Mk5 that is normal with the ignition on and no tester:\n"
              "the gateway keeps drivetrain traffic (0x280 Motor_1 etc.) off the OBD port.\n"
              "Next: `scan` and `bench`, which ask for data instead of waiting for it.\n"
              "If `scan` also finds nothing, check bitrate (500k), pins 6/14 and termination.")
        return
    print(f"\n{'ID':>10} {'count':>7} {'Hz':>7}  last data")
    for (aid, ext), s in sorted(stats.items()):
        span = (s["last"] - s["first"]) or 1e-9
        hz = (s["n"] - 1) / span if s["n"] > 1 else 0
        ids = f"{aid:08X}x" if ext else f"{aid:03X}"
        print(f"{ids:>10} {s['n']:>7} {hz:>7.1f}  {s['data'].hex(' ')}")
    if rpm280 is not None:
        print(f"\n0x280 Motor_1 IS visible here (last RPM {rpm280:.0f}): CAN2RPM's existing ME7 mode "
              "would work on this connection as it is, with no polling.")
    else:
        print("\n0x280 Motor_1 not seen: CAN2RPM would have to poll (see `bench`) on this connection.")


# ───────────────────────────────────────────────────────────────── scan
def cmd_scan(bus, a):
    addrs = list(range(0x01, 0x80)) if a.all else sorted(MODULES)
    print(f"Probing {len(addrs)} addresses over TP2.0...\n")
    found = []
    for addr in addrs:
        ch = TP20Channel(bus, addr, timeout=a.timeout)
        try:
            ch.open()
        except TP20Error:
            continue
        info = {"addr": f"{addr:02X}", "name": MODULES.get(addr, ""),
                "rx": f"{ch.rx_id:03X}", "tx": f"{ch.tx_id:03X}", "params": ch.module_params}
        try:
            ch.start_session()
            info["ident"] = parse_ident(ch.request(b"\x1A\x9B", timeout=1.0))
        except (TP20Error, KWPNegative) as e:
            info["ident"] = f"(ident failed: {e})"
        finally:
            ch.close()
        found.append(info)
        print(f"  {info['addr']}  {info['name']:<45} {info['ident']}")
        print(f"      tx {info['tx']} rx {info['rx']}  module params {info['params']}")
        time.sleep(0.05)
    if not found:
        print("No module answered. Check ignition ON, 500 kbit/s, pins 6/14, and that no other tester is connected.")
    path = out_path("scan.json")
    with open(path, "w") as f:
        json.dump(found, f, indent=2)
    print(f"\n{len(found)} module(s). Saved {path}")


# ───────────────────────────────────────────────────────────────── dump
def read_groups(ch, groups, skip_errors=True):
    res = {}
    for g in groups:
        try:
            _, fields = decode_block(ch.request(bytes([0x21, g])))
            res[g] = fields
        except KWPNegative:
            if not skip_errors:
                raise
        except ValueError:
            pass
    return res


def cmd_dump(bus, a):
    groups = parse_range(a.groups)
    with tp20(bus, a, a.module) as ch:
        ch.start_session()
        print(f"Module {a.module:02X}: reading {len(groups)} groups...")
        res = read_groups(ch, groups)
    for g, fields in res.items():
        print(f"  group {g:3d}: " + " | ".join(format_field(f) for f in fields))
    path = out_path(f"dump-{a.module:02X}.json")
    with open(path, "w") as f:
        json.dump({str(k): v for k, v in res.items()}, f, indent=2)
    print(f"{len(res)} group(s) answered. Saved {path}")


# ───────────────────────────────────────────────────────────────── group
def cmd_group(bus, a):
    groups = [parse_int(g) for g in a.group]
    writer = None
    if a.csv:
        fh = open(out_path(f"group-{a.module:02X}.csv"), "w", newline="")
        writer = csv.writer(fh)
        hdr = ["t"]
        for g in groups:
            hdr += [f"g{g}.{i}" for i in range(1, 5)]
        writer.writerow(hdr)
    rate = Rate()
    with tp20(bus, a, a.module) as ch:
        ch.start_session()
        print(f"Module {a.module:02X} params {ch.module_params}. Ctrl-C to stop.")
        end = time.monotonic() + a.seconds if a.seconds else None
        last_print = 0
        try:
            while end is None or time.monotonic() < end:
                row, line = [round(time.monotonic() - rate.t0, 4)], []
                t = time.monotonic()
                for g in groups:
                    _, fields = decode_block(ch.request(bytes([0x21, g])))
                    row += [f["value"] if f["value"] is not None else f"{f['a']}/{f['b']}" for f in fields]
                    line.append(f"g{g}: " + " | ".join(short_field(f) for f in fields))
                rate.add(time.monotonic() - t)
                if writer:
                    writer.writerow(row)
                if time.monotonic() - last_print > 0.25:
                    last_print = time.monotonic()
                    s = rate.summary()
                    print(f"\r{s['hz']:6.1f} Hz  " + "   ".join(line)[:110].ljust(110), end="", flush=True)
        except KeyboardInterrupt:
            pass
    print("\n", rate.summary())


# ───────────────────────────────────────────────────────────────── obd
def cmd_obd(bus, a):
    pids = [parse_int(p) for p in a.pid]
    client = OBDClient(bus, tx_id=0x7DF if a.functional else 0x7E0)
    rate = Rate()
    writer = None
    if a.csv:
        fh = open(out_path("obd.csv"), "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["t"] + [DECODE.get(p, (f"pid{p:02X}",))[0] for p in pids])
    end = time.monotonic() + a.seconds if a.seconds else None
    last_print = 0
    try:
        while end is None or time.monotonic() < end:
            t = time.monotonic()
            try:
                vals = client.read_pids(pids)
            except OBDError:
                rate.errors += 1
                continue
            rate.add(time.monotonic() - t)
            dec = {p: DECODE[p][1](vals[p]) if p in DECODE and p in vals else None for p in pids}
            if writer:
                writer.writerow([round(t - rate.t0, 4)] + [dec[p] for p in pids])
            if time.monotonic() - last_print > 0.25:
                last_print = time.monotonic()
                txt = "  ".join(f"{DECODE.get(p, (hex(p),))[0]}={dec[p]:.1f}" if dec[p] is not None
                                else f"{p:02X}=?" for p in pids)
                print(f"\r{rate.summary()['hz']:6.1f} Hz  {txt}", end="", flush=True)
    except KeyboardInterrupt:
        pass
    print("\n", rate.summary())


# ───────────────────────────────────────────────────────────────── bench
def bench_obd(bus, pids, seconds):
    client = OBDClient(bus)
    rate = Rate()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        t = time.monotonic()
        try:
            client.read_pids(pids)
            rate.add(time.monotonic() - t)
        except OBDError:
            rate.errors += 1
    return rate.summary()


def bench_tp20(bus, module, group, seconds, t3_ms, bs):
    ch = TP20Channel(bus, module, block_size=bs, t3_ms=t3_ms)
    ch.open()
    try:
        ch.start_session()
        rate = Rate()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            t = time.monotonic()
            try:
                ch.request(bytes([0x21, group]))
                rate.add(time.monotonic() - t)
            except (TP20Error, KWPNegative):
                rate.errors += 1
                if not ch.connected:
                    break
        s = rate.summary()
        s["module_params"] = ch.module_params
        return s
    finally:
        ch.close()


def cmd_bench(bus, a):
    tests = [
        ("OBD 01 0C (rpm only)", lambda: bench_obd(bus, [0x0C], a.seconds)),
        ("OBD 01 0C 0D 11 04 (4 PIDs, 1 request)", lambda: bench_obd(bus, [0x0C, 0x0D, 0x11, 0x04], a.seconds)),
    ]
    for t3 in a.t3_list:
        tests.append((f"TP2.0 {a.module:02X} group {a.group} (T3 ask {t3} ms)",
                      lambda t3=t3: bench_tp20(bus, a.module, a.group, a.seconds, t3, a.bs)))
    results = []
    for name, fn in tests:
        print(f"-> {name} ...", flush=True)
        try:
            r = fn()
        except (TP20Error, KWPNegative, OBDError) as e:
            r = {"error": str(e)}
        r["test"] = name
        results.append(r)
        time.sleep(0.3)

    print(f"\n{'test':<46} {'Hz':>6} {'med ms':>7} {'p95 ms':>7} {'max ms':>7} {'err':>4}")
    for r in results:
        if "error" in r:
            print(f"{r['test']:<46}  FAILED: {r['error']}")
            continue
        print(f"{r['test']:<46} {r['hz']:>6} {r.get('lat_med_ms', '-'):>7} {r.get('lat_p95_ms', '-'):>7} "
              f"{r.get('lat_max_ms', '-'):>7} {r['errors']:>4}")
    print("\nFor a smooth tacho needle, aim for >= 20 Hz of RPM with a p95 latency well under 50 ms.\n"
          "CAN2RPM's own output loop updates every 20 ms (rpmDelay).")
    path = out_path("bench.json")
    with open(path, "w") as f:
        json.dump(results, f, indent=2)
    print(f"Saved {path}")


# ───────────────────────────────────────────────────────────────── diff
def snapshot(bus, a, module, groups, samples):
    """Read groups `samples` times; return {(g, idx): [raw triplet tuples]}."""
    out = defaultdict(list)
    with tp20(bus, a, module) as ch:
        ch.start_session()
        for _ in range(samples):
            for g, fields in read_groups(ch, groups).items():
                for fl in fields:
                    out[(g, fl["index"])].append((fl["formula"], fl["a"], fl["b"], fl["value"], fl["unit"]))
    return out


def probe_groups(bus, a, module, groups):
    with tp20(bus, a, module) as ch:
        ch.start_session()
        return sorted(read_groups(ch, groups).keys())


def analyse_diff(snaps):
    """snaps: {position: {(g, i): [samples]}} -> list of fields that track the switch."""
    positions = list(snaps)
    keys = set().union(*(s.keys() for s in snaps.values()))
    hits, noisy = [], []
    for k in sorted(keys):
        per = {p: snaps[p].get(k, []) for p in positions}
        if any(not v for v in per.values()):
            continue
        stable = all(len({(x[0], x[1], x[2]) for x in v}) == 1 for v in per.values())
        distinct = {(v[0][0], v[0][1], v[0][2]) for v in per.values()}
        if len(distinct) <= 1:
            continue
        entry = {"group": k[0], "field": k[1],
                 "values": {p: {"value": v[0][3], "unit": v[0][4], "raw": list(v[0][:3])}
                            for p, v in per.items()}}
        (hits if stable else noisy).append(entry)
    return hits, noisy


def cmd_diff(bus, a, input_fn=input, before_snapshot=None):
    positions = [p.strip() for p in a.positions.split(",") if p.strip()]
    groups = parse_range(a.groups)
    report = {"positions": positions, "modules": {}}
    for module in a.module:
        print(f"\nModule {module:02X}: finding which of groups {a.groups} answer...")
        live = probe_groups(bus, a, module, groups)
        print(f"  {len(live)} group(s) answer: {live}")
        snaps = {}
        for pos in positions:
            if before_snapshot:
                before_snapshot(pos)
            input_fn(f"  Set the light switch to '{pos}', wait a second, then press Enter... ")
            snaps[pos] = snapshot(bus, a, module, live, a.samples)
        hits, noisy = analyse_diff(snaps)
        report["modules"][f"{module:02X}"] = {"groups": live, "tracks_switch": hits, "changed_but_noisy": noisy}
        print(f"\n  Fields that change with the switch and are steady within each position ({len(hits)}):")
        for h in hits:
            vals = "  ".join(f"{p}={v['value']}{(' ' + v['unit']) if v['unit'] else ''}" for p, v in h["values"].items())
            print(f"    group {h['group']:3d} field {h['field']}: {vals}")
        if noisy:
            print(f"  Also changed, but noisy within a position ({len(noisy)}), probably not the switch:")
            for h in noisy:
                print(f"    group {h['group']:3d} field {h['field']}")
    path = out_path("lightswitch-diff.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2, default=str)
    print(f"\nSaved {path}")
    return report


# ───────────────────────────────────────────────────────────────── dyn
def cmd_dyn(bus, a):
    """KWP 0x2C defineByMemoryAddress into local id 0xF0, then read 0x21 F0 in a loop.

    This is the ME7Logger technique on a CAN/TP2.0 ECU. RAM addresses and sizes
    come from the ECU's own definition (.ecu/.xdf) for its software version;
    nothing here knows them. Whether MED9.1 accepts 0x2C in session 0x89 (or
    needs another session/security) is exactly what this command tests:
    a negative response is reported, not worked around.
    """
    items = []
    for spec in a.addr:
        addr, _, size = spec.partition(":")
        items.append((int(addr, 0), int(size or "1", 0)))
    lid = 0xF0
    with tp20(bus, a, a.module) as ch:
        ch.start_session(a.session)
        try:
            ch.request(bytes([0x2C, lid, 0x04]))          # clear any old definition
        except KWPNegative as e:
            print("  (clear:", e, ")")
        pos = 1
        for addr, size in items:
            ch.request(bytes([0x2C, lid, 0x03, pos, size]) + addr.to_bytes(a.addr_bytes, "big"))
            pos += size
        print(f"Defined local id 0x{lid:02X} with {len(items)} item(s). Reading for {a.seconds} s...")
        rate = Rate()
        end = time.monotonic() + a.seconds
        last = b""
        while time.monotonic() < end:
            t = time.monotonic()
            last = ch.request(bytes([0x21, lid]))
            rate.add(time.monotonic() - t)
        print("last raw:", last.hex(" "))
        print(rate.summary())


# ───────────────────────────────────────────────────────────────── main
def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--interface", default="socketcan",
                    help="python-can interface: pcan, slcan, gs_usb, kvaser, socketcan, udp_multicast (sim)")
    ap.add_argument("-c", "--channel", default="can0", help="e.g. PCAN_USBBUS1, COM5, can0")
    ap.add_argument("-b", "--bitrate", type=int, default=500000)
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("sniff"); s.add_argument("--seconds", type=float, default=10)

    s = sub.add_parser("scan")
    s.add_argument("--all", action="store_true", help="sweep 0x01..0x7F, not just the known list")
    s.add_argument("--timeout", type=float, default=0.15)

    def mod_args(s, multi=False, default=0x01):
        if multi:
            s.add_argument("-m", "--module", type=parse_hex_byte, action="append", help="VCDS address in hex, e.g. 09")
        else:
            s.add_argument("-m", "--module", type=parse_hex_byte, default=default, help="VCDS address in hex, e.g. 01")
        s.add_argument("--t3", type=float, default=5.0, help="T3 frame gap to ask for (ms)")
        s.add_argument("--bs", type=int, default=0x0F, help="TP2.0 block size to ask for")

    s = sub.add_parser("dump"); mod_args(s); s.add_argument("--groups", default="1-255")

    s = sub.add_parser("group"); mod_args(s)
    s.add_argument("-g", "--group", action="append", required=True)
    s.add_argument("--seconds", type=float, default=0)
    s.add_argument("--csv", action="store_true")

    s = sub.add_parser("obd")
    s.add_argument("-p", "--pid", action="append", default=None)
    s.add_argument("--functional", action="store_true", help="send to 0x7DF (all ECUs) instead of 0x7E0")
    s.add_argument("--seconds", type=float, default=0)
    s.add_argument("--csv", action="store_true")

    s = sub.add_parser("bench"); mod_args(s)
    s.add_argument("-g", "--group", type=parse_int, default=1)
    s.add_argument("--seconds", type=float, default=5)
    s.add_argument("--t3-list", type=lambda x: [float(v) for v in x.split(",")], default=[10.0, 5.0, 1.0, 0.5])

    s = sub.add_parser("diff"); mod_args(s, multi=True)
    s.add_argument("--groups", default="1-64")
    s.add_argument("--positions", default="off,side,dipped,auto")
    s.add_argument("--samples", type=int, default=3, help="reads per position (to spot noisy fields)")

    s = sub.add_parser("dyn"); mod_args(s)
    s.add_argument("--addr", action="append", required=True, help="RAM address:size, e.g. 0x380AB2:2")
    s.add_argument("--addr-bytes", type=int, default=3, choices=(3, 4))
    s.add_argument("--session", type=parse_int, default=0x89)
    s.add_argument("--seconds", type=float, default=5)
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    if a.cmd == "obd" and not a.pid:
        a.pid = ["0x0C"]
    if a.cmd == "diff" and not a.module:
        a.module = [0x09]
    bus = open_bus(a)
    try:
        {"sniff": cmd_sniff, "scan": cmd_scan, "dump": cmd_dump, "group": cmd_group, "obd": cmd_obd,
         "bench": cmd_bench, "diff": cmd_diff, "dyn": cmd_dyn}[a.cmd](bus, a)
    except (TP20Error, OBDError) as e:
        print("ERROR:", e)
        sys.exit(1)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
