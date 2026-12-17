#!/usr/bin/env python3
"""
Find and patch the CAN bit-rate setup in a firmware dump (250 kbps -> 500 kbps), reversibly.

Works on a dump read from the keypad (Intel HEX from `keypad_tool dump`, from MPLAB IPE /
STM32CubeProgrammer / OpenOCD, or a raw .bin). The change is the minimum possible: the CAN
prescaler is halved and every other timing field is left alone, so the bit rate doubles and the
sample point stays where it was.

    python3 -I can_timing_patch.py scan  dump.hex --family pic18
    python3 -I can_timing_patch.py patch dump.hex --family pic18 --at 0x1A2C -o patched.hex
    python3 -I can_timing_patch.py revert patched.hex --undo patched.hex.undo.json -o original.hex

Families
  pic18  : Microchip PIC18 ECAN. Looks for  MOVLW k ; MOVWF BRGCON1  (BRGCON1 = SFR 0xF70 on
           PIC18Fxx8x/xx80, 0xE43 on some K80 parts: pass --brgcon1 to override). BRP = k[5:0].
  stm32  : ST bxCAN. Looks for 32-bit literals that decode as a CAN_BTR value giving 250 kbps for
           a plausible APB1 clock (8..54 MHz). BRP = BTR[9:0].
  mscan  : NXP/Freescale MSCAN (S08/S12). Looks for  MOV #imm, CANBTR0  style stores is too
           chip-specific to do blind; use --raw to patch a byte you identified yourself.

Every patch writes <output>.undo.json with the exact original bytes, and `revert` restores
them and checks that the result hashes the same as the original input.
The firmware may hold a self-check (CRC/checksum). This script reports the image hash before
and after. Look for and fix any checksum yourself before flashing (see FIRMWARE.md).
"""
import argparse, hashlib, json, struct, sys

# ---------------------------------------------------------------------------- image I/O
def load(path):
    """Return (dict addr->byte, kind)."""
    data = {}
    with open(path, "rb") as f:
        raw = f.read()
    text = raw.lstrip()
    if text.startswith(b":") or b"\n:" in raw[:4096]:
        upper = 0
        for ln in raw.decode("ascii", "replace").splitlines():
            ln = ln.strip()
            if not ln.startswith(":"):
                continue                     # tolerate serial-log noise / comments
            b = bytes.fromhex(ln[1:])
            n, addr, typ = b[0], (b[1] << 8) | b[2], b[3]
            if (sum(b) & 0xFF) != 0:
                sys.exit(f"bad checksum in line: {ln}")
            if typ == 0:
                for i in range(n):
                    data[upper + addr + i] = b[4 + i]
            elif typ == 4:
                upper = ((b[4] << 8) | b[5]) << 16
            elif typ == 2:
                upper = ((b[4] << 8) | b[5]) << 4
            elif typ == 1:
                break
        return data, "hex"
    return {i: v for i, v in enumerate(raw)}, "bin"

def save(data, path, kind):
    addrs = sorted(data)
    if kind == "bin":
        out = bytearray(addrs[-1] + 1)
        for a in addrs:
            out[a] = data[a]
        open(path, "wb").write(out)
        return
    lines, upper, i = [], None, 0
    while i < len(addrs):
        a = addrs[i]
        if (a >> 16) != upper:
            upper = a >> 16
            rec = bytes([2, 0, 0, 4, upper >> 8, upper & 0xFF])
            lines.append(":" + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper())
        chunk = [data[a]]
        while (i + len(chunk) < len(addrs) and len(chunk) < 16 and addrs[i + len(chunk)] == a + len(chunk)
               and ((a + len(chunk)) >> 16) == upper):
            chunk.append(data[a + len(chunk)])
        rec = bytes([len(chunk), (a >> 8) & 0xFF, a & 0xFF, 0]) + bytes(chunk)
        lines.append(":" + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper())
        i += len(chunk)
    lines.append(":00000001FF")
    open(path, "w").write("\n".join(lines) + "\n")

def digest(data):
    h = hashlib.sha256()
    for a in sorted(data):
        h.update(struct.pack("<IB", a, data[a]))
    return h.hexdigest()[:16]

def rd(data, a, n):
    return bytes(data.get(a + i, 0xFF) for i in range(n))

# ---------------------------------------------------------------------------- PIC18 ECAN
# MOVLW k  = 0x0E kk  (little-endian word in flash: kk 0E)
# MOVWF f,a = 0x6E ff (access bank)  /  0x6F ff (BSR)
def pic18_candidates(data, brgcon1):
    f = brgcon1 & 0xFF
    out = []
    for a in sorted(data):
        if a % 2:
            continue
        w0, w1 = rd(data, a, 2), rd(data, a + 2, 2)
        if w0[1] == 0x0E and w1[1] in (0x6E, 0x6F) and w1[0] == f:
            k = w0[0]
            brp, sjw = (k & 0x3F) + 1, ((k >> 6) & 3) + 1
            # BRGCON2/3 usually follow: look ahead for MOVLW/MOVWF to f+1 and f+2
            tq = None
            regs = {}
            for b in range(a + 4, a + 40, 2):
                x, y = rd(data, b, 2), rd(data, b + 2, 2)
                if x[1] == 0x0E and y[1] in (0x6E, 0x6F) and y[0] in (f + 1, f + 2):
                    regs[y[0] - f] = x[0]
            if 1 in regs and 2 in regs:
                prseg = (regs[1] & 7) + 1
                ph1 = ((regs[1] >> 3) & 7) + 1
                ph2 = (regs[2] & 7) + 1 if regs[1] & 0x80 else max(ph1, 2)
                tq = 1 + prseg + ph1 + ph2
            out.append(dict(at=a, byte_at=a, value=k, brp=brp, sjw=sjw, tq=tq, regs=regs))
    return out

def pic18_describe(c):
    s = f"0x{c['at']:06X}: MOVLW 0x{c['value']:02X} -> BRGCON1  (BRP={c['brp']}, SJW={c['sjw']}"
    if c["tq"]:
        s += f", {c['tq']} TQ/bit"
        rates = []
        for fosc in (8e6, 10e6, 16e6, 20e6, 32e6, 40e6, 64e6):
            r = fosc / (2 * c["brp"] * c["tq"])
            for want in (250e3, 500e3):
                if abs(r - want) < 1:
                    rates.append(f"{fosc/1e6:g} MHz -> {want/1e3:g}k")
        if rates:
            s += ", " + "; ".join(rates)
    return s + ")"

def pic18_patch_value(c):
    if c["brp"] % 2:
        sys.exit(f"BRP={c['brp']} is odd: cannot halve exactly. Pick timing by hand (--raw).")
    newbrp = c["brp"] // 2
    return (c["value"] & 0xC0) | (newbrp - 1)

# ---------------------------------------------------------------------------- STM32 bxCAN
def stm32_decode(v):
    brp = (v & 0x3FF) + 1
    ts1 = ((v >> 16) & 0xF) + 1
    ts2 = ((v >> 20) & 0x7) + 1
    sjw = ((v >> 24) & 0x3) + 1
    return brp, ts1, ts2, sjw

def stm32_candidates(data):
    out = []
    for a in sorted(data):
        if a % 4:
            continue
        v = struct.unpack("<I", rd(data, a, 4))[0]
        if v & 0x3C80FC00:          # reserved bits / silent+loopback must be clear
            continue
        brp, ts1, ts2, sjw = stm32_decode(v)
        if ts1 < 2 or ts2 < 1 or sjw > ts2:
            continue
        tq = 1 + ts1 + ts2
        for clk in (8e6, 12e6, 16e6, 18e6, 24e6, 32e6, 36e6, 42e6, 45e6, 48e6, 54e6):
            for want in (250e3, 500e3):
                if abs(clk / (brp * tq) - want) < 1:
                    sp = (1 + ts1) / tq * 100
                    if 70 <= sp <= 90:
                        out.append(dict(at=a, byte_at=a, value=v, brp=brp, tq=tq, clk=clk, sp=sp, rate=want))
    return out

def stm32_describe(c):
    return (f"0x{c['at']:08X}: literal 0x{c['value']:08X}  BRP={c['brp']} {c['tq']} TQ/bit "
            f"sample {c['sp']:.1f}% -> {c['rate']/1e3:g}k at APB1 {c['clk']/1e6:g} MHz")

def stm32_patch_value(c):
    v = c["value"]
    if c["brp"] % 2 == 0:                               # preferred: halve the prescaler
        return (v & ~0x3FF) | (c["brp"] // 2 - 1)
    # odd BRP: keep BRP, halve the time quanta per bit, keep the sample point as close as possible
    brp, ts1, ts2, sjw = stm32_decode(v)
    tq = 1 + ts1 + ts2
    if tq % 2:
        sys.exit(f"BRP={brp} odd and {tq} TQ/bit odd: no exact 2x. Pick timing by hand (--raw).")
    ntq = tq // 2
    sp = (1 + ts1) / tq
    best = min(((t1, ntq - 1 - t1) for t1 in range(1, 17) if 1 <= ntq - 1 - t1 <= 8),
               key=lambda p: abs((1 + p[0]) / ntq - sp))
    nsjw = min(sjw, best[1])
    print(f"  BRP {brp} is odd: using {ntq} TQ/bit, TS1={best[0]} TS2={best[1]}, "
          f"sample {(1 + best[0]) / ntq * 100:.1f}% (was {sp * 100:.1f}%)")
    return (v & ~0x03FF0000 & ~0x3FF) | (brp - 1) | ((best[0] - 1) << 16) | ((best[1] - 1) << 20) | ((nsjw - 1) << 24)

# ---------------------------------------------------------------------------- commands
def find(data, args):
    if args.family == "pic18":
        return pic18_candidates(data, args.brgcon1), pic18_describe
    if args.family == "stm32":
        return stm32_candidates(data), stm32_describe
    sys.exit("mscan: identify the CANBTR0 store yourself and use: patch --raw ADDR=NEWBYTE")

def cmd_scan(args):
    data, _ = load(args.image)
    print(f"{args.image}: {len(data)} bytes, sha256/16 {digest(data)}")
    cands, desc = find(data, args)
    if not cands:
        print("No candidates. Check --family / --brgcon1, or that the dump is complete.")
    for c in cands:
        print("  " + desc(c))

def write_undo(path, src, changes, before, after):
    json.dump({"source": src, "sha_before": before, "sha_after": after,
               "changes": [{"addr": a, "old": o, "new": n} for a, o, n in changes]},
              open(path, "w"), indent=2)

def cmd_patch(args):
    data, kind = load(args.image)
    before = digest(data)
    changes = []
    if args.raw:
        for item in args.raw:
            a, v = item.split("=")
            a, v = int(a, 0), int(v, 0)
            changes.append((a, data.get(a, 0xFF), v))
    else:
        cands, desc = find(data, args)
        sel = [c for c in cands if c["at"] == args.at]
        if not sel:
            sys.exit("--at must be one of the addresses printed by 'scan'")
        c = sel[0]
        if args.family == "pic18":
            changes.append((c["byte_at"], data[c["byte_at"]], pic18_patch_value(c)))
        else:
            nv = stm32_patch_value(c)
            for i in range(4):
                o, n = data[c["at"] + i], (nv >> (8 * i)) & 0xFF
                if o != n:
                    changes.append((c["at"] + i, o, n))
        print("  " + desc(c))
    for a, o, n in changes:
        print(f"  0x{a:08X}: {o:02X} -> {n:02X}")
        data[a] = n
    after = digest(data)
    out = args.output or args.image.rsplit(".", 1)[0] + "_500k." + ("hex" if kind == "hex" else "bin")
    save(data, out, kind)
    write_undo(out + ".undo.json", args.image, changes, before, after)
    print(f"wrote {out} (sha {after}) and {out}.undo.json (original sha {before})")
    print("Check for a firmware checksum before flashing - see FIRMWARE.md.")

def cmd_revert(args):
    data, kind = load(args.image)
    u = json.load(open(args.undo))
    if digest(data) != u["sha_after"]:
        print("warning: image differs from the patched image recorded in the undo file")
    for c in u["changes"]:
        data[c["addr"]] = c["old"]
    out = args.output or args.image.rsplit(".", 1)[0] + "_reverted." + ("hex" if kind == "hex" else "bin")
    save(data, out, kind)
    ok = digest(data) == u["sha_before"]
    print(f"wrote {out}: {'identical to the original dump' if ok else 'DOES NOT MATCH original - do not flash'}")

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("scan", "patch"):
        s = sub.add_parser(name)
        s.add_argument("image")
        s.add_argument("--family", choices=("pic18", "stm32", "mscan"), required=True)
        s.add_argument("--brgcon1", type=lambda x: int(x, 0), default=0xF70)
        if name == "patch":
            s.add_argument("--at", type=lambda x: int(x, 0))
            s.add_argument("--raw", nargs="*", help="ADDR=BYTE pairs to patch by hand")
            s.add_argument("-o", "--output")
    r = sub.add_parser("revert")
    r.add_argument("image"); r.add_argument("--undo", required=True); r.add_argument("-o", "--output")
    a = p.parse_args()
    {"scan": cmd_scan, "patch": cmd_patch, "revert": cmd_revert}[a.cmd](a)

if __name__ == "__main__":
    main()
