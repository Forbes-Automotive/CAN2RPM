"""
KWP2000 helpers: measuring-block decoding and VAG module addresses.

A measuring block (service 0x21 <group>) answers 0x61 <group> followed by
up to four (formula, a, b) triplets. The formula table below covers the
common VAG formulas. It is the community-documented table, not a factory
document, so every value is also kept raw (F/a/b). When a formula is not
in the table, the raw triplet is shown and nothing is guessed.
"""

# formula id -> (unit, function(a, b))
FORMULAS = {
    0x01: ("rpm",  lambda a, b: a * b / 5.0),
    0x02: ("%",    lambda a, b: a * 0.002 * b),
    0x03: ("deg",  lambda a, b: 0.002 * a * b),
    0x04: ("deg",  lambda a, b: abs(b - 127) * 0.01 * a),
    0x05: ("degC", lambda a, b: a * (b - 100) * 0.1),
    0x06: ("V",    lambda a, b: 0.001 * a * b),
    0x07: ("km/h", lambda a, b: 0.01 * a * b),
    0x08: ("",     lambda a, b: 0.1 * a * b),
    0x0F: ("ms",   lambda a, b: 0.01 * a * b),
    0x12: ("mbar", lambda a, b: 0.04 * a * b),
    0x14: ("%",    lambda a, b: a * (b - 128) / 128.0),
    0x15: ("V",    lambda a, b: 0.001 * a * b),
    0x16: ("ms",   lambda a, b: 0.001 * a * b),
    0x17: ("%",    lambda a, b: b / 256.0 * a),
    0x18: ("A",    lambda a, b: 0.001 * a * b),
    0x19: ("g/s",  lambda a, b: (b * 1.421) + (a / 182.0)),
    0x1A: ("degC", lambda a, b: b - a),
    0x21: ("%",    lambda a, b: 100.0 * b / a if a else 100.0 * b),
    0x22: ("kW",   lambda a, b: (b - 128) * 0.01 * a),
    0x23: ("l/h",  lambda a, b: 0.01 * a * b),
    0x31: ("mg/h", lambda a, b: (b * 40) * 0.025),
}

# formula 0x10 is a bit field: a = mask, b = bits. Shown as binary so a
# light-switch position appears as a single flipped bit.
BITFIELD = 0x10


def decode_block(resp: bytes):
    """Decode a 0x61 measuring-block response into a list of field dicts."""
    if len(resp) < 2 or resp[0] != 0x61:
        raise ValueError(f"not a measuring-block response: {resp.hex(' ')}")
    group = resp[1]
    body = resp[2:]
    fields = []
    for i in range(0, len(body) - 2, 3):
        f, a, b = body[i], body[i + 1], body[i + 2]
        field = {"group": group, "index": i // 3 + 1, "formula": f, "a": a, "b": b}
        if f == BITFIELD:
            field["value"] = f"{b:08b}"
            field["unit"] = f"bits (mask {a:08b})"
        elif f in FORMULAS:
            unit, fn = FORMULAS[f]
            field["value"] = round(fn(a, b), 3)
            field["unit"] = unit
        else:
            field["value"] = None
            field["unit"] = "?"
        fields.append(field)
    return group, fields


def short_field(fl):
    if fl["value"] is None:
        return f"F{fl['formula']:02X}:{fl['a']}/{fl['b']}"
    return f"{fl['value']}{fl['unit'] if fl['formula'] != BITFIELD else ''}"


def format_field(fl):
    raw = f"[F{fl['formula']:02X} a={fl['a']:3d} b={fl['b']:3d}]"
    val = "?" if fl["value"] is None else fl["value"]
    return f"{val} {fl['unit']} {raw}".strip()


# VAG addresses (as VCDS shows them) used as TP2.0 destinations.
# The Mk5 list varies with spec; `scan --all` sweeps 0x01..0x7F.
MODULES = {
    0x01: "Engine (MED9.1)",
    0x02: "Auto trans / DSG",
    0x03: "ABS / ESP",
    0x08: "Climate / HVAC",
    0x09: "Central electrics (BCM J519) - light switch lives here",
    0x10: "Park / steer assist",
    0x15: "Airbag",
    0x16: "Steering wheel electronics (J527)",
    0x17: "Instruments (cluster)",
    0x19: "CAN gateway (J533)",
    0x25: "Immobiliser",
    0x42: "Door, driver",
    0x44: "Steering assist (EPS)",
    0x46: "Comfort / convenience",
    0x52: "Door, passenger",
    0x55: "Headlight range / AFS",
    0x56: "Radio",
    0x76: "Park assist",
    0x77: "Telephone",
}


def parse_ident(resp: bytes):
    """Best-effort split of a 0x5A 0x9B ident response into printable text."""
    if len(resp) < 2 or resp[0] != 0x5A:
        return resp.hex(" ")
    text = "".join(chr(c) if 32 <= c < 127 else " " for c in resp[2:])
    return " ".join(text.split())
