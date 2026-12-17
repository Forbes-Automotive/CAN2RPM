# mk5_diag: OBD-port test bench for the Mk5 Golf (PQ35 / MED9.1)

Read-only Python tools for the first OBD-port sessions on the Mk5 Golf
(Edition 30, 2.0 TFSI, Bosch MED9.1). They are for measuring:

1. **what reaches the OBD port** without asking (`sniff`),
2. **which modules answer** and their part numbers (`scan`),
3. **how fast the ECU will give us RPM**: OBD-II PIDs vs VW TP2.0 measuring groups vs an
   ME7Logger-style dynamic identifier (`bench`, `dyn`),
4. **where the light-switch position lives** (`diff`), to support the gauge's light-switch settings later.

Every command is a diagnostic **read**. There is no coding, adaptation, output test or flashing.

## Why polling, not listening

On the Mk4 (ME7), CAN2RPM listens for `0x280` Motor_1 on the drivetrain CAN.
On the Mk5, OBD pins 6/14 are the gateway's (J533) diagnostic CAN, and the gateway
normally does **not** pass drivetrain broadcasts through to it. So on the OBD port we expect
silence until we ask. `sniff` confirms this on the car. If `0x280` *does* show up, CAN2RPM's
existing ME7 mode works on that connection as it is.

Wired directly to the drivetrain CAN (behind the gateway), MED9.1 still sends `0x280` with the
same RPM layout (bytes 2-3, 0.25 rpm/bit), so the current firmware should work there without changes.

Ways to request RPM through the OBD port, and what `bench` compares:

| Route | Request | Notes |
|---|---|---|
| OBD-II mode 01 | `7E0: 02 01 0C` → `7E8` | Simplest, standard, single frame each way. Best candidate for CAN2RPM firmware polling. |
| TP2.0 + KWP2000 measuring group | `21 <group>` on a TP2.0 channel | What VCDS uses. Several values per request. |
| TP2.0 + KWP 0x2C dynamic ID | define by RAM address, then `21 F0` | The ME7Logger technique. Needs RAM addresses for the ECU's software version. Whether MED9.1 allows it in session 0x89 is what `dyn` tests. |

On TP2.0, the equivalent of ME7Logger's faster K-line baud rate is the channel timing:
**T3** (minimum gap between frames) and **block size**. `bench` repeats the group test at several
requested T3 values and records what the module actually grants (`module_params` in the JSON).

## Hardware

Any adapter python-can supports, on OBD pins 6 (CAN-H), 14 (CAN-L), 4/5 (GND), at 500 kbit/s:

| Adapter | `-i` | `-c` |
|---|---|---|
| CANable / candleLight (slcan firmware) | `slcan` | `COM5` / `/dev/ttyACM0` |
| CANable / candleLight (gs_usb firmware) | `gs_usb` | `0` |
| PEAK PCAN-USB | `pcan` | `PCAN_USBBUS1` |
| Kvaser | `kvaser` | `0` |
| Linux SocketCAN | `socketcan` | `can0` |

An ELM327 will **not** do this: it can't keep up with raw TP2.0 framing.
Disconnect any other tester (VCDS, OBDeleven) first. Use one tester at a time.

```bash
pip install -r requirements.txt
```

## Suggested first session (ignition on, then engine running)

```bash
T="python mk5diag.py -i pcan -c PCAN_USBBUS1"      # adjust for your adapter

$T sniff --seconds 10                 # 1. does anything (0x280?) reach the OBD port unasked?
$T scan                               # 2. who answers? (add --all to sweep 0x01-0x7F)
$T dump -m 01 --groups 1-40           # 3. engine groups; find the RPM group (formula F01)
$T bench --seconds 5 -g 1             # 4. data-rate shoot-out. Engine idling, then held ~3000 rpm
$T obd -p 0x0C --seconds 20 --csv     # 5. RPM-only poll, as CAN2RPM firmware would do it
$T group -m 01 -g 1 --seconds 20 --csv
$T diff -m 09 -m 17 --groups 1-64 --positions off,side,dipped,auto   # 6. light switch
```

Everything is saved under `logs/` with a timestamp: scan JSON, bench JSON, CSV logs and the
light-switch diff report. Send those back and they are enough to write the firmware side.

### Light-switch finder (`diff`)

For each position you name, it asks you to move the switch, then reads every responding
measuring group in each chosen module several times. It reports fields that:

* **change between positions and stay steady within a position**: these are the switch, or
  lamps driven by it (bit fields are shown as binary, so one flipped bit stands out), and
* **change but are noisy**: battery voltage, sensors and similar, which you can ignore.

Group numbers and module addresses for the switch are not assumed. `diff` finds them. Try
`09` (central electrics / J519) first, then `17` (cluster) and `46` (comfort). Add positions
such as `fog,rear-fog,dash-dim-min,dash-dim-max` if you need those too.

### Experimental: `dyn`

```bash
$T dyn -m 01 --addr 0xXXXXXX:2 --addr 0xYYYYYY:1 --seconds 5   # addresses from your ECU definition
```

Defines local identifier 0xF0 from RAM addresses with KWP `2C` and reads it back with `21 F0`
in a loop. It changes no calibration. A negative response (e.g. `0x11 serviceNotSupported`,
`0x33 securityAccessDenied`) is reported as it is and not worked around. Address width (3 or 4 bytes) and the
session (`--session 0x89` default) are options because what MED9.1 accepts is exactly what's being tested.

## Testing without the car

`sim.py` is a made-up Mk5 (TP2.0 modules 01/09/17, OBD responder, a fake light switch).
Its values are **not** real Mk5 data.

```bash
python test_offline.py                         # automated self-test of every command

python sim.py --latency-ms 8 --broadcast       # terminal 1: simulated car (type off/side/dipped/auto)
python mk5diag.py -i udp_multicast -c 239.0.0.1 bench     # terminal 2
```

## Files

| File | What |
|---|---|
| `mk5diag.py` | the CLI |
| `tp20.py` | VW TP2.0 transport + KWP2000 request/response |
| `obd.py` | OBD-II mode 01 over ISO 15765-4 (with multi-frame) |
| `kwp.py` | measuring-block formulas (community table; raw F/a/b is always kept) and module list |
| `sim.py` | simulated car |
| `test_offline.py` | self-test against the simulator |

## Assumptions to confirm on the car

* TP2.0 destination = VCDS address (01, 09, 17, ...). If `scan` finds less than expected, run `scan --all`.
* KWP session `0x89` for measuring blocks (what VCDS uses).
* The measuring-block formula table is the community-documented one. Units for unusual formulas
  show as `?` with the raw values, and nothing is guessed.
