# Grayhill 3K keypad: 250 kbps → 500 kbps

Tools that run on the **CAN2RPM board** (ESP32 DevKit V1 + SN65HVD230, CAN on GPIO16/17). They get a
Grayhill 3K CAN keypad onto a 500 kbps network. Nothing here changes the CAN2RPM firmware. To go back,
flash a CAN2RPM release from [`Releases/`](../../Releases), or build [`PlatformIO/`](../../PlatformIO).

## Research summary: can a 3K012-4RC3AG be set to 500k?

`3K012-4RC3AG` decodes as **3K Gen 1**, blank keys, **12 keys**, rubber, **C = J1939**, 4 rows
(Grayhill 3KG1 datasheet, ordering information). It has no `-G2-`, so it is a Gen 1 part.

| Keypad family | Bit-rate change in the field? | How |
|---|---|---|
| **3K Gen 1, J1939** (3Kxxx-xRC3xx), *your part* | **Not documented.** 3KUM1120-1 rev G §4.4: *"The bit rate is 250kbps per J1939/11."* The command set (E0h–E8h: address, key PGN/priority/period, NAME, ECUID, watchdog, diagnostics) has no bit-rate command. | None published. See below |
| 3K Gen 1, CANopen (3Kxxx-xRN3xx) | Yes, 1000k to 20k | CiA 305 LSS (3KUM1331-1 §9.3) |
| 3K Gen 2, J1939 (3Kxxx-**G2**-xRC3xx) | Yes, `DEVICE_BAUD` param 0x28 (2 = 500k) | Grayhill config protocol (3KUM1980-1 / 3JUM1965-1 §4, App. D) |
| 3K Gen 2, CANopen | Yes | LSS (3KUM2056-1 §14.5) |

The datasheet also lists "factory configured parameters", so Grayhill or a distributor may be able to
supply the same part number pre-configured for 500k. Ask Grayhill sales or support, quoting the part
number.

### Why not patch the keypad's own firmware?
Grayhill publish no bootloader, firmware image or update protocol for the 3K Gen 1. Patching it would
mean opening the sealed (IP67) housing and reading the microcontroller over its debug port. Read-out
protection is normally enabled on these parts. You would then reverse-engineer and rewrite the CAN
bit-timing setup. That voids the warranty, may destroy the seal, and is **not reliably reversible**:
if the original flash can't be read out, there is no backup to restore. So the "patch" here is done
on the CAN2RPM board instead:

1. **`keypad_tool`** finds the keypad and identifies its firmware. It checks *read-only* whether the
   keypad answers the Gen 2 configuration protocol. If it does, it changes `DEVICE_BAUD` to 500k and
   saves the original value first, so `revert` can put it back. Use this if your unit turns out to
   run newer firmware, or with a Gen 2 keypad.
2. **`keypad_bridge`** is a transparent J1939 gateway: 500k vehicle side ↔ 250k keypad side. It works
   with any 3K J1939 keypad, including Gen 1, and never touches the keypad. To revert, take the bridge
   out.

---

**Patching the keypad's own firmware (read / patch / write / recover):** see [FIRMWARE.md](FIRMWARE.md).

## 1. `keypad_tool`: identify, probe and (if supported) reconfigure

**Bench setup:** keypad + CAN2RPM board only. Keypad pin 1 = +12 V, 2 = GND, 3 = CAN_H, 4 = CAN_L.
Fit a 120 Ω terminator at each end of the bus (many SN65HVD230 modules already carry one).

```
cd Tools/GrayhillKeypad
pio run -e keypad_tool -t upload
pio device monitor            # 115200 baud
```

| Command | Effect | Sends frames? |
|---|---|---|
| `scan` | Finds the bus bit rate in listen-only mode, then the keypad source address (address claim, mfr 294) | Only one Request for address claim, after the rate is found |
| `info` | Software ID (PGN 65242) and ECU ID (PGN 64965) | Requests only |
| `probe` | Reads `DEVICE_BAUD` with the Gen 2 protocol. No answer = Gen 1 firmware | Read only |
| `baud 500` | Saves the original value to NVS, writes `DEVICE_BAUD=2`, reads it back, resets the keypad and confirms it is up at 500k | **Writes** (asks you to type `YES`) |
| `revert` | Finds the keypad (any rate) and restores the saved original (default 250k) | **Writes** (asks you to type `YES`) |
| `defaults` | Grayhill "restore factory defaults" (all parameters, 250k) | **Writes** (asks you to type `YES`) |
| `memprobe` | Read-only J1939-73 DM14 test: can flash be read over CAN? | Read requests only |
| `dump <start> <len>` | Read memory over DM14 as Intel HEX + CRC32 (hex args) | Read requests only |
| `monitor`, `status`, `rate`, `sa`, `forget` | Utilities | – |

Frames used (from the Grayhill Gen 2 J1939 manual, Appendix D; `{SA}` = keypad address, 80h by default):

```
18EEFFFD 00 00 C0 24 00 00 00 00   unlock: address claim from SA FD with Grayhill mfr code 294
18EF{SA}FD 28                      read DEVICE_BAUD (DLC 1). Reply: PropA from keypad, 28 vv
1CEF{SA}FD 28 02                   write DEVICE_BAUD = 2 (500k)      (03 = 250k, to revert)
18EF{SA}FD FE 01 00 00 00 00 00 00 reset
1CD9FFFD 00 0D 00 60 00 08 07 00   back to run mode
18EF{SA}FD FD                      restore factory defaults
```

On a Gen 1 keypad these frames are not part of its command set. Its command byte range is 01h–20h,
80h and E0h–E8h, so `probe` gets no reply and the tool prints the alternatives.

### Reverting
* **Tool path:** run `revert`. The original value is kept in the CAN2RPM board's NVS until a
  successful revert, or until you run `forget`. Even without the backup, `revert` returns the keypad to
  Grayhill's default of 250k, and `defaults` restores the full factory configuration.
* **CAN2RPM board:** flash the CAN2RPM release again.

## 2. `keypad_bridge`: 500k ↔ 250k gateway (works with 3K Gen 1)

The ESP32 has a single CAN controller, so the bridge adds an **MCP2515 SPI CAN module** for the
keypad side.

| MCP2515 module | ESP32 DevKit |
|---|---|
| VCC | 3V3 if the module allows, otherwise see the note below |
| GND | GND |
| CS | GPIO 5 |
| SCK / SI / SO | GPIO 18 / 23 / 19 |
| INT | not used (polled) |
| CAN H/L | keypad pins 3 / 4, with 120 Ω at both ends of this short segment |

The CAN2RPM board's own SN65HVD230 (GPIO16/17) connects to the 500k vehicle network.

> The common blue MCP2515/TJA1050 modules run from 5 V, so their SO (MISO) line is 5 V logic, and the
> ESP32 is not 5 V tolerant. Use a 3.3 V module, add a level shifter or divider on SO, or do the usual
> modification: MCP2515 at 3.3 V, TJA1050 at 5 V. Most of these modules have an **8 MHz** crystal,
> which is the default. For a 16 MHz module, build with `-DMCP_CLOCK=MCP_16MHZ`.

```
pio run -e keypad_bridge -t upload
```

What it forwards:
* **keypad → vehicle:** everything (key data PGN FF02h, address claims, ACK/NACK, BAM transfers).
* **vehicle → keypad:** only 29-bit PDU1 frames addressed to the keypad or to global (LED PGNs
  A600h/A700h, PropA config EF00h, requests, address claim / commanded address). This stops a busy
  500k bus from overrunning the 250k segment. To forward everything, build with
  `-DFORWARD_ALL_TO_KEYPAD=1`.
* The bridge learns the keypad address from the keypad's own traffic, and prints counters on USB
  serial every 5 s.

Each direction adds a few hundred microseconds of latency. That doesn't matter for keypad key or LED
traffic.

**Reverting:** take the bridge out and wire the keypad back onto a 250k network. The keypad was never
modified.

## References
* Grayhill 3K Series Keypad Programmers Manual, J1939, 3KUM1120-1 rev G
* Grayhill 3J Gen 2.0 J1939/CAN User Manual 3JUM1965-1 (same configuration protocol and parameter
  table as 3K Gen 2, 3KUM1980-1)
* Grayhill 3K CANopen manuals 3KUM1331-1 rev D (Gen 1) and 3KUM2056-1 (Gen 2)
* Grayhill Series 3KG1 datasheet, rev 2024/09
