# Grayhill 3K012-4RC3AG: firmware read, patch, write and recovery

Goal: change the keypad's CAN bit rate from 250 kbps to 500 kbps by patching its own firmware,
with a verified backup so the original can always be restored.

## What is and isn't publicly available (checked Dec 2026)

| Item | Status |
|---|---|
| Firmware download | **None for the 3K.** Grayhill's official file page ([grayhill.com/offhwyfiles](https://grayhill.com/offhwyfiles/)) hosts firmware and tools only for the MicroDisplay and 3D35. For the 3K it has manuals, EDS files and CAD only. The Gen 2 manual mentions a factory programming tool, "3KPR2021-2", which is not published. |
| Microcontroller / PCB | **Not published.** No datasheet, manual, teardown or regulatory filing names it (the keypad has no radio, so there are no FCC internal photos). It has to be read off the board. |
| CAN bootloader | Gen 2 keypads are reflashed over CAN with **J1939-73 DM14/DM15/DM16 + DM17** (3KUM1980-1 §5.5.6–5.5.9). The Gen 1 manual (3KUM1120-1) doesn't mention one. `keypad_tool` tests for it. |

So there are two ways to read the firmware. Try A first: it needs no disassembly.

---

## Route A: over CAN, no disassembly (try first)

Flash `keypad_tool` to the CAN2RPM board, connect only the keypad (bench, 120 Ω terminated),
open the serial monitor and log everything to a file:

```
pio run -e keypad_tool -t upload
pio device monitor | tee keypad_session.log
```

```
scan        # bit rate + address (listen-only first)
info        # Software ID: 2 fields = bootloader + application (Gen 2 convention)
memprobe    # read-only DM14 read requests at several addresses, from SA F9 and SA FD
```

| `memprobe` result | Meaning | Next |
|---|---|---|
| bytes printed | Memory can be read over CAN | `dump 0 10000` (hex args; widen as needed). The log holds Intel HEX plus a CRC32. Run it **twice** and compare the CRCs. |
| `security (seed/key) required` | A bootloader exists but is locked | Note the seed. The key algorithm isn't public: go to Route B. |
| `refused` / `no response` | No CAN memory access in this firmware | Route B |

Only DM14 command 1 (read) and 4 (operation completed) are ever sent. The tool has no
erase or write over CAN until the memory map is known from a verified dump.

---

## Route B: through the microcontroller's debug port

### B1. Open the unit and identify the chip
The 3K is an IP67 sealed module. Before you start:
* Photograph every side of the unit and the label first.
* Look for screws under the label or rubber feet before prying. If the back is ultrasonically welded
  or potted, opening it means re-sealing it afterwards (RTV / conformal coat), and the IP rating and
  warranty are gone.
* Photograph both sides of the PCB with the chip markings readable. Note:
  * the MCU part number and date code
  * the CAN transceiver (TJA10xx / MCP2551 / SN65HVD…)
  * the crystal or resonator frequency (needed to work out the bit timing)
  * any unpopulated 5- or 6-pin header or row of test pads (programming port)

**Send those photos and the next steps can be made specific.** Until the chip is known,
these are the most likely families for a 2009-era automotive keypad with on-chip CAN. This is a
guess, not something Grayhill state:

| MCU family (CAN peripheral) | Debug port | Programmer | Read protection |
|---|---|---|---|
| Microchip PIC18F…8x / K80 (ECAN) | ICSP: MCLR/VPP, VDD, GND, PGD, PGC | PICkit 4/5, MPLAB IPE | Config bits CP0..n / CPD. If set, reads return 0000: dump impossible, bulk erase only |
| NXP/Freescale S08DZ / S12 (MSCAN) | BDM: single BKGD pin + RESET | USBDM, P&E Multilink | "Secured": only mass erase possible |
| ST STM32F0/F1/F3 (bxCAN) | SWD: SWDIO, SWCLK, NRST | ST-Link + STM32CubeProgrammer or OpenOCD | RDP level 1 blocks reads, regression wipes flash. **Never set RDP level 2 (permanent)** |
| Renesas / TI / Infineon etc. | per datasheet | per datasheet | per datasheet |

### B2. Read: the backup that makes everything reversible
1. Power the keypad from its own 12 V supply. Connect the programmer with **only** the debug
   pins + GND. Set the programmer to *sense* VDD, not supply it.
2. Read **everything**: program flash, data EEPROM, configuration/option bytes, user ID and device
   ID. The bit rate may be set in code or held in EEPROM, so the EEPROM matters as much as the flash.
3. Read twice and compare SHA-256. Keep 3 copies (this PC, cloud, USB stick), plus a screenshot of
   the config/option bytes.
4. If the dump is all `00`/`FF`, the chip is read-protected. **Stop here.** Erasing it would
   destroy the only copy of the firmware, and there is no public image to restore. The bridge
   firmware (`keypad_bridge`) is the reversible option in that case.

### B3. Patch
```
python3 -I scripts/can_timing_patch.py scan  keypad_full.hex --family pic18     # or stm32
python3 -I scripts/can_timing_patch.py patch keypad_full.hex --family pic18 --at 0x.... -o keypad_500k.hex
```
* `scan` lists where the CAN bit-timing register is loaded and which oscillator frequency gives
  250k. Choose the candidate that matches the crystal on the board.
* `patch` halves the CAN prescaler (BRGCON1.BRP on PIC18 ECAN, CAN_BTR.BRP on bxCAN). When the
  prescaler is odd it halves the time quanta instead. The sample point stays the same and only 1–2
  bytes change.
* It writes an `.undo.json` holding the original bytes and hashes. `revert` rebuilds an image
  verified byte-identical to the original.
* **Checksums:** if the firmware checks itself (a CRC over flash, often near the end of the image or
  after the vector table), a 1-byte change will make it refuse to boot or report a fault. After
  patching, if the keypad stays dark or loops at boot, re-flash the original (B5), then find the
  checksum routine and update the stored value.
* If the bit rate turns out to be held in EEPROM rather than code, patch the EEPROM image instead.
  Use `--raw ADDR=BYTE`, so it is still recorded in the undo file.

### B4. Write
* Program the patched image with the same tool. Leave the configuration bits exactly as read and
  **do not enable code protection**, so the chip stays readable and re-flashable.
* Verify after programming, power-cycle, then run `scan`: the keypad should appear at 500 kbps.

### B5. Recovery (keep this tested before you rely on it)
| Situation | Recovery |
|---|---|
| Patched firmware misbehaves | Re-flash the original dump (flash + EEPROM + config) via the debug port. Check that its hash matches the backup. |
| You only have the patched image | `can_timing_patch.py revert patched.hex --undo patched.hex.undo.json`. It refuses to say "identical" unless the hash matches the original. |
| Keypad bricked mid-programming | The debug port works without the application running, so re-flash the original dump. This is why the backup must include the config bits. |
| Can't read the chip (protected) | Don't erase it. Use `keypad_bridge` (500k↔250k gateway) and leave the keypad untouched. |

Rules that keep it recoverable: never change config bits that disable the debug port (for example
PIC `DEBUG`/`LVP`, or the STM32 RDP level), never write without a verified full backup, and never
erase a chip you couldn't read.
