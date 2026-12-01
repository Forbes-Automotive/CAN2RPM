# Can2RPM: Installation & Assembly Manual

The Can2RPM brings an MK1 / MK2-style tachometer back to life on an engine with no ignition coil to drive it. It reads the engine RPM from the car's CAN bus (Bosch ME7.x as standard, or an aftermarket ECU) and makes the high-voltage, coil-type pulse those tachos expect. This manual takes you from the box to a working tacho: the plugs and pins, wiring into the car, and setting it up over WiFi.

It covers the **rev3 board** (ESP32-C3 SuperMini) with firmware **1.08**.

<!-- github-only -->
> [!TIP]
> A print-ready copy of this manual is in this folder: **[Can2RPM-Installation-Manual.pdf](Can2RPM-Installation-Manual.pdf)**. The full product README is [here](../README.md).
<!-- /github-only -->

## Contents

<!-- toc -->
- [Before You Start](#before-you-start)
  - [What's in the Box](#whats-in-the-box)
  - [Tools You'll Need](#tools-youll-need)
  - [The Order of Work](#the-order-of-work)
- [How It Works](#how-it-works)
- [Plugs & Pins](#plugs--pins)
  - [Power / RPM Plug (3-pin)](#power--rpm-plug-3-pin)
  - [CAN Plug (2-pin)](#can-plug-2-pin)
  - [CAN Termination (R_TERM)](#can-termination-rterm)
  - [Leads and Plugs](#leads-and-plugs)
- [Wiring It In](#wiring-it-in)
  - [Good Practice](#good-practice)
  - [Connections](#connections)
  - [CAN Bus (VW / Audi)](#can-bus-vw--audi)
  - [The Tacho](#the-tacho)
- [First Power-Up & Setup](#first-power-up--setup)
  - [Connect to the Can2RPM](#connect-to-the-can2rpm)
  - [Setup, Card by Card](#setup-card-by-card)
- [Calibration](#calibration)
- [Final Checks](#final-checks)
- [Firmware Updates](#firmware-updates)
- [Troubleshooting](#troubleshooting)
- [Specifications](#specifications)
- [Support](#support)
- [Disclaimer](#disclaimer)
<!-- /toc -->

## Before You Start

### What's in the Box

| Part | Notes |
|---|---|
| Can2RPM module | The rev3 board in its printed housing, with USB-C, BOOT and RESET reachable through the lid |
| Leads | A 3-pin JST XH lead (+12 V, ground, coil RPM out) and a 2-pin JST XH lead (CAN Low, CAN High) |

### Tools You'll Need

- Wire strippers, solder or good crimp splices, heat-shrink, cable ties
- A multimeter (to find ignition 12 V and the CAN wires)
- A phone or laptop with WiFi, for setup

### The Order of Work

1. Find the CAN pair, an ignition 12 V feed, a ground and the tacho's signal wire.
2. Wire the two leads in and plug them into the module.
3. Power up and set it up over WiFi: ECU type, RPM scale, needle sweep.
4. Check the tacho with the RPM Output Test, then with the engine running.

## How It Works

- **In:** the powertrain CAN bus at 500 kbit/s. The engine RPM comes from the Bosch ME7.x frame (`0x280`) as standard, or from any CAN ID you set for an aftermarket ECU.
- **Out:** a coil-type RPM pulse on the 3-pin plug, scaled so the tacho reads the engine's RPM.
- **Setup:** a web page on the module's own WiFi. No laptop or cable needed.

## Plugs & Pins

The module has two plug-in connectors, both **JST XH (2.5 mm pitch)**: a 3-pin **power / RPM** plug and a 2-pin **CAN** plug, plus a 2-pin **R_TERM** jumper for CAN termination.

### Power / RPM Plug (3-pin)

<p align="center"><img src="../Images/manual/plug-power.svg" width="400" alt="Power / RPM plug, 3-pin JST XH: 1 +12 V ignition, 2 ground, 3 coil RPM out"></p>

| Pin | Board label | Signal | Connect to |
|---|---|---|---|
| 1 | PWR | +12 V | **Ignition-switched** 12 V, fused |
| 2 | GND | Ground | Chassis ground or the cluster ground |
| 3 | COIL | Coil RPM out | The tacho's signal wire (see [The tacho](#the-tacho)) |

> [!WARNING]
> Pin 3 makes a high-voltage pulse, like an ignition coil. Insulate it well, don't touch it with the ignition on, and never connect it to anything but a coil-type tacho.

### CAN Plug (2-pin)

<p align="center"><img src="../Images/manual/plug-can.svg" width="400" alt="CAN plug, 2-pin JST XH: 1 CAN Low, 2 CAN High"></p>

| Pin | Board label | Signal | Connect to |
|---|---|---|---|
| 1 | CANL | CAN Low | Powertrain CAN Low |
| 2 | CANH | CAN High | Powertrain CAN High |

### CAN Termination (R_TERM)

The **R_TERM** jumper switches the 120 Ω CAN termination on the board:

| Jumper | Use when |
|---|---|
| **Fitted** | The Can2RPM is the only other device on its CAN wires (on the bench, or a short private bus to the ECU) |
| **Removed** | You're joining the car's own CAN bus, which is already terminated |

### Leads and Plugs

<!-- shared:xh-leads -->
The module's leads plug into the board through small **JST XH (2.5 mm)** connectors. They're polarised, so they only fit one way round: line up the ribs on the plug with the slot in the header and push it fully home.

- **Wire colours on supplied leads can vary between batches.** Always go by the pin number and the board's silkscreen, not by colour alone.
- **Need a longer lead?** Extend it in the middle of the wire: solder and heat-shrink each joint, staggering the joints so they don't sit side by side. Don't cut at the plug.
- **Unplugging:** grip the plug body, not the wires, and ease it out straight.
<!-- /shared:xh-leads -->

## Wiring It In

### Good Practice

<!-- shared:wiring-practice -->
- **Disconnect the battery** before you cut into or splice any wiring, and reconnect it last.
- **Fuse the feed.** Take power through a fuse (a 2 A fuse is plenty) as close as possible to where you tap into the supply.
- **Use the right supply.** The Can2RPM wants **ignition-switched 12 V** (term 15, live only with the ignition on), e.g. the cluster's own ignition feed.
- **Good grounds.** Use a clean, bare-metal chassis point or the car's own ground at the cluster / ECU. A poor ground is the most common cause of odd readings.
- **Splice properly.** Solder and heat-shrink, or use good-quality crimp splices. Avoid scotch-locks / T-taps: they work loose.
- **Route it safely.** Keep the loom away from ignition HT leads, coils, hot or moving parts, and tie it to existing looms. Use grommets wherever it passes through metal.
- **CAN wires.** Where there are CAN High / CAN Low wires, keep them twisted together as a pair all the way.
<!-- /shared:wiring-practice -->

### Connections

1. **Ground** (power plug pin 2) to a good chassis ground or the cluster ground.
2. **+12 V** (power plug pin 1) to an ignition-switched, fused 12 V feed.
3. **CAN High and CAN Low** (CAN plug pins 2 and 1) to the powertrain CAN bus, as a twisted pair (below).
4. **Coil RPM out** (power plug pin 3) to the tacho's signal wire (below).
5. Set the **R_TERM** jumper for your bus.
6. Plug both leads into the module, then tidy and secure the loom, keeping the module somewhere dry and away from heat.

### CAN Bus (VW / Audi)

The Can2RPM listens to the **powertrain CAN** at 500 kbit/s, the bus the engine ECU talks on. The easiest place to reach it is at the ECU.

- On VW / Audi looms the CAN pair is usually **orange/black (CAN High)** and **orange/brown (CAN Low)**. Check with a meter: with the ignition on, each sits around 2.5 V to ground, CAN High slightly above and CAN Low slightly below.
- Splice in, don't cut: the Can2RPM joins the existing bus. Keep the two wires twisted together all the way to the plug.
- **Termination:** a car's own CAN bus is already terminated, so remove **R_TERM**. Only fit it when the Can2RPM and the ECU are the only two devices on a bus.

### The Tacho

MK1 / MK2-style tachos count the pulses from the ignition coil. The Can2RPM makes the same kind of pulse, so it takes the coil's place on the tacho's signal wire:

1. Find the tacho's signal wire: on a coil-ignition car this is the wire from the cluster that went to the ignition coil's negative terminal (terminal 1).
2. Disconnect it from the coil (or from wherever it now ends), insulate the old end, and connect it to **power plug pin 3**.
3. The tacho still needs its own 12 V and ground from the cluster, as before.

## First Power-Up & Setup

### Connect to the Can2RPM

1. Turn the ignition on. If **Needle Sweep** is on, the tacho sweeps up and back.
2. On your phone, join the WiFi network **CAN2RPM** (open, no password).
3. Open **192.168.1.1** (or **can2rpm.local**) in the browser.
4. Four tabs run along the top: **Dashboard**, **Configuration**, **Advanced** and **OTA**.

Settings are saved automatically. WiFi stays on while anything is connected; a minute after the last device disconnects the radio turns off to save power. Turn the ignition off and on again to get it back.

### Setup, Card by Card

| Tab → Card | What to do |
|---|---|
| **Advanced → ECU Source** | **Bosch ME7.x** for a VAG ME7 ECU, or **Aftermarket ECU** |
| **Advanced → Aftermarket ECU Specifics** | Shown for **Aftermarket ECU** only: the **CAN ID** (hex), the **Low Byte** and **High Byte** that carry RPM, and the **Multiplier** and **Addition** that turn the raw value into RPM. Your ECU's CAN documentation gives these |
| **Configuration → Cluster RPM Limit** | The engine RPM that gives the full output frequency (default 7000) |
| **Configuration → Output Frequency Scaling** | The output frequency at that RPM (default 230 Hz). Set it in [Calibration](#calibration) |
| **Configuration → Needle Sweep** | Tick **Enable Needle Sweep on Startup** if you want it; **Sweep Speed** sets how quickly it goes, **Test Needle Sweep** runs one |
| **Dashboard** | **Live Data** shows the engine RPM and the output frequency; **System Status** shows the CAN bus and Test Mode |

<p align="center">
  <img src="../Images/ui-advanced.png" alt="Advanced: ECU source, RPM output test and live diagnostics" width="160">
  <img src="../Images/ui-aftermarket.png" alt="Advanced: Aftermarket ECU selected, with CAN ID, byte positions, multiplier and addition" width="160">
  <img src="../Images/ui-configuration.png" alt="Configuration: needle sweep, cluster RPM limit and output frequency scaling" width="160">
</p>

**Status pills:** green means the CAN bus is healthy and the readings are live. Red means no CAN, or the RPM isn't valid yet. Orange means **Test Mode** is on and the readings are test values, not the engine.

<!-- pagebreak -->

## Calibration

The output is scaled in a straight line: **Cluster RPM Limit** RPM gives **Max Output** Hz, and everything in between in proportion. The defaults (7000 RPM, 230 Hz) are the starting point.

1. In **Advanced → RPM Output Test**, tick **Enable Fixed RPM Test**.
2. Set **Test RPM** to a round number in the middle of the dial (e.g. 3000).
3. If the tacho reads high, lower **Max Output** (Configuration → Output Frequency Scaling); if it reads low, raise it. Repeat until it matches.
4. Check a few other RPMs, then untick **Enable Fixed RPM Test**.
5. Start the engine and compare the tacho with the **Engine RPM** on the Dashboard.

<p align="center">
  <img src="../Images/ui-dashboard.png" alt="Dashboard: engine RPM and output frequency" width="180">
  <img src="../Images/ui-system-status.png" alt="Dashboard: CAN bus and test mode status pills" width="180">
</p>

> [!WARNING]
> Always untick **Enable Fixed RPM Test** when you've finished. While it's on, the tacho shows the test value, not the engine, and the Test Mode pill is orange.

## Final Checks

- [ ] +12 V only with the ignition on; ground good; fuse in
- [ ] **CAN Bus** pill green with the ignition on
- [ ] **R_TERM** jumper set for your bus (removed on a car's own bus)
- [ ] Tacho matches the RPM Output Test at low, middle and high RPM
- [ ] **Enable Fixed RPM Test** off
- [ ] Engine running: tacho matches the Dashboard's engine RPM
- [ ] Coil RPM wire insulated and routed away from anything hot or moving

## Firmware Updates

Updates are done over WiFi from the **OTA** tab, with the car stopped:

- **Update from GitHub:** join the Can2RPM to your home WiFi in the **Home WiFi (Bridge Mode)** card, put your phone on the same network, open the address the card shows (`can2rpm.local` works there too), and press **Check for updates**.
- **Update from Files:** download `littlefs.bin` and `firmware.bin` from the newest `Releases/V…-C3` folder on GitHub and upload them, **Filesystem** first, then **Firmware**.

Your settings are kept through updates. USB is only needed for a first install, using the [Forbes Automotive Firmware Updater](https://forbes-automotive.com/pages/module-software-updater). Flash over the SuperMini's USB-C port: no driver or button presses needed. If a firmware ever leaves USB dead, hold **BOOT**, tap **RESET**, then flash.

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| No WiFi network | WiFi has turned itself off after a minute idle | Turn the ignition off and on, then join within a minute |
| **CAN Bus** pill red | CAN High / Low swapped, not connected, or the wrong bus | Check the CAN plug against the car's wiring; make sure it's the powertrain CAN |
| CAN errors with other modules on the bus | Termination fitted on a bus that already has it | Remove the **R_TERM** jumper |
| CAN healthy but RPM reads 0 | Wrong ECU source, or aftermarket bytes / ID wrong | Check **ECU Source**; for an aftermarket ECU check the CAN ID, bytes and multiplier |
| Tacho reads high or low | Output scaling | Adjust **Max Output** with the RPM Output Test ([Calibration](#calibration)) |
| Tacho doesn't move at all | Coil RPM not connected, or the tacho has no power | Check pin 3 to the tacho's signal wire, and the tacho's own 12 V and ground |
| Tacho shows a fixed reading | **Enable Fixed RPM Test** left on | Untick it |
| Tacho jitters | Poor ground, or the coil RPM wire running next to HT leads | Check grounds; re-route the wire |

## Specifications

| Item | Value |
|---|---|
| Supply | 12 V nominal, ignition switched |
| CAN | 500 kbit/s; Bosch ME7.x (`0x280`) or an aftermarket CAN ID with byte mapping and scaling |
| Output | Coil-type RPM pulse for MK1 / MK2-style tachos; scale set by RPM limit and max output (1 to 500 Hz) |
| CAN termination | 120 Ω, R_TERM jumper |
| Controller | ESP32-C3 SuperMini, TCAN1044 CAN, USB-C |
| Connectors | JST XH 2.5 mm: 3-pin power / RPM, 2-pin CAN |
| Setup | WiFi access point **CAN2RPM**, 192.168.1.1 / can2rpm.local |
| Power saving | WiFi off and CPU slowed 1 minute after the last client disconnects |

## Support

<!-- shared:support -->
- **Firmware updates:** over WiFi from the module's **OTA** tab, or by USB from the [Forbes Automotive Firmware Updater](https://forbes-automotive.com/pages/module-software-updater) (Chrome or Edge on a computer).
- **Source code, releases and issues:** [Forbes-Automotive/can2rpm on GitHub](https://github.com/Forbes-Automotive/can2rpm)
- **Shop and contact:** [forbes-automotive.com](https://forbes-automotive.com)

When asking for help, include the firmware version (shown in the web interface header), your car, and a photo of the wiring at the module.
<!-- /shared:support -->

## Disclaimer

<!-- shared:disclaimer -->
Forbes Automotive is not responsible for any damage or loss to your vehicle or its contents during or after fitting the Can2RPM. By using the product you confirm that you have read and understood this disclaimer and release Forbes Automotive from liability for any such damage or loss.

**RPM readings.** The tacho shows the engine speed the ECU sends on CAN, converted through your settings. Treat it as approximate and don't rely on it to protect the engine. Forbes Automotive accepts no responsibility for incorrect RPM readings or any RPM related incident.

**Limitation of liability.** In no event shall Forbes Automotive be liable for any direct, indirect, incidental, consequential, special or punitive damages arising out of or in connection with the installation or use of the Can2RPM, whether in contract, tort, strict liability or any other legal theory.

**Off-road use.** This product is intended for off-road and motorsport use only. It is your responsibility to check that your vehicle remains legal and roadworthy where you drive it.

**Warranty.** Forbes Automotive makes no warranties, express or implied, about the product, including any warranties of merchantability or fitness for a particular purpose. Your statutory rights are not affected.

**Open source.** The firmware and web interface are open source. If you change them, you take responsibility for what your changed version does.
<!-- /shared:disclaimer -->
