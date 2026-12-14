# bmcu-klipper-libre

A Klipper integration layer for the BMCU 370C, exposing a standard UART interface in place of BambuBus.

<img src="docs/images/bmcu-installed-enclosure.jpg" alt="BMCU 370C mounted on a printer enclosure panel, four bowden tubes routed up into the chamber, powered and connected over USB-C" width="420">

*A BMCU 370C running this firmware — mounted on the printer enclosure panel, driven over USB-C, with all four channels feeding into the chamber. One channel is loaded (green LED); the other three are empty (red).*

---

## What this is

The BMCU 370C is a 4-channel motorised filament feeder with per-channel AS5600 Hall sensor feedback, dual microswitches, and a capable CH32V203 MCU. It is sold as a Bambu AMS alternative but the hardware is well-suited to non-Bambu use cases.

This project replaces the BambuBus communication layer with a standard 8N1 UART interface exposed over the onboard Type-C USB port, and provides a Klipper extra to drive it. The CH32 motion control loop, PID tuning, and per-channel logic run unchanged — only the communication layer is replaced.

The target use case is a Voron V2.4 [StealthChanger](https://github.com/DraftShift/StealthChanger) where each BMCU channel acts as a secondary feeder assist behind a primary extruder (Orbiter v2 + Galileo 2) on a ~500mm bowden run. This is not a multi-material/colour switching project — each channel simply feeds or doesn't, triggered by toolhead pick/drop events in Klipper.

Buffer mode drives this through [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger), so it works with any toolchanger built on that module — StealthChanger and Tapchanger alike.

---

## Why

The stock BMCU firmware and the existing community reimplementations all use BambuBus:

```
Baud:        1,250,000
Word length: 9-bit
Parity:      even
Interface:   RS485
```

Standard Linux UART (Raspberry Pi, CB1, BTT Pi) does not support 9-bit word length. This makes native Klipper integration impossible without additional hardware. This project solves that by replacing the communication layer in firmware with standard 8N1 UART, routed through the onboard CH340 USB-to-TTL chip present on Type-C mainboard variants.

No ESP32. No RS485 adapter. Just a USB-C cable between the BMCU and your Klipper host.

---

## Status

- [x] Hardware confirmed working (BLV Kit B, Type-C mainboard)
- [x] Standard UART firmware (`firmware/` — 8N1 over CH340 USB-C)
- [x] Klipper extra (`klippy/extras/bmcu_feeder.py`)
- [x] Generic config (`config/bmcu_generic.cfg`)
- [x] Buffer mode config for klipper-toolchanger printers (`config/bmcu_buffer_toolchanger.cfg`)
- [x] Documentation (`docs/`)

---

## Quick start

0. **Clone with submodules** — `git submodule update --init --recursive`
1. **Flash firmware** — see [docs/flashing.md](docs/flashing.md)
2. **Install Klipper extra** — see [docs/klipper-install.md](docs/klipper-install.md)
3. **Configure** — see [docs/configuration.md](docs/configuration.md)

For toolchanger buffer mode — StealthChanger, Tapchanger, or any setup built on [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger) — also include `config/bmcu_buffer_toolchanger.cfg`. See [docs/configuration.md](docs/configuration.md#buffer-mode-toolchanger).

> **Renamed:** this file was `config/bmcu_buffer_tapchanger.cfg` until 2026-08-23. If your `printer.cfg` has an `[include]` pointing at the old name, update it.

---

## Hardware requirements

- BMCU 370C with **Type-C mainboard** (onboard CH340) — required for USB-C direct connection
- Sub-board V2 (Hall sensor version) — this is the 370C, not the 370X photoelectric version
- USB-C cable to Klipper host
- No RS485 adapter, no ESP32 bridge

The BLV Kit B fully assembled unit with Type-C mainboard has been confirmed working. The Trianglelab Kit A with Type-C mainboard is also compatible.

---

## Architecture

```
Klipper (RPi / BTT Pi)
    |
    | USB-C  (115200 8N1)
    |
CH340 (onboard BMCU mainboard)
    |
CH32V203  (modified community firmware)
    |
4x independent channels:
    ├── 370 DC motor
    ├── AS5600 Hall sensor  (actual mm of filament fed)
    ├── Dual microswitches  (filament presence detection)
    └── PID loop            (runs autonomously per channel)
```

---

## Klipper interface

The Klipper extra exposes the following gcode commands:

| Command | Description |
|---|---|
| `BMCU_RUN CHANNEL=0` | Start feed assist on channel 0–3 (follows the buffer) |
| `BMCU_STOP CHANNEL=0` | Stop feed assist or raw drive on channel 0–3 |
| `BMCU_RAW CHANNEL=0 SPEED=50 DIR=FEED` | Drive channel 0–3 at a fixed speed until `BMCU_STOP` (`DIR=FEED` or `RETRACT`; `FORCE=1` drives even with the encoder offline) |
| `BMCU_TUNE MIN=700 MAX=1000` | Show or set feed-assist power, jam-latch delay and overpush fill level (see [configuration](docs/configuration.md)) |
| `BMCU_SAVE_CALIBRATION` | Keep the buffer calibration in the config (then `SAVE_CONFIG`), so it is restored after a flash wipes it |
| `BMCU_STATUS` | Report per-channel filament presence and motion state |
| `SET_BMCU_SENSOR CHANNEL=0 ENABLE=0` | Disable/enable runout detection for channel 0–3 |

Runout detection on any active channel triggers a configurable Klipper pause macro.

<img src="docs/images/bmcu-status-console.png" alt="Mainsail console showing BMCU_STATUS output: a per-channel table of filament presence, motor state, speed, direction, feed distance in mm, and magnet sensor health" width="420">

*`BMCU_STATUS` in the Mainsail console (older screenshot: the speed and direction columns have since been replaced by a buffer column). Per channel: filament presence, motor state, encoder feed distance, magnet sensor health and buffer position.*

### Jam and blockage detection

The extra pauses the print when the BMCU encoder stops moving while extrusion is still being commanded — an activity (liveness) check, not a magnitude comparison — see [docs/configuration.md](docs/configuration.md) for the tuning knobs. A setup where the toolhead extruder pulls the filament (the BMCU acting as a passive encoder) needs `require_motor_running: False`, or the check never runs at all. A failed magnet sensor reports as a distinct encoder fault rather than a jam, so a dead sensor is never mistaken for filament jamming.

---

## Firmware

The BMCU firmware itself is the work of [jarczakpawel](https://github.com/jarczakpawel) in [BMCU-C-PJARCZAK](https://github.com/jarczakpawel/BMCU-C-PJARCZAK). **It is not copied into this repository** — it is referenced as a pinned git submodule and assembled at build time.

```
firmware/
    upstream/   submodule -> jarczakpawel/BMCU-C-PJARCZAK @ V10.5
    patches/    our changes to upstream files (74 lines)
    src/        our own sources (uart_protocol.cpp / .h)
    build.sh    assembles upstream + patches + our sources, then builds
```

Our contribution is `uart_protocol.cpp` (a standard 8N1 ASCII protocol on USART1) plus a 74-line patch adding its call sites and the `bmcu_libre` build environment. See [firmware/README.md](firmware/README.md).

---

## Related projects

| Project | Description |
|---|---|
| [jarczakpawel/BMCU-C-PJARCZAK](https://github.com/jarczakpawel/BMCU-C-PJARCZAK) | Open source BMCU-C community firmware — base for this project |
| [MillionthOdin16/BMCU370t](https://github.com/MillionthOdin16/BMCU370t) | Alternative community firmware |
| [druckgott/bambulab_ams_diy_esp32](https://github.com/druckgott/bambulab_ams_diy_esp32) | ESP32 BMCU port — confirms BambuBus protocol is fully reversible |
| [ArmoredTurtle/AFC-Klipper-Add-On](https://github.com/ArmoredTurtle/AFC-Klipper-Add-On) | Multi-channel filament manager for Klipper — reference implementation |
| [DraftShift/StealthChanger](https://github.com/DraftShift/StealthChanger) | Voron StealthChanger — the toolchanger this was built for |
| [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger) | Klipper toolchanger module — what buffer mode integrates with |
| [BMCU wiki](https://wiki.yuekai.fr/BMCU) | Community BMCU documentation |
| [BMCU protocol deep dive](https://deepwiki.com/karlingen/BMCU) | BambuBus protocol reverse engineering |

---

## Contributing

This is early-stage work. If you have a BMCU 370C and a non-Bambu printer, issues and PRs are welcome. The firmware fork in particular would benefit from testing across different mainboard revisions.

---

## License

This project's own code — the Klipper extra, the macros, `firmware/src/uart_protocol.*` and the patch set — is **GPL-3.0** ([LICENSE](LICENSE)). The Klipper extra is loaded into and calls Klipper, which is itself GPL-3.0.

Two dependencies are referenced as submodules rather than copied, and keep their own terms:

| Submodule | Upstream | License |
|---|---|---|
| `firmware/upstream` | [jarczakpawel/BMCU-C-PJARCZAK](https://github.com/jarczakpawel/BMCU-C-PJARCZAK) | **None stated** — all rights reserved by the author |
| `tools/bmcu-flasher` | [jarczakpawel/BMCU-Flasher](https://github.com/jarczakpawel/BMCU-Flasher) | MIT |

Because `BMCU-C-PJARCZAK` states no license, this repository does not redistribute it. Building fetches it from the author's own repository. If you redistribute a compiled binary, note that it contains that upstream code.
