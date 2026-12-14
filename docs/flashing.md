# Firmware Flashing

The BMCU libre firmware is built from source using PlatformIO.

This repo does not vendor the upstream firmware — it is a pinned git submodule, assembled with our patch set at build time. **Clone with submodules before building:**

```bash
git submodule update --init --recursive
```

That populates both `firmware/upstream/` (the BMCU firmware) and `tools/bmcu-flasher/` (the flashing tool). Without it, the commands below fail with missing files.

Pre-built *upstream* firmware variants — the BambuBus builds, not the libre build — are in `firmware/upstream/firmwares/` once the submodule is initialised. The libre build must be compiled from source.

## Option A: bmcu-flasher (recommended)

The `bmcu-flasher` tool is a submodule at `tools/bmcu-flasher/`. It handles automatic bootloader entry on Type-C mainboards (AutoDI) and provides both a GUI and CLI interface.

First, build the libre firmware:

```bash
./firmware/build.sh
# Output: firmware/build/.pio/build/bmcu_libre/firmware.bin
```

`build.sh` assembles a build tree from the pinned submodule, our `uart_protocol.*` sources and the patch set, then runs PlatformIO. It checks the submodule is on the pinned commit first and stops if it is not, rather than applying patches to a revision they were never written against.

Then flash it. `tools/bmcu-flasher` is the upstream flasher as a submodule; apply our patch to it once after checking it out, so a reflash keeps the buffer calibration (see `cal=0` below):

```bash
git -C tools/bmcu-flasher apply ../patches/bmcu-flasher-keep-nvm.patch
```


```bash
# USB mode (Type-C mainboard with CH340 AutoDI):
python3 tools/bmcu-flasher/bmcu_flasher.py \
  firmware/build/.pio/build/bmcu_libre/firmware.bin --mode usb
```

> **Important:** `build.sh` always builds the `bmcu_libre` environment. If you invoke PlatformIO by hand, you MUST pass `-e bmcu_libre` — the upstream environments do not include the UART protocol changes and behave like unmodified upstream firmware.

### If AutoDI does not trigger automatically

1. Unplug USB-C from BMCU
2. Hold the BOOT button on the BMCU mainboard
3. Plug USB-C back in
4. Release the BOOT button
5. Run the flash command above

> The `bmcu-flasher` also has a GUI (`bmcu_flasher_gui.py`) for those who prefer a graphical interface. Pre-built GUI binaries for Windows, macOS, Linux, and Android are available from the Releases page of the bmcu-flasher repository.

## Option B: wchisp (advanced)

`wchisp` is a Rust-based CLI tool for flashing CH32 microcontrollers over USB ISP. Use this if you prefer not to use Python or want a lower-level flashing tool.

```bash
# Install wchisp
cargo install wchisp --git https://github.com/ch32-rs/wchisp

# Linux udev rule for wchisp (one-time setup):
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="4348", ATTRS{idProduct}=="55e0", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/50-wchisp.rules
sudo udevadm control --reload && sudo udevadm trigger

# Enter bootloader: hold BOOT button, plug USB-C in
# Verify detection:
wchisp info

# Flash:
wchisp flash .pio/build/bmcu_libre/firmware.bin
```

The ISP mode USB identifiers are VID `4348`, PID `55e0` (different from the normal CH340 operating mode).

### MCU pinout reference

For SWD debugging or tracing the BOOT0 / NRST lines on the mainboard:

<img src="main_mcu_pinout.jpg" alt="PCB trace layout around the CH32V203 main MCU, with every pin labelled including BOOT0, NRST, SWCLK, SWDIO, MCU_RX, MCU_TX, the four motor drive pairs and the per-channel I2C sensor buses" width="640">

*CH32V203 main MCU pinout — BOOT0, NRST and SWCLK/SWDIO for recovery flashing, `MCU_RX`/`MCU_TX` for the CH340 link, plus the four `MOTORn_H`/`MOTORn_L` drive pairs and the per-channel `MCU_SCL`/`MCU_SDA` sensor buses.*

## Building from source (developers)

```bash
./firmware/build.sh
# Output: firmware/build/.pio/build/bmcu_libre/firmware.bin
```

The assembled tree lives in `firmware/build/` (gitignored, rebuilt from scratch each run). The submodule in `firmware/upstream/` is never modified, so `git status` stays clean.

The `bmcu_libre` environment — added by `firmware/patches/0002-platformio-bmcu-libre-env.patch` — sets the following build flags:

| Flag | Value | Effect |
|------|-------|--------|
| `BMCU_LIBRE` | `1` | Enables libre firmware mode |
| `UART_BAUD` | `115200` | Sets UART baud rate for Klipper communication |
| `UART_PROTOCOL_ENABLED` | `1` | Enables the STATUS/RUN/STOP/RAW/CALIBRATE protocol |
| `DISABLE_BAMBUBUS` | `1` | Disables the BambuBus protocol (not needed for Klipper) |

## Flashing while Klipper is running

If Klipper is connected to the BMCU, you must release the serial port first:

1. In the Klipper console (Mainsail/Fluidd), run: `BMCU_DISCONNECT`
   - This sends `DISABLE` to the firmware (LEDs go to dim white blink)
   - Releases the serial port so the flasher can access it
2. Flash the firmware using one of the methods above
3. In the Klipper console, run: `BMCU_CONNECT`
   - Reconnects to the BMCU, sends `ENABLE`, and resumes polling

> **Note:** If you changed the Klipper Python plugin (`bmcu_feeder.py`), a full Klipper restart is required (`sudo systemctl restart klipper`). The `RESTART` / `FIRMWARE_RESTART` console commands do not reload Python extras.

## Verify flash

After flashing, the LEDs should blink dim white once every 5 seconds (not enabled state). Send `ENABLE` to activate:

```bash
# Open a serial terminal at 115200 baud:
screen /dev/serial/by-path/YOUR_PATH_HERE 115200

# Type ENABLE and press Enter. You should see:
# ENABLE ok fil=XXXX mag=ok/ok/ok/ok cal=1

# Type STATUS and press Enter. You should see output like:
# STATUS ok ch=0 ins=1 fil=1 mot=0 mm=0.0 mag=ok buf=50 drv=0 lat=0 ch=1 ins=1 fil=0 ...

# Press Ctrl-A then K to exit screen.
```

Replace `YOUR_PATH_HERE` with the full path from `ls /dev/serial/by-path/`.

- `mag=` per channel is `ok`, `low`, `high` or `offline`. `low`/`high` are the AS5600's magnet-strength flags and are normal on stock BMCU 370C modules (all four often read `low`); the encoder still counts and the Klipper extra treats them as healthy. Only `offline` means the encoder is not answering.
- `cal=0` means the buffer sliders are not calibrated — see [Calibrate the buffer sliders](#calibrate-the-buffer-sliders) below. `bmcu_flasher.py` erases only the code area by default (`--erase keep-nvm`), so the calibration in the last 4 KB of flash survives a reflash. A board that still has read protection on (all of them, until the first flash with this mode) is wiped once anyway, because lifting the protection erases the whole chip; keep-nvm then leaves it off, and every later flash keeps the calibration. `--erase all`, the GUI flasher, other flash tools and an unpatched `bmcu_flasher.py` wipe it and set read protection again, and then you get `cal=0`. If `[bmcu_feeder]` holds a saved `calibration`, the Klipper extra puts it back on connect, so you do not need to recalibrate (see below).
- Opening the serial port reboots the BMCU (the CH340's control lines drive the BOOT/reset circuit). If you talk to it with your own script, keep RTS deasserted or the MCU stays in reset. Since this firmware version the motors are braked from boot; older builds left the driver inputs floating until `ENABLE`, which could spin a motor.

## Calibrate the buffer sliders

Feed assist regulates against the buffer slider position, and the firmware also uses the calibration to tell an empty slot from a loaded one. It is stored in the last 4 KB of flash. Do it once on a new board, and again after a full erase (`--erase all`, or any other flash tool):

1. Unload filament from **all four slots** — the calibration doubles as the empty-slot reference.
2. With Klipper stopped (or after `BMCU_DISCONNECT`), open the serial terminal and send `ENABLE`, then `CALIBRATE`.
3. The firmware walks the slots in turn, lighting each one. When a slot shows **blue**, push its slider fully **down**; when it shows **red**, push it fully **up**. The first direction you push becomes the low end, so follow the colours.
4. The reply is `CALIBRATE ok` (or `CALIBRATE failed` — just run it again). The next `ENABLE` reports `cal=1`.
5. Reconnect (`BMCU_CONNECT`), run `BMCU_SAVE_CALIBRATION UNIT=name`, then `SAVE_CONFIG`. That stores the values as `calibration` in `[bmcu_feeder name]`. Whenever that unit later connects with `cal=0` (after a full erase, the GUI flasher, a new firmware from another tool), the extra writes them back to the board's flash and it is calibrated again without touching the sliders. Repeat steps 1–5 if you replace the board or a buffer module, since the values belong to its sensors.

The watchdog is fed throughout, so taking your time per slot is fine.

## Power

Feed the AMS connector's 24 V **directly from the PSU** (see [wiring.md](wiring.md)). Do not borrow a spare 24 V output on a toolboard or a USB/CAN adapter (for example an EBB "VOUT" pin): those are fused/routed for small loads, and four 370 motors starting together cause brown-outs that look like intermittent or one-directional motors.

## Troubleshooting motors

If a motor drives one way but only twitches the other way, check the gear train before the board: an over-tightened or misaligned module binds in one direction only. Open it, check that the gears turn freely both ways, then reassemble with the gears seated, screws snug (not tight) and fresh grease.

## Remote flashing (dev machine to Pi)

If PlatformIO is not installed on the Pi, build locally and deploy:

```bash
# 1. Build on dev machine
./firmware/build.sh

# 2. Copy binary to Pi
scp firmware/build/.pio/build/bmcu_libre/firmware.bin \
  pi-host:~/klipper-bmcu-libre/firmware/

# 3. Release serial port (in Klipper console)
#    BMCU_DISCONNECT

# 4. Flash from Pi
ssh pi-host "python3 ~/klipper-bmcu-libre/tools/bmcu-flasher/bmcu_flasher.py ~/klipper-bmcu-libre/firmware/firmware.bin --mode usb"

# 5. Reconnect (in Klipper console)
#    BMCU_CONNECT
```

## Troubleshooting

### "Please install Git client from https://git-scm.com/downloads" (Windows)

PlatformIO installs the CH32 platform straight from a git URL, so it needs a `git` binary on `PATH`. On Windows, installing Git while a terminal is already open does **not** update that terminal's `PATH` — PlatformIO keeps reporting the error even though git is installed.

**Close PowerShell (or your terminal) completely and open a new one, then rebuild.** Reported and confirmed on Windows 11.

### `firmware/upstream is empty`

The submodule has not been initialised:

```bash
git submodule update --init --recursive
```

### `firmware/upstream is at the wrong commit`

Something moved the submodule off the pinned V10.5 commit. Restore it with the same command as above. If you are deliberately moving to a newer upstream release, re-cut the patches in `firmware/patches/` against it and update `PINNED_SHA` in `firmware/build.sh` — see [../firmware/README.md](../firmware/README.md).

## Next step

[Install the Klipper extra](klipper-install.md)
