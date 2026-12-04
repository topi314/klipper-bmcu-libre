# BMCU libre firmware

Firmware for the BMCU 370C that replaces the BambuBus RS485 protocol with a
standard 8N1 UART on the onboard CH340, so a Klipper host can drive the unit
over a plain USB-C cable.

## This directory does not contain the upstream firmware

The BMCU firmware itself is the work of **[jarczakpawel](https://github.com/jarczakpawel)**
in [BMCU-C-PJARCZAK](https://github.com/jarczakpawel/BMCU-C-PJARCZAK). It is
**not** copied into this repository. It is referenced as a pinned git submodule
and assembled at build time.

```
firmware/
  upstream/   git submodule -> jarczakpawel/BMCU-C-PJARCZAK @ V10.5 (fbff4e32)
  patches/    our changes to upstream files -- 74 lines across 8 files
  src/        our own sources -- uart_protocol.cpp / .h
  build.sh    assembles upstream + patches + our sources, then builds
  build/      generated, gitignored
```

That split is deliberate. `BMCU-C-PJARCZAK` carries **no licence**, so it is
"all rights reserved" by default and this project has no grant to redistribute
it. Referencing it as a submodule points at the author's own repository instead
of copying his code, and keeps his commit history and authorship intact.

If you are jarczakpawel and would prefer a different arrangement — or would
like to add a licence so this can be simplified — please open an issue.

## What is actually ours

| Path | Lines | Description |
|---|---|---|
| `src/uart_protocol.cpp` | 839 | The 8N1 ASCII command/response protocol on USART1 |
| `src/uart_protocol.h` | 22 | Its public interface |
| `patches/0001-…patch` | 59 | Call sites + `DISABLE_BAMBUBUS` guards in upstream files |
| `patches/0002-…patch` | 15 | The `[env:bmcu_libre]` PlatformIO environment |
| `patches/0003-…patch` | 139 | Feed-assist hooks (`RUN`/`STOP` drive the upstream pressure control), raw drive, slider readout |
| `patches/0004-…patch` | 88 | Non-blocking calibration load for `ENABLE`; watchdog-fed interactive `CALIBRATE` |
| `patches/0005-…patch` | 41 | `RUN` clears the jam latch; latch state exposed as `lat=` in `STATUS` |
| `patches/0006-…patch` | 65 | `PWMRAW` direct H-bridge drive (diagnostic) |
| `patches/0007-…patch` | 31 | `PWMRAW` skips the encoder check so it works with a module open |

`uart_protocol_init()` also brakes all four motors at boot, before any command
arrives, so a reboot (which every serial port open causes) cannot leave the
driver inputs floating.

## Building

```bash
git submodule update --init --recursive
./firmware/build.sh
# -> firmware/build/.pio/build/bmcu_libre/firmware.bin
```

`build.sh` verifies the submodule sits on the pinned commit before patching. If
upstream has been moved, it stops rather than applying patches to a revision
they were not written against.

The build tree is assembled in `firmware/build/`; the submodule is never
modified, so `git status` stays clean.

See [../docs/flashing.md](../docs/flashing.md) for flashing the result.

## Moving to a newer upstream

1. Check out the new tag in `firmware/upstream/`.
2. Re-cut the patches against it and confirm they apply.
3. Update `PINNED_SHA` in `build.sh` and the version above.
4. Retest on hardware — upstream changes motion control and flash layout
   between releases.

## Feed assist (patch 0003)

`RUN <ch>` makes `<ch>` the channel in use, the same as the printer bus does when a filament is selected. The upstream motion state machine then runs its pressure-controlled feed assist on it: the motor feeds as fast as the toolhead pulls on the buffer. The state machine owns the PWM of every channel that has filament, so writing the PWM directly (as earlier versions of `RUN` did) is overwritten within one loop pass.

- `RAW <ch>` drives a fixed PWM from `SPEED`/`DIR`, bypassing the state machine, for bench tests. `STOP <ch>` ends assist or raw drive.
- `STATUS` adds `buf=` (buffer slider 0-100 %, 50 = neutral) and `drv=` (motor powered) per channel.
- The buffer gestures (pull-and-release auto-unload, empty pull-out, hold-to-recalibrate) are off in this build: a toolhead retraction can mimic the auto-unload gesture mid-print.
- `ENABLE` now loads the buffer calibration, or measures the slider rest positions on the first boot after a full flash erase. Don't touch the sliders while Klipper connects for the first time.
- On the first `ENABLE` with 24V present, each motor runs briefly so the firmware learns its direction, then saves it.
