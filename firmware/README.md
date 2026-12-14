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
  patches/    our changes to upstream files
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
| `src/uart_protocol.cpp` | 847 | The 8N1 ASCII command/response protocol on USART1 |
| `src/uart_protocol.h` | 22 | Its public interface |
| `patches/0001-…patch` | 59 | Call sites + `DISABLE_BAMBUBUS` guards in upstream files |
| `patches/0002-…patch` | 15 | The `[env:bmcu_libre]` PlatformIO environment |
| `patches/0003-…patch` | 273 | Feed-assist hooks for `RUN`/`STOP` (clears the jam latch on `RUN`), fixed-PWM override for `RAW`, buffer/latch readout, gestures off, non-blocking calibration load, watchdog-fed `CALIBRATE` |
| `patches/0004-…patch` | 75 | Feed-assist tuning for low-torque motors: stronger PWM curve and kick, delayed jam latch, `TUNE` |
| `patches/0005-…patch` | 114 | Feed-assist overpush: push on to a fill level, raised pull-back point, `FILL` |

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

- `STOP <ch>` ends feed assist or raw drive on the channel; the motor brakes. `RUN` on a channel clears the on_use jam latch, which upstream only clears on a filament reload.
- `RAW <ch> [pct] [FEED|RETRACT] [FORCE]` drives the channel at a fixed speed (default 50 %) and direction (default `FEED`) until `STOP`, bypassing the state machine, so it also works on empty slots. `FEED` goes through the motor direction the firmware learned at `ENABLE`, so it means feed on every lane regardless of wiring. It replaces the original `SPEED`/`DIR` commands, which are gone; the reply is `RAW ok ch=N spd=P dir=FEED` (plus ` force=1`). Without `FORCE` a lane whose encoder is offline stays braked; `FORCE` drives it anyway, for bench work with the module open.
- `TUNE` reports the feed-assist tuning; `TUNE <min> <max> <kick> <jam_ms>` sets it (patch 0004). Upstream pushes at 380 PWM just below the buffer band, rising to a 900 cap, kicks a stalled motor at 850 and latches the lane off the moment the buffer falls below 40 %. Low-torque motors don't turn below about 60 % with filament loaded, so that curve leaves them stalled until the latch trips. The defaults here are 700 / 1000 / 1000 and a 3000 ms grace period before the latch. The values live in RAM; the Klipper plugin re-sends them after every connect when `assist_*` is configured. The reply is `TUNE ok min=… max=… kick=… jam=…`.
- `FILL` reports the overpush levels; `FILL <fill_pct> <band_hi_pct>` sets them (patch 0005). Upstream pushes only while the buffer is below 51.8 % and stops as soon as it is back above, so a lane runs many short pushes, each from standstill, with about 10 mm between the band and the 40 % jam threshold. With overpush, a lane that starts pushing keeps going at the low end of the curve until the buffer reaches `fill_pct` (default 75), and pulls filament back only above `band_hi_pct` (default 90, upstream 60). `fill_pct` of 52 or lower turns it off. RAM only, like `TUNE`. The reply is `FILL ok fill=… band_hi=…`.
- `CAL` reports the stored slider calibration as four `CAL ch=N pol=P off=X min=X max=X` lines and `CAL end` (`CAL none` if there is none); the floats are their IEEE-754 bits in hex, so a copy round-trips exactly. `CAL <ch> <pol> <off> <min> <max>` stages one channel (`CAL staged ch=N`), and `CAL save` writes all four to flash and applies them (`CAL saved`). The Klipper extra uses this to keep a copy of the calibration in the config and put it back after a flash wiped it.
- `STATUS` adds `buf=` (buffer slider 0-100 %, 50 = neutral), `drv=` (motor powered) and `lat=` (jam latch holding the motor off) per channel. The old `spd=`/`dir=` fields are gone; `mot=1` covers feed assist and raw drive.
- The buffer gestures (pull-and-release auto-unload, empty pull-out, hold-to-recalibrate) are off in this build: a toolhead retraction can mimic the auto-unload gesture mid-print.
- `ENABLE` only loads a stored buffer calibration and reports `cal=0/1`; it never starts the interactive sweep. Run `CALIBRATE` once after every flash (see [../docs/flashing.md](../docs/flashing.md#calibrate-the-buffer-sliders)).
- On the first `ENABLE` with 24V present, each motor runs briefly so the firmware learns its direction, then saves it.
