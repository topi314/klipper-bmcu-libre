# Configuration

## Generic mode

Generic mode provides per-channel feeder control with runout/insert/blockage detection. This works with any Klipper printer — no toolchanger required.

### bmcu_feeder section

```ini
[bmcu_feeder]
serial: /dev/serial/by-path/YOUR_PATH_HERE
baud: 115200
poll_interval: 0.5   # Status query interval in seconds
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `serial` | (required) | Serial path to BMCU — must use `/dev/serial/by-path/` |
| `baud` | `115200` | Baud rate — must match firmware |
| `poll_interval` | `0.5` | How often to query BMCU status (seconds) |
| `assist_pwm_min` | firmware (`700`) | Feed-assist PWM (0–1000) as soon as the buffer drops below its band. Upstream uses 380, which low-torque motors cannot turn on |
| `assist_pwm_max` | firmware (`1000`) | Feed-assist PWM at a buffer of 50 % and below, and the cap (upstream 900) |
| `assist_kick_pwm` | firmware (`1000`) | PWM of the kick a stalled feed-assist motor gets (upstream 850) |
| `assist_jam_ms` | firmware (`3000`) | How long the buffer may stay below 40 % before feed assist latches off as a jam (upstream latches at once) |
| `assist_fill_pct` | firmware (`75`) | Overpush: feed assist still starts pushing just below 52 %, but once it starts it keeps pushing until the buffer reaches this level. That keeps a reserve in the buffer and gives a weak lane fewer, longer pushes. `52` or lower turns it off (upstream behaviour) |
| `assist_band_hi_pct` | firmware (`90`) | Above this buffer level feed assist pulls filament back (upstream `60`). Must be at least `assist_fill_pct` |
| `calibration` | none | The board's buffer-slider calibration, one line per connector index: `<index>: <polarity> <offset> <v_min> <v_max>`. Written by `BMCU_SAVE_CALIBRATION` + `SAVE_CONFIG`, not by hand. When the board connects with `cal=0`, the extra writes it back to the board (firmware `CAL` command) |

The `assist_*` options need firmware with the `TUNE` command, and `assist_fill_pct` / `assist_band_hi_pct` need the `FILL` command (patch 0005). Leave them all out to keep the firmware's defaults. If any of the four PWM/jam options is set, all four are sent after every connect, since opening the port reboots the BMCU; the same goes for the two fill options. Unset ones take the defaults above. `BMCU_TUNE` changes them at runtime.

Replace `YOUR_PATH_HERE` with the full path from `ls /dev/serial/by-path/`. See [klipper-install.md](klipper-install.md) for how to find it. The simplest way to get started is:

```ini
# Add to your printer.cfg:
[include bmcu/bmcu_generic.cfg]
```

Then edit `config/bmcu_generic.cfg` and update the `serial:` path.

### Channel sections

```ini
[bmcu_channel 0]
extruder: extruder          # Which extruder this channel feeds
runout_gcode:
    PAUSE                   # GCode to run when filament runs out
insert_gcode:               # GCode to run when filament is inserted (optional)
stall_gcode:
    PAUSE                   # GCode to run on blockage (filament present but not moving)
event_delay: 3.0            # Debounce delay in seconds before triggering events
pause_on_runout: True       # Whether to auto-pause on runout
require_motor_running: True # Set False for a passive-encoder setup (see below)
pause_on_stall: True        # Whether to auto-pause on a detected blockage
min_measured_mm: 1.0        # Encoder movement (mm) within stall_timeout_s that counts as "alive"
stall_timeout_s: 15.0       # Seconds the encoder may go without movement before a stall fires
min_commanded_mm: 5.0       # Forward extrusion (mm) that must be commanded before a stall is evaluated
pause_on_encoder_fault: False  # Whether to auto-pause on a detected encoder fault (dead magnet sensor)
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `extruder` | (none) | Klipper extruder name this channel feeds. Without it, stall detection is disabled entirely for the channel; runout/insert are unaffected |
| `runout_gcode` | (empty) | GCode macro to execute on filament runout |
| `insert_gcode` | (empty) | GCode macro to execute on filament insertion |
| `stall_gcode` | (empty) | GCode macro to execute on blockage/stall |
| `event_delay` | `3.0` | Seconds to debounce before triggering events |
| `pause_on_runout` | `True` | Auto-pause print on runout |
| `require_motor_running` | `True` | Whether the BMCU's own feeder motor must be running for stall detection to evaluate. Set False for a passive-encoder setup — see "Passive-encoder setups" below |
| `pause_on_stall` | `True` | Auto-pause print on a detected blockage, independently of `stall_gcode` — see the upgrade callout below |
| `min_measured_mm` | `1.0` | Encoder movement (mm) within `stall_timeout_s` that counts as "alive" — the noise floor |
| `stall_timeout_s` | `15.0` | Seconds the encoder may go without confirmed movement before a stall fires. Wall-clock time, independent of `poll_interval` |
| `min_commanded_mm` | `5.0` | Forward extrusion (mm) that must be commanded since the last confirmed movement before a stall is even evaluated — ignores travel/retraction/slow features |
| `pause_on_encoder_fault` | `False` | Auto-pause on a detected encoder fault (non-ok magnet status) — see "Encoder faults" below |

Channels are numbered 0–3, corresponding to the physical BMCU channel connectors. Add one `[bmcu_channel N]` section per active channel. Unused channels can be omitted.

#### Deprecated options

`slip_ratio`, `stall_window_polls`, `stall_startup_ignore_polls` and `direction_invert` are accepted and silently ignored — Klipper rejects a config option no module reads, so removing them would stop an existing printer booting on an unedited config. They will be removed in a later release; delete them from your config once you've migrated to `min_measured_mm` / `stall_timeout_s` / `min_commanded_mm` above.

| Parameter | Status |
|-----------|--------|
| `slip_ratio` | Deprecated — accepted, ignored |
| `stall_window_polls` | Deprecated — accepted, ignored |
| `stall_startup_ignore_polls` | Deprecated — accepted, ignored |
| `direction_invert` | Deprecated — accepted, ignored (feed assist learns each motor's direction itself) |

#### Passive-encoder setups

During a normal print on most printers, the toolhead extruder pulls the filament and the BMCU feeder motor is idle, so `motor_running` reports `False` for the whole job. With the default `require_motor_running: True`, the detector is skipped entirely and `stall_count` stays `0` no matter how badly filament jams downstream of the BMCU.

Setting `require_motor_running: False` per channel makes the detector evaluate regardless of whether the feeder motor is running. The detector no longer compares magnitudes — it asks whether the encoder moved at all — so the compliance/slack between the BMCU and the toolhead (Bowden, buffer, spring slack) is no longer a source of false positives: once slack is taken up, the encoder moves whenever the extruder does, and any single poll of confirmed movement re-baselines the tracker. Partial slip — the encoder moving, but less than commanded — is deliberately not detected at all; calibrating a feeder-to-extruder ratio per channel was judged not worth the effort for a rare failure mode.

`min_commanded_mm` and `stall_timeout_s` interact: `min_commanded_mm` must be reachable within `stall_timeout_s` or the detector never fires. `min_commanded_mm / stall_timeout_s` is the implied minimum sustained extrusion rate below which the detector is inert by construction — `0.333 mm/s` at the shipped defaults (`5.0 / 15.0`). This is logged at Klipper startup and exposed live as `bmcu_feeder.channels.N.stall_min_rate_mms`, so a never-fires configuration is visible rather than silent.

If you are upgrading from the pre-260821-e77 defaults and still have `min_commanded_mm: 1.0` in your printer.cfg, raise it to `5.0` (the new shipped default) — at `1.0` the implied minimum rate falls to `0.067 mm/s`, well below any real print speed. Lowering `stall_timeout_s` detects a jam faster at the cost of tolerating less slack take-up before the encoder is judged to have moved.

#### Encoder faults

A magnet status of `offline` (or any value other than `ok`/`low`/`high`/`unknown`), debounced over 3 consecutive polls (~1.5s at the default `poll_interval`), raises an `encoder_fault` event instead of a blockage and suspends stall evaluation until the encoder reports in again. A dead AS5600 and a real jam otherwise produce byte-identical `feed_mm` output — reporting the fault distinctly means a broken sensor is never mistaken for (or reported as) filament jamming.

`unknown` — the module's own initial value before the first `STATUS ok` line arrives — is never treated as a fault. Neither are `low` and `high`: they are the AS5600's magnet-strength flags, stock BMCU 370C modules commonly report `low` on every channel while counting correctly, and treating them as faults would silently switch off stall detection.

`pause_on_encoder_fault` defaults to `False`: losing sight of the filament is a loss of observability, not a detected failure, and stopping a good print to guard against a jam that may not exist is the more expensive mistake. Set it `True` per channel to stop the print rather than continue unwatched.

#### Behaviour change on upgrade: `pause_on_stall`

`pause_on_stall` defaults to `True`. An existing install that left `stall_gcode` empty previously logged a detected blockage silently (the old stall path had no pause of its own); it will now pause the print when a stall fires. Set `pause_on_stall: False` per channel to restore the old silent-logging behaviour.

### GCode commands

| Command | Description |
|---------|-------------|
| `BMCU_STATUS [UNIT=name]` | Print per-channel status table (all units, or one) |
| `BMCU_RUN CHANNEL=N` | Start feed assist on channel N: the firmware's pressure loop feeds as fast as the toolhead pulls on the buffer. One channel per unit at a time |
| `BMCU_STOP CHANNEL=N` | Stop feed assist or raw drive on channel N (the motor brakes) |
| `BMCU_RAW CHANNEL=N [SPEED=S] [DIR=FEED\|RETRACT] [FORCE=1]` | Drive channel N at a fixed speed (0–100 %, default 50) and direction (default `FEED`, toward the toolhead) until `BMCU_STOP`, bypassing feed assist. Works on empty slots, for loading, unloading or spreading grease. Normally it won't drive a lane whose encoder is offline; `FORCE=1` drives it anyway, e.g. with the module open on the bench |
| `BMCU_ENABLE [UNIT=name]` | Send ENABLE to firmware (init hardware) |
| `BMCU_DISCONNECT [UNIT=name]` | Disable firmware and release serial port for flashing |
| `BMCU_TUNE [UNIT=name] [MIN=] [MAX=] [KICK=] [JAM_MS=] [FILL=] [BAND_HI=]` | Show (no values) or set the feed-assist tuning described under the `assist_*` options. Unset values keep their last value. Lasts until the next connect; put lasting values in `[bmcu_feeder]` |
| `BMCU_CONNECT [UNIT=name]` | Reconnect serial port after flashing, or after plugging in a unit that was missing at startup |
| `BMCU_SAVE_CALIBRATION [UNIT=name]` | Read the board's buffer-slider calibration and stage it as `calibration` in `[bmcu_feeder]`; run `SAVE_CONFIG` to keep it. Do this after every `CALIBRATE` |
| `BMCU_RESET_FEED` | Reset feed distance counter and the activity tracker (all channels or `CHANNEL=N`). Call this from `PRINT_START` so the opening purge starts from a clean slate |
| `SET_BMCU_SENSOR CHANNEL=N ENABLE=0\|1 [QUIET=1]` | Disable/enable runout detection for channel N; `QUIET=1` skips the console confirmation |

### Moonraker objects

Status objects are available at `printer.bmcu_feeder.channels.N`:

| Key | Type | Description |
|-----|------|-------------|
| `feed_mm` | float | Raw encoder distance (mm) |
| `feed_mm_since_reset` | float | Distance since the last `BMCU_RESET_FEED` |
| `stall_count` | int | Cumulative stall events since the last reset |
| `filament_present` | bool | Filament sensor state |
| `motor_running` | bool | Feed assist or raw drive commanded on this channel |
| `motor_driving` | bool | Motor actually powered right now (newer firmware) |
| `buffer_pct` | int | Buffer slider position, 0–100 %, 50 = neutral (newer firmware; `null` otherwise) |
| `assist_latched` | bool | Feed assist stopped by the firmware's jam latch (buffer below 40 %, or 20 s of full push without recovery); the next `BMCU_RUN` clears it |
| `mag_status` | str | Raw magnet status reported by firmware (`ok`/`low`/`high`/`offline`/`unknown`) |
| `sensor_enabled` | bool | Whether `SET_BMCU_SENSOR` has this channel's sensor enabled |
| `stall_min_rate_mms` | float | Implied minimum sustained extrusion rate (`min_commanded_mm / stall_timeout_s`) the detector can catch |
| `seconds_since_movement` | float | Time since the encoder last showed confirmed movement |
| `commanded_since_movement` | float | Forward mm commanded since the last confirmed movement |
| `encoder_fault` | bool | True while the encoder is offline and stall evaluation is suspended |
| `unit` | str | Owning unit name (`null` for the default `[bmcu_feeder]`) |
| `index` | int | Physical connector (0–3) on that unit |

With several units each one is also exposed as `printer["bmcu_feeder NAME"]`, and `printer.bmcu.channels` merges every unit's channels into one dict keyed by global channel id.

### Multiple BMCU units

Several BMCUs can run on one printer. Name each extra unit with `[bmcu_feeder NAME]`; the unnamed `[bmcu_feeder]` stays valid as the default unit, so existing single-unit configs need no changes.

Channel section numbers (`[bmcu_channel N]`) are **global** ids, unique across all units — they are what `CHANNEL=N` in every command refers to. Two extra options tie a channel to hardware:

| Option | Default | Description |
|--------|---------|-------------|
| `unit` | default unit | Name of the `[bmcu_feeder NAME]` this channel belongs to |
| `index` | `N` | Physical connector (0–3) on that unit. Required when `N` > 3 |

```ini
[bmcu_feeder a]
serial: /dev/serial/by-path/...-usb-0:1:1.0-port0

[bmcu_feeder b]
serial: /dev/serial/by-path/...-usb-0:2:1.0-port0

[bmcu_channel 0]
unit: a
index: 0
extruder: extruder

# ... channels 1-3 on unit a ...

[bmcu_channel 4]
unit: b
index: 0
extruder: extruder4
```

`BMCU_RUN CHANNEL=4` then runs connector 0 of unit `b`. Commands without `CHANNEL` (`BMCU_STATUS`, `BMCU_RESET_FEED`, `BMCU_ENABLE`, `BMCU_CONNECT`, `BMCU_DISCONNECT`) act on every unit unless `UNIT=name` is given (`UNIT=default` selects the unnamed unit). A unit whose port is missing or does not answer at startup is not fatal: Klipper starts with a console warning, that unit stays disconnected, and `BMCU_RUN`/`BMCU_STOP` on its channels only print a "disconnected" notice, so tool changes keep working. Run `BMCU_CONNECT` once it is plugged in. All BMCUs share the CH340 VID:PID, so each `serial` must be a `/dev/serial/by-path/` entry for a fixed USB port. See `config/bmcu_multi_unit.cfg`.

---

## Buffer mode (toolchanger) {#buffer-mode-toolchanger}

Buffer mode integrates the BMCU with [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger) to automatically activate/deactivate channels on tool pick/drop events. Runout detection is suppressed during toolchange transitions to prevent spurious pauses while filament is briefly absent from the microswitch.

### Prerequisites

- [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger) installed and configured (version 2026.2.15+)
- Generic BMCU config working (`BMCU_STATUS` returns clean output)

### Setup

```ini
# Add to printer.cfg:
[include bmcu/bmcu_buffer_toolchanger.cfg]
```

Then merge the `[toolchanger]` gcode sections from `config/bmcu_buffer_toolchanger.cfg` with your existing `[toolchanger]` section, and add the `params_bmcu_channel`, `pickup_gcode`, and `dropoff_gcode` lines to each of your `[tool Tx]` sections as shown in that file.

### How it works

The toolchange sequence for a T0 to T1 change:

1. `before_change_gcode` — disables ALL BMCU sensors to suppress runout events during the mechanical transition window
2. `dropoff_gcode` (T0) — stops the motor on the dropped tool's channel (`BMCU_STOP CHANNEL=0`)
3. `pickup_gcode` (T1) — starts the motor on the picked tool's channel (`BMCU_RUN CHANNEL=1`)
4. `after_change_gcode` — re-enables the sensor **only** for the newly picked channel

This ensures the sensor is always disabled before any gantry motion begins and re-enabled only after the mechanical pick is confirmed.

### Troubleshooting

- **Runout fires during toolchange:** Check that `before_change_gcode` in your `[toolchanger]` section contains `SET_BMCU_SENSOR CHANNEL=N ENABLE=0` for all configured channels. The sensor must be disabled before any gantry motion begins. If the disable is only in `dropoff_gcode`, it fires too late.

- **`pickup_tool` is undefined error:** Your klipper-toolchanger version is too old. Update to 2026.2.15+ or use the per-tool fallback described in `config/bmcu_buffer_toolchanger.cfg`, which adds `SET_BMCU_SENSOR CHANNEL=N ENABLE=1` directly to each tool's `pickup_gcode` instead of using the Jinja2 variable lookup.

- **Config error on `[tool T0]`:** The `[tool]` section type requires viesturz/klipper-toolchanger. Do not include `bmcu_buffer_toolchanger.cfg` on printers without klipper-toolchanger — use `bmcu_generic.cfg` only.

---

## Moonraker / Mainsail / Fluidd

The BMCU extra exposes per-channel status via Klipper's status reporting system. Moonraker-compatible frontends (Mainsail, Fluidd, KlipperScreen) can display channel status automatically. No additional Moonraker configuration is needed — status objects are available at `printer.bmcu_feeder.channels`.
