"""
bmcu_feeder.py — Klipper extra for BMCU 370C multi-channel feeder control.

Exposes per-channel filament runout/blockage detection and feeder motor
control over USB serial. Drop this file into ~/klipper/klippy/extras/ and
restart Klipper.

Phase 2 plan 01: BmcuSerial, BmcuChannel, BmcuFeeder foundation.
Phase 2 plan 02: GCode commands, polling timer, STATUS response parser.
"""

import serial
import logging
import re
import struct
import time as _time

# ---------------------------------------------------------------------------
# Module-level regex for parsing multi-channel STATUS response lines
# ---------------------------------------------------------------------------

_STATUS_FIELD_RE = re.compile(
    # spd=/dir= came from the removed raw drive; still accepted from older
    # firmware, ignored.
    r'ch=(\d) ins=(\d) fil=(\d) mot=(\d)(?: spd=\d+ dir=\w+)? mm=(-?[\d.]+) mag=(\w+)'
    r'(?: buf=(\d+))?(?: drv=(\d))?(?: lat=(\d))?')

logger = logging.getLogger(__name__)

# Encoder-fault debounce (E77-D): number of consecutive non-ok, non-unknown
# mag_status polls required before a channel is treated as faulted. A
# constant, not a config option -- this module's failures have all come
# from interacting knobs, and 3 polls at the default poll_interval (0.5s)
# is 1.5s of sustained I2C silence.
_MAG_FAULT_DEBOUNCE_POLLS = 3

# Reachability warning threshold (E77-F): implied minimum sustained
# extrusion rate (min_commanded_mm / stall_timeout_s) above which the
# detector may never fire at typical print rates.
_STALL_RATE_WARNING_MMS = 2.0

# Firmware feed-assist defaults (TUNE): PWM just below the buffer band, PWM
# at/below 50 % buffer and cap, stall kick PWM, ms below 40 % before the jam
# latch. Used to fill unset values when only some are given.
_TUNE_DEFAULTS = (700, 1000, 1000, 3000)
# Firmware overpush defaults (FILL): once feed assist starts pushing it keeps
# pushing until the buffer reaches fill %, and pulls back only above band_hi %.
_FILL_DEFAULTS = (75, 90)


def _f32_hex(value):
    """Float -> the 8-hex-digit IEEE-754 single the firmware's CAL uses."""
    return struct.pack('>f', value).hex()


def _hex_f32(text):
    return struct.unpack('>f', bytes.fromhex(text))[0]


def parse_calibration(text):
    """Parse the [bmcu_feeder] `calibration` option: one line per connector
    index, "<index>: <polarity> <offset> <v_min> <v_max>" (volts). Returns
    {index: (pol, off, vmin, vmax)} with all four indices, or raises
    ValueError."""
    cal = {}
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        idx, _, rest = line.partition(':')
        fields = rest.split()
        if len(fields) != 4:
            raise ValueError("expected '<index>: <pol> <offset> <v_min> "
                             "<v_max>', got %r" % line)
        idx, pol = int(idx), int(fields[0])
        off, vmin, vmax = (float(f) for f in fields[1:])
        if idx not in range(4) or pol not in (1, -1) or not vmax > vmin:
            raise ValueError("bad calibration line %r" % line)
        cal[idx] = (pol, off, vmin, vmax)
    if sorted(cal) != [0, 1, 2, 3]:
        raise ValueError("calibration needs one line for each index 0-3")
    return cal


def format_calibration(cal):
    """Inverse of parse_calibration, as a multi-line config value."""
    return '\n' + '\n'.join(
        "%d: %d %.9g %.9g %.9g" % ((i,) + tuple(cal[i])) for i in range(4))


# ---------------------------------------------------------------------------
# BmcuSerial — non-blocking serial I/O via Klipper reactor fd-watching
# ---------------------------------------------------------------------------

class BmcuSerial:
    """Opens a serial port in non-blocking mode (timeout=0) and registers the
    file descriptor with the Klipper reactor so that _handle_rx is called
    whenever bytes are available — no blocking reads, no background threads.
    """

    def __init__(self, port, baud, reactor):
        self._port = port
        self._baud = baud
        self._reactor = reactor
        self._serial = None
        self._fd_handle = None
        self._buf = b""
        self._lines = []   # (kind, content) tuples — drained by get_lines()
        # Set once a read or write fails (USB unplugged or reset). The port
        # is then dead: it stays unwatched and send() does nothing.
        self.failed = False
        self.cal_loaded = True

    def connect(self):
        """Open serial port, wait for BOOT, send ENABLE, and register fd with reactor."""
        MAX_ENABLE_ATTEMPTS = 3
        ENABLE_RETRY_DELAY = 2.0
        s = serial.Serial()
        s.port = self._port
        s.baudrate = self._baud
        s.timeout = 5  # blocking mode for BOOT/ENABLE handshake
        s.dsrdtr = False
        s.rtscts = False
        s.open()
        # CH340 RTS controls NRST — keep deasserted to avoid resetting MCU
        s.dtr = True
        s.rts = False
        # Wait for BOOT message (5-second deadline)
        boot_seen = False
        deadline = _time.monotonic() + 5.0
        while _time.monotonic() < deadline:
            raw = s.readline()
            if not raw:
                break
            text = raw.decode('ascii', errors='replace').strip()
            if text:
                logger.info("BMCU: boot line: %s" % text)
            if text.startswith("BOOT"):
                boot_seen = True
                break
        if not boot_seen:
            logger.warning("BMCU: no BOOT message received within 5s — proceeding to ENABLE")
        # Send ENABLE and retry up to MAX_ENABLE_ATTEMPTS times
        for attempt in range(MAX_ENABLE_ATTEMPTS):
            s.write(b"ENABLE\n")
            resp = s.readline().decode('ascii', errors='replace').strip()
            logger.info("BMCU: ENABLE attempt %d response: %s" % (attempt + 1, resp))
            if resp.startswith("ENABLE ok"):
                # cal=0: no buffer-slider calibration on the board (a flash
                # or full erase wiped it); the feeder may restore one.
                self.cal_loaded = 'cal=0' not in resp.split()
                break
            logger.warning("BMCU: ENABLE attempt %d failed, retrying..." % (attempt + 1))
            if attempt < MAX_ENABLE_ATTEMPTS - 1:
                _time.sleep(ENABLE_RETRY_DELAY)
        else:
            raise Exception(
                "BMCU: ENABLE handshake failed after %d attempts — "
                "check wiring, firmware, and power" % MAX_ENABLE_ATTEMPTS)
        # Switch to non-blocking for reactor fd-watching
        s.timeout = 0
        self._serial = s
        logger.info("BMCU: serial connected and enabled on %s" % self._port)
        self._fd_handle = self._reactor.register_fd(
            self._serial.fileno(), self._handle_rx)

    def disconnect(self):
        """Unregister fd and close serial port."""
        if self._fd_handle is not None:
            self._reactor.unregister_fd(self._fd_handle)
            self._fd_handle = None
        if self._serial is not None and self._serial.is_open:
            try:
                self._serial.close()
            except (OSError, serial.SerialException):
                pass  # the device is already gone
        self._serial = None
        logger.info("BMCU: serial disconnected")

    def _fail(self, msg):
        """Mark the port dead and stop watching its fd.

        A vanished USB device keeps its fd readable (POLLHUP), so leaving it
        registered makes the reactor call _handle_rx in a tight loop and
        starves the rest of Klipper. Report the error only once."""
        if self._fd_handle is not None:
            self._reactor.unregister_fd(self._fd_handle)
            self._fd_handle = None
        if not self.failed:
            self.failed = True
            self._lines.append(('ERROR', msg))

    def send(self, line: str):
        """Write an ASCII line to the serial port."""
        if self.failed:
            return
        if self._serial is not None and self._serial.is_open:
            try:
                self._serial.write(line.encode('ascii'))
            except (OSError, serial.SerialException) as e:
                self._fail(str(e))

    def _handle_rx(self, eventtime):
        """Reactor fd callback — reads available bytes and assembles lines."""
        try:
            data = self._serial.read(256)
        except (OSError, serial.SerialException) as e:
            self._fail(str(e))
            return
        self._buf += data
        while b'\n' in self._buf:
            raw, self._buf = self._buf.split(b'\n', 1)
            self._lines.append(
                ('LINE', raw.decode('ascii', errors='replace').strip()))

    def get_lines(self):
        """Drain and return all complete lines accumulated since last call."""
        out, self._lines = self._lines[:], []
        return out


# ---------------------------------------------------------------------------
# BmcuChannel — per-channel config and state model
# ---------------------------------------------------------------------------

class BmcuChannel:
    """Represents one [bmcu_channel N] config section.

    Created by Klipper's load_config_prefix mechanism; BmcuFeeder discovers
    instances via printer.lookup_object('bmcu_channel N').
    """

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        # Parse channel_id from section name: "bmcu_channel 0" -> 0.
        # channel_id is the GLOBAL id used by every gcode command and the
        # status object; it must be unique across all BMCU units.
        self.channel_id = int(self.name.split()[-1])
        # Multi-unit support: which [bmcu_feeder NAME] owns this channel
        # (None = the unnamed [bmcu_feeder]) and which physical connector
        # (0-3) on that unit it is. index defaults to channel_id so a
        # single-unit config with [bmcu_channel 0..3] is unchanged.
        self.unit = config.get('unit', None)
        if self.unit is not None:
            self.unit = self.unit.strip() or None
        if self.channel_id > 3:
            self.index = config.getint('index', minval=0, maxval=3)
        else:
            self.index = config.getint('index', self.channel_id,
                                       minval=0, maxval=3)
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.extruder = config.get('extruder', None)
        self.event_delay = config.getfloat('event_delay', 3., minval=0.)
        self.pause_on_runout = config.getboolean('pause_on_runout', True)
        # Passive-encoder support: default True preserves the historical
        # gate (stall detection requires the BMCU's own feeder motor to be
        # running). Set False per channel when the BMCU is used as a
        # passive encoder and the toolhead extruder is what pulls the
        # filament, so the feeder motor never runs during a print.
        self.require_motor_running = config.getboolean(
            'require_motor_running', True)
        # Mirrors pause_on_runout: pause the print on a detected blockage
        # independently of whether stall_gcode is configured/succeeds.
        self.pause_on_stall = config.getboolean('pause_on_stall', True)
        # A dead encoder is a loss of observability, not a detected
        # failure -- pausing a healthy print because a sensor went quiet
        # destroys good work to protect against a jam that may not exist.
        # Defaults False; opt in per channel to stop rather than print
        # unwatched.
        self.pause_on_encoder_fault = config.getboolean(
            'pause_on_encoder_fault', False)
        # Activity (liveness) stall detection: fires when the encoder shows
        # no meaningful movement for stall_timeout_s while at least
        # min_commanded_mm of forward extrusion was commanded in that span.
        # No ratio, no correlation, no window list -- one time base.
        self.min_commanded_mm = config.getfloat(
            'min_commanded_mm', 5.0, minval=0.1)
        self.stall_timeout_s = config.getfloat(
            'stall_timeout_s', 15.0, minval=1.0)
        self.min_measured_mm = config.getfloat(
            'min_measured_mm', 1.0, minval=0.1)
        # Deprecated (E77-A): read as documented no-ops so an existing
        # printer.cfg that still sets these does not hard-error at startup
        # -- Klipper rejects a config option no module reads. Compared with
        # `is not None`, never truthiness -- a configured 0 is falsy but
        # present. Values are intentionally not stored or consulted.
        self._deprecated_present = []
        # direction_invert only flipped the removed BMCU_DIR raw drive; feed
        # assist learns each motor's direction itself.
        for _dep_name in ('slip_ratio', 'stall_window_polls',
                           'stall_startup_ignore_polls', 'direction_invert'):
            if config.get(_dep_name, None) is not None:
                self._deprecated_present.append(_dep_name)
        # Activity tracker: encoder reading/time at last confirmed movement,
        # and forward commanded mm accumulated since then.
        self._measured_ref = None
        self._last_movement_time = None
        self._commanded_since_movement = 0.0
        self._prev_commanded_pos = None
        # Stashed values at fire time, read by _stall_handler.
        self._stall_commanded_mm = 0.0
        self._stall_measured_mm = 0.0
        self._stall_stalled_s = 0.0
        # Resolved at ready-time (BmcuFeeder._handle_ready): the extruder
        # object for find_past_position, and whether stall detection is
        # possible at all for this channel (False when extruder is None).
        self._extruder_obj = None
        self._stall_enabled = True
        self._stall_eligible_prev = False
        # Encoder-fault debounce (E77-D): a non-ok, non-unknown mag_status
        # must persist for _MAG_FAULT_DEBOUNCE_POLLS before it is trusted --
        # the BOOT line reports all magnets offline transiently before
        # ENABLE returns ok, so acting on the raw boot value would fault
        # every startup.
        self._mag_faulted = False
        self._mag_fault_streak = 0
        self._feed_mm_at_reset = 0.0
        self._lifetime_stall_count = 0
        self._feed_mm_initialized = False
        self.sensor_enabled = True
        self.min_event_systime = 0.
        self.runout_gcode = gcode_macro.load_template(config, 'runout_gcode', '')
        self.insert_gcode = gcode_macro.load_template(config, 'insert_gcode', '')
        self.stall_gcode = gcode_macro.load_template(config, 'stall_gcode', '')
        self.state = {
            'channel_inserted': False,
            'filament_present': False,
            'motor_running': False,
            'feed_mm': 0.0,
            'mag_status': 'unknown',
            'buffer_pct': None,
            'motor_driving': False,
            'assist_latched': False,
        }

    def cmd_set_sensor(self, gcmd):
        """GCode handler for SET_BMCU_SENSOR CHANNEL=N ENABLE=0|1 [QUIET=1].

        QUIET=1 suppresses the console confirmation, for macros that toggle
        every channel on each tool change.
        """
        enable = gcmd.get_int('ENABLE', minval=0, maxval=1)
        self.sensor_enabled = bool(enable)
        if gcmd.get_int('QUIET', 0, minval=0, maxval=1):
            return
        gcmd.respond_info("BMCU channel %d sensor %s" %
                         (self.channel_id,
                          "enabled" if self.sensor_enabled else "disabled"))


# ---------------------------------------------------------------------------
# BmcuFeeder — top-level extra; single instance per [bmcu_feeder] section
# ---------------------------------------------------------------------------

class BmcuFeeder:
    """Top-level Klipper extra.  One [bmcu_feeder] section per BMCU unit.

    Discovers [bmcu_channel N] sections, opens serial in klippy:connect,
    starts poll timer in klippy:ready, tears down in klippy:disconnect.
    """

    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        # "bmcu_feeder" -> unit None (the default unit);
        # "bmcu_feeder b" -> unit "b".
        self.object_name = config.get_name()
        parts = self.object_name.split(None, 1)
        self.unit = parts[1].strip() if len(parts) > 1 else None
        self.serial_port = config.get('serial')
        # Warn if serial path is bare ttyUSB/ttyACM — unstable across reboots
        if ('ttyUSB' in self.serial_port or 'ttyACM' in self.serial_port) \
                and 'by-path' not in self.serial_port \
                and 'by-id' not in self.serial_port:
            raise config.error(
                "BMCU: serial path must use /dev/serial/by-path/ for stable "
                "device assignment (got: %s)" % self.serial_port)
        self.baud = config.getint('baud', 115200)
        self.poll_interval = config.getfloat('poll_interval', 0.5, minval=0.1)
        # Feed-assist tuning (firmware TUNE). Unset keeps the firmware's
        # defaults; any option set sends all four after every connect,
        # because opening the port reboots the BMCU and resets them.
        tune = [config.getint('assist_pwm_min', None, minval=0, maxval=1000),
                config.getint('assist_pwm_max', None, minval=0, maxval=1000),
                config.getint('assist_kick_pwm', None, minval=0, maxval=1000),
                config.getint('assist_jam_ms', None, minval=0, maxval=60000)]
        if any(v is not None for v in tune):
            self._tune = [d if v is None else v
                          for v, d in zip(tune, _TUNE_DEFAULTS)]
            if self._tune[1] < self._tune[0]:
                raise config.error(
                    "BMCU: assist_pwm_max must be >= assist_pwm_min")
        else:
            self._tune = None
        # Overpush (firmware FILL), sent after every connect like TUNE.
        fill = [config.getint('assist_fill_pct', None, minval=0, maxval=100),
                config.getint('assist_band_hi_pct', None, minval=60,
                              maxval=100)]
        if any(v is not None for v in fill):
            self._fill = [d if v is None else v
                          for v, d in zip(fill, _FILL_DEFAULTS)]
            if self._fill[1] < self._fill[0]:
                raise config.error(
                    "BMCU: assist_band_hi_pct must be >= assist_fill_pct")
        else:
            self._fill = None
        # Buffer-slider calibration kept in the config (BMCU_SAVE_CALIBRATION
        # + SAVE_CONFIG). Sent to the board on connect when it reports cal=0.
        cal_text = config.get('calibration', None)
        try:
            self._calibration = (parse_calibration(cal_text)
                                 if cal_text else None)
        except ValueError as e:
            raise config.error("BMCU: calibration: %s" % e)
        self._cal_capture = None
        self._serial = None
        self._connect_error = None
        self._poll_timer_handle = None
        self._channels = {}      # global channel_id -> BmcuChannel
        self._by_index = {}      # physical connector 0-3 -> BmcuChannel
        self._estimated_print_time = None
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:disconnect",
                                            self._handle_disconnect)
        self.printer.add_object(self.object_name, self)
        # The feeder-wide gcode commands are registered once per printer by
        # the shared registry, which routes CHANNEL=N to the owning unit.
        BmcuRegistry.get(self.printer).add_feeder(self)

    def _unit_label(self):
        return self.unit if self.unit is not None else "default"

    def _discover_channels(self):
        """Return every BmcuChannel object, keyed by global channel id."""
        found = {}
        lookup_objects = getattr(self.printer, 'lookup_objects', None)
        if lookup_objects is not None:
            for name, obj in lookup_objects('bmcu_channel'):
                if isinstance(obj, BmcuChannel):
                    found[obj.channel_id] = obj
        else:
            for i in range(4):
                try:
                    found[i] = self.printer.lookup_object('bmcu_channel %d' % i)
                except Exception:
                    pass
        return found

    def _handle_connect(self):
        """Discover channels and open serial port."""
        # Discover BmcuChannel objects created by load_config_prefix and
        # keep the ones whose `unit` names this feeder.
        for ch_id, ch in sorted(self._discover_channels().items()):
            if getattr(ch, 'unit', None) != self.unit:
                continue
            index = getattr(ch, 'index', ch_id)
            if index in self._by_index:
                raise self.printer.config_error(
                    "BMCU unit %s: [bmcu_channel %d] and [bmcu_channel %d] "
                    "both use connector index %d" % (
                        self._unit_label(), self._by_index[index].channel_id,
                        ch_id, index))
            self._channels[ch_id] = ch
            self._by_index[index] = ch
        if not self._channels:
            raise self.printer.config_error(
                "BMCU unit %s: no [bmcu_channel N] sections found in config"
                % self._unit_label())
        self._register_sensor_commands()
        # Open serial. A missing or silent unit is not fatal: Klipper (and
        # the other units) keep running, this unit stays disconnected and
        # its channel commands are skipped until BMCU_CONNECT succeeds.
        self._connect_error = None
        try:
            serial_obj = BmcuSerial(self.serial_port, self.baud, self.reactor)
            serial_obj.connect()
            self._serial = serial_obj
            self._send_tune()
            self._restore_calibration()
        except Exception as e:
            self._serial = None
            self._connect_error = (
                "BMCU unit %s: cannot open %s (%s) -- running without it; "
                "run BMCU_CONNECT once it is plugged in"
                % (self._unit_label(), self.serial_port, e))
            logging.warning(self._connect_error)

    def _handle_ready(self):
        """Resolve per-channel extruder objects, cache estimated_print_time,
        and start the polling timer.  Must not raise exceptions per Klipper
        spec — any lookup failure disables stall detection for that channel
        rather than propagating.
        """
        self._estimated_print_time = self.printer.lookup_object(
            'mcu').estimated_print_time
        for ch in self._channels.values():
            if ch.extruder is None:
                ch._extruder_obj = None
                ch._stall_enabled = False
                logging.warning(
                    "BMCU ch%d: no extruder configured — stall detection disabled"
                    % ch.channel_id)
                continue
            try:
                ch._extruder_obj = self.printer.lookup_object(ch.extruder)
                ch._stall_enabled = True
            except Exception:
                ch._extruder_obj = None
                ch._stall_enabled = False
                logging.warning(
                    "BMCU ch%d: extruder '%s' not found — stall detection disabled"
                    % (ch.channel_id, ch.extruder))
        for ch in self._channels.values():
            # Deprecated-option notice (E77-A). Ready-time rather than
            # config-time: a config-time log lands only in klippy.log
            # where nobody looks, whereas respond_info at ready surfaces
            # it once in the console, and _handle_ready is already this
            # module's per-channel validation point.
            if ch._deprecated_present:
                msg = (
                    "BMCU ch%d: config option(s) %s are deprecated and "
                    "ignored — remove them from printer.cfg" %
                    (ch.channel_id, ", ".join(ch._deprecated_present)))
                logging.warning(msg)
                self.gcode.respond_info(msg)
            # Reachability (E77-F). Advisory only — never raise from
            # _handle_ready, Klipper forbids it. Skipped entirely when
            # stall detection is disabled for this channel, so an
            # extruder-less channel still logs exactly one warning.
            if ch._stall_enabled:
                rate = ch.min_commanded_mm / ch.stall_timeout_s
                logging.info(
                    "BMCU ch%d: stall detector implied minimum sustained "
                    "extrusion rate %.3f mm/s (min_commanded_mm=%.2f / "
                    "stall_timeout_s=%.1f)" %
                    (ch.channel_id, rate, ch.min_commanded_mm,
                     ch.stall_timeout_s))
                if rate > _STALL_RATE_WARNING_MMS:
                    msg = (
                        "BMCU ch%d: stall detector may never fire at "
                        "typical print rates — implied minimum sustained "
                        "extrusion rate is %.3f mm/s" %
                        (ch.channel_id, rate))
                    logging.warning(msg)
                    self.gcode.respond_info(msg)
        if self._serial is None:
            if self._connect_error:
                self.gcode.respond_info(self._connect_error)
            return
        self._poll_timer_handle = self.reactor.register_timer(
            self._poll_status,
            self.reactor.monotonic() + self.poll_interval)

    def _handle_disconnect(self):
        """Tear down timer and serial connection."""
        if self._poll_timer_handle is not None:
            self.reactor.unregister_timer(self._poll_timer_handle)
            self._poll_timer_handle = None
        if self._serial is not None:
            self._serial.disconnect()
            self._serial = None

    def _cmd_enable(self, gcmd):
        if self._serial is None:
            gcmd.respond_info("BMCU: not connected — run BMCU_CONNECT first")
            return
        self._serial._serial.timeout = 2
        self._serial.send("ENABLE\n")
        resp = self._serial._serial.readline().decode('ascii', errors='replace').strip()
        self._serial._serial.timeout = 0
        gcmd.respond_info("BMCU: ENABLE response: %s" % resp)

    def _cmd_disconnect(self, gcmd):
        """Send DISABLE, stop polling, and release serial port."""
        if self._poll_timer_handle is not None:
            self.reactor.unregister_timer(self._poll_timer_handle)
            self._poll_timer_handle = None
        if self._serial is not None:
            self._serial.send("DISABLE\n")
            _time.sleep(0.2)
            self._serial.disconnect()
            self._serial = None
            gcmd.respond_info("BMCU: disabled and serial port released — safe to flash")
        else:
            gcmd.respond_info("BMCU: already disconnected")

    def _send_tune(self):
        if self._tune is not None and self._serial is not None:
            self._serial.send("TUNE %d %d %d %d\n" % tuple(self._tune))
        if self._fill is not None and self._serial is not None:
            self._serial.send("FILL %d %d\n" % tuple(self._fill))

    def _restore_calibration(self):
        """Board without a calibration (cal=0) and one in the config: stage
        all four channels and save them to the board's flash."""
        if (self._calibration is None or self._serial is None
                or self._serial.cal_loaded):
            return
        for idx in range(4):
            pol, off, vmin, vmax = self._calibration[idx]
            self._serial.send("CAL %d %d %s %s %s\n" % (
                idx, pol, _f32_hex(off), _f32_hex(vmin), _f32_hex(vmax)))
        self._serial.send("CAL save\n")
        logging.info("BMCU unit %s: board has no calibration, restoring the "
                     "one from the config" % self._unit_label())

    def _cmd_save_calibration(self, gcmd):
        """BMCU_SAVE_CALIBRATION [UNIT=]: read the board's buffer-slider
        calibration and stage it as `calibration` in [bmcu_feeder] for
        SAVE_CONFIG. The result shows on the next status poll."""
        if self._serial is None:
            gcmd.respond_info("BMCU unit %s: not connected"
                              % self._unit_label())
            return
        self._cal_capture = {}
        self._serial.send("CAL\n")

    def _handle_cal_line(self, content):
        label = self._unit_label()
        if content == 'CAL saved':
            self._serial.cal_loaded = True
            self.gcode.respond_info(
                "BMCU unit %s: calibration restored from the config" % label)
        elif content == 'CAL none':
            self._cal_capture = None
            self.gcode.respond_info(
                "BMCU unit %s: no calibration on the board; run CALIBRATE "
                "first" % label)
        elif content.startswith('CAL ch=') and self._cal_capture is not None:
            f = dict(kv.split('=', 1) for kv in content.split()[1:])
            self._cal_capture[int(f['ch'])] = (
                int(f['pol']), _hex_f32(f['off']), _hex_f32(f['min']),
                _hex_f32(f['max']))
        elif content == 'CAL end' and self._cal_capture is not None:
            cal, self._cal_capture = self._cal_capture, None
            if sorted(cal) != [0, 1, 2, 3]:
                self.gcode.respond_info(
                    "BMCU unit %s: incomplete calibration reply" % label)
                return
            configfile = self.printer.lookup_object('configfile')
            configfile.set(self.object_name, 'calibration',
                           format_calibration(cal))
            self._calibration = cal
            self.gcode.respond_info(
                "BMCU unit %s: calibration staged for [%s]; run SAVE_CONFIG "
                "to keep it" % (label, self.object_name))

    def _cmd_tune(self, gcmd):
        """BMCU_TUNE [UNIT=] [MIN=] [MAX=] [KICK=] [JAM_MS=] [FILL=]
        [BAND_HI=]: show or set the feed-assist tuning and overpush. Unset
        values keep their last value. The reply shows on the next status
        poll."""
        if self._serial is None:
            gcmd.respond_info("BMCU unit %s: not connected"
                              % self._unit_label())
            return
        names = ('MIN', 'MAX', 'KICK', 'JAM_MS')
        given = [gcmd.get_int(n, None, minval=0,
                              maxval=60000 if n == 'JAM_MS' else 1000)
                 for n in names]
        fill_given = [gcmd.get_int('FILL', None, minval=0, maxval=100),
                      gcmd.get_int('BAND_HI', None, minval=60, maxval=100)]
        if all(v is None for v in given + fill_given):
            self._serial.send("TUNE\n")
            self._serial.send("FILL\n")
            return
        tune = fill = None
        if any(v is not None for v in given):
            base = (self._tune if self._tune is not None
                    else list(_TUNE_DEFAULTS))
            tune = [b if v is None else v for v, b in zip(given, base)]
            if tune[1] < tune[0]:
                raise gcmd.error("BMCU: MAX must be >= MIN")
        if any(v is not None for v in fill_given):
            base = (self._fill if self._fill is not None
                    else list(_FILL_DEFAULTS))
            fill = [b if v is None else v for v, b in zip(fill_given, base)]
            if fill[1] < fill[0]:
                raise gcmd.error("BMCU: BAND_HI must be >= FILL")
        if tune is not None:
            self._tune = tune
            self._serial.send("TUNE %d %d %d %d\n" % tuple(tune))
        if fill is not None:
            self._fill = fill
            self._serial.send("FILL %d %d\n" % tuple(fill))

    def _cmd_connect(self, gcmd):
        """Reconnect serial port and resume polling."""
        if self._serial is not None:
            gcmd.respond_info("BMCU: already connected")
            return
        try:
            self._serial = BmcuSerial(self.serial_port, self.baud, self.reactor)
            self._serial.connect()
            self._send_tune()
            self._restore_calibration()
            self._poll_timer_handle = self.reactor.register_timer(
                self._poll_status,
                self.reactor.monotonic() + self.poll_interval)
            gcmd.respond_info("BMCU: reconnected and polling on %s"
                              % self.serial_port)
        except Exception as e:
            gcmd.respond_info("BMCU: reconnect failed — %s" % str(e))

    def _register_sensor_commands(self):
        """Register per-channel SET_BMCU_SENSOR mux commands.

        Called from _handle_connect after _channels is populated.
        """
        for ch_id, ch in self._channels.items():
            self.gcode.register_mux_command(
                'SET_BMCU_SENSOR', 'CHANNEL', str(ch_id),
                ch.cmd_set_sensor,
                desc="Enable/disable BMCU sensor for channel %d" % ch_id)

    def _cmd_run(self, gcmd):
        ch_id = gcmd.get_int('CHANNEL', minval=0)
        if ch_id not in self._channels:
            gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
            return
        self._serial.send("RUN %d\n" % self._channels[ch_id].index)

    def _cmd_raw(self, gcmd):
        """BMCU_RAW CHANNEL=N [SPEED=0-100] [DIR=FEED|RETRACT] [FORCE=0|1]:
        fixed-speed drive until BMCU_STOP, bypassing feed assist (works on
        empty slots). FEED maps through the motor direction the firmware
        learned. FORCE=1 also drives while the lane's encoder is offline."""
        ch_id = gcmd.get_int('CHANNEL', minval=0)
        speed = gcmd.get_int('SPEED', 50, minval=0, maxval=100)
        direction = str(gcmd.get('DIR', 'FEED')).upper()
        force = gcmd.get_int('FORCE', 0, minval=0, maxval=1)
        if direction not in ('FEED', 'RETRACT'):
            raise gcmd.error(
                "BMCU: DIR must be FEED or RETRACT, got '%s'" % direction)
        if ch_id not in self._channels:
            gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
            return
        self._serial.send("RAW %d %d %s%s\n" % (
            self._channels[ch_id].index, speed, direction,
            " FORCE" if force else ""))

    def _cmd_stop(self, gcmd):
        ch_id = gcmd.get_int('CHANNEL', minval=0)
        if ch_id not in self._channels:
            gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
            return
        self._serial.send("STOP %d\n" % self._channels[ch_id].index)

    def _cmd_reset_feed(self, gcmd):
        ch_id = gcmd.get_int('CHANNEL', default=None, minval=0)
        if ch_id is not None:
            if ch_id not in self._channels:
                gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
                return
            ch = self._channels[ch_id]
            ch._feed_mm_at_reset = ch.state.get('feed_mm', 0.0)
            ch._lifetime_stall_count = 0
            self._reset_activity_tracker(ch)
            gcmd.respond_info("BMCU channel %d feed counter reset" % ch_id)
        else:
            for cid, ch in self._channels.items():
                ch._feed_mm_at_reset = ch.state.get('feed_mm', 0.0)
                ch._lifetime_stall_count = 0
                self._reset_activity_tracker(ch)
            gcmd.respond_info("BMCU all channels feed counter reset")

    def _status_lines(self):
        if self.unit is None:
            lines = ["BMCU Status:"]
        else:
            lines = ["BMCU Status (unit %s%s):" % (
                self.unit, "" if self._serial is not None else ", disconnected")]
        lines.append("%-4s %-8s %-7s %-9s %-8s %-6s" %
                     ("CH", "Filament", "Motor", "Feed(mm)", "Magnet",
                      "Buffer"))
        lines.append("-" * 50)
        for ch_id in sorted(self._channels.keys()):
            s = self._channels[ch_id].state
            buf = s.get('buffer_pct')
            lines.append("%-4d %-8s %-7s %-9.1f %-8s %-6s" % (
                ch_id,
                "present" if s.get('filament_present') else "absent",
                ("latched" if s.get('assist_latched') else
                 "running" if s.get('motor_running') else "stopped"),
                s.get('feed_mm', 0.0),
                s.get('mag_status', '?'),
                "%d%%" % buf if buf is not None else "-",
            ))
        return lines

    def _cmd_status(self, gcmd):
        gcmd.respond_info('\n'.join(self._status_lines()))

    def _poll_status(self, eventtime):
        """Reactor timer callback — drain queued lines, send STATUS query, reschedule."""
        self._drain_lines()
        self._serial.send("STATUS\n")
        if self._serial.failed:
            self._drain_lines()  # report a failed STATUS write
            self._drop_failed_serial()
            return self.reactor.NEVER
        return eventtime + self.poll_interval

    def _drain_lines(self):
        for kind, content in self._serial.get_lines():
            if kind == 'ERROR':
                self._handle_serial_error(content)
            elif content.startswith('STATUS ok'):
                self._dispatch_status_line(content)
            elif content.startswith('CAL '):
                self._handle_cal_line(content)
            elif (content.startswith('TUNE ') or content.startswith('FILL ')
                  or content.startswith('ERR')):
                self.gcode.respond_info(
                    "BMCU unit %s: %s" % (self._unit_label(), content))

    def _drop_failed_serial(self):
        """Mark this unit disconnected after its port died, so channel
        commands are skipped until BMCU_CONNECT reopens it."""
        if self._poll_timer_handle is not None:
            self.reactor.unregister_timer(self._poll_timer_handle)
            self._poll_timer_handle = None
        self._serial.disconnect()
        self._serial = None
        msg = ("BMCU unit %s: serial port lost -- unit disconnected; run "
               "BMCU_CONNECT%s once it is back"
               % (self._unit_label(),
                  "" if self.unit is None else " UNIT=%s" % self.unit))
        logging.warning(msg)
        self.gcode.respond_info(msg)

    def _dispatch_status_line(self, line):
        """Parse a STATUS ok response and update per-channel state dicts."""
        for m in _STATUS_FIELD_RE.finditer(line):
            ch = self._by_index.get(int(m.group(1)))
            if ch is None:
                continue
            old_state = dict(ch.state)
            ch.state.update({
                'channel_inserted': m.group(2) == '1',
                'filament_present': m.group(3) != '0',
                'motor_running':    m.group(4) == '1',
                'feed_mm':          float(m.group(5)),
                'mag_status':       m.group(6),
                # Newer firmware: buffer slider position (0-100, 50 =
                # neutral) and whether the motor is actually being driven.
                'buffer_pct':       int(m.group(7)) if m.group(7) else None,
                'motor_driving':    m.group(8) == '1',
                'assist_latched':   m.group(9) == '1',
            })
            if not ch._feed_mm_initialized:
                ch._feed_mm_at_reset = ch.state['feed_mm']
                ch._feed_mm_initialized = True
            self._check_events(ch, old_state)

    def _stall_eligible(self, ch):
        """Whether the current poll should accumulate into the stall window:
        filament present, the channel sensor enabled, and either the motor
        is running or require_motor_running has been relaxed for a
        passive-encoder setup.

        Reads ch.state and ch.sensor_enabled directly (no old_state
        argument) — sensor_enabled is a channel attribute, never
        snapshotted into old_state.

        ch.sensor_enabled is deliberately included here, a widening beyond
        the literal passive-encoder proposal: sensor_enabled was previously
        consulted only at fire time, so the window kept accumulating while
        the sensor was administratively disabled and could fire off a stale
        window the instant it was re-enabled. On an active channel the
        toolchanger's BMCU_STOP masked that via motor_running; on a passive
        channel nothing masks it, so sensor_enabled becomes the
        passive-mode equivalent of the motor-stop reset.

        not ch._mag_faulted (E77-D, E77-G) folds the encoder-fault gate
        into this SAME local rather than a second, parallel condition at
        the call site — two gating expressions drifting apart is exactly
        how the trailing else went stale in 260821-akv.
        """
        return (ch.state['filament_present'] and ch.sensor_enabled and
                not ch._mag_faulted and
                (ch.state['motor_running'] or not ch.require_motor_running))

    def _check_events(self, ch, old_state):
        now = self.reactor.monotonic()
        # Encoder health is a sensor-liveness fact, not a print event, so it
        # must keep tracking while runout/stall events are debounced by
        # min_event_systime below; it is edge-triggered itself, so it
        # cannot spam.
        self._update_encoder_fault(ch)
        if now < ch.min_event_systime:
            return
        old_fil = old_state.get('filament_present')
        new_fil = ch.state['filament_present']
        if ch.sensor_enabled:
            # Runout: was present, now absent — only during printing
            if old_fil and not new_fil:
                idle_timeout = self.printer.lookup_object('idle_timeout')
                is_printing = idle_timeout.get_status(now)['state'] == 'Printing'
                if is_printing and ch.runout_gcode is not None:
                    ch.min_event_systime = self.reactor.NEVER
                    self.reactor.register_callback(
                        lambda et, c=ch: self._runout_handler(et, c))
            # Insert: was absent, now present — fires unconditionally
            # (user always wants to know filament is back, regardless of print state)
            elif not old_fil and new_fil:
                if ch.insert_gcode is not None:
                    ch.min_event_systime = self.reactor.NEVER
                    self.reactor.register_callback(
                        lambda et, c=ch: self._insert_handler(et, c))

        # --- Stall eligibility transition: re-baseline the activity tracker
        # on a not-eligible -> eligible transition. RETAIN this transition
        # reset rather than relying on the trailing ineligible branch alone:
        # _check_events returns early above while now is below
        # ch.min_event_systime, so a channel that goes ineligible and back
        # inside a suppression window would otherwise resume against a
        # stale _last_movement_time. _stall_eligible_prev exists for
        # exactly that; it is not dead state.
        stall_eligible = self._stall_eligible(ch)
        if stall_eligible and not ch._stall_eligible_prev:
            self._reset_activity_tracker(ch)
        ch._stall_eligible_prev = stall_eligible

        # --- Activity (liveness) stall detection ---
        # Fires when, over the trailing stall_timeout_s, forward commanded
        # extrusion reaches min_commanded_mm while total encoder movement
        # stays under min_measured_mm. Movement is judged as ABSOLUTE
        # displacement from _measured_ref, so a reversal reads as liveness,
        # not as shortfall — no direction-change special-casing is needed.
        # Only FORWARD commanded delta accumulates into
        # _commanded_since_movement, which is the entire retraction
        # tolerance.
        #
        # The elif and the trailing else below both read the SAME
        # stall_eligible local computed above — the else must not fall back
        # to a motor-only condition, or it would wipe the tracker every
        # poll on a passive channel and the require_motor_running
        # relaxation would be inert.
        if not ch._stall_enabled:
            # No extruder configured (no ground truth) — stall detection is
            # disabled entirely for this channel. Runout/insert are unaffected.
            pass
        elif stall_eligible:
            # Hoisted once for the whole arm: ch._stall_enabled is already
            # known true here, so ch._extruder_obj is not None.
            now_print_time = self._estimated_print_time(now)
            commanded_pos = ch._extruder_obj.find_past_position(now_print_time)
            measured_pos = ch.state['feed_mm']
            if ch._measured_ref is None:
                # First sample after a reset — nothing to compare against
                # yet; this poll only establishes the baseline.
                self._take_activity_baseline(ch, now, commanded_pos, measured_pos)
            else:
                commanded_delta = commanded_pos - ch._prev_commanded_pos
                ch._prev_commanded_pos = commanded_pos
                if abs(measured_pos - ch._measured_ref) >= ch.min_measured_mm:
                    # Movement confirmed — the encoder is alive. Re-baseline
                    # from this poll rather than resetting to None, so the
                    # next poll can evaluate immediately.
                    self._take_activity_baseline(ch, now, commanded_pos, measured_pos)
                else:
                    # Retraction handling: only FORWARD commanded movement
                    # accumulates. A pure retraction/travel poll
                    # (commanded_delta <= 0) adds 0, so
                    # _commanded_since_movement stays below
                    # min_commanded_mm and no stall is evaluated.
                    ch._commanded_since_movement += max(commanded_delta, 0.0)
                    if (now - ch._last_movement_time >= ch.stall_timeout_s
                            and ch._commanded_since_movement >= ch.min_commanded_mm
                            and now >= ch.min_event_systime
                            and ch.sensor_enabled):
                        ch._lifetime_stall_count += 1
                        ch.min_event_systime = self.reactor.NEVER
                        ch._stall_commanded_mm = ch._commanded_since_movement
                        ch._stall_stalled_s = now - ch._last_movement_time
                        ch._stall_measured_mm = abs(
                            measured_pos - ch._measured_ref)
                        logging.info(
                            "BMCU ch%d: blockage detected commanded=%.2fmm "
                            "stalled=%.1fs measured=%.2fmm total_stalls=%d" %
                            (ch.channel_id, ch._stall_commanded_mm,
                             ch._stall_stalled_s, ch._stall_measured_mm,
                             ch._lifetime_stall_count))
                        self._reset_activity_tracker(ch)
                        self.reactor.register_callback(
                            lambda et, c=ch: self._stall_handler(et, c))
        else:
            self._reset_activity_tracker(ch)

    def _reset_activity_tracker(self, ch):
        """Clear the activity tracker, to be re-established from scratch on
        the next eligible poll.  Used where the current sample is itself
        untrustworthy or unavailable: the not-eligible-to-eligible
        transition, the trailing ineligible else, and the post-fire reset.
        See _take_activity_baseline for the case where the current sample
        IS trustworthy as a baseline.
        """
        ch._measured_ref = None
        ch._last_movement_time = None
        ch._prev_commanded_pos = None
        ch._commanded_since_movement = 0.0

    def _take_activity_baseline(self, ch, now, commanded_pos, measured_pos):
        """Set the activity tracker baseline directly from the CURRENT
        poll's values — the encoder is confirmed alive (or the tracker is
        being established for the first time) as of this poll.
        """
        ch._measured_ref = measured_pos
        ch._last_movement_time = now
        ch._prev_commanded_pos = commanded_pos
        ch._commanded_since_movement = 0.0

    def _update_encoder_fault(self, ch):
        """Debounced mag_status health check (E77-D). 'ok', 'unknown' and
        empty are healthy -- 'unknown' is the module's own initial value
        and what a channel reports before its first STATUS ok line, so it
        must never count as a fault (treating it as one would disable
        stall detection for every channel that has not yet reported in).
        'low' and 'high' are healthy too: they are the AS5600 magnet-strength
        flags (AGC out of range), the firmware still drives and counts with
        them, and on real BMCU 370C modules every encoder reads 'low' while
        tracking fine -- treating them as faults silently disabled stall
        detection on every lane. Anything else (offline/OFFLINE/...) is
        unhealthy; after _MAG_FAULT_DEBOUNCE_POLLS consecutive unhealthy polls the channel
        is marked faulted, which _stall_eligible folds into the single
        stall_eligible local so a dead encoder cannot masquerade as a jam.
        Lowercasing before comparison is defensive -- the firmware emits
        lowercase today, but the module must not depend on that.
        """
        mag = str(ch.state.get('mag_status', '')).strip().lower()
        if mag in ('ok', 'low', 'high', 'unknown', ''):
            ch._mag_fault_streak = 0
            if ch._mag_faulted:
                ch._mag_faulted = False
                self.reactor.register_callback(
                    lambda et, c=ch: self._encoder_fault_cleared_handler(et, c))
            return
        ch._mag_fault_streak += 1
        if not ch._mag_faulted and ch._mag_fault_streak >= _MAG_FAULT_DEBOUNCE_POLLS:
            ch._mag_faulted = True
            self.reactor.register_callback(
                lambda et, c=ch: self._encoder_fault_handler(et, c))

    def _encoder_fault_handler(self, eventtime, ch):
        mag = ch.state.get('mag_status', 'unknown')
        self.gcode.respond_info(
            "BMCU ch%d: encoder fault — magnet status '%s', blockage "
            "detection suspended (this is a sensor fault, not a jam)" %
            (ch.channel_id, mag))
        self.gcode.respond_info(
            "BMCU_EVENT event=encoder_fault channel=%d mag_status=%s" %
            (ch.channel_id, mag))
        logging.warning(
            "BMCU ch%d: encoder fault — magnet status '%s'" %
            (ch.channel_id, mag))
        if ch.pause_on_encoder_fault:
            pause_resume = self.printer.lookup_object('pause_resume')
            pause_resume.send_pause_command()

    def _encoder_fault_cleared_handler(self, eventtime, ch):
        self.gcode.respond_info(
            "BMCU ch%d: encoder fault cleared — blockage detection resumed"
            % ch.channel_id)
        self.gcode.respond_info(
            "BMCU_EVENT event=encoder_fault_cleared channel=%d" % ch.channel_id)

    def _runout_handler(self, eventtime, ch):
        self.gcode.respond_info(
            "BMCU: filament runout on channel %d — pausing print" % ch.channel_id)
        self.gcode.respond_info(
            "BMCU_EVENT event=runout channel=%d" % ch.channel_id)
        if ch.pause_on_runout:
            pause_resume = self.printer.lookup_object('pause_resume')
            pause_resume.send_pause_command()
        self._exec_gcode(ch, ch.runout_gcode)

    def _insert_handler(self, eventtime, ch):
        self._exec_gcode(ch, ch.insert_gcode)

    def _stall_handler(self, eventtime, ch):
        commanded = ch._stall_commanded_mm
        measured = ch._stall_measured_mm
        stalled_s = ch._stall_stalled_s
        self.gcode.respond_info(
            "BMCU: blockage/stall on channel %d — commanded %.2fmm while "
            "the encoder went %.1fs without exceeding the %.2fmm movement "
            "floor (total_stalls=%d)" %
            (ch.channel_id, commanded, stalled_s, ch.min_measured_mm,
             ch._lifetime_stall_count))
        self.gcode.respond_info(
            "BMCU_EVENT event=stall channel=%d commanded_mm=%.2f "
            "measured_mm=%.2f stalled_s=%.1f total_stalls=%d" %
            (ch.channel_id, commanded, measured, stalled_s,
             ch._lifetime_stall_count))
        # Pause BEFORE the gcode template runs — _exec_gcode swallows
        # template exceptions, so the pause must not be downstream of the
        # user's (possibly broken or empty) stall_gcode.
        if ch.pause_on_stall:
            pause_resume = self.printer.lookup_object('pause_resume')
            pause_resume.send_pause_command()
        self._exec_gcode(ch, ch.stall_gcode)

    def _exec_gcode(self, ch, template):
        try:
            self.gcode.run_script("" + template.render() + "\nM400")
        except Exception:
            logging.exception("BMCU: script error on channel %d" % ch.channel_id)
        ch.min_event_systime = self.reactor.monotonic() + ch.event_delay

    def _handle_serial_error(self, msg):
        logging.error("BMCU serial error: %s" % msg)
        self.gcode.respond_info(
            "BMCU: serial error — interrupting print for running channels: %s" % msg)
        self.gcode.respond_info(
            "BMCU_EVENT event=serial_error msg=%s" % msg)
        for ch in self._channels.values():
            if ch.state.get('motor_running') and ch.sensor_enabled:
                self.reactor.register_callback(
                    lambda et, c=ch: self._runout_handler(et, c))

    def get_status(self, eventtime):
        """Return a new dict each call for Moonraker change detection."""
        return {
            'unit': self.unit,
            'connected': self._serial is not None,
            'channels': self._channel_status(eventtime),
        }

    def _channel_status(self, eventtime):
        """Per-channel status dicts keyed by global channel id (string)."""
        return {
            str(ch_id): {
                'filament_present': bool(
                    ch.state.get('filament_present', False)),
                'motor_running': bool(ch.state.get('motor_running', False)),
                'feed_mm': float(ch.state.get('feed_mm', 0.0)),
                'mag_status': str(ch.state.get('mag_status', 'unknown')),
                'sensor_enabled': bool(ch.sensor_enabled),
                'feed_mm_since_reset': float(
                    ch.state.get('feed_mm', 0.0) - ch._feed_mm_at_reset),
                'stall_count': int(ch._lifetime_stall_count),
                'stall_min_rate_mms': float(
                    ch.min_commanded_mm / ch.stall_timeout_s),
                'seconds_since_movement': float(
                    eventtime - ch._last_movement_time)
                    if ch._last_movement_time is not None else 0.0,
                'commanded_since_movement': float(
                    ch._commanded_since_movement),
                'encoder_fault': bool(ch._mag_faulted),
                'buffer_pct': ch.state.get('buffer_pct'),
                'motor_driving': bool(ch.state.get('motor_driving', False)),
                'assist_latched': bool(ch.state.get('assist_latched', False)),
                'unit': ch.unit,
                'index': int(ch.index),
            }
            for ch_id, ch in self._channels.items()
        }


# ---------------------------------------------------------------------------
# BmcuRegistry -- one per printer; owns the feeder-wide gcode commands
# ---------------------------------------------------------------------------

class BmcuRegistry:
    """Shared by every [bmcu_feeder] / [bmcu_feeder NAME] section.

    Klipper rejects registering the same gcode command twice, so the
    feeder-wide commands are registered exactly once here and routed:
    CHANNEL=N goes to whichever unit owns global channel N; commands
    without CHANNEL apply to every unit (or to UNIT=name when given).

    Exposed to Moonraker as printer.bmcu with every unit's channels merged.
    """

    OBJECT_NAME = 'bmcu'

    @classmethod
    def get(cls, printer):
        try:
            return printer.lookup_object(cls.OBJECT_NAME)
        except Exception:
            reg = cls(printer)
            printer.add_object(cls.OBJECT_NAME, reg)
            return reg

    def __init__(self, printer):
        self.printer = printer
        self.gcode = printer.lookup_object('gcode')
        self.feeders = []
        self._register_commands()
        printer.register_event_handler("klippy:connect", self._handle_connect)

    def add_feeder(self, feeder):
        for other in self.feeders:
            if other.unit == feeder.unit:
                raise self.printer.config_error(
                    "BMCU: unit %s defined twice" % feeder._unit_label())
        self.feeders.append(feeder)

    def _handle_connect(self):
        # Verify every channel's `unit` names a defined feeder.
        if not self.feeders:
            return
        units = set(f.unit for f in self.feeders)
        for ch_id, ch in self.feeders[0]._discover_channels().items():
            if getattr(ch, 'unit', None) not in units:
                raise self.printer.config_error(
                    "BMCU: [bmcu_channel %d] has unit: %s but no "
                    "[bmcu_feeder %s] section exists" % (ch_id, ch.unit, ch.unit))

    def _register_commands(self):
        reg = self.gcode.register_command
        reg('BMCU_RUN', self._route('_cmd_run'),
            desc="Start BMCU feed assist on a channel: BMCU_RUN CHANNEL=0")
        reg('BMCU_RAW', self._route('_cmd_raw'),
            desc="Drive a BMCU lane at a fixed speed until BMCU_STOP:"
                 " BMCU_RAW CHANNEL=0 [SPEED=50] [DIR=FEED|RETRACT] [FORCE=0|1]")
        reg('BMCU_STOP', self._route('_cmd_stop'),
            desc="Stop BMCU feed assist or raw drive: BMCU_STOP CHANNEL=0")
        reg('BMCU_RESET_FEED', self._cmd_reset_feed,
            desc="Reset BMCU feed distance counter: BMCU_RESET_FEED [CHANNEL=0]")
        reg('BMCU_STATUS', self._cmd_status,
            desc="Print per-channel BMCU status table")
        reg('BMCU_ENABLE', self._per_unit('_cmd_enable'),
            desc="Send ENABLE to BMCU firmware (init hardware) [UNIT=name]")
        reg('BMCU_DISCONNECT', self._per_unit('_cmd_disconnect'),
            desc="Disconnect BMCU serial port (for flashing) [UNIT=name]")
        reg('BMCU_TUNE', self._per_unit('_cmd_tune'),
            desc="Show or set BMCU feed-assist tuning [UNIT=name] [MIN=0-1000]"
                 " [MAX=0-1000] [KICK=0-1000] [JAM_MS=0-60000]"
                 " [FILL=0-100] [BAND_HI=60-100]")
        reg('BMCU_SAVE_CALIBRATION', self._per_unit('_cmd_save_calibration'),
            desc="Store the board's buffer calibration in the config for "
                 "SAVE_CONFIG [UNIT=name]")
        reg('BMCU_CONNECT', self._per_unit('_cmd_connect'),
            desc="Reconnect BMCU serial port after flashing [UNIT=name]")

    def owner(self, ch_id):
        for f in self.feeders:
            if ch_id in f._channels:
                return f
        return None

    def _route(self, method):
        def handler(gcmd):
            ch_id = gcmd.get_int('CHANNEL', minval=0)
            feeder = self.owner(ch_id)
            if feeder is None:
                gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
                return
            if feeder._serial is None:
                # Warn and skip rather than error: tool-change macros call
                # BMCU_RUN/BMCU_STOP, and a missing unit must not abort them.
                gcmd.respond_info("BMCU unit %s is disconnected -- command "
                                  "skipped" % feeder._unit_label())
                return
            getattr(feeder, method)(gcmd)
        return handler

    def _select_units(self, gcmd):
        unit = gcmd.get('UNIT', None)
        if unit is None:
            return list(self.feeders)
        if unit.lower() == 'default':
            unit = None
        sel = [f for f in self.feeders if f.unit == unit]
        if not sel:
            raise gcmd.error("BMCU: unknown UNIT=%s" % unit)
        return sel

    def _per_unit(self, method):
        def handler(gcmd):
            for f in self._select_units(gcmd):
                getattr(f, method)(gcmd)
        return handler

    def _cmd_reset_feed(self, gcmd):
        ch_id = gcmd.get_int('CHANNEL', default=None, minval=0)
        if ch_id is not None:
            feeder = self.owner(ch_id)
            if feeder is None:
                gcmd.respond_info("BMCU: channel %d not configured" % ch_id)
                return
            feeder._cmd_reset_feed(gcmd)
            return
        for f in self.feeders:
            f._cmd_reset_feed(gcmd)

    def _cmd_status(self, gcmd):
        out = []
        for f in self._select_units(gcmd):
            out.extend(f._status_lines())
        gcmd.respond_info('\n'.join(out))

    def get_status(self, eventtime):
        channels = {}
        for f in self.feeders:
            channels.update(f._channel_status(eventtime))
        return {
            'units': [f.unit if f.unit is not None else 'default'
                      for f in self.feeders],
            'channels': channels,
        }


# ---------------------------------------------------------------------------
# Module entry points (called by Klipper config system)
# ---------------------------------------------------------------------------

def load_config(config):
    """[bmcu_feeder] -- the default (unnamed) unit."""
    return BmcuFeeder(config)

def load_config_prefix(config):
    """[bmcu_feeder NAME] -- an additional named unit.

    [bmcu_channel N] is handled by bmcu_channel.py; the BmcuChannel branch
    is kept for configs/tests that route channel sections here directly.
    """
    if config.get_name().split()[0] == 'bmcu_feeder':
        return BmcuFeeder(config)
    return BmcuChannel(config)
