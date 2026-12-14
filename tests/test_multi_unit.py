"""
Multi-unit support: several [bmcu_feeder NAME] sections on one printer,
[bmcu_channel N] with global ids mapped to (unit, index).
"""

import pytest

from klippy.extras.bmcu_feeder import (BmcuFeeder, BmcuChannel, BmcuRegistry,
                                       load_config, load_config_prefix)
from tests.conftest import (MockSerial, MockConfig, MockPrinter, MockGcmd,
                            MockIdleTimeout, MockPauseResume)

SER_A = '/dev/serial/by-path/platform-a-port0'
SER_B = '/dev/serial/by-path/platform-b-port0'


def _cfg(printer, name, params):
    c = MockConfig(params, name=name)
    c.printer = printer
    return c


def _build(monkeypatch, channels, feeders=(('a', SER_A), ('b', SER_B)),
           feeder_params=None):
    """channels: {global_id: {params}}; feeders: (unit or None, serial);
    feeder_params: {unit: {extra [bmcu_feeder] options}}."""
    printer = MockPrinter()
    printer._objects['idle_timeout'] = MockIdleTimeout()
    printer._objects['pause_resume'] = MockPauseResume()
    serials = {}

    def mock_serial_cls():
        ms = MockSerial()
        serials.setdefault('_order', []).append(ms)
        return ms

    monkeypatch.setattr('klippy.extras.bmcu_feeder.serial.Serial',
                        mock_serial_cls)
    fs = {}
    for unit, port in feeders:
        name = 'bmcu_feeder' if unit is None else 'bmcu_feeder %s' % unit
        params = {'serial': port}
        params.update((feeder_params or {}).get(unit, {}))
        cfg = _cfg(printer, name, params)
        fs[unit] = (load_config if unit is None else load_config_prefix)(cfg)
    for ch_id, params in channels.items():
        name = 'bmcu_channel %d' % ch_id
        printer.add_object(name, BmcuChannel(_cfg(printer, name, params)))
    return printer, fs, serials


def _connect(printer):
    for cb in printer._event_handlers.get('klippy:connect', []):
        cb()


def _serial_of(feeder):
    return feeder._serial._serial


SIX = {
    0: {'unit': 'a', 'index': 0}, 1: {'unit': 'a', 'index': 1},
    2: {'unit': 'a', 'index': 2}, 3: {'unit': 'a', 'index': 3},
    4: {'unit': 'b', 'index': 0}, 5: {'unit': 'b', 'index': 1},
}


class TestMultiUnit:

    def test_named_feeder_object_names(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        assert printer.lookup_object('bmcu_feeder a') is fs['a']
        assert printer.lookup_object('bmcu_feeder b') is fs['b']
        assert isinstance(printer.lookup_object('bmcu'), BmcuRegistry)
        assert fs['a'].unit == 'a' and fs['b'].unit == 'b'

    def test_channels_split_by_unit(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        assert sorted(fs['a']._channels) == [0, 1, 2, 3]
        assert sorted(fs['b']._channels) == [4, 5]
        assert fs['b']._by_index[0].channel_id == 4

    def test_run_routes_to_owner_with_physical_index(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa, sb = _serial_of(fs['a']), _serial_of(fs['b'])
        sa._written = sb._written = b""
        run = printer.lookup_object('gcode')._commands['BMCU_RUN']
        run(MockGcmd({'CHANNEL': 5}))
        assert sb._written == b"RUN 1\n"
        assert sa._written == b""
        run(MockGcmd({'CHANNEL': 2}))
        assert sa._written == b"RUN 2\n"

    def test_raw_routes_with_physical_index(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa, sb = _serial_of(fs['a']), _serial_of(fs['b'])
        sa._written = sb._written = b""
        printer.lookup_object('gcode')._commands['BMCU_RAW'](
            MockGcmd({'CHANNEL': 5}))
        assert sb._written == b"RAW 1 50 FEED\n"
        assert sa._written == b""

    def test_unconfigured_channel_reports(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        gcmd = MockGcmd({'CHANNEL': 7})
        printer.lookup_object('gcode')._commands['BMCU_STOP'](gcmd)
        assert "not configured" in gcmd._responses[0]

    def test_status_line_maps_index_to_global_channel(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        fs['b']._dispatch_status_line(
            "STATUS ok ch=0 ins=1 fil=1 mot=0 spd=0 dir=FWD mm=12.5 mag=ok "
            "ch=1 ins=1 fil=0 mot=0 spd=0 dir=FWD mm=0.0 mag=ok")
        ch4 = printer.lookup_object('bmcu_channel 4')
        ch0 = printer.lookup_object('bmcu_channel 0')
        assert ch4.state['filament_present'] is True
        assert ch4.state['feed_mm'] == 12.5
        assert ch0.state['filament_present'] is False

    def test_registry_status_merges_units(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        st = printer.lookup_object('bmcu').get_status(0.)
        assert sorted(st['channels'], key=int) == ['0', '1', '2', '3', '4', '5']
        assert st['channels']['4']['unit'] == 'b'
        assert st['channels']['4']['index'] == 0
        assert st['units'] == ['a', 'b']

    def test_status_command_lists_all_units(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        gcmd = MockGcmd({})
        printer.lookup_object('gcode')._commands['BMCU_STATUS'](gcmd)
        out = gcmd._responses[0]
        assert "unit a" in out and "unit b" in out

    def test_disconnect_single_unit(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        monkeypatch.setattr('klippy.extras.bmcu_feeder._time.sleep',
                            lambda s: None)
        gcmd = MockGcmd({'UNIT': 'b'})
        printer.lookup_object('gcode')._commands['BMCU_DISCONNECT'](gcmd)
        assert fs['b']._serial is None
        assert fs['a']._serial is not None
        run = printer.lookup_object('gcode')._commands['BMCU_RUN']
        gcmd = MockGcmd({'CHANNEL': 4})
        run(gcmd)
        assert "disconnected" in gcmd._responses[0]

    def test_duplicate_index_in_unit_rejected(self, monkeypatch):
        chans = {0: {'unit': 'a', 'index': 0}, 1: {'unit': 'a', 'index': 0}}
        printer, fs, _ = _build(monkeypatch, chans, feeders=(('a', SER_A),))
        with pytest.raises(Exception, match="connector index 0"):
            fs['a']._handle_connect()

    def test_unknown_unit_rejected(self, monkeypatch):
        chans = {0: {'unit': 'a'}, 4: {'unit': 'c', 'index': 0}}
        printer, fs, _ = _build(monkeypatch, chans, feeders=(('a', SER_A),))
        with pytest.raises(Exception, match="bmcu_feeder c"):
            printer.lookup_object('bmcu')._handle_connect()

    def test_high_channel_requires_index(self, monkeypatch):
        printer = MockPrinter()
        with pytest.raises(Exception):
            BmcuChannel(_cfg(printer, 'bmcu_channel 4', {'unit': 'b'}))

    def test_duplicate_unit_rejected(self, monkeypatch):
        with pytest.raises(Exception, match="defined twice"):
            _build(monkeypatch, {}, feeders=(('a', SER_A), ('a', SER_B)))

    def test_default_unit_unchanged(self, monkeypatch):
        """Single unnamed unit: channels without unit/index behave as before."""
        chans = {0: {}, 2: {}}
        printer, fs, _ = _build(monkeypatch, chans, feeders=((None, SER_A),))
        _connect(printer)
        f = fs[None]
        assert printer.lookup_object('bmcu_feeder') is f
        assert sorted(f._channels) == [0, 2]
        s = _serial_of(f)
        s._written = b""
        printer.lookup_object('gcode')._commands['BMCU_RUN'](MockGcmd({'CHANNEL': 2}))
        assert s._written == b"RUN 2\n"
        st = f.get_status(0.)
        assert set(st['channels']) == {'0', '2'}


class TestSetSensorQuiet:

    def test_quiet_suppresses_confirmation(self):
        ch = BmcuChannel(_cfg(MockPrinter(), 'bmcu_channel 0', {}))
        gcmd = MockGcmd({'ENABLE': 0, 'QUIET': 1})
        ch.cmd_set_sensor(gcmd)
        assert ch.sensor_enabled is False
        assert gcmd._responses == []

    def test_default_still_confirms(self):
        ch = BmcuChannel(_cfg(MockPrinter(), 'bmcu_channel 0', {}))
        gcmd = MockGcmd({'ENABLE': 1})
        ch.cmd_set_sensor(gcmd)
        assert ch.sensor_enabled is True
        assert "enabled" in gcmd._responses[0]


class TestFeedAssistFirmwareFields:

    def test_buffer_and_drive_fields_parsed(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        for cb in printer._event_handlers.get('klippy:ready', []):
            cb()
        fs['a']._dispatch_status_line(
            "STATUS ok ch=0 ins=1 fil=1 mot=1 spd=0 dir=FWD mm=3.2 mag=low "
            "buf=63 drv=1 ch=1 ins=1 fil=1 mot=0 spd=0 dir=FWD mm=0.0 "
            "mag=ok buf=50 drv=0")
        st = printer.lookup_object('bmcu').get_status(0.)['channels']
        assert st['0']['buffer_pct'] == 63
        assert st['0']['motor_driving'] is True
        assert st['0']['motor_running'] is True
        assert st['1']['buffer_pct'] == 50
        assert st['1']['motor_driving'] is False

    def test_current_firmware_line_without_spd_dir(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        for cb in printer._event_handlers.get('klippy:ready', []):
            cb()
        fs['a']._dispatch_status_line(
            "STATUS ok ch=0 ins=1 fil=1 mot=1 mm=4.5 mag=low buf=40 drv=0 "
            "lat=1 ch=1 ins=1 fil=0 mot=0 mm=0.0 mag=offline buf=50 drv=0 lat=0")
        st = printer.lookup_object('bmcu').get_status(0.)['channels']
        assert st['0']['feed_mm'] == 4.5
        assert st['0']['mag_status'] == 'low'
        assert st['0']['buffer_pct'] == 40
        assert st['0']['assist_latched'] is True
        assert st['1']['mag_status'] == 'offline'
        assert st['1']['filament_present'] is False

    def test_old_firmware_line_still_parses(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        fs['a']._dispatch_status_line(
            "STATUS ok ch=0 ins=1 fil=1 mot=0 spd=0 dir=FWD mm=1.0 mag=ok")
        st = printer.lookup_object('bmcu').get_status(0.)['channels']
        assert st['0']['buffer_pct'] is None
        assert st['0']['filament_present'] is True


class TestMissingUnit:
    """A unit whose port cannot be opened only warns: Klipper and the
    other units keep running, and its channel commands are skipped."""

    def _build_b_missing(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        orig_open = MockSerial.open

        def open_or_fail(self):
            if self.port == SER_B:
                raise OSError(2, "No such file or directory")
            return orig_open(self)

        monkeypatch.setattr(MockSerial, 'open', open_or_fail, raising=False)
        monkeypatch.setattr('klippy.extras.bmcu_feeder._time.sleep',
                            lambda t: None)
        _connect(printer)
        return printer, fs

    def test_missing_unit_warns_instead_of_failing(self, monkeypatch):
        printer, fs = self._build_b_missing(monkeypatch)
        assert fs['a']._serial is not None
        assert fs['b']._serial is None
        assert "cannot open" in fs['b']._connect_error
        for cb in printer._event_handlers.get('klippy:ready', []):
            cb()
        assert fs['b']._poll_timer_handle is None
        assert fs['a']._poll_timer_handle is not None

    def test_commands_on_missing_unit_are_skipped(self, monkeypatch):
        printer, fs = self._build_b_missing(monkeypatch)
        sa = _serial_of(fs['a'])
        sa._written = b""
        gcode = printer.lookup_object('gcode')
        gcmd = MockGcmd({'CHANNEL': 4})
        gcode._commands['BMCU_RUN'](gcmd)
        assert "disconnected" in gcmd._responses[0]
        gcode._commands['BMCU_RUN'](MockGcmd({'CHANNEL': 1}))
        assert sa._written == b"RUN 1\n"


class TestTune:
    """BMCU_TUNE and the assist_* options drive the firmware TUNE command."""

    def _tune(self, printer, params):
        printer.lookup_object('gcode')._commands['BMCU_TUNE'](
            MockGcmd(params))

    def test_no_options_sends_nothing_on_connect(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        assert b"TUNE" not in _serial_of(fs['a'])._written
        assert fs['a']._tune is None

    def test_options_sent_after_connect_with_defaults_filled(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX,
                                feeder_params={'a': {'assist_pwm_min': 650}})
        _connect(printer)
        assert b"TUNE 650 1000 1000 3000\n" in _serial_of(fs['a'])._written
        assert b"TUNE" not in _serial_of(fs['b'])._written

    def test_bare_command_queries_every_unit(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa, sb = _serial_of(fs['a']), _serial_of(fs['b'])
        sa._written = sb._written = b""
        self._tune(printer, {})
        assert sa._written == b"TUNE\nFILL\n" and sb._written == b"TUNE\nFILL\n"

    def test_partial_set_keeps_other_values(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa, sb = _serial_of(fs['a']), _serial_of(fs['b'])
        sa._written = sb._written = b""
        self._tune(printer, {'UNIT': 'b', 'MIN': 800})
        assert sb._written == b"TUNE 800 1000 1000 3000\n"
        assert sa._written == b""
        sb._written = b""
        self._tune(printer, {'UNIT': 'b', 'JAM_MS': 5000})
        assert sb._written == b"TUNE 800 1000 1000 5000\n"

    def test_reply_is_shown(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        shown = []
        monkeypatch.setattr(fs['a'].gcode, 'respond_info', shown.append,
                            raising=False)
        monkeypatch.setattr(fs['a']._serial, 'get_lines',
                            lambda: [('LINE', 'TUNE ok min=700 max=1000 kick=1000 jam=3000')])
        fs['a']._drain_lines()
        assert any('TUNE ok min=700' in m for m in shown)

    def test_fill_options_sent_after_connect(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX,
                                feeder_params={'a': {'assist_fill_pct': 70}})
        _connect(printer)
        written = _serial_of(fs['a'])._written
        assert b"FILL 70 90\n" in written
        assert b"TUNE" not in written
        assert b"FILL" not in _serial_of(fs['b'])._written

    def test_fill_set_sends_only_fill(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa = _serial_of(fs['a'])
        sa._written = b""
        self._tune(printer, {'UNIT': 'a', 'FILL': 80})
        assert sa._written == b"FILL 80 90\n"
        sa._written = b""
        self._tune(printer, {'UNIT': 'a', 'BAND_HI': 95, 'MIN': 750})
        assert sa._written == b"TUNE 750 1000 1000 3000\nFILL 80 95\n"

    def test_fill_above_band_hi_rejected(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        sa = _serial_of(fs['a'])
        sa._written = b""
        with pytest.raises(Exception):
            self._tune(printer, {'UNIT': 'a', 'FILL': 95, 'BAND_HI': 90})
        assert sa._written == b""

    def test_fill_reply_is_shown(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        _connect(printer)
        shown = []
        monkeypatch.setattr(fs['a'].gcode, 'respond_info', shown.append,
                            raising=False)
        monkeypatch.setattr(fs['a']._serial, 'get_lines',
                            lambda: [('LINE', 'FILL ok fill=75 band_hi=90')])
        fs['a']._drain_lines()
        assert any('FILL ok fill=75' in m for m in shown)


CAL_TEXT = """
0: 1 0.0125 0.25 3.0
1: -1 -0.5 0.3125 2.75
2: 1 0 0.5 2.5
3: 1 1.5 0.125 3.125"""


class FakeConfigfile:
    def __init__(self):
        self.saved = {}

    def set(self, section, option, value):
        self.saved[(section, option)] = value


class TestCalibration:
    """The board's slider calibration round-trips through the config."""

    def _enable(self, cal):
        def patch(ms):
            ms._readline_queue = [b"", ("ENABLE ok fil=1011 mag=low/low/low/low cal=%d\n" % cal).encode()]
        return patch

    def _build_cal(self, monkeypatch, cal_flag, params=None):
        orig = MockSerial.__init__

        def init(ms, *a, **k):
            orig(ms, *a, **k)
            self._enable(cal_flag)(ms)
        monkeypatch.setattr(MockSerial, '__init__', init)
        return _build(monkeypatch, SIX, feeder_params=params)

    def test_parse_and_format_round_trip(self):
        from klippy.extras.bmcu_feeder import (parse_calibration,
                                               format_calibration)
        cal = parse_calibration(CAL_TEXT)
        assert cal[1] == (-1, -0.5, 0.3125, 2.75)
        assert parse_calibration(format_calibration(cal)) == cal

    def test_bad_option_is_config_error(self, monkeypatch):
        with pytest.raises(Exception):
            _build(monkeypatch, SIX,
                   feeder_params={'a': {'calibration': "0: 1 0 1 2"}})

    def test_restored_when_board_has_none(self, monkeypatch):
        printer, fs, _ = self._build_cal(
            monkeypatch, 0, {'a': {'calibration': CAL_TEXT}})
        _connect(printer)
        written = _serial_of(fs['a'])._written
        assert b"CAL 1 -1 bf000000 3ea00000 40300000\n" in written
        assert written.endswith(b"CAL save\n")
        assert b"CAL" not in _serial_of(fs['b'])._written

    def test_not_restored_when_board_is_calibrated(self, monkeypatch):
        printer, fs, _ = self._build_cal(
            monkeypatch, 1, {'a': {'calibration': CAL_TEXT}})
        _connect(printer)
        assert b"CAL" not in _serial_of(fs['a'])._written

    def test_save_stages_config(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        cf = FakeConfigfile()
        printer._objects['configfile'] = cf
        _connect(printer)
        a = fs['a']
        _serial_of(a)._written = b""
        printer.lookup_object('gcode')._commands['BMCU_SAVE_CALIBRATION'](
            MockGcmd({'UNIT': 'a'}))
        assert _serial_of(a)._written == b"CAL\n"
        lines = [('LINE', 'CAL ch=%d pol=%d off=%s min=%s max=%s' % (
                     i, -1 if i == 1 else 1, '3c4ccccd', '3e800000', '40400000'))
                 for i in range(4)] + [('LINE', 'CAL end')]
        monkeypatch.setattr(a._serial, 'get_lines', lambda: lines)
        a._drain_lines()
        text = cf.saved[('bmcu_feeder a', 'calibration')]
        assert text.splitlines()[2] == "1: -1 0.0125000002 0.25 3"
        from klippy.extras.bmcu_feeder import parse_calibration
        assert parse_calibration(text)[1][0] == -1
        assert any('SAVE_CONFIG' in m
                   for m in printer.lookup_object('gcode')._responses)

    def test_unrequested_reply_does_not_stage(self, monkeypatch):
        printer, fs, _ = _build(monkeypatch, SIX)
        cf = FakeConfigfile()
        printer._objects['configfile'] = cf
        _connect(printer)
        a = fs['a']
        monkeypatch.setattr(a._serial, 'get_lines', lambda: [
            ('LINE', 'CAL ch=0 pol=1 off=0 min=0 max=3f800000'),
            ('LINE', 'CAL end')])
        a._drain_lines()
        assert cf.saved == {}
