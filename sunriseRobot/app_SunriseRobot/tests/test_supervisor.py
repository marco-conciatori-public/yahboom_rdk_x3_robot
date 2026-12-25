"""
Tests for the supervisor's shutdown of the whole robot (supervisor/supervisor.py): the button gesture (both body
buttons held together) and power_off(), which tells the clients (the Jetson follows) before powering off. And its
Wi-Fi commands: slow, so they must not block the connection, nor ever print the password.

Wrong, these fail at the worst moment: the robot does not shut down when asked, shuts down on a short press, or the
RDK X3 goes down without telling the Jetson, whose SD card then loses power mid-write.

Needs yaml. psutil, which only reads the system stats, becomes a stub where it is not installed (it is on the
robot). Nothing is powered off: the command runner is replaced. Run it with
    python3 -m pytest tests/test_supervisor.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import os
import sys
import time
import types
import threading
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

try:
    import psutil  # noqa: F401
    _psutil_missing = False
except ImportError:
    sys.modules['psutil'] = types.ModuleType('psutil')
    sys.modules['psutil'].cpu_percent = lambda interval=None: 0.0
    _psutil_missing = True

from robot_link import panel  # noqa: E402
from supervisor import supervisor  # noqa: E402

if _psutil_missing:  # left in place, the stub would reach the tests collected after this one
    del sys.modules['psutil']

HOLD_TIME = 5.0
TOLERANCE = 0.15
STEP_MS = 50
STEP = STEP_MS / 1000


# ----------------------------------------------------------------------------------------------------------
# ButtonChordTimer / ShutdownButtons
# ----------------------------------------------------------------------------------------------------------

def _feed(timer, samples, start=0.0):
    """Feed (all_pressed, seconds) runs, one sample every STEP; returns the times at which the timer fired."""
    fired = []
    step = 0  # times from an integer count, not by adding STEP up, which drifts (5.05 instead of 5.0)
    for pressed, seconds in samples:
        for _ in range(round(seconds / STEP)):
            now = start + step * STEP_MS / 1000
            if timer.update(pressed, now):
                fired.append(round(now, 2))
            step += 1
    return fired


def _timer():
    return supervisor.ButtonChordTimer(hold_time=HOLD_TIME, release_tolerance=TOLERANCE)


def test_fires_once_after_the_hold_time():
    assert _feed(_timer(), [(False, 1), (True, 10)]) == [1.0 + HOLD_TIME]


def test_a_shorter_hold_does_not_fire():
    assert _feed(_timer(), [(True, HOLD_TIME - 0.5), (False, 1), (True, HOLD_TIME - 0.5)]) == []


def test_a_short_release_does_not_restart_the_count():
    # contact bounce / a finger slipping for 0.1 s at 3 s
    assert _feed(_timer(), [(True, 3), (False, 0.1), (True, 3)]) == [HOLD_TIME]


def test_a_real_release_restarts_the_count():
    assert _feed(_timer(), [(True, 3), (False, 0.5), (True, 3)]) == []


def test_fires_again_only_after_a_full_release():
    fired = _feed(_timer(), [(True, 8), (False, 0.1), (True, 8), (False, 1), (True, 6)])
    assert fired == [HOLD_TIME, 17.1 + HOLD_TIME]


class FakePins:
    def __init__(self):
        self.pressed = False

    def all_pressed(self):
        return self.pressed


def test_shutdown_buttons_call_on_held():
    calls = []
    pins = FakePins()
    buttons = supervisor.ShutdownButtons(on_held=lambda: calls.append('held'), board_pins=[16, 18],
                                         hold_time=HOLD_TIME, poll_interval=STEP, release_tolerance=TOLERANCE,
                                         pins=pins)
    buttons.poll(0.0)
    pins.pressed = True
    for step in range(200):
        buttons.poll(1.0 + step * STEP)
    assert calls == ['held']


def test_buttons_turned_off_start_no_gesture(monkeypatch):
    # enabled: false in robot_buttons.yaml turns the gesture off too: one switch for both buttons
    started = []

    class FakeShutdownButtons:
        def __init__(self, **kwargs):
            started.append(kwargs['board_pins'])

        def run(self):
            pass

    monkeypatch.setattr(supervisor, 'ShutdownButtons', FakeShutdownButtons)
    sup = supervisor.Supervisor(verbose=0)
    sup.buttons_enabled = False
    sup.start_shutdown_buttons()
    assert started == []
    sup.buttons_enabled = True
    sup.start_shutdown_buttons()
    assert len(started) == 1


# ----------------------------------------------------------------------------------------------------------
# SysfsInputPins (against a fake /sys/class/gpio)
# ----------------------------------------------------------------------------------------------------------

def _sysfs_pins(monkeypatch, tmp_path, levels):
    monkeypatch.setattr(supervisor, 'SYSFS_GPIO', str(tmp_path))
    monkeypatch.setattr(supervisor.SysfsInputPins, 'EXPORT_TIMEOUT', 0.0)
    for gpio_id, level in levels.items():
        folder = tmp_path / f'gpio{gpio_id}'
        folder.mkdir()
        (folder / 'value').write_text(f'{level}\n')
    pins = supervisor.SysfsInputPins.__new__(supervisor.SysfsInputPins)  # no Hobot.GPIO off the robot
    pins.gpio_ids = ['27', '22']
    return pins


def test_pins_pressed_only_when_all_read_0(monkeypatch, tmp_path):
    pins = _sysfs_pins(monkeypatch, tmp_path, {'27': 0, '22': 1})
    assert not pins.all_pressed()
    (tmp_path / 'gpio22' / 'value').write_text('0\n')
    assert pins.all_pressed()


def test_pin_taken_away_is_exported_again(monkeypatch, tmp_path):
    # the main app unexported it (GPIO.cleanup): not pressed, and exported again for the next reading
    pins = _sysfs_pins(monkeypatch, tmp_path, {'27': 0})
    assert not pins.all_pressed()
    assert (tmp_path / 'export').read_text() == '22'


def test_existing_pin_is_not_exported_again(monkeypatch, tmp_path):
    _sysfs_pins(monkeypatch, tmp_path, {'27': 1})
    supervisor.SysfsInputPins._ensure_exported('27')
    assert not os.path.exists(tmp_path / 'export')


# ----------------------------------------------------------------------------------------------------------
# power_off
# ----------------------------------------------------------------------------------------------------------

class FakeConnection:
    def __init__(self, closed=False):
        self.is_closed = closed
        self.posted = []

    def post(self, name, message_args):
        self.posted.append((name, message_args))

    post_result = supervisor.Connection.post_result  # the real one, it calls post()


def _supervisor(monkeypatch):
    sup = supervisor.Supervisor(verbose=0)
    commands = []
    monkeypatch.setattr(sup, '_run_later', commands.append)
    return sup, commands


def test_power_off_tells_the_clients_then_powers_off(monkeypatch):
    sup, commands = _supervisor(monkeypatch)
    open_connection, closed_connection = FakeConnection(), FakeConnection(closed=True)
    sup.connections = [open_connection, closed_connection]
    sup.power_off(reason=panel.POWER_OFF_REASON_BUTTONS)
    assert open_connection.posted == [(panel.MSG_POWER_OFF, {'reason': panel.POWER_OFF_REASON_BUTTONS})]
    assert closed_connection.posted == []
    assert commands == [['systemctl', 'poweroff']]


def test_power_off_runs_once(monkeypatch):
    # e.g. buttons and panel at the same time
    sup, commands = _supervisor(monkeypatch)
    connection = FakeConnection()
    sup.connections = [connection]
    sup.power_off(reason=panel.POWER_OFF_REASON_BUTTONS)
    sup.power_off(reason=panel.POWER_OFF_REASON_PANEL)
    assert len(connection.posted) == 1
    assert commands == [['systemctl', 'poweroff']]


def test_panel_shutdown_needs_confirm_and_uses_power_off(monkeypatch):
    sup, commands = _supervisor(monkeypatch)
    connection = FakeConnection()
    sup.connections = [connection]
    sup.handle_command(connection=connection, name=panel.SUP_CMD_SHUTDOWN, command_args={'id': 1})
    assert commands == []
    assert connection.posted[-1][1]['ok'] is False
    sup.handle_command(connection=connection, name=panel.SUP_CMD_SHUTDOWN, command_args={'id': 2, 'confirm': True})
    assert commands == [['systemctl', 'poweroff']]
    # the power-off notice first, then the command result
    assert [name for name, _ in connection.posted[-2:]] == [panel.MSG_POWER_OFF, panel.MSG_COMMAND_RESULT]
    assert connection.posted[-2][1] == {'reason': panel.POWER_OFF_REASON_PANEL}


def test_reboot_does_not_tell_the_jetson(monkeypatch):
    sup, commands = _supervisor(monkeypatch)
    connection = FakeConnection()
    sup.connections = [connection]
    sup.handle_command(connection=connection, name=panel.SUP_CMD_REBOOT, command_args={'id': 1, 'confirm': True})
    assert commands == [['systemctl', 'reboot']]
    assert [name for name, _ in connection.posted] == [panel.MSG_COMMAND_RESULT]


# ----------------------------------------------------------------------------------------------------------
# Wi-Fi (the panel's Wi-Fi page)
# ----------------------------------------------------------------------------------------------------------

def _wait_for_result(connection, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        results = [message for name, message in connection.posted if name == panel.MSG_COMMAND_RESULT]
        if results:
            return results[-1]
        time.sleep(0.01)
    raise AssertionError('no command result')


def test_wifi_connect_runs_in_the_background_and_never_prints_the_password(monkeypatch, capsys):
    sup, _ = _supervisor(monkeypatch)
    sup.verbose = 1
    release = threading.Event()
    joined = []

    def connect(ssid, password, interface, security=None, hidden=False, saved=False):
        release.wait(3.0)
        joined.append((ssid, password, interface, security, hidden, saved))
        return {'state': 'connected', 'ssid': ssid, 'ip': '192.168.1.20'}

    monkeypatch.setattr(supervisor.wifi, 'connect', connect)
    connection = FakeConnection()
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_CONNECT,
                       command_args={'id': 7, 'ssid': 'Home', 'password': 's3cret pass', 'security': 'WPA2'})
    # the receiver is free at once: a second Wi-Fi command meanwhile is refused as busy, not queued behind it
    assert connection.posted == []
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_SCAN, command_args={'id': 8})
    busy = _wait_for_result(connection)
    assert busy['id'] == 8 and busy['ok'] is False and 'busy' in busy['error']
    release.set()
    end = time.monotonic() + 3.0
    while len(connection.posted) < 2 and time.monotonic() < end:
        time.sleep(0.01)
    result = connection.posted[-1][1]
    assert result['id'] == 7 and result['ok'] is True and result['data']['status']['ip'] == '192.168.1.20'
    assert joined == [('Home', 's3cret pass', 'wlan0', 'WPA2', False, False)]
    assert 's3cret' not in capsys.readouterr().out


def test_wifi_connect_with_the_saved_password(monkeypatch):
    sup, _ = _supervisor(monkeypatch)
    joined = []

    def connect(ssid, password, interface, security=None, hidden=False, saved=False):
        joined.append((ssid, saved))
        return {'state': 'connected', 'ssid': ssid, 'ip': '192.168.1.20'}

    monkeypatch.setattr(supervisor.wifi, 'connect', connect)
    connection = FakeConnection()
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_CONNECT,
                       command_args={'id': 2, 'ssid': 'Home', 'password': '', 'security': 'WPA2', 'saved': True})
    assert _wait_for_result(connection)['ok'] is True and joined == [('Home', True)]
    connection.posted.clear()
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_CONNECT,
                       command_args={'id': 3, 'ssid': 'Home', 'saved': 'yes'})
    result = _wait_for_result(connection)
    assert result['id'] == 3 and result['ok'] is False and 'saved' in result['error']


def test_a_failed_wifi_connect_says_why_in_plain_words(monkeypatch):
    sup, _ = _supervisor(monkeypatch)

    def connect(*args, **kwargs):
        raise supervisor.wifi.WifiError('wrong password')

    monkeypatch.setattr(supervisor.wifi, 'connect', connect)
    connection = FakeConnection()
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_CONNECT,
                       command_args={'id': 1, 'ssid': 'Home', 'password': 'bad password'})
    result = _wait_for_result(connection)
    assert result['ok'] is False and result['error'] == 'wrong password'


def test_wifi_scan_returns_the_networks(monkeypatch):
    sup, _ = _supervisor(monkeypatch)
    networks = [{'ssid': 'Home', 'signal': 70, 'security': 'WPA2', 'in_use': True}]
    monkeypatch.setattr(supervisor.wifi, 'scan', lambda interface: networks)
    connection = FakeConnection()
    sup.handle_command(connection=connection, name=panel.SUP_CMD_WIFI_SCAN, command_args={'id': 3})
    result = _wait_for_result(connection)
    assert result['ok'] is True and result['data'] == {'networks': networks}


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
