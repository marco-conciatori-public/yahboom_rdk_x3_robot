"""
Tests for the clean stop of the main app (app_shutdown.py) and the OLED's part in it (Oled.close).

Wrong, these fail quietly: the app still stops (systemd kills it), but the hardware keeps its last state, e.g. the
OLED goes on showing a frozen mode and battery level, which is what happened before.

Nothing robot-specific is needed: the OLED driver (Adafruit_SSD1306) and the helpers oled.py imports are stubs,
only PIL is real. Run it with
    python -m pytest tests/test_app_shutdown.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import types
import signal
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import app_shutdown  # noqa: E402  (standard library only)

DISPLAYOFF = 0xAE


class FakeSSD1306(object):
    """Records what is sent to the screen: 'image' (the buffer), 'display' (pushed to the panel), commands."""

    def __init__(self, rst=None, i2c_bus=0, gpio=None):
        self.log = []

    def begin(self):
        self.log.append('begin')

    def clear(self):
        self.log.append('clear')

    def image(self, image):
        self.log.append(('image', image.getbbox() is not None))  # True if anything is lit

    def display(self):
        self.log.append('display')

    def command(self, value):
        self.log.append(('command', value))


def _import_oled():
    stubs = {
        'Adafruit_SSD1306': types.ModuleType('Adafruit_SSD1306'),
        'psutil': types.ModuleType('psutil'),
        'utils': types.ModuleType('utils'),
        'thread_health': types.ModuleType('thread_health'),
    }
    stubs['Adafruit_SSD1306'].SSD1306_128_32 = FakeSSD1306
    stubs['Adafruit_SSD1306'].SSD1306_DISPLAYOFF = DISPLAYOFF
    stubs['thread_health'].beat = lambda: None
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        from physical_accessories import oled
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
    return oled


oled_module = _import_oled()


class Recorder(object):
    """Stands in for app_shutdown's global state, so each test starts clean."""

    def __init__(self):
        self.calls = []
        self.exit_codes = []
        app_shutdown._cleanups[:] = []
        app_shutdown._stopping.clear()
        app_shutdown._exit = self.exit_codes.append

    def cleanup(self, name, fail=False):
        def callback():
            self.calls.append(name)
            if fail:
                raise OSError(5, 'Input/output error')
        return callback


# ----------------------------------------------------------------------------------------------------------
# app_shutdown
# ----------------------------------------------------------------------------------------------------------

def test_signal_runs_the_cleanups_newest_first_then_exits():
    recorder = Recorder()
    app_shutdown.register('ROS2 processes', recorder.cleanup('ros2'))
    app_shutdown.register('OLED', recorder.cleanup('oled'))
    app_shutdown._handle_signal(signal.SIGTERM, None)
    assert recorder.calls == ['oled', 'ros2']
    assert recorder.exit_codes == [0]
    assert app_shutdown.is_stopping()


def test_a_failing_cleanup_does_not_stop_the_others():
    recorder = Recorder()
    app_shutdown.register('first', recorder.cleanup('first'))
    app_shutdown.register('broken', recorder.cleanup('broken', fail=True))
    app_shutdown._handle_signal(signal.SIGTERM, None)
    assert recorder.calls == ['broken', 'first']
    assert recorder.exit_codes == [0]


def test_a_second_signal_while_stopping_is_ignored():
    recorder = Recorder()
    app_shutdown.register('OLED', recorder.cleanup('oled'))
    app_shutdown._handle_signal(signal.SIGINT, None)
    app_shutdown._handle_signal(signal.SIGINT, None)
    assert recorder.calls == ['oled']
    assert recorder.exit_codes == [0]


def test_install_handles_sigterm_and_sigint():
    previous = {signum: signal.getsignal(signum) for signum in (signal.SIGTERM, signal.SIGINT)}
    try:
        app_shutdown.install()
        for signum in previous:
            assert signal.getsignal(signum) is app_shutdown._handle_signal, signum
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


# ----------------------------------------------------------------------------------------------------------
# Oled.close
# ----------------------------------------------------------------------------------------------------------

def _started_oled():
    oled = oled_module.Oled(robot_body=None, robot_head=None)
    assert oled.begin()
    oled.add_line('Battery: 80%', line=4)
    oled.refresh()
    driver = oled._Oled__oled
    driver.log[:] = []
    return oled, driver


def test_close_blanks_the_screen_and_switches_it_off():
    oled, driver = _started_oled()
    oled.close()
    assert driver.log == [('image', False), 'display', ('command', DISPLAYOFF)]


def test_nothing_is_drawn_after_close():
    # the OLED thread may still be in its loop when the signal handler closes the screen
    oled, driver = _started_oled()
    oled.close()
    driver.log[:] = []
    oled.add_line('Battery: 79%', line=4)
    oled.refresh()
    oled.close()
    assert driver.log == []


def test_close_of_a_screen_never_started_does_nothing():
    oled = oled_module.Oled(robot_body=None, robot_head=None)
    oled.close()
    assert oled.closed


# ----------------------------------------------------------------------------------------------------------

def _run_all():
    tests = [value for name, value in sorted(globals().items())
             if name.startswith('test_') and callable(value)]
    failures = 0
    for test in tests:
        try:
            test()
            print(f'PASS {test.__name__}')
        except Exception as error:  # noqa: BLE001 - test harness wants to keep going
            failures += 1
            print(f'FAIL {test.__name__}: {error!r}')
    print(f'\n{len(tests) - failures}/{len(tests)} passed')
    return failures


if __name__ == '__main__':
    sys.exit(1 if _run_all() else 0)
