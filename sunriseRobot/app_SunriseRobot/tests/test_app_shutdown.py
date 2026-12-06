"""
Tests for the clean stop of the main app (app_shutdown.py). The OLED's part (Oled.close) is in test_oled.py.

Wrong, these fail quietly: the app still stops (systemd kills it), but the hardware keeps its last state, e.g. the
OLED goes on showing a frozen mode and battery level, which is what happened before.

Standard library only. Run it with
    python -m pytest tests/test_app_shutdown.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import signal
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import app_shutdown  # noqa: E402  (standard library only)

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
# system_is_going_down: decides whether the power-off cleanup (beep, arm folded) runs
# ----------------------------------------------------------------------------------------------------------

class _Completed(object):
    def __init__(self, stdout):
        self.stdout = stdout


def _system_is_going_down(stdout=None, error=None):
    """system_is_going_down() with systemctl replaced: it prints stdout, or fails with error."""
    def fake_run(command, **kwargs):
        assert command == ['systemctl', 'is-system-running']
        if error is not None:
            raise error
        return _Completed(stdout)
    real_run = app_shutdown.subprocess.run
    app_shutdown.subprocess.run = fake_run
    try:
        return app_shutdown.system_is_going_down()
    finally:
        app_shutdown.subprocess.run = real_run


def test_system_going_down_only_while_stopping():
    for state, expected in (('stopping\n', True), ('running\n', False), ('degraded\n', False)):
        assert _system_is_going_down(stdout=state) is expected, state


def test_system_going_down_false_without_systemctl():
    assert _system_is_going_down(error=FileNotFoundError('systemctl')) is False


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
