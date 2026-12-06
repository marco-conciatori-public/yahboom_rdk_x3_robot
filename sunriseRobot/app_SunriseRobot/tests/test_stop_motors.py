"""
Tests for the external motor stop (stop_motors.py) and the motion frame it shares with the app (robot_body).

The motor board keeps driving at its last speed when the app dies, so this stop is what keeps a crashed app from
leaving the robot running away. Wrong, it fails silently: a malformed frame is ignored by the board.

Nothing robot-specific is needed: pyserial, args and thread_health are stubs. Run it with
    python -m pytest tests/test_stop_motors.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import types
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

CONFIG = {'com': '/dev/ttyUSB0', 'baud_rate': 115200}


class FakePort(object):
    opened = []  # (port, baud_rate) of every port opened
    written = []  # every frame written, as a list of ints

    def __init__(self, port, baud_rate, write_timeout=None):
        FakePort.opened.append((port, baud_rate))

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def write(self, data):
        FakePort.written.append(list(data))

    def flush(self):
        pass


def _import_modules():
    stubs = {name: types.ModuleType(name) for name in ('serial', 'args', 'thread_health')}
    stubs['serial'].Serial = FakePort
    stubs['serial'].SerialException = IOError
    stubs['args'].import_args = lambda yaml_path=None, **kwargs: dict(CONFIG, **kwargs)
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        import robot_body
        import stop_motors
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
    return robot_body, stop_motors


robot_body, stop_motors = _import_modules()
stop_motors.time = types.SimpleNamespace(sleep=lambda seconds: None)

# frames produced by set_car_motion before motion_frame() was split out of it (2026-12-07)
STOP_FRAME = [255, 252, 10, 18, 6, 0, 0, 0, 0, 0, 0, 34]


def test_motion_frame_is_unchanged_by_the_move_out_of_robot_body():
    assert robot_body.motion_frame(0, 0, 0) == STOP_FRAME
    assert robot_body.motion_frame(0, 0, 0.5) == [255, 252, 10, 18, 6, 0, 0, 0, 0, 244, 1, 23]
    assert robot_body.motion_frame(-0.3, 0.2, -1.5) == [255, 252, 10, 18, 6, 212, 254, 200, 0, 36, 250, 218]


def test_stop_motors_sends_stop_frames_to_the_configured_port():
    FakePort.opened[:] = []
    FakePort.written[:] = []
    assert stop_motors.main() == 0
    assert FakePort.opened == [('/dev/ttyUSB0', 115200)]
    assert FakePort.written == [STOP_FRAME] * stop_motors.REPEATS


def test_stop_motors_reports_a_missing_port():
    def no_port(*args, **kwargs):
        raise IOError('could not open port /dev/ttyUSB0')
    original = stop_motors.serial.Serial
    stop_motors.serial.Serial = no_port
    try:
        assert stop_motors.main() == 1
    finally:
        stop_motors.serial.Serial = original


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
