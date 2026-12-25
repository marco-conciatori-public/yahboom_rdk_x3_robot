"""
Tests for the attitude in the touch panel's status (ethernet_connection/panel_server.py).

The motor board works out only the yaw: its roll and pitch stay at exactly 0, so the panel server takes them from
the accelerometer (gravity). These check the angles and their signs: roll > 0 the right side down, pitch > 0 the
front up, as robot_link/panel.py documents and the panel's HUD draws them.

Nothing robot-specific is needed: psutil, args and thread_health become stubs only where they cannot be
imported (a stub in place of a real module would break the tests collected after this one). Run it with
    python -m pytest tests/test_panel_attitude.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import math
import types
import importlib
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))
_fakes = []
for _name in ('psutil', 'args', 'thread_health'):
    try:
        importlib.import_module(_name)
    except ImportError:
        sys.modules[_name] = types.ModuleType(_name)
        _fakes.append(_name)

from ethernet_connection import panel_server  # noqa: E402

for _name in _fakes:  # left in place, they would reach the tests collected after this one
    del sys.modules[_name]

G = 9.8


def gravity(roll: float = 0.0, pitch: float = 0.0) -> tuple:
    """What this board's accelerometer reads at rest (level: (0, 0, -G)), for a robot tilted by roll (the right
    side down) and pitch (the front up), degrees. Its x axis is across the robot, y along it (panel_server)."""
    roll, pitch = math.radians(roll), math.radians(pitch)
    return -G * math.sin(roll) * math.cos(pitch), -G * math.sin(pitch), -G * math.cos(roll) * math.cos(pitch)


def close(a, b, tolerance=0.01) -> bool:
    return abs(a - b) <= tolerance


def test_level_reads_zero():
    roll, pitch = panel_server.tilt_from_gravity(gravity())
    assert close(roll, 0) and close(pitch, 0)


def test_tilts_come_back_with_their_signs():
    for roll, pitch in ((10, 0), (-15, 0), (0, 20), (0, -5), (12, -8)):
        measured = panel_server.tilt_from_gravity(gravity(roll, pitch))
        assert close(measured[0], roll) and close(measured[1], pitch), (roll, pitch, measured)


def test_the_lifts_measured_on_the_robot():
    # 2026-12-11, the robot on its base: the front lifted ~14°, then the right side ~18° (the readings, rebuilt from
    # the angles the old formula gave with the axes the other way round)
    front_up = (0.0, -G * math.sin(math.radians(14)), -G * math.cos(math.radians(14)))
    right_up = (G * math.sin(math.radians(18)), 0.0, -G * math.cos(math.radians(18)))
    roll, pitch = panel_server.tilt_from_gravity(front_up)
    assert close(roll, 0) and close(pitch, 14)
    roll, pitch = panel_server.tilt_from_gravity(right_up)
    assert close(roll, -18) and close(pitch, 0)


def test_no_accelerometer_reports_give_nothing():
    assert panel_server.tilt_from_gravity((0, 0, 0)) is None


class FakeBody(object):
    def __init__(self, attitude, accel):
        self.attitude, self.accel = attitude, accel

    def get_imu_attitude_data(self):
        return self.attitude

    def get_accelerometer_data(self):
        return self.accel


def attitude_of(body) -> dict:
    server = panel_server.PanelServer.__new__(panel_server.PanelServer)  # no sockets, no config file
    server.robot_body = body
    return server._attitude()


def test_the_board_yaw_is_kept_and_roll_pitch_come_from_gravity():
    assert attitude_of(FakeBody((0.0, 0.0, 123.45), gravity(5, -3))) == {'roll': 5.0, 'pitch': -3.0, 'yaw': 123.5}


def test_a_board_that_gives_roll_and_pitch_is_believed():
    assert attitude_of(FakeBody((1.0, 2.0, 3.0), gravity(30, 30))) == {'roll': 1.0, 'pitch': 2.0, 'yaw': 3.0}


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
