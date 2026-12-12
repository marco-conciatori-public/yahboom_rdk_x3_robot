#!/usr/bin/env python3
# coding=utf-8
"""
Reading the arm's servo angles: robot_body converts the positions the servos report, arm.get_safe_arm_angle_list
retries the servos that do not answer.

A servo resting a degree past the end of its range (the folded arm: 181 on servo 2, -1 on servo 3) used to read -1,
the "no answer" value: "Arm angles cannot be read" at start-up, and the servo replaced by 90 degrees, a jump if the
angles were then sent. Nothing robot-specific is needed: pyserial, args, utils and the kinematics are stubs. Run with
pytest, or run this file directly (IDE Run button); it works from any working directory.
"""
import sys
import threading
import types
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# only the modules that need the robot's libraries are replaced, and only while the tested modules are imported
_stubs = {name: types.ModuleType(name)
          for name in ('serial', 'args', 'utils', 'thread_health', 'physical_accessories.arm_kinematics')}
_stubs['physical_accessories.arm_kinematics'].ArmKinematics = None
_saved = {name: sys.modules.get(name) for name in _stubs}
sys.modules.update(_stubs)
try:
    import robot_body
    from physical_accessories import arm as arm_module
finally:
    for _name, _module in _saved.items():
        if _module is None:
            sys.modules.pop(_name, None)
        else:
            sys.modules[_name] = _module

import global_constants as gc  # noqa: E402

ARM_PARAMETERS = {
    'verbose': 1,
    'arm_speed_proportion_fk': 2,
    'arm_speed_proportion_ik': 0.1,
    'resolved_rate_ik': {'base_damping': 0.01, 'max_damping': 0.08, 'singularity_threshold': 0.02,
                         'limit_avoidance_gain': 0.6, 'tracking_leash': 0.01, 'tracking_gain': 8.0},
    'voice_move': {},
    'arm_automated_speed': [600, 2000],
    'command_resend_delays': [0.1, 2.5],
}

# whatever another test file put there when it imported arm.py first, the Arm built here uses these
arm_module.args = types.SimpleNamespace(import_args=lambda yaml_path=None, **kwargs: dict(ARM_PARAMETERS, **kwargs))
arm_module.utils = types.SimpleNamespace(change_range=lambda value, original_min, original_max, new_min, new_max: 1000)


class FakeKinematics(object):
    def __init__(self, **kwargs):
        pass

    def forward_kinematics(self, angles):
        return [0, 0, 0]


arm_module.ArmKinematics = FakeKinematics

# positions the servos report: servo 3 a degree past 0 (computes to -1.1), servo 2 past 180 (computes to 182.9)
SERVO_3_PAST_ZERO = 3120
SERVO_2_PAST_180 = 870


class FakeBody(object):
    """Answers get_arm_angle_list from a list of readings, the last one repeated."""

    def __init__(self, *readings):
        self.readings = list(readings)
        self.reads = 0
        self.torque = None

    def get_arm_angle_list(self):
        self.reads += 1
        return list(self.readings[min(self.reads, len(self.readings)) - 1])

    def set_arm_torque(self, enable):
        self.torque = enable

    def set_beep(self, duration):
        pass

    def set_arm_angle_list(self, angle_s, run_time):
        pass


def fake_head():
    return types.SimpleNamespace(
        speed_coefficient=0.5,
        state_lock=threading.RLock(),
        robot_sub_mode_dict={gc.MODE_USER_CONTROLLED: [gc.SUB_MODE_WHEELS]},
        add_sub_mode_callback=lambda sub_mode, callback, start: None,
    )


def bare_arm(body, desired=(10, 20, 30, 40, 50, 60)):
    arm = arm_module.Arm.__new__(arm_module.Arm)
    arm.robot_body = body
    arm.robot_head = fake_head()
    arm.verbose = 1
    arm.desired_angle_list = list(desired)
    return arm


def read_warnings(function):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        result = function()
    return result, [str(warning.message) for warning in caught]


# ---------------------------------------------------------------------------------------------- robot_body

def test_servo_past_the_end_of_its_range_reads_the_end():
    assert robot_body.RobotBody._arm_convert_angle(3, SERVO_3_PAST_ZERO) == -1  # the collision with "no answer"
    assert robot_body.arm_angle_from_raw(3, SERVO_3_PAST_ZERO) == 0
    assert robot_body.arm_angle_from_raw(2, SERVO_2_PAST_180) == 180


def test_angles_inside_the_range_are_unchanged():
    assert robot_body.arm_angle_from_raw(1, 2000) == 90
    for s_id in (1, 2, 3, 4, 6):
        for angle in (0, 45, 90, 135, 180):
            raw = robot_body.RobotBody._arm_convert_value(s_id, angle)
            assert robot_body.arm_angle_from_raw(s_id, raw) == robot_body.RobotBody._arm_convert_angle(s_id, raw)


def test_gripper_rotation_servo_keeps_its_270_degree_range():
    assert robot_body.arm_angle_from_raw(5, 3700) == 270
    assert robot_body.arm_angle_from_raw(5, 4000) == 270


def test_no_reported_position_is_no_angle():
    assert robot_body.arm_angle_from_raw(3, 0) == robot_body.NO_ANGLE == -1
    assert robot_body.arm_angle_from_raw(3, -1) == -1


class OfflineBody(robot_body.RobotBody):
    """A RobotBody without its serial port."""

    def __del__(self):
        pass


def test_get_arm_angle_list_of_the_folded_arm_has_no_missing_servo():
    body = OfflineBody.__new__(OfflineBody)
    body.verbose = 0
    body._delay_time = 0
    body.FUNC_ARM_CTRL = 0x2A

    def answer(function, param):
        body._read_arm = [2000, SERVO_2_PAST_180, SERVO_3_PAST_ZERO, 3100, 2040, 0]
        body._read_arm_ok = 1

    body._request_data = answer
    assert body.get_arm_angle_list() == [90, 180, 0, 0, 135, -1]


# ---------------------------------------------------------------------------------------------- arm

def test_folded_arm_is_read_without_warning():
    arm = bare_arm(FakeBody([90, 180, 0, 0, 90, 90]))
    angles, warned = read_warnings(lambda: arm.get_safe_arm_angle_list(fallback=arm.desired_angle_list))
    assert angles == [90, 180, 0, 0, 90, 90]
    assert warned == [] and arm.robot_body.reads == 1


def test_servo_answering_on_a_later_read_is_merged():
    arm = bare_arm(FakeBody([90, 180, -1, 0, 90, 90], [-1, -1, 5, -1, -1, -1]))
    angles, warned = read_warnings(lambda: arm.get_safe_arm_angle_list())
    assert angles == [90, 180, 5, 0, 90, 90]
    assert warned == [] and arm.robot_body.reads == 2


def test_silent_servo_gets_its_desired_angle_and_is_named():
    arm = bare_arm(FakeBody([90, 180, -1, 0, 90, 90]))
    angles, warned = read_warnings(lambda: arm.get_safe_arm_angle_list(fallback=arm.desired_angle_list))
    assert angles == [90, 180, 30, 0, 90, 90]  # servo 3 stays where it was told to be, not 90
    assert arm.robot_body.reads == 11
    assert len(warned) == 1 and 'servo(s) [3]' in warned[0]


def test_silent_servo_without_fallback_stays_missing():
    arm = bare_arm(FakeBody([90, 180, -1, 0, 90, 90]))
    angles, _ = read_warnings(lambda: arm.get_safe_arm_angle_list())
    assert angles == [90, 180, -1, 0, 90, 90]


def test_taking_over_an_automatic_move_keeps_a_silent_servo_still():
    arm = bare_arm(FakeBody([90, 100, -1, 50, 90, 90]))
    arm.run_time = 1000
    arm.servo_speed_list = [0] * 6
    arm.arm_speed_proportion_fk = 2
    read_warnings(lambda: arm.update_speed_fk(servo_id=0, value=1))
    assert arm.desired_angle_list == [90, 100, 30, 50, 90, 90]


def test_start_up_reads_the_arm_once():
    body = FakeBody([90, 181, 0, 0, 90, 90])
    arm, warned = read_warnings(lambda: arm_module.Arm(robot_head=fake_head(), robot_body=body))
    assert body.reads == 1 and warned == []
    assert body.torque is True
    assert arm.is_rigid


def test_start_up_puts_a_silent_servo_in_the_rest_position():
    class RecordingArm(arm_module.Arm):
        def toggle_rigid(self, rigid=None, current_angles=None):
            if not hasattr(self, 'rigid_angles'):  # the first call, from the constructor
                self.rigid_angles = None if current_angles is None else list(current_angles)
            super().toggle_rigid(rigid=rigid, current_angles=current_angles)

    body = FakeBody([45, 100, -1, 20, 90, 90])
    arm, warned = read_warnings(lambda: RecordingArm(robot_head=fake_head(), robot_body=body))
    # one reading of the arm (11 tries for the silent servo); servo 3 is assumed folded (0), not 90
    assert body.reads == 11 and len(warned) == 1
    assert arm.rigid_angles == [45, 100, 0, 20, 90, 90]
    # the IK start callback at the end of the constructor then sets the forward position, as before
    assert arm.desired_angle_list == arm.FORWARD_POSITION


def test_arm_not_connected_is_still_detected():
    body = FakeBody([-1] * 6)
    try:
        read_warnings(lambda: arm_module.Arm(robot_head=fake_head(), robot_body=body))
    except Exception as error:
        assert 'not connected' in str(error)
    else:
        raise AssertionError('no exception for an arm that does not answer')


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
