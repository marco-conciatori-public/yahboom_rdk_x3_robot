#!/usr/bin/env python3
# coding=utf-8
"""
The arm folds when the robot leaves the arm sub modes, and the fold command is repeated in case it was lost.

Only Arm.fold / resend_fold and the sub mode callbacks are tested, on an Arm built without its constructor (which
needs the serial port and the URDF). Run with pytest, or directly.
"""
import sys
import threading
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# only the modules that need the robot's libraries are replaced, and only while arm.py is imported
_stubs = {name: types.ModuleType(name) for name in ('args', 'utils', 'physical_accessories.arm_kinematics')}
_stubs['utils'].change_range = lambda value, original_min, original_max, new_min, new_max: 1000
_stubs['physical_accessories.arm_kinematics'].ArmKinematics = None
_saved = {name: sys.modules.get(name) for name in _stubs}
sys.modules.update(_stubs)
try:
    from physical_accessories import arm as arm_module
finally:
    for _name, _module in _saved.items():
        if _module is None:
            sys.modules.pop(_name, None)
        else:
            sys.modules[_name] = _module

FOLDED = [90, 180, 0, 0, 90, 30]  # the gripper opening (last angle) is kept


class FakeClock(object):
    now = 1000.0

    def time(self):
        return self.now


class FakeBody(object):
    def __init__(self):
        self.sent = []

    def set_arm_angle_list(self, angle_s, run_time):
        self.sent.append((list(angle_s), run_time))

    def take(self):
        sent, self.sent = self.sent, []
        return sent


def make_arm():
    arm = arm_module.Arm.__new__(arm_module.Arm)
    arm.robot_head = types.SimpleNamespace(speed_coefficient=0.5, _state_lock=threading.RLock())
    arm.robot_body = FakeBody()
    arm.FOLDED_POSITION = [90, 180, 0, 0, 90]
    arm.FORWARD_POSITION = [90, 45, 35, 35, 90, 90]
    arm.arm_automated_speed = [600, 2000]
    arm.is_rigid = True
    arm.desired_angle_list = [10, 20, 30, 40, 50, 30]
    arm.fold_resend_delays = [0.5, 2.5]
    arm._fold_command = None
    arm._fold_resend_times = ()
    arm.get_gripper_position = lambda: [0, 0, 0]
    clock = arm_module.time = FakeClock()
    return arm, clock


def test_fold_is_sent_again_after_each_delay():
    arm, clock = make_arm()
    arm.sub_mode_arm_end_callback()
    arm.sub_mode_wheel_start_callback()
    assert arm.robot_body.take() == [(FOLDED, 1000)] * 2
    arm.resend_fold()
    assert arm.robot_body.take() == []
    for seconds in (0.5, 2.0):
        clock.now += seconds
        arm.resend_fold()
        arm.resend_fold()
        assert arm.robot_body.take() == [(FOLDED, 1000)]
    clock.now += 100
    arm.resend_fold()
    assert arm.robot_body.take() == []


def test_resend_ignores_stale_angles():
    # the control loop can write the old IK angles back just after the fold
    arm, clock = make_arm()
    arm.sub_mode_wheel_start_callback()
    arm.desired_angle_list[:4] = [10, 20, 30, 40]
    arm.run_time = 0
    arm.robot_body.take()
    clock.now += 0.5
    arm.resend_fold()
    assert arm.robot_body.take() == [(FOLDED, 1000)]


def test_arm_sub_mode_cancels_the_resend():
    for start in ('sub_mode_fk_start_callback', 'sub_mode_ik_start_callback'):
        arm, clock = make_arm()
        arm.sub_mode_arm_end_callback()
        getattr(arm, start)()
        arm.robot_body.take()
        clock.now += 10
        arm.resend_fold()
        assert arm.robot_body.take() == [], start


if __name__ == '__main__':
    for _test in (test_fold_is_sent_again_after_each_delay, test_resend_ignores_stale_angles,
                  test_arm_sub_mode_cancels_the_resend):
        _test()
        print(f'PASS {_test.__name__}')
