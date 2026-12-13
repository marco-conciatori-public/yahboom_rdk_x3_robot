#!/usr/bin/env python3
# coding=utf-8
"""
The arm commands sent outside the arm sub modes (the fold when leaving them, and the voice commands): they are repeated
in case they were lost, and the voice commands are refused outside the user controlled mode. Also the torque-off that
unlocks the arm (Start), repeated the same way, and kept from being followed by the control loop's angles.

The Arm is built without its constructor, which needs the serial port and the URDF. Run with pytest, or directly.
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

import global_constants as gc  # noqa: E402
from function_calls.available_functions import AvailableFunctions  # noqa: E402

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

    def set_arm_torque(self, enable):
        self.sent.append(('torque', enable))

    def set_beep(self, duration):
        pass

    def take(self):
        sent, self.sent = self.sent, []
        return sent


def make_arm():
    arm = arm_module.Arm.__new__(arm_module.Arm)
    arm.robot_head = types.SimpleNamespace(
        speed_coefficient=0.5,
        state_lock=threading.RLock(),
        robot_mode=gc.MODE_USER_CONTROLLED,
        robot_sub_mode=gc.SUB_MODE_WHEELS,
    )
    arm.robot_body = FakeBody()
    arm.verbose = 0
    arm.FOLDED_POSITION = [90, 180, 0, 0, 90]
    arm.FORWARD_POSITION = [90, 45, 35, 35, 90, 90]
    arm.arm_automated_speed = [600, 2000]
    arm.is_rigid = True
    arm.desired_angle_list = [10, 20, 30, 40, 50, 30]
    arm.command_resend_delays = [0.5, 2.5]
    arm._last_command = None
    arm._resend_times = ()
    arm.get_gripper_position = lambda: [0, 0, 0]
    arm.voice_move_params, arm.resolved_rate_params = {}, {}
    clock = arm_module.time = FakeClock()
    return arm, clock


def test_fold_is_sent_again_after_each_delay():
    arm, clock = make_arm()
    arm.sub_mode_arm_end_callback()
    arm.sub_mode_wheel_start_callback()
    assert arm.robot_body.take() == [(FOLDED, 1000)] * 2
    arm.resend_command()
    assert arm.robot_body.take() == []
    for seconds in (0.5, 2.0):
        clock.now += seconds
        arm.resend_command()
        arm.resend_command()
        assert arm.robot_body.take() == [(FOLDED, 1000)]
    clock.now += 100
    arm.resend_command()
    assert arm.robot_body.take() == []


def test_resend_ignores_later_changes_of_the_angles():
    arm, clock = make_arm()
    arm.sub_mode_wheel_start_callback()
    arm.desired_angle_list[:4] = [10, 20, 30, 40]
    arm.run_time = 0
    arm.robot_body.take()
    clock.now += 0.5
    arm.resend_command()
    assert arm.robot_body.take() == [(FOLDED, 1000)]


def test_arm_sub_mode_cancels_the_resend():
    for start in ('sub_mode_fk_start_callback', 'sub_mode_ik_start_callback'):
        arm, clock = make_arm()
        arm.sub_mode_arm_end_callback()
        getattr(arm, start)()
        arm.robot_body.take()
        clock.now += 10
        arm.resend_command()
        assert arm.robot_body.take() == [], start


def test_unlock_sends_the_torque_off_again():
    # Start in an arm sub mode: the torque-off may be lost, or an angle command already on its way may follow it
    arm, clock = make_arm()
    arm.robot_head.robot_sub_mode = gc.SUB_MODE_ARM_FK
    arm.toggle_rigid()
    assert not arm.is_rigid
    assert arm.robot_body.take() == [('torque', False)]
    for seconds in (0.5, 2.0):
        clock.now += seconds
        arm.resend_command()
        arm.resend_command()
        assert arm.robot_body.take() == [('torque', False)]
    clock.now += 100
    arm.resend_command()
    assert arm.robot_body.take() == []


def test_lock_cancels_the_torque_off_resend():
    arm, clock = make_arm()
    arm.toggle_rigid()
    arm.toggle_rigid(current_angles=[1, 2, 3, 4, 5, 6])
    assert arm.is_rigid
    assert arm.robot_body.take() == [('torque', False), ('torque', True)]
    for _ in range(3):
        clock.now += 1
        arm.resend_command()
    assert arm.robot_body.take() == []


def test_unlock_drops_the_angles_waiting_to_be_sent_again():
    # sent again, they would lock the arm
    arm, clock = make_arm()
    arm.sub_mode_wheel_start_callback()
    arm.toggle_rigid()
    assert arm.robot_body.take() == [(FOLDED, 1000), ('torque', False)]
    for seconds in (0.5, 2.0):
        clock.now += seconds
        arm.resend_command()
        assert arm.robot_body.take() == [('torque', False)]


def test_toggle_waits_for_the_control_loop():
    # the loop checks is_rigid and sends the angles under the lock: a toggle between the two let the angles follow
    # the torque-off, and lock the arm again
    arm, clock = make_arm()
    toggle = threading.Thread(target=arm.toggle_rigid)
    with arm.robot_head.state_lock:
        toggle.start()
        toggle.join(timeout=0.2)
        assert toggle.is_alive() and arm.is_rigid and arm.robot_body.take() == []
    toggle.join(timeout=5)
    assert not arm.is_rigid
    assert arm.robot_body.take() == [('torque', False)]


def voice(arm):
    return AvailableFunctions(robot_body=None, robot_head=arm.robot_head if arm is not None else None, arm=arm)


def test_voice_command_in_wheels_is_sent_and_repeated():
    arm, clock = make_arm()
    arm.sub_mode_wheel_start_callback()
    arm.robot_body.take()
    voice(arm).control_gripper(rotation=45, opening=True)
    expected = ([90, 180, 0, 0, 45, 0], 1000)
    assert arm.robot_body.take() == [expected]
    for seconds in (0.5, 2.0):
        clock.now += seconds
        arm.resend_command()
        assert arm.robot_body.take() == [expected]  # and no longer the fold


def test_voice_move_arm_in_wheels_is_sent():
    arm, clock = make_arm()
    arm.kinematics = types.SimpleNamespace(move_to_point=lambda servo_angles, target, **params: [1, 2, 3, 4])
    voice(arm).move_arm(x_axis=1, z_axis=0.5)
    assert arm.gripper_pos == [-0.2, 0, 0.1]
    assert arm.robot_body.take() == [([1, 2, 3, 4, 50, 30], 1000)]


def test_voice_command_in_arm_sub_mode_is_left_to_the_loop():
    arm, clock = make_arm()
    arm.robot_head.robot_sub_mode = gc.SUB_MODE_ARM_FK
    voice(arm).set_arm_joint_angles(base_rotation=15)
    assert arm.desired_angle_list == [15, 20, 30, 40, 50, 30]
    assert arm.robot_body.take() == []
    clock.now += 10
    arm.resend_command()
    assert arm.robot_body.take() == []


def test_voice_command_in_autonomous_mode_is_refused():
    arm, clock = make_arm()
    arm.robot_head.robot_mode, arm.robot_head.robot_sub_mode = gc.MODE_AUTONOMOUS, gc.SUB_MODE_VISION
    voice(arm).control_gripper(rotation=45)
    assert arm.desired_angle_list == [10, 20, 30, 40, 50, 30]
    assert arm.robot_body.take() == []


def test_voice_command_without_the_arm():
    try:
        voice(None).move_arm(x_axis=1)
    except ValueError:
        return
    assert False, 'ValueError expected'


def test_an_unknown_command_is_only_warned_about():
    import warnings
    from function_calls.function_caller import FunctionCaller
    arm, clock = make_arm()
    caller = FunctionCaller(robot_head=arm.robot_head, robot_body=None, arm=arm)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        caller.call_function(function_name='no_such_command', kwargs=None)
    assert any('no_such_command' in str(warning.message) for warning in caught)
    assert arm.robot_body.take() == []


if __name__ == '__main__':
    for _name, _test in sorted(globals().items()):
        if _name.startswith('test_'):
            _test()
            print(f'PASS {_name}')
