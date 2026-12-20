#!/usr/bin/env python3
# coding=utf-8
"""
The autonomous mode's two sub-modes, the card drafting (draft_mode.py) and the vision tracking: the order they come
in, what entering and leaving the drafting does (wheels, arm, headlight, the Jetson told), the state a newly
connected Jetson gets, and a sub-mode going away when its subsystem fails.

The RobotHead is built without its constructor, which needs the robot's configs, and its hardware is replaced by
fakes that log. Run with pytest, or directly (IDE Run button); it works from any working directory.
"""
import sys
import types
import threading
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(APP_FOLDER))

# only the modules that need the robot's libraries are replaced, and only while robot_head.py is imported
_stubs = {name: types.ModuleType(name) for name in ('args', 'utils', 'hotspot', 'ros2', 'ros2.ros2_processes')}
_stubs['ros2'].ros2_processes = _stubs['ros2.ros2_processes']
_saved = {name: sys.modules.get(name) for name in _stubs}
sys.modules.update(_stubs)
try:
    import robot_head as robot_head_module
finally:
    for _name, _module in _saved.items():
        if _module is None:
            sys.modules.pop(_name, None)
        else:
            sys.modules[_name] = _module

import global_constants as gc  # noqa: E402
from draft_mode import DraftMode  # noqa: E402
from robot_link import drafting, panel  # noqa: E402


class Logger(object):
    """Records every method called on it, as (name, args, kwargs)."""

    def __init__(self, log: list, prefix: str):
        self._log = log
        self._prefix = prefix

    def __getattr__(self, name):
        def method(*args, **kwargs):
            self._log.append((f'{self._prefix}.{name}', args, kwargs))
        return method


class FakeHeadlight(object):
    def __init__(self, log: list, is_on: bool = False):
        self.log = log
        self.is_on = is_on

    def turn_on(self):
        self.is_on = True
        self.log.append(('headlight.turn_on', (), {}))

    def turn_off(self):
        self.is_on = False
        self.log.append(('headlight.turn_off', (), {}))


class FakeEthernetServer(object):
    def __init__(self, log: list = None):
        self.on_connect = []
        self.sent = []
        self.log = log if log is not None else []

    def send_command(self, name, args=None):
        self.sent.append((name, args))
        self.log.append(('jetson.' + name, (), args))


class FakeConnection(object):
    def __init__(self):
        self.queued = []

    def enqueue_command(self, name, args=None):
        self.queued.append((name, args))


def make_head(log: list, headlight_on: bool = False):
    head = robot_head_module.RobotHead.__new__(robot_head_module.RobotHead)
    head.verbose = 0
    head.state_lock = threading.RLock()
    head.robot_mode_list = [gc.MODE_USER_CONTROLLED]
    head.robot_sub_mode_dict = {gc.MODE_USER_CONTROLLED: [gc.SUB_MODE_WHEELS]}
    head.robot_mode, head.robot_sub_mode = gc.MODE_USER_CONTROLLED, gc.SUB_MODE_WHEELS
    head.mode_start_callbacks, head.mode_end_callbacks = {}, {}
    head.sub_mode_start_callbacks, head.sub_mode_end_callbacks = {}, {}
    head.robot_body = Logger(log, 'body')
    head.led_3_pin = Logger(log, 'led')
    head.internal_light = Logger(log, 'light')
    head.headlight = FakeHeadlight(log, is_on=headlight_on)
    head.speed_coefficient, head.steer_speed_proportion = 1.0, 1.0
    head.speed_x, head.speed_y, head.speed_z = 0.3, 0.0, 0.2
    head.stop_timestamp = None
    return head


POSE = [91, 70, 64, 0, 91]


def make_draft_mode(head, server, arm, **kwargs):
    # the repo's own config instead of the robot's absolute path, only while it is read
    robot_config_folder = gc.CONFIG_FOLDER_PATH
    gc.CONFIG_FOLDER_PATH = str(APP_FOLDER / 'configs') + '/'
    try:
        return DraftMode(robot_head=head, robot_body=head.robot_body, arm=arm, ethernet_server=server, verbose=0,
                         **kwargs)
    finally:
        gc.CONFIG_FOLDER_PATH = robot_config_folder


def make_robot(headlight_on: bool = False, with_arm: bool = True, vision_first: bool = True, **kwargs):
    """A head with both autonomous sub-modes. The vision registers first, as it usually does in main_thread.py (its
    thread starts before the drafting is made), unless vision_first is False: the drafting comes first either way."""
    log = []
    head = make_head(log, headlight_on=headlight_on)
    server = FakeEthernetServer(log)
    if vision_first:
        head.add_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_VISION)
    draft = make_draft_mode(head, server, arm=Logger(log, 'arm') if with_arm else None, **kwargs)
    if not vision_first:
        head.add_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_VISION)
    return head, draft, server, log


def calls(log: list, prefix: str) -> list:
    return [(name, args, kwargs) for name, args, kwargs in log if name.startswith(prefix)]


def test_the_names_agree_with_the_touch_panel():
    assert gc.MODE_USER_CONTROLLED == panel.MODE_USER_CONTROLLED
    assert gc.MODE_AUTONOMOUS == panel.MODE_AUTONOMOUS
    assert gc.SUB_MODE_VISION == panel.SUB_MODE_VISION
    assert gc.SUB_MODE_DRAFTING == panel.SUB_MODE_DRAFTING


def test_entering_the_autonomous_mode_enters_the_drafting_whatever_registered_first():
    for vision_first in (True, False):
        head, draft, server, log = make_robot(vision_first=vision_first)
        assert head.robot_mode_list == [gc.MODE_USER_CONTROLLED, gc.MODE_AUTONOMOUS]
        assert head.robot_sub_mode_dict[gc.MODE_AUTONOMOUS] == [gc.SUB_MODE_DRAFTING, gc.SUB_MODE_VISION]
        head.next_mode()
        assert (head.robot_mode, head.robot_sub_mode) == (gc.MODE_AUTONOMOUS, gc.SUB_MODE_DRAFTING)
        assert draft.active()
        head.next_sub_mode()
        assert (head.robot_mode, head.robot_sub_mode) == (gc.MODE_AUTONOMOUS, gc.SUB_MODE_VISION)
        assert not draft.active()


def test_entering_the_drafting_stops_the_wheels_lights_the_mat_and_tells_the_jetson():
    head, draft, server, log = make_robot()
    head.next_mode()
    assert draft.active()
    assert calls(log, 'body.set_car_motion') == [('body.set_car_motion', (), {'v_x': 0, 'v_y': 0, 'v_z': 0})]
    assert (head.speed_x, head.speed_y, head.speed_z) == (0, 0, 0)
    assert head.headlight.is_on
    assert server.sent == [(drafting.CMD_SET_DRAFT_MODE, {'active': True})]


def test_the_shipped_config_has_a_pose_for_the_arm():
    head, draft, server, log = make_robot()
    assert draft.pose == POSE


def test_entering_the_drafting_poses_the_arm_before_the_jetson_opens_the_camera():
    head, draft, server, log = make_robot(pose=POSE)
    head.next_mode()
    names = [name for name, args, kwargs in log]
    assert calls(log, 'arm.') == [('arm.hold_pose', (POSE,), {})]
    assert names.index('arm.hold_pose') < names.index('jetson.' + drafting.CMD_SET_DRAFT_MODE)


def test_leaving_the_drafting_folds_the_arm():
    head, draft, server, log = make_robot(pose=POSE)
    head.next_mode()
    del log[:]
    head.next_sub_mode()  # on to the vision, where the arm is folded as everywhere outside the arm sub-modes
    assert calls(log, 'arm.') == [('arm.fold', (), {})]


def test_without_a_pose_or_an_arm_the_arm_is_left_alone():
    for kwargs in ({'pose': None}, {'with_arm': False}):
        head, draft, server, log = make_robot(**kwargs)
        head.next_mode()
        assert draft.active() and calls(log, 'arm.hold_pose') == []
        assert server.sent == [(drafting.CMD_SET_DRAFT_MODE, {'active': True})]


def test_a_pose_that_is_not_five_angles_is_refused():
    try:
        make_robot(pose=[91, 15, 28, 83])
    except ValueError as e:
        assert 'servos 1 to 5' in str(e)
    else:
        raise AssertionError('a 4-angle pose was accepted')


def test_leaving_the_drafting_turns_off_only_the_headlight_it_turned_on():
    head, draft, server, log = make_robot()
    head.next_mode()
    head.next_mode()  # back to the user-controlled mode
    assert not draft.active() and not head.headlight.is_on
    assert server.sent[-1] == (drafting.CMD_SET_DRAFT_MODE, {'active': False})

    head, draft, server, log = make_robot(headlight_on=True)
    head.next_mode()
    head.next_sub_mode()  # to the vision: the light was on before the drafting, it stays on
    assert head.headlight.is_on
    assert calls(log, 'headlight.') == []
    assert server.sent == [(drafting.CMD_SET_DRAFT_MODE, {'active': True}),
                           (drafting.CMD_SET_DRAFT_MODE, {'active': False})]


def test_a_jetson_that_connects_hears_the_state_first():
    head, draft, server, log = make_robot()
    (tell,) = server.on_connect
    connection = FakeConnection()
    tell(connection)
    head.next_mode()
    tell(connection)
    assert connection.queued == [(drafting.CMD_SET_DRAFT_MODE, {'active': False}),
                                 (drafting.CMD_SET_DRAFT_MODE, {'active': True})]


def test_the_vision_returning_the_robot_does_not_end_a_draft():
    head, draft, server, log = make_robot()
    head.next_mode()
    # what the vision agent does on reaching its target, if a step was still running when the user switched
    assert not head.set_mode(gc.MODE_USER_CONTROLLED, only_from=gc.MODE_AUTONOMOUS,
                             only_from_sub_mode=gc.SUB_MODE_VISION, beep=None)
    assert draft.active()


def test_a_failed_vision_agent_leaves_the_drafting_available():
    head, draft, server, log = make_robot()
    head.next_mode()
    head.next_sub_mode()  # in the vision sub-mode when its agent fails
    head.remove_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_VISION)
    assert (head.robot_mode, head.robot_sub_mode) == (gc.MODE_USER_CONTROLLED, gc.SUB_MODE_WHEELS)
    assert head.robot_sub_mode_dict[gc.MODE_AUTONOMOUS] == [gc.SUB_MODE_DRAFTING]
    head.next_mode()
    assert draft.active()
    # the last sub-mode gone takes the mode with it
    head.remove_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_DRAFTING)
    assert head.robot_mode_list == [gc.MODE_USER_CONTROLLED]
    assert gc.MODE_AUTONOMOUS not in head.robot_sub_mode_dict
    assert (head.robot_mode, head.robot_sub_mode) == (gc.MODE_USER_CONTROLLED, gc.SUB_MODE_WHEELS)
    assert server.sent[-1] == (drafting.CMD_SET_DRAFT_MODE, {'active': False})


if __name__ == '__main__':
    tests = [value for name, value in sorted(globals().items()) if name.startswith('test_')]
    failures = 0
    for test in tests:
        try:
            test()
            print(f'PASS {test.__name__}')
        except Exception as error:  # noqa: BLE001 - keep going, report every test
            failures += 1
            print(f'FAIL {test.__name__}: {error!r}')
    print(f'\n{len(tests) - failures}/{len(tests)} passed')
    sys.exit(1 if failures else 0)
