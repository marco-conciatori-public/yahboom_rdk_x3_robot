"""
Characterization tests for the controllers: step 0 of docs/controller_refactor_plan.md.

They pin down what the controller code does TODAY, input by input and mode by mode, so the refactor can
be checked against them: steps 1 and 2 must keep every test passing, only the few helpers marked
"ENTRY POINT" below may change. Steps 3 and 4 change behaviour on purpose; update the affected
expectations in the same commit (tests that will change are marked "CHANGES IN STEP n").

Inputs use the logical gamepad vocabulary of the plan (stick_left_x, dpad_x, button_south, ...).

Nothing robot-specific is needed: args (yaml), utils (cv2, ultralytics) and the ROS2 listeners are
replaced by stubs, and time is a fake clock. Run it with
    python -m pytest tests/test_controller_bindings.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import io
import sys
import struct
import types
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import global_constants as gc  # noqa: E402  (plain constants, no dependencies)


# ----------------------------------------------------------------------------------------------------------
# stubs for the modules the controllers import, installed only while importing them
# ----------------------------------------------------------------------------------------------------------

# the test's own configuration, deliberately not read from configs/*.yaml so the expectations do not move
# when a tunable is retuned on the robot
TEST_CONFIGS = {
    'controller_interface.yaml': {'verbose': 0, 'button_cooldown': 4},
    'meta_quest_3_controller.yaml': {
        'verbose': 0, 'topic_name': '/vr_controller', 'axis_deadzone': 0.02, 'trigger_threshold': 0.5,
    },
    'controller_loop.yaml': {'verbose': 0, 'loop_sleep_time': 0.02, 'min_allowed_distance': [0.2, 0.4]},
    'lidar_listener.yaml': {'verbose': 0},
}
BUTTON_COOLDOWN = TEST_CONFIGS['controller_interface.yaml']['button_cooldown']
HOLD_TIME = 2.0  # robot_head.button_press_required_time in these tests


def _stub_import_args(yaml_path=None, **kwargs):
    parameters = dict(TEST_CONFIGS[Path(yaml_path).name])
    parameters.update(kwargs)
    return parameters


class StubVrControllerListener(object):
    """Replaces ros2.vr_controller_listener.ThreadedVrControllerListener: the test sets axes / buttons."""

    def __init__(self, topic_name, verbose=0):
        self.axes = None
        self.buttons = None

    def get_axes_and_buttons(self):
        return self.axes, self.buttons

    def delete_listener(self):
        pass


def _import_controllers():
    stubs = {
        'args': types.ModuleType('args'),
        'utils': types.ModuleType('utils'),
        'ros2': types.ModuleType('ros2'),
        'ros2.vr_controller_listener': types.ModuleType('ros2.vr_controller_listener'),
        'ros2.lidar_listener': types.ModuleType('ros2.lidar_listener'),
    }
    stubs['args'].import_args = _stub_import_args
    stubs['utils'].print_exception = lambda exception, message='': None
    stubs['ros2'].__path__ = []
    stubs['ros2.vr_controller_listener'].ThreadedVrControllerListener = StubVrControllerListener
    stubs['ros2.lidar_listener'].ThreadedLidarListener = None  # the lidar stays off in these tests

    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        from controllers import controller_interface, controller_loop, ps2_controller, meta_quest_3_controller
    finally:
        # the controller modules keep their references to the stubs; nothing else sees them
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
    return controller_interface, controller_loop, ps2_controller, meta_quest_3_controller


controller_interface, controller_loop, ps2_controller, meta_quest_3_controller = _import_controllers()


# ----------------------------------------------------------------------------------------------------------
# fakes
# ----------------------------------------------------------------------------------------------------------

def call(name, *args, **kwargs):
    return name, args, tuple(sorted(kwargs.items()))


class FakeClock(object):
    """Stands in for the `time` module of the controller code: time() is set by the test, sleep() is a no-op."""

    def __init__(self):
        self.now = 1000.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        pass

    def advance(self, seconds):
        self.now += seconds


class FakePart(object):
    """Any method call is recorded in the shared log as call('<prefix>.<method>', ...).

    Plain attributes (robot_mode, FOLDED_POSITION, ...) are set by the test and read normally;
    __getattr__ only runs for names that are not set.
    """

    def __init__(self, log, prefix, returns=None):
        self._log = log
        self._prefix = prefix
        self._returns = returns or {}

    def __getattr__(self, name):
        if name.startswith('_'):
            raise AttributeError(name)

        def method(*args, **kwargs):
            self._log.append(call(f'{self._prefix}.{name}', *args, **kwargs))
            return self._returns.get(name)

        return method


STORED_POSITION = ['stored', 'angles']

MODES = {
    'W': (gc.MODE_USER_CONTROLLED, gc.SUB_MODE_WHEELS),
    'FK': (gc.MODE_USER_CONTROLLED, gc.SUB_MODE_ARM_FK),
    'IK': (gc.MODE_USER_CONTROLLED, gc.SUB_MODE_ARM_IK),
    'AV': (gc.MODE_AUTONOMOUS_VISION, None),
}


class Rig(object):
    """A fake robot (head, body, arm, lights) and a fake clock, shared by any number of controllers."""

    def __init__(self, mode='W'):
        self.log = []
        self.clock = FakeClock()
        controller_interface.time = self.clock
        controller_loop.time = self.clock

        self.body = FakePart(self.log, 'body')
        self.light = FakePart(self.log, 'light')
        self.led = FakePart(self.log, 'led')
        self.head = FakePart(self.log, 'head', returns={'register_controller': True, 'unregister_controller': True})
        self.head.internal_light = self.light
        self.head.led_3_pin = self.led
        self.head.one_time_check = {}
        self.head.button_press_timestamp = {}
        self.head.button_press_required_time = HOLD_TIME
        # read by ControllerLoop only
        self.head.connected_controllers = 1
        self.head.buzzer_state_changed = False
        self.head.lidar_listener_status = 'inactive'
        self.head.speed_x = self.head.speed_y = self.head.speed_z = 0
        self.head.speed_coefficient = 1.0

        self.arm = FakePart(self.log, 'arm', returns={'get_safe_arm_angle_list': STORED_POSITION})
        self.arm.FOLDED_POSITION = ['folded']
        self.arm.FORWARD_POSITION = ['forward']
        self.arm.VERTICAL_POSITION = ['vertical']
        self.arm.memorizable_button_list = []
        self.arm.is_rigid = False

        self.set_mode(mode)

    def set_mode(self, mode):
        self.head.robot_mode, self.head.robot_sub_mode = MODES[mode]

    def controller(self, source='ps2'):
        # ENTRY POINT: how a controller is attached to the robot
        functions = controller_interface.ControllerFunctions(robot_head=self.head, robot_body=self.body, arm=self.arm)
        functions.test_source = source
        return functions

    def take_log(self):
        calls, self.log[:] = list(self.log), []
        return calls


# ----------------------------------------------------------------------------------------------------------
# ENTRY POINT: logical input -> today's ControllerFunctions method
# ----------------------------------------------------------------------------------------------------------

INPUT_TO_METHOD = {
    'stick_left_x': 'axis_left_x',
    'stick_left_y': 'axis_left_y',
    'stick_right_x': 'axis_right_x',
    'stick_right_y': 'axis_right_y',
    'dpad_x': 'axis_arrows_x',
    'dpad_y': 'axis_arrows_y',
    'button_south': 'button_south',
    'button_east': 'button_east',
    'button_west': 'button_west',
    'button_north': 'button_north',
    'button_l1': 'button_l1',
    'button_r1': 'button_r1',
    'button_l2': 'button_l2',
    'button_r2': 'button_r2',
    'button_select': 'button_select',
    'button_start': 'button_start',
    'button_stick_left': 'button_rocker_left',
    'button_stick_right': 'button_rocker_right',
}
METHOD_TO_INPUT = {method: name for name, method in INPUT_TO_METHOD.items()}
# the methods that take from_vr today; the Quest driver passes from_vr=True to exactly these
FROM_VR_METHODS = {'button_south', 'button_west', 'button_l1', 'button_r1'}


def send(functions, input_name, value):
    method_name = INPUT_TO_METHOD[input_name]
    method = getattr(functions, method_name)
    if functions.test_source == 'quest' and method_name in FROM_VR_METHODS:
        method(value, from_vr=True)
    else:
        method(value)


def driver_inputs(log):
    """Turns the calls a driver made on a recording ControllerFunctions into (input, value) pairs.

    Also checks the from_vr wiring: a call carries from_vr=True exactly when it is one of FROM_VR_METHODS
    and comes from the Quest (the recorder prefix says which driver it was).
    """
    inputs = []
    for name, args, kwargs in log:
        prefix, method = name.split('.')
        if method in ('connected', 'disconnected'):
            continue
        expected_kwargs = (('from_vr', True),) if prefix == 'quest' and method in FROM_VR_METHODS else ()
        assert kwargs == expected_kwargs, f'{name}{args} called with {kwargs}, expected {expected_kwargs}'
        inputs.append((METHOD_TO_INPUT[method], args[0]))
    return inputs


# ----------------------------------------------------------------------------------------------------------
# input -> robot calls, mode by mode
# ----------------------------------------------------------------------------------------------------------

PS2 = ('ps2',)
QUEST = ('quest',)
BOTH = ('ps2', 'quest')
ALL_MODES = ('W', 'FK', 'IK', 'AV')
ARM = ('FK', 'IK')
PRESS_RELEASE_NOTHING = [(True, []), (False, [])]

# (sources, modes, input, [(value, calls expected right after sending it), ...]); every row starts from a
# fresh robot and controller. Long presses, cooldowns and memory slots have their own tests further down.
# The Quest rows cover only the inputs its driver produces (no dpad, north or stick clicks: see the driver
# tests for which Quest input becomes which logical input).
CASES = [
    # left stick
    (BOTH, ('W',), 'stick_left_x', [(0.5, [call('head.set_movement', speed_y=0.5)])]),
    (BOTH, ('FK',), 'stick_left_x', [(0.5, [call('arm.update_speed_fk', servo_id=0, value=-0.5)])]),
    (BOTH, ('IK',), 'stick_left_x', [(0.5, [call('arm.update_speed_ik', value_x=0.5)])]),
    (BOTH, ('AV',), 'stick_left_x', [(0.5, [])]),
    (BOTH, ('W',), 'stick_left_y', [(0.5, [call('head.set_movement', speed_x=0.5)])]),
    (BOTH, ('FK',), 'stick_left_y', [(0.5, [call('arm.update_speed_fk', servo_id=1, value=-0.5)])]),
    (BOTH, ('IK',), 'stick_left_y', [(0.5, [call('arm.update_speed_ik', value_y=0.5)])]),
    (BOTH, ('AV',), 'stick_left_y', [(0.5, [])]),
    # right stick
    (BOTH, ('W',), 'stick_right_x', [(0.5, [call('head.set_movement', speed_z=0.5)])]),
    (BOTH, ARM, 'stick_right_x', [(0.5, [call('arm.update_speed_fk', servo_id=4, value=0.5)])]),
    (BOTH, ('AV',), 'stick_right_x', [(0.5, [])]),
    (BOTH, ('W', 'FK', 'AV'), 'stick_right_y', [(0.5, [])]),
    (BOTH, ('IK',), 'stick_right_y', [(0.5, [call('arm.update_speed_ik', value_z=-0.5)])]),
    # dpad (PS2 arrows, reported as an axis that is -1, 0 or 1)
    (PS2, ('W',), 'dpad_x', [(1.0, [call('head.set_movement', speed_y=1.0)])]),
    (PS2, ('FK',), 'dpad_x', [(1.0, [call('arm.update_speed_fk', servo_id=3, value=1.0)])]),
    (PS2, ('IK',), 'dpad_x', [(1.0, [])]),
    (PS2, ('AV',), 'dpad_x', [(1.0, [call('head.next_target')]), (0.0, []),
                              (-1.0, [call('head.previous_target')])]),
    (PS2, ('W',), 'dpad_y', [(1.0, [call('head.set_movement', speed_x=1.0)])]),
    (PS2, ('FK',), 'dpad_y', [(1.0, [call('arm.update_speed_fk', servo_id=2, value=-1.0)])]),
    (PS2, ('IK',), 'dpad_y', [(1.0, [])]),
    (PS2, ('AV',), 'dpad_y', [(1.0, [call('head.next_vision_model')]), (0.0, []),
                              (-1.0, [call('head.previous_vision_model')])]),
    # south: push-to-talk in every mode, the source decides which mic
    (PS2, ALL_MODES, 'button_south', [(True, [call('head.start_voice_session', 'robot')]),
                                      (False, [call('head.stop_voice_session', 'robot')])]),
    (QUEST, ALL_MODES, 'button_south', [(True, [call('head.start_voice_session', 'app')]),
                                        (False, [call('head.stop_voice_session', 'app')])]),
    # east
    (BOTH, ('W',), 'button_east', [(True, [call('head.toggle_headlight')]), (False, [])]),
    (BOTH, ('AV',), 'button_east', PRESS_RELEASE_NOTHING),
    # west
    (PS2, ('W',), 'button_west', [(True, [call('head.toggle_lidar_listener')]), (False, [])]),
    (QUEST, ('W',), 'button_west', PRESS_RELEASE_NOTHING),
    (BOTH, ('AV',), 'button_west', PRESS_RELEASE_NOTHING),
    # north
    (PS2, ('W', 'AV'), 'button_north', [(True, [call('light.next_light_effect')]), (False, [])]),
    # l1 / r1
    (PS2, ('W',), 'button_l1', [(True, [call('head.toggle_hotspot')]), (False, [])]),
    (QUEST, ('W',), 'button_l1', PRESS_RELEASE_NOTHING),
    (BOTH, ARM, 'button_l1', [(True, [call('arm.update_speed_fk', servo_id=5, value=-1)]),
                              (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (BOTH, ('AV',), 'button_l1', PRESS_RELEASE_NOTHING),
    (PS2, ('W',), 'button_r1', [(True, [call('head.toggle_ros2_vr_connection')]), (False, [])]),
    (QUEST, ('W',), 'button_r1', PRESS_RELEASE_NOTHING),
    (BOTH, ARM, 'button_r1', [(True, [call('arm.update_speed_fk', servo_id=5, value=1)]),
                              (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (BOTH, ('AV',), 'button_r1', PRESS_RELEASE_NOTHING),
    # l2 / r2: speed, every mode
    (BOTH, ALL_MODES, 'button_l2', [(True, [call('head.decrease_speed_coefficient')]), (False, [])]),
    (BOTH, ALL_MODES, 'button_r2', [(True, [call('head.increase_speed_coefficient')]), (False, [])]),
    # select: a short press changes sub-mode, every mode (long press: see test_select_*)
    (BOTH, ALL_MODES, 'button_select', [(True, []), (False, [call('head.next_sub_mode')])]),
    # start: arm rigid / loose in the arm sub-modes
    (BOTH, ARM, 'button_start', [(True, [call('arm.toggle_rigid')]), (False, [])]),
    (BOTH, ('W', 'AV'), 'button_start', PRESS_RELEASE_NOTHING),
    # stick clicks: unused
    (PS2, ALL_MODES, 'button_stick_left', PRESS_RELEASE_NOTHING),
    (PS2, ALL_MODES, 'button_stick_right', PRESS_RELEASE_NOTHING),
]


def test_input_table():
    failures = []
    for sources, modes, input_name, steps in CASES:
        for source in sources:
            for mode in modes:
                rig = Rig(mode)
                functions = rig.controller(source)
                for value, expected in steps:
                    send(functions, input_name, value)
                    got = rig.take_log()
                    if got != expected:
                        failures.append(f'{source} {mode} {input_name}={value}: got {got}, expected {expected}')
    assert not failures, '\n' + '\n'.join(failures)


# ----------------------------------------------------------------------------------------------------------
# long presses: select, arm memory
# ----------------------------------------------------------------------------------------------------------

def test_select_long_press_changes_mode():
    for mode in ALL_MODES:
        rig = Rig(mode)
        functions = rig.controller()
        send(functions, 'button_select', True)
        rig.clock.advance(HOLD_TIME)
        send(functions, 'button_select', False)
        assert rig.take_log() == [call('head.next_mode')], mode


def test_select_just_short_of_long_press_changes_sub_mode():
    rig = Rig('W')
    functions = rig.controller()
    send(functions, 'button_select', True)
    rig.clock.advance(HOLD_TIME - 0.01)
    send(functions, 'button_select', False)
    assert rig.take_log() == [call('head.next_sub_mode')]


MEMORY_BUTTONS = {
    'button_east': ['folded'],
    'button_west': ['forward'],
    'button_north': ['vertical'],
}


def test_arm_memory_short_press_recalls_seeded_position():
    for mode in ARM:
        for input_name, position in MEMORY_BUTTONS.items():
            rig = Rig(mode)
            functions = rig.controller()
            send(functions, input_name, True)
            assert rig.take_log() == [call('led.set_color', gc.ORANGE)], (mode, input_name)
            send(functions, input_name, False)
            assert rig.take_log() == [
                call('led.set_color', gc.POWER_OFF),
                call('arm.set_desired_angles', angle_list=position),
            ], (mode, input_name)


def test_arm_memory_long_press_stores_then_short_press_recalls_it():
    for input_name in MEMORY_BUTTONS:
        rig = Rig('FK')
        functions = rig.controller()
        send(functions, input_name, True)
        rig.clock.advance(HOLD_TIME)
        rig.take_log()
        send(functions, input_name, False)
        assert rig.take_log() == [
            call('led.set_color', gc.POWER_OFF),
            call('arm.get_safe_arm_angle_list', clamped=True, default_value=90, exclude_gripper_opening=True),
        ], input_name
        rig.clock.advance(1)
        send(functions, input_name, True)
        send(functions, input_name, False)
        assert rig.take_log()[-1] == call('arm.set_desired_angles', angle_list=STORED_POSITION), input_name


def test_arm_memory_is_per_controller():
    # decided to keep (plan, Decisions): each controller has its own slots
    rig = Rig('FK')
    ps2 = rig.controller('ps2')
    quest = rig.controller('quest')
    send(ps2, 'button_east', True)
    rig.clock.advance(HOLD_TIME)
    send(ps2, 'button_east', False)
    rig.clock.advance(1)
    rig.take_log()
    send(quest, 'button_east', True)
    send(quest, 'button_east', False)
    assert rig.take_log()[-1] == call('arm.set_desired_angles', angle_list=['folded'])


def test_long_press_feedback_from_control_loop():
    # the control loop turns the LED green and beeps once when a memory button has been held long enough
    rig = Rig('FK')
    functions = rig.controller()
    loop = controller_loop.ControllerLoop(robot_body=rig.body, robot_head=rig.head, arm=rig.arm)

    def feedback():
        loop.update_robot_loop()
        return [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')]

    send(functions, 'button_east', True)
    rig.take_log()
    rig.clock.advance(HOLD_TIME - 0.5)  # halves keep the float sums exact
    assert feedback() == []
    rig.clock.advance(0.5)
    assert feedback() == [call('led.set_color', gc.GREEN), call('body.set_beep', gc.SHORT_BEEP)]
    assert feedback() == []  # only once per press


def test_no_long_press_feedback_for_select():
    rig = Rig('FK')
    functions = rig.controller()
    loop = controller_loop.ControllerLoop(robot_body=rig.body, robot_head=rig.head, arm=rig.arm)
    send(functions, 'button_select', True)
    rig.clock.advance(HOLD_TIME)
    rig.take_log()
    loop.update_robot_loop()
    assert [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')] == []


def test_no_long_press_feedback_in_wheels():
    rig = Rig('FK')
    functions = rig.controller()
    loop = controller_loop.ControllerLoop(robot_body=rig.body, robot_head=rig.head, arm=rig.arm)
    send(functions, 'button_east', True)
    rig.set_mode('W')
    rig.clock.advance(HOLD_TIME)
    rig.take_log()
    loop.update_robot_loop()
    assert [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')] == []


# ----------------------------------------------------------------------------------------------------------
# cooldowns
# ----------------------------------------------------------------------------------------------------------

def _presses_in_cooldown(mode, input_name, expected_call):
    rig = Rig(mode)
    functions = rig.controller()
    for _ in range(2):
        send(functions, input_name, True)
        send(functions, input_name, False)
        rig.clock.advance(BUTTON_COOLDOWN - 0.5)
    send(functions, input_name, True)
    assert rig.take_log() == [expected_call, expected_call], input_name


def test_lidar_toggle_cooldown():
    # pressed at t=0 (runs), t=3.5 (dropped), t=7 (runs)
    _presses_in_cooldown('W', 'button_west', call('head.toggle_lidar_listener'))


def test_arm_rigid_cooldown():
    _presses_in_cooldown('FK', 'button_start', call('arm.toggle_rigid'))


def test_cooldown_is_per_controller():
    # CHANGES IN STEP 3: cooldown keyed by action, shared across controllers, so the second toggle is dropped
    rig = Rig('FK')
    ps2 = rig.controller('ps2')
    quest = rig.controller('quest')
    send(ps2, 'button_start', True)
    send(quest, 'button_start', True)
    assert rig.take_log() == [call('arm.toggle_rigid'), call('arm.toggle_rigid')]


def test_connect_and_disconnect():
    rig = Rig()
    functions = rig.controller()
    functions.connected(controller_id=3)
    functions.disconnected(controller_id=3)
    assert rig.take_log() == [
        call('head.register_controller', controller_id=3),
        call('head.unregister_controller', controller_id=3),
    ]


# ----------------------------------------------------------------------------------------------------------
# drivers: raw device input -> logical input
# ----------------------------------------------------------------------------------------------------------

def _ps2_event(event_type, number, value):
    return struct.pack('IhBB', 0, value, event_type, number)


AXIS, BUTTON = 0x02, 0x01
PS2_EVENTS = [
    # (type, number, raw value) -> (input, value); axes are scaled to [-1, 1] and inverted
    ((AXIS, 0x00, 32767), ('stick_left_x', -1.0)),
    ((AXIS, 0x01, -32767), ('stick_left_y', 1.0)),
    ((AXIS, 0x02, 32767), ('stick_right_x', -1.0)),
    ((AXIS, 0x03, -32767), ('stick_right_y', 1.0)),
    ((AXIS, 0x06, 32767), ('dpad_x', -1.0)),
    ((AXIS, 0x07, -32767), ('dpad_y', 1.0)),
    ((BUTTON, 0x00, 1), ('button_south', 1)),
    ((BUTTON, 0x01, 1), ('button_east', 1)),
    ((BUTTON, 0x03, 1), ('button_west', 1)),
    ((BUTTON, 0x04, 1), ('button_north', 1)),
    ((BUTTON, 0x06, 1), ('button_l1', 1)),
    ((BUTTON, 0x07, 0), ('button_r1', 0)),
    ((BUTTON, 0x08, 1), ('button_l2', 1)),
    ((BUTTON, 0x09, 1), ('button_r2', 1)),
    ((BUTTON, 0x0A, 1), ('button_select', 1)),
    ((BUTTON, 0x0B, 1), ('button_start', 1)),
    ((BUTTON, 0x0D, 1), ('button_stick_left', 1)),
    ((BUTTON, 0x0E, 1), ('button_stick_right', 1)),
]
PS2_IGNORED_EVENTS = [
    (AXIS, 0x04, 1000),  # L2 also sends an axis event: ignored
    (AXIS, 0x05, 1000),  # R2 too
    (BUTTON, 0x02, 1),  # not in the function table
    (0x81, 0x00, 0),  # init event (type | 0x80): not in the function table
]


def _ps2_driver(events):
    log = []
    driver = ps2_controller.PS2Controller(controller_functions=FakePart(log, 'ps2'), controller_id=99)
    # the device does not exist here, so the driver starts disconnected: plug a byte stream in instead
    driver._controller = io.BytesIO(b''.join(_ps2_event(*event) for event in events))
    driver._is_connected = True
    return driver, log


def test_ps2_driver_maps_events():
    for event, expected in PS2_EVENTS:
        driver, log = _ps2_driver([event])
        assert driver.event_listener() == gc.STATE_OK
        assert driver_inputs(log) == [expected], event
        driver._is_connected = False


def test_ps2_driver_ignores_events():
    for event in PS2_IGNORED_EVENTS:
        driver, log = _ps2_driver([event])
        assert driver.event_listener() == gc.STATE_OK
        assert driver_inputs(log) == [], event
        driver._is_connected = False


def test_ps2_driver_read_error_disconnects():
    log = []
    driver = ps2_controller.PS2Controller(controller_functions=FakePart(log, 'ps2'), controller_id=99)

    class BrokenDevice(object):
        def read(self, size):
            raise OSError('unplugged')

    driver._controller = BrokenDevice()
    driver._is_connected = True
    assert driver.event_listener() == gc.STATE_DISCONNECT
    assert log == [call('ps2.disconnected', controller_id=99)]


def _quest_driver():
    log = []
    driver = meta_quest_3_controller.MetaQuest3Controller(controller_functions=FakePart(log, 'quest'), controller_id=1)
    assert log == [call('quest.connected', controller_id=1)]
    log[:] = []
    return driver, log


def _quest_state(driver, axes=None, buttons=None):
    listener = driver.controller_listener
    listener.axes = [0.0] * 8 if listener.axes is None else listener.axes
    listener.buttons = [0] * 7 if listener.buttons is None else listener.buttons
    for index, value in (axes or {}).items():
        listener.axes[index] = value
    for index, value in (buttons or {}).items():
        listener.buttons[index] = value


# Joy message layout: axes 0/1 left stick, 2 left index trigger, 3 left grip, 4/5 right stick,
# 6 right index trigger, 7 right grip; buttons 0 A, 1 B, 2 X, 3 Y, 4 left stick click, 5 right stick click, 6 menu
QUEST_BUTTONS = [
    (0, 'button_south'),
    (1, 'button_east'),
    (2, 'button_west'),
    (4, 'button_select'),
    (5, 'button_start'),
]
QUEST_TRIGGERS = [
    (3, 'button_l2'),  # left grip
    (7, 'button_r2'),  # right grip
    (2, 'button_l1'),  # left index trigger
    (6, 'button_r1'),  # right index trigger
]
QUEST_STICKS = [
    (0, 'stick_left_x'),
    (1, 'stick_left_y'),
    (4, 'stick_right_x'),
    (5, 'stick_right_y'),
]


def test_quest_driver_no_data_yet():
    driver, log = _quest_driver()
    assert driver.event_listener() == gc.STATE_OK
    assert log == []


def test_quest_driver_buttons():
    for index, input_name in QUEST_BUTTONS:
        driver, log = _quest_driver()
        _quest_state(driver)
        driver.event_listener()
        assert log == [], index
        _quest_state(driver, buttons={index: 1})
        driver.event_listener()
        driver.event_listener()  # no change, no event
        _quest_state(driver, buttons={index: 0})
        driver.event_listener()
        assert driver_inputs(log) == [(input_name, True), (input_name, False)], index


def test_quest_driver_reserved_buttons_unused():
    # Y (3) and menu (6) belong to the VR app
    driver, log = _quest_driver()
    _quest_state(driver, buttons={3: 1, 6: 1})
    driver.event_listener()
    assert log == []


def test_quest_driver_triggers_are_buttons():
    for index, input_name in QUEST_TRIGGERS:
        driver, log = _quest_driver()
        _quest_state(driver, axes={index: 0.5})  # threshold is strict
        driver.event_listener()
        assert log == [], index
        _quest_state(driver, axes={index: 0.6})
        driver.event_listener()
        _quest_state(driver, axes={index: 0.9})
        driver.event_listener()
        _quest_state(driver, axes={index: 0.1})
        driver.event_listener()
        assert driver_inputs(log) == [(input_name, True), (input_name, False)], index


def test_quest_driver_sticks_with_deadzone():
    for index, input_name in QUEST_STICKS:
        driver, log = _quest_driver()
        _quest_state(driver, axes={index: 0.5})  # passed through as is, not inverted
        driver.event_listener()
        _quest_state(driver, axes={index: 0.51})  # within the deadzone of the last sent value
        driver.event_listener()
        _quest_state(driver, axes={index: 0.6})
        driver.event_listener()
        assert driver_inputs(log) == [(input_name, 0.5), (input_name, 0.6)], index


def test_quest_driver_event_order():
    # within one message: buttons, then triggers, then sticks
    driver, log = _quest_driver()
    _quest_state(driver, axes={0: 0.5, 6: 0.9}, buttons={1: 1})
    driver.event_listener()
    assert driver_inputs(log) == [('button_east', True), ('button_r1', True), ('stick_left_x', 0.5)]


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
