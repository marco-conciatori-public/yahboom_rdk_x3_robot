"""
Characterization tests for the controllers, written as step 0 of the controller refactor (done 2026-12-06;
the design decisions are in the docstring of controllers/bindings.py).

They pinned down what the controller code did before the refactor, input by input and mode by mode, so
the refactor can be checked against them: steps 1 and 2 kept every expectation unchanged, only the
fakes and the few helpers marked "ENTRY POINT" below changed. Steps 3 and 4 changed behaviour on purpose,
and the affected expectations say so ("changed in step n").
The sections "new in step 2" and "new in step 4" test what has no counterpart in the old code.

Inputs use the logical gamepad vocabulary of controllers/inputs.py (stick_left_x, dpad_x, button_south, ...).

Nothing robot-specific is needed: args (yaml), utils (cv2, ultralytics), the ROS2 listeners, Hobot.GPIO and
thread_health are replaced by stubs, and time is a fake clock. Run it with
    python -m pytest tests/test_controller_bindings.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import io
import sys
import struct
import threading
import types
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import global_constants as gc  # noqa: E402  (plain constants, no dependencies)
import mode_cycling  # noqa: E402  (no dependencies)


# ----------------------------------------------------------------------------------------------------------
# stubs for the modules the controllers import, installed only while importing them
# ----------------------------------------------------------------------------------------------------------

# the test's own configuration, deliberately not read from configs/*.yaml so the expectations do not move
# when a tunable is retuned on the robot
TEST_CONFIGS = {
    'controller_bindings.yaml': {'verbose': 0, 'button_cooldown': 4, 'flick_threshold': 0.5},
    'meta_quest_3_controller.yaml': {
        'verbose': 0, 'topic_name': '/vr_controller', 'axis_deadzone': 0.02, 'trigger_threshold': 0.5,
    },
    'controller_loop.yaml': {'verbose': 0, 'loop_sleep_time': 0.02, 'min_allowed_distance': [0.2, 0.4]},
    'lidar_listener.yaml': {'verbose': 0},
    'robot_buttons.yaml': {
        'verbose': 0, 'poll_interval': 0.02, 'debounce_time': 0.07, 'repress_lockout': 0.3, 'enabled': True,
    },
}
BUTTON_COOLDOWN = TEST_CONFIGS['controller_bindings.yaml']['button_cooldown']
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


class FakeGPIO(types.ModuleType):
    """Replaces Hobot.GPIO: the test sets the pin levels (1 = released, pulled up; 0 = pressed)."""
    BOARD = 'BOARD'
    IN = 'IN'
    OUT = 'OUT'
    LOW = 0
    HIGH = 1

    def __init__(self):
        super().__init__('Hobot.GPIO')
        self.levels = {}
        self.mode = None

    def getmode(self):
        return self.mode

    def setmode(self, mode):
        self.mode = mode

    def setup(self, pins, direction, initial=None):
        for pin in (pins if isinstance(pins, list) else [pins]):
            self.levels.setdefault(pin, self.HIGH if initial is None else initial)

    def output(self, pin, level):
        self.levels[pin] = level
        if self.on_output is not None:
            self.on_output(pin, level)

    on_output = None

    def input(self, pin):
        return self.levels[pin]

    def cleanup(self, pins=None):
        pass


fake_gpio = FakeGPIO()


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
    stubs['Hobot'] = types.ModuleType('Hobot')
    stubs['Hobot'].__path__ = []
    stubs['Hobot'].GPIO = fake_gpio
    stubs['Hobot.GPIO'] = fake_gpio
    stubs['thread_health'] = types.ModuleType('thread_health')
    stubs['thread_health'].beat = lambda name=None: None
    stubs['thread_health'].stopped = []
    stubs['thread_health'].mark_stopped = lambda reason=None, name=None: stubs['thread_health'].stopped.append(reason)

    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        from controllers import adapters, bindings, controller_loop, ps2_controller, meta_quest_3_controller
        from gpio import robot_buttons, led_3_pin
    finally:
        # the controller modules keep their references to the stubs; nothing else sees them
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
    return adapters, bindings, controller_loop, ps2_controller, meta_quest_3_controller, robot_buttons, led_3_pin


(adapters, bindings, controller_loop, ps2_controller, meta_quest_3_controller,
 robot_buttons, led_3_pin) = _import_controllers()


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

    def monotonic(self):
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
    'AV': (gc.MODE_AUTONOMOUS, gc.SUB_MODE_VISION),
    'AD': (gc.MODE_AUTONOMOUS, gc.SUB_MODE_DRAFTING),
}


LAYOUTS = {
    'ps2': bindings.gamepad_layout,
    'quest': bindings.quest_layout,
    'robot_buttons': bindings.robot_buttons_layout,
}


class Rig(object):
    """A fake robot (head, body, arm, lights) and a fake clock, shared by any number of controllers."""

    def __init__(self, mode='W'):
        self.log = []
        self.clock = FakeClock()
        adapters.time = self.clock
        controller_loop.time = self.clock
        robot_buttons.time = self.clock

        self.body = FakePart(self.log, 'body')
        self.light = FakePart(self.log, 'light')
        self.led = FakePart(self.log, 'led')
        self.head = FakePart(self.log, 'head', returns={'register_controller': True, 'unregister_controller': True})
        self.head.internal_light = self.light
        self.head.led_3_pin = self.led
        self.head.button_press_required_time = HOLD_TIME
        # read by ControllerLoop only
        self.head.state_lock = threading.RLock()
        self.head.connected_controllers = 1
        self.head.buzzer_state_changed = False
        self.head.lidar_listener_status = 'inactive'
        self.head.speed_x = self.head.speed_y = self.head.speed_z = 0
        self.head.speed_coefficient = 1.0
        # every dispatched input notes a command (it keeps the touch panel awake): counted here, not logged, so
        # the logs of the other tests hold only the actions
        self.head.command_count = 0

        def note_command():
            self.head.command_count += 1

        self.head.note_command = note_command

        self.arm = FakePart(self.log, 'arm', returns={'get_safe_arm_angle_list': STORED_POSITION})
        self.arm.FOLDED_POSITION = ['folded']
        self.arm.FORWARD_POSITION = ['forward']
        self.arm.VERTICAL_POSITION = ['vertical']
        self.arm.is_rigid = False

        self.hold_watcher = adapters.HoldWatcher(robot_head=self.head)
        self.cooldowns = adapters.SharedCooldowns()
        self.set_mode(mode)

    def set_mode(self, mode):
        self.head.robot_mode, self.head.robot_sub_mode = MODES[mode]

    def controller(self, source='ps2'):
        # ENTRY POINT: how a controller is attached to the robot
        return bindings.Bindings(
            robot_head=self.head, robot_body=self.body, arm=self.arm, hold_watcher=self.hold_watcher,
            cooldowns=self.cooldowns, layout=LAYOUTS[source],
        )

    def loop(self):
        # ENTRY POINT: the control loop, which times the long presses
        return controller_loop.ControllerLoop(
            robot_body=self.body, robot_head=self.head, arm=self.arm, hold_watcher=self.hold_watcher,
        )

    def take_log(self):
        calls, self.log[:] = list(self.log), []
        return calls


# ----------------------------------------------------------------------------------------------------------
# ENTRY POINT: how an input reaches the controller, and what a driver sends
# ----------------------------------------------------------------------------------------------------------

def send(functions, input_name, value):
    functions.dispatch(input_name, value)


def driver_inputs(log):
    """Turns the calls a driver made on a recording Bindings into (input, value) pairs."""
    inputs = []
    for name, args, kwargs in log:
        method = name.split('.')[1]
        if method in ('connected', 'disconnected'):
            continue
        assert method == 'dispatch' and not kwargs, f'unexpected driver call {name}{args}{kwargs}'
        inputs.append(args)
    return inputs


# ----------------------------------------------------------------------------------------------------------
# input -> robot calls, mode by mode
# ----------------------------------------------------------------------------------------------------------

PS2 = ('ps2',)
QUEST = ('quest',)
BOTH = ('ps2', 'quest')
ALL_MODES = ('W', 'FK', 'IK', 'AV', 'AD')
ARM = ('FK', 'IK')
PRESS_RELEASE_NOTHING = [(True, []), (False, [])]

# (sources, modes, input, [(value, calls expected right after sending it), ...]); every row starts from a
# fresh robot and controller. Long presses, cooldowns and memory slots have their own tests further down.
# The Quest rows cover only the inputs its driver produces (no dpad, north or stick clicks: see the driver
# tests for which Quest input becomes which logical input).
CASES = [
    # left stick
    (BOTH, ('W',), 'stick_left_x', [(0.5, [call('head.set_movement', speed_y=0.5)])]),
    (PS2, ('FK',), 'stick_left_x', [(0.5, [call('arm.update_speed_fk', servo_id=0, value=-0.5)])]),
    (QUEST, ('FK',), 'stick_left_x', [(0.5, [])]),  # changed in step 4: no FK on the Quest
    (BOTH, ('IK',), 'stick_left_x', [(0.5, [call('arm.update_speed_ik', value_x=0.5)])]),
    (BOTH, ('AV',), 'stick_left_x', [(0.5, [])]),
    (BOTH, ('W',), 'stick_left_y', [(0.5, [call('head.set_movement', speed_x=0.5)])]),
    (PS2, ('FK',), 'stick_left_y', [(0.5, [call('arm.update_speed_fk', servo_id=1, value=-0.5)])]),
    (QUEST, ('FK',), 'stick_left_y', [(0.5, [])]),
    (BOTH, ('IK',), 'stick_left_y', [(0.5, [call('arm.update_speed_ik', value_y=0.5)])]),
    (BOTH, ('AV',), 'stick_left_y', [(0.5, [])]),
    # right stick
    (BOTH, ('W',), 'stick_right_x', [(0.5, [call('head.set_movement', speed_z=0.5)])]),
    (PS2, ARM, 'stick_right_x', [(0.5, [call('arm.update_speed_fk', servo_id=4, value=0.5)])]),
    (QUEST, ('IK',), 'stick_right_x', [(0.5, [call('arm.update_speed_fk', servo_id=4, value=0.5)])]),
    (QUEST, ('FK',), 'stick_right_x', [(0.5, [])]),
    (PS2, ('AV',), 'stick_right_x', [(0.5, [])]),
    # changed in step 4: the Quest has no dpad, so right stick flicks cycle target and vision model
    (QUEST, ('AV',), 'stick_right_x', [(0.3, []), (0.8, [call('head.next_target')]), (1.0, []), (0.1, []),
                                       (-0.8, [call('head.previous_target')])]),
    (BOTH, ('W', 'FK'), 'stick_right_y', [(0.5, [])]),
    (PS2, ('AV',), 'stick_right_y', [(0.5, [])]),
    (QUEST, ('AV',), 'stick_right_y', [(0.8, [call('head.next_vision_model')]), (0.0, []),
                                       (-0.8, [call('head.previous_vision_model')])]),
    (BOTH, ('IK',), 'stick_right_y', [(0.5, [call('arm.update_speed_ik', value_z=-0.5)])]),
    # dpad (PS2 arrows, reported as an axis that is -1, 0 or 1)
    (PS2, ('W',), 'dpad_x', [(1.0, [call('head.set_movement', speed_y=1.0)])]),
    (PS2, ('FK',), 'dpad_x', [(1.0, [call('arm.update_speed_fk', servo_id=3, value=1.0)])]),
    (PS2, ('IK',), 'dpad_x', [(1.0, [])]),
    # the drafting: no arrows, sticks or face buttons (the look is a touch panel button)
    (BOTH, ('AD',), 'stick_left_x', [(0.5, [])]),
    (BOTH, ('AD',), 'stick_right_y', [(0.8, [])]),
    (PS2, ('AD',), 'dpad_x', [(1.0, []), (0.0, [])]),
    (PS2, ('AD',), 'dpad_y', [(1.0, []), (0.0, [])]),
    (BOTH, ('AD',), 'button_east', PRESS_RELEASE_NOTHING),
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
    (PS2, ARM, 'button_l1', [(True, [call('arm.update_speed_fk', servo_id=5, value=-1)]),
                             (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (QUEST, ('IK',), 'button_l1', [(True, [call('arm.update_speed_fk', servo_id=5, value=-1)]),
                                   (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (QUEST, ('FK',), 'button_l1', PRESS_RELEASE_NOTHING),
    (BOTH, ('AV',), 'button_l1', PRESS_RELEASE_NOTHING),
    (PS2, ('W',), 'button_r1', [(True, [call('head.toggle_ros2_vr_connection')]), (False, [])]),
    (QUEST, ('W',), 'button_r1', PRESS_RELEASE_NOTHING),
    (PS2, ARM, 'button_r1', [(True, [call('arm.update_speed_fk', servo_id=5, value=1)]),
                             (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (QUEST, ('IK',), 'button_r1', [(True, [call('arm.update_speed_fk', servo_id=5, value=1)]),
                                   (False, [call('arm.update_speed_fk', servo_id=5, value=0)])]),
    (QUEST, ('FK',), 'button_r1', PRESS_RELEASE_NOTHING),
    (BOTH, ('AV',), 'button_r1', PRESS_RELEASE_NOTHING),
    # l2 / r2: speed, every mode
    (BOTH, ALL_MODES, 'button_l2', [(True, [call('head.decrease_speed_coefficient')]), (False, [])]),
    (BOTH, ALL_MODES, 'button_r2', [(True, [call('head.increase_speed_coefficient')]), (False, [])]),
    # select: a short press changes sub-mode, every mode (long press: see test_select_*)
    (PS2, ALL_MODES, 'button_select', [(True, []), (False, [call('head.next_sub_mode')])]),
    # changed in step 4: the Quest's select skips the sub-modes it does not use (FK)
    (QUEST, ALL_MODES, 'button_select', [(True, []), (False, [call('head.next_sub_mode',
                                                                   allowed=(gc.SUB_MODE_WHEELS,
                                                                            gc.SUB_MODE_ARM_IK,
                                                                            gc.SUB_MODE_VISION,
                                                                            gc.SUB_MODE_DRAFTING))])]),
    # start: arm rigid / loose in the arm sub-modes
    (PS2, ARM, 'button_start', [(True, [call('arm.toggle_rigid')]), (False, [])]),
    (QUEST, ('IK',), 'button_start', [(True, [call('arm.toggle_rigid')]), (False, [])]),
    (QUEST, ('FK',), 'button_start', PRESS_RELEASE_NOTHING),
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
        rig.arm.desired_angle_list = [90] * 6
        functions = rig.controller()
        send(functions, input_name, True)
        rig.clock.advance(HOLD_TIME)
        rig.take_log()
        send(functions, input_name, False)
        assert rig.take_log() == [
            call('led.set_color', gc.POWER_OFF),
            # a servo that does not answer is stored at its desired angle
            call('arm.get_safe_arm_angle_list', clamped=True, fallback=[90] * 6, exclude_gripper_opening=True),
        ], input_name
        rig.clock.advance(1)
        send(functions, input_name, True)
        send(functions, input_name, False)
        assert rig.take_log()[-1] == call('arm.set_desired_angles', angle_list=STORED_POSITION), input_name


def test_arm_memory_is_per_controller():
    # decided to keep (plan, Decisions): each controller has its own slots
    rig = Rig('IK')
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
    loop = rig.loop()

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
    loop = rig.loop()
    send(functions, 'button_select', True)
    rig.clock.advance(HOLD_TIME)
    rig.take_log()
    loop.update_robot_loop()
    assert [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')] == []


def test_no_long_press_feedback_in_wheels():
    rig = Rig('FK')
    functions = rig.controller()
    loop = rig.loop()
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


def test_cooldown_is_shared_by_the_controllers():
    # changed in step 3: keyed by action, so the PS2 pad and the Quest cannot toggle the same thing back to back
    # (before, each controller had its own cooldown and both toggles ran)
    rig = Rig('IK')
    ps2 = rig.controller('ps2')
    quest = rig.controller('quest')
    send(ps2, 'button_start', True)
    send(quest, 'button_start', True)
    assert rig.take_log() == [call('arm.toggle_rigid')]
    rig.clock.advance(BUTTON_COOLDOWN)
    send(quest, 'button_start', True)
    assert rig.take_log() == [call('arm.toggle_rigid')]


def test_cooldowns_of_different_actions_are_independent():
    rig = Rig('IK')
    functions = rig.controller()
    send(functions, 'button_start', True)
    rig.set_mode('W')
    send(functions, 'button_west', True)
    assert rig.take_log() == [call('arm.toggle_rigid'), call('head.toggle_lidar_listener')]


def test_unknown_input_is_ignored():
    rig = Rig('W')
    functions = rig.controller()
    functions.dispatch('button_does_not_exist', True)
    assert rig.take_log() == []
    assert rig.head.command_count == 0


def test_every_input_notes_a_command():
    # what keeps the touch panel's screen awake while the robot is in use: bound or not, from any controller
    rig = Rig('W')
    send(rig.controller(), 'button_east', True)  # bound: headlight
    send(rig.controller('quest'), 'button_west', True)  # unbound on the Quest in wheels
    send(rig.controller('robot_buttons'), 'button_robot_blue', True)
    assert rig.head.command_count == 3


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
# new in step 2: behaviour of the bindings with no counterpart in the old code
# ----------------------------------------------------------------------------------------------------------

def test_flick_fires_once_per_crossing_and_rearms_inside_threshold():
    fired = []
    flick = adapters.Flick(pos=lambda: fired.append('pos'), neg=lambda: fired.append('neg'), threshold=0.5)
    for value in (0.3, 0.6, 0.9, 0.4, 0.7, -0.8, -0.9, 0.0):
        flick.handle(value)
    assert fired == ['pos', 'pos', 'neg']


def test_hold_timers_are_per_controller():
    # the old code kept one timer per button name, shared by all controllers
    rig = Rig('IK')
    ps2 = rig.controller('ps2')
    quest = rig.controller('quest')
    loop = rig.loop()

    def feedback():
        loop.update_robot_loop()
        return [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')]

    send(ps2, 'button_east', True)
    rig.clock.advance(1)
    send(quest, 'button_east', True)
    rig.take_log()
    rig.clock.advance(HOLD_TIME - 1)
    assert feedback() == [call('led.set_color', gc.GREEN), call('body.set_beep', gc.SHORT_BEEP)]
    rig.clock.advance(1)
    assert feedback() == [call('led.set_color', gc.GREEN), call('body.set_beep', gc.SHORT_BEEP)]


def test_release_without_press_does_nothing():
    rig = Rig('W')
    functions = rig.controller()
    send(functions, 'button_select', False)
    assert rig.take_log() == []


def test_unbound_override_does_not_fall_through():
    def layout(bindings_):
        return bindings.merge_layouts(
            {bindings.ANY_KEY: {'button_east': adapters.Press(bindings_.robot_head.toggle_headlight)}},
            {(gc.MODE_USER_CONTROLLED, gc.SUB_MODE_WHEELS): {'button_east': None}},
        )

    rig = Rig('W')
    functions = bindings.Bindings(robot_head=rig.head, robot_body=rig.body, arm=rig.arm,
                                  hold_watcher=rig.hold_watcher, cooldowns=rig.cooldowns, layout=layout)
    send(functions, 'button_east', True)
    assert rig.take_log() == []
    rig.set_mode('FK')
    send(functions, 'button_east', True)
    assert rig.take_log() == [call('head.toggle_headlight')]


def test_layout_with_unknown_input_fails():
    rig = Rig()
    try:
        bindings.Bindings(robot_head=rig.head, robot_body=rig.body, arm=rig.arm, hold_watcher=rig.hold_watcher,
                          cooldowns=rig.cooldowns, layout=lambda b: {bindings.ANY_KEY: {'button_typo': adapters.Press(print)}})
    except AssertionError:
        return
    raise AssertionError('a layout naming an unknown input was accepted')


# ----------------------------------------------------------------------------------------------------------
# new in step 4: the Quest layout
# ----------------------------------------------------------------------------------------------------------

def test_quest_in_fk_keeps_only_the_global_bindings():
    # the PS2 pad put the robot in FK: the Quest moves nothing, but push-to-talk, speed and select still work
    rig = Rig('FK')
    quest = rig.controller('quest')
    # (no north: the Quest driver never sends it, the VR app reserves that button)
    for input_name in ('button_east', 'button_west', 'button_l1', 'button_r1', 'button_start'):
        send(quest, input_name, True)
        rig.clock.advance(HOLD_TIME)
        send(quest, input_name, False)
    assert rig.take_log() == []
    send(quest, 'button_south', True)
    send(quest, 'button_r2', True)
    send(quest, 'button_select', True)
    send(quest, 'button_select', False)
    assert [entry[0] for entry in rig.take_log()] == [
        'head.start_voice_session', 'head.increase_speed_coefficient', 'head.next_sub_mode']


def test_quest_select_long_press_still_changes_mode():
    rig = Rig('W')
    quest = rig.controller('quest')
    send(quest, 'button_select', True)
    rig.clock.advance(HOLD_TIME)
    send(quest, 'button_select', False)
    assert rig.take_log() == [call('head.next_mode')]


SUB_MODES = [gc.SUB_MODE_WHEELS, gc.SUB_MODE_ARM_FK, gc.SUB_MODE_ARM_IK]  # robot_head order, arm installed
QUEST_ALLOWED = (gc.SUB_MODE_WHEELS, gc.SUB_MODE_ARM_IK)


def test_next_sub_mode_without_restriction_cycles_all():
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_WHEELS) == gc.SUB_MODE_ARM_FK
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_ARM_FK) == gc.SUB_MODE_ARM_IK
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_ARM_IK) == gc.SUB_MODE_WHEELS


def test_next_sub_mode_skips_the_ones_not_allowed():
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_WHEELS, QUEST_ALLOWED) == gc.SUB_MODE_ARM_IK
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_ARM_IK, QUEST_ALLOWED) == gc.SUB_MODE_WHEELS


def test_next_sub_mode_from_a_sub_mode_not_allowed():
    # the PS2 pad selected FK, the Quest presses select: on to the Quest's next one, IK
    assert mode_cycling.next_allowed(SUB_MODES, gc.SUB_MODE_ARM_FK, QUEST_ALLOWED) == gc.SUB_MODE_ARM_IK


def test_next_sub_mode_without_the_arm_stays_in_wheels():
    assert mode_cycling.next_allowed([gc.SUB_MODE_WHEELS], gc.SUB_MODE_WHEELS, QUEST_ALLOWED) == gc.SUB_MODE_WHEELS


# ----------------------------------------------------------------------------------------------------------
# the robot's own two buttons: layout and driver (gpio/robot_buttons.py)
# ----------------------------------------------------------------------------------------------------------

ROBOT_BUTTON_ACTIONS = {
    # input: (short press, long press)
    'button_robot_blue': ('head.toggle_hotspot', 'head.toggle_ros2_vr_connection'),
    'button_robot_red': ('head.next_mode', 'head.toggle_gui_mode'),
}


def test_robot_buttons_short_and_long_press_in_every_mode():
    for mode in ALL_MODES:
        for input_name, (short_action, long_action) in ROBOT_BUTTON_ACTIONS.items():
            rig = Rig(mode)
            buttons = rig.controller('robot_buttons')
            send(buttons, input_name, True)
            send(buttons, input_name, False)
            assert rig.take_log() == [call('led.set_color', gc.ORANGE), call('led.set_color', gc.POWER_OFF),
                                      call(short_action)], (mode, input_name)
            rig.clock.advance(1)
            send(buttons, input_name, True)
            rig.clock.advance(HOLD_TIME)
            send(buttons, input_name, False)
            assert rig.take_log()[-1] == call(long_action), (mode, input_name)


def test_robot_buttons_long_press_feedback():
    rig = Rig('W')
    buttons = rig.controller('robot_buttons')
    loop = rig.loop()
    send(buttons, 'button_robot_red', True)
    rig.take_log()
    rig.clock.advance(HOLD_TIME)
    loop.update_robot_loop()
    assert [entry for entry in rig.take_log() if entry[0] in ('led.set_color', 'body.set_beep')] == [
        call('led.set_color', gc.GREEN), call('body.set_beep', gc.SHORT_BEEP)]


def test_robot_buttons_do_not_answer_gamepad_inputs():
    rig = Rig('W')
    buttons = rig.controller('robot_buttons')
    for input_name in ('button_select', 'button_south', 'stick_left_x'):
        send(buttons, input_name, True if input_name.startswith('button') else 0.5)
    assert rig.take_log() == []


BUTTON_ACTION_CALLS = {name for actions in ROBOT_BUTTON_ACTIONS.values() for name in actions}


def test_robot_buttons_both_together_do_nothing_of_their_own():
    # both held is the shutdown gesture (timed by the supervisor): here only the LED turns red
    for first, second in (('button_robot_blue', 'button_robot_red'), ('button_robot_red', 'button_robot_blue')):
        rig = Rig('W')
        buttons = rig.controller('robot_buttons')
        loop = rig.loop()
        send(buttons, first, True)
        rig.clock.advance(0.5)
        send(buttons, second, True)
        assert rig.take_log() == [call('led.set_color', gc.ORANGE), call('led.set_color', gc.RED)]
        # held well past the long-press time: no long-press feedback (beep), and no action on release
        rig.clock.advance(HOLD_TIME * 3)
        loop.update_robot_loop()
        send(buttons, first, False)
        send(buttons, second, False)
        log = rig.take_log()
        assert [entry for entry in log if entry[0] in ('body.set_beep', 'led.set_color')] == [
            call('led.set_color', gc.POWER_OFF), call('led.set_color', gc.POWER_OFF)], (first, log)
        assert not [entry for entry in log if entry[0] in BUTTON_ACTION_CALLS], (first, log)


def test_robot_buttons_chord_lasts_until_both_are_released():
    rig = Rig('W')
    buttons = rig.controller('robot_buttons')
    send(buttons, 'button_robot_blue', True)
    send(buttons, 'button_robot_red', True)
    # one released and pressed again while the other is still held: still the chord
    send(buttons, 'button_robot_red', False)
    send(buttons, 'button_robot_red', True)
    send(buttons, 'button_robot_red', False)
    send(buttons, 'button_robot_blue', False)
    assert not [entry for entry in rig.take_log() if entry[0] in BUTTON_ACTION_CALLS]
    # afterwards each button works on its own again
    rig.clock.advance(1)
    send(buttons, 'button_robot_red', True)
    send(buttons, 'button_robot_red', False)
    assert rig.take_log()[-1] == call('head.next_mode')


BLUE_PIN, RED_PIN = 16, 18


def _robot_buttons_driver(rig):
    fake_gpio.levels = {BLUE_PIN: 1, RED_PIN: 1}
    log = []
    driver = robot_buttons.RobotButtons(
        bindings=FakePart(log, 'buttons'),
        buttons={BLUE_PIN: 'button_robot_blue', RED_PIN: 'button_robot_red'},
    )
    return driver, log


def _feed(rig, driver, pin, levels, step=0.02):
    """Set the pin to each level in turn, one poll every `step` seconds."""
    for level in levels:
        fake_gpio.levels[pin] = level
        driver.poll()
        rig.clock.advance(step)


def test_robot_buttons_driver_one_press_is_one_press_and_one_release():
    # the old driver only saw falling edges and took the second press for the release of the first
    rig = Rig()
    driver, log = _robot_buttons_driver(rig)
    _feed(rig, driver, BLUE_PIN, [0] * 10 + [1] * 10)
    assert driver_inputs(log) == [('button_robot_blue', True), ('button_robot_blue', False)]


def test_robot_buttons_driver_ignores_contact_bounce():
    rig = Rig()
    driver, log = _robot_buttons_driver(rig)
    # bouncing on press and on release (changes shorter than the 50 ms debounce), around one steady press
    _feed(rig, driver, RED_PIN, [0, 1, 0, 1] + [0] * 10 + [1, 0, 1, 0] + [1] * 10)
    assert driver_inputs(log) == [('button_robot_red', True), ('button_robot_red', False)]
    # a glitch alone is not a press (well after the release, so the re-press lockout plays no part)
    log[:] = []
    rig.clock.advance(1)
    _feed(rig, driver, RED_PIN, [0, 0, 0, 1] + [1] * 5)
    assert driver_inputs(log) == []


def test_robot_buttons_driver_button_held_at_start_is_not_a_press():
    rig = Rig()
    fake_gpio.levels = {BLUE_PIN: 0, RED_PIN: 1}
    log = []
    driver = robot_buttons.RobotButtons(bindings=FakePart(log, 'buttons'), buttons={BLUE_PIN: 'button_robot_blue'})
    _feed(rig, driver, BLUE_PIN, [0] * 10 + [1] * 10)
    # only the release is reported, and the bindings ignore a release without its press
    assert driver_inputs(log) == [('button_robot_blue', False)]


def test_robot_buttons_driver_ignores_a_touch_right_after_a_release():
    # seen on the robot: a finger still on the contact made an 83 ms "press" 137 ms after the release
    rig = Rig()
    driver, log = _robot_buttons_driver(rig)
    # steps of 20 ms: press 160 ms, release 140 ms, touch 120 ms (long enough to pass the debounce on its own)
    _feed(rig, driver, RED_PIN, [0] * 8 + [1] * 7 + [0] * 6 + [1] * 10)
    assert driver_inputs(log) == [('button_robot_red', True), ('button_robot_red', False)]


def test_robot_buttons_driver_press_held_through_the_lockout_still_counts():
    rig = Rig()
    driver, log = _robot_buttons_driver(rig)
    _feed(rig, driver, RED_PIN, [0] * 8 + [1] * 6 + [0] * 40 + [1] * 10)
    assert driver_inputs(log) == [('button_robot_red', True), ('button_robot_red', False)] * 2


def test_robot_buttons_driver_second_press_after_the_lockout_is_normal():
    rig = Rig()
    driver, log = _robot_buttons_driver(rig)
    _feed(rig, driver, BLUE_PIN, [0] * 8 + [1] * 20 + [0] * 8 + [1] * 10)
    assert driver_inputs(log) == [('button_robot_blue', True), ('button_robot_blue', False)] * 2


def test_robot_buttons_driver_turned_off_ignores_the_pins():
    # enabled: false, for a delicate test: brushing the cables must not count as a press
    rig = Rig()
    fake_gpio.levels = {}  # never set up: reading a pin would raise KeyError
    log = []
    driver = robot_buttons.RobotButtons(bindings=FakePart(log, 'buttons'),
                                        buttons={BLUE_PIN: 'button_robot_blue', RED_PIN: 'button_robot_red'},
                                        enabled=False)
    assert fake_gpio.levels == {}
    driver.poll()
    thread_health = robot_buttons.thread_health
    thread_health.stopped.clear()
    driver.run()  # returns instead of polling forever
    assert thread_health.stopped == ['turned off in robot_buttons.yaml']
    driver.close()
    assert log == []


def test_led_writes_both_pins_under_its_lock():
    # a colour is two pin writes; unlocked, two threads could interleave them (off + orange -> red only)
    led = led_3_pin.Led3Pin(red_power_cable=15, green_power_cable=13)
    locked_during_writes = []
    fake_gpio.on_output = lambda pin, level: locked_during_writes.append(led._lock.locked())
    try:
        for color in (gc.ORANGE, gc.RED, gc.GREEN, gc.POWER_OFF):
            led.set_color(color)
    finally:
        fake_gpio.on_output = None
    assert locked_during_writes and all(locked_during_writes)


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
    driver = ps2_controller.PS2Controller(bindings=FakePart(log, 'ps2'), controller_id=99)  # ENTRY POINT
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
    driver = ps2_controller.PS2Controller(bindings=FakePart(log, 'ps2'), controller_id=99)  # ENTRY POINT

    class BrokenDevice(object):
        def read(self, size):
            raise OSError('unplugged')

    driver._controller = BrokenDevice()
    driver._is_connected = True
    assert driver.event_listener() == gc.STATE_DISCONNECT
    assert log == [call('ps2.disconnected', controller_id=99)]


def _quest_driver():
    log = []
    driver = meta_quest_3_controller.MetaQuest3Controller(bindings=FakePart(log, 'quest'), controller_id=1)  # ENTRY POINT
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
# the control loop drives the arm in its sub-modes only, and never waits for a mode change
# ----------------------------------------------------------------------------------------------------------

def _loop_drives_arm(rig):
    rig.take_log()
    rig.loop().update_robot_loop()
    return 'body.set_arm_angle_list' in [entry[0] for entry in rig.take_log()]


def test_control_loop_drives_the_arm_in_its_sub_modes():
    for mode, expected in (('FK', True), ('IK', True), ('W', False)):
        rig = Rig(mode)
        rig.arm.is_rigid = True
        rig.arm.desired_angle_list = [90] * 6
        rig.arm.run_time = 0
        assert _loop_drives_arm(rig) == expected, mode


def test_control_loop_skips_the_arm_during_a_mode_change():
    rig = Rig('IK')
    rig.arm.is_rigid = True
    rig.arm.desired_angle_list = [90] * 6
    rig.arm.run_time = 0
    # the lock is reentrant, so it has to be held by another thread
    held, done = threading.Event(), threading.Event()

    def mode_change():
        with rig.head.state_lock:
            held.set()
            done.wait(5)

    thread = threading.Thread(target=mode_change)
    thread.start()
    held.wait(5)
    try:
        assert not _loop_drives_arm(rig)
    finally:
        done.set()
        thread.join()
    assert _loop_drives_arm(rig)


# ----------------------------------------------------------------------------------------------------------
# without the arm (main_thread passes arm=None when it is not connected)
# ----------------------------------------------------------------------------------------------------------

def test_wheels_work_without_the_arm():
    for source in ('ps2', 'quest'):
        rig = Rig('W')
        rig.arm = None
        functions = rig.controller(source)
        send(functions, 'stick_left_y', 0.5)
        send(functions, 'button_start', True)
        assert rig.take_log() == [call('head.set_movement', speed_x=0.5)], source


def test_control_loop_works_without_the_arm():
    rig = Rig('W')
    rig.arm = None
    rig.loop().update_robot_loop()
    assert 'body.set_car_motion' in [entry[0] for entry in rig.take_log()]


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
