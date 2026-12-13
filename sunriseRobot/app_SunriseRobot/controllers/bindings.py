#!/usr/bin/env python3
# coding=utf-8
"""
What each controller input does in each mode.

A device driver reports logical inputs (controllers/inputs.py) to Bindings.dispatch. Bindings looks the input
up in the controller's layout for the current mode and sub-mode, and hands the value to the adapter found there
(controllers/adapters.py), which calls the robot actions (RobotHead / Arm methods).

A layout is a function that builds, for one controller, a dict
    {(mode, sub_mode): {input: adapter or None}}
Lookup order: (mode, sub_mode), then (mode, ANY), then (ANY, ANY); the first table that names the input wins,
and None there means "unbound", without falling through. Every call of a layout function builds new adapters,
so each controller has its own gesture state.

Design decisions (from the controller refactor, done 2026-12-06):
- Arm memory is per controller: each controller can have a different number of memory buttons, so one
  ArmMemory per layout.
- No FK sub-mode on the Quest (too few inputs for six servos): select cycles wheels -> IK only. If the PS2 pad
  puts the robot in FK, the Quest keeps only its global bindings until the sub-mode changes.
- Quest in autonomous vision: right stick X flick = next/previous target, Y flick = next/previous vision model.
- The light effect is PS2-only (no free button on the Quest; the VR app reserves Y).
- The two body buttons are one more controller (gpio/robot_buttons.py, robot_buttons_layout).
- Touch panel commands do not go through the bindings: the panel is a command interface, not an input device
  (named actions, no gestures, an ok / error result per command), so ethernet_connection/panel_server.py maps
  its commands straight to the actions.
"""
import warnings
from functools import partial

import args
import global_constants as gc
from controllers import inputs
from controllers.arm_memory import ArmMemory
from controllers.adapters import Axis, ButtonAxis, Press, Hold, Cooldown, Flick, TapOrHold, Chord

ANY = '*'
ANY_KEY = (ANY, ANY)  # bindings active in every mode and sub-mode
USER = gc.MODE_USER_CONTROLLED
# the vision tracking only: in the drafting, the autonomous mode's other sub-mode, the arrows do nothing
AUTONOMOUS_VISION = (gc.MODE_AUTONOMOUS, gc.SUB_MODE_VISION)
WHEELS = gc.SUB_MODE_WHEELS
ARM_FK = gc.SUB_MODE_ARM_FK
ARM_IK = gc.SUB_MODE_ARM_IK


def _voice(bindings, source: str) -> Hold:
    # push-to-talk: the RDK X3 routes the mic of `source` ('robot' = ReSpeaker, 'app' = phone / headset mic on
    # /audio_from_vr) to the Jetson while the button is held (see robot_head.start/stop_voice_session)
    return Hold(
        start=partial(bindings.robot_head.start_voice_session, source),
        stop=partial(bindings.robot_head.stop_voice_session, source),
    )


def _cooldown(bindings, adapter, name: str) -> Cooldown:
    # `name` is the action: every controller binding it shares one cooldown (bindings.cooldowns)
    return Cooldown(adapter, seconds=bindings.button_cooldown, name=name, cooldowns=bindings.cooldowns,
                    verbose=bindings.verbose)


def gamepad_layout(bindings) -> dict:
    """The full gamepad layout (PS2 pad); other controllers start from it and override what differs."""
    head = bindings.robot_head

    layout = {
        ANY_KEY: {
            inputs.BUTTON_SOUTH: _voice(bindings, 'robot'),
            inputs.BUTTON_NORTH: Press(bindings.internal_light.next_light_effect),
            inputs.BUTTON_L2: Press(head.decrease_speed_coefficient),
            inputs.BUTTON_R2: Press(head.increase_speed_coefficient),
            # short press: next sub-mode, long press: next mode
            inputs.BUTTON_SELECT: TapOrHold(tap=head.next_sub_mode, hold=head.next_mode, hold_time=bindings.hold_time),
        },
        (USER, WHEELS): {
            inputs.STICK_LEFT_X: Axis(lambda value: head.set_movement(speed_y=value)),
            inputs.STICK_LEFT_Y: Axis(lambda value: head.set_movement(speed_x=value)),
            inputs.STICK_RIGHT_X: Axis(lambda value: head.set_movement(speed_z=value)),
            inputs.DPAD_X: Axis(lambda value: head.set_movement(speed_y=value)),
            inputs.DPAD_Y: Axis(lambda value: head.set_movement(speed_x=value)),
            inputs.BUTTON_EAST: Press(head.toggle_headlight),
            inputs.BUTTON_WEST: _cooldown(bindings, Press(head.toggle_lidar_listener), name='lidar toggle'),
            inputs.BUTTON_L1: Press(head.toggle_hotspot),
            inputs.BUTTON_R1: Press(head.toggle_ros2_vr_connection),
        },
        AUTONOMOUS_VISION: {
            inputs.DPAD_X: Flick(pos=head.next_target, neg=head.previous_target,
                                 threshold=bindings.flick_threshold),
            inputs.DPAD_Y: Flick(pos=head.next_vision_model, neg=head.previous_vision_model,
                                 threshold=bindings.flick_threshold),
        },
    }
    # without the arm its sub-modes do not exist
    if bindings.arm is not None:
        layout.update(_arm_layout(bindings))
    return layout


def _arm_layout(bindings) -> dict:
    """The arm sub-modes of the gamepad layout."""
    arm = bindings.arm
    led = bindings.led_3_pin

    # memory slots: a short press moves the arm to the stored position, a long press stores the current one
    memory = ArmMemory(arm, seed_positions={
        'slot_1': arm.FOLDED_POSITION,
        'slot_2': arm.FORWARD_POSITION,
        'slot_3': arm.VERTICAL_POSITION,
    })

    def memory_slot(slot: str) -> TapOrHold:
        return TapOrHold(
            tap=partial(memory.recall, slot),
            hold=partial(memory.store, slot),
            hold_time=bindings.hold_time,
            on_press=partial(led.set_color, gc.ORANGE),
            on_release=partial(led.set_color, gc.POWER_OFF),
            hold_watcher=bindings.hold_watcher,
            on_hold_reached=bindings.long_press_feedback,
        )

    def gripper(speed) -> None:
        # servo 6: negative opens, positive closes
        arm.update_speed_fk(servo_id=5, value=speed)

    # shared by FK and IK as the same adapter objects, so a press that starts in one arm sub-mode and ends in
    # the other is still one press
    arm_common = {
        inputs.STICK_RIGHT_X: Axis(lambda value: arm.update_speed_fk(servo_id=4, value=value)),  # rotate gripper
        inputs.BUTTON_EAST: memory_slot('slot_1'),
        inputs.BUTTON_WEST: memory_slot('slot_2'),
        inputs.BUTTON_NORTH: memory_slot('slot_3'),
        inputs.BUTTON_L1: ButtonAxis(gripper, sign=-1),
        inputs.BUTTON_R1: ButtonAxis(gripper, sign=1),
        inputs.BUTTON_START: _cooldown(bindings, Press(arm.toggle_rigid), name='arm rigid toggle'),
    }

    return {
        (USER, ARM_FK): dict(arm_common, **{
            inputs.STICK_LEFT_X: Axis(lambda value: arm.update_speed_fk(servo_id=0, value=-value)),  # base
            inputs.STICK_LEFT_Y: Axis(lambda value: arm.update_speed_fk(servo_id=1, value=-value)),  # servo 2
            inputs.DPAD_Y: Axis(lambda value: arm.update_speed_fk(servo_id=2, value=-value)),  # servo 3
            inputs.DPAD_X: Axis(lambda value: arm.update_speed_fk(servo_id=3, value=value)),  # servo 4
        }),
        (USER, ARM_IK): dict(arm_common, **{
            inputs.STICK_LEFT_X: Axis(lambda value: arm.update_speed_ik(value_x=value)),  # gripper left / right
            inputs.STICK_LEFT_Y: Axis(lambda value: arm.update_speed_ik(value_y=value)),  # forward / backward
            # up / down, inverted: pushing the stick up moves the gripper down, which feels more natural
            inputs.STICK_RIGHT_Y: Axis(lambda value: arm.update_speed_ik(value_z=-value)),
        }),
    }


# The Quest has too few inputs to drive the arm servo by servo, so it never selects FK (plan, Decisions). The
# autonomous mode's two it does select: they need no input at all.
QUEST_SUB_MODES = (WHEELS, ARM_IK, gc.SUB_MODE_VISION, gc.SUB_MODE_DRAFTING)


def quest_layout(bindings) -> dict:
    """VR / mobile app controller (the /vr_controller topic): the gamepad layout with a few differences."""
    head = bindings.robot_head
    layout = merge_layouts(gamepad_layout(bindings), {
        ANY_KEY: {
            # push-to-talk records the app's mic, not the robot's
            inputs.BUTTON_SOUTH: _voice(bindings, 'app'),
            # select skips the sub-modes the Quest does not use; a long press still changes mode
            inputs.BUTTON_SELECT: TapOrHold(tap=partial(head.next_sub_mode, allowed=QUEST_SUB_MODES),
                                            hold=head.next_mode, hold_time=bindings.hold_time),
        },
        (USER, WHEELS): {
            # PS2 only: the hotspot and ROS2 toggles would cut the app's own connection to the robot
            inputs.BUTTON_WEST: None,  # lidar toggle
            inputs.BUTTON_L1: None,  # hotspot
            inputs.BUTTON_R1: None,  # ROS2
        },
        AUTONOMOUS_VISION: {
            # no dpad on the Quest: flicks of the right stick (unused in this mode) do what the PS2 arrows do
            inputs.STICK_RIGHT_X: Flick(pos=head.next_target, neg=head.previous_target,
                                        threshold=bindings.flick_threshold),
            inputs.STICK_RIGHT_Y: Flick(pos=head.next_vision_model, neg=head.previous_vision_model,
                                        threshold=bindings.flick_threshold),
        },
    })
    # in FK (selected by the PS2 pad) the Quest keeps only its global bindings: select, speed, push-to-talk
    layout.pop((USER, ARM_FK), None)
    return layout


def robot_buttons_layout(bindings) -> dict:
    """The two push buttons on the robot's body (gpio/robot_buttons.py). A layout of their own: they have nothing in
    common with a gamepad. Same in every mode; a long press gets the LED + beep feedback once it is long enough.
    Both held together is the shutdown gesture, handled by the supervisor (it powers the robot off after a few
    seconds, even with the main app down): here it only turns the LED red, and neither button does its own action."""
    head = bindings.robot_head
    led = bindings.led_3_pin
    both = Chord(on_chord=partial(led.set_color, gc.RED))

    def button(tap, hold):
        return both.member(TapOrHold(
            tap=tap,
            hold=hold,
            hold_time=bindings.hold_time,
            on_press=partial(led.set_color, gc.ORANGE),
            on_release=partial(led.set_color, gc.POWER_OFF),
            hold_watcher=bindings.hold_watcher,
            on_hold_reached=bindings.long_press_feedback,
        ))

    return {
        ANY_KEY: {
            inputs.BUTTON_ROBOT_BLUE: button(tap=head.toggle_hotspot, hold=head.toggle_ros2_vr_connection),
            inputs.BUTTON_ROBOT_RED: button(tap=head.next_mode, hold=head.toggle_gui_mode),
        },
    }


def merge_layouts(base: dict, overrides: dict) -> dict:
    merged = {key: dict(table) for key, table in base.items()}
    for key, table in overrides.items():
        merged.setdefault(key, {}).update(table)
    return merged


class Bindings(object):
    """The inputs of one controller, bound to robot actions through its layout."""

    def __init__(self, robot_head, robot_body, arm, hold_watcher, cooldowns, layout=gamepad_layout, **kwargs):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'controller_bindings.yaml', **kwargs)
        self.verbose = parameters['verbose']
        self.button_cooldown = parameters['button_cooldown']
        self.flick_threshold = parameters['flick_threshold']

        self.robot_head = robot_head
        self.robot_body = robot_body
        self.arm = arm
        self.internal_light = robot_head.internal_light
        self.led_3_pin = robot_head.led_3_pin
        self.hold_watcher = hold_watcher
        # one SharedCooldowns for all the controllers, so they cannot toggle the same action back to back
        self.cooldowns = cooldowns
        # shared with the GPIO buttons, so it stays in robot_head.yaml
        self.hold_time = robot_head.button_press_required_time

        self.layout = layout(self)
        for key, table in self.layout.items():
            for input_name in table:
                assert input_name in inputs.ALL_INPUTS, f'Unknown input "{input_name}" in layout for {key}'

    def lookup(self, input_name: str):
        mode = self.robot_head.robot_mode
        sub_mode = self.robot_head.robot_sub_mode
        for key in ((mode, sub_mode), (mode, ANY), ANY_KEY):
            table = self.layout.get(key)
            if table is not None and input_name in table:
                return table[input_name]
        return None

    def dispatch(self, input_name: str, value) -> None:
        # the single entry point of the device drivers
        if input_name not in inputs.ALL_INPUTS:
            self.unknown_input(name=input_name, value=value)
            return
        # every input counts as using the robot, bound or not: it keeps the touch panel's screen awake
        self.robot_head.note_command()
        adapter = self.lookup(input_name)
        if adapter is not None:
            adapter.handle(value)

    def long_press_feedback(self) -> None:
        # a held button has reached its long-press time: releasing it now triggers the long-press action
        self.led_3_pin.set_color(gc.GREEN)
        self.robot_body.set_beep(gc.SHORT_BEEP)

    def unknown_input(self, name: str, value) -> None:
        if self.verbose >= 1:
            warnings.warn(f'Unknown controller input received (name: {name}, value: {value})')

    def connected(self, controller_id: int) -> None:
        # the bookkeeping itself lives in RobotHead so the id list and the counter are updated as one atomic
        # step: this runs on the PS2 thread and on the VR controller thread, which can connect at the same time
        if self.robot_head.register_controller(controller_id=controller_id):
            if self.verbose >= 2:
                print(f'Controller {controller_id} connected')
        else:
            if self.verbose >= 1:
                print(f'Controller with id {controller_id} tried to connect, but this id is already connected')

    def disconnected(self, controller_id: int) -> None:
        if self.robot_head.unregister_controller(controller_id=controller_id):
            if self.verbose >= 2:
                print(f'Controller {controller_id} disconnected')
        else:
            if self.verbose >= 1:
                print(f'Controller with id {controller_id} tried to disconnect, but this id is not connected')
