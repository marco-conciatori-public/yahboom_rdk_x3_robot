#!/usr/bin/env python3
# coding=utf-8

import args
import utils
import global_constants as gc
from controllers import inputs
from ros2.vr_controller_listener import ThreadedVrControllerListener

# Layout of the sensor_msgs/Joy message the VR and mobile apps publish:
#   axes: 0/1 left stick, 2 left index trigger, 3 left grip, 4/5 right stick, 6 right index trigger, 7 right grip
#   buttons: 0 A, 1 B, 2 X, 3 Y, 4 left stick click, 5 right stick click, 6 menu
# Y (3) and menu (6) are used by the VR app itself, so they are not reported.
# The dicts keep the order in which the inputs of one message are reported: buttons, triggers, sticks.
BUTTONS = {
    0: inputs.BUTTON_SOUTH,  # A
    1: inputs.BUTTON_EAST,  # B
    2: inputs.BUTTON_WEST,  # X
    4: inputs.BUTTON_SELECT,  # left stick click
    5: inputs.BUTTON_START,  # right stick click
}
# Quest triggers are analog: above trigger_threshold they act as the L1 / R1 / L2 / R2 buttons
TRIGGERS_AS_BUTTONS = {
    3: inputs.BUTTON_L2,  # left grip
    7: inputs.BUTTON_R2,  # right grip
    2: inputs.BUTTON_L1,  # left index trigger
    6: inputs.BUTTON_R1,  # right index trigger
}
# already thresholded on the VR side, passed through as they are
STICKS = {
    0: inputs.STICK_LEFT_X,
    1: inputs.STICK_LEFT_Y,
    4: inputs.STICK_RIGHT_X,
    5: inputs.STICK_RIGHT_Y,
}


class MetaQuest3Controller(object):
    def __init__(self, controller_functions, controller_id: int = 1, verbose: int = 0):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'meta_quest_3_controller.yaml', verbose=verbose)
        self.verbose = parameters['verbose']
        self.topic_name = parameters['topic_name']
        if self.verbose >= 1:
            print(f'VR Controller topic name: {self.topic_name}')
        self.controller_id = int(controller_id)
        self.controller_functions = controller_functions
        self._is_connected = False

        try:
            # Start the ROS2 listener in the background
            self.controller_listener = ThreadedVrControllerListener(topic_name=self.topic_name, verbose=self.verbose)
            self._is_connected = True
            self.controller_functions.connected(controller_id=self.controller_id)
        except Exception as e:
            self._is_connected = False
            # print(f'Failed to initialize VR Controller {self.controller_id}:\n\t{e}')

        # Thresholds to prevent joystick drift spam and convert analog triggers to buttons
        self.axis_deadzone = float(parameters['axis_deadzone'])
        self.trigger_threshold = float(parameters['trigger_threshold'])

        # State tracking to only send commands on state CHANGE (simulating events), by message index
        self._prev_buttons = {index: False for index in BUTTONS}
        self._prev_triggers_as_buttons = {index: False for index in TRIGGERS_AS_BUTTONS}
        self._prev_sticks = {index: 0.0 for index in STICKS}

    def __del__(self):
        self._is_connected = False
        self.controller_listener.delete_listener()
        self.controller_functions.disconnected(controller_id=self.controller_id)
        if self.verbose >= 1:
            print(f'VR Controller {self.controller_id} closed')

    def _check_axis_change(self, current_val, prev_val):
        return abs(current_val - prev_val) > self.axis_deadzone

    def event_listener(self):
        """
        Call this continuously in your main robot loop instead of the PS2 event_listener.
        It processes the latest Joy message and fires functions only if inputs changed.
        """
        if not self._is_connected:
            return gc.STATE_DISCONNECT

        axes, buttons = self.controller_listener.get_axes_and_buttons()

        if axes is None or buttons is None:
            # No data received yet, or connection lost
            return gc.STATE_OK

        try:
            for index, input_name in BUTTONS.items():
                pressed = bool(buttons[index])
                if pressed != self._prev_buttons[index]:
                    self.controller_functions.dispatch(input_name, pressed)
                    self._prev_buttons[index] = pressed

            for index, input_name in TRIGGERS_AS_BUTTONS.items():
                pressed = axes[index] > self.trigger_threshold
                if pressed != self._prev_triggers_as_buttons[index]:
                    self.controller_functions.dispatch(input_name, pressed)
                    self._prev_triggers_as_buttons[index] = pressed

            for index, input_name in STICKS.items():
                if self._check_axis_change(axes[index], self._prev_sticks[index]):
                    self.controller_functions.dispatch(input_name, axes[index])
                    self._prev_sticks[index] = axes[index]

            return gc.STATE_OK

        except Exception as e:
            utils.print_exception(exception=e, message='VR Controller processing error')
            return gc.STATE_DISCONNECT
