#!/usr/bin/env python3
# coding=utf-8
import os
import struct

import utils
import global_constants as gc
from controllers import inputs

# Raw joystick events (/dev/input/jsN) are identified by type << 8 | number: type 0x01 = button, 0x02 = axis.
BUTTON_EVENTS = {
    0x0100: inputs.BUTTON_SOUTH,  # A
    0x0101: inputs.BUTTON_EAST,  # B
    0x0103: inputs.BUTTON_WEST,  # X
    0x0104: inputs.BUTTON_NORTH,  # Y
    0x0106: inputs.BUTTON_L1,
    0x0107: inputs.BUTTON_R1,
    0x0108: inputs.BUTTON_L2,
    0x0109: inputs.BUTTON_R2,
    0x010A: inputs.BUTTON_SELECT,
    0x010B: inputs.BUTTON_START,
    0x010D: inputs.BUTTON_STICK_LEFT,
    0x010E: inputs.BUTTON_STICK_RIGHT,
}
AXIS_EVENTS = {
    0x0200: inputs.STICK_LEFT_X,
    0x0201: inputs.STICK_LEFT_Y,
    0x0202: inputs.STICK_RIGHT_X,
    0x0203: inputs.STICK_RIGHT_Y,
    0x0206: inputs.DPAD_X,
    0x0207: inputs.DPAD_Y,
}
# L2 and R2 send an axis event (sometimes more than one) besides the button event: a bug of the controller.
# They are dropped on purpose; they must not count as unknown events.
IGNORED_EVENTS = {
    0x0204,  # R2 axis
    0x0205,  # L2 axis
}


class PS2Controller(object):
    def __init__(self, controller_functions, controller_id: int = 0, verbose: int = 0):
        self.verbose = verbose

        # controller state
        self.controller_id = int(controller_id)
        self._is_connected = False
        self._ignore_count = 24
        self.MAX_INPUT_VALUE = 32767

        self.controller_functions = controller_functions

        if self.verbose >= 3:
            print('Available controllers:')
            # Shows the list of controllers, for example: /dev/input/js0
            for fn in os.listdir('/dev/input'):
                if fn.startswith('js'):
                    print('\t/dev/input/%s' % fn)

        # Open the controller device
        try:
            controller_path = '/dev/input/js' + str(self.controller_id)
            self._controller = open(controller_path, 'rb')
            self._is_connected = True
            if self.verbose >= 1:
                print(f'Controller {self.controller_id} opened successfully')
            self.controller_functions.connected(controller_id=self.controller_id)
        except:
            self._is_connected = False
            if self.verbose >= 1:
                print(f'Failed to open controller {self.controller_id}')

    def __del__(self):
        if self._is_connected:
            self._controller.close()
            self._is_connected = False
            self.controller_functions.disconnected(controller_id=self.controller_id)
        if self.verbose >= 1:
            print(f'Controller {self.controller_id} closed successfully')

    def _report(self, input_name: str, value) -> None:
        if self.verbose >= 3:
            if isinstance(value, float):
                print(f'{input_name}: {value:.2f}')
            else:
                print(f'{input_name}: {value}')
        self.controller_functions.dispatch(input_name, value)

    # Handles events for controller
    def event_listener(self):
        if not self._is_connected:
            if self.verbose >= 2:
                print('Failed to open controller')
            return gc.STATE_NO_OPEN
        try:
            raw_output = self._controller.read(8)
            if raw_output:
                _time, value, _type, number = struct.unpack('IhBB', raw_output)
                func = _type << 8 | number
                if func in BUTTON_EVENTS:
                    self._report(BUTTON_EVENTS[func], bool(value))
                elif func in AXIS_EVENTS:
                    # scale to [-1, 1] and invert, so that up / left are positive
                    self._report(AXIS_EVENTS[func], -value / self.MAX_INPUT_VALUE)
                elif func not in IGNORED_EVENTS:
                    # includes the initial-state events (type | 0x80) sent when the device is opened
                    if self._ignore_count > 0:
                        self._ignore_count = self._ignore_count - 1
                    if self.verbose >= 2 and self._ignore_count == 0:
                        print(f'The received controller input {func} is not a known event')
            return gc.STATE_OK
        except KeyboardInterrupt as ki:
            self._is_connected = False
            print('Keyboard interrupt')
            print(ki)
            self.controller_functions.disconnected(controller_id=self.controller_id)
            return gc.STATE_KEY_BREAK
        except Exception as e:
            self._is_connected = False
            utils.print_exception(exception=e, message='Controller disconnected due to error')
            self.controller_functions.disconnected(controller_id=self.controller_id)
            return gc.STATE_DISCONNECT

    # reconnect controller
    def reconnect(self):
        try:
            controller_path = '/dev/input/js' + str(self.controller_id)
            self._controller = open(controller_path, 'rb')
            self._is_connected = True
            self._ignore_count = 24
            print(f'Controller with id {self.controller_id} opened successfully')
            self.controller_functions.connected(controller_id=self.controller_id)
            return True
        except:
            self._is_connected = False
            if self.verbose >= 2:
                print(f'Failed to open controller with id {self.controller_id}')
            return False
