#!/usr/bin/env python3
# coding=utf-8
"""
Logical controller inputs: the names a device driver reports to Bindings.dispatch.

They follow a standard gamepad layout (the same idea as SDL's GameController mapping), so a driver only has to
say which physical control is which. Value types:
  - axes: float in [-1, 1] (the dpad is an axis too, it only takes -1, 0 or 1);
  - buttons: bool, True on press and False on release.
A driver reports only the inputs its device has; see docs/controller_refactor_plan.md. Besides the gamepad
names there are the robot's own two buttons, which have a layout of their own.
"""

# axes
STICK_LEFT_X = 'stick_left_x'
STICK_LEFT_Y = 'stick_left_y'
STICK_RIGHT_X = 'stick_right_x'
STICK_RIGHT_Y = 'stick_right_y'
DPAD_X = 'dpad_x'
DPAD_Y = 'dpad_y'

# buttons
BUTTON_SOUTH = 'button_south'
BUTTON_EAST = 'button_east'
BUTTON_WEST = 'button_west'
BUTTON_NORTH = 'button_north'
BUTTON_L1 = 'button_l1'
BUTTON_R1 = 'button_r1'
BUTTON_L2 = 'button_l2'
BUTTON_R2 = 'button_r2'
BUTTON_SELECT = 'button_select'
BUTTON_START = 'button_start'
BUTTON_STICK_LEFT = 'button_stick_left'
BUTTON_STICK_RIGHT = 'button_stick_right'

# the two push buttons on the robot's body (gpio/robot_buttons.py), named by the colour of their signal cable
BUTTON_ROBOT_BLUE = 'button_robot_blue'
BUTTON_ROBOT_RED = 'button_robot_red'

ALL_INPUTS = frozenset(value for name, value in dict(globals()).items()
                       if name.startswith(('STICK_', 'DPAD_', 'BUTTON_')))
