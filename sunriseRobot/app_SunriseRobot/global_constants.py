# SMBUS FAN AND INTERNAL LIGHTS
#   bus arg 1
BUS_ARG_1 = 0x0d
#   bus arg 2
BUS_ARG_2_LIGHT_STATE = 0x07
BUS_ARG_2_LIGHT_MODE = 0x04
#   bus arg 3
LIGHT_STOP_CMD = 0
LIGHT_EFFECT_CMD_LIST = [0, 1, 2, 3, 4]

# robot modes. The touch panel acts on some of these names too, so robot_link.panel holds the same values
# (tests/test_mode_names.py checks they agree)
MODE_USER_CONTROLLED = 'user_controlled'
MODE_AUTONOMOUS = 'autonomous'
# MODE_AUTONOMOUS_SOUND = 'autonomous_sound'
# robot sub modes
SUB_MODE_WHEELS = 'wheels'
SUB_MODE_ARM_FK = 'arm_fk'
SUB_MODE_ARM_IK = 'arm_ik'
# the autonomous mode's two, in this order: the vision tracking (vision/vision_agent.py) first, so entering the
# autonomous mode does what it did before the drafting came; then the card drafting (draft_mode.py, the recognition
# runs on the Jetson), motors off
SUB_MODE_VISION = 'vision'
SUB_MODE_DRAFTING = 'drafting'

# beep durations
SHORT_BEEP = 50  # milliseconds
MEDIUM_BEEP = 300  # milliseconds
LONG_BEEP = 1000  # milliseconds

# OS PATHS
MAIN_FOLDER_PATH = '/root/GIT/yahboom_rdk_x3_robot/sunriseRobot/'
APP_FOLDER_PATH = '/root/GIT/yahboom_rdk_x3_robot/sunriseRobot/app_SunriseRobot/'
CONFIG_FOLDER_PATH = APP_FOLDER_PATH + 'configs/'
OUTPUT_FOLDER_PATH = APP_FOLDER_PATH + 'output/'
GENERIC_MODEL_FOLDER_PATH = APP_FOLDER_PATH + 'models/vision_models/'
SCRIPT_FOLDER_PATH = MAIN_FOLDER_PATH + 'script_launchers/'
URDF_FOLDER_PATH = APP_FOLDER_PATH + 'urdf/'

# 40 PIN INTERFACE
# with GPIO mode = BOARD
# commented cables are connected to pins with fixed outputs (like power or ground), so it is not necessary to
# initialize and manage them in the code

# two pin button (blue-black)
BLUE_CABLE_01 = 16  # GPIO CABLE
# BLACK_CABLE = 6 GROUND CABLE !!!IMPORTANT!!!
# two pin button (red-black)
RED_CABLE_02 = 18  # GPIO CABLE
# BLACK_CABLE = 20 GROUND CABLE !!!IMPORTANT!!!

# tri pin led
GREEN_CABLE_01 = 13  # GPIO CABLE
# BLACK_CABLE = 14 GROUND CABLE !!!IMPORTANT!!!
RED_CABLE_01 = 15  # GPIO CABLE

# COB LED strip (external headlight to illuminate the scene for the camera in low light)
# the strip is a passive 5V load switched by a MOSFET module whose trigger is driven by this GPIO pin
# (BOARD numbering). The drive mode is set in configs/headlight.yaml: the default 'onoff' (and 'software'
# PWM) work on any output pin; only 'hardware' PWM requires a PWM-capable pin (the RDK X3 exposes hardware
# PWM on pins 32 and 33). 33 is kept as the default because it is valid for every mode.
HEADLIGHT_PIN = 33  # GPIO pin (BOARD numbering); PWM-capable (32/33) so 'hardware' mode also works

# led colors
POWER_OFF = 'off'
RED = 'red'
ORANGE = 'orange'
GREEN = 'green'

# Battery voltage
MAX_VOLTAGE = 8.4  # 100% battery
MIN_VOLTAGE = 6.6  # 0% battery

# Controller states
STATE_OK = 0
STATE_NO_OPEN = 1
STATE_DISCONNECT = 2
STATE_KEY_BREAK = 3

# COMPUTER VISION MODEL
YOLO_CLASS_DICT = {
    0: 'person',
    1: 'bicycle',
    2: 'car',
    3: 'motorcycle',
    4: 'airplane',
    5: 'bus',
    6: 'train',
    7: 'truck',
    8: 'boat',
    9: 'traffic light',
    10: 'fire hydrant',
    11: 'stop sign',
    12: 'parking meter',
    13: 'bench',
    14: 'bird',
    15: 'cat',
    16: 'dog',
    17: 'horse',
    18: 'sheep',
    19: 'cow',
    20: 'elephant',
    21: 'bear',
    22: 'zebra',
    23: 'giraffe',
    24: 'backpack',
    25: 'umbrella',
    26: 'handbag',
    27: 'tie',
    28: 'suitcase',
    29: 'frisbee',
    30: 'skis',
    31: 'snowboard',
    32: 'sports ball',
    33: 'kite',
    34: 'baseball bat',
    35: 'baseball glove',
    36: 'skateboard',
    37: 'surfboard',
    38: 'tennis racket',
    39: 'bottle',
    40: 'wine glass',
    41: 'cup',
    42: 'fork',
    43: 'knife',
    44: 'spoon',
    45: 'bowl',
    46: 'banana',
    47: 'apple',
    48: 'sandwich',
    49: 'orange',
    50: 'broccoli',
    51: 'carrot',
    52: 'hot dog',
    53: 'pizza',
    54: 'donut',
    55: 'cake',
    56: 'chair',
    57: 'couch',
    58: 'potted plant',
    59: 'bed',
    60: 'dining table',
    61: 'toilet',
    62: 'tv',
    63: 'laptop',
    64: 'mouse',
    65: 'remote',
    66: 'keyboard',
    67: 'cell phone',
    68: 'microwave',
    69: 'oven',
    70: 'toaster',
    71: 'sink',
    72: 'refrigerator',
    73: 'book',
    74: 'clock',
    75: 'vase',
    76: 'scissors',
    77: 'teddy bear',
    78: 'hair drier',
    79: 'toothbrush'
}
