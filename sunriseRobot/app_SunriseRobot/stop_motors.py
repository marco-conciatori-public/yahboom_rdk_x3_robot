#!/usr/bin/env python3
# coding=utf-8
"""
Stop the wheels from outside the main app: send a zero-speed command to the motor board.

The motor board has no timeout: it keeps driving at the last speed it was given for as long as it has power,
also after the app that gave it has died (measured 2026-12-07: still turning seconds after a SIGKILL). The app
stops the wheels itself on a clean stop (app_shutdown.py), but not when it crashes or is killed. So systemd runs
this after the robot_control process has ended for any reason (ExecStopPost= in systemd/robot_control.service):
clean stop, crash, SIGKILL, out-of-memory kill. It then also runs before every automatic restart.

It only opens the serial port and writes; it does not create a RobotBody (whose constructor would switch the arm
torque on). Port and baud rate come from configs/main_thread.yaml, like the app's. It can also be run by hand,
with the app stopped: python3 stop_motors.py
"""
import sys
import time
from pathlib import Path

# importable from any working directory (systemd, IDE, terminal)
APP_FOLDER = Path(__file__).resolve().parent
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import serial  # noqa: E402

import args  # noqa: E402
import global_constants as gc  # noqa: E402
from robot_body import motion_frame  # noqa: E402

# a few copies, in case one frame is lost: each is harmless, a stop is a stop
REPEATS = 3
REPEAT_DELAY = 0.05  # seconds


def main() -> int:
    parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'main_thread.yaml')
    frame = bytearray(motion_frame(v_x=0, v_y=0, v_z=0))
    try:
        with serial.Serial(parameters['com'], parameters['baud_rate'], write_timeout=1) as port:
            for _ in range(REPEATS):
                port.write(frame)
                port.flush()
                time.sleep(REPEAT_DELAY)
    except (serial.SerialException, OSError) as e:
        # e.g. the board's USB cable is out: nothing to stop
        print(f'stop_motors: could not send the stop command: {e}')
        return 1
    print(f'stop_motors: stop command sent to the motor board ({parameters["com"]})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
