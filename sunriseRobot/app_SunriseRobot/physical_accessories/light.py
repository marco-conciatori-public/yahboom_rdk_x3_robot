import time

import smbus

import utils
import global_constants as gc


class Light:
    # A write on the I2C bus can fail now and then (OSError, "Input/output error"). The lights are not worth stopping
    # the robot for, so a failed write is repeated and, if it keeps failing, only reported.
    WRITE_ATTEMPTS = 3
    RETRY_DELAY = 0.02  # seconds

    def __init__(self, verbose: int = 0):
        self.current_state = gc.LIGHT_STOP_CMD
        self.bus = smbus.SMBus(0)
        self.verbose = verbose
        self.stop()

    def _write(self, register: int, value: int) -> bool:
        for attempt in range(1, self.WRITE_ATTEMPTS + 1):
            try:
                self.bus.write_byte_data(gc.BUS_ARG_1, register, value)
                return True
            except OSError as e:
                if attempt == self.WRITE_ATTEMPTS:
                    utils.print_exception(
                        exception=e,
                        message=f'Internal lights error, command skipped after {attempt} attempts',
                    )
                else:
                    time.sleep(self.RETRY_DELAY)
        return False

    def stop(self):
        if self.verbose >= 2:
            print('Turning off lights...', end='')
        if not self._write(gc.BUS_ARG_2_LIGHT_STATE, gc.LIGHT_STOP_CMD):
            return
        self.current_state = gc.LIGHT_STOP_CMD
        time.sleep(.05)
        if self.verbose >= 2:
            print('Done.')

    def set_state(self, state: int):
        if state == gc.LIGHT_STOP_CMD:
            self.stop()
        else:
            if self.verbose >= 3:
                print(f'Setting light effect {state}...', end='')
            if not self._write(gc.BUS_ARG_2_LIGHT_MODE, state):
                return
            self.current_state = state
            time.sleep(.05)
            if self.verbose >= 3:
                print('Done.')

    def next_light_effect(self):
        self.set_state(gc.LIGHT_EFFECT_CMD_LIST[
            (gc.LIGHT_EFFECT_CMD_LIST.index(self.current_state) + 1) % len(gc.LIGHT_EFFECT_CMD_LIST)
        ])

    def __del__(self):
        self.stop()
