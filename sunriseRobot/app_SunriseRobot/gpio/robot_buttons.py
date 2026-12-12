#!/usr/bin/env python3
# coding=utf-8
"""
Device driver for the two push buttons on the robot's body (2-pin buttons wired to the 40-pin expansion board).

Like the PS2 and Quest drivers, it only reports logical inputs (controllers/inputs.py) to a Bindings, as True on
press and False on release; what a button does, short and long press included, is in
controllers/bindings.robot_buttons_layout.

It polls the pins instead of waiting for edges. The old driver (gpio/button_2_pin.py) waited only for falling
edges and took every second press for the release of the first, so a button fired on every other press, with a
"long" press measured between two presses; contact bounce (several edges per press) then flipped its state at
random, which looked like the robot changing mode by itself. Here a change counts only once the level has been
stable for debounce_time (and a new press must not follow a release too closely, see DebouncedButton), and
polling keeps the thread visibly alive for thread_health.

The pins read 1 when released (pulled up on the board: Hobot.GPIO ignores pull_up_down for inputs) and 0 while
the button connects them to ground.

The supervisor reads the same two pins on its own, for the shutdown gesture (both held together, see
supervisor/supervisor.py), so this driver must never unexport them while the app runs.
"""
import time
import warnings

import Hobot.GPIO as GPIO

import args
import thread_health
import global_constants as gc


class DebouncedButton(object):
    """Turns raw pin samples into press / release events.

    - A change counts only once the new level has lasted debounce_time (contact bounce lasts a few ms).
    - A press starting less than repress_lockout after a release is ignored while that time runs: a finger still
      touching the contact right after a press made a second, 83 ms "press" 137 ms after the release (seen on the
      robot, 2026-12-07), as long as a real quick tap, so only its timing tells it apart. A press still held when
      the lockout ends is reported then.
    """

    def __init__(self, debounce_time: float, repress_lockout: float = 0.0, pressed: bool = False):
        self.debounce_time = debounce_time
        self.repress_lockout = repress_lockout
        self.pressed = pressed  # the reported state
        self._candidate = None  # a different level seen, not yet stable
        self._candidate_since = None
        self._released_at = None

    def update(self, raw_pressed: bool, now: float):
        """Feed one sample; returns the new state (True / False) when it changes, None otherwise."""
        if raw_pressed == self.pressed:
            self._candidate = None
            return None
        if raw_pressed and self._released_at is not None and now - self._released_at < self.repress_lockout:
            self._candidate = None
            return None
        if raw_pressed != self._candidate:
            self._candidate = raw_pressed
            self._candidate_since = now
            return None
        if now - self._candidate_since >= self.debounce_time:
            self.pressed = raw_pressed
            self._candidate = None
            if not raw_pressed:
                self._released_at = now
            return raw_pressed
        return None


class RobotButtons(object):
    def __init__(self, bindings, buttons: dict, **kwargs):
        """buttons: {GPIO pin (BOARD numbering): logical input name}."""
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'robot_buttons.yaml', **kwargs)
        self.verbose = parameters['verbose']
        self.poll_interval = parameters['poll_interval']
        self.debounce_time = parameters['debounce_time']
        self.repress_lockout = parameters['repress_lockout']
        self.enabled = parameters['enabled']
        self.bindings = bindings
        # turned off: the pins are never set up nor read, so nothing they pick up can count as a press
        self.buttons = dict(buttons) if self.enabled else {}

        mode = GPIO.getmode()
        if mode is None:
            GPIO.setmode(GPIO.BOARD)
        elif mode != GPIO.BOARD:
            warnings.warn(f'GPIO was in mode {mode}, setting it to BOARD.')
            GPIO.setmode(GPIO.BOARD)
        self._debounced = {}
        for pin in self.buttons:
            # the supervisor reads the same pins (shutdown gesture) and may have exported them first: harmless,
            # so not worth Hobot.GPIO's "has been exported before" warning at every start
            with warnings.catch_warnings():
                warnings.filterwarnings('ignore', message='This channel.*has been exported before')
                GPIO.setup(pin, GPIO.IN)
            # start from the current level: a button held while the app starts is not a press
            self._debounced[pin] = DebouncedButton(self.debounce_time, repress_lockout=self.repress_lockout,
                                                   pressed=self._is_pressed(pin))

    @staticmethod
    def _is_pressed(pin: int) -> bool:
        return GPIO.input(pin) == GPIO.LOW

    def poll(self) -> None:
        now = time.monotonic()
        for pin, input_name in self.buttons.items():
            change = self._debounced[pin].update(self._is_pressed(pin), now)
            if change is not None:
                if self.verbose >= 2:
                    print(f'Robot button {input_name} {"pressed" if change else "released"}')
                self.bindings.dispatch(input_name, change)

    def run(self) -> None:
        if not self.enabled:
            if self.verbose >= 1:
                print('Robot buttons turned off (enabled: false in robot_buttons.yaml)')
            # shows as 'stopped' on the panel's Threads page, not as a dead thread
            thread_health.mark_stopped(reason='turned off in robot_buttons.yaml')
            return
        while True:
            thread_health.beat()
            self.poll()
            time.sleep(self.poll_interval)

    def close(self) -> None:
        if self.buttons:
            GPIO.cleanup(list(self.buttons))
