#!/usr/bin/env python3
# coding=utf-8
"""
Adapters turn the stream of values of one controller input into calls of robot actions.

A binding (see controllers/bindings.py) pairs an input with an adapter, and the adapter holds all the gesture
state of that input on that controller: edges, press start time, cooldown, flick direction. Every adapter
has handle(value), with value a bool for buttons and a float in [-1, 1] for axes.
"""
import time
import threading


class Axis(object):
    """Calls fn(value) on every change of an axis."""

    def __init__(self, fn):
        self.fn = fn

    def handle(self, value) -> None:
        assert -1 <= value <= 1, f'Value {value} is out of range [-1, 1]'
        self.fn(value)


class ButtonAxis(object):
    """A button used as an axis: fn(sign) while pressed, fn(0) on release."""

    def __init__(self, fn, sign: int):
        self.fn = fn
        self.sign = sign

    def handle(self, value) -> None:
        self.fn(self.sign if value else 0)


class Press(object):
    """Calls fn() when the button is pressed; releases are ignored."""

    def __init__(self, fn):
        self.fn = fn

    def handle(self, value) -> None:
        if value:
            self.fn()


class Hold(object):
    """Calls start() on press and stop() on release."""

    def __init__(self, start, stop):
        self.start = start
        self.stop = stop

    def handle(self, value) -> None:
        if value:
            self.start()
        else:
            self.stop()


class SharedCooldowns(object):
    """When each action was last accepted, shared by all the controllers.

    Keyed by action name, not by button or controller, so the PS2 pad and the Quest cannot toggle the same
    thing back to back (e.g. arm rigid / loose from both within the cooldown). One object made in main_thread.py
    and handed to every controller's Bindings; the controller threads use it concurrently, hence the lock.
    """

    def __init__(self):
        self._last_accepted = {}
        self._lock = threading.Lock()

    def try_accept(self, name: str, seconds: float) -> bool:
        """True (and the cooldown restarts) if `name` was not accepted in the last `seconds`, else False."""
        now = time.time()
        with self._lock:
            last = self._last_accepted.get(name)
            if last is not None and now - last < seconds:
                return False
            self._last_accepted[name] = now
            return True


class Cooldown(object):
    """Drops the presses that come less than `seconds` after the last accepted one of the same action, from any
    controller sharing `cooldowns`; releases pass through."""

    def __init__(self, adapter, seconds: float, name: str, cooldowns: SharedCooldowns, verbose: int = 0):
        self.adapter = adapter
        self.seconds = seconds
        self.name = name
        self.cooldowns = cooldowns
        self.verbose = verbose

    def handle(self, value) -> None:
        if value and not self.cooldowns.try_accept(self.name, self.seconds):
            if self.verbose >= 2:
                print(f'{self.name} on cooldown...')
            return
        self.adapter.handle(value)


class Flick(object):
    """An axis used as two buttons: pos() when it crosses +threshold, neg() when it crosses -threshold.

    Fires once per crossing; it re-arms when the axis comes back inside the threshold. Works for the dpad
    (-1 / 0 / 1) and for analog sticks.
    """

    def __init__(self, pos, neg, threshold: float):
        assert 0 < threshold <= 1, f'Flick threshold {threshold} must be in (0, 1]'
        self.pos = pos
        self.neg = neg
        self.threshold = threshold
        self._zone = 0

    def handle(self, value) -> None:
        if value >= self.threshold:
            zone = 1
        elif value <= -self.threshold:
            zone = -1
        else:
            zone = 0
        if zone != self._zone:
            self._zone = zone
            if zone == 1:
                self.pos()
            elif zone == -1:
                self.neg()


class TapOrHold(object):
    """tap() when the button is released before hold_time, hold() when released after it.

    on_press / on_release run first on every press / release (e.g. to light a LED while the button is down).
    With a hold_watcher, on_hold_reached() runs once as soon as the button has been held for hold_time, while
    still down (feedback that releasing now will trigger the hold action).
    """

    def __init__(self, tap, hold, hold_time: float, on_press=None, on_release=None,
                 hold_watcher=None, on_hold_reached=None):
        self.tap = tap
        self.hold = hold
        self.hold_time = hold_time
        self.on_press = on_press
        self.on_release = on_release
        self.hold_watcher = hold_watcher
        self.on_hold_reached = on_hold_reached
        assert (hold_watcher is None) == (on_hold_reached is None), \
            'hold_watcher and on_hold_reached go together'
        self._pressed_at = None

    def handle(self, value) -> None:
        if value:
            if self.on_press is not None:
                self.on_press()
            self._pressed_at = time.time()
            if self.hold_watcher is not None:
                self.hold_watcher.start(key=self, hold_time=self.hold_time, on_reached=self.on_hold_reached)
        else:
            if self.hold_watcher is not None:
                self.hold_watcher.cancel(key=self)
            if self.on_release is not None:
                self.on_release()
            if self._pressed_at is None:
                # a release without its press (e.g. pressed before the controller connected): nothing to do
                return
            held_for = time.time() - self._pressed_at
            self._pressed_at = None
            if held_for >= self.hold_time:
                self.hold()
            else:
                self.tap()

    def cancel(self) -> None:
        """Forget the press in progress: its release will run on_release only, neither tap() nor hold()."""
        if self.hold_watcher is not None:
            self.hold_watcher.cancel(key=self)
        self._pressed_at = None


class Chord(object):
    """Buttons that each do their own thing alone, and nothing of their own when held together.

    Wrap each button's TapOrHold with member(). While one member is held, a press of another starts the chord:
    the press in progress is cancelled (no tap, no hold, no long-press feedback), the new press is not passed on,
    and on_chord() runs. Releases are always passed on, so on_release still runs. The chord ends when every
    member is released. Used by the robot's body buttons, whose chord is the shutdown gesture: the supervisor
    watches the same pins and powers the robot off (supervisor/supervisor.py, ShutdownButtons).
    """

    def __init__(self, on_chord=None):
        self.on_chord = on_chord
        self._members = []
        self._active = False

    def member(self, adapter: TapOrHold) -> 'ChordMember':
        member = ChordMember(self, adapter)
        self._members.append(member)
        return member

    def handle(self, member: 'ChordMember', value) -> None:
        if value:
            others_held = [other for other in self._members if other is not member and other.pressed]
            member.pressed = True
            if not others_held and not self._active:
                member.adapter.handle(True)
                return
            if not self._active:
                self._active = True
                for other in others_held:
                    other.adapter.cancel()
                if self.on_chord is not None:
                    self.on_chord()
        else:
            member.pressed = False
            member.adapter.handle(False)
            if not any(other.pressed for other in self._members):
                self._active = False


class ChordMember(object):
    """One button of a Chord, used as its adapter in a layout."""

    def __init__(self, chord: Chord, adapter: TapOrHold):
        self.chord = chord
        self.adapter = adapter
        self.pressed = False

    def handle(self, value) -> None:
        self.chord.handle(self, value)


class HoldWatcher(object):
    """Runs the on_reached callback of a held button once its hold time has passed.

    The controller threads cannot do it themselves (the PS2 thread blocks reading the device), so the control
    loop calls poll() every iteration. A pending hold only fires while the robot is still in the mode and
    sub-mode it was pressed in, i.e. while the binding that started it is active. Shared by the controller
    threads and the control loop, hence the lock.
    """

    def __init__(self, robot_head):
        self.robot_head = robot_head
        self._pending = {}
        self._lock = threading.Lock()

    def start(self, key, hold_time: float, on_reached) -> None:
        mode = (self.robot_head.robot_mode, self.robot_head.robot_sub_mode)
        with self._lock:
            self._pending[key] = (time.time() + hold_time, mode, on_reached)

    def cancel(self, key) -> None:
        with self._lock:
            self._pending.pop(key, None)

    def poll(self) -> None:
        now = time.time()
        mode = (self.robot_head.robot_mode, self.robot_head.robot_sub_mode)
        with self._lock:
            due = [key for key, (deadline, pressed_mode, _) in self._pending.items()
                   if now >= deadline and pressed_mode == mode]
            callbacks = [self._pending.pop(key)[2] for key in due]
        # outside the lock: the callbacks talk to the hardware
        for callback in callbacks:
            callback()
