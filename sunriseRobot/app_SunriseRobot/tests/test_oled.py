"""
Tests for the OLED status screen (physical_accessories/oled.py).

What they guard, each of which went wrong before the rewrite without anyone noticing on the robot:
- the lines fit the screen (21 characters; "User Controlled (wheels)" was cut before the sub-mode);
- the IP shown is the Wi-Fi one (it showed eth0, the wired link to the Jetson, always 192.168.10.11);
- an I2C error is retried instead of ending the screen thread (one Errno 5 left the screen frozen);
- close() blanks the screen and switches it off, and nothing is drawn after it (the app's clean stop).

Nothing robot-specific is needed: the screen driver (Adafruit_SSD1306), psutil, args and thread_health are stubs,
only PIL and the battery gauge (robot_link.battery) are real. Run it with
    python -m pytest tests/test_oled.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import types
import socket
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import global_constants as gc  # noqa: E402  (plain constants, no dependencies)
from robot_link.battery import BatteryGauge  # noqa: E402

DISPLAYOFF = 0xAE
CONFIG = {'verbose': 0, 'i2c_bus': 0, 'refresh_interval': 2, 'retry_interval': 5}
# the vision models on the robot (models/vision_models/), by file name
VISION_MODELS = ['yolo11l_640_480_edgetpu.tflite', 'yolo11m_640_480_edgetpu.tflite', 'yolo11s.pt',
                 'yolo11s_640_480_edgetpu.tflite', 'yolov8s_640x480_bernoulli2_nv12.bin']


class FakeBus(object):
    """The I2C bus: what reached the screen, and failures to inject."""

    def __init__(self):
        self.log = []
        self.answering = True  # False: the screen does not answer (begin and display fail)
        self.display_failures = 0  # the next N display() calls fail, then it works again


bus = FakeBus()


class FakeSSD1306(object):
    def __init__(self, rst=None, i2c_bus=0, gpio=None):
        pass

    def begin(self):
        if not bus.answering:
            raise OSError(5, 'Input/output error')
        bus.log.append('begin')

    def image(self, image):
        bus.log.append(('image', image.getbbox() is not None))  # True if anything is lit

    def display(self):
        if not bus.answering or bus.display_failures > 0:
            bus.display_failures = max(0, bus.display_failures - 1)
            raise OSError(5, 'Input/output error')
        bus.log.append('display')

    def command(self, value):
        bus.log.append(('command', value))


class Health(object):
    def __init__(self):
        self.calls = []

    def beat(self, name=None):
        pass

    def record_exception(self, exception, message=None, name=None):
        self.calls.append(('record_exception', message))

    def mark_stopped(self, reason=None, name=None):
        self.calls.append(('mark_stopped', reason))


health = Health()
interfaces = {}  # psutil.net_if_addrs() result, set by the tests


def _address(family, address):
    return types.SimpleNamespace(family=family, address=address)


def _import_oled():
    stubs = {name: types.ModuleType(name) for name in
             ('Adafruit_SSD1306', 'psutil', 'args', 'thread_health')}
    stubs['Adafruit_SSD1306'].SSD1306_128_32 = FakeSSD1306
    stubs['Adafruit_SSD1306'].SSD1306_DISPLAYOFF = DISPLAYOFF
    stubs['psutil'].net_if_addrs = lambda: interfaces
    stubs['args'].import_args = lambda yaml_path=None, **kwargs: dict(CONFIG, **kwargs)
    for name in ('beat', 'record_exception', 'mark_stopped'):
        setattr(stubs['thread_health'], name, getattr(health, name))
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        from physical_accessories import oled
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
    return oled


oled_module = _import_oled()


class FakeHead(object):
    def __init__(self, mode=gc.MODE_USER_CONTROLLED, sub_mode=gc.SUB_MODE_WHEELS):
        self.robot_mode = mode
        self.robot_sub_mode = sub_mode
        self.ros2_vr_connection_status = 'inactive'
        self.tracking_target_list = ['person', 'orange', 'cat']
        self.tracking_target_pos = 0
        self.vision_model_list = list(VISION_MODELS)
        self.vision_model_pos = 4


class FailingBattery(object):
    def read(self):
        raise OSError('serial error')


class FakeBody(object):
    def __init__(self, voltage=8.0):
        """voltage: one battery reading (8.0 V is 77.5% on 2S, shown as 80%), None: nothing read yet."""
        self.battery = BatteryGauge(cells=2)
        if voltage is not None:
            self.battery.add(voltage)


def make_oled(head=None, body=None):
    bus.__init__()
    health.calls[:] = []
    interfaces.clear()
    interfaces.update({
        'eth0': [_address(socket.AF_INET, '192.168.10.11')],
        'wlan0': [_address(socket.AF_INET6, 'fe80::1'), _address(socket.AF_INET, '192.168.1.10')],
    })
    return oled_module.Oled(robot_body=body or FakeBody(), robot_head=head or FakeHead())


# ----------------------------------------------------------------------------------------------------------
# what it shows
# ----------------------------------------------------------------------------------------------------------

def test_user_mode_lines():
    oled = make_oled(head=FakeHead(sub_mode=gc.SUB_MODE_ARM_IK))
    assert oled.status_lines() == ['User: arm IK', 'ROS2 VR: off', 'IP: 192.168.1.10', 'Battery: 80% 8.0V']


def test_vision_mode_lines():
    oled = make_oled(head=FakeHead(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_VISION))
    assert oled.status_lines() == ['Auto: vision', 'target: Person', 'model: yolov8s BPU', 'Battery: 80% 8.0V']


def test_drafting_lines():
    oled = make_oled(head=FakeHead(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_DRAFTING))
    assert oled.status_lines() == ['Auto: drafting', 'wheels off', 'IP: 192.168.1.10', 'Battery: 80% 8.0V']


def test_every_line_fits_the_screen():
    too_long = []
    heads = [FakeHead(sub_mode=sub_mode) for sub_mode in (gc.SUB_MODE_WHEELS, gc.SUB_MODE_ARM_FK, gc.SUB_MODE_ARM_IK)]
    heads.append(FakeHead(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_DRAFTING))
    for status in ('active', 'inactive', 'processing'):
        head = FakeHead()
        head.ros2_vr_connection_status = status
        heads.append(head)
    for target_pos in range(3):
        for model_pos in range(len(VISION_MODELS)):
            head = FakeHead(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_VISION)
            head.tracking_target_pos, head.vision_model_pos = target_pos, model_pos
            heads.append(head)
    for head in heads:
        for line in make_oled(head=head).status_lines():
            if len(line) > oled_module.MAX_CHARS:
                too_long.append(line)
    assert oled_module.MAX_CHARS == 21
    assert not too_long, too_long


def test_short_model_names():
    assert [oled_module.short_model_name(name) for name in VISION_MODELS] == [
        'yolo11l TPU', 'yolo11m TPU', 'yolo11s', 'yolo11s TPU', 'yolov8s BPU']


def test_ip_is_the_wifi_one_not_the_jetson_link():
    make_oled()
    assert oled_module.local_ip() == '192.168.1.10'
    del interfaces['wlan0']
    assert oled_module.local_ip() == 'no Wi-Fi'


def test_battery_unknown_before_the_first_reading():
    oled = make_oled(body=FakeBody(voltage=None))
    assert oled.battery_line() == 'Battery: ?'


def test_battery_read_error():
    body = FakeBody()
    body.battery = FailingBattery()
    assert make_oled(body=body).battery_line() == 'Battery: ?'


def test_full_battery_fits_the_screen():
    line = make_oled(body=FakeBody(voltage=8.4)).battery_line()
    assert line == 'Battery: 100% 8.4V' and len(line) <= oled_module.MAX_CHARS


# ----------------------------------------------------------------------------------------------------------
# the screen thread
# ----------------------------------------------------------------------------------------------------------

class StopAfterSleeps(object):
    """Replaces oled.time: each sleep is recorded, and the screen is closed after `count` of them."""

    def __init__(self, oled, count):
        self.oled = oled
        self.count = count
        self.sleeps = []

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        if len(self.sleeps) >= self.count:
            self.oled.close()


def _run(oled, sleeps):
    clock = StopAfterSleeps(oled, sleeps)
    oled_module.time = clock
    try:
        oled.run()
    finally:
        oled_module.time = __import__('time')
    return clock


def test_i2c_errors_are_retried_until_the_screen_answers_again():
    oled = make_oled()
    bus.display_failures = 2
    clock = _run(oled, sleeps=4)
    # two failed updates (retry interval), then a working one (refresh interval)
    assert clock.sleeps[:3] == [5, 5, 2]
    assert bus.log.count('begin') == 3  # the start, plus one re-initialisation after each failure
    assert health.calls == [('record_exception', 'OLED I2C error, retrying')]  # reported once, not per attempt
    assert ('image', True) in bus.log and 'display' in bus.log


class UnplugFor(StopAfterSleeps):
    """The cable comes out after the first update and goes back in after `outage` retries; closes after `count`
    sleeps."""

    def __init__(self, oled, count, outage):
        super().__init__(oled, count)
        self.outage = outage

    def sleep(self, seconds):
        if len(self.sleeps) == 0:
            bus.answering = False  # unplugged: display and begin both fail
        elif len(self.sleeps) == self.outage:
            bus.answering = True  # plugged back in
        super().sleep(seconds)


def test_screen_comes_back_after_a_cable_was_out():
    # found on the robot (2026-12-07): with the cable still out, the re-initialisation failed too, the next update
    # then did nothing without an error, the loop took that as "working again" and never re-initialised again
    oled = make_oled()
    clock = UnplugFor(oled, count=6, outage=3)
    oled_module.time = clock
    try:
        oled.run()
    finally:
        oled_module.time = __import__('time')
    # update, then failures every retry interval while out, then updates again
    assert clock.sleeps == [2, 5, 5, 5, 2, 2], clock.sleeps
    assert bus.log.count('begin') == 2  # the start, and the re-initialisation once the cable is back
    assert bus.log[-1] == 'display' or bus.log[-1] == ('command', DISPLAYOFF)
    assert health.calls == [('record_exception', 'OLED I2C error, retrying')]


def test_no_screen_fitted_stops_the_thread_quietly():
    oled = make_oled()
    bus.answering = False
    clock = _run(oled, sleeps=1)
    assert clock.sleeps == []
    assert health.calls == [('mark_stopped', 'no OLED screen found')]


def test_close_blanks_the_screen_and_switches_it_off():
    oled = make_oled()
    assert oled.begin()
    oled.show(['User: wheels', 'Battery: 80% 8.0V'])
    bus.log[:] = []
    oled.close()
    assert bus.log == [('image', False), 'display', ('command', DISPLAYOFF)]


def test_nothing_is_drawn_after_close():
    # the screen thread may still be in its loop when the signal handler closes the screen
    oled = make_oled()
    oled.begin()
    oled.close()
    bus.log[:] = []
    oled.show(['User: wheels'])
    assert not oled.begin()
    oled.close()
    assert bus.log == []


def test_close_of_a_screen_never_started_does_nothing():
    oled = make_oled()
    oled.close()
    assert oled.closed and bus.log == []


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
