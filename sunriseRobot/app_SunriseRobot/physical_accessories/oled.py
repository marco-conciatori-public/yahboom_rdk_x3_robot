"""
The 128x32 OLED screen on the robot: four lines of status (mode, ROS2 or vision target/model, IP, battery).

Three parts:
- Oled talks to the screen: start it, show four lines, close it. Thread-safe, and nothing is drawn after close().
- status_lines() decides the four lines from the robot state (pure, testable off the robot).
- run() is the screen thread's loop. An I2C error (Errno 5, a glitch on the bus or a loose cable) no longer ends
  it: the screen is re-initialised every retry_interval seconds until it answers again.
"""
import time
import errno
import socket
import threading

import psutil
from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont

import Adafruit_SSD1306 as SSD

import args
import thread_health
import global_constants as gc

WIDTH = 128
HEIGHT = 32
LINE_HEIGHT = 8
# the default bitmap font is 6 px wide: 21 characters per line; longer text is cut here rather than by the screen
MAX_CHARS = WIDTH // 6

SUB_MODE_NAMES = {
    gc.SUB_MODE_WHEELS: 'wheels',
    gc.SUB_MODE_ARM_FK: 'arm FK',
    gc.SUB_MODE_ARM_IK: 'arm IK',
}
ROS2_STATUS_NAMES = {'active': 'on', 'inactive': 'off', 'processing': 'starting'}
# the interface you reach the robot on: Wi-Fi, or its own hotspot. eth0 is the wired link to the Jetson, always
# 192.168.10.11, so it is not shown
IP_INTERFACE = 'wlan0'


class Oled:
    def __init__(self, robot_body, robot_head, **kwargs):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'oled.yaml', **kwargs)
        self.verbose = parameters['verbose']
        self.i2c_bus = parameters['i2c_bus']
        self.refresh_interval = parameters['refresh_interval']
        self.retry_interval = parameters['retry_interval']

        self.robot_body = robot_body
        self.robot_head = robot_head

        self._screen = None
        self._image = Image.new('1', (WIDTH, HEIGHT))
        self._draw = ImageDraw.Draw(self._image)
        self._font = ImageFont.load_default()
        # show() runs on the screen thread, close() on the main thread (signal handler): the lock keeps their I2C
        # writes from interleaving, and once closed nothing is drawn again
        self._lock = threading.Lock()
        self.closed = False

    # ------------------------------------------------------------------ the screen

    def begin(self) -> bool:
        """(Re)initialise the screen; False if it does not answer. Also used to recover after an I2C error."""
        with self._lock:
            if self.closed:
                return False
            try:
                screen = SSD.SSD1306_128_32(rst=None, i2c_bus=self.i2c_bus, gpio=1)
                screen.begin()  # also switches the display on, after a close()
                self._screen = screen
                return True
            except Exception as e:
                if self.verbose >= 3:
                    print(f'OLED not answering: {type(e).__name__}: {e}')
                self._screen = None
                return False

    def show(self, lines: list) -> None:
        """Draw up to four lines. Raises OSError on an I2C error, or if the screen is not initialised (a begin()
        that failed, e.g. while a cable is out: the caller must keep retrying begin()); does nothing after close()."""
        with self._lock:
            if self.closed:
                return
            if self._screen is None:
                raise OSError(errno.ENODEV, 'OLED screen not initialised')
            self._draw.rectangle((0, 0, WIDTH, HEIGHT), outline=0, fill=0)
            for index, line in enumerate(lines[:HEIGHT // LINE_HEIGHT]):
                # -2: the font has 2 empty pixel rows on top, so the 4 lines fit in 32 px
                self._draw.text((0, index * LINE_HEIGHT - 2), str(line)[:MAX_CHARS], font=self._font, fill=255)
            self._screen.image(self._image)
            self._screen.display()

    def close(self) -> None:
        """Blank the screen and switch it off, for good: called when the app stops, so the screen does not go on
        showing a frozen status. begin() switches it on again at the next start."""
        with self._lock:
            if self.closed:
                return
            self.closed = True
            if self._screen is None:
                return  # never started, or not answering
            self._draw.rectangle((0, 0, WIDTH, HEIGHT), outline=0, fill=0)
            self._screen.image(self._image)
            self._screen.display()
            self._screen.command(SSD.SSD1306_DISPLAYOFF)

    # ------------------------------------------------------------------ what it shows

    def status_lines(self) -> list:
        head = self.robot_head
        if head.robot_mode == gc.MODE_AUTONOMOUS and head.robot_sub_mode == gc.SUB_MODE_DRAFTING:
            # the cards are on the touch panel; here only that it is drafting and the wheels are off
            return ['Auto: drafting', 'wheels off', f'IP: {local_ip()}', self.battery_line()]
        if head.robot_mode == gc.MODE_AUTONOMOUS:
            target = head.tracking_target_list[head.tracking_target_pos].replace('_', ' ').title()
            model = short_model_name(head.vision_model_list[head.vision_model_pos])
            return ['Auto: vision', f'target: {target}', f'model: {model}', self.battery_line()]
        sub_mode = SUB_MODE_NAMES.get(head.robot_sub_mode, str(head.robot_sub_mode))
        ros2 = ROS2_STATUS_NAMES.get(head.ros2_vr_connection_status, head.ros2_vr_connection_status)
        return [f'User: {sub_mode}', f'ROS2 VR: {ros2}', f'IP: {local_ip()}', self.battery_line()]

    def battery_line(self) -> str:
        """Charge and voltage, smoothed by the battery gauge (robot_link/battery.py), e.g. 'Battery: 55% 7.7V'."""
        try:
            voltage, percent = self.robot_body.battery.read()
        except Exception:
            voltage = None
        if voltage is None:
            return 'Battery: ?'
        return f'Battery: {percent}% {voltage:.1f}V'

    # ------------------------------------------------------------------ the screen thread

    def run(self) -> None:
        """Update the screen until close(). Returns at once (thread marked stopped) if no screen is fitted."""
        if not self.begin():
            if self.closed:
                return
            if self.verbose >= 1:
                print('OLED screen not found: no status display.')
            thread_health.mark_stopped(reason='no OLED screen found')
            return
        if self.verbose >= 1:
            print('OLED screen started.')
        failures = 0
        while not self.closed:
            thread_health.beat()
            try:
                self.show(self.status_lines())
            except OSError as e:
                failures += 1
                if failures == 1:
                    # a warning on the thread (not a death), shown by thread_health and the touch panel
                    thread_health.record_exception(exception=e, message='OLED I2C error, retrying')
                    if self.verbose >= 1:
                        print(f'OLED I2C error ({e}): re-initialising the screen every {self.retry_interval} s.')
                time.sleep(self.retry_interval)
                self.begin()
                continue
            if failures:
                if self.verbose >= 1:
                    print(f'OLED screen working again after {failures} failed attempt(s).')
                failures = 0
            time.sleep(self.refresh_interval)


def short_model_name(file_name: str) -> str:
    """'yolov8s_640x480_bernoulli2_nv12.bin' -> 'yolov8s BPU', 'yolo11m_640_480_edgetpu.tflite' -> 'yolo11m TPU',
    'yolo11s.pt' -> 'yolo11s'. The accelerator is what tells two models of the same size apart."""
    stem = file_name.rsplit('.', 1)[0]
    name = stem.split('_')[0]
    if file_name.endswith('.bin'):
        return f'{name} BPU'
    if 'edgetpu' in stem:
        return f'{name} TPU'
    return name


def local_ip() -> str:
    for address in psutil.net_if_addrs().get(IP_INTERFACE, []):
        if address.family == socket.AF_INET:
            return address.address
    return 'no Wi-Fi'
