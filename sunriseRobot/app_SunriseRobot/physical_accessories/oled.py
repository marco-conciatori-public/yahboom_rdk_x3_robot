import os
import time
import threading
from logging import exception

import psutil
from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont

import Adafruit_SSD1306 as SSD

import utils
import thread_health
import global_constants as gc


class Oled:
    def __init__(self, robot_body, robot_head, i2c_bus=0, clear=False, verbose: int = 0):
        self.verbose = verbose
        self.__i2c_bus = i2c_bus
        self.__clear = clear
        self.__top = -2
        self.__x = 0
        self.__oled = None
        # refresh() runs on the OLED thread and close() on the main thread (signal handler): the lock keeps their
        # I2C writes from interleaving, and once closed nothing is drawn again
        self.__lock = threading.Lock()
        self.closed = False

        self.robot_body = robot_body
        self.robot_head = robot_head

        self.__total_last = 0
        self.__idle_last = 0

        self.__WIDTH = 128
        self.__HEIGHT = 32
        self.__image = Image.new('1', (self.__WIDTH, self.__HEIGHT))
        self.__draw = ImageDraw.Draw(self.__image)
        self.__font = ImageFont.load_default()

        self.AUTONOMOUS_MODE = 'Autonomous Vision'

    def __del__(self):
        self.clear(True)
        if self.verbose >= 1:
            print('Oled deactivated')

    # Initialize Oled, return True on success, False on failure
    def begin(self):
        try:
            self.__oled = SSD.SSD1306_128_32(rst=None, i2c_bus=self.__i2c_bus, gpio=1)
            self.__oled.begin()
            self.__oled.clear()
            self.__oled.display()
            if self.verbose >= 1:
                print('Oled started correctly!')
            return True
        except:
            if self.verbose >= 1:
                print('---Oled not found!---')
            return False

    # Clear the display. Refresh =True Refresh immediately, refresh=False refresh not
    def clear(self, refresh=False):
        self.__draw.rectangle(
            (0, 0, self.__WIDTH, self.__HEIGHT), outline=0, fill=0)
        if refresh:
            try:
                self.refresh()
                return True
            except:
                return False

    # Add characters.  Start_x Start_y indicates the starting point.  Text is the character to be added
    # Refresh =True Refresh immediately, refresh=False refresh not
    def add_text(self, start_x, start_y, text, refresh=False):
        if start_x > self.__WIDTH or start_x < 0 or start_y < 0 or start_y > self.__HEIGHT:
            if self.verbose >= 1:
                print('oled text: x, y input error')
            return
        x = int(start_x + self.__x)
        y = int(start_y + self.__top)
        self.__draw.text((x, y), str(text), font=self.__font, fill=255)
        if refresh:
            self.refresh()

    # line=[1, 4]
    # Write a line of character text.  Refresh =True Refresh immediately, refresh=False refresh not.
    def add_line(self, text, line=1, refresh=False):
        if line < 1 or line > 4:
            if self.verbose >= 1:
                print('oled line input error')
            return
        y = int(8 * (line - 1))
        self.add_text(0, y, text, refresh)

    # Refresh the Oled to display the content
    def refresh(self):
        with self.__lock:
            if self.closed:
                return
            self.__oled.image(self.__image)
            self.__oled.display()

    def close(self) -> None:
        """Blank the screen and switch it off, for good: called when the app stops, so the screen does not go on
        showing a frozen status. begin() switches it on again at the next start."""
        with self.__lock:
            if self.closed:
                return
            self.closed = True
            if self.__oled is None:
                return  # never started
            self.__draw.rectangle((0, 0, self.__WIDTH, self.__HEIGHT), outline=0, fill=0)
            self.__oled.image(self.__image)
            self.__oled.display()
            self.__oled.command(SSD.SSD1306_DISPLAYOFF)

    # Read the local IP address
    @staticmethod
    def get_local_ip():
        ip = os.popen(
            "/sbin/ifconfig eth0 | grep 'inet' | awk '{print $2}'").read()
        ip = ip[0: ip.find('\n')]
        if ip == '' or len(ip) > 15:
            ip = os.popen(
                "/sbin/ifconfig wlan0 | grep 'inet' | awk '{print $2}'").read()
            ip = ip[0: ip.find('\n')]
            if ip == '':
                ip = 'x.x.x.x'
        if len(ip) > 15:
            ip = 'x.x.x.x'
        return ip

    @staticmethod
    def get_ros2_mode_status() -> str:
        ros2_name = 'ros2'
        process_list = psutil.process_iter()
        for process in process_list:
            if ros2_name in process.name():
                return 'Ros Active'
        return 'Ros Inactive'

    def get_controller_mode_status(self) -> list:
        status = [self.robot_head.robot_mode.replace('_', ' ').title()]
        if self.robot_head.robot_sub_mode is not None:
            status[0] += f' ({self.robot_head.robot_sub_mode})'

        elif self.robot_head.robot_mode == gc.MODE_AUTONOMOUS_VISION:
            # discard file extension
            model_name = self.robot_head.vision_model_list[self.robot_head.vision_model_pos].split('.')[0]
            # remove resolution and replace '_' with ' '
            model_name = model_name.replace("_640_480", "").replace("_", " ")
            # capitalize the first letter of each word
            model_name = model_name.title()
            target_name = self.robot_head.tracking_target_list[
                self.robot_head.tracking_target_pos].replace("_", " ").title()
            status.append(f'target: {target_name}')
            status.append(f'model: {model_name}')

        return status

    def get_battery_voltage(self) -> str:
        try:
            # voltage = self.robot_body.get_battery_voltage()
            percent = utils.voltage_to_percent(self.robot_body.get_battery_voltage())
            # return f'Battery: {percent:.1f}% ({voltage:.2f}V)'
            return f'Battery: {percent:.1f}%'
        except:
            return f'Battery: error'

    # Oled mainly runs functions that are called in a while loop and can be hot-pluggable
    def main_program(self):
        try:
            state = self.begin()
            while state and not self.closed:
                thread_health.beat()
                self.clear(refresh=self.__clear)
                controller_mode = self.get_controller_mode_status()
                self.add_line(controller_mode[0], line=1)
                if controller_mode[0] == self.AUTONOMOUS_MODE:
                    self.add_line(controller_mode[1], line=2)
                    self.add_line(controller_mode[2], line=3)
                else:
                    self.add_line(self.get_ros2_mode_status(), line=2)
                    self.add_line('IP: ' + self.get_local_ip(), line=3)
                self.add_line(self.get_battery_voltage(), line=4)
                # Display image
                self.refresh()
                time.sleep(2)
            return False
        except Exception as e:
            thread_health.report_exception(exception=e, message='oled "main_program" error')
            return False
