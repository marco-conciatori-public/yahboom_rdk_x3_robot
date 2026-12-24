"""
Supervisor of the RDK X3 for the touch panel.

A small separate service (robot_supervisor.service) that knows nothing about the robot logic, so it keeps answering
when the main app has crashed or hangs: it reports system stats and runs the recovery actions (restart the main
app, show its log, reboot, shut down). It imports nothing from the main app, only robot_link (and psutil).

It also runs the RDK X3's half of the panel's Wi-Fi page (robot_link/wifi.py): the network it is on (in the
status), a scan, joining a new network. Those take seconds, up to a minute, so each runs on a thread of its own and
its result goes out when it is done; one at a time.

It also owns the shutdown of the whole robot, so it works with the main app down: asked by the panel or by the
two buttons on the robot's body held together (see ShutdownButtons), power_off() tells every connected client
(MSG_POWER_OFF: the Jetson programs power the Jetson off) and then powers the RDK X3 off. On the way down the main
app folds the arm and beeps (main_thread.py, power-off cleanup).

The panel connects here over the wired link. Per connection a sender thread pushes a system status every
status_interval seconds (also the heartbeat) and the command results; a receiver thread reads commands. The
others are quick (systemctl --no-block, journalctl), so they run right on the receiver thread.
Message layout: robot_link/panel.py.

Bound only to the wired link address, never to wlan0 / hotspot / tailscale: it can reboot the robot.
"""

import os
import sys
import json
import time
import queue
import socket
import threading
import subprocess
from pathlib import Path

import psutil

# app_SunriseRobot/, which holds robot_link and configs/, found from this file so the working directory does not matter
APP_FOLDER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP_FOLDER))

from robot_link import panel  # noqa: E402
from robot_link import protocol  # noqa: E402
from robot_link import config  # noqa: E402
from robot_link import wifi  # noqa: E402
from robot_link.common import print_exception, root_disk_errors  # noqa: E402

CONFIG_PATH = APP_FOLDER / 'configs' / 'supervisor.yaml'
# its enabled switch turns off the buttons' own actions (main app) and the shutdown gesture here
BUTTONS_CONFIG_PATH = APP_FOLDER / 'configs' / 'robot_buttons.yaml'
SYSFS_GPIO = '/sys/class/gpio'

# dead-peer detection, as in ethernet_connection/panel_server.py
_KEEPALIVE_OPTIONS = (('TCP_KEEPIDLE', 5), ('TCP_KEEPINTVL', 2), ('TCP_KEEPCNT', 3), ('TCP_USER_TIMEOUT', 10000))


def _configure_socket(connection) -> None:
    connection.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for option, value in _KEEPALIVE_OPTIONS:
        if hasattr(socket, option):
            try:
                connection.setsockopt(socket.IPPROTO_TCP, getattr(socket, option), value)
            except OSError:
                pass
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


def _run(command: list, timeout: float = 5.0) -> str:
    """Run a command and return its stdout. Raises on failure."""
    completed = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout,
                               universal_newlines=True)
    if completed.returncode != 0:
        raise RuntimeError(f'{" ".join(command)} failed ({completed.returncode}): {completed.stderr.strip()}')
    return completed.stdout


class SystemReader:
    """Reads the system stats. Every reading is independent: a failing one becomes None."""

    def __init__(self, parameters: dict):
        self.main_app_unit = parameters['main_app_unit']
        self.fan_unit = parameters['fan_unit']
        self.thermal_zone_path = parameters['thermal_zone_path']
        self.tailscale_interval = parameters['tailscale_interval']
        self._tailscale = None
        self._tailscale_read_at = None
        self.wifi_interface = parameters['wifi_interface']
        self.wifi_interval = parameters['wifi_status_interval']
        self._wifi = None
        self._wifi_read_at = None
        self._main_app_process = None
        # the first cpu_percent() call always returns 0.0: prime it so the first status is already meaningful
        psutil.cpu_percent(interval=None)

    @staticmethod
    def _read(getter):
        try:
            return getter()
        except Exception:
            return None

    def read(self) -> dict:
        read = self._read
        return {
            'uptime': read(lambda: round(time.time() - psutil.boot_time(), 1)),
            'cpu_percent': read(lambda: psutil.cpu_percent(interval=None)),
            # os, not psutil: psutil.getloadavg() needs psutil 5.6.2, the robot has 5.5.1
            'load_average': read(lambda: [round(value, 2) for value in os.getloadavg()]),
            'ram': read(self._ram),
            'disk': read(self._disk),
            'disk_errors': read(root_disk_errors),
            'temperature_c': read(self._temperature),
            'ips': read(self._ips),
            'tailscale': read(self._tailscale_status),
            'main_app': read(self._main_app),
            'fan': read(lambda: {'state': self._unit_properties(self.fan_unit, ['ActiveState'])['ActiveState']}),
            'wifi': read(self._wifi_status),
        }

    @staticmethod
    def _ram() -> dict:
        memory = psutil.virtual_memory()
        return {'used_mb': round((memory.total - memory.available) / 2 ** 20),
                'total_mb': round(memory.total / 2 ** 20),
                'percent': memory.percent}

    @staticmethod
    def _disk() -> dict:
        usage = psutil.disk_usage('/')
        return {'used_gb': round(usage.used / 2 ** 30, 1), 'total_gb': round(usage.total / 2 ** 30, 1),
                'percent': usage.percent}

    def _temperature(self) -> float:
        with open(self.thermal_zone_path) as f:
            return round(int(f.read().strip()) / 1000, 1)

    @staticmethod
    def _ips() -> dict:
        ips = {}
        for interface, addresses in psutil.net_if_addrs().items():
            if interface == 'lo':
                continue
            for address in addresses:
                if address.family == socket.AF_INET:
                    ips[interface] = address.address
        return ips

    def _tailscale_status(self) -> dict:
        # `tailscale status` is comparatively slow, so it is read every tailscale_interval seconds, not every status
        now = time.monotonic()
        if self._tailscale_read_at is None or now - self._tailscale_read_at >= self.tailscale_interval:
            self._tailscale_read_at = now
            try:
                # exits non-zero when logged out, but still prints the JSON
                completed = subprocess.run(['tailscale', 'status', '--json'], stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, timeout=5, universal_newlines=True)
                data = json.loads(completed.stdout)
                self._tailscale = {'state': data.get('BackendState'),
                                   'ips': (data.get('Self') or {}).get('TailscaleIPs') or []}
            except Exception:
                self._tailscale = None
        return self._tailscale

    def _wifi_status(self) -> dict:
        # a few nmcli calls: every wifi_interval seconds, not every status
        now = time.monotonic()
        if self._wifi_read_at is None or now - self._wifi_read_at >= self.wifi_interval:
            self._wifi_read_at = now
            try:
                self._wifi = wifi.status(self.wifi_interface)
            except Exception:
                self._wifi = None
        return self._wifi

    def refresh_wifi(self) -> None:
        """Read the Wi-Fi again for the next status (a join just changed it)."""
        self._wifi_read_at = None

    @staticmethod
    def _unit_properties(unit: str, properties: list) -> dict:
        output = _run(['systemctl', 'show', unit, '--property=' + ','.join(properties)])
        values = {}
        for line in output.splitlines():
            key, _, value = line.partition('=')
            values[key] = value
        return values

    def _main_app(self) -> dict:
        values = self._unit_properties(self.main_app_unit, ['ActiveState', 'SubState', 'MainPID', 'NRestarts'])
        pid = int(values.get('MainPID') or 0) or None
        result = {'state': values.get('ActiveState'), 'sub_state': values.get('SubState'), 'pid': pid,
                  'restarts': int(values['NRestarts']) if values.get('NRestarts', '').isdigit() else None,
                  'cpu_percent': None, 'ram_mb': None}
        if pid is not None:
            try:
                # keep the same Process object between calls, otherwise cpu_percent() has no previous sample
                if self._main_app_process is None or self._main_app_process.pid != pid:
                    self._main_app_process = psutil.Process(pid)
                    self._main_app_process.cpu_percent(interval=None)
                result['cpu_percent'] = self._main_app_process.cpu_percent(interval=None)
                result['ram_mb'] = round(self._main_app_process.memory_info().rss / 2 ** 20)
            except psutil.Error:
                self._main_app_process = None
        return result


class Connection:
    """One connected panel: a sender thread (system status + command results) and a receiver thread (commands)."""

    def __init__(self, supervisor, connection, address, number: int):
        self.supervisor = supervisor
        self.connection = connection
        self.address = address
        self.number = number
        self.outbox = queue.Queue()  # (message name, args): command results, power-off notice
        self._closed = threading.Event()
        self._seq = 0

    def start(self) -> None:
        threading.Thread(target=self.sender, name=f'supervisor_sender_{self.number}', daemon=True).start()
        threading.Thread(target=self.receiver, name=f'supervisor_receiver_{self.number}', daemon=True).start()

    @property
    def is_closed(self) -> bool:
        return self._closed.is_set()

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        for action in (lambda: self.connection.shutdown(socket.SHUT_RDWR), self.connection.close):
            try:
                action()
            except OSError:
                pass
        if self.supervisor.verbose >= 1:
            print(f'Panel {self.address} disconnected.')

    def post(self, name: str, message_args: dict) -> None:
        """Queue a message for the sender thread (the only one writing to the socket)."""
        self.outbox.put((name, message_args))

    def post_result(self, command_id, command, ok: bool, error: str = None, data=None) -> None:
        self.post(panel.MSG_COMMAND_RESULT, {'id': command_id, 'command': command, 'ok': ok, 'error': error,
                                             'data': data})

    def sender(self) -> None:
        next_status = time.monotonic()
        try:
            while not self._closed.is_set():
                try:
                    name, message_args = self.outbox.get(timeout=max(0.0, next_status - time.monotonic()))
                    protocol.send_command(self.connection, name, message_args)
                    continue
                except queue.Empty:
                    pass
                self._seq += 1
                status = {'seq': self._seq, 'time': time.time()}
                status.update(self.supervisor.reader.read())
                protocol.send_command(self.connection, panel.MSG_SYSTEM_STATUS, status)
                next_status = max(next_status + self.supervisor.status_interval, time.monotonic())
        except OSError as e:
            if not self._closed.is_set() and self.supervisor.verbose >= 1:
                print(f'Panel {self.address} send failed: {e}')
        except Exception as e:
            print_exception(exception=e, message='Supervisor sender error')
        finally:
            self.close()

    def receiver(self) -> None:
        try:
            while not self._closed.is_set():
                message = protocol.recv_command(self.connection)
                if message is None:
                    break
                self.supervisor.handle_command(connection=self, name=message['name'], command_args=message['args'])
        except OSError as e:
            if not self._closed.is_set() and self.supervisor.verbose >= 1:
                print(f'Panel {self.address} receive failed: {e}')
        except Exception as e:
            print_exception(exception=e, message='Supervisor receiver error')
        finally:
            self.close()


class Supervisor:
    def __init__(self, **kwargs):
        parameters = config.import_args(yaml_path=str(CONFIG_PATH), **kwargs)
        self.verbose = parameters['verbose']
        self.host = parameters['host']
        self.port = parameters['port']
        self.status_interval = parameters['status_interval']
        self.retry_interval = parameters['retry_interval']
        self.main_app_unit = parameters['main_app_unit']
        self.log_lines_default = parameters['log_lines_default']
        self.log_lines_max = parameters['log_lines_max']
        self.power_action_delay = parameters['power_action_delay']
        self.shutdown_buttons_parameters = {
            'board_pins': parameters['shutdown_button_pins'],
            'hold_time': parameters['shutdown_hold_time'],
            'poll_interval': parameters['shutdown_button_poll_interval'],
            'release_tolerance': parameters['shutdown_button_release_tolerance'],
        }
        self.buttons_enabled = config.import_args(yaml_path=str(BUTTONS_CONFIG_PATH))['enabled']
        self.wifi_interface = parameters['wifi_interface']
        self.reader = SystemReader(parameters)
        self.connections = []
        self._power_off_lock = threading.Lock()
        self._powering_off = False
        self._wifi_lock = threading.Lock()  # one Wi-Fi command at a time
        self._handlers = {
            panel.SUP_CMD_RESTART_MAIN_APP: self._restart_main_app,
            panel.SUP_CMD_GET_LOG: self._get_log,
            panel.SUP_CMD_REBOOT: self._reboot,
            panel.SUP_CMD_SHUTDOWN: self._shutdown,
            panel.SUP_CMD_WIFI_SCAN: self._wifi_scan,
            panel.SUP_CMD_WIFI_CONNECT: self._wifi_connect,
        }
        # slow: each on a thread of its own, so the connection still takes commands meanwhile
        self._background = {panel.SUP_CMD_WIFI_SCAN, panel.SUP_CMD_WIFI_CONNECT}
        missing = set(panel.SUPERVISOR_COMMANDS) - set(self._handlers)
        assert not missing, f'supervisor commands without a handler: {sorted(missing)}'

    # ------------------------------------------------------------------ server

    def _listen(self):
        while True:
            try:
                server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server_socket.bind((self.host, self.port))
                server_socket.listen()
                if self.verbose >= 1:
                    print(f'Supervisor listening on {self.host}:{self.port}')
                return server_socket
            except OSError as e:
                # at boot the wired link address may not be up yet
                if self.verbose >= 1:
                    print(f'Supervisor could not bind {self.host}:{self.port} ({e}). '
                          f'Retrying in {self.retry_interval}s...')
                time.sleep(self.retry_interval)

    def start_shutdown_buttons(self) -> None:
        if not self.buttons_enabled:
            if self.verbose >= 1:
                print('Shutdown gesture off: the body buttons are turned off (enabled: false in robot_buttons.yaml)')
            return
        if not self.shutdown_buttons_parameters['board_pins']:
            return
        buttons = ShutdownButtons(on_held=lambda: self.power_off(reason=panel.POWER_OFF_REASON_BUTTONS),
                                  verbose=self.verbose, **self.shutdown_buttons_parameters)
        threading.Thread(target=buttons.run, name='shutdown_buttons', daemon=True).start()

    def serve_forever(self) -> None:
        server_socket = self._listen()
        number = 0
        while True:
            connection, address = server_socket.accept()
            _configure_socket(connection)
            number += 1
            if self.verbose >= 1:
                print(f'Panel connected from {address}')
            handler = Connection(supervisor=self, connection=connection, address=address, number=number)
            self.connections = [c for c in self.connections if not c.is_closed] + [handler]
            handler.start()

    # ------------------------------------------------------------------ commands

    def handle_command(self, connection: Connection, name, command_args) -> None:
        command_args = command_args if isinstance(command_args, dict) else {}
        command_id = command_args.get('id')
        handler = self._handlers.get(name)
        if handler is None:
            if self.verbose >= 1:
                print(f'Supervisor: unknown command "{name}" ignored.')
            connection.post_result(command_id=command_id, command=name, ok=False, error='unknown command')
            return
        if self.verbose >= 1:
            print(f'Supervisor command: {name}')  # never its arguments: a Wi-Fi password is one
        if name in self._background:
            threading.Thread(target=self._run_command, args=(connection, command_id, name, handler, command_args),
                             name=f'supervisor_{name}', daemon=True).start()
            return
        self._run_command(connection, command_id, name, handler, command_args)

    def _run_command(self, connection: Connection, command_id, name: str, handler, command_args: dict) -> None:
        try:
            data = handler(command_args)
            connection.post_result(command_id=command_id, command=name, ok=True, data=data)
        except wifi.WifiError as e:
            # an expected outcome (a wrong password, a network out of reach): its reason is the whole message
            print(f'Supervisor command "{name}": {e}')
            connection.post_result(command_id=command_id, command=name, ok=False, error=str(e))
        except Exception as e:
            print_exception(exception=e, message=f'Supervisor command "{name}" failed')
            connection.post_result(command_id=command_id, command=name, ok=False, error=f'{type(e).__name__}: {e}')

    def _restart_main_app(self, command_args: dict):
        # reset-failed clears systemd's start limit, so this also brings back a main app that crashed too often
        _run(['systemctl', 'reset-failed', self.main_app_unit])
        _run(['systemctl', 'restart', '--no-block', self.main_app_unit])
        return None

    def _get_log(self, command_args: dict) -> dict:
        lines = command_args.get('lines', self.log_lines_default)
        if not isinstance(lines, int) or isinstance(lines, bool) or lines < 1:
            raise ValueError(f'"lines" must be a positive integer, got {lines!r}')
        lines = min(lines, self.log_lines_max)
        output = _run(['journalctl', '-q', '-u', self.main_app_unit, '-n', str(lines), '--no-pager', '-o', 'short'],
                      timeout=10)
        return {'lines': output.splitlines()}

    @staticmethod
    def _check_confirmed(command_args: dict) -> None:
        if command_args.get('confirm') is not True:
            raise PermissionError('needs "confirm": true')

    def _run_later(self, command: list) -> None:
        # delayed, so the last messages still reach the clients before the network goes down
        timer = threading.Timer(self.power_action_delay, lambda: subprocess.Popen(command))
        timer.daemon = True
        timer.start()

    def _reboot(self, command_args: dict):
        self._check_confirmed(command_args)
        self._run_later(['systemctl', 'reboot'])
        return None

    def _shutdown(self, command_args: dict):
        self._check_confirmed(command_args)
        self.power_off(reason=panel.POWER_OFF_REASON_PANEL)
        return None

    def _wifi_job(self, run):
        if not self._wifi_lock.acquire(blocking=False):
            raise wifi.WifiError('busy with another Wi-Fi action')
        try:
            return run()
        finally:
            self._wifi_lock.release()

    def _wifi_scan(self, command_args: dict) -> dict:
        return {'networks': self._wifi_job(lambda: wifi.scan(self.wifi_interface))}

    def _wifi_connect(self, command_args: dict) -> dict:
        ssid, password = command_args.get('ssid'), command_args.get('password', '')
        security, hidden = command_args.get('security'), command_args.get('hidden', False)
        saved = command_args.get('saved', False)
        if security is not None and not isinstance(security, str):
            raise wifi.WifiError('"security" must be a string or null')
        if not isinstance(hidden, bool):
            raise wifi.WifiError('"hidden" must be true or false')
        if not isinstance(saved, bool):
            raise wifi.WifiError('"saved" must be true or false')

        def join():
            try:
                return wifi.connect(ssid, password, self.wifi_interface, security=security, hidden=hidden,
                                    saved=saved)
            finally:
                self.reader.refresh_wifi()

        if self.verbose >= 1:
            print(f'Joining the Wi-Fi network "{ssid}"' + (' with its saved password' if saved else ''))
        status = self._wifi_job(join)
        print(f'Joined the Wi-Fi network "{ssid}": {status.get("ip")}')
        return {'status': status}

    def power_off(self, reason: str) -> None:
        """Shut the whole robot down: tell every client (the Jetson programs power the Jetson off on MSG_POWER_OFF),
        then power the RDK X3 off. Only the first call does anything."""
        with self._power_off_lock:
            if self._powering_off:
                return
            self._powering_off = True
        connections = [connection for connection in self.connections if not connection.is_closed]
        print(f'Powering off (asked by: {reason}): telling {len(connections)} client(s), RDK X3 poweroff in '
              f'{self.power_action_delay} s')
        for connection in connections:
            connection.post(panel.MSG_POWER_OFF, {'reason': reason})
        self._run_later(['systemctl', 'poweroff'])


class ButtonChordTimer:
    """Decides when the buttons have been held together long enough. Fed one sample at a time (all pressed or not).

    update() returns True once, when all the buttons have been pressed together for hold_time; again only after a
    full release. A release shorter than release_tolerance (contact bounce, a finger slipping) does not restart
    the count.
    """

    def __init__(self, hold_time: float, release_tolerance: float):
        self.hold_time = hold_time
        self.release_tolerance = release_tolerance
        self._held_since = None
        self._released_since = None
        self._fired = False

    def update(self, all_pressed: bool, now: float) -> bool:
        if all_pressed:
            self._released_since = None
            if self._held_since is None:
                self._held_since = now
            if not self._fired and now - self._held_since >= self.hold_time:
                self._fired = True
                return True
            return False
        if self._held_since is None:
            return False
        if self._released_since is None:
            self._released_since = now
        if now - self._released_since >= self.release_tolerance:
            self._held_since = None
            self._released_since = None
            self._fired = False
        return False


class SysfsInputPins:
    """Reads input pins through sysfs, next to the main app, which reads the same pins with Hobot.GPIO (also sysfs).

    Two processes can read one exported pin. This class exports a pin only if nobody has (the supervisor may start
    first at boot; the main app then just reuses it) and never unexports one, which would take it away from the main
    app. If the main app unexports it, the next reading fails and the pin is exported again.
    The pins read 0 while their button is pressed (pulled up on the board, the button connects them to ground).
    """

    EXPORT_TIMEOUT = 1.0  # seconds for a pin's files to appear after the export

    def __init__(self, board_pins: list):
        # robot only: the BOARD pin -> sysfs gpio number table of this board model
        from Hobot.GPIO import gpio_pin_data
        _, all_pin_data = gpio_pin_data.get_all_pin_data()
        self.gpio_ids = [str(all_pin_data['BOARD'][pin].gpio_id) for pin in board_pins]
        for gpio_id in self.gpio_ids:
            self._ensure_exported(gpio_id)

    @staticmethod
    def _ensure_exported(gpio_id: str) -> None:
        folder = os.path.join(SYSFS_GPIO, 'gpio' + gpio_id)
        if os.path.exists(folder):
            return
        try:
            with open(os.path.join(SYSFS_GPIO, 'export'), 'w') as f:
                f.write(gpio_id)
        except OSError:
            # busy: the main app exported it in the meantime, which is just as good
            return
        value_path = os.path.join(folder, 'value')
        deadline = time.monotonic() + SysfsInputPins.EXPORT_TIMEOUT
        while not os.access(value_path, os.R_OK) and time.monotonic() < deadline:
            time.sleep(0.01)
        try:
            with open(os.path.join(folder, 'direction'), 'w') as f:
                f.write('in')
        except OSError:
            pass  # the next reading fails and tries again

    def all_pressed(self) -> bool:
        for gpio_id in self.gpio_ids:
            try:
                with open(os.path.join(SYSFS_GPIO, 'gpio' + gpio_id, 'value')) as f:
                    level = f.read().strip()
            except OSError:
                self._ensure_exported(gpio_id)
                return False
            if level != '0':
                return False
        return True


class ShutdownButtons:
    """Calls on_held() when the buttons on the robot's body have been held together for hold_time.

    In the supervisor, not in the main app, so it works when the main app has crashed or hangs. The main app sees
    the same presses and does nothing when both buttons are down together (controllers/adapters.Chord).
    """

    def __init__(self, on_held, board_pins: list, hold_time: float, poll_interval: float,
                 release_tolerance: float, verbose: int = 0, pins=None):
        self.on_held = on_held
        self.board_pins = list(board_pins)
        self.poll_interval = poll_interval
        self.verbose = verbose
        self.timer = ButtonChordTimer(hold_time=hold_time, release_tolerance=release_tolerance)
        self.pins = pins  # the tests pass a fake; None: SysfsInputPins, created in run()

    def poll(self, now: float) -> None:
        if self.timer.update(self.pins.all_pressed(), now):
            if self.verbose >= 1:
                print(f'Buttons {self.board_pins} held together for {self.timer.hold_time} s')
            self.on_held()

    def run(self) -> None:
        try:
            if self.pins is None:
                self.pins = SysfsInputPins(self.board_pins)
        except Exception as e:
            print_exception(exception=e, message='Shutdown buttons not available')
            return
        if self.verbose >= 1:
            print(f'Shutdown buttons: hold {self.board_pins} together for {self.timer.hold_time} s to power off')
        while True:
            try:
                self.poll(time.monotonic())
            except Exception as e:
                print_exception(exception=e, message='Shutdown buttons error')
                time.sleep(1.0)
            time.sleep(self.poll_interval)


if __name__ == '__main__':
    supervisor = Supervisor()
    supervisor.start_shutdown_buttons()
    supervisor.serve_forever()
