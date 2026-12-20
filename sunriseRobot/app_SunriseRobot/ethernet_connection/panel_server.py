"""
Touch panel endpoint of the main app.

The panel (on the Jetson) connects here over the wired link. Per connection:
  - a sender thread pushes a status message every status_interval seconds (also the heartbeat) and sends the
    result of every command;
  - a receiver thread reads commands. STOP is executed right there, so it never waits behind anything; every
    other command goes to one shared worker thread, because some block for seconds (hotspot, ROS2), and the
    receiver must stay free to read the next STOP.

Only the commands in robot_link.panel.COMMANDS are accepted, each mapped below to one RobotHead/accessory call.
The message layout is documented in robot_link/panel.py.

Bound only to the wired link address (like the other servers to the Jetson), never to wlan0 / hotspot / tailscale.
"""

import math
import time
import queue
import socket
import threading

import psutil

import args
import thread_health
import global_constants as gc
from robot_link import panel
from robot_link import drafting
from robot_link import protocol
from robot_link.common import print_exception

# Dead-peer detection. The Jetson can lose power without closing the socket; without these a send would
# block for many minutes (TCP retransmission) once the socket buffer fills.
_KEEPALIVE_IDLE = 5      # seconds of silence before the first keepalive probe
_KEEPALIVE_INTERVAL = 2  # seconds between probes
_KEEPALIVE_COUNT = 3     # failed probes before the connection is dropped
_USER_TIMEOUT_MS = 10000  # unacknowledged sent data for this long drops the connection


def tilt_from_gravity(accel):
    """(roll, pitch) in degrees from the accelerometer, which at rest reads gravity: about (0, 0, -9.8) m/s² on
    this motor board when the robot is level. roll > 0: the right side down, pitch > 0: the front up
    (robot_link/panel.py). The IMU sits turned on the board: its x axis is across the robot, its y axis along it.
    Measured on the robot (2026-12-11): lifting the right side gives ax > 0, lifting the front gives ay < 0.
    None when the accelerometer reads nothing (no reports)."""
    ax, ay, az = accel
    if math.sqrt(ax * ax + ay * ay + az * az) < 1.0:
        return None
    roll = math.degrees(math.atan2(-ax, -az))
    pitch = math.degrees(math.atan2(-ay, math.hypot(ax, az)))
    return roll, pitch


def _configure_socket(connection) -> None:
    connection.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    # Linux-only options; guarded so the module still imports and runs elsewhere
    for option, value in (('TCP_KEEPIDLE', _KEEPALIVE_IDLE),
                          ('TCP_KEEPINTVL', _KEEPALIVE_INTERVAL),
                          ('TCP_KEEPCNT', _KEEPALIVE_COUNT),
                          ('TCP_USER_TIMEOUT', _USER_TIMEOUT_MS)):
        if hasattr(socket, option):
            try:
                connection.setsockopt(socket.IPPROTO_TCP, getattr(socket, option), value)
            except OSError:
                pass
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


class PanelConnection:
    """One connected panel: a sender thread (status + command results) and a receiver thread (commands)."""

    def __init__(self, server, connection, address, number: int):
        self.server = server
        self.connection = connection
        self.address = address
        self.number = number
        self.verbose = server.verbose
        # command results waiting to be sent; only the sender thread writes to the socket
        self.results = queue.Queue()
        self._closed = threading.Event()
        self._seq = 0

    def start(self) -> None:
        threading.Thread(target=self.sender, name=f'panel_sender_{self.number}', daemon=True).start()
        threading.Thread(target=self.receiver, name=f'panel_receiver_{self.number}', daemon=True).start()

    @property
    def is_closed(self) -> bool:
        return self._closed.is_set()

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        try:
            self.connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.connection.close()
        except OSError:
            pass
        if self.verbose >= 1:
            print(f'Panel {self.address} disconnected.')

    def post_result(self, command_id, command: str, ok: bool, error: str = None) -> None:
        self.results.put({'id': command_id, 'command': command, 'ok': ok, 'error': error, 'data': None})

    def sender(self) -> None:
        next_status = time.monotonic()
        try:
            while not self._closed.is_set():
                timeout = max(0.0, next_status - time.monotonic())
                try:
                    result = self.results.get(timeout=timeout)
                    protocol.send_command(self.connection, panel.MSG_COMMAND_RESULT, result)
                    continue
                except queue.Empty:
                    pass
                self._seq += 1
                protocol.send_command(self.connection, panel.MSG_STATUS, self.server.build_status(seq=self._seq))
                next_status += self.server.status_interval
                # after a long stall (e.g. a slow status read) do not burst to catch up
                next_status = max(next_status, time.monotonic())
        except OSError as e:
            if not self._closed.is_set() and self.verbose >= 1:
                print(f'Panel {self.address} send failed: {e}')
        except Exception as e:
            print_exception(exception=e, message='Panel sender error')
        finally:
            self.close()

    def receiver(self) -> None:
        try:
            while not self._closed.is_set():
                message = protocol.recv_command(self.connection)
                if message is None:
                    break
                self.server.handle_command(connection=self, name=message['name'], command_args=message['args'])
        except OSError as e:
            if not self._closed.is_set() and self.verbose >= 1:
                print(f'Panel {self.address} receive failed: {e}')
        except Exception as e:
            print_exception(exception=e, message='Panel receiver error')
        finally:
            self.close()


class PanelServer:
    # seconds after which the last lidar obstacles are no longer reported: every listener publishes several times a
    # second while it runs
    LIDAR_MAX_AGE = 2.0

    def __init__(self, robot_head, robot_body, internal_light=None, ethernet_server=None, **kwargs):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'panel_server.yaml', **kwargs)
        self.enabled = parameters['enabled']
        self.verbose = parameters['verbose']
        self.host = parameters['host']
        self.port = parameters['port']
        self.status_interval = parameters['status_interval']
        self.retry_interval = parameters['retry_interval']

        self.robot_head = robot_head
        self.robot_body = robot_body
        self.internal_light = internal_light
        # to report whether the Jetson command link is connected; may be None
        self.ethernet_server = ethernet_server

        self.is_active = False
        self.socket = None
        self.connections = []
        self.connection_counter = 0
        self._commands = queue.Queue()
        try:
            self._app_start_time = psutil.Process().create_time()
        except Exception:
            self._app_start_time = time.time()

        # the whitelist: command name -> function run on the worker thread. STOP is handled separately.
        self._handlers = {
            panel.CMD_NEXT_MODE: robot_head.next_mode,
            panel.CMD_NEXT_SUB_MODE: robot_head.next_sub_mode,
            panel.CMD_NEXT_TARGET: robot_head.next_target,
            panel.CMD_PREVIOUS_TARGET: robot_head.previous_target,
            panel.CMD_NEXT_VISION_MODEL: robot_head.next_vision_model,
            panel.CMD_PREVIOUS_VISION_MODEL: robot_head.previous_vision_model,
            panel.CMD_SPEED_UP: robot_head.increase_speed_coefficient,
            panel.CMD_SPEED_DOWN: robot_head.decrease_speed_coefficient,
            panel.CMD_TOGGLE_HEADLIGHT: self._toggle_headlight,
            panel.CMD_NEXT_LIGHT_EFFECT: self._next_light_effect,
            panel.CMD_LIGHTS_OFF: self._lights_off,
            panel.CMD_TOGGLE_LIDAR: robot_head.toggle_lidar_listener,
            panel.CMD_TOGGLE_HOTSPOT: robot_head.toggle_hotspot,
            panel.CMD_TOGGLE_ROS2: robot_head.toggle_ros2_vr_connection,
            panel.CMD_DRAFT_LOOK: self._draft_look,
            panel.CMD_DRAFT_NEW: self._draft_new,
            panel.CMD_DRAFT_UNDO: lambda: self._to_drafting(drafting.CMD_DRAFT_UNDO),
            panel.CMD_DRAFT_MORE_PLAYERS: lambda: self._to_drafting(drafting.CMD_DRAFT_PLAYERS, {'change': 1}),
            panel.CMD_DRAFT_FEWER_PLAYERS: lambda: self._to_drafting(drafting.CMD_DRAFT_PLAYERS, {'change': -1}),
        }
        missing = set(panel.COMMANDS) - set(self._handlers) - {panel.CMD_STOP}
        assert not missing, f'panel commands without a handler: {sorted(missing)}'

    # ------------------------------------------------------------------ lifecycle

    def start(self) -> None:
        if not self.enabled:
            if self.verbose >= 1:
                print('Panel server disabled (enabled=False).')
            return
        self.is_active = True
        threading.Thread(target=self._accept_loop, name='panel_server', daemon=True).start()
        threading.Thread(target=self._command_worker, name='panel_command_worker', daemon=True).start()

    def stop(self) -> None:
        self.is_active = False
        for connection in list(self.connections):
            connection.close()
        if self.socket is not None:
            try:
                self.socket.close()
            except OSError:
                pass

    def _listen(self) -> bool:
        while self.is_active:
            try:
                server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server_socket.bind((self.host, self.port))
                server_socket.listen()
                self.socket = server_socket
                if self.verbose >= 1:
                    print(f'Panel server listening on {self.host}:{self.port}')
                return True
            except OSError as e:
                thread_health.record_exception(exception=e, message=f'Panel server could not bind {self.host}:{self.port}')
                if self.verbose >= 1:
                    print(f'Panel server could not bind {self.host}:{self.port} ({e}). '
                          f'Retrying in {self.retry_interval}s...')
                time.sleep(self.retry_interval)
        return False

    def _accept_loop(self) -> None:
        thread_health.register()
        try:
            if not self._listen():
                thread_health.mark_stopped(reason='panel server stopped')
                return
            while self.is_active:
                connection, address = self.socket.accept()
                thread_health.beat()
                _configure_socket(connection)
                self.connection_counter += 1
                if self.verbose >= 1:
                    print(f'Panel connected from {address}')
                handler = PanelConnection(server=self, connection=connection, address=address,
                                          number=self.connection_counter)
                self.connections = [c for c in self.connections if not c.is_closed] + [handler]
                handler.start()
            thread_health.mark_stopped(reason='panel server stopped')
        except Exception as e:
            if not self.is_active:
                thread_health.mark_stopped(reason='panel server stopped')
            else:
                thread_health.report_exception(exception=e, message='Panel server error')

    # ------------------------------------------------------------------ commands

    def handle_command(self, connection: PanelConnection, name, command_args) -> None:
        """Called by a receiver thread for every command. Never blocks on another command."""
        command_id = command_args.get('id') if isinstance(command_args, dict) else None
        self.robot_head.note_command()
        if name == panel.CMD_STOP:
            self._run(connection=connection, command_id=command_id, name=name, function=self._stop)
        elif name in self._handlers:
            self._commands.put((connection, command_id, name))
        else:
            if self.verbose >= 1:
                print(f'Panel: unknown command "{name}" ignored.')
            connection.post_result(command_id=command_id, command=name, ok=False, error='unknown command')

    def _run(self, connection: PanelConnection, command_id, name: str, function) -> None:
        if self.verbose >= 1:
            print(f'Panel command: {name}')
        try:
            function()
            connection.post_result(command_id=command_id, command=name, ok=True)
        except Exception as e:
            # recorded on the worker's row even when STOP fails on a receiver thread: the per-connection
            # threads are short-lived and not tracked
            thread_health.report_exception(exception=e, message=f'Panel command "{name}" failed',
                                           name='panel_command_worker')
            connection.post_result(command_id=command_id, command=name, ok=False,
                                   error=f'{type(e).__name__}: {e}')

    def _command_worker(self) -> None:
        """Runs the queued commands one at a time. Beats while idle, so a command stuck for long shows up in
        the thread health (warn/error thresholds in configs/thread_health.yaml)."""
        thread_health.register()
        while True:
            thread_health.beat()
            try:
                connection, command_id, name = self._commands.get(timeout=1.0)
            except queue.Empty:
                continue
            # run it even if the panel that sent it has disconnected since: the user pressed the button
            self._run(connection=connection, command_id=command_id, name=name, function=self._handlers[name])

    def _stop(self) -> None:
        """Wheels to zero, programmed (voice) moves cancelled, and back to the user-controlled mode, otherwise
        the vision agent would restart the wheels on its next cycle. The arm is not touched."""
        head = self.robot_head
        head.set_movement(speed_x=0, speed_y=0, speed_z=0)
        # straight to the motors too: the controller loop only applies robot_head speeds while a controller
        # is connected and the mode is user-controlled
        self.robot_body.set_car_motion(v_x=0, v_y=0, v_z=0)
        # straight there, without passing through the modes in between. Not when the robot is already in it:
        # set_mode would also reset the sub-mode to wheels (an arm sub-mode stays)
        with head.state_lock:
            if head.robot_mode != gc.MODE_USER_CONTROLLED:
                head.set_mode(gc.MODE_USER_CONTROLLED)
        head.set_movement(speed_x=0, speed_y=0, speed_z=0)
        self.robot_body.set_car_motion(v_x=0, v_y=0, v_z=0)

    def _toggle_headlight(self) -> None:
        if self.robot_head.headlight is None:
            raise RuntimeError('headlight not available')
        self.robot_head.toggle_headlight()

    def _next_light_effect(self) -> None:
        if self.internal_light is None:
            raise RuntimeError('internal light not available')
        self.internal_light.next_light_effect()

    def _lights_off(self) -> None:
        if self.internal_light is None:
            raise RuntimeError('internal light not available')
        self.internal_light.stop()

    def _draft_look(self) -> None:
        """The panel's "look and choose", for the Jetson, which captures the mat and recognises the cards
        (robot_link.drafting)."""
        self._to_drafting(drafting.CMD_DRAFT_LOOK)

    def _draft_new(self) -> None:
        """The panel's "new draft", for the Jetson, which keeps the draft: its pool emptied, the next look pack 1,
        pick 1 (robot_link.drafting)."""
        self._to_drafting(drafting.CMD_DRAFT_NEW)

    def _to_drafting(self, name: str, command_args=None) -> None:
        """A drafting command forwarded to the Jetson. Refused here rather than there, so the panel's command result
        says why nothing happens."""
        if self.robot_head.robot_sub_mode != gc.SUB_MODE_DRAFTING:
            raise RuntimeError('not in the drafting sub-mode')
        if not self._jetson_command_link():
            raise RuntimeError('the Jetson is not connected')
        self.ethernet_server.send_command(name, command_args)

    # ------------------------------------------------------------------ status

    def build_status(self, seq: int) -> dict:
        """The status message args (layout in robot_link/panel.py). Each value is read on its own, so one
        unreadable value becomes None instead of losing the whole message."""
        head = self.robot_head
        now = time.monotonic()

        def read(getter):
            try:
                return getter()
            except Exception:
                return None

        def item(sequence, position):
            return sequence[position] if sequence else None

        battery_voltage, battery_percent = read(self.robot_body.battery.read) or (None, None)
        robot = {
            'mode': read(lambda: head.robot_mode),
            'sub_mode': read(lambda: head.robot_sub_mode),
            'modes': read(lambda: list(head.robot_mode_list)),
            'target': read(lambda: item(head.tracking_target_list, head.tracking_target_pos)),
            'targets': read(lambda: list(head.tracking_target_list)),
            'vision_model': read(lambda: item(head.vision_model_list, head.vision_model_pos)),
            'vision_models': read(lambda: list(head.vision_model_list)),
            'speed_coefficient': read(lambda: round(head.speed_coefficient, 2)),
            'battery_voltage': None if battery_voltage is None else round(battery_voltage, 2),
            'battery_percent': battery_percent,
            'connected_controllers': read(lambda: head.connected_controllers),
            'ros2_vr': read(lambda: head.ros2_vr_connection_status),
            'lidar_listener': read(lambda: head.lidar_listener_status),
            'hotspot': read(lambda: head.hotspot_status),
            'headlight_on': read(lambda: head.headlight.is_on if head.headlight is not None else None),
            'internal_light_effect': read(lambda: self.internal_light.current_state),
            'voice_session_active': read(lambda: head.voice_session_active),
            'voice_session_source': read(lambda: head.voice_session_source),
            'jetson_command_link': read(self._jetson_command_link),
            # what the panel's face and HUD react to
            'seconds_since_command': read(lambda: None if head.last_command_time is None
                                          else round(now - head.last_command_time, 1)),
            'moving': read(lambda: any(abs(speed) > 0.01 for speed in self.robot_body.get_motion_data())),
            'obstacle_stop': read(lambda: bool(head.obstacle_stop)),
            'vision': read(lambda: self._vision(now)),
            'target_reached_count': read(lambda: head.target_reached_count),
            'attitude': read(self._attitude),
            'lidar': read(lambda: self._lidar(now)),
        }
        threads = read(thread_health.snapshot) or []
        summary = {}
        for row in threads:
            summary[row['state']] = summary.get(row['state'], 0) + 1
        return {
            'seq': seq,
            'time': time.time(),
            'uptime': round(time.time() - self._app_start_time, 1),
            'robot': robot,
            'threads': threads,
            'threads_summary': summary,
        }

    def _vision(self, now: float):
        """The last detection of the vision sub-mode with its age, None outside it."""
        detection = self.robot_head.vision_detection
        if detection is None or self.robot_head.robot_sub_mode != gc.SUB_MODE_VISION:
            return None
        report = {key: value for key, value in detection.items() if key != 'time'}
        report['age'] = round(max(0.0, now - detection['time']), 2)
        return report

    def _attitude(self) -> dict:
        roll, pitch, yaw = self.robot_body.get_imu_attitude_data()
        if roll == 0 and pitch == 0:
            # this motor board's firmware works out only the yaw (integrating the gyro: it drifts, ~15°/min); its
            # roll and pitch stay at exactly 0. They come from gravity instead (jumpy while the wheels accelerate).
            tilt = tilt_from_gravity(self.robot_body.get_accelerometer_data())
            if tilt is not None:
                roll, pitch = tilt
        return {'roll': round(roll, 1), 'pitch': round(pitch, 1), 'yaw': round(yaw, 1)}

    def _lidar(self, now: float):
        """The lidar's obstacles by sector, None when no listener has reported for LIDAR_MAX_AGE seconds (they all
        stop when the lidar is switched off)."""
        snapshot = self.robot_head.lidar_snapshot
        if snapshot is None or now - snapshot['time'] > self.LIDAR_MAX_AGE:
            return None
        return {key: value for key, value in snapshot.items() if key != 'time'}

    def _jetson_command_link(self):
        if self.ethernet_server is None:
            return None
        return any(handler.connection is not None for handler in self.ethernet_server.active_connections)
