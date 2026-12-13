import os
import subprocess
import sys
import time
import warnings
from multiprocessing.connection import Client

from hobot_vio import libsrcampy as camera_lib

import args
import utils
import global_constants as gc
from vision import bpu_worker
from vision.detector import YoloDetector
from vision.bpu_detector import BpuYoloDetector
from sound.sound_effects import SoundEffects
from ros2.lidar_listener import ThreadedLidarListener

# how frames get to the detector: this process reads the camera (stop -> look -> move), or the vision worker
# process owns camera and BPU and streams results (continuous tracking, see vision/bpu_worker.py)
STOP_AND_GO = 'stop_and_go'
CONTINUOUS = 'continuous'

# continuous tracking states (BPU models)
TRACKING = 'tracking'
TARGET_REACHED = 'target_reached'
TARGET_LOST = 'target_lost'
SEARCHING = 'searching'


class VisionAgent(object):
    def __init__(self, robot_body, robot_head, **kwargs):
        # general initialization
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'vision_agent.yaml', **kwargs)
        self.robot_body = robot_body
        self.robot_head = robot_head
        self.verbose = parameters['verbose']
        # when True, print a per-frame timing breakdown (camera grab + detector stages) to diagnose the
        # ~3 s vision latency. Passed down to the detector so its inference/NMS split is printed too.
        self.profile = parameters['profile']
        self.agent_active = False
        self.think_steps_if_no_target = parameters['think_steps_if_no_target']
        self.no_target_counter = 0

        # camera initialization
        self.camera_is_open = -1
        self.camera = camera_lib.Camera()
        self.video_capture_kwargs = parameters['video_capture_kwargs']
        self.frame_width = self.video_capture_kwargs['width']
        self.frame_height = self.video_capture_kwargs['height']

        # detectors, created on first use: YoloDetector (ultralytics: .pt, Coral .tflite) or BpuYoloDetector
        # (.bin, the RDK X3's own neural accelerator). The model in use can change at runtime.
        self.detector_kwargs = {
            'camera_image_size': (self.frame_width, self.frame_height),
            'verbose': self.verbose,
            'profile': self.profile,
        }
        self.detectors = {}
        self.save_images = parameters['save_images']

        # continuous tracking (BPU models): the robot keeps driving while it detects, a new motion command per frame
        self.continuous_tracking = parameters['continuous_tracking']
        self._pipeline = None
        self._worker = None
        self._worker_conn = None
        self._worker_request = None
        self._motion_active = False
        self._tracking_state = None
        self._last_seen_time = None
        self._last_seen_direction = 1  # +1 target last seen left of centre (turn left), -1 right

        # motion initialization
        self.steer_threshold_1 = parameters['steer_threshold_1']
        self.steer_threshold_2 = parameters['steer_threshold_2']
        self.angular_speed_range = parameters['angular_speed_range']
        self.speed_x = 0
        self.speed_z = 0
        self.move_duration = parameters['move_duration']

        # lidar initialization
        self.lidar_listener = None
        self.lidar_is_active = False
        self.lidar_parameters = args.import_args(
            yaml_path=gc.CONFIG_FOLDER_PATH + 'lidar_listener.yaml',
            verbose=self.verbose,
        )
        self.target_distance = self.lidar_parameters['response_dist']
        self.target_reached_distance = parameters['target_reached_distance']
        self.user_mode_on_target_reached = parameters['user_mode_on_target_reached']
        # "target reached" jingle on the speakers, buzzer pattern without them (configs/sound_effects.yaml)
        self.sound_effects = SoundEffects(robot_body=robot_body)

        # tri cable led
        self.led_3_pin = robot_head.led_3_pin
        self.use_led_3_pin = parameters['use_led_3_pin']

        # external headlight (RC LED light bar): turn it on automatically when the scene is dark
        headlight_parameters = args.import_args(
            yaml_path=gc.CONFIG_FOLDER_PATH + 'headlight.yaml',
            verbose=self.verbose,
        )
        self.headlight = robot_head.headlight
        self.auto_headlight = headlight_parameters['auto_in_vision_mode'] and self.headlight is not None
        self.auto_brightness_threshold = headlight_parameters['auto_brightness_threshold']
        self._auto_headlight_on = False
        # handed back the moment the sub-mode ends, not at this agent's next cycle: the drafting, the other
        # autonomous sub-mode, switches the headlight on as it starts, and a late hand-back would switch it off
        robot_head.add_sub_mode_callback(gc.SUB_MODE_VISION, self._hand_back_headlight, start=False)

    def set_zero_speed(self):
        self.speed_x = 0
        self.speed_z = 0
        self.robot_body.set_car_motion(0, 0, 0)
        self._motion_active = False

    def deactivate_agent(self):
        if self.verbose >= 1:
            print('Deactivating vision agent...')
        self.set_zero_speed()
        self.agent_active = False
        self._close_pipeline()
        self.robot_head.vision_detection = None

        # turn off tri cable led
        if self.use_led_3_pin:
            self.led_3_pin.set_color(gc.POWER_OFF)

        # normally handed back already, by the sub-mode's end callback
        self._hand_back_headlight()

        # destroy lidar listener
        if self.lidar_is_active:
            self.lidar_listener.delete_listener()
        self.lidar_is_active = False
        self.lidar_listener = None

    def activate_agent(self):
        # the camera is opened by the frame pipeline, chosen per step from the model in use (_use_pipeline)
        if self.verbose >= 1:
            print('Activating vision agent...')
        self.set_zero_speed()
        self._tracking_state = None
        self._last_seen_time = None
        self._last_seen_direction = 1
        self.agent_active = True
        self.led_3_pin.set_color(gc.POWER_OFF)

        # start lidar listener
        try:
            self.lidar_listener = ThreadedLidarListener(**self.lidar_parameters)
            self.target_distance = self.lidar_parameters['response_dist']
            self.lidar_is_active = True
        # if there is an error, run vision agent without lidar
        except Exception as e:
            utils.print_exception(exception=e, message='Failed to start lidar listener for Vision agent with error')
            self.lidar_is_active = False
            self.lidar_listener = None

    def get_detector(self, model_name: str):
        kind = 'bpu' if model_name.endswith('.bin') else 'ultralytics'
        if kind not in self.detectors:
            detector_class = BpuYoloDetector if kind == 'bpu' else YoloDetector
            self.detectors[kind] = detector_class(**self.detector_kwargs)
        return self.detectors[kind]

    def autonomous_behavior(self):
        if (self.robot_head.robot_mode == gc.MODE_AUTONOMOUS and
                self.robot_head.robot_sub_mode == gc.SUB_MODE_VISION):
            if not self.agent_active:
                self.activate_agent()
            model_name = self.robot_head.vision_model_list[self.robot_head.vision_model_pos]
            if self.continuous_tracking['enabled'] and model_name.endswith('.bin'):
                self._use_pipeline(CONTINUOUS)
                self.track_step(model_name=model_name)
            else:
                self._use_pipeline(STOP_AND_GO)
                self.detect_and_move()
        else:
            if self.agent_active:
                self.deactivate_agent()
                time.sleep(2)
            else:
                time.sleep(2)

    # stop -> observe -> think -> move for n seconds -> repeat until interrupted
    def detect_and_move(self) -> None:
        # show thinking light (red)
        if self.use_led_3_pin:
            self.led_3_pin.set_color(gc.RED)
        if self.verbose >= 3:
            start_thinking = time.time()
        self.set_zero_speed()

        if self.profile:
            grab_start = time.perf_counter()
        self.camera.get_img(2)
        self.camera.get_img(2)
        frame = self.camera.get_img(2)
        if self.profile:
            print(f'[profile] camera grab (3x get_img)={(time.perf_counter() - grab_start) * 1000:.0f} ms')
        if frame is None:
            if self.verbose >= 1:
                print('Frame is None.')
            time.sleep(0.5)
            return

        self._update_auto_headlight(frame)

        model_name = self.robot_head.vision_model_list[self.robot_head.vision_model_pos]
        target_info = self.get_detector(model_name).find_target(
            frame=frame,
            model_name=model_name,
            target_name=self.robot_head.tracking_target_list[self.robot_head.tracking_target_pos],
            save=self.save_images,
        )
        # target_info = {
        #     'num_targets': int,
        #     'highest_confidence': float [0, 1],
        #     'distance_from_center_x': float [-1, 1],
        #     'distance_from_center_y': float [-1, 1],
        # }
        self._publish_detection(target_info=target_info,
                                state='found' if target_info['num_targets'] > 0 else 'not_found',
                                detection_time=time.monotonic())
        if self.verbose >= 3:
            print(f'num_targets: {target_info["num_targets"]}')
        if target_info['num_targets'] > 0:
            # show target-found light (green)
            if self.use_led_3_pin:
                self.led_3_pin.set_color(gc.GREEN)
            self.no_target_counter = 0
            distance_from_center_x = target_info['distance_from_center_x']
            if self.verbose >= 3:
                print(f'X distance from img center: {distance_from_center_x}')

            # if the robot is almost aligned with the target (angle < steer_threshold_1)
            #     the robot will advance
            # if the robot is somewhat aligned with the target (steer_threshold_1 < angle < steer_threshold_2)
            #     the robot will steer AND advance
            # if the robot is not aligned with the target (angle > steer_threshold_2)
            #     the robot will steer
            # otherwise move forward
            if abs(distance_from_center_x) > self.steer_threshold_2:
                self.speed_x = 0
                self.speed_z = utils.x_displacement_to_angular_speed(
                    x_distance_from_img_center=distance_from_center_x,
                    steer_threshold=self.steer_threshold_2,
                    angular_speed_range=self.angular_speed_range,
                )

            elif self.steer_threshold_1 < abs(distance_from_center_x) < self.steer_threshold_2:
                self.speed_x = self.robot_head.speed_coefficient / 2
                self.speed_z = utils.x_displacement_to_angular_speed(
                    x_distance_from_img_center=distance_from_center_x,
                    steer_threshold=self.steer_threshold_1,
                    angular_speed_range=self.angular_speed_range,
                )

            else:
                self.speed_x = self.robot_head.speed_coefficient
                self.speed_z = 0

                if self.lidar_is_active:
                    self._update_target_distance()
                    if self.target_distance <= self.target_reached_distance:
                        # stop the robot
                        self.speed_x = 0
                        # target reached!
                        if self.verbose >= 1:
                            print(f'Target reached! ({int(self.target_distance * 100)} cm)')
                        if self.user_mode_on_target_reached:
                            self._return_to_user_mode()
                            return
                        if self.use_led_3_pin:
                            self.led_3_pin.set_color(gc.GREEN)
                        self.robot_head.target_reached_count += 1
                        self.sound_effects.play('target_reached')
                    if self.target_distance == self.lidar_parameters['response_dist']:
                        print(f'Target farther than {self.target_distance} m')
                    else:
                        print(f'Target distance: {int(self.target_distance * 100)} cm')

            if self.verbose >= 2:
                print(f'Forward: {self.speed_x}')
                print(f'Steer: {self.speed_z}')

        else:
            # show target-not-found/searching light (orange)
            if self.use_led_3_pin:
                self.led_3_pin.set_color(gc.ORANGE)

            self.speed_x = 0
            if self.no_target_counter < self.think_steps_if_no_target:
                self.no_target_counter += 1
                if self.verbose >= 2:
                    print('\nThink more before moving')
                time.sleep(0.1)
                return
            else:
                if self.verbose >= 2:
                    print('Searching...')
                self.speed_z = self.robot_head.speed_coefficient * 5
                self.no_target_counter = 0
                if self.verbose >= 3:
                    print(f'Forward: {self.speed_x}')
                    print(f'Steer: {self.speed_z}')
        if self.verbose >= 3:
            stop_thinking = time.time()
            print(f'thinking time: {round(stop_thinking - start_thinking, 3)}')

        # start_moving = time.time()
        self.robot_body.set_car_motion(self.speed_x, 0, self.speed_z)
        time.sleep(self.move_duration)
        # stop_moving = time.time()
        # print(f'moving time AI: {round(stop_moving - start_moving, 3)}')

    def _update_target_distance(self) -> None:
        # distance of what is straight ahead, from the lidar's front sectors (0 and -1);
        # response_dist (the lidar's range of interest) when nothing is there
        self.target_distance = self.lidar_parameters['response_dist']
        obstacles_by_sector, average_distance_by_sector = self.lidar_listener.get_obstacles_by_sector()
        if obstacles_by_sector is not None:
            self.robot_head.publish_lidar(obstacles_by_sector=obstacles_by_sector,
                                          average_distance_by_sector=average_distance_by_sector,
                                          sector_angle=self.lidar_listener.sector_angle,
                                          response_dist=self.lidar_listener.response_dist)
            if obstacles_by_sector[0]:
                self.target_distance = average_distance_by_sector[0]
            if obstacles_by_sector[-1]:
                self.target_distance = min(average_distance_by_sector[-1], self.target_distance)

    # continuous tracking: observe and move at the same time, one motion command per processed frame.
    # The vision worker process grabs frames and runs the detector; this only turns its results into motion.
    def track_step(self, model_name: str) -> None:
        try:
            self._track_step(model_name=model_name)
        except Exception:
            # e.g. the worker died: never leave the robot driving on its last command
            self.deactivate_agent()
            raise

    def _track_step(self, model_name: str) -> None:
        request = {
            'model_name': model_name,
            'target_name': self.robot_head.tracking_target_list[self.robot_head.tracking_target_pos],
            'save': self.save_images,
        }
        if request != self._worker_request:
            self._worker_conn.send(request)
            self._worker_request = request
        result = self._receive_latest_result(timeout=self.continuous_tracking['watchdog_timeout'])
        if result is None:
            # watchdog: no fresh detection (model loading, a stall), don't carry on with the last command
            if self._motion_active:
                if self.verbose >= 1:
                    print(f'Vision watchdog: no detection for {self.continuous_tracking["watchdog_timeout"]} s, '
                          f'motors stopped.')
                self._send_motion(speed_x=0, speed_z=0)
            return
        self._apply_auto_headlight(brightness=result['brightness'])

        target_info = result['target_info']
        frame_time = result['frame_time']
        now = time.monotonic()
        speed_x, speed_z, state = self._tracking_command(target_info=target_info, now=now)
        # frame_time is time.monotonic() in the worker process: the same clock, system-wide on Linux
        self._publish_detection(target_info=target_info, state=state, detection_time=frame_time)
        if self.verbose >= 2:
            print(f'[tracking] {state}  x={target_info["distance_from_center_x"]:+.2f}  '
                  f'forward={speed_x:.2f}  steer={speed_z:+.2f}  frame age={(now - frame_time) * 1000:.0f} ms')
        if state == TARGET_REACHED and self.user_mode_on_target_reached:
            if self.verbose >= 1:
                print(f'Target reached! ({int(self.target_distance * 100)} cm)')
            self._return_to_user_mode()
            return
        self._send_motion(speed_x=speed_x, speed_z=speed_z)
        self._set_tracking_state(state)

    def _tracking_command(self, target_info: dict, now: float) -> tuple:
        # proportional steering: the farther the target is from the image centre, the faster the robot turns,
        # and the slower it advances (turning only beyond turn_only_threshold)
        settings = self.continuous_tracking
        if target_info['num_targets'] > 0:
            x = target_info['distance_from_center_x']
            self._last_seen_time = now
            self._last_seen_direction = 1 if x >= 0 else -1
            if abs(x) <= settings['center_deadband']:
                speed_z = 0
            else:
                speed_z = utils.x_displacement_to_angular_speed(
                    x_distance_from_img_center=x,
                    steer_threshold=settings['center_deadband'],
                    angular_speed_range=settings['angular_speed_range'],
                )
            forward_fraction = max(0.0, 1 - abs(x) / settings['turn_only_threshold'])
            speed_x = self.robot_head.speed_coefficient * settings['forward_speed'] * forward_fraction
            state = TRACKING
            if self.lidar_is_active:
                self._update_target_distance()
                if self.target_distance <= self.target_reached_distance:
                    # something is close ahead: never drive into it, but it is the target only if the target is
                    # ahead too (otherwise keep turning toward the target)
                    speed_x = 0
                    if abs(x) <= settings['reached_threshold']:
                        state = TARGET_REACHED
            return speed_x, speed_z, state
        if self._last_seen_time is not None and now - self._last_seen_time < settings['lost_target_grace']:
            # just lost (often it left the frame on the side the robot was turning to): keep turning slowly that way
            return 0, self._last_seen_direction * settings['angular_speed_range'][0], TARGET_LOST
        return 0, self._last_seen_direction * settings['search_angular_speed'], SEARCHING

    def _set_tracking_state(self, state: str) -> None:
        if state == self._tracking_state:
            return
        self._tracking_state = state
        if self.verbose >= 1:
            print(f'Vision tracking: {state}')
        if self.use_led_3_pin:
            self.led_3_pin.set_color(gc.GREEN if state in (TRACKING, TARGET_REACHED) else gc.ORANGE)
        if state == TARGET_REACHED:
            if self.verbose >= 1:
                print(f'Target reached! ({int(self.target_distance * 100)} cm)')
            self.robot_head.target_reached_count += 1
            self.sound_effects.play('target_reached')

    def _return_to_user_mode(self) -> None:
        # the job is done: stop and hand the robot back to the user (wheels), with the "target reached" jingle
        # instead of the mode change beep. The next autonomous_behavior call sees the new mode and deactivates the
        # agent (camera / worker, lidar listener, headlight).
        self.set_zero_speed()
        if self.robot_head.set_mode(gc.MODE_USER_CONTROLLED, only_from=gc.MODE_AUTONOMOUS,
                                    only_from_sub_mode=gc.SUB_MODE_VISION, beep=None):
            self.robot_head.target_reached_count += 1
            self.sound_effects.play('target_reached')

    def _publish_detection(self, target_info: dict, state: str, detection_time: float) -> None:
        """The latest detection, for the touch panel (its eyes follow the target, its HUD shows it)."""
        self.robot_head.vision_detection = {
            'time': detection_time,
            'state': state,
            'num_targets': int(target_info['num_targets']),
            'confidence': round(float(target_info['highest_confidence']), 3),
            'target_x': round(float(target_info['distance_from_center_x']), 3),
            'target_y': round(float(target_info['distance_from_center_y']), 3),
        }

    def _send_motion(self, speed_x: float, speed_z: float) -> None:
        self.speed_x = speed_x
        self.speed_z = speed_z
        self.robot_body.set_car_motion(speed_x, 0, speed_z)
        self._motion_active = speed_x != 0 or speed_z != 0

    def _receive_latest_result(self, timeout: float):
        # newest result matching the current request, or None if none arrives within timeout; older results
        # still queued (or computed for a previous model/target) are skipped
        deadline = time.monotonic() + timeout
        latest = None
        try:
            while True:
                remaining = deadline - time.monotonic()
                if not self._worker_conn.poll(max(0.0, remaining) if latest is None else 0):
                    return latest
                message = self._worker_conn.recv()
                if message['type'] == 'error':
                    raise RuntimeError(f'Vision worker error: {message["message"]}')
                if (message['type'] == 'result' and message['model_name'] == self._worker_request['model_name']
                        and message['target_name'] == self._worker_request['target_name']):
                    latest = message
        except (EOFError, OSError) as e:
            raise RuntimeError('Vision worker process ended unexpectedly') from e

    # frame pipeline management: only one of the two can own the camera at a time
    def _use_pipeline(self, pipeline: str) -> None:
        if pipeline == self._pipeline:
            return
        self._close_pipeline()
        try:
            if pipeline == STOP_AND_GO:
                self._open_camera()
            else:
                self._start_worker()
        except Exception:
            # leave a clean state (motors stopped, lidar listener released) for whoever handles the error
            self.deactivate_agent()
            raise
        self._pipeline = pipeline

    def _close_pipeline(self) -> None:
        if self._pipeline == STOP_AND_GO:
            self._close_camera()
        elif self._pipeline == CONTINUOUS:
            self._stop_worker()
        self._pipeline = None

    def _open_camera(self) -> None:
        self.camera_is_open = self.camera.open_cam(**self.video_capture_kwargs)
        if self.camera_is_open != 0:
            warnings.warn('Failed to open camera.')
            raise Exception('Failed to open camera.')
        if self.verbose >= 2:
            print('Camera opened correctly.')

    def _close_camera(self) -> None:
        if self.camera_is_open == 0:
            self.camera_is_open = -1
            self.camera.close_cam()
            if self.verbose >= 2:
                print('Camera closed.')

    def _start_worker(self) -> None:
        socket_path = f'/tmp/robot_vision_worker_{os.getpid()}.sock'
        if os.path.exists(socket_path):
            os.remove(socket_path)
        if self.verbose >= 1:
            print('Starting vision worker process...')
        # stdout/stderr are inherited (and unbuffered, -u), so the worker's prints and errors reach the app log
        # as they happen
        self._worker = subprocess.Popen([sys.executable, '-u', bpu_worker.__file__, socket_path])
        deadline = time.monotonic() + 30
        while self._worker_conn is None:
            try:
                self._worker_conn = Client(socket_path, family='AF_UNIX', authkey=bpu_worker.AUTHKEY)
            except (FileNotFoundError, ConnectionRefusedError):
                if self._worker.poll() is not None or time.monotonic() > deadline:
                    self._stop_worker()
                    raise RuntimeError('Vision worker process did not start')
                time.sleep(0.1)
        self._worker_conn.send({'video_capture_kwargs': self.video_capture_kwargs,
                                'detector_kwargs': self.detector_kwargs})
        message = self._worker_conn.recv() if self._worker_conn.poll(30) else {'type': 'error', 'message': 'timeout'}
        if message['type'] != 'ready':
            self._stop_worker()
            raise RuntimeError(f'Vision worker failed to start: {message.get("message")}')
        self._worker_request = None
        if self.verbose >= 2:
            print(f'Vision worker running (pid {self._worker.pid}).')

    def _stop_worker(self) -> None:
        if self._worker_conn is not None:
            try:
                self._worker_conn.send(None)
            except OSError:
                pass
            self._worker_conn.close()
            self._worker_conn = None
        if self._worker is not None:
            try:
                self._worker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._worker.kill()
                self._worker.wait()
            self._worker = None
        self._worker_request = None

    def _update_auto_headlight(self, frame) -> None:
        self._apply_auto_headlight(brightness=utils.y_plane_mean_brightness(frame, self.frame_width,
                                                                            self.frame_height))

    def _apply_auto_headlight(self, brightness: float) -> None:
        # turn the external headlight on automatically when the scene is dark. Latched: once on it
        # stays on until the vision sub-mode ends (_hand_back_headlight), to avoid it flickering off as soon as
        # its own light brightens the view.
        if not self.auto_headlight or self._auto_headlight_on:
            return
        if brightness < self.auto_brightness_threshold:
            # under the mode lock, and only still in the vision sub-mode: a frame taken just before the switch to
            # the drafting must not leave this agent owning the light the drafting switched on
            with self.robot_head.state_lock:
                if self.robot_head.robot_sub_mode != gc.SUB_MODE_VISION or self.headlight.is_on:
                    return
                self.headlight.turn_on()
                self._auto_headlight_on = True
            if self.verbose >= 1:
                print(f'Dark scene (brightness {brightness:.0f} < {self.auto_brightness_threshold}); '
                      f'turning headlight on.')

    def _hand_back_headlight(self) -> None:
        """Turn off the headlight only if the automatic control turned it on (the vision sub-mode's end callback,
        so under the mode lock)."""
        with self.robot_head.state_lock:
            if self._auto_headlight_on:
                self.headlight.turn_off()
                self._auto_headlight_on = False

    def __del__(self):
        self.deactivate_agent()
