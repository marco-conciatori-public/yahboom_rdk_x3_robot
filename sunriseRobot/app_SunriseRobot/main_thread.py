import time
import rclpy
import warnings
import threading
import Hobot.GPIO as GPIO

import args
import utils
import app_shutdown
import thread_health
import global_constants as gc
from robot_body import RobotBody
from robot_head import RobotHead
from gpio.led_3_pin import Led3Pin
from gpio.robot_buttons import RobotButtons
from physical_accessories.arm import Arm
from physical_accessories.oled import Oled
from physical_accessories.light import Light
from physical_accessories.headlight import Headlight
from controllers.ps2_controller import PS2Controller
from controllers.controller_loop import ControllerLoop
from controllers.adapters import HoldWatcher, SharedCooldowns
from controllers import inputs
from controllers.bindings import Bindings, gamepad_layout, quest_layout, robot_buttons_layout
from controllers.meta_quest_3_controller import MetaQuest3Controller
from ros2 import ros2_processes
from ros2.vr_audio_publisher import VrAudioPublisher
from ros2.vr_audio_subscriber import VrAudioSubscriber
from ros2.tts_to_app_publisher import TtsToAppPublisher
from ethernet_connection.ethernet_server import EthernetServer
from ethernet_connection.audio_bridge_server import AudioBridgeServer
from ethernet_connection.panel_server import PanelServer


def main_loop(**kwargs):
    parameters = args.import_args(
        yaml_path=gc.CONFIG_FOLDER_PATH + 'main_thread.yaml',
        read_from_command_line=True,
        **kwargs,
    )
    if parameters['gui_mode']:
        print('Running in GUI mode')
    # stop cleanly on systemctl stop / restart and Ctrl+C: run the cleanups registered with app_shutdown.register
    app_shutdown.install()
    # the ROS2 launch processes are in their own process groups, so a terminal's Ctrl+C does not reach them
    app_shutdown.register('ROS2 processes', ros2_processes.stop_all)
    # else:
    #     parameters['verbose'] = 0  # disable verbose output in non-GUI mode
    # logs thread state changes (ok/warning/error/stopped) to the journal; the touch panel will read the same data
    thread_health.start_monitor()
    robot_body = RobotBody(com=parameters['com'], baud_rate=parameters['baud_rate'], verbose=parameters['verbose'])
    robot_body.create_receive_threading()
    time.sleep(0.2)  # wait for the robot body to initialize

    # LIGHTS
    internal_light = Light(verbose=parameters['verbose'])
    led_3_pin = Led3Pin(red_power_cable=gc.RED_CABLE_01, green_power_cable=gc.GREEN_CABLE_01)
    # external COB LED strip, to illuminate the scene for the camera in low light
    try:
        headlight = Headlight(pin=gc.HEADLIGHT_PIN, verbose=parameters['verbose'])
    except Exception as e:
        utils.print_exception(exception=e, message='Headlight error')
        headlight = None

    robot_head = RobotHead(
        robot_body=robot_body,
        internal_light=internal_light,
        led_3_pin=led_3_pin,
        headlight=headlight,
        gui_mode=parameters['gui_mode'],
        verbose=parameters['verbose'],
    )

    # leave the robot dark and still when the app stops: nothing else resets the motors and lights (the motor board
    # keeps its last speed for good; crashes and kills are covered by stop_motors.py, run by systemd). Run newest
    # first, so the motors stop before the slower I2C lights go off.
    app_shutdown.register('internal lights', internal_light.stop)
    app_shutdown.register('status LED', lambda: led_3_pin.set_color(gc.POWER_OFF))
    if headlight is not None:
        app_shutdown.register('headlight', headlight.turn_off)

    # ARM
    try:
        arm = Arm(robot_head=robot_head, robot_body=robot_body, verbose=parameters['verbose'])
    except Exception as e:
        utils.print_exception(exception=e, message='Arm error')
        arm = None

    def power_off_cleanup():
        # only when the whole robot is going down (shutdown from the panel or the body buttons, poweroff, reboot),
        # not on a restart of the app: the beep says it is shutting down, and the arm is folded so it does not
        # drop when the battery is switched off and the servos let go
        if not app_shutdown.system_is_going_down():
            return
        print('\tSystem going down: beep and fold the arm', flush=True)
        robot_body.set_beep(gc.LONG_BEEP)
        if arm is not None:
            arm.fold_and_wait()
    app_shutdown.register('power-off', power_off_cleanup)

    def stop_motors():
        # the target speed too, or the controller loop would resend the old one within 20 ms
        robot_head.set_movement(speed_x=0, speed_y=0, speed_z=0)
        robot_body.set_car_motion(v_x=0, v_y=0, v_z=0)
    # registered after power-off, so it runs before it: the wheels stop at once, not after the arm has folded
    app_shutdown.register('motors', stop_motors)

    # CONTROLLER
    # long presses: started by the controller threads, timed by the controller loop
    hold_watcher = HoldWatcher(robot_head=robot_head)
    # cooldowns (lidar toggle, arm rigid) are per action and shared by all the controllers
    cooldowns = SharedCooldowns()
    controller_loop_kwargs = {
        'robot_body': robot_body,
        'robot_head': robot_head,
        'arm': arm,
        'hold_watcher': hold_watcher,
        'verbose': parameters['verbose'],
    }
    thread_controller_loop = threading.Thread(
        target=task_controller_loop,
        name='task_controller_loop',
        kwargs=controller_loop_kwargs,
    )
    thread_controller_loop.start()

    ps2_controller_kwargs = {
        'controller_id': parameters['controller_id'],
        'robot_head': robot_head,
        'robot_body': robot_body,
        'arm': arm,
        'hold_watcher': hold_watcher,
        'cooldowns': cooldowns,
        'verbose': parameters['verbose'],
    }
    thread_ps2_controller = threading.Thread(
        target=task_ps2_controller,
        name='task_ps2_controller',
        kwargs=ps2_controller_kwargs,
    )
    thread_ps2_controller.start()

    vr_controller_kwargs = {
        'controller_id': parameters['controller_id'] + 1,
        'robot_head': robot_head,
        'robot_body': robot_body,
        'arm': arm,
        'hold_watcher': hold_watcher,
        'cooldowns': cooldowns,
        'verbose': parameters['verbose'],
    }
    thread_vr_controller = threading.Thread(
        target=task_vr_controller,
        name='task_vr_controller',
        kwargs=vr_controller_kwargs,
    )
    thread_vr_controller.start()

    # THE TWO PUSH BUTTONS ON THE ROBOT'S BODY: one more controller, with its own layout
    # (controllers/bindings.robot_buttons_layout: blue = hotspot / ROS2 VR, red = next mode / GUI)
    robot_buttons_kwargs = {
        'robot_head': robot_head,
        'robot_body': robot_body,
        'arm': arm,
        'hold_watcher': hold_watcher,
        'cooldowns': cooldowns,
        'verbose': parameters['verbose'],
    }
    thread_robot_buttons = threading.Thread(
        target=task_robot_buttons,
        name='task_robot_buttons',
        kwargs=robot_buttons_kwargs,
    )
    thread_robot_buttons.start()

    audio_from_vr_kwargs = {
        'robot_head': robot_head,
        'verbose': parameters['verbose'],
    }
    thread_audio_from_vr = threading.Thread(
        target=task_audio_from_vr,
        name='task_audio_from_vr',
        kwargs=audio_from_vr_kwargs,
    )
    thread_audio_from_vr.start()

    audio_from_robot_kwargs = {
        'robot_head': robot_head,
        'verbose': parameters['verbose'],
    }
    thread_audio_from_robot = threading.Thread(
        target=task_audio_from_robot,
        name='task_audio_from_robot',
        kwargs=audio_from_robot_kwargs,
    )
    thread_audio_from_robot.start()

    audio_to_app_kwargs = {
        'robot_head': robot_head,
        'verbose': parameters['verbose'],
    }
    thread_audio_to_app = threading.Thread(
        target=task_audio_to_app,
        name='task_audio_to_app',
        kwargs=audio_to_app_kwargs,
    )
    thread_audio_to_app.start()

    # Oled SCREEN
    screen_kwargs = {
        'robot_body': robot_body,
        'robot_head': robot_head,
        'verbose': parameters['verbose'],
    }
    # "daemon = True" means that when this is the only thread running, (or when only other daemonic threads remain)
    # the containing thread (the main) will exit. The oled screen is daemonic, if there are no more controller and/or
    # vision_agent left, then the main can stop.
    thread_screen = threading.Thread(target=task_screen, name='task_screen', kwargs=screen_kwargs, daemon=True)
    thread_screen.start()

    # VISION AGENT
    vision_agent_kwargs = {
        'robot_body': robot_body,
        'robot_head': robot_head,
        'camera_type': parameters['camera_type'],
        'verbose': parameters['verbose'],
    }
    thread_vision_agent = threading.Thread(
        target=task_vision_agent,
        name='task_vision_agent',
        kwargs=vision_agent_kwargs,
    )
    thread_vision_agent.start()

    # SOUND AGENT
    # sound_agent_kwargs = {
    #     'robot_body': robot_body,
    #     'robot_head': robot_head,
    #     'verbose': parameters['verbose'],
    # }
    # thread_sound_agent = threading.Thread(
    #     target=task_sound_agent,
    #     name='task_sound_agent',
    #     kwargs=sound_agent_kwargs,
    # )
    # thread_sound_agent.start()

    # execute the start callbacks for the initial robot mode
    if robot_head.robot_mode in robot_head.mode_start_callbacks:
        for callback in robot_head.mode_start_callbacks[robot_head.robot_mode]:
            callback()
    # execute the start callbacks for the initial robot sub mode
    if robot_head.robot_sub_mode is not None:
        if robot_head.robot_sub_mode in robot_head.sub_mode_start_callbacks:
            for callback in robot_head.sub_mode_start_callbacks[robot_head.robot_sub_mode]:
                callback()

    ethernet_server = None
    try:
        ethernet_server = EthernetServer(
            robot_head=robot_head,
            robot_body=robot_body,
            arm=arm,
            light=internal_light,
            verbose=parameters['verbose'],
        )
        ethernet_server.start()
    except Exception as e:
        utils.print_exception(exception=e, message='Ethernet server error')

    # intra-robot audio bridge to the Jetson Nano: streams the ReSpeaker microphone (processed channel + VAD)
    # out to the Jetson, and plays the Jetson's TTS audio back through the ReSpeaker speakers.
    try:
        audio_bridge_server = AudioBridgeServer(robot_head=robot_head, verbose=parameters['verbose'])
        audio_bridge_server.start()
    except Exception as e:
        utils.print_exception(exception=e, message='Audio bridge server error')

    # touch panel endpoint (the panel runs on the Jetson): status out every 0.5 s, whitelisted commands in
    try:
        panel_server = PanelServer(
            robot_head=robot_head,
            robot_body=robot_body,
            internal_light=internal_light,
            ethernet_server=ethernet_server,
        )
        panel_server.start()
    except Exception as e:
        utils.print_exception(exception=e, message='Panel server error')

    # notify the robot is ready
    robot_body.set_beep(gc.SHORT_BEEP)


# USB wireless gamepad
def task_ps2_controller(**kwargs):
    thread_health.register()
    try:
        bindings = Bindings(
            robot_head=kwargs['robot_head'],
            robot_body=kwargs['robot_body'],
            arm=kwargs['arm'],
            hold_watcher=kwargs['hold_watcher'],
            cooldowns=kwargs['cooldowns'],
            layout=gamepad_layout,
            verbose=kwargs['verbose'],
        )
        ps2_controller = PS2Controller(
            bindings=bindings,
            controller_id=kwargs['controller_id'],
            verbose=kwargs['verbose'],
        )
        while True:
            thread_health.beat()
            state = ps2_controller.event_listener()
            time.sleep(0.01)
            if state != gc.STATE_OK:
                if state == gc.STATE_KEY_BREAK:
                    thread_health.mark_stopped(reason='keyboard interrupt')
                    break
                time.sleep(1)
                ps2_controller.reconnect()

    except Exception as e:
        thread_health.report_exception(exception=e, message='PS2 Controller error')


# VR controllers
def task_vr_controller(**kwargs):
    thread_health.register()
    try:
        bindings = Bindings(
            robot_head=kwargs['robot_head'],
            robot_body=kwargs['robot_body'],
            arm=kwargs['arm'],
            hold_watcher=kwargs['hold_watcher'],
            cooldowns=kwargs['cooldowns'],
            layout=quest_layout,
            verbose=kwargs['verbose'],
        )
        meta_quest_3_controller = None
        while True:
            thread_health.beat()
            if meta_quest_3_controller is None:
                if kwargs['robot_head'].ros2_vr_connection_status == 'active':
                    meta_quest_3_controller = MetaQuest3Controller(
                        bindings=bindings,
                        # differentiate this VR controller from the main one
                        controller_id=kwargs['controller_id'],
                        verbose=kwargs['verbose'],
                    )
                    time.sleep(0.5)
            else:  # meta_quest_3_controller is not None
                if kwargs['robot_head'].ros2_vr_connection_status == 'active':
                    meta_quest_3_controller.event_listener()
                elif kwargs['robot_head'].ros2_vr_connection_status == 'inactive':
                    del meta_quest_3_controller
                    meta_quest_3_controller = None
                    time.sleep(0.5)
            time.sleep(0.01)

    except Exception as e:
        thread_health.report_exception(exception=e, message='VR Controller error')


def task_controller_loop(**kwargs):
    thread_health.register()
    try:
        controller_loop = ControllerLoop(**kwargs)
        while True:
            thread_health.beat()
            controller_loop.update_robot_loop()
    except Exception as e:
        thread_health.report_exception(exception=e, message='Controller loop error')


def task_vision_agent(**kwargs):
    thread_health.register()
    robot_head = kwargs['robot_head']
    try:
        robot_head.robot_mode_list.append(gc.MODE_AUTONOMOUS_VISION)
        if kwargs['camera_type'] == 'internal':
            from vision.vision_agent import VisionAgent
        elif kwargs['camera_type'] == 'usb_v1':
            try:
                from vision.vision_agent_usb_camera_v1 import VisionAgent
            except:
                warnings.warn(f'Could not find camera {kwargs["camera_type"]}. Switching to internal camera...')
                kwargs['camera_type'] = 'internal'
                from vision.vision_agent import VisionAgent
        elif kwargs['camera_type'] == 'usb_v2':
            try:
                from vision.vision_agent_usb_camera_v2 import VisionAgent
            except:
                warnings.warn(f'Could not find camera {kwargs["camera_type"]}. Switching to internal camera...')
                kwargs['camera_type'] = 'internal'
                from vision.vision_agent import VisionAgent
        else:
            raise ValueError(f'Unknown camera_type: {kwargs["camera_type"]}')
        vision_agent = VisionAgent(**kwargs)
        while True:
            thread_health.beat()
            vision_agent.autonomous_behavior()
    except Exception as e:
        thread_health.report_exception(exception=e, message='Vision agent error')
        # goes through robot_head so the removal is serialized with next_mode(), which reads an index into
        # robot_mode_list and then indexes back into it (a removal landing between the two raises IndexError)
        robot_head.remove_mode(mode=gc.MODE_AUTONOMOUS_VISION)


# def task_sound_agent(**kwargs):
#     robot_head = kwargs['robot_head']
#     try:
#         robot_head.robot_mode_list.append(gc.MODE_AUTONOMOUS_SOUND)
#         sound_agent = SoundAgent(**kwargs)
#         while True:
#             sound_agent.autonomous_behavior()
#     except Exception as e:
#         utils.print_exception(exception=e, message='Sound agent error')
#         robot_head.remove_mode(mode=gc.MODE_AUTONOMOUS_SOUND)


# Audio from VR
def task_audio_from_vr(**kwargs):
    thread_health.register()
    try:
        if not rclpy.ok():
            rclpy.init()
        meta_quest_3_audio_receiver = None
        while True:
            thread_health.beat()
            if meta_quest_3_audio_receiver is None and kwargs['robot_head'].ros2_vr_connection_status == 'active':
                meta_quest_3_audio_receiver = VrAudioSubscriber(
                    robot_head=kwargs['robot_head'], verbose=kwargs['verbose'])
                time.sleep(0.5)
            elif (meta_quest_3_audio_receiver is not None
                  and kwargs['robot_head'].ros2_vr_connection_status == 'inactive'):
                meta_quest_3_audio_receiver.destroy()
                meta_quest_3_audio_receiver = None
                time.sleep(0.5)
            elif meta_quest_3_audio_receiver is not None:
                rclpy.spin_once(meta_quest_3_audio_receiver, timeout_sec=0.05)
            else:
                time.sleep(0.05)
    except Exception as e:
        thread_health.report_exception(exception=e, message='Audio from VR error')


# Audio from Robot
def task_audio_from_robot(**kwargs):
    thread_health.register()
    try:
        if not rclpy.ok():
            rclpy.init()
        meta_quest_3_audio_sender = None
        while True:
            thread_health.beat()
            if meta_quest_3_audio_sender is None and kwargs['robot_head'].ros2_vr_connection_status == 'active':
                meta_quest_3_audio_sender = VrAudioPublisher(verbose=kwargs['verbose'])
                time.sleep(0.5)
            elif (meta_quest_3_audio_sender is not None
                  and kwargs['robot_head'].ros2_vr_connection_status == 'inactive'):
                meta_quest_3_audio_sender.destroy()
                meta_quest_3_audio_sender = None
                time.sleep(0.5)
            else:
                time.sleep(0.05)
    except Exception as e:
        thread_health.report_exception(exception=e, message='Audio from Robot error')


# TTS to app: publishes app-originated AI responses to the connected app (/audio_to_app) so the robot stays
# silent for them. Only meaningful while an app is connected (an app voice session requires the ROS2 VR link),
# so it is created and destroyed with the connection like the other VR audio nodes.
def task_audio_to_app(**kwargs):
    thread_health.register()
    try:
        if not rclpy.ok():
            rclpy.init()
        tts_to_app_publisher = None
        while True:
            thread_health.beat()
            if tts_to_app_publisher is None and kwargs['robot_head'].ros2_vr_connection_status == 'active':
                tts_to_app_publisher = TtsToAppPublisher(
                    robot_head=kwargs['robot_head'], verbose=kwargs['verbose'])
                time.sleep(0.5)
            elif (tts_to_app_publisher is not None
                  and kwargs['robot_head'].ros2_vr_connection_status == 'inactive'):
                tts_to_app_publisher.destroy()
                tts_to_app_publisher = None
                time.sleep(0.5)
            else:
                time.sleep(0.05)
    except Exception as e:
        thread_health.report_exception(exception=e, message='Audio to app error')


# the two push buttons on the robot's body
def task_robot_buttons(**kwargs):
    thread_health.register()
    try:
        bindings = Bindings(
            robot_head=kwargs['robot_head'],
            robot_body=kwargs['robot_body'],
            arm=kwargs['arm'],
            hold_watcher=kwargs['hold_watcher'],
            cooldowns=kwargs['cooldowns'],
            layout=robot_buttons_layout,
            verbose=kwargs['verbose'],
        )
        robot_buttons = RobotButtons(
            bindings=bindings,
            buttons={gc.BLUE_CABLE_01: inputs.BUTTON_ROBOT_BLUE, gc.RED_CABLE_02: inputs.BUTTON_ROBOT_RED},
            verbose=kwargs['verbose'],
        )
        robot_buttons.run()
    except Exception as e:
        thread_health.report_exception(exception=e, message='Robot buttons error')


# oled screen
def task_screen(**kwargs):
    thread_health.register()
    try:
        oled = Oled(**kwargs)
        # blank and switch off the screen when the app stops, instead of leaving the last status frozen on it
        app_shutdown.register('OLED', oled.close)
        # returns when the app stops, or at once if no screen is fitted; I2C errors are retried inside
        oled.run()
    except Exception as e:
        thread_health.report_exception(exception=e, message='OLED error')


if __name__ == '__main__':
    try:
        main_loop()
    except:
        GPIO.cleanup()
