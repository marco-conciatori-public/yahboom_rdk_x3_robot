import functools
import time
import warnings
import numpy as np

import args
import utils
import global_constants as gc
from physical_accessories.arm_kinematics import ArmKinematics


class Arm:
    def __init__(self, robot_head, robot_body, **kwargs):
        self.robot_head = robot_head
        self.robot_body = robot_body
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'arm.yaml', **kwargs)
        self.verbose = parameters['verbose']

        # arm useful positions
        # VERTICAL_POSITION does not change the current gripper opening
        self.VERTICAL_POSITION = [90, 90, 90, 90, 90]
        # FOLDED_POSITION does not change the current gripper opening
        self.FOLDED_POSITION = [90, 180, 0, 0, 90]
        # FORWARD_POSITION also opens the gripper
        self.FORWARD_POSITION = [90, 45, 35, 35, 90, 90]

        # the only reading of the arm at start-up: toggle_rigid below uses it too
        arm_initial_angles = self.get_safe_arm_angle_list(clamped=True)
        if arm_initial_angles == [-1, -1, -1, -1, -1, -1]:
            raise Exception('The robotic arm is not connected. Mode "user_controlled (arm_fk)" and'
                            ' "user_controlled (arm_ik)" will not be available')

        self.is_rigid = False
        self.arm_speed_proportion_fk = parameters['arm_speed_proportion_fk']
        # arm servos
        self.servo_speed_list = [0, 0, 0, 0, 0, 0]
        # servo angles have to be in the range [0, 180], except for servo 4 which has range [0, 270]
        # all servos to 90 degrees means vertical position
        # during each loop iteration, the desired angle is updated by adding the speed
        # and the real angle is moved closer to the desired angle
        # A servo that did not answer gets its angle in the rest position: nothing has been sent yet to fall back
        # on, and the arm is usually folded when the app starts. Nothing is sent from here: it matters only if a
        # mode later sends the desired angles without setting them first.
        rest_position = self.FOLDED_POSITION + [90]
        self.desired_angle_list = [rest_position[servo_id] if angle == -1 else angle
                                   for servo_id, angle in enumerate(arm_initial_angles)]
        if len(self.desired_angle_list) != 6:
            raise Exception(f'The robot supports a 6-servo arm, current arm has {len(self.desired_angle_list)} servos.')
        # speed with which the arm reaches the desired angle [0, 2000]
        # 0 is the fastest speed, 2000 is the slowest speed
        # for manual control use 0, for arbitrary position specified directly via desired_angle_list
        # use a slower speed (higher value)
        self.arm_automated_speed = parameters['arm_automated_speed']
        self.run_time = self.arm_automated_speed[0]
        # see send_desired_angles() and resend_command()
        self.command_resend_delays = sorted(parameters['command_resend_delays'])
        self._last_command = None  # the last command to send again: the angles, or the torque-off that unlocks the arm
        self._resend_times = ()

        # set the arm to rigid state and perform all necessary operations
        self.toggle_rigid(current_angles=self.desired_angle_list)

        self.arm_speed_proportion_ik = parameters['arm_speed_proportion_ik']
        # Resolved-rate (Jacobian) control tunables for IK-mode teleop. The four solver knobs are passed
        # straight to ArmKinematics.resolved_rate; the leash/gain shape how tightly the gripper tracks the
        # commanded path (see update_desired_angles). All defined in arm.yaml.
        resolved_rate_ik = parameters['resolved_rate_ik']
        self.resolved_rate_params = {
            'base_damping': resolved_rate_ik['base_damping'],
            'max_damping': resolved_rate_ik['max_damping'],
            'singularity_threshold': resolved_rate_ik['singularity_threshold'],
            'limit_avoidance_gain': resolved_rate_ik['limit_avoidance_gain'],
        }
        self.ik_tracking_leash = resolved_rate_ik['tracking_leash']
        self.ik_tracking_gain = resolved_rate_ik['tracking_gain']
        # how the voice commands' relative moves are solved with the same resolved-rate control (see
        # set_gripper_position and ArmKinematics.move_to_point)
        self.voice_move_params = dict(parameters['voice_move'])
        # Analytical inverse/forward kinematics tailored to this exact arm. Replaces the previous generic
        # ikpy numerical optimiser (which searched iteratively on every call and made IK mode laggy); the
        # geometry is read from the same urdf/arm.urdf ikpy used. See arm_kinematics.py.
        self.kinematics = ArmKinematics(urdf_path=gc.URDF_FOLDER_PATH + 'arm.urdf', verbose=self.verbose)
        # these are the coordinates of the gripper in the robot's coordinate system. In inverse kinematics mode
        # they are used in place of the desired angles for motors 0, 1, 2, 3. Only motors 4 (gripper rotation)
        # and 5 (gripper opening) are controlled in the same way in both sub modes.
        # the first value (x) controls the left-right position of the gripper,
        # the second value (y) controls the forward-backward position of the gripper,
        # the third value (z) controls the up-down position of the gripper
        self.gripper_pos = [0, 0, 0]
        # # speed of the gripper in the x, y, z directions
        self.gripper_speed = [0, 0, 0]
        # IK motion is integrated against real elapsed time (see update_desired_angles) so the gripper speed
        # does not depend on the control-loop rate. last_ik_update_time is the previous integration instant;
        # max_ik_dt caps a single step so a stall (mode switch / hitch) cannot turn into one big jump.
        self.last_ik_update_time = time.time()
        self.max_ik_dt = 0.1
        # initializes gripper position and speed, and desired angles
        self.sub_mode_ik_start_callback()

        # last, once nothing above can fail any more: main_thread goes on without the arm when this constructor
        # raises, and the arm sub modes must not be selectable then
        self._register_sub_modes()

    def _register_sub_modes(self) -> None:
        arm_sub_modes = {
            gc.SUB_MODE_ARM_FK: self.sub_mode_fk_start_callback,
            gc.SUB_MODE_ARM_IK: self.sub_mode_ik_start_callback,
        }
        for sub_mode, start_callback in arm_sub_modes.items():
            self.robot_head.robot_sub_mode_dict[gc.MODE_USER_CONTROLLED].append(sub_mode)
            self.robot_head.add_sub_mode_callback(sub_mode=sub_mode, callback=start_callback, start=True)
            self.robot_head.add_sub_mode_callback(
                sub_mode=sub_mode,
                callback=self.sub_mode_arm_end_callback,
                start=False,
            )
        self.robot_head.add_sub_mode_callback(
            sub_mode=gc.SUB_MODE_WHEELS,
            callback=self.sub_mode_wheel_start_callback,
            start=True,
        )

    def toggle_rigid(self, rigid: bool = None, current_angles: list = None) -> None:
        # current_angles: the arm's angles, if the caller has just read them (saves reading them again)
        # Under the lock of the mode changes, which the control loop holds while it checks is_rigid and sends the
        # angles: a toggle between the two let the angles follow the torque-off, and an angle command turns the
        # servos' torque back on (the Start button then took several presses to unlock the arm).
        with self.robot_head.state_lock:
            if rigid is not None:
                if self.is_rigid == rigid:
                    return

            self.is_rigid = not self.is_rigid
            # block arm at its current position
            if self.is_rigid:
                if current_angles is None:
                    current_angles = self.get_safe_arm_angle_list(clamped=True, fallback=self.desired_angle_list)
                self.set_desired_angles(angle_list=current_angles)
                # a torque-off still waiting to be sent again would unlock it
                self._resend_times = ()
            self.robot_body.set_arm_torque(enable=self.is_rigid)
            if not self.is_rigid:
                # sent again later like the angles (no acknowledgement on the serial link): it may be lost, or an
                # angle command already on its way may arrive after it. This also drops the angles waiting to be sent
                # again, which would lock the arm.
                self._schedule_resend(command=functools.partial(self.robot_body.set_arm_torque, enable=False))
        # beep to signal the change in arm state
        self.robot_body.set_beep(gc.SHORT_BEEP)
        if self.verbose >= 2:
            if self.is_rigid:
                print(f'Arm is rigid')
            else:
                print(f'Arm can be moved manually, but cannot be controlled by the controller')

    def get_gripper_position(self) -> list:
        # returns the current position of the gripper in the robot's coordinate system
        # the first value (x) controls the left-right position of the gripper,
        # the second value (y) controls the forward-backward position of the gripper,
        # the third value (z) controls the up-down position of the gripper
        return self.kinematics.forward_kinematics(self.desired_angle_list[:4])

    def set_gripper_position(self, gripper_pos: list) -> None:
        self.run_time = utils.change_range(
            value=self.robot_head.speed_coefficient,
            original_min=0.1,
            original_max=1,
            new_min=self.arm_automated_speed[1],
            new_max=self.arm_automated_speed[0],
        )
        self.gripper_pos = gripper_pos
        # resolved-rate, like the joystick in IK mode, not inverse_kinematics: that one holds the gripper pitch, which
        # from the folded pose jammed the wrist at its limit and left it bent at 90 degrees
        self.desired_angle_list[:4] = self.clamp_angle_list(
            angle_list=self.kinematics.move_to_point(
                servo_angles=self.desired_angle_list[:4],
                target=self.gripper_pos,
                **self.voice_move_params,
                **self.resolved_rate_params,
            ),
            default_value=90,
        )

    def set_gripper_state(self, gripper_rotation: int = None, gripper_opening: int = None) -> None:
        self.run_time = utils.change_range(
            value=self.robot_head.speed_coefficient,
            original_min=0.1,
            original_max=1,
            new_min=self.arm_automated_speed[1],
            new_max=self.arm_automated_speed[0],
        )
        # gripper_rotation is the angle of the gripper rotation servo (motor id=4, physical_label=5)
        # gripper_opening is the angle of the gripper opening servo (motor id=5, physical_label=6)
        if gripper_rotation is not None:
            self.desired_angle_list[4] = np.clip(gripper_rotation, a_min=0, a_max=180)
        if gripper_opening is not None:
            # for the robot, gripper_opening=0 means fully open, gripper_opening=180 means fully closed.
            # however, gemini expects the opposite, so we need to invert the value.
            self.desired_angle_list[5] = np.clip(180 - gripper_opening, a_min=0, a_max=180)

    def set_desired_angles(self, angle_list: list) -> None:
        self.run_time = utils.change_range(
            value=self.robot_head.speed_coefficient,
            original_min=0.1,
            original_max=1,
            new_min=self.arm_automated_speed[1],
            new_max=self.arm_automated_speed[0],
        )
        # it can accept angle lists shorter than 6, and only move the first len(angle_list) servos.
        # In particular, in is useful with lists of length 4 and 5, to ignore the gripper rotation and opening, or just
        # the gripper opening
        # if an angle has value None, it is ignored and the current angle is kept
        for angle_id in range(len(angle_list)):
            angle = angle_list[angle_id]
            if angle is not None:
                self.desired_angle_list[angle_id] = angle_list[angle_id]

    def update_speed_fk(self, servo_id: int, value) -> None:
        # This function directly modifies the speed of the servo with id servo_id
        # if the arm was currently performing an automated movement, stop it.
        if self.run_time > 0:
            self.desired_angle_list = self.get_safe_arm_angle_list(clamped=True, fallback=self.desired_angle_list)
            self.run_time = 0
        # then apply speed changes due to user input
        self.servo_speed_list[servo_id] = (value * self.robot_head.speed_coefficient * self.arm_speed_proportion_fk)

    def update_speed_ik(self, value_x: float = None, value_y: float = None, value_z: float = None) -> None:
        # This function modifies the speed of the gripper in the x, y, z directions
        # if the arm was currently performing an automated movement, stop it.
        if self.run_time > 0:
            self.desired_angle_list = self.get_safe_arm_angle_list(clamped=True, fallback=self.desired_angle_list)
            self.run_time = 0
        # then apply speed changes due to user input
        if value_x is not None:
            self.gripper_speed[0] = value_x * self.robot_head.speed_coefficient * self.arm_speed_proportion_ik
            # print(f'gripper_speed x: {self.gripper_speed[0]}')
        if value_y is not None:
            self.gripper_speed[1] = value_y * self.robot_head.speed_coefficient * self.arm_speed_proportion_ik
            # print(f'gripper_speed y: {self.gripper_speed[1]}')
        if value_z is not None:
            self.gripper_speed[2] = value_z * self.robot_head.speed_coefficient * self.arm_speed_proportion_ik
            # print(f'gripper_speed z: {self.gripper_speed[2]}')

    def update_desired_angles(self) -> None:
        if self.robot_head.robot_sub_mode == gc.SUB_MODE_ARM_FK:
            for servo_id in range(len(self.servo_speed_list)):
                servo_speed = self.servo_speed_list[servo_id]
                temp_angle = self.desired_angle_list[servo_id] + servo_speed
                self.desired_angle_list[servo_id] = np.clip(temp_angle, a_min=0, a_max=180)
        elif self.robot_head.robot_sub_mode == gc.SUB_MODE_ARM_IK:
            # update the gripper position in the robot's coordinate system
            # the gripper position is used in place of the desired angles for motors 0, 1, 2, 3

            # Integrate against real elapsed time so the speed is independent of the control-loop rate
            # (gripper_speed is a velocity in m/s). Without the dt term the gripper moved a fixed step per
            # iteration, so it sped up drastically when the slow ikpy solver was replaced by the instant
            # analytical one and the loop rate jumped.
            now = time.time()
            dt = now - self.last_ik_update_time
            self.last_ik_update_time = now
            dt = min(max(dt, 0.0), self.max_ik_dt)   # guard against a stall producing a big jump

            # only do work when the gripper is actually being driven
            if self.gripper_speed[0] != 0 or self.gripper_speed[1] != 0 or self.gripper_speed[2] != 0:
                # Resolved-rate (Jacobian) control: the joystick sets the gripper-point velocity and all four
                # joints move together to follow it, re-posing the arm as needed instead of pinning a joint
                # at its limit (see ArmKinematics.resolved_rate). gripper_pos is the steered target; we keep
                # it on a short leash to the actual gripper point so it can never race off into unreachable
                # space (which used to make the arm feel stuck), and feed back the small remaining error so
                # the gripper tracks the commanded path tightly.
                actual = np.array(self.kinematics.forward_kinematics(self.desired_angle_list[:4]))
                target = np.array(self.gripper_pos) + np.array(self.gripper_speed) * dt
                error = target - actual
                distance = float(np.linalg.norm(error))
                if distance > self.ik_tracking_leash:
                    target = actual + error * (self.ik_tracking_leash / distance)
                self.gripper_pos = target.tolist()
                cartesian_velocity = np.array(self.gripper_speed) + self.ik_tracking_gain * (target - actual)
                self.desired_angle_list[:4] = self.clamp_angle_list(
                    angle_list=self.kinematics.resolved_rate(
                        servo_angles=self.desired_angle_list[:4],
                        cartesian_velocity=cartesian_velocity,
                        dt=dt,
                        **self.resolved_rate_params,
                    ),
                    default_value=90,
                )

            # the last two angles (4 and 5) are updated normally
            temp_angle_4 = self.desired_angle_list[4] + self.servo_speed_list[4]
            temp_angle_5 = self.desired_angle_list[5] + self.servo_speed_list[5]
            self.desired_angle_list[4] = np.clip(temp_angle_4, a_min=0, a_max=180)
            self.desired_angle_list[5] = np.clip(temp_angle_5, a_min=0, a_max=180)

    @staticmethod
    def clamp_angle_list(angle_list: list, default_value: int = -1) -> list:
        # clamp angles to [0, 180] for all servos
        clamped_angle_list = []
        for angle in angle_list:
            if default_value != -1 and angle == -1:
                clamped_angle = default_value
            else:
                clamped_angle = np.clip(angle, a_min=0, a_max=180)
            clamped_angle_list.append(clamped_angle)
        return clamped_angle_list

    def get_safe_arm_angle_list(self,
                                clamped: bool = True,
                                retry_limit: int = 10,
                                fallback: list = None,
                                exclude_gripper_opening: bool = False,
                                ) -> list:
        """The current servo angles, read from the arm; the servos that do not answer are read again, up to
        retry_limit more times.

        A servo that never answers is -1, or its angle in fallback if given. Pass the desired angles (where the arm was
        last told to be): the result is often sent back to the arm, and then that servo stays still. It used to be
        90 degrees, which would have made a servo resting at 0 jump to 90.
        If exclude_gripper_opening is True, the gripper opening is left out (5 angles instead of 6).
        """
        servo_count = 5 if exclude_gripper_opening else 6
        angle_list = [-1] * servo_count

        for _ in range(retry_limit + 1):
            for servo_id, angle in enumerate(self.robot_body.get_arm_angle_list()[:servo_count]):
                if angle != -1:
                    angle_list[servo_id] = int(np.clip(angle, a_min=0, a_max=180)) if clamped else angle
            if -1 not in angle_list:
                return angle_list

        missing = [servo_id for servo_id, angle in enumerate(angle_list) if angle == -1]
        if self.verbose >= 1:
            # servo numbers as on the arm (1-6), as in robot_body
            warnings.warn(f'Arm servo(s) {[servo_id + 1 for servo_id in missing]} not answering after '
                          f'{retry_limit + 1} reads, angles: {angle_list}')
        if fallback is not None:
            for servo_id in missing:
                angle_list[servo_id] = fallback[servo_id]
            if self.verbose >= 2:
                print(f'Using the desired angles for the missing servos: {angle_list}')
        return angle_list

    def sub_mode_ik_start_callback(self) -> None:
        # this function is called when the arm is switched to inverse kinematics sub mode
        self._resend_times = ()
        self.toggle_rigid(rigid=True)

        # self.set_desired_angles(self.get_safe_arm_angle_list(clamped=True, fallback=self.desired_angle_list))
        # convenient starting position for the gripper
        self.set_desired_angles(self.FORWARD_POSITION)

        self.servo_speed_list = [0, 0, 0, 0, 0, 0]
        self.gripper_speed = [0, 0, 0]
        self.gripper_pos = self.get_gripper_position()
        # start the dt clock fresh so the first integration step after entering IK mode is not a stale jump
        self.last_ik_update_time = time.time()

    def sub_mode_fk_start_callback(self) -> None:
        self._resend_times = ()
        self.toggle_rigid(rigid=True)
        # this function is called when the arm is switched to forward kinematics sub mode
        self.servo_speed_list = [0, 0, 0, 0, 0, 0]
        self.gripper_speed = [0, 0, 0]
        self.set_desired_angles(self.FORWARD_POSITION)
        self.robot_body.set_arm_angle_list(angle_s=self.desired_angle_list, run_time=self.run_time)

    def sub_mode_arm_end_callback(self) -> None:
        # this function is called when any arm sub mode is switched to another sub mode
        self.fold()

    def sub_mode_wheel_start_callback(self) -> None:
        # this function is called when wheel sub mode is switched activated, but only if the arm is present
        self.fold()

    def fold(self) -> None:
        # fold the arm to a safe position, so it doesn't hit against anything
        self.hold_pose(self.FOLDED_POSITION)

    def hold_pose(self, angle_list: list) -> None:
        """Move the arm to angle_list and keep it there, outside the arm sub modes (folding, the drafting's pose).
        A list shorter than 6 leaves the last servos as they are (the gripper, for the 5 angles of a pose)."""
        # for safety, block the arm, so it doesn't move
        self.toggle_rigid(rigid=True)
        self.set_desired_angles(angle_list)
        self.send_desired_angles()
        self.servo_speed_list = [0, 0, 0, 0, 0, 0]
        self.gripper_speed = [0, 0, 0]

    def fold_and_wait(self) -> None:
        """fold(), for when the app is stopping: the control loop that resends lost commands may be gone, so the fold
        is resent here, at the same delays, before returning."""
        self.fold()
        started = time.time()
        for delay in self.command_resend_delays:
            time.sleep(max(0.0, started + delay - time.time()))
            self.robot_body.set_arm_angle_list(angle_s=self.desired_angle_list, run_time=self.run_time)

    def move_to_target(self, set_target: callable) -> bool:
        # For the commands that do not come from a controller (voice). set_target changes the desired angles; they
        # are sent in any sub mode of the user controlled mode, while in the other modes the arm stays folded.
        # Under the lock of the mode changes, so the arm cannot be folded by one halfway through.
        with self.robot_head.state_lock:
            if self.robot_head.robot_mode != gc.MODE_USER_CONTROLLED:
                return False
            set_target()
            # in the arm sub modes the control loop sends the desired angles
            if self.robot_head.robot_sub_mode == gc.SUB_MODE_WHEELS:
                self.send_desired_angles()
            return True

    def send_desired_angles(self) -> None:
        # Outside the arm sub modes the control loop does not keep sending the arm angles, so if this command is lost
        # (the serial link has no acknowledgement) the arm stays where it is. Send it again a little later.
        self.robot_body.set_arm_angle_list(angle_s=self.desired_angle_list, run_time=self.run_time)
        self._schedule_resend(command=functools.partial(
            self.robot_body.set_arm_angle_list, angle_s=list(self.desired_angle_list), run_time=self.run_time))

    def _schedule_resend(self, command) -> None:
        # command, just sent, is sent again after each of command_resend_delays; it replaces any earlier one
        self._last_command = command
        now = time.time()
        self._resend_times = tuple(now + delay for delay in self.command_resend_delays)

    def resend_command(self) -> None:
        # called by the control loop at every iteration
        resend_times = self._resend_times
        if not resend_times or time.time() < resend_times[0]:
            return
        # Under the lock of the mode changes, so an arm sub mode that has just started is not followed by an old command.
        # The control loop must not wait for it: if it is busy, the next iteration tries again.
        if not self.robot_head.state_lock.acquire(blocking=False):
            return
        try:
            if self._resend_times != resend_times:
                return  # an arm sub mode has started, the arm was locked, or there is a newer command
            self._resend_times = resend_times[1:]
            self._last_command()
        finally:
            self.robot_head.state_lock.release()
