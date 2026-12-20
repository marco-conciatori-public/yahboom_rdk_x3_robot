"""
The card drafting sub-mode of the autonomous mode, this board's half (mtg_cube_draft, docs/DESIGN.md 10.3 and 10.4).

The recognition runs on the Jetson, where the arm camera is; this board owns the sub-mode. Entering it stops the
wheels, moves the arm to the drafting pose (configs/draft_mode.yaml: the camera looking down at the mat), switches
the headlight on (the 0.10 photographs: it never cost a card, and in a dim room it was the difference between finding
the cards and not), and tells the Jetson to take the camera at full resolution
(robot_link.drafting.CMD_SET_DRAFT_MODE). Leaving it folds the arm, as every sub-mode outside the arm ones has it,
gives the headlight back, if the drafting is what switched it on, and tells the Jetson to give the camera back.
Nothing drives the wheels meanwhile: the controller loop drives only in the user-controlled mode, the vision agent
only in its own sub-mode.

The state is sent again to every Jetson that connects. A Jetson app that restarted mid-draft picks the draft up
again, and one that never heard the draft end (this app restarted meanwhile, back in the user-controlled mode)
gives the camera back.
"""

import args
import global_constants as gc
from robot_link import drafting


class DraftMode:
    def __init__(self, robot_head, robot_body, arm=None, ethernet_server=None, **kwargs):
        """
        :param arm: the Arm, None when it is not connected: the camera then stays where it is.
        :param ethernet_server: the command channel to the Jetson; None leaves the Jetson untold (it is not there).
        """
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'draft_mode.yaml', **kwargs)
        self.verbose = parameters['verbose']
        self.pose = parameters['pose']
        if self.pose is not None and len(self.pose) != 5:
            raise ValueError(f'draft_mode.yaml pose: the angles of servos 1 to 5, got {self.pose}')
        self.robot_head = robot_head
        self.robot_body = robot_body
        self.arm = arm
        self.ethernet_server = ethernet_server
        # the drafting switched the headlight on, so leaving it switches it off; one already on stays on
        self._owns_headlight = False
        # first among the autonomous mode's sub-modes: entering the mode enters the drafting, so the way to it never
        # passes through the vision tracking, which could drive the wheels with the robot on the table by the mat
        robot_head.add_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_DRAFTING, first=True)
        robot_head.add_sub_mode_callback(gc.SUB_MODE_DRAFTING, self.enter, start=True)
        robot_head.add_sub_mode_callback(gc.SUB_MODE_DRAFTING, self.leave, start=False)
        if ethernet_server is not None:
            ethernet_server.on_connect.append(self.tell_new_jetson)

    def active(self) -> bool:
        head = self.robot_head
        return head.robot_mode == gc.MODE_AUTONOMOUS and head.robot_sub_mode == gc.SUB_MODE_DRAFTING

    def enter(self) -> None:
        """The sub-mode's start callback, under the mode lock."""
        # the target speed too: the controller loop does not drive in this mode, but would resend the old speed the
        # moment the robot is back in the user-controlled one
        self.robot_head.set_movement(speed_x=0, speed_y=0, speed_z=0)
        self.robot_body.set_car_motion(v_x=0, v_y=0, v_z=0)
        # before the Jetson is told: its camera takes a few seconds to open and settle, longer than the arm's move
        if self.arm is None:
            print('Drafting: no arm, the camera stays where it is')
        elif self.pose is None:
            print('Drafting: no pose in draft_mode.yaml, the arm stays folded')
        else:
            self.arm.hold_pose(self.pose)
        headlight = self.robot_head.headlight
        if headlight is not None and not headlight.is_on:
            headlight.turn_on()
            self._owns_headlight = True
        self._tell_jetson(active=True)
        if self.verbose >= 1:
            print('Drafting: wheels stopped, arm to the drafting pose, headlight on, the Jetson told to take the arm '
                  'camera')

    def leave(self) -> None:
        """The sub-mode's end callback, under the mode lock."""
        if self.arm is not None:
            self.arm.fold()
        headlight = self.robot_head.headlight
        if self._owns_headlight and headlight is not None:
            headlight.turn_off()
        self._owns_headlight = False
        self._tell_jetson(active=False)
        if self.verbose >= 1:
            print('Drafting left: arm folded, the Jetson told to give the arm camera back')

    def tell_new_jetson(self, handler) -> None:
        """EthernetServer.on_connect: the state, before anything else is sent on the new connection."""
        handler.enqueue_command(drafting.CMD_SET_DRAFT_MODE, {'active': self.active()})

    def _tell_jetson(self, active: bool) -> None:
        if self.ethernet_server is not None:
            self.ethernet_server.send_command(drafting.CMD_SET_DRAFT_MODE, {'active': active})
