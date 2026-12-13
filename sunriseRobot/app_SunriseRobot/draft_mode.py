"""
The card drafting sub-mode of the autonomous mode, this board's half (mtg_cube_draft, docs/DESIGN.md 10.3 and 10.4).

The recognition runs on the Jetson, where the arm camera is; this board owns the sub-mode. Entering it stops the
wheels and switches the headlight on (the 0.10 photographs: it never cost a card, and in a dim room it was the
difference between finding the cards and not), and tells the Jetson to take the camera at full resolution
(robot_link.drafting.CMD_SET_DRAFT_MODE). Leaving it gives the headlight back, if the drafting is what switched it
on, and tells the Jetson to give the camera back. Nothing drives the wheels meanwhile: the controller loop drives
only in the user-controlled mode, the vision agent only in its own sub-mode.

The state is sent again to every Jetson that connects. A Jetson app that restarted mid-draft picks the draft up
again, and one that never heard the draft end (this app restarted meanwhile, back in the user-controlled mode)
gives the camera back.
"""

import global_constants as gc
from robot_link import drafting


class DraftMode:
    def __init__(self, robot_head, robot_body, ethernet_server=None, verbose: int = 0):
        """
        :param ethernet_server: the command channel to the Jetson; None leaves the Jetson untold (it is not there).
        """
        self.robot_head = robot_head
        self.robot_body = robot_body
        self.ethernet_server = ethernet_server
        self.verbose = verbose
        # the drafting switched the headlight on, so leaving it switches it off; one already on stays on
        self._owns_headlight = False
        robot_head.add_sub_mode(mode=gc.MODE_AUTONOMOUS, sub_mode=gc.SUB_MODE_DRAFTING)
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
        headlight = self.robot_head.headlight
        if headlight is not None and not headlight.is_on:
            headlight.turn_on()
            self._owns_headlight = True
        self._tell_jetson(active=True)
        if self.verbose >= 1:
            print('Drafting: wheels stopped, headlight on, the Jetson told to take the arm camera')

    def leave(self) -> None:
        """The sub-mode's end callback, under the mode lock."""
        headlight = self.robot_head.headlight
        if self._owns_headlight and headlight is not None:
            headlight.turn_off()
        self._owns_headlight = False
        self._tell_jetson(active=False)
        if self.verbose >= 1:
            print('Drafting left: the Jetson told to give the arm camera back')

    def tell_new_jetson(self, handler) -> None:
        """EthernetServer.on_connect: the state, before anything else is sent on the new connection."""
        handler.enqueue_command(drafting.CMD_SET_DRAFT_MODE, {'active': self.active()})

    def _tell_jetson(self, active: bool) -> None:
        if self.ethernet_server is not None:
            self.ethernet_server.send_command(drafting.CMD_SET_DRAFT_MODE, {'active': active})
