#!/usr/bin/env python3
# coding=utf-8
import copy


class ArmMemory(object):
    """Arm positions a controller can store and go back to, one per slot.

    One instance per controller, on purpose: each controller can have a different number of memory buttons,
    so each layout decides how many slots it binds.
    """

    def __init__(self, arm, seed_positions: dict):
        self.arm = arm
        self._positions = {slot: copy.deepcopy(position) for slot, position in seed_positions.items()}

    def store(self, slot: str) -> None:
        # every servo angle except the gripper opening: when the position is recalled, the gripper should stay
        # as it is
        self._positions[slot] = self.arm.get_safe_arm_angle_list(
            clamped=True,
            fallback=self.arm.desired_angle_list,
            exclude_gripper_opening=True,
        )
        # the slots last until the app stops: printed, a position can be kept in a config (draft_mode.yaml's pose)
        print(f'Arm position stored in {slot}: {self._positions[slot]}', flush=True)

    def recall(self, slot: str) -> None:
        if slot in self._positions:
            self.arm.set_desired_angles(angle_list=self._positions[slot])
