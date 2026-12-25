#!/usr/bin/env python3
# coding=utf-8
"""
ArmKinematics: the steered point is the fingertips, and move_to_point, used by the voice commands' relative moves,
reaches the target with the joints off their limits, where inverse_kinematics (which holds the gripper pitch) jammed the
wrist. Run with pytest, or directly.
"""
import math
import sys
from pathlib import Path

import yaml

APP_FOLDER = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(APP_FOLDER))

from physical_accessories.arm_kinematics import ArmKinematics  # noqa: E402

FOLDED = [90, 180, 0, 0]
FORWARD = [90, 45, 35, 35]


def make():
    kinematics = ArmKinematics(urdf_path=str(APP_FOLDER / 'urdf' / 'arm.urdf'))
    config = yaml.safe_load((APP_FOLDER / 'configs' / 'arm.yaml').read_text(encoding='utf-8'))
    params = dict(config['voice_move'])
    params.update({key: config['resolved_rate_ik'][key] for key in
                   ('base_damping', 'max_damping', 'singularity_threshold', 'limit_avoidance_gain')})
    return kinematics, params


def moved(kinematics, start, delta):
    point = kinematics.forward_kinematics(start)
    return [point[i] + delta[i] for i in range(3)]


def test_the_steered_point_is_the_fingertips():
    kinematics, _ = make()
    assert abs(kinematics.a4 - 0.17455) < 1e-9
    # the values used when the URDF cannot be read are the same ones
    for name, value in ArmKinematics._FALLBACK_GEOMETRY.items():
        assert abs(getattr(kinematics, name) - value) < 1e-9, name


def test_raising_the_folded_arm_does_not_jam_the_wrist():
    kinematics, params = make()
    target = moved(kinematics, FOLDED, (0, 0, 0.1))  # "raise the arm up": move_arm z_axis=0.5
    angles = kinematics.move_to_point(FOLDED, target, **params)
    assert math.dist(kinematics.forward_kinematics(angles), target) < 0.005
    # the old inverse_kinematics answer was [90, 114, 90, -24 -> clamped 0]: the wrist at its limit
    assert all(10 <= angle <= 170 for angle in angles[1:4]), angles


def test_reachable_moves_arrive_within_tolerance_and_inside_the_servo_range():
    kinematics, params = make()
    for start, delta in [(FOLDED, (0, 0.1, 0)), (FORWARD, (0, 0, 0.1)), (FORWARD, (0, 0, -0.1)),
                         (FORWARD, (-0.1, 0, 0))]:
        target = moved(kinematics, start, delta)
        angles = kinematics.move_to_point(start, target, **params)
        assert math.dist(kinematics.forward_kinematics(angles), target) < 0.005, (start, delta, angles)
        assert all(0 <= angle <= 180 for angle in angles), (start, delta, angles)


def test_unreachable_target_ends_at_the_closest_pose():
    kinematics, params = make()
    vertical = [90, 90, 90, 90]  # fully stretched up: nothing is higher
    angles = kinematics.move_to_point(vertical, moved(kinematics, vertical, (0, 0, 0.1)), **params)
    assert all(abs(angle - 90) < 1 for angle in angles), angles


if __name__ == '__main__':
    for name, function in list(globals().items()):
        if name.startswith('test_'):
            function()
            print('ok', name)
