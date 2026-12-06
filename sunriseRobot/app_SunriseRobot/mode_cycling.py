#!/usr/bin/env python3
# coding=utf-8
"""
Choosing the next mode / sub-mode in a cycle, optionally restricted to the ones a controller allows.

Kept apart from robot_head.py, which needs the robot's hardware modules, so the choice can be tested anywhere.
"""


def next_allowed(items: list, current, allowed=None):
    """
    The item after `current` in the cyclic list `items`, skipping the ones not in `allowed` (None: all allowed).

    The walk starts from `current` even when it is not allowed itself, so a controller that does not allow the
    sub-mode another controller selected still moves on to its own next allowed one (PS2 put the robot in FK,
    the Quest presses select: it goes to IK). Returns `current` when nothing else is allowed.
    """
    start = items.index(current)
    for step in range(1, len(items) + 1):
        candidate = items[(start + step) % len(items)]
        if allowed is None or candidate in allowed:
            return candidate
    return current
