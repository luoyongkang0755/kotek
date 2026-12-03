"""ROS-free command conversion for a single-width, parallel gripper interface."""

import math


def symmetric_gripper_positions(names, positions, finger_names=('joint7', 'joint8')):
    """Preserve jaw opening while removing unrepresentable finger-center motion.

    Only outgoing targets change. Achieved feedback, drive gains, contact
    checks and all arm coordinates remain unchanged. A partial one-finger
    update is rejected instead of inventing a missing coordinate.
    """
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('invalid joint arrays')
    if len(finger_names) != 2 or len(set(finger_names)) != 2:
        raise ValueError('parallel mode requires two distinct finger names')
    if not all(math.isfinite(value) for value in positions):
        raise ValueError('nonfinite target')
    result = list(positions)
    present = [name in names for name in finger_names]
    if not any(present):
        return result
    if not all(present):
        raise ValueError('parallel mode requires both finger targets')
    left, right = (names.index(name) for name in finger_names)
    opening = positions[left] - positions[right]
    if opening < 0:
        raise ValueError('negative gripper opening')
    result[left], result[right] = opening / 2, -opening / 2
    return result
