"""A parallel-width capture must not change opening, arm values or feedback."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from kotek_isaac_bridge.gripper_commands import symmetric_gripper_positions
from kotek_isaac_bridge.isaac_joint_bridge import IsaacJointBridge


def test_preserve_width_remove_center_with_reversed_names():
    output = symmetric_gripper_positions(['joint8', 'joint7'], [-0.03, 0.01])
    assert output == [-0.02, 0.02]


def test_arm_targets_are_unchanged_and_inputs_not_mutated():
    names = ['joint1', 'joint7', 'joint2', 'joint8']
    original = [0.4, 0.01, 0.2, -0.03]
    assert symmetric_gripper_positions(names, original) == [0.4, 0.02, 0.2, -0.02]
    assert original == [0.4, 0.01, 0.2, -0.03]
    assert symmetric_gripper_positions(['joint1'], [0.4]) == [0.4]


@pytest.mark.parametrize('names,positions', [
    (['joint7'], [0.01]),
    (['joint7', 'joint7'], [0.01, 0.02]),
    (['joint7', 'joint8'], [0.01]),
    (['joint7', 'joint8'], [float('nan'), 0.0]),
    (['joint7', 'joint8'], [-0.01, 0.01]),
])
def test_invalid_targets_are_rejected(names, positions):
    with pytest.raises(ValueError):
        symmetric_gripper_positions(names, positions)


@pytest.mark.parametrize('enabled,expected', [(False, [0.01, -0.03]),
                                            (True, [0.02, -0.02])])
def test_bridge_applies_conversion_only_when_explicitly_enabled(enabled, expected):
    # Plain object and recording mock: no ROS node, DDS or hardware construction.
    bridge = SimpleNamespace(_symmetric_gripper_commands=enabled,
                             _capture_finger_names=('joint7', 'joint8'),
                             _command_pub=Mock(), get_clock=lambda: SimpleNamespace(
                                 now=lambda: SimpleNamespace(to_msg=lambda: __import__(
                                     'builtin_interfaces.msg', fromlist=['Time']).Time())))
    IsaacJointBridge._publish_command(bridge, ['joint7', 'joint8'], [0.01, -0.03])
    assert list(bridge._command_pub.publish.call_args.args[0].position) == expected
