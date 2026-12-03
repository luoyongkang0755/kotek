"""Tests for real_arm_command: the verified /joint_ctrl_single mapping."""
import pytest

from kotek_trajectory_tools.real_arm_command import (
    DEFAULT_MOVEJ_SPEED_PERCENT,
    GRIPPER_EFFORT_MAX_NM,
    GRIPPER_EFFORT_MIN_NM,
    REAL_JOINT_NAMES,
    RealArmCommandError,
    build_joint_ctrl_single_reference,
    clamp_gripper_effort,
    validate_movej_speed,
)

ARM = {f'joint{i}': 0.1 * i for i in range(1, 7)}


def test_layout_matches_verified_wire_format():
    msg = build_joint_ctrl_single_reference(ARM, 0.03)
    assert msg['name'] == REAL_JOINT_NAMES == [
        'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
    assert len(msg['position']) == 7
    assert msg['position'][:6] == [ARM[n] for n in REAL_JOINT_NAMES[:6]]
    assert msg['position'][6] == 0.03
    # velocity[6] explicitly set (MOVE-J %), sim joint velocities never copied.
    assert msg['velocity'][:6] == [0.0] * 6
    assert msg['velocity'][6] == DEFAULT_MOVEJ_SPEED_PERCENT
    assert msg['effort'][:6] == [0.0] * 6


def test_missing_joint_rejected_loudly():
    with pytest.raises(RealArmCommandError, match='missing required joints'):
        build_joint_ctrl_single_reference({'joint1': 0.0}, 0.03)


def test_all_six_required_individually():
    for missing in REAL_JOINT_NAMES[:6]:
        partial = {n: 0.0 for n in REAL_JOINT_NAMES[:6] if n != missing}
        with pytest.raises(RealArmCommandError):
            build_joint_ctrl_single_reference(partial, 0.03)


def test_unknown_joint_rejected():
    with pytest.raises(RealArmCommandError, match='unexpected'):
        build_joint_ctrl_single_reference({**ARM, 'joint9': 0.0}, 0.03)


def test_nonfinite_rejected():
    with pytest.raises(RealArmCommandError, match='not finite'):
        build_joint_ctrl_single_reference({**ARM, 'joint3': float('nan')}, 0.03)
    with pytest.raises(RealArmCommandError, match='gripper width invalid'):
        build_joint_ctrl_single_reference(ARM, float('inf'))
    with pytest.raises(RealArmCommandError, match='gripper width invalid'):
        build_joint_ctrl_single_reference(ARM, -0.01)


def test_effort_clamped_to_driver_window():
    assert clamp_gripper_effort(0.0) == GRIPPER_EFFORT_MIN_NM
    assert clamp_gripper_effort(10.0) == GRIPPER_EFFORT_MAX_NM
    assert clamp_gripper_effort(1.0) == 1.0
    msg = build_joint_ctrl_single_reference(ARM, 0.03, gripper_effort_nm=99.0)
    assert msg['effort'][6] == GRIPPER_EFFORT_MAX_NM


def test_speed_validated_not_silently_clamped():
    assert validate_movej_speed(1) == 1.0
    assert validate_movej_speed(100) == 100.0
    for bad in (0, 101, -5):
        with pytest.raises(RealArmCommandError, match='MOVE-J speed'):
            validate_movej_speed(bad)
