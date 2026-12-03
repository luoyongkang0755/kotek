"""Hardware-free checks of mapping, trajectory validation and bounded commands."""
import math

import pytest

from kotek_real_arm.driver_contract import (
    DEG_MILLI_TO_RAD, PIPER_ROS_CMD_FACTOR, PIPER_ROS_STATE_RAD_PER_DEG,
)
from kotek_real_arm.execution import (
    MODEL_NAMES, Limits, Plan, TargetProcessor, driver_feedback, named_values, tracking_ok,
)

ARM = MODEL_NAMES[:6]
Q = (0.0, 0.4, -0.5, 0.0, 0.0, 0.2)
L = Limits()


def model(q):
    return list(q[:5]) + [-q[5]]


def test_driver_model_command_roundtrip_and_explicit_speed():
    raw = (10000, 20000, -30000, 1000, -2000, 15000)
    feedback = [x / 1000 * PIPER_ROS_STATE_RAD_PER_DEG for x in raw] + [0.06]
    arm, width, positions = driver_feedback(ARM + ('gripper',), feedback)
    assert positions[5] == pytest.approx(-raw[5] * DEG_MILLI_TO_RAD)
    assert positions[6:] == pytest.approx((0.03, -0.03))
    processor = TargetProcessor(arm, width, L)
    output = processor.step(arm, width, 0.02)
    assert tuple(round(x * PIPER_ROS_CMD_FACTOR) for x in output.position[:6]) == raw
    assert output.name == ARM + ('gripper',)
    assert len(output.velocity) == len(output.effort) == 7
    assert output.velocity[6] == 10
    assert output.effort[6] == 1


@pytest.mark.parametrize('names,values', [
    (ARM[:-1], [0] * 5), (ARM + ('joint6',), [0] * 7),
    (ARM, [0] * 5), (ARM, [0, 0, 0, 0, 0, math.nan]),
])
def test_reject_ambiguous_or_nonfinite_names(names, values):
    with pytest.raises(ValueError):
        named_values(names, values, ARM)


def test_arm_plan_interpolates_and_holds_width():
    target = list(Q)
    target[5] += 0.1
    plan = Plan('arm', ARM, [0, 1], [model(Q), model(target)], Q, 0.06, L)
    arm, width = plan.at(0.5)
    assert arm[5] == pytest.approx(0.25)
    assert width == 0.06
    assert plan.at(100) == plan.final


def test_gripper_plan_holds_all_six_arm_joints():
    plan = Plan('gripper', ('joint8', 'joint7'), [1], [[-0.025, 0.025]], Q, 0.06, L)
    arm, width = plan.at(0.5)
    assert arm == Q
    assert width == pytest.approx(0.055)


@pytest.mark.parametrize('times,points', [
    ([], []), ([0, 0], [model(Q), model(Q)]),
    ([0, -1], [model(Q), model(Q)]), ([math.nan], [model(Q)]),
    ([0], [[0] * 6]), ([1], [[0, 0.4, -0.5, 0, 0, -4]]),
    ([0, 0.01], [model(Q), [0, 0.4, -0.5, 0, 0, -1]]),
])
def test_invalid_arm_plan_rejected(times, points):
    with pytest.raises(ValueError):
        Plan('arm', ARM, times, points, Q, 0.06, L)


@pytest.mark.parametrize('fingers', [[0.04, -0.04], [0.03, 0.03], [-0.01, 0.01]])
def test_invalid_gripper_plan_rejected(fingers):
    with pytest.raises(ValueError):
        Plan('gripper', ('joint7', 'joint8'), [2], [fingers], Q, 0.06, L)


def test_measured_overshoot_never_becomes_over_cap_command():
    plan = Plan('arm', ARM, [0], [model(Q)], Q, 0.0665, L)
    processor = TargetProcessor(Q, 0.0665, L)
    assert plan.final[1] == 0.065
    assert processor.step(*plan.final, 0.02).position[6] <= 0.065


def test_reanchor_and_rate_limit_bound_first_command():
    processor = TargetProcessor(Q, 0.06, L)
    target = tuple(x + 0.1 for x in Q)
    processor.step(target, 0.065, 0.02)
    assert max(abs(a - b) for a, b in zip(Q, processor.arm)) <= L.joint_rate * 0.02 + 1e-12
    assert processor.width - 0.06 <= L.width_rate * 0.02 + 1e-12


def test_contact_stall_is_not_success():
    assert not tracking_ok((Q, 0.04), (Q, 0.018), L)
    assert tracking_ok((Q, 0.019), (Q, 0.018), L)


@pytest.mark.parametrize('kwargs', [
    {'speed': 0}, {'speed': 101}, {'max_width': 0.08}, {'cutoff': math.nan},
    {'joint_rate': 0}, {'effort': 4},
])
def test_invalid_settings_fail_closed(kwargs):
    with pytest.raises(ValueError):
        Limits(**kwargs)
