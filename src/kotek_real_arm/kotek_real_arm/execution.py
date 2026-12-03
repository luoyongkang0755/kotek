"""ROS-free trajectory validation, interpolation and station target processing.

No CAN access, motor enable, e-stop reset or default-zero joint merging.
The signed joint mapping matches bag 07; see docs/pick_place_07_recording.md.
"""
import math
from bisect import bisect_right
from dataclasses import dataclass

from kotek_teleop.leader_mapping import (
    ARM_JOINT_NAMES, JOINT_AXIS_SIGN, OnePoleLowPass, rate_limit,
)
from kotek_real_arm.driver_contract import (
    build_joint_ctrl_single, clamp_real_joint, joint_states_single_to_real_rad,
)

MODEL_NAMES = ARM_JOINT_NAMES + ('joint7', 'joint8')


@dataclass(frozen=True)
class Limits:
    """Explicit execution bounds; launch/YAML owns the operational settings."""

    max_width: float = 0.065
    joint_rate: float = 0.30
    width_rate: float = 0.02
    cutoff: float = 10.0
    speed: int = 10
    effort: float = 1.0
    arm_tolerance: float = 0.03
    width_tolerance: float = 0.003

    def __post_init__(self):
        values = (self.max_width, self.joint_rate, self.width_rate, self.cutoff,
                  self.effort, self.arm_tolerance, self.width_tolerance)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('execution limits must be positive finite numbers')
        if not 0 < self.max_width <= 0.065 or not 1 <= self.speed <= 100:
            raise ValueError('width must be <= 65 mm; MOVE-J speed must be 1..100')
        if int(self.speed) != self.speed or not 0.5 <= self.effort <= 3:
            raise ValueError('invalid MOVE-J speed or gripper effort')


def named_values(names, positions, expected):
    """Require complete, finite, unambiguous input; never fill missing with zero."""
    if (len(names) != len(positions) or len(set(names)) != len(names)
            or set(names) != set(expected)):
        raise ValueError('missing, duplicate or unexpected joint names')
    if not all(math.isfinite(v) for v in positions):
        raise ValueError('nonfinite position')
    return dict(zip(names, positions))


def driver_feedback(names, positions):
    """Decode driver units and invert model signs exactly once in both directions."""
    values = named_values(names, positions, ARM_JOINT_NAMES + ('gripper',))
    arm = tuple(joint_states_single_to_real_rad(values[n]) for n in ARM_JOINT_NAMES)
    # Small negative sensor offsets near closed were observed during homing.
    # Preserve rather than clamp them, so tracking checks see actual readings.
    width = values['gripper']
    if not -0.001 <= width <= 0.070:
        raise ValueError('implausible measured gripper opening')
    model = tuple(q * JOINT_AXIS_SIGN[n] for n, q in zip(ARM_JOINT_NAMES, arm))
    return arm, width, model + (width / 2, -width / 2)


def check_target(arm, width, limits):
    """Reject an out-of-range plan instead of silently altering its geometry."""
    if len(arm) != 6 or not all(math.isfinite(x) for x in (*arm, width)):
        raise ValueError('invalid complete target')
    if any(clamp_real_joint(n, q).clamped for n, q in zip(ARM_JOINT_NAMES, arm)):
        raise ValueError('trajectory exceeds station real joint limits')
    if not 0 <= width <= limits.max_width + 1e-9:
        raise ValueError('trajectory exceeds configured jaw opening')


class Plan:
    """Linear position execution; velocities/accelerations are not commanded.

    Endpoint derivatives in MoveIt messages do not select a cubic interpolator.
    Segment slopes must fit the execution bounds. No automatic time stretching.
    """

    def __init__(self, group, names, times, positions, actual_arm, actual_width, limits):
        if group not in ('arm', 'gripper') or not times or len(times) != len(positions):
            raise ValueError('empty or malformed trajectory')
        expected = ARM_JOINT_NAMES if group == 'arm' else ('joint7', 'joint8')
        held_width = max(0.0, min(limits.max_width, actual_width))
        if abs(held_width - actual_width) > limits.width_tolerance:
            raise ValueError('measured opening too far outside command range')
        self.points = []
        for stamp, values in zip(times, positions):
            if (not math.isfinite(stamp) or stamp < 0
                    or (self.points and stamp <= self.points[-1][0])):
                raise ValueError('trajectory times must be nonnegative and strictly increasing')
            named = named_values(names, values, expected)
            if group == 'arm':
                arm = tuple(named[n] * JOINT_AXIS_SIGN[n] for n in ARM_JOINT_NAMES)
                width = held_width
            else:
                arm = tuple(actual_arm)
                if abs(named['joint7'] + named['joint8']) > 1e-6:
                    raise ValueError('gripper targets must be symmetric about zero')
                width = named['joint7'] - named['joint8']
            check_target(arm, width, limits)
            self.points.append((stamp, arm, width))
        initial = (0.0, tuple(actual_arm), held_width)
        if self.points[0][0] == 0:
            _, first, width = self.points[0]
            if (max(abs(a - b) for a, b in zip(first, actual_arm)) > limits.arm_tolerance
                    or abs(width - actual_width) > limits.width_tolerance):
                raise ValueError('first trajectory point differs from current feedback')
        else:
            self.points.insert(0, initial)
        for (ta, qa, wa), (tb, qb, wb) in zip(self.points, self.points[1:]):
            dt = tb - ta
            if (max(abs(a - b) for a, b in zip(qa, qb)) / dt > limits.joint_rate + 1e-9
                    or abs(wa - wb) / dt > limits.width_rate + 1e-9):
                raise ValueError('trajectory timing exceeds configured execution rates')
        self.times = [p[0] for p in self.points]
        self.duration = self.times[-1]
        self.final = self.points[-1][1:]

    def at(self, elapsed):
        """Interpolate all six joints and width, holding the nonmoving group."""
        index = bisect_right(self.times, elapsed)
        if index == 0:
            return self.points[0][1:]
        if index == len(self.points):
            return self.final
        ta, qa, wa = self.points[index - 1]
        tb, qb, wb = self.points[index]
        ratio = (elapsed - ta) / (tb - ta)
        return tuple(a + (b - a) * ratio for a, b in zip(qa, qb)), wa + (wb - wa) * ratio


class TargetProcessor:
    """Station bag target algorithm, reanchored to measured pose for EVERY goal."""

    def __init__(self, arm, width, limits):
        self.limits = limits
        self.arm = tuple(arm)
        self.width = width
        self.filters = [OnePoleLowPass(limits.cutoff) for _ in range(7)]
        for f, value in zip(self.filters, (*arm, width)):
            f.reset(value)

    def step(self, arm, width, dt):
        """Caller bounds dt to one nominal tick; a scheduling gap cannot jump."""
        check_target(arm, width, self.limits)
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be positive and finite')
        self.arm = tuple(rate_limit(previous, clamp_real_joint(name, f.step(q, dt)).value,
                                    self.limits.joint_rate * dt)
                         for name, previous, f, q in zip(
                             ARM_JOINT_NAMES, self.arm, self.filters, arm))
        filtered = self.filters[-1].step(width, dt)
        self.width = rate_limit(self.width, filtered, self.limits.width_rate * dt)
        # The measured opening can exceed a command cap slightly. Never send
        # that measured overshoot back as an out-of-cap command (bag 07 report).
        self.width = max(0.0, min(self.limits.max_width, self.width))
        return build_joint_ctrl_single(self.arm, self.width,
                                       self.limits.speed, self.limits.effort)


def tracking_ok(actual, desired, limits):
    """Physical arm radians and total jaw width, not driver encoded radians."""
    arm, width = actual
    target_arm, target_width = desired
    return (max(abs(a - b) for a, b in zip(arm, target_arm)) <= limits.arm_tolerance
            and abs(width - target_width) <= limits.width_tolerance)
