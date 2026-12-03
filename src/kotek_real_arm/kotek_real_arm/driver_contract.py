"""Station bag-07 driver contract, preserved without changing its constants.

Extracted from data/station_replay_candidate_07/runtime/kotek_teleop/
leader_mapping.py. This is a ROS-free shared boundary, not a CAN driver.
See docs/pick_place_07_recording.md. Joint coordinates here are TRUE REAL
radians; the model axis conversion belongs in execution.py, exactly once.
The inherited slack limits are not a replacement for collision checking.
"""
import math
from dataclasses import dataclass

from kotek_teleop.leader_mapping import (
    ARM_JOINT_NAMES, ClampResult, DEG_MILLI_TO_RAD, GRIPPER_MAX_WIDTH_M,
)

PIPER_ROS_CMD_FACTOR = 57324.840764      # driver: rad -> 0.001 deg (1000*180/3.14)
PIPER_ROS_STATE_RAD_PER_DEG = 0.017444   # driver: deg -> rad in /joint_states_single
PIPER_ROS_GRIPPER_EFFORT_MIN_NM = 0.5
PIPER_ROS_GRIPPER_EFFORT_MAX_NM = 3.0

REAL_JOINT_STATE_NAMES = ARM_JOINT_NAMES + ('gripper',)
REAL_GRIPPER_INDEX = 6  # the driver reads the gripper POSITIONALLY at [6], not by name

# The REAL follower is guarded by the PHYSICAL arm's range, not by the sim's.
#
# This used to be `dict(_URDF_LIMITS_RAD)`, i.e. the Isaac simulation asset's
# table, on the reasoning that leader and follower are the same model so the
# leader can never demand anything unreachable. That reasoning is sound; the
# table was not. MEASURED 2026-10-06: the sim table bounds joint5 at
# +-1.22 rad (+-69.90 deg) while the physical follower was observed sitting at
# +1.281 rad (+73.40 deg) -- a pose this clamp can never command, which proves
# the table is not this arm's range.
#
# CORRECTED 2026-11-12 for joint6, by ASKING THE ARM instead of reading a
# datasheet. piper_sdk SearchMotorMaxAngleSpdAccLimit(n) sends the 0x472 query
# and the arm replies on 0x473 with the limits its own firmware enforces:
#
#     joint1 -150.0..+150.0     joint4 -100.0..+100.0
#     joint2    0.0..+180.0     joint5  -70.0.. +70.0
#     joint3 -170.0..  +0.0     joint6 -180.0..+180.0
#
# joint6 is +-180, not the +-100 this table used to carry. The old value came
# from a datasheet reading and was 80 deg TOO TIGHT each way: the operator
# reported the arm still turning after the console's J6 bar had saturated,
# which is exactly what an 80 deg shortfall looks like. The Isaac sim URDF's
# +-3.14 rad agrees with the firmware; it was the "correction" to +-100 that
# was wrong, not the sim.
#
# WHY THE OTHER FIVE ARE LEFT ALONE even though the firmware reads tighter:
# these values are only ever WIDENED towards the firmware, never narrowed to
# it, because the firmware numbers are demonstrably a lower bound on real
# travel rather than the exact truth -- the follower was MEASURED at +1.281
# rad (+73.40 deg) on joint5, past the +-70.0 the same firmware reports. A few
# degrees of slack costs nothing, since the arm enforces its own bound in
# firmware anyway; narrowing on this evidence would re-introduce the pinned-
# joint bug that this table was rewritten to fix. Only joint6 was wrong in the
# direction that actually hurts.
#
# piper_description.urdf says +-120 for joint6, disagreeing with its own
# firmware. It matches the firmware on all five other joints, so it is treated
# as stale here. If the wrist has a cable constraint that makes 180 unwise,
# tighten THIS table -- the arm will not stop you before 180.
_PIPER_LIMITS_DEG = {
    'joint1': (-154.0, 154.0),
    'joint2': (0.0, 195.0),
    'joint3': (-175.0, 0.0),
    'joint4': (-106.0, 106.0),
    'joint5': (-75.0, 75.0),
    'joint6': (-180.0, 180.0),
}

# joint2 and joint3 have a mechanical bound at exactly 0 deg, and the LEADER's
# home is not the follower's to the degree: the leader's shoulder rests about
# -1.2 deg past that zero, so every frame near rest clamped to exactly 0.000
# and logged "clamped to URDF limit -- suspicious CAN read?". That warning was
# describing a calibration offset, not a bad CAN read. This allowance absorbs
# it. It is deliberately small: a few degrees of slack on a bound the follower
# enforces in firmware anyway, not a licence to drive past it.
ZERO_BOUND_SLACK_DEG = 5.0

REAL_JOINT_LIMITS_RAD = {}
for _name, (_lo_deg, _hi_deg) in _PIPER_LIMITS_DEG.items():
    if _lo_deg == 0.0:
        _lo_deg -= ZERO_BOUND_SLACK_DEG
    if _hi_deg == 0.0:
        _hi_deg += ZERO_BOUND_SLACK_DEG
    REAL_JOINT_LIMITS_RAD[_name] = (math.radians(_lo_deg), math.radians(_hi_deg))
del _name, _lo_deg, _hi_deg


def leader_joint_raw_to_real_rad(raw_deg_milli: int) -> float:
    """Leader 0.001-degree feedback -> true radians, NO axis-sign flip. This
    is the follower-arm counterpart of leader_joint_raw_to_sim_rad."""
    return raw_deg_milli * DEG_MILLI_TO_RAD


def real_rad_to_joint_ctrl_single(value_rad: float) -> float:
    """True radians -> the value to put in /joint_ctrl_single.position so
    that the driver's round(x * PIPER_ROS_CMD_FACTOR) reproduces the exact
    0.001-degree integer the leader reported."""
    return value_rad / DEG_MILLI_TO_RAD / PIPER_ROS_CMD_FACTOR


def joint_states_single_to_real_rad(value: float) -> float:
    """/joint_states_single.position[i] (i < 6) -> true radians, undoing
    the driver's 0.017444-per-degree constant."""
    return value / PIPER_ROS_STATE_RAD_PER_DEG * (math.pi / 180.0)


def clamp_real_joint(name: str, value_rad: float) -> ClampResult:
    """Clamp one arm joint to REAL_JOINT_LIMITS_RAD (raw URDF bounds)."""
    limits = REAL_JOINT_LIMITS_RAD.get(name)
    if limits is None:
        return ClampResult(value_rad, False)
    lo, hi = limits
    if value_rad < lo:
        return ClampResult(lo, True)
    if value_rad > hi:
        return ClampResult(hi, True)
    return ClampResult(value_rad, False)


@dataclass
class JointCtrlSingleFields:
    """The four JointState arrays for one /joint_ctrl_single message."""
    name: tuple
    position: tuple
    velocity: tuple
    effort: tuple


def build_joint_ctrl_single(
        arm_positions_rad, gripper_width_m: float,
        speed_percent: int, gripper_effort_nm: float) -> JointCtrlSingleFields:
    """Assemble /joint_ctrl_single fields for the piper_ros driver.

    arm_positions_rad: 6 true-radian targets in ARM_JOINT_NAMES order.
    gripper_width_m:   opening width (metres); driver multiplies by 1e6.
    speed_percent:     1..100 -> velocity[6] (MOVE-J speed); 0 -> velocity
                       left empty so the driver falls back to its own 100.
    gripper_effort_nm: clipped to the driver's accepted [0.5, 3.0] N*m.
    """
    if len(arm_positions_rad) != len(ARM_JOINT_NAMES):
        raise ValueError(f'expected {len(ARM_JOINT_NAMES)} arm positions')
    width = max(0.0, min(GRIPPER_MAX_WIDTH_M, float(gripper_width_m)))
    position = tuple(real_rad_to_joint_ctrl_single(p) for p in arm_positions_rad) + (width,)
    if speed_percent:
        speed = max(1, min(100, int(round(speed_percent))))
        velocity = (0.0,) * len(ARM_JOINT_NAMES) + (float(speed),)
    else:
        velocity = ()
    effort_nm = max(PIPER_ROS_GRIPPER_EFFORT_MIN_NM,
                    min(PIPER_ROS_GRIPPER_EFFORT_MAX_NM, float(gripper_effort_nm)))
    effort = (0.0,) * len(ARM_JOINT_NAMES) + (effort_nm,)
    return JointCtrlSingleFields(REAL_JOINT_STATE_NAMES, position, velocity, effort)
