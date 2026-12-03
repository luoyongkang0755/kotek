"""Reference mapping of a recorded sim sample onto the real Piper's
``/joint_ctrl_single`` JointState layout.

The layout below was verified against the REAL robot's own rosbag
(``data/20261013T055828Z_C01_PERT_FIXED_001``, topic ``/joint_ctrl_single``,
decoded with this workspace's Jazzy toolchain -- mcap storage is
distro-agnostic for ``sensor_msgs/JointState``), and cross-checked with the
``agilexrobotics/piper_ros`` humble driver's ``piper_ctrl_single_node.py``
(as documented in the CRG-Tohoku fork's README §8.2 and mirrored in
``kotek_teleop/leader_mapping.py``'s REAL section):

- ``name``      = [joint1, joint2, joint3, joint4, joint5, joint6, gripper]
- ``position[0..5]`` = absolute arm joint targets, rad
- ``position[6]``    = gripper opening width, m
- ``velocity[0..5]`` = unused (0.0 on the wire)
- ``velocity[6]``    = MOVE-J speed parameter, 1-100 (percent). This is a
  PER-MOVE speed setting, NOT a per-sample joint velocity -- the sim
  trajectory's ``velocity[]`` values must never be copied here.
- ``effort[6]``      = gripper effort, N*m, driver-clipped to [0.5, 3.0]

Station requirements this module enforces (from the station spec):
- All six arm joint names must be present -- a missing joint can be commanded
  to zero by the driver.
- Velocity and effort must be set explicitly -- missing values can default to
  full speed.

SAFETY SCOPE: this is a pure, offline builder. It returns a plain dict that a
*station-side* replay node (which owns deadman/e-stop/staleness gating and the
actual ``build_joint_ctrl_single``/``clamp_real_joint`` functions) is
responsible for sending. Nothing here publishes to ``/joint_ctrl_single``.
"""

REQUIRED_ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
REAL_JOINT_NAMES = REQUIRED_ARM_JOINTS + ['gripper']

GRIPPER_EFFORT_MIN_NM = 0.5
GRIPPER_EFFORT_MAX_NM = 3.0
MOVEJ_SPEED_MIN = 1
MOVEJ_SPEED_MAX = 100
DEFAULT_MOVEJ_SPEED_PERCENT = 50  # the piper_ros default observed on the wire


class RealArmCommandError(ValueError):
    """Raised when a recorded sample cannot be mapped onto /joint_ctrl_single."""


def clamp_gripper_effort(effort_nm: float) -> float:
    """Clamp gripper effort to the driver's [0.5, 3.0] N*m window."""
    return max(GRIPPER_EFFORT_MIN_NM, min(GRIPPER_EFFORT_MAX_NM, effort_nm))


def validate_movej_speed(speed_percent: float) -> float:
    """Validate (not clamp) the MOVE-J speed parameter: silently slowing a
    verified trajectory is a safety-relevant change, so out-of-range values
    are rejected, not clipped."""
    if not (MOVEJ_SPEED_MIN <= speed_percent <= MOVEJ_SPEED_MAX):
        raise RealArmCommandError(
            f'MOVE-J speed {speed_percent} outside [{MOVEJ_SPEED_MIN}, {MOVEJ_SPEED_MAX}]')
    return float(speed_percent)


def build_joint_ctrl_single_reference(
        arm_positions_rad: dict,
        gripper_width_m: float,
        movej_speed_percent: float = DEFAULT_MOVEJ_SPEED_PERCENT,
        gripper_effort_nm: float = 1.0) -> dict:
    """Map one recorded trajectory sample onto the verified
    ``/joint_ctrl_single`` JointState layout (as a plain dict).

    ``arm_positions_rad`` must contain ALL SIX arm joints by name -- a missing
    joint is rejected loudly rather than risk the driver zeroing it. All
    values must be finite. The gripper travels as a WIDTH in meters (the sim's
    joint7/joint8 pair must already be converted by ``gripper_width``).
    """
    import math

    missing = [n for n in REQUIRED_ARM_JOINTS if n not in arm_positions_rad]
    if missing:
        raise RealArmCommandError(
            f'arm_positions_rad missing required joints {missing}; the driver '
            'may command missing joints to zero')
    unknown = [n for n in arm_positions_rad if n not in REQUIRED_ARM_JOINTS]
    if unknown:
        raise RealArmCommandError(f'unexpected arm joints {unknown}')

    positions = []
    for name in REQUIRED_ARM_JOINTS:
        value = float(arm_positions_rad[name])
        if not math.isfinite(value):
            raise RealArmCommandError(f'joint {name} position is not finite: {value}')
        positions.append(value)
    width = float(gripper_width_m)
    if not math.isfinite(width) or width < 0.0:
        raise RealArmCommandError(f'gripper width invalid: {width}')

    speed = validate_movej_speed(float(movej_speed_percent))
    effort = clamp_gripper_effort(float(gripper_effort_nm))
    if not math.isfinite(effort):
        raise RealArmCommandError(f'gripper effort not finite: {effort}')

    return {
        'name': list(REAL_JOINT_NAMES),
        'position': positions + [width],
        'velocity': [0.0] * 6 + [speed],
        'effort': [0.0] * 6 + [effort],
    }
