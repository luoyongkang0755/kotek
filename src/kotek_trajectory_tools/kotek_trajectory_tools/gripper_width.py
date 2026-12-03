"""Sim gripper finger joints <-> gripper opening width.

Ground truth for the conversion is the Piper URDF
(``isaac_simulation`` -> ``piper_description/urdf/piper_description.urdf``):

- ``joint7``: prismatic, axis ``0 0 -1``, limit ``[0, 0.04]``
- ``joint8``: prismatic, axis ``0 0 1``,  limit ``[-0.04, 0]``

The two fingers move toward each other with opposite-signed positions, so the
opening width is ``joint7 - joint8`` (e.g. fully open: 0.02 - (-0.02) =
0.04 m). This matches ``piper_manipulator``'s command path
(``moveGripperToWidth``: ``joint7 = width/2, joint8 = -width/2``) and the
verified anchors from ``wall_mount.yaml``: ``gripper_open = 0.04`` and
``grasp_width = 0.018``.

Note: an older one-off script (``docs/wall_mount_e2e_50runs/
gripper_width_recorder.py``) used ``joint7 + joint8``. With the URDF limits
above that sums to ~0 across the whole stroke, so it cannot have been a
meaningful width; the ``-`` form is the one consistent with the URDF, the
manipulator's command convention, and the yaml anchors. Live confirmation is
recorded in docs/station_replay_integration.md once a recording run exists.
"""

# From the URDF <limit> elements (see module docstring).
JOINT7_LIMIT = (0.0, 0.04)
JOINT8_LIMIT = (-0.04, 0.0)

GRIPPER_MIN_WIDTH_M = 0.0
GRIPPER_MAX_WIDTH_M = JOINT7_LIMIT[1] - JOINT8_LIMIT[0]  # 0.04


def fingers_to_width(joint7: float, joint8: float) -> float:
    """(joint7, joint8) -> opening width in meters (= joint7 - joint8)."""
    return joint7 - joint8


def width_to_fingers(width_m: float) -> tuple:
    """Opening width -> (joint7, joint8) finger targets.

    Inverse of :func:`fingers_to_width`, clamped to the physical stroke so a
    garbled sample can't command a finger past its URDF limit.
    """
    width = max(GRIPPER_MIN_WIDTH_M, min(GRIPPER_MAX_WIDTH_M, width_m))
    return width / 2.0, -width / 2.0


def clamp_finger_positions(joint7: float, joint8: float) -> tuple:
    """Clamp raw finger readbacks to their URDF limits; returns (j7, j8, clamped?)."""
    j7 = max(JOINT7_LIMIT[0], min(JOINT7_LIMIT[1], joint7))
    j8 = max(JOINT8_LIMIT[0], min(JOINT8_LIMIT[1], joint8))
    return j7, j8, (j7 != joint7 or j8 != joint8)
