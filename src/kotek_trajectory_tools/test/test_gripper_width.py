"""Tests for gripper_width: the sim finger-joint <-> width conversion."""
import math

from kotek_trajectory_tools import gripper_width as gw


def test_fully_open_anchor():
    # yaml gripper_open = 0.04; URDF limits give j7=+0.02, j8=-0.02.
    assert math.isclose(gw.fingers_to_width(0.02, -0.02), 0.04, abs_tol=1e-9)


def test_grasp_anchor():
    # yaml grasp_width = 0.018 -> per-finger half-width targets.
    assert math.isclose(gw.fingers_to_width(0.009, -0.009), 0.018, abs_tol=1e-9)


def test_closed():
    assert gw.fingers_to_width(0.0, 0.0) == 0.0


def test_width_to_fingers_inverts():
    for w in (0.0, 0.018, 0.04):
        j7, j8 = gw.width_to_fingers(w)
        assert math.isclose(gw.fingers_to_width(j7, j8), w, abs_tol=1e-12)
        assert j7 > 0 and j8 < 0


def test_width_to_fingers_clamps_to_stroke():
    j7, j8 = gw.width_to_fingers(1.0)  # absurd input
    assert j7 == gw.JOINT7_LIMIT[1] and j8 == gw.JOINT8_LIMIT[0]
    assert gw.fingers_to_width(j7, j8) == gw.GRIPPER_MAX_WIDTH_M


def test_clamp_finger_positions():
    assert gw.clamp_finger_positions(0.05, -0.05) == (0.04, -0.04, True)
    assert gw.clamp_finger_positions(0.01, -0.02) == (0.01, -0.02, False)


def test_plus_form_is_not_width():
    # Guard against regressing to the old recorder's j7+j8 form: with the
    # URDF's opposing-sign convention it collapses to ~0 across the stroke.
    assert gw.fingers_to_width(0.02, -0.02) != 0.0
