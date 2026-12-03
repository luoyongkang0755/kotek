"""Command replay must retain squeeze targets and all existing feedback gates."""

import pytest

from kotek_teleop.bag_replay import Sample
from kotek_trajectory_tools.command_trajectory import (
    NAMES, CommandReplay, CommandTrajectory, build_payload,
    make_trajectory as prepared_trajectory)


def test_prepared_coordinates_flip_j6_exactly_once_without_mcap_loader(monkeypatch):
    from kotek_teleop.bag_replay import Trajectory

    def forbidden_loader(*args):
        raise AssertionError('prepared coordinates must not use implicit MCAP conversion')

    monkeypatch.setattr(Trajectory, '__init__', forbidden_loader)
    samples = [{'time_s': t, 'joints': [0, 0, 0, 0, 0, 0.5], 'width_m': 0.04}
               for t in (0, 1)]
    assert prepared_trajectory(samples, 'isaac_urdf').target_at(0.5).joints[-1] == -0.5
    assert prepared_trajectory(samples, 'real').target_at(0.5).joints[-1] == 0.5


@pytest.mark.parametrize('times', [(0, 0), (1, 2), (0, -1), (0, float('nan'))])
def test_prepared_sample_time_validation(times):
    samples = [{'time_s': t, 'joints': [0] * 6, 'width_m': 0.04} for t in times]
    with pytest.raises(ValueError):
        prepared_trajectory(samples)


def test_prepared_sample_rejects_unknown_frame():
    with pytest.raises(ValueError, match='coordinate frame'):
        prepared_trajectory([], 'unreviewed')


def feedback(stamp, receipt, width=0.04):
    """Complete zero-arm feedback with an object between the jaws."""
    return stamp, receipt, NAMES, [0.0] * 6 + [width / 2, -width / 2]


def test_same_stamp_last_update_per_joint_and_hold_missing():
    commands = [
        (2000000000, 20, ['joint1'], [0.5]),
        (2000000000, 21, ['joint7', 'joint8'], [0.009, -0.009]),
        (2000000000, 22, ['joint2'], [0.3]),
        (2000000000, 23, ['joint1'], [0.6]),
    ]
    p = build_payload(commands, [feedback(0, 0), feedback(4000000000, 40)], 1)
    assert p['raw_command_count'] == 4
    assert p['changed_same_stamp_joint_updates'] == 1
    middle = p['command_samples'][1]
    assert middle['joints'] == [0.6, 0.3, 0.0, 0.0, 0.0, 0.0]
    assert middle['width_m'] == pytest.approx(0.018)
    assert p['reference_samples'][-1]['width_m'] == 0.04


def make_trajectory():
    command = [{'time_s': t, 'joints': [0.0] * 6, 'width_m': 0.018} for t in (0, 2)]
    reference = [{'time_s': t, 'joints': [0.0] * 6, 'width_m': 0.04} for t in (0, 2)]
    return CommandTrajectory({'format': 'station_command_reference_v1',
                              'command_samples': command, 'reference_samples': reference,
                              'contact_windows_s': [[0, 2]]})


def test_blocked_grip_checks_feedback_without_losing_squeeze_command():
    t = make_trajectory()
    r = CommandReplay(t, 1.0, 0.03, 0.003, 0.2, 1.0)
    actual = Sample(0.0, (0.0,) * 6, 0.04)
    r.start(actual)
    target = r.step(0, True, False, actual)
    assert target.width_m == 0.018
    assert r.step(0.1, True, False, actual).width_m == 0.018
    assert r.elapsed == 0.1


def test_empty_gripper_cannot_pass_expected_object_opening():
    r = CommandReplay(make_trajectory(), 1.0, 0.03, 0.003, 0.2, 0.3)
    object_present = Sample(0, (0.0,) * 6, 0.04)
    empty = Sample(0, (0.0,) * 6, 0.018)
    with pytest.raises(ValueError):
        r.start(empty)
    r.start(object_present)
    r.step(0, True, False, object_present)
    for tick in range(1, 7):
        r.step(tick * 0.1, True, False, empty)
    assert r.state == 'aborted'
    assert r.elapsed == 0


def test_pause_and_estop_semantics_are_unchanged():
    r = CommandReplay(make_trajectory(), 1.0, 0.03, 0.003, 0.2, 1)
    actual = Sample(0, (0.0,) * 6, 0.04)
    r.start(actual)
    r.step(0, True, False, actual)
    r.step(0.1, True, False, actual)
    frozen = r.elapsed
    assert r.step(1, False, False, actual) is None
    r.step(10, True, False, actual)
    assert r.elapsed == frozen
    assert r.step(10.1, True, True, actual) is None
    assert r.step(10.2, True, False, actual) is None
    assert r.state == 'aborted'


def test_correlated_reference_phase_can_lead_without_increasing_angle_tolerance():
    t = make_trajectory()
    t.reference.samples[1] = Sample(2, (1.0,) + (0.0,) * 5, 0.04)
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    r.state = 'running'
    # At t=1 the recorded pose is 0.5 rad. The complete pose at t=1.2 is 0.6.
    assert r.matches(Sample(0, (0.6,) + (0.0,) * 5, 0.04), t.target_at(1))
    assert not r.matches(Sample(0, (0.9,) + (0.0,) * 5, 0.04), t.target_at(1))


def test_start_pose_tolerance_is_not_relaxed_by_phase_window():
    t = make_trajectory()
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    with pytest.raises(ValueError):
        r.start(Sample(0, (0.04,) * 6, 0.04))


def test_zero_order_hold_does_not_start_motion_before_first_update():
    t = make_trajectory()
    t.commands.samples[1] = Sample(2, (0.1,) * 6, 0.08)
    assert t.target_at(1).width_m == 0.018
    assert t.target_at(1).joints == (0.0,) * 6
    assert t.target_at(1).time_s == 1


def test_feedback_arm_experiment_preserves_squeeze_and_default_command_mode():
    t = make_trajectory()
    t.commands.samples[0] = Sample(0, (0.2,) * 6, 0.018)
    assert t.target_at(1).joints == (0.2,) * 6
    t.arm_target_mode = 'recorded_feedback'
    assert t.target_at(1).joints == (0.0,) * 6
    assert t.target_at(1).width_m == 0.018
    assert t.feedback_at(1).width_m == 0.04


def test_unknown_arm_target_mode_is_rejected():
    t = make_trajectory()
    payload = {'format': 'station_command_reference_v1',
               'command_samples': [{'time_s': s.time_s, 'joints': list(s.joints),
                                    'width_m': s.width_m} for s in t.commands.samples],
               'reference_samples': [{'time_s': s.time_s, 'joints': list(s.joints),
                                      'width_m': s.width_m} for s in t.reference.samples],
               'contact_windows_s': [], 'arm_target_mode': 'unchecked'}
    with pytest.raises(ValueError, match='arm target mode'):
        CommandTrajectory(payload)


def test_free_stroke_accepts_only_bounded_command_response_interval():
    t = make_trajectory()
    t.contact_windows = []
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    r.state = 'running'
    assert r.matches(Sample(0, (0.0,) * 6, 0.025), t.target_at(0))
    assert not r.matches(Sample(0, (0.0,) * 6, 0.05), t.target_at(0))


def test_cannot_mix_independent_joint_times_to_pass_path_check():
    t = make_trajectory()
    t.reference.samples[0] = Sample(0, (0.0, 0.1, 0, 0, 0, 0), 0.04)
    t.reference.samples[1] = Sample(2, (0.1, 0.0, 0, 0, 0, 0), 0.04)
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    r.state = 'running'
    # Each joint separately appears somewhere on the path, but never together.
    assert not r.matches(Sample(0, (0.1, 0.1, 0, 0, 0, 0), 0.04), t.target_at(1))


def test_missing_object_cannot_cross_close_checkpoint_into_lift():
    t = make_trajectory()
    t.contact_windows = [[1.0, 1.5]]
    t.checkpoints = [1.0, 1.5]
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 0.3)
    held = Sample(0, (0.0,) * 6, 0.04)
    empty = Sample(0, (0.0,) * 6, 0.018)
    r.start(held)
    r.step(0, True, False, held)
    for tick in range(1, 20):
        r.step(tick * 0.1, True, False, empty)
        assert r.elapsed < 1.0
    assert r.state == 'aborted'
    assert 'checkpoint timeout' in r.reason


def test_contact_rotation_can_follow_recorded_holding_width_envelope():
    t = make_trajectory()
    t.reference.samples[0] = Sample(0, (0.0,) * 6, 0.0332)
    t.reference.samples[1] = Sample(2, (0.0,) * 6, 0.04)
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    r.state = 'running'
    assert r.matches(Sample(0, (0.0,) * 6, 0.0357), t.target_at(1.8))
    assert not r.matches(Sample(0, (0.0,) * 6, 0.05), t.target_at(1.8))
    assert not r.matches(Sample(0, (0.0,) * 6, 0.018), t.target_at(1.8))


def test_contact_gap_is_required_even_if_recorded_envelope_contains_empty_width():
    t = make_trajectory()
    t.reference.samples[0] = Sample(0, (0.0,) * 6, 0.018)
    r = CommandReplay(t, 1, 0.03, 0.003, 0.2, 1)
    r.state = 'running'
    assert not r.matches(Sample(0, (0.0,) * 6, 0.018), t.target_at(0.5))
    assert not r.matches(Sample(0, (0.0,) * 6, 0.021), t.target_at(0.5))


def test_pause_snapshot_is_not_updated_by_drift_while_released():
    r = CommandReplay(make_trajectory(), 1, 0.03, 0.003, 0.2, 1)
    held = Sample(0, (0.0,) * 6, 0.04)
    moved = Sample(0, (0.1,) * 6, 0.04)
    r.start(held)
    r.step(0, True, False, held)
    r.step(0.1, False, False, held)
    r.step(0.2, False, False, moved)
    assert r.step(1, True, False, moved) is None
    assert r.state == 'aborted'


def test_recorded_action_phases_define_contact_validation_windows():
    command = [(2000000000, 20, ['joint7', 'joint8'], [0.009, -0.009])]
    refs = [feedback(0, 0), feedback(4000000000, 40)]
    phases = [(2300000000, 23, 'CLOSE_GRIPPER', 0.0),
              (2500000000, 25, 'CLOSE_GRIPPER', 1.0),
              (3500000000, 35, 'OPEN_GRIPPER', 0.0)]
    p = build_payload(command, refs, 1.0, phases)
    assert p['contact_windows_s'] == [[1.5, 2.5]]


@pytest.mark.parametrize('change', ['nan', 'unknown', 'backward', 'missing', 'uncovered'])
def test_invalid_streams_rejected(change):
    commands = [(2000000000, 20, ['joint1'], [0.1]),
                (3000000000, 30, ['joint1'], [0.2])]
    refs = [feedback(0, 0), feedback(4000000000, 40)]
    if change == 'nan':
        commands[0] = (2000000000, 20, ['joint1'], [float('nan')])
    elif change == 'unknown':
        commands[0] = (2000000000, 20, ['other'], [0.1])
    elif change == 'backward':
        commands.reverse()
    elif change == 'missing':
        refs = []
    elif change == 'uncovered':
        refs[-1] = feedback(2100000000, 21)
    with pytest.raises(ValueError):
        build_payload(commands, refs, 1.0)
