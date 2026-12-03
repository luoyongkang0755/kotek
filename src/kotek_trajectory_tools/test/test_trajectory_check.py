"""Tests for trajectory_check: offline data-quality checks."""
import copy

from kotek_trajectory_tools.trajectory_check import check_trajectory

JOINTS = [f'joint{i}' for i in range(1, 7)] + ['joint7', 'joint8']


def make_samples(n=100, dt=0.02, wall_dt=0.02):
    samples = []
    for i in range(n):
        samples.append({
            't_sim': 1000.0 + i * dt,
            't_wall': 1700000000.0 + i * wall_dt,
            'pos': {
                'joint1': 0.1, 'joint2': 0.2, 'joint3': -0.3,
                'joint4': 0.4, 'joint5': -0.5, 'joint6': 0.6,
                'joint7': 0.02, 'joint8': -0.02,
            },
            'vel': {j: 0.0 for j in JOINTS},
        })
    return samples


GOOD_META = {'cmd_vel': {'samples': 0, 'max_abs_linear': 0.0, 'max_abs_angular': 0.0}}


def checks(report):
    return {f.check: f for f in report.findings}


def test_good_trajectory_passes():
    report = check_trajectory(make_samples(), GOOD_META)
    assert report.ok
    c = checks(report)
    assert c['base.parked'].level == 'ok'
    assert 'zero /cmd_vel samples' in c['base.parked'].detail


def test_missing_joint_fails():
    samples = make_samples()
    for s in samples:
        del s['pos']['joint4']
        del s['vel']['joint4']
    report = check_trajectory(samples, GOOD_META)
    assert not report.ok
    assert checks(report)['joints.complete'].level == 'fail'


def test_nonfinite_fails():
    samples = make_samples()
    samples[50]['pos']['joint2'] = float('inf')
    assert not check_trajectory(samples, GOOD_META).ok


def test_time_regression_fails():
    samples = make_samples()
    samples[60]['t_sim'] = samples[59]['t_sim']  # duplicate
    samples[70]['t_sim'] = samples[69]['t_sim'] - 1.0  # rewind
    report = check_trajectory(samples, GOOD_META)
    assert not report.ok
    assert checks(report)['time.monotonic'].level == 'fail'


def test_large_gap_warns_not_fails():
    samples = make_samples()
    samples[50]['t_sim'] += 5.0  # 5 s hole in the recording
    report = check_trajectory(samples, GOOD_META)
    assert report.ok
    assert checks(report)['time.jumps'].level == 'warn'


def test_wall_clock_regression_fails():
    samples = make_samples()
    samples[80]['t_wall'] -= 10.0
    assert not check_trajectory(samples, GOOD_META).ok


def test_duration_bounds():
    report = check_trajectory(make_samples(n=10, dt=0.02), GOOD_META)  # 0.18 s
    assert checks(report)['duration'].level == 'fail'
    report = check_trajectory(make_samples(n=100, dt=0.02), GOOD_META)  # ~2 s
    assert checks(report)['duration'].level == 'fail'
    report = check_trajectory(
        make_samples(n=1000, dt=0.02), GOOD_META,
        min_duration_s=1.0, max_duration_s=30.0)  # ~20 s
    assert report.ok


def test_expected_start_end_pose():
    samples = make_samples()
    start = {j: samples[0]['pos'][j] for j in JOINTS[:6]}
    report = check_trajectory(samples, GOOD_META, expected_start_pose=start)
    assert checks(report)['pose.start'].level == 'ok'
    bad = copy.deepcopy(start)
    bad['joint1'] += 1.0
    report = check_trajectory(samples, GOOD_META, expected_start_pose=bad)
    assert checks(report)['pose.start'].level == 'fail'


def test_gripper_width_out_of_stroke_fails():
    samples = make_samples()
    for s in samples:
        s['pos']['joint7'] = 0.02
        s['pos']['joint8'] = +0.02  # wrong sign convention -> width ~0 / out of stroke
    report = check_trajectory(samples, GOOD_META)
    assert checks(report)['gripper.width'].level == 'fail'


def test_base_moved_fails():
    meta = {'cmd_vel': {'samples': 10, 'max_abs_linear': 0.5, 'max_abs_angular': 0.0}}
    report = check_trajectory(make_samples(), meta)
    assert not report.ok
    assert checks(report)['base.parked'].level == 'fail'


def test_cmd_vel_all_zero_ok():
    meta = {'cmd_vel': {'samples': 500, 'max_abs_linear': 0.0, 'max_abs_angular': 0.0}}
    report = check_trajectory(make_samples(), meta)
    assert checks(report)['base.parked'].level == 'ok'


def test_no_cmd_vel_evidence_warns():
    report = check_trajectory(make_samples(), {})
    assert report.ok  # warn must not fail the data
    assert checks(report)['base.parked'].level == 'warn'


def test_empty_trajectory_fails():
    assert not check_trajectory([], GOOD_META).ok
