"""Prepared hardware candidates must reject stale provenance and implicit axes."""

import hashlib
import json

import pytest

from kotek_trajectory_tools.prepared_replay import load_prepared_trajectory


@pytest.fixture
def prepared(tmp_path):
    source = tmp_path / 'source.mcap'
    source.write_bytes(b'test recording')
    filenames = ('leader_mapping.py', 'bag_replay.py', 'piper_leader_node.py',
                 'command_trajectory.py')
    for name in filenames:
        (tmp_path / name).write_text(name)
    samples = [{'time_s': t, 'joints': [0, 0, 0, 0, 0, 0.5], 'width_m': 0.04}
               for t in (0, 1)]
    payload = {'format': 'station_command_reference_v1',
               'joint_coordinate_frame': 'isaac_urdf',
               'arm_target_mode': 'recorded_command',
               'command_samples': samples, 'reference_samples': samples,
               'contact_windows_s': [], 'reference_phase_window_s': 0.25,
               'minimum_contact_gap_m': 0.003,
               'source_mcap_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
               'station_source_sha256': {
                   name: hashlib.sha256((tmp_path / name).read_bytes()).hexdigest()
                   for name in filenames[:3]},
               'adapter_sha256': hashlib.sha256(
                   (tmp_path / filenames[3]).read_bytes()).hexdigest()}
    path = tmp_path / 'trajectory.json'
    path.write_text(json.dumps(payload))
    return path, source, tmp_path, payload


def test_valid_prepared_candidate_converts_axis_once(prepared):
    path, source, directory, _ = prepared
    trajectory = load_prepared_trajectory(path, source, directory, 0.25, 0.003)
    assert trajectory.target_at(0.5).joints[-1] == -0.5


@pytest.mark.parametrize('filename', ['source.mcap', 'leader_mapping.py', 'bag_replay.py',
                                     'piper_leader_node.py', 'command_trajectory.py'])
def test_changed_recording_or_runtime_is_rejected(prepared, filename):
    path, source, directory, _ = prepared
    (directory / filename).write_text('modified')
    with pytest.raises(ValueError, match='checksum|code mismatch'):
        load_prepared_trajectory(path, source, directory, 0.25, 0.003)


@pytest.mark.parametrize('key,value', [('joint_coordinate_frame', 'real'),
                                      ('arm_target_mode', 'recorded_feedback')])
def test_unvalidated_mode_or_implicit_coordinate_path_is_rejected(prepared, key, value):
    path, source, directory, payload = prepared
    payload[key] = value
    path.write_text(json.dumps(payload))
    with pytest.raises(ValueError):
        load_prepared_trajectory(path, source, directory, 0.25, 0.003)


@pytest.mark.parametrize('phase,gap', [(0.5, 0.003), (0.25, 0.001),
                                     (float('nan'), 0.003)])
def test_changed_validation_budget_is_rejected(prepared, phase, gap):
    path, source, directory, _ = prepared
    with pytest.raises(ValueError, match='budget'):
        load_prepared_trajectory(path, source, directory, phase, gap)
