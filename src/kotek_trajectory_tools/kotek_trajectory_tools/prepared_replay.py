"""Validate prepared replay provenance before a node can arm playback."""

import hashlib
import json
import math
from pathlib import Path

from .command_trajectory import CommandTrajectory


def load_prepared_trajectory(path, source_mcap, module_dir, phase_window, contact_gap):
    """Reject changed source/code, implicit coordinates and changed budgets.

    This function performs file reads only: no ROS initialization or publishing.
    Mapping/scene confirmation and fresh live feedback remain node start gates.
    """
    payload = json.loads(Path(path).read_text())
    if payload.get('joint_coordinate_frame') != 'isaac_urdf':
        raise ValueError('prepared replay requires explicit isaac_urdf coordinates')
    if payload.get('arm_target_mode', 'recorded_command') != 'recorded_command':
        raise ValueError('unvalidated experimental arm target mode')
    source = Path(source_mcap)
    if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != payload['source_mcap_sha256']:
        raise ValueError('source MCAP missing or checksum mismatch')
    directory = Path(module_dir)
    for name in ('leader_mapping.py', 'bag_replay.py', 'piper_leader_node.py'):
        digest = hashlib.sha256((directory / name).read_bytes()).hexdigest()
        if digest != payload['station_source_sha256'][name]:
            raise ValueError(f'replay code mismatch: {name}')
    digest = hashlib.sha256((directory / 'command_trajectory.py').read_bytes()).hexdigest()
    if digest != payload['adapter_sha256']:
        raise ValueError('command adapter checksum mismatch')
    for configured, key in ((phase_window, 'reference_phase_window_s'),
                            (contact_gap, 'minimum_contact_gap_m')):
        if not math.isfinite(configured) or abs(configured - payload[key]) > 1e-9:
            raise ValueError(f'configured budget differs from prepared input: {key}')
    return CommandTrajectory(payload)
