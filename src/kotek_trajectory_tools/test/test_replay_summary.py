"""A completed trajectory alone must never count as a successful grasp task."""

import importlib.util
from pathlib import Path


SPEC = importlib.util.spec_from_file_location(
    'replay_summary', Path(__file__).resolve().parents[1]
    / 'scripts/summarize_isaac_replay.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def result():
    """Two lifted objects with completed motion and one exercised gate."""
    return {'trajectory_complete': True, 'base_parked': True,
            'gate_checks': {'pause': True}, 'box_max_lift_m': [0.2, 0.3]}


def summary(log, data=None):
    """Use the physical criteria from the validation profile."""
    return MODULE.summarize(data or result(), log, 2, 0.006, 0.005, 0.04)


def test_completed_empty_motion_is_not_success():
    assert not summary('')['physical_task_success']


def test_two_retained_objects_pass_but_slip_is_preserved():
    log = ('held sensor 1 by friction\nheld sensor 2 by friction\n'
           'SLIPPED sensor 2\nsensor1 HELD: d=0.001m drift=0.000m speed=0.0001\n'
           'sensor2 HELD: d=0.002m drift=0.0174m speed=0.0001\n')
    s = summary(log)
    assert s['physical_task_success']
    assert s['slip_reported_boxes'] == [2]
    assert s['last_held_measurements'][2]['drift_from_hold_m'] == 0.0174


def test_held_label_outside_contact_range_is_not_retention():
    log = ('held sensor 1 by friction\nheld sensor 2 by friction\n'
           'sensor1 HELD: d=0.001m drift=0.000m speed=0.0001\n'
           'sensor2 HELD: d=0.5m drift=0.5m speed=0.0001\n')
    assert not summary(log)['physical_task_success']


def test_failed_gate_overrides_physical_success():
    log = ('held sensor 1 by friction\nheld sensor 2 by friction\n'
           'sensor1 HELD: d=0.001m drift=0.000m speed=0.0001\n'
           'sensor2 HELD: d=0.002m drift=0.000m speed=0.0001\n')
    data = result()
    data['gate_checks']['pause'] = False
    assert not summary(log, data)['physical_task_success']


def test_strict_hold_check_rejects_wall_contact_after_a_large_slide():
    log = ('held sensor 1 by friction\nheld sensor 2 by friction\n'
           'SLIPPED sensor 1\nsensor1 HELD: d=0.001m drift=0.3m speed=0.0001\n'
           'sensor2 HELD: d=0.002m drift=0.000m speed=0.0001\n')
    report = MODULE.summarize(result(), log, 2, 0.006, 0.005, 0.04, max_drift=0.01)
    assert not report['physical_task_success']
    assert report['retained_boxes_at_last_heartbeat'] == [2]
