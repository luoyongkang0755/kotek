"""Combine playback telemetry with physical magnet events; never command ROS."""

import argparse
import json
from pathlib import Path
import re


def summarize(result, log, expected, max_gap, max_speed, minimum_lift, max_drift=None):
    """Keep completed motion separate from actual object retention."""
    declared = {int(x) for x in re.findall(r'held sensor (\d+) by friction', log)}
    slipped = {int(x) for x in re.findall(r'SLIPPED sensor (\d+)', log)}
    last = {}
    pattern = r'sensor(\d+) HELD: d=([\d.eE+-]+)m drift=([\d.eE+-]+)m speed=([\d.eE+-]+)'
    for box, gap, drift, speed in re.findall(pattern, log):
        last[int(box)] = {'face_gap_m': float(gap), 'drift_from_hold_m': float(drift),
                          'speed_m_s': float(speed)}
    retained = [box for box in declared if box in last
                and last[box]['face_gap_m'] <= max_gap
                and last[box]['speed_m_s'] <= max_speed
                and (max_drift is None or last[box]['drift_from_hold_m'] <= max_drift)]
    lifted = [i + 1 for i, height in enumerate(result.get('box_max_lift_m', []))
              if height >= minimum_lift]
    gates = result.get('gate_checks', {})
    success = (result.get('trajectory_complete', False)
               and result.get('base_parked', False)
               and all(gates.values())
               and (max_drift is None or not slipped)
               and len(set(retained) & set(lifted)) >= expected)
    return {
        'dynamic_gates_exercised': bool(gates),
        'dynamic_gates_pass': bool(gates) and all(gates.values()),
        'ever_declared_held_boxes': sorted(declared),
        'slip_reported_boxes': sorted(slipped),
        'lifted_boxes': lifted,
        'last_held_measurements': last,
        'retained_boxes_at_last_heartbeat': sorted(retained),
        'physical_task_success': success,
        'holding_drift_limit_m': max_drift,
        'hardware_execution_validated': False,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--result', required=True)
    parser.add_argument('--log', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    import yaml
    config = yaml.safe_load(Path(args.config).read_text())
    path = Path(args.result)
    result = json.loads(path.read_text())
    summary = summarize(result, Path(args.log).read_text(errors='replace'),
                        config['expected_held_boxes'], config['held_face_gap_limit_m'],
                        config['held_speed_limit_m_s'], config['minimum_lift_m'],
                        config.get('held_drift_limit_m'))
    result['physical_summary'] = summary
    path.write_text(json.dumps(result, indent=2))
    print(json.dumps(summary, indent=2))
    return 0 if summary['physical_task_success'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
