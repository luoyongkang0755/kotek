"""Audit a finished command+feedback MCAP and export named command snapshots.

No ROS initialization, publishers or motor interfaces. Partial arm/finger
commands update the last complete validated state; omitted joints never zero.
The exported JSON is diagnostic input, not a hardware execution approval.
"""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mcap')
    parser.add_argument('--output', required=True)
    parser.add_argument('--command-topic', default='/isaac_joint_commands')
    args = parser.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry

    names = [f'joint{i}' for i in range(1, 9)]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.mcap, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    counts = Counter()
    groups = Counter()
    previous = {}
    backward = Counter()
    invalid = Counter()
    targets = None
    target_origin = None
    events = []
    latest_gripper_target = None
    maximum_gap = None
    command_widths = []
    actual_widths = []
    initial_xy = None
    base_drift = base_linear = base_angular = 0.0
    conflicts = 0
    duplicate_command_stamps = 0
    same_stamp_updates = {}
    first_receipt = last_receipt = None
    for_topic = args.command_topic

    while reader.has_next():
        topic, data, receipt = reader.read_next()
        counts[topic] += 1
        if first_receipt is None:
            first_receipt = receipt
        last_receipt = receipt
        if topic in (for_topic, '/piper/joint_states', '/isaac_joint_states'):
            msg = deserialize_message(data, JointState)
            stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            if topic in previous and stamp < previous[topic]:
                backward[topic] += 1
            if (len(msg.name) != len(msg.position)
                    or len(set(msg.name)) != len(msg.name)
                    or not all(math.isfinite(x) for x in msg.position)):
                invalid[topic] += 1
                continue
            positions = dict(zip(msg.name, msg.position))
            if topic == '/piper/joint_states':
                if not all(name in positions for name in names):
                    invalid[topic] += 1
                    continue
                width = positions['joint7'] - positions['joint8']
                actual_widths.append(width)
                if targets is None:
                    targets = {name: positions[name] for name in names}
                    target_origin = {'stamp_ns': stamp,
                                     'source': '/piper/joint_states',
                                     'positions': targets.copy()}
                if latest_gripper_target is not None:
                    gap = width - latest_gripper_target
                    if maximum_gap is None or gap > maximum_gap['difference_m']:
                        maximum_gap = {'stamp_ns': stamp, 'difference_m': gap,
                                       'actual_width_m': width,
                                       'commanded_width_m': latest_gripper_target}
            elif topic == for_topic:
                group = tuple(sorted(positions))
                groups[','.join(group)] += 1
                if not positions or any(name not in names for name in positions):
                    invalid[topic] += 1
                    continue
                if targets is None:
                    raise ValueError('commands precede complete initial feedback')
                if previous.get(topic) == stamp:
                    duplicate_command_stamps += 1
                    for name, value in positions.items():
                        if name in same_stamp_updates and same_stamp_updates[name] != value:
                            conflicts += 1
                else:
                    same_stamp_updates = {}
                same_stamp_updates.update(positions)
                targets.update(positions)
                if 'joint7' in positions or 'joint8' in positions:
                    latest_gripper_target = targets['joint7'] - targets['joint8']
                    command_widths.append(latest_gripper_target)
                # Preserve every publication. Equal header stamps may carry
                # changed targets: receipt order is evidence, not permission
                # to silently discard one of the original commands.
                events.append({'stamp_ns': stamp, 'receipt_ns': receipt,
                               'sequence': len(events),
                               'updated_names': list(msg.name),
                               'positions': targets.copy()})
            previous[topic] = stamp
        elif topic == '/odom':
            msg = deserialize_message(data, Odometry)
            p = msg.pose.pose.position
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            if not all(math.isfinite(x) for x in (p.x, p.y, v.x, v.y, w.z)):
                invalid[topic] += 1
                continue
            if initial_xy is None:
                initial_xy = (p.x, p.y)
            base_drift = max(base_drift, math.hypot(p.x - initial_xy[0], p.y - initial_xy[1]))
            base_linear = max(base_linear, math.hypot(v.x, v.y))
            base_angular = max(base_angular, abs(w.z))

    required = (for_topic, '/piper/joint_states', '/clock', '/odom')
    arm_group = ','.join(sorted(names[:6]))
    finger_group = ','.join(sorted(names[6:]))
    passed = (all(counts[t] for t in required) and groups[arm_group] > 0
              and groups[finger_group] > 0 and not invalid
              and not backward[for_topic])
    report = {
        'command_source_topic': for_topic,
        'source_mcap_sha256': hashlib.sha256(Path(args.mcap).read_bytes()).hexdigest(),
        'topic_counts': dict(counts), 'command_groups': dict(groups),
        'record_wall_duration_s': (last_receipt - first_receipt) / 1e9,
        'command_sim_duration_s': ((events[-1]['stamp_ns'] - events[0]['stamp_ns']) / 1e9
                                   if events else 0.0),
        'duplicate_command_stamps': duplicate_command_stamps,
        'conflicting_same_stamp_joint_updates': conflicts,
        'backward_timestamps': dict(backward), 'invalid_messages': dict(invalid),
        'initial_target_provenance': target_origin,
        'complete_command_events': len(events),
        'distinct_command_header_stamps': len({e['stamp_ns'] for e in events}),
        'commanded_width_range_m': [min(command_widths), max(command_widths)]
                                    if command_widths else None,
        'actual_width_range_m': [min(actual_widths), max(actual_widths)]
                                 if actual_widths else None,
        'largest_actual_minus_command_width': maximum_gap,
        'max_base_translation_m': base_drift,
        'max_base_linear_speed_m_s': base_linear,
        'max_base_yaw_speed_rad_s': base_angular,
        'command_recording_complete': bool(passed),
        'replay_timing_requires_policy': duplicate_command_stamps > 0,
        'hardware_replay_ready': False,
        'hardware_execution_validated': False,
    }
    output = Path(args.output)
    output.write_text(json.dumps(report, indent=2))
    output.with_name(output.stem + '_commands.json').write_text(json.dumps({
        'source_mcap_sha256': report['source_mcap_sha256'],
        'initial_target_provenance': target_origin,
        'events': events,
        'note': 'diagnostic snapshots only; validate timing/mapping before replay',
    }))
    print(json.dumps(report, indent=2))
    return 0 if passed else 2


if __name__ == '__main__':
    raise SystemExit(main())
