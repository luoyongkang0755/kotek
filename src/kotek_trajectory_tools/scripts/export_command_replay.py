"""Export ordered command and achieved-feedback tracks from the new MCAP."""

import argparse
import hashlib
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--station-source', required=True)
    parser.add_argument('--mcap', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--command-topic', default='/isaac_joint_commands',
                        help='raw input topic when the source sim uses a capture adapter')
    parser.add_argument('--require-symmetric-gripper', action='store_true',
                        help='reject independent explicit finger target centers')
    parser.add_argument('--arm-target-mode',
                        choices=('recorded_command', 'recorded_feedback'),
                        default='recorded_command',
                        help='simulation experiment: achieved arm path keeps original jaw commands')
    args = parser.parse_args()
    sys.path.insert(0, args.station_source)
    sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
    import yaml
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from kotek_msgs.action import GraspObject, PlaceObject
    from kotek_trajectory_tools.command_trajectory import build_payload, CommandTrajectory

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.mcap, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    commands, feedback, phases = [], [], []
    latest_clock = None
    action_types = {
        '/piper/grasp_object/_action/feedback': GraspObject.Impl.FeedbackMessage,
        '/piper/place_object/_action/feedback': PlaceObject.Impl.FeedbackMessage,
    }
    while reader.has_next():
        topic, data, receipt = reader.read_next()
        if topic == '/clock':
            clock = deserialize_message(data, Clock).clock
            latest_clock = clock.sec * 1000000000 + clock.nanosec
            continue
        if topic in action_types:
            if latest_clock is None:
                raise ValueError('action feedback before clock')
            msg = deserialize_message(data, action_types[topic])
            phases.append((latest_clock, receipt, msg.feedback.stage, msg.feedback.progress))
            continue
        if topic not in (args.command_topic, '/piper/joint_states'):
            continue
        msg = deserialize_message(data, JointState)
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        stream = commands if topic == args.command_topic else feedback
        stream.append((stamp, receipt, list(msg.name), list(msg.position)))
    config = yaml.safe_load(Path(args.config).read_text())
    payload = build_payload(commands, feedback, config['command_pre_roll_s'], phases)
    payload['arm_target_mode'] = args.arm_target_mode
    payload['joint_coordinate_frame'] = 'isaac_urdf'
    payload['command_source_topic'] = args.command_topic
    centers = []
    for _, _, names, positions in commands:
        values = dict(zip(names, positions))
        if 'joint7' in values or 'joint8' in values:
            if not all(name in values for name in ('joint7', 'joint8')):
                raise ValueError('incomplete explicit gripper command')
            centers.append(abs((values['joint7'] + values['joint8']) / 2))
    payload['explicit_gripper_center_offset_max_m'] = max(centers) if centers else None
    if args.require_symmetric_gripper and (not centers or max(centers) != 0.0):
        raise ValueError('recording has gripper targets not representable by width alone')
    payload['reference_phase_window_s'] = config['bag_reference_phase_window_s']
    payload['minimum_contact_gap_m'] = config['bag_min_contact_gap_m']
    if len(payload['contact_windows_s']) < config['expected_held_boxes']:
        raise ValueError('missing recorded close/open action phase evidence')
    trajectory = CommandTrajectory(payload)
    payload['source_mcap_sha256'] = hashlib.sha256(Path(args.mcap).read_bytes()).hexdigest()
    payload['station_source_sha256'] = {
        name: hashlib.sha256((Path(args.station_source) / 'kotek_teleop' / name)
                             .read_bytes()).hexdigest()
        for name in ('bag_replay.py', 'leader_mapping.py', 'piper_leader_node.py')}
    payload['adapter_sha256'] = hashlib.sha256(
        (Path(__file__).resolve().parents[1] / 'kotek_trajectory_tools/command_trajectory.py')
        .read_bytes()).hexdigest()
    Path(args.output).write_text(json.dumps(payload))
    print(json.dumps({key: value for key, value in payload.items()
                      if key not in ('command_samples', 'reference_samples')}, indent=2))
    print('command knots:', len(payload['command_samples']),
          'reference knots:', len(payload['reference_samples']),
          'duration:', trajectory.duration)


if __name__ == '__main__':
    main()
