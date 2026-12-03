"""Read-only live arm preflight: subscriptions and discovery, no publishers/services."""

import argparse
import json
import math
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start-joints', type=float, nargs=6, required=True)
    parser.add_argument('--start-width', type=float, required=True)
    parser.add_argument('--duration', type=float, default=10.0)
    args = parser.parse_args()
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool
    from kotek_teleop.leader_mapping import joint_states_single_to_real_rad

    rclpy.init()
    node = rclpy.create_node('bag_readonly_preflight')
    latest = {}
    counts = {}
    names = [f'joint{i}' for i in range(1, 7)]

    def save(topic, value):
        latest[topic] = (time.monotonic(), value)
        counts[topic] = counts.get(topic, 0) + 1

    def arm(msg):
        positions = dict(zip(msg.name, msg.position))
        if (len(msg.name) == len(msg.position) and len(positions) == len(msg.name)
                and len(msg.name) > 6 and msg.name[6] == 'gripper'
                and all(name in positions for name in names)):
            joints = [joint_states_single_to_real_rad(positions[n]) for n in names]
            width = float(msg.position[6])
            if all(math.isfinite(v) for v in joints + [width]):
                save('arm', {'joints_rad': joints, 'width_m': width})

    def odom(msg):
        p = msg.pose.pose.position
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        values = [p.x, p.y, v.x, v.y, w.z]
        if all(math.isfinite(v) for v in values):
            save('odom', values)

    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(JointState, '/joint_states_single', arm, qos)
    node.create_subscription(Odometry, '/odom', odom, qos)
    node.create_subscription(Bool, '/teleop/deadman', lambda m: save('deadman', m.data), qos)
    node.create_subscription(Bool, '/teleop/estop', lambda m: save('estop', m.data), qos)
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, '/teleop/estop', lambda m: save('estop', m.data), retained)
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        report = {'hardware_commands_sent': False, 'hardware_execution_validated': False,
                  'sample_counts': counts,
                  'latest': {k: {'age_s': now-t, 'value': v} for k, (t, v) in latest.items()},
                  'arm_command_publishers': [
                      {'node': p.node_name, 'namespace': p.node_namespace}
                      for p in node.get_publishers_info_by_topic('/joint_ctrl_single')]}
        checks = {'fresh_arm': 'arm' in latest and now-latest['arm'][0] <= 0.25,
                  'fresh_odom': 'odom' in latest and now-latest['odom'][0] <= 0.5,
                  'fresh_released_deadman': 'deadman' in latest and
                  now-latest['deadman'][0] <= 0.2 and latest['deadman'][1] is False,
                  'known_clear_estop': 'estop' in latest and latest['estop'][1] is False}
        if 'arm' in latest:
            actual = latest['arm'][1]
            errors = [abs(x-y) for x, y in zip(actual['joints_rad'], args.start_joints)]
            report['start_joint_errors_rad'] = errors
            report['start_width_error_m'] = abs(actual['width_m']-args.start_width)
            checks['start_pose_matches'] = max(errors) <= 0.03 and report['start_width_error_m'] <= 0.003
        else:
            checks['start_pose_matches'] = False
        checks['base_stationary'] = ('odom' in latest and
                                     math.hypot(*latest['odom'][1][2:4]) <= 0.005 and
                                     abs(latest['odom'][1][4]) <= 0.005)
        report['checks'] = checks
        report['telemetry_start_conditions_pass'] = all(checks.values())
        print(json.dumps(report, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
