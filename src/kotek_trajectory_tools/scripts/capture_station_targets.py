"""Isaac-only capture adapter using station target processing, never CAN.

MoveIt's bridge must publish /capture/raw_joint_commands. This tool merges
partial targets and emits only /isaac_joint_commands after the exact station
filter/limit/JointState encoding path. Record BOTH streams and export the raw
stream, otherwise playback would filter the same targets twice.
"""

import argparse
import os
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--station-source', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '77':
        raise RuntimeError('capture adapter is restricted to simulation domain 77')
    import yaml
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    sys.path.insert(0, args.station_source)
    sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
    from kotek_teleop import piper_leader_node as station
    from kotek_teleop.leader_mapping import (
        ARM_JOINT_NAMES, DEG_MILLI_TO_RAD, PIPER_ROS_CMD_FACTOR, OnePoleLowPass)
    from kotek_trajectory_tools.command_trajectory import NAMES, checked_positions

    config = yaml.safe_load(Path(args.config).read_text())
    rclpy.init()
    node = Node('capture_station_targets', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    controller = SimpleNamespace()
    controller.get_logger = node.get_logger
    controller._max_joint_rate = config['real_max_joint_rate_rad_s']
    controller._real_max_gripper_rate = config['real_max_gripper_rate_m_s']
    controller._real_speed_percent = config['real_speed_percent']
    controller._real_gripper_effort_nm = config['real_gripper_effort_nm']
    controller._arm_filters = {n: OnePoleLowPass(config['lowpass_fc_hz'])
                               for n in ARM_JOINT_NAMES}
    controller._gripper_filter = OnePoleLowPass(config['lowpass_fc_hz'])
    process = MethodType(station.PiperLeaderNode._process_real_target, controller)
    publisher = node.create_publisher(JointState, '/isaac_joint_commands', 10)
    targets = None
    received_command = False
    feedback_time = None
    previous_time = None

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def on_feedback(msg):
        nonlocal targets, feedback_time
        positions = checked_positions(msg.name, msg.position, complete=True)
        feedback_time = now()
        if targets is None:
            targets = positions.copy()
            controller._last_targets = {n: positions[n] for n in ARM_JOINT_NAMES}
            for name in ARM_JOINT_NAMES:
                controller._arm_filters[name].reset(positions[name])
            width = positions['joint7'] - positions['joint8']
            controller._last_gripper_width = width
            controller._gripper_filter.reset(width)

    def on_command(msg):
        nonlocal received_command
        update = checked_positions(msg.name, msg.position)
        if targets is None:
            raise RuntimeError('raw command before complete initial feedback')
        targets.update(update)
        width = targets['joint7'] - targets['joint8']
        if width < 0 or abs(targets['joint7'] + targets['joint8']) > 1e-9:
            raise RuntimeError('capture requires symmetric nonnegative jaw opening')
        received_command = True

    def tick():
        nonlocal previous_time
        current = now()
        dt = 1 / config['command_rate'] if previous_time is None else current - previous_time
        previous_time = current
        if not received_command:
            return
        if feedback_time is None or current - feedback_time > config['bag_feedback_stale_s']:
            raise RuntimeError('capture feedback stale')
        if not 0 < dt <= config['bag_max_tick_s']:
            raise RuntimeError('capture scheduling gap')
        if node.count_publishers('/isaac_joint_commands') != 1:
            raise RuntimeError('competing Isaac target publisher')
        msg = process(tuple(targets[n] for n in ARM_JOINT_NAMES),
                      targets['joint7'] - targets['joint8'], dt)
        output = JointState()
        output.header.stamp = node.get_clock().now().to_msg()
        output.name = list(NAMES)
        output.position = [round(x * PIPER_ROS_CMD_FACTOR) * DEG_MILLI_TO_RAD
                           for x in msg.position[:6]] + [
                               msg.position[6] / 2, -msg.position[6] / 2]
        publisher.publish(output)

    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(JointState, '/isaac_joint_states', on_feedback, qos)
    node.create_subscription(JointState, '/capture/raw_joint_commands', on_command, 10)
    node.create_timer(1 / config['command_rate'], tick)
    node.get_logger().info('Isaac-only station processing ready; no hardware publishers')
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
