"""Thin rclpy recorder node: sim joint feedback -> JSONL trajectory file.

Run alongside the wall-mount demo (README §7.2) AFTER the 45 s warm-up, in
the same container as ``wall_mount_task``::

    ros2 run kotek_trajectory_tools sim_trajectory_recorder \
        --ros-args -p output_dir:=/workspace/data/sim_trajectories/my_run

then run ``wall_mount_task``, and stop the recorder (Ctrl+C) after the task
prints COMPLETE. The output directory must be on a host-persisted mount
(compose maps ../data -> /workspace/data); the default /tmp is container-
ephemeral and will be lost on exit.

Records, per sample: t_sim (message header stamp -- the sim clock the whole
stack runs on), t_wall (receive time, gap detection), and the full position/
velocity maps from /piper/joint_states (the isaac_joint_bridge republish of
Isaac's arm articulation state: joint1..6 + finger joints joint7/joint8).
It also counts /cmd_vel traffic as base-park evidence -- the wall-mount demo
is required to have no base commands at all.

This node only SUBSCRIBES. It never publishes, and never touches real-robot
topics. Isolation rule: record only on the sim's non-default ROS_DOMAIN_ID
(77 in every verified run) -- never on domain 0, where the real-arm teleop
container lives.
"""
import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist

from .record_format import sample_to_line


class SimTrajectoryRecorder(Node):

    def __init__(self):
        super().__init__('sim_trajectory_recorder')
        self.declare_parameter('joint_state_topic', '/piper/joint_states')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('output_dir', '/tmp/sim_trajectory')
        self.declare_parameter('label', '')

        self._output_dir = self.get_parameter('output_dir').value
        os.makedirs(self._output_dir, exist_ok=True)
        self._path = os.path.join(self._output_dir, 'trajectory.jsonl')
        self._meta_path = os.path.join(self._output_dir, 'meta.json')
        self._file = open(self._path, 'w', encoding='utf-8')

        self._n_samples = 0
        self._first_t_sim = None
        self._last_t_sim = None
        self._joint_names_seen = []
        self._cmd_vel_count = 0
        self._cmd_vel_max_lin = 0.0
        self._cmd_vel_max_ang = 0.0

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            JointState, self.get_parameter('joint_state_topic').value,
            self._joint_state_cb, sensor_qos)
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value,
            self._cmd_vel_cb, 10)

        self.get_logger().info(
            f'recording {self.get_parameter("joint_state_topic").value} -> {self._path} '
            f'(BEST_EFFORT, raw stamps; stop with Ctrl+C after the task prints COMPLETE)')

    def _joint_state_cb(self, msg: JointState):
        if not msg.name or len(msg.name) != len(msg.position):
            return
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) \
            else {n: float('nan') for n in msg.name}
        line = sample_to_line(
            t_sim, time.time(), dict(zip(msg.name, msg.position)), vel)
        self._file.write(line + '\n')
        self._n_samples += 1
        if self._n_samples == 1:
            self._joint_names_seen = list(msg.name)
            self._first_t_sim = t_sim
        self._last_t_sim = t_sim

    def _cmd_vel_cb(self, msg: Twist):
        self._cmd_vel_count += 1
        self._cmd_vel_max_lin = max(
            self._cmd_vel_max_lin,
            abs(msg.linear.x), abs(msg.linear.y), abs(msg.linear.z))
        self._cmd_vel_max_ang = max(
            self._cmd_vel_max_ang,
            abs(msg.angular.x), abs(msg.angular.y), abs(msg.angular.z))

    def finalize(self):
        """Flush + write meta.json. Called on clean shutdown (Ctrl+C)."""
        meta = {
            'label': self.get_parameter('label').value,
            'joint_state_topic': self.get_parameter('joint_state_topic').value,
            'cmd_vel_topic': self.get_parameter('cmd_vel_topic').value,
            'joint_names': self._joint_names_seen,
            'samples': self._n_samples,
            't_sim_start': self._first_t_sim,
            't_sim_end': self._last_t_sim,
            'recorded_wall_unix': time.time(),
            'cmd_vel': {
                'samples': self._cmd_vel_count,
                'max_abs_linear': self._cmd_vel_max_lin,
                'max_abs_angular': self._cmd_vel_max_ang,
            },
        }
        with open(self._meta_path, 'w', encoding='utf-8') as f:
            json.dump(meta, f, indent=2)
        self.get_logger().info(
            f'wrote {self._n_samples} samples, meta -> {self._meta_path}')


def main(args=None):
    rclpy.init(args=args)
    node = SimTrajectoryRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finalize()
        node._file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
