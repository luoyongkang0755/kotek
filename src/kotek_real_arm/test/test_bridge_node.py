"""ROS integration with fake observations/driver, only on isolated Docker DDS.

Run with --network none and no device mounts. No CAN, enable services or
physical robot endpoints exist in this test environment.
"""
import threading
import time

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from kotek_real_arm.bridge_node import RealArmBridge
from kotek_real_arm.driver_contract import (
    PIPER_ROS_CMD_FACTOR, PIPER_ROS_STATE_RAD_PER_DEG,
)


def wait_until(predicate, timeout=5):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError('timed out waiting for isolated test condition')


class Rig(Node):
    def __init__(self):
        super().__init__('fake_station')
        self.raw = [0, 20000, -30000, 0, 0, 0]
        self.width = 0.06
        self.held = True
        self.estop_active = False
        self.freeze = False
        self.feedback_enabled = True
        self.stale_stamps = False
        self.saved_stamp = None
        self.base_x = 0.0
        self.odom_enabled = True
        self.commands = []
        self.stops = 0
        self.state_pub = self.create_publisher(JointState, '/offline/state', 10)
        self.dead_pub = self.create_publisher(Bool, '/offline/deadman', 10)
        self.estop_pub = self.create_publisher(Bool, '/offline/estop', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom_pub = self.create_publisher(Odometry, '/offline/odom', 10)
        self.create_subscription(JointState, '/offline/command', self.command, 10)
        self.create_service(Trigger, '/offline/stop', self.stop)
        self.create_timer(0.02, self.tick)

    def tick(self):
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        if self.stale_stamps and self.saved_stamp:
            state.header.stamp = self.saved_stamp
        else:
            self.saved_stamp = state.header.stamp
        state.name = [f'joint{i}' for i in range(1, 7)] + ['gripper']
        state.position = [x / 1000 * PIPER_ROS_STATE_RAD_PER_DEG for x in self.raw] + [self.width]
        if self.feedback_enabled:
            self.state_pub.publish(state)
        self.dead_pub.publish(Bool(data=self.held))
        self.estop_pub.publish(Bool(data=self.estop_active))
        if self.odom_enabled:
            odom = Odometry()
            odom.pose.pose.orientation.w = 1.0
            odom.pose.pose.position.x = self.base_x
            self.odom_pub.publish(odom)

    def command(self, msg):
        self.commands.append(msg)
        if not self.freeze:
            self.raw = [round(x * PIPER_ROS_CMD_FACTOR) for x in msg.position[:6]]
            self.width = msg.position[6]

    def stop(self, request, response):
        self.stops += 1
        response.success = True
        return response


@pytest.fixture
def rig():
    rclpy.init(args=[
        '--ros-args', '-p', 'execution_enabled:=true', '-p', 'mapping_confirmed:=true',
        '-p', 'scene_confirmed:=true', '-p', 'stop_verified:=true',
        '-p', 'stop_service:=/offline/stop', '-p', 'state_topic:=/offline/state',
        '-p', 'command_topic:=/offline/command', '-p', 'deadman_topic:=/offline/deadman',
        '-p', 'estop_topic:=/offline/estop', '-p', 'odom_topic:=/offline/odom',
        '-p', 'tracking_timeout_s:=0.25',
    ])
    bridge, station = RealArmBridge(), Rig()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(bridge)
    executor.add_node(station)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = ActionClient(station, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=5)
    wait_until(lambda: bridge.actual is not None and time.monotonic() - bridge.started > 2.1)
    yield bridge, station, client
    executor.shutdown()
    thread.join(timeout=5)
    client.destroy()
    bridge.destroy_node()
    station.destroy_node()
    rclpy.shutdown()


def send(rig, delta=0.04, duration=1):
    bridge, station, client = rig
    target = list(bridge.actual[0])
    target[5] = -target[5] - delta  # model J6 = minus physical J6
    point = JointTrajectoryPoint(positions=target)
    point.time_from_start.sec = duration
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [f'joint{i}' for i in range(1, 7)]
    goal.trajectory.points = [point]
    future = client.send_goal_async(goal)
    wait_until(future.done)
    return future.result()


def test_successful_execution_has_correct_sign_and_complete_fields(rig):
    bridge, station, client = rig
    handle = send(rig)
    assert handle.accepted
    future = handle.get_result_async()
    wait_until(future.done)
    assert future.result().result.error_code == 0
    assert station.raw[5] > 0
    assert station.stops == 0
    assert station.commands
    assert all(len(m.name) == len(m.position) == len(m.velocity) == len(m.effort) == 7
               and m.velocity[6] == 10 for m in station.commands)


@pytest.mark.parametrize('reason', [
    'deadman', 'estop', 'odom', 'tracking', 'cancel', 'competitor',
    'feedback', 'stale_stamps', 'base_displacement',
])
def test_interruptions_request_stop_and_never_resume(rig, reason):
    bridge, station, client = rig
    handle = send(rig, delta=0.2, duration=3)
    assert handle.accepted
    future = handle.get_result_async()
    wait_until(lambda: len(station.commands) > 2)
    extra = None
    if reason == 'deadman':
        station.held = False
    elif reason == 'estop':
        station.estop_active = True
    elif reason == 'odom':
        station.odom_enabled = False
    elif reason == 'tracking':
        station.freeze = True
    elif reason == 'cancel':
        handle.cancel_goal_async()
    elif reason == 'feedback':
        station.feedback_enabled = False
    elif reason == 'stale_stamps':
        station.stale_stamps = True
    elif reason == 'base_displacement':
        station.base_x = 0.02
    else:
        extra = station.create_publisher(JointState, '/offline/command', 10)
    wait_until(future.done, timeout=6)
    wait_until(lambda: station.stops >= 1)
    count = len(station.commands)
    time.sleep(0.15)
    assert len(station.commands) == count
    station.held = True
    station.estop_active = False
    station.odom_enabled = True
    station.freeze = False
    if extra is not None:
        station.destroy_publisher(extra)
    assert bridge.fault
    assert not send(rig).accepted


def test_reject_overlapping_groups_and_excessive_rates(rig):
    assert not send(rig, delta=1.0, duration=1).accepted
    handle = send(rig, delta=0.1, duration=2)
    assert handle.accepted
    assert not send(rig).accepted
    handle.cancel_goal_async()
    future = handle.get_result_async()
    wait_until(future.done)


def test_disabled_mode_creates_no_driver_publisher():
    rclpy.init()
    node = RealArmBridge()
    try:
        assert node.command_pub is None
        assert node.stop_client is None
        with pytest.raises(ValueError, match='execution disabled'):
            node.guard(time.monotonic())
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cannot_enable_without_reviewed_stop():
    rclpy.init(args=['--ros-args', '-p', 'execution_enabled:=true'])
    try:
        with pytest.raises(ValueError, match='verified stop'):
            RealArmBridge()
    finally:
        rclpy.shutdown()
