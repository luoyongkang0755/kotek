"""Guarded FollowJointTrajectory endpoints, disabled unless explicitly reviewed.

This replaces the Isaac execution bridge, not the robot driver. It has no CAN
or enable interface. Software command inhibition alone cannot stop a latched
MOVE-J: hardware execution requires a verified station Trigger stop service.
See docs/real_arm_moveit.md for deployment prerequisites and limitations.
"""
import math
import signal
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from kotek_teleop.leader_mapping import JOINT_AXIS_SIGN

from kotek_real_arm.execution import (
    MODEL_NAMES, Limits, Plan, TargetProcessor, driver_feedback, tracking_ok,
)


class RealArmBridge(Node):
    """Serialize arm/gripper goals and fail closed on missing safety inputs."""

    def __init__(self):
        super().__init__('real_arm_bridge')
        defaults = {
            'execution_enabled': False, 'mapping_confirmed': False,
            'scene_confirmed': False, 'stop_verified': False,
            'state_topic': '/joint_states_single', 'command_topic': '/joint_ctrl_single',
            'deadman_topic': '/teleop/deadman', 'estop_topic': '/teleop/estop',
            'odom_topic': '/odom', 'stop_service': '',
            'command_rate': 50.0, 'feedback_stale_s': 0.20, 'deadman_stale_s': 0.20,
            'source_stamp_tolerance_s': 0.50,
            'odom_stale_s': 0.50, 'max_tick_gap_s': 0.10,
            'settle_timeout_s': 5.0, 'tracking_timeout_s': 1.0,
            'max_duration_s': 180.0,
            'base_translation_m': 0.005, 'base_rotation_rad': 0.01,
            'base_linear_m_s': 0.005, 'base_angular_rad_s': 0.005,
            'max_width_m': 0.065, 'max_joint_rate_rad_s': 0.30,
            'max_width_rate_m_s': 0.02, 'lowpass_hz': 10.0,
            'speed_percent': 10, 'gripper_effort_nm': 1.0,
            'arm_tolerance_rad': 0.03, 'width_tolerance_m': 0.003,
        }
        self.cfg = {
            name: self.declare_parameter(
                name, value, ParameterDescriptor(read_only=True)).value
            for name, value in defaults.items()
        }
        if self.has_parameter('use_sim_time') and self.get_parameter('use_sim_time').value:
            raise ValueError('real arm execution must use wall time')
        for name in defaults:
            if isinstance(defaults[name], float) and (
                    not math.isfinite(self.cfg[name]) or self.cfg[name] <= 0):
                raise ValueError(f'{name} must be positive and finite')
        self.limits = Limits(
            max_width=self.cfg['max_width_m'], joint_rate=self.cfg['max_joint_rate_rad_s'],
            width_rate=self.cfg['max_width_rate_m_s'], cutoff=self.cfg['lowpass_hz'],
            speed=self.cfg['speed_percent'], effort=self.cfg['gripper_effort_nm'],
            arm_tolerance=self.cfg['arm_tolerance_rad'],
            width_tolerance=self.cfg['width_tolerance_m'])
        self.enabled = self.cfg['execution_enabled']
        if self.enabled and not all(self.cfg[n] for n in (
                'mapping_confirmed', 'scene_confirmed', 'stop_verified', 'stop_service')):
            raise ValueError(
                'execution requires reviewed mapping, scene and verified stop service')
        self.lock = threading.RLock()
        self.cb = ReentrantCallbackGroup()
        self.started = time.monotonic()
        self.actual = None
        self.state_at = self.deadman_at = self.odom_at = -math.inf
        self.deadman = False
        self.estop = None  # A received CLEAR state is mandatory before execution.
        self.odom = None
        self.anchor = None
        self.busy = False
        self.fault = ''  # Any execution failure requires an explicit process restart.
        self.interrupted = ''
        self.last_state_stamp = None
        self.stop_pending = None
        self.state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.command_pub = None
        self.stop_client = None
        if self.enabled:
            self.command_pub = self.create_publisher(JointState, self.cfg['command_topic'], 10)
            self.stop_client = self.create_client(
                Trigger, self.cfg['stop_service'], callback_group=self.cb)
        self.create_subscription(JointState, self.cfg['state_topic'], self.on_state, 10,
                                 callback_group=self.cb)
        self.create_subscription(Bool, self.cfg['deadman_topic'], self.on_deadman, 10,
                                 callback_group=self.cb)
        # Volatile copy also supports a non-latched publisher. Transient-local
        # copy catches an already asserted station e-stop across node restarts.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, self.cfg['estop_topic'], self.on_estop, latched,
                                 callback_group=self.cb)
        self.create_subscription(Bool, self.cfg['estop_topic'], self.on_estop, 10,
                                 callback_group=self.cb)
        self.create_subscription(Odometry, self.cfg['odom_topic'], self.on_odom, 10,
                                 callback_group=self.cb)
        self.create_timer(0.1, self.check_stop_timeout, callback_group=self.cb)
        self.servers = []
        for group in ('arm', 'gripper'):
            self.servers.append(ActionServer(
                self, FollowJointTrajectory, f'{group}_controller/follow_joint_trajectory',
                goal_callback=lambda goal, g=group: self.on_goal(goal, g),
                cancel_callback=lambda handle: CancelResponse.ACCEPT,
                execute_callback=lambda handle, g=group: self.execute(handle, g),
                callback_group=self.cb))
        self.get_logger().info(
            f'Real bridge ready, execution_enabled={self.enabled}; no motor enable performed')

    def on_state(self, msg):
        """Publish model feedback only for valid, advancing driver observations."""
        with self.lock:
            try:
                arm, width, model = driver_feedback(msg.name, msg.position)
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                if stamp <= 0 or (self.last_state_stamp is not None
                                  and stamp <= self.last_state_stamp):
                    raise ValueError('driver feedback timestamp did not advance')
                if abs(self.get_clock().now().nanoseconds - stamp) * 1e-9 > self.cfg[
                        'source_stamp_tolerance_s']:
                    raise ValueError('driver feedback source time is stale or clocks disagree')
                self.last_state_stamp = stamp
                self.actual = (arm, width)
                self.state_at = time.monotonic()
                output = JointState()
                output.header.stamp = self.get_clock().now().to_msg()
                output.name = list(MODEL_NAMES)
                output.position = list(model)
                self.state_pub.publish(output)
            except ValueError as error:
                if self.busy:
                    self.interrupted = str(error)

    def destroy_node(self):
        """Destroy action endpoints explicitly, including their status publishers."""
        for server in self.servers:
            server.destroy()
        self.servers.clear()
        return super().destroy_node()

    def on_deadman(self, msg):
        with self.lock:
            self.deadman = msg.data
            self.deadman_at = time.monotonic()
            if self.busy and not msg.data:
                self.interrupted = 'deadman released'

    def on_estop(self, msg):
        with self.lock:
            self.estop = msg.data
            if self.busy and msg.data:
                self.interrupted = 'e-stop asserted'

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        data = (p.x, p.y, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z)
        with self.lock:
            norm = sum(x * x for x in (q.x, q.y, q.z, q.w))
            if not all(math.isfinite(x) for x in data) or abs(norm - 1) > 0.01:
                if self.busy:
                    self.interrupted = 'invalid base odometry'
                return
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.odom = (p.x, p.y, yaw, math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z),
                         math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z))
            self.odom_at = time.monotonic()

    def guard(self, now):
        """All publishing decisions use monotonic receipt freshness and one lock."""
        if not self.enabled:
            raise ValueError('execution disabled: feedback/plan inspection only')
        if self.fault or self.interrupted:
            raise ValueError(self.fault or self.interrupted)
        if now - self.started < 2.0:
            raise ValueError('waiting for ROS graph discovery')
        if self.actual is None or now - self.state_at > self.cfg['feedback_stale_s']:
            raise ValueError('missing or stale real-arm feedback')
        if not self.deadman or now - self.deadman_at > self.cfg['deadman_stale_s']:
            raise ValueError('deadman not held or stale')
        if self.estop is not False:
            raise ValueError('received clear e-stop state required')
        if self.odom is None or now - self.odom_at > self.cfg['odom_stale_s']:
            raise ValueError('missing or stale base odometry')
        x, y, yaw, linear, angular = self.odom
        if (linear > self.cfg['base_linear_m_s']
                or angular > self.cfg['base_angular_rad_s']):
            raise ValueError('base is moving')
        if self.anchor:
            ax, ay, heading = self.anchor
            rotation = abs(math.atan2(math.sin(yaw - heading), math.cos(yaw - heading)))
            if (math.hypot(x - ax, y - ay) > self.cfg['base_translation_m']
                    or rotation > self.cfg['base_rotation_rad']):
                raise ValueError('base moved from task anchor')
        if self.count_publishers(self.cfg['command_topic']) != 1:
            raise ValueError('competing arm command publisher or graph unavailable')
        if self.count_publishers(self.cfg['state_topic']) != 1:
            raise ValueError('exactly one real-arm feedback publisher required')
        if self.count_publishers(self.resolve_topic_name('joint_states')) != 1:
            raise ValueError('competing model joint-state publisher')
        for group in ('arm', 'gripper'):
            status = self.resolve_topic_name(
                f'{group}_controller/follow_joint_trajectory/_action/status')
            if self.count_publishers(status) != 1:
                raise ValueError('competing trajectory action server')
        if self.count_publishers(self.cfg['estop_topic']) == 0:
            raise ValueError('station e-stop publisher unavailable')
        if not self.stop_client.service_is_ready():
            raise ValueError('verified physical arm stop service unavailable')

    def make_plan(self, request, group):
        traj = request.trajectory
        multi_dof = getattr(request, 'multi_dof_trajectory', None)
        if multi_dof is not None and multi_dof.points:
            raise ValueError('multi-DOF trajectory is unsupported')
        if traj.header.stamp.sec != 0 or traj.header.stamp.nanosec != 0:
            raise ValueError('only immediate (zero header stamp) goals are supported')
        # Do not silently ignore caller-specific execution tolerances.
        if (request.path_tolerance or request.goal_tolerance
                or request.goal_time_tolerance.sec or request.goal_time_tolerance.nanosec):
            raise ValueError('per-goal tolerances unsupported; use reviewed bridge YAML')
        if any(not 0 <= p.time_from_start.nanosec < 10**9 for p in traj.points):
            raise ValueError('invalid duration nanoseconds')
        for point in traj.points:
            for values in (point.velocities, point.accelerations, point.effort):
                if values and (len(values) != len(traj.joint_names)
                               or not all(math.isfinite(x) for x in values)):
                    raise ValueError('malformed trajectory derivative/effort array')
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        plan = Plan(group, list(traj.joint_names), times,
                    [list(p.positions) for p in traj.points], *self.actual, self.limits)
        if plan.duration > self.cfg['max_duration_s']:
            raise ValueError('trajectory duration exceeds configured limit')
        return plan

    def on_goal(self, request, group):
        with self.lock:
            try:
                self.guard(time.monotonic())
                if self.busy:
                    raise ValueError('another arm/gripper goal already owns the driver')
                self.make_plan(request, group)
                self.busy = True  # Reserve before acceptance to avoid overlapping goals.
                if self.anchor is None:
                    self.anchor = self.odom[:3]
                return GoalResponse.ACCEPT
            except ValueError as error:
                self.get_logger().warning(f'Rejected {group} goal: {error}')
                return GoalResponse.REJECT

    def stop(self, reason):
        """Request the reviewed hardware stop; never pretend silence stops MOVE-J."""
        with self.lock:
            self.fault = reason
            if self.stop_client and self.stop_client.service_is_ready():
                future = self.stop_client.call_async(Trigger.Request())
                self.stop_pending = (time.monotonic(), future)
                future.add_done_callback(self.stopped)
            else:
                self.get_logger().fatal('ARM STOP UNAVAILABLE: use physical e-stop')
        self.get_logger().error(f'Execution inhibited and stop requested: {reason}')

    def stopped(self, future):
        try:
            response = future.result()
            if not response.success:
                self.get_logger().fatal('ARM STOP FAILED: use physical e-stop')
        except Exception as error:
            self.get_logger().fatal(f'ARM STOP FAILED: {error}; use physical e-stop')

    def check_stop_timeout(self):
        with self.lock:
            if self.stop_pending:
                since, future = self.stop_pending
                if future.done():
                    self.stop_pending = None
                elif time.monotonic() - since > 1.0:
                    self.get_logger().fatal('ARM STOP TIMEOUT: use physical e-stop')
                    self.stop_pending = None

    def execute(self, handle, group):
        result = FollowJointTrajectory.Result()
        period = 1 / self.cfg['command_rate']
        try:
            with self.lock:
                self.guard(time.monotonic())
                plan = self.make_plan(handle.request, group)
                processor = TargetProcessor(*self.actual, self.limits)
            start = last = time.monotonic()
            bad_since = None
            while rclpy.ok():
                with self.lock:
                    now = time.monotonic()
                    if handle.is_cancel_requested:
                        self.stop('trajectory canceled')
                        handle.canceled()
                        result.error_string = 'canceled; physical stop requested'
                        return result
                    self.guard(now)
                    if now - last > self.cfg['max_tick_gap_s']:
                        raise ValueError('execution scheduling gap')
                    elapsed = now - start
                    desired = plan.at(elapsed)
                    good = tracking_ok(self.actual, desired, self.limits)
                    bad_since = None if good else (now if bad_since is None else bad_since)
                    if bad_since is not None and now - bad_since > self.cfg['tracking_timeout_s']:
                        raise ValueError('tracking error persisted beyond configured timeout')
                    if elapsed >= plan.duration and tracking_ok(
                            self.actual, plan.final, self.limits):
                        handle.succeed()
                        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                        return result
                    if elapsed > plan.duration + self.cfg['settle_timeout_s']:
                        raise ValueError(
                            'goal not reached: stall/contact is not automatic success')
                    fields = processor.step(*desired, min(period, max(1e-6, now - last)))
                    msg = JointState()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.name, msg.position = list(fields.name), list(fields.position)
                    msg.velocity, msg.effort = list(fields.velocity), list(fields.effort)
                    self.command_pub.publish(msg)
                    feedback = FollowJointTrajectory.Feedback()
                    feedback.header.stamp = msg.header.stamp
                    feedback.joint_names = list(MODEL_NAMES)
                    # Feedback must use this action's requested model coordinates.
                    actual_arm, actual_width = self.actual
                    model_actual = tuple(q * JOINT_AXIS_SIGN[n] for n, q in zip(
                        MODEL_NAMES[:6], actual_arm)) + (actual_width / 2, -actual_width / 2)
                    model_desired = tuple(q * JOINT_AXIS_SIGN[n] for n, q in zip(
                        MODEL_NAMES[:6], desired[0])) + (desired[1] / 2, -desired[1] / 2)
                    indices = [MODEL_NAMES.index(n) for n in handle.request.trajectory.joint_names]
                    feedback.joint_names = list(handle.request.trajectory.joint_names)
                    feedback.actual.positions = [model_actual[i] for i in indices]
                    feedback.desired.positions = [model_desired[i] for i in indices]
                    feedback.error.positions = [d - a for d, a in zip(
                        feedback.desired.positions, feedback.actual.positions)]
                    handle.publish_feedback(feedback)
                    last = now
                time.sleep(period)
            raise ValueError('ROS shutdown during trajectory')
        except Exception as error:
            self.stop(str(error))
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(error)
            if handle.is_active:
                handle.abort()
            return result
        finally:
            with self.lock:
                self.busy = False


def main(args=None):
    """Run the bridge with concurrent feedback, action and cancellation callbacks."""
    # Keep ROS alive long enough to request/observe a physical stop on SIGINT
    # or SIGTERM. Default rclpy handlers shut the context down before that call.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    old_term = signal.getsignal(signal.SIGTERM)
    old_int = signal.getsignal(signal.SIGINT)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    node = RealArmBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node.busy:
            node.stop('operator interrupted bridge')
            until = time.monotonic() + 1.1
            while node.stop_pending and time.monotonic() < until:
                executor.spin_once(timeout_sec=0.05)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        signal.signal(signal.SIGTERM, old_term)
        signal.signal(signal.SIGINT, old_int)
