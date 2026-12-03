#!/usr/bin/env python3
"""Run one isolated no-magnet detachment trial using existing MoveIt and Isaac."""
import argparse
import copy
import csv
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, MoveItErrorCodes,
    OrientationConstraint, PositionConstraint, RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


ARM = tuple(f'joint{i}' for i in range(1, 7))
FINGERS = ('joint7', 'joint8')


def xyz(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def quat(pose):
    q = pose.orientation
    return np.array([q.x, q.y, q.z, q.w])


def pose_at(position, orientation):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(
        float, orientation)
    return pose


def rotation(q):
    axis, w = q[:3], q[3]
    cross = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
    return np.eye(3) + 2 * (w * cross + cross @ cross)


def angle(q, reference):
    return 2 * math.acos(float(np.clip(abs(q @ reference), 0, 1)))


def box(size):
    shape = SolidPrimitive()
    shape.type = SolidPrimitive.BOX
    shape.dimensions = list(size)
    return shape


class Trial(Node):
    def __init__(self, config, output):
        super().__init__('detachment_r0')
        self.cfg = config
        self.output = output
        self.world = None
        self.q = {}
        self.q_time = self.world_time = 0.
        self.create_subscription(PoseArray, '/r0/world_poses', self.on_world, 10)
        self.create_subscription(
            JointState, '/piper/joint_states', self.on_joints, qos_profile_sensor_data)
        self.cartesian = self.create_client(GetCartesianPath, '/piper/compute_cartesian_path')
        self.fk = self.create_client(GetPositionFK, '/piper/compute_fk')
        self.scene = self.create_client(ApplyPlanningScene, '/piper/apply_planning_scene')
        self.move = ActionClient(self, MoveGroup, '/piper/move_action')
        self.execute = ActionClient(self, ExecuteTrajectory, '/piper/execute_trajectory')
        self.gripper = ActionClient(
            self, FollowJointTrajectory, '/piper/gripper_controller/follow_joint_trajectory')
        self.active = None
        self.pending_goal = None
        self.stage = 'S0'
        self.samples = []
        self.report = {'trial_id': 1, 'measurement': 'isaac_ground_truth',
                       'grasp_success': False, 'motion_success': False, 'result': 'FAIL'}

    def on_world(self, msg):
        if len(msg.poses) == 3 and msg.header.frame_id == 'world':
            self.world = msg
            self.world_time = time.monotonic()

    def on_joints(self, msg):
        joints = dict(zip(msg.name, msg.position))
        if all(name in joints and math.isfinite(joints[name]) for name in ARM + FINGERS):
            self.q = joints
            self.q_time = time.monotonic()

    def fresh(self):
        if time.monotonic() - min(self.q_time, self.world_time) > 2:
            raise RuntimeError('stale joint or simulator pose feedback')
        if self.count_publishers('/clock') != 1:
            raise RuntimeError('expected exactly one simulation clock')
        if self.count_publishers('/isaac_joint_commands') != 1:
            raise RuntimeError('expected sole Isaac joint bridge publisher')

    def wait(self, future, monitor=None, timeout=None):
        deadline = time.monotonic() + (timeout or self.cfg['stage_timeout_s'])
        while not future.done():
            if time.monotonic() >= deadline:
                raise TimeoutError(self.stage)
            rclpy.spin_once(self, timeout_sec=0.04)
            if monitor:
                self.fresh()
                monitor()
        return future.result()

    def action(self, client, message, monitor=None):
        self.pending_goal = client.send_goal_async(message)
        self.active = self.wait(self.pending_goal, self.fresh, 5)
        self.pending_goal = None
        if not self.active.accepted:
            raise RuntimeError('action goal rejected')
        wrapped = self.wait(self.active.get_result_async(), monitor or self.fresh)
        self.active = None
        return wrapped.result

    def settle(self, seconds=0.5, monitor=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.03)
            self.fresh()
            if monitor:
                monitor()

    def enter(self, stage):
        self.stage = stage
        print(stage, flush=True)

    def link_pose(self):
        return self.world.poses[1]

    def to_frame(self, point):
        base = self.world.poses[0]
        return rotation(quat(base)).T @ (point - xyz(base))

    def state(self):
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = list(ARM + FINGERS)
        state.joint_state.position = [self.q[j] for j in ARM + FINGERS]
        return state

    def relative_linear_target(self, offset):
        # Seed and goal share MoveIt's own kinematic frame. A fixed discrepancy
        # between the simulated link origin and the URDF must not become a
        # sideways correction during a nominally straight withdrawal.
        request = GetPositionFK.Request()
        request.header.frame_id = self.cfg['frame']
        request.fk_link_names = [self.cfg['tip']]
        request.robot_state = self.state()
        result = self.wait(self.fk.call_async(request), self.fresh)
        if result.error_code.val != MoveItErrorCodes.SUCCESS or len(result.pose_stamped) != 1:
            raise RuntimeError('cannot establish start pose from MoveIt FK')
        source = result.pose_stamped[0].pose
        return pose_at(xyz(source) + offset, quat(source))

    def add_scene(self):
        self.boxes = []
        cfg = self.cfg
        x = cfg['wall_face_world_x']
        _, y, z = cfg['sensor_world']
        sx, sy, sz = cfg['shelf_size']
        objects = [
            ('r0_wall', [0.05, 1., 1.], [x + 0.025, 0., 0.5]),
            ('r0_shelf', [sx, sy, sz], [x - sx / 2, y, z - (cfg['sensor_size'][2] + sz) / 2]),
        ]
        for name, dimensions, center in objects:
            obj = CollisionObject()
            obj.header.frame_id = cfg['frame']
            obj.id = name
            obj.primitives = [box(dimensions)]
            obj.primitive_poses = [pose_at(self.to_frame(np.array(center)), [0, 0, 0, 1])]
            obj.operation = CollisionObject.ADD
            self.boxes.append(obj)
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = self.boxes
        # Reset the previous trial's carried object when MoveIt outlives Isaac.
        stale_attachment = AttachedCollisionObject()
        stale_attachment.link_name = cfg['tip']
        stale_attachment.object.id = 'r0_carried_sensor'
        stale_attachment.object.operation = CollisionObject.REMOVE
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [stale_attachment]
        if not self.wait(self.scene.call_async(request), self.fresh).success:
            raise RuntimeError('MoveIt refused wall and shelf collision geometry')
        # MoveIt may reinsert a detached object into the world scene.
        remove = CollisionObject()
        remove.id = stale_attachment.object.id
        remove.operation = CollisionObject.REMOVE
        cleanup = ApplyPlanningScene.Request()
        cleanup.scene.is_diff = True
        cleanup.scene.world.collision_objects = [remove]
        if not self.wait(self.scene.call_async(cleanup), self.fresh).success:
            raise RuntimeError('MoveIt refused stale sensor cleanup')

    def attach_sensor(self):
        sensor = self.world.poses[2]
        link = self.link_pose()
        q = quat(link)
        s = quat(sensor)
        inverse = np.r_[-q[:3], q[3]]
        relative_q = np.r_[inverse[3] * s[:3] + s[3] * inverse[:3]
                           + np.cross(inverse[:3], s[:3]),
                           inverse[3] * s[3] - inverse[:3] @ s[:3]]
        attached = AttachedCollisionObject()
        attached.link_name = self.cfg['tip']
        attached.object.header.frame_id = attached.link_name
        attached.object.id = 'r0_carried_sensor'
        attached.object.primitives = [box(self.cfg['sensor_size'])]
        attached.object.primitive_poses = [
            pose_at(rotation(q).T @ (xyz(sensor) - xyz(link)), relative_q)]
        attached.object.operation = CollisionObject.ADD
        attached.touch_links = ['link6', 'gripper_base', 'link7', 'link8']
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [attached]
        if not self.wait(self.scene.call_async(request), self.fresh).success:
            raise RuntimeError('MoveIt refused carried sensor geometry')

    def execute_trajectory(self, trajectory, monitor=None):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        result = self.action(self.execute, goal, monitor)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt execution error {result.error_code.val}')

    def joint_move(self, target):
        cfg = self.cfg
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'arm'
        request.start_state = self.state()
        request.allowed_planning_time = 8.
        request.num_planning_attempts = 4
        request.max_velocity_scaling_factor = cfg['speed_scale']
        request.max_acceleration_scaling_factor = cfg['acceleration_scale']
        position = PositionConstraint()
        position.header.frame_id = cfg['frame']
        position.link_name = cfg['tip']
        position.constraint_region.primitives = [box([0.005] * 3)]
        position.constraint_region.primitive_poses = [target]
        position.weight = 1.
        orientation = OrientationConstraint()
        orientation.header = position.header
        orientation.link_name = cfg['tip']
        orientation.orientation = target.orientation
        orientation.absolute_x_axis_tolerance = 0.025
        orientation.absolute_y_axis_tolerance = 0.025
        orientation.absolute_z_axis_tolerance = 0.025
        orientation.weight = 1.
        constraints = Constraints()
        constraints.position_constraints = [position]
        constraints.orientation_constraints = [orientation]
        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        result = self.action(self.move, goal)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt joint-space planning error {result.error_code.val}')
        self.execute_trajectory(result.planned_trajectory)
        self.settle()

    def linear(self, target, monitor=None):
        cfg = self.cfg
        request = GetCartesianPath.Request()
        request.header.frame_id = cfg['frame']
        request.start_state = self.state()
        request.group_name = 'arm'
        request.link_name = cfg['tip']
        request.waypoints = [target]
        request.max_step = 0.004
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = cfg['speed_scale']
        request.max_acceleration_scaling_factor = cfg['acceleration_scale']
        result = self.wait(self.cartesian.call_async(request), self.fresh)
        if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 1 - 1e-6:
            raise RuntimeError(f'Cartesian path rejected: fraction={result.fraction:.3f}, '
                               f'MoveIt error={result.error_code.val}')
        trajectory = result.solution.joint_trajectory
        if set(trajectory.joint_names) != set(ARM) or len(trajectory.points) < 2:
            raise RuntimeError('invalid arm Cartesian trajectory')
        previous = np.array([self.q[name] for name in trajectory.joint_names])
        for point in trajectory.points:
            current = np.array(point.positions)
            if not np.isfinite(current).all() or np.max(np.abs(current - previous)) > cfg[
                    'max_joint_step_rad']:
                raise RuntimeError('discontinuous Cartesian IK solution')
            previous = current
            duration = point.time_from_start
            scaled = int((duration.sec * 1_000_000_000 + duration.nanosec)
                         * cfg['cartesian_time_scale'])
            duration.sec, duration.nanosec = divmod(scaled, 1_000_000_000)
            point.velocities = [v / cfg['cartesian_time_scale'] for v in point.velocities]
            point.accelerations = [a / cfg['cartesian_time_scale'] ** 2
                                   for a in point.accelerations]
        self.execute_trajectory(result.solution, monitor)
        self.settle(monitor=monitor)

    def jaw(self, width, must_reach):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(FINGERS)
        point = JointTrajectoryPoint()
        point.positions = [width / 2, -width / 2]
        point.time_from_start.sec = 2
        goal.trajectory.points = [point]
        result = self.action(self.gripper, goal)
        self.settle()
        actual = self.q['joint7'] - self.q['joint8']
        if must_reach and (result.error_code or abs(actual - width) > 0.008):
            raise RuntimeError(f'jaw did not open: width={actual:.4f}')
        return actual

    def run(self):
        start_time = time.monotonic()
        self.enter('S0 Initialization')
        try:
            if self.cfg['trials'] != 1:
                raise ValueError('First run supports one trial; reset Isaac between trials')
            deadline = time.monotonic() + 60
            while not (self.world and self.q and self.cartesian.service_is_ready()
                       and self.fk.service_is_ready() and self.scene.service_is_ready()
                       and self.move.server_is_ready()
                       and self.execute.server_is_ready() and self.gripper.server_is_ready()):
                if time.monotonic() >= deadline:
                    raise TimeoutError('waiting for Isaac feedback and Piper MoveIt interfaces')
                rclpy.spin_once(self, timeout_sec=0.1)
            self.fresh()
            self.settle(1)
            cfg = self.cfg
            initial_box = xyz(self.world.poses[2])
            if np.linalg.norm(initial_box - cfg['sensor_world']) > 0.012:
                raise RuntimeError(f'sensor not on support: {initial_box}')
            self.add_scene()
            self.jaw(cfg['open_width'], True)
            normal = np.array(cfg['normal'], dtype=float)
            if not np.isclose(np.linalg.norm(normal), 1) or normal[0] > -0.999:
                raise ValueError('R0 wall fixture requires its outward -X unit normal')
            pitch = cfg['grasp_pitch_down']
            # Same link6 opening axis (-Y) and tilted +Z as the wall release.
            axes = np.array([[0, -math.sin(pitch), math.cos(pitch)],
                             [-1, 0, 0], [0, -math.cos(pitch), -math.sin(pitch)]])
            # Rotation is Rz(-pi/2) Rx(-pi/2 - pitch).
            half = (math.pi / 2 + pitch) / 2
            orientation = np.array([-math.sin(half), math.sin(half),
                                    -math.cos(half), math.cos(half)]) / math.sqrt(2)
            if not np.allclose(rotation(orientation), axes):
                raise RuntimeError('invalid configured grasp orientation')
            center = self.to_frame(initial_box)
            grasp_point = center + np.array([0., 0., cfg['grasp_height_offset']])
            grasp = (grasp_point - cfg['fingertip_offset'] * axes[:, 2]
                     - cfg['grasp_inset'] * normal)
            self.enter('S1 Pre-grasp')
            self.joint_move(pose_at(grasp + cfg['approach_distance'] * normal, orientation))
            self.enter('S2 Approach')
            self.linear(pose_at(grasp, orientation))
            self.enter('S3 Grasp')
            width = self.jaw(cfg['close_width'], False)
            self.report['achieved_gripper_width_m'] = width
            if abs(width - cfg['sensor_size'][1]) > 0.010:
                raise RuntimeError(f'grasp contact inconclusive: width={width:.4f}')
            self.enter('S4 Straight-line detachment')
            link = copy.deepcopy(self.link_pose())
            origin = xyz(link)
            q_world = quat(link)
            n_world = rotation(quat(self.world.poses[0])) @ normal
            target_world = origin + cfg['detach_distance'] * n_world
            offset = cfg['fingertip_offset'] * rotation(q_world)[:, 2]
            self.report.update(initial_tcp_m=list(origin + offset),
                               target_tcp_m=list(target_world + offset))
            s4_time = time.monotonic()
            last_stamp = None

            def sample():
                nonlocal last_stamp
                stamp = self.world.header.stamp.sec + self.world.header.stamp.nanosec / 1e9
                if stamp == last_stamp:
                    return
                last_stamp = stamp
                actual = self.link_pose()
                tcp = xyz(actual) + cfg['fingertip_offset'] * rotation(quat(actual))[:, 2]
                delta = tcp - origin - offset
                axial = float(delta @ n_world)
                lateral = float(np.linalg.norm(delta - axial * n_world))
                orient = angle(quat(actual), q_world)
                sensor = xyz(self.world.poses[2])
                self.samples.append([stamp, *tcp, axial, lateral, orient, *sensor])
                if lateral > cfg['max_lateral_m'] or orient > cfg['max_orientation_error_rad']:
                    raise RuntimeError('S4 measured path exceeded tolerance')
                if len(self.samples) > 1 and axial < max(row[4] for row in self.samples) - 0.008:
                    raise RuntimeError('S4 moved backward along the wall normal')
                if axial > 0.025 and np.linalg.norm(sensor - initial_box - delta) > 0.022:
                    raise RuntimeError('sensor did not follow gripper during detachment')

            base_rotation = rotation(quat(self.world.poses[0]))
            # The start pose already tracks the fixed S2 attitude within feedback tolerance.
            if angle(q_world, orientation) > cfg['max_orientation_error_rad'] / 2:
                raise RuntimeError('approach attitude did not settle')
            if not np.allclose(base_rotation, np.eye(3), atol=0.01):
                raise RuntimeError('fixture expects world-aligned parked arm base')
            sample()
            commanded_distance = cfg['detach_distance'] - cfg['sim_axial_overshoot_m']
            if commanded_distance <= 0:
                raise ValueError('invalid compensated withdrawal distance')
            self.linear(self.relative_linear_target(commanded_distance * normal), sample)
            _, ax, ay, az, _, _, error_angle, *_ = self.samples[-1]
            error = float(np.linalg.norm(np.array([ax, ay, az]) - target_world - offset))
            self.report.update(actual_tcp_m=[ax, ay, az], position_error_m=error,
                               orientation_error_rad=error_angle,
                               s4_execution_time_s=time.monotonic() - s4_time)
            if error > cfg['max_position_error_m']:
                raise RuntimeError(f'S4 endpoint error {error:.4f} m')
            if (xyz(self.world.poses[2]) - initial_box) @ n_world < cfg['detach_distance'] - 0.022:
                raise RuntimeError('box did not clear the support')
            self.report['grasp_success'] = True
            self.enter('S5 Safe retraction')
            self.attach_sensor()
            def box_in_gripper():
                link_pose = self.link_pose()
                return rotation(quat(link_pose)).T @ (
                    xyz(self.world.poses[2]) - xyz(link_pose))

            relative_before = box_in_gripper()

            def retained():
                sensor = xyz(self.world.poses[2])
                clearance = float((sensor - initial_box) @ n_world)
                if clearance < cfg['detach_distance'] - 0.022:
                    raise RuntimeError('box moved back toward the support')
                if np.linalg.norm(box_in_gripper() - relative_before) > 0.018:
                    raise RuntimeError('box slipped during safe retraction')
                self.report['final_box_xyz_m'] = list(sensor)
                self.report['final_box_outward_displacement_m'] = clearance

            self.linear(self.relative_linear_target(np.array([-0.025, 0, 0.035])), retained)
            self.settle(3, retained)
            self.report['motion_success'] = True
            self.report['result'] = 'PASS'
            self.enter('S6 Completion')
        except (Exception, KeyboardInterrupt) as error:
            self.report.update(abnormal_behavior=str(error), failed_stage=self.stage)
            print(f'{self.stage}: {error}', flush=True)
            try:
                if self.pending_goal and self.active is None:
                    self.active = self.wait(self.pending_goal, timeout=5)
                if self.active and self.active.accepted:
                    response = self.wait(self.active.cancel_goal_async(), timeout=5)
                    self.report['cancel_acknowledged'] = bool(response.goals_canceling)
            except (Exception, KeyboardInterrupt) as cancel_error:
                self.report['cancel_error'] = str(cancel_error)
        finally:
            self.report['execution_time_s'] = time.monotonic() - start_time
            if self.samples:
                self.report['maximum_lateral_deviation_m'] = max(row[5] for row in self.samples)
            self.output.mkdir(parents=True, exist_ok=True)
            with (self.output / 'trajectory.csv').open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['sim_time_s', 'tcp_x_m', 'tcp_y_m', 'tcp_z_m', 'axial_m',
                                 'lateral_m', 'orientation_error_rad',
                                 'box_x_m', 'box_y_m', 'box_z_m'])
                writer.writerows(self.samples)
            with (self.output / 'trial.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.report))
                writer.writeheader()
                writer.writerow(self.report)
            print(json.dumps(self.report, indent=2), flush=True)
        return self.report['result'] == 'PASS'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute-sim', action='store_true')
    args = parser.parse_args()
    if not args.execute_sim or os.environ.get('ROS_DOMAIN_ID') != '79':
        parser.error('execution requires --execute-sim and isolated ROS_DOMAIN_ID=79')
    config = yaml.safe_load(args.config.read_text())
    rclpy.init()
    node = Trial(config, args.output)
    try:
        return 0 if node.run() else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
