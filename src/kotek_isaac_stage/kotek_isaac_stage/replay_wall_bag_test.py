#!/usr/bin/env python3
"""Replay station targets into Isaac only; never construct the hardware node.

Uses the actual station _tick_bag, feedback callbacks and real-target processing
on a plain harness object. A fake driver decodes its JointState fields into
/isaac_joint_commands. The hardware node constructor, CAN and motor services
are never called. Sim time substitutes for monotonic time for reproducible
physics tests; hardware wall-time scheduling remains a separate validation.

Do not run MoveIt, teleop or the task coordinator on the test domain.
World settings follow run_wall_stage.py; see docs/pick_and_delivery_report.md
and docs/wall_mount_contact_placement.md. No stage edits are saved.
"""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
from types import MethodType, SimpleNamespace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[2]
    parser.add_argument('--station-source', required=True)
    parser.add_argument('--trajectory', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--config', default=str(
        root / 'kotek_bringup/config/bag_replay_validation.yaml'))
    parser.add_argument('--stage', default=str(
        Path(__file__).resolve().parents[1] / 'usd/kotek_scout_piper_wall_demo.usd'))
    parser.add_argument('--gate-tests', action='store_true')
    args = parser.parse_args()
    if int(os.environ.get('ROS_DOMAIN_ID', '0')) in (0, 111):
        raise RuntimeError('Use an isolated domain, e.g. ROS_DOMAIN_ID=78')
    import yaml
    config = yaml.safe_load(Path(args.config).read_text())
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=False)
    payload = json.loads(Path(args.trajectory).read_text())
    command_mode = payload.get('format') == 'station_command_reference_v1'
    if command_mode:
        adapter = root / 'kotek_trajectory_tools/kotek_trajectory_tools/command_trajectory.py'
        if hashlib.sha256(adapter.read_bytes()).hexdigest() != payload['adapter_sha256']:
            raise RuntimeError('command replay adapter changed since export')
        (output / 'command_trajectory_used.py').write_bytes(adapter.read_bytes())
    (output / 'trajectory_used.json').write_text(json.dumps(payload))
    (output / 'config_used.yaml').write_bytes(Path(args.config).read_bytes())
    for name, expected in payload['station_source_sha256'].items():
        actual = hashlib.sha256(
            (Path(args.station_source) / 'kotek_teleop' / name).read_bytes()).hexdigest()
        if actual != expected:
            raise RuntimeError(f'station code changed since export: {name}')
    report = {'hardware_commands_sent': False, 'gate_checks': {},
              'station_source_sha256': payload['station_source_sha256'],
              'source_mcap_sha256': payload['source_mcap_sha256'],
              'test_clock': 'simulation time substituted for monotonic',
              'config': config}
    if command_mode:
        report.update({key: payload[key] for key in (
            'adapter_sha256', 'contact_windows_s', 'phase_clock_policy',
            'raw_command_count', 'max_finger_center_offset_m',
            'reference_phase_window_s')})
    report['stage_sha256'] = hashlib.sha256(Path(args.stage).read_bytes()).hexdigest()
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'renderer': 'RayTracedLighting'})
    ros_node = None
    csv_file = None
    try:
        import numpy as np
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.experimental.prims import RigidPrim
        from isaacsim.core.utils import extensions
        import physics_tuning as pt

        extensions.enable_extension('isaacsim.ros2.bridge')
        extensions.enable_extension('omni.graph.scriptnode')
        app.update()
        omni.usd.get_context().open_stage(args.stage)
        for _ in range(10):
            app.update()
        world = World(stage_units_in_meters=1.0, set_defaults=False,
                      physics_dt=1 / pt.EFFECTIVE_PHYSICS_RATE_HZ,
                      rendering_dt=1 / 60)
        world.reset()

        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool
        from std_srvs.srv import Trigger

        sys.path.insert(0, args.station_source)
        from kotek_teleop.bag_replay import Replay, Trajectory
        import kotek_teleop.piper_leader_node as station
        from kotek_teleop.leader_mapping import (
            ARM_JOINT_NAMES, DEG_MILLI_TO_RAD, PIPER_ROS_CMD_FACTOR,
            PIPER_ROS_STATE_RAD_PER_DEG, JOINT_AXIS_SIGN, OnePoleLowPass)

        station.time = SimpleNamespace(monotonic=lambda: world.current_time)
        names = list(ARM_JOINT_NAMES) + ['joint7', 'joint8']
        replay_class = Replay
        if command_mode:
            sys.path.insert(1, str(root / 'kotek_trajectory_tools'))
            from kotek_trajectory_tools.command_trajectory import CommandTrajectory, CommandReplay
            trajectory = CommandTrajectory(payload)
            replay_class = CommandReplay
            report['input_mode'] = 'command_with_recorded_feedback_reference'
            report['command_timestamp_policy'] = payload['policy']
        else:
            records = []
            for sample in payload['samples']:
                width = sample['width_m']
                records.append((round(sample['time_s'] * 1e9), names,
                                sample['joints'] + [width / 2, -width / 2]))
            trajectory = Trajectory(records)
        trajectory.validate_real()
        axis_signs = [JOINT_AXIS_SIGN[name] if command_mode and
                      trajectory.joint_coordinate_frame == 'isaac_urdf' else 1.0
                      for name in ARM_JOINT_NAMES]
        report['sim_driver_real_to_urdf_axis_signs'] = axis_signs
        rclpy.init()
        ros_node = rclpy.create_node('station_bag_isaac_validation')
        sim_pub = ros_node.create_publisher(JointState, '/isaac_joint_commands', 10)
        # The magnet's open-jaw gate normally gets this from isaac_joint_bridge.
        state_pub = ros_node.create_publisher(JointState, '/piper/joint_states', 10)

        controller = SimpleNamespace()
        for name in ('_tick_bag', '_on_real_state', '_on_bag_odom', '_on_estop',
                     '_on_deadman', '_deadman_stale', '_bag_feedback', '_bag_base_ok',
                     '_bag_start', '_bag_abort', '_reanchor_to_sim_state',
                     '_process_real_target'):
            setattr(controller, name, MethodType(getattr(station.PiperLeaderNode, name),
                                                 controller))
        if hasattr(station.PiperLeaderNode, '_bag_base_why'):
            controller._bag_base_why = MethodType(station.PiperLeaderNode._bag_base_why,
                                                  controller)
        controller.get_parameter = lambda name: SimpleNamespace(value=config[name])
        controller.get_logger = ros_node.get_logger
        controller.get_clock = ros_node.get_clock
        controller.count_publishers = lambda topic: ros_node.count_publishers(
            '/isaac_joint_commands')
        controller._cmd_topic = '/isaac_joint_commands'
        controller._state_topic = '/isaac_joint_states'
        controller._bag_mode = controller._real = True
        controller._contact_est = None
        controller._bag_actual = controller._bag_actual_time = None
        controller._bag_odom = controller._bag_odom_time = None
        controller._bag_base_anchor = None
        controller._bag_estop_seen = False
        controller._bag_last_state = 'idle'
        controller._sim_arm_state = {}
        controller._anchor_ok = False
        controller._deadman_held = False
        controller._deadman_last_msg_time = None
        controller._deadman_stale_s = config['deadman_stale_s']
        controller._estop_active = False
        controller._command_rate = config['command_rate']
        controller._max_joint_rate = config['real_max_joint_rate_rad_s']
        controller._real_max_gripper_rate = config['real_max_gripper_rate_m_s']
        controller._real_speed_percent = config['real_speed_percent']
        controller._real_gripper_effort_nm = config['real_gripper_effort_nm']
        controller._last_targets = dict.fromkeys(ARM_JOINT_NAMES, 0.0)
        controller._arm_filters = {name: OnePoleLowPass(config['lowpass_fc_hz'])
                                   for name in ARM_JOINT_NAMES}
        controller._gripper_filter = OnePoleLowPass(config['lowpass_fc_hz'])
        controller._last_gripper_width = 0.0
        controller._last_tick_t = 0.0
        controller._replay = replay_class(
            trajectory, config['bag_speed_scale'], config['bag_joint_tolerance_rad'],
            config['bag_width_tolerance_m'], config['bag_max_tick_s'],
            config['bag_tracking_timeout_s'])
        counts = {'commands': 0, 'feedback': 0}

        class SimDriver:
            def publish(self, msg):
                counts['commands'] += 1
                out = JointState()
                out.name = names
                out.position = [sign * round(x * PIPER_ROS_CMD_FACTOR) * DEG_MILLI_TO_RAD
                                for sign, x in zip(axis_signs, msg.position[:6])] + [
                                    msg.position[6] / 2, -msg.position[6] / 2]
                sim_pub.publish(out)

        controller._cmd_pub = SimDriver()
        suppress_feedback = False

        def on_state(msg):
            nonlocal suppress_feedback
            state_pub.publish(msg)
            by_name = dict(zip(msg.name, msg.position))
            if not all(name in by_name for name in names) or suppress_feedback:
                return
            counts['feedback'] += 1
            feedback = JointState()
            feedback.name = list(ARM_JOINT_NAMES) + ['gripper']
            feedback.position = [sign * by_name[name] * 180 / math.pi * PIPER_ROS_STATE_RAD_PER_DEG
                                 for name, sign in zip(ARM_JOINT_NAMES, axis_signs)] + [
                                     by_name['joint7'] - by_name['joint8']]
            controller._on_real_state(feedback)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        ros_node.create_subscription(JointState, '/isaac_joint_states', on_state, qos)
        ros_node.create_subscription(Odometry, '/odom', controller._on_bag_odom, qos)
        controller._on_estop(Bool(data=False))
        deadline = time.monotonic() + config['max_wall_s']

        def pump(held=False, tick=True):
            if time.monotonic() > deadline:
                raise TimeoutError('wall-clock validation deadline exceeded')
            app.update()  # required: PhysX-only stepping does not tick OmniGraph
            for _ in range(12):
                rclpy.spin_once(ros_node, timeout_sec=0.0)
            controller._on_deadman(Bool(data=held))
            if tick:
                controller._tick_bag()

        warm_end = world.current_time + config['warmup_sim_s']
        while world.current_time < warm_end:
            pump(tick=False)
        if ros_node.count_publishers('/clock') != 1:
            raise RuntimeError('expected exactly one /clock publisher')
        if ros_node.count_publishers('/isaac_joint_commands') != 1:
            raise RuntimeError('competing simulator arm publisher')
        if not controller._bag_base_ok(world.current_time):
            raise RuntimeError('station base/odom gate did not pass')

        def start():
            controller._on_deadman(Bool(data=False))
            response = controller._bag_start(Trigger.Request(), Trigger.Response())
            if not response.success:
                raise RuntimeError(f'explicit start denied: {response.message}')

        if args.gate_tests:
            start()
            end = world.current_time + config['gate_run_sim_s']
            while world.current_time < end:
                pump(held=True)
            frozen = controller._replay.elapsed
            sent = counts['commands']
            end = world.current_time + config['gate_pause_sim_s']
            while world.current_time < end:
                pump(held=False)
            report['gate_checks']['release_freezes_time_and_output'] = (
                controller._replay.elapsed == frozen and counts['commands'] == sent)
            pump(held=True)
            report['gate_checks']['resume_does_not_catch_up'] = (
                controller._replay.elapsed == frozen
                and controller._replay.state == 'running')
            controller._on_estop(Bool(data=True))
            sent = counts['commands']
            pump(held=True)
            controller._on_estop(Bool(data=False))
            pump(held=True)
            report['gate_checks']['estop_abort_stays_latched'] = (
                controller._replay.state == 'aborted' and counts['commands'] == sent)
            start()
            suppress_feedback = True
            controller._bag_actual_time = world.current_time - 1.0
            sent = counts['commands']
            pump(held=True)
            report['gate_checks']['stale_feedback_aborts_without_output'] = (
                controller._replay.state == 'aborted' and counts['commands'] == sent)
            suppress_feedback = False
            pump(tick=False)
            start()
            controller._deadman_held = True
            controller._deadman_last_msg_time = world.current_time - 1.0
            sent = counts['commands']
            controller._tick_bag()
            report['gate_checks']['stale_deadman_pauses_without_output'] = (
                controller._replay.state == 'paused' and counts['commands'] == sent)
            controller._replay.abort('gate tests finished')
            if not all(report['gate_checks'].values()):
                raise RuntimeError('dynamic gate checks failed')
            print('### dynamic gate checks PASS', report['gate_checks'], flush=True)

        stage = omni.usd.get_context().get_stage()
        magnet = stage.GetPrimAtPath('/World/kotek_magnet_graph/kotek_magnet')
        box_paths = list(magnet.GetAttribute('inputs:sensorPaths').Get())
        boxes = RigidPrim(box_paths)
        initial = np.asarray(boxes.get_world_poses()[0]).copy()
        max_z = initial[:, 2].copy()
        csv_file = (output / 'tracking.csv').open('w', newline='')
        writer = csv.writer(csv_file)
        writer.writerow(['sim_time', 'trajectory_time', 'state', 'joint_error_max_rad',
                         'width_error_m', 'base_drift_m', 'actual_width_m',
                         'command_width_m', 'tracking_width_m', 'tracking_width_error_m',
                         'geometric_joint_error_rad', 'reference_phase_offset_s'] +
                        [f'actual_joint{i+1}' for i in range(6)] +
                        [f'box{i+1}_{axis}' for i in range(len(box_paths))
                         for axis in ('x', 'y', 'z')])
        start()
        started = world.current_time
        next_log = started
        max_joint_error = max_width_error = max_base_drift = max_tracking_width_error = 0.0
        max_geometric_error = max_phase_offset = 0.0
        while controller._replay.state not in ('complete', 'aborted'):
            pump(held=True)
            poses = np.asarray(boxes.get_world_poses()[0])
            max_z = np.maximum(max_z, poses[:, 2])
            if world.current_time - started > config['max_run_sim_s']:
                controller._replay.abort('simulation duration exceeded')
            if world.current_time >= next_log:
                target = trajectory.target_at(controller._replay.elapsed)
                actual = controller._bag_actual
                joint_error = max(abs(x-y) for x,y in zip(actual.joints, target.joints))
                width_error = abs(actual.width_m - target.width_m)
                tracking_target = (trajectory.tracking_target_at(controller._replay.elapsed, actual)
                                   if command_mode else target)
                tracking_width_error = abs(actual.width_m - tracking_target.width_m)
                geometric_error = max(abs(x-y) for x,y in zip(actual.joints, tracking_target.joints))
                phase_offset = (trajectory.nearest_feedback(controller._replay.elapsed, actual)
                                .time_s - controller._replay.elapsed if command_mode else 0.0)
                odom = controller._bag_odom
                anchor = controller._bag_base_anchor
                drift = math.hypot(odom[0]-anchor[0], odom[1]-anchor[1])
                max_joint_error = max(max_joint_error, joint_error)
                max_width_error = max(max_width_error, width_error)
                max_tracking_width_error = max(max_tracking_width_error, tracking_width_error)
                max_geometric_error = max(max_geometric_error, geometric_error)
                max_phase_offset = max(max_phase_offset, abs(phase_offset))
                max_base_drift = max(max_base_drift, drift)
                writer.writerow([world.current_time, controller._replay.elapsed,
                                 controller._replay.state, joint_error, width_error,
                                 drift, actual.width_m, target.width_m,
                                 tracking_target.width_m, tracking_width_error,
                                 geometric_error, phase_offset]
                                + list(actual.joints) + poses.flatten().tolist())
                next_log += config['log_interval_sim_s']
            if int((world.current_time - started) * 60) % 900 == 0:
                print(f'### replay t={controller._replay.elapsed:.2f} '
                      f'state={controller._replay.state}', flush=True)
        end = world.current_time + config['settle_sim_s']
        while world.current_time < end:
            pump(held=False)
        poses = np.asarray(boxes.get_world_poses()[0])
        linear = np.asarray(boxes.get_velocities()[0])
        report.update({
            'state': controller._replay.state, 'reason': controller._replay.reason,
            'trajectory_elapsed_s': controller._replay.elapsed,
            'arm_target_mode': getattr(trajectory, 'arm_target_mode', 'feedback_only'),
            'trajectory_duration_s': trajectory.duration,
            'max_joint_error_rad': max_joint_error,
            'max_width_error_m': max_width_error,
            'max_tracking_width_error_m': max_tracking_width_error,
            'max_geometric_joint_error_rad': max_geometric_error,
            'max_reference_phase_offset_s': max_phase_offset,
            'max_base_drift_m': max_base_drift,
            'counts': counts,
            'box_paths': box_paths, 'box_initial_positions': initial.tolist(),
            'box_final_positions': poses.tolist(),
            'box_max_lift_m': (max_z - initial[:, 2]).tolist(),
            'box_final_speeds_m_s': np.linalg.norm(linear, axis=1).tolist(),
            'trajectory_complete': controller._replay.state == 'complete',
            'base_parked': max_base_drift <= config['base_drift_limit_m'],
            'grasp_place_success': 'check magnet HELD/SLIPPED events in run log',
        })
        print('### FINAL_REPORT', json.dumps(report), flush=True)
        return 0 if report['trajectory_complete'] and report['base_parked'] else 2
    except Exception as exc:
        report['exception'] = repr(exc)
        import traceback
        traceback.print_exc()
        raise
    finally:
        (output / 'result.json').write_text(json.dumps(report, indent=2))
        if csv_file is not None:
            csv_file.close()
        if ros_node is not None:
            ros_node.destroy_node()
            rclpy.try_shutdown()
        app.close()


if __name__ == '__main__':
    sys.exit(main())
