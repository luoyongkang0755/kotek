"""Real Piper planning stack; execution disabled and no task started by default.

Use a dedicated bridge YAML after station review. This launch never enables
motors, starts Isaac, starts a base controller or creates a CAN SDK instance.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    """Preserve MoveIt controller names while replacing only the execution end."""
    share = get_package_share_directory('kotek_bringup')
    with open(os.path.join(share, 'config', 'real_arm_planning.yaml')) as stream:
        bounds = yaml.safe_load(stream)
    config = MoveItConfigsBuilder(
        'piper_description', package_name='piper_camera_moveit_config').to_moveit_configs()
    params = config.to_dict()
    limits = params['robot_description_planning']['joint_limits']
    for index in range(1, 9):
        arm = index <= 6
        limits[f'joint{index}'].update({
            'has_velocity_limits': True,
            'max_velocity': float(bounds['arm_velocity_rad_s' if arm
                                         else 'finger_velocity_m_s']),
            'has_acceleration_limits': True,
            'max_acceleration': float(bounds['arm_acceleration_rad_s2' if arm
                                             else 'finger_acceleration_m_s2']),
        })
    params['robot_description_kinematics']['arm']['kinematics_solver_timeout'] = 0.5
    # Disable controller-manager switching: the bridge owns the two actions.
    params['moveit_manage_controllers'] = False
    real_time = {'use_sim_time': False}
    bridge_config = LaunchConfiguration('bridge_config')
    return LaunchDescription([
        DeclareLaunchArgument('bridge_config', default_value=os.path.join(
            share, 'config', 'real_arm_bridge.yaml')),
        DeclareLaunchArgument(
            'start_manipulator', default_value='false',
            description='Expose grasp/place only after reviewing its profile'),
        DeclareLaunchArgument('manipulation_config', default_value=os.path.join(
            share, 'config', 'wall_mount_capture_65mm.yaml')),
        GroupAction([
            PushRosNamespace('piper'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[config.robot_description, real_time], output='screen'),
            Node(package='moveit_ros_move_group', executable='move_group',
                 parameters=[params, real_time], output='screen'),
            Node(package='kotek_real_arm', executable='real_arm_bridge',
                 name='real_arm_bridge', parameters=[bridge_config, real_time], output='screen'),
            # Providing grasp/place servers does not send a task goal. The
            # existing program can be called after scene/feedback inspection.
            Node(package='kotek_manipulation', executable='piper_manipulator_node',
                 name='piper_manipulator', condition=IfCondition(
                     LaunchConfiguration('start_manipulator')), parameters=[
                     params, LaunchConfiguration('manipulation_config'),
                     real_time], output='screen'),
        ]),
    ])
