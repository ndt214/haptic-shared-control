"""Gazebo + xe mecanum + haptic_teleop.
teleop:=false -> chi mo Gazebo + xe (lai thu bang ban phim)
Driver thiet bi haptic chay rieng; chi can khai bao ten topic cua no."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('haptic_teleop')
    world_path = os.path.join(pkg, 'worlds', 'haptic_world.world')
    with open(os.path.join(pkg, 'urdf', 'mecanum_car.urdf')) as f:
        robot_desc = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('pose_topic', default_value='/phantom/pose'),
        DeclareLaunchArgument('force_topic', default_value='/phantom/force_feedback'),
        DeclareLaunchArgument('teleop', default_value='true'),
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'params.yaml'),
                              description='file tham so teleop (vd: falcon_params.yaml)'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world_path}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),

        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'mecanum_car', '-topic', 'robot_description',
                        '-x', '0', '-y', '0', '-z', '0.02']),

        Node(package='haptic_teleop', executable='teleop_node', name='haptic_teleop',
             output='screen', parameters=[LaunchConfiguration('params')],
             condition=IfCondition(LaunchConfiguration('teleop')),
             remappings=[('/haptic/pose', LaunchConfiguration('pose_topic')),
                         ('/haptic/force', LaunchConfiguration('force_topic'))]),
    ])
