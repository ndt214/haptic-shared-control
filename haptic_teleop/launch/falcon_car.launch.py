"""Mot lenh chay tat ca: driver Falcon + Gazebo + xe (co LiDAR) + teleop co tuong ao."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch_ros.actions import Node


def generate_launch_description():
    t = share('haptic_teleop')
    return LaunchDescription([
        IncludeLaunchDescription(Src(os.path.join(share('falcon_ros2'), 'launch', 'falcon.launch.py'))),
        IncludeLaunchDescription(Src(os.path.join(t, 'launch', 'car_sim.launch.py')),
                                 launch_arguments={'teleop': 'false'}.items()),
        Node(package='haptic_teleop', executable='teleop_node', name='haptic_teleop',
             output='screen', parameters=[os.path.join(t, 'config', 'falcon_params.yaml')],
             remappings=[('/haptic/pose', '/falcon/pose'),
                         ('/haptic/force', '/falcon/force'),
                         ('/haptic/limits', '/falcon/limits')]),
    ])
