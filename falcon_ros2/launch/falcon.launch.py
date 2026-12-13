from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='falcon_ros2', executable='falcon_node', name='falcon_node',
             output='screen',
             parameters=[{
                 'spring_k': 100.0,
                 'damping': 1.0,
                 'max_force': 9.0,
                 'center_z': 0.11,
                 'wall_k': 2500.0,
                 'wall_damping': 10.0,
             }]),
    ])
