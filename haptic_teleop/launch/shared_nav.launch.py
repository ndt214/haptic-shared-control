"""Dieu khien chia se nguoi + robot: Falcon + Gazebo + Nav2 + RViz.

ros2 launch haptic_teleop shared_nav.launch.py                 # mode:=shared (mac dinh)
ros2 launch haptic_teleop shared_nav.launch.py mode:=manual    # chi nguoi lai
ros2 launch haptic_teleop shared_nav.launch.py mode:=auto      # chi robot lai
Dat dich bang nut "Nav2 Goal" / "2D Goal Pose" trong RViz.
Doi che do khi dang chay: ros2 param set /haptic_teleop mode auto
"""
import glob
import os
from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    t = share('haptic_teleop')
    nav_params = os.path.join(t, 'config', 'nav2_params.yaml')
    map_yaml = os.path.join(t, 'maps', 'haptic_map.yaml')
    bt_xml = os.path.join(share('nav2_bt_navigator'), 'behavior_trees',
                          'navigate_w_replanning_and_recovery.xml')
    rviz_cfg = os.path.join(share('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')
    sim = {'use_sim_time': True}
    nav_nodes = ['controller_server', 'planner_server', 'recoveries_server', 'bt_navigator']
    bt_libs = sorted(os.path.basename(f)[3:-3] for f in glob.glob(os.path.join(
        get_package_prefix('nav2_behavior_tree'), 'lib', 'libnav2_*_bt_node.so')))

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='shared', description='manual | auto | shared'),
        DeclareLaunchArgument('rviz', default_value='true'),

        IncludeLaunchDescription(Src(os.path.join(share('falcon_ros2'), 'launch', 'falcon.launch.py'))),
        IncludeLaunchDescription(Src(os.path.join(t, 'launch', 'car_sim.launch.py')),
                                 launch_arguments={'teleop': 'false'}.items()),

        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'], parameters=[sim]),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[{'yaml_filename': map_yaml, 'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}]),

        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav_params]),
        Node(package='nav2_recoveries', executable='recoveries_server', name='recoveries_server',
             output='screen', parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav_params, {'default_bt_xml_filename': bt_xml, 'plugin_lib_names': bt_libs}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': nav_nodes}]),

        Node(package='haptic_teleop', executable='teleop_node', name='haptic_teleop', output='screen',
             parameters=[os.path.join(t, 'config', 'falcon_params.yaml'),
                         {'mode': LaunchConfiguration('mode'), 'publish_center': True}],
             remappings=[('/haptic/pose', '/falcon/pose'),
                         ('/haptic/force', '/falcon/force'),
                         ('/haptic/limits', '/falcon/limits'),
                         ('/haptic/center', '/falcon/center')]),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[sim], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
