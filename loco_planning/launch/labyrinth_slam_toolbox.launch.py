"""
Acquire a map of the labyrinth with slam_toolbox (online async) driving limo0 with the keyboard.
  ros2 launch loco_planning labyrinth_slam_toolbox.launch.py
When you explored the map:  ros2 run map_pkg save_map.py labyrinth
(gmapping is not available in ROS2: slam_toolbox replaces it)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    loco_pkg = get_package_share_directory('loco_planning')

    spawn_limo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(loco_pkg, 'launch', 'spawn_limo.launch.py')),
        launch_arguments={
            'robot_id': '0',
            'world_name': LaunchConfiguration('world_name'),
            'use_gui': LaunchConfiguration('use_gui'),
            'groundtruth_odometry': 'false',  # map -> odom is published by slam_toolbox
            'sensors': 'true',
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'spawn_Y': LaunchConfiguration('spawn_Y'),
        }.items())

    # SLAM Toolbox (asynchronous mode): publishes map -> limo0/odom TF and /map
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
                parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}])

    teleop = Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard', name='teleop_keyboard',
                  output='screen', prefix='xterm -e', remappings=[('cmd_vel', '/limo0/cmd_vel')],
                  condition=IfCondition(LaunchConfiguration('teleop')))

    rviz = Node(package='rviz2', executable='rviz2', name='rviz',
                arguments=['-d', os.path.join(loco_pkg, 'rviz', 'conf_slam_toolbox.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true', description='start teleop_twist_keyboard in an xterm'),
        DeclareLaunchArgument('world_name', default_value='labyrinth.world'),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(loco_pkg, 'config', 'slam_toolbox_params.yaml')),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.2'),
        DeclareLaunchArgument('spawn_Y', default_value='0.0'),
        spawn_limo, slam, teleop, rviz,
    ])
