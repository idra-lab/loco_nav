"""
Navigation in the labyrinth with slam_toolbox (mapping on-line) + Nav2 (replaces ROS1 move_base).
  ros2 launch loco_planning labyrinth_navigation.launch.py
Then send a goal with the "2D Goal Pose" tool of RViz2.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nav2_nodes(params_file, cmd_vel_topic='/limo0/cmd_vel'):
    """Nav2 navigation servers (same set as nav2_bringup/navigation_launch.py) with cmd_vel sent to the robot"""
    common = dict(output='screen', parameters=[params_file, {'use_sim_time': True}])
    lifecycle_nodes = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                       'bt_navigator', 'waypoint_follower', 'velocity_smoother']
    return [
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server', name='smoother_server', **common),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             remappings=[('cmd_vel', cmd_vel_topic)], **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', **common),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower', **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', cmd_vel_topic)], **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': lifecycle_nodes}]),
    ]


def generate_launch_description():
    loco_pkg = get_package_share_directory('loco_planning')
    params_file = LaunchConfiguration('nav2_params_file')

    spawn_limo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(loco_pkg, 'launch', 'spawn_limo.launch.py')),
        launch_arguments={
            'robot_id': '0',
            'world_name': LaunchConfiguration('world_name'),
            'use_gui': LaunchConfiguration('use_gui'),
            'groundtruth_odometry': 'false',
            'sensors': 'true',
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'spawn_Y': LaunchConfiguration('spawn_Y'),
        }.items())

    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
                parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}])

    rviz = Node(package='rviz2', executable='rviz2', name='rviz',
                arguments=['-d', os.path.join(loco_pkg, 'rviz', 'conf_navigation.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('world_name', default_value='labyrinth.world'),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(loco_pkg, 'config', 'slam_toolbox_params.yaml')),
        DeclareLaunchArgument('nav2_params_file', default_value=os.path.join(loco_pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.2'),
        DeclareLaunchArgument('spawn_Y', default_value='0.0'),
        spawn_limo, slam, rviz,
        *nav2_nodes(params_file),
    ])
