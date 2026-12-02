"""
Two LIMO robots in the hexagon arena with randomly generated gates/obstacles/victims.
  ros2 launch loco_planning multiple_robots.launch.py [start_controller:=true] [debug:=true] [generate_new_config:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    map_pkg = get_package_share_directory('map_pkg')
    loco_pkg = get_package_share_directory('loco_planning')
    cfg = lambda name: LaunchConfiguration(name).perform(context)

    poses = [(cfg('x_pos'), cfg('y_pos'), cfg('yaw_pos')), (cfg('x_pos1'), cfg('y_pos1'), cfg('yaw_pos1'))]

    # Spawn map: publishes borders and obstacles and spawns them in gazebo
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(map_pkg, 'launch', 'spawn_map.launch.py')),
        launch_arguments={
            'gen_map_params_file': cfg('gen_map_params_file'),
            'gazebo_models_path': cfg('gazebo_models_path'),
            'elements_models_path': cfg('elements_models_path'),
            'victims_activated': cfg('victims_activated'),
            'generate_new_config': cfg('generate_new_config'),
            'x_pos_init': '[' + ', '.join(str(float(p[0])) for p in poses) + ']',
            'y_pos_init': '[' + ', '.join(str(float(p[1])) for p in poses) + ']',
            'yaw_pos_init': '[' + ', '.join(str(float(p[2])) for p in poses) + ']',
        }.items())]

    # Start gazebo with limo0, then spawn limo1 (gazebo already running)
    for robot_id, (x, y, yaw) in enumerate(poses):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loco_pkg, 'launch', 'spawn_limo.launch.py')),
            launch_arguments={
                'robot_id': str(robot_id),
                'world_name': cfg('world_name'),
                'use_gui': cfg('use_gui'),
                'start_gazebo': 'true' if robot_id == 0 else 'false',
                'groundtruth_odometry': 'true',  # static TF map -> limoX/odom
                'sensors': 'false',
                'spawn_x': x, 'spawn_y': y, 'spawn_z': '1.0', 'spawn_Y': yaw,
                'start_controller': cfg('start_controller'),
                'debug': cfg('debug'),
            }.items()))

    actions.append(Node(package='rviz2', executable='rviz2', name='rviz',
                        arguments=['-d', os.path.join(loco_pkg, 'rviz', 'conf_multiple.rviz')],
                        parameters=[{'use_sim_time': True}],
                        condition=IfCondition(cfg('use_rviz'))))
    return actions


def generate_launch_description():
    map_pkg = get_package_share_directory('map_pkg')
    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('victims_activated', default_value='true'),
        DeclareLaunchArgument('generate_new_config', default_value='true'),
        DeclareLaunchArgument('start_controller', default_value='true'),
        DeclareLaunchArgument('debug', default_value='false',
                              description='true starts the controllers with a default reference / '
                                          'false waits for the reference to be published in /limoX/ref'),
        DeclareLaunchArgument('world_name', default_value='empty.world'),
        DeclareLaunchArgument('gen_map_params_file', default_value=os.path.join(map_pkg, 'config', 'full_config.yaml')),
        DeclareLaunchArgument('elements_models_path', default_value=os.path.join(map_pkg, 'models')),
        DeclareLaunchArgument('gazebo_models_path', default_value=os.path.join(map_pkg, 'worlds')),
        DeclareLaunchArgument('x_pos', default_value='0.0'),
        DeclareLaunchArgument('y_pos', default_value='0.0'),
        DeclareLaunchArgument('yaw_pos', default_value='0.0'),
        DeclareLaunchArgument('x_pos1', default_value='2.0'),
        DeclareLaunchArgument('y_pos1', default_value='1.0'),
        DeclareLaunchArgument('yaw_pos1', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
