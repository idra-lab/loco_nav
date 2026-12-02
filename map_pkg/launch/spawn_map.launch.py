"""
Generates (or reloads) the map configuration (borders, gates, obstacles, victims), publishes it on the
/map_borders, /gates, /obstacles, /victims topics, spawns the elements in Gazebo and publishes the /map occupancy grid.
Gazebo must be started separately (e.g. by loco_planning/spawn_limo.launch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, LogInfo
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('map_pkg')

    map_env_params_file = LaunchConfiguration('map_env_params_file')
    gen_map_params_file = LaunchConfiguration('gen_map_params_file')
    generate_new_config = LaunchConfiguration('generate_new_config')
    elements_models_path = LaunchConfiguration('elements_models_path')
    gazebo_models_path = LaunchConfiguration('gazebo_models_path')
    victims_activated = LaunchConfiguration('victims_activated')
    x_pos_init = LaunchConfiguration('x_pos_init')
    y_pos_init = LaunchConfiguration('y_pos_init')
    yaw_pos_init = LaunchConfiguration('yaw_pos_init')

    # Generate the config file full_config.yaml (and exit)
    generate_config = Node(
        package='map_pkg', executable='generate_config_file.py', name='generate_config_file', output='screen',
        parameters=[{
            'map_env_params_file': map_env_params_file,
            'gen_map_params_file': gen_map_params_file,
            'generate_new_config': ParameterValue(generate_new_config, value_type=bool),
            'victims_activated': ParameterValue(victims_activated, value_type=bool),
            'x_pos_init': x_pos_init,
            'y_pos_init': y_pos_init,
            'yaw_pos_init': yaw_pos_init,
            'use_sim_time': True,
        }])

    # Nodes started once full_config.yaml exists: they load it as ROS2 parameter file
    after_config = [
        LogInfo(msg='Map config generated, starting map publishers and spawners'),
        Node(package='map_pkg', executable='send_borders', name='send_borders', output='screen',
             parameters=[gen_map_params_file]),
        Node(package='map_pkg', executable='send_gates', name='send_gates', output='screen',
             parameters=[gen_map_params_file]),
        Node(package='map_pkg', executable='send_obstacles', name='send_obstacles', output='screen',
             parameters=[gen_map_params_file]),
        Node(package='map_pkg', executable='send_victims', name='send_victims', output='screen',
             parameters=[gen_map_params_file], condition=IfCondition(victims_activated)),
        Node(package='map_pkg', executable='send_timeout', name='send_timeout', output='screen',
             parameters=[gen_map_params_file], condition=IfCondition(victims_activated)),
        # spawn in gazebo
        Node(package='map_pkg', executable='spawn_borders.py', name='spawn_borders', output='screen',
             parameters=[{'gen_map_params_file': gen_map_params_file, 'gazebo_models_path': gazebo_models_path}]),
        Node(package='map_pkg', executable='spawn_obstacles.py', name='spawn_obstacles', output='screen',
             parameters=[{'gen_map_params_file': gen_map_params_file, 'elements_models_path': elements_models_path}]),
        Node(package='map_pkg', executable='spawn_gates.py', name='spawn_gates', output='screen',
             parameters=[{'gen_map_params_file': gen_map_params_file, 'elements_models_path': elements_models_path}]),
        # Create PGM map from borders and obstacles and publish it on /map (needed only for nav2)
        Node(package='map_pkg', executable='create_map_pgm.py', name='create_map_pgm', output='screen',
             parameters=[{'use_sim_time': True}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map_env_params_file', default_value=os.path.join(pkg, 'config', 'map_config.yaml')),
        DeclareLaunchArgument('gen_map_params_file', default_value=os.path.join(pkg, 'config', 'full_config.yaml')),
        DeclareLaunchArgument('generate_new_config', default_value='true'),
        DeclareLaunchArgument('elements_models_path', default_value=os.path.join(pkg, 'models')),
        DeclareLaunchArgument('gazebo_models_path', default_value=os.path.join(pkg, 'worlds')),
        DeclareLaunchArgument('victims_activated', default_value='false'),
        # initial positions of the robots (to avoid spawning elements on top of them)
        DeclareLaunchArgument('x_pos_init', default_value='[0.0]'),
        DeclareLaunchArgument('y_pos_init', default_value='[0.0]'),
        DeclareLaunchArgument('yaw_pos_init', default_value='[0.0]'),
        generate_config,
        RegisterEventHandler(OnProcessExit(target_action=generate_config, on_exit=after_config)),
    ])
