"""
Localization (Nav2 AMCL) of limo0 in the recorded labyrinth map; the map contours are published as /obstacles
(e.g. for planner_voronoi.py) and the tracking controller is started.
  ros2 launch loco_planning labyrinth_amcl.launch.py [start_controller:=true] [discretization_resolution:=0.05]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    loco_pkg = get_package_share_directory('loco_planning')
    map_pkg = get_package_share_directory('map_pkg')
    params_file = LaunchConfiguration('nav2_params_file')

    # MAP SERVER: load recorded map for amcl
    map_server = Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                      parameters=[params_file, {'use_sim_time': True,
                                                'yaml_filename': LaunchConfiguration('map_file')}])

    # AMCL: publishes map -> limo0/odom TF
    amcl = Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                parameters=[params_file, {
                    'use_sim_time': True,
                    'initial_pose.x': ParameterValue(LaunchConfiguration('spawn_x'), value_type=float),
                    'initial_pose.y': ParameterValue(LaunchConfiguration('spawn_y'), value_type=float),
                    'initial_pose.yaw': ParameterValue(LaunchConfiguration('spawn_Y'), value_type=float)}])

    lifecycle = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_localization', output='screen',
                     parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server', 'amcl']}])

    # start gazebo (global ns) and spawn limo0 (in namespace limo0)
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
            'start_controller': LaunchConfiguration('start_controller'),
            'debug': 'false',
        }.items())

    # PUBLISH OBSTACLES RETRIEVED FROM IMAGE CONTOURS
    contours = Node(package='map_pkg', executable='convert_labyrinth_map.py',
                    name='map_extract_contours_into_obstacles', output='screen',
                    parameters=[{'use_sim_time': True,
                                 'discretization_resolution': ParameterValue(
                                     LaunchConfiguration('discretization_resolution'), value_type=float)}])

    rviz = Node(package='rviz2', executable='rviz2', name='rviz',
                arguments=['-d', os.path.join(loco_pkg, 'rviz', 'conf_localize.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('start_controller', default_value='true'),
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('world_name', default_value='labyrinth.world'),
        DeclareLaunchArgument('map_file', default_value=os.path.join(map_pkg, 'maps', 'labyrinth.yaml')),
        DeclareLaunchArgument('nav2_params_file', default_value=os.path.join(loco_pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('discretization_resolution', default_value='0.05'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.2'),
        DeclareLaunchArgument('spawn_Y', default_value='0.0'),
        map_server, amcl, lifecycle, spawn_limo, contours, rviz,
    ])
