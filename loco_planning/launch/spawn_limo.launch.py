"""
Starts Gazebo (optional, global namespace) and spawns limo<robot_id> in namespace /limo<robot_id>:
robot_state_publisher, spawn_entity, (optional) static TF map->limoX/odom and (optional) the tracking controller.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            AppendEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_pkg = get_package_share_directory('map_pkg')
    limo_pkg = get_package_share_directory('limo_description')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    robot_id = LaunchConfiguration('robot_id')
    world_name = LaunchConfiguration('world_name')
    groundtruth_odometry = LaunchConfiguration('groundtruth_odometry')
    sensors = LaunchConfiguration('sensors')
    use_gui = LaunchConfiguration('use_gui')
    start_gazebo = LaunchConfiguration('start_gazebo')
    start_controller = LaunchConfiguration('start_controller')
    debug = LaunchConfiguration('debug')
    robot_name = PythonExpression(["'limo' + '", robot_id, "'"])

    # Start gazebo (global namespace). Scoped in a GroupAction: the launch arguments of the include
    # (e.g. params_file) must not leak into the including launch files (e.g. the nav2 params_file)
    gazebo = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': PathJoinSubstitution([map_pkg, 'worlds', world_name]),
            'gui': use_gui,
            'pause': 'false',
            'verbose': 'false',
            'params_file': os.path.join(get_package_share_directory('loco_planning'), 'config', 'gazebo_params.yaml'),
        }.items())],
        condition=IfCondition(start_gazebo))

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(limo_pkg, 'urdf', 'limo_four_diff.xacro'),
                 ' robot_id:=', robot_id, ' sensors:=', sensors]), value_type=str)

    # robot-specific nodes live in namespace limo<robot_id> (gazebo must stay global!)
    robot_group = GroupAction([
        PushRosNamespace(robot_name),
        # Publish link TFs (and /limoX/robot_description)
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_description, 'publish_frequency': 100.0, 'use_sim_time': True}]),
        # Spawn limo in simulation (gazebo plugins have their namespace set in the URDF)
        Node(package='gazebo_ros', executable='spawn_entity.py', name='spawn_model', output='screen',
             arguments=['-topic', 'robot_description', '-entity', robot_name,
                        '-x', LaunchConfiguration('spawn_x'), '-y', LaunchConfiguration('spawn_y'),
                        '-z', LaunchConfiguration('spawn_z'), '-Y', LaunchConfiguration('spawn_Y'),
                        '-timeout', '120']),
        # this emulates perfect no drift condition matching odom (that usually drifts) with map
        Node(package='tf2_ros', executable='static_transform_publisher',
             name=PythonExpression(["'map_to_limo' + '", robot_id, "' + '_odom'"]),
             arguments=['--frame-id', 'map', '--child-frame-id', PythonExpression(["'limo' + '", robot_id, "' + '/odom'"])],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(groundtruth_odometry)),
        # trajectory tracking controller
        Node(package='loco_planning', executable='controller.py', name='controller', output='screen',
             arguments=['--robot_id', robot_id, '--debug', debug],
             emulate_tty=True,  # unbuffered, colored prints
             condition=IfCondition(start_controller)),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='0'),
        DeclareLaunchArgument('world_name', default_value='empty.world'),
        DeclareLaunchArgument('groundtruth_odometry', default_value='true'),
        DeclareLaunchArgument('sensors', default_value='true', description='if true it starts lidar, camera, imu'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.2'),
        DeclareLaunchArgument('spawn_Y', default_value='0.0'),
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('start_gazebo', default_value='true',
                              description='set to false when gazebo is already started (2nd, 3rd... robot)'),
        DeclareLaunchArgument('start_controller', default_value='false',
                              description='if true starts the trajectory tracking controller of the robot'),
        DeclareLaunchArgument('debug', default_value='false',
                              description='true: controller follows a default chicane / false: waits for /limoX/ref'),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(map_pkg, 'models')),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(map_pkg, 'worlds')),
        AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', os.path.join(map_pkg, 'worlds')),
        gazebo,
        robot_group,
    ])
