"""Visualize the LIMO URDF in RViz2 with joint sliders: ros2 launch limo_description rviz.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('limo_description')
    robot_id = LaunchConfiguration('robot_id')
    sensors = LaunchConfiguration('sensors')
    rviz_conf = LaunchConfiguration('rviz_conf')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'limo_four_diff.xacro'),
                 ' robot_id:=', robot_id, ' sensors:=', sensors]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='0'),
        DeclareLaunchArgument('sensors', default_value='false'),
        DeclareLaunchArgument('rviz_conf', default_value=os.path.join(pkg, 'rviz', 'conf.rviz')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'publish_frequency': 200.0}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_conf]),
    ])
