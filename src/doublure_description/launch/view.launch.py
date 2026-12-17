"""Show a car model in RViz, with sliders to turn and steer the wheels."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('doublure_description')
    xacro_file = PathJoinSubstitution([share, 'urdf', 'tt02.urdf.xacro'])
    rviz_file = PathJoinSubstitution([share, 'rviz', 'view.rviz'])

    # Runs xacro at launch time: editing the YAML needs no rebuild.
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' car:=', LaunchConfiguration('car')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'car', default_value='ensta_yellow_covapsy2627',
            description='Car to show: name of a file in config/, without .yaml'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
