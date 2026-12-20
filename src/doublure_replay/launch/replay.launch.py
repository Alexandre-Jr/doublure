"""Replay in RViz a recording made with record:=true; close the simulation first."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            Shutdown)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sensors_launch = PathJoinSubstitution(
        [FindPackageShare('doublure_bringup'), 'launch', 'sensors.launch.py'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'bag', description='Recording to replay: path of its folder, rosbag2_<date>'),
        IncludeLaunchDescription(sensors_launch),
        # --clock: publishes the recorded time on /clock, 100 times per second, for RViz.
        # --delay: 3 s for RViz to open, not to miss the beginning.
        # --loop: the window pauses before the end. If it ever misses it, the player
        # starts again instead of closing.
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'), '--clock', '100',
                 '--delay', '3', '--loop', '--disable-keyboard-controls'],
            output='screen'),
        # Pause, jumps, speed, and the commands of each instant. Closing it closes everything.
        Node(package='doublure_replay', executable='window', output='screen',
             parameters=[{'bag': LaunchConfiguration('bag')}], on_exit=Shutdown()),
    ])
