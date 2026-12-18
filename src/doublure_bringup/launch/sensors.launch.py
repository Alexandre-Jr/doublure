"""Show in RViz what the sensors of the simulated car measure; needs sim.launch.py running."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz_file = PathJoinSubstitution(
        [FindPackageShare('doublure_bringup'), 'rviz', 'sensors.rviz'])

    return LaunchDescription([
        # The sensors are stamped with the simulation time.
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
             parameters=[{'use_sim_time': True}]),
    ])
