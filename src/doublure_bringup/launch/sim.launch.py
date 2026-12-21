"""Start the simulation: a world in Gazebo, with a car in it."""

from math import radians
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.substitutions import (Command, IfElseSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml

# What record:=true keeps: the commands, the sensors, what really happened, what
# RViz needs to draw the car, and the texts of the nodes. Not /clock nor
# /sim/joint_states: about 1000 messages per second each.
RECORDED = [
    '/cmd/throttle', '/cmd/steering_angle',
    '/scan', '/sim/scan_perfect', '/camera/image_raw', '/sim/camera/image_raw',
    '/encoder/angular_speed',
    '/ultrasonic/rear', '/sim/ultrasonic_perfect', '/battery',
    '/sim/car_state', '/sim/car_reset', '/sim/lap_time', '/sim/event',
    '/tf', '/tf_static', '/robot_description',
    '/rosout',
]


def create_car(context):
    """
    Create the car at its start position on the track, or at the origin.

    Also start the node that puts it back there, on /sim/reset, and the
    opponents on the other places of the grid.

    A function, not a plain Node: it needs the values of world:= and
    start_position:= to find the place, and they are only known when the launch runs.
    """
    world = LaunchConfiguration('world').perform(context)
    number = int(LaunchConfiguration('start_position').perform(context))
    track_file = os.path.join(
        get_package_share_directory('doublure_worlds'), 'tracks', world + '.yaml')
    positions = [{}]
    if os.path.exists(track_file):
        with open(track_file) as file:
            positions = yaml.safe_load(file).get('start_positions') or [{}]
    if not 0 <= number < len(positions):
        raise ValueError(f'start_position:={number}: the track {world} has the positions '
                         f'0 to {len(positions) - 1}')
    start = positions[number]
    x, y = float(start.get('x', 0.0)), float(start.get('y', 0.0))
    yaw = radians(start.get('yaw', 0.0))
    # Reads /robot_description and creates the car, 5 cm above the ground.
    return [Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', '/robot_description', '-name', 'car',
                            '-x', str(x), '-y', str(y), '-z', '0.05', '-Y', str(yaw)]),
            Node(package='doublure_reset', executable='reset', output='screen',
                 parameters=[{'world': world, 'x': x, 'y': y, 'yaw': yaw}]),
            # The services of Gazebo that the reset and the opponents use; their names
            # contain the world.
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='reset_bridge',
                 arguments=[f'/world/{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
                            f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                            f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose'])
            ] + opponents(context, world, track_file, number)


def opponents(context, world, track_file, number):
    """Start the traffic node, which creates and drives the opponents, if any."""
    count = int(LaunchConfiguration('opponents').perform(context))
    if count <= 0:
        return []
    share = get_package_share_directory('doublure_worlds')
    return [Node(package='doublure_traffic', executable='traffic', output='screen',
                 parameters=[{'world': world, 'track_file': track_file,
                              'walls_file': os.path.join(share, 'worlds', world + '_walls.json'),
                              'start_position': number, 'opponents': count,
                              'opponent_speed': float(
                                  LaunchConfiguration('opponent_speed').perform(context)),
                              'seed': int(LaunchConfiguration('seed').perform(context)),
                              'use_sim_time': True}])]


def generate_launch_description():
    world = PathJoinSubstitution(
        [FindPackageShare('doublure_worlds'), 'worlds', [LaunchConfiguration('world'), '.sdf']])
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('doublure_description'), 'urdf', 'tt02.urdf.xacro'])
    gz_launch = PathJoinSubstitution(
        [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    bridge_file = PathJoinSubstitution(
        [FindPackageShare('doublure_bringup'), 'config', 'bridge.yaml'])
    car_file = PathJoinSubstitution(
        [FindPackageShare('doublure_description'), 'config',
         [LaunchConfiguration('car'), '.yaml']])

    track_file = PathJoinSubstitution(
        [FindPackageShare('doublure_worlds'), 'tracks', [LaunchConfiguration('world'), '.yaml']])

    # Generated with the world
    walls_file = PathJoinSubstitution(
        [FindPackageShare('doublure_worlds'), 'worlds',
         [LaunchConfiguration('world'), '_walls.json']])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' car:=', LaunchConfiguration('car'),
                 ' ideal:=', LaunchConfiguration('ideal')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'car', default_value='ensta_yellow_covapsy2627',
            description='Car to simulate: name of a file in config/, without .yaml'),
        DeclareLaunchArgument(
            'world', default_value='covapsy_2026',
            description='Track to load: name of a file in doublure_worlds/tracks/, without .yaml'),
        DeclareLaunchArgument(
            'start_position', default_value='0',
            description='Where the car starts: 0 at the front of the grid, then 1, 2...'),
        DeclareLaunchArgument(
            'opponents', default_value='0',
            description='Opponents on the grid behind or around the car: the generic car, '
                        'without sensors, driven by the simulator'),
        DeclareLaunchArgument(
            'opponent_speed', default_value='2.0',
            description='Top speed of the opponents, m/s: each one a little more or less'),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='false: no Gazebo window, the simulation is the same'),
        DeclareLaunchArgument(
            'referee', default_value='false', choices=['true', 'false'],
            description='true: time the laps, tell the collisions and the faults'),
        DeclareLaunchArgument(
            'ideal', default_value='true', choices=['true', 'false'],
            description='false: sensors, steering, motor and battery with the errors of the real '
                        'ones'),
        DeclareLaunchArgument(
            'battery', default_value='0.0',
            description='volts at rest at the start, as a voltmeter reads them; '
                        '0: drive voltage of the car file'),
        DeclareLaunchArgument(
            'seed', default_value='-1',
            description='with ideal:=false, 0 or more: draws the same errors each time'),
        DeclareLaunchArgument(
            'record', default_value='false', choices=['true', 'false'],
            description='true: record the topics in rosbag2_<date>/, in the current folder'),
        # Gazebo with the world; -r starts the physics at once, -s only the server.
        IncludeLaunchDescription(gz_launch, launch_arguments={
            'gz_args': [IfElseSubstitution(LaunchConfiguration('gui'), '-r ', '-s -r '), world],
        }.items()),
        # Publishes the car model on /robot_description.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             remappings=[('joint_states', 'sim/joint_states')]),
        OpaqueFunction(function=create_car),
        # Copies the topics listed in bridge.yaml between Gazebo and ROS.
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': bridge_file}]),
        # Splits /cmd/steering_angle between the two front wheels.
        Node(package='doublure_actuators', executable='steering',
             parameters=[{'car_file': car_file, 'use_sim_time': True,
                          'ideal': LaunchConfiguration('ideal')}]),
        # Turns /cmd/throttle into a torque on each wheel (motor and battery model).
        Node(package='doublure_actuators', executable='throttle',
             parameters=[{'car_file': car_file, 'ideal': LaunchConfiguration('ideal'),
                          'battery': ParameterValue(LaunchConfiguration('battery'),
                                                    value_type=float)}]),
        # Publishes /encoder/angular_speed from the wheel speeds, as the firmware reads it.
        Node(package='doublure_sensors', executable='encoder', output='screen',
             parameters=[{'car_file': car_file, 'ideal': LaunchConfiguration('ideal'),
                          'seed': LaunchConfiguration('seed')}]),
        # Publishes /scan: the simulated scan, with the errors of the real sensor.
        Node(package='doublure_sensors', executable='lidar', output='screen',
             parameters=[{'car_file': car_file, 'ideal': LaunchConfiguration('ideal'),
                          'seed': LaunchConfiguration('seed')}]),
        # Publishes /camera/image_raw: the picture of Gazebo, as the real camera sees it.
        Node(package='doublure_sensors', executable='camera', output='screen',
             parameters=[{'car_file': car_file, 'ideal': LaunchConfiguration('ideal'),
                          'seed': LaunchConfiguration('seed')}]),
        # Publishes /ultrasonic/rear: the nearest echo of the simulated cone.
        Node(package='doublure_sensors', executable='ultrasonic', output='screen',
             parameters=[{'car_file': car_file, 'ideal': LaunchConfiguration('ideal'),
                          'seed': LaunchConfiguration('seed')}]),
        # Publishes /battery, from the voltage of the battery model.
        Node(package='doublure_sensors', executable='battery',
             parameters=[{'use_sim_time': True}]),
        # Optional: times the laps, shows them here and publishes /sim/lap_time.
        Node(package='doublure_referee', executable='lap_timer', output='screen',
             parameters=[{'car_file': car_file, 'track_file': track_file}],
             condition=IfCondition(LaunchConfiguration('referee'))),
        # Optional: tells the collisions and the faults, here and on /sim/event.
        Node(package='doublure_referee', executable='referee', output='screen',
             parameters=[{'car_file': car_file, 'track_file': track_file,
                          'walls_file': walls_file}],
             condition=IfCondition(LaunchConfiguration('referee'))),
        # Optional: records the topics above, stamped with the simulation time.
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '--disable-keyboard-controls',
                 '--storage-preset-profile', 'zstd_fast', '--topics', *RECORDED],
            output='screen',
            condition=IfCondition(LaunchConfiguration('record'))),
    ])
