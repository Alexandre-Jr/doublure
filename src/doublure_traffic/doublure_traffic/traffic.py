"""
Traffic: opponents on the track, without sensors, moved by the simulator itself.

Not robot code: obstacles that drive. One node moves them all, from where the
pilot says they are: no physics, no ROS topics per car, so they cost little.
"""

import json
from math import cos, hypot, radians, sin
import os

from ament_index_python.packages import get_package_share_directory
from doublure_traffic.path import middle, Path
from doublure_traffic.pilot import Line, Pilot
from nav_msgs.msg import Odometry
import numpy
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from std_msgs.msg import Empty, Float32
import yaml

RATE = 30.0  # Hz of the simulation time: the opponents move this often
# What the seed draws for each opponent, between these limits: its own line and style
BASE = (0.02, 0.13)       # m from the middle of the track, on the side of its place on the grid
AMPLITUDE = (0.03, 0.10)  # m, how far its line waves to each side
PERIOD = (3.0, 8.0)       # m along the track, for one wave
LATERAL = (1.0, 1.4)      # m/s2 it dares in a turn
PACE = (0.88, 1.08)       # share of opponent_speed, its top speed
# The race starts with the first throttle the robot asks for, or once its car has
# moved this far for any other reason: less, and it would be the car settling on
# its wheels after it is created.
MOVED = 0.05  # m
NAME = 'opponent_{}'  # the referee knows them by this name

# One opponent: the generic car, its paint from meshes/opponents/. Static: it
# moves only when the traffic node puts it somewhere, and nothing pushes it.
MODEL = """<?xml version="1.0"?>
<sdf version="1.11">
  <model name="{name}">
    <static>true</static>
    <link name="body">
      <visual name="body">
        <geometry><mesh><uri>file://{meshes}/body.dae</uri></mesh></geometry>
      </visual>
{wheels}
      <collision name="body">
        <pose>{middle} 0 {centre} 0 0 0</pose>
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>
"""
WHEEL = """      <visual name="tyre_{index}">
        <pose>{x} {y} {radius} 1.5708 0 0</pose>
        <geometry><cylinder><radius>{radius}</radius><length>{width}</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material>
      </visual>
      <visual name="rim_{index}">
        <pose>{x} {y} {radius} 0 0 0</pose>
        <geometry><mesh><uri>file://{meshes}/rim.dae</uri></mesh></geometry>
      </visual>"""


def model(name, meshes, car):
    """Return the SDF of an opponent: the look of a car file, and its body as collision."""
    body, wheels = car['body'], car['wheels']
    places = [(0, wheels['track_rear'] / 2), (0, -wheels['track_rear'] / 2),
              (car['wheelbase'], wheels['track_front'] / 2),
              (car['wheelbase'], -wheels['track_front'] / 2)]
    return MODEL.format(
        name=name, meshes=meshes,
        wheels='\n'.join(WHEEL.format(index=index, x=x, y=y, radius=wheels['radius'],
                                      width=wheels['width'], meshes=meshes)
                         for index, (x, y) in enumerate(places)),
        middle=body['length'] / 2 - body['rear_overhang'], length=body['length'],
        width=body['width'], height=body['height'] - body['ground_clearance'],
        centre=(body['height'] + body['ground_clearance']) / 2)


class Traffic(Node):
    """Creates the opponents on the starting grid, and drives them once the race starts."""

    def __init__(self):
        super().__init__('traffic')
        world = self.declare_parameter('world', '').value
        with open(self.declare_parameter('track_file', '').value) as file:
            grid = [(start['x'], start['y'], radians(start['yaw']))
                    for start in yaml.safe_load(file)['start_positions']]
        with open(self.declare_parameter('walls_file', '').value) as file:
            walls = json.load(file)
        mine = self.declare_parameter('start_position', 0).value
        count = self.declare_parameter('opponents', 0).value
        speed = self.declare_parameter('opponent_speed', 2.0).value
        seed = self.declare_parameter('seed', -1).value
        if seed < 0:
            seed = int(numpy.random.default_rng().integers(10000))
        random = numpy.random.default_rng(seed)

        free = [pose for number, pose in enumerate(grid) if number != mine]
        paints = sorted(os.listdir(os.path.join(
            get_package_share_directory('doublure_description'), 'meshes', 'opponents')))
        if count > min(len(free), len(paints)):
            self.get_logger().error(
                f'opponents:={count}: this track has room for {len(free)} besides the car '
                f'of the robot, and there are {len(paints)} paints; '
                f'{min(len(free), len(paints))} instead')
            count = min(len(free), len(paints))
        self.grid = free[:count]
        self.path = Path(middle(walls), grid[0], walls)
        # Each one its own line, on the side of its place on the grid, and its own style
        sides = [1 if self.path.locate(x, y)[1] > 0 else -1 for x, y, _ in self.grid]
        self.lines = [Line(side * random.uniform(*BASE), random.uniform(*AMPLITUDE),
                           random.uniform(*PERIOD), random.uniform(0, 2 * numpy.pi))
                      for side in sides]
        self.styles = [(speed * random.uniform(*PACE), random.uniform(*LATERAL))
                       for _ in sides]
        self.pilots = []
        self.robot = None  # (x, y) of the car of the robot, from sim/car_state
        self.robot_start = None  # where it was when the race was last set up
        self.go = False

        self.create = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.move = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_subscription(Odometry, 'sim/car_state', self.on_car_state, 1)
        self.create_subscription(Float32, 'cmd/throttle', self.on_throttle, 1)
        self.create_subscription(Empty, 'sim/car_reset', self.on_reset, 1)
        self.spawn(paints)
        self.line_up()
        self.create_timer(1 / RATE, self.drive)  # in simulation time (use_sim_time)
        self.get_logger().info(
            f'{count} opponents, seed {seed}, waiting for the first throttle'
            if count else 'no opponents')

    def spawn(self, paints):
        """Create the opponents in Gazebo, on the grid."""
        share = get_package_share_directory('doublure_description')
        with open(os.path.join(share, 'config', 'generic.yaml')) as file:
            car = yaml.safe_load(file)
        if self.grid and not self.create.wait_for_service(timeout_sec=30.0):
            self.get_logger().error('Gazebo does not answer: no opponents')
            self.grid = []
        for number, (x, y, yaw) in enumerate(self.grid):
            request = SpawnEntity.Request()
            request.entity_factory.name = NAME.format(number + 1)
            request.entity_factory.sdf = model(
                request.entity_factory.name,
                os.path.join(share, 'meshes', 'opponents', paints[number]), car)
            request.entity_factory.pose.position.x, request.entity_factory.pose.position.y = x, y
            request.entity_factory.pose.orientation.z = sin(yaw / 2)
            request.entity_factory.pose.orientation.w = cos(yaw / 2)
            self.create.call_async(request)

    def line_up(self):
        """Put every opponent on its place of the grid, stopped, until the race starts."""
        self.pilots = [Pilot(pose, line, top, lateral) for pose, line, (top, lateral)
                       in zip(self.grid, self.lines, self.styles)]
        self.go = False
        self.robot_start = None

    def on_car_state(self, message):
        """Keep where the car of the robot is; the race starts if it has moved."""
        position = message.pose.pose.position
        self.robot = (position.x, position.y)
        if self.robot_start is None:
            self.robot_start = self.robot
        elif hypot(self.robot[0] - self.robot_start[0],
                   self.robot[1] - self.robot_start[1]) > MOVED:
            self.start()

    def on_throttle(self, message):
        """Start the race with the first throttle the robot asks for: the start signal."""
        if message.data != 0:
            self.start()

    def start(self):
        """Let the opponents go."""
        if not self.go and self.pilots:
            self.go = True
            self.get_logger().info('The race starts')

    def on_reset(self, message):
        """Put the opponents back on the grid: the car of the robot is back there too."""
        self.line_up()
        self.send()

    def drive(self):
        """Move every opponent one step, and show it in Gazebo."""
        if not self.pilots:
            return
        places = [self.path.locate(*pilot.pose()[:2]) for pilot in self.pilots]
        robot = [self.path.locate(*self.robot)] if self.robot else []
        for number, pilot in enumerate(self.pilots):
            others = robot + places[:number] + places[number + 1:]
            pilot.step(self.path, 1 / RATE, others, self.go)
        self.send()

    def send(self):
        """Put each opponent in Gazebo where its pilot says."""
        if not self.move.service_is_ready():
            return
        for number, pilot in enumerate(self.pilots):
            x, y, yaw = pilot.pose()
            request = SetEntityPose.Request()
            request.entity.name = NAME.format(number + 1)
            request.entity.type = Entity.MODEL
            request.pose.position.x, request.pose.position.y = x, y
            request.pose.orientation.z, request.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
            self.move.call_async(request)


def main():
    rclpy.init()
    rclpy.spin(Traffic())


if __name__ == '__main__':
    main()
