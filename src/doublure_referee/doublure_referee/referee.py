"""Referee: tells when the car hits something, or breaks a rule of the race."""

from collections import deque
import json
from math import atan2, cos, hypot, radians, sin

from doublure_referee.circuit import Circuit
from doublure_referee.incidents import Collisions, Lasting, scrapes, side, Stopped, WrongWay
from nav_msgs.msg import Odometry
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Empty, String
import yaml

# s: less than this may only be a bump, or the car falling on its wheels after a reset
CONFIRM = 1.0
SCRAPE = 0.5  # s: a collision that lasts longer is worth a second message
# The models of the world, see doublure_worlds/scripts/track_output.py
THINGS = {'walls': 'wall', 'obstacles': 'obstacle'}
OPPONENT = 'opponent_'  # the models of doublure_traffic: told as 'car'


class Referee(Node):
    """Reads the true state of the car and its contacts, publishes /sim/event."""

    def __init__(self):
        super().__init__('referee')
        with open(self.declare_parameter('track_file', '').value) as file:
            # The race way: that of the front of the grid.
            start = (yaml.safe_load(file).get('start_positions') or [{}])[0]
        with open(self.declare_parameter('walls_file', '').value) as file:
            walls = json.load(file)
        with open(self.declare_parameter('car_file', '').value) as file:
            body = yaml.safe_load(file)['body']
        self.circuit = Circuit(walls, (
            start.get('x', 0.0), start.get('y', 0.0), radians(start.get('yaw', 0.0))))
        self.middle = body['length'] / 2 - body['rear_overhang']  # m, from the rear axle
        self.forget()

        self.publisher = self.create_publisher(String, 'sim/event', 10)
        self.create_subscription(Odometry, 'sim/car_state', self.on_car_state, 10)
        self.create_subscription(Empty, 'sim/car_reset', self.on_car_reset, 10)
        # raw: the message is only read when needed, see on_contacts.
        self.create_subscription(Contacts, 'sim/contacts', self.on_contacts, 1, raw=True)

    def forget(self):
        """Start again with a car that did nothing yet."""
        self.position = None  # of the middle of the car
        self.yaw = 0.0
        self.time = None  # s, of the simulation
        self.read = None  # time of the last contacts read
        self.velocities = deque(maxlen=5)  # m/s, seen from the car, over the last 0.1 s
        self.wrong_way = WrongWay()
        self.stopped = Stopped()
        self.flipped = Lasting(CONFIRM)
        self.off_track = Lasting(CONFIRM)
        self.collisions = Collisions()

    def on_car_reset(self, message):
        """Another car is at the start."""
        self.forget()

    def on_car_state(self, message):
        """Check everything that depends on where the car is."""
        self.time = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        axle, q = message.pose.pose.position, message.pose.pose.orientation
        self.yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        before, self.position = self.position, (
            axle.x + self.middle * cos(self.yaw), axle.y + self.middle * sin(self.yaw))
        speed = message.twist.twist.linear
        self.velocities.append((speed.x, speed.y))

        if before is not None:
            step = self.position[0] - before[0], self.position[1] - before[1]
            if self.wrong_way.update(step, self.circuit.direction(self.position)):
                self.tell('wrong way', 'more than 2 m')
        if self.stopped.update(self.position, self.time):
            self.tell('stopped', 'for 10 s')
        # How much the roof points up: 1 = upright, 0 = on a side, -1 = on the roof
        up = 1 - 2 * (q.x ** 2 + q.y ** 2)
        if self.flipped.update(up < 0.5, self.time):
            self.tell('flipped', 'the car is not on its wheels')
        if self.off_track.update(not self.circuit.inside(self.position), self.time):
            self.tell('off track', 'the car is not between the walls')
        for thing, duration in self.collisions.over(self.time).items():
            if duration > SCRAPE:
                self.get_logger().info(f'The car touched the {thing} for {duration:.1f} s')

    def on_contacts(self, data):
        """
        Look at what the car touches.

        Gazebo sends this at each step of the physics, 1000 times per second,
        while the car touches something: one message per car state is enough.
        """
        if self.time is None or self.read == self.time:
            return
        self.read = self.time
        for contact in deserialize_message(data, Contacts).contacts:
            # model::link::collision; the car is one of the two
            models = [entity.name.split('::')[0]
                      for entity in (contact.collision1, contact.collision2)]
            thing = next((THINGS.get(model, 'car') for model in models
                          if model in THINGS or model.startswith(OPPONENT)), None)
            if thing is None or not contact.positions:
                continue  # the ground
            if self.collisions.touch(thing, self.time):
                place, normal = contact.positions[0], contact.normals[0]
                normal = self.from_car(normal.x, normal.y)
                where = side(normal, self.from_car(
                    place.x - self.position[0], place.y - self.position[1]))
                # The fastest: at the contact, the car has already slowed down.
                velocity = max(self.velocities, key=lambda v: hypot(*v))
                self.tell('scrape' if scrapes(normal, velocity) else 'collision',
                          f'{thing}, {where}, at {hypot(*velocity):.1f} m/s')

    def from_car(self, x, y):
        """Turn a vector of the world into one seen from the car."""
        return (x * cos(self.yaw) + y * sin(self.yaw), y * cos(self.yaw) - x * sin(self.yaw))

    def tell(self, kind, detail):
        """Publish an event, and write it in the terminal."""
        self.publisher.publish(String(data=f'{kind}: {detail}'))
        self.get_logger().warning(f'{kind.capitalize()}: {detail}')


def main():
    rclpy.init()
    # The contacts come at each step of the physics: the default executor costs more.
    executor = EventsExecutor()
    executor.add_node(Referee())
    executor.spin()


if __name__ == '__main__':
    main()
