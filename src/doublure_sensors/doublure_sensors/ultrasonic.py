"""Rear ultrasonic sensor: the nearest echo of the simulated cone, as sensor_msgs/Range."""

import os

import numpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
import yaml


def noise(distance, spec, random):
    """Random error, Gaussian: the echo comes back a little early or late, by the surface."""
    return distance + spec['noise'] * random.normal()


def lose_echo(spec, random):
    """Lost echo: a soft or slanted surface sends nothing back; return True when it happens."""
    return random.random() < spec['lost_echoes']


def whole_cm(distance):
    """Limit of the firmware, not a fault: it asks the sensor for whole centimetres."""
    return round(distance, 2)


class Ultrasonic(Node):
    """Receives the fan of rays, publishes /ultrasonic/rear."""

    def __init__(self):
        super().__init__('ultrasonic')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        spec_file = os.path.join(os.path.dirname(car_file), 'components', 'ultrasonic',
                                 car['ultrasonic_rear']['model'] + '.yaml')
        with open(spec_file) as file:
            spec = yaml.safe_load(file)
        self.range_min = spec['range_min']
        self.ray_setback = spec['ray_setback']
        self.no_echo = float(spec['no_echo'])
        self.too_close = float(spec['too_close'])
        self.spec = spec
        # ideal: without the errors, only the limits. seed: the same one gives the same errors.
        self.ideal = self.declare_parameter('ideal', False).value
        seed = self.declare_parameter('seed', -1).value
        if seed < 0:
            seed = int(numpy.random.default_rng().integers(10000))
        self.random = numpy.random.default_rng(seed)
        self.get_logger().info(
            'Ideal ultrasonic' if self.ideal else f'Realistic ultrasonic, seed {seed}')

        self.publisher = self.create_publisher(Range, 'ultrasonic/rear', 1)
        # Without the errors, to compare: not part of the contract.
        self.perfect = self.create_publisher(Range, 'sim/ultrasonic_perfect', 1)
        self.create_subscription(LaserScan, 'sim/ultrasonic_rear', self.on_scan, 1)

    def on_scan(self, scan):
        """Keep the nearest echo, like the real sensor."""
        # distances from the face: the rays start ray_setback behind it
        echoes = [r - self.ray_setback for r in scan.ranges if r <= scan.range_max]
        self.perfect.publish(self.as_range(scan, echoes))
        if echoes and not self.ideal:
            nearest = noise(min(echoes), self.spec, self.random)
            echoes = [] if lose_echo(self.spec, self.random) else [whole_cm(nearest)]
        self.publisher.publish(self.as_range(scan, echoes))

    def as_range(self, scan, echoes):
        """Return the nearest echo as a sensor_msgs/Range, or what the sensor sends without one."""
        message = Range()
        message.header = scan.header
        message.radiation_type = Range.ULTRASOUND
        message.field_of_view = scan.angle_max - scan.angle_min
        message.min_range = self.range_min
        message.max_range = scan.range_max
        if not echoes:
            message.range = self.no_echo
        elif min(echoes) < self.range_min:
            message.range = self.too_close
        else:
            message.range = min(echoes)
        return message


def main():
    rclpy.init()
    rclpy.spin(Ultrasonic())


if __name__ == '__main__':
    main()
