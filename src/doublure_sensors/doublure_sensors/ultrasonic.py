"""Rear ultrasonic sensor: the nearest echo of the simulated cone, as sensor_msgs/Range."""

import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
import yaml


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

        self.publisher = self.create_publisher(Range, 'ultrasonic/rear', 1)
        self.create_subscription(LaserScan, 'sim/ultrasonic_rear', self.on_scan, 1)

    def on_scan(self, scan):
        """Keep the nearest echo, like the real sensor."""
        # distances from the face: the rays start ray_setback behind it
        echoes = [r - self.ray_setback for r in scan.ranges if r <= scan.range_max]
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
        self.publisher.publish(message)


def main():
    rclpy.init()
    rclpy.spin(Ultrasonic())


if __name__ == '__main__':
    main()
