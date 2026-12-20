"""LiDAR: the simulated scan, without what is too near for the real sensor."""

from array import array
import os

import numpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import yaml


class Lidar(Node):
    """
    Receives the scan of Gazebo, publishes /scan.

    Gazebo does not draw what is nearer than the smallest range of its sensor:
    the rays would go through a near wall and measure what is behind it. So its
    sensor sees from the housing of the LiDAR on, and the limit of the real one
    is applied here.
    """

    def __init__(self):
        super().__init__('lidar')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        spec_file = os.path.join(os.path.dirname(car_file), 'components', 'lidar',
                                 car['lidar']['model'] + '.yaml')
        with open(spec_file) as file:
            self.range_min = float(yaml.safe_load(file)['range_min'])

        self.publisher = self.create_publisher(LaserScan, 'scan', 1)
        self.create_subscription(LaserScan, 'sim/scan', self.on_scan, 1)

    def on_scan(self, scan):
        """Publish the scan; too near = no measurement, inf in the contract."""
        ranges = numpy.array(scan.ranges, dtype=numpy.float32)
        ranges[ranges < self.range_min] = numpy.inf
        scan.ranges = array('f', ranges.tobytes())
        scan.range_min = self.range_min
        self.publisher.publish(scan)


def main():
    rclpy.init()
    rclpy.spin(Lidar())


if __name__ == '__main__':
    main()
