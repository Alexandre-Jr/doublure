"""LiDAR: the simulated scan, with the errors and the limits of the real sensor."""

from array import array
import os

import numpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import yaml


def scale_error(distance, spec):
    """Systematic error: every ray reads too far, or too near, by the same share."""
    return distance * (1 + spec['scale_error'])


def noise(distance, spec, random):
    """Random error, Gaussian: each ray trembles on its own, more if it goes far."""
    deviation = spec['noise_base'] + spec['noise_per_metre'] * distance
    draw = random.normal(size=len(distance))
    return distance + deviation * draw


def lose_rays(ranges, spec, random):
    """Lost rays: some come back empty, whatever is in front of them."""
    lost = random.random(len(ranges)) < spec['lost_rays']
    return numpy.where(lost, numpy.inf, ranges)


def hide_too_near(ranges, spec):
    """Limit of the sensor, not a fault: it cannot measure what is too near."""
    return numpy.where(ranges < spec['range_min'], numpy.inf, ranges)


def measure(ranges, spec, random):
    """
    Return the ranges as the real sensor would measure them.

    ranges: perfect distances, in m, inf where a ray sees nothing.
    spec: the file of the LiDAR in config/components/lidar/.
    random: a generator of numpy.
    """
    ranges = ranges.copy()
    seen = numpy.isfinite(ranges)  # the noise of inf would be nan
    ranges[seen] = noise(scale_error(ranges[seen], spec), spec, random)
    ranges = lose_rays(ranges, spec, random)
    return hide_too_near(ranges, spec)  # last: it applies to what the sensor read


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
            self.spec = yaml.safe_load(file)
        # ideal: without the errors, only the limits. seed: the same one gives the same errors.
        self.ideal = self.declare_parameter('ideal', False).value
        seed = self.declare_parameter('seed', -1).value
        if seed < 0:
            seed = int(numpy.random.default_rng().integers(10000))
        self.random = numpy.random.default_rng(seed)
        self.get_logger().info('Ideal LiDAR' if self.ideal else f'Realistic LiDAR, seed {seed}')

        self.publisher = self.create_publisher(LaserScan, 'scan', 1)
        self.create_subscription(LaserScan, 'sim/scan', self.on_scan, 1)

    def on_scan(self, scan):
        """Publish the scan as the real sensor would; no measurement = inf in the contract."""
        ranges = numpy.array(scan.ranges, dtype=numpy.float32)
        if self.ideal:
            ranges = hide_too_near(ranges, self.spec)
        else:
            ranges = measure(ranges, self.spec, self.random)
        scan.ranges = array('f', ranges.tobytes())
        scan.range_min = float(self.spec['range_min'])
        self.publisher.publish(scan)


def main():
    rclpy.init()
    rclpy.spin(Lidar())


if __name__ == '__main__':
    main()
