"""LiDAR: the simulated scan, with the errors and the limits of the real sensor."""

from array import array
from collections import deque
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


def part_of_ray(angles, start, parts, clockwise=True):
    """
    Return in which part of the turn each ray is measured, from 0 to parts - 1.

    angles: of the rays, in rad, counter-clockwise from the front of the car.
    start: where the turn starts, in rad.
    parts: how many parts the turn is cut in.
    clockwise: the way the sensor turns, seen from above.
    """
    width = 2 * numpy.pi / parts
    # How far the sensor turned to each ray; the angles grow counter-clockwise.
    turned = ((start - angles) if clockwise else (angles - start)) % (2 * numpy.pi)
    part = numpy.zeros(len(angles), dtype=int)
    for number in range(parts):
        inside = (turned >= number * width) & (turned < (number + 1) * width)
        part[inside] = number
    return part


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
        self.start = car['lidar']['start_angle']
        self.parts = self.spec['parts']  # pictures of Gazebo per turn: see on_picture
        self.picture_of_ray = None  # for each ray, the picture it comes from
        self.turn = None  # the turn being put together: the first picture, then its parts
        self.waiting = deque()  # finished turns, until their delay is over: (when, scan, ranges)

        self.publisher = self.create_publisher(LaserScan, 'scan', 1)
        # The same instant without the errors, to compare them: internal (sim/), not for the robot.
        self.perfect = self.create_publisher(LaserScan, 'sim/scan_perfect', 1)
        self.create_subscription(LaserScan, 'sim/scan',
                                 self.on_scan if self.ideal else self.on_picture, 1)

    def on_scan(self, scan):
        """Ideal sensor: publish each scan of Gazebo, with the limits of the real one."""
        ranges = hide_too_near(numpy.array(scan.ranges, dtype=numpy.float32), self.spec)
        self.publish(scan, ranges)
        self.publish(scan, ranges, self.perfect)  # the same: there are no errors

    def on_picture(self, picture):
        """
        Real sensor: put a turn together from several pictures of Gazebo.

        The real one measures one ray after the other while it turns, and the car
        moves meanwhile. So each picture gives only the rays measured at its moment.
        """
        ranges = numpy.array(picture.ranges, dtype=numpy.float32)
        if self.picture_of_ray is None or len(self.picture_of_ray) != len(ranges):
            angles = picture.angle_min + numpy.arange(len(ranges)) * picture.angle_increment
            self.picture_of_ray = part_of_ray(angles, self.start, self.parts,
                                              self.spec['clockwise'])
        # Which picture of the turn this one is: they come self.parts times per turn.
        time = picture.header.stamp.sec + picture.header.stamp.nanosec * 1e-9
        number = round(time * self.spec['rate'] * self.parts) % self.parts
        if number == 0:
            self.turn = picture  # the turn starts: it takes the time of this picture
            self.turn_ranges = ranges.copy()
            self.perfect_ranges = hide_too_near(ranges, self.spec)
        elif self.turn is not None:
            now = self.picture_of_ray == number
            self.turn_ranges[now] = ranges[now]
        if number == self.parts - 1 and self.turn is not None:
            self.turn.scan_time = 1 / self.spec['rate']
            end = time + self.turn.scan_time / self.parts
            self.waiting.append((end + self.spec['delay'], self.turn, self.perfect_ranges,
                                 measure(self.turn_ranges, self.spec, self.random)))
            self.turn = None
        # The pictures are the clock: in time of the simulation, also when it runs slowly.
        while self.waiting and self.waiting[0][0] <= time + 1e-6:
            _, turn, perfect, ranges = self.waiting.popleft()
            self.publish(turn, perfect, self.perfect)  # both at once, to compare them
            self.publish(turn, ranges, self.publisher)

    def publish(self, scan, ranges, publisher=None):
        """Publish a copy of a scan with these ranges; no measurement = inf in the contract."""
        scan = LaserScan(header=scan.header, angle_min=scan.angle_min, angle_max=scan.angle_max,
                         angle_increment=scan.angle_increment, scan_time=scan.scan_time,
                         range_min=float(self.spec['range_min']), range_max=scan.range_max,
                         ranges=array('f', ranges.tobytes()))
        (publisher or self.publisher).publish(scan)


def main():
    rclpy.init()
    rclpy.spin(Lidar())


if __name__ == '__main__':
    main()
