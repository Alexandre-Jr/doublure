"""Lap timer: times each lap, when the front of the car crosses the start line."""

from math import atan2, cos, radians, sin

from doublure_referee.finish_line import crossing, make_line
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32
import yaml


class LapTimer(Node):
    """Reads the true state of the car, publishes /sim/lap_time at the end of each lap."""

    def __init__(self):
        super().__init__('lap_timer')
        with open(self.declare_parameter('track_file', '').value) as file:
            track = yaml.safe_load(file)
        with open(self.declare_parameter('car_file', '').value) as file:
            body = yaml.safe_load(file)['body']
        if not track.get('markings'):
            raise ValueError('the track has no start line: add one to its markings')
        # The first marking of a track is its start line.
        line = track['markings'][0]['line']
        # The race way: that of the grid.
        yaw = radians((track.get('start_positions') or [{}])[0].get('yaw', 0.0))
        self.line = make_line(line['from'], line['to'], yaw)
        self.front = body['length'] - body['rear_overhang']  # m, from the rear axle

        self.before = None      # where the front of the car was
        self.lap_start = None   # s, None until the first crossing
        self.laps = 0
        self.best = None        # s
        self.owed = 0           # crossings the wrong way, not cancelled yet

        self.publisher = self.create_publisher(Float32, 'sim/lap_time', 10)
        self.create_subscription(Odometry, 'sim/car_state', self.on_car_state, 10)
        self.create_subscription(Empty, 'sim/car_reset', self.on_car_reset, 10)

    def on_car_state(self, message):
        """Look for a crossing between the last position of the front and this one."""
        position, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        now = (position.x + self.front * cos(yaw), position.y + self.front * sin(yaw))
        before, self.before = self.before, now
        if before is None:
            return

        way = crossing(self.line, before, now)
        if way == -1:
            self.owed += 1
            self.get_logger().warning('Line crossed the wrong way')
        elif way == 1 and self.owed > 0:
            self.owed -= 1  # only undoes a crossing the wrong way: not a lap
        elif way == 1:
            # The time of the simulation: right even if Gazebo runs slowly.
            stamp = message.header.stamp
            self.on_lap(stamp.sec + stamp.nanosec * 1e-9)

    def on_car_reset(self, message):
        """Forget the lap in progress: the jump to the start is not a crossing."""
        self.before = None
        self.lap_start = None
        self.owed = 0

    def on_lap(self, time):
        """End the lap, if there is one, and start the next."""
        if self.lap_start is None:
            self.get_logger().info('Timer started')
        else:
            lap = time - self.lap_start
            self.laps += 1
            self.best = lap if self.best is None else min(self.best, lap)
            self.get_logger().info(f'Lap {self.laps}: {lap:.2f} s (best: {self.best:.2f} s)')
            self.publisher.publish(Float32(data=lap))
        self.lap_start = time


def main():
    rclpy.init()
    rclpy.spin(LapTimer())


if __name__ == '__main__':
    main()
