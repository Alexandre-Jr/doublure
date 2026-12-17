"""Splits the steering angle of the robot between the two front wheels."""

from math import atan, tan

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float64
import yaml


def wheel_angle(steering, wheelbase, y):
    """Angle of a front wheel at y from the centre line (Ackermann)."""
    return atan(wheelbase * tan(steering) / (wheelbase - y * tan(steering)))


class Steering(Node):
    """Receives /cmd/steering_angle, publishes the angle of each wheel."""

    def __init__(self):
        super().__init__('steering')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        self.wheelbase = car['wheelbase']
        self.half_track = car['wheels']['track_front'] / 2
        self.max_left = car['steering']['max_left']
        self.max_right = car['steering']['max_right']

        # Relative names: with a namespace (one per car), they follow it.
        self.left = self.create_publisher(Float64, 'sim/steering/left', 1)
        self.right = self.create_publisher(Float64, 'sim/steering/right', 1)
        self.create_subscription(Float32, 'cmd/steering_angle', self.on_command, 1)

    def on_command(self, message):
        """Limit the angle, then send each wheel its own."""
        steering = max(-self.max_right, min(message.data, self.max_left))
        left = wheel_angle(steering, self.wheelbase, self.half_track)
        right = wheel_angle(steering, self.wheelbase, -self.half_track)
        self.left.publish(Float64(data=left))
        self.right.publish(Float64(data=right))


def main():
    rclpy.init()
    rclpy.spin(Steering())


if __name__ == '__main__':
    main()
