"""Splits the steering angle of the robot between the front wheels, as the real car does."""

from collections import deque
from math import atan, tan

import rclpy
from rclpy.duration import Duration
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from std_msgs.msg import Float32, Float64
import yaml

PERIOD = 0.005  # s, between two looks at the waiting commands


def gain(angle, steering):
    """
    Systematic error, of the calibration: the wheels turn gain times the angle asked.

    The robot turns its angle into a PWM width with constants it was given; if
    they are wrong, every angle is wrong by the same share.
    """
    return angle * steering['gain']


def offset(angle, steering):
    """
    Systematic error, of the mounting: with 0 asked, the wheels point a little aside.

    The servo horn sits on a spline, the linkage is adjusted by hand: the centre
    of the servo is rarely the straight line of the car. It drives in a slight curve.
    """
    return angle + steering['offset']


def stop(angle, steering):
    """Limit of the car, not a fault: the wheels cannot turn further."""
    return max(-steering['max_right'], min(angle, steering['max_left']))


class Backlash:
    """
    Play of the linkage: the wheels follow the servo only once the play is taken up.

    Between the servo and the wheels there are several joints with a little play.
    Coming back from one side, the servo first moves within it, and the wheels
    stay where they are: a small change of the angle asked may do nothing.
    """

    def __init__(self, play):
        self.play = play
        self.angle = 0.0  # rad, where the wheels are

    def follow(self, angle):
        """Return where the wheels go when the servo goes to this angle."""
        half = self.play / 2
        self.angle = max(angle - half, min(self.angle, angle + half))
        return self.angle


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
        self.steering = car['steering']  # its errors, and its limits
        self.delay = Duration(seconds=self.steering['delay'])
        # ideal: without the errors, only the limits and the speed of the servo.
        self.ideal = self.declare_parameter('ideal', False).value
        self.backlash = Backlash(self.steering['backlash'])
        self.waiting = deque()  # (when to obey, angle), oldest first

        # Relative names: with a namespace (one per car), they follow it.
        self.left = self.create_publisher(Float64, 'sim/steering/left', 1)
        self.right = self.create_publisher(Float64, 'sim/steering/right', 1)
        self.create_subscription(Float32, 'cmd/steering_angle', self.on_command, 1)
        # In simulation time (use_sim_time), like the delay.
        self.create_timer(PERIOD, self.obey)

    def on_command(self, message):
        """Turn the angle asked into the one of the wheels; the servo obeys after its delay."""
        if self.ideal:
            angle = stop(message.data, self.steering)
        else:
            angle = offset(gain(message.data, self.steering), self.steering)
            angle = self.backlash.follow(stop(angle, self.steering))
        self.waiting.append((self.get_clock().now() + self.delay, angle))

    def obey(self):
        """Send each wheel its angle, from the last command whose delay is over."""
        steering = None
        while self.waiting and self.waiting[0][0] <= self.get_clock().now():
            steering = self.waiting.popleft()[1]
        if steering is None:
            return
        left = wheel_angle(steering, self.wheelbase, self.half_track)
        right = wheel_angle(steering, self.wheelbase, -self.half_track)
        self.left.publish(Float64(data=left))
        self.right.publish(Float64(data=right))


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Steering())
    executor.spin()


if __name__ == '__main__':
    main()
