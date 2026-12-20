"""Turns the throttle of the robot into a torque on each wheel (motor model)."""

import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64
import yaml

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def drive_force(throttle, speed, max_force, top_speed, can_reverse, neutral_brake):
    """Force of the whole car. The ESC never pushes against the throttle."""
    force = max_force * (throttle - speed / top_speed)
    if throttle == 0:
        return neutral_brake * force  # the motor, turned by the wheels, holds them back
    if throttle > 0:
        return max(force, 0)
    if not can_reverse and speed <= 0:
        return 0  # not in reverse yet: it can brake, not push backwards
    return min(force, 0)


class Throttle(Node):
    """Receives /cmd/throttle, publishes the torque of each wheel."""

    def __init__(self):
        super().__init__('throttle')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        self.radius = car['wheels']['radius']
        self.max_force = car['drive']['max_force']
        self.top_speed = car['drive']['top_speed']
        self.throttle = 0.0  # CONTRACT.md: 0 before the first command
        self.deadband = car['drive']['deadband']
        self.reverse_delay = car['drive']['reverse_delay']
        self.neutral_brake = car['drive']['neutral_brake']
        self.negative_since = None  # s, simulation time of the first negative throttle

        self.wheels = {
            wheel: self.create_publisher(Float64, f'sim/drive/{wheel}', 1) for wheel in WHEELS}
        self.create_subscription(Float32, 'cmd/throttle', self.on_command, 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)

    def on_command(self, message):
        """Keep the throttle, limited to [-1, 1], and 0 inside the deadband."""
        throttle = max(-1.0, min(message.data, 1.0))
        if abs(throttle) <= self.deadband:
            throttle = 0.0
        self.throttle = throttle

    def on_joint_states(self, message):
        """Torque for the current speed, at each physics update."""
        now = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.throttle >= 0:
            self.negative_since = None
        elif self.negative_since is None:
            self.negative_since = now
        # The ESC needs brake, neutral, then reverse. The motor driver of the
        # robot does it alone: seen from the contract, it is only a delay.
        can_reverse = (self.negative_since is not None
                       and now - self.negative_since >= self.reverse_delay)
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        speed = sum(spins) / len(spins) * self.radius
        force = drive_force(self.throttle, speed, self.max_force, self.top_speed,
                            can_reverse, self.neutral_brake)
        torque = force * self.radius / 4
        for publisher in self.wheels.values():
            publisher.publish(Float64(data=torque))


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Throttle())
    executor.spin()


if __name__ == '__main__':
    main()
