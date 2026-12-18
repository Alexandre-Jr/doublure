"""Turns the throttle of the robot into a torque on each wheel (motor model)."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64
import yaml

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def drive_force(throttle, speed, max_force, top_speed):
    """Force of the whole car. The ESC never pushes against the throttle."""
    force = max_force * (throttle - speed / top_speed)
    if throttle >= 0:
        return max(force, 0)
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

        self.wheels = {
            wheel: self.create_publisher(Float64, f'sim/drive/{wheel}', 1) for wheel in WHEELS}
        self.create_subscription(Float32, 'cmd/throttle', self.on_command, 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)

    def on_command(self, message):
        """Keep the throttle, limited to [-1, 1]."""
        self.throttle = message.data
        self.throttle = max(self.throttle, -1)
        self.throttle = min(self.throttle, 1)

    def on_joint_states(self, message):
        """Torque for the current speed, at each physics update."""
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        speed = sum(spins) / len(spins) * self.radius
        force = drive_force(self.throttle, speed, self.max_force, self.top_speed)
        torque = force * self.radius / 4
        for publisher in self.wheels.values():
            publisher.publish(Float64(data=torque))


def main():
    rclpy.init()
    rclpy.spin(Throttle())


if __name__ == '__main__':
    main()
