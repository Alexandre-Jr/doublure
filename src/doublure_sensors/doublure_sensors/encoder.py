"""Speed encoder: angular speed of its shaft, as the real optical encoder reads it."""

from math import pi

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
import yaml

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class Encoder(Node):
    """Reads the wheel speeds, publishes /encoder/angular_speed at the encoder rate."""

    def __init__(self):
        super().__init__('encoder')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        encoder = car['encoder']
        self.gear_ratio = encoder['gear_ratio']
        # Slowest speed with at least one pulse per timeout; below it, the firmware reads 0.
        self.min_speed = 2 * pi / (encoder['slots'] * encoder['timeout'])
        self.speed = 0.0

        self.publisher = self.create_publisher(Float32, 'encoder/angular_speed', 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)
        self.create_timer(1 / encoder['rate'], self.publish)

    def on_joint_states(self, message):
        """Keep the shaft speed: no direction, like the real encoder."""
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        self.speed = abs(sum(spins)) / len(spins) * self.gear_ratio

    def publish(self):
        """Publish the last speed, or 0 below the slowest measurable one."""
        speed = 0.0 if self.speed < self.min_speed else self.speed
        self.publisher.publish(Float32(data=speed))


def main():
    rclpy.init()
    rclpy.spin(Encoder())


if __name__ == '__main__':
    main()
