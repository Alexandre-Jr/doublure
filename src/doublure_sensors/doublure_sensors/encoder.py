"""Speed encoder: angular speed of its shaft, as the real optical encoder reads it."""

from math import pi

import rclpy
from rclpy.experimental import EventsExecutor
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
        self.period = 1 / encoder['rate']
        self.next_time = 0.0  # s, simulation time of the next message

        self.publisher = self.create_publisher(Float32, 'encoder/angular_speed', 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)

    def on_joint_states(self, message):
        """
        Publish the shaft speed, at the encoder rate in simulation time.

        No direction, like the real encoder; 0 below the slowest measurable speed.
        """
        now = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if abs(now - self.next_time) > self.period:
            self.next_time = now  # first message, or the simulation time jumped
        if now < self.next_time:
            return
        self.next_time += self.period
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        speed = abs(sum(spins)) / len(spins) * self.gear_ratio
        if speed < self.min_speed:
            speed = 0.0
        self.publisher.publish(Float32(data=speed))


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Encoder())
    executor.spin()


if __name__ == '__main__':
    main()
