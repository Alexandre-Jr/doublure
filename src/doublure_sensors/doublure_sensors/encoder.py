"""Speed encoder: angular speed of its shaft, as the real optical encoder reads it."""

from math import inf, pi

import numpy
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
import yaml

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def noise(speed, encoder, random):
    """
    Random error, Gaussian, a share of the speed: the holes of the gear are drilled by hand.

    The firmware turns the time between two pulses into a speed; a hole a little
    wider or narrower than the others gives a time, and so a speed, wrong by the
    same share. Stopped, no pulse: no noise either.
    """
    return speed * (1 + encoder['noise'] * random.normal())


class Pulses:
    """
    Pulses of the fork sensor: one each time a hole of the gear passes it.

    The firmware changes its reading only at a pulse, and keeps it in between:
    fast, the reading follows the car; slow, it stays on an old speed.
    """

    def __init__(self, slots):
        self.width = 2 * pi / slots  # rad of the gear, from one hole to the next
        self.angle = 0.0  # rad, turned since the last pulse

    def turn(self, speed, step):
        """Turn the gear at speed (rad/s) for step seconds; return True on a pulse."""
        self.angle += speed * step
        if self.angle < self.width:
            return False
        self.angle %= self.width
        return True


class Encoder(Node):
    """Reads the wheel speeds, publishes /encoder/angular_speed at the encoder rate."""

    def __init__(self):
        super().__init__('encoder')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        self.encoder = car['encoder']
        self.gear_ratio = self.encoder['gear_ratio']
        # Slowest speed with at least one pulse per timeout; below it, the firmware reads 0.
        self.min_speed = 2 * pi / (self.encoder['slots'] * self.encoder['timeout'])
        self.period = 1 / self.encoder['rate']
        self.next_time = 0.0  # s, simulation time of the next message
        # ideal: without the errors, only the limits. seed: the same one gives the same errors.
        self.ideal = self.declare_parameter('ideal', False).value
        seed = self.declare_parameter('seed', -1).value
        if seed < 0:
            seed = int(numpy.random.default_rng().integers(10000))
        self.random = numpy.random.default_rng(seed)
        self.get_logger().info(
            'Ideal encoder' if self.ideal else f'Realistic encoder, seed {seed}')
        self.pulses = Pulses(self.encoder['slots'])
        self.reading = 0.0  # rad/s, what the firmware would send now
        self.last_pulse = -inf  # s, simulation time
        self.last_time = None  # s, simulation time of the last physics update

        self.publisher = self.create_publisher(Float32, 'encoder/angular_speed', 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)

    def on_joint_states(self, message):
        """
        Follow the shaft at each physics update; publish at the encoder rate, in simulation time.

        No direction, like the real encoder. Ideal: the exact speed, 0 below the slowest
        measurable one. Otherwise: what the firmware reads at the last pulse, 0 once
        none came for its timeout.
        """
        now = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        step = 0.0 if self.last_time is None else max(0.0, now - self.last_time)
        self.last_time = now
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        speed = abs(sum(spins)) / len(spins) * self.gear_ratio
        if self.ideal:
            self.reading = speed if speed >= self.min_speed else 0.0
        elif self.pulses.turn(speed, step):
            self.reading = noise(speed, self.encoder, self.random)
            self.last_pulse = now
        elif now - self.last_pulse > self.encoder['timeout']:
            self.reading = 0.0  # the firmware gives up waiting for a pulse

        if abs(now - self.next_time) > self.period:
            self.next_time = now  # first message, or the simulation time jumped
        if now < self.next_time:
            return
        self.next_time += self.period
        self.publisher.publish(Float32(data=float(self.reading)))


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Encoder())
    executor.spin()


if __name__ == '__main__':
    main()
