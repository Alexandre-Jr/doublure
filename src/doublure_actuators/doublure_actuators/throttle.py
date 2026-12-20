"""Turns the throttle of the robot into a torque on each wheel (motor and battery model)."""

from doublure_actuators.battery import at_voltage, Battery, drawn_current
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64
import yaml

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def deadband(throttle, drive):
    """
    Limit of the ESC, not a fault: it ignores the throttles near neutral.

    Past the deadband its output starts from 0, so the car never jumps to a speed:
    throttle 1 is still full power.
    """
    if abs(throttle) <= drive['deadband']:
        return 0.0
    sign = 1 if throttle > 0 else -1
    return sign * (abs(throttle) - drive['deadband']) / (1 - drive['deadband'])


def weak_reverse(effort, drive):
    """
    Systematic error, of the ESC: backwards it gives only part of its power.

    Hobby ESCs limit the reverse, to protect the gears and keep the car
    controllable: the same throttle backwards pushes less than forwards.
    """
    return effort * drive['reverse_share'] if effort < 0 else effort


class Punch:
    """
    Slow start, of the ESC and the motor: the push builds up, it does not jump.

    The ESC softens the starts (its punch setting, against wheelspin and broken
    gears), and the current of the motor takes time to rise. Easing off or
    braking is at once.
    """

    def __init__(self, response_time):
        self.response_time = response_time  # s, to get about 63 % of a new push
        self.effort = 0.0

    def follow(self, effort, step):
        """Return the effort given, step seconds later, when this one is asked."""
        rising = abs(effort) > abs(self.effort) and effort * self.effort >= 0
        if rising and self.response_time > 0:
            self.effort += (effort - self.effort) * min(1.0, step / self.response_time)
        else:
            self.effort = effort
        return self.effort


def drive_force(effort, speed, max_force, top_speed, can_reverse, neutral_brake, neutral):
    """
    Force of the whole car. The ESC never pushes against the effort.

    effort: output of the ESC, from -1 to 1. neutral: the ESC is at neutral.
    """
    force = max_force * (effort - speed / top_speed)
    if neutral:
        return neutral_brake * force  # the motor, turned by the wheels, holds them back
    if effort > 0:
        return max(force, 0)
    if not can_reverse and speed <= 0:
        return 0  # not in reverse yet: it can brake, not push backwards
    return min(force, 0)


class Throttle(Node):
    """Receives /cmd/throttle, publishes the torque of each wheel and the battery voltage."""

    def __init__(self):
        super().__init__('throttle')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        self.radius = car['wheels']['radius']
        self.drive = car['drive']  # its errors, and its limits
        self.battery = car['battery']
        self.effort = 0.0  # output of the ESC; CONTRACT.md: neutral before the first command
        # ideal: without the errors, only the limits of the ESC (deadband, reverse delay, brake).
        self.ideal = self.declare_parameter('ideal', False).value
        self.punch = Punch(0.0 if self.ideal else self.drive['response_time'])
        # battery: its voltage at rest at the start, as a voltmeter reads it; 0: the
        # one the motor of the car file is given at. Ideal: it stays there.
        self.voltage = self.declare_parameter('battery', 0.0).value or self.drive['voltage']
        self.cells = Battery(self.voltage, self.battery)
        low, high = self.battery['curve'][0][1], self.battery['curve'][-1][1]
        if not low <= self.voltage <= high:
            self.get_logger().warning(
                f'battery {self.voltage} V: outside the curve of the car file ({low} to {high} V)')
        self.next_report = 0.0  # s, simulation time of the next voltage message
        self.last_time = None  # s, simulation time of the last physics update
        self.negative_since = None  # s, simulation time of the first negative throttle

        self.wheels = {
            wheel: self.create_publisher(Float64, f'sim/drive/{wheel}', 1) for wheel in WHEELS}
        # What the Arduino reads: the doublure_sensors battery node publishes it.
        self.voltage_publisher = self.create_publisher(Float32, 'sim/battery_voltage', 1)
        self.create_subscription(Float32, 'cmd/throttle', self.on_command, 1)
        self.create_subscription(JointState, 'sim/joint_states', self.on_joint_states, 1)

    def on_command(self, message):
        """Keep what the ESC makes of the throttle, limited to [-1, 1]."""
        effort = deadband(max(-1.0, min(message.data, 1.0)), self.drive)
        self.effort = effort if self.ideal else weak_reverse(effort, self.drive)

    def on_joint_states(self, message):
        """Torque for the current speed and voltage, at each physics update."""
        now = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        step = 0.0 if self.last_time is None else max(0.0, now - self.last_time)
        self.last_time = now
        if self.effort >= 0:
            self.negative_since = None
        elif self.negative_since is None:
            self.negative_since = now
        # The ESC needs brake, neutral, then reverse. The motor driver of the
        # robot does it alone: seen from the contract, it is only a delay.
        can_reverse = (self.negative_since is not None
                       and now - self.negative_since >= self.drive['reverse_delay'])
        spins = [message.velocity[message.name.index(f'{wheel}_wheel_joint')]
                 for wheel in WHEELS]
        speed = sum(spins) / len(spins) * self.radius
        effort = self.punch.follow(self.effort, step)
        force = drive_force(at_voltage(effort, self.voltage, self.drive), speed,
                            self.drive['max_force'], self.drive['top_speed'],
                            can_reverse, self.drive['neutral_brake'], self.effort == 0)
        torque = force * self.radius / 4
        for publisher in self.wheels.values():
            publisher.publish(Float64(data=torque))
        if not self.ideal:  # the voltage of the next step
            current = drawn_current(force, effort, self.drive, self.battery)
            self.voltage = self.cells.drain(current, step)
        self.report_voltage(now)

    def report_voltage(self, now):
        """Publish the voltage at the rate of the Arduino, in simulation time."""
        period = 1 / self.battery['rate']
        if abs(now - self.next_report) > period:
            self.next_report = now  # first message, or the simulation time jumped
        if now < self.next_report:
            return
        self.next_report += period
        self.voltage_publisher.publish(Float32(data=float(self.voltage)))


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Throttle())
    executor.spin()


if __name__ == '__main__':
    main()
