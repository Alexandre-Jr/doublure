"""Drive battery: its voltage, as read by the Arduino of the real car."""

from math import nan

import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32


class Battery(Node):
    """
    Receives the voltage of the battery model, publishes /battery.

    The battery is modelled with the motor (doublure_actuators/battery.py): they
    depend on each other at each physics step. The throttle node sends its
    voltage at the rate of the Arduino.
    """

    def __init__(self):
        super().__init__('battery')
        self.publisher = self.create_publisher(BatteryState, 'battery', 1)
        self.create_subscription(Float32, 'sim/battery_voltage', self.publish, 1)

    def publish(self, voltage):
        """Publish the voltage; every other number is unmeasured: NaN, not 0."""
        message = BatteryState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.voltage = voltage.data
        # A new message has 0 everywhere: percentage 0 would read as empty.
        message.temperature = nan
        message.current = nan
        message.charge = nan
        message.capacity = nan
        message.design_capacity = nan
        message.percentage = nan
        message.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_NIMH
        message.present = True
        self.publisher.publish(message)


def main():
    rclpy.init()
    # Wakes up at each step of the physics: the default executor costs 3 to 4 times more.
    executor = EventsExecutor()
    executor.add_node(Battery())
    executor.spin()


if __name__ == '__main__':
    main()
