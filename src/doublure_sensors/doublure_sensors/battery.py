"""Drive battery: a constant voltage, as read by the Arduino of the real car."""

from math import nan

import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
import yaml


class Battery(Node):
    """Publishes /battery with the voltage of the car file."""

    def __init__(self):
        super().__init__('battery')
        car_file = self.declare_parameter('car_file', '').value
        with open(car_file) as file:
            car = yaml.safe_load(file)
        battery = car['battery']
        self.voltage = battery['voltage']

        self.publisher = self.create_publisher(BatteryState, 'battery', 1)
        self.create_timer(1 / battery['rate'], self.publish)

    def publish(self):
        """Publish the voltage; every other number is unmeasured: NaN, not 0."""
        message = BatteryState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.voltage = float(self.voltage)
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
