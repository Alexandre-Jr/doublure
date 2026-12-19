"""Reset: puts the car back at the start of the track, stopped, when asked."""

from math import cos, sin
from threading import Event

from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from std_msgs.msg import Empty, Float32, String
from std_srvs.srv import Trigger

HEIGHT = 0.05  # m, above the ground: the car drops on its wheels, as in sim.launch.py
# Gazebo answers before it removes the car, and refuses a second car of the
# same name: time of the simulation to leave between the two.
REMOVAL = Duration(seconds=0.05)
TIMEOUT = 5.0  # s, for the new car to show up


class Reset(Node):
    """
    Offers the service /sim/reset: anyone may call it, only this node does it.

    Moving the car would keep its speed. So the car is removed, and a new one
    is created at the start, as at the beginning of the simulation.
    """

    def __init__(self):
        super().__init__('reset')
        world = self.declare_parameter('world', '').value
        self.x = self.declare_parameter('x', 0.0).value
        self.y = self.declare_parameter('y', 0.0).value
        self.yaw = self.declare_parameter('yaw', 0.0).value  # rad
        self.model = None
        self.car_is_back = Event()

        # In their own group: their messages arrive while on_reset waits.
        group = ReentrantCallbackGroup()
        self.remove = self.create_client(
            DeleteEntity, f'/world/{world}/remove', callback_group=group)
        self.create = self.create_client(
            SpawnEntity, f'/world/{world}/create', callback_group=group)
        self.create_subscription(
            String, 'robot_description', self.on_model,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        self.create_subscription(
            Odometry, 'sim/car_state', self.on_car_state, 1, callback_group=group)

        self.throttle = self.create_publisher(Float32, 'cmd/throttle', 1)
        self.steering = self.create_publisher(Float32, 'cmd/steering_angle', 1)
        self.event = self.create_publisher(Empty, 'sim/car_reset', 1)
        # One request at a time: the next one waits for the end of this one.
        # Not in the default group, where /clock is: on_reset waits for it.
        self.create_service(Trigger, 'sim/reset', self.on_reset,
                            callback_group=MutuallyExclusiveCallbackGroup())

    def on_model(self, message):
        """Keep the model of the car, to create it again."""
        self.model = message.data

    def on_car_state(self, message):
        """There is a car in the world."""
        self.car_is_back.set()

    def on_reset(self, request, response):
        """Replace the car by a new one at the start; answer once it is there."""
        if self.model is None or not (self.remove.service_is_ready()
                                      and self.create.service_is_ready()):
            response.message = 'the simulation is not ready'
            return response

        # The simulator keeps the last command: the new car must not obey it.
        self.throttle.publish(Float32(data=0.0))
        self.steering.publish(Float32(data=0.0))

        car = DeleteEntity.Request()
        car.entity.name = 'car'
        car.entity.type = Entity.MODEL
        self.remove.call(car)
        self.get_clock().sleep_for(REMOVAL)

        # Between the two cars: whoever follows the car forgets the old one.
        self.event.publish(Empty())
        self.car_is_back.clear()

        new = SpawnEntity.Request()
        new.entity_factory.name = 'car'
        new.entity_factory.sdf = self.model
        pose = new.entity_factory.pose
        pose.position.x, pose.position.y, pose.position.z = self.x, self.y, HEIGHT
        pose.orientation.z, pose.orientation.w = sin(self.yaw / 2), cos(self.yaw / 2)
        self.create.call(new)

        response.success = self.car_is_back.wait(TIMEOUT)
        response.message = 'car at the start' if response.success else 'the car did not come back'
        self.get_logger().info(f'Reset: {response.message}')
        return response


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(Reset())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
