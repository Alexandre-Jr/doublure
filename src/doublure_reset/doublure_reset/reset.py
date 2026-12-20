"""Reset: puts the car back at the start of the track, stopped, when asked."""

from math import cos, inf, sin
from threading import Event
from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, Float32, String
from std_srvs.srv import Trigger

HEIGHT = 0.05  # m, above the ground: the car drops on its wheels, as in sim.launch.py
# Gazebo answers before it removes the car, and refuses a second car of the
# same name: time of the simulation to leave between the two.
REMOVAL = 0.05  # s
TIMEOUT = 5.0  # s of the system clock, for the new car to show up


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

        # In their own group: their messages arrive while on_reset waits.
        self.group = group = ReentrantCallbackGroup()
        self.remove = self.create_client(
            DeleteEntity, f'/world/{world}/remove', callback_group=group)
        self.create = self.create_client(
            SpawnEntity, f'/world/{world}/create', callback_group=group)
        self.create_subscription(
            String, 'robot_description', self.on_model,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)

        self.throttle = self.create_publisher(Float32, 'cmd/throttle', 1)
        self.steering = self.create_publisher(Float32, 'cmd/steering_angle', 1)
        self.event = self.create_publisher(Empty, 'sim/car_reset', 1)
        # One request at a time: the next one waits for the end of this one.
        self.create_service(Trigger, 'sim/reset', self.on_reset,
                            callback_group=MutuallyExclusiveCallbackGroup())

    def on_model(self, message):
        """Keep the model of the car, to create it again."""
        self.model = message.data

    def wait_for(self, message_type, topic, enough, timeout=inf):
        """
        Listen to a topic until enough(message) is true; return whether it was.

        Only meanwhile: these topics come all the time (/clock at each step of
        the physics), and would keep this node busy for nothing between resets.
        """
        over = Event()

        def on_message(message):
            if enough(message):
                over.set()

        subscription = self.create_subscription(
            message_type, topic, on_message, qos_profile_sensor_data, callback_group=self.group)
        end = monotonic() + timeout
        while rclpy.ok() and monotonic() < end and not over.wait(0.1):
            pass
        self.destroy_subscription(subscription)
        return over.is_set()

    def wait(self, seconds):
        """Wait for this much time of the simulation, also if it is slow or paused."""
        times = []  # s, of the first message

        def enough(message):
            now = message.clock.sec + message.clock.nanosec * 1e-9
            if not times:
                times.append(now)
            return now - times[0] >= seconds

        self.wait_for(Clock, '/clock', enough)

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
        self.wait(REMOVAL)

        # Between the two cars: whoever follows the car forgets the old one.
        self.event.publish(Empty())

        new = SpawnEntity.Request()
        new.entity_factory.name = 'car'
        new.entity_factory.sdf = self.model
        pose = new.entity_factory.pose
        pose.position.x, pose.position.y, pose.position.z = self.x, self.y, HEIGHT
        pose.orientation.z, pose.orientation.w = sin(self.yaw / 2), cos(self.yaw / 2)
        self.create.call(new)

        # Its position is published again: there is a car in the world.
        response.success = self.wait_for(
            Odometry, 'sim/car_state', lambda message: True, TIMEOUT)
        response.message = 'car at the start' if response.success else 'the car did not come back'
        self.get_logger().info(f'Reset: {response.message}')
        return response


def main():
    rclpy.init()
    # Two threads: while on_reset waits in one, the other receives what it waits for.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(Reset())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
