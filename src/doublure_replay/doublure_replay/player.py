"""Controls `ros2 bag play` through its services."""

from builtin_interfaces.msg import Time
from rclpy.qos import qos_profile_sensor_data
from rosbag2_interfaces.srv import Pause, Resume, Seek, SetRate
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message

# A jump has arrived when /clock is this close to its target.
NEAR = 1.0  # s


class Player:
    """The player of the recording: where it is, and the orders it takes."""

    def __init__(self, node, recording):
        self.recording = recording
        self.time = recording.start  # s
        self.target = None  # s, of a jump in progress
        self.paused = False
        self.rate = 1.0
        node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.pause_client = node.create_client(Pause, '/rosbag2_player/pause')
        self.resume_client = node.create_client(Resume, '/rosbag2_player/resume')
        self.seek_client = node.create_client(Seek, '/rosbag2_player/seek')
        # To show RViz the sensors after a jump in pause.
        self.publishers = {
            topic: node.create_publisher(get_message(recording.types[topic]), topic, 1)
            for topic, places in recording.places.items() if places}
        self.rate_client = node.create_client(SetRate, '/rosbag2_player/set_rate')

    def on_clock(self, message):
        """Follow the time of the recording."""
        time = message.clock.sec + message.clock.nanosec * 1e-9
        # During a jump, the last messages from the old instant still arrive: skip them.
        if self.target is None or abs(time - self.target) < NEAR:
            self.target = None
            self.time = time

    def ready(self):
        """Return whether the player has started: before, an order would be lost."""
        return self.pause_client.service_is_ready() and self.seek_client.service_is_ready()

    def pause(self):
        """Stop at this instant."""
        self.paused = True
        self.pause_client.call_async(Pause.Request())

    def resume(self):
        """Play from this instant."""
        self.paused = False
        self.resume_client.call_async(Resume.Request())

    def set_rate(self, rate):
        """Change the speed: 1 = real time, 0.5 = slow motion."""
        self.rate = rate
        self.rate_client.call_async(SetRate.Request(rate=rate))

    def go_to(self, time):
        """Jump to a time of the recording (s), backwards too."""
        self.time = self.target = time  # at once, without waiting for the next /clock
        seconds = int(time)
        stamp = Time(sec=seconds, nanosec=int((time - seconds) * 1e9))
        answer = self.seek_client.call_async(Seek.Request(time=stamp))
        if self.paused:  # the player only changes its clock: it sends nothing
            answer.add_done_callback(lambda _: self.send_sensors(time))

    def send_sensors(self, time):
        """Publish the last message of each sensor at this time, for RViz."""
        for topic, data in self.recording.sensors_at(time).items():
            self.publishers[topic].publish(data)
