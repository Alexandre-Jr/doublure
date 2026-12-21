"""What the window needs from a recording, read once from its file."""

from bisect import bisect_right
from math import atan2, copysign, hypot
import os
import re

from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message
import yaml

THROTTLE, STEERING = '/cmd/throttle', '/cmd/steering_angle'
RESET, LAP, TEXTS = '/sim/car_reset', '/sim/lap_time', '/rosout'
EVENT = '/sim/event'  # of the referee, such as 'collision: wall, front, at 1.2 m/s'
SPEED = '/encoder/angular_speed'  # what the robot read
CAR_STATE = '/sim/car_state'  # what really happened
BATTERY = '/battery'
REAR, REAR_PERFECT = '/ultrasonic/rear', '/sim/ultrasonic_perfect'
DESCRIPTION = '/robot_description'  # named after the car file
TF = '/tf'  # where the front wheels really point
STEERING_FRAMES = ('front_left_steering', 'front_right_steering')
WHEEL_PERIOD = 0.02  # s, between two angles of the wheels kept: /tf comes 1000 times a second
SEED = r'Realistic .*, seed (\d+)'  # what each sensor says when it starts
SESSION = 10.0  # s, the sensors of one run all start within it
# What RViz draws and changes with time.
SENSORS = ('/scan', '/sim/scan_perfect', '/camera/image_raw', '/sim/camera/image_raw',
           '/ultrasonic/rear', '/sim/ultrasonic_perfect', '/tf')
# Nodes whose texts say nothing about the car: the recorder and the bridges.
SILENT = ('rosbag2', 'ros_gz_bridge', 'reset_bridge')


def last_before(messages, now):
    """
    Return the last message at or before this time (s), None if there is none.

    messages is a list of (time, message), in order of time.
    """
    index = bisect_right(messages, now, key=lambda item: item[0])
    return messages[index - 1][1] if index > 0 else None


def true_speed(state):
    """Speed of the car in m/s, from /sim/car_state: negative backwards."""
    linear = state.twist.twist.linear  # in the frame of the car
    return copysign(hypot(linear.x, linear.y), linear.x)


def wheel_angle(transforms):
    """
    Return where the front wheels point in a /tf message, rad, positive = left; or None.

    The mean of the two: like the one virtual front wheel of the command, within
    a few thousandths of a radian (Ackermann).
    """
    angles = [2 * atan2(transform.transform.rotation.z, transform.transform.rotation.w)
              for transform in transforms.transforms
              if transform.child_frame_id in STEERING_FRAMES]
    return sum(angles) / len(angles) if len(angles) == len(STEERING_FRAMES) else None


def car_name(description):
    """Return the name of the car file in a URDF, or None."""
    found = re.search(r'<robot\s+name="([^"]+)"', description)
    return found.group(1) if found else None


class Recording:
    """The commands, speeds, events, battery and texts of a recording, each with its time (s)."""

    def __init__(self, path):
        kept = (THROTTLE, STEERING, RESET, LAP, EVENT, SPEED, CAR_STATE, BATTERY, REAR,
                REAR_PERFECT, DESCRIPTION, TEXTS)
        self.messages = {topic: [] for topic in kept}
        # Of the sensors only where each message is: the images would fill the memory.
        self.places = {topic: [] for topic in SENSORS}  # (s, the same in ns)
        self.wheels = []  # (s, angle of the front wheels)
        self.start = None

        self.reader = reader = SequentialReader()
        # Both empty: the format of the file, and no conversion.
        reader.open(StorageOptions(uri=path, storage_id=''), ConverterOptions('', ''))
        self.types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
        while reader.has_next():
            topic, data, nanoseconds = reader.read_next()
            time = nanoseconds * 1e-9
            self.start = time if self.start is None else self.start
            self.end = time
            if topic in self.places:
                self.places[topic].append((time, nanoseconds))
            if topic == TF and (not self.wheels or time - self.wheels[-1][0] >= WHEEL_PERIOD):
                angle = wheel_angle(deserialize_message(data, get_message(self.types[topic])))
                if angle is not None:
                    self.wheels.append((time, angle))
            if topic in self.messages:
                message = deserialize_message(data, get_message(self.types[topic]))
                if topic != TEXTS or not message.name.startswith(SILENT):
                    self.messages[topic].append((time, message))
        if self.start is None:
            raise ValueError(f'{path} is empty')
        self.car = self.read_car()

    def read_car(self):
        """
        Return the car file of the recording, or None.

        Found by the name of the URDF: None for a recording made before the URDF
        had it, or for a car file that is no longer there.
        """
        if not self.messages[DESCRIPTION]:
            return None
        name = car_name(self.messages[DESCRIPTION][0][1].data)
        if name is None:
            return None
        path = os.path.join(get_package_share_directory('doublure_description'), 'config',
                            f'{name}.yaml')
        if not os.path.isfile(path):
            return None
        with open(path) as file:
            return yaml.safe_load(file)

    def errors(self):
        """
        Return with which errors it was recorded, from the texts of the nodes; or ''.

        Each sensor says it when it starts. The recording may also get such texts
        of an earlier run, kept by /rosout: only those written within SESSION
        of the last one count.
        """
        said = [(text.stamp.sec + text.stamp.nanosec * 1e-9, text.msg)
                for _, text in self.messages[TEXTS]
                if text.msg.startswith('Ideal ') or re.fullmatch(SEED, text.msg)]
        if not said:
            return ''
        last = max(written for written, _ in said)
        said = [message for written, message in said if written > last - SESSION]
        if any(message.startswith('Ideal ') for message in said):
            return 'ideal'
        seeds = {re.fullmatch(SEED, message).group(1) for message in said}
        return f'ideal:=false, seed {seeds.pop()}' if len(seeds) == 1 else (
            'ideal:=false, a seed per sensor')

    def at(self, topic, now):
        """Return the message of a topic that was valid at this time, or None."""
        return last_before(self.messages[topic], now)

    def sensors_at(self, now):
        """Return the last message of each sensor at this time: {topic: its bytes}."""
        state = {}
        for topic, places in self.places.items():
            nanoseconds = last_before(places, now)
            if nanoseconds is not None:
                self.reader.set_filter(StorageFilter(topics=[topic]))
                self.reader.seek(nanoseconds)
                # Two messages can have the same time: the last one counts.
                while self.reader.has_next():
                    _, data, time = self.reader.read_next()
                    if time > nanoseconds:
                        break
                    state[topic] = data
        return state
