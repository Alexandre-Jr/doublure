"""What the window needs from a recording, read once from its file."""

from bisect import bisect_right

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

THROTTLE, STEERING = '/cmd/throttle', '/cmd/steering_angle'
RESET, LAP, TEXTS = '/sim/car_reset', '/sim/lap_time', '/rosout'
EVENT = '/sim/event'  # of the referee, such as 'collision: wall, front, at 1.2 m/s'
SPEED = '/encoder/angular_speed'
# What RViz draws and changes with time.
SENSORS = ('/scan', '/sim/scan_perfect', '/camera/image_raw', '/ultrasonic/rear', '/tf')
# Nodes whose texts say nothing about the car: the recorder and the bridges.
SILENT = ('rosbag2', 'ros_gz_bridge', 'reset_bridge')


def last_before(messages, now):
    """
    Return the last message at or before this time (s), None if there is none.

    messages is a list of (time, message), in order of time.
    """
    index = bisect_right(messages, now, key=lambda item: item[0])
    return messages[index - 1][1] if index > 0 else None


class Recording:
    """The commands, speed, events and texts of a recording, each with its time (s)."""

    def __init__(self, path):
        kept = THROTTLE, STEERING, RESET, LAP, EVENT, SPEED, TEXTS
        self.messages = {topic: [] for topic in kept}
        # Of the sensors only where each message is: the images would fill the memory.
        self.places = {topic: [] for topic in SENSORS}  # (s, the same in ns)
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
            if topic in self.messages:
                message = deserialize_message(data, get_message(self.types[topic]))
                if topic != TEXTS or not message.name.startswith(SILENT):
                    self.messages[topic].append((time, message))
        if self.start is None:
            raise ValueError(f'{path} is empty')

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
