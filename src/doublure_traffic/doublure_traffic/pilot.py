"""
The pilot of an opponent: follows the middle of the track, smoothly, without sensors.

No physics: the pilot computes where the car goes, and the traffic node puts it
there. So the movement is made to look like a car: it speeds up and brakes
little by little, slows down before a turn, and steers no more than a car can.
"""

from math import atan2, cos, pi, sin, sqrt, tan

ACCELERATION = 1.0  # m/s2, speeding up
BRAKING = 2.5       # m/s2, at most
CURVATURE = tan(0.314) / 0.257  # 1/m, sharpest turn: steering 18 deg, wheelbase of the generic car
STEERING_RATE = 3.0  # 1/m per s: the wheels take a moment to turn
WALL_ROOM = 0.15    # m, kept between the middle of a car and a wall: the line narrows
LENGTH = 0.48       # m, of a car, the largest of the rules
CLEAR = 0.15        # m, left free behind the car ahead
# Across the track, between the middles of two cars side by side: 0.19 m wide,
# and more when one is turning. Nearer, they are in the same lane: the one behind brakes.
SIDE_BY_SIDE = 0.30  # m
LOOK = 2.0          # m, how far ahead the pilot looks for a car
MERGE = 3.0         # m driven to go from its place on the grid to its own line


class Line:
    """
    The line of one pilot: a place across the track, waving slowly along it.

    base: m, left positive, from the middle of the track. The line goes
    amplitude to each side of it, once every period metres along the track.
    """

    def __init__(self, base, amplitude=0.0, period=1.0, phase=0.0):
        self.base, self.amplitude, self.period, self.phase = base, amplitude, period, phase

    def offset(self, path, s):
        """Return where the line is across the track at s, narrowed where the track is."""
        wanted = self.base + self.amplitude * sin(2 * pi * s / self.period + self.phase)
        room = max(0.0, path.room(s) - WALL_ROOM)
        return max(-room, min(wanted, room))


class Pilot:
    """One opponent: where it is, how fast it goes, which line it keeps."""

    def __init__(self, pose, line, top_speed, lateral=1.2):
        """
        Start stopped at pose: x, y, yaw of its rear axle.

        line: a Line. lateral: m/s2 it dares in a turn, where its speed is
        sqrt(lateral x radius).
        """
        self.x, self.y, self.yaw = pose
        self.line = line
        self.top_speed = top_speed
        self.lateral = lateral
        self.speed = 0.0
        self.curvature = 0.0  # 1/m, how much it is turning now
        self.driven = 0.0  # m, since the start
        self.grid_offset = None  # m across the track, of its place on the grid

    def pose(self):
        """Return x, y, yaw of its rear axle."""
        return self.x, self.y, self.yaw

    def step(self, path, step, others, go):
        """
        Drive for step seconds.

        others: (s, side offset) of every other car on the track. go: False
        before the start, and the car stays where it is.
        """
        s, offset = path.locate(self.x, self.y)
        if self.grid_offset is None:
            self.grid_offset = offset
        look = 0.35 + 0.4 * self.speed
        share = min(1.0, self.driven / MERGE)  # leaves the grid little by little
        own = self.line.offset(path, s + look)
        wanted = keep_apart(path, s, self.grid_offset + share * (own - self.grid_offset), others)
        room = max(0.0, path.room(s + look) - WALL_ROOM)
        wanted = max(-room, min(wanted, room))  # no room to keep apart: it brakes instead
        target = lane_point(path, s + look, wanted)
        self.curvature = follow(self.curvature, aim(self.pose(), target), step)

        wanted = self.top_speed if go else 0.0
        wanted = min(wanted, sqrt(self.lateral / max(path.sharpest(s, 0.5 + self.speed), 1e-6)))
        wanted = min(wanted, sqrt(2 * BRAKING * free_ahead(path, s, offset, others)))
        change = wanted - self.speed
        self.speed += max(-BRAKING * step, min(change, ACCELERATION * step))

        self.driven += self.speed * step
        self.yaw += self.speed * self.curvature * step
        self.x += self.speed * cos(self.yaw) * step
        self.y += self.speed * sin(self.yaw) * step


def lane_point(path, s, lane):
    """Return the point of a lane at s: the middle of the track, moved sideways."""
    x, y = path.point(s)
    heading = path.heading(s)
    return x - lane * sin(heading), y + lane * cos(heading)


def aim(pose, target):
    """Return the curvature of the arc from the car to a point ahead (pure pursuit)."""
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    angle = atan2(dy, dx) - yaw
    distance_squared = max(dx * dx + dy * dy, 1e-6)
    return 2 * sin(angle) * sqrt(distance_squared) / distance_squared


def follow(curvature, wanted, step):
    """Turn the wheels towards a curvature, no faster nor further than a car can."""
    wanted = max(-CURVATURE, min(wanted, CURVATURE))
    change = STEERING_RATE * step
    return curvature + max(-change, min(wanted - curvature, change))


def keep_apart(path, s, offset, others):
    """Move a wanted place across the track away from the cars alongside, if it is too near."""
    for other_s, other_offset in others:
        along = path.gap(s, other_s)
        along = along - path.length if along > path.length / 2 else along  # behind: negative
        if abs(along) < LENGTH + CLEAR and abs(offset - other_offset) < SIDE_BY_SIDE:
            side = 1 if offset >= other_offset else -1
            offset = other_offset + side * SIDE_BY_SIDE
    return offset


def free_ahead(path, s, offset, others):
    """Return how far the car can go before the car ahead in its lane, in metres."""
    free = LOOK
    for other_s, other_offset in others:
        ahead = path.gap(s, other_s)
        if 0 < ahead < LOOK and abs(other_offset - offset) < SIDE_BY_SIDE:
            free = min(free, ahead - LENGTH - CLEAR)
    return max(0.0, free)
