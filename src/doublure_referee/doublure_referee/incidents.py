"""What the referee watches for. Only the rules, no ROS: times in s, distances in m."""

from math import hypot, radians, sin

# CoVAPSy rules: beyond these, the car is removed from the track
WRONG_WAY = 2.0  # m
STOPPED = 10.0  # s
# Simulation choices
STILL = 0.05  # m: a car that stays this near the same point is not moving
JUMP = 0.5  # m, between two positions: the car was moved, it did not drive
GRAZING = radians(30)  # between the way of the car and the surface: below, it only scrapes it
APART = 0.5  # s without touching: the next contact is another collision


class WrongWay:
    """Counts how far the car is behind the furthest point it reached."""

    def __init__(self):
        self.back = 0.0
        self.told = False

    def update(self, step, direction):
        """Take a step of the car and the way of the race; tell whether it broke the rule."""
        if hypot(*step) > JUMP:
            return False
        forwards = step[0] * direction[0] + step[1] * direction[1]
        self.back = max(0.0, min(self.back - forwards, WRONG_WAY))
        if self.back == 0.0:
            self.told = False
        if self.back < WRONG_WAY or self.told:
            return False
        self.told = True
        return True


class Lasting:
    """Tells once that something has lasted too long."""

    def __init__(self, limit):
        self.limit = limit
        self.since = None
        self.told = False

    def update(self, happening, time):
        """Return whether the limit was just passed."""
        if not happening:
            self.since, self.told = None, False
            return False
        if self.since is None:
            self.since = time
        if self.told or time - self.since < self.limit:
            return False
        self.told = True
        return True


class Stopped:
    """Tells that the car has not moved for too long; not before it first moves."""

    def __init__(self):
        self.place = None
        self.started = False
        self.still = Lasting(STOPPED)

    def update(self, position, time):
        """Take the position of the car; tell whether it broke the rule."""
        if self.place is None:
            self.place = position
        moved = hypot(position[0] - self.place[0], position[1] - self.place[1]) > STILL
        if moved:
            self.place, self.started = position, True
        return self.still.update(self.started and not moved, time)


class Collisions:
    """Groups the contacts: a car that bounces or scrapes along a wall hits it once."""

    def __init__(self):
        self.touching = {}  # thing: time of its first and last contact

    def touch(self, thing, time):
        """Take a contact; return whether it begins a collision."""
        first, _ = self.touching.get(thing, (None, None))
        self.touching[thing] = (time if first is None else first, time)
        return first is None

    def over(self, time):
        """Return the collisions that just ended: the thing, and how long it lasted."""
        ended = {thing: last - first for thing, (first, last) in self.touching.items()
                 if time - last > APART}
        for thing in ended:
            del self.touching[thing]
        return ended


def scrapes(normal, velocity):
    """
    Tell whether a car that touches a surface goes along it rather than into it.

    normal: across the surface, a unit vector; velocity: of the car, before the contact.
    """
    speed = hypot(*velocity)
    into = abs(velocity[0] * normal[0] + velocity[1] * normal[1])
    return speed > 0 and into < speed * sin(GRAZING)


def side(normal, offset):
    """
    Return which side of the car was hit.

    normal: across the surface it hit; offset: from the middle of the car to
    the contact. Both seen from the car: x forwards, y to the left.
    """
    if abs(normal[0]) > abs(normal[1]):
        return 'front' if offset[0] > 0 else 'rear'
    return 'left' if offset[1] > 0 else 'right'
