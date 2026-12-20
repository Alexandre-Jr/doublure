"""The track between its two walls: what is on it, and which way the race goes there."""

from math import cos, sin

import numpy


def in_polygon(point, corners):
    """Tell whether a point is inside: count the edges that a ray to +x crosses."""
    x, y = point
    x0, y0 = corners.T
    x1, y1 = numpy.roll(corners, -1, axis=0).T
    crossed = (y0 > y) != (y1 > y)
    at = x0[crossed] + (y - y0[crossed]) * (x1 - x0)[crossed] / (y1 - y0)[crossed]
    return numpy.count_nonzero(x < at) % 2 == 1


def area(corners):
    """Return the area of a polygon: positive if its corners go counter-clockwise."""
    x0, y0 = corners.T
    x1, y1 = numpy.roll(corners, -1, axis=0).T
    return numpy.sum(x0 * y1 - x1 * y0) / 2


class Circuit:
    """
    The space between two closed walls, one around the other.

    walls: both, as lists of points [x, y]. The race goes along them, the way
    the car faces at the start: x, y and yaw, in radians.
    """

    def __init__(self, walls, start):
        self.walls = [numpy.array(wall, float) for wall in walls]
        # Both the same way round, so that their edges point the same way along the track.
        self.walls = [wall if area(wall) > 0 else wall[::-1] for wall in self.walls]
        self.starts = numpy.concatenate(self.walls)
        self.edges = numpy.concatenate(
            [numpy.roll(wall, -1, axis=0) - wall for wall in self.walls])
        x, y, yaw = start
        if numpy.dot(self.direction((x, y)), (cos(yaw), sin(yaw))) < 0:
            self.edges, self.starts = -self.edges, self.starts + self.edges

    def inside(self, point):
        """Tell whether a point is on the track: inside one wall, outside the other."""
        return in_polygon(point, self.walls[0]) != in_polygon(point, self.walls[1])

    def direction(self, point):
        """Return the way of the race at a point, a unit vector: along the nearest wall."""
        lengths = numpy.hypot(*self.edges.T)
        to_point = point - self.starts
        # The nearest point of each edge, from 0 at its start to 1 at its end
        part = numpy.clip(numpy.sum(to_point * self.edges, axis=1) / lengths ** 2, 0, 1)
        distances = numpy.hypot(*(to_point - part[:, None] * self.edges).T)
        nearest = numpy.argmin(distances)
        return self.edges[nearest] / lengths[nearest]
