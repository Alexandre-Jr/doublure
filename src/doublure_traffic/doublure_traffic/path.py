"""The middle of the track, as a closed line the opponents follow."""

from math import atan2

import numpy

STEP = 0.05  # m, between two points of the line
SMOOTH = 0.3  # m, the line is averaged over this length: no kinks at the corners of the walls


def resample(points, step):
    """Return a closed line with its points every step metres, the same way round."""
    closed = numpy.vstack([points, points[:1]])
    lengths = numpy.hypot(*numpy.diff(closed, axis=0).T)
    along = numpy.concatenate([[0], numpy.cumsum(lengths)])
    count = max(3, int(along[-1] / step))
    at = numpy.linspace(0, along[-1], count, endpoint=False)
    return numpy.column_stack([numpy.interp(at, along, closed[:, 0]),
                               numpy.interp(at, along, closed[:, 1])])


def nearest_on(points, polygon):
    """Return, for each point, the nearest point of the edges of a closed polygon."""
    starts = polygon
    edges = numpy.roll(polygon, -1, axis=0) - polygon
    lengths = numpy.maximum(numpy.sum(edges ** 2, axis=1), 1e-12)
    to = points[:, None, :] - starts[None, :, :]
    part = numpy.clip(numpy.sum(to * edges[None], axis=2) / lengths[None], 0, 1)
    near = starts[None] + part[:, :, None] * edges[None]
    distances = numpy.hypot(*(points[:, None, :] - near).transpose(2, 0, 1))
    return near[numpy.arange(len(points)), numpy.argmin(distances, axis=1)]


def middle(walls):
    """
    Return the middle of the track between its two walls, as a closed line.

    walls: the painted faces of the red wall and of the green one, each a closed
    list of points [x, y] (the _walls.json of the world). Each point of one face
    meets the nearest point of the other; halfway between them is the middle.
    """
    red, green = (resample(numpy.array(wall, float), STEP) for wall in walls)
    line = (red + nearest_on(red, green)) / 2
    window = max(1, int(SMOOTH / STEP))
    kernel = numpy.ones(window) / window
    padded = numpy.vstack([line[-window:], line, line[:window]])
    smooth = numpy.column_stack([numpy.convolve(padded[:, i], kernel, 'same')
                                 for i in (0, 1)])[window:-window]
    return resample(smooth, STEP)


class Path:
    """A closed line, measured along: s in metres from its first point."""

    def __init__(self, points, start, walls=None):
        """
        Follow points the way of the race.

        start: x, y, yaw of the front of the grid, which gives that way.
        walls: as for middle; gives the room on each side, see room.
        """
        self.points = numpy.asarray(points, float)
        x, y, yaw = start
        first = self.locate(x, y)[0]
        ahead = self.point(first + 0.5) - self.point(first)
        if ahead[0] * numpy.cos(yaw) + ahead[1] * numpy.sin(yaw) < 0:
            self.points = self.points[::-1].copy()  # it went the wrong way round
        self.rooms = numpy.full(len(self._points), numpy.inf)
        for wall in walls or []:
            near = nearest_on(self._points, numpy.array(wall, float))
            self.rooms = numpy.minimum(self.rooms, numpy.hypot(*(self._points - near).T))
        self.curvatures = numpy.array([self.curvature(s) for s in self.along[:-1]])

    @property
    def points(self):
        """Return the points of the line."""
        return self._points

    @points.setter
    def points(self, points):
        self._points = points
        closed = numpy.vstack([points, points[:1]])
        steps = numpy.hypot(*numpy.diff(closed, axis=0).T)
        self.along = numpy.concatenate([[0], numpy.cumsum(steps)])
        self.length = self.along[-1]

    def point(self, s):
        """Return the point of the line at s (any s: the line is closed)."""
        s = s % self.length
        closed = numpy.vstack([self._points, self._points[:1]])
        return numpy.array([numpy.interp(s, self.along, closed[:, 0]),
                            numpy.interp(s, self.along, closed[:, 1])])

    def heading(self, s):
        """Return the way of the line at s, in radians."""
        dx, dy = self.point(s + STEP) - self.point(s - STEP)
        return atan2(dy, dx)

    def curvature(self, s):
        """Return how much the line turns at s, 1 / radius, in 1/m (no sign)."""
        turn = (self.heading(s + 2 * STEP) - self.heading(s - 2 * STEP) + numpy.pi) % (
            2 * numpy.pi) - numpy.pi
        return abs(turn) / (4 * STEP)

    def room(self, s):
        """Return the distance from the line to the nearest wall, at s."""
        return self.rooms[self.index(s)]

    def sharpest(self, s, ahead):
        """Return the largest curvature of the line between s and ahead metres further."""
        count = max(1, int(ahead / STEP))
        indices = (self.index(s) + numpy.arange(count)) % len(self.curvatures)
        return float(self.curvatures[indices].max())

    def index(self, s):
        """Return the number of the point of the line just before s."""
        return int((s % self.length) / self.length * len(self._points)) % len(self._points)

    def locate(self, x, y):
        """Return where a point is along the line, s, and on which side, left positive."""
        index = int(numpy.argmin(numpy.hypot(*(self._points - (x, y)).T)))
        s = self.along[index]
        heading = self.heading(s)
        dx, dy = x - self._points[index][0], y - self._points[index][1]
        return s, -numpy.sin(heading) * dx + numpy.cos(heading) * dy

    def gap(self, s_from, s_to):
        """Return how far s_to is ahead of s_from along the line, 0 to its length."""
        return (s_to - s_from) % self.length
