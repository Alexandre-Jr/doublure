"""The middle of the track and the pilot, without ROS."""

from math import cos, hypot, pi, sin

from doublure_traffic.path import middle, Path
from doublure_traffic.pilot import (aim, CURVATURE, follow, free_ahead, keep_apart, LENGTH, Line,
                                    Pilot, SIDE_BY_SIDE)
import numpy
import pytest


def ring(radius, count=200):
    """Return a circle of points, counter-clockwise."""
    return [[radius * cos(2 * pi * k / count), radius * sin(2 * pi * k / count)]
            for k in range(count)]


WALLS = [ring(1.0), ring(2.0)]  # a round track, 1 m wide, its middle at 1.5 m
START = (1.5, 0.0, pi / 2)  # going counter-clockwise


def test_middle():
    line = middle(WALLS)
    assert numpy.hypot(*line.T) == pytest.approx(numpy.full(len(line), 1.5), abs=0.01)


def test_path_way_and_room():
    path = Path(middle(WALLS), START, WALLS)
    assert path.length == pytest.approx(2 * pi * 1.5, rel=0.01)
    s, side = path.locate(1.5, 0.0)
    assert path.heading(s) == pytest.approx(pi / 2, abs=0.05)  # the way of the start
    assert path.locate(1.2, 0.0)[1] == pytest.approx(0.3, abs=0.02)  # inside = left
    assert path.room(s) == pytest.approx(0.5, abs=0.02)
    assert path.sharpest(s, 1.0) == pytest.approx(1 / 1.5, rel=0.1)
    clockwise = Path(middle(WALLS), (1.5, 0.0, -pi / 2), WALLS)
    assert clockwise.heading(clockwise.locate(1.5, 0.0)[0]) == pytest.approx(-pi / 2, abs=0.05)


def test_steering():
    assert aim((0, 0, 0), (1, 0)) == pytest.approx(0)  # straight ahead
    assert aim((0, 0, 0), (1, 1)) == pytest.approx(1.0)  # a quarter of a circle of 1 m
    assert follow(0.0, 5.0, 0.1) == pytest.approx(0.3)  # the wheels take time
    assert follow(CURVATURE, 5.0, 1.0) == pytest.approx(CURVATURE)  # and stop at their limit


def test_free_ahead():
    path = Path(middle(WALLS), START, WALLS)
    assert free_ahead(path, 0.0, 0.0, []) == pytest.approx(2.0)
    assert free_ahead(path, 0.0, 0.0, [(1.0, 0.05)]) == pytest.approx(1.0 - LENGTH - 0.15)
    assert free_ahead(path, 0.0, 0.0, [(1.0, 0.3)]) == pytest.approx(2.0)  # other lane
    assert free_ahead(path, 1.0, 0.0, [(0.5, 0.0)]) == pytest.approx(2.0)  # behind


def test_keep_apart():
    path = Path(middle(WALLS), START, WALLS)
    assert keep_apart(path, 1.0, 0.1, [(1.1, 0.0)]) == pytest.approx(SIDE_BY_SIDE)  # alongside
    assert keep_apart(path, 1.0, -0.1, [(0.9, 0.0)]) == pytest.approx(-SIDE_BY_SIDE)
    assert keep_apart(path, 1.0, 0.1, [(3.0, 0.0)]) == pytest.approx(0.1)  # far ahead
    assert keep_apart(path, 1.0, 0.4, [(1.0, 0.0)]) == pytest.approx(0.4)  # already apart


def test_line():
    path = Path(middle(WALLS), START, WALLS)  # 0.5 m from the middle to each wall
    line = Line(0.1, 0.05, 4.0)
    offsets = [line.offset(path, s) for s in numpy.arange(0, 8, 0.1)]
    assert min(offsets) == pytest.approx(0.05, abs=0.005)  # it waves around its base
    assert max(offsets) == pytest.approx(0.15, abs=0.005)
    assert Line(0.6).offset(path, 0.0) == pytest.approx(0.5 - 0.15, abs=0.02)  # not into a wall


def test_pilot_waits_then_drives_smoothly():
    path = Path(middle(WALLS), START, WALLS)
    pilot = Pilot(START, Line(0.1, 0.1, 3.0), 1.0)
    for _ in range(30):
        pilot.step(path, 1 / 30, [], False)
    assert pilot.pose() == pytest.approx(START)  # before the start
    speeds, places = [], []
    for _ in range(300):  # 10 s
        pilot.step(path, 1 / 30, [], True)
        speeds.append(pilot.speed)
        places.append(hypot(pilot.x, pilot.y))
    assert speeds[14] < 0.6  # it speeds up little by little
    assert max(numpy.diff(speeds)) <= 1.0 / 30 + 1e-9
    assert max(speeds) < 1.0 + 1e-9
    assert 1.0 + 0.1 < min(places) and max(places) < 2.0 - 0.1  # it stays between the walls


def test_pilot_stops_behind_a_car():
    path = Path(middle(WALLS), START, WALLS)
    pilot = Pilot(START, Line(0.1), 1.0)
    s, side = path.locate(1.5, 0.0)
    blocker = [((s + 1.2) % path.length, side + 0.1)]
    for _ in range(300):
        pilot.step(path, 1 / 30, blocker, True)
    ahead = path.gap(path.locate(pilot.x, pilot.y)[0], blocker[0][0])
    assert pilot.speed == pytest.approx(0, abs=0.01)
    assert LENGTH < ahead < LENGTH + 0.3
