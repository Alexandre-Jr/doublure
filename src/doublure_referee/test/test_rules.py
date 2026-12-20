"""The rules of the referee, without ROS."""

from math import pi

from doublure_referee.circuit import Circuit
from doublure_referee.incidents import Collisions, Lasting, scrapes, side, Stopped, WrongWay

# A square ring, 1 m wide; one wall is given clockwise, the other counter-clockwise.
OUTER = [[0, 0], [0, 6], [6, 6], [6, 0]]
INNER = [[1, 1], [5, 1], [5, 5], [1, 5]]


def test_inside():
    circuit = Circuit([INNER, OUTER], (3, 0.5, 0))
    assert circuit.inside((3, 0.5))
    assert not circuit.inside((3, 3))  # in the island
    assert not circuit.inside((3, -1))  # outside


def test_direction_follows_the_start():
    for yaw, way in ((0, 1), (pi, -1)):
        circuit = Circuit([INNER, OUTER], (3, 0.5, yaw))
        assert circuit.direction((3, 0.4)) @ (way, 0) == 1  # along the bottom
        assert circuit.direction((5.6, 3)) @ (0, way) == 1  # along the right side


def test_wrong_way():
    rule = WrongWay()
    assert not any(rule.update((-0.1, 0), (1, 0)) for _ in range(19))  # 1.9 m
    assert not rule.update((0.5, 0), (1, 0))  # forwards again
    assert sum(rule.update((-0.1, 0), (1, 0)) for _ in range(30)) == 1  # told once


def test_a_reset_is_not_the_wrong_way():
    assert not WrongWay().update((-8, 0), (1, 0))


def test_stopped():
    rule = Stopped()
    assert not rule.update((0, 0), 0)
    assert not rule.update((0, 0), 50)  # waiting for the start
    assert not rule.update((1, 0), 51)
    assert not rule.update((1.01, 0), 60)
    assert rule.update((1, 0.01), 70.1)
    assert not rule.update((1, 0), 80)  # told once
    assert not rule.update((2, 0), 81)


def test_lasting():
    rule = Lasting(1.0)
    assert not rule.update(True, 0.0)
    assert not rule.update(False, 0.9)
    assert not rule.update(True, 1.0)
    assert rule.update(True, 2.0)


def test_collisions():
    rule = Collisions()
    assert rule.touch('wall', 0.0)
    assert not rule.touch('wall', 0.3)  # a bounce
    assert rule.touch('obstacle', 0.3)
    assert rule.over(0.7) == {}
    assert rule.over(0.9) == {'wall': 0.3, 'obstacle': 0.0}
    assert rule.touch('wall', 1.0)


def test_scrapes():
    assert scrapes((0, 1), (2, 0.5))  # almost along the wall
    assert not scrapes((0, 1), (1, 1))  # at 45 degrees
    assert not scrapes((1, 0), (0.2, 0))  # straight into it, even if slow
    assert not scrapes((1, 0), (0, 0))


def test_side():
    assert side((1, 0.2), (0.2, 0.1)) == 'front'
    assert side((-1, 0.2), (-0.2, 0.1)) == 'rear'
    assert side((0.1, 1), (0.2, 0.1)) == 'left'
    assert side((0.1, -1), (0.2, -0.1)) == 'right'
