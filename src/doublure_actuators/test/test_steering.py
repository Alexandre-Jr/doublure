"""The errors of the steering, without ROS."""

from doublure_actuators.steering import Backlash, gain, offset, stop
import pytest

STEERING = {'gain': 0.9, 'offset': 0.01, 'max_left': 0.3, 'max_right': 0.2}


def test_gain():
    assert gain(0.2, STEERING) == pytest.approx(0.18)


def test_offset():
    assert offset(0.0, STEERING) == pytest.approx(0.01)  # straight ahead asked


def test_stop():
    assert [stop(angle, STEERING) for angle in (0.5, -0.5, 0.1)] == [0.3, -0.2, 0.1]


def test_backlash():
    wheels = Backlash(0.02)
    assert wheels.follow(0.2) == pytest.approx(0.19)  # half the play behind the servo
    assert wheels.follow(0.195) == pytest.approx(0.19)  # within the play: nothing moves
    assert wheels.follow(0.18) == pytest.approx(0.19)
    assert wheels.follow(0.1) == pytest.approx(0.11)  # back the other way
