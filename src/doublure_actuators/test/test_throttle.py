"""The limits and the errors of the ESC and the motor, without ROS."""

from doublure_actuators.throttle import deadband, drive_force, Punch, weak_reverse
import pytest

DRIVE = {'deadband': 0.1, 'reverse_share': 0.5}


def test_deadband():
    assert deadband(0.05, DRIVE) == 0.0
    assert deadband(0.1, DRIVE) == 0.0
    assert deadband(0.11, DRIVE) == pytest.approx(0.01 / 0.9)  # starts from 0, no jump
    assert deadband(1.0, DRIVE) == pytest.approx(1.0)  # still full power
    assert deadband(-0.55, DRIVE) == pytest.approx(-0.5)


def test_weak_reverse():
    assert weak_reverse(-0.8, DRIVE) == pytest.approx(-0.4)
    assert weak_reverse(0.8, DRIVE) == pytest.approx(0.8)


def test_punch():
    motor = Punch(0.1)
    assert motor.follow(1.0, 0.05) == pytest.approx(0.5)  # builds up
    assert motor.follow(1.0, 0.05) == pytest.approx(0.75)
    assert motor.follow(0.2, 0.05) == pytest.approx(0.2)  # easing off: at once
    assert motor.follow(-1.0, 0.05) == pytest.approx(-1.0)  # braking: at once
    assert Punch(0.0).follow(1.0, 0.001) == 1.0  # ideal


def test_drive_force():
    # max_force 10 N, top_speed 5 m/s, car at 2 m/s
    assert drive_force(0.6, 2.0, 10, 5, False, 1.0, False) == pytest.approx(2.0)
    assert drive_force(0.2, 2.0, 10, 5, False, 1.0, False) == 0  # never pushes back
    assert drive_force(0.0, 2.0, 10, 5, False, 0.5, True) == pytest.approx(-2.0)  # neutral brake
    assert drive_force(-0.5, 0.0, 10, 5, False, 1.0, False) == 0  # reverse not ready yet
    assert drive_force(-0.5, 0.0, 10, 5, True, 1.0, False) == pytest.approx(-5.0)
