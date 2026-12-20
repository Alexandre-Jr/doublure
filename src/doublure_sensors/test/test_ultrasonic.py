"""The errors of the ultrasonic sensor, without ROS."""

from doublure_sensors.ultrasonic import lose_echo, noise, whole_cm
import numpy
import pytest

SPEC = {'noise': 0.01, 'lost_echoes': 0.1}


def test_noise():
    random = numpy.random.default_rng(0)
    readings = [noise(0.5, SPEC, random) for _ in range(10000)]
    assert numpy.mean(readings) == pytest.approx(0.5, abs=0.001)
    assert numpy.std(readings) == pytest.approx(0.01, rel=0.05)


def test_lose_echo():
    random = numpy.random.default_rng(0)
    lost = sum(lose_echo(SPEC, random) for _ in range(10000))
    assert lost == pytest.approx(1000, rel=0.1)


def test_whole_cm():
    assert whole_cm(0.4567) == pytest.approx(0.46)
    assert whole_cm(0.454) == pytest.approx(0.45)
