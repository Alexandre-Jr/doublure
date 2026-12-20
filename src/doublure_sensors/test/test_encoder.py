"""The errors of the encoder, without ROS."""

from math import pi

from doublure_sensors.encoder import noise, Pulses
import numpy
import pytest


def test_noise():
    random = numpy.random.default_rng(0)
    readings = [noise(100.0, {'noise': 0.02}, random) for _ in range(10000)]
    assert numpy.mean(readings) == pytest.approx(100.0, abs=0.1)
    assert numpy.std(readings) == pytest.approx(2.0, rel=0.05)  # a share of the speed
    assert noise(0.0, {'noise': 0.02}, random) == 0.0  # stopped: no noise


def test_pulses():
    gear = Pulses(4)  # a hole every pi / 2
    assert not gear.turn(pi, 0.4)  # 0.4 pi: not there yet
    assert gear.turn(pi, 0.2)  # 0.6 pi: a pulse
    assert not gear.turn(pi, 0.3)  # 0.1 pi + 0.3 pi
    assert gear.turn(pi, 0.1)
    assert gear.turn(100 * pi, 0.1)  # several holes in one step: one pulse
    assert not gear.turn(0.0, 10.0)  # stopped: never
