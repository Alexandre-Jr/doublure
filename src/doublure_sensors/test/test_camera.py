"""The colours of the camera, without ROS."""

from doublure_sensors.camera import measure, noise, saturation, white_balance
import numpy
import pytest

SPEC = {'white_balance': [1.1, 1.0, 0.5], 'saturation': 0.5}


def test_white_balance():
    pixel = numpy.array([[[100.0, 100.0, 100.0]]])
    assert white_balance(pixel, SPEC)[0, 0] == pytest.approx([110, 100, 50])


def test_saturation():
    red = numpy.array([[[200.0, 50.0, 50.0]]])  # grey 100
    assert saturation(red, SPEC)[0, 0] == pytest.approx([150, 75, 75])
    grey = numpy.array([[[80.0, 80.0, 80.0]]])
    assert saturation(grey, SPEC)[0, 0] == pytest.approx([80, 80, 80])  # stays grey


def test_noise():
    random = numpy.random.default_rng(0)
    grey = numpy.full((120, 160, 3), 100.0, numpy.float32)
    seen = noise(grey, {'noise': 0.01}, random)
    assert numpy.mean(seen) == pytest.approx(100.0, abs=0.05)
    assert numpy.std(seen) == pytest.approx(2.55, rel=0.05)


def test_measure():
    white = numpy.full((2, 3, 3), 250, numpy.uint8)
    spec = {'white_balance': [1.1, 1.0, 1.0], 'saturation': 1.0, 'noise': 0.0}
    seen = measure(white, spec, numpy.random.default_rng(0))
    assert seen.dtype == numpy.uint8 and seen.shape == (2, 3, 3)
    assert seen[0, 0].tolist() == [255, 250, 250]  # no overflow past 255
