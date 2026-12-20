"""The errors of the LiDAR, without ROS."""

from doublure_sensors.lidar import (hide_too_near, lose_rays, measure, noise, part_of_ray,
                                    scale_error)
import numpy
import pytest

SPEC = {'scale_error': 0.01, 'noise_base': 0.001, 'noise_per_metre': 0.002,
        'lost_rays': 0.17, 'range_min': 0.2}
RAYS = 100000


def random():
    return numpy.random.default_rng(7)


def test_scale_error():
    assert scale_error(numpy.array([1.0, 5.0]), SPEC) == pytest.approx([1.01, 5.05])


@pytest.mark.parametrize('distance, deviation', [(0.5, 0.002), (4.0, 0.009)])
def test_noise_grows_with_the_distance(distance, deviation):
    read = noise(numpy.full(RAYS, distance), SPEC, random())
    assert read.mean() == pytest.approx(distance, abs=1e-4)
    assert read.std() == pytest.approx(deviation, rel=0.02)


def test_lost_rays():
    read = lose_rays(numpy.ones(RAYS), SPEC, random())
    assert numpy.isinf(read).mean() == pytest.approx(0.17, abs=0.01)
    assert (lose_rays(numpy.ones(RAYS), {'lost_rays': 0}, random()) == 1).all()


def test_too_near():
    assert list(hide_too_near(numpy.array([0.1, 0.2, 3.0]), SPEC)) == [numpy.inf, 0.2, 3.0]


def test_a_ray_that_sees_nothing_stays_empty():
    assert numpy.isinf(measure(numpy.full(RAYS, numpy.inf), SPEC, random())).all()


def test_the_same_seed_gives_the_same_errors():
    ranges = numpy.linspace(0.1, 12, RAYS)
    assert (measure(ranges, SPEC, random()) == measure(ranges, SPEC, random())).all()
    assert ranges[0] == 0.1  # the perfect distances are not changed


def test_part_of_ray():
    # Turn from -90 deg, clockwise, in 10 parts of 36 deg
    angles = numpy.radians([-90, -100, -150, 0, 90, 180, -91 + 360])
    assert list(part_of_ray(angles, numpy.radians(-90), 10)) == [0, 0, 1, 7, 5, 2, 0]
    parts = part_of_ray(numpy.linspace(-numpy.pi, numpy.pi, 3600, endpoint=False), 0.3, 10)
    assert list(numpy.bincount(parts)) == [360] * 10  # all the same size


def test_part_of_ray_counter_clockwise():
    angles = numpy.radians([-90, -80, -100, 0])
    assert list(part_of_ray(angles, numpy.radians(-90), 10, clockwise=False)) == [0, 0, 9, 2]
