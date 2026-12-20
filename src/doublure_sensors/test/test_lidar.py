"""The errors of the LiDAR, without ROS."""

from doublure_sensors.lidar import hide_too_near, lose_rays, measure, noise, scale_error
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
