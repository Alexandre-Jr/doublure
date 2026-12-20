"""The battery and its link with the motor, without ROS."""

from doublure_actuators.battery import (at_voltage, Battery, charge_at, drawn_current,
                                        rest_voltage, sag)
import pytest

CURVE = [[0.0, 7.0], [0.5, 7.5], [1.0, 8.5]]
BATTERY = {'curve': CURVE, 'capacity': 2.0, 'resistance': 0.1, 'electronics': 0.5}
DRIVE = {'voltage': 8.0, 'max_force': 10.0, 'stall_current': 20.0}


def test_at_voltage():
    assert at_voltage(0.5, 8.0, DRIVE) == pytest.approx(0.5)  # the voltage of the car file
    assert at_voltage(0.5, 7.2, DRIVE) == pytest.approx(0.45)  # emptier: 10 % less


def test_rest_voltage():
    assert rest_voltage(0.25, CURVE) == pytest.approx(7.25)
    assert rest_voltage(0.75, CURVE) == pytest.approx(8.0)
    assert rest_voltage(-0.1, CURVE) == 7.0
    assert rest_voltage(1.2, CURVE) == 8.5


def test_charge_at():
    for charge in (0.0, 0.25, 0.5, 0.9, 1.0):
        assert charge_at(rest_voltage(charge, CURVE), CURVE) == pytest.approx(charge)
    assert charge_at(9.0, CURVE) == 1.0


def test_drawn_current():
    assert drawn_current(10.0, 1.0, DRIVE, BATTERY) == pytest.approx(20.5)  # stalled, full
    assert drawn_current(5.0, 0.5, DRIVE, BATTERY) == pytest.approx(5.5)  # half the time on
    assert drawn_current(-3.0, 0.5, DRIVE, BATTERY) == pytest.approx(0.5)  # braking
    assert drawn_current(-3.0, 0.0, DRIVE, BATTERY) == pytest.approx(0.5)  # neutral


def test_sag():
    assert sag(8.0, 20.0, BATTERY) == pytest.approx(6.0)


def test_discharge():
    cells = Battery(8.0, BATTERY)
    assert cells.charge == pytest.approx(0.75)
    assert cells.drain(0.0, 1.0) == pytest.approx(8.0)
    assert cells.drain(10.0, 360.0) == pytest.approx(7.25 - 1.0)  # 1 Ah of 2, under 10 A
    assert cells.charge == pytest.approx(0.25)
