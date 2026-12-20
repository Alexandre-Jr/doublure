"""
The drive battery and its link with the motor: no ROS here, the throttle node runs it.

The battery and the motor depend on each other at each physics step: the motor
draws a current from the battery, and the voltage left drives the motor.
"""


def at_voltage(effort, voltage, drive):
    """
    Limit of the motor, not a fault: a brushed motor pushes and turns as much as its voltage.

    The car file gives the motor at drive['voltage']; with a fuller battery the
    same throttle pushes harder and the car goes faster, with an emptier one less.
    """
    return effort * voltage / drive['voltage']


def rest_voltage(charge, curve):
    """
    Voltage with no current drawn, for a charge from 0 (empty) to 1 (full).

    curve: [[charge, voltage], ...] of the car file, the charge growing. Straight
    lines between its points; outside them, its first or its last voltage.
    """
    if charge <= curve[0][0]:
        return curve[0][1]
    for (charge_0, voltage_0), (charge_1, voltage_1) in zip(curve, curve[1:]):
        if charge <= charge_1:
            share = (charge - charge_0) / (charge_1 - charge_0)
            return voltage_0 + (voltage_1 - voltage_0) * share
    return curve[-1][1]


def charge_at(voltage, curve):
    """Charge whose rest voltage is this one: rest_voltage the other way (the curve only rises)."""
    if voltage <= curve[0][1]:
        return curve[0][0]
    for (charge_0, voltage_0), (charge_1, voltage_1) in zip(curve, curve[1:]):
        if voltage <= voltage_1:
            share = (voltage - voltage_0) / (voltage_1 - voltage_0)
            return charge_0 + (charge_1 - charge_0) * share
    return curve[-1][0]


def drawn_current(force, effort, drive, battery):
    """
    Return the current the battery gives, in A.

    The push of a brushed motor follows its current: stall_current at max_force.
    The ESC switches the battery on for |effort| of the time, so the battery gives
    that share of it. Braking (the force against the effort, or neutral) takes
    nothing from it. The electronics take their own current all the time.
    """
    motor = 0.0
    if force * effort > 0:
        motor = drive['stall_current'] * abs(force) / drive['max_force'] * abs(effort)
    return motor + battery['electronics']


def sag(voltage, current, battery):
    """Voltage drop under load: the resistance of the cells, the wires and the ESC."""
    return voltage - battery['resistance'] * current


class Battery:
    """Discharge: the charge goes down with the current drawn, and the voltage with it."""

    def __init__(self, voltage, battery):
        self.battery = battery
        self.charge = charge_at(voltage, battery['curve'])  # 0 empty, 1 full

    def drain(self, current, step):
        """Take current (A) for step seconds; return the voltage at the terminals."""
        used = current * step / 3600 / self.battery['capacity']  # capacity in Ah
        self.charge = max(0.0, self.charge - used)
        return sag(rest_voltage(self.charge, self.battery['curve']), current, self.battery)
