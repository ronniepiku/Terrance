"""Motors, drives and loose parts used in Strider 3 and Centaur 2.

Prices are pounds including UK VAT. Motor prices are openelab euro list prices on 24 December 2026.
Rated torque needs the maker's heat sink. Rotor inertia and gearbox drag are not published: both are estimates.
"""

import math
from dataclasses import dataclass

EUR_TO_GBP_LANDED = 0.837 * 1.20 / 1.19  # exchange rate, then German VAT swapped for UK VAT
BUS_VOLTAGE = 43.2  # twelve cells in series at 3.6 V


@dataclass(frozen=True)
class Motor:
    mass: float  # kg
    peak: float  # N.m
    rated: float  # N.m, continuous
    rpm: float  # no-load speed at 48 V
    euros: float
    diameter: float  # m
    length: float  # m
    inertia: float  # kg.m2 at the output
    drag: float  # N.m at the output, before anything moves

    @property
    def price(self):
        return self.euros * EUR_TO_GBP_LANDED


MOTORS = {
    "RS05": Motor(0.191, 5.5, 1.6, 480, 119.95, 0.046, 0.044, 0.0007, 0.1),
    "EL05": Motor(0.242, 6.0, 1.8, 430, 79.95, 0.046, 0.044, 0.0010, 0.12),
    "RS00": Motor(0.310, 14.0, 5.0, 315, 139.95, 0.057, 0.051, 0.0015, 0.3),
    "RS02": Motor(0.405, 17.0, 6.0, 410, 166.95, 0.0785, 0.0455, 0.0042, 0.3),
    "RS06": Motor(0.621, 36.0, 11.0, 480, 219.95, 0.088, 0.049, 0.0120, 0.6),
    "RS10P": Motor(0.460, 42.0, 10.0, 125, 219.95, 0.057, 0.059, 0.0150, 0.8),  # 10 stalled, 14 turning
    "RS03": Motor(0.880, 60.0, 20.0, 195, 239.95, 0.106, 0.056, 0.0200, 1.0),
    "J4340P": Motor(0.381, 40.0, 12.0, 112, 212.95, 0.057, 0.0565, 0.0250, 0.8),  # version 4, crossed-roller bearing
    "J4340": Motor(0.362, 40.0, 12.0, 112, 190.95, 0.057, 0.0533, 0.0250, 0.8),  # version 4
    "STS3250": Motor(0.0745, 4.9, 1.6, 75, 93.45, 0.030, 0.045, 0.0060, 0.4),
    "STS3215": Motor(0.055, 2.9, 1.0, 45, 27.25, 0.030, 0.045, 0.0060, 0.25),
}


@dataclass(frozen=True)
class Drive:
    """One joint: `count` equal motors working together through a belt or linkage with this ratio."""

    motor: str
    ratio: float = 1.0
    count: int = 1
    limit: float = math.inf  # N.m, set in the motor's driver to spare the printed parts, which are tested against it

    @property
    def most(self):
        """What the driver lets the joint give."""
        return min(self.peak, self.limit)

    @property
    def peak(self):
        """What the motors could give."""
        return MOTORS[self.motor].peak * self.ratio * self.count

    @property
    def rated(self):
        return MOTORS[self.motor].rated * self.ratio * self.count

    @property
    def speed(self):
        """No-load speed in rad/s on the robot's own battery."""
        return MOTORS[self.motor].rpm * math.pi / 30 * BUS_VOLTAGE / 48 / self.ratio

    @property
    def inertia(self):
        return MOTORS[self.motor].inertia * self.ratio**2 * self.count

    @property
    def drag(self):
        return MOTORS[self.motor].drag * self.ratio * self.count


@dataclass(frozen=True)
class Part:
    """A lump of mass on one body. The half sizes give its inertia."""

    name: str
    mass: float
    centre: tuple
    half_size: tuple
    group: str = "structure"


def combine(parts):
    """Mass, centre and inertia matrix (about the centre) of several parts."""
    mass = sum(p.mass for p in parts)
    centre = [sum(p.mass * p.centre[i] for p in parts) / mass for i in range(3)]
    inertia = [[0.0] * 3 for _ in range(3)]
    for p in parts:
        offset = [p.centre[i] - centre[i] for i in range(3)]
        square = sum(v * v for v in offset)
        for i in range(3):
            others = [p.half_size[k] ** 2 for k in range(3) if k != i]
            inertia[i][i] += p.mass * (sum(others) / 3 + square)
            for j in range(3):
                inertia[i][j] -= p.mass * offset[i] * offset[j]
    return mass, centre, inertia
