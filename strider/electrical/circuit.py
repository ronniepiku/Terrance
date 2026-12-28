"""Checks Strider's wiring: supply, cable losses, fuses, a short circuit, switching on, braking energy, data and heat.

    python circuit.py

Every number that the design depends on stands at the top, with its source. "Assumed" means that nobody has measured it.
The motor powers come from 103 simulated stair flights and falls (see motor_power.csv).
"""

from dataclasses import dataclass
from math import log, sqrt

# The battery: two packs of twelve Samsung 30Q cells in series
CELLS = 12
CELL_FULL, CELL_MIDDLE, CELL_LOW = 4.2, 3.6, 3.0  # volts. The robot stops at CELL_LOW
CELL_AH = 2.9  # at 10 A, data sheet
CELL_AMPS = 15  # continuous, data sheet
CELL_OHM = 0.030  # assumed. The data sheet gives 0.026 at 1 kHz, and a direct current sees a little more
BOARD_OHM = 0.040  # protection board, data sheet's highest value
BOARD_AMPS, BOARD_TRIP = (
    20,
    (70, 90),
)  # continuous, and where it switches off after 5 to 20 ms
USABLE = 0.85  # share of the energy that is used between charges

# Cables: copper, ohm per metre at 40 degrees C
AWG = {14: 0.0089, 16: 0.0143, 18: 0.0227, 20: 0.0361}
PLUG_OHM = 0.0012  # assumed, one pair of contacts of an XT30 plug and the motor's own board behind it

# What isn't a motor, in watts. All but the computer's 25 W are assumed
COMPUTER, SENSORS, CONTROLLER, SERVOS, IDLE_MOTORS, CONTACTOR, LIGHTS_AND_SOUND = (
    25,
    5,
    2,
    8,
    17,
    1.2,
    4,
)
CONVERTER = 0.90  # efficiency, maker's page: typically above 90 %

BUS_FARAD = (
    20 * 220e-6 + 1e-3
)  # assumed: 220 microfarad in every motor, and 1000 on the power board
PRECHARGE_OHM = 47
MOTOR_VOLT_LIMIT = 60  # EduLite 05 and RobStride 00 manuals
CLAMP_ABOVE, CLAMP_OHM = (
    2.5,
    5.0,
)  # the brake module starts this far above the pack's voltage


@dataclass(frozen=True)
class Limb:
    """A cable from the fuse board, with a short branch to every motor. Both ends of a leg are measured in the CAD."""

    name: str
    metres: float  # one way, to the last motor
    awg: int
    motors: int
    fuse: float
    peak: float  # watts, the highest average over 0.05 s
    steady: float  # watts, root mean square of the hardest walk


LIMBS = [
    Limb("Leg", 1.05, 16, 6, 15, 463, 134),
    Limb(
        "Arm", 0.60, 16, 4, 10, 124, 60
    ),  # both held at their drivers' limits: shoulder 20 and elbow 16 N.m
]
TOTAL_PEAK, TOTAL_STAIRS = (
    502,
    111,
)  # watts, all motors: highest 0.05 s, and the mean of climbing with 2 kg


def pack_ohm():
    return CELLS * CELL_OHM + BOARD_OHM


def electronics():
    """Watts that the battery gives to everything but the turning motors."""
    behind_converters = COMPUTER + SENSORS + CONTROLLER + SERVOS + LIGHTS_AND_SOUND
    return behind_converters / CONVERTER + IDLE_MOTORS + CONTACTOR


def current(watts, volts, ohm):
    """Amperes for a load of so many watts behind a resistance. None if the supply can't give that."""
    root = volts**2 - 4 * ohm * watts
    return (volts - sqrt(root)) / (2 * ohm) if root > 0 else None


def supply():
    print("Supply")
    energy = 2 * CELLS * CELL_AH * CELL_MIDDLE * USABLE
    use = TOTAL_STAIRS + electronics()
    print(
        f"  electronics {electronics():.0f} W, climbing {use:.0f} W, battery {energy:.0f} Wh usable: {energy / use:.2f} h of stairs"
    )
    for packs in (2, 1):
        for word, watts in (
            ("climbing", use),
            ("highest peak", TOTAL_PEAK + electronics()),
        ):
            for cell in (CELL_MIDDLE, CELL_LOW):
                amps = current(watts, CELLS * cell, pack_ohm() / packs)
                volts = CELLS * cell - amps * pack_ohm() / packs
                print(
                    f"  {packs} pack(s), {word}, cells at {cell} V: {amps / packs:.1f} A per pack, bus {volts:.1f} V"
                )


def cables():
    print("Cables, with the battery nearly empty")
    for limb in LIMBS:
        ohm = 2 * limb.metres * AWG[limb.awg] + 2 * limb.motors * PLUG_OHM
        for word, watts in (("peak", limb.peak), ("steady", limb.steady)):
            amps = current(watts, CELLS * CELL_LOW, ohm)
            print(
                f"  {limb.name}, {word} {watts} W: {amps:.1f} A of a {limb.fuse} A fuse, {amps * ohm:.2f} V lost, {amps**2 * ohm:.2f} W of heat"
            )


def short_circuit():
    print("Short circuit with full packs")
    supply_ohm = pack_ohm() / 2 + 2 * 0.3 * AWG[14]
    for limb in LIMBS:
        for place, metres in (
            ("at its first plug", 0.15),
            ("at its last motor", limb.metres),
        ):
            amps = (
                CELLS
                * CELL_FULL
                / (supply_ohm + 2 * metres * AWG[limb.awg] + 2 * PLUG_OHM)
            )
            trips = (
                "the packs switch off first"
                if amps / 2 > BOARD_TRIP[1]
                else "the packs may switch off"
                if amps / 2 > BOARD_TRIP[0]
                else "the fuse clears it"
            )
            print(
                f"  {limb.name}, {place}: {amps:.0f} A in all, {amps / 2:.0f} A per pack, {amps / limb.fuse:.0f} times the fuse: {trips}"
            )
    print(
        f"  at the cells, before the board: {CELLS * CELL_FULL / (CELLS * CELL_OHM + 0.004):.0f} A. The fuses can break 1000 A"
    )


def switching_on():
    volts = CELLS * CELL_FULL
    print("Switching on")
    print(f"  without a resistor up to {volts / (pack_ohm() / 2 + 0.01):.0f} A")
    print(
        f"  through {PRECHARGE_OHM} ohm {volts / PRECHARGE_OHM:.1f} A, 95 % after {PRECHARGE_OHM * BUS_FARAD * log(20):.2f} s, {BUS_FARAD * volts**2 / 2:.1f} J into the resistor"
    )


def braking():
    print("Braking energy")
    volts = CELLS * CELL_FULL
    room = BUS_FARAD * (MOTOR_VOLT_LIMIT**2 - volts**2) / 2
    starts = volts + CLAMP_ABOVE
    print(f"  the bus can take {room:.1f} J before it reaches {MOTOR_VOLT_LIMIT} V")
    for joules in (0.5, 7):
        print(
            f"  {joules} J come back: {sqrt(volts**2 + 2 * joules / BUS_FARAD):.0f} V without the brake module"
        )
    print(
        f"  the brake module starts at {starts:.1f} V and can take {starts**2 / CLAMP_OHM:.0f} W through {CLAMP_OHM} ohm"
    )


def data():
    print("Motor data at 1 Mbit/s, one command and one answer for each motor")
    bits = 2 * (
        67 + 64 + 25
    )  # two frames with 8 bytes and long addresses, stuffing included
    for name, motors in (("Leg", 6), ("Both arms", 8)):
        period = motors * bits * 1e-6
        print(
            f"  {name}: {period * 1000:.2f} ms a round. At 250 rounds a second the bus is {period * 250 * 100:.0f} % busy"
        )


def heat():
    """The chest as a closed box whose walls lose heat, and with air that a small fan moves through its vents."""
    inside = (
        COMPUTER
        + CONTROLLER
        + LIGHTS_AND_SOUND
        + CONTACTOR
        + (COMPUTER + SENSORS + CONTROLLER + SERVOS + LIGHTS_AND_SOUND)
        * (1 / CONVERTER - 1)
    )
    walls = 0.16 / (
        1 / 8 + 0.0016 / 0.2 + 1 / 6
    )  # W/K: square metres, air inside, PETG and air outside. Assumed
    fan = 1.15 * 1005 * 0.0045  # W/K: 4.5 litres of air a second
    sun = (
        0.35 * 0.08 * 800
    )  # W: share of the sunlight on the black shell that reaches the inside, area in square metres, W/m2. Assumed
    for outside, more in ((20, 0), (35, 0), (35, sun)):
        print(
            f"Heat in the chest at {outside} degrees C outside{', in full sun' if more else ''}: {inside + more:.0f} W"
        )
        for word, loss in (
            ("no fan", walls),
            ("fan, 4.5 litres a second", walls + fan),
        ):
            print(f"  {word}: air at {outside + (inside + more) / loss:.0f} degrees C")


def contactor():
    """The contactor carries 15 A without end and 30 A for 20 s, and can break 50 A (maker's data)."""
    print("Contactor")
    for word, watts in (
        ("climbing", TOTAL_STAIRS + electronics()),
        ("highest peak", TOTAL_PEAK + electronics()),
    ):
        amps = current(watts, CELLS * CELL_LOW, pack_ohm() / 2)
        print(f"  {word}: {amps:.1f} A")


def main():
    for check in (
        supply,
        cables,
        short_circuit,
        switching_on,
        braking,
        data,
        heat,
        contactor,
    ):
        check()


if __name__ == "__main__":
    main()
