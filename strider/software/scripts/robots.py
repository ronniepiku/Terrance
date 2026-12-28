"""Strider 3 and Centaur 2 as MuJoCo models, built from a list of real parts.

Frame: X forward, Y left, Z up. Units: metres, kilograms, newton metres; angles in degrees in the XML.
Change a size, motor or mass here and every script follows.

Run this file to write the models to ../models and print where the mass is.
"""

from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from parts import MOTORS, Drive, Part, combine

SHELL = "0.06 0.06 0.08 1"
DARK = "0.10 0.10 0.12 1"
MOTOR = "0.13 0.14 0.16 1"
RUBBER = "0.08 0.08 0.09 1"
ACCENT = "0.48 0.04 0.06 1"
EYE = "1.00 0.10 0.08 1"
PLUM = "0.60 0.27 0.52 1"
TILT = 22  # degrees Strider's foot can tilt sideways with its toes at the level angle
ROD_TRAVEL = 0.985  # sine of the largest crank angle, 80 degrees; beyond it a crank would jam against its rod
VISUAL = 'contype="0" conaffinity="0" group="1" mass="0"'


@dataclass(frozen=True)
class Arms:
    """Arms, chest and head shared by both robots. Heights are above the body that carries the chest."""

    shoulder_height: float = 0.31
    shoulder: float = 0.115  # half the distance between the shoulder pitch axes
    offset: float = 0.045  # from there out to the line of the arm
    upper: float = 0.22
    fore: float = 0.18
    grip: float = 0.12  # wrist to the middle of the fingers
    drives: dict = field(
        default_factory=lambda: {
            "shoulder_pitch": Drive("J4340P", limit=20),
            "shoulder_roll": Drive("RS00"),
            "shoulder_yaw": Drive("EL05"),
            "elbow": Drive("J4340P", limit=16),
            "wrist": Drive("STS3215"),
        }
    )
    # Masses in kg. Printed parts are the CAD's masses as printed, plus screws, bearings and cables.
    shoulder_link: float = 0.075
    shoulder_cup: float = 0.107
    upper_arm: float = 0.128
    forearm: float = 0.176  # with the wrist's tube, coupler and two bearings
    hand: float = 0.185  # with its gripper servo, linkage and camera
    head: float = 0.210  # shell, visor, neck post, lights, cameras and microphones
    chest: float = 0.471  # with its stop button
    computer: float = 0.370  # Jetson on its tray, speaker, amplifier and the cables of both arms


@dataclass(frozen=True)
class StriderSpec:
    # Masses from the complete CAD of 27 December 2026, with every screw, cable, board and seal. They total 14.38 kg.
    arms: Arms = Arms(
        shoulder_link=0.086,
        shoulder_cup=0.125,
        upper_arm=0.144,
        forearm=0.172,
        hand=0.205,
        head=0.230,
        chest=0.446,
        computer=0.450,
    )
    thigh: float = 0.205
    shin: float = 0.29
    ankle_height: float = 0.055
    half_hips: float = 0.065
    yaw_behind: float = 0.060  # the yaw axis behind the hip, above the roll motor
    toe: float = 0.105  # sole ahead of the ankle
    heel: float = 0.055  # sole behind the ankle
    half_foot: float = 0.042
    # Each ankle has two motors. Their cranks push the foot up and down over two rods, left and right of the ankle.
    crank: float = 0.024
    horn: float = 0.036  # lever on the foot, seen from the side
    rods: float = 0.035  # each rod beside the middle of the foot
    level: float = 8.0  # degrees the toes point up when crank and lever stand level
    battery: tuple = (-0.094, 0.0, 0.199)  # middle of the two packs, above the hips
    drives: dict = field(
        default_factory=lambda: {
            "hip_yaw": Drive("RS00"),
            "hip_roll": Drive("J4340P", limit=30),
            "hip_pitch": Drive("J4340", limit=30),  # the thigh has a second bearing on its inner side
            "knee": Drive("J4340", limit=30),
            "ankle": Drive("EL05", ratio=1.5, count=2),  # the ratio is horn / crank
        }
    )
    pack: float = 0.73  # one of two battery packs, kg
    battery_case: float = 0.176  # with its soft cap
    pelvis: float = 0.423
    power: float = 0.515  # board frame with all boards, contactor, fan, speaker and the cables in the body
    camera: float = 0.10
    yaw_link: float = 0.267  # with the big double row bearing of the yaw axis
    roll_link: float = 0.124
    thigh_structure: float = 0.288  # shell, carbon plate, bearing and screws
    shin_structure: float = 0.288
    ankle_linkage: float = 0.0644  # cranks and rods
    ankle_cross: float = 0.050  # with its two screws and plain bearings
    foot: float = 0.154


@dataclass(frozen=True)
class CentaurSpec:
    arms: Arms = Arms(shoulder_height=0.27)
    thigh: float = 0.290
    shin: float = 0.280
    ball: float = 0.022  # radius of the foot
    half_length: float = 0.241  # middle to the hips
    nose: float = 0.343  # middle to the front end. Every leg hangs behind its motor, so the front motors lead.
    tail: float = 0.210  # middle to the soft pad at the back
    hip_offset: float = 0.085  # centre line to the hip roll axis, which the leg is in line with
    hip_radius: float = 0.034  # motor and shell, as seen from the side
    knee_radius: float = 0.032
    shin_radius: float = 0.013
    belly: float = 0.0365  # underside of the trunk below its middle
    waist: tuple = (0.097, 0.0, 0.063)
    packs: float = -0.110  # middle of both batteries, which lie on top of each other and slide in from the tail
    drives: dict = field(
        default_factory=lambda: {
            "hip_roll": Drive("RS00"),
            # the thigh, the shin and the chest have a second bearing on the other side
            "hip_pitch": Drive("J4340", limit=20),
            "knee": Drive("J4340", limit=30),
            "waist": Drive("J4340", limit=30),
        }
    )
    pack: float = 0.70  # one of two battery packs, kg
    spine_rear: float = 0.450  # battery bay, rear axle and the soft pad behind
    spine_middle: float = 0.303  # the waist motor's seat and the neck
    spine_front: float = 0.283  # front axle and chin
    waist_fork: float = 0.155
    power: float = 0.45
    camera: float = 0.10
    hip_link: float = 0.093  # the same part as Strider's hip roll link
    thigh_structure: float = 0.314  # shell, carbon plate, bearing, spacer and screws
    shin_structure: float = 0.189  # the same
    foot: float = 0.020


def fused(parts):
    """MJCF inertial element for a list of parts."""
    mass, centre, i = combine(parts)
    position = " ".join(f"{v:.5f}" for v in centre)
    full = f"{i[0][0]:.7f} {i[1][1]:.7f} {i[2][2]:.7f} {i[0][1]:.7f} {i[0][2]:.7f} {i[1][2]:.7f}"
    return f'<inertial pos="{position}" mass="{mass:.4f}" fullinertia="{full}"/>'


def motor_part(name, drive, centre, axis, count=1):
    """One motor (or `count` of them side by side in one lump) with its body along an axis."""
    m = MOTORS[drive.motor]
    half = [m.diameter / 2.3] * 3
    half["xyz".index(axis)] = m.length / 2
    return Part(name, m.mass * count, centre, tuple(half), "motors")


def hinge(name, axis, low, high):
    direction = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}[axis]
    return f'<joint name="{name}" axis="{direction}" range="{low} {high}"/>'


def _numbers(values):
    return " ".join(f"{v:.5g}" for v in values)


def capsule(start, end, radius, colour, kind="capsule"):
    return f'<geom type="{kind}" fromto="{_numbers((*start, *end))}" size="{radius}" rgba="{colour}" {VISUAL}/>'


def cylinder(start, end, radius, colour):
    return capsule(start, end, radius, colour, "cylinder")


def solid(kind, centre, size, colour):
    return f'<geom type="{kind}" pos="{_numbers(centre)}" size="{_numbers(size)}" rgba="{colour}" {VISUAL}/>'


def site(name, position):
    return f'<site name="{name}" pos="{_numbers(position)}"/>'


class Builder:
    """Collects bodies, joints and parts, so that the model and the mass list come from the same numbers."""

    def __init__(self):
        self.drives, self.parts = {}, {}

    def joint(self, name, drive, axis, low, high):
        self.drives[name] = drive
        return hinge(name, axis, low, high)

    def body(self, name, position, joint, parts, shapes, children=""):
        self.parts[name] = parts
        shapes = "\n".join(shapes)
        return f'<body name="{name}" pos="{_numbers(position)}">{joint}{fused(parts)}{shapes}{children}</body>'

    def xml(self, name, root, start):
        actuators = "\n    ".join(
            f'<motor name="{joint}" joint="{joint}" ctrlrange="{-d.most:.4g} {d.most:.4g}"/>'
            for joint, d in self.drives.items()
        )
        return f"""<mujoco model="{name}">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <joint solreflimit="0.005 1"/>
  </default>
  <visual>
    <global offwidth="2400" offheight="1800" azimuth="130" elevation="-12"/>
    <quality shadowsize="4096" offsamples="8"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.45 0.45 0.45" specular="0.05 0.05 0.05"/>
  </visual>
  <worldbody>
    {root.replace('<body name="base" pos="0 0 0">', f'<body name="base" pos="0 0 {start:.4g}"><freejoint/>', 1)}
  </worldbody>
  <actuator>
    {actuators}
  </actuator>
</mujoco>"""


def chest_parts(arms):
    pitch, up = arms.drives["shoulder_pitch"], arms.shoulder_height
    return [
        Part("chest", arms.chest, (0.003, 0, up - 0.07), (0.05, 0.08, 0.10)),
        Part("computer, speaker and cables", arms.computer, (-0.01, 0, up - 0.10), (0.03, 0.05, 0.04), "electronics"),
        motor_part("left shoulder pitch motor", pitch, (0, arms.shoulder - 0.03, up), "y"),
        motor_part("right shoulder pitch motor", pitch, (0, -arms.shoulder + 0.03, up), "y"),
        Part("neck servos", 2 * MOTORS["STS3215"].mass, (0, 0, up + 0.03), (0.02, 0.02, 0.03), "motors"),
    ]


def arms_and_head(b, arms, colour):
    drive, up, out = arms.drives, arms.shoulder_height, ""
    for side, y in (("l", 1), ("r", -1)):
        outward = (-20, 110) if y > 0 else (-110, 20)
        hand = b.body(
            f"{side}_hand",
            (0, 0, -arms.fore),
            b.joint(f"{side}_wrist", drive["wrist"], "z", -90, 90),
            [Part("hand", arms.hand, (0, 0, -0.055), (0.016, 0.03, 0.045), "hands")],
            [
                solid("box", (0, 0, -0.040), (0.016, 0.036, 0.038), DARK),
                solid("box", (0, 0.026, -0.110), (0.010, 0.007, 0.036), colour),
                solid("box", (0, -0.026, -0.110), (0.010, 0.007, 0.036), colour),
                site(f"{side}_grip", (0, 0, -arms.grip)),
            ],
        )
        wrist = MOTORS[drive["wrist"].motor]
        forearm = b.body(
            f"{side}_forearm",
            (0, 0, -arms.upper),
            b.joint(f"{side}_elbow", drive["elbow"], "y", -125, 0),
            [
                Part("forearm", arms.forearm, (0, 0, -0.09), (0.02, 0.02, 0.09)),
                Part("wrist servo", wrist.mass, (0, 0.011 * y, -0.061), (0.012, 0.022, 0.017), "motors"),
            ],
            [
                cylinder((0, -0.027, 0), (0, 0.027, 0), 0.029, MOTOR),
                capsule((0, 0, -0.03), (0, 0, -arms.fore + 0.03), 0.021, SHELL),
            ],
            hand,
        )
        yaw = [
            motor_part("shoulder yaw motor", drive["shoulder_yaw"], (0, 0, -0.065), "z"),
            motor_part("elbow motor", drive["elbow"], (0, 0, -arms.upper), "y"),
            Part("upper arm", arms.upper_arm, (0, 0, -0.13), (0.025, 0.025, 0.07)),
        ]
        upper = b.body(
            f"{side}_upper_arm",
            (0, 0, 0),
            b.joint(f"{side}_shoulder_yaw", drive["shoulder_yaw"], "z", -90, 90),
            yaw,
            [capsule((0, 0, -0.04), (0, 0, -arms.upper + 0.04), 0.027, SHELL)],
            forearm,
        )
        roll = b.body(
            f"{side}_shoulder_roll",
            (0, arms.offset * y, 0),
            b.joint(f"{side}_shoulder_roll", drive["shoulder_roll"], "x", *outward),
            [Part("shoulder cup", arms.shoulder_cup, (0, 0.01 * y, -0.01), (0.03, 0.02, 0.03))],
            [solid("sphere", (0, 0, 0), (0.040,), colour)],
            upper,
        )
        out += b.body(
            f"{side}_shoulder",
            (0, arms.shoulder * y, up),
            b.joint(f"{side}_shoulder_pitch", drive["shoulder_pitch"], "y", -150, 60),
            [
                Part("shoulder link", arms.shoulder_link, (0, 0.02 * y, 0), (0.02, 0.02, 0.02)),
                motor_part("shoulder roll motor", drive["shoulder_roll"], (-0.01, arms.offset * y, 0), "x"),
            ],
            [],
            roll,
        )
    head = b.body(
        "head",
        (0, 0, up + 0.05),
        b.joint("neck_yaw", Drive("STS3215"), "z", -80, 80),
        [Part("head", arms.head, (0.01, 0, 0.09), (0.07, 0.06, 0.08), "head")],
        [
            cylinder((0, 0, -0.02), (0, 0, 0.02), 0.03, DARK),
            solid("ellipsoid", (0, 0, 0.115), (0.085, 0.080, 0.098), SHELL),
            solid("ellipsoid", (0.040, 0, 0.120), (0.056, 0.064, 0.062), DARK),
            *(solid("ellipsoid", (0.0915, y, 0.124), (0.003, 0.017, 0.004), EYE) for y in (0.025, -0.025)),
        ],
    )
    return out + head


def strider(spec=StriderSpec()):
    b, drive, arms = Builder(), spec.drives, spec.arms
    legs = ""
    for side, y in (("l", 1), ("r", -1)):
        outward = (-25, 40) if y > 0 else (-40, 25)
        ankle_motor = Drive(drive["ankle"].motor)
        sole = spec.toe + spec.heel, (spec.toe - spec.heel) / 2
        foot = b.body(
            f"{side}_foot",
            (0, 0, -spec.shin),
            b.joint(f"{side}_ankle", drive["ankle"], "y", -48, 32)
            + b.joint(f"{side}_ankle_roll", replace(drive["ankle"], ratio=spec.rods / spec.crank), "x", -TILT, TILT),
            [
                Part("ankle cross", spec.ankle_cross, (0, 0, 0), (0.013, 0.013, 0.013)),
                Part("foot", spec.foot, (sole[1], 0, -0.040), (sole[0] / 2 - 0.005, 0.04, 0.012)),
            ],
            [
                solid(
                    "box",
                    (sole[1], 0, -spec.ankle_height + 0.013),
                    (sole[0] / 2, spec.half_foot, 0.013),
                    RUBBER,
                ),
                solid("box", (0.02, 0, -0.022), (0.05, 0.03, 0.018), ACCENT),
                *(
                    site(f"{side}_{end}_{edge}", (x, s * (spec.half_foot - 0.002) * y, -spec.ankle_height))
                    for end, x in (("toe", spec.toe), ("heel", -spec.heel))
                    for edge, s in (("outer", 1), ("inner", -1))
                ),
            ],
        )
        shin = b.body(
            f"{side}_shin",
            (0, 0, -spec.thigh),
            b.joint(f"{side}_knee", drive["knee"], "y", 0, 140),
            [
                motor_part("upper ankle motor", ankle_motor, (0.004, 0, -0.065), "y"),
                motor_part("lower ankle motor", ankle_motor, (0.004, 0, -0.125), "y"),
                Part("shin", spec.shin_structure, (0.004, 0, -0.10), (0.03, 0.03, 0.10)),
                Part("ankle linkage", spec.ankle_linkage, (-0.02, 0, -0.21), (0.015, 0.03, 0.08)),
            ],
            [
                cylinder((0, -0.032, 0), (0, 0.032, 0), 0.031, MOTOR),
                capsule((0, 0, -0.05), (0, 0, -0.14), 0.029, SHELL),
                capsule((0, 0, -0.14), (0, 0, -spec.shin + 0.02), 0.017, SHELL),
            ],
            foot,
        )
        thigh = b.body(
            f"{side}_thigh",
            (0, 0, 0),
            b.joint(f"{side}_hip_pitch", drive["hip_pitch"], "y", -125, 28),
            [
                motor_part("knee motor", drive["knee"], (0, 0, -spec.thigh), "y"),
                Part("thigh", spec.thigh_structure, (0.009, 0.003 * y, -0.11), (0.03, 0.03, 0.10)),
            ],
            [
                cylinder((0, -0.032, 0), (0, 0.032, 0), 0.031, ACCENT),
                capsule((0, 0, -0.03), (0, 0, -spec.thigh + 0.03), 0.027, SHELL),
            ],
            shin,
        )
        roll = b.body(
            f"{side}_hip_roll",
            (spec.yaw_behind, 0, 0),
            b.joint(f"{side}_hip_roll", drive["hip_roll"], "x", *outward),
            [
                motor_part("hip pitch motor", drive["hip_pitch"], (0, 0, 0), "y"),
                Part("hip roll link", spec.roll_link, (-0.012, 0, 0), (0.03, 0.03, 0.03)),
            ],
            [],
            thigh,
        )
        legs += b.body(
            f"{side}_hip_yaw",
            (-spec.yaw_behind, spec.half_hips * y, 0),
            b.joint(f"{side}_hip_yaw", drive["hip_yaw"], "z", -40, 40),
            [
                motor_part("hip roll motor", drive["hip_roll"], (spec.yaw_behind - 0.075, 0, 0), "x"),
                Part("hip yaw link", spec.yaw_link, (-0.008, 0, 0.030), (0.03, 0.03, 0.03)),
            ],
            [
                cylinder((spec.yaw_behind - 0.107, 0, 0), (spec.yaw_behind - 0.046, 0, 0), 0.032, SHELL),
                cylinder((0, 0, 0.02), (0, 0, 0.055), 0.028, SHELL),
            ],
            roll,
        )
    x, _, z = spec.battery
    base = [
        Part("pelvis", spec.pelvis, (-0.045, 0, 0.088), (0.045, 0.085, 0.03)),
        motor_part("left hip yaw motor", drive["hip_yaw"], (-spec.yaw_behind, spec.half_hips, 0.088), "z"),
        motor_part("right hip yaw motor", drive["hip_yaw"], (-spec.yaw_behind, -spec.half_hips, 0.088), "z"),
        Part("left battery", spec.pack, (x, 0.032, z), (0.020, 0.030, 0.073), "battery"),
        Part("right battery", spec.pack, (x, -0.032, z), (0.020, 0.030, 0.073), "battery"),
        Part("battery case", spec.battery_case, (x, 0, z), (0.022, 0.060, 0.070)),
        Part("power board and cables", spec.power, (0.005, 0, 0.205), (0.03, 0.04, 0.03), "electronics"),
        Part(
            "depth camera", spec.camera, (0.028, 0, arms.shoulder_height - 0.160), (0.015, 0.04, 0.015), "electronics"
        ),
        *chest_parts(arms),
    ]
    shapes = [
        solid("box", (-0.030, 0, 0.084), (0.062, 0.054, 0.033), DARK),
        cylinder((-spec.yaw_behind, spec.half_hips, 0.052), (-spec.yaw_behind, spec.half_hips, 0.117), 0.035, DARK),
        cylinder((-spec.yaw_behind, -spec.half_hips, 0.052), (-spec.yaw_behind, -spec.half_hips, 0.117), 0.035, DARK),
        solid("ellipsoid", (0, 0, arms.shoulder_height - 0.095), (0.082, 0.108, 0.140), SHELL),
    ]
    root = b.body("base", (0, 0, 0), "", base, shapes, legs + arms_and_head(b, arms, ACCENT))
    return b.xml("strider_3", root, spec.thigh + spec.shin + spec.ankle_height), b


def ankle_tilt(spec, pitch):
    """How far Strider's foot can tilt sideways at a given pitch, in radians, before a rod runs out of travel.

    The two motors share their travel: a foot that points far up or down can't tilt sideways as well.
    """
    used = spec.horn / spec.crank * np.abs(np.sin(pitch + np.radians(spec.level)))
    return np.minimum(np.arcsin(np.clip((ROD_TRAVEL - used) * spec.crank / spec.rods, 0, 1)), np.radians(TILT))


LEGS = {"fl": (1, 1), "fr": (1, -1), "rl": (-1, 1), "rr": (-1, -1)}  # ahead, to the left


def centaur(spec=CentaurSpec()):
    b, drive, arms = Builder(), spec.drives, spec.arms
    legs = ""
    for name, (x, y) in LEGS.items():
        shin = b.body(
            f"{name}_shin",
            (0, 0, -spec.thigh),
            b.joint(f"{name}_knee", drive["knee"], "y", -140, -15),
            [
                Part("shin", spec.shin_structure, (0, 0, -0.36 * spec.shin), (0.012, 0.012, 0.08)),
                Part("foot", spec.foot, (0, 0, -spec.shin), (0.015, 0.015, 0.015)),
            ],
            [
                cylinder((0, -0.032, 0), (0, 0.032, 0), 0.031, MOTOR),
                capsule((0, 0, -0.03), (0, 0, -0.11), 0.020, SHELL),
                capsule((0, 0, -0.11), (0, 0, -spec.shin + 0.013), 0.012, SHELL),
                solid("sphere", (0, 0, -spec.shin), (spec.ball,), RUBBER),
                site(f"{name}_foot", (0, 0, -spec.shin)),  # the middle of the ball
            ],
        )
        thigh = b.body(
            f"{name}_thigh",
            (0, 0, 0),
            b.joint(f"{name}_hip_pitch", drive["hip_pitch"], "y", -28, 150),
            [
                motor_part("knee motor", drive["knee"], (0, 0, -spec.thigh), "y"),
                Part("thigh", spec.thigh_structure, (-0.009, 0, -0.55 * spec.thigh), (0.03, 0.03, 0.14)),
            ],
            [
                cylinder((0, -0.032, 0), (0, 0.032, 0), 0.031, PLUM),
                capsule((0, 0, -0.03), (0, 0, -spec.thigh + 0.03), 0.026, SHELL),
            ],
            shin,
        )
        legs += b.body(
            f"{name}_hip_roll",
            (spec.half_length * x, spec.hip_offset * y, 0),
            b.joint(f"{name}_hip_roll", drive["hip_roll"], "x", *((-20, 45) if y > 0 else (-45, 20))),
            [
                motor_part("hip pitch motor", drive["hip_pitch"], (0, 0, 0), "y"),
                Part("hip roll link", spec.hip_link, (0.012, 0, 0), (0.03, 0.03, 0.03)),
            ],
            [cylinder((0.046, 0, 0), (0.02, 0, 0), 0.027, DARK)],
            thigh,
        )
    torso = b.body(
        "torso",
        spec.waist,
        b.joint("waist", drive["waist"], "y", -35, 70),
        [*chest_parts(arms), Part("waist fork", spec.waist_fork, (0, 0, 0.045), (0.03, 0.035, 0.03))],
        [
            cylinder((0, -0.05, 0), (0, 0.05, 0), 0.040, DARK),
            solid("ellipsoid", (0, 0, arms.shoulder_height - 0.095), (0.080, 0.108, 0.135), SHELL),
            solid("ellipsoid", (0.042, 0, arms.shoulder_height - 0.085), (0.048, 0.075, 0.085), PLUM),
        ],
        arms_and_head(b, arms, PLUM),
    )
    base = [
        Part("spine, rear piece", spec.spine_rear, (-0.131, 0, 0.009), (0.080, 0.070, 0.036)),
        Part("spine, middle piece", spec.spine_middle, (0.159, 0, 0.015), (0.130, 0.030, 0.036)),
        Part("spine, front piece", spec.spine_front, (0.323, 0, 0), (0.030, 0.080, 0.026)),
        *(
            motor_part(
                f"{n} hip roll motor", drive["hip_roll"], (spec.half_length * a + 0.069, spec.hip_offset * s, 0), "x"
            )
            for n, (a, s) in LEGS.items()
        ),
        motor_part("waist motor", drive["waist"], spec.waist, "y"),
        Part("lower battery", spec.pack, (spec.packs, 0, -0.009), (0.073, 0.030, 0.020), "battery"),
        Part("upper battery", spec.pack, (spec.packs, 0, 0.034), (0.073, 0.030, 0.020), "battery"),
        Part("power board and cables", spec.power, (0.010, 0, 0), (0.03, 0.035, 0.02), "electronics"),
        Part("depth camera", spec.camera, (spec.nose + 0.020, 0, 0.004), (0.015, 0.045, 0.012), "electronics"),
    ]
    front, rear = spec.half_length + 0.069, -spec.half_length + 0.069
    shapes = [
        solid("box", ((front + rear) / 2, 0, 0), ((front - rear) / 2, 0.035, 0.0345), DARK),
        solid("box", (-0.078, 0, 0.010), (0.117, 0.035, 0.0445), DARK),
        *(solid("box", (x, 0, 0), (0.028, 0.085, 0.0345), DARK) for x in (front, rear)),
        *(
            cylinder((x - 0.028, spec.hip_offset * s, 0), (x + 0.028, spec.hip_offset * s, 0), 0.0345, DARK)
            for x in (front, rear)
            for s in (1, -1)
        ),
    ]
    root = b.body("base", (0, 0, 0), "", base, shapes, legs + torso)
    return b.xml("centaur_2", root, 0.43), b


def mass_table(builder):
    """Mass by group and by body, in kg."""
    groups = {}
    for parts in builder.parts.values():
        for part in parts:
            groups[part.group] = groups.get(part.group, 0) + part.mass
    return groups


def main():
    import mujoco

    folder = Path(__file__).resolve().parent.parent / "models"
    folder.mkdir(exist_ok=True)
    for name, build in (("strider_3", strider), ("centaur_2", centaur)):
        xml, builder = build()
        (folder / f"{name}.xml").write_text(xml)
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        groups = ", ".join(f"{group} {mass:.2f}" for group, mass in mass_table(builder).items())
        print(f"{name}: {m.body_subtreemass[1]:.2f} kg, centre {d.subtree_com[1][2] * 1000:.0f} mm; {groups}")


if __name__ == "__main__":
    main()
