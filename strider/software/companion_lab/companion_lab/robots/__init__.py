"""Strider and Centaur as Isaac Lab robots.

The USD and JSON files in this folder are written by `make_usd.py`, which reads the design's own list of parts.
Change a size, mass or motor there, not here. This file only holds what the software decides: how stiffly each
joint follows its target, and the pose the robot stands in.
"""

import json
import re
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab_isaacsim.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg
from isaaclab_newton.sim.schemas import NewtonArticulationCfg

FOLDER = Path(__file__).resolve().parent

# Stiffness (N.m/rad) and damping (N.m.s/rad) of each kind of joint. Send the same numbers to the real motor drivers.
ARM_GAINS = {
    "shoulder_pitch": (40.0, 2.0),
    "shoulder_roll": (30.0, 1.5),
    "shoulder_yaw": (15.0, 0.6),
    "elbow": (40.0, 2.0),
    "wrist": (5.0, 0.2),
    "neck_yaw": (5.0, 0.2),
}
STRIDER_GAINS = ARM_GAINS | {
    "hip_yaw": (40.0, 2.0),
    "hip_roll": (100.0, 4.0),
    "hip_pitch": (100.0, 4.0),
    "knee": (100.0, 4.0),
    "ankle": (40.0, 2.0),
    "ankle_roll": (30.0, 1.5),
}
CENTAUR_GAINS = ARM_GAINS | {
    "hip_roll": (40.0, 1.5),
    "hip_pitch": (50.0, 2.0),
    "knee": (50.0, 2.0),
    "waist": (100.0, 4.0),
}

ARM_POSE = {".*_shoulder_pitch": -0.25, "l_shoulder_roll": 0.15, "r_shoulder_roll": -0.15, ".*_elbow": -1.2}
STRIDER_POSE = ARM_POSE | {".*_hip_pitch": -0.354, ".*_knee": 0.6, ".*_ankle": -0.246}
CENTAUR_POSE = ARM_POSE | {".*_hip_pitch": 0.54, ".*_knee": -1.1}

LEGS = {
    "strider": [".*_hip_yaw", ".*_hip_roll", ".*_hip_pitch", ".*_knee", ".*_ankle", ".*_ankle_roll"],
    "centaur": [".*_hip_roll", ".*_hip_pitch", ".*_knee", "waist"],
}
ARMS = [".*_shoulder_pitch", ".*_shoulder_roll", ".*_shoulder_yaw", ".*_elbow"]


def motors(name):
    """Motor data of every joint, as written by make_usd.py."""
    return json.loads((FOLDER / f"{name}.json").read_text())


def rated_torques(name):
    """Continuous torque of every joint, N.m."""
    return {joint: data["rated_torque"] for joint, data in motors(name).items()}


def push_rods():
    """Strider's ankle linkage, as written by make_usd.py.

    The sine of each crank's angle is `pitch` * sin(ankle + `level`) plus or minus `roll` * sin(ankle_roll), and it
    must stay below `travel`.
    """
    return json.loads((FOLDER / "strider_rods.json").read_text())


def kind_of(joint):
    """A joint's name without its side or leg."""
    return re.sub(r"^(l|r|fl|fr|rl|rr)_", "", joint)


def actuators(name, gains):
    """One actuator group for each kind of joint. Torque falls with speed, as in the real motors."""
    groups = {}
    for joint, data in motors(name).items():
        kind = kind_of(joint)
        if kind in groups:
            continue
        stiffness, damping = gains[kind]
        groups[kind] = DCMotorCfg(
            joint_names_expr=[f"(.*_)?{kind}"],
            saturation_effort=data["stall_torque"],
            actuator_effort_limit=data["torque_limit"],
            actuator_velocity_limit=data["no_load_speed"],
            stiffness=stiffness,
            damping=damping,
            armature=data["rotor_inertia"],
            friction=data["drag"],
        )
    return groups


def robot(name, height, pose, gains):
    return ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=str(FOLDER / f"{name}.usda"),
            activate_contact_sensors=True,
            rigid_props=PhysxRigidBodyCfg(max_depenetration_velocity=1.0),
            articulation_props=[
                PhysxArticulationCfg(
                    enabled_self_collisions=False, solver_position_iteration_count=8, solver_velocity_iteration_count=4
                ),
                NewtonArticulationCfg(self_collision_enabled=False),
            ],
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, height), joint_pos=pose),
        soft_joint_pos_limit_factor=0.95,
        actuators=actuators(name, gains),
    )


STRIDER_CFG = robot("strider", 0.535, STRIDER_POSE, STRIDER_GAINS)
CENTAUR_CFG = robot("centaur", 0.525, CENTAUR_POSE, CENTAUR_GAINS)
