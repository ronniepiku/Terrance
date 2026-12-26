"""Centaur 2: Strider's arms and head on four legs, with a waist that keeps the chest upright."""

import isaaclab.envs.mdp as core
import isaaclab_tasks.core.velocity.mdp as walking
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from ..robots import CENTAUR_CFG, LEGS
from . import mdp
from .base import COMMAND, FEET, StairsEnvCfg, make_flat


@configclass
class CentaurStairsEnvCfg(StairsEnvCfg):
    robot_name = "centaur"
    leg_joints = LEGS["centaur"]

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = CENTAUR_CFG
        ranges = self.commands.base_velocity.ranges
        ranges.lin_vel_x, ranges.lin_vel_y, ranges.ang_vel_z = (-0.4, 0.8), (-0.3, 0.3), (-0.8, 0.8)
        self.terminations.fallen.params["sensor_cfg"].body_names = ["base", "torso", "head"]
        rewards = self.rewards
        rewards.fall.weight = -100.0
        rewards.level.weight = -0.2  # the trunk may lean with the stairs, the chest should not
        rewards.hard_landings.params["threshold"] = 170.0
        rewards.steps = RewTerm(
            func=walking.feet_air_time,
            weight=0.25,
            params=COMMAND | {"sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET), "threshold": 0.3},
        )
        rewards.upright_chest = RewTerm(
            func=core.body_orientation_l2,
            weight=-2.0,
            params={"asset_cfg": SceneEntityCfg("robot", body_names=["torso"])},
        )
        rewards.straight_hips = RewTerm(
            func=core.joint_deviation_l2,
            weight=-0.5,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_hip_roll"])},
        )
        rewards.feet_apart = RewTerm(
            func=mdp.feet_too_close,
            weight=-2.0,
            params={"least": 0.09, "sideways": False, "asset_cfg": SceneEntityCfg("robot", body_names=FEET)},
        )
        rewards.bouncing = RewTerm(func=core.lin_vel_z_l2, weight=-0.5)


@configclass
class CentaurFlatEnvCfg(CentaurStairsEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        make_flat(self)
