"""Strider 3: two legs, sideways-tilting ankles, two arms."""

import isaaclab.envs.mdp as core
import isaaclab_tasks.core.velocity.mdp as walking
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from ..robots import LEGS, STRIDER_CFG
from . import mdp
from .base import COMMAND, FEET, StairsEnvCfg, make_flat

SOLE_SIZE, SOLE_MIDDLE = (0.160, 0.084, 0.026), (0.025, 0.0, -0.042)  # as in the design, metres


@configclass
class StriderStairsEnvCfg(StairsEnvCfg):
    robot_name = "strider"
    leg_joints = LEGS["strider"]

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = STRIDER_CFG
        ranges = self.commands.base_velocity.ranges
        ranges.lin_vel_x, ranges.lin_vel_y, ranges.ang_vel_z = (-0.3, 0.6), (-0.2, 0.2), (-0.7, 0.7)
        rewards = self.rewards
        rewards.steps = RewTerm(
            func=walking.feet_air_time_positive_biped,
            weight=1.0,
            params=COMMAND | {"sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET), "threshold": 0.4},
        )
        rewards.straight_hips = RewTerm(
            func=core.joint_deviation_l2,
            weight=-1.0,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_hip_yaw", ".*_hip_roll"])},
        )
        rewards.push_rods = RewTerm(func=mdp.rods_beyond_travel, weight=-10.0, params={"margin": 0.05})
        rewards.feet_apart = RewTerm(  # the soles are 84 mm wide
            func=mdp.feet_too_close,
            weight=-2.0,
            params={"least": 0.105, "sideways": True, "asset_cfg": SceneEntityCfg("robot", body_names=FEET)},
        )
        rewards.whole_sole = RewTerm(
            func=walking.feet_support_edge_distance,
            weight=-5.0,
            params={
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET),
                "asset_cfg": SceneEntityCfg("robot", body_names=FEET),
                "sole_size": SOLE_SIZE,
                "sole_offset": SOLE_MIDDLE,
            },
        )


@configclass
class StriderFlatEnvCfg(StriderStairsEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        make_flat(self)
        self.rewards.whole_sole = None
