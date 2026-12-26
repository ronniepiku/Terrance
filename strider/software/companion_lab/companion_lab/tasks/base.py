"""The task both robots share: walk at a given speed, on the flat and up and down every kind of stairs.

`strider.py` and `centaur.py` fill in what differs. Each robot gets three versions: `Flat` is a quick first run that
shows the set-up works, `Stairs` is the real training, and the `Exam` tasks score a trained policy on one staircase.
"""

import math

import isaaclab.envs.mdp as core
import isaaclab.sim as sim_utils
import isaaclab_tasks.core.velocity.mdp as walking
from isaaclab.assets import AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg, RayCasterCfg, patterns
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import UniformNoiseCfg as Noise
from isaaclab_tasks.core.velocity.velocity_env_cfg import RoughPhysicsCfg

from ..robots import ARMS
from . import mdp
from .terrains import FLAT_TERRAIN, STAIR_TERRAINS, exam_terrain

FEET = ".*_foot"
COMMAND = {"command_name": "base_velocity"}


@configclass
class SceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=STAIR_TERRAINS,
        max_init_terrain_level=3,
        collision_group=-1,
        physics_material=sim_utils.PhysxRigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.45, 0.46, 0.50)),
    )
    robot = None  # filled in by each robot
    # The stairs around the robot, as the map built from its depth camera would show them.
    height_scanner = RayCasterCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base",
        update_period=0.02,
        offset=RayCasterCfg.OffsetCfg(pos=(0.3, 0.0, 20.0)),
        ray_alignment="yaw",
        pattern_cfg=patterns.GridPatternCfg(resolution=0.08, size=[1.2, 0.8]),
        mesh_prim_paths=["/World/ground"],
        ray_cast_drift_range={"x": (-0.03, 0.03), "y": (-0.03, 0.03), "z": (-0.02, 0.02)},
        global_world_only=True,
    )
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/[^/]*", history_length=3, track_air_time=True, update_period=0.005
    )
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=1500.0))


@configclass
class CommandsCfg:
    base_velocity = mdp.StairCommandCfg(
        asset_name="robot",
        resampling_time_range=(8.0, 12.0),
        rel_standing_envs=0.08,
        rel_heading_envs=1.0,
        heading_command=True,
        heading_control_stiffness=0.8,
        ranges=mdp.StairCommandCfg.Ranges(
            lin_vel_x=(-0.3, 0.6), lin_vel_y=(-0.2, 0.2), ang_vel_z=(-0.7, 0.7), heading=(-math.pi, math.pi)
        ),
    )


@configclass
class ActionsCfg:
    legs = mdp.LateJointPositionActionCfg(asset_name="robot", joint_names=[], scale=0.25, use_default_offset=True)
    arms = mdp.MovingArmsCfg(asset_name="robot")


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        """What the real robot knows: gyroscope, tilt, joint angles and the map of the stairs. No walking speed."""

        turning = ObsTerm(func=core.base_ang_vel, noise=Noise(n_min=-0.2, n_max=0.2), history_length=3)
        tilt = ObsTerm(func=core.projected_gravity, noise=Noise(n_min=-0.05, n_max=0.05), history_length=3)
        command = ObsTerm(func=core.generated_commands, params=COMMAND)
        joint_pos = ObsTerm(func=core.joint_pos_rel, noise=Noise(n_min=-0.02, n_max=0.02), history_length=3)
        joint_vel = ObsTerm(func=core.joint_vel_rel, noise=Noise(n_min=-1.0, n_max=1.0), scale=0.1, history_length=3)
        actions = ObsTerm(func=core.last_action, history_length=2)
        height_scan = ObsTerm(
            func=core.height_scan,
            params={"sensor_cfg": SceneEntityCfg("height_scanner")},
            noise=Noise(n_min=-0.03, n_max=0.03),
            clip=(-1.0, 1.0),
        )

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    @configclass
    class CriticCfg(ObsGroup):
        """What only the simulator knows. It helps during training and is not needed on the robot."""

        walking_speed = ObsTerm(func=core.base_lin_vel)
        turning = ObsTerm(func=core.base_ang_vel)
        tilt = ObsTerm(func=core.projected_gravity)
        command = ObsTerm(func=core.generated_commands, params=COMMAND)
        joint_pos = ObsTerm(func=core.joint_pos_rel)
        joint_vel = ObsTerm(func=core.joint_vel_rel, scale=0.1)
        actions = ObsTerm(func=core.last_action)
        height_scan = ObsTerm(
            func=core.height_scan, params={"sensor_cfg": SceneEntityCfg("height_scanner")}, clip=(-1.0, 1.0)
        )

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy = PolicyCfg()
    critic = CriticCfg()


@configclass
class EventsCfg:
    """Everything that the design only estimates, or that differs from day to day, is random in training."""

    friction = EventTerm(
        func=core.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.5, 1.25),
            "dynamic_friction_range": (0.4, 1.0),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
        },
    )
    trunk_mass = EventTerm(
        func=core.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            "mass_distribution_params": (0.9, 1.1),
            "operation": "scale",
        },
    )
    balance = EventTerm(
        func=core.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            "com_range": {"x": (-0.02, 0.02), "y": (-0.02, 0.02), "z": (-0.02, 0.02)},
        },
    )
    load = EventTerm(
        func=core.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_hand"),
            "mass_distribution_params": (0.0, 1.5),
            "operation": "add",
        },
    )
    gains = EventTerm(
        func=core.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "stiffness_distribution_params": (0.85, 1.15),
            "damping_distribution_params": (0.85, 1.15),
            "operation": "scale",
        },
    )
    gearboxes = EventTerm(
        func=core.randomize_joint_parameters,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "friction_distribution_params": (0.5, 1.8),
            "armature_distribution_params": (0.7, 1.3),
            "operation": "scale",
        },
    )
    place = EventTerm(
        func=core.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.1, 0.1), "y": (-0.1, 0.1), "yaw": (-math.pi, math.pi)},
            "velocity_range": {"x": (-0.2, 0.2), "y": (-0.2, 0.2), "yaw": (-0.3, 0.3)},
        },
    )
    joints = EventTerm(
        func=core.reset_joints_by_offset,
        mode="reset",
        params={"position_range": (-0.08, 0.08), "velocity_range": (0.0, 0.0)},
    )
    shoves = EventTerm(
        func=core.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(6.0, 10.0),
        params={"velocity_range": {"x": (-0.4, 0.4), "y": (-0.4, 0.4), "yaw": (-0.4, 0.4)}},
    )


@configclass
class RewardsCfg:
    speed = RewTerm(func=walking.track_lin_vel_xy_yaw_frame_exp, weight=2.0, params=COMMAND | {"std": 0.25})
    turning = RewTerm(func=walking.track_ang_vel_z_world_exp, weight=1.0, params=COMMAND | {"std": 0.5})
    fall = RewTerm(func=core.is_terminated, weight=-200.0)
    level = RewTerm(func=core.flat_orientation_l2, weight=-1.0)
    rocking = RewTerm(func=core.ang_vel_xy_l2, weight=-0.05)
    heat = RewTerm(func=mdp.motor_heat, weight=-0.02, params={"robot": "", "joints": []})
    jerks = RewTerm(
        func=core.joint_acc_l2, weight=-1.25e-7, params={"asset_cfg": SceneEntityCfg("robot", joint_names=[])}
    )
    chatter = RewTerm(func=core.action_rate_l2, weight=-0.005)
    joint_ends = RewTerm(func=core.joint_pos_limits, weight=-1.0)
    slipping = RewTerm(
        func=walking.feet_slide,
        weight=-0.25,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET),
            "asset_cfg": SceneEntityCfg("robot", body_names=FEET),
        },
    )
    risers = RewTerm(
        func=mdp.feet_hit_risers,
        weight=-0.5,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET)},
    )
    # Landings harder than this eat into the strength that the printed parts have in reserve.
    hard_landings = RewTerm(
        func=core.contact_forces,
        weight=-2.0e-3,
        params={"threshold": 300.0, "sensor_cfg": SceneEntityCfg("contact_forces", body_names=FEET)},
    )
    knocks = RewTerm(
        func=core.undesired_contacts,
        weight=-1.0,
        params={
            "threshold": 1.0,
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=[".*_thigh", ".*_shin", ".*_upper_arm", ".*_forearm", ".*_hand"]
            ),
        },
    )
    steps = None  # each robot has its own reward for lifting its feet


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=core.time_out, time_out=True)
    fallen = DoneTerm(
        func=core.illegal_contact,
        params={"threshold": 1.0, "sensor_cfg": SceneEntityCfg("contact_forces", body_names=["base", "head"])},
    )
    tipped = DoneTerm(func=core.bad_orientation, params={"limit_angle": 1.0})


@configclass
class CurriculumCfg:
    stairs = CurrTerm(func=mdp.terrain_level_by_distance)


@configclass
class StairsEnvCfg(ManagerBasedRLEnvCfg):
    """Walk on every kind of stairs at once, from low steps to 23 cm ones as the robot improves."""

    sim = SimulationCfg(dt=0.005, render_interval=4, physics=RoughPhysicsCfg(), use_newton_actuators=True)
    decimation = 4  # the policy runs at 50 Hz
    episode_length_s = 20.0
    scene = SceneCfg(num_envs=4096, env_spacing=2.5)
    observations = ObservationsCfg()
    actions = ActionsCfg()
    commands = CommandsCfg()
    events = EventsCfg()
    rewards = RewardsCfg()
    terminations = TerminationsCfg()
    curriculum = CurriculumCfg()

    robot_name = ""
    leg_joints = []

    def __post_init__(self):
        self.sim.physics_material = self.scene.terrain.physics_material
        self.actions.legs.joint_names = self.leg_joints
        self.rewards.heat.params = {"robot": self.robot_name, "joints": self.leg_joints}
        self.rewards.jerks.params = {"asset_cfg": SceneEntityCfg("robot", joint_names=self.leg_joints)}
        moving = self.leg_joints + ARMS
        for group in (self.observations.policy, self.observations.critic):
            group.joint_pos.params = {"asset_cfg": SceneEntityCfg("robot", joint_names=moving)}
            group.joint_vel.params = {"asset_cfg": SceneEntityCfg("robot", joint_names=self.leg_joints)}

    def play_mode(self):
        """Fewer robots, no sensor noise and no shoves, to watch a trained policy."""
        super().play_mode()
        self.scene.num_envs = 32
        self.observations.policy.enable_corruption = False
        self.events.shoves = None


def make_flat(cfg):
    """The same robot on a plain floor, without the map of the stairs."""
    cfg.scene.terrain.terrain_generator = FLAT_TERRAIN
    cfg.scene.terrain.max_init_terrain_level = None
    cfg.scene.height_scanner = None
    cfg.observations.policy.height_scan = None
    cfg.observations.critic.height_scan = None
    cfg.curriculum.stairs = None
    cfg.rewards.risers = None


def make_exam(cfg, kind, up):
    """One staircase at full height, straight on, at a steady speed. Shoves and random loads stay on."""
    cfg.scene.terrain.terrain_generator = exam_terrain(kind, up)
    cfg.scene.terrain.max_init_terrain_level = None
    cfg.curriculum.stairs = None
    command = cfg.commands.base_velocity
    command.ranges.lin_vel_x, command.ranges.lin_vel_y = (0.35, 0.35), (0.0, 0.0)
    command.ranges.heading, command.rel_standing_envs = (0.0, 0.0), 0.0
    command.resampling_time_range = (1000.0, 1000.0)
    cfg.events.place.params["pose_range"]["yaw"] = (-0.2, 0.2)
    cfg.episode_length_s = 30.0
    cfg.terminations.finished = DoneTerm(func=mdp.flight_finished, time_out=True, params={"distance": 3.6})
