"""What these tasks need beyond Isaac Lab's own terms: slow commands that follow winding stairs, arms that move by
themselves, late motor commands, and rewards for cool motors and clean steps."""

from __future__ import annotations

import math
from collections.abc import Sequence

import isaaclab.utils.math as math_utils
import torch
from isaaclab.envs import mdp as core
from isaaclab.managers import ActionTerm, ActionTermCfg, ManagerTermBase, SceneEntityCfg
from isaaclab.utils import configclass

from ..robots import push_rods, rated_torques
from .terrains import columns_of, winding_names

# ---- Commands ----


class StairCommand(core.UniformVelocityCommand):
    """Isaac Lab's velocity command, which on winding stairs also leads the robot round them.

    It adds up how far each robot was asked to walk and how far it got, for the curriculum.
    """

    cfg: StairCommandCfg

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.asked, self.walked = (torch.zeros(self.num_envs, device=self.device) for _ in range(2))
        self._way = torch.ones(self.num_envs, device=self.device)  # +1 anticlockwise, -1 clockwise
        self._winds = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._speed = torch.zeros(self.num_envs, device=self.device)
        terrain = env.scene.terrain
        generator = terrain.cfg.terrain_generator
        if terrain.cfg.terrain_type == "generator" and winding_names(generator):
            columns = torch.tensor(columns_of(generator, winding_names(generator)), device=self.device)
            self._winds = columns[terrain.terrain_types]
            stairs = generator.sub_terrains[winding_names(generator)[0]]
            self._radius = stairs.walking_radius
            angle = math.radians(30)  # the origin's direction from the middle of the ring
            offset = [self._radius * math.cos(angle), self._radius * math.sin(angle)]
            self._to_origin = torch.tensor(offset, device=self.device)

    def reset(self, env_ids: Sequence[int] | None = None):
        extras = super().reset(env_ids)
        rows = slice(None) if env_ids is None else env_ids
        self.asked[rows] = 0.0
        self.walked[rows] = 0.0
        return extras

    def _update_metrics(self):
        super()._update_metrics()
        command = self.vel_command_b[:, :2]
        speed = command.norm(dim=1)
        along = (self.robot.data.root_lin_vel_b.torch[:, :2] * command).sum(dim=1) / speed.clamp(min=1e-3)
        self.asked += speed * self._env.step_dt
        self.walked += along * self._env.step_dt

    def _resample_command(self, env_ids):
        super()._resample_command(env_ids)
        self._way[env_ids] = torch.sign(torch.rand_like(self._way[env_ids]) - 0.5)
        self._speed[env_ids] = self.vel_command_b[env_ids, 0].abs().clamp(min=0.15)

    def _update_command(self):
        super()._update_command()
        if not self._winds.any():
            return
        rows = self._winds & ~self.is_standing_env
        centre = self._env.scene.env_origins[:, :2] - self._to_origin
        out = self.robot.data.root_pos_w.torch[:, :2] - centre
        radius = out.norm(dim=1).clamp(min=0.3)
        heading = torch.atan2(out[:, 1], out[:, 0]) + self._way * math.pi / 2
        error = math_utils.wrap_to_pi(heading - self.robot.data.heading_w.torch)
        turn = self.cfg.ranges.ang_vel_z[1]
        # Slow enough that the turn stays within the robot's range, and only once it faces the right way.
        speed = torch.minimum(self._speed, 0.8 * turn * radius) * torch.cos(error).clamp(min=0.0)
        self.vel_command_b[rows, 0] = speed[rows]
        self.vel_command_b[rows, 1] = (0.5 * self._way * (radius - self._radius)).clamp(-0.1, 0.1)[rows]
        self.vel_command_b[rows, 2] = (self._way * speed / radius + error).clamp(-turn, turn)[rows]


@configclass
class StairCommandCfg(core.UniformVelocityCommandCfg):
    class_type: type = StairCommand


# ---- Curriculum ----


def terrain_level_by_distance(env, env_ids, command_name="base_velocity"):
    """Harder stairs for a robot that walked most of what it was asked to, easier ones if it managed little of it."""
    terrain, command = env.scene.terrain, env.command_manager.get_term(command_name)
    seconds = env.episode_length_buf[env_ids].clamp(min=1)
    whole = command.asked[env_ids] * env.max_episode_length / seconds  # what a whole episode would have asked
    share = command.walked[env_ids] / whole.clamp(min=1e-3)
    counts = whole > 1.0
    terrain.update_env_origins(env_ids, counts & (share > 0.7), counts & (share < 0.4))
    return terrain.terrain_levels.float().mean()


# ---- Actions ----


class LateJointPositionAction(core.JointPositionAction):
    """Joint targets that reach the motors a random 0 to `latest` physics steps late, as over a CAN bus."""

    is_graphable = False
    cfg: LateJointPositionActionCfg

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._late = torch.zeros(self.num_envs, 1, dtype=torch.long, device=self.device)
        self._previous = self._asset.data.default_joint_pos.torch[:, self._joint_ids].clone()
        self._tick = 0

    def reset(self, env_ids=None):
        super().reset(env_ids)
        rows = slice(None) if env_ids is None else env_ids
        self._late[rows] = torch.randint_like(self._late[rows], self.cfg.latest + 1)
        self._previous[rows] = self._asset.data.default_joint_pos.torch[rows][:, self._joint_ids]

    def process_actions(self, actions):
        if self._tick:
            self._previous[:] = self.processed_actions
        super().process_actions(actions)
        self._tick = 0

    def apply_actions(self):
        target = torch.where(self._tick < self._late, self._previous, self.processed_actions)
        self._asset.set_joint_position_target_index(target=target, joint_ids=self._joint_ids)
        self._tick += 1


@configclass
class LateJointPositionActionCfg(core.JointPositionActionCfg):
    class_type: type = LateJointPositionAction
    latest: int = 2


class MovingArms(ActionTerm):
    """Arms that wander between random poses. The legs have to cope with whatever the arms do.

    It takes no actions from the policy. On the real robot, the arms' own controller takes its place.
    """

    cfg: MovingArmsCfg

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._joints, names = self._asset.find_joints(list(cfg.ranges), preserve_order=True)
        limits = [next(span for pattern, span in cfg.ranges.items() if _fits(pattern, name)) for name in names]
        self._low, self._high = torch.tensor(limits, device=self.device).T
        self._now = self._asset.data.default_joint_pos.torch[:, self._joints].clone()
        self._goal = self._now.clone()
        self._left = torch.zeros(self.num_envs, device=self.device)
        self._none = torch.zeros(self.num_envs, 0, device=self.device)

    @property
    def action_dim(self):
        return 0

    @property
    def raw_actions(self):
        return self._none

    @property
    def processed_actions(self):
        return self._none

    def reset(self, env_ids=None):
        rows = slice(None) if env_ids is None else env_ids
        self._now[rows] = self._asset.data.default_joint_pos.torch[rows][:, self._joints]
        self._left[rows] = 0.0

    def process_actions(self, actions):
        step = self._env.step_dt
        self._left -= step
        new = self._left <= 0
        if new.any():
            count = int(new.sum())
            share = torch.rand(count, len(self._joints), device=self.device)
            self._goal[new] = self._low + share * (self._high - self._low)
            self._left[new] = 2.0 + 4.0 * torch.rand(count, device=self.device)
        self._now += (self._goal - self._now).clamp(-self.cfg.speed * step, self.cfg.speed * step)

    def apply_actions(self):
        self._asset.set_joint_position_target_index(target=self._now, joint_ids=self._joints)


def _fits(pattern, name):
    import re

    return re.fullmatch(pattern, name) is not None


@configclass
class MovingArmsCfg(ActionTermCfg):
    class_type: type = MovingArms
    speed: float = 1.0  # rad/s
    ranges: dict[str, tuple[float, float]] = {
        ".*_shoulder_pitch": (-1.2, 0.3),
        "l_shoulder_roll": (0.05, 0.6),
        "r_shoulder_roll": (-0.6, -0.05),
        ".*_shoulder_yaw": (-0.4, 0.4),
        ".*_elbow": (-1.9, -0.3),
    }


# ---- Rewards ----


class motor_heat(ManagerTermBase):
    """Sum over the motors of (torque / continuous torque) squared. At 1.0 a motor runs as hot as its maker allows."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._asset = env.scene["robot"]
        rated = rated_torques(cfg.params["robot"])
        joints, names = self._asset.find_joints(cfg.params["joints"])
        self._joints = joints
        self._rated = torch.tensor([rated[name] for name in names], device=env.device)

    def __call__(self, env, robot, joints):
        torque = self._asset.actuators.applied_effort.torch[:, self._joints]
        return (torque / self._rated).square().sum(dim=1)


class rods_beyond_travel(ManagerTermBase):
    """How far Strider's ankles go past what their push-rods can reach, squared and summed over both feet.

    Two rods move each foot, so a foot that points far up or down can't tilt sideways as well. The simulation has a
    separate joint for each direction and would allow it.
    """

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._asset = env.scene["robot"]
        self._pitch = self._asset.find_joints(["l_ankle", "r_ankle"], preserve_order=True)[0]
        self._roll = self._asset.find_joints(["l_ankle_roll", "r_ankle_roll"], preserve_order=True)[0]
        self._rods = push_rods()

    def __call__(self, env, margin):
        angles, rods = self._asset.data.joint_pos.torch, self._rods
        used = rods["pitch"] * torch.sin(angles[:, self._pitch] + rods["level"]).abs()
        used = used + rods["roll"] * torch.sin(angles[:, self._roll]).abs()
        return (used - rods["travel"] + margin).clamp(min=0.0).square().sum(dim=1)


def feet_hit_risers(env, sensor_cfg: SceneEntityCfg):
    """How many feet push much harder sideways than down, as a toe does when it runs into a riser."""
    force = env.scene.sensors[sensor_cfg.name].data.net_forces_w.torch[:, sensor_cfg.body_ids]
    return (force[..., :2].norm(dim=-1) > 3.0 * force[..., 2].abs() + 5.0).float().sum(dim=1)


def feet_too_close(env, least, sideways, asset_cfg: SceneEntityCfg):
    """How far feet come closer together than `least` metres, summed over all pairs, as a share of `least`.

    The simulated legs pass through each other, which real ones can't. sideways: count only the distance across.
    """
    robot = env.scene[asset_cfg.name]
    feet = robot.data.body_link_pos_w.torch[:, asset_cfg.body_ids, :2]
    first, second = torch.triu_indices(feet.shape[1], feet.shape[1], offset=1, device=feet.device)
    between = feet[:, first] - feet[:, second]
    if sideways:
        heading = robot.data.heading_w.torch[:, None]
        distance = (between[..., 1] * torch.cos(heading) - between[..., 0] * torch.sin(heading)).abs()
    else:
        distance = between.norm(dim=-1)
    return (1.0 - distance / least).clamp(min=0.0).sum(dim=1)


# ---- Terminations ----


def flight_finished(env, distance, command_name="base_velocity"):
    """The robot has walked this far, in metres, since the episode began."""
    return env.command_manager.get_term(command_name).walked > distance
