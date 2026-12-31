"""Slow stair climbs with a load in both hands, for Strider 3 and Centaur 2.

One simple controller drives both robots. A plan places every foot and moves the centre of mass over the feet
that stay down, stiff joints follow the plan, and the ground forces are adjusted to pull the centre of mass
back onto it. Landing feet feel for their tread. The controller knows where the robot is on the stairs, which a
real robot has to work out from its cameras. Nothing is learned, so this shows how much room each body leaves a
simple controller. It says little about the speed either robot could reach. Going down is the same plan played
backwards, facing uphill.

    python climb.py                             the quoted results
    python climb.py strider                     the same for one robot
    python climb.py centaur steep down 40 2 12  12 random flights of one case: 40 N shove, 2 kg load
"""

import multiprocessing as mp
import os
import re
import sys
from dataclasses import dataclass, replace
from typing import NamedTuple

import mujoco
import numpy as np
from robots import LEGS, CentaurSpec, StriderSpec, ankle_tilt, centaur, strider
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares, linprog

GRAVITY = 9.81
CONTROL_STEP = 0.008  # seconds
LEG_JOINT = re.compile("hip|knee|ankle")
LOST = 0.16  # metres the centre of mass may stray from the plan before a run counts as a fall

PRESS = 0.004  # metres every foot is asked to go below its tread, so that a landing foot is sure to touch
SEARCH = 0.05  # m/s at which a landing foot that feels nothing goes on down
FOLLOW = 0.06  # share per control step at which the plan accepts the height a foot has found
LEARN = 3.0, 0.4  # seconds that the controller takes to learn where its weight really is, walking and standing still
PATIENCE = 2.0  # seconds that a foot waits at most until the robot is steady
HANDOVER = 0.06  # share per control step at which a leg switches between following the stairs and the trunk
SIDEWAYS = 0.1  # how freely a foot takes sideways force, compared with weight. Low, so that no foot slides

# name: rise, going (metres), number of straight steps before a quarter turn of three winders (None = straight)
STAIRS = {
    "standard": (0.200, 0.240, None),
    "tall": (0.220, 0.245, None),
    "steep": (0.230, 0.210, None),
    "shallow": (0.150, 0.300, None),
    "turning": (0.200, 0.240, 4),
}
STEPS = 13


def smooth(t):
    t = min(max(t, 0.0), 1.0)
    return t**3 * (10 - 15 * t + 6 * t * t)


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class Staircase:
    """Treads are numbered from 1, with 0 the floor and `steps` the landing.

    Positions are given as distance along the centre line plus an offset to its left. On the winders the robot
    keeps `keep_out` metres to the outside, where the treads are deeper.
    """

    WINDERS = 3
    NEWEL = 0.095  # inner radius that leaves 50 mm of going at the narrow end of a 30 degree winder

    def __init__(self, rise, going, turn_after=None, steps=STEPS, width=0.80, keep_out=0.0, walls=False):
        self.rise, self.going, self.turn_after, self.steps = rise, going, turn_after, steps
        self.width, self.keep_out, self.walls = width, keep_out, walls
        self.radius = self.NEWEL + width / 2
        self.arc = np.pi / 2 * self.radius
        self.turn_start = None if turn_after is None else turn_after * going
        numbers = np.arange(1, steps + 1)
        self.edges = np.array([self._nosing(number) for number in numbers]), numbers * rise  # along the way, and up

    def height(self, tread):
        return tread * self.rise

    def _nosing(self, tread):
        straight = (tread - 1) * self.going
        if self.turn_after is None or tread <= self.turn_after + 1:
            return straight
        winder = tread - self.turn_after - 1
        if winder <= self.WINDERS:
            return self.turn_start + self.arc * winder / self.WINDERS
        return self.turn_start + self.arc + (winder - self.WINDERS) * self.going

    def tread(self, number):
        """Where a tread starts and ends along the centre line."""
        start = self._nosing(number) if number > 0 else -9.0
        return start, (self._nosing(number + 1) if number < self.steps else 99.0)

    def _lane(self, along, offset):
        if self.turn_after is None:
            return offset
        ramp, start = 2 * self.going, self.turn_start
        share = np.interp(along, [start - ramp, start, start + self.arc, start + self.arc + ramp], [0, 1, 1, 0])
        return offset - self.keep_out * share

    def point(self, along, offset):
        """Position on the plan view and the direction of travel there."""
        offset = self._lane(along, offset)
        if self.turn_after is None or along <= self.turn_start:
            return np.array([along, offset]), 0.0
        past = along - self.turn_start
        centre = np.array([self.turn_start, self.radius])
        if past <= self.arc:
            angle = past / self.radius
            return centre + (self.radius - offset) * np.array([np.sin(angle), -np.cos(angle)]), angle
        return centre + [self.radius - offset, past - self.arc], np.pi / 2

    def seen_from_the_side(self, points):
        """Distance along the centre line and height of points in space, and the scale of that distance there."""
        x, y, z = points[..., 0], points[..., 1], points[..., 2]
        if self.turn_after is None:
            return x, z, 1.0
        ahead, aside = x - self.turn_start, self.radius - y
        past = np.where(ahead < 0, ahead, np.arctan2(ahead, np.maximum(aside, 1e-9)) * self.radius)
        beyond = aside < 0
        along = self.turn_start + np.where(beyond, self.arc - aside, past)
        turning = (ahead > 0) & ~beyond
        return along, z, np.where(turning, np.hypot(ahead, aside) / self.radius, 1.0)[..., None]

    def over_tread(self, points):
        """Height of points in space above the tread, floor or landing under them."""
        along, height, _ = self.seen_from_the_side(points)
        return height - self.height(np.searchsorted(self.edges[0], along))

    def clearance(self, start, end):
        """Distance from the lines between these points to the nearest step edge."""
        (a, bottom, scale), (b, top, _) = self.seen_from_the_side(start), self.seen_from_the_side(end)
        along, height = self.edges
        a, b = (a[..., None] - along) * scale, (b[..., None] - along) * scale
        bottom, top = bottom[..., None] - height, top[..., None] - height
        run, climb = b - a, top - bottom
        share = np.clip(-(a * run + bottom * climb) / np.maximum(run**2 + climb**2, 1e-12), 0, 1)
        return np.hypot(a + share * run, bottom + share * climb).min(-1)

    def slope(self, along):
        """Height of the slope that rests on the step edges."""
        edges, heights = self.edges
        return np.interp(along, np.r_[edges[0] - self.going, edges], np.r_[0, heights])

    def above(self, points):
        """Distance of points in space from that slope."""
        along, height, _ = self.seen_from_the_side(points)
        return (height - self.slope(along)) * self.going / np.hypot(self.going, self.rise)

    def stretch(self, along, offset):
        """Metres walked at this offset for each metre of centre line."""
        if self.turn_after is None or not self.turn_start < along <= self.turn_start + self.arc:
            return 1.0
        return (self.radius - self._lane(along, offset)) / self.radius

    def xml(self):
        """World geometry and mesh assets."""
        colour, half = 'rgba="0.72 0.62 0.50 1"', self.width / 2
        geoms = ['<geom name="floor" type="plane" size="6 6 0.1" rgba="0.80 0.82 0.85 1"/>']
        assets = []

        def block(number, x, y, half_x, half_y):
            z = self.height(number) / 2
            size = f"{half_x} {half_y} {z}"
            geoms.append(f'<geom name="tread{number}" type="box" pos="{x} {y} {z}" size="{size}" {colour}/>')

        straight = self.steps - 1 if self.turn_after is None else self.turn_after
        for number in range(1, straight + 1):
            block(number, (number - 0.5) * self.going, 0, self.going / 2, half)
        if self.turn_after is None:
            block(self.steps, straight * self.going + 0.8, 0, 0.8, half)
        else:
            centre = np.array([self.turn_start, self.radius])
            for i in range(self.WINDERS):
                number = self.turn_after + 1 + i
                angles = np.linspace(i, i + 1, 5) * np.pi / 2 / self.WINDERS
                corners = [
                    centre + r * np.array([np.sin(a), -np.cos(a)])
                    for a in angles
                    for r in (self.NEWEL, self.NEWEL + self.width)
                ]
                points = " ".join(f"{x:.5f} {y:.5f} {z:.5f}" for x, y in corners for z in (0, self.height(number)))
                assets.append(f'<mesh name="winder{number}" vertex="{points}"/>')
                geoms.append(f'<geom name="tread{number}" type="mesh" mesh="winder{number}" {colour}/>')
            x, first = self.turn_start + self.radius, self.turn_after + 1 + self.WINDERS
            for number in range(first, self.steps):
                block(number, x, self.radius + (number - first + 0.5) * self.going, half, self.going / 2)
            block(self.steps, x, self.radius + (self.steps - first) * self.going + 0.8, half, 0.8)
        if self.walls:
            length = self.steps * self.going
            for y in (half + 0.02, -half - 0.02):
                size = f"{length / 2 + 2} 0.02 2.5"
                geoms.append(f'<geom type="box" pos="{length / 2} {y} 2" size="{size}" rgba="0.9 0.9 0.92 0"/>')
        return "\n".join(geoms), f"<asset>{''.join(assets)}</asset>" if assets else ""


def build(xml, stairs, load=2.0, friction=0.7):
    """Robot on a staircase, holding half the load (kg) in each hand. Robot parts do not collide with each other."""
    world, assets = stairs.xml()
    model = mujoco.MjModel.from_xml_string(xml.replace("<worldbody>", f"{assets}<worldbody>\n{world}", 1))
    fixed = model.geom_bodyid == 0
    model.geom_contype[:], model.geom_conaffinity[:] = np.where(fixed, 2, 1), np.where(fixed, 1, 2)
    model.geom_friction[:] = np.where(fixed[:, None], (friction, 0.005, 0.0001), (0.01, 0.005, 0.0001))
    for name in ("l_hand", "r_hand"):
        hand, extra = model.body(name).id, load / 2
        mass = model.body_mass[hand]
        model.body_ipos[hand] = (mass * model.body_ipos[hand] + extra * np.array([0, 0, -0.10])) / (mass + extra)
        model.body_mass[hand] = mass + extra
    mujoco.mj_setConst(model, mujoco.MjData(model))
    return model


class Key(NamedTuple):
    """Body posture at the start or end of a phase."""

    com: np.ndarray  # centre of mass, plan view
    height: float  # of the hips or trunk
    yaw: float
    pitch: float


class Phase(NamedTuple):
    kind: str  # stand, shift (all feet down, weight moving) or swing (one foot moving)
    duration: float
    start: Key
    end: Key
    feet: dict
    mover: str | None = None
    target: object = None
    climbing: bool = False  # the moving foot starts below the other one
    landed: str | None = None  # the foot that has just touched down, loaded gradually


class Climber:
    """Shared controller. A subclass supplies the plan, the joint angles for a posture and the contact points."""

    FEET = ()
    IN_AIR, SOFT = 0.75, 0.25  # stiffness of a leg in the air, and of one on the stairs that carries no weight yet
    EARLY = 0.3  # share of weight that a foot may take when it lands before its time
    RISEN = 1.0  # share of a swing after which the hips have their new height
    STEADY = 0.012  # metres of sway, speed included, below which a foot may lift
    BALANCE = 30.0, 9.0  # pull on the centre of mass: 1/s2 and 1/s
    UPRIGHT = 60.0, 10.0  # N.m/rad and N.m.s/rad on the trunk

    def __init__(self, spec, gait, stairs, load=2.0, foothold_error=(0.0, 0.0), seed=0):
        self.stairs, self.foothold_error, self.rng = stairs, foothold_error, np.random.default_rng(seed)
        self.spec, self.gait = spec, gait
        self.xml, builder = self.ROBOT(spec)
        self.drives = builder.drives
        self.model = build(self.xml, stairs, load)  # what the controller believes
        self.data, self._scratch = mujoco.MjData(self.model), mujoco.MjData(self.model)
        self.joints = list(self.drives)
        ids = [self.model.joint(joint).id for joint in self.joints]
        self.dofs, self.addresses = self.model.jnt_dofadr[ids], self.model.jnt_qposadr[ids]
        self.address = dict(zip(self.joints, self.addresses))
        self.lowest, self.highest = (self.model.jnt_range[ids] + np.radians([1, -1])).T
        self.peak, self.most, self.free = np.array(
            [(drive.peak, drive.most, drive.speed) for drive in self.drives.values()]
        ).T
        self.stiffness, self.damping = np.array([self.gains(joint) for joint in self.joints]).T
        self.legs = {
            foot: [i for i, joint in enumerate(self.joints) if joint.startswith(f"{foot}_") and LEG_JOINT.search(joint)]
            for foot in self.FEET
        }
        self.foot_of = {self.model.body(self.contacts(foot)[0][0]).id: foot for foot in self.FEET}
        self.soles = [site for foot in self.FEET for _, site in self.contacts(foot)]
        self.mass = float(self.model.body_subtreemass[1])
        self.under = np.zeros(3)  # from where a foot touches the ground up to its site
        self.bias = np.zeros(2)  # where the centre of mass really is, seen from where the model has it
        self.felt = np.zeros(2)  # the same as the feet feel it, less steady
        self.sway = 0.0  # how far the robot would end up off the plan if nothing stopped it, metres
        self.drag = 1.0  # what the gearboxes really have, as a share of what drives says
        self.base = np.zeros(3)

    def prepare(self, model):
        """Rotor inertia, gearbox drag and the position loop inside every motor.

        A real motor runs that loop far faster than this simulation steps, so its damping is solved implicitly.
        """
        model.dof_armature[self.dofs] = [drive.inertia for drive in self.drives.values()]
        model.dof_frictionloss[self.dofs] = [drive.drag for drive in self.drives.values()]
        model.dof_damping[self.dofs] = 0.05
        model.actuator_biastype[:] = mujoco.mjtBias.mjBIAS_AFFINE
        model.actuator_biasprm[:, 2] = -self.damping
        model.actuator_ctrllimited[:], model.actuator_forcelimited[:] = 0, 1
        model.actuator_forcerange[:] = np.c_[-self.most, self.most]
        return model

    def limit(self, torque, speed):
        """The driver's limit, or what the motor can give: its peak up to half the no-load speed, then less and less."""
        able = self.peak * np.where(torque * speed > 0, np.clip(2 - 2 * np.abs(speed) / self.free, 0, 1), 1)
        most = np.minimum(able, self.most)
        return np.clip(torque, -most, most)

    def centre_of_mass(self, qpos):
        self._scratch.qpos[:] = qpos
        mujoco.mj_kinematics(self.model, self._scratch)
        mujoco.mj_comPos(self.model, self._scratch)
        return self._scratch.subtree_com[1] + np.r_[self.bias, 0]

    def solve(self, key, feet):
        """Joint angles that put the centre of mass over key.com with the feet where they are wanted."""
        self.base[2] = key.height
        rotation = rot_z(key.yaw) @ rot_y(key.pitch)
        for _ in range(12):
            qpos = np.zeros(self.model.nq)
            qpos[:3] = self.base
            mujoco.mju_mat2Quat(qpos[3:7], rotation.ravel())
            for joint, angle in self.joint_angles(self.base, rotation, key.pitch, feet).items():
                qpos[self.address[joint]] = angle
            self.within_reach(qpos)
            centre = self.centre_of_mass(qpos)
            miss = key.com - centre[:2]
            if np.abs(miss).max() < 1e-7:
                break
            self.base[:2] += miss
        return qpos, centre, rotation

    def within_reach(self, qpos):
        """Hold a planned posture inside the joints' travel."""
        qpos[self.addresses] = np.clip(qpos[self.addresses], self.lowest, self.highest)

    def move_stops(self, model, data):
        """Joint stops that depend on other joints. Most robots have none."""

    def posture(self, phase, u, offsets=None):
        """Target joint angles, centre of mass, trunk rotation, share of weight per foot and feet at u = 0..1.

        offsets: how far each foot really is from its planned place. The weight moves with the feet that carry it.
        """
        a = smooth(u)
        key = Key(*(start * (1 - a) + end * a for start, end in zip(phase.start, phase.end)))
        if phase.kind == "swing":
            a = smooth(u / self.RISEN)
            key = key._replace(height=phase.start.height * (1 - a) + phase.end.height * a)
        feet = self.feet(phase, u)
        weights = dict.fromkeys(feet, 1.0)
        if phase.landed:
            weights[phase.landed] = max(smooth(u / 0.3), 0.02)
        if phase.mover:
            weights[phase.mover] = max(1 - smooth(u), 1e-3) if phase.kind == "shift" else 0.0
        if offsets:
            feet = {foot: self.moved(spot, offsets[foot]) for foot, spot in feet.items()}
            shift = sum(weights[foot] * offsets[foot] for foot in feet) / sum(weights.values())
            key = key._replace(com=key.com + shift[:2], height=key.height + shift[2])
        return *self.solve(key, feet), weights, feet

    def follow_stairs(self, share, phase, passed, landing):
        """Update how much each leg follows the stairs (1) and not the trunk (0): in the air and just after landing."""
        for foot in share:
            aim = 0.0
            if foot == landing:
                aim = 1.0 if phase.kind == "swing" else 1 - smooth((passed - 0.3) / 0.5)
            share[foot] += float(np.clip(aim - share[foot], -HANDOVER, HANDOVER))

    def correction(self, data, qpos, feet, share):
        """Extra joint angles that bring a foot to its place on the stairs when the trunk is off the plan."""
        extra = np.zeros(self.model.nq)
        if not any(share.values()):
            return extra
        angles = self.joint_angles(data.qpos[:3], data.xmat[1].reshape(3, 3), 0.0, feet)
        for foot, leg in self.legs.items():
            for i in leg:
                gap = angles[self.joints[i]] - qpos[self.addresses[i]]
                extra[self.addresses[i]] = share[foot] * np.clip(gap, -0.3, 0.3)
        return extra

    def standing(self, model, data, still):
        """Feet that press on something level. still: whether the robot only stands there.

        The feet also show where the weight really is: on average, right above their centre of pressure.
        """
        force, feet, points, loads = np.zeros(6), set(), [], []
        for i in range(data.ncon):
            if abs(data.contact[i].frame[2]) < 0.7:
                continue
            mujoco.mj_contactForce(model, data, i, force)
            bodies = model.geom_bodyid[data.contact[i].geom]
            points.append(data.contact[i].pos[:2].copy())
            loads.append(force[0])
            if force[0] > 5:
                feet.add(self.foot_of.get(int(max(bodies))))
        if sum(loads) > 0.5 * GRAVITY * self.mass:
            pressure = np.average(points, axis=0, weights=loads)
            self.felt += (pressure - self.data.subtree_com[1][:2] - self.felt) * CONTROL_STEP / 0.4
            self.bias += np.clip(self.felt - self.bias, -0.05, 0.05) * CONTROL_STEP / LEARN[still]
        return feet

    def feel(self, data, phase, passed, landing, leaving, touching, feet, offsets):
        """Learn from touch how high a tread is. A landing foot goes on down until it meets its tread.

        A foot about to leave accepts the height it has, so that it stops pushing. passed: share of the phase done.
        """
        swinging = phase.kind == "swing"
        if swinging and passed < 0.5:
            offsets[landing] = offsets[landing] * (1 - FOLLOW)
            return
        foot = landing if passed < 0.5 or swinging else leaving if passed > 0.7 else None
        if foot is None:
            return
        above = (self.where(data, foot) - self.place(feet[foot]))[2]  # the foot, compared with where it should be
        if foot in touching:
            offsets[foot] = offsets[foot] + [0, 0, FOLLOW * above]
        elif foot == landing and not swinging and above < 2 * PRESS:
            offsets[foot] = offsets[foot] - [0, 0, SEARCH * CONTROL_STEP]

    def feedforward(self, truth, weights, com, velocity, acceleration, rotation):
        """Joint torques for the planned motion, with ground forces that also pull the robot back to the plan."""
        model, data = self.model, self.data
        data.qpos[:], data.qvel[:], data.qacc[:] = truth.qpos, truth.qvel, acceleration
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_comVel(model, data)
        needed = np.zeros(model.nv)
        mujoco.mj_rne(model, data, 1, needed)
        mujoco.mj_subtreeVel(model, data)
        centre, moving = data.subtree_com[1] + np.r_[self.bias, 0], data.subtree_linvel[1]
        fall = np.sqrt((centre[2] - np.mean([data.site(site).xpos[2] for site in self.soles])) / GRAVITY)
        self.sway = float(np.hypot(*((centre - com)[:2] + (moving[:2] - velocity) * fall)))
        force = np.zeros(3)
        force[:2] = self.mass * (self.BALANCE[0] * (com - centre)[:2] + self.BALANCE[1] * (velocity - moving[:2]))
        trunk = data.xmat[1].reshape(3, 3)
        error = rotation @ trunk.T
        twist = 0.5 * np.array([error[2, 1] - error[1, 2], error[0, 2] - error[2, 0], error[1, 0] - error[0, 1]])
        moment = np.cross(centre - data.qpos[:3], force)
        moment += self.UPRIGHT[0] * twist - self.UPRIGHT[1] * trunk @ data.qvel[3:6]
        wanted = needed[:6] + np.r_[force, trunk.T @ moment]
        jacobian, share = [], []
        for foot, weight in weights.items():
            for body, site in self.contacts(foot):
                rows = np.zeros((3, model.nv))
                mujoco.mj_jac(model, data, rows, None, data.site(site).xpos - self.under, model.body(body).id)
                jacobian.append(rows)
                share += [SIDEWAYS * weight + 1e-7, SIDEWAYS * weight + 1e-7, weight + 1e-7]
        jacobian, share = np.vstack(jacobian), np.array(share)
        base = jacobian[:, :6].T
        for _ in range(4):  # drop contacts that would have to pull on the floor
            forces = share * (base.T @ np.linalg.solve((base * share) @ base.T + 1e-7 * np.eye(6), wanted))
            pulling = forces[2::3] < -0.5
            if not pulling.any():
                break
            share = share * np.where(np.repeat(pulling, 3), 1e-2, 1.0)
        return needed[self.dofs] - jacobian[:, self.dofs].T @ forces

    def run(self, truth=None, down=False, push=None, frames=None):
        """Follow the plan. truth is the real robot if it differs from the believed one; push is (time, force)."""
        phases = self.plan()
        ends = np.cumsum([phase.duration for phase in phases])
        model = self.prepare(self.model if truth is None else truth)
        model.dof_frictionloss[self.dofs] *= self.drag
        data = mujoco.MjData(model)
        substeps = round(CONTROL_STEP / model.opt.timestep)
        torques, worst, fell, tick, waited = [], 0.0, None, 0, 0.0
        last_pose = last_com = None
        speeds, last_speeds = np.zeros(model.nv), np.zeros(model.nv)
        share, offsets = dict.fromkeys(self.FEET, 0.0), dict.fromkeys(self.FEET, np.zeros(3))
        clock, step = (ends[-1], -CONTROL_STEP) if down else (0.0, CONTROL_STEP)
        index = len(phases) - 1 if down else 0
        while True:
            phase = phases[index]
            u = 1 - (ends[index] - clock) / phase.duration
            if not 0 <= u <= 1:  # on to the next phase, but no foot lifts before the robot is steady
                if phase.kind == "shift" and self.sway > self.STEADY and waited < PATIENCE:
                    waited, clock, u = waited + CONTROL_STEP, clock - step, min(max(u, 0.0), 1.0)
                else:
                    index, waited = index - 1 if down else index + 1, 0.0
                    if not 0 <= index < len(phases):
                        break
                    phase = phases[index]
                    u = min(max(1 - (ends[index] - clock) / phase.duration, 0.0), 1.0)
            qpos, com, rotation, weights, feet = self.posture(phase, u, offsets)
            if tick == 0:
                data.qpos[:] = qpos
                mujoco.mj_forward(model, data)
                last_pose, last_com = qpos, com
            mujoco.mj_differentiatePos(model, speeds, CONTROL_STEP, last_pose, qpos)
            acceleration = np.clip((speeds - last_speeds) / CONTROL_STEP, -40, 40)
            velocity = (com - last_com)[:2] / CONTROL_STEP
            last_pose, last_com, last_speeds = qpos, com, speeds.copy()
            passed = 1 - u if down else u
            landing, leaving = (phase.mover, phase.landed) if down else (phase.landed, phase.mover)
            if phase.kind == "swing":
                landing, leaving = phase.mover, None
            touching = self.standing(model, data, phase.kind == "stand") if tick else set()
            early = phase.kind == "swing" and passed > 0.5 and landing in touching
            stiffness = self.stiffness.copy()
            for foot, leg in self.legs.items():
                in_air = phase.kind == "swing" and foot == landing and not early
                stiffness[leg] *= self.IN_AIR if in_air else self.SOFT + (1 - self.SOFT) * weights[foot]
            if early:
                weights[landing] = self.EARLY
            forward = self.feedforward(data, weights, com, velocity, acceleration, rotation)
            self.follow_stairs(share, phase, passed, landing)
            wanted = qpos + self.correction(data, qpos, feet, share)
            pushed = push is not None and push[0] <= tick * CONTROL_STEP < push[0] + 0.1
            data.xfrc_applied[1, :3] = push[1] if pushed else 0
            model.actuator_biasprm[:, 1] = -stiffness
            aim = stiffness * wanted[self.addresses] + self.damping * speeds[self.dofs] + forward
            self.move_stops(model, data)
            for _ in range(substeps):
                speed = data.qvel[self.dofs]
                torque = aim - stiffness * data.qpos[self.addresses] - self.damping * speed
                data.ctrl[:] = aim + self.limit(torque, speed) - torque
                mujoco.mj_step(model, data)
            self.feel(data, phase, passed, landing, leaving, touching, feet, offsets)
            torques.append(np.abs(data.actuator_force))
            if frames is not None and tick % 5 == 0:
                frames.append(data.qpos.copy())
            stray = data.subtree_com[1] - com
            worst = max(worst, float(np.hypot(*stray[:2])))
            if np.hypot(*stray[:2]) > LOST or abs(stray[2]) > LOST:
                fell = f"{phase.kind} at {tick * CONTROL_STEP:.0f} s"
                break
            tick, clock = tick + 1, clock + step
        torques = np.array(torques)
        return {
            "ok": fell is None,
            "fell": fell,
            "seconds": len(torques) * CONTROL_STEP,
            "worst": worst,
            "busy": dict(zip(self.joints, np.percentile(torques, 99, axis=0))),
            "rms": dict(zip(self.joints, np.sqrt((torques**2).mean(0)))),
        }


@dataclass(frozen=True)
class BipedGait:
    lane: float = 0.075  # each foot's distance from the centre line
    level: float = 0.482  # hips above the supporting ankle: both feet level
    low: float = 0.344  # landing on it
    high: float = 0.492  # leaving it
    lean_low: float = 29.0  # degrees
    lean_high: float = 1.5
    heel_lift: float = 36.0
    shift: float = 1.5  # seconds
    swing: float = 1.4
    clearance: float = 0.05
    inset: float = 0.0  # share of the spare tread depth left behind the heel, the rest is room for the shin
    pressure: float = 0.031  # the weight sits this far ahead of the ankle
    inside: float = 0.008  # and this far to the inside of it
    turned: float = 0.8  # share of the next tread's turn that the hips have made when the foot lands on it
    shoulder: float = -0.12  # shoulder pitch and elbow with the load in front, radians
    elbow: float = -2.09

    def carrying(self, load):
        """More than 2 kg in the hands pulls hard at the hips: lean less, and keep the weight further forward."""
        extra = max(0.0, load - 2.0)
        return replace(self, lean_low=self.lean_low - 1.5 * extra, pressure=self.pressure + 0.0045 * extra)


class Biped(Climber):
    """Strider. One foot always carries the weight while the other passes it to the next tread."""

    ROBOT = staticmethod(strider)
    FEET = "l", "r"
    RISEN = 0.65  # early, so that the moving leg has room to fold
    BALANCE = 30.0, 11.0

    def __init__(self, spec=StriderSpec(), gait=BipedGait(), *arguments, load=2.0, **options):
        gait = gait.carrying(load)
        super().__init__(spec, gait, *arguments, load=load, **options)
        self.lean_low, self.lean_high, self.heel_lift = np.radians([gait.lean_low, gait.lean_high, gait.heel_lift])
        roll, pitch = (self.drives.get(f"l_ankle{part}") for part in ("_roll", ""))
        self.roll_ratio = roll.peak / pitch.peak if roll else None
        self.ankles = [(self.address[f"{side}_ankle"], self.address[f"{side}_ankle_roll"]) for side in "lr"]
        self.tilts = [self.model.joint(f"{side}_ankle_roll").id for side in "lr"]

    def within_reach(self, qpos):
        super().within_reach(qpos)
        for pitch, roll in self.ankles:
            most = ankle_tilt(self.spec, qpos[pitch])
            qpos[roll] = np.clip(qpos[roll], -most, most)

    def move_stops(self, model, data):
        for (pitch, _), joint in zip(self.ankles, self.tilts):
            most = ankle_tilt(self.spec, data.qpos[pitch])
            model.jnt_range[joint] = -most, most

    def gains(self, joint):
        if "hip" in joint or "knee" in joint:
            return 150, 5
        if "ankle" in joint:
            return 90, 3
        return (60, 1.5) if "shoulder_pitch" in joint or "elbow" in joint else (30, 0.6)

    def limit(self, torque, speed):
        """The two motors of each ankle share pitch and roll."""
        torque = super().limit(torque, speed)
        for side in "lr":
            pitch, roll = self.joints.index(f"{side}_ankle"), self.joints.index(f"{side}_ankle_roll")
            half, tilt, most = torque[pitch] / 2, torque[roll] / self.roll_ratio / 2, self.peak[pitch] / 2
            first, second = np.clip([half + tilt, half - tilt], -most, most)
            torque[pitch], torque[roll] = first + second, (first - second) * self.roll_ratio
        return torque

    def contacts(self, foot):
        return [
            (f"{foot}_foot", f"{foot}_{corner}") for corner in ("toe_outer", "toe_inner", "heel_outer", "heel_inner")
        ]

    def joint_angles(self, base, rotation, pitch, feet):
        angles, thigh, shin = {}, self.spec.thigh, self.spec.shin
        for side, (ankle, foot) in feet.items():
            out, back, yaw = self.spec.half_hips if side == "l" else -self.spec.half_hips, self.spec.yaw_behind, 0.0
            for _ in range(3):  # turning the leg moves its hip, because the yaw axis lies behind it
                hip = base + rotation @ [back * (np.cos(yaw) - 1), out + back * np.sin(yaw), 0]
                leg = foot.T @ (hip - ankle)
                length = min(np.linalg.norm(leg), thigh + shin - 1e-3)
                knee = np.pi - np.arccos((thigh**2 + shin**2 - length**2) / (2 * thigh * shin))
                ankle_roll = np.arctan2(leg[1], leg[2])
                ankle_pitch = -np.arctan2(leg[0], np.hypot(leg[1], leg[2]))
                ankle_pitch -= np.arctan2(thigh * np.sin(knee), shin + thigh * np.cos(knee))
                hip_turn = rotation.T @ foot @ rot_x(-ankle_roll) @ rot_y(-ankle_pitch - knee)
                yaw = np.arctan2(-hip_turn[0, 1], hip_turn[1, 1])
            roll = np.arctan2(hip_turn[2, 1], hip_turn[1, 1] * np.cos(yaw) - hip_turn[0, 1] * np.sin(yaw))
            values = yaw, roll, np.arctan2(-hip_turn[2, 0], hip_turn[2, 2]), knee, ankle_pitch, ankle_roll
            names = "hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll"
            angles.update({f"{side}_{n}": v for n, v in zip(names, values) if f"{side}_{n}" in self.address})
            angles[f"{side}_shoulder_pitch"] = self.gait.shoulder - 0.6 * pitch
            angles[f"{side}_elbow"] = self.gait.elbow
        return angles

    def foothold(self, side, tread):
        """Ankle position and heading, with at least 30 mm between the toe and the next riser."""
        offset = self.gait.lane if side == "l" else -self.gait.lane
        start, end = self.stairs.tread(tread)
        if tread == 0:
            along = -0.10 - self.spec.toe
        elif tread == self.stairs.steps:
            along = start + self.spec.heel + 0.02
        else:
            stretch = self.stairs.stretch((start + end) / 2, offset)
            room = (end - start) * stretch - self.spec.toe - self.spec.heel
            along = start + (self.spec.heel + min(self.gait.inset * room, room - 0.03)) / stretch
        point, heading = self.stairs.point(along, offset)
        flat, upright = self.foothold_error
        point = point + self.rng.normal(0, flat, 2)
        height = self.stairs.height(tread) + self.rng.normal(0, upright) - PRESS
        return np.r_[point, height + self.spec.ankle_height], heading

    def place(self, spot):
        return spot[0]

    def moved(self, spot, by):
        return spot[0] + by, spot[1]

    def where(self, data, foot):
        return data.body(f"{foot}_foot").xpos

    def tiptoe(self, foothold, lift):
        """Ankle position and foot rotation with the heel raised by an angle about the toe."""
        ankle, heading = foothold
        toe = np.array([self.spec.toe, 0, -self.spec.ankle_height])
        return ankle + rot_z(heading) @ (toe - rot_y(lift) @ toe), rot_z(heading) @ rot_y(lift)

    def flat(self, footholds):
        """Feet flat on their treads, as joint_angles wants them."""
        return {side: self.tiptoe(foothold, 0) for side, foothold in footholds.items()}

    def over(self, feet, side):
        """Where the weight goes on a foot: a little inside, because only a fall inwards can be caught by a step."""
        ankle, heading = feet[side]
        return ankle[:2] + rot_z(heading)[:2, :2] @ [
            self.gait.pressure,
            -self.gait.inside if side == "l" else self.gait.inside,
        ]

    def plan(self):
        stairs, tread = self.stairs, {"l": 0, "r": 0}
        feet = {side: self.foothold(side, 0) for side in "lr"}
        key = Key((self.over(feet, "l") + self.over(feet, "r")) / 2, self.gait.level, 0.0, self.lean_high)
        self.base[:2] = key.com
        phases, support, mover, landed = [Phase("stand", 2.0, key, key, feet)], "r", "l", None
        while min(tread.values()) < stairs.steps:
            level, floor = tread["l"] == tread["r"], stairs.height(tread[support])
            height, lean = (self.gait.level, self.lean_high) if level else (self.gait.low, self.lean_low)
            over = Key(self.over(feet, support), floor + height, feet[support][1], lean)
            phases.append(Phase("shift", self.gait.shift, key, over, feet, mover, None, not level, landed))
            goal = min(tread[support] + 1, stairs.steps)
            target = self.foothold(mover, goal)
            yaw = feet[support][1] + self.gait.turned * (target[1] - feet[support][1])
            key = Key(over.com, floor + self.gait.high, yaw, self.lean_high)
            phases.append(Phase("swing", self.gait.swing, over, key, feet, mover, target, not level))
            feet, tread[mover] = {**feet, mover: target}, goal
            support, mover, landed = mover, support, mover
        middle = (self.over(feet, "l") + self.over(feet, "r")) / 2
        end = Key(middle, stairs.height(stairs.steps) + self.gait.level - 0.04, feet["l"][1], self.lean_high)
        return [*phases, Phase("stand", 1.5, key, end, feet, landed=landed)]

    def feet(self, phase, u):
        feet = self.flat(phase.feet)
        if phase.kind == "stand":
            return feet
        origin, raised = phase.feet[phase.mover], self.heel_lift if phase.climbing else 0.0
        if phase.kind == "shift":
            feet[phase.mover] = self.tiptoe(origin, raised * smooth((u - 0.35) / 0.6))
            return feet
        toe = np.array([self.spec.toe, 0, -self.spec.ankle_height])
        start = origin[0] + rot_z(origin[1]) @ toe
        move = phase.target[0] + rot_z(phase.target[1]) @ toe - start
        rise, back = move[2], -0.015 / np.hypot(*move[:2])
        top = max(rise, 0) + self.gait.clearance
        if phase.climbing:  # the toe goes straight up past two nosings, then forward
            times, along = (0, 0.30, 0.62, 0.86, 1), (0, back, 0.36, 0.93, 1)
            up = 0, rise / 2 + self.gait.clearance - 0.01, top - 0.012, top, rise
        else:
            times, along = (0, 0.32, 0.55, 0.80, 1), (0, 0.10, 0.45, 0.95, 1)
            up = 0, top, top + 0.01, top, rise
        u = smooth(u)
        forward, lift = PchipInterpolator(times, along)(u), PchipInterpolator(times, up)(u)
        heading = origin[1] + (phase.target[1] - origin[1]) * smooth((u - 0.3) / 0.5)
        turned = rot_z(heading) @ rot_y(raised * (1 - smooth((u - 0.3) / 0.45)))
        feet[phase.mover] = start + [move[0] * forward, move[1] * forward, lift] - turned @ toe, turned
        return feet


@dataclass(frozen=True)
class QuadrupedGait:
    lane: float = 0.109
    height: float = 0.524  # hips above the line through the step edges
    shortest: float = 0.17  # hip to foot
    longest: float = 0.545
    room: float = 0.020  # metres that the plan leaves between legs or belly and the step edges
    inset: float = 0.080  # least distance from a foot to the nosing of its tread
    pitch: float = 0.93  # trunk pitch as a share of the slope under it
    margin: float = 0.055  # metres from the centre of mass to the nearest edge of the triangle
    swing: float = 0.5
    lift: float = 0.05
    sway: float = 0.06
    fastest: float = 0.3  # shortest time for moving the weight, s
    heave: float = 2.2  # most acceleration of the trunk up or down, m/s2
    lean: float = 0.206  # chest leans back this much while carrying, radians
    shoulder: float = 0.06
    elbow: float = -2.14


class Quadruped(Climber):
    """Centaur. Three feet always stay down, with the centre of mass inside their triangle."""

    ROBOT = staticmethod(centaur)
    ORDER = FEET = "rl", "fl", "rr", "fr"
    STEADY = 0.030
    UNEASY = 0.25  # a stance that costs more than this is searched for again, from a plain posture

    def __init__(self, spec=CentaurSpec(), gait=QuadrupedGait(), *arguments, **options):
        super().__init__(spec, gait, *arguments, **options)
        self.under[2] = spec.ball
        self.sides = np.array([*LEGS.values()], float).T  # ahead or behind, left or right
        self.hips = np.c_[self.sides[0] * spec.half_length, self.sides[1] * spec.hip_offset, np.zeros(4)]

    def gains(self, joint):
        """Soft legs, so that three feet share the load on uneven ground. Stiff ones fight each other and tip it."""
        if any(part in joint for part in ("hip", "knee", "waist")):
            return 60, 2.5
        return (60, 1.5) if "shoulder_pitch" in joint or "elbow" in joint else (30, 0.6)

    def contacts(self, foot):
        return [(f"{foot}_shin", f"{foot}_foot")]

    def place(self, spot):
        return spot

    def moved(self, spot, by):
        return spot + by

    def flat(self, footholds):
        return footholds

    def where(self, data, foot):
        return data.site(f"{foot}_foot").xpos - self.under

    def _legs(self, base, rotation, feet):
        """Hip roll, hip pitch, knee and leg length of all four legs that put their feet (..., 4, 3) on these points."""
        spec = self.spec
        reach = (feet + self.under - base) @ rotation - self.hips
        drop = np.hypot(reach[..., 1], reach[..., 2])
        roll = np.arctan2(reach[..., 1], -reach[..., 2])
        length = np.hypot(reach[..., 0], drop)
        bend = np.arccos(np.clip((length**2 - spec.thigh**2 - spec.shin**2) / (2 * spec.thigh * spec.shin), -1, 1))
        pitch = np.arctan2(-reach[..., 0], drop)
        pitch += np.arctan2(spec.shin * np.sin(bend), spec.thigh + spec.shin * np.cos(bend))
        return roll, pitch, -bend, length

    def _room(self, base, rotation, feet, roll, pitch):
        """How far hips, knees, shins and belly stay from the step edges, less the thickness of each."""
        spec, stairs, thigh = self.spec, self.stairs, np.zeros((*roll.shape, 3))
        down = spec.thigh * np.cos(pitch)
        thigh[..., 0], thigh[..., 1], thigh[..., 2] = (
            -spec.thigh * np.sin(pitch),
            down * np.sin(roll),
            -down * np.cos(roll),
        )
        knees = base + (self.hips + thigh) @ rotation.T
        ends = base + np.array([[-spec.tail, 0, 0], [spec.nose, 0, 0]]) @ rotation.T
        parts = (
            stairs.above(base + self.hips @ rotation.T) - spec.hip_radius,
            stairs.above(ends) - spec.belly,
            np.minimum(stairs.clearance(knees, knees), stairs.over_tread(knees)) - spec.knee_radius,
            stairs.clearance(knees, feet + self.under) - spec.shin_radius,
        )
        return np.concatenate([part.ravel() for part in parts])

    def joint_angles(self, base, rotation, pitch, feet):
        angles = self.arms(pitch)
        *solved, _ = self._legs(base, rotation, np.array([feet[leg] for leg in LEGS]))
        for joint, values in zip(("hip_roll", "hip_pitch", "knee"), solved):
            angles.update({f"{leg}_{joint}": value for leg, value in zip(LEGS, values)})
        return angles

    def arms(self, pitch):
        """Waist and arms, with the load held in front and the chest upright whatever the trunk does."""
        held = {"shoulder_pitch": self.gait.shoulder, "elbow": self.gait.elbow}
        return {"waist": -pitch - self.gait.lean} | {f"{side}_{joint}": a for side in "lr" for joint, a in held.items()}

    def foothold(self, leg, tread, along):
        """Nearest safe point to `along` on a tread. The shin leans back over the nosing, so it needs room there."""
        start, end = self.stairs.tread(tread)
        offset = self.gait.lane * LEGS[leg][1]
        stretch = self.stairs.stretch(np.clip(along, start + 1e-3, end - 1e-3), offset)
        first, last = start + self.gait.inset / stretch, end - 0.045 / stretch
        along = float(np.clip(along, min(first, last), last))
        flat, upright = self.foothold_error
        point = self.stairs.point(along, offset)[0] + self.rng.normal(0, flat, 2)
        return np.r_[point, self.stairs.height(tread) + self.rng.normal(0, upright) - PRESS], along

    def _stance(self, supports, near, guess, yaw, feet, moved, along):
        """Balanced trunk posture with every leg at a workable length before and after the foot moves.

        The trunk stays close to a smooth path along the stairs, whatever the feet do. along: how far it has come.
        """
        gait, half = self.gait, self.spec.half_length
        target = steady_point([feet[leg] for leg in supports], near, gait.margin)
        rear, front = self.stairs.slope(np.array([along - half, along + half]))
        pitch = -gait.pitch * np.arctan2(front - rear, 2 * half)
        height = (rear + front) / 2 + gait.height

        before, after = (np.array([spots[leg] for leg in LEGS]) for spots in (feet, moved))
        up = np.array([[0, 0, 0 if leg in supports else gait.lift] for leg in LEGS])
        near_end = before + 0.7 * (after - before)
        near_end[:, 2] = np.maximum(before, after)[:, 2]
        spots = np.array([before, after, after + up, near_end + up])

        legs = np.array(
            [[self.address[f"{leg}_{joint}"] for leg in LEGS] for joint in ("hip_roll", "hip_pitch", "knee")]
        )
        qpos = np.zeros(self.model.nq)
        for joint, angle in self.arms(0.0).items():
            qpos[self.address[joint]] = angle

        def cost(v):
            rotation = rot_z(yaw) @ rot_y(v[3])
            roll, hip, knee, length = self._legs(v[:3], rotation, spots)
            qpos[:3], qpos[legs], qpos[self.address["waist"]] = v[:3], (roll[0], hip[0], knee[0]), -v[3] - gait.lean
            mujoco.mju_mat2Quat(qpos[3:7], rotation.ravel())
            terms = (
                200 * np.maximum(0, gait.room - self._room(v[:3], rotation, spots, roll, hip)),
                40 * np.maximum(0, length - gait.longest).ravel(),
                40 * np.maximum(0, gait.shortest - length).ravel(),
                40 * (self.centre_of_mass(qpos)[:2] - target),
                [3 * (v[2] - height), 2 * (v[3] - pitch)],
            )
            return np.concatenate(terms)

        level = np.mean((before + after) / 2, axis=0)
        low, high = np.array([[-9, -9, level[2] + 0.20, -1.0], [99, 99, level[2] + 0.55, 0.1]])

        def settle(start):
            start = np.clip(start, low + 1e-3, high - 1e-3)
            return least_squares(cost, start, bounds=(low, high), x_scale=(0.1, 0.1, 0.1, 0.3), max_nfev=30)

        found = settle(guess)
        if found.cost > self.UNEASY:
            found = min(found, settle(np.r_[level[:2], height, pitch]), key=lambda result: result.cost)
        return found.x, target

    def _beside(self, along, leg):
        """How far along the stairs a hip is when the middle of the trunk is at `along`. Outer hips lag in a turn."""
        middle, heading = self.stairs.point(along, 0)
        ahead, side = LEGS[leg]
        hip = middle + rot_z(heading)[:2, :2] @ [ahead * self.spec.half_length, side * self.gait.lane]
        return float(self.stairs.seen_from_the_side(np.r_[hip, 0])[0])

    def plan(self):
        stairs, start = self.stairs, -self.spec.half_length - 0.12
        tread, along, feet = dict.fromkeys(LEGS, 0), {}, {}
        for leg, (ahead, _) in LEGS.items():
            feet[leg], along[leg] = self.foothold(leg, 0, start + ahead * self.spec.half_length)
        trunk, com = self._stance(LEGS, np.array([start, 0]), (start, 0, 0.42, 0), 0.0, feet, feet, start)
        self.base[:] = trunk[:3]
        key = Key(com, trunk[2], 0.0, trunk[3])
        phases, turn, landed = [Phase("stand", 2.0, key, key, feet)], 0, None
        stretch = 2 * self.spec.half_length * np.cos(np.arctan2(stairs.rise, stairs.going)) + 1.1 * stairs.going
        waited = 0
        while min(tread.values()) < stairs.steps:
            mover, turn = self.ORDER[turn % 4], turn + 1
            front, rear = min(tread["fl"], tread["fr"]), min(tread["rl"], tread["rr"])
            goal = min(tread[mover] + 1, stairs.steps)
            too_far_ahead = mover[0] == "f" and goal > rear + 2
            too_close_behind = mover[0] == "r" and goal > front - 1 and front < stairs.steps
            if mover[0] == "f" and goal > tread[mover] and waited < 4:
                # The rear feet come close, to the first step for example, before the front goes on.
                spot = stairs.tread(goal)[0] + self.gait.inset
                for rear, (_, side) in list(LEGS.items())[2:]:
                    ahead, _ = stairs.point(spot, self.gait.lane * side)
                    too_far_ahead |= np.hypot(*(ahead - feet[rear][:2])) > stretch
            if too_far_ahead or too_close_behind:
                goal = tread[mover]
            wish = self._beside(np.mean(list(along.values())) + stairs.going / 2, mover)
            target, reached = self.foothold(mover, goal, wish)
            if goal == tread[mover] and reached - along[mover] < 0.04:
                waited += 1
                continue
            waited = 0
            before, along[mover] = np.mean(list(along.values())), reached
            middle = (before + np.mean(list(along.values()))) / 2
            moved = {**feet, mover: target}
            yaw = float(np.mean([stairs.point(a, 0)[1] for a in along.values()]))
            near = np.mean([(feet[leg] + moved[leg])[:2] / 2 for leg in feet], axis=0)
            trunk, com = self._stance([leg for leg in feet if leg != mover], near, trunk, yaw, feet, moved, middle)
            ready = Key(com, trunk[2], yaw, trunk[3])
            sideways = np.hypot(*(com - key.com)) * 0.5 / (GRAVITY * self.gait.sway)
            upwards = (abs(ready.height - key.height) + 0.2 * abs(ready.pitch - key.pitch)) / self.gait.heave
            duration = np.clip(np.sqrt(5.77 * max(sideways, upwards)), self.gait.fastest, 1.6)
            phases.append(Phase("shift", float(duration), key, ready, feet, mover, landed=landed))
            phases.append(Phase("swing", self.gait.swing, ready, ready, feet, mover, target))
            key, feet, tread[mover], landed = ready, moved, goal, mover
        return [*phases, Phase("stand", 1.5, key, key, feet, landed=landed)]

    def feet(self, phase, u):
        if phase.kind != "swing":
            return phase.feet
        start, target = phase.feet[phase.mover], phase.target
        top, forward = max(start[2], target[2]) + self.gait.lift, smooth((u - 0.25) / 0.47)
        if u < 0.62:
            height = start[2] + (top - start[2]) * smooth(u / 0.40)
        else:
            height = top + (target[2] - top) * smooth((u - 0.62) / 0.38)
        return {**phase.feet, phase.mover: np.r_[start[:2] * (1 - forward) + target[:2] * forward, height]}


def steady_point(points, near, margin):
    """Point of the support polygon closest to `near` that stays `margin` from every edge, if the polygon allows."""
    corners = np.array(points)[:, :2]
    around = corners - corners.mean(0)
    corners = corners[np.argsort(np.arctan2(around[:, 1], around[:, 0]))]
    edges = np.roll(corners, -1, axis=0) - corners
    normals = np.c_[-edges[:, 1], edges[:, 0]] / np.linalg.norm(edges, axis=1)[:, None]
    limits = (normals * corners).sum(1)
    widest = linprog([0, 0, -1], np.c_[-normals, np.ones(len(normals))], -limits, bounds=[(None, None)] * 3).x
    keep = min(margin, 0.98 * widest[2])
    return least_squares(lambda p: np.r_[p - near, 100 * np.minimum(0, normals @ p - limits - keep)], widest[:2]).x


# The friction between sole and step is drawn from this range. GRIP=0.3,0.5 python climb.py strider  tests wet, smooth steps.
GRIP = tuple(float(v) for v in os.environ.get("GRIP", "0.4,0.9").split(","))
ROBOTS = {"strider": (Biped, 0.10), "centaur": (Quadruped, 0.05)}


def climber(name, stairs_name, steps=STEPS, walls=False, spec=None, gait=None, **options):
    kind, keep_out = ROBOTS[name]
    changed = {key: value for key, value in (("spec", spec), ("gait", gait)) if value is not None}
    return kind(stairs=Staircase(*STAIRS[stairs_name], steps, keep_out=keep_out, walls=walls), **changed, **options)


def random_flight(job):
    """One flight with errors the controller does not know about, and a 0.1 s shove of `shove` newtons.

    load is what the controller is told, in kg. The real load is up to a quarter lighter or heavier.
    """
    name, stairs_name, down, shove, load, seed = job
    rng = np.random.default_rng(seed)
    robot = climber(name, stairs_name, load=load, foothold_error=(0.006, 0.004), seed=seed)
    truth = build(robot.xml, robot.stairs, load=load * rng.uniform(1.5, 2.5) / 2, friction=rng.uniform(*GRIP))
    trunk = truth.body("base").id
    truth.body_mass[trunk] *= rng.uniform(0.9, 1.1)
    truth.body_ipos[trunk] += rng.uniform((-0.015, -0.010, 0), (0.015, 0.010, 0))
    mujoco.mj_setConst(truth, mujoco.MjData(truth))
    robot.drag = rng.uniform(0.5, 2.0, len(robot.joints))
    angle = rng.uniform(0, 2 * np.pi)
    push = rng.uniform(5, 40), shove * np.array([np.cos(angle), np.sin(angle), 0])
    return robot.run(truth, down, push)


def report(name, stairs_name, down, shove, load, results):
    def highest(kind, joint):
        return max(max(v for j, v in r[kind].items() if j.endswith(joint)) for r in results)

    done = [r for r in results if r["ok"]]
    joints = "hip_roll", "hip_pitch", "knee", "waist" if name == "centaur" else "ankle", "shoulder_pitch", "elbow"
    torque = ", ".join(f"{j.replace('_', ' ')} {highest('busy', j):.0f}/{highest('rms', j):.1f}" for j in joints)
    seconds = f"{np.mean([r['seconds'] for r in done]):.0f} s" if done else "-"
    print(
        f"{name:9s} {stairs_name:8s} {'down' if down else 'up':4s} {shove:2.0f} N  {load:.0f} kg  "
        f"{len(done):2d}/{len(results)}  {seconds:>5s}  N.m {torque}",
        flush=True,
    )


def main():
    if len(sys.argv) > 2:
        name, stairs_name, direction, shove, load, count = sys.argv[1:7]
        cases, count = [(name, stairs_name, direction == "down", float(shove), float(load))], int(count)
    else:
        count, robots, ways = 12, sys.argv[1:] or ("strider", "centaur"), (False, True)
        cases = [(robot, stairs_name, down, 0.0, 2.0) for robot in robots for stairs_name in STAIRS for down in ways]
        cases += [(robot, "standard", down, 40.0, 2.0) for robot in robots for down in ways]
        cases += [(robot, "standard", False, 0.0, 4.0) for robot in robots]
        print(
            "robot     stairs   way  shove  load  flights done, time, 99th percentile / RMS torque of the busiest joint"
        )
    with mp.Pool() as pool:
        for case in cases:
            report(*case, pool.map(random_flight, [(*case, seed) for seed in range(count)], chunksize=1))


if __name__ == "__main__":
    main()
