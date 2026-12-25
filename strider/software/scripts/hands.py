"""Lifting with both hands, forces at a door handle, and size, for Strider 3 and Centaur 2 standing still.

For each pose a linear programme looks for contact forces inside the friction cones (friction 0.6) that hold the
robot still. Quoted loads keep every joint within half of its peak torque and within its driver's limit.

    python hands.py
"""

import itertools
import multiprocessing as mp

import mujoco
import numpy as np
from climb import climber, rot_y
from robots import LEGS
from scipy.optimize import linprog

GRAVITY = 9.81
FRICTION = 0.6
TORQUE_SHARE = 0.5
CONE_EDGES = 8
FALLEN_HEIGHT = 0.10  # centre of mass above the floor once the robot is down
WORKTOP, FLOOR, DOOR_HANDLE = 0.95, 0.05, 1.00  # grip heights: 50 mm above a 900 mm worktop, on the floor, on a handle
REACHES = 0.10, 0.20, 0.30  # grips ahead of the toes or front feet
PULL, PUSH, SIDEWAYS = (1, 0, 0), (-1, 0, 0), (0, 1, 0)  # force of the handle on the hand
CENTAUR_STANCE = 0.20  # feet ahead of and behind the middle


class Poser:
    """Puts feet and hands of one robot where they are wanted, in the side view."""

    def __init__(self, name, **options):
        self.name, self.robot = name, climber(name, "standard", load=0, **options)
        self.model, self.data, self.spec = self.robot.model, self.robot.data, self.robot.spec
        self.joints = self.robot.joints
        self.most = np.minimum(TORQUE_SHARE * self.robot.peak, self.robot.most)
        self.limits = dict(zip(self.joints, zip(self.robot.lowest, self.robot.highest)))
        self.front = self.spec.toe if name == "strider" else CENTAUR_STANCE + self.spec.ball

    def site(self, name):
        return self.data.site(name).xpos.copy()

    def legs(self, base, pitch, stance):
        """Joint angles with the feet flat on the floor, or None if a leg cannot reach. stance: feet ahead of x = 0."""
        rotation, spec = rot_y(pitch), self.spec
        if self.name == "strider":
            feet = {}
            for side, x, y in zip("lr", stance, (spec.half_hips, -spec.half_hips)):
                feet[side] = np.array([x, y, spec.ankle_height]), np.eye(3)
                if np.linalg.norm(base + rotation @ [0, y, 0] - feet[side][0]) > spec.thigh + spec.shin - 2e-3:
                    return None
        else:
            lane = self.robot.gait.lane
            feet = {leg: np.array([stance[0] * ahead, lane * left, 0]) for leg, (ahead, left) in LEGS.items()}
            if self.robot._legs(base, rotation, np.array([*feet.values()]))[3].max() > spec.thigh + spec.shin - 5e-3:
                return None
        angles = self.robot.joint_angles(base, rotation, 0.0, feet)
        return self._within(
            {j: v for j, v in angles.items() if "shoulder" not in j and "elbow" not in j and j != "waist"}
        )

    def arms(self, base, pitch, torso, x, z):
        """Shoulder and elbow angles that bring the grips to (x, z), or None."""
        arms, spec = self.spec.arms, self.spec
        shoulder = base + rot_y(torso) @ [0, 0, arms.shoulder_height]
        if self.name == "centaur":
            shoulder += rot_y(pitch) @ spec.waist
        upper, fore = arms.upper, arms.fore + arms.grip
        reach = rot_y(torso).T @ (np.array([x, 0, z]) - shoulder * [1, 0, 1])
        distance = np.hypot(reach[0], reach[2])
        if not 0.12 < distance < upper + fore - 1e-3:
            return None
        bend = np.pi - np.arccos((upper**2 + fore**2 - distance**2) / (2 * upper * fore))
        inner = np.arcsin(fore * np.sin(bend) / distance)
        if distance**2 < fore**2 - upper**2:
            inner = np.pi - inner
        turn = (np.arctan2(-reach[0], -reach[2]) + inner + np.pi) % (2 * np.pi) - np.pi
        return self._within(
            {f"{s}_{joint}": v for s in "lr" for joint, v in (("shoulder_pitch", turn), ("elbow", -bend))}
        )

    def _within(self, angles):
        return angles if all(self.limits[j][0] <= v <= self.limits[j][1] for j, v in angles.items()) else None

    def pose(self, base, pitch, joints):
        qpos = self.data.qpos
        qpos[:] = 0
        qpos[:7] = [*base, np.cos(pitch / 2), 0, np.sin(pitch / 2), 0]
        for joint, angle in joints.items():
            qpos[self.robot.address[joint]] = angle
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def poses(self, x, z):
        """Every pose on a grid with both grips at (x, z)."""
        if self.name == "strider":
            heights, turns = np.arange(0.18, 0.56, 0.03), np.radians(np.arange(0, 91, 15))
            grid = itertools.product(np.arange(-0.24, 0.101, 0.03), heights, turns, (None,), ((0, 0), (0.15, -0.15)))
        else:
            heights, turns = np.arange(0.22, 0.53, 0.03), np.radians([-15, 0, 15, 30, 45])
            grid = itertools.product(
                np.arange(-0.12, 0.121, 0.04), heights, turns, np.radians(np.arange(-10, 91, 20)), ((CENTAUR_STANCE,),)
            )
        for bx, bz, pitch, torso, stance in grid:
            base, lean = np.array([bx, 0, bz]), pitch if torso is None else torso
            legs, arms = self.legs(base, pitch, stance), self.arms(base, pitch, lean, x, z)
            if legs is None or arms is None:
                continue
            joints = {**legs, **arms}
            if torso is not None:
                if not self.limits["waist"][0] <= torso - pitch <= self.limits["waist"][1]:
                    continue
                joints["waist"] = torso - pitch
            self.pose(base, pitch, joints)
            assert np.abs(self.site("l_grip")[[0, 2]] - [x, z]).max() < 2e-3
            yield

    def _jacobian(self, body, point):
        rows = np.zeros((3, self.model.nv))
        mujoco.mj_jac(self.model, self.data, rows, None, point, self.model.body(body).id)
        return rows

    def largest_force(self, held, direction):
        """Largest force along a direction, shared by these hands, or 0 if the robot cannot even stand like this."""
        angles = np.arange(CONE_EDGES) * 2 * np.pi / CONE_EDGES
        edges = np.c_[FRICTION * np.cos(angles), FRICTION * np.sin(angles), np.ones(CONE_EDGES)]
        contacts = [
            (edges @ self._jacobian(body, self.site(site))).T
            for foot in self.robot.FEET
            for body, site in self.robot.contacts(foot)
        ]
        pushes = [self._jacobian(f"{hand}_hand", self.site(f"{hand}_grip")).T @ direction for hand in held]
        effect, load = np.c_[np.hstack(contacts), sum(pushes) / len(held)], self.data.qfrc_bias
        dofs, limit = self.robot.dofs, self.most
        result = linprog(
            np.r_[np.zeros(effect.shape[1] - 1), -1],
            A_ub=np.r_[-effect[dofs], effect[dofs]],
            b_ub=np.r_[limit - load[dofs], limit + load[dofs]],
            A_eq=effect[:6],
            b_eq=load[:6],
        )
        return float(result.x[-1]) if result.success else 0.0

    def lift(self, reach, z):
        """Most mass both hands can hold at a height."""
        x = self.front + reach
        return max((self.largest_force("lr", (0, 0, -1)) for _ in self.poses(x, z)), default=0.0) / GRAVITY

    def door(self, direction):
        """Largest force of the left hand on a door handle 200 mm ahead."""
        return max(self.largest_force("l", direction) for _ in self.poses(self.front + 0.20, DOOR_HANDLE))

    def size(self):
        """Mass, length, width, height and fall energy of the robot standing with its arms down."""
        spec, model, data = self.spec, self.model, self.data
        if self.name == "strider":
            self.pose((0, 0, spec.thigh + spec.shin + spec.ankle_height), 0, {})
        else:
            base = np.array([0, 0, 0.92 * (spec.thigh + spec.shin) + spec.ball])
            self.pose(base, 0, self.legs(base, 0, (spec.half_length,)))
        low, high = np.full(3, np.inf), np.full(3, -np.inf)
        for i in range(model.ngeom):
            if model.geom_bodyid[i]:
                axes, middle, half = data.geom_xmat[i].reshape(3, 3), model.geom_aabb[i, :3], model.geom_aabb[i, 3:]
                centre, reach = data.geom_xpos[i] + axes @ middle, np.abs(axes) @ half
                low, high = np.minimum(low, centre - reach), np.maximum(high, centre + reach)
        energy = self.robot.mass * GRAVITY * (data.subtree_com[1][2] - FALLEN_HEIGHT)
        return self.robot.mass, *(high - low), energy


def job(work):
    name, task, arguments = work
    return getattr(Poser(name), task)(*arguments)


def main():
    with mp.Pool() as pool:
        for name in ("strider", "centaur"):
            mass, long, wide, tall, energy = Poser(name).size()
            print(
                f"{name}: {mass:.1f} kg, {tall:.2f} m tall, {long:.2f} x {wide:.2f} m on plan, {energy:.0f} J in a fall"
            )
            work = [(name, "lift", (reach, z)) for z in (WORKTOP, FLOOR) for reach in REACHES]
            work += [(name, "door", (direction,)) for direction in (PULL, PUSH, SIDEWAYS)]
            answer = pool.map(job, work, chunksize=1)
            for label, lifts in (("worktop", answer[:3]), ("floor", answer[3:6])):
                told = ", ".join(f"{m:.1f} kg {x * 1000:.0f} mm ahead" for x, m in zip(REACHES, lifts))
                print(f"  both hands at the {label}: {told}")
            print(
                "  door handle, one hand: pull {:.0f}, push {:.0f}, sideways {:.0f} N".format(*answer[6:]), flush=True
            )


if __name__ == "__main__":
    main()
