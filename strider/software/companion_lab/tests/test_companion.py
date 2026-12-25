"""Checks that need no training: run `python -m unittest discover tests` in this folder. Takes about ten seconds."""

import math
import re
import unittest
from types import SimpleNamespace

import gymnasium as gym
import numpy as np
import torch
from pxr import Gf, Usd, UsdGeom, UsdPhysics

import companion_lab.tasks  # noqa: F401  registers the tasks
from companion_lab import robots
from companion_lab.tasks import exams, mdp, terrains
from companion_lab.tasks.centaur import CentaurFlatEnvCfg, CentaurStairsEnvCfg
from companion_lab.tasks.strider import StriderFlatEnvCfg, StriderStairsEnvCfg

ROBOTS = {"strider": robots.STRIDER_CFG, "centaur": robots.CENTAUR_CFG}


def pose_of(config, joint):
    """A joint's angle in the standing pose, rad."""
    return next((a for pattern, a in config.init_state.joint_pos.items() if re.fullmatch(pattern, joint)), 0.0)


def joints_of(name):
    """The robot's file and its joints. The joints are only valid as long as the file is kept."""
    stage = Usd.Stage.Open(str(robots.FOLDER / f"{name}.usda"))
    return stage, [UsdPhysics.RevoluteJoint(prim) for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint)]


def frame(position, rotation):
    turn = Gf.Quatd(rotation.GetReal(), Gf.Vec3d(rotation.GetImaginary()))
    return Gf.Matrix4d(Gf.Rotation(turn), Gf.Vec3d(position))


def lowest_foot(name, config):
    """Height of the lowest foot shape above the floor when the robot stands in its starting pose."""
    stage, _ = joints_of(name)
    base = next(p for p in stage.Traverse() if p.GetName() == "base")
    places = {base.GetPath(): Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, config.init_state.pos[2]))}
    waiting = [UsdPhysics.Joint(prim) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Joint)]
    while waiting:
        joint = waiting.pop(0)
        parent, child = joint.GetBody0Rel().GetTargets()[0], joint.GetBody1Rel().GetTargets()[0]
        if parent not in places:
            waiting.append(joint)
            continue
        turned = Gf.Matrix4d(1.0)
        if joint.GetPrim().IsA(UsdPhysics.RevoluteJoint):
            axis = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[UsdPhysics.RevoluteJoint(joint).GetAxisAttr().Get()]
            angle = math.degrees(pose_of(config, joint.GetPrim().GetName()))
            turned.SetRotate(Gf.Rotation(Gf.Vec3d(*axis), angle))
        inner = frame(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get()).GetInverse()
        places[child] = (
            inner * turned * frame(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get()) * places[parent]
        )
    heights = []
    for path, place in places.items():
        if not path.name.endswith("_foot"):
            continue
        for shape in Usd.PrimRange(stage.GetPrimAtPath(path)):
            if shape.HasAPI(UsdPhysics.CollisionAPI):
                box = UsdGeom.Boundable(shape).ComputeLocalBound(Usd.TimeCode.Default(), "default", "guide")
                corners = [box.ComputeAlignedRange().GetCorner(k) for k in range(8)]
                heights += [place.Transform(corner)[2] for corner in corners]
    return min(heights)


class RobotFiles(unittest.TestCase):
    def test_every_joint_has_motor_data(self):
        for name in ROBOTS:
            _stage, joints = joints_of(name)  # the joints only live as long as their stage
            self.assertEqual({joint.GetPrim().GetName() for joint in joints}, set(robots.motors(name)))

    def test_standing_pose_is_inside_the_joint_limits(self):
        for name, config in ROBOTS.items():
            _stage, joints = joints_of(name)  # the joints only live as long as their stage
            for joint in joints:
                low, high = (
                    math.radians(v) for v in (joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get())
                )
                spare = (1 - config.soft_joint_pos_limit_factor) * (high - low) / 2
                angle = pose_of(config, joint.GetPrim().GetName())
                self.assertTrue(low + spare < angle < high - spare, (name, joint.GetPrim().GetName(), angle))

    def test_feet_start_just_above_the_floor(self):
        for name, config in ROBOTS.items():
            self.assertTrue(0.0 <= lowest_foot(name, config) < 0.03, (name, lowest_foot(name, config)))

    def test_gains_cover_every_joint(self):
        for name, gains in (("strider", robots.STRIDER_GAINS), ("centaur", robots.CENTAUR_GAINS)):
            self.assertEqual({robots.kind_of(joint) for joint in robots.motors(name)}, set(gains))


class Tasks(unittest.TestCase):
    def test_all_tasks_are_registered(self):
        names = [name for name in gym.registry if name.startswith("Companion-")]
        self.assertEqual(len(names), 22)

    def test_configurations_build(self):
        for config in (StriderFlatEnvCfg, StriderStairsEnvCfg, CentaurFlatEnvCfg, CentaurStairsEnvCfg):
            config()

    def test_exams_use_the_design_s_staircases(self):
        for robot in ("Strider", "Centaur"):
            stairs = getattr(exams, f"{robot}SteepUpExamEnvCfg")().scene.terrain.terrain_generator.sub_terrains["exam"]
            self.assertEqual((stairs.step_height_range, stairs.step_width), ((0.23, 0.23), 0.21))


class Terrain(unittest.TestCase):
    def test_winders_rise_one_step_at_a_time_all_the_way_round(self):
        levels = np.array(terrains.RING_LEVELS)
        self.assertLessEqual(np.abs(np.diff(np.append(levels, levels[0]))).max(), 1)
        config = terrains.WindingStairsCfg(size=(8.0, 8.0))
        meshes, origin = config.function(1.0, config)
        self.assertEqual(origin[2], 0.0)
        self.assertAlmostEqual(max(mesh.bounds[1][2] for mesh in meshes), 5 * 0.20, places=6)

    def test_a_fifth_of_the_columns_wind(self):
        columns = terrains.columns_of(terrains.STAIR_TERRAINS, terrains.winding_names(terrains.STAIR_TERRAINS))
        self.assertEqual(sum(columns), 4)


class Rewards(unittest.TestCase):
    def robot(self, feet, heading=0.0):
        data = SimpleNamespace(
            body_link_pos_w=SimpleNamespace(torch=torch.tensor([feet])),
            heading_w=SimpleNamespace(torch=torch.tensor([heading])),
        )
        return SimpleNamespace(scene={"robot": SimpleNamespace(data=data)})

    def test_push_rods_share_their_travel(self):
        names = ["l_ankle", "l_ankle_roll", "r_ankle", "r_ankle_roll"]

        def beyond(*degrees):
            angles = SimpleNamespace(torch=torch.tensor([[math.radians(a) for a in degrees]]))
            asset = SimpleNamespace(
                data=SimpleNamespace(joint_pos=angles),
                find_joints=lambda wanted, preserve_order: ([names.index(name) for name in wanted], wanted),
            )
            env = SimpleNamespace(scene={"robot": asset}, num_envs=1, device="cpu")
            return mdp.rods_beyond_travel(SimpleNamespace(params={}), env)(env, 0.0).item()

        self.assertEqual(beyond(-48, 0, 32, 0), 0.0)  # each foot at one end of its travel
        self.assertEqual(beyond(-8, 22, -20, -22), 0.0)
        self.assertGreater(beyond(-48, 15, 0, 0), 0.05)  # far up and sideways at once
        self.assertAlmostEqual(beyond(-48, 15, 0, 0), beyond(0, 0, -48, -15), places=6)

    def test_feet_too_close(self):
        feet = SimpleNamespace(name="robot", body_ids=[0, 1])
        apart, crossed = [[0.0, 0.06, 0.0], [0.0, -0.06, 0.0]], [[0.3, 0.01, 0.0], [0.0, -0.01, 0.0]]
        self.assertEqual(mdp.feet_too_close(self.robot(apart), 0.10, True, feet).item(), 0.0)
        self.assertAlmostEqual(mdp.feet_too_close(self.robot(crossed), 0.10, True, feet).item(), 0.8, places=5)
        self.assertEqual(mdp.feet_too_close(self.robot(crossed), 0.10, False, feet).item(), 0.0)
        # The same feet after the robot has turned left by 90 degrees.
        turned = [[-0.01, 0.3, 0.0], [0.01, 0.0, 0.0]]
        self.assertAlmostEqual(
            mdp.feet_too_close(self.robot(turned, math.pi / 2), 0.10, True, feet).item(), 0.8, places=5
        )


if __name__ == "__main__":
    unittest.main()
