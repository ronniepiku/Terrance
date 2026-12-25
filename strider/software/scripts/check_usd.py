"""Checks the training files against the MuJoCo models they came from: mass, centre of mass, joints and limits.

    python check_usd.py

Needs the same Python as make_usd.py.
"""

import json

import make_usd
import mujoco
import numpy as np
import robots
from pxr import Usd, UsdGeom, UsdPhysics

FOLDER = make_usd.DEFAULT_FOLDER


def compare(name, xml):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[:3] = 0
    mujoco.mj_forward(model, data)
    stage = Usd.Stage.Open(str(FOLDER / f"{name}.usda"))
    mass, moment, joints = 0.0, np.zeros(3), {}
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.MassAPI):
            api = UsdPhysics.MassAPI(prim)
            own, centre = api.GetMassAttr().Get(), np.array(api.GetCenterOfMassAttr().Get())
            where = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation())
            mass += own
            moment += own * (where + centre)
            assert min(api.GetDiagonalInertiaAttr().Get()) > 0, prim.GetPath()
        if prim.IsA(UsdPhysics.RevoluteJoint):
            joint = UsdPhysics.RevoluteJoint(prim)
            joints[prim.GetName()] = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
    ours = {model.joint(j).name: tuple(np.degrees(model.jnt_range[j])) for j in range(1, model.njnt)}
    assert abs(mass - model.body_subtreemass[1]) < 1e-3, (mass, model.body_subtreemass[1])
    assert np.abs(moment / mass - data.subtree_com[1]).max() < 1e-4, (moment / mass, data.subtree_com[1])
    assert joints.keys() == ours.keys()
    assert all(np.allclose(joints[j], ours[j], atol=1e-3) for j in ours)
    motors = json.loads((FOLDER / f"{name}.json").read_text())
    assert motors.keys() == ours.keys()
    print(f"{name}: {len(joints)} joints, {mass:.2f} kg and the centre of mass match")


if __name__ == "__main__":
    compare("strider", robots.strider()[0])
    compare("centaur", robots.centaur()[0])
