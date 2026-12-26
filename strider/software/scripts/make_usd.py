"""Writes both robots as USD files, with their motor data, for the training package.

    python make_usd.py [output folder]

Everything comes from robots.py, so change a size, mass or motor there and run this again. It needs `usd-core` or
Isaac Lab's Python, because it uses the `pxr` library.
"""

import json
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np
import robots
from parts import combine
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

DEFAULT_FOLDER = Path(__file__).resolve().parent.parent / "companion_lab" / "companion_lab" / "robots"

RUBBER, HARD = "rubber", "hard"


def box(centre, half, surface=HARD):
    return {"kind": "box", "centre": centre, "half": half, "surface": surface}


def ball(centre, radius, surface=HARD):
    return {"kind": "ball", "centre": centre, "radius": radius, "surface": surface}


def rod(start, end, radius, surface=HARD):
    return {"kind": "rod", "start": start, "end": end, "radius": radius, "surface": surface}


def arm_colliders(arms):
    shapes = {"head": [ball((0, 0, 0.11), 0.085)]}
    for side in "lr":
        shapes[f"{side}_upper_arm"] = [rod((0, 0, -0.06), (0, 0, -arms.upper), 0.032)]
        shapes[f"{side}_forearm"] = [rod((0, 0, -0.03), (0, 0, -arms.fore + 0.02), 0.022)]
        shapes[f"{side}_hand"] = [box((0, 0, -0.0735), (0.018, 0.037, 0.0745))]
    return shapes


def strider_colliders(spec):
    shapes = arm_colliders(spec.arms)
    top = spec.arms.shoulder_height
    shapes["base"] = [box((-0.030, 0, 0.084), (0.065, 0.100, 0.034)), box((0, 0, top - 0.07), (0.055, 0.085, 0.11))]
    length, middle = spec.toe + spec.heel, (spec.toe - spec.heel) / 2
    for side in "lr":
        shapes[f"{side}_thigh"] = [rod((0, 0, -0.03), (0, 0, -spec.thigh), 0.032)]
        shapes[f"{side}_shin"] = [
            rod((0.004, 0, -0.06), (0.004, 0, -0.14), 0.029),
            rod((0, 0, -0.14), (0, 0, -spec.shin + 0.02), 0.017),
        ]
        sole = (length / 2, spec.half_foot, 0.013)
        shapes[f"{side}_foot"] = [box((middle, 0, -spec.ankle_height + 0.013), sole, RUBBER)]
    return shapes


def centaur_colliders(spec):
    shapes = arm_colliders(spec.arms)
    top = spec.arms.shoulder_height
    middle, half, deep, axle = (spec.nose - 0.195) / 2, (spec.nose + 0.195) / 2, spec.belly - 0.002, 0.119
    shapes["base"] = [
        box((middle, 0, 0), (half, 0.035, deep)),
        box((-0.078, 0, 0.044), (0.117, 0.035, 0.011)),  # the battery bay's roof
        *(box((x, 0, 0), (0.028, axle, deep)) for x in (spec.nose - 0.028, -0.167)),
    ]
    shapes["torso"] = [box((0, 0, top - 0.07), (0.055, 0.085, 0.11))]
    for leg in robots.LEGS:
        shapes[f"{leg}_thigh"] = [rod((0, 0, 0), (0, 0, -spec.thigh), 0.032)]
        shapes[f"{leg}_shin"] = [rod((0, 0, -0.10), (0, 0, -spec.shin + 0.02), 0.012)]
        shapes[f"{leg}_foot"] = [ball((0, 0, 0), spec.ball, RUBBER)]
    return shapes


def colour_of(rgba):
    return [Gf.Vec3f(*[float(v) for v in rgba[:3]])]


def turn_from_z(direction):
    """Quaternion that turns the z axis into a direction."""
    turn = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*[float(v) for v in direction])).GetQuat()
    return Gf.Quatf(turn)


def place(prim, centre, quaternion=None, scale=None):
    shape = UsdGeom.Xformable(prim)
    shape.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in centre]))
    if quaternion is not None:
        shape.AddOrientOp().Set(quaternion)
    if scale is not None:
        shape.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in scale]))


def add_shape(stage, path, shape):
    """One collision shape."""
    if shape["kind"] == "box":
        prim = UsdGeom.Cube.Define(stage, path)
        prim.CreateSizeAttr(2.0)
        place(prim, shape["centre"], scale=shape["half"])
    elif shape["kind"] == "ball":
        prim = UsdGeom.Sphere.Define(stage, path)
        prim.CreateRadiusAttr(shape["radius"])
        place(prim, shape["centre"])
    else:
        start, end = np.array(shape["start"], float), np.array(shape["end"], float)
        prim = UsdGeom.Capsule.Define(stage, path)
        prim.CreateAxisAttr("Z")
        prim.CreateRadiusAttr(shape["radius"])
        prim.CreateHeightAttr(float(np.linalg.norm(end - start)))
        place(prim, (start + end) / 2, turn_from_z(end - start))
    prim.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(prim.GetPrim())


def add_visual(stage, path, model, geom):
    """One shape to look at, copied from the MuJoCo model."""
    kind, size = model.geom_type[geom], model.geom_size[geom]
    centre, (w, x, y, z) = model.geom_pos[geom], model.geom_quat[geom]
    turn, scale = Gf.Quatf(float(w), float(x), float(y), float(z)), None
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        prim, scale = UsdGeom.Cube.Define(stage, path), size
        prim.CreateSizeAttr(2.0)
    elif kind in (mujoco.mjtGeom.mjGEOM_ELLIPSOID, mujoco.mjtGeom.mjGEOM_SPHERE):
        prim = UsdGeom.Sphere.Define(stage, path)
        prim.CreateRadiusAttr(1.0)
        scale = size if kind == mujoco.mjtGeom.mjGEOM_ELLIPSOID else (size[0],) * 3
    else:
        maker = UsdGeom.Capsule if kind == mujoco.mjtGeom.mjGEOM_CAPSULE else UsdGeom.Cylinder
        prim = maker.Define(stage, path)
        prim.CreateAxisAttr("Z")
        prim.CreateRadiusAttr(float(size[0]))
        prim.CreateHeightAttr(float(2 * size[1]))
    prim.CreateDisplayColorAttr(colour_of(model.geom_rgba[geom]))
    place(prim, centre, turn, scale)


def motor_data(drives):
    """What the training package needs to know about each joint's motor."""
    data = {}
    for joint, drive in drives.items():
        data[joint] = {
            "motor": drive.motor,
            "stall_torque": round(drive.peak, 3),
            "torque_limit": round(drive.most, 3),
            "rated_torque": round(drive.rated, 3),
            "no_load_speed": round(drive.speed, 3),
            "rotor_inertia": round(drive.inertia, 6),
            "drag": round(drive.drag, 3),
        }
    return data


def write(name, xml, builder, colliders, folder):
    """One robot as a USD file, with a JSON file of its motor data beside it."""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[:3] = 0
    mujoco.mj_forward(model, data)
    path = folder / f"{name}.usda"
    path.unlink(missing_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(root.GetPrim())
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    UsdGeom.Scope.Define(stage, f"/{name}/joints")
    names = [model.body(i).name for i in range(model.nbody)]
    for i in range(1, model.nbody):
        body, position = names[i], data.xpos[i]
        main, cross, foot = split(body, builder.parts[body])
        path_of = f"/{name}/{body}"
        add_body(stage, path_of, position, main)
        for k, geom in enumerate(np.flatnonzero(model.geom_bodyid == i)):
            add_visual(stage, f"{path_of}/look_{k}", model, geom)
        for k, shape in enumerate(colliders.get(body, [])):
            add_shape(stage, f"{path_of}/collider_{k}", shape)
        if names[model.body_parentid[i]] != "world":
            add_hinges(stage, name, model, i, names, position, cross)
        if foot:
            add_foot(stage, name, body, position, foot, colliders)
    stage.GetRootLayer().Save()
    (folder / f"{name}.json").write_text(json.dumps(motor_data(builder.drives), indent=1) + "\n")
    return path


def split(body, parts):
    """The parts of a body, those of its ankle cross and those of a foot fixed to it.

    USD joins two bodies with each joint, so the cross between the two ankle axes is a body of its own. Centaur's
    feet are too, so that a contact sensor can tell a foot from a shin.
    """
    cross = [p for p in parts if p.name == "ankle cross"]
    foot = [p for p in parts if p.name == "foot"] if body.endswith("_shin") else []
    return [p for p in parts if p not in cross + foot], cross, foot


def add_body(stage, path, position, parts):
    mass, centre, inertia = combine(parts)
    values, axes = np.linalg.eigh(np.array(inertia))
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    quaternion = np.zeros(4)
    mujoco.mju_mat2Quat(quaternion, axes.flatten())
    prim = UsdGeom.Xform.Define(stage, path)
    place(prim, position)
    UsdPhysics.RigidBodyAPI.Apply(prim.GetPrim())
    api = UsdPhysics.MassAPI.Apply(prim.GetPrim())
    api.CreateMassAttr(float(mass))
    api.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in centre]))
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in values]))
    api.CreatePrincipalAxesAttr(Gf.Quatf(*[float(v) for v in quaternion]))


def add_joint(joint, parent, child, position):
    joint.CreateBody0Rel().SetTargets([Sdf.Path(parent)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(child)])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in position]))
    joint.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))


def add_hinges(stage, name, model, i, names, where, cross):
    """The joints between a body and its parent, with the ankle cross between two of them."""
    parent, position = f"/{name}/{names[model.body_parentid[i]]}", model.body_pos[i]
    joints = range(model.body_jntadr[i], model.body_jntadr[i] + model.body_jntnum[i])
    for joint in joints:
        child = f"/{name}/{names[i]}"
        if joint != joints[-1]:
            child += "_cross"
            add_body(stage, child, where, cross)
        hinge = UsdPhysics.RevoluteJoint.Define(stage, f"/{name}/joints/{model.joint(joint).name}")
        add_joint(hinge, parent, child, position)
        axis = model.jnt_axis[joint]
        assert np.allclose(sorted(axis), (0, 0, 1)), "every axis must point along +x, +y or +z"
        hinge.CreateAxisAttr("XYZ"[int(np.argmax(axis))])
        low, high = np.degrees(model.jnt_range[joint])
        hinge.CreateLowerLimitAttr(float(low))
        hinge.CreateUpperLimitAttr(float(high))
        UsdPhysics.DriveAPI.Apply(hinge.GetPrim(), "angular").CreateTypeAttr("force")
        parent, position = child, (0, 0, 0)


def add_foot(stage, name, shin, shin_position, parts, colliders):
    """A foot as a body of its own, with its origin at its centre, fixed to the shin."""
    (part,) = parts
    body = shin.replace("_shin", "_foot")
    path = f"/{name}/{body}"
    add_body(stage, path, shin_position + np.array(part.centre), [replace(part, centre=(0, 0, 0))])
    for k, shape in enumerate(colliders[body]):
        add_shape(stage, f"{path}/collider_{k}", shape)
    joint = UsdPhysics.FixedJoint.Define(stage, f"/{name}/joints/{body}")
    add_joint(joint, f"/{name}/{shin}", path, part.centre)


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_FOLDER
    folder.mkdir(parents=True, exist_ok=True)
    spec = robots.StriderSpec()
    print(write("strider", *robots.strider(spec), strider_colliders(spec), folder))
    rods = {
        "pitch": round(spec.horn / spec.crank, 4),
        "roll": round(spec.rods / spec.crank, 4),
        "level": round(float(np.radians(spec.level)), 4),
        "travel": robots.ROD_TRAVEL,
    }
    (folder / "strider_rods.json").write_text(json.dumps(rods, indent=1) + "\n")
    spec = robots.CentaurSpec()
    print(write("centaur", *robots.centaur(spec), centaur_colliders(spec), folder))


if __name__ == "__main__":
    main()
