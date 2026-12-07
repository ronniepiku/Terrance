"""Convert the CROSS-exported Terrance URDF to a MuJoCo MJCF for Gate 1.

Adds what the skeleton URDF lacks: a floor, a free joint on the pelvis,
simple box collision geoms (from the set_masses.FCMacro box model, robot frame
at the home pose, mm), position actuators with the URDF effort limits, and a
'home' keyframe. Inertials are copied exactly from the URDF.

Usage:  python urdf_to_mjcf.py Terrance.urdf terrance.xml [hip_half_spacing_mm]
"""
import sys
import math
import xml.etree.ElementTree as ET
import numpy as np

# Same boxes as set_masses.FCMacro: centre (left side) and size, mm, robot frame.
BOXES = {
    "pelvis": ((0, 0, 40), (140, 220, 80)),
    "torso": ((0, 0, 95), (120, 220, 110)),
    "hip_yaw_link": ((0, 55, -10), (80, 80, 45)),
    "hip_roll_link": ((0, 55, -30), (90, 60, 90)),
    "thigh": ((0, 55, -80), (70, 70, 160)),
    "shank": ((0, 55, -230), (60, 60, 160)),
    "ankle_link": ((0, 55, -350), (40, 40, 30)),
    "foot": ((15, 55, -387.5), (150, 75, 25)),   # sole exactly at z = -400 (ground)
    "shoulder_link": ((0, 135, 85), (45, 40, 40)),
    "upper_arm": ((0, 135, -15), (40, 40, 130)),
    "forearm": ((0, 135, -105), (30, 30, 120)),
    "hand": ((0, 135, -180), (40, 60, 50)),
    "fingers": ((0, 135, -215), (20, 50, 30)),
    "neck": ((0, 0, 122), (40, 40, 30)),
    "head": ((0, 0, 165), (210, 220, 120)),
    "head_upper": ((0, 0, 265), (210, 220, 140)),
}
BASE_HEIGHT = 0.400  # pelvis underside above ground, m


def boxes():
    out = {}
    for name, (c, s) in BOXES.items():
        if c[1] == 0:
            out[name] = (c, s)
        else:
            out["l_" + name] = (c, s)
            out["r_" + name] = ((c[0], -c[1], c[2]), s)
    return out


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p),
                                                 math.sin(p), math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return (w, x, y, z)


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def parse_origin(el):
    o = el.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
    return np.array(xyz), rpy_to_R(*rpy)


def convert(urdf_path, out_path, hip_y_mm=None, thigh_mm=None, shank_mm=None):
    """hip_y_mm: optional hip half-spacing override (default 55). Moves the hip yaw
    joints and shifts every leg box (all leg boxes sit at |y| = 55) to match."""
    root = ET.parse(urdf_path).getroot()
    dT = (thigh_mm - 160.0) if thigh_mm is not None else 0.0     # extension in mm
    dS = (shank_mm - 160.0) if shank_mm is not None else 0.0
    for jn, mm in (("knee", thigh_mm), ("ankle_pitch", shank_mm)):
        if mm is not None:
            for j in root.findall("joint"):
                if j.get("name") in (f"l_{jn}", f"r_{jn}"):
                    o = j.find("origin"); xyz = o.get("xyz").split()
                    xyz[0] = f"{mm / 1000:.6g}"; o.set("xyz", " ".join(xyz))
    if hip_y_mm is not None:
        for j in root.findall("joint"):
            if j.get("name") in ("l_hip_yaw", "r_hip_yaw"):
                o = j.find("origin")
                xyz = o.get("xyz").split()
                xyz[1] = f"{(1 if j.get('name')[0] == 'l' else -1) * hip_y_mm / 1000:.6g}"
                o.set("xyz", " ".join(xyz))
    links = {l.get("name"): l for l in root.findall("link")}
    G_PER_MM = 0.001                 # kg per mm of extra thigh or shank (tube, printed ends, belt run)
    for nm, d_mm, w in (("thigh", dT, 0.070), ("shank", dS, 0.060)):
        if d_mm == 0:
            continue
        for side in "lr":
            inert = links[f"{side}_{nm}"].find("inertial")
            m0 = float(inert.find("mass").get("value"))
            m1 = m0 + G_PER_MM * d_mm
            o = inert.find("origin"); xyz = o.get("xyz").split()
            xyz[0] = f"{float(xyz[0]) + d_mm / 2000:.6g}"; o.set("xyz", " ".join(xyz))
            Lb = 0.160 + d_mm / 1000                                 # box model of the link
            I = inert.find("inertia")
            I.set("ixx", f"{m1 / 12 * 2 * w * w:.6g}")
            I.set("iyy", f"{m1 / 12 * (w * w + Lb * Lb):.6g}")
            I.set("izz", f"{m1 / 12 * (w * w + Lb * Lb):.6g}")
            inert.find("mass").set("value", f"{m1:.6g}")
    joints = root.findall("joint")
    children = {}
    child_of = {}
    for j in joints:
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        children.setdefault(p, []).append(j)
        child_of[c] = j
    roots = [n for n in links if n not in child_of]
    assert len(roots) == 1, f"expected one root link, got {roots}"
    bx = boxes()
    if dT or dS:
        def shift(c, sz, dz_c, dz_s):
            return ((c[0], c[1], c[2] + dz_c), (sz[0], sz[1], sz[2] + dz_s))
        moves = {"thigh": (-dT / 2, dT), "shank": (-dT - dS / 2, dS),
                 "ankle_link": (-dT - dS, 0), "foot": (-dT - dS, 0)}
        bx = {k: (shift(c, sz, *moves[k[2:]]) if k[2:] in moves else (c, sz)) for k, (c, sz) in bx.items()}
    if hip_y_mm is not None:
        bx = {k: ((c[0], math.copysign(hip_y_mm, c[1]), c[2]) if abs(c[1]) == 55 else c, sz)
              for k, (c, sz) in bx.items()}

    m = ET.Element("mujoco", model=root.get("name"))
    ET.SubElement(m, "compiler", angle="radian", inertiafromgeom="false", autolimits="true")
    ET.SubElement(m, "option", timestep="0.002", integrator="implicitfast")
    d = ET.SubElement(m, "default")
    ET.SubElement(d, "geom", contype="2", conaffinity="1", density="0", rgba="0.85 0.75 0.55 0.6",
                  friction="0.9 0.02 0.001")
    ET.SubElement(d, "joint", damping="0.5", armature="0.01")
    asset = ET.SubElement(m, "asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", width="512", height="512",
                  rgb1="0.3 0.35 0.4", rgb2="0.2 0.25 0.3")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8")
    world = ET.SubElement(m, "worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    ET.SubElement(world, "geom", name="floor", type="plane", size="5 5 0.05", material="grid",
                  contype="1", conaffinity="1")
    actuators = []
    fk = {}

    def add_body(parent_el, link_name, pos, R, world_p, world_R):
        fk[link_name] = (world_p, world_R)
        b = ET.SubElement(parent_el, "body", name=link_name, pos=fmt(pos), quat=fmt(R_to_quat(R)))
        if link_name == roots[0]:
            ET.SubElement(b, "freejoint", name="root")
        else:
            j = child_of[link_name]
            jt = j.get("type")
            if jt in ("revolute", "prismatic", "continuous"):
                lim = j.find("limit")
                attrs = dict(name=j.get("name"), axis="0 0 1",
                             type="hinge" if jt != "prismatic" else "slide")
                if lim is not None and jt != "continuous":
                    attrs["range"] = f"{float(lim.get('lower')):.6g} {float(lim.get('upper')):.6g}"
                ET.SubElement(b, "joint", **attrs)
                eff = float(lim.get("effort")) if lim is not None else 1.0
                actuators.append((j.get("name"), jt, eff))
        inert = links[link_name].find("inertial")
        if inert is not None:
            ip, iR = parse_origin(inert)
            I = inert.find("inertia")
            g = lambda k: float(I.get(k))
            full = [g("ixx"), g("iyy"), g("izz"), g("ixy"), g("ixz"), g("iyz")]
            # rotate the tensor by the inertial origin's rotation (identity from CROSS)
            T = np.array([[full[0], full[3], full[4]], [full[3], full[1], full[5]], [full[4], full[5], full[2]]])
            T = iR @ T @ iR.T
            ET.SubElement(b, "inertial", pos=fmt(ip), mass=inert.find("mass").get("value"),
                          fullinertia=fmt([T[0, 0], T[1, 1], T[2, 2], T[0, 1], T[0, 2], T[1, 2]]))
        if link_name in bx:
            c, s = bx[link_name]
            cw = np.array(c) / 1000.0
            local = world_R.T @ (cw - world_p)
            # box axes are robot-frame axes: express as a geom quaternion
            ET.SubElement(b, "geom", name=link_name + "_box", type="box",
                          size=fmt(np.array(s) / 2000.0), pos=fmt(local), quat=fmt(R_to_quat(world_R.T)))
        for j in children.get(link_name, []):
            p, Rj = parse_origin(j)
            c = j.find("child").get("link")
            add_body(b, c, p, Rj, world_p + world_R @ p, world_R @ Rj)

    add_body(world, roots[0], np.array([0, 0, BASE_HEIGHT + (dT + dS) / 1000.0]), np.eye(3), np.array([0, 0, 0.0]), np.eye(3))

    act = ET.SubElement(m, "actuator")
    for name, jt, eff in actuators:
        kp = 2000 if jt == "prismatic" else (300 if eff >= 30 else 100 if eff >= 10 else 40 if eff >= 5 else 10)
        ET.SubElement(act, "position", name=name, joint=name, kp=str(kp), kv=str(kp / 20),
                      forcerange=f"{-eff:g} {eff:g}")
    ET.indent(m)
    ET.ElementTree(m).write(out_path)
    return fk


if __name__ == "__main__":
    convert(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else None)
