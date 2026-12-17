"""Build terrance_walk.xml (legs-only walking model) from sim/terrance.xml.

Arms, neck, head flap and grippers keep their mass but are welded (their joints and
actuators are removed), so the policy controls only the 12 leg joints. Adds the
sites, sensors, foot geoms, floor and home keyframe the walking environment needs.

    python make_walk_xml.py ../terrance.xml terrance_walk/xmls/terrance_walk.xml
"""
import sys
import numpy as np
import mujoco
import xml.etree.ElementTree as ET

LEG_JOINTS = [f"{s}_{j}" for s in "lr" for j in
              ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
# Default (standing) leg pose in rad: slightly crouched, foot flat (hip + knee + ankle = 0).
HOME = {"hip_pitch": -0.35, "knee": 0.70, "ankle_pitch": -0.35}


def build(src, dst):
    tree = ET.parse(src)
    root = tree.getroot()
    for j in list(root.iter("joint")):
        if j.get("name") not in LEG_JOINTS:
            for parent in root.iter():
                if j in list(parent):
                    parent.remove(j)
    act = root.find("actuator")
    for a in list(act):
        if a.get("joint") not in LEG_JOINTS:
            act.remove(a)

    body = {b.get("name"): b for b in root.iter("body")}
    pelvis = body["pelvis"]
    ET.SubElement(pelvis, "site", name="imu", pos="0 0 0.04")
    for s in "lr":
        foot = body[f"{s}_foot"]
        for g in foot.findall("geom"):
            if g.get("name") == f"{s}_foot_box":
                g.set("name", f"{s}_foot1")
        ET.SubElement(foot, "site", name=f"{s}_foot", pos="0.0375 0 0.0")

    sensor = ET.SubElement(root, "sensor")
    for name, typ, extra in [
        ("upvector", "framezaxis", {"objtype": "site", "objname": "imu"}),
        ("global_linvel", "framelinvel", {"objtype": "site", "objname": "imu"}),
        ("global_angvel", "frameangvel", {"objtype": "site", "objname": "imu"}),
        ("local_linvel", "velocimeter", {"site": "imu"}),
        ("accelerometer", "accelerometer", {"site": "imu"}),
        ("gyro", "gyro", {"site": "imu"}),
    ]:
        ET.SubElement(sensor, typ, name=name, **extra)
    for s in "lr":
        ET.SubElement(sensor, "framepos", name=f"{s}_foot_pos", objtype="site", objname=f"{s}_foot")
        ET.SubElement(sensor, "framelinvel", name=f"{s}_foot_global_linvel", objtype="site",
                      objname=f"{s}_foot")
        ET.SubElement(sensor, "contact", name=f"{s}_foot1_floor_found", geom1=f"{s}_foot1",
                      geom2="floor", reduce="mindist", num="1", data="found")
    tree.write(dst)

    # Add the home keyframe with the pelvis height that puts the soles on the floor.
    m = mujoco.MjModel.from_xml_path(dst)
    d = mujoco.MjData(m)
    q = np.zeros(m.nq)
    q[3] = 1
    for s in "lr":
        for k, v in HOME.items():
            q[m.joint(f"{s}_{k}").qposadr[0]] = v
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    low = min(d.geom_xpos[m.geom(f"{s}_foot1").id][2] - 0.0125 for s in "lr")  # box half height
    q[2] = d.qpos[2] - low + 0.001
    key = ET.SubElement(root, "keyframe")
    ET.SubElement(key, "key", name="home", qpos=" ".join(f"{x:.6g}" for x in q),
                  ctrl=" ".join(f"{x:.6g}" for x in q[7:]))
    ET.indent(tree)
    tree.write(dst)
    return q


if __name__ == "__main__":
    q = build(sys.argv[1], sys.argv[2])
    print("home qpos", np.round(q, 4))
