"""Gate 1 checks for terrance.xml: load, joint positions vs CSV, mass/CoM,
joint axes, standing test, and static knee/hip torque in a stair-height crouch."""
import csv, sys
import numpy as np
import mujoco

xml, csv_path = sys.argv[1], sys.argv[2]
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
print(f"loaded: {m.nbody-1} bodies, {m.njnt-1} joints (+free), {m.nu} actuators")

axis_map = {"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}
bad = 0
for r in csv.DictReader(open(csv_path)):
    exp = np.array([float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"]) + 400]) / 1000
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, r["joint"])
    if r["type"] == "fixed":
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, r["child_link"])
        pos, ax = d.xpos[bid], None
    else:
        pos, ax = d.xanchor[jid], d.xaxis[jid]
    ok = np.allclose(pos, exp, atol=1e-4)
    if ax is not None and r["axis"] in axis_map:
        ok &= np.allclose(ax, axis_map[r["axis"]], atol=1e-4)
    bad += not ok
    if not ok:
        print("MISMATCH", r["joint"], pos, ax, exp)
print(f"joint positions/axes vs CSV: {26-bad}/26 ok")
failed = bad > 0
mass = m.body_subtreemass[1]
com = d.subtree_com[1]
print(f"total mass {mass:.3f} kg, CoM {com*1000} mm (z above ground)")

# standing test: hold home pose 5 s
for t in range(int(5 / m.opt.timestep)):
    mujoco.mj_step(m, d)
tilt = np.degrees(2*np.arccos(min(1, abs(d.qpos[3]))))
print(f"standing 5 s: pelvis height {d.qpos[2]*1000:.1f} mm (start 400), tilt {tilt:.2f} deg")
failed |= not (d.qpos[2] > 0.38 and tilt < 5)

# static crouch: hip -40, knee 80, ankle -40 deg (deep step-up posture)
mujoco.mj_resetData(m, d)
q = {"hip_pitch": -40, "knee": 80, "ankle_pitch": -40}
for s in "lr":
    for k, v in q.items():
        a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_{k}")
        d.ctrl[a] = np.radians(v)
for t in range(int(4 / m.opt.timestep)):
    mujoco.mj_step(m, d)
print(f"crouch 4 s: pelvis height {d.qpos[2]*1000:.0f} mm, tilt "
      f"{np.degrees(2*np.arccos(min(1,abs(d.qpos[3])))):.1f} deg")
for k in ["hip_pitch", "knee", "ankle_pitch", "hip_roll"]:
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"l_{k}")
    print(f"  l_{k}: torque {d.actuator_force[a]:+.2f} N·m (limit {m.actuator_forcerange[a][1]:g})")

if failed:
    sys.exit("CHECK FAILED")
print("all checks passed")
