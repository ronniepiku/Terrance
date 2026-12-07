"""Maximum riser the legs can step onto, versus leg length (Gate 1).

For each thigh = shank length L (mm) the URDF knee and ankle origins are moved
(kinematics only; boxes and masses are not rescaled). For each riser the script
looks for one pelvis pose (x, height, trunk pitch) from which the left foot can
follow a collision-free path onto the step with every joint inside its range
(path: straight up beside the step, over the edge with a 3 cm margin, onto the
top; right foot flat on the floor; no hands). Kinematic only: balance and
torque are not checked.

Usage: python leg_length_sweep.py Terrance.urdf [L_mm ...]
"""
import sys, itertools, os, tempfile
import numpy as np
import mujoco
from contact_study import Rig
from urdf_to_mjcf import convert


def max_riser(urdf, L, risers):
    xml = os.path.join(tempfile.mkdtemp(), "m.xml")
    convert(urdf, xml, thigh_mm=L, shank_mm=L)
    rig = Rig(xml); m, d = rig.m, rig.d
    gid = m.geom("l_foot_box").id
    zmax = 2 * L / 1000 + 0.08
    def corners():
        pos, R, sz = d.geom_xpos[gid], d.geom_xmat[gid].reshape(3, 3), m.geom_size[gid]
        return [pos + R @ (np.array(s) * sz) for s in itertools.product((-1, 1), repeat=3)]
    def feasible(r, pelvis):
        top = r + 0.08
        path = [(0.10, 0.05 + 0.5 * (top - 0.05)), (0.10, top), (0.16, top + 0.01), (0.22, top + 0.01), (0.28, r + 0.05)]
        for k, (x, z) in enumerate(path):
            ok, v = rig.pose(pelvis, {"l": (x, 0.055, z), "r": (0.10, -0.055, 0.05)}, {"l": None, "r": None}, "")
            if not (ok and v < 1e-3):
                return False
            mujoco.mj_forward(m, d)
            if k < 4 and any(c[0] > 0.195 and c[2] < r + 0.01 for c in corners()):
                return False
        return True
    best = 0
    for r in risers:
        for px, dz, th in itertools.product(np.arange(0.0, 0.21, 0.02), (0.0, 0.02, 0.04, 0.06), (0, 10, 20, 30)):
            if feasible(r, (px, -0.05, zmax - dz, np.radians(th))):
                best = r; break
        else:
            break
    return best


if __name__ == "__main__":
    Ls = [float(v) for v in sys.argv[2:]] or [160, 180, 200, 220]
    for L in Ls:
        r = max_riser(sys.argv[1], L, [x / 1000 for x in range(100, 301, 10)])
        print(f"thigh = shank = {L:.0f} mm (standing pelvis {2*L+80:.0f} mm): largest riser with a foot-lift path {r*1000:.0f} mm  (ratio {r/(2*L/1000):.2f} of leg length)")
