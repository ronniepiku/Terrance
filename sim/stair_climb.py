"""Scripted dynamic climb of one 200 mm step (Gate 1). WORK IN PROGRESS: it does not get past the foot lift.

With the current 160 mm thigh and shank no foot-lift path onto a 200 mm riser exists inside the
joint ranges (see leg_length_sweep.py, docs/gate1-stair-study.md); the script runs the reach, lean
and weight-shift phases, then the robot falls when the left foot lifts. Use a smaller riser or longer
legs (edit RISER and the waypoints) to continue.


Waypoints (pelvis pose, which feet and hands are placed where) are solved by
inverse kinematics with the Rig from contact_study.py. The joint targets are
interpolated between waypoints and fed to the position actuators, and MuJoCo
simulates contacts, balance and joint torque limits (actuator force ranges are
the peak ratings). Prints how each phase went and the peak torque per joint.

Usage: python stair_climb.py terrance.xml out_dir
"""
import sys, csv
import numpy as np
import mujoco
from contact_study import Rig, SHOULDER_Y

RISER = 0.20
STEP_EDGE = 0.20
HAND_Z = RISER + 0.03       # fingers origin sits 30 mm above the step top (box hangs below it)


def add_step(xml_in):
    s = open(xml_in).read()
    step = (f'<geom name="step" type="box" pos="{STEP_EDGE + 0.6} 0 {RISER / 2}" size="0.6 0.6 {RISER / 2}" '
            f'contype="1" conaffinity="1" rgba="0.6 0.6 0.65 1"/>')
    return s.replace('<body name="pelvis"', step + '\n    <body name="pelvis"', 1)


def ank(s, x, z=0.05):
    return (x, 0.055 if s == "l" else -0.055, z)


def lift(s, x, z):
    """Lifted foot: position target only, orientation free."""
    return ank(s, x, z) + ("free",)


# name, seconds, pelvis (x, y, z, pitch deg), left foot, right foot, hands x (None = arms hang), swing legs
WAYPOINTS = [
    ("stand",             1.0, (0.10, 0.00, 0.400, 0),  ank("l", 0.10), ank("r", 0.10), None, ""),
    ("reach, lean",       2.5, (0.15, 0.00, 0.375, 0),  ank("l", 0.10), ank("r", 0.10), 0.25, ""),
    ("shift to R foot",   1.5, (0.15, -0.05, 0.375, 0), ank("l", 0.10), ank("r", 0.10), 0.25, ""),
    ("L foot up",         1.2, (0.15, -0.05, 0.375, 0), lift("l", 0.08, 0.20), ank("r", 0.10), 0.25, ""),
    ("L foot higher",     1.2, (0.15, -0.05, 0.375, 0), lift("l", 0.08, 0.28), ank("r", 0.10), 0.25, ""),
    ("L foot forward",    1.2, (0.16, -0.05, 0.375, 0), lift("l", 0.18, 0.30), ank("r", 0.10), 0.25, ""),
    ("L foot over step",  1.2, (0.16, -0.05, 0.375, 0), lift("l", 0.26, 0.28), ank("r", 0.10), 0.25, ""),
    ("L foot on step",    1.5, (0.18, -0.03, 0.375, 0), ank("l", 0.28, 0.25), ank("r", 0.10), 0.25, ""),
    ("weight to L",       1.5, (0.20, 0.00, 0.385, 10), ank("l", 0.28, 0.25), ank("r", 0.10), 0.25, ""),
    ("R foot lifts",      1.5, (0.23, 0.00, 0.400, 20), ank("l", 0.28, 0.25), None, 0.25, "r"),
    ("hands off, rise",   2.5, (0.25, 0.06, 0.425, 40), ank("l", 0.28, 0.25), None, None, "r"),
    ("rise",              2.5, (0.28, 0.06, 0.500, 20), ank("l", 0.28, 0.25), None, None, "r"),
    ("stand tall on L",   2.0, (0.28, 0.06, 0.580, 0),  ank("l", 0.28, 0.25), None, None, "r"),
    ("R foot up",         2.5, (0.28, 0.06, 0.580, 0),  ank("l", 0.28, 0.25), lift("r", 0.28, 0.33), None, ""),
    ("R foot down",       1.5, (0.28, 0.03, 0.580, 0),  ank("l", 0.28, 0.25), ank("r", 0.28, 0.25), None, ""),
    ("centre",            1.5, (0.28, 0.00, 0.600, 0),  ank("l", 0.28, 0.25), ank("r", 0.28, 0.25), None, ""),
]


def solve_waypoints(rig):
    targets = []
    for name, dur, pel, lf, rf, hx, swing in WAYPOINTS:
        feet = {"l": lf, "r": rf}
        hands = {"l": (hx, SHOULDER_Y, HAND_Z), "r": (hx, -SHOULDER_Y, HAND_Z)} if hx else {"l": None, "r": None}
        ok, viol = rig.pose((pel[0], pel[1], pel[2], np.radians(pel[3])), feet, hands, swing)
        m = rig.m
        q = {j: rig.d.qpos[rig.qadr[j]] for j in rig.dof if j != "root"}
        print(f"IK {name:18} {'ok' if ok else 'NOT REACHED':11} limit violation {viol:.3f} rad")
        targets.append((name, dur, pel, q))
    return targets


def run(xml, out_dir):
    rig = Rig(xml)
    targets = solve_waypoints(rig)
    m = mujoco.MjModel.from_xml_string(add_step(xml))
    d = mujoco.MjData(m)
    names = [m.actuator(i).name for i in range(m.nu)]
    joint_of = {n: n for n in names}
    qadr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
    lim = np.array([m.actuator_forcerange[i][1] for i in range(m.nu)])
    d.qpos[:3] = [0.10, 0.0, 0.40]
    mujoco.mj_forward(m, d)
    ctrl_of = lambda q: np.array([q[n] for n in names])
    d.ctrl[:] = ctrl_of(targets[0][3])
    for j in names: d.qpos[qadr[j]] = targets[0][3][j]
    mujoco.mj_forward(m, d)
    rows, t, peak_util = [], 0.0, np.zeros(m.nu)
    fell = False
    for k in range(1, len(targets)):
        name, dur, pel, q1 = targets[k]
        c0, c1 = d.ctrl.copy(), ctrl_of(q1)
        n = int(dur / m.opt.timestep)
        phase_util = np.zeros(m.nu); sat = np.zeros(m.nu)
        for i in range(n):
            a = 0.5 - 0.5 * np.cos(np.pi * (i + 1) / n)        # smooth ease in and out
            d.ctrl[:] = c0 + a * (c1 - c0)
            mujoco.mj_step(m, d)
            u = np.abs(d.actuator_force) / lim
            phase_util = np.maximum(phase_util, u); sat += (u > 0.98)
            if i % 25 == 0:
                rows.append([round(t + i * m.opt.timestep, 3), name, *np.round(d.qpos[:7], 4),
                             *np.round(d.actuator_force, 2)])
        t += dur
        peak_util = np.maximum(peak_util, phase_util)
        up = d.qpos[3:7]
        tilt = np.degrees(2 * np.arccos(min(1, abs(up[0]))))
        w = int(np.argmax(phase_util))
        print(f"{name:18} t={t:5.1f}s  pelvis ({d.qpos[0]*1000:4.0f},{d.qpos[1]*1000:4.0f},{d.qpos[2]*1000:4.0f}) mm "
              f"(target {pel[0]*1000:.0f},{pel[1]*1000:.0f},{pel[2]*1000:.0f}), tilt {tilt:4.0f} deg, "
              f"worst load {names[w]} {100*phase_util[w]:.0f}% of peak, saturated joints {int((sat>0).sum())}")
        if d.qpos[2] < 0.15 or tilt > 70:
            print("  ROBOT FELL"); fell = True; break
    with open(f"{out_dir}/climb_log.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "phase", "x", "y", "z", "qw", "qx", "qy", "qz", *names]); w.writerows(rows)
    print("\npeak torque over the climb (fraction of peak rating):")
    for i in np.argsort(-peak_util)[:8]:
        print(f"  {names[i]:18} {100*peak_util[i]:5.0f}%   {peak_util[i]*lim[i]:6.2f} N·m")
    print("RESULT:", "fell" if fell else f"pelvis ended at ({d.qpos[0]*1000:.0f},{d.qpos[1]*1000:.0f},{d.qpos[2]*1000:.0f}) mm")
    return not fell


if __name__ == "__main__":
    sys.exit(0 if run(sys.argv[1], sys.argv[2]) else 1)
