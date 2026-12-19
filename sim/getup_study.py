"""Get-up study (Gate 1, 19 Dec 2026): static feasibility of the key poses of a get-up.

For each pose the script finds a symmetric (sagittal) joint configuration that puts the
listed contacts on the floor (least squares from a seed pose, joint limits respected),
then solves a linear programme for the vertical contact forces that balance the robot
(force and moment equilibrium, forces >= 0) and minimise the largest joint torque as a
fraction of its peak rating. Reports that fraction and the worst joint in each group.

Quasi-static and frictionless-vertical: no inertia, no slip, no impacts, no transitions
between poses. A pose that fails here cannot be part of a get-up; a pose that passes can
still fail while moving (about 2x torque). Feasibility of the sequence is NOT shown.

Usage: python sim/getup_study.py sim/terrance.xml
"""
import sys
import numpy as np
import mujoco
from scipy.optimize import least_squares, linprog

MODEL = sys.argv[1] if len(sys.argv) > 1 else "sim/terrance.xml"
m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
home = d.xpos.copy(), d.xmat.copy()

JN = {m.joint(i).name: i for i in range(m.njnt)}
ACT = [m.joint(m.actuator_trnid[a][0]).name for a in range(m.nu)]
PEAK = {m.joint(m.actuator_trnid[a][0]).name: m.actuator_forcerange[a][1] for a in range(m.nu)}

# Contact points: (body, home-pose world position in mm, left side). Mirrored for the right side.
CONTACT_DEFS = {
    "heel": ("foot", (-45, 55, 0)), "toe": ("foot", (90, 55, 0)),
    "knee": ("shank", (30, 55, 190)),            # front of the shin just below the knee
    "hand": ("fingers", (0, 135, 170)),          # fingertip
    "seat": ("pelvis", (-70, 0, 0)),             # rear edge of the pelvis underside (centre line)
    "thigh": ("thigh", (35, 55, 280)),           # front of the thigh, lying prone
    "chest": ("torso", (60, 0, 0)),              # front of the torso underside (lying prone, torso box front-bottom edge)
}


def contact_points(names):
    pts = []                                      # (label, body id, local position m)
    for n in names:
        body, p = CONTACT_DEFS[n]
        sides = [""] if body in ("pelvis", "torso") else ["l_", "r_"]
        for s in sides:
            bid = m.body(s + body if s else body).id
            pw = np.array(p, float) / 1000
            if s == "r_":
                pw[1] = -pw[1]
            R = home[1][bid].reshape(3, 3)
            pts_local = R.T @ (pw - home[0][bid])
            pts.append((s + n, bid, pts_local))
    return pts


# Free variables (symmetric): base x, z, pitch (rad, about +Y, positive = torso leans forward)
# and the sagittal joints below. Others stay 0.
VARS = ["l_hip_pitch", "l_knee", "l_ankle_pitch", "l_shoulder_pitch", "l_elbow"]


def apply(x):
    d.qpos[:] = 0
    pitch = x[2]
    d.qpos[0], d.qpos[2] = x[0], x[1]
    d.qpos[3:7] = [np.cos(pitch / 2), 0, np.sin(pitch / 2), 0]
    for name, v in zip(VARS, x[3:]):
        for s in "lr":
            d.qpos[m.jnt_qposadr[JN[s + name[1:]]]] = v
    mujoco.mj_forward(m, d)


def world(pts):
    return np.array([d.xpos[b] + d.xmat[b].reshape(3, 3) @ p for _, b, p in pts])


def solve_pose(seed, contacts, pitch0, com_x_weight=0.3, opts=None):
    """opts: lock {joint: deg} fixes a joint; hand_under_shoulder puts the fingertip straight
    below the shoulder (arm load becomes axial); chest_mm holds the torso front edge at that
    height; pitch_w weights the trunk pitch target."""
    opts = opts or {}
    pts = contact_points(contacts)
    lo = np.array([-1, 0.0, -2.0] + [m.jnt_range[JN[v]][0] for v in VARS])
    hi = np.array([1, 0.6, 2.0] + [m.jnt_range[JN[v]][1] for v in VARS])
    for jn, deg in opts.get("lock", {}).items():
        k = 3 + VARS.index(jn)
        lo[k], hi[k] = np.radians(deg) - 1e-6, np.radians(deg) + 1e-6
        seed = dict(seed, **{jn: deg})
    hand = contact_points(["hand"])[0]
    chest = contact_points(["chest"])[0]
    sh = m.body("l_shoulder_link").id
    x0 = np.array([0, 0.3, pitch0] + [np.radians(seed[v]) for v in VARS])
    x0 = np.clip(x0, lo, hi)
    xs = x0.copy()

    def res(x):
        apply(x)
        w = world(pts)
        r = list(w[:, 2] * 50)                        # contacts on the floor (50 per m)
        r.append(com_x_weight * (d.subtree_com[1][0] - w[:, 0].mean()) * 10)
        r += list((x[3:] - xs[3:]) * 0.05)           # stay near the seed pose
        r.append((x[2] - pitch0) * opts.get("pitch_w", 0.3))   # and near the intended trunk pitch
        if opts.get("hand_under_shoulder"):
            r.append((world([hand])[0, 0] - d.xpos[sh][0]) * 50)
        if "chest_mm" in opts:
            r.append((world([chest])[0, 2] - opts["chest_mm"] / 1000) * 50)
        return r
    sol = least_squares(res, x0, bounds=(lo, hi))
    apply(sol.x)
    gaps = world(pts)[:, 2] * 1000
    return sol.x, pts, gaps


def balance(pts):
    """LP: vertical forces f>=0 at the contacts; minimise t, |tau_j| <= t * peak_j."""
    n = len(pts)
    mujoco.mj_forward(m, d)
    bias = d.qfrc_bias.copy()
    J = np.zeros((n, m.nv))
    for i, (_, b, p) in enumerate(pts):
        jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jp, jr, d.xpos[b] + d.xmat[b].reshape(3, 3) @ p, b)
        J[i] = jp[2]
    dof = {nm: m.jnt_dofadr[JN[nm]] for nm in ACT}
    # variables: f_1..f_n, t
    A_eq = np.hstack([J[:, :6].T, np.zeros((6, 1))])
    b_eq = bias[:6]
    # free-dof rows must hold within a small tolerance (force 0.2 N, moment 0.02 N·m)
    A_ub, b_ub = [], []
    for k in range(6):
        tol = 0.2 if k < 3 else 0.02
        A_ub += [list(J[:, k]) + [0], list(-J[:, k]) + [0]]
        b_ub += [bias[k] + tol, -bias[k] + tol]
    for nm in ACT:
        a = dof[nm]
        # tau = bias - sum f_i J_i[a]
        A_ub.append([-J[i, a] for i in range(n)] + [-PEAK[nm]]); b_ub.append(-bias[a])
        A_ub.append([J[i, a] for i in range(n)] + [-PEAK[nm]]); b_ub.append(bias[a])
    c = np.zeros(n + 1); c[-1] = 1
    r = linprog(c, A_ub=A_ub, b_ub=b_ub, bounds=[(0, None)] * n + [(0, None)], method="highs")
    if not r.success:
        return None
    f, t = r.x[:n], r.x[-1]
    tau = {nm: bias[dof[nm]] - f @ J[:, dof[nm]] for nm in ACT}
    return f, t, tau


GROUPS = {"hip roll": ("hip_roll",), "hip pitch": ("hip_pitch",), "knee": ("knee",), "ankle": ("ankle_pitch", "ankle_roll"),
          "hip yaw": ("hip_yaw",), "shoulder": ("shoulder_pitch", "shoulder_roll"), "elbow": ("elbow",),
          "neck/head": ("neck_pan", "neck_tilt", "head_flap"), "gripper": ("gripper",)}

# name: (contacts, seed pose in degrees, trunk pitch seed in rad, description)
POSES = {
    "stand (reference)": (["heel", "toe"], dict(l_hip_pitch=0, l_knee=0, l_ankle_pitch=0, l_shoulder_pitch=0, l_elbow=0), 0.0,
                          "upright, two feet"),
    "deep squat, feet only": (["heel", "toe"], dict(l_hip_pitch=-100, l_knee=120, l_ankle_pitch=-30, l_shoulder_pitch=-30, l_elbow=-40), 0.5,
                              "pelvis low, trunk leaning, hands free"),
    "squat, hands on floor": (["heel", "toe", "hand"], dict(l_hip_pitch=-100, l_knee=120, l_ankle_pitch=-30, l_shoulder_pitch=-90, l_elbow=-20), 0.9,
                              "pelvis low, hands in front on the floor"),
    "kneeling upright": (["knee", "toe"], dict(l_hip_pitch=0, l_knee=100, l_ankle_pitch=40, l_shoulder_pitch=0, l_elbow=0), 0.0,
                         "on knees and toes, trunk upright"),
    "prone, push up on hands (legs on thighs and toes)": (["thigh", "toe", "hand"], dict(l_hip_pitch=-10, l_knee=0, l_ankle_pitch=40, l_shoulder_pitch=-120, l_elbow=-10), 1.3,
                        "lying face down, torso raised on straight arms, thighs and toes on the floor"),
    "prone, push up on hands, knees down": (["knee", "thigh", "hand"], dict(l_hip_pitch=-10, l_knee=60, l_ankle_pitch=40, l_shoulder_pitch=-120, l_elbow=-10), 1.2,
                        "torso raised on straight arms, thighs and knees on the floor"),
    "FIX knees tucked under the chest (child's pose), chest 140 mm up": (["knee", "toe", "hand"], dict(l_hip_pitch=0, l_knee=20, l_ankle_pitch=40, l_shoulder_pitch=-60, l_elbow=-90), 1.5,
                        "from lying face down, pull the knees under the body first; hands below the shoulders only steady it",
                        dict(hand_under_shoulder=True, chest_mm=140)),
    "ROLL on the back, sitting up without arms (trunk 80 deg back)": (["seat", "heel"], dict(l_hip_pitch=-20, l_knee=0, l_ankle_pitch=0, l_shoulder_pitch=-90, l_elbow=0), -1.4,
                        "roll onto the back first, feet drawn up, hips lift the trunk; arms reach forward as counterweight",
                        dict(pitch_w=5)),
    "hands and knees": (["knee", "toe", "hand"], dict(l_hip_pitch=-90, l_knee=100, l_ankle_pitch=40, l_shoulder_pitch=-90, l_elbow=0), 1.5,
                        "quadruped, trunk horizontal"),
    "sitting, hands behind": (["seat", "heel", "hand"], dict(l_hip_pitch=-90, l_knee=0, l_ankle_pitch=0, l_shoulder_pitch=60, l_elbow=0), 0.0,
                              "sat on the floor, legs forward, hands behind"),
}


def main():
    print(f"model {MODEL}: {m.body_subtreemass[1]:.3f} kg   (fractions are of PEAK rating; arms/head: 2.9 N·m servos)\n")
    for name, spec in POSES.items():
        contacts, seed, pitch0, desc = spec[:4]
        opts = spec[4] if len(spec) > 4 else None
        x, pts, gaps = solve_pose(seed, contacts, pitch0, opts=opts)
        out = balance(pts)
        pose_s = ", ".join(f"{v[2:]} {np.degrees(a):.0f}" for v, a in zip(VARS, x[3:]))
        print(f"{name}: {desc}\n  pose: trunk pitch {np.degrees(x[2]):.0f} deg, {pose_s}; contact gaps (mm) "
              f"{', '.join(f'{p[0]} {g:.1f}' for p, g in zip(pts, gaps))}")
        if max(abs(gaps)) > 3:
            print("  contacts not all on the floor (pose unreachable inside joint limits): skipped\n")
            continue
        if out is None:
            print("  NO static balance: centre of mass outside the contacts (or equilibrium not reachable)\n")
            continue
        f, t, tau = out
        print(f"  contact forces (N): {', '.join(f'{p[0]} {v:.0f}' for p, v in zip(pts, f))}")
        worst = []
        for g, js in GROUPS.items():
            vals = [(abs(tau[f"{s}_{j}"]) / PEAK[f"{s}_{j}"], f"{s}_{j}") for j in js for s in "lr" if f"{s}_{j}" in tau]
            if vals:
                r, jn = max(vals)
                worst.append((r, g, jn, tau[jn]))
        worst.sort(reverse=True)
        print("  worst joint per group (fraction of peak): " + "; ".join(f"{g} {r*100:.0f}% ({tq:+.1f} N·m)" for r, g, jn, tq in worst[:5]))
        print(f"  minimax: {t*100:.0f}% of peak -> {'OK' if t < 0.5 else 'TIGHT (moving needs ~2x)' if t < 1 else 'FAIL'}\n")


if __name__ == "__main__":
    main()
