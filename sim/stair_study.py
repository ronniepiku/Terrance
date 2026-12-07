"""Quasi-static single-leg step-up study (Gate 1).

The left foot is flat on a step `riser` metres above the floor and carries the
whole robot. The pelvis rises from a deep crouch to a straight leg, with the
trunk upright and the centre of mass kept over the middle of the sole. For each
pelvis height the script solves the left leg by inverse kinematics, then finds
the foot contact wrench that holds the model in static equilibrium and reads
the joint torques needed. The right (swing) leg is held in a fixed lifted pose.

Quasi-static: no inertia, so real torques while moving are higher. The scope
document suggests about double.
The torques do not depend on the riser (the pose relative to the step is the
same); the riser only sets how far the pelvis must rise before this single-leg
phase can start. Foot lateral position (env STAIR_FOOT_Y_MM) does not change the
hip roll torque either: it is the weight times the hip spacing.

Usage: python stair_study.py terrance.xml out_dir [riser_mm ...]
"""
import csv, sys
import numpy as np
import mujoco

STANCE = ["l_hip_yaw", "l_hip_roll", "l_hip_pitch", "l_knee", "l_ankle_pitch", "l_ankle_roll"]
SWING = {"r_hip_pitch": -0.45, "r_knee": 1.1}          # foot lifted clear of the step
PEAK = {"hip_yaw": 6, "hip_roll": 12, "hip_pitch": 34, "knee": 34, "ankle_pitch": 12, "ankle_roll": 6}
CONT = {"hip_yaw": 1.8, "hip_roll": 3.6, "hip_pitch": 12, "knee": 12, "ankle_pitch": 3.6, "ankle_roll": 1.8}
SOLE_X = 0.015      # sole centre ahead of the ankle axis (foot box centre)
ANKLE_H = 0.050     # ankle axis above the sole
import os
Y_FOOT = float(os.environ.get("STAIR_FOOT_Y_MM", 55)) / 1000   # stance foot lateral position (hip spacing is 55)


def home_rotation(m, bid):
    """Orientation of the foot link frame at the home pose (CROSS link frames are not world-aligned)."""
    d0 = mujoco.MjData(m)
    mujoco.mj_forward(m, d0)
    return d0.xmat[bid].reshape(3, 3).copy()


def solve(m, d, riser, z_p, qadr, dofadr, bid):
    R_t = home_rotation(m, bid)
    ankle_t = np.array([0.0, Y_FOOT, riser + ANKLE_H])
    sole = np.array([SOLE_X, Y_FOOT, riser])
    xp, yp = 0.0, 0.0
    for j, a in zip(STANCE, [0, 0, -0.6, 1.2, -0.6, 0]):       # start away from the straight-leg singularity
        d.qpos[qadr[j]] = a
    for outer in range(30):
        d.qpos[:7] = [xp, yp, z_p, 1, 0, 0, 0]
        for j, a in SWING.items():
            d.qpos[qadr[j]] = a
        for it in range(300):
            mujoco.mj_forward(m, d)
            R = d.xmat[bid].reshape(3, 3)
            e_p = ankle_t - d.xpos[bid]
            e_r = 0.5 * sum(np.cross(R[:, i], R_t[:, i]) for i in range(3))
            e = np.concatenate([e_p, e_r])
            if np.linalg.norm(e) < 1e-7:
                break
            jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jp, jr, d.xpos[bid], bid)
            J = np.vstack([jp, jr])[:, [dofadr[j] for j in STANCE]]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            for k, j in enumerate(STANCE):
                lo, hi = m.jnt_range[m.joint(j).id]
                d.qpos[qadr[j]] = np.clip(d.qpos[qadr[j]] + np.clip(dq[k], -0.1, 0.1), lo - 0.5, hi + 0.5)
        mujoco.mj_forward(m, d)
        com = d.subtree_com[1]
        err = sole[:2] - com[:2]
        if np.linalg.norm(err) < 1e-5:
            break
        xp += err[0]; yp += err[1]
    return sole, np.linalg.norm(e), np.linalg.norm(err)


def torques(m, d, sole, bid, dofadr):
    jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, jp, jr, sole, bid)
    J = np.vstack([jp, jr])
    f = np.linalg.solve(J[:, :6].T, d.qfrc_bias[:6])       # free dofs carry no actuator torque
    tau = {j: d.qfrc_bias[dofadr[j]] - J[:, dofadr[j]] @ f for j in STANCE}
    return f, tau


def home_height(m):
    """Pelvis height above the sole when standing straight (0.40 for 160 mm legs)."""
    return float(m.body("pelvis").pos[2])


def run(xml, out_dir, risers):
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    qadr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
    dofadr = {m.joint(i).name: m.jnt_dofadr[i] for i in range(m.njnt)}
    bid = m.body("l_foot").id
    weight = m.body_subtreemass[1] * 9.81
    summary = []
    for riser_mm in risers:
        riser = riser_mm / 1000
        rows = []
        for z_p in np.arange(riser + 0.20, riser + home_height(m), 0.005):
            sole, e_ik, e_com = solve(m, d, riser, z_p, qadr, dofadr, bid)
            if e_ik > 1e-3:
                continue        # leg cannot reach this height
            f, tau = torques(m, d, sole, bid, dofadr)
            viol = [j for j in STANCE if not (m.jnt_range[m.joint(j).id][0] - 1e-3 <= d.qpos[qadr[j]] <= m.jnt_range[m.joint(j).id][1] + 1e-3)]
            row = {"riser_mm": riser_mm, "pelvis_z_mm": round(z_p * 1000), "Fz_N": round(f[2], 1),
                   "cop_dx_mm": round(-f[4] / f[2] * 1000, 1), "cop_dy_mm": round(f[3] / f[2] * 1000, 1),
                   "pelvis_x_mm": round(d.qpos[0] * 1000), "pelvis_y_mm": round(d.qpos[1] * 1000),
                   "limit_violations": " ".join(v[2:] for v in viol)}
            for j in STANCE:
                row[j[2:] + "_deg"] = round(np.degrees(d.qpos[qadr[j]]), 1)
                row[j[2:] + "_Nm"] = round(tau[j], 2)
            rows.append(row)
        ok = [r for r in rows if not r["limit_violations"]]
        with open(f"{out_dir}/stair_{riser_mm}mm.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        print(f"\nriser {riser_mm} mm: {len(ok)}/{len(rows)} reachable heights inside joint limits "
              f"(weight {weight:.1f} N, Fz check {rows[0]['Fz_N']})")
        for j in STANCE:
            k = j[2:]
            pk = max(abs(r[k + "_Nm"]) for r in ok)
            print(f"  {k:12} peak {pk:6.2f} N·m   rated peak {PEAK[k]:>3}   continuous {CONT[k]:>5}   "
                  f"x2 moving {2*pk:6.2f}  {'OVER continuous' if pk > CONT[k] else 'ok'}"
                  f"{'  OVER PEAK when moving' if 2*pk > PEAK[k] else ''}")
        summary.append((riser_mm, rows))
    return summary


def plot(summary, out_dir):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(summary), figsize=(5 * len(summary), 4), sharey=True)
    axs = np.atleast_1d(axs)
    for ax, (riser, rows) in zip(axs, summary):
        ok = [r for r in rows if not r["limit_violations"]]
        z = [r["pelvis_z_mm"] - riser for r in ok]
        for k, c in [("hip_pitch", "C0"), ("knee", "C1"), ("hip_roll", "C2"), ("ankle_pitch", "C3"), ("ankle_roll", "C4"), ("hip_yaw", "C5")]:
            ax.plot(z, [abs(r[k + "_Nm"]) for r in ok], c, label=k)
        ax.axhline(CONT["knee"], color="k", ls=":", lw=0.8)
        ax.set_title(f"{riser} mm riser"); ax.set_xlabel("pelvis height above the step (mm)")
    axs[0].set_ylabel("static joint torque (N·m)"); axs[0].legend(fontsize=7)
    fig.suptitle("Single-leg step-up, quasi-static (dotted: RS-02 continuous 12 N·m at the joint)")
    fig.tight_layout(); fig.savefig(f"{out_dir}/stair_torques.png", dpi=130)


if __name__ == "__main__":
    xml, out_dir = sys.argv[1], sys.argv[2]
    risers = [int(v) for v in sys.argv[3:]] or [200]
    plot(run(xml, out_dir, risers), out_dir)
