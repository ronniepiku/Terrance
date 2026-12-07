"""Four-limb climbing study (Gate 1): hands and feet share the load.

For a pose (pelvis position and pitch, foot and hand targets) the script solves
inverse kinematics for every limb in contact, then finds the contact forces
(friction pyramids at the four sole corners of each foot and at each hand) that
hold the model in static equilibrium while minimising the largest joint torque
as a fraction of its rating (linear programme). t* < 1 means every joint is
inside its peak rating; t* = 1 is the limit. Quasi-static: real torques while
moving are higher.

Usage: python contact_study.py terrance.xml out.csv
"""
import csv, sys, itertools
import numpy as np
import mujoco
from scipy.optimize import linprog

G = 9.81
MU_FOOT, MU_HAND = 0.6, 0.5
FOOT_CORNERS = [(-0.06, -0.0375), (-0.06, 0.0375), (0.09, -0.0375), (0.09, 0.0375)]   # x, y from the ankle axis
SOLE_DROP = 0.05
LEG = {s: [f"{s}_hip_yaw", f"{s}_hip_roll", f"{s}_hip_pitch", f"{s}_knee", f"{s}_ankle_pitch", f"{s}_ankle_roll"] for s in "lr"}
ARM = {s: [f"{s}_shoulder_pitch", f"{s}_shoulder_roll", f"{s}_elbow"] for s in "lr"}
LEG_START = [0, 0, -0.6, 1.2, -0.6, 0]
LEG_START_LIFT = [0, 0, -1.4, 2.2, -0.5, 0]     # high knee, for a foot lifted onto a step
ARM_START = [-1.0, 0.0, -1.0]
SWING = {"hip_pitch": -0.45, "knee": 1.1}
SHOULDER_Y = 0.135


class Rig:
    def __init__(self, xml):
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.qadr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
        self.dof = {m.joint(i).name: m.jnt_dofadr[i] for i in range(m.njnt)}
        self.rng = {m.joint(i).name: m.jnt_range[i] for i in range(m.njnt)}
        d0 = mujoco.MjData(m); mujoco.mj_forward(m, d0)
        self.R_flat = d0.xmat[m.body("l_foot").id].reshape(3, 3).copy()
        self.act = [(m.actuator(i).name, m.actuator(i).trnid[0]) for i in range(m.nu)]
        self.lim = {n: m.actuator_forcerange[i][1] for i, (n, _) in enumerate(self.act)}
        self.weight = m.body_subtreemass[1] * G

    def ik(self, joints, bid, target, R_t=None, iters=250):
        m, d = self.m, self.d
        for it in range(iters):
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
            e = target - d.xpos[bid]
            if R_t is not None:
                R = d.xmat[bid].reshape(3, 3)
                e = np.concatenate([e, 0.5 * sum(np.cross(R[:, i], R_t[:, i]) for i in range(3))])
            if np.linalg.norm(e) < 1e-6:
                return np.linalg.norm(e)
            jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jp, jr, d.xpos[bid], bid)
            J = (np.vstack([jp, jr]) if R_t is not None else jp)[:, [self.dof[j] for j in joints]]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(J.shape[0]), e)
            for k, j in enumerate(joints):
                lo, hi = self.rng[j]
                d.qpos[self.qadr[j]] = np.clip(d.qpos[self.qadr[j]] + np.clip(dq[k], -0.1, 0.1), lo - 0.6, hi + 0.6)
        mujoco.mj_kinematics(m, d)
        return np.linalg.norm(e)

    def pose(self, pelvis, feet, hands, swing_legs=()):
        """pelvis=(x,y,z,pitch); feet/hands: {side: world target or None}. Returns (ok, violation)."""
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        x, y, z, th = pelvis
        d.qpos[:7] = [x, y, z, np.cos(th / 2), 0, np.sin(th / 2), 0]
        for s in swing_legs:
            d.qpos[self.qadr[f"{s}_hip_pitch"]] = SWING["hip_pitch"]
            d.qpos[self.qadr[f"{s}_knee"]] = SWING["knee"]
        resid = 0.0
        for s, tgt in feet.items():
            if tgt is None: continue
            for j, a in zip(LEG[s], LEG_START_LIFT if len(tgt) == 4 else LEG_START): d.qpos[self.qadr[j]] = a
            if len(tgt) == 4:     # (x, y, z, toe_up_deg): lifted foot, toe pitched up by that angle
                a = np.radians(-tgt[3])
                Ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
                resid = max(resid, self.ik(LEG[s], m.body(f"{s}_foot").id, np.array(tgt[:3]), Ry @ self.R_flat))
            else:
                resid = max(resid, self.ik(LEG[s], m.body(f"{s}_foot").id, np.array(tgt), self.R_flat))
        for s, tgt in hands.items():
            if tgt is None: continue
            for j, a in zip(ARM[s], ARM_START): d.qpos[self.qadr[j]] = a
            resid = max(resid, self.ik(ARM[s], m.body(f"{s}_fingers").id, np.array(tgt)))
        mujoco.mj_forward(m, d)
        viol = sum(max(0, self.rng[j][0] - d.qpos[self.qadr[j]], d.qpos[self.qadr[j]] - self.rng[j][1])
                   for j in self.dof if j != "root" and j in self.rng and m.jnt_limited[m.joint(j).id])
        return resid < 1e-4, viol

    def contacts(self, feet, hands):
        m, d = self.m, self.d
        pts = []
        for s, tgt in feet.items():
            if tgt is None: continue
            b = m.body(f"{s}_foot").id
            for dx, dy in FOOT_CORNERS:
                pts.append((b, d.xpos[b] + np.array([dx, dy, -SOLE_DROP]), MU_FOOT, f"{s}_foot"))
        for s, tgt in hands.items():
            if tgt is None: continue
            b = m.body(f"{s}_fingers").id
            pts.append((b, d.xpos[b].copy(), MU_HAND, f"{s}_hand"))
        return pts

    def solve_forces(self, feet, hands):
        m, d = self.m, self.d
        pts = self.contacts(feet, hands)
        bias = d.qfrc_bias.copy()
        cols, owner = [], []
        for b, p, mu, name in pts:
            jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jp, jr, p, b)
            for g in ([mu, 0, 1], [-mu, 0, 1], [0, mu, 1], [0, -mu, 1]):
                g = np.array(g, float)
                cols.append(jp.T @ g)
                owner.append((name, g))
        Gm = np.array(cols).T                              # nv x ncol
        acts = [dof for dof in (self.dof[n] for n, _ in self.act)]
        lim = np.array([self.lim[n] for n, _ in self.act])
        Ga, ba = Gm[acts], bias[acts]
        n = Gm.shape[1]
        c = np.zeros(n + 1); c[-1] = 1
        A_eq = np.hstack([Gm[:6], np.zeros((6, 1))]); b_eq = bias[:6]
        A_ub = np.vstack([np.hstack([-Ga, -lim[:, None]]), np.hstack([Ga, -lim[:, None]])])
        b_ub = np.concatenate([-ba, ba])
        r = linprog(c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=b_eq, bounds=[(0, None)] * (n + 1), method="highs")
        if not r.success:
            return None
        lam = r.x[:n]
        share = {}
        for (name, g), l in zip(owner, lam):
            share[name] = share.get(name, 0) + l
        tau = ba - Ga @ lam
        worst = int(np.argmax(np.abs(tau) / lim))
        return r.x[-1], share, tau, self.act[worst][0]


def search(rig, z, feet, hands_fn, swing, xs, ys, pitches, hand_xs):
    best = None
    for hx, x, y, th in itertools.product(hand_xs, xs, ys, pitches):
        hands = hands_fn(hx)
        ok, viol = rig.pose((x, y, z, np.radians(th)), feet, hands, swing)
        if not ok or viol > 1e-3:
            continue
        out = rig.solve_forces(feet, hands)
        if out is None:
            continue
        t, share, tau, worst = out
        if best is None or t < best["t"]:
            hand_share = sum(v for k, v in share.items() if k.endswith("hand"))
            best = dict(t=t, x=x, y=y, pitch=th, worst=worst, hand_share=hand_share / rig.weight, hand_x=hx)
    return best


def main(xml, out):
    rig = Rig(xml)
    riser = 0.20
    step_ankle = lambda s: (0.28, 0.055 if s == "l" else -0.055, riser + 0.05)
    floor_ankle = lambda s: (0.10, 0.055 if s == "l" else -0.055, 0.05)
    no_hands = lambda hx: {"l": None, "r": None}
    both_hands = lambda hx: {"l": (hx, SHOULDER_Y, riser), "r": (hx, -SHOULDER_Y, riser)}
    scen = {
        "A: L foot on step, R leg lifted, no hands":
            dict(feet={"l": step_ankle("l"), "r": None}, hands=no_hands, swing="r"),
        "B: L foot on step, R leg lifted, both hands on step":
            dict(feet={"l": step_ankle("l"), "r": None}, hands=both_hands, swing="r"),
        "C: L foot on step, R foot on floor, both hands on step":
            dict(feet={"l": step_ankle("l"), "r": floor_ankle("r")}, hands=both_hands, swing=""),
        "D: both feet on floor, both hands on step":
            dict(feet={"l": floor_ankle("l"), "r": floor_ankle("r")}, hands=both_hands, swing=""),
    }
    rows = []
    for name, sc in scen.items():
        for z in (0.30, 0.35, 0.375, 0.40, 0.425, 0.45, 0.50):
            ax = sc["feet"]["l"][0]
            xs = np.arange(ax - 0.30, ax + 0.101, 0.05)
            ys = [0.0, 0.06] if sc["swing"] else [0.0]
            hxs = [0.25, 0.30, 0.35, 0.40] if sc["hands"](0)["l"] is not None else [0]
            best = search(rig, z, sc["feet"], sc["hands"], sc["swing"], xs, ys, [0, 20, 40, 60, 75], hxs)
            if best is None:
                print(f"{name[:2]} pelvis {z*1000:.0f} mm: no reachable pose inside joint limits")
                rows.append(dict(scenario=name, pelvis_z_mm=round(z * 1000), feasible=False))
                continue
            print(f"{name[:2]} pelvis {z*1000:.0f} mm: t*={best['t']:.2f} (worst {best['worst']}), hands carry {100*best['hand_share']:.0f}% of weight, "
                  f"pelvis x {1000*best['x']:.0f} y {1000*best['y']:.0f} pitch {best['pitch']} deg, hands at x {1000*best['hand_x']:.0f}")
            rows.append(dict(scenario=name, pelvis_z_mm=round(z * 1000), feasible=True, t_star=round(best["t"], 3),
                             worst_joint=best["worst"], hands_share_pct=round(100 * best["hand_share"]),
                             pelvis_x_mm=round(1000 * best["x"]), pelvis_y_mm=round(1000 * best["y"]),
                             pitch_deg=best["pitch"], hand_x_mm=round(1000 * best["hand_x"])))
    keys = ["scenario", "pelvis_z_mm", "feasible", "t_star", "worst_joint", "hands_share_pct", "pelvis_x_mm", "pelvis_y_mm", "pitch_deg", "hand_x_mm"]
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
