"""Weight, cost and height study (19 Dec 2026, stairs now a future goal).

Builds variants of sim/terrance.xml with MjSpec (masses changed per link, thigh
and shank scaled) and reads the quasi-static single-leg stance torques from
stair_study (riser 0: walking on flat ground, whole weight on one foot, centre
of mass over the sole). Two poses per variant:
  walk:  knee about 40 deg, the walking crouch of the RL default pose
  low:   lowest foot-flat crouch inside the joint limits (ankle dorsiflexion
         stops it), the worst case for squatting to pick up or to stand up
Quasi-static, so torques while moving are higher (about 2x at peaks).

Usage: python sim/lite_study.py sim/terrance.xml
"""
import io, contextlib, sys
import numpy as np
import mujoco
import stair_study as ss

# Mass changes in kg per link (left and right legs/arms both get the change).
# Why: see docs/lite-study.md.
LITE = {
    "l_hip_yaw_link": +0.058, "r_hip_yaw_link": +0.058,   # hip roll: RS-02 direct (0.380) replaces EduLite 05 + 2:1 belt (0.322)
    "l_hip_roll_link": -0.090, "r_hip_roll_link": -0.090, # hip pitch RS-02 direct, belt stage removed
    "l_thigh": -0.050, "r_thigh": -0.050,                 # knee RS-02 direct, 1:1 pushrod instead of 2:1 belt
    "pelvis": -0.100,                                      # lower shell 2 mm -> 1.2 mm ribbed
    "torso": -0.100,                                       # shell 2 mm -> 1.2 mm ribbed
    "head": -0.170,                                        # lower head shell thinner (-0.10), depth camera deferred (-0.07)
    "head_upper": -0.080,                                  # flap shell thinner
}
BATTERY_18650 = {"pelvis": -0.270}   # 10S1P 18650 (~100 Wh, ~0.58 kg) instead of 10S1P 21700 (~180 Wh, 0.85 kg)

# Joint-side ratings (N·m): (peak, continuous)
A1 = {"hip_roll": ("EduLite 05 2:1", 12, 3.6), "hip_pitch": ("RS-02 2:1", 34, 12), "knee": ("RS-02 2:1", 34, 12),
      "ankle_pitch": ("EduLite 05 2:1", 12, 3.6), "hip_yaw": ("EduLite 05", 6, 1.8), "ankle_roll": ("EduLite 05", 6, 1.8)}
DIRECT = dict(A1, hip_roll=("RS-02 direct", 17, 6), hip_pitch=("RS-02 direct", 17, 6), knee=("RS-02 direct", 17, 6))


def build(xml, dmass=None, leg=0.160):
    spec = mujoco.MjSpec.from_file(xml)
    k = leg / 0.160
    for b in spec.bodies:
        if dmass and b.name in dmass:
            m0 = b.mass
            b.mass = m0 + dmass[b.name]
            b.inertia = [v * b.mass / m0 for v in b.inertia]
        if b.name.endswith(("_shank", "_ankle_link")):          # child of thigh / shank: x is along the segment
            b.pos = [b.pos[0] * k, b.pos[1], b.pos[2]]
        if b.name.endswith(("_thigh", "_shank")):
            b.ipos = [b.ipos[0] * k, b.ipos[1], b.ipos[2]]
            for g in b.geoms:
                g.pos = [g.pos[0] * k, g.pos[1], g.pos[2]]
                g.size = [g.size[0], g.size[1], g.size[2] * k]
        if b.name == "pelvis":
            b.pos = [0, 0, 0.400 - 2 * (0.160 - leg)]
    return spec.compile()


def stance(m, leg):
    d = mujoco.MjData(m)
    qadr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
    dof = {m.joint(i).name: m.jnt_dofadr[i] for i in range(m.njnt)}
    bid = m.body("l_foot").id
    rows = []
    for z in np.arange(0.400 - 2 * (0.160 - leg), 0.15, -0.005):
        with contextlib.redirect_stdout(io.StringIO()):
            sole, e_ik, e_com = ss.solve(m, d, 0.0, z, qadr, dof, bid)
        if e_ik > 1e-3 or e_com > 1e-3:
            continue
        lim_ok = all(m.jnt_range[m.joint(j).id][0] - 1e-3 <= d.qpos[qadr[j]] <= m.jnt_range[m.joint(j).id][1] + 1e-3
                     for j in ss.STANCE)
        if not lim_ok:
            continue
        _, tau = ss.torques(m, d, sole, bid, dof)
        rows.append((z, np.degrees(d.qpos[qadr["l_knee"]]), {j[2:]: abs(tau[j]) for j in ss.STANCE}))
    walk = min(rows, key=lambda r: abs(r[1] - 40))
    low = min(rows, key=lambda r: r[0])
    return walk, low


def com_height(m):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.subtree_com[1][2]          # world z, ground at 0


def main(xml):
    # sim/terrance.xml is now the LB variant (applied 19 Dec 2026); the others are
    # rebuilt from it by undoing the changes.
    lb = {**LITE, "pelvis": LITE["pelvis"] + BATTERY_18650["pelvis"]}
    undo_all = {k: -v for k, v in lb.items()}
    variants = [
        ("A1  Rev A.1 as modelled", undo_all, 0.160, A1),
        ("L   lighter, direct-drive RS-02 x6", {"pelvis": -BATTERY_18650["pelvis"]}, 0.160, DIRECT),
        ("LB  L + 18650 battery (current model)", None, 0.160, DIRECT),
        ("LB140 LB + legs 140/140", None, 0.140, DIRECT),
    ]
    print(f"{'variant':38} {'kg':>6} {'CoM mm':>7} {'height mm':>9} | {'hip roll':>8} {'(cont)':>6} | "
          f"{'knee walk':>9} {'knee low':>8} {'(cont/peak)':>11} | {'ankle p':>7}  pelvis low mm")
    out = []
    for name, dm, leg, act in variants:
        m = build(xml, dm, leg)
        mass = m.body_subtreemass[1]
        com = com_height(m) * 1000
        walk, low = stance(m, leg)
        h = 730 - 2 * (160 - leg * 1000)
        r, kn = act["hip_roll"], act["knee"]
        print(f"{name:38} {mass:6.2f} {com:7.0f} {h:9.0f} | {walk[2]['hip_roll']:8.2f} {r[2]:6.1f} | "
              f"{walk[2]['knee']:9.2f} {low[2]['knee']:8.2f} {kn[2]:>5}/{kn[1]:<5} | {low[2]['ankle_pitch']:7.2f}  {low[0]*1000:.0f}")
        out.append((name, mass, com, h, walk, low))
    return out


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "sim/terrance.xml")
