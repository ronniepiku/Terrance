"""Standing push test: hold the home pose with the position actuators and push the
pelvis horizontally (forward, back, left, right) with growing force for 0.1 s.
Reports the largest push the robot survives with no balance control (pure pose hold),
and the peak joint torque fraction reached. Baseline before any learned policy."""
import sys
import numpy as np
import mujoco

xml = sys.argv[1] if len(sys.argv) > 1 else "terrance.xml"
m = mujoco.MjModel.from_xml_path(xml)
pel = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
frange = m.actuator_forcerange[:, 1]
DIRS = {"forward": (1, 0), "back": (-1, 0), "left": (0, 1), "right": (0, -1)}

def trial(dirn, force, dur=0.1):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for _ in range(int(1.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    peak = 0.0
    n_push = int(dur / m.opt.timestep)
    for i in range(int(4.0 / m.opt.timestep)):
        d.xfrc_applied[pel, :2] = np.array(dirn) * force if i < n_push else 0
        mujoco.mj_step(m, d)
        peak = max(peak, np.max(np.abs(d.actuator_force) / frange))
    tilt = np.degrees(2 * np.arccos(min(1, abs(d.qpos[3]))))
    return d.qpos[2] > 0.3 and tilt < 25, peak

print(f"mass {m.body_subtreemass[1]:.2f} kg")
for name, v in DIRS.items():
    last, pk = 0, 0
    for F in range(2, 82, 2):
        ok, p = trial(v, F)
        if not ok:
            break
        last, pk = F, p
    print(f"{name:8s} survives {last:3d} N for 0.1 s (impulse {last*0.1:.1f} N·s, "
          f"{last*0.1/m.body_subtreemass[1]:.2f} m/s), peak actuator load {pk*100:.0f}%")
