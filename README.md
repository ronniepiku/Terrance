# Terrance

Hobby humanoid (Terrance and Phillip), Rev A.1 skeleton for the Gate 1 simulation study.

- `freecad/`: FreeCAD + CROSS macros. Run in order on `terrance_humanoid.FCStd` (which holds the `Dims` sheet):
  `cross_fix_names` (after any New Link/Joint), `make_right_leg`, `make_upper_body`, `set_masses`.
- `urdf/Terrance.urdf`: exported by CROSS (27 links, 26 joints, 23 actuated). `joints_projectframe.csv` is the source of truth for joint positions.
- `sim/urdf_to_mjcf.py`: URDF -> `sim/terrance.xml` (floor, free base, box collision geoms, position actuators).
- `sim/check_model.py`: loads the model and checks joints vs the CSV, mass, CoM, standing and a crouch.

```
pip install mujoco
python sim/urdf_to_mjcf.py urdf/Terrance.urdf sim/terrance.xml
python sim/check_model.py sim/terrance.xml urdf/joints_projectframe.csv
python -m mujoco.viewer --mjcf=sim/terrance.xml
```
Conventions: X forward, Y left, Z up; base frame at the pelvis underside, 400 mm above ground.
Each CROSS joint turns about the Z axis of its Origin.
