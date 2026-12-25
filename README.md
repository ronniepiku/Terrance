# Terrance

A hobby humanoid robot modelled on Terrance and Phillip from South Park: about 70 cm tall, one prototype, open-source software. This repository holds the CAD-to-simulation pipeline, models and scripts.

## Conventions
- Units: mm in FreeCAD, metres and radians in URDF/MJCF.
- Frame: X forward, Y left, Z up (right-handed). Base frame origin at the underside of the pelvis block, 400 mm above the ground.
- Link and joint names follow `joints_projectframe.csv` (`l_hip_yaw`, `l_knee`, ...).
- Dimensions live in the FreeCAD spreadsheet `Dims` (aliases such as `thigh`, `z_hip`). Change a dimension there, never in a sketch.

## Working on this repo
- `main` is protected by convention: all changes come in through pull requests for review.
- Branch names: `claude/...` for assistant work, `feature/...` or `fix/...` otherwise.
- Pull requests: say what changed, what was run, and which reference documents are now out of date.

## Layout
- `freecad/`: FreeCAD + CROSS macros. Run on `terrance_humanoid.FCStd` (which holds `Dims`), in this order: `cross_fix_names` (after any New Link/Joint), `make_right_leg`, `make_upper_body`, `set_masses`.
- `urdf/`: `Terrance.urdf` exported by CROSS (27 links, 26 joints, 23 actuated) and `joints_projectframe.csv`, the source of truth for joint positions.
- `sim/`: `urdf_to_mjcf.py` builds `terrance.xml` for MuJoCo; `check_model.py` runs the Gate 1 sanity checks; `stair_study.py` is the quasi-static step-up study.
- `docs/gate1-stair-study.md` and `results/`: step-up results and data.
- `strider/`: a separate, larger robot (two legs, 1.12 m, 13.7 kg): CAD text sources, simulation, calculations and training package. It shares nothing with Terrance and has its own conventions. Start at `strider/README.md`.

## Simulation quick start
```
pip install mujoco numpy
python sim/urdf_to_mjcf.py urdf/Terrance.urdf sim/terrance.xml
python sim/check_model.py sim/terrance.xml urdf/joints_projectframe.csv
python -m mujoco.viewer --mjcf=sim/terrance.xml
```
Each CROSS joint turns about the Z axis of its Origin, so roll and pitch joints carry a rotated Origin.

## Licence
MIT, see `LICENSE`.
