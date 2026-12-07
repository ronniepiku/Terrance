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
