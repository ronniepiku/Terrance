# Terrance walking policy (legs only)

Legs-only walking task for the legacy MuJoCo Playground (0.2.0, JAX/MJX, Brax PPO),
adapted from its Berkeley Humanoid joystick task (Apache-2.0).

- `make_walk_xml.py` builds `terrance_walk/xmls/terrance_walk.xml` from `sim/terrance.xml`
  (arms, neck, head flap welded, 12 leg actuators kept). Rebuild after any model change.
- `terrance_walk/` is the environment (`TerranceJoystick`): velocity commands
  x -0.3..0.5 m/s, y +-0.2, yaw +-0.5 rad/s; swing height 50 mm; small pushes.
- `train_walk.py` trains with Brax PPO. `--smoke` is a 1-minute check.

Default pose: hip pitch -0.35, knee 0.70, ankle pitch -0.35 rad (pelvis 382 mm).
